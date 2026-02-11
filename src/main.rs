use std::collections::HashMap;
use std::sync::Arc;
use std::time::Instant;

use axum::{
    extract::{Path, State},
    http::StatusCode,
    response::{IntoResponse, Json},
    routing::{get, post},
    Router,
};
use axum_extra::extract::cookie::{Cookie, CookieJar};
use rand::Rng;
use serde::Deserialize;
use serde_json::json;
use tokio::sync::RwLock;
use tower_http::cors::CorsLayer;
use tower_http::services::ServeDir;

use pointer_mk14::dsl_parser;
use pointer_mk14::evaluator::eval_to_sections;
use pointer_mk14::output::{ModelSnapshot, OutputSection, RuntimeConfig};

struct Session {
    sections: Vec<OutputSection>,
    model_snapshots: HashMap<usize, ModelSnapshot>,
    last_active: Instant,
}

impl Session {
    fn new() -> Self {
        Self {
            sections: Vec::new(),
            model_snapshots: HashMap::new(),
            last_active: Instant::now(),
        }
    }
}

type Sessions = Arc<RwLock<HashMap<String, Session>>>;

fn generate_session_id() -> String {
    let mut rng = rand::rng();
    (0..16).map(|_| format!("{:02x}", rng.random::<u8>())).collect()
}

fn get_or_create_session_id(jar: &CookieJar) -> (String, bool) {
    if let Some(cookie) = jar.get("sid") {
        (cookie.value().to_string(), false)
    } else {
        (generate_session_id(), true)
    }
}

fn session_cookie(jar: CookieJar, sid: &str, is_new: bool) -> CookieJar {
    if is_new {
        jar.add(Cookie::build(("sid", sid.to_string())).path("/"))
    } else {
        jar
    }
}

fn compile_source(source: &str) -> (Vec<OutputSection>, HashMap<usize, ModelSnapshot>) {
    let program = match dsl_parser::parse(source) {
        Ok(p) => p,
        Err(errors) => {
            let msg = errors
                .iter()
                .map(|e| format!("{}: {}", e.position, e.message))
                .collect::<Vec<_>>()
                .join("\n");
            return (
                vec![OutputSection::Text {
                    content: format!("Parse errors:\n{}", msg),
                    verbose: false,
                }],
                HashMap::new(),
            );
        }
    };

    match eval_to_sections(&program) {
        Ok((sections, snapshots)) => (sections, snapshots),
        Err(e) => (
            vec![OutputSection::Text {
                content: format!("Evaluation error: {}", e),
                verbose: false,
            }],
            HashMap::new(),
        ),
    }
}

#[derive(Clone)]
struct AppState {
    sessions: Sessions,
}

async fn get_output(
    State(state): State<AppState>,
    jar: CookieJar,
) -> impl IntoResponse {
    let (sid, is_new) = get_or_create_session_id(&jar);
    let sessions = state.sessions.read().await;
    let sections = sessions
        .get(&sid)
        .map(|s| s.sections.clone())
        .unwrap_or_default();
    (session_cookie(jar, &sid, is_new), Json(sections))
}

#[derive(Deserialize)]
struct EvalRequest {
    code: String,
}

async fn post_eval(
    State(state): State<AppState>,
    jar: CookieJar,
    Json(body): Json<EvalRequest>,
) -> impl IntoResponse {
    let (sid, is_new) = get_or_create_session_id(&jar);
    let (new_sections, new_snapshots) = compile_source(&body.code);
    let mut sessions = state.sessions.write().await;
    let session = sessions.entry(sid.clone()).or_insert_with(Session::new);
    session.sections = new_sections.clone();
    session.model_snapshots = new_snapshots;
    session.last_active = Instant::now();
    (session_cookie(jar, &sid, is_new), Json(new_sections))
}

async fn post_model(
    State(state): State<AppState>,
    jar: CookieJar,
    Path(model_id): Path<usize>,
    Json(config): Json<RuntimeConfig>,
) -> Result<impl IntoResponse, StatusCode> {
    let (sid, is_new) = get_or_create_session_id(&jar);
    tracing::info!("POST /model/{} session={} config: {:?}", model_id, sid, config);
    let sessions = state.sessions.read().await;
    let session = sessions.get(&sid).ok_or(StatusCode::NOT_FOUND)?;
    let snapshot = session.model_snapshots.get(&model_id).ok_or_else(|| {
        tracing::error!("model {} not found for session {}", model_id, sid);
        StatusCode::NOT_FOUND
    })?;
    let (nodes, variables, controls, meshes) =
        pointer_mk14::output::resolve_with_config(snapshot, &config).map_err(|e| {
            tracing::error!("resolve_with_config failed: {}", e);
            StatusCode::INTERNAL_SERVER_ERROR
        })?;
    tracing::info!("POST /model/{} -> {} nodes", model_id, nodes.len());
    Ok((
        session_cookie(jar, &sid, is_new),
        Json(json!({ "nodes": nodes, "variables": variables, "controls": controls, "meshes": meshes })),
    ))
}

async fn get_examples() -> Result<impl IntoResponse, StatusCode> {
    let entries = std::fs::read_dir("examples").map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;
    let mut examples = Vec::new();
    for entry in entries {
        let entry = entry.map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;
        let path = entry.path();
        if path.extension().and_then(|e| e.to_str()) != Some("dek") {
            continue;
        }
        let filename = path
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or_default()
            .to_string();
        let content = std::fs::read_to_string(&path).map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;
        let name = content
            .lines()
            .next()
            .and_then(|line| line.strip_prefix("// "))
            .unwrap_or(&filename)
            .to_string();
        examples.push(json!({ "name": name, "file": filename }));
    }
    examples.sort_by(|a, b| {
        a["file"].as_str().unwrap_or("").cmp(b["file"].as_str().unwrap_or(""))
    });
    Ok(Json(examples))
}

async fn get_example_file(Path(filename): Path<String>) -> Result<impl IntoResponse, StatusCode> {
    if filename.contains("..") || filename.contains('/') || filename.contains('\\') {
        return Err(StatusCode::BAD_REQUEST);
    }
    let path = std::path::Path::new("examples").join(&filename);
    let content = std::fs::read_to_string(&path).map_err(|_| StatusCode::NOT_FOUND)?;
    // Skip the first line (// Name comment)
    let body = content
        .lines()
        .skip(1)
        .collect::<Vec<_>>()
        .join("\n");
    Ok(body)
}

const SESSION_TTL_SECS: u64 = 3600; // 1 hour

async fn cleanup_sessions(sessions: Sessions) {
    loop {
        tokio::time::sleep(std::time::Duration::from_secs(300)).await;
        let mut map = sessions.write().await;
        let before = map.len();
        map.retain(|_, s| s.last_active.elapsed().as_secs() < SESSION_TTL_SECS);
        let removed = before - map.len();
        if removed > 0 {
            tracing::info!("Cleaned up {} expired sessions, {} remaining", removed, map.len());
        }
    }
}

#[tokio::main]
async fn main() {
    tracing_subscriber::fmt::init();

    let sessions: Sessions = Arc::new(RwLock::new(HashMap::new()));

    let state = AppState {
        sessions: sessions.clone(),
    };

    tokio::spawn(cleanup_sessions(sessions));

    let app = Router::new()
        .route("/output", get(get_output))
        .route("/eval", post(post_eval))
        .route("/model/:id", post(post_model))
        .route("/examples", get(get_examples))
        .route("/examples/:filename", get(get_example_file))
        .layer(CorsLayer::permissive())
        .with_state(state)
        .fallback_service(ServeDir::new("static"));

    let port = std::env::var("PORT").unwrap_or_else(|_| "2014".to_string());
    let listener = tokio::net::TcpListener::bind(format!("0.0.0.0:{}", port))
        .await
        .expect("Failed to bind");

    tracing::info!("Server listening on http://localhost:{}", port);
    axum::serve(listener, app).await.unwrap();
}
