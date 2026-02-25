use std::collections::HashMap;
use std::sync::Arc;
use std::time::Instant;

use axum::{
    extract::State,
    response::{IntoResponse, Json},
    routing::{get, post},
    Router,
};
use axum_extra::extract::cookie::{Cookie, CookieJar};
use rand::Rng;
use serde::Deserialize;
use tokio::sync::RwLock;
use tower_http::cors::CorsLayer;
use tower_http::services::{ServeDir, ServeFile};

use pointer_mk14::dsl_parser;
use pointer_mk14::evaluator::eval_to_sections;
use pointer_mk14::output::OutputSection;

struct Session {
    sections: Vec<OutputSection>,
    last_active: Instant,
}

impl Session {
    fn new() -> Self {
        Self {
            sections: Vec::new(),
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

fn compile_source(source: &str) -> Vec<OutputSection> {
    let program = match dsl_parser::parse(source) {
        Ok(p) => p,
        Err(errors) => {
            let msg = errors
                .iter()
                .map(|e| format!("{}: {}", e.position, e.message))
                .collect::<Vec<_>>()
                .join("\n");
            return vec![OutputSection::Text {
                content: format!("Parse errors:\n{}", msg),
                verbose: false,
            }];
        }
    };

    match eval_to_sections(&program) {
        Ok(sections) => sections,
        Err(e) => vec![OutputSection::Text {
            content: format!("Evaluation error: {}", e),
            verbose: false,
        }],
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
    let new_sections = compile_source(&body.code);
    let mut sessions = state.sessions.write().await;
    let session = sessions.entry(sid.clone()).or_insert_with(Session::new);
    session.sections = new_sections.clone();
    session.last_active = Instant::now();
    (session_cookie(jar, &sid, is_new), Json(new_sections))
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
        .layer(CorsLayer::permissive())
        .with_state(state)
        .fallback_service(ServeDir::new("static").fallback(ServeFile::new("static/index.html")));

    let port = std::env::var("PORT").unwrap_or_else(|_| "2014".to_string());
    let listener = tokio::net::TcpListener::bind(format!("0.0.0.0:{}", port))
        .await
        .expect("Failed to bind");

    tracing::info!("Server listening on http://localhost:{}", port);
    axum::serve(listener, app).await.unwrap();
}
