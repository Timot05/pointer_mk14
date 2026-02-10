use std::collections::HashMap;
use std::sync::Arc;

use axum::{
    extract::{Path, State},
    http::StatusCode,
    response::{
        sse::{Event, KeepAlive, Sse},
        Json,
    },
    routing::{get, post},
    Router,
};
use serde::Deserialize;
use serde_json::json;
use tokio::sync::{broadcast, RwLock};
use tokio_stream::wrappers::BroadcastStream;
use tokio_stream::StreamExt;
use tower_http::cors::CorsLayer;

use pointer_mk14::dsl_parser;
use pointer_mk14::evaluator::eval_to_sections;
use pointer_mk14::output::{ModelSnapshot, OutputSection, RuntimeConfig};

type Sections = Arc<RwLock<Vec<OutputSection>>>;
type ModelSnapshots = Arc<RwLock<HashMap<usize, ModelSnapshot>>>;

fn compile_source(source: &str, sliders: &HashMap<String, f64>) -> (Vec<OutputSection>, HashMap<usize, ModelSnapshot>) {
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
                }],
                HashMap::new(),
            );
        }
    };

    match eval_to_sections(&program, sliders) {
        Ok((sections, snapshots)) => (sections, snapshots),
        Err(e) => (
            vec![OutputSection::Text {
                content: format!("Evaluation error: {}", e),
            }],
            HashMap::new(),
        ),
    }
}

#[derive(Clone)]
struct AppState {
    sections: Sections,
    model_snapshots: ModelSnapshots,
    tx: broadcast::Sender<()>,
    dek_path: String,
}

async fn get_output(State(state): State<AppState>) -> Json<Vec<OutputSection>> {
    let sections = state.sections.read().await;
    Json(sections.clone())
}

#[derive(Deserialize)]
struct EvalRequest {
    code: String,
    #[serde(default)]
    sliders: HashMap<String, f64>,
}

async fn post_eval(
    State(state): State<AppState>,
    Json(body): Json<EvalRequest>,
) -> Json<Vec<OutputSection>> {
    let (new_sections, new_snapshots) = compile_source(&body.code, &body.sliders);
    let mut s = state.sections.write().await;
    *s = new_sections.clone();
    let mut snaps = state.model_snapshots.write().await;
    *snaps = new_snapshots;
    let _ = state.tx.send(());
    Json(new_sections)
}

async fn post_model(
    State(state): State<AppState>,
    Path(model_id): Path<usize>,
    Json(config): Json<RuntimeConfig>,
) -> Result<Json<serde_json::Value>, StatusCode> {
    tracing::info!("POST /model/{} config: {:?}", model_id, config);
    let snaps = state.model_snapshots.read().await;
    let snapshot = snaps.get(&model_id).ok_or_else(|| {
        tracing::error!("model {} not found, available: {:?}", model_id, snaps.keys().collect::<Vec<_>>());
        StatusCode::NOT_FOUND
    })?;
    let (nodes, variables) =
        pointer_mk14::output::resolve_with_config(snapshot, &config).map_err(|e| {
            tracing::error!("resolve_with_config failed: {}", e);
            StatusCode::INTERNAL_SERVER_ERROR
        })?;
    tracing::info!("POST /model/{} -> {} nodes", model_id, nodes.len());
    Ok(Json(json!({ "nodes": nodes, "variables": variables })))
}

async fn get_source(State(state): State<AppState>) -> String {
    std::fs::read_to_string(&state.dek_path).unwrap_or_default()
}

async fn get_updates(
    State(state): State<AppState>,
) -> Sse<impl tokio_stream::Stream<Item = Result<Event, std::convert::Infallible>>> {
    let rx = state.tx.subscribe();
    let stream = BroadcastStream::new(rx).map(|_| Ok(Event::default().data("update")));
    Sse::new(stream).keep_alive(KeepAlive::default())
}

#[tokio::main]
async fn main() {
    tracing_subscriber::fmt::init();

    let dek_path = "example.dek";

    let sections: Sections = Arc::new(RwLock::new(Vec::new()));
    let model_snapshots: ModelSnapshots = Arc::new(RwLock::new(HashMap::new()));
    let (tx, _) = broadcast::channel::<()>(16);

    let state = AppState {
        sections: sections.clone(),
        model_snapshots: model_snapshots.clone(),
        tx: tx.clone(),
        dek_path: dek_path.to_string(),
    };

    let app = Router::new()
        .route("/output", get(get_output))
        .route("/source", get(get_source))
        .route("/eval", post(post_eval))
        .route("/updates", get(get_updates))
        .route("/model/:id", post(post_model))
        .layer(CorsLayer::permissive())
        .with_state(state);

    let listener = tokio::net::TcpListener::bind("0.0.0.0:2014")
        .await
        .expect("Failed to bind to port 2014");

    tracing::info!("Server listening on http://localhost:2014");
    axum::serve(listener, app).await.unwrap();
}
