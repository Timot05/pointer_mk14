use std::collections::HashMap;
use std::sync::Arc;

use axum::{
    extract::{Path, State},
    http::StatusCode,
    response::Json,
    routing::{get, post},
    Router,
};
use serde::Deserialize;
use serde_json::json;
use tokio::sync::RwLock;
use tower_http::cors::CorsLayer;
use tower_http::services::ServeDir;

use pointer_mk14::dsl_parser;
use pointer_mk14::evaluator::eval_to_sections;
use pointer_mk14::output::{ModelSnapshot, OutputSection, RuntimeConfig};

type Sections = Arc<RwLock<Vec<OutputSection>>>;
type ModelSnapshots = Arc<RwLock<HashMap<usize, ModelSnapshot>>>;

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
            }],
            HashMap::new(),
        ),
    }
}

#[derive(Clone)]
struct AppState {
    sections: Sections,
    model_snapshots: ModelSnapshots,
}

async fn get_output(State(state): State<AppState>) -> Json<Vec<OutputSection>> {
    let sections = state.sections.read().await;
    Json(sections.clone())
}

#[derive(Deserialize)]
struct EvalRequest {
    code: String,
}

async fn post_eval(
    State(state): State<AppState>,
    Json(body): Json<EvalRequest>,
) -> Json<Vec<OutputSection>> {
    let (new_sections, new_snapshots) = compile_source(&body.code);
    let mut s = state.sections.write().await;
    *s = new_sections.clone();
    let mut snaps = state.model_snapshots.write().await;
    *snaps = new_snapshots;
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
    let (nodes, variables, controls) =
        pointer_mk14::output::resolve_with_config(snapshot, &config).map_err(|e| {
            tracing::error!("resolve_with_config failed: {}", e);
            StatusCode::INTERNAL_SERVER_ERROR
        })?;
    tracing::info!("POST /model/{} -> {} nodes", model_id, nodes.len());
    Ok(Json(json!({ "nodes": nodes, "variables": variables, "controls": controls })))
}

#[tokio::main]
async fn main() {
    tracing_subscriber::fmt::init();

    let sections: Sections = Arc::new(RwLock::new(Vec::new()));
    let model_snapshots: ModelSnapshots = Arc::new(RwLock::new(HashMap::new()));

    let state = AppState {
        sections: sections.clone(),
        model_snapshots: model_snapshots.clone(),
    };

    let app = Router::new()
        .route("/output", get(get_output))
        .route("/eval", post(post_eval))
        .route("/model/:id", post(post_model))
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
