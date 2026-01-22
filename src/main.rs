use axum::{
    extract::State,
    http::StatusCode,
    response::IntoResponse,
    routing::{get, post},
    Json, Router,
};
use serde_json::Value as JsonValue;
use std::fs;
use std::sync::Arc;
use tower_http::cors::CorsLayer;

use pointer_mk14::dsl_parser;
use pointer_mk14::evaluator::eval_to_unsolved;
use pointer_mk14::gradient_solver::solve_system;
use pointer_mk14::model::{System, Solved};
use pointer_mk14::model_exporter::export_model;
use pointer_mk14::runtime::{RuntimeConfig, prepare_runtime_solve};

/// Shared application state containing the compiled system
struct AppState {
    system: System<Solved>,
}


fn load_and_solve_file(
    file_path: &str,
) -> anyhow::Result<pointer_mk14::model::System<pointer_mk14::model::Solved>> {
    println!("Loading and solving file: {}", file_path);
    
    // Produce a string from the file
    let dsl_program = fs::read_to_string(file_path)
        .map_err(|e| anyhow::anyhow!("Failed to read file {}: {}", file_path, e))?;
    
    // Parse the string into an AST
    let program = dsl_parser::parse(&dsl_program)
        .map_err(|errors| {
            anyhow::anyhow!(
                "Parse errors: {}",
                errors.iter()
                    .map(|e| format!("{}: {}", e.position, e.message))
                    .collect::<Vec<_>>()
                    .join(", ")
            )
        })?;
    
    // Evaluate the AST to produce the initial unsolved model
    let system = eval_to_unsolved(&program)
        .map_err(|e| anyhow::anyhow!("Evaluation error: {}", e))?;
    
    // Solve the unsolved model to produce the solved model
    let solved_system = solve_system(&system, None, None, None)
        .map_err(|e| anyhow::anyhow!("Solver error: {}", e))?;
    
    Ok(solved_system)
}

async fn compiled_model(State(state): State<Arc<AppState>>) -> impl IntoResponse {
    let exported = export_model(&state.system);
    match serde_json::to_value(&exported) {
        Ok(json) => Json(json).into_response(),
        Err(e) => (StatusCode::INTERNAL_SERVER_ERROR, format!("Serialization error: {}", e)).into_response(),
    }
}

/// Returns the list of all named variables (runtime inputs)
async fn runtime_inputs(State(state): State<Arc<AppState>>) -> Json<Vec<String>> {
    let var_names: Vec<String> = state.system.var_names.values().cloned().collect();
    Json(var_names)
}

/// Returns the list of all named nodes (loadtime inputs)
async fn loadtime_inputs(State(state): State<Arc<AppState>>) -> Json<Vec<String>> {
    let node_names: Vec<String> = state.system.node_names.values().cloned().collect();
    Json(node_names)
}

async fn runtime_model(
    State(state): State<Arc<AppState>>,
    Json(config): Json<RuntimeConfig>,
) -> impl IntoResponse {
    // Prepare the unsolved system with the runtime config applied
    let unsolved = match prepare_runtime_solve(&state.system, &config) {
        Ok(sys) => sys,
        Err(e) => return (StatusCode::BAD_REQUEST, format!("Runtime config error: {}", e)).into_response(),
    };

    // Solve the system
    let solved = match solve_system(&unsolved, None, None, None) {
        Ok(sys) => sys,
        Err(e) => return (StatusCode::INTERNAL_SERVER_ERROR, format!("Solver error: {}", e)).into_response(),
    };

    // Export and return as JSON
    let exported = export_model(&solved);
    match serde_json::to_value(&exported) {
        Ok(json) => Json(json).into_response(),
        Err(e) => (StatusCode::INTERNAL_SERVER_ERROR, format!("Serialization error: {}", e)).into_response(),
    }
}

async fn loadtime_model(Json(_payload): Json<JsonValue>) -> impl IntoResponse {
    (StatusCode::NOT_IMPLEMENTED, "loadtime_model not implemented")
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let file_path = "example.dek";

    // Load and solve the system at startup
    println!("Loading system from {}...", file_path);
    let system = load_and_solve_file(file_path)?;
    println!("System loaded: {} nodes, {} variables",
        system.nodes.len(),
        system.var_names.len());
    println!("Named nodes: {:?}", system.node_names.values().collect::<Vec<_>>());
    println!("Named variables: {:?}", system.var_names.values().collect::<Vec<_>>());

    let state = Arc::new(AppState { system });

    let app = Router::new()
        .route("/compiled_model", get(compiled_model))
        .route("/runtime_inputs", get(runtime_inputs))
        .route("/loadtime_inputs", get(loadtime_inputs))
        .route("/runtime_model", post(runtime_model))
        .route("/loadtime_model", post(loadtime_model))
        .with_state(state)
        .layer(CorsLayer::permissive());

    let addr = "0.0.0.0:2014";
    println!("Server listening on http://{addr}");
    let listener = tokio::net::TcpListener::bind(addr).await?;
    axum::serve(listener, app).await?;

    Ok(())
}
