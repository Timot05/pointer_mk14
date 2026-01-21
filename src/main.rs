use axum::{
    http::StatusCode,
    response::IntoResponse,
    routing::{get, post},
    Json, Router,
};
use serde_json::Value as JsonValue;
use std::fs;

use pointer_mk14::dsl_parser;
use pointer_mk14::evaluator::eval_to_unsolved;
use pointer_mk14::gradient_solver::solve_system;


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

async fn compiled_model() -> impl IntoResponse {
    let file_path = "example.dek";
    
    match load_and_solve_file(file_path) {
        Ok(solved_system) => {
            match serde_json::to_string_pretty(&solved_system) {
                Ok(json) => Json(json).into_response(),
                Err(e) => (StatusCode::INTERNAL_SERVER_ERROR, format!("Serialization error: {}", e)).into_response(),
            }
        }
        Err(e) => (StatusCode::INTERNAL_SERVER_ERROR, format!("Error: {}", e)).into_response(),
    }
}

async fn runtime_inputs() -> impl IntoResponse {
    (StatusCode::NOT_IMPLEMENTED, "runtime_inputs not implemented")
}

async fn loadtime_inputs() -> impl IntoResponse {
    (StatusCode::NOT_IMPLEMENTED, "loadtime_inputs not implemented")
}

async fn runtime_model(Json(_payload): Json<JsonValue>) -> impl IntoResponse {
    (StatusCode::NOT_IMPLEMENTED, "runtime_model not implemented")
}

async fn loadtime_model(Json(_payload): Json<JsonValue>) -> impl IntoResponse {
    (StatusCode::NOT_IMPLEMENTED, "loadtime_model not implemented")
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let app = Router::new()
        .route("/compiled_model", get(compiled_model))
        .route("/runtime_inputs", get(runtime_inputs))
        .route("/loadtime_inputs", get(loadtime_inputs))
        .route("/runtime_model", post(runtime_model))
        .route("/loadtime_model", post(loadtime_model));

    let addr = "0.0.0.0:2014";
    println!("Server listening on http://{addr}");
    let listener = tokio::net::TcpListener::bind(addr).await?;
    axum::serve(listener, app).await?;

    Ok(())
}
