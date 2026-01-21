use axum::{
    http::StatusCode,
    response::IntoResponse,
    routing::{get, post},
    Json, Router,
};
use serde_json::Value as JsonValue;

async fn compiled_model() -> impl IntoResponse {
    (StatusCode::NOT_IMPLEMENTED, "compiled_model not implemented")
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
