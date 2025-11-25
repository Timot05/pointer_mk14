use axum::{
    Json, Router,
    routing::get,
};
use tower_http::cors::CorsLayer;
use crate::constraint::{SerializedPosition, solve_and_get_positions};

/// Create the router with a single endpoint
pub fn create_router() -> Router {
    Router::new()
        .route("/model/", get(get_model))
        .layer(CorsLayer::permissive())
}

/// Start the server
pub async fn start_server(
    port: u16,
) -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let app = create_router();

    let listener = tokio::net::TcpListener::bind(format!("0.0.0.0:{}", port)).await?;
    println!("Server running on http://localhost:{}", port);

    axum::serve(listener, app).await?;

    Ok(())
}

/// GET /model/ - Returns the solved five-bar linkage positions
async fn get_model() -> Json<Vec<SerializedPosition>> {
    // Solve the five-bar linkage and get the positions
    let positions = solve_and_get_positions()
        .unwrap_or_else(|e| {
            eprintln!("Error solving linkage: {}", e);
            Vec::new()
        });
    
    Json(positions)
}
