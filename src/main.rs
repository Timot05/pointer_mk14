use axum::{
    extract::State,
    http::StatusCode,
    response::IntoResponse,
    response::sse::{Event as SseEvent, Sse},
    routing::{get, post},
    Json, Router,
};
use notify::{Event as NotifyEvent, EventKind, RecommendedWatcher, RecursiveMode, Watcher};
use std::convert::Infallible;
use std::fs;
use std::sync::Arc;
use std::time::Duration;
use tokio::sync::{mpsc, RwLock};
use tokio::sync::broadcast;
use tokio_stream::{wrappers::BroadcastStream, StreamExt};
use tower_http::cors::CorsLayer;

use serde::{Deserialize, Serialize};

use pointer_mk14::dsl_parser;
use pointer_mk14::evaluator::eval_to_unsolved;
use pointer_mk14::gradient_solver::solve_system;
use pointer_mk14::model::{System, Solved};
use pointer_mk14::model_exporter::export_model;
use pointer_mk14::runtime::{RuntimeConfig, RuntimeReport, prepare_runtime_solve};
use pointer_mk14::loads::{compute_fixed_operation_forces, LoadConfig};

/// Shared application state containing the compiled system
struct AppState {
    system: System<Solved>,
    sse_tx: broadcast::Sender<String>,
    runtime_report: Option<RuntimeReport>,
    runtime_solved: Option<System<Solved>>,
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

async fn compiled_model(State(state): State<Arc<RwLock<AppState>>>) -> impl IntoResponse {
    let state = state.read().await;
    let exported = export_model(&state.system);
    match serde_json::to_value(&exported) {
        Ok(json) => Json(json).into_response(),
        Err(e) => (StatusCode::INTERNAL_SERVER_ERROR, format!("Serialization error: {}", e)).into_response(),
    }
}

/// Returns the list of all named variables (runtime inputs)
async fn runtime_inputs(State(state): State<Arc<RwLock<AppState>>>) -> Json<Vec<String>> {
    let state = state.read().await;
    let var_names: Vec<String> = state.system.var_names.values().cloned().collect();
    Json(var_names)
}

/// Returns the list of all named nodes (loadtime inputs)
async fn loadtime_inputs(State(state): State<Arc<RwLock<AppState>>>) -> Json<Vec<String>> {
    let state = state.read().await;
    let moving = match &state.runtime_report {
        Some(report) => report.moving_operations.iter().copied().collect::<std::collections::HashSet<_>>(),
        None => std::collections::HashSet::new(),
    };
    let node_names: Vec<String> = state
        .system
        .node_names
        .iter()
        .filter_map(|(node_id, name)| match &state.system.nodes[node_id.0] {
            pointer_mk14::model::Node::Operation { .. } => {
                if moving.contains(node_id) {
                    Some(name.clone())
                } else {
                    None
                }
            }
            pointer_mk14::model::Node::Position { .. } => None,
        })
        .collect();
    Json(node_names)
}

async fn runtime_model(
    State(state): State<Arc<RwLock<AppState>>>,
    Json(config): Json<RuntimeConfig>,
) -> impl IntoResponse {
    let system = {
        let state = state.read().await;
        state.system.clone()
    };
    // Prepare the unsolved system with the runtime config applied
    let (unsolved, report) = match prepare_runtime_solve(&system, &config) {
        Ok(result) => result,
        Err(e) => return (StatusCode::BAD_REQUEST, format!("Runtime config error: {}", e)).into_response(),
    };

    // Solve the system
    let solved = match solve_system(&unsolved, None, None, None) {
        Ok(sys) => sys,
        Err(e) => return (StatusCode::INTERNAL_SERVER_ERROR, format!("Solver error: {}", e)).into_response(),
    };

    {
        let mut state = state.write().await;
        state.runtime_report = Some(report.clone());
        state.runtime_solved = Some(solved.clone());
    }

    // Export and return as JSON
    let exported = export_model(&solved);
    match serde_json::to_value(&exported) {
        Ok(json) => Json(json).into_response(),
        Err(e) => (StatusCode::INTERNAL_SERVER_ERROR, format!("Serialization error: {}", e)).into_response(),
    }
}

async fn loadtime_model(
    State(state): State<Arc<RwLock<AppState>>>,
    Json(config): Json<LoadConfig>,
) -> impl IntoResponse {
    let state = state.read().await;
    let system = state.runtime_solved.as_ref().unwrap_or(&state.system);
    match compute_fixed_operation_forces(system, &config, state.runtime_report.as_ref()) {
        Ok(result) => Json(result).into_response(),
        Err(e) => (StatusCode::BAD_REQUEST, e).into_response(),
    }
}

async fn updates(
    State(state): State<Arc<RwLock<AppState>>>,
) -> Sse<impl tokio_stream::Stream<Item = Result<SseEvent, Infallible>>> {
    let rx = {
        let state = state.read().await;
        state.sse_tx.subscribe()
    };

    let stream = BroadcastStream::new(rx).filter_map(|msg| match msg {
        Ok(data) => Some(Ok(SseEvent::default().data(data))),
        Err(_) => None,
    });

    Sse::new(stream).keep_alive(
        axum::response::sse::KeepAlive::new()
            .interval(Duration::from_secs(15))
            .text("ping"),
    )
}

// -------------------------------------------------------------------------
// Experiment endpoint (temporary feature)
// -------------------------------------------------------------------------

#[derive(Deserialize)]
struct ExperimentConfig {
    /// First runtime variable name and its range [min, max]
    var1: (String, f64, f64),
    /// Optional second runtime variable name and its range [min, max]
    var2: Option<(String, f64, f64)>,
    /// Name of the output value from load resolving (e.g., "joint_name")
    output_name: String,
    /// Load config for computing forces
    load_config: LoadConfig,
}

#[derive(Serialize)]
struct ExperimentResult {
    /// For 1D: vec of (x, y) pairs. For 2D: vec of (x1, x2, y) triples.
    samples: Vec<Vec<f64>>,
    /// Labels for the columns
    labels: Vec<String>,
}

async fn run_experiment(
    State(state): State<Arc<RwLock<AppState>>>,
    Json(config): Json<ExperimentConfig>,
) -> impl IntoResponse {
    let system = {
        let state = state.read().await;
        state.system.clone()
    };

    let num_samples = 20;
    let mut samples = Vec::new();

    let (var1_name, var1_min, var1_max) = &config.var1;

    match &config.var2 {
        // 2D experiment: 10x10 grid
        Some((var2_name, var2_min, var2_max)) => {
            for i in 0..num_samples {
                let v1 = var1_min + (var1_max - var1_min) * (i as f64) / ((num_samples - 1) as f64);
                for j in 0..num_samples {
                    let v2 = var2_min + (var2_max - var2_min) * (j as f64) / ((num_samples - 1) as f64);

                    // Build runtime config: use vars_offset to set values (not free_vars)
                    let mut vars_offset = std::collections::HashMap::new();
                    vars_offset.insert(var1_name.clone(), v1);
                    vars_offset.insert(var2_name.clone(), v2);
                    let runtime_config = RuntimeConfig {
                        free_vars: vec![],  // Don't free them, just offset
                        vars_offset,
                    };

                    // Solve and compute loads
                    match run_single_sample(&system, &runtime_config, &config.load_config, &config.output_name) {
                        Ok(output_val) => samples.push(vec![v1, v2, output_val]),
                        Err(e) => return (StatusCode::INTERNAL_SERVER_ERROR, e).into_response(),
                    }
                }
            }

            let result = ExperimentResult {
                samples,
                labels: vec![var1_name.clone(), var2_name.clone(), config.output_name.clone()],
            };
            Json(result).into_response()
        }

        // 1D experiment: 10 samples
        None => {
            for i in 0..num_samples {
                let v1 = var1_min + (var1_max - var1_min) * (i as f64) / ((num_samples - 1) as f64);

                // Build runtime config: use vars_offset to set values (not free_vars)
                let mut vars_offset = std::collections::HashMap::new();
                vars_offset.insert(var1_name.clone(), v1);
                let runtime_config = RuntimeConfig {
                    free_vars: vec![],  // Don't free them, just offset
                    vars_offset,
                };

                // Solve and compute loads
                match run_single_sample(&system, &runtime_config, &config.load_config, &config.output_name) {
                    Ok(output_val) => samples.push(vec![v1, output_val]),
                    Err(e) => return (StatusCode::INTERNAL_SERVER_ERROR, e).into_response(),
                }
            }

            let result = ExperimentResult {
                samples,
                labels: vec![var1_name.clone(), config.output_name.clone()],
            };
            Json(result).into_response()
        }
    }
}

fn run_single_sample(
    system: &System<Solved>,
    runtime_config: &RuntimeConfig,
    load_config: &LoadConfig,
    output_name: &str,
) -> Result<f64, String> {
    // Prepare and solve with runtime config
    let (unsolved, report) = prepare_runtime_solve(system, runtime_config)
        .map_err(|e| format!("Runtime config error: {}", e))?;

    let solved = solve_system(&unsolved, None, None, None)
        .map_err(|e| format!("Solver error: {}", e))?;

    // Compute load forces
    let forces = compute_fixed_operation_forces(&solved, load_config, Some(&report))
        .map_err(|e| format!("Load computation error: {}", e))?;

    // Extract the requested output value
    let output_vec = forces
        .get(output_name)
        .ok_or_else(|| format!("Output '{}' not found in load results", output_name))?;

    // Return first component (for 1-DOF operations)
    output_vec
        .first()
        .copied()
        .ok_or_else(|| format!("Output '{}' has no values", output_name))
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let file_path = "example.dek";

    // Load and solve the system at startup
    println!("Loading system from {}...", file_path);
    let system = load_and_solve_file(&file_path)?;
    println!("System loaded: {} nodes, {} variables",
        system.nodes.len(),
        system.var_names.len());
    println!("Named nodes: {:?}", system.node_names.values().collect::<Vec<_>>());
    println!("Named variables: {:?}", system.var_names.values().collect::<Vec<_>>());

    // Also run runtime model with empty config so it's available at startup
    let default_runtime_config = RuntimeConfig {
        free_vars: vec![],
        vars_offset: std::collections::HashMap::new(),
    };
    let (runtime_report, runtime_solved) = match prepare_runtime_solve(&system, &default_runtime_config) {
        Ok((unsolved, report)) => {
            match solve_system(&unsolved, None, None, None) {
                Ok(solved) => (Some(report), Some(solved)),
                Err(e) => {
                    eprintln!("Initial runtime solve failed: {}", e);
                    (None, None)
                }
            }
        }
        Err(e) => {
            eprintln!("Initial runtime prepare failed: {}", e);
            (None, None)
        }
    };

    let (sse_tx, _sse_rx) = broadcast::channel(32);
    let state = Arc::new(RwLock::new(AppState {
        system,
        sse_tx: sse_tx.clone(),
        runtime_report,
        runtime_solved,
    }));

    let watch_state = Arc::clone(&state);
    let (tx, mut rx) = mpsc::unbounded_channel::<()>();
    let file_path_string = file_path.to_string();
    tokio::spawn(async move {
        let mut watcher: RecommendedWatcher =
            notify::recommended_watcher(move |result: Result<NotifyEvent, notify::Error>| {
            if let Ok(event) = result {
                if matches!(event.kind, EventKind::Modify(_)) {
                    let _ = tx.send(());
                }
            }
        })
            .expect("Failed to create watcher");

        watcher
            .watch(file_path_string.as_ref(), RecursiveMode::NonRecursive)
            .expect("Failed to watch file");

        while let Some(()) = rx.recv().await {
            match load_and_solve_file(&file_path_string) {
                Ok(new_system) => {
                    // Also run runtime model with empty config so it's available
                    let default_runtime_config = RuntimeConfig {
                        free_vars: vec![],
                        vars_offset: std::collections::HashMap::new(),
                    };
                    let (runtime_report, runtime_solved) =
                        match prepare_runtime_solve(&new_system, &default_runtime_config) {
                            Ok((unsolved, report)) => {
                                match solve_system(&unsolved, None, None, None) {
                                    Ok(solved) => (Some(report), Some(solved)),
                                    Err(e) => {
                                        eprintln!("Runtime solve failed: {}", e);
                                        (None, None)
                                    }
                                }
                            }
                            Err(e) => {
                                eprintln!("Runtime prepare failed: {}", e);
                                (None, None)
                            }
                        };

                    let mut state_guard = watch_state.write().await;
                    state_guard.system = new_system;
                    state_guard.runtime_report = runtime_report;
                    state_guard.runtime_solved = runtime_solved;
                    let _ = state_guard.sse_tx.send("update".to_string());
                    println!("Reloaded {}", file_path_string);
                }
                Err(e) => {
                    eprintln!("Failed to reload {}: {}", file_path_string, e);
                }
            }
        }
    });

    let app = Router::new()
        .route("/compiled_model", get(compiled_model))
        .route("/runtime_inputs", get(runtime_inputs))
        .route("/loadtime_inputs", get(loadtime_inputs))
        .route("/runtime_model", post(runtime_model))
        .route("/loadtime_model", post(loadtime_model))
        .route("/experiment", post(run_experiment))
        .route("/updates", get(updates))
        .with_state(state)
        .layer(CorsLayer::permissive());

    let addr = "0.0.0.0:2014";
    println!("Server listening on http://{addr}");
    let listener = tokio::net::TcpListener::bind(addr).await?;
    axum::serve(listener, app).await?;

    Ok(())
}
