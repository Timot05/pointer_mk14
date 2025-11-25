#![allow(dead_code)]
use axum::{
    Json, Router,
    extract::State,
    http::StatusCode,
    response::sse::{Event, KeepAlive, Sse},
    routing::{get, post},
};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::convert::Infallible;
use std::sync::Arc;
use tokio::sync::RwLock;
use tokio::sync::{broadcast, mpsc};
use tokio_stream::wrappers::ReceiverStream;
use tower_http::cors::CorsLayer;

use crate::dual::Dual;
use crate::gradient_solver::{
    SolverRun, build_pairs_from_loop_group, generate_starting_positions, solve_loop_group_native,
};
use crate::model::*;
use crate::quaternion::Quaternion;
use crate::rigid_transform::RigidTransform;
use crate::translation::Translation;

const DEFAULT_TRANSLATION_SWEEP_RANGE: f64 = 1.0;
const SOLUTION_COMPARISON_DELTA: f64 = 1e-3;

/// Normalize a 3D vector (x, y, z). Returns the normalized vector.
/// If the vector is zero or near-zero, returns a default unit vector [1, 0, 0].
fn normalize_vector(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let norm_sq = x * x + y * y + z * z;
    if norm_sq < 1e-10 {
        // Zero or near-zero vector, return default direction
        (1.0, 0.0, 0.0)
    } else {
        let norm = norm_sq.sqrt();
        (x / norm, y / norm, z / norm)
    }
}

// JSON serialization types similar to your F# server
#[derive(Serialize, Deserialize, Debug)]
#[serde(rename_all = "camelCase")]
pub struct SerializedTransform {
    pub pos: Vec<f32>,
    pub quat: Vec<f32>,
}

#[derive(Serialize, Deserialize, Debug)]
#[serde(rename_all = "camelCase")]
pub struct SerializedPos {
    #[serde(rename = "_type")]
    pub _type: String,
    pub id: String,
    pub prev_id: String,
    pub tag: String,
    pub transform: SerializedTransform,
    pub prev_transform: SerializedTransform,
    pub page: String,
    pub pos_type: String,
    pub force: Vec<f32>,
    pub torque: Vec<f32>,
}

#[derive(Serialize, Deserialize, Debug)]
#[serde(rename_all = "camelCase")]
pub struct SerializedValue {
    pub id: String,
    pub value: Option<f64>,
    pub value_type: String,
    pub runtime_kind: String,
}

#[derive(Serialize, Debug)]
#[serde(rename_all = "camelCase")]
pub struct ErrorResponse {
    pub status: String,
    pub message: String,
    pub error_type: String,
}

#[derive(Serialize, Deserialize, Debug)]
#[serde(rename_all = "camelCase")]
pub struct ModelResponse {
    pub pos_elements: Vec<SerializedPos>,
    pub runtime_values: Vec<SerializedValue>,
}

#[derive(Serialize, Deserialize, Debug, Default)]
#[serde(transparent)]
pub struct RuntimeValueRequestStore(pub HashMap<ValueTag, f64>);

#[derive(Serialize, Deserialize, Debug, Default)]
pub struct RuntimeConfigByIdRequestStore(pub HashMap<ValueId, f64>);

#[derive(Serialize, Deserialize, Debug)]
pub struct RuntimeSolvedValue {
    pub value: f64,
    pub status: String,
}

#[derive(Deserialize, Debug)]
#[serde(rename_all = "camelCase")]
pub struct RuntimeConfigRequest {
    pub values: HashMap<ValueTag, f64>,
    #[serde(default)]
    pub sweep_tags: Vec<ValueTag>,
}

#[derive(Serialize, Debug)]
#[serde(rename_all = "camelCase")]
struct RuntimeConfigSolution {
    run_count: usize,
    values: HashMap<ValueId, RuntimeSolvedValue>,
}

#[derive(Serialize, Debug)]
#[serde(rename_all = "camelCase")]
struct RuntimeConfigSummary {
    total_runs: usize,
    unique_result_count: usize,
    solutions: Vec<RuntimeConfigSolution>,
}

#[derive(Deserialize, Debug)]
#[serde(rename_all = "camelCase")]
struct SingularityRequest {
    tags: Vec<ValueTag>,
}

#[derive(Serialize, Debug)]
#[serde(rename_all = "camelCase")]
struct SingularityResponse {
    is_near_singularity: bool,
}

// Application state
#[derive(Clone)]
pub struct AppState {
    pub model: Arc<RwLock<Model>>,
    pub compiled_model: Arc<RwLock<CompiledModel>>,
    pub updates_tx: broadcast::Sender<String>,
}

impl AppState {
    pub async fn new(model: Arc<RwLock<Model>>) -> Self {
        let (tx, _rx) = broadcast::channel(100);
        let compiled_model = {
            let guard = model.read().await;
            guard.build_compiled_model().unwrap_or_else(|_| {
                // If compilation fails during initialization, create an empty compiled model
                // This should rarely happen, but we need to handle it
                CompiledModel {
                    compiled_values: HashMap::new(),
                    kinematic_loop_groups: Vec::new(),
                }
            })
        };
        Self {
            model,
            compiled_model: Arc::new(RwLock::new(compiled_model)),
            updates_tx: tx,
        }
    }
}

// Helper function to compute transform from a position by following the chain from origin
fn compute_pos_transform(
    pos_id: &PositionId,
    model: &Model,
    compiled_model: &CompiledModel,
    overrides: Option<&HashMap<ValueId, RuntimeSolvedValue>>,
) -> RigidTransform {
    // Build the full chain from origin to this position
    let mut current_id = pos_id.clone();

    // Walk backwards to collect all positions in the chain
    let mut position_chain = Vec::new();
    loop {
        if let Some(pos) = model.positions.get(&current_id) {
            position_chain.push((current_id.clone(), pos));
            if let Some(prev_id) = &pos.prev {
                current_id = prev_id.clone();
            } else {
                break;
            }
        } else {
            break;
        }
    }

    // Reverse to get from origin to target
    position_chain.reverse();

    // Apply operations in forward order
    let mut tfm = RigidTransform::identity();
    for (_pos_id, pos) in position_chain {
        if let Some(op_id) = &pos.current {
            if let Some(op) = model.operations.get(op_id) {
                let value = match op {
                    Operation::Translation(t) => {
                        get_value_from_operation(&t.mag, model, compiled_model, overrides)
                    }
                    Operation::Rotation(r) => {
                        get_value_from_operation(&r.mag, model, compiled_model, overrides)
                    }
                };

                match op {
                    Operation::Translation(t) => {
                        let (nx, ny, nz) = normalize_vector(t.x, t.y, t.z);
                        let translation = Translation::make(
                            Dual::constant(nx * value),
                            Dual::constant(ny * value),
                            Dual::constant(nz * value),
                        );
                        let delta = RigidTransform::from_translation(translation);
                        tfm = tfm.compose(&delta);
                    }
                    Operation::Rotation(r) => {
                        let (nx, ny, nz) = normalize_vector(r.x, r.y, r.z);
                        let tangent = [
                            Dual::constant(nx * value),
                            Dual::constant(ny * value),
                            Dual::constant(nz * value),
                        ];
                        let rotation = Quaternion::exp(&tangent);
                        let delta = RigidTransform::from_rotation(rotation);
                        tfm = tfm.compose(&delta);
                    }
                }
            }
        }
    }

    tfm
}

// Helper to get value from operation magnitude, checking compiled_values first, then physical_values
fn get_value_from_operation(
    value_id: &ValueId,
    model: &Model,
    compiled_model: &CompiledModel,
    overrides: Option<&HashMap<ValueId, RuntimeSolvedValue>>,
) -> f64 {
    if let Some(store) = overrides {
        if let Some(runtime_value) = store.get(value_id) {
            return runtime_value.value;
        }
    }
    // Try compiled values first
    if let Some(compiled) = compiled_model.compiled_values.get(value_id) {
        match &compiled.value.0 {
            SolvedValueType::FixedValue(v) | SolvedValueType::ResolvedValue(v) | SolvedValueType::EstimatedValue(v) => return *v,
        }
    }

    // Fall back to physical values
    if let Some(physical) = model.physical_values.get(value_id) {
        match &physical.value.0 {
            PreCompilationValueType::Set(v) => return *v,
            PreCompilationValueType::UnknownRange(a, b) => return (a + b) / 2.0,
            PreCompilationValueType::FreeRange(a, b) => return (a + b) / 2.0,
            _ => 0.0,
        }
    } else {
        0.0
    }
}

// Helper function to convert a position to serialized format
fn serialize_pos(
    pos_id: &PositionId,
    pos: &Pos,
    model: &Model,
    compiled_model: &CompiledModel,
    overrides: Option<&HashMap<ValueId, RuntimeSolvedValue>>,
) -> SerializedPos {
    // Get the actual transform for this position
    let tfm = compute_pos_transform(pos_id, model, compiled_model, overrides);
    let transform = SerializedTransform {
        pos: vec![
            tfm.translation.x.value() as f32,
            tfm.translation.y.value() as f32,
            tfm.translation.z.value() as f32,
        ],
        quat: vec![
            tfm.rotation.w.value() as f32,
            tfm.rotation.x.value() as f32,
            tfm.rotation.y.value() as f32,
            tfm.rotation.z.value() as f32,
        ],
    };

    let prev_transform = if let Some(prev_id) = &pos.prev {
        let prev_tfm = compute_pos_transform(prev_id, model, compiled_model, overrides);
        SerializedTransform {
            pos: vec![
                prev_tfm.translation.x.value() as f32,
                prev_tfm.translation.y.value() as f32,
                prev_tfm.translation.z.value() as f32,
            ],
            quat: vec![
                prev_tfm.rotation.w.value() as f32,
                prev_tfm.rotation.x.value() as f32,
                prev_tfm.rotation.y.value() as f32,
                prev_tfm.rotation.z.value() as f32,
            ],
        }
    } else {
        SerializedTransform {
            pos: vec![0.0, 0.0, 0.0],
            quat: vec![1.0, 0.0, 0.0, 0.0],
        }
    };

    // Determine pos_type from operations
    let pos_type = if pos.current.is_none() {
        "identity".to_string()
    } else if let Some(op_id) = &pos.current {
        if let Some(op) = model.operations.get(op_id) {
            match op {
                Operation::Translation(t) => {
                    if t.x.abs() > 0.9 {
                        "translate_tx".to_string()
                    } else if t.y.abs() > 0.9 {
                        "translate_ty".to_string()
                    } else {
                        "translate_tz".to_string()
                    }
                }
                Operation::Rotation(r) => {
                    if r.x.abs() > 0.9 {
                        "rotate_rx".to_string()
                    } else if r.y.abs() > 0.9 {
                        "rotate_ry".to_string()
                    } else {
                        "rotate_rz".to_string()
                    }
                }
            }
        } else {
            "unknown".to_string()
        }
    } else {
        "unknown".to_string()
    };

    SerializedPos {
        _type: "pos".to_string(),
        id: pos_id.clone(),
        prev_id: pos.prev.clone().unwrap_or_default(),
        tag: if pos_id == "origin" {
            "origin".to_string()
        } else {
            format!("pos {}", pos_id)
        },
        transform,
        prev_transform,
        page: "".to_string(),
        pos_type,
        force: vec![0.0, 0.0, 0.0, 0.0],
        torque: vec![0.0, 0.0, 0.0],
    }
}

// Helper function to serialize values
fn serialize_value(
    value_id: &ValueId,
    model: &Model,
    compiled_model: &CompiledModel,
) -> SerializedValue {
    let (value, value_type, runtime_kind) =
        if let Some(compiled) = compiled_model.compiled_values.get(value_id) {
            let solved_value = match &compiled.value.0 {
                SolvedValueType::FixedValue(v) | SolvedValueType::ResolvedValue(v) | SolvedValueType::EstimatedValue(v) => Some(*v),
            };
            let rt_kind = match &compiled.value.1 {
                RuntimeValueType::Set(v) => format!("set_{}", v),
                RuntimeValueType::FreeRange(a, b) => format!("range_{}_{}", a, b),
                RuntimeValueType::FreeValue => "free".to_string(),
            };
            (solved_value, "untyped".to_string(), rt_kind)
        } else if let Some(physical) = model.physical_values.get(value_id) {
            let value = match &physical.value.0 {
                PreCompilationValueType::Set(v) => Some(*v),
                PreCompilationValueType::UnknownRange(a, b) => Some((a + b) / 2.0),
                PreCompilationValueType::FreeRange(a, b) => Some((a + b) / 2.0),
                _ => None,
            };
            let rt_kind = match &physical.value.1 {
                RuntimeValueType::Set(v) => format!("set_{}", v),
                RuntimeValueType::FreeRange(a, b) => format!("range_{}_{}", a, b),
                RuntimeValueType::FreeValue => "free".to_string(),
            };
            (value, "untyped".to_string(), rt_kind)
        } else {
            (None, "untyped".to_string(), "unknown".to_string())
        };

    SerializedValue {
        id: value_id.clone(),
        value,
        value_type,
        runtime_kind,
    }
}

fn build_model_response(
    model: &Model,
    compiled_model: &CompiledModel,
    overrides: Option<&HashMap<ValueId, RuntimeSolvedValue>>,
) -> ModelResponse {
    let pos_elements: Vec<SerializedPos> = model
        .positions
        .iter()
        .map(|(pos_id, pos)| serialize_pos(pos_id, pos, model, compiled_model, overrides))
        .collect();

    let mut runtime_values = Vec::new();
    for (value_id, compiled_value) in &compiled_model.compiled_values {
        let value = overrides
            .and_then(|ovr| ovr.get(value_id).map(|rv| rv.value))
            .or_else(|| match &compiled_value.value.0 {
                SolvedValueType::FixedValue(v) | SolvedValueType::ResolvedValue(v) | SolvedValueType::EstimatedValue(v) => Some(*v),
            });
        runtime_values.push(SerializedValue {
            id: value_id.clone(),
            value,
            value_type: "untyped".to_string(),
            runtime_kind: match &compiled_value.value.1 {
                RuntimeValueType::Set(v) => format!("set_{}", v),
                RuntimeValueType::FreeRange(a, b) => format!("range_{}_{}", a, b),
                RuntimeValueType::FreeValue => "free".to_string(),
            },
        });
    }

    ModelResponse {
        pos_elements,
        runtime_values,
    }
}

fn solutions_are_close(
    a: &HashMap<ValueId, RuntimeSolvedValue>,
    b: &HashMap<ValueId, RuntimeSolvedValue>,
    delta: f64,
) -> bool {
    if a.len() != b.len() {
        return false;
    }

    for (key, value_a) in a {
        if let Some(value_b) = b.get(key) {
            if (value_a.value - value_b.value).abs() > delta {
                return false;
            }
        } else {
            return false;
        }
    }

    true
}

fn upsert_unique_solution(
    unique_solutions: &mut Vec<(HashMap<ValueId, RuntimeSolvedValue>, usize)>,
    candidate: HashMap<ValueId, RuntimeSolvedValue>,
    delta: f64,
) {
    for (existing, run_count) in unique_solutions.iter_mut() {
        if solutions_are_close(existing, &candidate, delta) {
            *run_count += 1;
            return;
        }
    }
    unique_solutions.push((candidate, 1));
}

// TODO: do we need this function?
fn convert_store_to_runtime_values(
    store: &ExternalValueStore,
    index_to_value_id: &HashMap<usize, ValueId>,
    solve_mask: &[bool],
) -> HashMap<ValueId, RuntimeSolvedValue> {
    let mut solved_values: HashMap<ValueId, RuntimeSolvedValue> = HashMap::new();

    for (index_key, solution) in store {
        if let Ok(index) = index_key.parse::<usize>() {
            if let Some(value_id) = index_to_value_id.get(&index) {
                let numeric_value = match solution {
                    SolvedValueType::FixedValue(v) | SolvedValueType::ResolvedValue(v) | SolvedValueType::EstimatedValue(v) => *v,
                };

                let mut status = match solution {
                    SolvedValueType::FixedValue(_) => "fixed",
                    SolvedValueType::ResolvedValue(_) => "resolved",
                    SolvedValueType::EstimatedValue(_) => "estimated",
                }
                .to_string();

                if index < solve_mask.len() && !solve_mask[index] {
                    status = "fixed".to_string();
                }

                solved_values.insert(
                    value_id.clone(),
                    RuntimeSolvedValue {
                        value: numeric_value,
                        status,
                    },
                );
            }
        }
    }

    solved_values
}

// HTTP Handlers
async fn get_models(State(state): State<AppState>) -> Result<axum::response::Response, StatusCode> {
    let model = state.model.read().await;
    let compiled_model = state.compiled_model.read().await;
    let response = build_model_response(&model, &compiled_model, None);

    // Pretty print the JSON response
    match serde_json::to_string_pretty(&response) {
        Ok(json) => Ok(axum::response::Response::builder()
            .status(200)
            .header("content-type", "application/json")
            .body(json.into())
            .unwrap()),
        Err(_) => Err(StatusCode::INTERNAL_SERVER_ERROR),
    }
}

async fn health_check() -> axum::response::Response {
    let response = serde_json::json!({
        "status": "healthy",
        "message": "Pointer MK12 server is running"
    });

    match serde_json::to_string_pretty(&response) {
        Ok(json) => axum::response::Response::builder()
            .status(200)
            .header("content-type", "application/json")
            .body(json.into())
            .unwrap(),
        Err(_) => axum::response::Response::builder()
            .status(500)
            .body("Internal server error".into())
            .unwrap(),
    }
}

async fn post_model(
    State(state): State<AppState>,
    Json(model): Json<Model>,
) -> axum::response::Response {
    // Try to compile the model - if this fails, return an error
    let compiled_model = match model.build_compiled_model() {
        Ok(compiled) => compiled,
        Err(e) => {
            let error_response = ErrorResponse {
                status: "error".to_string(),
                message: format!("Model compilation failed: {}", e),
                error_type: "compilation_error".to_string(),
            };
            let json = match serde_json::to_string_pretty(&error_response) {
                Ok(json) => json,
                Err(_) => {
                    return axum::response::Response::builder()
                        .status(StatusCode::INTERNAL_SERVER_ERROR)
                        .body("Failed to serialize error response".into())
                        .unwrap();
                }
            };
            return axum::response::Response::builder()
                .status(StatusCode::BAD_REQUEST)
                .header("content-type", "application/json")
                .body(json.into())
                .unwrap();
        }
    };

    println!("Compiled model: {:?}", compiled_model);

    // Update both the model and compiled model in the shared state
    {
        let mut model_guard = state.model.write().await;
        *model_guard = model;
    }
    {
        let mut compiled_guard = state.compiled_model.write().await;
        *compiled_guard = compiled_model;
    }

    // Notify subscribers that the model has been updated
    let _ = state.updates_tx.send("model_updated".to_string());

    let response = serde_json::json!({
        "status": "success",
        "message": "Model deserialized and compiled successfully"
    });

    match serde_json::to_string_pretty(&response) {
        Ok(json) => axum::response::Response::builder()
            .status(200)
            .header("content-type", "application/json")
            .body(json.into())
            .unwrap(),
        Err(_) => axum::response::Response::builder()
            .status(StatusCode::INTERNAL_SERVER_ERROR)
            .body("Failed to serialize success response".into())
            .unwrap(),
    }
}

async fn post_simple_robot(
    State(state): State<AppState>,
) -> Result<axum::response::Response, StatusCode> {
    let mut model = Model::new();
    // model.define_simple_robot();
    model.define_5_bar_linkage();
    let compiled_model = model.build_compiled_model()
        .map_err(|e| {
            eprintln!("Failed to compile simple robot model: {}", e);
            StatusCode::INTERNAL_SERVER_ERROR
        })?;

    {
        let mut model_guard = state.model.write().await;
        *model_guard = model;
    }
    {
        let mut compiled_guard = state.compiled_model.write().await;
        *compiled_guard = compiled_model;
    }

    let _ = state.updates_tx.send("model_updated".to_string());

    let response = serde_json::json!({
        "status": "success",
        "message": "Simple robot model loaded"
    });

    match serde_json::to_string_pretty(&response) {
        Ok(json) => Ok(axum::response::Response::builder()
            .status(200)
            .header("content-type", "application/json")
            .body(json.into())
            .unwrap()),
        Err(_) => Err(StatusCode::INTERNAL_SERVER_ERROR),
    }
}

#[derive(Deserialize, Debug)]
#[serde(rename_all = "camelCase")]
pub struct RuntimeValueRequest {
    pub values: HashMap<ValueTag, f64>,
    #[serde(default)]
    pub starting_values: HashMap<ValueId, f64>,
}

async fn post_runtime(
    State(state): State<AppState>,
    Json(runtime_requests): Json<RuntimeValueRequest>,
) -> Result<axum::response::Response, StatusCode> {
    let RuntimeValueRequest {
        values: request_map,
        starting_values,
    } = runtime_requests;

    let model_guard = state.model.read().await;
    let compiled_guard = state.compiled_model.read().await;

    // TODO: can we make the two steps below into one?
    // Build tag-to-value_id mapping
    let tag_to_value_id: HashMap<ValueTag, ValueId> = compiled_guard
        .compiled_values
        .iter()
        .filter_map(|(value_id, compiled_value)| {
            compiled_value
                .tag
                .as_ref()
                .map(|tag| (tag.clone(), value_id.clone()))
        })
        .collect();

    // Fold over request_map to convert tags to value_ids
    let value_id_to_request: Result<HashMap<ValueId, f64>, StatusCode> = request_map
        .iter()
        .try_fold(HashMap::new(), |mut acc, (tag, value)| {
            let value_id = tag_to_value_id.get(tag).ok_or(StatusCode::BAD_REQUEST)?;
            acc.insert(value_id.clone(), *value);
            Ok(acc)
        });

    let value_id_to_request = value_id_to_request?;

    let mut solved_values: HashMap<ValueId, RuntimeSolvedValue> = HashMap::new();

    for loop_group in &compiled_guard.kinematic_loop_groups {
        let (mut initial_values, pairs, index_to_value_id) = build_pairs_from_loop_group(
            loop_group,
            &model_guard,
            SolverRun::Runtime,
            Some(&compiled_guard),
        )
        .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;

        let mut solve_mask = vec![true; initial_values.len()];
        let id_to_index: HashMap<ValueId, usize> = index_to_value_id
            .iter()
            .map(|(idx, value_id)| (value_id.clone(), *idx))
            .collect();

        for (value_id, seed_value) in &starting_values {
            if let Some(index) = id_to_index.get(value_id) {
                if *index < initial_values.len() {
                    initial_values[*index] = *seed_value;
                }
            }
        }
        for (index, value_id) in &index_to_value_id {
            if let Some(value) = value_id_to_request.get(value_id) {
                if *index < initial_values.len() {
                    initial_values[*index] = *value;
                    solve_mask[*index] = false;
                }
            }
        }

        let solve_store =
            solve_loop_group_native((initial_values, pairs), Some(solve_mask.clone()))
                .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;

        for (index, value_id) in index_to_value_id {
            let index_key = index.to_string();
            if let Some(solution) = solve_store.get(&index_key) {
                let numeric_value = match solution {
                    SolvedValueType::FixedValue(v) | SolvedValueType::ResolvedValue(v) | SolvedValueType::EstimatedValue(v) => *v,
                };

                let mut status = match solution {
                    SolvedValueType::FixedValue(_) => "fixed",
                    SolvedValueType::ResolvedValue(_) => "resolved",
                    SolvedValueType::EstimatedValue(_) => "estimated",
                }
                .to_string();

                if index < solve_mask.len() && !solve_mask[index] {
                    status = "fixed".to_string();
                }

                solved_values.insert(
                    value_id,
                    RuntimeSolvedValue {
                        value: numeric_value,
                        status,
                    },
                );
            }
        }
    }

    for (value_id, value) in &value_id_to_request {
        solved_values
            .entry(value_id.clone())
            .or_insert(RuntimeSolvedValue {
                value: *value,
                status: "fixed".to_string(),
            });
    }

    let response = build_model_response(&model_guard, &compiled_guard, Some(&solved_values));

    match serde_json::to_string_pretty(&response) {
        Ok(json) => Ok(axum::response::Response::builder()
            .status(200)
            .header("content-type", "application/json")
            .body(json.into())
            .unwrap()),
        Err(_) => Err(StatusCode::INTERNAL_SERVER_ERROR),
    }
}

async fn post_runtime_configs(
    State(state): State<AppState>,
    Json(runtime_requests): Json<RuntimeConfigRequest>,
) -> Result<axum::response::Response, StatusCode> {
    let RuntimeConfigRequest {
        values: request_map,
        sweep_tags,
    } = runtime_requests;

    let model_guard = state.model.read().await;
    let compiled_guard = state.compiled_model.read().await;

    // TODO: can we make the two steps below into one?
    // Build tag-to-value_id mapping
    let tag_to_value_id: HashMap<ValueTag, ValueId> = compiled_guard
        .compiled_values
        .iter()
        .filter_map(|(value_id, compiled_value)| {
            compiled_value
                .tag
                .as_ref()
                .map(|tag| (tag.clone(), value_id.clone()))
        })
        .collect();

    // Fold over request_map to convert tags to value_ids
    let value_id_to_request: Result<HashMap<ValueId, f64>, StatusCode> = request_map
        .iter()
        .try_fold(HashMap::new(), |mut acc, (tag, value)| {
            let value_id = tag_to_value_id.get(tag).ok_or(StatusCode::BAD_REQUEST)?;
            acc.insert(value_id.clone(), *value);
            Ok(acc)
        });

    let value_id_to_request = value_id_to_request?;

    if value_id_to_request.is_empty() {
        return Err(StatusCode::BAD_REQUEST);
    }

    // Currently limit to reasonable number of requests.
    if value_id_to_request.len() > 5 {
        return Err(StatusCode::BAD_REQUEST);
    }

    let request_tag_set: HashSet<ValueTag> = request_map.keys().cloned().collect();
    let mut seen_sweep_tags: HashSet<ValueTag> = HashSet::new();
    let mut sweep_value_ids: Vec<ValueId> = Vec::new();

    for tag in sweep_tags {
        if !seen_sweep_tags.insert(tag.clone()) {
            continue;
        }
        if request_tag_set.contains(&tag) {
            return Err(StatusCode::BAD_REQUEST);
        }
        let value_id = tag_to_value_id
            .get(&tag)
            .cloned()
            .ok_or(StatusCode::BAD_REQUEST)?;
        sweep_value_ids.push(value_id);
    }

    let mut unique_solutions: Vec<(HashMap<ValueId, RuntimeSolvedValue>, usize)> = Vec::new();
    let mut total_runs = 0usize;

    for loop_group in &compiled_guard.kinematic_loop_groups {
        let (initial_values, pairs, index_to_value_id) = build_pairs_from_loop_group(
            loop_group,
            &model_guard,
            SolverRun::Runtime,
            Some(&compiled_guard),
        )
        .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;

        let mut adjusted_initial_values = initial_values;
        let mut solve_mask = vec![true; adjusted_initial_values.len()];

        for (index, value_id) in index_to_value_id.iter() {
            if let Some(value) = value_id_to_request.get(value_id) {
                if *index < adjusted_initial_values.len() {
                    adjusted_initial_values[*index] = *value;
                    solve_mask[*index] = false;
                }
            }
        }

        let (free_indices, starting_positions) = generate_starting_positions(
            loop_group,
            &model_guard,
            &compiled_guard,
            DEFAULT_TRANSLATION_SWEEP_RANGE,
            &sweep_value_ids,
        );

        let position_sets = if starting_positions.is_empty() {
            vec![Vec::new()]
        } else {
            starting_positions
        };

        for start_values in position_sets {
            let mut trial_initials = adjusted_initial_values.clone();
            for (value, index) in start_values.iter().zip(free_indices.iter()) {
                if *index < trial_initials.len() && *index < solve_mask.len() && solve_mask[*index]
                {
                    trial_initials[*index] = *value;
                }
            }

            let solve_store =
                solve_loop_group_native((trial_initials, pairs.clone()), Some(solve_mask.clone()))
                    .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;

            let solved_map =
                convert_store_to_runtime_values(&solve_store, &index_to_value_id, &solve_mask);

            total_runs += 1;
            upsert_unique_solution(&mut unique_solutions, solved_map, SOLUTION_COMPARISON_DELTA);
        }
    }

    if total_runs == 0 {
        let mut fallback_solution = HashMap::new();
        for (value_id, value) in &value_id_to_request {
            fallback_solution.insert(
                value_id.clone(),
                RuntimeSolvedValue {
                    value: *value,
                    status: "fixed".to_string(),
                },
            );
        }
        if !fallback_solution.is_empty() {
            unique_solutions.push((fallback_solution, 1));
            total_runs = 1;
        }
    }

    for (values, _) in unique_solutions.iter_mut() {
        for (value_id, value) in &value_id_to_request {
            values
                .entry(value_id.clone())
                .or_insert(RuntimeSolvedValue {
                    value: *value,
                    status: "fixed".to_string(),
                });
        }
    }

    // Drop any solutions that still contain estimated values since they likely failed to converge.
    unique_solutions.retain(|(values, _)| {
        values
            .values()
            .all(|runtime_value| runtime_value.status != "estimated")
    });

    let summary = RuntimeConfigSummary {
        total_runs,
        unique_result_count: unique_solutions.len(),
        solutions: unique_solutions
            .into_iter()
            .map(|(values, run_count)| RuntimeConfigSolution { run_count, values })
            .collect(),
    };

    match serde_json::to_string_pretty(&summary) {
        Ok(json) => Ok(axum::response::Response::builder()
            .status(200)
            .header("content-type", "application/json")
            .body(json.into())
            .unwrap()),
        Err(_) => Err(StatusCode::INTERNAL_SERVER_ERROR),
    }
}

// async fn post_runtime_singularity(
//     State(state): State<AppState>,
//     Json(singularity_request): Json<SingularityRequest>,
// ) -> Result<axum::response::Response, StatusCode> {
//     let SingularityRequest { tags } = singularity_request;
//     let model_guard = state.model.read().await;
//     let compiled_guard = state.compiled_model.read().await;

//     let tags_set: HashSet<&ValueTag> = tags.iter().collect();
//     let requested_value_ids: Vec<ValueId> = compiled_guard
//         .compiled_values
//         .iter()
//         .filter_map(|(value_id, compiled_value)| {
//             compiled_value
//                 .tag
//                 .as_ref()
//                 .filter(|tag| tags_set.contains(tag))
//                 .map(|_| value_id.clone())
//         })
//         .collect();
    
//     for loop_group in &compiled_guard.kinematic_loop_groups {
//         for single_loop in &loop_group.loops {
//             // get valueId for the tag sent through
//             for pos in &single_loop.head_predecessor {
                
            

            
// }

// Create the router
pub fn create_router(state: AppState) -> Router {
    Router::new()
        .route("/", get(health_check))
        .route("/models", get(get_models).post(post_model))
        .route("/models/simple-robot", post(post_simple_robot))
        .route("/runtime", post(post_runtime))
        .route("/runtime-configs", post(post_runtime_configs))
        .route("/updates", get(sse_updates))
        .layer(CorsLayer::permissive())
        .with_state(state)
}

// Start the server
pub async fn start_server(
    model: Arc<RwLock<Model>>,
    port: u16,
) -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let app_state = AppState::new(model).await;
    let app = create_router(app_state);

    let listener = tokio::net::TcpListener::bind(format!("0.0.0.0:{}", port)).await?;
    println!("Server running on http://localhost:{}", port);

    axum::serve(listener, app).await?;

    Ok(())
}

// Start the server with a provided shared state (for live updates)
pub async fn start_server_with_state(
    state: AppState,
    port: u16,
) -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let app = create_router(state);

    let listener = tokio::net::TcpListener::bind(format!("0.0.0.0:{}", port)).await?;
    println!("Server running on http://localhost:{}", port);

    axum::serve(listener, app).await?;

    Ok(())
}

// SSE endpoint to stream updates to clients
async fn sse_updates(
    State(state): State<AppState>,
) -> Sse<ReceiverStream<Result<Event, Infallible>>> {
    // Subscribe to broadcast channel
    let mut sub = state.updates_tx.subscribe();

    // Create an mpsc channel to convert into a Stream
    let (tx, rx) = mpsc::channel::<Result<Event, Infallible>>(100);

    // Send an initial event
    let _ = tx
        .send(Ok(
            Event::default().data("initial:Connected to SSE endpoint")
        ))
        .await;

    // Forward broadcast messages into the mpsc sender
    tokio::spawn(async move {
        loop {
            match sub.recv().await {
                Ok(msg) => {
                    if tx.send(Ok(Event::default().data(msg))).await.is_err() {
                        break;
                    }
                }
                Err(_e) => break,
            }
        }
    });

    let stream = ReceiverStream::new(rx);
    Sse::new(stream).keep_alive(
        KeepAlive::new()
            .interval(std::time::Duration::from_secs(15))
            .text(": keep-alive"),
    )
}
