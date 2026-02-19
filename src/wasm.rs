use wasm_bindgen::prelude::*;
use serde::{Deserialize, Serialize};
use std::cell::RefCell;
use std::collections::HashMap;

use crate::dsl_parser;
use crate::evaluator::{eval_to_sections_and_snapshots, resolve_snapshot, GraphModelSnapshot};
use crate::output::NodeTransform;

thread_local! {
    static MODEL_SNAPSHOTS: RefCell<HashMap<usize, GraphModelSnapshot>> = RefCell::new(HashMap::new());
}

#[derive(Deserialize)]
struct ResolveConfig {
    #[serde(default)]
    free_vars: Vec<usize>,
    #[serde(default)]
    var_values: HashMap<usize, f64>,
}

#[derive(Serialize)]
struct ResolveResult {
    nodes: Vec<crate::output::ModelNode>,
    variables: Vec<crate::output::ModelVariable>,
    controls: Vec<crate::output::ModelVariable>,
    #[serde(skip_serializing_if = "Option::is_none")]
    camera: Option<NodeTransform>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    geometries: Vec<crate::output::InlineGeometryOutput>,
    #[serde(skip_serializing_if = "Option::is_none")]
    warning: Option<String>,
}

#[wasm_bindgen]
pub fn eval_code(source: &str) -> Result<JsValue, JsValue> {
    let program = dsl_parser::parse(source).map_err(|errors| {
        let msg = errors
            .iter()
            .map(|e| format!("{}: {}", e.position, e.message))
            .collect::<Vec<_>>()
            .join("\n");
        JsValue::from_str(&format!("Parse errors:\n{}", msg))
    })?;

    let (sections, snapshots) = eval_to_sections_and_snapshots(&program).map_err(|e| {
        JsValue::from_str(&format!("Evaluation error: {}", e))
    })?;

    // Store snapshots for later resolve_model calls
    MODEL_SNAPSHOTS.with(|cell| {
        *cell.borrow_mut() = snapshots;
    });

    serde_wasm_bindgen::to_value(&sections).map_err(|e| JsValue::from_str(&e.to_string()))
}

#[wasm_bindgen]
pub fn resolve_model(model_id: usize, config_json: &str) -> Result<JsValue, JsValue> {
    let config: ResolveConfig = serde_json::from_str(config_json)
        .map_err(|e| JsValue::from_str(&format!("Invalid config: {}", e)))?;

    MODEL_SNAPSHOTS.with(|cell| {
        let snapshots = cell.borrow();
        let snapshot = snapshots.get(&model_id)
            .ok_or_else(|| JsValue::from_str(&format!("No snapshot for model {}", model_id)))?;

        let resolved = resolve_snapshot(snapshot, &config.var_values)
            .map_err(|e| JsValue::from_str(&format!("Resolve error: {}", e)))?;

        let result = ResolveResult {
            nodes: resolved.nodes,
            variables: resolved.variables,
            controls: resolved.controls,
            camera: resolved.camera,
            geometries: resolved.geometries,
            warning: resolved.warning,
        };
        serde_wasm_bindgen::to_value(&result).map_err(|e| JsValue::from_str(&e.to_string()))
    })
}
