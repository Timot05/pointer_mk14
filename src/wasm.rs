use std::cell::RefCell;
use std::collections::HashMap;

use serde::Serialize;
use wasm_bindgen::prelude::*;

use crate::dsl_parser;
use crate::evaluator::eval_to_sections;
use crate::output::{MeshAttachmentOutput, ModelNode, ModelSnapshot, ModelVariable, RuntimeConfig};

thread_local! {
    static SNAPSHOTS: RefCell<HashMap<usize, ModelSnapshot>> = RefCell::new(HashMap::new());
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

    let (sections, snapshots) = eval_to_sections(&program).map_err(|e| {
        JsValue::from_str(&format!("Evaluation error: {}", e))
    })?;

    SNAPSHOTS.with(|s| {
        *s.borrow_mut() = snapshots;
    });

    serde_wasm_bindgen::to_value(&sections).map_err(|e| JsValue::from_str(&e.to_string()))
}

#[derive(Serialize)]
struct ResolveResult {
    nodes: Vec<ModelNode>,
    variables: Vec<ModelVariable>,
    controls: Vec<ModelVariable>,
    meshes: Vec<MeshAttachmentOutput>,
}

#[wasm_bindgen]
pub fn resolve_model(model_id: usize, config_json: &str) -> Result<JsValue, JsValue> {
    let config: RuntimeConfig =
        serde_json::from_str(config_json).map_err(|e| JsValue::from_str(&e.to_string()))?;

    SNAPSHOTS.with(|s| {
        let snapshots = s.borrow();
        let snapshot = snapshots
            .get(&model_id)
            .ok_or_else(|| JsValue::from_str(&format!("model {} not found", model_id)))?;

        let (nodes, variables, controls, meshes) =
            crate::output::resolve_with_config(snapshot, &config)
                .map_err(|e| JsValue::from_str(&e))?;

        let result = ResolveResult { nodes, variables, controls, meshes };
        serde_wasm_bindgen::to_value(&result).map_err(|e| JsValue::from_str(&e.to_string()))
    })
}
