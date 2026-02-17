use wasm_bindgen::prelude::*;

use crate::dsl_parser;
use crate::evaluator::eval_to_sections;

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

    let sections = eval_to_sections(&program).map_err(|e| {
        JsValue::from_str(&format!("Evaluation error: {}", e))
    })?;

    serde_wasm_bindgen::to_value(&sections).map_err(|e| JsValue::from_str(&e.to_string()))
}
