// #![allow(dead_code)]
// use rhai::{Engine, Scope, Dynamic, Array as RhaiArray, EvalAltResult};
// use rhai::module_resolvers::FileModuleResolver;
// use std::path::{Path, PathBuf};
// use std::error::Error;
// use std::collections::HashMap;
// use crate::model::*;
// use crate::model_store as ms;

// // Wrapper type to pass model by value and return updated model (immutable style)
// #[derive(Clone)]
// pub struct ScriptModel(pub PreCompiledModel);

// fn sm(model: ScriptModel) -> PreCompiledModel { model.0 }
// fn wrap(model: PreCompiledModel) -> ScriptModel { ScriptModel(model) }

// // ----------------------------------------
// // Default model stack (thread-local, stateful scripting convenience)
// // ----------------------------------------
// thread_local! {
//     static DEFAULT_MODEL_STACK: std::cell::RefCell<Vec<PreCompiledModel>> = std::cell::RefCell::new(Vec::new());
// }

// fn push_default_model(model: PreCompiledModel) {
//     DEFAULT_MODEL_STACK.with(|s| s.borrow_mut().push(model));
// }

// fn pop_default_model() -> Option<PreCompiledModel> {
//     DEFAULT_MODEL_STACK.with(|s| s.borrow_mut().pop())
// }

// fn with_default_model_mut<F, R>(f: F) -> Result<R, Box<EvalAltResult>>
// where
//     F: FnOnce(PreCompiledModel) -> (R, PreCompiledModel),
// {
//     DEFAULT_MODEL_STACK.with(|stack| {
//         let mut borrow = stack.borrow_mut();
//         if let Some(top) = borrow.last_mut() {
//             let current = std::mem::replace(top, ms::new_model());
//             let (result, updated) = f(current);
//             *top = updated;
//             Ok(result)
//         } else {
//             Err("No default model set. Call set_default(model) or with_model(model, || { ... }).".into())
//         }
//     })
// }

// // Expose stateful helpers to script
// fn rh_set_default(model: ScriptModel) {
//     push_default_model(sm(model));
// }

// fn rh_clear_default() {
//     let _ = pop_default_model();
// }

// fn rh_get_default() -> Result<ScriptModel, Box<EvalAltResult>> {
//     DEFAULT_MODEL_STACK.with(|s| {
//         if let Some(top) = s.borrow().last() {
//             Ok(wrap(top.clone()))
//         } else {
//             Err("No default model set".into())
//         }
//     })
// }

// // Note: Rhai has no RAII/destructors; we provide explicit set/clear helpers instead of a scoped closure API.

// // ----------------------------------------
// // IO context: dynamic inputs/outputs for DAG-style dataflow across scripts
// // ----------------------------------------
// thread_local! {
//     static IO_INPUTS: std::cell::RefCell<HashMap<String, Dynamic>> = std::cell::RefCell::new(HashMap::new());
//     static IO_OUTPUTS: std::cell::RefCell<HashMap<String, Dynamic>> = std::cell::RefCell::new(HashMap::new());
// }

// fn io_set_inputs(inputs: &HashMap<String, Dynamic>) {
//     IO_INPUTS.with(|m| {
//         let mut b = m.borrow_mut();
//         b.clear();
//         for (k, v) in inputs.iter() { b.insert(k.clone(), v.clone()); }
//     });
// }

// fn io_clear_outputs() {
//     IO_OUTPUTS.with(|m| m.borrow_mut().clear());
// }

// fn io_take_outputs() -> HashMap<String, Dynamic> {
//     IO_OUTPUTS.with(|m| m.borrow().clone())
// }

// fn rh_has_input(name: &str) -> bool {
//     IO_INPUTS.with(|m| m.borrow().contains_key(name))
// }

// fn rh_input(name: &str) -> Result<Dynamic, Box<EvalAltResult>> {
//     IO_INPUTS.with(|m| {
//         let b = m.borrow();
//         match b.get(name) {
//             Some(v) => Ok(v.clone()),
//             None => Err(format!("Missing input '{}'", name).into()),
//         }
//     })
// }

// fn rh_input_or(name: &str, default: Dynamic) -> Dynamic {
//     IO_INPUTS.with(|m| {
//         let b = m.borrow();
//         b.get(name).cloned().unwrap_or(default)
//     })
// }

// fn rh_input_f(name: &str) -> Result<f64, Box<EvalAltResult>> {
//     IO_INPUTS.with(|m| {
//         let b = m.borrow();
//         match b.get(name) {
//             Some(v) => v.clone().try_cast::<f64>().ok_or_else(|| format!("Input '{}' is not a number", name).into()),
//             None => Err(format!("Missing input '{}'", name).into()),
//         }
//     })
// }

// fn rh_input_i(name: &str) -> Result<i64, Box<EvalAltResult>> {
//     IO_INPUTS.with(|m| {
//         let b = m.borrow();
//         match b.get(name) {
//             Some(v) => v.clone().try_cast::<i64>().ok_or_else(|| format!("Input '{}' is not an integer", name).into()),
//             None => Err(format!("Missing input '{}'", name).into()),
//         }
//     })
// }

// fn rh_input_b(name: &str) -> Result<bool, Box<EvalAltResult>> {
//     IO_INPUTS.with(|m| {
//         let b = m.borrow();
//         match b.get(name) {
//             Some(v) => v.clone().try_cast::<bool>().ok_or_else(|| format!("Input '{}' is not a boolean", name).into()),
//             None => Err(format!("Missing input '{}'", name).into()),
//         }
//     })
// }

// fn rh_input_s(name: &str) -> Result<String, Box<EvalAltResult>> {
//     IO_INPUTS.with(|m| {
//         let b = m.borrow();
//         match b.get(name) {
//             Some(v) => v.clone().try_cast::<String>().ok_or_else(|| format!("Input '{}' is not a string", name).into()),
//             None => Err(format!("Missing input '{}'", name).into()),
//         }
//     })
// }

// fn rh_output(name: &str, value: Dynamic) {
//     IO_OUTPUTS.with(|m| {
//         m.borrow_mut().insert(name.to_string(), value);
//     });
// }

// // Value constructors (mutate model)
// fn rh_set(model: &mut ScriptModel, v: f64) -> i64 {
//     let current = std::mem::replace(&mut model.0, ms::new_model());
//     let (vid, m) = ms::set(current, v);
//     model.0 = m;
//     vid.0 as i64
// }

// fn rh_set_free(model: &mut ScriptModel, v: f64) -> i64 {
//     let current = std::mem::replace(&mut model.0, ms::new_model());
//     let (vid, m) = ms::set_free(current, v);
//     model.0 = m;
//     vid.0 as i64
// }

// fn rh_range(model: &mut ScriptModel, min: f64, max: f64) -> i64 {
//     let current = std::mem::replace(&mut model.0, ms::new_model());
//     let (vid, m) = ms::range(current, min, max);
//     model.0 = m;
//     vid.0 as i64
// }

// fn rh_free(model: &mut ScriptModel) -> i64 {
//     let current = std::mem::replace(&mut model.0, ms::new_model());
//     let (vid, m) = ms::free(current);
//     model.0 = m;
//     vid.0 as i64
// }

// // Stateful overloads (operate on default model)
// fn rh_set_d(v: f64) -> Result<i64, Box<EvalAltResult>> {
//     with_default_model_mut(|current| {
//         let (vid, m) = ms::set(current, v);
//         (vid.0 as i64, m)
//     })
// }

// fn rh_set_free_d(v: f64) -> Result<i64, Box<EvalAltResult>> {
//     with_default_model_mut(|current| {
//         let (vid, m) = ms::set_free(current, v);
//         (vid.0 as i64, m)
//     })
// }

// fn rh_range_d(min: f64, max: f64) -> Result<i64, Box<EvalAltResult>> {
//     with_default_model_mut(|current| {
//         let (vid, m) = ms::range(current, min, max);
//         (vid.0 as i64, m)
//     })
// }

// fn rh_free_d() -> Result<i64, Box<EvalAltResult>> {
//     with_default_model_mut(|current| {
//         let (vid, m) = ms::free(current);
//         (vid.0 as i64, m)
//     })
// }

// // Axis helpers
// fn tx() -> i64 { TranslationAxis::TX as i64 }
// fn ty() -> i64 { TranslationAxis::TY as i64 }
// fn tz() -> i64 { TranslationAxis::TZ as i64 }
// fn rx() -> i64 { RotationAxis::RX as i64 }
// fn ry() -> i64 { RotationAxis::RY as i64 }
// fn rz() -> i64 { RotationAxis::RZ as i64 }

// // Motion building
// fn rh_translate_with_value(model: &mut ScriptModel, value_id: i64, axis: i64) -> RhaiArray {
//     let axis = match axis { 0 => TranslationAxis::TX, 1 => TranslationAxis::TY, _ => TranslationAxis::TZ };
//     let current = std::mem::replace(&mut model.0, ms::new_model());
//     let (motion, m) = ms::translate_with_value(current, ValueId(value_id as usize), axis).unwrap();
//     model.0 = m;
//     motion_to_array(&motion)
// }

// fn rh_translate_with_value_d(value_id: i64, axis: i64) -> Result<RhaiArray, Box<EvalAltResult>> {
//     with_default_model_mut(|current| {
//         let axis = match axis { 0 => TranslationAxis::TX, 1 => TranslationAxis::TY, _ => TranslationAxis::TZ };
//         let (motion, m) = ms::translate_with_value(current, ValueId(value_id as usize), axis).unwrap();
//         (motion_to_array(&motion), m)
//     })
// }

// fn rh_rotate_with_value(model: &mut ScriptModel, value_id: i64, axis: i64) -> RhaiArray {
//     let axis = match axis { 0 => RotationAxis::RX, 1 => RotationAxis::RY, _ => RotationAxis::RZ };
//     let current = std::mem::replace(&mut model.0, ms::new_model());
//     let (motion, m) = ms::rotate_with_value(current, ValueId(value_id as usize), axis).unwrap();
//     model.0 = m;
//     motion_to_array(&motion)
// }

// fn rh_rotate_with_value_d(value_id: i64, axis: i64) -> Result<RhaiArray, Box<EvalAltResult>> {
//     with_default_model_mut(|current| {
//         let axis = match axis { 0 => RotationAxis::RX, 1 => RotationAxis::RY, _ => RotationAxis::RZ };
//         let (motion, m) = ms::rotate_with_value(current, ValueId(value_id as usize), axis).unwrap();
//         (motion_to_array(&motion), m)
//     })
// }

// // Concise helpers: build motions directly from numeric amounts
// fn rh_trans(model: &mut ScriptModel, dist: f64, axis: i64) -> RhaiArray {
//     let axis = match axis { 0 => TranslationAxis::TX, 1 => TranslationAxis::TY, _ => TranslationAxis::TZ };
//     let current = std::mem::replace(&mut model.0, ms::new_model());
//     let (vid, m1) = ms::set(current, dist);
//     let (motion, m2) = ms::translate_with_value(m1, vid, axis).unwrap();
//     model.0 = m2;
//     motion_to_array(&motion)
// }

// fn rh_trans_d(dist: f64, axis: i64) -> Result<RhaiArray, Box<EvalAltResult>> {
//     with_default_model_mut(|current| {
//         let axis = match axis { 0 => TranslationAxis::TX, 1 => TranslationAxis::TY, _ => TranslationAxis::TZ };
//         let (vid, m1) = ms::set(current, dist);
//         let (motion, m2) = ms::translate_with_value(m1, vid, axis).unwrap();
//         (motion_to_array(&motion), m2)
//     })
// }

// fn rh_rot(model: &mut ScriptModel, rad: f64, axis: i64) -> RhaiArray {
//     let axis = match axis { 0 => RotationAxis::RX, 1 => RotationAxis::RY, _ => RotationAxis::RZ };
//     let current = std::mem::replace(&mut model.0, ms::new_model());
//     let (vid, m1) = ms::set(current, rad);
//     let (motion, m2) = ms::rotate_with_value(m1, vid, axis).unwrap();
//     model.0 = m2;
//     motion_to_array(&motion)
// }

// fn rh_rot_d(rad: f64, axis: i64) -> Result<RhaiArray, Box<EvalAltResult>> {
//     with_default_model_mut(|current| {
//         let axis = match axis { 0 => RotationAxis::RX, 1 => RotationAxis::RY, _ => RotationAxis::RZ };
//         let (vid, m1) = ms::set(current, rad);
//         let (motion, m2) = ms::rotate_with_value(m1, vid, axis).unwrap();
//         (motion_to_array(&motion), m2)
//     })
// }

// // Axis-specific numeric helpers
// fn rh_tx_by(model: &mut ScriptModel, dist: f64) -> RhaiArray { rh_trans(model, dist, 0) }
// fn rh_ty_by(model: &mut ScriptModel, dist: f64) -> RhaiArray { rh_trans(model, dist, 1) }
// fn rh_tz_by(model: &mut ScriptModel, dist: f64) -> RhaiArray { rh_trans(model, dist, 2) }

// fn rh_rx_by(model: &mut ScriptModel, rad: f64) -> RhaiArray { rh_rot(model, rad, 0) }
// fn rh_ry_by(model: &mut ScriptModel, rad: f64) -> RhaiArray { rh_rot(model, rad, 1) }
// fn rh_rz_by(model: &mut ScriptModel, rad: f64) -> RhaiArray { rh_rot(model, rad, 2) }

// fn rh_tx_by_d(dist: f64) -> Result<RhaiArray, Box<EvalAltResult>> { rh_trans_d(dist, 0) }
// fn rh_ty_by_d(dist: f64) -> Result<RhaiArray, Box<EvalAltResult>> { rh_trans_d(dist, 1) }
// fn rh_tz_by_d(dist: f64) -> Result<RhaiArray, Box<EvalAltResult>> { rh_trans_d(dist, 2) }

// fn rh_rx_by_d(rad: f64) -> Result<RhaiArray, Box<EvalAltResult>> { rh_rot_d(rad, 0) }
// fn rh_ry_by_d(rad: f64) -> Result<RhaiArray, Box<EvalAltResult>> { rh_rot_d(rad, 1) }
// fn rh_rz_by_d(rad: f64) -> Result<RhaiArray, Box<EvalAltResult>> { rh_rot_d(rad, 2) }

// // Axis-specific value-id helpers (aliases to existing _with_value)
// fn rh_txv(model: &mut ScriptModel, value_id: i64) -> RhaiArray { rh_translate_with_value(model, value_id, 0) }
// fn rh_tyv(model: &mut ScriptModel, value_id: i64) -> RhaiArray { rh_translate_with_value(model, value_id, 1) }
// fn rh_tzv(model: &mut ScriptModel, value_id: i64) -> RhaiArray { rh_translate_with_value(model, value_id, 2) }

// fn rh_rxv(model: &mut ScriptModel, value_id: i64) -> RhaiArray { rh_rotate_with_value(model, value_id, 0) }
// fn rh_ryv(model: &mut ScriptModel, value_id: i64) -> RhaiArray { rh_rotate_with_value(model, value_id, 1) }
// fn rh_rzv(model: &mut ScriptModel, value_id: i64) -> RhaiArray { rh_rotate_with_value(model, value_id, 2) }

// fn rh_txv_d(value_id: i64) -> Result<RhaiArray, Box<EvalAltResult>> { rh_translate_with_value_d(value_id, 0) }
// fn rh_tyv_d(value_id: i64) -> Result<RhaiArray, Box<EvalAltResult>> { rh_translate_with_value_d(value_id, 1) }
// fn rh_tzv_d(value_id: i64) -> Result<RhaiArray, Box<EvalAltResult>> { rh_translate_with_value_d(value_id, 2) }

// fn rh_rxv_d(value_id: i64) -> Result<RhaiArray, Box<EvalAltResult>> { rh_rotate_with_value_d(value_id, 0) }
// fn rh_ryv_d(value_id: i64) -> Result<RhaiArray, Box<EvalAltResult>> { rh_rotate_with_value_d(value_id, 1) }
// fn rh_rzv_d(value_id: i64) -> Result<RhaiArray, Box<EvalAltResult>> { rh_rotate_with_value_d(value_id, 2) }

// // Compose a chain of motions from a starting position
// fn rh_chain(model: &mut ScriptModel, motions: RhaiArray, start: i64) -> i64 {
//     let mut current = std::mem::replace(&mut model.0, ms::new_model());
//     let mut prev = PosId(start as i32);
//     for d in motions.into_iter() {
//         if let Some(a) = d.try_cast::<RhaiArray>() {
//             let motion = array_to_motion(&a);
//             let (pid, m2) = ms::compose(current, &motion, prev);
//             current = m2;
//             prev = pid;
//         }
//     }
//     model.0 = current;
//     prev.0 as i64
// }

// // Represent ReqMotionId as array [kind, axis, value_id] for scripting
// // kind: 0=trans, 1=rot, 2=identity
// fn motion_to_array(m: &ReqMotionId) -> RhaiArray {
//     match m {
//         ReqMotionId::TransId(axis, vid) => vec![Dynamic::from(0_i64), Dynamic::from(*axis as i64), Dynamic::from(vid.0 as i64)],
//         ReqMotionId::RotId(axis, vid) => vec![Dynamic::from(1_i64), Dynamic::from(*axis as i64), Dynamic::from(vid.0 as i64)],
//         ReqMotionId::IdentityMotion => vec![Dynamic::from(2_i64), Dynamic::from(0_i64), Dynamic::from(-1_i64)],
//     }
// }

// fn array_to_motion(a: &RhaiArray) -> ReqMotionId {
//     let kind = a.get(0).and_then(|d| d.clone().try_cast::<i64>()).unwrap_or(2);
//     let axis = a.get(1).and_then(|d| d.clone().try_cast::<i64>()).unwrap_or(0);
//     let vid = a.get(2).and_then(|d| d.clone().try_cast::<i64>()).unwrap_or(-1);
//     match kind {
//         0 => ReqMotionId::TransId(match axis { 0 => TranslationAxis::TX, 1 => TranslationAxis::TY, _ => TranslationAxis::TZ }, ValueId(vid as usize)),
//         1 => ReqMotionId::RotId(match axis { 0 => RotationAxis::RX, 1 => RotationAxis::RY, _ => RotationAxis::RZ }, ValueId(vid as usize)),
//         _ => ReqMotionId::IdentityMotion,
//     }
// }

// fn rh_compose(model: &mut ScriptModel, motion: RhaiArray, prev: i64) -> i64 {
//     let motion = array_to_motion(&motion);
//     let current = std::mem::replace(&mut model.0, ms::new_model());
//     let (pid, m) = ms::compose(current, &motion, PosId(prev as i32));
//     model.0 = m;
//     pid.0 as i64
// }

// fn rh_compose_d(motion: RhaiArray, prev: i64) -> Result<i64, Box<EvalAltResult>> {
//     with_default_model_mut(|current| {
//         let motion = array_to_motion(&motion);
//         let (pid, m) = ms::compose(current, &motion, PosId(prev as i32));
//         (pid.0 as i64, m)
//     })
// }

// fn rh_collapse(model: &mut ScriptModel, pos: i64, other: i64) {
//     let current = std::mem::replace(&mut model.0, ms::new_model());
//     let m = ms::collapse(current, PosId(pos as i32), PosId(other as i32));
//     model.0 = m;
// }

// fn rh_collapse_d(pos: i64, other: i64) -> Result<(), Box<EvalAltResult>> {
//     with_default_model_mut(|current| {
//         let m = ms::collapse(current, PosId(pos as i32), PosId(other as i32));
//         ((), m)
//     })
// }

// fn rh_add_force(model: &mut ScriptModel, pos: i64, value: f64) {
//     let current = std::mem::replace(&mut model.0, ms::new_model());
//     let m = ms::add_force(current, PosId(pos as i32), value);
//     model.0 = m;
// }

// fn rh_add_force_sink(model: &mut ScriptModel, pos: i64) {
//     let current = std::mem::replace(&mut model.0, ms::new_model());
//     let m = ms::add_force_sink(current, PosId(pos as i32));
//     model.0 = m;
// }

// fn rh_origin(model: &mut ScriptModel) -> i64 {
//     let id = ms::origin(&model.0);
//     id.0 as i64
// }

// fn rh_origin_d() -> Result<i64, Box<EvalAltResult>> {
//     DEFAULT_MODEL_STACK.with(|s| {
//         if let Some(top) = s.borrow().last() {
//             Ok(ms::origin(top).0 as i64)
//         } else {
//             Err("No default model set".into())
//         }
//     })
// }

// fn deg(d: f64) -> f64 { d * std::f64::consts::PI / 180.0 }

// pub fn build_engine() -> Engine {
//     let mut engine = Engine::new();

//     // Model lifecycle
//     engine.register_type_with_name::<ScriptModel>("Model");
//     engine.register_fn("origin", rh_origin);
//     engine.register_fn("origin", rh_origin_d);

//     // Default model controls
//     engine.register_fn("set_default", rh_set_default);
//     engine.register_fn("clear_default", rh_clear_default);
//     engine.register_fn("get_default", rh_get_default);

//     // Values
//     engine.register_fn("set", rh_set);
//     engine.register_fn("set_free", rh_set_free);
//     engine.register_fn("range", rh_range);
//     engine.register_fn("free", rh_free);
//     engine.register_fn("set", rh_set_d);
//     engine.register_fn("set_free", rh_set_free_d);
//     engine.register_fn("range", rh_range_d);
//     engine.register_fn("free", rh_free_d);

//     // Axis helpers
//     engine.register_fn("tx", tx);
//     engine.register_fn("ty", ty);
//     engine.register_fn("tz", tz);
//     engine.register_fn("rx", rx);
//     engine.register_fn("ry", ry);
//     engine.register_fn("rz", rz);

//     // Degree helper
//     engine.register_fn("deg", deg);

//     // Motion + graph
//     engine.register_fn("translate_with_value", rh_translate_with_value);
//     engine.register_fn("rotate_with_value", rh_rotate_with_value);
//     engine.register_fn("compose", rh_compose);
//     engine.register_fn("collapse", rh_collapse);
//     engine.register_fn("translate_with_value", rh_translate_with_value_d);
//     engine.register_fn("rotate_with_value", rh_rotate_with_value_d);
//     engine.register_fn("compose", rh_compose_d);
//     engine.register_fn("collapse", rh_collapse_d);

//     // Concise helpers
//     engine.register_fn("trans", rh_trans);
//     engine.register_fn("rot", rh_rot);
//     engine.register_fn("tx_by", rh_tx_by);
//     engine.register_fn("ty_by", rh_ty_by);
//     engine.register_fn("tz_by", rh_tz_by);
//     engine.register_fn("rx_by", rh_rx_by);
//     engine.register_fn("ry_by", rh_ry_by);
//     engine.register_fn("rz_by", rh_rz_by);
//     engine.register_fn("txv", rh_txv);
//     engine.register_fn("tyv", rh_tyv);
//     engine.register_fn("tzv", rh_tzv);
//     engine.register_fn("rxv", rh_rxv);
//     engine.register_fn("ryv", rh_ryv);
//     engine.register_fn("rzv", rh_rzv);
//     engine.register_fn("trans", rh_trans_d);
//     engine.register_fn("rot", rh_rot_d);
//     engine.register_fn("tx_by", rh_tx_by_d);
//     engine.register_fn("ty_by", rh_ty_by_d);
//     engine.register_fn("tz_by", rh_tz_by_d);
//     engine.register_fn("rx_by", rh_rx_by_d);
//     engine.register_fn("ry_by", rh_ry_by_d);
//     engine.register_fn("rz_by", rh_rz_by_d);
//     engine.register_fn("txv", rh_txv_d);
//     engine.register_fn("tyv", rh_tyv_d);
//     engine.register_fn("tzv", rh_tzv_d);
//     engine.register_fn("rxv", rh_rxv_d);
//     engine.register_fn("ryv", rh_ryv_d);
//     engine.register_fn("rzv", rh_rzv_d);
//     engine.register_fn("chain", rh_chain);

//     // Forces
//     engine.register_fn("add_force", rh_add_force);
//     engine.register_fn("add_force_sink", rh_add_force_sink);

//     // IO dataflow
//     engine.register_fn("has_input", rh_has_input);
//     engine.register_fn("input", rh_input);
//     engine.register_fn("input_or", rh_input_or);
//     engine.register_fn("input_f", rh_input_f);
//     engine.register_fn("input_i", rh_input_i);
//     engine.register_fn("input_b", rh_input_b);
//     engine.register_fn("input_s", rh_input_s);
//     engine.register_fn("output", rh_output);

//     engine
// }

// pub fn run_script(script: &str) -> Result<PreCompiledModel, Box<dyn std::error::Error>> {
//     let engine = build_engine();
//     let mut scope = Scope::new();

//     // Start with a fresh model
//     let model = ScriptModel(ms::new_model());
//     scope.push("model", model.clone());

//     // Provide a small bootstrap to ensure `model` is updated in scope
//     // Expect user scripts to follow immutable style: functions return updated model
//     engine.run_with_scope(&mut scope, script)?;

//     // If a default model is present, prefer it (indicates stateful style was used)
//     if let Some(m) = DEFAULT_MODEL_STACK.with(|s| s.borrow_mut().pop()) { return Ok(m); }

//     // Otherwise, fall back to explicit `model` variable from scope
//     if let Some(m) = scope.get_value::<ScriptModel>("model") { return Ok(m.0); }

//     // Fallback to the initial empty model
//     Ok(model.0)
// }

// // Build an engine that supports `import` statements resolved from a given root directory
// fn build_engine_with_import_root(root: &Path) -> Engine {
//     let mut engine = build_engine();
//     let mut resolver = FileModuleResolver::new_with_path(root);
//     // Enable caching so repeated imports are fast
//     resolver.enable_cache(true);
//     engine.set_module_resolver(resolver);
//     engine
// }

// // Execute a script file with Rhai `import` support. Imports are resolved relative to the entry file's directory.
// pub fn run_script_file(entry_path: &str) -> Result<PreCompiledModel, Box<dyn Error>> {
//     let entry = PathBuf::from(entry_path);
//     let root = entry.parent().unwrap_or(Path::new("."));

//     let engine = build_engine_with_import_root(root);
//     let mut scope = Scope::new();

//     // Start with a fresh model in scope
//     let model = ScriptModel(ms::new_model());
//     scope.push("model", model.clone());

//     // Compile with module resolver so that imports work
//     let ast = engine.compile_file(entry.clone()).map_err(|e| format!("{}", e))?;
//     engine.run_ast_with_scope(&mut scope, &ast).map_err(|e| format!("{}", e))?;

//     // Prefer default model if stateful style was used
//     if let Some(m) = DEFAULT_MODEL_STACK.with(|s| s.borrow_mut().pop()) { return Ok(m); }

//     // Otherwise return explicit `model` variable if set
//     if let Some(m) = scope.get_value::<ScriptModel>("model") { return Ok(m.0); }

//     Ok(model.0)
// }

// // Execute a script file with IO inputs; returns the model and any outputs set by the script.
// pub fn run_script_file_with_io(entry_path: &str, inputs: HashMap<String, Dynamic>) -> Result<(PreCompiledModel, HashMap<String, Dynamic>), Box<dyn Error>> {
//     let entry = PathBuf::from(entry_path);
//     let root = entry.parent().unwrap_or(Path::new("."));

//     let engine = build_engine_with_import_root(root);
//     let mut scope = Scope::new();

//     io_set_inputs(&inputs);
//     io_clear_outputs();

//     // Start with a fresh model in scope
//     let model = ScriptModel(ms::new_model());
//     scope.push("model", model.clone());

//     let ast = engine.compile_file(entry.clone()).map_err(|e| format!("{}", e))?;
//     engine.run_ast_with_scope(&mut scope, &ast).map_err(|e| format!("{}", e))?;

//     let outputs = io_take_outputs();

//     if let Some(m) = DEFAULT_MODEL_STACK.with(|s| s.borrow_mut().pop()) { return Ok((m, outputs)); }
//     if let Some(m) = scope.get_value::<ScriptModel>("model") { return Ok((m.0, outputs)); }
//     Ok((model.0, outputs))
// }
