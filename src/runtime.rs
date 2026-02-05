// use std::collections::{HashMap, HashSet};

// use serde::{Deserialize, Serialize};

// use crate::model::{Node, OperationType, Solved, SolvedValue, System, Unsolved, Value, VarId, NodeId};

// #[derive(Deserialize)]
// pub struct RuntimeConfig {
//     pub free_vars: Vec<String>,
//     pub vars_offset: HashMap<String, f64>,
// }

// // tells us which operations are moving in the runtime model
// #[derive(Clone, Debug, Serialize)]
// pub struct RuntimeReport {
//     pub moving_operations: Vec<NodeId>,
// }

// pub fn prepare_runtime_solve(
//     system: &System<Solved>,
//     runtime_config: &RuntimeConfig,
// ) -> Result<(System<Unsolved>, RuntimeReport), String> {
//     let all_names: HashSet<&str> = system
//         .var_names
//         .values()
//         .map(|name| name.as_str())
//         .collect();
//     for name in &runtime_config.free_vars {
//         if !all_names.contains(name.as_str()) {
//             return Err(format!("runtime free var '{name}' not found in system var_names"));
//         }
//     }
//     for name in runtime_config.vars_offset.keys() {
//         if !all_names.contains(name.as_str()) {
//             return Err(format!(
//                 "runtime offset var '{name}' not found in system var_names"
//             ));
//         }
//     }

//     let free_name_set: HashSet<&str> = runtime_config
//         .free_vars
//         .iter()
//         .map(|name| name.as_str())
//         .collect();

//     let mut keep_var_ids: HashSet<VarId> = HashSet::new();
//     let mut map_value = |value: &SolvedValue| -> Value {
//         let (var_id, v) = match value {
//             SolvedValue::Solved(var_id, v)
//             | SolvedValue::Const(var_id, v)
//             | SolvedValue::Free(var_id, v) => (var_id, v),
//         };

//         // Try to get the name - unnamed constants (like literal numbers) won't have one
//         let name = system.var_names.get(var_id);

//         let mapped = match value {
//             SolvedValue::Free(_, _) => Value::Free(*var_id),
//             SolvedValue::Solved(_, _) | SolvedValue::Const(_, _) => {
//                 // Only check free_name_set and apply offsets if we have a name
//                 if let Some(name) = name {
//                     if free_name_set.contains(name.as_str()) {
//                         Value::Var(*var_id)
//                     } else {
//                         let offset = runtime_config.vars_offset.get(name).copied().unwrap_or(0.0);
//                         Value::Const(*var_id, v + offset)
//                     }
//                 } else {
//                     // Unnamed constant - just pass through as-is
//                     Value::Const(*var_id, *v)
//                 }
//             }
//         };

//         if matches!(mapped, Value::Var(_) | Value::Free(_)) {
//             keep_var_ids.insert(*var_id);
//         }

//         mapped
//     };

//     let mut moving_operations = Vec::new();
//     let mut nodes = Vec::with_capacity(system.nodes.len());
//     for (idx, node) in system.nodes.iter().enumerate() {
//         let new_node = match node {
//             Node::Position { previous, .. } => Node::Position {
//                 pose: (),
//                 previous: previous.clone(),
//             },
//             Node::Operation { op_type, previous } => {
//                 let name_for = |value: &SolvedValue| -> Option<&str> {
//                     let var_id = match value {
//                         SolvedValue::Solved(var_id, _)
//                         | SolvedValue::Const(var_id, _)
//                         | SolvedValue::Free(var_id, _) => var_id,
//                     };
//                     system.var_names.get(var_id).map(|s| s.as_str())
//                 };
//                 let value_is_moving = |value: &SolvedValue| -> bool {
//                     match value {
//                         SolvedValue::Free(_, _) => true,
//                         SolvedValue::Solved(_, _) | SolvedValue::Const(_, _) => {
//                             if let Some(name) = name_for(value) {
//                                 free_name_set.contains(name)
//                                     || runtime_config.vars_offset.contains_key(name)
//                             } else {
//                                 false
//                             }
//                         }
//                     }
//                 };

//                 let is_moving = match op_type {
//                     OperationType::OneDofRot { angle, .. } => value_is_moving(angle),
//                     OperationType::TwoDofRot { a, b } => value_is_moving(a) || value_is_moving(b),
//                     OperationType::ThreeDofRot { a, b, c } => {
//                         value_is_moving(a) || value_is_moving(b) || value_is_moving(c)
//                     }
//                     OperationType::OneDofTrans { dist, .. } => value_is_moving(dist),
//                     OperationType::TwoDofTrans { a, b } => value_is_moving(a) || value_is_moving(b),
//                     OperationType::ThreeDofTrans { a, b, c } => {
//                         value_is_moving(a) || value_is_moving(b) || value_is_moving(c)
//                     }
//                 };
//                 if is_moving {
//                     moving_operations.push(NodeId(idx));
//                 }
//                 let new_op = match op_type {
//                     OperationType::OneDofRot { axis, angle } => OperationType::OneDofRot {
//                         axis: *axis,
//                         angle: map_value(angle),
//                     },
//                     OperationType::TwoDofRot { a, b } => OperationType::TwoDofRot {
//                         a: map_value(a),
//                         b: map_value(b),
//                     },
//                     OperationType::ThreeDofRot { a, b, c } => OperationType::ThreeDofRot {
//                         a: map_value(a),
//                         b: map_value(b),
//                         c: map_value(c),
//                     },
//                     OperationType::OneDofTrans { axis, dist } => OperationType::OneDofTrans {
//                         axis: *axis,
//                         dist: map_value(dist),
//                     },
//                     OperationType::TwoDofTrans { a, b } => OperationType::TwoDofTrans {
//                         a: map_value(a),
//                         b: map_value(b),
//                     },
//                     OperationType::ThreeDofTrans { a, b, c } => OperationType::ThreeDofTrans {
//                         a: map_value(a),
//                         b: map_value(b),
//                         c: map_value(c),
//                     },
//                 };
//                 Node::Operation {
//                     op_type: new_op,
//                     previous: *previous,
//                 }
//             }
//         };
//         nodes.push(new_node);
//     }

//     let var_names: HashMap<VarId, String> = system
//         .var_names
//         .iter()
//         .filter(|(var_id, _)| keep_var_ids.contains(var_id))
//         .map(|(var_id, name)| (*var_id, name.clone()))
//         .collect();

//     Ok((
//         System::new_unsolved(nodes, system.node_names.clone(), var_names),
//         RuntimeReport {
//             moving_operations,
//         },
//     ))
// }
