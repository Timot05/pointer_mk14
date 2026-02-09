// use std::collections::HashMap;
// use serde::Serialize;

// use crate::dual::Dual;
// use crate::model::{System, Solved, Node, NodeId, SolvedValue, OperationType};
// use crate::quaternion::Quaternion;
// use crate::rigid_transform::RigidTransform;
// use crate::translation::Translation;

// #[derive(Serialize)]
// pub struct ExportedTransform {
//     pub pos: [f64; 3],
//     pub quat: [f64; 4],
// }

// #[derive(Serialize)]
// pub struct ExportedNode {
//     pub id: usize,
//     pub name: Option<String>,
//     pub transform: ExportedTransform,
//     pub node_type: String,
//     pub previous: Option<usize>,
// }

// #[derive(Serialize)]
// pub struct ExportedVariable {
//     pub id: usize,
//     pub name: String,
//     pub value: f64,
//     pub status: String,
// }

// #[derive(Serialize)]
// pub struct ExportedModel {
//     pub nodes: Vec<ExportedNode>,
//     pub variables: Vec<ExportedVariable>,
// }

// fn get_solved_value(value: &SolvedValue) -> f64 {
//     match value {
//         SolvedValue::Free(_, v) | SolvedValue::Solved(_, v) | SolvedValue::Const(_, v) => *v,
//     }
// }

// fn normalize(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
//     let n = (x * x + y * y + z * z).sqrt();
//     if n < 1e-10 {
//         (1.0, 0.0, 0.0)
//     } else {
//         (x / n, y / n, z / n)
//     }
// }

// fn eval_op_solved(op: &OperationType<SolvedValue>) -> RigidTransform {
//     match op {
//         OperationType::OneDofRot { axis, angle } => {
//             let mag = Dual::constant(get_solved_value(angle));
//             let (nx, ny, nz) = normalize(axis[0], axis[1], axis[2]);
//             RigidTransform::from_rotation(Quaternion::exp(&[
//                 Dual::constant(nx) * mag,
//                 Dual::constant(ny) * mag,
//                 Dual::constant(nz) * mag,
//             ]))
//         }
//         OperationType::TwoDofRot { a, b } => {
//             let v1 = Dual::constant(get_solved_value(a));
//             let v2 = Dual::constant(get_solved_value(b));
//             RigidTransform::from_rotation(Quaternion::exp(&[v1, v2, Dual::constant(0.0)]))
//         }
//         OperationType::ThreeDofRot { a, b, c } => {
//             let v1 = Dual::constant(get_solved_value(a));
//             let v2 = Dual::constant(get_solved_value(b));
//             let v3 = Dual::constant(get_solved_value(c));
//             RigidTransform::from_rotation(Quaternion::exp(&[v1, v2, v3]))
//         }
//         OperationType::OneDofTrans { axis, dist } => {
//             let mag = Dual::constant(get_solved_value(dist));
//             let (nx, ny, nz) = normalize(axis[0], axis[1], axis[2]);
//             RigidTransform::from_translation(Translation::new(
//                 Dual::constant(nx) * mag,
//                 Dual::constant(ny) * mag,
//                 Dual::constant(nz) * mag,
//             ))
//         }
//         OperationType::TwoDofTrans { a, b } => {
//             let v1 = Dual::constant(get_solved_value(a));
//             let v2 = Dual::constant(get_solved_value(b));
//             RigidTransform::from_translation(Translation::new(v1, v2, Dual::constant(0.0)))
//         }
//         OperationType::ThreeDofTrans { a, b, c } => {
//             let v1 = Dual::constant(get_solved_value(a));
//             let v2 = Dual::constant(get_solved_value(b));
//             let v3 = Dual::constant(get_solved_value(c));
//             RigidTransform::from_translation(Translation::new(v1, v2, v3))
//         }
//     }
// }

// /// Compute absolute positions for all nodes by traversing the graph
// fn compute_absolute_positions(system: &System<Solved>) -> Vec<RigidTransform> {
//     let mut positions: Vec<Option<RigidTransform>> = vec![None; system.nodes.len()];

//     // Process nodes in order (assuming topological order)
//     for (idx, node) in system.nodes.iter().enumerate() {
//         let transform = match node {
//             Node::Position { pose, .. } => *pose,
//             Node::Operation { op_type, previous } => {
//                 // Get the position of the previous node
//                 let prev_pos = positions[previous.0]
//                     .expect("Previous node should have been computed");
//                 // Apply the operation transform
//                 let op_transform = eval_op_solved(op_type);
//                 prev_pos.compose(&op_transform)
//             }
//         };
//         positions[idx] = Some(transform);
//     }

//     positions.into_iter().map(|p| p.unwrap()).collect()
// }

// pub fn export_model(system: &System<Solved>) -> ExportedModel {
//     // First compute absolute positions for all nodes
//     let absolute_positions = compute_absolute_positions(system);

//     let mut nodes = Vec::with_capacity(system.nodes.len());

//     for (idx, node) in system.nodes.iter().enumerate() {
//         let node_id = NodeId(idx);
//         let name = system.get_node_name(node_id).map(|s| s.to_string());
//         let abs_pos = &absolute_positions[idx];

//         let transform = ExportedTransform {
//             pos: [
//                 abs_pos.translation.x.value(),
//                 abs_pos.translation.y.value(),
//                 abs_pos.translation.z.value(),
//             ],
//             quat: [
//                 abs_pos.rotation.w.value(),
//                 abs_pos.rotation.x.value(),
//                 abs_pos.rotation.y.value(),
//                 abs_pos.rotation.z.value(),
//             ],
//         };

//         let (node_type, previous) = match node {
//             Node::Position { .. } => ("position".to_string(), None),
//             Node::Operation { op_type, previous } => {
//                 let type_name = match op_type {
//                     OperationType::OneDofRot { .. } => "one_dof_rot",
//                     OperationType::TwoDofRot { .. } => "two_dof_rot",
//                     OperationType::ThreeDofRot { .. } => "three_dof_rot",
//                     OperationType::OneDofTrans { .. } => "one_dof_trans",
//                     OperationType::TwoDofTrans { .. } => "two_dof_trans",
//                     OperationType::ThreeDofTrans { .. } => "three_dof_trans",
//                 }.to_string();
//                 (type_name, Some(previous.0))
//             }
//         };

//         nodes.push(ExportedNode {
//             id: idx,
//             name,
//             transform,
//             node_type,
//             previous,
//         });
//     }

//     // Extract variables with their solved values
//     let mut variables = Vec::new();
//     let mut seen_vars: HashMap<usize, bool> = HashMap::new();

//     for node in &system.nodes {
//         if let Node::Operation { op_type, .. } = node {
//             let values: Vec<&SolvedValue> = match op_type {
//                 OperationType::OneDofRot { angle, .. } => vec![angle],
//                 OperationType::OneDofTrans { dist, .. } => vec![dist],
//                 OperationType::TwoDofRot { a, b } => vec![a, b],
//                 OperationType::TwoDofTrans { a, b } => vec![a, b],
//                 OperationType::ThreeDofRot { a, b, c } => vec![a, b, c],
//                 OperationType::ThreeDofTrans { a, b, c } => vec![a, b, c],
//             };

//             for value in values {
//                 let (var_id, val, status) = match value {
//                     SolvedValue::Free(var_id, v) => (var_id, *v, "free"),
//                     SolvedValue::Solved(var_id, v) => (var_id, *v, "solved"),
//                     SolvedValue::Const(var_id, v) => (var_id, *v, "const"),
//                 };

//                 if !seen_vars.contains_key(&var_id.0) {
//                     seen_vars.insert(var_id.0, true);

//                     if let Some(name) = system.get_var_name(*var_id) {
//                         variables.push(ExportedVariable {
//                             id: var_id.0,
//                             name: name.to_string(),
//                             value: val,
//                             status: status.to_string(),
//                         });
//                     }
//                 }
//             }
//         }
//     }

//     ExportedModel { nodes, variables }
// }
