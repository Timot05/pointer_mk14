// #![allow(dead_code)]

// use std::collections::{HashMap, HashSet};

// use crate::loads::{
//     LoadSystemBuildResult, LoadSystemBuilder, RotationConstraintType, TranslationConstraintType,
// };
// use crate::model::{
//     ConstraintType, Model, Operation, OperationId, PreCompilationValueType, ValueId,
// };
// use crate::rigid_transform::RigidTransform;

// pub type NodeId = String;

// #[derive(Default, Debug)]
// pub struct OperationGraph {
//     pub adjacency: HashMap<NodeId, Vec<NodeId>>,
// }

// type NodeType = HashMap<NodeId, (TranslationConstraintType, RotationConstraintType)>;

// impl OperationGraph {
//     fn ensure_node(&mut self, node: &str) {
//         self.adjacency.entry(node.to_string()).or_default();
//     }

//     fn add_edge(&mut self, a: &str, b: &str) {
//         self.adjacency
//             .entry(a.to_string())
//             .or_default()
//             .push(b.to_string());
//         self.adjacency
//             .entry(b.to_string())
//             .or_default()
//             .push(a.to_string());
//     }
// }

// pub fn build_operation_graph(model: &Model) -> OperationGraph {
//     let mut graph = OperationGraph::default();
//     let mut node_type: NodeType = HashMap::new();
//     let mut pos_terminal: HashMap<String, (NodeId, TranslationConstraintType, RotationConstraintType)> = HashMap::new();

//     // add all operation nodes as nodes in the graph
//     for op_id in model.operations.keys() {
//         graph.ensure_node(&format!("op:{op_id}"));
//     }

//     // populate the pos terminal map
//     for (pos_id, pos) in &model.positions {
//         if pos.current.is_empty() {
//             panic!("position {pos_id} has no current operations");
//         } else {
//             pos_terminal.insert(pos_id.clone(), pos.current.last().cloned().unwrap());
//         }
//     }

//     // add edges between the pos terminal nodes and the other position nodes
//     for (pos_id, pos) in &model.positions {
//         if !pos.other.is_empty() {
//             if let Some(other) = pos.other.first() {
//                 graph.add_edge(
//                     &format!("constraint:{}", pos_terminal.get(pos_id).unwrap()),
//                     pos_terminal.get(&other.position_id).unwrap(),
//                 );
//                 node_type.insert(
//                     format!("constraint:{}", pos_terminal.get(pos_id).unwrap()).to_string(),
//                     if other.constraint_type == ConstraintType::Coincidence {
//                         (TranslationConstraintType::lock_all(), RotationConstraintType::lock_all())
//                     } else {
//                         (TranslationConstraintType::lock_all(), RotationConstraintType::lock_all())
//                     },
//                 );
//             }
//             else {
//                 panic!("position {pos_id} has no other constraints");
//             }
//         }
//     }

//     for (pos_id, pos) in &model.positions {
//         let chain_nodes: Vec<NodeId> = if pos.current.is_empty() {
//             panic!("position {pos_id} has no current operations");
//         } else {
//             pos.current
//                 .iter()
//                 .map(|op_id| op_id.clone())
//                 .collect()
//         };

//         for node in &chain_nodes {
//             graph.ensure_node(node);
//         }

//         for pair in chain_nodes.windows(2) {
//             let a = &pair[0];
//             let b = &pair[1];
//             graph.add_edge(a, b);
//             node_type.insert(
//                 a.to_string(),
//                 compute_constraint_from_chain(model, a),
//             );
//         }

//         let terminal = chain_nodes.last().cloned().unwrap();
//         pos_terminal.insert(pos_id.clone(), terminal);
//     }

//     let mut constraint_counter = 0usize;
//     let add_constraint_pair = |graph: &mut OperationGraph,
//                                pos_terminal: &HashMap<String, NodeId>,
//                                a: &str,
//                                b: &str,
//                                counter: &mut usize| {
//         if let (Some(node_a), Some(node_b)) = (pos_terminal.get(a), pos_terminal.get(b)) {
//             let constraint_node = format!("constraint:{}:{}:{}", a, b, counter);
//             *counter += 1;
//             graph.ensure_node(&constraint_node);
//             graph.add_edge(&constraint_node, node_a);
//             graph.add_edge(&constraint_node, node_b);
//         }
//     };

//     for (pos_id, pos) in &model.positions {
//         if let Some(prev) = &pos.prev {
//             add_constraint_pair(
//                 &mut graph,
//                 &pos_terminal,
//                 prev,
//                 pos_id,
//                 &mut constraint_counter,
//             );
//         }

//         for other in &pos.other {
//             add_constraint_pair(
//                 &mut graph,
//                 &pos_terminal,
//                 pos_id,
//                 &other.position_id,
//                 &mut constraint_counter,
//             );
//         }
//     }

//     graph
// }

// pub fn build_load_system_from_model(model: &Model) -> Result<LoadSystemBuildResult, String> {
//     let mut builder = LoadSystemBuilder::new();

//     let zero_pose = [0.0; 6];
//     for (pos_id, pos) in &model.positions {
//         let dof_mask = compute_origin_mask(model, &pos.current);
//         builder
//             .add_tangent_origin(pos_id, zero_pose, dof_mask)
//             .map_err(|e| format!("failed to add origin {pos_id}: {e}"))?;
//     }

//     for (pos_id, pos) in &model.positions {
//         if let Some(prev) = &pos.prev {
//             let (trans, rot) = compute_constraint_from_chain(model, &pos.current);
//             builder.add_constraint(
//                 prev,
//                 RigidTransform::identity(),
//                 pos_id,
//                 RigidTransform::identity(),
//                 trans,
//                 rot,
//             );
//         }
//     }

//     let mut seen_pairs = HashSet::new();
//     for (pos_id, pos) in &model.positions {
//         for other in &pos.other {
//             let mut pair = [pos_id.clone(), other.position_id.clone()];
//             pair.sort();
//             if !seen_pairs.insert(pair.clone()) {
//                 continue;
//             }

//             let (translation_lock, rotation_lock) = convert_constraint_type(other.constraint_type);

//             builder.add_constraint(
//                 &pair[0],
//                 RigidTransform::identity(),
//                 &pair[1],
//                 RigidTransform::identity(),
//                 translation_lock,
//                 rotation_lock,
//             );
//         }
//     }

//     builder.build()
// }

// fn convert_constraint_type(
//     constraint: ConstraintType,
// ) -> (TranslationConstraintType, RotationConstraintType) {
//     match constraint {
//         ConstraintType::Coincidence => (
//             TranslationConstraintType::lock_all(),
//             RotationConstraintType::lock_all(),
//         ),
//         ConstraintType::Tangent => (
//             TranslationConstraintType::lock_all(),
//             RotationConstraintType::lock_all(),
//         ),
//     }
// }

// fn compute_origin_mask(model: &Model, ops: &[OperationId]) -> [bool; 6] {
//     let mut mask = [false; 6];
//     for op_id in ops {
//         if let Some(op) = model.operations.get(op_id) {
//             match op {
//                 Operation::Translation(trans) => {
//                     if is_value_free(model, &trans.mag) {
//                         if trans.x.abs() > 1e-9 {
//                             mask[0] = true;
//                         }
//                         if trans.y.abs() > 1e-9 {
//                             mask[1] = true;
//                         }
//                         if trans.z.abs() > 1e-9 {
//                             mask[2] = true;
//                         }
//                     }
//                 }
//                 Operation::Rotation(rot) => {
//                     if is_value_free(model, &rot.mag) {
//                         if rot.x.abs() > 1e-9 {
//                             mask[3] = true;
//                         }
//                         if rot.y.abs() > 1e-9 {
//                             mask[4] = true;
//                         }
//                         if rot.z.abs() > 1e-9 {
//                             mask[5] = true;
//                         }
//                     }
//                 }
//             }
//         }
//     }
//     mask
// }

// fn compute_constraint_from_chain(
//     model: &Model,
//     op: &OperationId,
// ) -> (TranslationConstraintType, RotationConstraintType) {
//     let mut lock_trans = [true, true, true];
//     let mut lock_rot = [true, true, true];

//     match op {
//         Operation::Translation(trans) => {
//             if is_value_free(model, &trans.mag) {
//                 if trans.x.abs() > 1e-9 {
//                     lock_trans[0] = false;
//                 }
//                 if trans.y.abs() > 1e-9 {
//                     lock_trans[1] = false;
//                 }
//                 if trans.z.abs() > 1e-9 {
//                     lock_trans[2] = false;
//                 }
//             }
//         }
//         Operation::Rotation(rot) => {
//             if is_value_free(model, &rot.mag) {
//                 if rot.x.abs() > 1e-9 {
//                     lock_rot[0] = false;
//                 }
//                 if rot.y.abs() > 1e-9 {
//                     lock_rot[1] = false;
//                 }
//                 if rot.z.abs() > 1e-9 {
//                     lock_rot[2] = false;
//                 }
//             }
//         }
//     }

//     (
//         TranslationConstraintType::locked(lock_trans[0], lock_trans[1], lock_trans[2]),
//         RotationConstraintType::locked(lock_rot[0], lock_rot[1], lock_rot[2]),
//     )
// }

// fn is_value_free(model: &Model, value_id: &ValueId) -> bool {
//     model
//         .physical_values
//         .get(value_id)
//         .map(|entry| !matches!(entry.value.0, PreCompilationValueType::Set(_)))
//         .unwrap_or(false)
// }
