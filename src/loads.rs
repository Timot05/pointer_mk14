// use crate::dual::{self, Dual};
// use crate::quaternion::Quaternion;
// use crate::rigid_transform::{self, RigidTransform};
// use crate::translation::Translation as DualTranslation;
// use nalgebra::linalg::SVD;
// use nalgebra::{DMatrix, DVector};
// use std::collections::{HashMap, HashSet};

// use crate::model::{
//     ConstraintStatus, ConstraintType, InputType, Node, NodeId, OperationType, Solved, SolvedValue,
//     System, VarId,
// };
// use crate::runtime::RuntimeReport;
// use serde::Deserialize;

// #[derive(Deserialize)]
// pub struct LoadConfig {
//     pub operation_statuses: HashMap<String, ConstraintStatus>,
// }

// /// Resulting force/torque components projected onto each fixed operation's DOF space.
// /// For 1-DOF operations, this is a single value; for 2/3-DOF it's a vector.
// pub fn compute_fixed_operation_forces(
//     system: &System<Solved>,
//     load_config: &LoadConfig,
//     runtime_report: Option<&RuntimeReport>,
// ) -> Result<HashMap<String, Vec<f64>>, String> {
//     let moving_ops: Option<HashSet<NodeId>> = runtime_report.map(|report| {
//         report
//             .moving_operations
//             .iter()
//             .copied()
//             .collect::<HashSet<_>>()
//     });
//     let node_statuses = build_node_statuses_from_load_config(system, load_config)?;
//     let node_status = |node_id: NodeId| {
//         node_statuses
//             .get(&node_id)
//             .cloned()
//             .unwrap_or(ConstraintStatus::Passive)
//     };

//     let plan = build_constraint_plan(system, &node_status, moving_ops.as_ref())?;
//     let residual_fn = build_residual_from_plan(system, &plan);
//     let zero_vector = get_zero_vector(&plan.input_vector_ids);
//     let jacobian = dual::jacobian(&residual_fn, &zero_vector)
//         .map_err(|err| format!("failed to compute jacobian: {err}"))?;
//     let generalized_forces = build_generalized_forces(system, &plan.input_vector_ids, &node_status);
//     let lambda = solve_lagrange_multipliers(&jacobian, &generalized_forces)?;

//     let mut output = HashMap::new();
//     for row in &plan.rows {
//         let status = node_status(row.first);
//         if !matches!(status, ConstraintStatus::Fixed) {
//             continue;
//         }
//         let Node::Operation { op_type, .. } = &system.nodes[row.first.0] else {
//             continue;
//         };

//         if row.row_len < 6 {
//             continue;
//         }
//         let slice = &lambda[row.row_start..row.row_start + 6];
//         let force = [slice[0], slice[1], slice[2]];
//         let torque = [slice[3], slice[4], slice[5]];

//         let projected = project_wrench(op_type, &force, &torque);
//         let name = system
//             .node_names
//             .get(&row.first)
//             .cloned()
//             .unwrap_or_else(|| format!("node{}", row.first.0));
//         output.insert(name, projected);
//     }

//     Ok(output)
// }

// fn project_wrench(op: &OperationType<SolvedValue>, force: &[f64; 3], torque: &[f64; 3]) -> Vec<f64> {
//     match op {
//         OperationType::OneDofTrans { axis, .. } => {
//             let axis_norm = normalize3f(axis[0], axis[1], axis[2]);
//             vec![axis_norm.0 * force[0] + axis_norm.1 * force[1] + axis_norm.2 * force[2]]
//         }
//         OperationType::TwoDofTrans { .. } => vec![force[0], force[1]],
//         OperationType::ThreeDofTrans { .. } => vec![force[0], force[1], force[2]],
//         OperationType::OneDofRot { axis, .. } => {
//             let axis_norm = normalize3f(axis[0], axis[1], axis[2]);
//             vec![axis_norm.0 * torque[0] + axis_norm.1 * torque[1] + axis_norm.2 * torque[2]]
//         }
//         OperationType::TwoDofRot { .. } => vec![torque[0], torque[1]],
//         OperationType::ThreeDofRot { .. } => vec![torque[0], torque[1], torque[2]],
//     }
// }

// pub fn build_node_statuses_from_load_config(
//     system: &System<Solved>,
//     load_config: &LoadConfig,
// ) -> Result<HashMap<NodeId, ConstraintStatus>, String> {
//     let mut name_to_node_id = HashMap::new();
//     for (node_id, name) in &system.node_names {
//         if name_to_node_id.insert(name.as_str(), *node_id).is_some() {
//             return Err(format!("duplicate node name '{name}'"));
//         }
//     }

//     for name in load_config.operation_statuses.keys() {
//         let Some(node_id) = name_to_node_id.get(name.as_str()) else {
//             return Err(format!("load operation '{name}' not found in system nodes"));
//         };
//         match &system.nodes[node_id.0] {
//             Node::Operation { .. } => {}
//             Node::Position { .. } => {
//                 return Err(format!(
//                     "load operation '{name}' refers to a Position node; only Operation nodes can be fixed/passive"
//                 ));
//             }
//         }
//     }

//     let mut statuses = HashMap::new();
//     for (idx, node) in system.nodes.iter().enumerate() {
//         let status = match node {
//             Node::Position { .. } => ConstraintStatus::Fixed,
//             Node::Operation { .. } => ConstraintStatus::Passive,
//         };
//         statuses.insert(NodeId(idx), status);
//     }

//     for (name, status) in &load_config.operation_statuses {
//         let node_id = name_to_node_id[name.as_str()];
//         statuses.insert(node_id, status.clone());
//     }

//     Ok(statuses)
// }

// // -------------------------
// // float vec helpers
// // -------------------------

// #[allow(dead_code)]
// fn dot3f(ax: f64, ay: f64, az: f64, bx: f64, by: f64, bz: f64) -> f64 {
//     ax * bx + ay * by + az * bz
// }

// fn cross3f(ax: f64, ay: f64, az: f64, bx: f64, by: f64, bz: f64) -> (f64, f64, f64) {
//     (
//         ay * bz - az * by,
//         az * bx - ax * bz,
//         ax * by - ay * bx,
//     )
// }

// fn norm3f(x: f64, y: f64, z: f64) -> f64 {
//     (x * x + y * y + z * z).sqrt()
// }

// fn normalize3f(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
//     let n = norm3f(x, y, z);
//     if n == 0.0 {
//         panic!("zero-length axis");
//     }
//     (x / n, y / n, z / n)
// }

// /// Build an orthonormal basis (u,v,w) where w is the normalized axis.
// /// u and v span the plane perpendicular to w.
// fn basis_from_axis(axis: (f64, f64, f64)) -> ((f64, f64, f64), (f64, f64, f64), (f64, f64, f64)) {
//     let w = normalize3f(axis.0, axis.1, axis.2);
//     // pick a helper not parallel to w
//     let h = if w.0.abs() < 0.9 {
//         (1.0, 0.0, 0.0)
//     } else {
//         (0.0, 1.0, 0.0)
//     };
//     let cross_result = cross3f(w.0, w.1, w.2, h.0, h.1, h.2);
//     let u = normalize3f(cross_result.0, cross_result.1, cross_result.2);
//     let v = cross3f(w.0, w.1, w.2, u.0, u.1, u.2);
//     (u, v, w)
// }

// // -------------------------
// // Dual dot with constant float basis
// // -------------------------

// fn dot3_dual_const(bx: f64, by: f64, bz: f64, v: &[Dual]) -> Dual {
//     Dual::constant(bx) * v[0] + Dual::constant(by) * v[1] + Dual::constant(bz) * v[2]
// }

// fn rotate_vec_by_quat(q: &Quaternion, v: &[Dual; 3]) -> [Dual; 3] {
//     q.rotate(v)
// }

// /// Full 6D error [dt; dr] but expressed in `frame` coordinates
// fn error6_in_frame(
//     frame: &RigidTransform,
//     a: &RigidTransform,
//     b: &RigidTransform,
// ) -> [Dual; 6] {
//     let e6 = rigid_transform::error_between(a, b); // [dx dy dz rx ry rz] (world-ish)

//     let inv_frame_rot = frame.rotation.conjugate();

//     let dt_w = [e6[0], e6[1], e6[2]];
//     let dr_w = [e6[3], e6[4], e6[5]];

//     let dt_l = rotate_vec_by_quat(&inv_frame_rot, &dt_w);
//     let dr_l = rotate_vec_by_quat(&inv_frame_rot, &dr_w);

//     [dt_l[0], dt_l[1], dt_l[2], dr_l[0], dr_l[1], dr_l[2]]
// }

// pub fn error_between_constrained(
//     frame: &RigidTransform,
//     ct: &ConstraintType,
//     cs: &ConstraintStatus,
//     a: &RigidTransform,
//     b: &RigidTransform,
// ) -> Vec<Dual> {
//     let e6 = error6_in_frame(frame, a, b);
//     let dt = [e6[0], e6[1], e6[2]];
//     let dr = [e6[3], e6[4], e6[5]];

//     // If Fixed, constrain all DOFs (use FixedPosition)
//     // Active and Passive use the actual constraint type
//     let effective_ct = match cs {
//         ConstraintStatus::Fixed => &ConstraintType::FixedPosition,
//         ConstraintStatus::Passive | ConstraintStatus::Active(_) => ct,
//     };

//     match effective_ct {
//         ConstraintType::FixedPosition => vec![dt[0], dt[1], dt[2], dr[0], dr[1], dr[2]],
//         ConstraintType::ThreeDofRot => {
//             // rotation free => constrain translation only
//             vec![dt[0], dt[1], dt[2]]
//         }
//         ConstraintType::TwoDofRot => {
//             // free Rx,Ry (in joint frame) => constrain translation + Rz
//             vec![dt[0], dt[1], dt[2], dr[2]]
//         }
//         ConstraintType::OneDofRot { axis } => {
//             // free rotation about axis => constrain the two components perpendicular to axis
//             let (u, v, _w) = basis_from_axis((axis[0], axis[1], axis[2]));
//             let r_u = dot3_dual_const(u.0, u.1, u.2, &dr);
//             let r_v = dot3_dual_const(v.0, v.1, v.2, &dr);
//             vec![dt[0], dt[1], dt[2], r_u, r_v]
//         }
//         ConstraintType::ThreeDofTrans => {
//             // translation free => constrain rotation only
//             vec![dr[0], dr[1], dr[2]]
//         }
//         ConstraintType::TwoDofTrans => {
//             // free Tx,Ty (in joint frame) => constrain Tz + rotation
//             vec![dt[2], dr[0], dr[1], dr[2]]
//         }
//         ConstraintType::OneDofTrans { axis } => {
//             // free translation along axis => constrain the two components perpendicular to axis
//             let (u, v, _w) = basis_from_axis((axis[0], axis[1], axis[2]));
//             let t_u = dot3_dual_const(u.0, u.1, u.2, &dt);
//             let t_v = dot3_dual_const(v.0, v.1, v.2, &dt);
//             vec![t_u, t_v, dr[0], dr[1], dr[2]]
//         }
//     }
// }

// fn get_value(value: &SolvedValue) -> f64 {
//     match value {
//         SolvedValue::Free(_, f) | SolvedValue::Solved(_, f) | SolvedValue::Const(_, f) => *f,
//     }
// }

// pub fn op_to_rigid_transform(op: &OperationType<SolvedValue>) -> RigidTransform {
//     match op {
//         OperationType::OneDofRot { axis, angle } => {
//             let angle_val = Dual::constant(get_value(angle));
//             let axis_norm = normalize3f(axis[0], axis[1], axis[2]);
//             let half_angle = angle_val / Dual::constant(2.0);
//             let w = half_angle.cos();
//             let sin_half = half_angle.sin();
//             let quat = Quaternion::new(
//                 w,
//                 sin_half * Dual::constant(axis_norm.0),
//                 sin_half * Dual::constant(axis_norm.1),
//                 sin_half * Dual::constant(axis_norm.2),
//             );
//             RigidTransform::from_rotation(quat)
//         }
//         OperationType::TwoDofRot { a, b } => {
//             RigidTransform::from_rotation(Quaternion::exp(&[
//                 Dual::constant(get_value(a)),
//                 Dual::constant(get_value(b)),
//                 Dual::constant(0.0),
//             ]))
//         }
//         OperationType::ThreeDofRot { a, b, c } => {
//             RigidTransform::from_rotation(Quaternion::exp(&[
//                 Dual::constant(get_value(a)),
//                 Dual::constant(get_value(b)),
//                 Dual::constant(get_value(c)),
//             ]))
//         }
//         OperationType::OneDofTrans { axis, dist } => {
//             let axis_norm = normalize3f(axis[0], axis[1], axis[2]);
//             let displacement = get_value(dist);
//             RigidTransform::from_translation(DualTranslation::new(
//                 Dual::constant(axis_norm.0 * displacement),
//                 Dual::constant(axis_norm.1 * displacement),
//                 Dual::constant(axis_norm.2 * displacement),
//             ))
//         }
//         OperationType::TwoDofTrans { a, b } => {
//             RigidTransform::from_translation(DualTranslation::new(
//                 Dual::constant(get_value(a)),
//                 Dual::constant(get_value(b)),
//                 Dual::constant(0.0),
//             ))
//         }
//         OperationType::ThreeDofTrans { a, b, c } => {
//             RigidTransform::from_translation(DualTranslation::new(
//                 Dual::constant(get_value(a)),
//                 Dual::constant(get_value(b)),
//                 Dual::constant(get_value(c)),
//             ))
//         }
//     }
// }

// pub fn is_op_free(
//     node_id: NodeId,
//     op: &OperationType<SolvedValue>,
//     moving_ops: Option<&HashSet<NodeId>>,
// ) -> bool {
//     if let Some(moving_ops) = moving_ops {
//         return moving_ops.contains(&node_id);
//     }
//     let is_free_value =
//         |v: &SolvedValue| matches!(v, SolvedValue::Free(_, _) | SolvedValue::Solved(_, _));
//     match op {
//         OperationType::OneDofRot { angle, .. } => is_free_value(angle),
//         OperationType::TwoDofRot { a, b } => {
//             is_free_value(a) && is_free_value(b)
//         }
//         OperationType::ThreeDofRot { a, b, c } => {
//             is_free_value(a) && is_free_value(b) && is_free_value(c)
//         }
//         OperationType::OneDofTrans { dist, .. } => is_free_value(dist),
//         OperationType::TwoDofTrans { a, b } => {
//             is_free_value(a) && is_free_value(b)
//         }
//         OperationType::ThreeDofTrans { a, b, c } => {
//             is_free_value(a) && is_free_value(b) && is_free_value(c)
//         }
//     }
// }

// /// Create the list of all input nodes and the list of constraints
// fn collect_constraints(
//     system: &System<Solved>,
//     moving_ops: Option<&HashSet<NodeId>>,
// ) -> (Vec<NodeId>, Vec<(NodeId, NodeId, ConstraintType)>) {
//     // Free operation nodes
//     let free_node_ids: Vec<NodeId> = system
//         .nodes
//         .iter()
//         .enumerate()
//         .filter_map(|(idx, n)| match n {
//             Node::Position { .. } => None,
//             Node::Operation { op_type, .. } => {
//                 let node_id = NodeId(idx);
//                 if is_op_free(node_id, op_type, moving_ops) {
//                     Some(node_id)
//                 } else {
//                     None
//                 }
//             }
//         })
//         .collect();

//     // Position nodes (including origin)
//     let position_node_ids: Vec<NodeId> = system
//         .nodes
//         .iter()
//         .enumerate()
//         .filter_map(|(idx, n)| match n {
//             Node::Position { .. } => Some(NodeId(idx)),
//             _ => None,
//         })
//         .collect();

//     let input_node_ids: Vec<NodeId> = [free_node_ids, position_node_ids].concat();

//     // Find ancestors for each node
//     let find_ancestors = |node_id: NodeId| -> Vec<NodeId> {
//         match &system.nodes[node_id.0] {
//             Node::Position { previous, .. } => previous.clone(),
//             Node::Operation { .. } => vec![node_id],
//         }
//     };

//     // Get constraint type for a node
//     let get_constraint_type = |node_id: NodeId| -> ConstraintType {
//         match &system.nodes[node_id.0] {
//             Node::Position { .. } => ConstraintType::FixedPosition,
//             Node::Operation { op_type, .. } => match op_type {
//                 OperationType::OneDofRot { axis, .. } => {
//                     ConstraintType::OneDofRot { axis: axis.clone() }
//                 }
//                 OperationType::TwoDofRot { .. } => ConstraintType::TwoDofRot,
//                 OperationType::ThreeDofRot { .. } => ConstraintType::ThreeDofRot,
//                 OperationType::OneDofTrans { axis, .. } => {
//                     ConstraintType::OneDofTrans { axis: axis.clone() }
//                 }
//                 OperationType::TwoDofTrans { .. } => ConstraintType::TwoDofTrans,
//                 OperationType::ThreeDofTrans { .. } => ConstraintType::ThreeDofTrans,
//             },
//         }
//     };

//     // Build constraints: for each input node, create constraints with its ancestors
//     // For position nodes with no ancestors (like origin), create a self-constraint to world frame
//     let constraints: Vec<(NodeId, NodeId, ConstraintType)> = input_node_ids
//         .iter()
//         .flat_map(|&node_id| {
//             let ancestors = find_ancestors(node_id);
//             if ancestors.is_empty() {
//                 // Position node with no previous - constrain to world frame (self-constraint)
//                 vec![(node_id, node_id, ConstraintType::FixedPosition)]
//             } else {
//                 ancestors
//                     .into_iter()
//                     .map(|ancestor_id| (node_id, ancestor_id, get_constraint_type(node_id)))
//                     .collect()
//             }
//         })
//         .collect();

//     (input_node_ids, constraints)
// }

// #[derive(Clone, Debug)]
// pub struct RowSpec {
//     pub row_start: usize,
//     pub row_len: usize,
//     pub first: NodeId,
//     pub second: NodeId,
//     pub original_ct: ConstraintType,
//     pub effective_ct: ConstraintType,
//     pub labels: Vec<String>,
// }

// #[derive(Clone, Debug)]
// pub struct ConstraintPlan {
//     pub input_vector_ids: Vec<NodeId>,
//     pub constraints: Vec<(NodeId, NodeId, ConstraintType)>,
//     pub rows: Vec<RowSpec>,
//     pub total_rows: usize,
//     pub moving_ops: Option<HashSet<NodeId>>,
// }

// pub fn build_constraint_plan<F>(
//     system: &System<Solved>,
//     node_statuses: &F,
//     moving_ops: Option<&HashSet<NodeId>>,
// ) -> Result<ConstraintPlan, String>
// where
//     F: Fn(NodeId) -> ConstraintStatus,
// {
//     let (input_vector_ids, constraints) = collect_constraints(system, moving_ops);

//     let mut rows = Vec::new();
//     let mut row_start = 0usize;

//     for (first, second, ct) in constraints.iter().cloned() {
//         let status = node_statuses(first);
//         let effective_ct = match status {
//             ConstraintStatus::Fixed => ConstraintType::FixedPosition,
//             ConstraintStatus::Passive | ConstraintStatus::Active(_) => ct.clone(),
//         };
//         let labels = constraint_component_labels(&effective_ct);
//         let row_len = labels.len();

//         rows.push(RowSpec {
//             row_start,
//             row_len,
//             first,
//             second,
//             original_ct: ct,
//             effective_ct,
//             labels,
//         });
//         row_start += row_len;
//     }

//     Ok(ConstraintPlan {
//         input_vector_ids,
//         constraints,
//         rows,
//         total_rows: row_start,
//         moving_ops: moving_ops.cloned(),
//     })
// }

// pub fn constraint_component_labels(ct: &ConstraintType) -> Vec<String> {
//     match ct {
//         ConstraintType::FixedPosition => vec!["x".to_string(), "y".to_string(), "z".to_string(), "rx".to_string(), "ry".to_string(), "rz".to_string()],
//         ConstraintType::ThreeDofRot => vec!["x".to_string(), "y".to_string(), "z".to_string()],
//         ConstraintType::TwoDofRot => vec!["x".to_string(), "y".to_string(), "z".to_string(), "rz".to_string()],
//         ConstraintType::OneDofRot { .. } => vec!["x".to_string(), "y".to_string(), "z".to_string(), "r_perp1".to_string(), "r_perp2".to_string()],
//         ConstraintType::ThreeDofTrans => vec!["rx".to_string(), "ry".to_string(), "rz".to_string()],
//         ConstraintType::TwoDofTrans => vec!["z".to_string(), "rx".to_string(), "ry".to_string(), "rz".to_string()],
//         ConstraintType::OneDofTrans { .. } => vec!["t_perp1".to_string(), "t_perp2".to_string(), "rx".to_string(), "ry".to_string(), "rz".to_string()],
//     }
// }

// /// Print the Jacobian matrix with labeled rows and columns for debugging.
// /// Each input node has 6 DOFs (x, y, z, rx, ry, rz).
// pub fn print_jacobian(
//     jacobian: &[Vec<f64>],
//     input_names: &[String],
//     output_names: &[String],
// ) {
//     // Expand input names to 6 DOFs each
//     let dof_labels = ["x", "y", "z", "rx", "ry", "rz"];
//     let col_labels: Vec<String> = input_names
//         .iter()
//         .flat_map(|name| dof_labels.iter().map(move |dof| format!("{}_{}", name, dof)))
//         .collect();

//     // Print header
//     print!("{:>20} |", "");
//     for label in &col_labels {
//         print!("{:>10}", label);
//     }
//     println!();

//     // Print separator
//     print!("{:->20}-+", "");
//     for _ in &col_labels {
//         print!("{:->10}", "");
//     }
//     println!();

//     // Print rows
//     for (i, row) in jacobian.iter().enumerate() {
//         let row_label = output_names.get(i).map(|s| s.as_str()).unwrap_or("?");
//         print!("{:>20} |", row_label);
//         for val in row {
//             if val.abs() < 1e-10 {
//                 print!("{:>10}", ".");
//             } else {
//                 print!("{:>10.3}", val);
//             }
//         }
//         println!();
//     }
// }

// /// Print reaction forces (Lagrange multipliers) with labeled rows for debugging.
// pub fn print_reactions(
//     reactions: &[f64],
//     output_names: &[String],
// ) {
//     println!("{:>25} | {:>12}", "Constraint", "Reaction");
//     println!("{:->25}-+-{:->12}", "", "");

//     for (i, &val) in reactions.iter().enumerate() {
//         let label = output_names.get(i).map(|s| s.as_str()).unwrap_or("?");
//         if val.abs() < 1e-10 {
//             println!("{:>25} | {:>12}", label, ".");
//         } else {
//             println!("{:>25} | {:>12.4}", label, val);
//         }
//     }
// }

// /// Print generalized forces with labeled rows for debugging.
// /// Each input node has 6 DOFs (fx, fy, fz, mx, my, mz).
// pub fn print_generalized_forces(
//     forces: &[f64],
//     input_names: &[String],
// ) {
//     let dof_labels = ["fx", "fy", "fz", "mx", "my", "mz"];

//     println!("{:>20} | {:>12}", "DOF", "Force");
//     println!("{:->20}-+-{:->12}", "", "");

//     for (node_idx, name) in input_names.iter().enumerate() {
//         for (dof_idx, dof) in dof_labels.iter().enumerate() {
//             let idx = node_idx * 6 + dof_idx;
//             let val = forces.get(idx).copied().unwrap_or(0.0);
//             let label = format!("{}_{}", name, dof);
//             if val.abs() < 1e-10 {
//                 println!("{:>20} | {:>12}", label, ".");
//             } else {
//                 println!("{:>20} | {:>12.4}", label, val);
//             }
//         }
//     }
// }

// /// Create the names of the residual input variables and the constraint outputs
// pub fn name_vectors_from_plan(
//     system: &System<Solved>,
//     plan: &ConstraintPlan,
// ) -> (Vec<String>, Vec<String>) {
//     let get_name = |node_id: NodeId| -> String {
//         system.node_names.get(&node_id)
//             .map(|name| name.clone())
//             .unwrap_or_else(|| format!("node{}", node_id.0))
//     };

//     let input_names: Vec<String> = plan.input_vector_ids.iter().map(|&id| get_name(id)).collect();
//     let output_names: Vec<String> = plan
//         .rows
//         .iter()
//         .flat_map(|row| {
//             let base_name = format!("{} - {}", get_name(row.first), get_name(row.second));
//             row.labels
//                 .iter()
//                 .map(move |comp| format!("{}_{}", base_name, comp))
//         })
//         .collect();

//     (input_names, output_names)
// }

// /// Get tangent space representation for a node from the input vector
// pub fn get_tangent(
//     input_vector_ids: &[NodeId],
//     input_vector_values: &[Dual],
//     id: NodeId,
// ) -> RigidTransform {
//     match input_vector_ids.iter().position(|&x| x == id) {
//         Some(index) => {
//             let position = index * 6;
//             let tangent = [
//                 input_vector_values[position],
//                 input_vector_values[position + 1],
//                 input_vector_values[position + 2],
//                 input_vector_values[position + 3],
//                 input_vector_values[position + 4],
//                 input_vector_values[position + 5],
//             ];
//             RigidTransform::from_tangent(&tangent)
//         }
//         None => {
//             // Node not in input vector - return identity (no disturbance)
//             RigidTransform::identity()
//         }
//     }
// }

// /// Get exact position of a node (without disturbances)
// pub fn get_pos_exact(system: &System<Solved>, node_id: NodeId) -> RigidTransform {
//     match &system.nodes[node_id.0] {
//         Node::Position { pose, .. } => *pose,
//         Node::Operation { op_type, previous } => {
//             let prev_pos = get_pos_exact(system, *previous);
//             prev_pos.compose(&op_to_rigid_transform(op_type))
//         }
//     }
// }

// /// Get position with disturbances applied
// pub fn get_pos_disturbed(
//     system: &System<Solved>,
//     disturbed_tfms: &dyn Fn(NodeId) -> RigidTransform,
//     moving_ops: Option<&HashSet<NodeId>>,
//     node_id: NodeId,
// ) -> RigidTransform {
//     match &system.nodes[node_id.0] {
//         Node::Position { pose, .. } => pose.compose(&disturbed_tfms(node_id)),
//         Node::Operation { op_type, previous } => {
//             if is_op_free(node_id, op_type, moving_ops) {
//                 // free operation
//                 let last_tfm = get_pos_exact(system, *previous).compose(&op_to_rigid_transform(op_type));
//                 last_tfm.compose(&disturbed_tfms(node_id))
//             } else {
//                 // fixed operation
//                 get_pos_disturbed(system, disturbed_tfms, moving_ops, *previous)
//                     .compose(&op_to_rigid_transform(op_type))
//             }
//         }
//     }
// }

// /// Get position at the tail (after the operation/disturbance)
// pub fn get_pos_disturbed_tail(
//     system: &System<Solved>,
//     disturbed_tfms: &dyn Fn(NodeId) -> RigidTransform,
//     moving_ops: Option<&HashSet<NodeId>>,
//     node_id: NodeId,
// ) -> RigidTransform {
//     match &system.nodes[node_id.0] {
//         Node::Position { pose, .. } => pose.compose(&disturbed_tfms(node_id)),
//         Node::Operation { op_type, previous } => {
//             get_pos_disturbed(system, disturbed_tfms, moving_ops, *previous)
//                 .compose(&op_to_rigid_transform(op_type))
//         }
//     }
// }

// /// Build disturbance vector from input vector IDs and disturbance function
// pub fn build_disturbance_vector(
//     input_vector_ids: &[NodeId],
//     disturbances: &dyn Fn(NodeId) -> RigidTransform,
// ) -> Vec<Dual> {
//     input_vector_ids
//         .iter()
//         .flat_map(|&id| {
//             let log = disturbances(id).log();
//             vec![log[0], log[1], log[2], log[3], log[4], log[5]]
//         })
//         .collect()
// }

// /// Get zero vector for input vector IDs
// pub fn get_zero_vector(input_vector_ids: &[NodeId]) -> Vec<Dual> {
//     vec![Dual::constant(0.0); 6 * input_vector_ids.len()]
// }

// /// Build residual function from a prepared constraint plan.
// pub fn build_residual_from_plan<'a>(
//     system: &'a System<Solved>,
//     plan: &'a ConstraintPlan,
// ) -> impl Fn(&[Dual]) -> Vec<Dual> + 'a {
//     move |q: &[Dual]| -> Vec<Dual> {
//         let get_tangent_fn = |id: NodeId| get_tangent(&plan.input_vector_ids, q, id);
//         let moving_ops = plan.moving_ops.as_ref();
//         let get_tail = |node_id| {
//             get_pos_disturbed_tail(system, &get_tangent_fn, moving_ops, node_id)
//         };
//         let get_disturbed = |node_id| {
//             get_pos_disturbed(system, &get_tangent_fn, moving_ops, node_id)
//         };

//         plan.rows
//             .iter()
//             .flat_map(|row| {
//                 // Check if this is a position node self-constraint (no previous)
//                 let is_position_self_constraint = row.first == row.second
//                     && matches!(&system.nodes[row.first.0], Node::Position { previous, .. } if previous.is_empty());

//                 if is_position_self_constraint {
//                     // Position self-constraint: compare disturbed position against exact (undisturbed) pose
//                     // This constrains the position to stay at its original pose in world frame
//                     let frame = get_pos_exact(system, row.first);
//                     error_between_constrained(
//                         &frame,
//                         &row.effective_ct,
//                         &ConstraintStatus::Passive,
//                         &get_tail(row.first),
//                         &get_pos_exact(system, row.second),
//                     )
//                 } else {
//                     // Regular constraint (including operation self-constraints):
//                     // compare tail of first against disturbed second
//                     let frame = get_disturbed(row.second);
//                     error_between_constrained(
//                         &frame,
//                         &row.effective_ct,
//                         &ConstraintStatus::Passive,
//                         &get_tail(row.first),
//                         &get_disturbed(row.second),
//                     )
//                 }
//             })
//             .collect()
//     }
// }


// /// Build generalized forces vector from node statuses
// ///
// /// For each input node, extracts the load from Active status or returns zeros for Passive/Fixed.
// /// The output is a 6-DOF vector per node [fx, fy, fz, mx, my, mz] in the tangent space.
// /// Position nodes always return zeros (they don't generate forces).
// pub fn build_generalized_forces<F>(
//     system: &System<Solved>,
//     input_vector_ids: &[NodeId],
//     node_statuses: &F,
// ) -> Vec<f64>
// where
//     F: Fn(NodeId) -> ConstraintStatus,
// {
//     input_vector_ids
//         .iter()
//         .flat_map(|&node_id| {
//             // Position nodes always return zeros
//             if matches!(&system.nodes[node_id.0], Node::Position { .. }) {
//                 return vec![0.0; 6];
//             }

//             match node_statuses(node_id) {
//                 ConstraintStatus::Active(input) => {
//                     match &system.nodes[node_id.0] {
//                         Node::Operation { op_type, .. } => {
//                             input_to_generalized_force(op_type, &input)
//                         }
//                         Node::Position { .. } => unreachable!(),
//                     }
//                 }
//                 ConstraintStatus::Passive | ConstraintStatus::Fixed => vec![0.0; 6],
//             }
//         })
//         .collect()
// }

// /// Convert an InputType to a 6-DOF generalized force vector based on operation type
// fn input_to_generalized_force(op: &OperationType<SolvedValue>, input: &InputType) -> Vec<f64> {
//     match (op, input) {
//         // Rotation operations -> torques in rotation DOFs
//         (OperationType::OneDofRot { axis, .. }, InputType::OneDofInput(torque)) => {
//             let axis_norm = normalize3f(axis[0], axis[1], axis[2]);
//             vec![0.0, 0.0, 0.0, axis_norm.0 * torque, axis_norm.1 * torque, axis_norm.2 * torque]
//         }
//         (OperationType::TwoDofRot { .. }, InputType::TwoDofInput(a, b)) => {
//             vec![0.0, 0.0, 0.0, *a, *b, 0.0]
//         }
//         (OperationType::ThreeDofRot { .. }, InputType::ThreeDofInput(a, b, c)) => {
//             vec![0.0, 0.0, 0.0, *a, *b, *c]
//         }
//         // Translation operations -> forces in translation DOFs
//         (OperationType::OneDofTrans { axis, .. }, InputType::OneDofInput(force)) => {
//             let axis_norm = normalize3f(axis[0], axis[1], axis[2]);
//             vec![axis_norm.0 * force, axis_norm.1 * force, axis_norm.2 * force, 0.0, 0.0, 0.0]
//         }
//         (OperationType::TwoDofTrans { .. }, InputType::TwoDofInput(a, b)) => {
//             vec![*a, *b, 0.0, 0.0, 0.0, 0.0]
//         }
//         (OperationType::ThreeDofTrans { .. }, InputType::ThreeDofInput(a, b, c)) => {
//             vec![*a, *b, *c, 0.0, 0.0, 0.0]
//         }
//         // Mismatched input type for operation - return zeros
//         _ => vec![0.0; 6],
//     }
// }

// /// Solve for Lagrange multipliers (reaction loads)
// pub fn solve_lagrange_multipliers(
//     jacobian: &[Vec<f64>],
//     generalized_forces: &[f64],
// ) -> Result<Vec<f64>, String> {
//     if jacobian.is_empty() {
//         return Ok(Vec::new());
//     }

//     let rows = jacobian.len();
//     let cols = jacobian[0].len();

//     if generalized_forces.len() != cols {
//         return Err(format!(
//             "expected {} generalized forces, got {}",
//             cols,
//             generalized_forces.len()
//         ));
//     }

//     // Check if all rows have the same length
//     if jacobian.iter().any(|row| row.len() != cols) {
//         return Err("jacobian rows have inconsistent lengths".to_string());
//     }

//     // Build matrix from jacobian
//     let mut data = Vec::with_capacity(rows * cols);
//     for row in jacobian {
//         data.extend_from_slice(row);
//     }

//     let j_mat = DMatrix::from_row_slice(rows, cols, &data);
//     let jt = j_mat.transpose();

//     // Compute lhs = J * J^T
//     let lhs = &j_mat * &jt;

//     // Compute rhs = -J * q
//     let q_vec = DVector::from_iterator(cols, generalized_forces.iter().copied());
//     let rhs = -(&j_mat * &q_vec);

//     // Solve linear system: lhs * lambda = rhs using SVD for robustness with rank-deficient systems
//     let svd = SVD::new(lhs.clone(), true, true);
//     let epsilon = 1e-10; // threshold for treating singular values as zero
//     match svd.solve(&rhs, epsilon) {
//         Ok(lambda) => {
//             // Check residual
//             let residual = &lhs * &lambda - &rhs;
//             let residual_norm = residual.norm();
//             let rhs_norm = rhs.norm().max(1e-10);
//             if residual_norm / rhs_norm < 1e-5 {
//                 Ok(lambda.iter().copied().collect())
//             } else {
//                 Err(format!("invalid solution, relative residual = {}", residual_norm / rhs_norm))
//             }
//         }
//         Err(_) => Err("failed to solve for reaction loads".to_string()),
//     }
// }

// #[cfg(test)]
// mod tests {
//     use super::*;
//     use std::collections::HashMap;

//     /// Test basic load analysis with Fixed/Passive/Active nodes
//     ///
//     /// System structure:
//     /// origin (fixed) -> op1 (1DOF trans X, fixed) -> opfixed (1DOF trans Y, set) -> op2 (1DOF trans Z, passive) -> cap (position, active with force)
//     #[test]
//     fn test_load_analysis_with_constraint_status() {
//         // Build the system: a simple chain with translations in X, Y, Z
//         let origin = Node::Position {
//             pose: RigidTransform::identity(),
//             previous: vec![],
//         };

//         // op1: free translation along X axis
//         let op1 = Node::Operation {
//             op_type: OperationType::OneDofTrans {
//                 axis: [1.0, 0.0, 0.0],
//                 dist: SolvedValue::Free(VarId(0), 1.0),
//             },
//             previous: NodeId(0),
//         };

//         // opfixed: fixed translation along Y axis (not a solver DOF)
//         let opfixed = Node::Operation {
//             op_type: OperationType::OneDofTrans {
//                 axis: [1.0, 0.0, 0.0],
//                 dist: SolvedValue::Const(VarId(0), 1.0),
//             },
//             previous: NodeId(1),
//         };

//         // op2: free translation along Z axis
//         let op2 = Node::Operation {
//             op_type: OperationType::OneDofTrans {
//                 axis: [0.0, 0.0, 1.0],
//                 dist: SolvedValue::Free(VarId(0), 1.0),
//             },
//             previous: NodeId(2),
//         };

//         // cap: position node at end of chain
//         let cap = Node::Position {
//             pose: RigidTransform::from_translation(DualTranslation::new(
//                 Dual::constant(1.0),
//                 Dual::constant(1.0),
//                 Dual::constant(1.0),
//             )),
//             previous: vec![NodeId(3)],
//         };

//         let system = System::new_solved(vec![origin, op1, opfixed, op2, cap], HashMap::new(), HashMap::new());

//         // Define node statuses:
//         // - op1 (node 1): Fixed - grounded, reacts against loads
//         // - op2 (node 3): Active - has a force applied (1.0 in Z direction along its axis)
//         // - cap (node 4): Fixed - Position nodes must be Fixed
//         let node_status = |node_id: NodeId| -> ConstraintStatus {
//             match node_id.0 {
//                 1 => ConstraintStatus::Fixed,  // op1 is grounded
//                 3 => ConstraintStatus::Active(InputType::OneDofInput(1.0)), // Force along Z axis
//                 4 => ConstraintStatus::Fixed,  // cap is fixed (Position nodes must be Fixed)
//                 _ => ConstraintStatus::Passive,
//             }
//         };

//         // Prepare the constraint plan
//         let plan = build_constraint_plan(&system, &node_status, None).expect("constraint plan");
//         let (input_names, output_names) = name_vectors_from_plan(&system, &plan);

//         println!("Input nodes: {:?}", input_names);
//         println!("Constraints: {:?}", output_names);

//         // Build the residual function
//         let residual_fn = build_residual_from_plan(&system, &plan);

//         // Compute jacobian at zero
//         let zero_vector = get_zero_vector(&plan.input_vector_ids);
//         let jacobian = dual::jacobian(&residual_fn, &zero_vector)
//             .expect("Failed to compute jacobian");

//         println!("Jacobian shape: {}x{}", jacobian.len(), jacobian[0].len());
//         print_jacobian(&jacobian, &input_names, &output_names);

//         // Build generalized forces from node statuses
//         let generalized_forces =
//             build_generalized_forces(&system, &plan.input_vector_ids, &node_status);
//         println!("\nGeneralized forces:");
//         print_generalized_forces(&generalized_forces, &input_names);

//         // Solve for reaction loads (Lagrange multipliers)
//         let solution = solve_lagrange_multipliers(&jacobian, &generalized_forces)
//             .expect("Failed to solve for Lagrange multipliers");

//         println!("\nReactions:");
//         print_reactions(&solution, &output_names);
//     }

//     /// Test a simple cantilever-like structure with a single force
//     #[test]
//     fn test_simple_cantilever() {
//         // Simple system: origin -> op1 (1DOF trans Z) -> end_point
//         // Apply force at end_point, ground at op1

//         let origin = Node::Position {
//             pose: RigidTransform::identity(),
//             previous: vec![],
//         };

//         let anchor = Node::Operation {
//             op_type: OperationType::OneDofTrans {
//                 axis: [0.0, 0.0, 1.0],
//                 dist: SolvedValue::Free(VarId(0), 2.0),
//             },
//             previous: NodeId(0),
//         };

//         let op1 = Node::Operation {
//             op_type: OperationType::OneDofTrans {
//                 axis: [0.0, 0.0, 1.0],  // Translation along Z
//                 dist: SolvedValue::Free(VarId(1), 2.0),  // 2 units along Z
//             },
//             previous: NodeId(0),
//         };

//         let end_point = Node::Position {
//             pose: RigidTransform::from_translation(DualTranslation::new(
//                 Dual::constant(0.0),
//                 Dual::constant(0.0),
//                 Dual::constant(2.0),
//             )),
//             previous: vec![NodeId(2), NodeId(1)],
//         };

//         let mut node_names = HashMap::new();
//         node_names.insert(NodeId(0), "origin".to_string());
//         node_names.insert(NodeId(1), "anchor".to_string());
//         node_names.insert(NodeId(2), "slider".to_string());
//         node_names.insert(NodeId(3), "end_point".to_string());

//         let system = System::new_solved(vec![origin, anchor, op1, end_point], node_names, HashMap::new());

//         // anchor is Fixed, slider has Active force (10N along Z axis)
//         let mut operation_statuses = HashMap::new();
//         operation_statuses.insert("anchor".to_string(), ConstraintStatus::Fixed);
//         operation_statuses.insert(
//             "slider".to_string(),
//             ConstraintStatus::Active(InputType::OneDofInput(10.0)),
//         );
//         let load_config = LoadConfig { operation_statuses };

//         let reactions = compute_fixed_operation_forces(&system, &load_config, None)
//             .expect("Failed to compute fixed-operation forces");

//         println!("\nSimple cantilever - Fixed operation reactions:");
//         for (name, values) in &reactions {
//             println!("  {name}: {:?}", values);
//         }

//         let anchor_force = reactions.get("anchor").expect("anchor reaction");
//         let f = anchor_force[0].abs();
//         assert!((f - 10.0).abs() < 1e-6, "expected |reaction| ~= 10, got {f}");
//     }

//     /// Test with rotation joint and torque
//     #[test]
//     fn test_rotation_with_torque() {
//         let origin = Node::Position {
//             pose: RigidTransform::identity(),
//             previous: vec![],
//         };

//         // Rotation joint about Z axis
//         let hinge = Node::Operation {
//             op_type: OperationType::OneDofRot {
//                 axis: [0.0, 0.0, 1.0],  // Rotation about Z
//                 angle: SolvedValue::Free(VarId(0), 0.5),  // ~28 degrees
//             },
//             previous: NodeId(0),
//         };

//         // Create rotation quaternion using exp map (axis-angle representation)
//         let half_angle = Dual::constant(0.25); // half of 0.5
//         let end_point = Node::Position {
//             pose: RigidTransform::from_rotation(Quaternion::new(
//                 half_angle.cos(),
//                 Dual::constant(0.0),
//                 Dual::constant(0.0),
//                 half_angle.sin(),  // sin(half_angle) * axis_z
//             )),
//             previous: vec![NodeId(1)],
//         };

//         let system = System::new_solved(vec![origin, hinge, end_point], HashMap::new(), HashMap::new());

//         // hinge has Active torque (5 Nm about Z axis), end is Fixed (Position nodes must be Fixed)
//         let node_status = |node_id: NodeId| -> ConstraintStatus {
//             match node_id.0 {
//                 1 => ConstraintStatus::Active(InputType::OneDofInput(5.0)), // 5 Nm torque about Z axis
//                 2 => ConstraintStatus::Fixed,  // end is fixed (Position nodes must be Fixed)
//                 _ => ConstraintStatus::Passive,
//             }
//         };

//         let plan = build_constraint_plan(&system, &node_status, None).expect("constraint plan");
//         let residual_fn = build_residual_from_plan(&system, &plan);
//         let zero_vector = get_zero_vector(&plan.input_vector_ids);
//         let jacobian = dual::jacobian(&residual_fn, &zero_vector)
//             .expect("Failed to compute jacobian");

//         let generalized_forces =
//             build_generalized_forces(&system, &plan.input_vector_ids, &node_status);
//         println!("Rotation test - Generalized forces: {:?}", generalized_forces);

//         let solution = solve_lagrange_multipliers(&jacobian, &generalized_forces)
//             .expect("Failed to solve");

//         println!("Rotation test - Reactions: {:?}", solution);
//     }
// }
