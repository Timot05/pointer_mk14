use crate::dual::{self, Dual};
use crate::quaternion::Quaternion;
use crate::rigid_transform::{self, RigidTransform};
use crate::translation::Translation as DualTranslation;
use nalgebra::linalg::LU;
use nalgebra::{DMatrix, DVector};
use std::collections::HashMap;

use crate::model::{Node, NodeId, System, Solved, SolvedValue, ConstraintType, OperationType, LockedConstraintNode};

// -------------------------
// float vec helpers
// -------------------------

fn dot3f(ax: f64, ay: f64, az: f64, bx: f64, by: f64, bz: f64) -> f64 {
    ax * bx + ay * by + az * bz
}

fn cross3f(ax: f64, ay: f64, az: f64, bx: f64, by: f64, bz: f64) -> (f64, f64, f64) {
    (
        ay * bz - az * by,
        az * bx - ax * bz,
        ax * by - ay * bx,
    )
}

fn norm3f(x: f64, y: f64, z: f64) -> f64 {
    (x * x + y * y + z * z).sqrt()
}

fn normalize3f(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let n = norm3f(x, y, z);
    if n == 0.0 {
        panic!("zero-length axis");
    }
    (x / n, y / n, z / n)
}

/// Build an orthonormal basis (u,v,w) where w is the normalized axis.
/// u and v span the plane perpendicular to w.
fn basis_from_axis(axis: (f64, f64, f64)) -> ((f64, f64, f64), (f64, f64, f64), (f64, f64, f64)) {
    let w = normalize3f(axis.0, axis.1, axis.2);
    // pick a helper not parallel to w
    let h = if w.0.abs() < 0.9 {
        (1.0, 0.0, 0.0)
    } else {
        (0.0, 1.0, 0.0)
    };
    let cross_result = cross3f(w.0, w.1, w.2, h.0, h.1, h.2);
    let u = normalize3f(cross_result.0, cross_result.1, cross_result.2);
    let v = cross3f(w.0, w.1, w.2, u.0, u.1, u.2);
    (u, v, w)
}

// -------------------------
// Dual dot with constant float basis
// -------------------------

fn dot3_dual_const(bx: f64, by: f64, bz: f64, v: &[Dual]) -> Dual {
    Dual::constant(bx) * v[0] + Dual::constant(by) * v[1] + Dual::constant(bz) * v[2]
}

fn rotate_vec_by_quat(q: &Quaternion, v: &[Dual; 3]) -> [Dual; 3] {
    q.rotate(v)
}

/// Full 6D error [dt; dr] but expressed in `frame` coordinates
fn error6_in_frame(
    frame: &RigidTransform,
    a: &RigidTransform,
    b: &RigidTransform,
) -> [Dual; 6] {
    let e6 = rigid_transform::error_between(a, b); // [dx dy dz rx ry rz] (world-ish)

    let inv_frame_rot = frame.rotation.conjugate();

    let dt_w = [e6[0], e6[1], e6[2]];
    let dr_w = [e6[3], e6[4], e6[5]];

    let dt_l = rotate_vec_by_quat(&inv_frame_rot, &dt_w);
    let dr_l = rotate_vec_by_quat(&inv_frame_rot, &dr_w);

    [dt_l[0], dt_l[1], dt_l[2], dr_l[0], dr_l[1], dr_l[2]]
}

pub fn error_between_constrained(
    frame: &RigidTransform,
    ct: &ConstraintType,
    is_locked: bool,
    a: &RigidTransform,
    b: &RigidTransform,
) -> Vec<Dual> {
    let e6 = error6_in_frame(frame, a, b);
    let dt = [e6[0], e6[1], e6[2]];
    let dr = [e6[3], e6[4], e6[5]];

    // If locked, constrain all DOFs (use Fixed)
    let effective_ct = if is_locked {
        &ConstraintType::Fixed
    } else {
        ct
    };

    match effective_ct {
        ConstraintType::Fixed => vec![dt[0], dt[1], dt[2], dr[0], dr[1], dr[2]],
        ConstraintType::ThreeDofRot => {
            // rotation free => constrain translation only
            vec![dt[0], dt[1], dt[2]]
        }
        ConstraintType::TwoDofRot => {
            // free Rx,Ry (in joint frame) => constrain translation + Rz
            vec![dt[0], dt[1], dt[2], dr[2]]
        }
        ConstraintType::OneDofRot { axis } => {
            // free rotation about axis => constrain the two components perpendicular to axis
            let (u, v, _w) = basis_from_axis((axis[0], axis[1], axis[2]));
            let r_u = dot3_dual_const(u.0, u.1, u.2, &dr);
            let r_v = dot3_dual_const(v.0, v.1, v.2, &dr);
            vec![dt[0], dt[1], dt[2], r_u, r_v]
        }
        ConstraintType::ThreeDofTrans => {
            // translation free => constrain rotation only
            vec![dr[0], dr[1], dr[2]]
        }
        ConstraintType::TwoDofTrans => {
            // free Tx,Ty (in joint frame) => constrain Tz + rotation
            vec![dt[2], dr[0], dr[1], dr[2]]
        }
        ConstraintType::OneDofTrans { axis } => {
            // free translation along axis => constrain the two components perpendicular to axis
            let (u, v, _w) = basis_from_axis((axis[0], axis[1], axis[2]));
            let t_u = dot3_dual_const(u.0, u.1, u.2, &dt);
            let t_v = dot3_dual_const(v.0, v.1, v.2, &dt);
            vec![t_u, t_v, dr[0], dr[1], dr[2]]
        }
    }
}

fn get_value(value: &SolvedValue) -> f64 {
    match value {
        SolvedValue::Free(f) | SolvedValue::Set(f) => *f,
    }
}

pub fn op_to_rigid_transform(op: &OperationType<SolvedValue>) -> RigidTransform {
    match op {
        OperationType::OneDofRot { axis, angle } => {
            let angle_val = Dual::constant(get_value(angle));
            let axis_norm = normalize3f(axis[0], axis[1], axis[2]);
            let half_angle = angle_val / Dual::constant(2.0);
            let w = half_angle.cos();
            let sin_half = half_angle.sin();
            let quat = Quaternion::new(
                w,
                sin_half * Dual::constant(axis_norm.0),
                sin_half * Dual::constant(axis_norm.1),
                sin_half * Dual::constant(axis_norm.2),
            );
            RigidTransform::from_rotation(quat)
        }
        OperationType::TwoDofRot { a, b } => {
            RigidTransform::from_rotation(Quaternion::exp(&[
                Dual::constant(get_value(a)),
                Dual::constant(get_value(b)),
                Dual::constant(0.0),
            ]))
        }
        OperationType::ThreeDofRot { a, b, c } => {
            RigidTransform::from_rotation(Quaternion::exp(&[
                Dual::constant(get_value(a)),
                Dual::constant(get_value(b)),
                Dual::constant(get_value(c)),
            ]))
        }
        OperationType::OneDofTrans { axis, dist } => {
            let axis_norm = normalize3f(axis[0], axis[1], axis[2]);
            let displacement = get_value(dist);
            RigidTransform::from_translation(DualTranslation::new(
                Dual::constant(axis_norm.0 * displacement),
                Dual::constant(axis_norm.1 * displacement),
                Dual::constant(axis_norm.2 * displacement),
            ))
        }
        OperationType::TwoDofTrans { a, b } => {
            RigidTransform::from_translation(DualTranslation::new(
                Dual::constant(get_value(a)),
                Dual::constant(get_value(b)),
                Dual::constant(0.0),
            ))
        }
        OperationType::ThreeDofTrans { a, b, c } => {
            RigidTransform::from_translation(DualTranslation::new(
                Dual::constant(get_value(a)),
                Dual::constant(get_value(b)),
                Dual::constant(get_value(c)),
            ))
        }
    }
}

pub fn is_op_free(op: &OperationType<SolvedValue>) -> bool {
    match op {
        OperationType::OneDofRot { angle, .. } => matches!(angle, SolvedValue::Free(_)),
        OperationType::TwoDofRot { a, b } => {
            matches!(a, SolvedValue::Free(_)) && matches!(b, SolvedValue::Free(_))
        }
        OperationType::ThreeDofRot { a, b, c } => {
            matches!(a, SolvedValue::Free(_))
                && matches!(b, SolvedValue::Free(_))
                && matches!(c, SolvedValue::Free(_))
        }
        OperationType::OneDofTrans { dist, .. } => matches!(dist, SolvedValue::Free(_)),
        OperationType::TwoDofTrans { a, b } => {
            matches!(a, SolvedValue::Free(_)) && matches!(b, SolvedValue::Free(_))
        }
        OperationType::ThreeDofTrans { a, b, c } => {
            matches!(a, SolvedValue::Free(_))
                && matches!(b, SolvedValue::Free(_))
                && matches!(c, SolvedValue::Free(_))
        }
    }
}

/// Create the list of all input nodes and the list of constraints
pub fn prepare_residual(
    system: &System<Solved>,
) -> (Vec<NodeId>, Vec<(NodeId, NodeId, ConstraintType)>) {
    // Free operation nodes
    let free_node_ids: Vec<NodeId> = system
        .nodes
        .iter()
        .enumerate()
        .filter_map(|(idx, (n, _))| match n {
            Node::Position { .. } => None,
            Node::Operation { op_type, .. } => {
                if is_op_free(op_type) {
                    Some(NodeId(idx))
                } else {
                    None
                }
            }
        })
        .collect();

    // Position nodes (excluding origin node 0)
    let position_node_ids: Vec<NodeId> = system
        .nodes
        .iter()
        .enumerate()
        .filter_map(|(idx, (n, _))| match n {
            Node::Position { .. } if idx != 0 => Some(NodeId(idx)),
            _ => None,
        })
        .collect();

    let input_node_ids: Vec<NodeId> = [free_node_ids, position_node_ids].concat();

    // Find ancestors for each node
    let find_ancestors = |node_id: NodeId| -> Vec<NodeId> {
        match &system.nodes[node_id.0].0 {
            Node::Position { previous, .. } => previous.clone(),
            Node::Operation { .. } => vec![node_id],
        }
    };

    // Get constraint type for a node
    let get_constraint_type = |node_id: NodeId| -> ConstraintType {
        match &system.nodes[node_id.0].0 {
            Node::Position { .. } => ConstraintType::Fixed,
            Node::Operation { op_type, .. } => match op_type {
                OperationType::OneDofRot { axis, .. } => {
                    ConstraintType::OneDofRot { axis: *axis }
                }
                OperationType::TwoDofRot { .. } => ConstraintType::TwoDofRot,
                OperationType::ThreeDofRot { .. } => ConstraintType::ThreeDofRot,
                OperationType::OneDofTrans { axis, .. } => {
                    ConstraintType::OneDofTrans { axis: *axis }
                }
                OperationType::TwoDofTrans { .. } => ConstraintType::TwoDofTrans,
                OperationType::ThreeDofTrans { .. } => ConstraintType::ThreeDofTrans,
            },
        }
    };

    // Build constraints: for each input node, create constraints with its ancestors
    let constraints: Vec<(NodeId, NodeId, ConstraintType)> = input_node_ids
        .iter()
        .flat_map(|&node_id| {
            find_ancestors(node_id)
                .into_iter()
                .map(move |ancestor_id| (node_id, ancestor_id, get_constraint_type(node_id)))
        })
        .collect();

    (input_node_ids, constraints)
}

pub fn constraint_component_labels(ct: &ConstraintType) -> Vec<String> {
    match ct {
        ConstraintType::Fixed => vec!["x".to_string(), "y".to_string(), "z".to_string(), "rx".to_string(), "ry".to_string(), "rz".to_string()],
        ConstraintType::ThreeDofRot => vec!["x".to_string(), "y".to_string(), "z".to_string()],
        ConstraintType::TwoDofRot => vec!["x".to_string(), "y".to_string(), "z".to_string(), "rz".to_string()],
        ConstraintType::OneDofRot { .. } => vec!["x".to_string(), "y".to_string(), "z".to_string(), "r_perp1".to_string(), "r_perp2".to_string()],
        ConstraintType::ThreeDofTrans => vec!["rx".to_string(), "ry".to_string(), "rz".to_string()],
        ConstraintType::TwoDofTrans => vec!["z".to_string(), "rx".to_string(), "ry".to_string(), "rz".to_string()],
        ConstraintType::OneDofTrans { .. } => vec!["t_perp1".to_string(), "t_perp2".to_string(), "rx".to_string(), "ry".to_string(), "rz".to_string()],
    }
}

/// Create the names of the residual input variables and the constraint outputs
pub fn name_vectors(
    system: &System<Solved>,
    vectors: &(Vec<NodeId>, Vec<(NodeId, NodeId, ConstraintType)>),
) -> (Vec<String>, Vec<String>) {
    let get_name = |node_id: NodeId| -> String {
        match &system.nodes[node_id.0] {
            (_, Some(name)) => name.clone(),
            (_, None) => format!("node{}", node_id.0),
        }
    };

    let (input_vec, output_vec) = vectors;
    let input_names: Vec<String> = input_vec.iter().map(|&id| get_name(id)).collect();
    let output_names: Vec<String> = output_vec
        .iter()
        .flat_map(|(first, second, ct)| {
            let base_name = format!("{} - {}", get_name(*first), get_name(*second));
            constraint_component_labels(ct)
                .into_iter()
                .map(move |comp| format!("{}_{}", base_name, comp))
        })
        .collect();

    (input_names, output_names)
}

/// Get tangent space representation for a node from the input vector
pub fn get_tangent(
    input_vector_ids: &[NodeId],
    input_vector_values: &[Dual],
    id: NodeId,
) -> RigidTransform {
    // Node 0 (origin) is fixed and has no disturbance
    if id.0 == 0 {
        RigidTransform::identity()
    } else {
        match input_vector_ids.iter().position(|&x| x == id) {
            Some(index) => {
                let position = index * 6;
                let tangent = [
                    input_vector_values[position],
                    input_vector_values[position + 1],
                    input_vector_values[position + 2],
                    input_vector_values[position + 3],
                    input_vector_values[position + 4],
                    input_vector_values[position + 5],
                ];
                RigidTransform::from_tangent(&tangent)
            }
            None => panic!("Node {} not found in input_vector_ids", id.0),
        }
    }
}

/// Get exact position of a node (without disturbances)
pub fn get_pos_exact(system: &System<Solved>, node_id: NodeId) -> RigidTransform {
    match &system.nodes[node_id.0].0 {
        Node::Position { pose, .. } => *pose,
        Node::Operation { op_type, previous } => {
            let prev_pos = get_pos_exact(system, *previous);
            prev_pos.compose(&op_to_rigid_transform(op_type))
        }
    }
}

/// Get position with disturbances applied
pub fn get_pos_disturbed(
    system: &System<Solved>,
    disturbed_tfms: &dyn Fn(NodeId) -> RigidTransform,
    node_id: NodeId,
) -> RigidTransform {
    match &system.nodes[node_id.0].0 {
        Node::Position { pose, .. } => pose.compose(&disturbed_tfms(node_id)),
        Node::Operation { op_type, previous } => {
            if is_op_free(op_type) {
                // free operation
                let last_tfm = get_pos_exact(system, *previous).compose(&op_to_rigid_transform(op_type));
                last_tfm.compose(&disturbed_tfms(node_id))
            } else {
                // fixed operation
                get_pos_disturbed(system, disturbed_tfms, *previous).compose(&op_to_rigid_transform(op_type))
            }
        }
    }
}

/// Get position at the tail (after the operation/disturbance)
pub fn get_pos_disturbed_tail(
    system: &System<Solved>,
    disturbed_tfms: &dyn Fn(NodeId) -> RigidTransform,
    node_id: NodeId,
) -> RigidTransform {
    match &system.nodes[node_id.0].0 {
        Node::Position { pose, .. } => pose.compose(&disturbed_tfms(node_id)),
        Node::Operation { op_type, previous } => {
            get_pos_disturbed(system, disturbed_tfms, *previous).compose(&op_to_rigid_transform(op_type))
        }
    }
}

/// Build disturbance vector from input vector IDs and disturbance function
pub fn build_disturbance_vector(
    input_vector_ids: &[NodeId],
    disturbances: &dyn Fn(NodeId) -> RigidTransform,
) -> Vec<Dual> {
    input_vector_ids
        .iter()
        .flat_map(|&id| {
            let log = disturbances(id).log();
            vec![log[0], log[1], log[2], log[3], log[4], log[5]]
        })
        .collect()
}

/// Get zero vector for input vector IDs
pub fn get_zero_vector(input_vector_ids: &[NodeId]) -> Vec<Dual> {
    vec![Dual::constant(0.0); 6 * input_vector_ids.len()]
}

/// Build residual function
pub fn build_residual<'a>(
    system: &'a System<Solved>,
    input_vector_ids: &'a [NodeId],
    constraints: &'a [(NodeId, NodeId, ConstraintType)],
    locked_nodes: &'a LockedConstraintNode,
) -> impl Fn(&[Dual]) -> Vec<Dual> + 'a {
    move |q: &[Dual]| -> Vec<Dual> {
        let get_tangent_fn = |id: NodeId| get_tangent(input_vector_ids, q, id);
        let get_tail = |node_id| get_pos_disturbed_tail(system, &get_tangent_fn, node_id);
        let get_disturbed = |node_id| get_pos_disturbed(system, &get_tangent_fn, node_id);

        // Check if a node is locked
        let is_locked = |node_id: NodeId| -> bool { locked_nodes.contains(&node_id) };

        constraints
            .iter()
            .flat_map(|(first, second, ctype)| {
                // Pick a frame where the constraint axes live.
                // Usually: the ancestor/joint frame. Here: use the ancestor pose.
                let frame = get_disturbed(*second);
                // Check if the first node (the one being constrained) is locked
                let locked = is_locked(*first);
                error_between_constrained(&frame, ctype, locked, &get_tail(*first), &get_disturbed(*second))
            })
            .collect()
    }
}

/// Solve for Lagrange multipliers (reaction loads)
pub fn solve_lagrange_multipliers(
    jacobian: &[Vec<f64>],
    generalized_forces: &[f64],
) -> Result<Vec<f64>, String> {
    if jacobian.is_empty() {
        return Ok(Vec::new());
    }

    let rows = jacobian.len();
    let cols = jacobian[0].len();

    if generalized_forces.len() != cols {
        return Err(format!(
            "expected {} generalized forces, got {}",
            cols,
            generalized_forces.len()
        ));
    }

    // Check if all rows have the same length
    if jacobian.iter().any(|row| row.len() != cols) {
        return Err("jacobian rows have inconsistent lengths".to_string());
    }

    // Build matrix from jacobian
    let mut data = Vec::with_capacity(rows * cols);
    for row in jacobian {
        data.extend_from_slice(row);
    }

    let j_mat = DMatrix::from_row_slice(rows, cols, &data);
    let jt = j_mat.transpose();

    // Compute lhs = J * J^T
    let lhs = &j_mat * &jt;

    // Compute rhs = -J * q
    let q_vec = DVector::from_iterator(cols, generalized_forces.iter().copied());
    let rhs = -(&j_mat * &q_vec);

    // Solve linear system: lhs * lambda = rhs
    let lu = LU::new(lhs.clone());
    match lu.solve(&rhs) {
        Some(lambda) => {
            // Check residual
            let residual = &lhs * &lambda - &rhs;
            let residual_norm = residual.norm();
            if residual_norm < 1e-9 {
                Ok(lambda.iter().copied().collect())
            } else {
                Err(format!("invalid solution, residual = {}", residual_norm))
            }
        }
        None => Err("failed to solve for reaction loads".to_string()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_disturbances_functions() {
        // Build the system
        let origin = (
            Node::Position {
                pose: RigidTransform::identity(),
                previous: vec![],
            },
            Some("origin".to_string()),
        );

        let op1 = (
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [1.0, 0.0, 0.0],
                    dist: SolvedValue::Free(1.0),
                },
                previous: NodeId(0),
            },
            Some("op1".to_string()),
        );

        let opfixed = (
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [0.0, 1.0, 0.0],
                    dist: SolvedValue::Set(1.0),
                },
                previous: NodeId(1),
            },
            Some("opfixed".to_string()),
        );

        let op2 = (
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [0.0, 0.0, 1.0],
                    dist: SolvedValue::Free(1.0),
                },
                previous: NodeId(2),
            },
            Some("op2".to_string()),
        );

        let cap = (
            Node::Position {
                pose: RigidTransform::from_translation(DualTranslation::new(
                    Dual::constant(1.0),
                    Dual::constant(1.0),
                    Dual::constant(1.0),
                )),
                previous: vec![NodeId(3)],
            },
            Some("cap".to_string()),
        );

        let system = System::new_solved(vec![origin, op1, opfixed, op2, cap], HashMap::new());

        // Test the disturbance functions
        let disturbed_tfms_fn = |node_id: NodeId| -> RigidTransform {
            match node_id.0 {
                4 => RigidTransform::from_translation(DualTranslation::new(
                    Dual::constant(0.0),
                    Dual::constant(0.0),
                    Dual::constant(-1.0),
                )),
                3 => RigidTransform::from_translation(DualTranslation::new(
                    Dual::constant(0.0),
                    Dual::constant(-1.0),
                    Dual::constant(0.0),
                )),
                1 => RigidTransform::from_translation(DualTranslation::new(
                    Dual::constant(0.0),
                    Dual::constant(1.0),
                    Dual::constant(0.0),
                )),
                0 => RigidTransform::from_translation(DualTranslation::new(
                    Dual::constant(0.0),
                    Dual::constant(0.0),
                    Dual::constant(1.0),
                )),
                _ => panic!("Unexpected node, got: {}", node_id.0),
            }
        };

        let actual_tfm = get_pos_exact(&system, NodeId(3));
        let disturbed_tfm = get_pos_disturbed(&system, &disturbed_tfms_fn, NodeId(3));
        let disturbed_tfm_tail = get_pos_disturbed_tail(&system, &disturbed_tfms_fn, NodeId(3));

        println!("actual_tfm: {:?}", actual_tfm.translation);
        println!("disturbed_tfm: {:?}", disturbed_tfm.translation);
        println!("disturbed_tfm_tail: {:?}", disturbed_tfm_tail.translation);

        let cap_tfm = get_pos_exact(&system, NodeId(4));
        let cap_disturbed_tfm = get_pos_disturbed(&system, &disturbed_tfms_fn, NodeId(4));

        println!("cap_tfm: {:?}", cap_tfm.translation);
        println!("cap_disturbed_tfm: {:?}", cap_disturbed_tfm.translation);

        // Build the input vector
        let (input_vector_ids, constraints) = prepare_residual(&system);
        let (input_names, output_names) = name_vectors(&system, &(input_vector_ids.clone(), constraints.clone()));

        let input_vector = build_disturbance_vector(&input_vector_ids, &disturbed_tfms_fn);

        // Build the residual
        let locked_nodes: LockedConstraintNode = vec![NodeId(1), NodeId(3)]; // Lock nodes 1 and 3
        let residual_fn = build_residual(&system, &input_vector_ids, &constraints, &locked_nodes);
        let res = residual_fn(&input_vector);

        // Print the residual
        let mut output_idx = 0;
        for (_, _, ct) in constraints.iter() {
            let labels = constraint_component_labels(ct);
            print!("constraint for {}", output_names[output_idx].split('_').next().unwrap_or(""));
            for (j, _label) in labels.iter().enumerate() {
                if output_idx + j < res.len() {
                    print!(" {:8.4}", res[output_idx + j].value());
                }
            }
            println!();
            output_idx += labels.len();
        }

        // Build the jacobian
        println!("Testing jacobian...");
        let zero_vector = get_zero_vector(&input_vector_ids);
        let res = residual_fn(&zero_vector);
        let jacobian = dual::jacobian(&residual_fn, &zero_vector)
            .expect("Failed to compute jacobian");

        output_idx = 0;
        for (_, _, ct) in constraints.iter() {
            let labels = constraint_component_labels(ct);
            print!("constraint for {}", output_names[output_idx].split('_').next().unwrap_or(""));
            for (j, _label) in labels.iter().enumerate() {
                if output_idx + j < res.len() {
                    print!(" {:8.4}", res[output_idx + j].value());
                }
            }
            println!();
            output_idx += labels.len();
        }

        // Generate column labels (input DOFs)
        let dof_names = ["x", "y", "z", "rx", "ry", "rz"];
        let column_labels: Vec<String> = input_names
            .iter()
            .flat_map(|name| {
                dof_names
                    .iter()
                    .map(move |dof| format!("{}_{}", name, dof))
            })
            .collect();

        // Generate row labels (constraint DOFs)
        let row_labels = output_names.clone();

        println!("Jacobian shape: {}x{}", jacobian.len(), jacobian[0].len());
        println!("Column labels: {:?}", column_labels);
        println!("Row labels: {:?}", row_labels);

        // Finally, test the lagrange solver
        let disturbed_tfms_fn2 = |node_id: NodeId| -> RigidTransform {
            match node_id.0 {
                4 => RigidTransform::from_translation(DualTranslation::new(
                    Dual::constant(0.0),
                    Dual::constant(0.0),
                    Dual::constant(1.0),
                )),
                _ => RigidTransform::identity(),
            }
        };

        let generalized_forces: Vec<f64> = build_disturbance_vector(&input_vector_ids, &disturbed_tfms_fn2)
            .iter()
            .map(|d| d.value())
            .collect();

        let solution = solve_lagrange_multipliers(&jacobian, &generalized_forces)
            .expect("Failed to solve for Lagrange multipliers");
        
        println!("solution: {:?}", solution);

        output_idx = 0;
        for (_, _, ct) in constraints.iter() {
            let labels = constraint_component_labels(ct);
            print!("constraint for {}", output_names[output_idx].split('_').next().unwrap_or(""));
            for (j, _label) in labels.iter().enumerate() {
                if output_idx + j < solution.len() {
                    print!(" {:8.4}", solution[output_idx + j]);
                }
            }
            println!();
            output_idx += labels.len();
        }
    }

    #[test]
    fn test_disturbances() {
        test_disturbances_functions();
    }
}
