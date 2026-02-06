use crate::dual::{self, Dual};
use crate::quaternion::Quaternion;
use crate::rigid_transform::{self, RigidTransform};
use crate::translation::Translation as DualTranslation;
use nalgebra::linalg::SVD;
use nalgebra::{DMatrix, DVector};
use std::collections::HashMap;

use crate::model::{
    ConstraintStatus, InputType, Node, NodeId, OperationType, System, VarId, VarRef,
};

fn normalize3f(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let n = (x * x + y * y + z * z).sqrt();
    if n == 0.0 {
        panic!("zero-length axis");
    }
    (x / n, y / n, z / n)
}

fn fixed_status() -> ConstraintStatus {
    // Placeholder input; Fixed does not consume it in loads.
    ConstraintStatus::Fixed(InputType::OneDofInput(VarRef::Id(VarId(usize::MAX))))
}

/// Build node statuses directly from the system's constraint_status fields.
pub fn build_node_statuses_from_system(system: &System) -> HashMap<NodeId, ConstraintStatus> {
    let mut statuses = HashMap::new();
    for (idx, node) in system.nodes.iter().enumerate() {
        let status = match node {
            Node::Position { .. } => fixed_status(),
            Node::Operation { op_type, .. } => match op_type {
                OperationType::OneDofRot { constraint_status, .. }
                | OperationType::TwoDofRot { constraint_status, .. }
                | OperationType::ThreeDofRot { constraint_status, .. }
                | OperationType::OneDofTrans { constraint_status, .. }
                | OperationType::TwoDofTrans { constraint_status, .. }
                | OperationType::ThreeDofTrans { constraint_status, .. } => constraint_status.clone(),
            },
        };
        statuses.insert(NodeId(idx), status);
    }
    statuses
}

// -------------------------
// float vec helpers
// -------------------------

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

fn normalize3f_safe(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let n = norm3f(x, y, z);
    if n == 0.0 {
        panic!("zero-length axis");
    }
    (x / n, y / n, z / n)
}

/// Build an orthonormal basis (u,v,w) where w is the normalized axis.
/// u and v span the plane perpendicular to w.
fn basis_from_axis(axis: (f64, f64, f64)) -> ((f64, f64, f64), (f64, f64, f64), (f64, f64, f64)) {
    let w = normalize3f_safe(axis.0, axis.1, axis.2);
    let h = if w.0.abs() < 0.9 { (1.0, 0.0, 0.0) } else { (0.0, 1.0, 0.0) };
    let cross_result = cross3f(w.0, w.1, w.2, h.0, h.1, h.2);
    let u = normalize3f_safe(cross_result.0, cross_result.1, cross_result.2);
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
fn error6_in_frame(frame: &RigidTransform, a: &RigidTransform, b: &RigidTransform) -> [Dual; 6] {
    let e6 = rigid_transform::error_between(a, b);

    let inv_frame_rot = frame.rotation.conjugate();

    let dt_w = [e6[0], e6[1], e6[2]];
    let dr_w = [e6[3], e6[4], e6[5]];

    let dt_l = rotate_vec_by_quat(&inv_frame_rot, &dt_w);
    let dr_l = rotate_vec_by_quat(&inv_frame_rot, &dr_w);

    [dt_l[0], dt_l[1], dt_l[2], dr_l[0], dr_l[1], dr_l[2]]
}

fn error_between_constrained(
    frame: &RigidTransform,
    op: Option<&OperationType>,
    cs: &ConstraintStatus,
    a: &RigidTransform,
    b: &RigidTransform,
) -> Vec<Dual> {
    let e6 = error6_in_frame(frame, a, b);
    let dt = [e6[0], e6[1], e6[2]];
    let dr = [e6[3], e6[4], e6[5]];

    if matches!(cs, ConstraintStatus::Fixed(_)) {
        return vec![dt[0], dt[1], dt[2], dr[0], dr[1], dr[2]];
    }

    let Some(op) = op else {
        return vec![dt[0], dt[1], dt[2], dr[0], dr[1], dr[2]];
    };

    match op {
        OperationType::OneDofRot { axis, .. } => {
            let (u, v, _w) = basis_from_axis((axis[0], axis[1], axis[2]));
            let r_u = dot3_dual_const(u.0, u.1, u.2, &dr);
            let r_v = dot3_dual_const(v.0, v.1, v.2, &dr);
            vec![dt[0], dt[1], dt[2], r_u, r_v]
        }
        OperationType::TwoDofRot { .. } => vec![dt[0], dt[1], dt[2], dr[2]],
        OperationType::ThreeDofRot { .. } => vec![dt[0], dt[1], dt[2]],
        OperationType::OneDofTrans { axis, .. } => {
            let (u, v, _w) = basis_from_axis((axis[0], axis[1], axis[2]));
            let t_u = dot3_dual_const(u.0, u.1, u.2, &dt);
            let t_v = dot3_dual_const(v.0, v.1, v.2, &dt);
            vec![t_u, t_v, dr[0], dr[1], dr[2]]
        }
        OperationType::TwoDofTrans { .. } => vec![dt[2], dr[0], dr[1], dr[2]],
        OperationType::ThreeDofTrans { .. } => vec![dr[0], dr[1], dr[2]],
    }
}

fn var_value(values: &HashMap<VarId, f64>, var: &VarRef) -> Result<f64, String> {
    match var {
        VarRef::Id(id) => values
            .get(id)
            .copied()
            .ok_or_else(|| format!("missing value for VarId {:?}", id)),
        VarRef::Name(name) => Err(format!(
            "unresolved VarRef::Name('{}') in loads; call resolve_system first",
            name
        )),
    }
}

fn input_values(values: &HashMap<VarId, f64>, input: &InputType) -> Result<Vec<f64>, String> {
    Ok(match input {
        InputType::OneDofInput(a) => vec![var_value(values, a)?],
        InputType::TwoDofInput(a, b) => vec![var_value(values, a)?, var_value(values, b)?],
        InputType::ThreeDofInput(a, b, c) => {
            vec![var_value(values, a)?, var_value(values, b)?, var_value(values, c)?]
        }
    })
}

fn project_wrench(op: &OperationType, force: &[f64; 3], torque: &[f64; 3]) -> Vec<f64> {
    match op {
        OperationType::OneDofTrans { axis, .. } => {
            let axis_norm = normalize3f(axis[0], axis[1], axis[2]);
            vec![axis_norm.0 * force[0] + axis_norm.1 * force[1] + axis_norm.2 * force[2]]
        }
        OperationType::TwoDofTrans { .. } => vec![force[0], force[1]],
        OperationType::ThreeDofTrans { .. } => vec![force[0], force[1], force[2]],
        OperationType::OneDofRot { axis, .. } => {
            let axis_norm = normalize3f(axis[0], axis[1], axis[2]);
            vec![axis_norm.0 * torque[0] + axis_norm.1 * torque[1] + axis_norm.2 * torque[2]]
        }
        OperationType::TwoDofRot { .. } => vec![torque[0], torque[1]],
        OperationType::ThreeDofRot { .. } => vec![torque[0], torque[1], torque[2]],
    }
}

/// Create the list of all input nodes and the list of constraints
fn collect_constraints(system: &System) -> (Vec<NodeId>, Vec<(NodeId, NodeId)>) {
    let op_node_ids: Vec<NodeId> = system
        .nodes
        .iter()
        .enumerate()
        .filter_map(|(idx, n)| match n {
            Node::Position { .. } => None,
            Node::Operation { .. } => Some(NodeId(idx)),
        })
        .collect();

    let position_node_ids: Vec<NodeId> = system
        .nodes
        .iter()
        .enumerate()
        .filter_map(|(idx, n)| match n {
            Node::Position { .. } => Some(NodeId(idx)),
            _ => None,
        })
        .collect();

    let input_node_ids: Vec<NodeId> = [op_node_ids, position_node_ids].concat();

    let find_ancestors = |node_id: NodeId| -> Vec<NodeId> {
        match &system.nodes[node_id.0] {
            Node::Position { previous } => previous.clone(),
            Node::Operation { previous, .. } => vec![*previous],
        }
    };

    let constraints: Vec<(NodeId, NodeId)> = input_node_ids
        .iter()
        .flat_map(|&node_id| {
            let ancestors = find_ancestors(node_id);
            if ancestors.is_empty() {
                vec![(node_id, node_id)]
            } else {
                ancestors
                    .into_iter()
                    .map(|ancestor_id| (node_id, ancestor_id))
                    .collect()
            }
        })
        .collect();

    (input_node_ids, constraints)
}

#[derive(Clone, Debug)]
pub struct RowSpec {
    pub row_start: usize,
    pub row_len: usize,
    pub first: NodeId,
    pub second: NodeId,
    pub labels: Vec<String>,
}

#[derive(Clone, Debug)]
pub struct ConstraintPlan {
    pub input_vector_ids: Vec<NodeId>,
    pub constraints: Vec<(NodeId, NodeId)>,
    pub rows: Vec<RowSpec>,
    pub total_rows: usize,
}

fn operation_for_node<'a>(system: &'a System, node_id: NodeId) -> Option<&'a OperationType> {
    match &system.nodes[node_id.0] {
        Node::Operation { op_type, .. } => Some(op_type),
        Node::Position { .. } => None,
    }
}

pub fn build_constraint_plan(
    system: &System,
    node_statuses: &HashMap<NodeId, ConstraintStatus>,
) -> Result<ConstraintPlan, String> {
    let (input_vector_ids, constraints) = collect_constraints(system);

    let mut rows = Vec::new();
    let mut row_start = 0usize;

    for (first, second) in constraints.iter().cloned() {
        let status = node_statuses
            .get(&first)
            .cloned()
            .unwrap_or(ConstraintStatus::Passive);
        let labels = constraint_component_labels(system, &first, &status);
        let row_len = labels.len();

        rows.push(RowSpec {
            row_start,
            row_len,
            first,
            second,
            labels,
        });
        row_start += row_len;
    }

    Ok(ConstraintPlan {
        input_vector_ids,
        constraints,
        rows,
        total_rows: row_start,
    })
}

pub fn constraint_component_labels(
    system: &System,
    node_id: &NodeId,
    status: &ConstraintStatus,
) -> Vec<String> {
    if matches!(status, ConstraintStatus::Fixed(_)) {
        return vec![
            "x".to_string(),
            "y".to_string(),
            "z".to_string(),
            "rx".to_string(),
            "ry".to_string(),
            "rz".to_string(),
        ];
    }
    match &system.nodes[node_id.0] {
        Node::Position { .. } => vec![
            "x".to_string(),
            "y".to_string(),
            "z".to_string(),
            "rx".to_string(),
            "ry".to_string(),
            "rz".to_string(),
        ],
        Node::Operation { op_type, .. } => match op_type {
            OperationType::ThreeDofRot { .. } => vec!["x".to_string(), "y".to_string(), "z".to_string()],
            OperationType::TwoDofRot { .. } => {
                vec!["x".to_string(), "y".to_string(), "z".to_string(), "rz".to_string()]
            }
            OperationType::OneDofRot { .. } => vec![
                "x".to_string(),
                "y".to_string(),
                "z".to_string(),
                "r_perp1".to_string(),
                "r_perp2".to_string(),
            ],
            OperationType::ThreeDofTrans { .. } => vec!["rx".to_string(), "ry".to_string(), "rz".to_string()],
            OperationType::TwoDofTrans { .. } => {
                vec!["z".to_string(), "rx".to_string(), "ry".to_string(), "rz".to_string()]
            }
            OperationType::OneDofTrans { .. } => vec![
                "t_perp1".to_string(),
                "t_perp2".to_string(),
                "rx".to_string(),
                "ry".to_string(),
                "rz".to_string(),
            ],
        },
    }
}

/// Get tangent space representation for a node from the input vector
pub fn get_tangent(
    input_vector_ids: &[NodeId],
    input_vector_values: &[Dual],
    id: NodeId,
) -> RigidTransform {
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
        None => RigidTransform::identity(),
    }
}

fn op_transform(base_transforms: &[RigidTransform], node_id: NodeId, previous: NodeId) -> RigidTransform {
    let prev = base_transforms[previous.0];
    let curr = base_transforms[node_id.0];
    prev.inverse().compose(&curr)
}

/// Get exact position of a node (without disturbances)
pub fn get_pos_exact(base_transforms: &[RigidTransform], node_id: NodeId) -> RigidTransform {
    base_transforms[node_id.0]
}

/// Get position with disturbances applied
pub fn get_pos_disturbed(
    system: &System,
    base_transforms: &[RigidTransform],
    disturbed_tfms: &dyn Fn(NodeId) -> RigidTransform,
    node_statuses: &HashMap<NodeId, ConstraintStatus>,
    node_id: NodeId,
) -> RigidTransform {
    match &system.nodes[node_id.0] {
        Node::Position { .. } => base_transforms[node_id.0].compose(&disturbed_tfms(node_id)),
        Node::Operation { previous, .. } => {
            let prev = get_pos_disturbed(system, base_transforms, disturbed_tfms, node_statuses, *previous);
            prev.compose(&op_transform(base_transforms, node_id, *previous))
                .compose(&disturbed_tfms(node_id))
        }
    }
}

/// Get position at the tail (after the operation/disturbance)
pub fn get_pos_disturbed_tail(
    system: &System,
    base_transforms: &[RigidTransform],
    disturbed_tfms: &dyn Fn(NodeId) -> RigidTransform,
    node_statuses: &HashMap<NodeId, ConstraintStatus>,
    node_id: NodeId,
) -> RigidTransform {
    get_pos_disturbed(system, base_transforms, disturbed_tfms, node_statuses, node_id)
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

/// Build residual function from a prepared constraint plan.
pub fn build_residual_from_plan<'a>(
    system: &'a System,
    base_transforms: &'a [RigidTransform],
    plan: &'a ConstraintPlan,
    node_statuses: &'a HashMap<NodeId, ConstraintStatus>,
) -> impl Fn(&[Dual]) -> Vec<Dual> + 'a {
    move |q: &[Dual]| -> Vec<Dual> {
        let get_tangent_fn = |id: NodeId| get_tangent(&plan.input_vector_ids, q, id);
        let get_tail = |node_id| {
            get_pos_disturbed_tail(system, base_transforms, &get_tangent_fn, node_statuses, node_id)
        };
        let get_disturbed = |node_id| {
            get_pos_disturbed(system, base_transforms, &get_tangent_fn, node_statuses, node_id)
        };

        plan.rows
            .iter()
            .flat_map(|row| {
                let is_position_self_constraint = row.first == row.second
                    && matches!(
                        &system.nodes[row.first.0],
                        Node::Position { previous, .. } if previous.is_empty()
                    );
                let op = operation_for_node(system, row.first);
                let status = node_statuses
                    .get(&row.first)
                    .cloned()
                    .unwrap_or(ConstraintStatus::Passive);

                if is_position_self_constraint {
                    let frame = get_pos_exact(base_transforms, row.first);
                    error_between_constrained(
                        &frame,
                        op,
                        &status,
                        &get_tail(row.first),
                        &get_pos_exact(base_transforms, row.second),
                    )
                } else {
                    let frame = get_disturbed(row.second);
                    error_between_constrained(
                        &frame,
                        op,
                        &status,
                        &get_tail(row.first),
                        &get_disturbed(row.second),
                    )
                }
            })
            .collect()
    }
}

/// Convert an InputType to a 6-DOF generalized force vector based on operation type
fn rotate_axis_to_world(q: &Quaternion, axis: [f64; 3]) -> [f64; 3] {
    let v = [
        Dual::constant(axis[0]),
        Dual::constant(axis[1]),
        Dual::constant(axis[2]),
    ];
    let r = q.rotate(&v);
    [r[0].value(), r[1].value(), r[2].value()]
}

fn input_to_generalized_force(
    op: &OperationType,
    parent_rot: &Quaternion,
    input: &InputType,
    values: &HashMap<VarId, f64>,
) -> Result<Vec<f64>, String> {
    let vals = input_values(values, input)?;

    Ok(match (op, input) {
        (OperationType::OneDofRot { axis, .. }, InputType::OneDofInput(_)) => {
            let axis_norm = normalize3f(axis[0], axis[1], axis[2]);
            let axis_world = rotate_axis_to_world(parent_rot, [axis_norm.0, axis_norm.1, axis_norm.2]);
            let torque = vals[0];
            vec![
                0.0,
                0.0,
                0.0,
                axis_world[0] * torque,
                axis_world[1] * torque,
                axis_world[2] * torque,
            ]
        }
        (OperationType::TwoDofRot { .. }, InputType::TwoDofInput(_, _)) => {
            vec![0.0, 0.0, 0.0, vals[0], vals[1], 0.0]
        }
        (OperationType::ThreeDofRot { .. }, InputType::ThreeDofInput(_, _, _)) => {
            vec![0.0, 0.0, 0.0, vals[0], vals[1], vals[2]]
        }
        (OperationType::OneDofTrans { axis, .. }, InputType::OneDofInput(_)) => {
            let axis_norm = normalize3f(axis[0], axis[1], axis[2]);
            let axis_world = rotate_axis_to_world(parent_rot, [axis_norm.0, axis_norm.1, axis_norm.2]);
            let force = vals[0];
            vec![
                axis_world[0] * force,
                axis_world[1] * force,
                axis_world[2] * force,
                0.0,
                0.0,
                0.0,
            ]
        }
        (OperationType::TwoDofTrans { .. }, InputType::TwoDofInput(_, _)) => {
            vec![vals[0], vals[1], 0.0, 0.0, 0.0, 0.0]
        }
        (OperationType::ThreeDofTrans { .. }, InputType::ThreeDofInput(_, _, _)) => {
            vec![vals[0], vals[1], vals[2], 0.0, 0.0, 0.0]
        }
        _ => vec![0.0; 6],
    })
}

/// Build generalized forces vector from node statuses
pub fn build_generalized_forces(
    system: &System,
    base_transforms: &[RigidTransform],
    input_vector_ids: &[NodeId],
    node_statuses: &HashMap<NodeId, ConstraintStatus>,
    values: &HashMap<VarId, f64>,
) -> Result<Vec<f64>, String> {
    input_vector_ids
        .iter()
        .map(|&node_id| {
            if matches!(&system.nodes[node_id.0], Node::Position { .. }) {
                return Ok(vec![0.0; 6]);
            }

            match node_statuses
                .get(&node_id)
                .cloned()
                .unwrap_or(ConstraintStatus::Passive)
            {
                ConstraintStatus::Active(input) => {
                    match &system.nodes[node_id.0] {
                        Node::Operation { op_type, previous } => {
                            let parent_rot = &base_transforms[previous.0].rotation;
                            input_to_generalized_force(op_type, parent_rot, &input, values)
                        }
                        Node::Position { .. } => Ok(vec![0.0; 6]),
                    }
                }
                ConstraintStatus::Passive | ConstraintStatus::Fixed(_) => Ok(vec![0.0; 6]),
            }
        })
        .collect::<Result<Vec<Vec<f64>>, String>>()
        .map(|chunks| chunks.into_iter().flatten().collect())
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

    if jacobian.iter().any(|row| row.len() != cols) {
        return Err("jacobian rows have inconsistent lengths".to_string());
    }

    let mut data = Vec::with_capacity(rows * cols);
    for row in jacobian {
        data.extend_from_slice(row);
    }

    let j_mat = DMatrix::from_row_slice(rows, cols, &data);
    let jt = j_mat.transpose();

    let lhs = &j_mat * &jt;
    let q_vec = DVector::from_iterator(cols, generalized_forces.iter().copied());
    let rhs = -(&j_mat * &q_vec);

    let svd = SVD::new(lhs.clone(), true, true);
    let epsilon = 1e-10;
    match svd.solve(&rhs, epsilon) {
        Ok(lambda) => {
            let residual = &lhs * &lambda - &rhs;
            let residual_norm = residual.norm();
            let rhs_norm = rhs.norm().max(1e-10);
            if residual_norm / rhs_norm < 1e-5 {
                Ok(lambda.iter().copied().collect())
            } else {
                Err(format!(
                    "invalid solution, relative residual = {}",
                    residual_norm / rhs_norm
                ))
            }
        }
        Err(_) => Err("failed to solve for reaction loads".to_string()),
    }
}

/// Top-level: compute reaction forces for Fixed operations
pub fn compute_fixed_operation_forces(
    system: &System,
    base_transforms: &[RigidTransform],
    values: &HashMap<VarId, f64>,
) -> Result<HashMap<String, Vec<f64>>, String> {
    let node_statuses = build_node_statuses_from_system(system);
    let plan = build_constraint_plan(system, &node_statuses)?;
    let residual_fn = build_residual_from_plan(system, base_transforms, &plan, &node_statuses);
    let zero_vector = get_zero_vector(&plan.input_vector_ids);
    let jacobian = dual::jacobian(&residual_fn, &zero_vector)
        .map_err(|err| format!("failed to compute jacobian: {err}"))?;
    let generalized_forces = build_generalized_forces(
        system,
        base_transforms,
        &plan.input_vector_ids,
        &node_statuses,
        values,
    )?;
    let lambda = solve_lagrange_multipliers(&jacobian, &generalized_forces)?;

    let mut output = HashMap::new();
    for row in &plan.rows {
        let status = node_statuses
            .get(&row.first)
            .cloned()
            .unwrap_or(ConstraintStatus::Passive);
        if !matches!(status, ConstraintStatus::Fixed(_)) {
            continue;
        }
        let Node::Operation { op_type, .. } = &system.nodes[row.first.0] else {
            continue;
        };

        if row.row_len < 6 {
            continue;
        }
        let slice = &lambda[row.row_start..row.row_start + 6];
        let force = [slice[0], slice[1], slice[2]];
        let torque = [slice[3], slice[4], slice[5]];

        let projected = project_wrench(op_type, &force, &torque);
        let name = system
            .node_names
            .get(&row.first)
            .cloned()
            .unwrap_or_else(|| format!("node{}", row.first.0));
        output.insert(name, projected);
    }

    Ok(output)
}

/// Utility to build a 1-DOF rotation transform from a value.
#[allow(dead_code)]
fn one_dof_rot_from_value(axis: [f64; 3], angle: f64) -> RigidTransform {
    let axis_norm = normalize3f(axis[0], axis[1], axis[2]);
    let half_angle = Dual::constant(angle / 2.0);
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

/// Utility to build a 1-DOF translation transform from a value.
#[allow(dead_code)]
fn one_dof_trans_from_value(axis: [f64; 3], dist: f64) -> RigidTransform {
    let axis_norm = normalize3f(axis[0], axis[1], axis[2]);
    RigidTransform::from_translation(DualTranslation::new(
        Dual::constant(axis_norm.0 * dist),
        Dual::constant(axis_norm.1 * dist),
        Dual::constant(axis_norm.2 * dist),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_simple_fixed_reaction_loop() {
        // origin -> op_fixed (x)
        // origin -> op_active (x)
        // both meet at a position node (loop)
        let nodes = vec![
            Node::Position { previous: vec![] },
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [1.0, 0.0, 0.0],
                    dist: VarRef::Id(VarId(0)),
                    constraint_status: ConstraintStatus::Fixed(InputType::OneDofInput(
                        VarRef::Id(VarId(2)),
                    )),
                },
                previous: NodeId(0),
            },
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [1.0, 0.0, 0.0],
                    dist: VarRef::Id(VarId(1)),
                    constraint_status: ConstraintStatus::Active(InputType::OneDofInput(
                        VarRef::Id(VarId(2)),
                    )),
                },
                previous: NodeId(0),
            },
            Node::Position {
                previous: vec![NodeId(1), NodeId(2)],
            },
        ];

        let mut node_names = HashMap::new();
        node_names.insert(NodeId(1), "anchor".to_string());
        let system = System::new(nodes, node_names, HashMap::new());

        let mut values = HashMap::new();
        values.insert(VarId(0), 1.0);
        values.insert(VarId(1), 1.0);
        values.insert(VarId(2), 5.0);

        let t0 = RigidTransform::identity();
        let t1 = t0.compose(&one_dof_trans_from_value([1.0, 0.0, 0.0], 1.0));
        let t2 = t0.compose(&one_dof_trans_from_value([1.0, 0.0, 0.0], 1.0));
        let t3 = t1;
        let base_transforms = vec![t0, t1, t2, t3];

        let reactions =
            compute_fixed_operation_forces(&system, &base_transforms, &values).expect("reactions");

        println!("reactions: {:?}", reactions);

        let anchor = reactions.get("anchor").expect("anchor reaction");
        let f = anchor[0].abs();
        assert!((f - 5.0).abs() < 1e-6, "expected |reaction| ~= 5, got {f}");
    }

    #[test]
    fn test_branching_loads_fixed_active() {
        // Model similar to test_dxdc_branching with extra TY on branch A.
        // Branch A: tx var0 -> ty var5 (both Fixed)
        // Branch B: ty var1 -> rz var2 -> tx var3 -> rz var4
        // Node 5 (tx in branch B) is Active with 1N force.
        let nodes = vec![
            Node::Position { previous: vec![] }, // 0 origin
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [1.0, 0.0, 0.0],
                    dist: VarRef::Id(VarId(0)),
                    constraint_status: ConstraintStatus::Fixed(InputType::OneDofInput(
                        VarRef::Id(VarId(10)),
                    )),
                },
                previous: NodeId(0),
            }, // 1 branch A tx
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [0.0, 1.0, 0.0],
                    dist: VarRef::Id(VarId(5)),
                    constraint_status: ConstraintStatus::Fixed(InputType::OneDofInput(
                        VarRef::Id(VarId(11)),
                    )),
                },
                previous: NodeId(1),
            }, // 2 branch A ty
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [0.0, 1.0, 0.0],
                    dist: VarRef::Id(VarId(1)),
                    constraint_status: ConstraintStatus::Passive,
                },
                previous: NodeId(0),
            }, // 3 branch B ty
            Node::Operation {
                op_type: OperationType::OneDofRot {
                    axis: [0.0, 0.0, 1.0],
                    angle: VarRef::Id(VarId(2)),
                    constraint_status: ConstraintStatus::Passive,
                },
                previous: NodeId(3),
            }, // 4 branch B rz
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [0.0, 1.0, 0.0],
                    dist: VarRef::Id(VarId(3)),
                    constraint_status: ConstraintStatus::Active(InputType::OneDofInput(
                        VarRef::Id(VarId(12)),
                    )),
                },
                previous: NodeId(4),
            }, // 5 branch B tx (active)
            Node::Operation {
                op_type: OperationType::OneDofRot {
                    axis: [0.0, 0.0, 1.0],
                    angle: VarRef::Id(VarId(4)),
                    constraint_status: ConstraintStatus::Passive,
                },
                previous: NodeId(5),
            }, // 6 branch B rz
            Node::Position {
                previous: vec![NodeId(2), NodeId(6)],
            }, // 7 collapse
        ];

        let mut node_names = HashMap::new();
        node_names.insert(NodeId(1), "branchA_tx".to_string());
        node_names.insert(NodeId(2), "branchA_ty".to_string());
        let system = System::new(nodes, node_names, HashMap::new());

        let mut values = HashMap::new();
        values.insert(VarId(0), 1.0);
        values.insert(VarId(5), 0.0);
        values.insert(VarId(1), 1.0);
        values.insert(VarId(2), std::f64::consts::FRAC_PI_4);
        values.insert(VarId(3), -2.0_f64.sqrt());
        values.insert(VarId(4), -std::f64::consts::FRAC_PI_4);
        values.insert(VarId(10), 0.0);
        values.insert(VarId(11), 0.0);
        values.insert(VarId(12), 1.0);

        // Build base transforms from the values
        let t0 = RigidTransform::identity();
        let t1 = t0.compose(&one_dof_trans_from_value([1.0, 0.0, 0.0], 1.0));
        let t2_raw = t1.compose(&one_dof_trans_from_value([0.0, 1.0, 0.0], 0.0));
        let t3 = t0.compose(&one_dof_trans_from_value([0.0, 1.0, 0.0], 1.0));
        let t4 = t3.compose(&one_dof_rot_from_value([0.0, 0.0, 1.0], std::f64::consts::FRAC_PI_4));
        let t5 = t4.compose(&one_dof_trans_from_value([0.0, 1.0, 0.0], -2.0_f64.sqrt()));
        let t6 = t5.compose(&one_dof_rot_from_value([0.0, 0.0, 1.0], -std::f64::consts::FRAC_PI_4));
        let t2 = RigidTransform::from_translation(DualTranslation::new(
            t6.translation.x,
            t6.translation.y,
            t6.translation.z,
        ));
        let t7 = t6;
        let base_transforms = vec![t0, t1, t2, t3, t4, t5, t6, t7];

        let end_a = &base_transforms[2];
        let end_b = &base_transforms[6];
        let e = rigid_transform::error_between(end_a, end_b);
        let diff = [
            e[0].value().abs(),
            e[1].value().abs(),
            e[2].value().abs(),
            e[3].value().abs(),
            e[4].value().abs(),
            e[5].value().abs(),
        ];
        assert!(
            diff.iter().all(|v| *v < 1e-9),
            "branch ends should coincide (pos+rot), diff = {:?}",
            diff
        );

        let reactions =
            compute_fixed_operation_forces(&system, &base_transforms, &values).expect("reactions");

        println!("branching reactions: {:?}", reactions);
        assert!(reactions.contains_key("branchA_tx"));
        assert!(reactions.contains_key("branchA_ty"));
    }
}
