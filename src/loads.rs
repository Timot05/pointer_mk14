use crate::dual::Dual;
use crate::quaternion::Quaternion;
use crate::rigid_transform::{self, RigidTransform};
use crate::translation::Translation as DualTranslation;
use nalgebra::linalg::LU;
use nalgebra::{DMatrix, DVector};
use std::collections::{HashMap, HashSet};

use crate::model::{
    ConstraintStatus, ConstraintType, InputType, LoadNode, Node, NodeId, OperationType, Solved,
    SolvedValue, System,
};

use crate::spanning_tree::{extract_spanning_tree, TreeEdge};

pub struct LoadConfig {
    pub operation_statuses: HashMap<NodeId, ConstraintStatus>,
}

/// A complete load system ready for analysis
pub struct LoadSystem {
    pub nodes: Vec<LoadNode>,
    pub root: NodeId,
}

/// Determines the parent-child orientation based on the original system structure.
/// Returns (system_parent, system_child) where system_child has system_parent as its previous.
fn get_system_parent_child(system: &System<Solved>, edge: &TreeEdge) -> (NodeId, NodeId) {
    let has_as_previous = |node_id: NodeId, potential_prev: NodeId| -> bool {
        match &system.nodes[node_id.0].0 {
            Node::Position { previous, .. } => previous.contains(&potential_prev),
            Node::Operation { previous, .. } => *previous == potential_prev,
        }
    };

    // Check which direction the edge goes in the original system
    let node_has_parent = has_as_previous(edge.node, edge.parent);
    let parent_has_node = has_as_previous(edge.parent, edge.node);

    match (node_has_parent, parent_has_node) {
        (true, false) => (edge.parent, edge.node),
        (false, true) => (edge.node, edge.parent),
        _ => panic!(
            "Invalid edge: node {} and parent {} are not connected in original system",
            edge.node.0, edge.parent.0
        ),
    }
}

/// Extract the constraint type from a node
fn get_constraint_type(system: &System<Solved>, node_id: NodeId) -> ConstraintType {
    match &system.nodes[node_id.0].0 {
        Node::Position { .. } => ConstraintType::Identity,
        Node::Operation { op_type, .. } => match op_type {
            OperationType::OneDofRot { axis, .. } => ConstraintType::OneDofRot { axis: *axis },
            OperationType::TwoDofRot { .. } => ConstraintType::TwoDofRot,
            OperationType::ThreeDofRot { .. } => ConstraintType::ThreeDofRot,
            OperationType::OneDofTrans { axis, .. } => ConstraintType::OneDofTrans { axis: *axis },
            OperationType::TwoDofTrans { .. } => ConstraintType::TwoDofTrans,
            OperationType::ThreeDofTrans { .. } => ConstraintType::ThreeDofTrans,
        },
    }
}

/// Get the solved position of a node
fn get_node_position(system: &System<Solved>, node_id: NodeId) -> RigidTransform {
    match &system.nodes[node_id.0].0 {
        Node::Position { pose, .. } => *pose,
        Node::Operation { previous, .. } => {
            // For operations, we need to get the position at the parent and compose
            // For now, just get the parent's position (the operation's "frame")
            get_node_position(system, *previous)
        }
    }
}

/// Build a single LoadNode from a spanning tree edge
fn build_load_node(system: &System<Solved>, edge: &TreeEdge, status: ConstraintStatus) -> LoadNode {
    let (sys_parent, sys_child) = get_system_parent_child(system, edge);
    let position = get_node_position(system, sys_parent);

    LoadNode::new(sys_child, sys_parent, position, status)
}

/// Determine the default constraint status for a node based on its type
fn default_status_for_node(system: &System<Solved>, node_id: NodeId) -> ConstraintStatus {
    let constraint_type = get_constraint_type(system, node_id);
    match constraint_type {
        ConstraintType::Identity => ConstraintStatus::Fixed,
        ct => ConstraintStatus::Passive(ct),
    }
}

/// Build the complete load system from a solved system and load configuration
pub fn build_load_system(system: &System<Solved>, load_config: &LoadConfig) -> LoadSystem {
    // Get selected node IDs (non-fixed operations that we want in the spanning tree)
    let selected_node_ids: HashSet<NodeId> = load_config
        .operation_statuses
        .iter()
        .filter_map(|(node_id, status)| match status {
            ConstraintStatus::Fixed => None,
            ConstraintStatus::Passive(_) => Some(*node_id),
            ConstraintStatus::Active(_, _) => Some(*node_id),
        })
        .collect();

    let spanning_tree = extract_spanning_tree(system, &selected_node_ids);

    let load_nodes: Vec<LoadNode> = spanning_tree
        .edges
        .iter()
        .map(|edge| {
            // Get the system child (the node that defines the constraint)
            let (_, sys_child) = get_system_parent_child(system, edge);

            // Look up status from config, or use default
            let status = load_config
                .operation_statuses
                .get(&sys_child)
                .cloned()
                .unwrap_or_else(|| default_status_for_node(system, sys_child));

            build_load_node(system, edge, status)
        })
        .collect();

    LoadSystem {
        nodes: load_nodes,
        root: spanning_tree.root,
    }
}

// -------------------------
// float vec helpers
// -------------------------

#[allow(dead_code)]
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
fn error6_in_frame(frame: &RigidTransform, a: &RigidTransform, b: &RigidTransform) -> [Dual; 6] {
    let e6 = rigid_transform::error_between(a, b); // [dx dy dz rx ry rz] (world-ish)

    let inv_frame_rot = frame.rotation.conjugate();

    let dt_w = [e6[0], e6[1], e6[2]];
    let dr_w = [e6[3], e6[4], e6[5]];

    let dt_l = rotate_vec_by_quat(&inv_frame_rot, &dt_w);
    let dr_l = rotate_vec_by_quat(&inv_frame_rot, &dr_w);

    [dt_l[0], dt_l[1], dt_l[2], dr_l[0], dr_l[1], dr_l[2]]
}

/// Compute the constrained error based on constraint type and status
pub fn error_between_constrained(
    frame: &RigidTransform,
    status: &ConstraintStatus,
    a: &RigidTransform,
    b: &RigidTransform,
) -> Vec<Dual> {
    let e6 = error6_in_frame(frame, a, b);
    let dt = [e6[0], e6[1], e6[2]];
    let dr = [e6[3], e6[4], e6[5]];

    // Get the effective constraint type based on status
    let effective_ct = match status {
        ConstraintStatus::Fixed => &ConstraintType::Identity,
        ConstraintStatus::Passive(ct) => ct,
        ConstraintStatus::Active(ct, _) => ct,
    };

    match effective_ct {
        ConstraintType::Identity => vec![dt[0], dt[1], dt[2], dr[0], dr[1], dr[2]],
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
        SolvedValue::Free(_, f) | SolvedValue::Solved(_, f) | SolvedValue::Const(_, f) => *f,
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
        OperationType::TwoDofRot { a, b } => RigidTransform::from_rotation(Quaternion::exp(&[
            Dual::constant(get_value(a)),
            Dual::constant(get_value(b)),
            Dual::constant(0.0),
        ])),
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
        OperationType::OneDofRot { angle, .. } => matches!(angle, SolvedValue::Free(_, _)),
        OperationType::TwoDofRot { a, b } => {
            matches!(a, SolvedValue::Free(_, _)) && matches!(b, SolvedValue::Free(_, _))
        }
        OperationType::ThreeDofRot { a, b, c } => {
            matches!(a, SolvedValue::Free(_, _))
                && matches!(b, SolvedValue::Free(_, _))
                && matches!(c, SolvedValue::Free(_, _))
        }
        OperationType::OneDofTrans { dist, .. } => matches!(dist, SolvedValue::Free(_, _)),
        OperationType::TwoDofTrans { a, b } => {
            matches!(a, SolvedValue::Free(_, _)) && matches!(b, SolvedValue::Free(_, _))
        }
        OperationType::ThreeDofTrans { a, b, c } => {
            matches!(a, SolvedValue::Free(_, _))
                && matches!(b, SolvedValue::Free(_, _))
                && matches!(c, SolvedValue::Free(_, _))
        }
    }
}

// -------------------------
// Constraint planning using LoadSystem
// -------------------------

#[derive(Clone, Debug)]
pub struct RowSpec {
    pub row_start: usize,
    pub row_len: usize,
    pub node: NodeId,
    pub previous: NodeId,
    pub status: ConstraintStatus,
    pub labels: Vec<String>,
}

#[derive(Clone, Debug)]
pub struct ConstraintPlan {
    pub input_vector_ids: Vec<NodeId>,
    pub rows: Vec<RowSpec>,
    pub total_rows: usize,
}

pub fn constraint_component_labels(status: &ConstraintStatus) -> Vec<String> {
    let ct = match status {
        ConstraintStatus::Fixed => &ConstraintType::Identity,
        ConstraintStatus::Passive(ct) => ct,
        ConstraintStatus::Active(ct, _) => ct,
    };

    match ct {
        ConstraintType::Identity => vec![
            "x".to_string(),
            "y".to_string(),
            "z".to_string(),
            "rx".to_string(),
            "ry".to_string(),
            "rz".to_string(),
        ],
        ConstraintType::ThreeDofRot => {
            vec!["x".to_string(), "y".to_string(), "z".to_string()]
        }
        ConstraintType::TwoDofRot => vec![
            "x".to_string(),
            "y".to_string(),
            "z".to_string(),
            "rz".to_string(),
        ],
        ConstraintType::OneDofRot { .. } => vec![
            "x".to_string(),
            "y".to_string(),
            "z".to_string(),
            "r_perp1".to_string(),
            "r_perp2".to_string(),
        ],
        ConstraintType::ThreeDofTrans => {
            vec!["rx".to_string(), "ry".to_string(), "rz".to_string()]
        }
        ConstraintType::TwoDofTrans => vec![
            "z".to_string(),
            "rx".to_string(),
            "ry".to_string(),
            "rz".to_string(),
        ],
        ConstraintType::OneDofTrans { .. } => vec![
            "t_perp1".to_string(),
            "t_perp2".to_string(),
            "rx".to_string(),
            "ry".to_string(),
            "rz".to_string(),
        ],
    }
}

/// Build a constraint plan from a LoadSystem
pub fn build_constraint_plan_from_load_system(
    system: &System<Solved>,
    load_system: &LoadSystem,
) -> ConstraintPlan {
    // Input vector IDs: all free operations + all position nodes except origin
    let mut input_vector_ids: Vec<NodeId> = Vec::new();

    // Add free operation nodes
    for (idx, (node, _)) in system.nodes.iter().enumerate() {
        if let Node::Operation { op_type, .. } = node {
            if is_op_free(op_type) {
                input_vector_ids.push(NodeId(idx));
            }
        }
    }

    // Add position nodes (except origin)
    for (idx, (node, _)) in system.nodes.iter().enumerate() {
        if let Node::Position { previous, .. } = node {
            if !previous.is_empty() {
                input_vector_ids.push(NodeId(idx));
            }
        }
    }

    // Create a set for fast lookup
    let input_set: HashSet<NodeId> = input_vector_ids.iter().copied().collect();

    // Build rows from LoadSystem nodes, but only include constraints where
    // at least one of the nodes is in the input vector (otherwise the Jacobian
    // row would be all zeros)
    let mut rows = Vec::new();
    let mut row_start = 0usize;

    for load_node in &load_system.nodes {
        let node_id = load_node.node();
        let prev_id = load_node.previous();

        // Skip if neither node is in the input vector (would produce zero Jacobian row)
        if !input_set.contains(&node_id) && !input_set.contains(&prev_id) {
            continue;
        }

        let labels = constraint_component_labels(load_node.status());
        let row_len = labels.len();

        rows.push(RowSpec {
            row_start,
            row_len,
            node: node_id,
            previous: prev_id,
            status: load_node.status().clone(),
            labels,
        });
        row_start += row_len;
    }

    ConstraintPlan {
        input_vector_ids,
        rows,
        total_rows: row_start,
    }
}

/// Print the Jacobian matrix with labeled rows and columns for debugging.
pub fn print_jacobian(jacobian: &[Vec<f64>], input_names: &[String], output_names: &[String]) {
    // Expand input names to 6 DOFs each
    let dof_labels = ["x", "y", "z", "rx", "ry", "rz"];
    let col_labels: Vec<String> = input_names
        .iter()
        .flat_map(|name| dof_labels.iter().map(move |dof| format!("{}_{}", name, dof)))
        .collect();

    // Print header
    print!("{:>20} |", "");
    for label in &col_labels {
        print!("{:>10}", label);
    }
    println!();

    // Print separator
    print!("{:->20}-+", "");
    for _ in &col_labels {
        print!("{:->10}", "");
    }
    println!();

    // Print rows
    for (i, row) in jacobian.iter().enumerate() {
        let row_label = output_names.get(i).map(|s| s.as_str()).unwrap_or("?");
        print!("{:>20} |", row_label);
        for val in row {
            if val.abs() < 1e-10 {
                print!("{:>10}", ".");
            } else {
                print!("{:>10.3}", val);
            }
        }
        println!();
    }
}

/// Create the names of the residual input variables and the constraint outputs
pub fn name_vectors_from_plan(
    system: &System<Solved>,
    plan: &ConstraintPlan,
) -> (Vec<String>, Vec<String>) {
    let get_name = |node_id: NodeId| -> String {
        match &system.nodes[node_id.0] {
            (_, Some(name)) => name.clone(),
            (_, None) => format!("node{}", node_id.0),
        }
    };

    let input_names: Vec<String> = plan
        .input_vector_ids
        .iter()
        .map(|&id| get_name(id))
        .collect();
    let output_names: Vec<String> = plan
        .rows
        .iter()
        .flat_map(|row| {
            let base_name = format!("{} - {}", get_name(row.node), get_name(row.previous));
            row.labels
                .iter()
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
                let last_tfm =
                    get_pos_exact(system, *previous).compose(&op_to_rigid_transform(op_type));
                last_tfm.compose(&disturbed_tfms(node_id))
            } else {
                // fixed operation
                get_pos_disturbed(system, disturbed_tfms, *previous)
                    .compose(&op_to_rigid_transform(op_type))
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
            get_pos_disturbed(system, disturbed_tfms, *previous)
                .compose(&op_to_rigid_transform(op_type))
        }
    }
}

/// Get zero vector for input vector IDs
pub fn get_zero_vector(input_vector_ids: &[NodeId]) -> Vec<Dual> {
    vec![Dual::constant(0.0); 6 * input_vector_ids.len()]
}

/// Build residual function from a prepared constraint plan.
pub fn build_residual_from_plan<'a>(
    system: &'a System<Solved>,
    plan: &'a ConstraintPlan,
) -> impl Fn(&[Dual]) -> Vec<Dual> + 'a {
    move |q: &[Dual]| -> Vec<Dual> {
        let get_tangent_fn = |id: NodeId| get_tangent(&plan.input_vector_ids, q, id);
        let get_disturbed = |node_id| get_pos_disturbed(system, &get_tangent_fn, node_id);

        plan.rows
            .iter()
            .flat_map(|row| {
                let frame = get_disturbed(row.previous);
                // Use get_disturbed for both nodes to capture the tangent effects
                error_between_constrained(
                    &frame,
                    &row.status,
                    &get_disturbed(row.node),
                    &get_disturbed(row.previous),
                )
            })
            .collect()
    }
}

/// Build generalized forces vector from LoadSystem
///
/// For each input node, extracts the load from Active status or returns zeros for Passive/Fixed.
/// The output is a 6-DOF vector per node [fx, fy, fz, mx, my, mz] in the tangent space.
pub fn build_generalized_forces(
    system: &System<Solved>,
    plan: &ConstraintPlan,
    load_system: &LoadSystem,
) -> Vec<f64> {
    // Build a map from node ID to its status in the load system
    let status_map: HashMap<NodeId, &ConstraintStatus> = load_system
        .nodes
        .iter()
        .map(|ln| (ln.node(), ln.status()))
        .collect();

    plan.input_vector_ids
        .iter()
        .flat_map(|&node_id| {
            // Position nodes always return zeros
            if matches!(&system.nodes[node_id.0].0, Node::Position { .. }) {
                return vec![0.0; 6];
            }

            match status_map.get(&node_id) {
                Some(ConstraintStatus::Active(_, input)) => {
                    match &system.nodes[node_id.0].0 {
                        Node::Operation { op_type, .. } => {
                            input_to_generalized_force(op_type, &input)
                        }
                        Node::Position { .. } => unreachable!(),
                    }
                }
                _ => vec![0.0; 6],
            }
        })
        .collect()
}

/// Convert an InputType to a 6-DOF generalized force vector based on operation type
fn input_to_generalized_force(op: &OperationType<SolvedValue>, input: &InputType) -> Vec<f64> {
    match (op, input) {
        // Rotation operations -> torques in rotation DOFs
        (OperationType::OneDofRot { axis, .. }, InputType::OneDofInput(torque)) => {
            let axis_norm = normalize3f(axis[0], axis[1], axis[2]);
            vec![
                0.0,
                0.0,
                0.0,
                axis_norm.0 * torque,
                axis_norm.1 * torque,
                axis_norm.2 * torque,
            ]
        }
        (OperationType::TwoDofRot { .. }, InputType::TwoDofInput(a, b)) => {
            vec![0.0, 0.0, 0.0, *a, *b, 0.0]
        }
        (OperationType::ThreeDofRot { .. }, InputType::ThreeDofInput(a, b, c)) => {
            vec![0.0, 0.0, 0.0, *a, *b, *c]
        }
        // Translation operations -> forces in translation DOFs
        (OperationType::OneDofTrans { axis, .. }, InputType::OneDofInput(force)) => {
            let axis_norm = normalize3f(axis[0], axis[1], axis[2]);
            vec![
                axis_norm.0 * force,
                axis_norm.1 * force,
                axis_norm.2 * force,
                0.0,
                0.0,
                0.0,
            ]
        }
        (OperationType::TwoDofTrans { .. }, InputType::TwoDofInput(a, b)) => {
            vec![*a, *b, 0.0, 0.0, 0.0, 0.0]
        }
        (OperationType::ThreeDofTrans { .. }, InputType::ThreeDofInput(a, b, c)) => {
            vec![*a, *b, *c, 0.0, 0.0, 0.0]
        }
        // Mismatched input type for operation - return zeros
        _ => vec![0.0; 6],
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
    use crate::dual::Dual;
    use crate::model::VarId;
    use std::collections::HashMap;

    /// Test a simple cantilever-like structure with a single force
    ///
    /// System structure:
    ///     origin (0)
    ///      /    \
    ///  anchor(1) slider(2)
    ///      \    /
    ///       end(3)
    ///
    /// anchor is Fixed, slider has Active force
    #[test]
    fn test_simple_cantilever_with_load_system() {
        // Build the system with a loop
        let origin = (
            Node::Position {
                pose: RigidTransform::identity(),
                previous: vec![],
            },
            Some("origin".to_string()),
        );

        let anchor = (
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [0.0, 0.0, 1.0],
                    dist: SolvedValue::Const(VarId(0), 2.0),
                },
                previous: NodeId(0),
            },
            Some("anchor".to_string()),
        );

        let slider = (
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [0.0, 0.0, 1.0], // Translation along Z
                    dist: SolvedValue::Free(VarId(1), 2.0), // 2 units along Z
                },
                previous: NodeId(0),
            },
            Some("slider".to_string()),
        );

        let end_point = (
            Node::Position {
                pose: RigidTransform::from_translation(DualTranslation::new(
                    Dual::constant(0.0),
                    Dual::constant(0.0),
                    Dual::constant(2.0),
                )),
                previous: vec![NodeId(2), NodeId(1)], // Both slider and anchor
            },
            Some("end".to_string()),
        );

        let system = System::new_solved(vec![origin, anchor, slider, end_point], HashMap::new());

        // Build load config: anchor is Fixed, slider is Active with 10N force
        let mut operation_statuses = HashMap::new();
        operation_statuses.insert(NodeId(1), ConstraintStatus::Fixed);
        operation_statuses.insert(
            NodeId(2),
            ConstraintStatus::Active(
                ConstraintType::OneDofTrans {
                    axis: [0.0, 0.0, 1.0],
                },
                InputType::OneDofInput(10.0),
            ),
        );

        let load_config = LoadConfig { operation_statuses };

        // Build the load system
        let load_system = build_load_system(&system, &load_config);

        println!("Load system has {} nodes", load_system.nodes.len());
        println!("Root: {:?}", load_system.root);
        println!("\nLoad system nodes:");
        for (i, load_node) in load_system.nodes.iter().enumerate() {
            let node_name = system.get_node_name(load_node.node()).unwrap_or("?");
            let prev_name = system.get_node_name(load_node.previous()).unwrap_or("?");
            println!(
                "  [{}] {} -> {} : {:?}",
                i,
                prev_name,
                node_name,
                load_node.status()
            );
        }

        // Build constraint plan from load system
        let plan = build_constraint_plan_from_load_system(&system, &load_system);
        let (input_names, output_names) = name_vectors_from_plan(&system, &plan);

        println!("\nInput nodes: {:?}", input_names);
        println!("Output constraints: {:?}", output_names);

        // Build the residual function
        let residual_fn = build_residual_from_plan(&system, &plan);

        // Compute jacobian at zero
        let zero_vector = get_zero_vector(&plan.input_vector_ids);
        let jacobian =
            crate::dual::jacobian(&residual_fn, &zero_vector).expect("Failed to compute jacobian");

        println!("\nJacobian:");
        print_jacobian(&jacobian, &input_names, &output_names);

        // Build generalized forces
        let generalized_forces = build_generalized_forces(&system, &plan, &load_system);
        println!("\nGeneralized forces: {:?}", generalized_forces);

        // Solve for reaction loads
        let solution = solve_lagrange_multipliers(&jacobian, &generalized_forces)
            .expect("Failed to solve for Lagrange multipliers");

        println!("\nReaction loads (Lagrange multipliers): {:?}", solution);

        // Print results by constraint
        println!("\nResults by constraint:");
        let mut output_idx = 0;
        for row in &plan.rows {
            let node_name = system.get_node_name(row.node).unwrap_or("?");
            let prev_name = system.get_node_name(row.previous).unwrap_or("?");
            print!("  {} - {}: ", node_name, prev_name);
            for (j, label) in row.labels.iter().enumerate() {
                if output_idx + j < solution.len() {
                    print!("{}={:.4} ", label, solution[output_idx + j]);
                }
            }
            println!();
            output_idx += row.labels.len();
        }
    }
}
