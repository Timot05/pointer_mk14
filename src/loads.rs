use crate::dual::{self, Dual};
use crate::quaternion::Quaternion;
use crate::rigid_transform::{self, RigidTransform};
use crate::translation::Translation as DualTranslation;
use nalgebra::linalg::SVD;
use nalgebra::{DMatrix, DVector};
use std::collections::{HashMap, HashSet};

// Process for 

use crate::model::{
    ConstraintStatus, InputType, Node, NodeId, OperationType, System, VarId,
};

// which nodes the user wants to set free
pub type IncomingConfig = Vec<VarId>;

// Which nodes are moving as a result
pub type MovingNodes = Vec<NodeId>;

/// Extract the kinematic VarIds from an OperationType (angle, dist, a, b, c).
fn op_kinematic_var_ids(op: &OperationType<VarId>) -> Vec<VarId> {
    match op {
        OperationType::OneDofRot { angle, .. } => vec![*angle],
        OperationType::TwoDofRot { a, b, .. } => vec![*a, *b],
        OperationType::ThreeDofRot { a, b, c, .. } => vec![*a, *b, *c],
        OperationType::OneDofTrans { dist, .. } => vec![*dist],
        OperationType::TwoDofTrans { a, b, .. } => vec![*a, *b],
        OperationType::ThreeDofTrans { a, b, c, .. } => vec![*a, *b, *c],
    }
}

/// Determine which nodes move given the free variables and incoming config.
///
/// An Operation node is "moving" if ALL its kinematic VarIds are in
/// `free_vars ∪ incoming`.
pub fn compute_moving_nodes(
    system: &System<VarId>,
    free_vars: &HashSet<VarId>,
    incoming: &IncomingConfig,
) -> MovingNodes {
    let all_free: HashSet<VarId> = free_vars.union(&incoming.iter().copied().collect()).copied().collect();

    system.nodes.iter().enumerate()
        .filter_map(|(idx, node)| {
            let Node::Operation { op_type, .. } = node else { return None };
            let vars = op_kinematic_var_ids(op_type);
            if !vars.is_empty() && vars.iter().all(|v| all_free.contains(v)) {
                Some(NodeId(idx))
            } else {
                None
            }
        })
        .collect()
}

/// Effective constraint status used internally by the loads solver.
/// `FullyConstrained` replaces the old `Fixed` concept: it means all 6 DOFs are locked
/// and reaction forces must be solved for. This applies to Position nodes and to
/// Operation nodes whose `Active` input values are unresolved (unknown).
#[derive(Clone, Debug)]
enum EffectiveStatus {
    FullyConstrained,
    Passive,
    Active(InputType<VarId>),
}

fn is_input_known(input: &InputType<VarId>, values: &HashMap<VarId, f64>) -> bool {
    match input {
        InputType::OneDofInput(a) => values.contains_key(a),
        InputType::TwoDofInput(a, b) => values.contains_key(a) && values.contains_key(b),
        InputType::ThreeDofInput(a, b, c) => {
            values.contains_key(a) && values.contains_key(b) && values.contains_key(c)
        }
    }
}

fn op_constraint_status(op: &OperationType<VarId>) -> &ConstraintStatus<VarId> {
    match op {
        OperationType::OneDofRot { constraint_status, .. }
        | OperationType::TwoDofRot { constraint_status, .. }
        | OperationType::ThreeDofRot { constraint_status, .. }
        | OperationType::OneDofTrans { constraint_status, .. }
        | OperationType::TwoDofTrans { constraint_status, .. }
        | OperationType::ThreeDofTrans { constraint_status, .. } => constraint_status,
    }
}

fn build_effective_statuses(
    system: &System<VarId>,
    values: &HashMap<VarId, f64>,
    moving_nodes: &MovingNodes,
) -> Result<HashMap<NodeId, EffectiveStatus>, String> {
    let moving_set: HashSet<NodeId> = moving_nodes.iter().copied().collect();
    let mut statuses = HashMap::new();

    for (idx, node) in system.nodes.iter().enumerate() {
        let node_id = NodeId(idx);
        let status = match node {
            Node::Position { .. } => EffectiveStatus::FullyConstrained,
            Node::Operation { op_type, .. } => {
                let cs = op_constraint_status(op_type);
                let is_moving = moving_set.contains(&node_id);
                match cs {
                    ConstraintStatus::Active(input) => {
                        if !is_moving {
                            return Err(format!(
                                "node {} is Active but not in moving nodes",
                                idx,
                            ));
                        }
                        if is_input_known(input, values) {
                            EffectiveStatus::Active(input.clone())
                        } else {
                            EffectiveStatus::FullyConstrained
                        }
                    }
                    ConstraintStatus::Passive => {
                        if is_moving {
                            EffectiveStatus::Passive
                        } else {
                            EffectiveStatus::FullyConstrained
                        }
                    }
                }
            }
        };
        statuses.insert(node_id, status);
    }

    Ok(statuses)
}

// -----------------------------------------------------------------
// Constraint type, specs & plan
// -----------------------------------------------------------------

/// Purely geometric joint type — separate from locked/free status.
/// Determines which DOF components are constrained.
#[derive(Clone, Debug)]
pub enum ConstraintType {
    Fixed,
    OneDofRot { axis: [f64; 3] },
    TwoDofRot,
    ThreeDofRot,
    OneDofTrans { axis: [f64; 3] },
    TwoDofTrans,
    ThreeDofTrans,
}

fn constraint_type_from_op(op: &OperationType<VarId>) -> ConstraintType {
    match op {
        OperationType::OneDofRot { axis, .. } => ConstraintType::OneDofRot { axis: *axis },
        OperationType::TwoDofRot { .. } => ConstraintType::TwoDofRot,
        OperationType::ThreeDofRot { .. } => ConstraintType::ThreeDofRot,
        OperationType::OneDofTrans { axis, .. } => ConstraintType::OneDofTrans { axis: *axis },
        OperationType::TwoDofTrans { .. } => ConstraintType::TwoDofTrans,
        OperationType::ThreeDofTrans { .. } => ConstraintType::ThreeDofTrans,
    }
}

/// A constraint specification.
/// `first` is the input node, `second` is its ancestor.
/// - Operation self-constraints: `first == second`, constraint_type from op
/// - Position-ancestor constraints: `first` = position node, `second` = ancestor, Fixed
#[derive(Clone, Debug)]
struct ConstraintSpec {
    first: NodeId,
    second: NodeId,
    constraint_type: ConstraintType,
}

/// Return labels for the constrained DOF components given a constraint type.
/// If `is_locked` is true, all 6 DOFs are constrained regardless of joint type.
fn constraint_component_labels(ct: &ConstraintType, is_locked: bool) -> Vec<String> {
    if is_locked {
        return vec!["x", "y", "z", "rx", "ry", "rz"]
            .into_iter().map(String::from).collect();
    }
    match ct {
        ConstraintType::Fixed => vec!["x", "y", "z", "rx", "ry", "rz"],
        ConstraintType::OneDofRot { .. } => vec!["x", "y", "z", "r_perp1", "r_perp2"],
        ConstraintType::TwoDofRot => vec!["x", "y", "z", "rz"],
        ConstraintType::ThreeDofRot => vec!["x", "y", "z"],
        ConstraintType::OneDofTrans { .. } => vec!["t_perp1", "t_perp2", "rx", "ry", "rz"],
        ConstraintType::TwoDofTrans => vec!["z", "rx", "ry", "rz"],
        ConstraintType::ThreeDofTrans => vec!["rx", "ry", "rz"],
    }
    .into_iter()
    .map(String::from)
    .collect()
}

#[derive(Clone, Debug)]
pub struct RowSpec {
    pub row_start: usize,
    pub row_len: usize,
    pub first: NodeId,
    pub second: NodeId,
    pub constraint_type: ConstraintType,
    pub labels: Vec<String>,
}

#[derive(Clone, Debug)]
pub struct ConstraintPlan {
    /// Operation node IDs that form the DOF input vector (6 tangent DOFs each).
    pub input_node_ids: Vec<NodeId>,
    pub rows: Vec<RowSpec>,
    pub total_rows: usize,
}

/// Collect the DOF input nodes and all constraints.
///
/// Input vector = Operation nodes + non-origin Position nodes (6 DOFs each).
///
/// For each input node, constraints are generated against its ancestors:
/// - **Operation** nodes: ancestor is `[self]` → self-constraint
///   `(op, op, joint_type)`. Constrains the locked DOFs.
/// - **Position** nodes: ancestors are the `previous` list → one constraint
///   per ancestor: `(pos, ancestor, Fixed)`. All 6 DOFs constrained.
fn collect_constraints(
    system: &System<VarId>,
) -> (Vec<NodeId>, Vec<ConstraintSpec>) {
    // Operation nodes
    let op_node_ids: Vec<NodeId> = system
        .nodes
        .iter()
        .enumerate()
        .filter_map(|(idx, n)| match n {
            Node::Operation { .. } => Some(NodeId(idx)),
            _ => None,
        })
        .collect();

    // Position nodes (excluding origin node 0)
    let pos_node_ids: Vec<NodeId> = system
        .nodes
        .iter()
        .enumerate()
        .filter_map(|(idx, n)| match n {
            Node::Position { .. } if idx != 0 => Some(NodeId(idx)),
            _ => None,
        })
        .collect();

    let input_node_ids = [op_node_ids, pos_node_ids].concat();

    let mut constraints = Vec::new();

    for &node_id in &input_node_ids {
        let (ancestors, ct) = match &system.nodes[node_id.0] {
            Node::Operation { op_type, .. } => {
                (vec![node_id], constraint_type_from_op(op_type))
            }
            Node::Position { previous, .. } => {
                (previous.clone(), ConstraintType::Fixed)
            }
        };

        for ancestor_id in ancestors {
            constraints.push(ConstraintSpec {
                first: node_id,
                second: ancestor_id,
                constraint_type: ct.clone(),
            });
        }
    }

    (input_node_ids, constraints)
}

/// Assemble the full constraint plan with row offsets and labels.
fn build_constraint_plan(
    system: &System<VarId>,
    node_statuses: &HashMap<NodeId, EffectiveStatus>,
) -> ConstraintPlan {
    let (input_node_ids, constraints) = collect_constraints(system);

    let mut rows = Vec::new();
    let mut row_start = 0usize;

    for spec in &constraints {
        let is_locked = matches!(
            node_statuses.get(&spec.first),
            Some(EffectiveStatus::FullyConstrained) | None
        );
        let labels = constraint_component_labels(&spec.constraint_type, is_locked);
        let row_len = labels.len();

        rows.push(RowSpec {
            row_start,
            row_len,
            first: spec.first,
            second: spec.second,
            constraint_type: spec.constraint_type.clone(),
            labels,
        });
        row_start += row_len;
    }

    ConstraintPlan {
        input_node_ids,
        rows,
        total_rows: row_start,
    }
}

// -----------------------------------------------------------------
// Residual helpers & builder
// -----------------------------------------------------------------

fn normalize3f(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let n = (x * x + y * y + z * z).sqrt();
    if n == 0.0 {
        panic!("zero-length axis");
    }
    (x / n, y / n, z / n)
}

fn cross3f(ax: f64, ay: f64, az: f64, bx: f64, by: f64, bz: f64) -> (f64, f64, f64) {
    (
        ay * bz - az * by,
        az * bx - ax * bz,
        ax * by - ay * bx,
    )
}

/// Build an orthonormal basis (u,v,w) where w is the normalized axis.
fn basis_from_axis(axis: (f64, f64, f64)) -> ((f64, f64, f64), (f64, f64, f64), (f64, f64, f64)) {
    let w = normalize3f(axis.0, axis.1, axis.2);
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

fn dot3_dual_const(bx: f64, by: f64, bz: f64, v: &[Dual]) -> Dual {
    Dual::constant(bx) * v[0] + Dual::constant(by) * v[1] + Dual::constant(bz) * v[2]
}

/// Full 6D error [dt; dr] expressed in `frame` coordinates.
fn error6_in_frame(frame: &RigidTransform, a: &RigidTransform, b: &RigidTransform) -> [Dual; 6] {
    let e6 = rigid_transform::error_between(a, b);
    let inv_frame_rot = frame.rotation.conjugate();
    let dt_w = [e6[0], e6[1], e6[2]];
    let dr_w = [e6[3], e6[4], e6[5]];
    let dt_l = inv_frame_rot.rotate(&dt_w);
    let dr_l = inv_frame_rot.rotate(&dr_w);
    [dt_l[0], dt_l[1], dt_l[2], dr_l[0], dr_l[1], dr_l[2]]
}

/// Select error components based on constraint type.
/// If `is_locked`, all 6 DOFs are constrained.
fn error_between_constrained(
    frame: &RigidTransform,
    constraint_type: &ConstraintType,
    is_locked: bool,
    a: &RigidTransform,
    b: &RigidTransform,
) -> Vec<Dual> {
    let e6 = error6_in_frame(frame, a, b);
    let dt = [e6[0], e6[1], e6[2]];
    let dr = [e6[3], e6[4], e6[5]];

    if is_locked {
        return vec![dt[0], dt[1], dt[2], dr[0], dr[1], dr[2]];
    }

    match constraint_type {
        ConstraintType::Fixed => {
            vec![dt[0], dt[1], dt[2], dr[0], dr[1], dr[2]]
        }
        ConstraintType::OneDofRot { axis } => {
            let (u, v, _w) = basis_from_axis((axis[0], axis[1], axis[2]));
            let r_u = dot3_dual_const(u.0, u.1, u.2, &dr);
            let r_v = dot3_dual_const(v.0, v.1, v.2, &dr);
            vec![dt[0], dt[1], dt[2], r_u, r_v]
        }
        ConstraintType::TwoDofRot => vec![dt[0], dt[1], dt[2], dr[2]],
        ConstraintType::ThreeDofRot => vec![dt[0], dt[1], dt[2]],
        ConstraintType::OneDofTrans { axis } => {
            let (u, v, _w) = basis_from_axis((axis[0], axis[1], axis[2]));
            let t_u = dot3_dual_const(u.0, u.1, u.2, &dt);
            let t_v = dot3_dual_const(v.0, v.1, v.2, &dt);
            vec![t_u, t_v, dr[0], dr[1], dr[2]]
        }
        ConstraintType::TwoDofTrans => vec![dt[2], dr[0], dr[1], dr[2]],
        ConstraintType::ThreeDofTrans => vec![dr[0], dr[1], dr[2]],
    }
}

/// Extract 6-DOF tangent perturbation for a node from the input vector.
/// Returns identity if the node is not in the input vector.
pub fn get_tangent(
    input_vector_ids: &[NodeId],
    input_vector_values: &[Dual],
    id: NodeId,
) -> RigidTransform {
    match input_vector_ids.iter().position(|&x| x == id) {
        Some(index) => {
            let pos = index * 6;
            RigidTransform::from_tangent(&[
                input_vector_values[pos],
                input_vector_values[pos + 1],
                input_vector_values[pos + 2],
                input_vector_values[pos + 3],
                input_vector_values[pos + 4],
                input_vector_values[pos + 5],
            ])
        }
        None => RigidTransform::identity(),
    }
}

/// Fixed operation transform: parent_base⁻¹ * node_base.
fn op_transform(base_transforms: &[RigidTransform], node_id: NodeId, previous: NodeId) -> RigidTransform {
    let prev = base_transforms[previous.0];
    let curr = base_transforms[node_id.0];
    prev.inverse().compose(&curr)
}

/// Disturbed position of a node through chain propagation.
///
/// - **Position** nodes: `base * tangent(node)`. The tangent is identity
///   if the node is not in the input vector (e.g. origin).
/// - **Operation** nodes: `disturbed(parent) * op_fixed * tangent(node)`.
///   Chain propagation flows through all ancestors. FullyConstrained ops
///   not in the input vector get tangent = identity automatically.
fn get_pos_disturbed(
    system: &System<VarId>,
    base_transforms: &[RigidTransform],
    get_tangent_fn: &dyn Fn(NodeId) -> RigidTransform,
    node_id: NodeId,
) -> RigidTransform {
    match &system.nodes[node_id.0] {
        Node::Position { .. } => {
            base_transforms[node_id.0].compose(&get_tangent_fn(node_id))
        }
        Node::Operation { previous, .. } => {
            let prev = get_pos_disturbed(system, base_transforms, get_tangent_fn, *previous);
            prev.compose(&op_transform(base_transforms, node_id, *previous))
                .compose(&get_tangent_fn(node_id))
        }
    }
}

pub fn get_zero_vector(input_vector_ids: &[NodeId]) -> Vec<Dual> {
    vec![Dual::constant(0.0); 6 * input_vector_ids.len()]
}

/// Print the loads Jacobian in a readable table format.
pub fn print_jacobian_debug(
    system: &System<VarId>,
    plan: &ConstraintPlan,
    jacobian: &[Vec<f64>],
    title: &str,
) {
    let dof_labels = ["tx", "ty", "tz", "rx", "ry", "rz"];
    let node_name = |nid: NodeId| -> String {
        system.get_node_name(nid)
            .map(|s| s.to_string())
            .unwrap_or_else(|| format!("n{}", nid.0))
    };

    println!("\n=== {} ===", title);
    println!("Input nodes: {:?}", plan.input_node_ids.iter()
        .map(|&nid| format!("{}({})", node_name(nid), nid.0))
        .collect::<Vec<_>>());
    println!("Rows: {}, Cols: {}\n", plan.total_rows, plan.input_node_ids.len() * 6);

    // Column headers
    print!("{:>20}", "");
    for nid in &plan.input_node_ids {
        let name = node_name(*nid);
        let short = &name[..name.len().min(4)];
        for dof in &dof_labels {
            print!("{:>8}", format!("{}:{}", short, dof));
        }
    }
    println!();

    // Rows
    let mut row_idx = 0;
    for row in &plan.rows {
        let fname = node_name(row.first);
        let sname = node_name(row.second);
        for (li, label) in row.labels.iter().enumerate() {
            print!("{:>20}", format!("{}-{}:{}", fname, sname, label));
            for val in &jacobian[row_idx + li] {
                if val.abs() < 1e-10 {
                    print!("{:>8}", ".");
                } else {
                    print!("{:>8.3}", val);
                }
            }
            println!();
        }
        row_idx += row.row_len;
    }
    println!();
}

/// Build residual function from a constraint plan.
///
/// - **Self-constraints** (first == second): `error(tangent(node), identity)`.
///   Constrains the locked DOFs of the node's own tangent. No chain propagation.
/// - **Position-ancestor constraints** (first != second):
///   `error(disturbed(first), disturbed(second))`. Full chain propagation
///   couples the position node's DOFs with all ancestor chain DOFs.
fn build_residual_from_plan<'a>(
    system: &'a System<VarId>,
    base_transforms: &'a [RigidTransform],
    plan: &'a ConstraintPlan,
    node_statuses: &'a HashMap<NodeId, EffectiveStatus>,
) -> impl Fn(&[Dual]) -> Vec<Dual> + 'a {
    move |q: &[Dual]| -> Vec<Dual> {
        let get_tangent_fn = |id: NodeId| get_tangent(&plan.input_node_ids, q, id);

        plan.rows
            .iter()
            .flat_map(|row| {
                let is_locked = matches!(
                    node_statuses.get(&row.first),
                    Some(EffectiveStatus::FullyConstrained) | None
                );

                if row.first == row.second {
                    // Self-constraint: tangent(node) vs identity.
                    // Frame = identity because the tangent and the operation
                    // axis are both in body frame.
                    let identity = RigidTransform::identity();
                    let tangent = get_tangent_fn(row.first);
                    error_between_constrained(
                        &identity,
                        &row.constraint_type,
                        is_locked,
                        &tangent,
                        &identity,
                    )
                } else {
                    // Position-ancestor constraint: full chain propagation.
                    let frame = base_transforms[row.first.0];
                    let a = get_pos_disturbed(
                        system,
                        base_transforms,
                        &get_tangent_fn,
                        row.first,
                    );
                    let b = get_pos_disturbed(
                        system,
                        base_transforms,
                        &get_tangent_fn,
                        row.second,
                    );
                    error_between_constrained(
                        &frame,
                        &row.constraint_type,
                        is_locked,
                        &a,
                        &b,
                    )
                }
            })
            .collect()
    }
}

// -----------------------------------------------------------------
// (commented-out code below — kept for reference during rework)
// -----------------------------------------------------------------

// // -------------------------
// // float vec helpers
// // -------------------------

// fn normalize3f(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
//     let n = (x * x + y * y + z * z).sqrt();
//     if n == 0.0 {
//         panic!("zero-length axis");
//     }
//     (x / n, y / n, z / n)
// }

// fn cross3f(ax: f64, ay: f64, az: f64, bx: f64, by: f64, bz: f64) -> (f64, f64, f64) {
//     (
//         ay * bz - az * by,
//         az * bx - ax * bz,
//         ax * by - ay * bx,
//     )
// }

// /// Build an orthonormal basis (u,v,w) where w is the normalized axis.
// /// u and v span the plane perpendicular to w.
// fn basis_from_axis(axis: (f64, f64, f64)) -> ((f64, f64, f64), (f64, f64, f64), (f64, f64, f64)) {
//     let w = normalize3f(axis.0, axis.1, axis.2);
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
// fn error6_in_frame(frame: &RigidTransform, a: &RigidTransform, b: &RigidTransform) -> [Dual; 6] {
//     let e6 = rigid_transform::error_between(a, b);

//     let inv_frame_rot = frame.rotation.conjugate();

//     let dt_w = [e6[0], e6[1], e6[2]];
//     let dr_w = [e6[3], e6[4], e6[5]];

//     let dt_l = rotate_vec_by_quat(&inv_frame_rot, &dt_w);
//     let dr_l = rotate_vec_by_quat(&inv_frame_rot, &dr_w);

//     [dt_l[0], dt_l[1], dt_l[2], dr_l[0], dr_l[1], dr_l[2]]
// }

// fn error_between_constrained(
//     frame: &RigidTransform,
//     op: Option<&OperationType>,
//     fully_constrained: bool,
//     a: &RigidTransform,
//     b: &RigidTransform,
// ) -> Vec<Dual> {
//     let e6 = error6_in_frame(frame, a, b);
//     let dt = [e6[0], e6[1], e6[2]];
//     let dr = [e6[3], e6[4], e6[5]];

//     if fully_constrained {
//         return vec![dt[0], dt[1], dt[2], dr[0], dr[1], dr[2]];
//     }

//     let Some(op) = op else {
//         return vec![dt[0], dt[1], dt[2], dr[0], dr[1], dr[2]];
//     };

//     match op {
//         OperationType::OneDofRot { axis, .. } => {
//             let (u, v, _w) = basis_from_axis((axis[0], axis[1], axis[2]));
//             let r_u = dot3_dual_const(u.0, u.1, u.2, &dr);
//             let r_v = dot3_dual_const(v.0, v.1, v.2, &dr);
//             vec![dt[0], dt[1], dt[2], r_u, r_v]
//         }
//         OperationType::TwoDofRot { .. } => vec![dt[0], dt[1], dt[2], dr[2]],
//         OperationType::ThreeDofRot { .. } => vec![dt[0], dt[1], dt[2]],
//         OperationType::OneDofTrans { axis, .. } => {
//             let (u, v, _w) = basis_from_axis((axis[0], axis[1], axis[2]));
//             let t_u = dot3_dual_const(u.0, u.1, u.2, &dt);
//             let t_v = dot3_dual_const(v.0, v.1, v.2, &dt);
//             vec![t_u, t_v, dr[0], dr[1], dr[2]]
//         }
//         OperationType::TwoDofTrans { .. } => vec![dt[2], dr[0], dr[1], dr[2]],
//         OperationType::ThreeDofTrans { .. } => vec![dr[0], dr[1], dr[2]],
//     }
// }

// fn var_value(values: &HashMap<VarId, f64>, var: &VarRef) -> Result<f64, String> {
//     match var {
//         VarRef::Id(id) => values
//             .get(id)
//             .copied()
//             .ok_or_else(|| format!("missing value for VarId {:?}", id)),
//         VarRef::Name(name) => Err(format!(
//             "unresolved VarRef::Name('{}') in loads; call resolve_system first",
//             name
//         )),
//     }
// }

// fn is_var_resolved(values: &HashMap<VarId, f64>, var: &VarRef) -> bool {
//     match var {
//         VarRef::Id(id) => values.contains_key(id),
//         VarRef::Name(_) => false,
//     }
// }

// fn is_input_resolved(values: &HashMap<VarId, f64>, input: &InputType) -> bool {
//     match input {
//         InputType::OneDofInput(a) => is_var_resolved(values, a),
//         InputType::TwoDofInput(a, b) => is_var_resolved(values, a) && is_var_resolved(values, b),
//         InputType::ThreeDofInput(a, b, c) => {
//             is_var_resolved(values, a) && is_var_resolved(values, b) && is_var_resolved(values, c)
//         }
//     }
// }

// fn input_values(values: &HashMap<VarId, f64>, input: &InputType) -> Result<Vec<f64>, String> {
//     Ok(match input {
//         InputType::OneDofInput(a) => vec![var_value(values, a)?],
//         InputType::TwoDofInput(a, b) => vec![var_value(values, a)?, var_value(values, b)?],
//         InputType::ThreeDofInput(a, b, c) => {
//             vec![var_value(values, a)?, var_value(values, b)?, var_value(values, c)?]
//         }
//     })
// }

// fn project_wrench(op: &OperationType, force: &[f64; 3], torque: &[f64; 3]) -> Vec<f64> {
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

// // -------------------------
// // Transform computation from system + values
// // -------------------------

// /// Build a RigidTransform from an operation type and variable values
// fn op_to_transform(op: &OperationType, values: &HashMap<VarId, f64>) -> Result<RigidTransform, String> {
//     match op {
//         OperationType::OneDofRot { axis, angle, .. } => {
//             let angle_val = var_value(values, angle)?;
//             let axis_norm = normalize3f(axis[0], axis[1], axis[2]);
//             let half_angle = Dual::constant(angle_val / 2.0);
//             let w = half_angle.cos();
//             let sin_half = half_angle.sin();
//             let quat = Quaternion::new(
//                 w,
//                 sin_half * Dual::constant(axis_norm.0),
//                 sin_half * Dual::constant(axis_norm.1),
//                 sin_half * Dual::constant(axis_norm.2),
//             );
//             Ok(RigidTransform::from_rotation(quat))
//         }
//         OperationType::TwoDofRot { a, b, .. } => {
//             let a_val = var_value(values, a)?;
//             let b_val = var_value(values, b)?;
//             Ok(RigidTransform::from_rotation(Quaternion::exp(&[
//                 Dual::constant(a_val),
//                 Dual::constant(b_val),
//                 Dual::constant(0.0),
//             ])))
//         }
//         OperationType::ThreeDofRot { a, b, c, .. } => {
//             let a_val = var_value(values, a)?;
//             let b_val = var_value(values, b)?;
//             let c_val = var_value(values, c)?;
//             Ok(RigidTransform::from_rotation(Quaternion::exp(&[
//                 Dual::constant(a_val),
//                 Dual::constant(b_val),
//                 Dual::constant(c_val),
//             ])))
//         }
//         OperationType::OneDofTrans { axis, dist, .. } => {
//             let dist_val = var_value(values, dist)?;
//             let axis_norm = normalize3f(axis[0], axis[1], axis[2]);
//             Ok(RigidTransform::from_translation(DualTranslation::new(
//                 Dual::constant(axis_norm.0 * dist_val),
//                 Dual::constant(axis_norm.1 * dist_val),
//                 Dual::constant(axis_norm.2 * dist_val),
//             )))
//         }
//         OperationType::TwoDofTrans { a, b, .. } => {
//             let a_val = var_value(values, a)?;
//             let b_val = var_value(values, b)?;
//             Ok(RigidTransform::from_translation(DualTranslation::new(
//                 Dual::constant(a_val),
//                 Dual::constant(b_val),
//                 Dual::constant(0.0),
//             )))
//         }
//         OperationType::ThreeDofTrans { a, b, c, .. } => {
//             let a_val = var_value(values, a)?;
//             let b_val = var_value(values, b)?;
//             let c_val = var_value(values, c)?;
//             Ok(RigidTransform::from_translation(DualTranslation::new(
//                 Dual::constant(a_val),
//                 Dual::constant(b_val),
//                 Dual::constant(c_val),
//             )))
//         }
//     }
// }

// /// Compute base transforms for all nodes from the system and values
// fn compute_base_transforms(
//     system: &System,
//     values: &HashMap<VarId, f64>,
// ) -> Result<Vec<RigidTransform>, String> {
//     let mut transforms = vec![RigidTransform::identity(); system.nodes.len()];

//     for (idx, node) in system.nodes.iter().enumerate() {
//         match node {
//             Node::Position { previous } => {
//                 if previous.is_empty() {
//                     // Origin node - start at identity
//                     transforms[idx] = RigidTransform::identity();
//                 } else {
//                     // Position node with previous nodes - use first previous node's position
//                     // (all previous should meet at the same point due to constraints)
//                     transforms[idx] = transforms[previous[0].0];
//                 }
//             }
//             Node::Operation { op_type, previous } => {
//                 let prev_transform = transforms[previous.0];
//                 let op_transform = op_to_transform(op_type, values)?;
//                 transforms[idx] = prev_transform.compose(&op_transform);
//             }
//         }
//     }

//     Ok(transforms)
// }


// /// A constraint specification: (first, second, is_closure)
// /// For self-constraints: first == second (the operation node), is_closure = false
// /// For closure constraints: first = parent_a, second = parent_b, is_closure = true
// type ConstraintSpec = (NodeId, NodeId, bool);

// /// Resolve a node ID to its underlying Operation endpoints.
// /// Position nodes are resolved through their `previous` list recursively.
// /// This handles cascaded collapses where a collapse Position is a parent of
// /// another collapse — we resolve through to the actual Operation endpoints.
// fn resolve_to_operations(system: &System, node_id: NodeId) -> Vec<NodeId> {
//     match &system.nodes[node_id.0] {
//         Node::Position { previous } => previous
//             .iter()
//             .flat_map(|&p| resolve_to_operations(system, p))
//             .collect(),
//         Node::Operation { .. } => vec![node_id],
//     }
// }

// /// Create the list of all input nodes and the list of constraints.
// ///
// /// DOFs are only Operation nodes (6D tangent perturbation each).
// /// Position nodes have no DOFs — they serve as fixed reference points.
// ///
// /// Two kinds of constraints:
// /// 1. Local self-constraint per Operation: error(tangent(op), identity) = 0
// ///    Uses only the node's own tangent perturbation (no chain propagation).
// ///    Constrains the locked DOFs (e.g., 5 of 6 for a 1-DOF rotation).
// ///    For FullyConstrained ops, all 6 DOFs are locked; the Lagrange multipliers
// ///    give the reaction forces.
// /// 2. Positional closure constraint per collapse point (3 DOFs):
// ///    error_pos(disturbed(op_a), disturbed(op_b)) = 0
// ///    Uses full chain-disturbed positions (chain propagation through all ancestors).
// ///    Only constrains translation — rotation is free at collapse points (pin joints).
// ///    Position node parents are resolved to their underlying Operations so that
// ///    cascaded collapses propagate forces correctly.
// ///
// /// The local self-constraints are purely diagonal (no chain coupling),
// /// so they never create redundancy with the closure constraints.
// fn collect_constraints(
//     system: &System,
//     _node_statuses: &HashMap<NodeId, EffectiveStatus>,
// ) -> (Vec<NodeId>, Vec<ConstraintSpec>) {
//     // Only Operation nodes are DOFs
//     let input_node_ids: Vec<NodeId> = system
//         .nodes
//         .iter()
//         .enumerate()
//         .filter_map(|(idx, n)| match n {
//             Node::Operation { .. } => Some(NodeId(idx)),
//             _ => None,
//         })
//         .collect();

//     let mut constraints: Vec<ConstraintSpec> = Vec::new();

//     for (idx, node) in system.nodes.iter().enumerate() {
//         match node {
//             Node::Position { previous } => {
//                 if previous.len() >= 2 {
//                     // Resolve parents through any intermediate Position nodes
//                     // to their underlying Operation endpoints
//                     let ops: Vec<NodeId> = previous
//                         .iter()
//                         .flat_map(|&p| resolve_to_operations(system, p))
//                         .collect();
//                     // Pairwise positional closure: ops[0] vs each other
//                     for i in 1..ops.len() {
//                         constraints.push((ops[0], ops[i], true));
//                     }
//                 }
//             }
//             Node::Operation { .. } => {
//                 // Local self-constraint for every operation
//                 let node_id = NodeId(idx);
//                 constraints.push((node_id, node_id, false));
//             }
//         }
//     }

//     (input_node_ids, constraints)
// }

// #[derive(Clone, Debug)]
// pub struct RowSpec {
//     pub row_start: usize,
//     pub row_len: usize,
//     pub first: NodeId,
//     pub second: NodeId,
//     pub is_collapse_point: bool,
//     pub labels: Vec<String>,
// }

// #[derive(Clone, Debug)]
// pub struct ConstraintPlan {
//     pub input_vector_ids: Vec<NodeId>,
//     pub constraints: Vec<ConstraintSpec>,
//     pub rows: Vec<RowSpec>,
//     pub total_rows: usize,
// }

// fn operation_for_node(system: &System, node_id: NodeId) -> Option<&OperationType> {
//     match &system.nodes[node_id.0] {
//         Node::Operation { op_type, .. } => Some(op_type),
//         Node::Position { .. } => None,
//     }
// }

// fn build_constraint_plan(
//     system: &System,
//     node_statuses: &HashMap<NodeId, EffectiveStatus>,
// ) -> Result<ConstraintPlan, String> {
//     let (input_vector_ids, constraints) = collect_constraints(system, node_statuses);

//     let mut rows = Vec::new();
//     let mut row_start = 0usize;

//     for (first, second, is_collapse_point) in constraints.iter().cloned() {
//         let labels = if is_collapse_point {
//             // Positional-only closure: 3 equations (pin joint)
//             vec!["x".to_string(), "y".to_string(), "z".to_string()]
//         } else {
//             let fully_constrained = matches!(
//                 node_statuses.get(&first),
//                 Some(EffectiveStatus::FullyConstrained) | None
//             );
//             constraint_component_labels(system, &first, fully_constrained)
//         };
//         let row_len = labels.len();

//         rows.push(RowSpec {
//             row_start,
//             row_len,
//             first,
//             second,
//             is_collapse_point,
//             labels,
//         });
//         row_start += row_len;
//     }

//     Ok(ConstraintPlan {
//         input_vector_ids,
//         constraints,
//         rows,
//         total_rows: row_start,
//     })
// }

// fn constraint_component_labels(
//     system: &System,
//     node_id: &NodeId,
//     fully_constrained: bool,
// ) -> Vec<String> {
//     if fully_constrained {
//         return vec![
//             "x".to_string(),
//             "y".to_string(),
//             "z".to_string(),
//             "rx".to_string(),
//             "ry".to_string(),
//             "rz".to_string(),
//         ];
//     }
//     match &system.nodes[node_id.0] {
//         Node::Position { .. } => vec![
//             "x".to_string(),
//             "y".to_string(),
//             "z".to_string(),
//             "rx".to_string(),
//             "ry".to_string(),
//             "rz".to_string(),
//         ],
//         Node::Operation { op_type, .. } => match op_type {
//             OperationType::ThreeDofRot { .. } => vec!["x".to_string(), "y".to_string(), "z".to_string()],
//             OperationType::TwoDofRot { .. } => {
//                 vec!["x".to_string(), "y".to_string(), "z".to_string(), "rz".to_string()]
//             }
//             OperationType::OneDofRot { .. } => vec![
//                 "x".to_string(),
//                 "y".to_string(),
//                 "z".to_string(),
//                 "r_perp1".to_string(),
//                 "r_perp2".to_string(),
//             ],
//             OperationType::ThreeDofTrans { .. } => vec!["rx".to_string(), "ry".to_string(), "rz".to_string()],
//             OperationType::TwoDofTrans { .. } => {
//                 vec!["z".to_string(), "rx".to_string(), "ry".to_string(), "rz".to_string()]
//             }
//             OperationType::OneDofTrans { .. } => vec![
//                 "t_perp1".to_string(),
//                 "t_perp2".to_string(),
//                 "rx".to_string(),
//                 "ry".to_string(),
//                 "rz".to_string(),
//             ],
//         },
//     }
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
//         None => RigidTransform::identity(),
//     }
// }

// fn op_transform(base_transforms: &[RigidTransform], node_id: NodeId, previous: NodeId) -> RigidTransform {
//     let prev = base_transforms[previous.0];
//     let curr = base_transforms[node_id.0];
//     prev.inverse().compose(&curr)
// }

// /// Get exact position of a node (without disturbances)
// pub fn get_pos_exact(base_transforms: &[RigidTransform], node_id: NodeId) -> RigidTransform {
//     base_transforms[node_id.0]
// }

// /// Get position with disturbances applied.
// /// Position nodes return their base transform (no DOFs, no disturbance).
// /// Operation nodes compose: disturbed_parent * op_fixed * tangent(op).
// fn get_pos_disturbed(
//     system: &System,
//     base_transforms: &[RigidTransform],
//     disturbed_tfms: &dyn Fn(NodeId) -> RigidTransform,
//     node_statuses: &HashMap<NodeId, EffectiveStatus>,
//     node_id: NodeId,
// ) -> RigidTransform {
//     match &system.nodes[node_id.0] {
//         Node::Position { .. } => base_transforms[node_id.0],
//         Node::Operation { previous, .. } => {
//             let prev = get_pos_disturbed(system, base_transforms, disturbed_tfms, node_statuses, *previous);
//             prev.compose(&op_transform(base_transforms, node_id, *previous))
//                 .compose(&disturbed_tfms(node_id))
//         }
//     }
// }

// /// Get zero vector for input vector IDs
// pub fn get_zero_vector(input_vector_ids: &[NodeId]) -> Vec<Dual> {
//     vec![Dual::constant(0.0); 6 * input_vector_ids.len()]
// }

// /// Build residual function from a prepared constraint plan.
// fn build_residual_from_plan<'a>(
//     system: &'a System,
//     base_transforms: &'a [RigidTransform],
//     plan: &'a ConstraintPlan,
//     node_statuses: &'a HashMap<NodeId, EffectiveStatus>,
// ) -> impl Fn(&[Dual]) -> Vec<Dual> + 'a {
//     move |q: &[Dual]| -> Vec<Dual> {
//         let get_tangent_fn = |id: NodeId| get_tangent(&plan.input_vector_ids, q, id);
//         let get_disturbed = |node_id| {
//             get_pos_disturbed(system, base_transforms, &get_tangent_fn, node_statuses, node_id)
//         };

//         plan.rows
//             .iter()
//             .flat_map(|row| {
//                 let op = operation_for_node(system, row.first);
//                 let fully_constrained = matches!(
//                     node_statuses.get(&row.first),
//                     Some(EffectiveStatus::FullyConstrained) | None
//                 );

//                 if row.is_collapse_point {
//                     // Positional closure constraint (3 DOFs):
//                     // Only the translational part of the error between chain-disturbed positions.
//                     // This couples all DOFs across chains via kinematic propagation.
//                     // Rotation is free at collapse points (pin joint model).
//                     let frame = get_pos_exact(base_transforms, row.first);
//                     let e6 = error6_in_frame(
//                         &frame,
//                         &get_disturbed(row.first),
//                         &get_disturbed(row.second),
//                     );
//                     vec![e6[0], e6[1], e6[2]]
//                 } else {
//                     // Local self-constraint: tangent(node) vs identity
//                     // Only the node's own tangent perturbation, NO chain propagation.
//                     // This constrains the locked DOFs without creating redundancy.
//                     // Frame = identity because the tangent is in the body frame,
//                     // and the operation axis is invariant in the body frame.
//                     let identity = RigidTransform::identity();
//                     let tangent = get_tangent_fn(row.first);
//                     error_between_constrained(
//                         &identity,
//                         op,
//                         fully_constrained,
//                         &tangent,
//                         &identity,
//                     )
//                 }
//             })
//             .collect()
//     }
// }

// fn input_to_generalized_force(
//     op: &OperationType,
//     _parent_rot: &Quaternion,
//     input: &InputType,
//     values: &HashMap<VarId, f64>,
// ) -> Result<Vec<f64>, String> {
//     let vals = input_values(values, input)?;

//     // Forces/torques must be in body frame (matching the tangent perturbation convention).
//     // The joint axis is defined in parent frame; for 1-DOF translations the body frame
//     // has the same orientation as the parent, and for 1-DOF rotations the axis is
//     // invariant under rotation about itself, so we use the axis directly.
//     Ok(match (op, input) {
//         (OperationType::OneDofRot { axis, .. }, InputType::OneDofInput(_)) => {
//             let (ax, ay, az) = normalize3f(axis[0], axis[1], axis[2]);
//             let torque = vals[0];
//             vec![0.0, 0.0, 0.0, ax * torque, ay * torque, az * torque]
//         }
//         (OperationType::TwoDofRot { .. }, InputType::TwoDofInput(_, _)) => {
//             vec![0.0, 0.0, 0.0, vals[0], vals[1], 0.0]
//         }
//         (OperationType::ThreeDofRot { .. }, InputType::ThreeDofInput(_, _, _)) => {
//             vec![0.0, 0.0, 0.0, vals[0], vals[1], vals[2]]
//         }
//         (OperationType::OneDofTrans { axis, .. }, InputType::OneDofInput(_)) => {
//             let (ax, ay, az) = normalize3f(axis[0], axis[1], axis[2]);
//             let force = vals[0];
//             vec![ax * force, ay * force, az * force, 0.0, 0.0, 0.0]
//         }
//         (OperationType::TwoDofTrans { .. }, InputType::TwoDofInput(_, _)) => {
//             vec![vals[0], vals[1], 0.0, 0.0, 0.0, 0.0]
//         }
//         (OperationType::ThreeDofTrans { .. }, InputType::ThreeDofInput(_, _, _)) => {
//             vec![vals[0], vals[1], vals[2], 0.0, 0.0, 0.0]
//         }
//         _ => vec![0.0; 6],
//     })
// }

// /// Build generalized forces vector from node statuses
// fn build_generalized_forces(
//     system: &System,
//     base_transforms: &[RigidTransform],
//     input_vector_ids: &[NodeId],
//     node_statuses: &HashMap<NodeId, EffectiveStatus>,
//     values: &HashMap<VarId, f64>,
// ) -> Result<Vec<f64>, String> {
//     input_vector_ids
//         .iter()
//         .map(|&node_id| {
//             if matches!(&system.nodes[node_id.0], Node::Position { .. }) {
//                 return Ok(vec![0.0; 6]);
//             }

//             match node_statuses.get(&node_id) {
//                 Some(EffectiveStatus::Active(input)) => {
//                     match &system.nodes[node_id.0] {
//                         Node::Operation { op_type, previous } => {
//                             let parent_rot = &base_transforms[previous.0].rotation;
//                             input_to_generalized_force(op_type, parent_rot, input, values)
//                         }
//                         Node::Position { .. } => Ok(vec![0.0; 6]),
//                     }
//                 }
//                 _ => Ok(vec![0.0; 6]),
//             }
//         })
//         .collect::<Result<Vec<Vec<f64>>, String>>()
//         .map(|chunks| chunks.into_iter().flatten().collect())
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

//     if jacobian.iter().any(|row| row.len() != cols) {
//         return Err("jacobian rows have inconsistent lengths".to_string());
//     }

//     let mut data = Vec::with_capacity(rows * cols);
//     for row in jacobian {
//         data.extend_from_slice(row);
//     }

//     let j_mat = DMatrix::from_row_slice(rows, cols, &data);
//     let jt = j_mat.transpose();

//     let lhs = &j_mat * &jt;
//     let q_vec = DVector::from_iterator(cols, generalized_forces.iter().copied());
//     let rhs = -(&j_mat * &q_vec);

//     let svd = SVD::new(lhs.clone(), true, true);
//     let epsilon = 1e-10;
//     match svd.solve(&rhs, epsilon) {
//         Ok(lambda) => {
//             let residual = &lhs * &lambda - &rhs;
//             let residual_norm = residual.norm();
//             let rhs_norm = rhs.norm().max(1e-10);
//             if residual_norm / rhs_norm < 1e-5 {
//                 Ok(lambda.iter().copied().collect())
//             } else {
//                 Err(format!(
//                     "invalid solution, relative residual = {}",
//                     residual_norm / rhs_norm
//                 ))
//             }
//         }
//         Err(_) => Err("failed to solve for reaction loads".to_string()),
//     }
// }

// fn input_var_ids(input: &InputType) -> Vec<VarId> {
//     match input {
//         InputType::OneDofInput(a) => vec![a],
//         InputType::TwoDofInput(a, b) => vec![a, b],
//         InputType::ThreeDofInput(a, b, c) => vec![a, b, c],
//     }
//     .into_iter()
//     .filter_map(|vr| match vr {
//         VarRef::Id(id) => Some(*id),
//         VarRef::Name(_) => None,
//     })
//     .collect()
// }

// fn op_active_input(op: &OperationType) -> Option<&InputType> {
//     let cs = match op {
//         OperationType::OneDofRot { constraint_status, .. }
//         | OperationType::TwoDofRot { constraint_status, .. }
//         | OperationType::ThreeDofRot { constraint_status, .. }
//         | OperationType::OneDofTrans { constraint_status, .. }
//         | OperationType::TwoDofTrans { constraint_status, .. }
//         | OperationType::ThreeDofTrans { constraint_status, .. } => constraint_status,
//     };
//     match cs {
//         ConstraintStatus::Active(input) => Some(input),
//         ConstraintStatus::Passive => None,
//     }
// }

/// Result of the loads solver: named reaction forces + VarId assignments for unknowns.
pub struct ReactionResult {
    pub reactions: HashMap<String, Vec<f64>>,
    pub solved_vars: Vec<(VarId, f64)>,
}

pub fn compute_reaction_forces(
    _system: &System<VarId>,
    _values: &HashMap<VarId, f64>,
    _free_vars: &HashSet<VarId>,
    _incoming: &IncomingConfig,
) -> Result<ReactionResult, String> {
    todo!("loads solver is being reworked")
}

// // Previously:
//     let _moving = compute_moving_nodes(system, free_vars, incoming)?;
//     let base_transforms = compute_base_transforms(system, values)?;
//     let node_statuses = build_effective_statuses(system, values);
//     let plan = build_constraint_plan(system, &node_statuses)?;
//     let residual_fn = build_residual_from_plan(system, &base_transforms, &plan, &node_statuses);
//     let zero_vector = get_zero_vector(&plan.input_vector_ids);
//     let jacobian = dual::jacobian(&residual_fn, &zero_vector)
//         .map_err(|err| format!("failed to compute jacobian: {err}"))?;
//     let generalized_forces = build_generalized_forces(
//         system,
//         &base_transforms,
//         &plan.input_vector_ids,
//         &node_statuses,
//         values,
//     )?;
//     let lambda = solve_lagrange_multipliers(&jacobian, &generalized_forces)?;

//     let mut reactions = HashMap::new();
//     let mut solved_vars = Vec::new();
//     for row in &plan.rows {
//         // Only extract reactions from self-constraints, not closure constraints
//         if row.is_collapse_point {
//             continue;
//         }
//         if !matches!(
//             node_statuses.get(&row.first),
//             Some(EffectiveStatus::FullyConstrained)
//         ) {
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

//         // Write projected values back to unresolved Active input VarIds
//         if let Some(input) = op_active_input(op_type) {
//             let var_ids = input_var_ids(input);
//             for (vid, &val) in var_ids.iter().zip(projected.iter()) {
//                 solved_vars.push((*vid, val));
//             }
//         }

//         let name = system
//             .node_names
//             .get(&row.first)
//             .cloned()
//             .unwrap_or_else(|| format!("node{}", row.first.0));
//         reactions.insert(name, projected);
//     }

//     Ok(ReactionResult { reactions, solved_vars })
// }

// #[cfg(test)]
// mod tests {
//     use super::*;

//     /// Utility to build a 1-DOF rotation transform from a value.
//     fn one_dof_rot_from_value(axis: [f64; 3], angle: f64) -> RigidTransform {
//         let axis_norm = normalize3f(axis[0], axis[1], axis[2]);
//         let half_angle = Dual::constant(angle / 2.0);
//         let w = half_angle.cos();
//         let sin_half = half_angle.sin();
//         let quat = Quaternion::new(
//             w,
//             sin_half * Dual::constant(axis_norm.0),
//             sin_half * Dual::constant(axis_norm.1),
//             sin_half * Dual::constant(axis_norm.2),
//         );
//         RigidTransform::from_rotation(quat)
//     }

//     /// Utility to build a 1-DOF translation transform from a value.
//     fn one_dof_trans_from_value(axis: [f64; 3], dist: f64) -> RigidTransform {
//         let axis_norm = normalize3f(axis[0], axis[1], axis[2]);
//         RigidTransform::from_translation(DualTranslation::new(
//             Dual::constant(axis_norm.0 * dist),
//             Dual::constant(axis_norm.1 * dist),
//             Dual::constant(axis_norm.2 * dist),
//         ))
//     }

//     fn print_jacobian_debug(
//         system: &System,
//         values: &HashMap<VarId, f64>,
//         test_name: &str,
//     ) {
//         use crate::dual;

//         let base_transforms = compute_base_transforms(system, values).unwrap();
//         let node_statuses = build_effective_statuses(system, values);
//         let plan = build_constraint_plan(system, &node_statuses).unwrap();
//         let residual_fn = build_residual_from_plan(system, &base_transforms, &plan, &node_statuses);
//         let zero_vector = get_zero_vector(&plan.input_vector_ids);
//         let jacobian = dual::jacobian(&residual_fn, &zero_vector).unwrap();
//         let generalized_forces = build_generalized_forces(
//             system,
//             &base_transforms,
//             &plan.input_vector_ids,
//             &node_statuses,
//             values,
//         ).unwrap();

//         println!("\n=== {} ===", test_name);
//         println!("Input vector IDs: {:?}", plan.input_vector_ids);
//         println!("Constraint rows: {}", plan.total_rows);
//         println!("Input DOFs: {} (6 per node)", plan.input_vector_ids.len() * 6);

//         // Print row specs
//         println!("\nRow specs:");
//         for (i, row) in plan.rows.iter().enumerate() {
//             let first_name = system.node_names.get(&row.first).cloned().unwrap_or_else(|| format!("node{}", row.first.0));
//             let second_name = system.node_names.get(&row.second).cloned().unwrap_or_else(|| format!("node{}", row.second.0));
//             println!("  Row {}: {} <-> {} (rows {}..{}, collapse={})",
//                 i, first_name, second_name, row.row_start, row.row_start + row.row_len, row.is_collapse_point);
//             println!("    Labels: {:?}", row.labels);
//         }

//         // Print Jacobian matrix
//         println!("\nJacobian ({} rows x {} cols):", jacobian.len(), if jacobian.is_empty() { 0 } else { jacobian[0].len() });

//         // Print column headers (input vector DOFs)
//         print!("      ");
//         for (i, node_id) in plan.input_vector_ids.iter().enumerate() {
//             let name = system.node_names.get(node_id).cloned().unwrap_or_else(|| format!("n{}", node_id.0));
//             for dof in ["tx", "ty", "tz", "rx", "ry", "rz"] {
//                 print!("{:>8}", format!("{}:{}", &name[..name.len().min(3)], dof));
//             }
//         }
//         println!();

//         // Print rows
//         let mut row_idx = 0;
//         for row in &plan.rows {
//             for (label_idx, label) in row.labels.iter().enumerate() {
//                 let first_name = system
//                     .node_names
//                     .get(&row.first)
//                     .cloned()
//                     .unwrap_or_else(|| format!("n{}", row.first.0));
//                 let second_name = system
//                     .node_names
//                     .get(&row.second)
//                     .cloned()
//                     .unwrap_or_else(|| format!("n{}", row.second.0));
//                 let lhs = &first_name[..first_name.len().min(3)];
//                 let rhs = &second_name[..second_name.len().min(3)];
//                 print!("{:>12} ", format!("{}-{}:{}", lhs, rhs, label));
//                 for val in &jacobian[row_idx + label_idx] {
//                     if val.abs() < 1e-10 {
//                         print!("{:>8}", ".");
//                     } else {
//                         print!("{:>8.3}", val);
//                     }
//                 }
//                 println!();
//             }
//             row_idx += row.row_len;
//         }

//         // Print generalized forces
//         println!("\nGeneralized forces (Q):");
//         for (i, node_id) in plan.input_vector_ids.iter().enumerate() {
//             let name = system.node_names.get(node_id).cloned().unwrap_or_else(|| format!("node{}", node_id.0));
//             let start = i * 6;
//             let chunk = &generalized_forces[start..start + 6];
//             if chunk.iter().any(|v| v.abs() > 1e-10) {
//                 println!("  {}: {:?}", name, chunk);
//             }
//         }
//         println!();
//     }

//     #[test]
//     fn test_simple_fixed_reaction_loop() {
//         // origin -> op_constrained (x, active with unknown)
//         // origin -> op_active (x)
//         // both meet at a position node (loop)
//         let nodes = vec![
//             Node::Position { previous: vec![] },
//             Node::Operation {
//                 op_type: OperationType::OneDofTrans {
//                     axis: [1.0, 0.0, 0.0],
//                     dist: VarRef::Id(VarId(0)),
//                     constraint_status: ConstraintStatus::Active(InputType::OneDofInput(
//                         VarRef::Id(VarId(100)), // unresolved → fully constrained
//                     )),
//                 },
//                 previous: NodeId(0),
//             },
//             Node::Operation {
//                 op_type: OperationType::OneDofTrans {
//                     axis: [1.0, 0.0, 0.0],
//                     dist: VarRef::Id(VarId(1)),
//                     constraint_status: ConstraintStatus::Active(InputType::OneDofInput(
//                         VarRef::Id(VarId(2)),
//                     )),
//                 },
//                 previous: NodeId(0),
//             },
//             Node::Position {
//                 previous: vec![NodeId(1), NodeId(2)],
//             },
//         ];

//         let mut node_names = HashMap::new();
//         node_names.insert(NodeId(1), "f".to_string());
//         node_names.insert(NodeId(2), "a".to_string());
//         let system = System::new(nodes, node_names, HashMap::new());

//         let mut values = HashMap::new();
//         values.insert(VarId(0), 1.0);
//         values.insert(VarId(1), 1.0);
//         values.insert(VarId(2), 5.0);

//         print_jacobian_debug(&system, &values, "test_simple_fixed_reaction_loop");

//         let reactions =
//             compute_reaction_forces(&system, &values, &HashSet::new(), &vec![]).expect("reactions").reactions;

//         println!("reactions: {:?}", reactions);

//         let anchor = reactions.get("f").expect("f reaction");
//         let f = anchor[0].abs();
//         println!("reaction force is {:?}", f);
//         assert!((f - 5.0).abs() < 1e-6, "expected |reaction| ~= 5, got {f}");
//     }

//     #[test]
//     fn test_branching_loads_active() {
//         // Model similar to test_dxdc_branching with extra TY on branch A.
//         // Branch A: tx var0 -> ty var5 (both constrained via active-unknown)
//         // Branch B: ty var1 -> rz var2 -> tx var3 -> rz var4
//         // Node 5 (tx in branch B) is Active with 1N force.
//         let nodes = vec![
//             Node::Position { previous: vec![] }, // 0 origin
//             Node::Operation {
//                 op_type: OperationType::OneDofTrans {
//                     axis: [1.0, 0.0, 0.0],
//                     dist: VarRef::Id(VarId(0)),
//                     constraint_status: ConstraintStatus::Active(InputType::OneDofInput(
//                         VarRef::Id(VarId(100)), // unresolved → fully constrained
//                     )),
//                 },
//                 previous: NodeId(0),
//             }, // 1 branch A tx
//             Node::Operation {
//                 op_type: OperationType::OneDofTrans {
//                     axis: [0.0, 1.0, 0.0],
//                     dist: VarRef::Id(VarId(5)),
//                     constraint_status: ConstraintStatus::Active(InputType::OneDofInput(
//                         VarRef::Id(VarId(101)), // unresolved → fully constrained
//                     )),
//                 },
//                 previous: NodeId(1),
//             }, // 2 branch A ty
//             Node::Operation {
//                 op_type: OperationType::OneDofTrans {
//                     axis: [0.0, 1.0, 0.0],
//                     dist: VarRef::Id(VarId(1)),
//                     constraint_status: ConstraintStatus::Passive,
//                 },
//                 previous: NodeId(0),
//             }, // 3 branch B ty
//             Node::Operation {
//                 op_type: OperationType::OneDofRot {
//                     axis: [0.0, 0.0, 1.0],
//                     angle: VarRef::Id(VarId(2)),
//                     constraint_status: ConstraintStatus::Passive,
//                 },
//                 previous: NodeId(3),
//             }, // 4 branch B rz
//             Node::Operation {
//                 op_type: OperationType::OneDofTrans {
//                     axis: [0.0, 1.0, 0.0],
//                     dist: VarRef::Id(VarId(3)),
//                     constraint_status: ConstraintStatus::Active(InputType::OneDofInput(
//                         VarRef::Id(VarId(12)),
//                     )),
//                 },
//                 previous: NodeId(4),
//             }, // 5 branch B tx (active)
//             Node::Operation {
//                 op_type: OperationType::OneDofRot {
//                     axis: [0.0, 0.0, 1.0],
//                     angle: VarRef::Id(VarId(4)),
//                     constraint_status: ConstraintStatus::Passive,
//                 },
//                 previous: NodeId(5),
//             }, // 6 branch B rz
//             Node::Position {
//                 previous: vec![NodeId(2), NodeId(6)],
//             }, // 7 collapse
//         ];

//         let mut node_names = HashMap::new();
//         node_names.insert(NodeId(1), "branchA_tx".to_string());
//         node_names.insert(NodeId(2), "branchA_ty".to_string());
//         let system = System::new(nodes, node_names, HashMap::new());

//         let mut values = HashMap::new();
//         values.insert(VarId(0), 1.0);
//         values.insert(VarId(5), 0.0);
//         values.insert(VarId(1), 1.0);
//         values.insert(VarId(2), std::f64::consts::FRAC_PI_4);
//         values.insert(VarId(3), -2.0_f64.sqrt());
//         values.insert(VarId(4), -std::f64::consts::FRAC_PI_4);
//         values.insert(VarId(10), 0.0);
//         values.insert(VarId(11), 0.0);
//         values.insert(VarId(12), 1.0);

//         // Verify branches meet at the same point
//         let base_transforms = compute_base_transforms(&system, &values).unwrap();
//         let end_a = &base_transforms[2];
//         let end_b = &base_transforms[6];
//         let e = rigid_transform::error_between(end_a, end_b);
//         let diff = [
//             e[0].value().abs(),
//             e[1].value().abs(),
//             e[2].value().abs(),
//             e[3].value().abs(),
//             e[4].value().abs(),
//             e[5].value().abs(),
//         ];
//         assert!(
//             diff.iter().all(|v| *v < 1e-9),
//             "branch ends should coincide (pos+rot), diff = {:?}",
//             diff
//         );

//         print_jacobian_debug(&system, &values, "test_branching_loads_fixed_active");

//         let reactions =
//             compute_reaction_forces(&system, &values, &HashSet::new(), &vec![]).expect("reactions").reactions;

//         println!("branching reactions: {:?}", reactions);
//         assert!(reactions.contains_key("branchA_tx"));
//         assert!(reactions.contains_key("branchA_ty"));

//         // With 1N force at 45 degrees, expect ~0.707 reaction in each direction
//         let tx_reaction = reactions.get("branchA_tx").unwrap()[0];
//         let ty_reaction = reactions.get("branchA_ty").unwrap()[0];
//         let expected = 1.0 / 2.0_f64.sqrt(); // 0.707...

//         println!("tx_reaction: {}, ty_reaction: {}, expected: {}", tx_reaction, ty_reaction, expected);
//     }

//     #[test]
//     fn test_rotated_active_force_body_frame() {
//         // Verify that generalized forces are correctly in body frame.
//         //
//         // Layout:
//         //   Branch A: origin -> ty(1, constrained) -> rz(90°, passive)
//         //   Branch B: origin -> rz(90°, passive) -> tx(1, active 3N)
//         //   Both meet at a collapse position node.
//         //
//         // Branch A end: ty(1) → (0,1,0) rot=0, then rz(90°) → (0,1,0) rot=90°
//         // Branch B end: rz(90°) → (0,0,0) rot=90°, then tx(1) along local X
//         //               (= world Y after 90°) → (0,1,0) rot=90°
//         // Both endpoints: position (0,1,0), rotation 90° about Z. ✓
//         //
//         // The active 3N force on branch B's tx joint is along local X.
//         // After the 90° rotation, local X = world Y, so the force pushes in +Y.
//         // The constrained ty joint on branch A must resist this → reaction ~3N.
//         //
//         // If forces were incorrectly put in world frame (via rotate_axis_to_world),
//         // the generalized force would be [0,3,0,...] instead of [3,0,0,...] in the
//         // body-frame convention, producing wrong reaction magnitudes.
//         let nodes = vec![
//             Node::Position { previous: vec![] }, // 0: origin
//             Node::Operation {                    // 1: ty(1) constrained (active-unknown)
//                 op_type: OperationType::OneDofTrans {
//                     axis: [0.0, 1.0, 0.0],
//                     dist: VarRef::Id(VarId(0)),
//                     constraint_status: ConstraintStatus::Active(InputType::OneDofInput(
//                         VarRef::Id(VarId(100)), // unresolved → fully constrained
//                     )),
//                 },
//                 previous: NodeId(0),
//             },
//             Node::Operation {                    // 2: rz(90°) passive
//                 op_type: OperationType::OneDofRot {
//                     axis: [0.0, 0.0, 1.0],
//                     angle: VarRef::Id(VarId(1)),
//                     constraint_status: ConstraintStatus::Passive,
//                 },
//                 previous: NodeId(1),
//             },
//             Node::Operation {                    // 3: rz(90°) passive
//                 op_type: OperationType::OneDofRot {
//                     axis: [0.0, 0.0, 1.0],
//                     angle: VarRef::Id(VarId(2)),
//                     constraint_status: ConstraintStatus::Passive,
//                 },
//                 previous: NodeId(0),
//             },
//             Node::Operation {                    // 4: tx(1) active 3N
//                 op_type: OperationType::OneDofTrans {
//                     axis: [1.0, 0.0, 0.0],
//                     dist: VarRef::Id(VarId(3)),
//                     constraint_status: ConstraintStatus::Active(InputType::OneDofInput(
//                         VarRef::Id(VarId(4)),
//                     )),
//                 },
//                 previous: NodeId(3),
//             },
//             Node::Position {                     // 5: collapse
//                 previous: vec![NodeId(2), NodeId(4)],
//             },
//         ];

//         let mut node_names = HashMap::new();
//         node_names.insert(NodeId(1), "constrained_ty".to_string());
//         node_names.insert(NodeId(4), "active_tx".to_string());
//         let system = System::new(nodes, node_names, HashMap::new());

//         let mut values = HashMap::new();
//         values.insert(VarId(0), 1.0);                          // ty distance
//         values.insert(VarId(1), std::f64::consts::FRAC_PI_2);  // rz angle branch A
//         values.insert(VarId(2), std::f64::consts::FRAC_PI_2);  // rz angle branch B
//         values.insert(VarId(3), 1.0);                          // tx distance
//         values.insert(VarId(4), 3.0);                          // 3N force

//         // Verify endpoints coincide
//         let base_transforms = compute_base_transforms(&system, &values).unwrap();
//         let end_a = &base_transforms[2];
//         let end_b = &base_transforms[4];
//         let e = rigid_transform::error_between(end_a, end_b);
//         let diff: Vec<f64> = e.iter().map(|d| d.value().abs()).collect();
//         assert!(
//             diff.iter().all(|v| *v < 1e-9),
//             "branch ends should coincide, diff = {:?}",
//             diff
//         );

//         print_jacobian_debug(&system, &values, "test_rotated_active_force_body_frame");

//         let reactions =
//             compute_reaction_forces(&system, &values, &HashSet::new(), &vec![]).expect("reactions").reactions;

//         println!("rotated reactions: {:?}", reactions);
//         let reaction = reactions.get("constrained_ty").expect("constrained_ty reaction");
//         let f = reaction[0];
//         println!("constrained_ty reaction: {}", f);
//         assert!(
//             (f.abs() - 3.0).abs() < 1e-6,
//             "expected |reaction| ~= 3N, got {}",
//             f
//         );
//     }

//     #[test]
//     fn test_cascaded_collapse_force_propagation() {
//         // Two chains meet at a collapse point (C1), then an end-effector chain
//         // collapses with C1 at a second collapse point (C2).
//         // This tests that forces at the end-effector propagate through
//         // cascaded collapse Position nodes to the base joints.
//         //
//         // Chain A: origin -> ty(1, constrained)
//         // Chain B: origin -> rz(90°, passive) -> tx(1, passive)
//         // C1: collapse(A_end, B_end)
//         // Effector: origin -> txfree(0, passive) -> tyfree(0, active 2N)
//         // C2: collapse(C1, effector_end)
//         //
//         // The active 2N force at the effector's tyfree should produce
//         // a reaction at chain A's constrained ty joint.
//         let nodes = vec![
//             Node::Position { previous: vec![] },        // 0: origin
//             Node::Operation {                           // 1: ty(1) constrained (chain A)
//                 op_type: OperationType::OneDofTrans {
//                     axis: [0.0, 1.0, 0.0],
//                     dist: VarRef::Id(VarId(0)),
//                     constraint_status: ConstraintStatus::Active(InputType::OneDofInput(
//                         VarRef::Id(VarId(100)), // unresolved → fully constrained
//                     )),
//                 },
//                 previous: NodeId(0),
//             },
//             Node::Operation {                           // 2: rz(90°) passive (chain B)
//                 op_type: OperationType::OneDofRot {
//                     axis: [0.0, 0.0, 1.0],
//                     angle: VarRef::Id(VarId(1)),
//                     constraint_status: ConstraintStatus::Passive,
//                 },
//                 previous: NodeId(0),
//             },
//             Node::Operation {                           // 3: tx(1) passive (chain B)
//                 op_type: OperationType::OneDofTrans {
//                     axis: [1.0, 0.0, 0.0],
//                     dist: VarRef::Id(VarId(2)),
//                     constraint_status: ConstraintStatus::Passive,
//                 },
//                 previous: NodeId(2),
//             },
//             Node::Position {                            // 4: C1 = collapse(chain A end, chain B end)
//                 previous: vec![NodeId(1), NodeId(3)],
//             },
//             Node::Operation {                           // 5: txfree(0) passive (effector)
//                 op_type: OperationType::OneDofTrans {
//                     axis: [1.0, 0.0, 0.0],
//                     dist: VarRef::Id(VarId(3)),
//                     constraint_status: ConstraintStatus::Passive,
//                 },
//                 previous: NodeId(0),
//             },
//             Node::Operation {                           // 6: tyfree(0) active 2N (effector)
//                 op_type: OperationType::OneDofTrans {
//                     axis: [0.0, 1.0, 0.0],
//                     dist: VarRef::Id(VarId(4)),
//                     constraint_status: ConstraintStatus::Active(InputType::OneDofInput(
//                         VarRef::Id(VarId(5)),
//                     )),
//                 },
//                 previous: NodeId(5),
//             },
//             Node::Position {                            // 7: C2 = collapse(C1, effector end)
//                 previous: vec![NodeId(4), NodeId(6)],
//             },
//         ];

//         let mut node_names = HashMap::new();
//         node_names.insert(NodeId(1), "constrained_ty".to_string());
//         node_names.insert(NodeId(6), "active_tyfree".to_string());
//         let system = System::new(nodes, node_names, HashMap::new());

//         let mut values = HashMap::new();
//         values.insert(VarId(0), 1.0);                          // ty distance (chain A)
//         values.insert(VarId(1), std::f64::consts::FRAC_PI_2);  // rz angle (chain B)
//         values.insert(VarId(2), 1.0);                          // tx distance (chain B)
//         values.insert(VarId(3), 0.0);                          // txfree distance (effector)
//         values.insert(VarId(4), 1.0);                          // tyfree distance (effector)
//         values.insert(VarId(5), 2.0);                          // 2N force

//         // Verify chains meet
//         let base_transforms = compute_base_transforms(&system, &values).unwrap();
//         let end_a = &base_transforms[1]; // chain A end
//         let end_b = &base_transforms[3]; // chain B end
//         let end_eff = &base_transforms[6]; // effector end
//         let e_ab = rigid_transform::error_between(end_a, end_b);
//         let diff_ab: Vec<f64> = e_ab.iter().map(|d| d.value().abs()).collect();
//         assert!(
//             diff_ab[0..3].iter().all(|v| *v < 1e-9),
//             "chains A and B should meet, pos diff = {:?}", &diff_ab[0..3]
//         );

//         print_jacobian_debug(&system, &values, "test_cascaded_collapse_force_propagation");

//         let result = compute_reaction_forces(&system, &values, &HashSet::new(), &vec![]).expect("reactions");
//         println!("cascaded collapse reactions: {:?}", result.reactions);

//         let reaction = result.reactions.get("constrained_ty").expect("constrained_ty reaction");
//         let f = reaction[0];
//         println!("constrained_ty reaction: {}", f);
//         assert!(
//             f.abs() > 0.1,
//             "expected nonzero reaction at constrained_ty, got {}",
//             f
//         );
//     }

//     // -----------------------------------------------------------------------
//     // compute_moving_nodes tests
//     // -----------------------------------------------------------------------

//     fn make_one_dof_rot(axis: [f64; 3], angle_var: VarId) -> OperationType {
//         OperationType::OneDofRot {
//             axis,
//             angle: VarRef::Id(angle_var),
//             constraint_status: ConstraintStatus::Passive,
//         }
//     }

//     fn make_one_dof_trans(axis: [f64; 3], dist_var: VarId) -> OperationType {
//         OperationType::OneDofTrans {
//             axis,
//             dist: VarRef::Id(dist_var),
//             constraint_status: ConstraintStatus::Passive,
//         }
//     }

//     #[test]
//     fn test_moving_nodes_all_free() {
//         // Two operations, both with vars in free_vars → both moving
//         let nodes = vec![
//             Node::Position { previous: vec![] },
//             Node::Operation {
//                 op_type: make_one_dof_rot([0.0, 0.0, 1.0], VarId(0)),
//                 previous: NodeId(0),
//             },
//             Node::Operation {
//                 op_type: make_one_dof_trans([1.0, 0.0, 0.0], VarId(1)),
//                 previous: NodeId(1),
//             },
//         ];
//         let system = System::new(nodes, HashMap::new(), HashMap::new());
//         let free_vars: HashSet<VarId> = [VarId(0), VarId(1)].into();

//         let moving = compute_moving_nodes(&system, &free_vars, &vec![]).unwrap();
//         assert_eq!(moving, vec![NodeId(1), NodeId(2)]);
//     }

//     #[test]
//     fn test_moving_nodes_none_free() {
//         // Two operations, neither var is free → neither is moving
//         let nodes = vec![
//             Node::Position { previous: vec![] },
//             Node::Operation {
//                 op_type: make_one_dof_rot([0.0, 0.0, 1.0], VarId(0)),
//                 previous: NodeId(0),
//             },
//             Node::Operation {
//                 op_type: make_one_dof_trans([1.0, 0.0, 0.0], VarId(1)),
//                 previous: NodeId(1),
//             },
//         ];
//         let system = System::new(nodes, HashMap::new(), HashMap::new());
//         let free_vars: HashSet<VarId> = HashSet::new();

//         let moving = compute_moving_nodes(&system, &free_vars, &vec![]).unwrap();
//         assert!(moving.is_empty());
//     }

//     #[test]
//     fn test_moving_nodes_partial_free() {
//         // One operation free, one not → only the free one is moving
//         let nodes = vec![
//             Node::Position { previous: vec![] },
//             Node::Operation {
//                 op_type: make_one_dof_rot([0.0, 0.0, 1.0], VarId(0)),
//                 previous: NodeId(0),
//             },
//             Node::Operation {
//                 op_type: make_one_dof_trans([1.0, 0.0, 0.0], VarId(1)),
//                 previous: NodeId(1),
//             },
//         ];
//         let system = System::new(nodes, HashMap::new(), HashMap::new());
//         let free_vars: HashSet<VarId> = [VarId(0)].into();

//         let moving = compute_moving_nodes(&system, &free_vars, &vec![]).unwrap();
//         assert_eq!(moving, vec![NodeId(1)]);
//     }

//     #[test]
//     fn test_moving_nodes_mixed_vars_error() {
//         // A 2-DOF operation where one var is free and one is not → error
//         let nodes = vec![
//             Node::Position { previous: vec![] },
//             Node::Operation {
//                 op_type: OperationType::TwoDofRot {
//                     a: VarRef::Id(VarId(0)),
//                     b: VarRef::Id(VarId(1)),
//                     constraint_status: ConstraintStatus::Passive,
//                 },
//                 previous: NodeId(0),
//             },
//         ];
//         let system = System::new(nodes, HashMap::new(), HashMap::new());
//         let free_vars: HashSet<VarId> = [VarId(0)].into(); // only one of two

//         let result = compute_moving_nodes(&system, &free_vars, &vec![]);
//         assert!(result.is_err());
//         assert!(result.unwrap_err().contains("mixed free/fixed"));
//     }

//     #[test]
//     fn test_moving_nodes_incoming_counts_as_free() {
//         // Var is in incoming but NOT in free_vars → still counts as free
//         let nodes = vec![
//             Node::Position { previous: vec![] },
//             Node::Operation {
//                 op_type: make_one_dof_rot([0.0, 0.0, 1.0], VarId(0)),
//                 previous: NodeId(0),
//             },
//         ];
//         let system = System::new(nodes, HashMap::new(), HashMap::new());
//         let free_vars: HashSet<VarId> = HashSet::new();
//         let incoming = vec![VarId(0)];

//         let moving = compute_moving_nodes(&system, &free_vars, &incoming).unwrap();
//         assert_eq!(moving, vec![NodeId(1)]);
//     }

//     #[test]
//     fn test_moving_nodes_position_never_moving() {
//         // Position nodes should never appear in the moving set,
//         // even if they have previous nodes whose vars are free
//         let nodes = vec![
//             Node::Position { previous: vec![] },
//             Node::Operation {
//                 op_type: make_one_dof_rot([0.0, 0.0, 1.0], VarId(0)),
//                 previous: NodeId(0),
//             },
//             Node::Position {
//                 previous: vec![NodeId(1)],
//             },
//         ];
//         let system = System::new(nodes, HashMap::new(), HashMap::new());
//         let free_vars: HashSet<VarId> = [VarId(0)].into();

//         let moving = compute_moving_nodes(&system, &free_vars, &vec![]).unwrap();
//         assert_eq!(moving, vec![NodeId(1)]); // only the operation, not the position
//     }
// }

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_constraint_plan_simple_loop() {
        // origin(0) -> op_constrained(1, tx active unknown) \
        //                                                     -> collapse(3)
        // origin(0) -> op_active(2, tx active known)        /
        let nodes = vec![
            Node::Position { previous: vec![] },
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [1.0, 0.0, 0.0],
                    dist: VarId(0),
                    constraint_status: ConstraintStatus::Active(InputType::OneDofInput(
                        VarId(100), // not in values → FullyConstrained
                    )),
                },
                previous: NodeId(0),
            },
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [1.0, 0.0, 0.0],
                    dist: VarId(1),
                    constraint_status: ConstraintStatus::Active(InputType::OneDofInput(
                        VarId(2),
                    )),
                },
                previous: NodeId(0),
            },
            Node::Position {
                previous: vec![NodeId(1), NodeId(2)],
            },
        ];

        let mut node_names = HashMap::new();
        node_names.insert(NodeId(1), "f".to_string());
        node_names.insert(NodeId(2), "a".to_string());
        let system = System::new(nodes, node_names, HashMap::new());

        let mut values = HashMap::new();
        values.insert(VarId(0), 1.0);
        values.insert(VarId(1), 1.0);
        values.insert(VarId(2), 5.0);

        // Both ops must be moving (their kinematic vars are free)
        let free_vars: HashSet<VarId> = [VarId(0), VarId(1)].into();
        let moving = compute_moving_nodes(&system, &free_vars, &vec![]);

        let statuses = build_effective_statuses(&system, &values, &moving).unwrap();

        // Node 1: Active but input VarId(100) not in values → FullyConstrained
        assert!(matches!(statuses[&NodeId(1)], EffectiveStatus::FullyConstrained));
        // Node 2: Active and input VarId(2) is in values → Active
        assert!(matches!(statuses[&NodeId(2)], EffectiveStatus::Active(_)));
        // Node 3: Position → FullyConstrained
        assert!(matches!(statuses[&NodeId(3)], EffectiveStatus::FullyConstrained));

        // --- collect_constraints ---
        let (input_ids, constraints) = collect_constraints(&system);

        // Input vector: ops [1, 2] + non-origin positions [3]
        assert_eq!(input_ids, vec![NodeId(1), NodeId(2), NodeId(3)]);

        // 4 constraints:
        //   (1, 1, OneDofTrans) — op1 self
        //   (2, 2, OneDofTrans) — op2 self
        //   (3, 1, Fixed)       — pos→ancestor op1
        //   (3, 2, Fixed)       — pos→ancestor op2
        assert_eq!(constraints.len(), 4);

        assert_eq!(constraints[0].first, NodeId(1));
        assert_eq!(constraints[0].second, NodeId(1));
        assert!(matches!(constraints[0].constraint_type, ConstraintType::OneDofTrans { .. }));

        assert_eq!(constraints[1].first, NodeId(2));
        assert_eq!(constraints[1].second, NodeId(2));
        assert!(matches!(constraints[1].constraint_type, ConstraintType::OneDofTrans { .. }));

        assert_eq!(constraints[2].first, NodeId(3));
        assert_eq!(constraints[2].second, NodeId(1));
        assert!(matches!(constraints[2].constraint_type, ConstraintType::Fixed));

        assert_eq!(constraints[3].first, NodeId(3));
        assert_eq!(constraints[3].second, NodeId(2));
        assert!(matches!(constraints[3].constraint_type, ConstraintType::Fixed));

        // --- build_constraint_plan ---
        let plan = build_constraint_plan(&system, &statuses);

        assert_eq!(plan.input_node_ids, vec![NodeId(1), NodeId(2), NodeId(3)]);
        assert_eq!(plan.rows.len(), 4);

        // Row 0: node1 self, FullyConstrained → 6 labels (all locked)
        assert_eq!(plan.rows[0].row_len, 6);
        assert_eq!(plan.rows[0].row_start, 0);

        // Row 1: node2 self, Active OneDofTrans → 5 labels (t_perp1, t_perp2, rx, ry, rz)
        assert_eq!(plan.rows[1].row_len, 5);
        assert_eq!(plan.rows[1].row_start, 6);
        assert_eq!(plan.rows[1].labels[0], "t_perp1");

        // Row 2: pos3→op1, Fixed + FullyConstrained → 6 labels
        assert_eq!(plan.rows[2].row_len, 6);
        assert_eq!(plan.rows[2].row_start, 11);

        // Row 3: pos3→op2, Fixed + FullyConstrained → 6 labels
        assert_eq!(plan.rows[3].row_len, 6);
        assert_eq!(plan.rows[3].row_start, 17);

        // Total: 6 + 5 + 6 + 6 = 23
        assert_eq!(plan.total_rows, 23);

        // Input DOFs: 3 nodes × 6 = 18
        assert_eq!(plan.input_node_ids.len() * 6, 18);
    }

    #[test]
    fn test_jacobian_simple_loop() {
        // Same model as test_constraint_plan_simple_loop
        let nodes = vec![
            Node::Position { previous: vec![] },
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [1.0, 0.0, 0.0],
                    dist: VarId(0),
                    constraint_status: ConstraintStatus::Active(InputType::OneDofInput(
                        VarId(100),
                    )),
                },
                previous: NodeId(0),
            },
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [1.0, 0.0, 0.0],
                    dist: VarId(1),
                    constraint_status: ConstraintStatus::Active(InputType::OneDofInput(
                        VarId(2),
                    )),
                },
                previous: NodeId(0),
            },
            Node::Position {
                previous: vec![NodeId(1), NodeId(2)],
            },
        ];

        let mut node_names = HashMap::new();
        node_names.insert(NodeId(1), "f".to_string());
        node_names.insert(NodeId(2), "a".to_string());
        node_names.insert(NodeId(3), "collapse".to_string());
        let system = System::new(nodes, node_names, HashMap::new());

        let constants: Vec<(VarId, f64)> = vec![
            (VarId(0), 1.0),
            (VarId(1), 1.0),
            (VarId(2), 5.0),
            (VarId(100), 0.0), // placeholder so solve doesn't fail
        ];
        let output = crate::gradient_solver::solve_system(&system, &constants);
        let base_transforms = &output.node_transforms;

        let free_vars: HashSet<VarId> = [VarId(0), VarId(1)].into();
        let moving = compute_moving_nodes(&system, &free_vars, &vec![]);
        let statuses = build_effective_statuses(&system, &output.values, &moving).unwrap();
        let plan = build_constraint_plan(&system, &statuses);
        let residual_fn = build_residual_from_plan(&system, base_transforms, &plan, &statuses);
        let zero = get_zero_vector(&plan.input_node_ids);
        let jacobian = crate::dual::jacobian(&residual_fn, &zero).unwrap();

        print_jacobian_debug(&system, &plan, &jacobian, "test_jacobian_simple_loop");

        // Basic sanity: dimensions
        assert_eq!(jacobian.len(), plan.total_rows);        // 23 rows
        assert_eq!(jacobian[0].len(), plan.input_node_ids.len() * 6); // 18 cols
    }
}
