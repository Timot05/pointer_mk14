use crate::dual::{self, Dual};
use crate::quaternion::Quaternion;
use crate::rigid_transform::{RigidTransform, error_between, mean_rigid_transform};
use crate::translation::Translation as DualTranslation;
use crate::model::{System, Node, OperationType, NodeId, VarId, VarRef, OutputId, TangentType, SolverOutput};
use nalgebra::linalg::{LU, Cholesky};
use nalgebra::{DMatrix, DVector};
use std::collections::{HashMap, HashSet};

// -----------------------------------------------------------------
// Helpers
// -----------------------------------------------------------------

fn normalize3(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let n = (x * x + y * y + z * z).sqrt();
    if n < 1e-10 { (1.0, 0.0, 0.0) } else { (x / n, y / n, z / n) }
}

/// Collect all distinct VarIds referenced by operations in the system.
pub(crate) fn collect_all_var_ids(system: &System) -> Vec<VarId> {
    let mut seen = HashSet::new();
    let mut result = Vec::new();
    for node in &system.nodes {
        if let Node::Operation { op_type, .. } = node {
            let ids: Vec<VarId> = match op_type {
                OperationType::OneDofRot { angle, .. } => vec![var_id_from_ref(angle)],
                OperationType::OneDofTrans { dist, .. } => vec![var_id_from_ref(dist)],
                OperationType::TwoDofRot { a, b, .. } | OperationType::TwoDofTrans { a, b, .. } => {
                    vec![var_id_from_ref(a), var_id_from_ref(b)]
                }
                OperationType::ThreeDofRot { a, b, c, .. }
                | OperationType::ThreeDofTrans { a, b, c, .. } => {
                    vec![var_id_from_ref(a), var_id_from_ref(b), var_id_from_ref(c)]
                }
            };
            for vid in ids {
                if seen.insert(vid) {
                    result.push(vid);
                }
            }
        }
    }
    result
}

/// Map Position node indices (excluding node 0 = origin) to consecutive position variable indices.
pub(crate) fn build_position_node_map(system: &System) -> HashMap<usize, usize> {
    let mut map = HashMap::new();
    let mut pos_idx = 0;
    for (node_id, node) in system.nodes.iter().enumerate() {
        if node_id > 0 {
            if let Node::Position { .. } = node {
                map.insert(node_id, pos_idx);
                pos_idx += 1;
            }
        }
    }
    map
}

// -----------------------------------------------------------------
// Core evaluation
// -----------------------------------------------------------------

/// Evaluate an operation into a RigidTransform, using `get_value` to resolve VarIds.
pub(crate) fn eval_op(get_value: &impl Fn(VarId) -> Dual, op: &OperationType) -> RigidTransform {
    match op {
        OperationType::OneDofRot { axis, angle, .. } => {
            let mag = get_value(var_id_from_ref(angle));
            let (nx, ny, nz) = normalize3(axis[0], axis[1], axis[2]);
            RigidTransform::from_rotation(Quaternion::exp(&[
                Dual::constant(nx) * mag,
                Dual::constant(ny) * mag,
                Dual::constant(nz) * mag,
            ]))
        }
        OperationType::TwoDofRot { a, b, .. } => {
            RigidTransform::from_rotation(Quaternion::exp(&[
                get_value(var_id_from_ref(a)),
                get_value(var_id_from_ref(b)),
                Dual::constant(0.0),
            ]))
        }
        OperationType::ThreeDofRot { a, b, c, .. } => {
            RigidTransform::from_rotation(Quaternion::exp(&[
                get_value(var_id_from_ref(a)),
                get_value(var_id_from_ref(b)),
                get_value(var_id_from_ref(c)),
            ]))
        }
        OperationType::OneDofTrans { axis, dist, .. } => {
            let mag = get_value(var_id_from_ref(dist));
            let (nx, ny, nz) = normalize3(axis[0], axis[1], axis[2]);
            RigidTransform::from_translation(DualTranslation::new(
                Dual::constant(nx) * mag,
                Dual::constant(ny) * mag,
                Dual::constant(nz) * mag,
            ))
        }
        OperationType::TwoDofTrans { a, b, .. } => {
            RigidTransform::from_translation(DualTranslation::new(
                get_value(var_id_from_ref(a)),
                get_value(var_id_from_ref(b)),
                Dual::constant(0.0),
            ))
        }
        OperationType::ThreeDofTrans { a, b, c, .. } => {
            RigidTransform::from_translation(DualTranslation::new(
                get_value(var_id_from_ref(a)),
                get_value(var_id_from_ref(b)),
                get_value(var_id_from_ref(c)),
            ))
        }
    }
}

fn var_id_from_ref(var: &VarRef) -> VarId {
    match var {
        VarRef::Id(id) => *id,
        VarRef::Name(name) => panic!("Unresolved VarRef::Name('{}') in solver", name),
    }
}

// -----------------------------------------------------------------
// Chain building
// -----------------------------------------------------------------

/// Walk backwards from `node_id` to its starting Position node.
/// Returns (start_position_index, [operation_node_indices in forward order]).
fn build_chain(nodes: &[Node], node_id: usize) -> (usize, Vec<usize>) {
    let mut current = node_id;
    let mut ops = Vec::new();
    loop {
        match &nodes[current] {
            Node::Position { .. } => {
                ops.reverse();
                return (current, ops);
            }
            Node::Operation { previous, .. } => {
                ops.push(current);
                current = previous.0;
            }
        }
    }
}

/// Apply a chain: start from the position node's transform, then compose each operation.
fn apply_chain(
    nodes: &[Node],
    get_value: &impl Fn(VarId) -> Dual,
    get_position: &impl Fn(usize) -> RigidTransform,
    start_node: usize,
    op_nodes: &[usize],
) -> RigidTransform {
    let mut result = get_position(start_node);
    for &op_node_id in op_nodes {
        if let Node::Operation { op_type, .. } = &nodes[op_node_id] {
            result = result.compose(&eval_op(get_value, op_type));
        }
    }
    result
}

/// Shared residual logic: given closures for value lookup and position lookup,
/// compute the residual vector for all Position nodes.
fn compute_residual(
    nodes: &[Node],
    chains: &[(usize, Vec<usize>)],
    get_value: &impl Fn(VarId) -> Dual,
    get_position: &impl Fn(usize) -> RigidTransform,
) -> Vec<Dual> {
    nodes.iter().enumerate().flat_map(|(idx, node)| {
        match node {
            Node::Position { previous } => {
                let transforms: Vec<_> = previous.iter().map(|prev_id| {
                    let (start, ref ops) = chains[prev_id.0];
                    apply_chain(nodes, get_value, get_position, start, ops)
                }).collect();

                let self_tfm = get_position(idx);
                let mut all = vec![self_tfm];
                all.extend(transforms);

                if all.len() <= 1 { return vec![]; }

                let mean = mean_rigid_transform(&all);
                all.iter()
                    .flat_map(|t| error_between(t, &mean))
                    .collect::<Vec<Dual>>()
            }
            Node::Operation { .. } => vec![],
        }
    }).collect()
}

// -----------------------------------------------------------------
// Residual function builders
// -----------------------------------------------------------------

/// Build the residual function with constants baked in.
/// The returned closure takes only the unknowns: [var_values..., position_tangents...].
pub fn make_residual_fn(
    system: &System,
    constants: &[(VarId, f64)],
) -> impl Fn(&[Dual]) -> Vec<Dual> {
    let nodes = system.nodes.clone();
    let constant_map: HashMap<VarId, f64> = constants.iter().cloned().collect();
    let pos_map = build_position_node_map(system);

    let var_map: HashMap<VarId, usize> = collect_all_var_ids(system)
        .into_iter()
        .filter(|vid| !constant_map.contains_key(vid))
        .enumerate()
        .map(|(i, vid)| (vid, i))
        .collect();

    let num_vars = var_map.len();
    let chains: Vec<_> = (0..nodes.len()).map(|i| build_chain(&nodes, i)).collect();

    move |x: &[Dual]| -> Vec<Dual> {
        let get_value = |var_id: VarId| -> Dual {
            if let Some(&v) = constant_map.get(&var_id) {
                Dual::constant(v)
            } else if let Some(&idx) = var_map.get(&var_id) {
                x[idx]
            } else {
                panic!("VarId {:?} not in constants or variables", var_id)
            }
        };

        let get_position = |node_id: usize| -> RigidTransform {
            if let Some(&pos_idx) = pos_map.get(&node_id) {
                let o = num_vars + pos_idx * 6;
                RigidTransform::new(
                    Quaternion::exp(&[x[o + 3], x[o + 4], x[o + 5]]),
                    DualTranslation::new(x[o], x[o + 1], x[o + 2]),
                )
            } else {
                RigidTransform::identity()
            }
        };

        compute_residual(&nodes, &chains, &get_value, &get_position)
    }
}

/// Build a residual function parameterized by both x (unknowns) and c (constants as Duals).
/// `constant_vars` defines the ordering of `c`.
pub fn make_residual_fn_param(
    system: &System,
    constant_vars: &[VarId],
) -> impl Fn(&[Dual], &[Dual]) -> Vec<Dual> {
    let nodes = system.nodes.clone();
    let pos_map = build_position_node_map(system);

    let constant_index_map: HashMap<VarId, usize> = constant_vars.iter()
        .enumerate()
        .map(|(i, &vid)| (vid, i))
        .collect();

    let var_map: HashMap<VarId, usize> = collect_all_var_ids(system)
        .into_iter()
        .filter(|vid| !constant_index_map.contains_key(vid))
        .enumerate()
        .map(|(i, vid)| (vid, i))
        .collect();

    let num_vars = var_map.len();
    let chains: Vec<_> = (0..nodes.len()).map(|i| build_chain(&nodes, i)).collect();

    move |x: &[Dual], c: &[Dual]| -> Vec<Dual> {
        let get_value = |var_id: VarId| -> Dual {
            if let Some(&idx) = constant_index_map.get(&var_id) {
                c[idx]
            } else if let Some(&idx) = var_map.get(&var_id) {
                x[idx]
            } else {
                panic!("VarId {:?} not in constants or variables", var_id)
            }
        };

        let get_position = |node_id: usize| -> RigidTransform {
            if let Some(&pos_idx) = pos_map.get(&node_id) {
                let o = num_vars + pos_idx * 6;
                RigidTransform::new(
                    Quaternion::exp(&[x[o + 3], x[o + 4], x[o + 5]]),
                    DualTranslation::new(x[o], x[o + 1], x[o + 2]),
                )
            } else {
                RigidTransform::identity()
            }
        };

        compute_residual(&nodes, &chains, &get_value, &get_position)
    }
}

// -----------------------------------------------------------------
// Solver
// -----------------------------------------------------------------

#[derive(Clone, Debug)]
pub struct SolverConfig {
    pub max_steps: usize,
    pub max_retries: usize,
    pub grad_tol: f64,
    pub step_tol: f64,
    pub lam_init: f64,
    pub lam_down: f64,
    pub lam_up: f64,
    pub residual_tol: f64,
}

impl Default for SolverConfig {
    fn default() -> Self {
        Self {
            max_steps: 40,
            max_retries: 6,
            grad_tol: 1e-10,
            step_tol: 1e-8,
            lam_init: 1e-2,
            lam_down: 0.5,
            lam_up: 2.0,
            residual_tol: 1e-6,
        }
    }
}

fn wrap_angle(v: f64) -> f64 {
    let pi = std::f64::consts::PI;
    let v2 = v + pi - std::f64::consts::TAU * ((v + pi) / std::f64::consts::TAU).floor();
    v2 - pi
}

fn loss(residual: &[Dual]) -> f64 {
    residual.iter().map(|d| d.value() * d.value()).sum()
}

/// Levenberg-Marquardt solver. Returns (solution, converged).
pub fn solve(
    residual_fn: &impl Fn(&[Dual]) -> Vec<Dual>,
    initial_values: &[f64],
    config: &SolverConfig,
) -> (Vec<f64>, bool) {
    let n = initial_values.len();
    let mut x = initial_values.to_vec();
    let mut lam = config.lam_init;
    let mut converged = false;

    for _step in 0..config.max_steps {
        if converged { break; }

        let dual_x: Vec<Dual> = x.iter().map(|&v| Dual::constant(v)).collect();
        let r = residual_fn(&dual_x);

        if r.is_empty() {
            converged = true;
            break;
        }

        let j = match dual::jacobian(residual_fn, &dual_x) {
            Ok(j) => j,
            Err(_) => break,
        };

        let m = r.len();

        // Build J^T J and J^T r using nalgebra
        let j_flat: Vec<f64> = j.into_iter().flatten().collect();
        let j_mat = DMatrix::from_row_slice(m, n, &j_flat);
        let r_vec = DVector::from_iterator(m, r.iter().map(|d| d.value()));

        let jt = j_mat.transpose();
        let jtj = &jt * &j_mat;
        let jtr = &jt * &r_vec;

        if jtr.norm() < config.grad_tol {
            converged = true;
            break;
        }

        let loss_current = loss(&r);
        let mut step_taken = false;
        let mut lam_try = lam;

        for _ in 0..config.max_retries {
            let mut h = jtj.clone();
            for i in 0..n {
                h[(i, i)] += lam_try;
            }

            let delta_opt = Cholesky::new(h.clone())
                .map(|c| c.solve(&jtr))
                .or_else(|| LU::new(h).solve(&jtr));

            if let Some(delta) = delta_opt {
                let x_trial: Vec<f64> = (0..n).map(|i| wrap_angle(x[i] - delta[i])).collect();

                let r_trial = residual_fn(&x_trial.iter().map(|&v| Dual::constant(v)).collect::<Vec<_>>());
                let loss_trial = loss(&r_trial);

                if loss_trial.is_finite() && loss_trial < loss_current {
                    x = x_trial;
                    lam = lam_try * config.lam_down;
                    step_taken = true;
                    if delta.norm() < config.step_tol {
                        converged = true;
                    }
                    break;
                }
            }

            lam_try *= config.lam_up;
        }

        if !step_taken {
            converged = true; // stuck
        }
    }

    let final_loss = loss(&residual_fn(&x.iter().map(|&v| Dual::constant(v)).collect::<Vec<_>>()));
    (x, converged && final_loss <= config.residual_tol)
}

// -----------------------------------------------------------------
// High-level API
// -----------------------------------------------------------------

/// Build zero initial values for all unknowns.
pub fn build_initial_values(system: &System, constants: &[(VarId, f64)]) -> Vec<f64> {
    let constant_set: HashSet<VarId> = constants.iter().map(|(vid, _)| *vid).collect();
    let num_vars = collect_all_var_ids(system)
        .into_iter()
        .filter(|vid| !constant_set.contains(vid))
        .count();
    let num_pos_nodes = build_position_node_map(system).len();
    vec![0.0; num_vars + num_pos_nodes * 6]
}

#[derive(Clone, Debug)]
pub struct SolveOutput {
    pub values: HashMap<VarId, f64>,
    pub node_transforms: Vec<RigidTransform>,
    pub converged: bool,
}

/// Solve the system and return per-VarId values plus absolute transforms per node.
pub fn solve_system(system: &System, constants: &[(VarId, f64)]) -> SolveOutput {
    let constant_map: HashMap<VarId, f64> = constants.iter().cloned().collect();
    let var_ids: Vec<VarId> = collect_all_var_ids(system)
        .into_iter()
        .filter(|vid| !constant_map.contains_key(vid))
        .collect();
    let var_map: HashMap<VarId, usize> = var_ids
        .iter()
        .copied()
        .enumerate()
        .map(|(i, vid)| (vid, i))
        .collect();
    let pos_map = build_position_node_map(system);

    let residual = make_residual_fn(system, constants);
    let init_values = build_initial_values(system, constants);
    let (x_solved, converged) = solve(&residual, &init_values, &SolverConfig::default());

    let mut values = constant_map.clone();
    for (vid, idx) in var_map {
        values.insert(vid, x_solved[idx]);
    }

    let get_value = |var_id: VarId| -> Dual {
        Dual::constant(*values.get(&var_id).expect("missing var value"))
    };

    let get_position = |node_id: usize| -> RigidTransform {
        if let Some(&pos_idx) = pos_map.get(&node_id) {
            let o = var_ids.len() + pos_idx * 6;
            RigidTransform::new(
                Quaternion::exp(&[
                    Dual::constant(x_solved[o + 3]),
                    Dual::constant(x_solved[o + 4]),
                    Dual::constant(x_solved[o + 5]),
                ]),
                DualTranslation::new(
                    Dual::constant(x_solved[o]),
                    Dual::constant(x_solved[o + 1]),
                    Dual::constant(x_solved[o + 2]),
                ),
            )
        } else {
            RigidTransform::identity()
        }
    };

    let nodes = &system.nodes;
    let chains: Vec<_> = (0..nodes.len()).map(|i| build_chain(nodes, i)).collect();
    let node_transforms = (0..nodes.len())
        .map(|i| {
            let (start, ref ops) = chains[i];
            apply_chain(nodes, &get_value, &get_position, start, ops)
        })
        .collect();

    SolveOutput {
        values,
        node_transforms,
        converged,
    }
}

/// Solve the system and return values + full dx/dc Jacobian.
pub fn solve_system_with_jacobian(
    system: &System,
    constants: &[(VarId, f64)],
) -> SolverOutput<OutputId> {
    let constant_vars: Vec<VarId> = constants.iter().map(|(vid, _)| *vid).collect();
    let residual_param = make_residual_fn_param(system, &constant_vars);
    let constant_duals: Vec<Dual> = constants.iter().map(|(_, v)| Dual::constant(*v)).collect();

    // Phase 1: Solve
    let init_values = build_initial_values(system, constants);
    let x_solved = {
        let residual_x = |x: &[Dual]| residual_param(x, &constant_duals);
        solve(&residual_x, &init_values, &SolverConfig::default()).0
    };

    let dual_x_solved: Vec<Dual> = x_solved.iter().map(|&v| Dual::constant(v)).collect();

    // Phase 2: Jx (Jacobian w.r.t. unknowns at solution)
    let jx = {
        let residual_x = |x: &[Dual]| residual_param(x, &constant_duals);
        dual::jacobian(&residual_x, &dual_x_solved).expect("Jx jacobian failed")
    };

    // Phase 3: Jc (Jacobian w.r.t. constants at solution)
    let jc = {
        let residual_c = |c: &[Dual]| residual_param(&dual_x_solved, c);
        dual::jacobian(&residual_c, &constant_duals).expect("Jc jacobian failed")
    };

    // Phase 4: dx/dc = -Jx^{-1} * Jc via SVD
    let m = jx.len();
    let nx = if m > 0 { jx[0].len() } else { x_solved.len() };
    let nc = constants.len();

    let dxdc: Vec<Vec<f64>> = if m > 0 && nx > 0 && nc > 0 {
        let jx_flat: Vec<f64> = jx.into_iter().flatten().collect();
        let jc_flat: Vec<f64> = jc.into_iter().flatten().collect();

        let jx_mat = DMatrix::from_row_slice(m, nx, &jx_flat);
        let jc_mat = DMatrix::from_row_slice(m, nc, &jc_flat);

        let svd = jx_mat.svd(true, true);
        let neg_jc = jc_mat * -1.0;
        let dxdc_mat = svd.solve(&neg_jc, 1e-10).expect("SVD solve failed");

        (0..dxdc_mat.nrows())
            .map(|i| (0..dxdc_mat.ncols()).map(|j| dxdc_mat[(i, j)]).collect())
            .collect()
    } else {
        vec![vec![0.0; nc]; nx]
    };

    // Phase 5: Build output IDs
    let constant_set: HashSet<VarId> = constant_vars.iter().cloned().collect();
    let var_ids: Vec<VarId> = collect_all_var_ids(system)
        .into_iter()
        .filter(|vid| !constant_set.contains(vid))
        .collect();

    let pos_map = build_position_node_map(system);
    let mut pos_entries: Vec<_> = pos_map.into_iter().collect();
    pos_entries.sort_by_key(|&(_, idx)| idx);

    let tangent_order = [
        TangentType::TX, TangentType::TY, TangentType::TZ,
        TangentType::RX, TangentType::RY, TangentType::RZ,
    ];

    let mut output_ids = Vec::new();
    for &vid in &var_ids {
        output_ids.push(OutputId::VarType(vid));
    }
    for &(node_idx, _) in &pos_entries {
        for &t in &tangent_order {
            output_ids.push(OutputId::PositionType(NodeId(node_idx), t));
        }
    }

    let values: Vec<(OutputId, f64)> = output_ids.into_iter()
        .zip(x_solved.iter().copied())
        .collect();

    (values, dxdc)
}

// -----------------------------------------------------------------
// Tests
// -----------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{System, Node, OperationType, NodeId, VarId, VarRef, ConstraintStatus};
    use std::collections::HashMap;

    #[test]
    fn test_dxdc_simple() {
        // Two chains from origin converge at a position node:
        //   origin -> op(var0, tx) -> position
        //   origin -> op(var1=const, tx) -> position
        // Solver finds var0 ≈ 0.5, d(var0)/d(var1) ≈ 1.0
        let system = System::new(
            vec![
                Node::Position { previous: vec![] },
                Node::Operation {
                    op_type: OperationType::OneDofTrans {
                        axis: [1.0, 0.0, 0.0],
                        dist: VarRef::Id(VarId(0)),
                        constraint_status: ConstraintStatus::Passive,
                    },
                    previous: NodeId(0),
                },
                Node::Operation {
                    op_type: OperationType::OneDofTrans {
                        axis: [1.0, 0.0, 0.0],
                        dist: VarRef::Id(VarId(1)),
                        constraint_status: ConstraintStatus::Passive,
                    },
                    previous: NodeId(0),
                },
                Node::Position { previous: vec![NodeId(1), NodeId(2)] },
            ],
            HashMap::new(),
            HashMap::new(),
        );

        let constants = vec![(VarId(1), 0.5)];
        let (values, jac) = solve_system_with_jacobian(&system, &constants);

        // var0 should be the first output
        assert!(!values.is_empty());
        let var0_val = values[0].1;
        assert!(
            (var0_val - 0.5).abs() < 1e-2,
            "var0 should be ~0.5, got {}", var0_val
        );

        // dx/dc should have 1 column (1 constant)
        assert!(!jac.is_empty() && jac[0].len() == 1);
        let dvar0_dconst = jac[0][0];
        assert!(
            (dvar0_dconst - 1.0).abs() < 1e-2,
            "dvar0/dconst should be ~1.0, got {}", dvar0_dconst
        );
    }

    #[test]
    fn test_eval_op_rotation() {
        use std::f64::consts::PI;

        let get_value = |vid: VarId| -> Dual {
            match vid.0 {
                0 => Dual::constant(PI / 2.0),
                _ => Dual::constant(0.0),
            }
        };

        // 90° rotation around Z
        let rot = eval_op(
            &get_value,
            &OperationType::OneDofRot {
                axis: [0.0, 0.0, 1.0],
                angle: VarRef::Id(VarId(0)),
                constraint_status: ConstraintStatus::Passive,
            },
        );

        // Apply to [1, 0, 0] → should give [0, 1, 0]
        let v = [Dual::constant(1.0), Dual::constant(0.0), Dual::constant(0.0)];
        let rotated = rot.rotation.rotate(&v);
        assert!(rotated[0].value().abs() < 1e-6, "x should be ~0");
        assert!((rotated[1].value() - 1.0).abs() < 1e-6, "y should be ~1");
        assert!(rotated[2].value().abs() < 1e-6, "z should be ~0");
    }
}
