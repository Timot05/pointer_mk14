use crate::dual::{self, Dual};
use crate::quaternion::Quaternion;
use crate::rigid_transform::{RigidTransform, error_between, mean_rigid_transform};
use crate::translation::Translation as DualTranslation;
use crate::model::{System, Unsolved, Solved, Node, OperationType, Value, NodeId, VarId, SolvedValue, SolvedPosition};
use nalgebra::linalg::{LU, Cholesky};
use nalgebra::{DMatrix, DVector};
use std::collections::{HashMap, HashSet};

#[derive(Clone)]
struct OperationChainCache {
    start_node: NodeId,
    operation_nodes: Vec<NodeId>,
}



// ================================

fn get_value(value: &Value, var_map: &HashMap<VarId, usize>, x: &[Dual]) -> Dual {
    match value {
        Value::Const(_, v) => Dual::constant(*v),
        Value::Var(var_id) | Value::Free(var_id) => {
            let idx = var_map.get(var_id)
                .copied()
                .unwrap_or_else(|| panic!("Variable {:?} not found in var_map", var_id));
            x[idx]
        }
    }
}

fn normalize(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let n = (x * x + y * y + z * z).sqrt();
    if n < 1e-10 {
        (1.0, 0.0, 0.0)
    } else {
        (x / n, y / n, z / n)
    }
}

fn eval_op(op: &OperationType<Value>, var_map: &HashMap<VarId, usize>, x: &[Dual]) -> RigidTransform {
    match op {
        OperationType::OneDofRot { axis, angle } => {
            let mag = get_value(angle, var_map, x);
            let (nx, ny, nz) = normalize(axis[0], axis[1], axis[2]);
            RigidTransform::from_rotation(Quaternion::exp(&[
                Dual::constant(nx) * mag,
                Dual::constant(ny) * mag,
                Dual::constant(nz) * mag,
            ]))
        }
        OperationType::TwoDofRot { a, b } => {
            let v1 = get_value(a, var_map, x);
            let v2 = get_value(b, var_map, x);
            RigidTransform::from_rotation(Quaternion::exp(&[v1, v2, Dual::constant(0.0)]))
        }
        OperationType::ThreeDofRot { a, b, c } => {
            let v1 = get_value(a, var_map, x);
            let v2 = get_value(b, var_map, x);
            let v3 = get_value(c, var_map, x);
            RigidTransform::from_rotation(Quaternion::exp(&[v1, v2, v3]))
        }
        OperationType::OneDofTrans { axis, dist } => {
            let mag = get_value(dist, var_map, x);
            let (nx, ny, nz) = normalize(axis[0], axis[1], axis[2]);
            RigidTransform::from_translation(DualTranslation::new(
                Dual::constant(nx) * mag,
                Dual::constant(ny) * mag,
                Dual::constant(nz) * mag,
            ))
        }
        OperationType::TwoDofTrans { a, b } => {
            let v1 = get_value(a, var_map, x);
            let v2 = get_value(b, var_map, x);
            RigidTransform::from_translation(DualTranslation::new(v1, v2, Dual::constant(0.0)))
        }
        OperationType::ThreeDofTrans { a, b, c } => {
            let v1 = get_value(a, var_map, x);
            let v2 = get_value(b, var_map, x);
            let v3 = get_value(c, var_map, x);
            RigidTransform::from_translation(DualTranslation::new(v1, v2, v3))
        }
    }
}

fn get_node_position(node_id: NodeId, num_vars: usize, position_node_map: &HashMap<usize, usize>, x: &[Dual]) -> RigidTransform {
    // Only Position nodes have position variables allocated
    let position_idx = position_node_map.get(&node_id.0)
        .expect("Node should be a Position node with allocated variables");
    let offset = num_vars + position_idx * 6;
    let translation = DualTranslation::new(x[offset], x[offset + 1], x[offset + 2]);
    let rotation = Quaternion::exp(&[x[offset + 3], x[offset + 4], x[offset + 5]]);
    RigidTransform::new(rotation, translation)
}

/// Creates all the operation chains that will be resolved at the nodes.
/// Created early to reduce compute time during the solve.
/// In the new model, operations are nodes themselves, so we traverse backwards
/// from position nodes through operation nodes until we hit a position node.
fn build_operation_chain_map(
    system: &System<Unsolved>,
) -> Result<HashMap<usize, OperationChainCache>, String> {
    fn resolve_chain(
        node_id: NodeId,
        system: &System<Unsolved>,
        memo: &mut HashMap<usize, OperationChainCache>,
        visiting: &mut HashSet<usize>,
    ) -> Result<OperationChainCache, String> {
        if let Some(chain) = memo.get(&node_id.0) {
            return Ok(chain.clone());
        }
        if !visiting.insert(node_id.0) {
            return Err(format!("Cycle detected for node {}", node_id.0));
        }

        let node = &system.nodes[node_id.0].0;
        
        let result = match node {
            Node::Position { .. } => {
                // This is a position node - it's the start of a chain
                OperationChainCache {
                    start_node: node_id,
                    operation_nodes: vec![],
                }
            }
            Node::Operation { previous, .. } => {
                // This is an operation node - follow its previous node
                let mut chain = resolve_chain(*previous, system, memo, visiting)?;
                chain.operation_nodes.push(node_id);
                chain
            }
        };

        visiting.remove(&node_id.0);
        memo.insert(node_id.0, result.clone());
        Ok(result)
    }

    let mut memo = HashMap::new();
    let mut visiting = HashSet::new();

    // Resolve chains for all operation nodes so standalone ops also get cached
    for (idx, (node, _)) in system.nodes.iter().enumerate() {
        if matches!(node, Node::Operation { .. }) {
            resolve_chain(NodeId(idx), system, &mut memo, &mut visiting)?;
        }
    }

    Ok(memo)
}

fn apply_operation_chain(
    chain: &OperationChainCache,
    system: &System<Unsolved>,
    var_map: &HashMap<VarId, usize>,
    num_vars: usize,
    position_node_map: &HashMap<usize, usize>,
    x: &[Dual],
) -> RigidTransform {
    let start_pos = get_node_position(chain.start_node, num_vars, position_node_map, x);
    chain.operation_nodes.iter().fold(start_pos, |acc, &op_node_id| {
        let node = &system.nodes[op_node_id.0].0;
        if let Node::Operation { op_type, .. } = node {
            let op_transform = eval_op(op_type, var_map, x);
            acc.compose(&op_transform)
        } else {
            acc // Should not happen, but handle gracefully
        }
    })
}

/// Builds a map from Position node ID to position variable index in the solver state vector
/// Only Position nodes get position variables allocated
fn build_position_node_map(system: &System<Unsolved>) -> HashMap<usize, usize> {
    let mut position_map = HashMap::new();
    let mut position_idx = 0;

    for (node_id, (node, _)) in system.nodes.iter().enumerate() {
        if matches!(node, Node::Position { .. }) {
            position_map.insert(node_id, position_idx);
            position_idx += 1;
        }
    }

    position_map
}

/// Builds a map from VarId to variable index in the solver state vector
fn build_var_map(system: &System<Unsolved>) -> HashMap<VarId, usize> {
    let mut var_map = HashMap::new();
    let mut var_idx = 0;
    
    for (node, _) in &system.nodes {
        match node {
            Node::Position { .. } => {}
            Node::Operation { op_type, .. } => {
                match op_type {
                    OperationType::OneDofRot { angle, .. } | OperationType::OneDofTrans { dist: angle, .. } => {
                        if let Value::Var(var_id) | Value::Free(var_id) = angle {
                            if !var_map.contains_key(var_id) {
                                var_map.insert(*var_id, var_idx);
                                var_idx += 1;
                            }
                        }
                    }
                    OperationType::TwoDofRot { a, b } | OperationType::TwoDofTrans { a, b } => {
                        if let Value::Var(var_id) | Value::Free(var_id) = a {
                            if !var_map.contains_key(var_id) {
                                var_map.insert(*var_id, var_idx);
                                var_idx += 1;
                            }
                        }
                        if let Value::Var(var_id) | Value::Free(var_id) = b {
                            if !var_map.contains_key(var_id) {
                                var_map.insert(*var_id, var_idx);
                                var_idx += 1;
                            }
                        }
                    }
                    OperationType::ThreeDofRot { a, b, c } | OperationType::ThreeDofTrans { a, b, c } => {
                        for val in [a, b, c] {
                            if let Value::Var(var_id) | Value::Free(var_id) = val {
                                if !var_map.contains_key(var_id) {
                                    var_map.insert(*var_id, var_idx);
                                    var_idx += 1;
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    
    var_map
}

fn make_residual_fn(
    system: System<Unsolved>,
    var_map: HashMap<VarId, usize>,
    num_vars: usize,
    position_node_map: HashMap<usize, usize>,
) -> Result<impl Fn(&[Dual]) -> Vec<Dual> + 'static, String> {
    let chain_cache = build_operation_chain_map(&system)?;

    Ok(move |x: &[Dual]| -> Vec<Dual> {
        system
            .nodes
            .iter()
            .enumerate()
            .flat_map(|(idx, (node, _))| {
                // Only process position nodes (they are where chains converge)
                if let Node::Position { previous, .. } = node {
                    // Compute transforms from all chains converging to this node
                    let transforms: Vec<RigidTransform> = previous
                        .iter()
                        .filter_map(|&prev_node_id| {
                            if let Some(chain) = chain_cache.get(&prev_node_id.0) {
                                Some(apply_operation_chain(chain, &system, &var_map, num_vars, &position_node_map, x))
                            } else {
                                eprintln!(
                                    "Node {} referenced by position node {} missing from chain cache",
                                    prev_node_id.0,
                                    idx
                                );
                                None
                            }
                        })
                        .chain(Some(get_node_position(NodeId(idx), num_vars, &position_node_map, x)))
                        .collect();

                    if transforms.len() <= 1 {
                        return vec![];
                    }
                    let mean_transform = mean_rigid_transform(&transforms);
                    transforms
                        .into_iter()
                        .flat_map(move |t| error_between(&t, &mean_transform))
                        .collect::<Vec<Dual>>()
                } else {
                    vec![]
                }
            })
            .collect()
    })
}

#[derive(Clone)]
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

#[derive(Clone, Debug)]
pub struct SolverResult {
    pub values: Vec<f64>,
    pub converged_indices: Vec<usize>,
    pub final_loss: f64,
    pub converged: bool,
}

fn dualize(values: &[f64]) -> Vec<Dual> {
    values.iter().map(|&v| Dual::constant(v)).collect()
}

fn loss_from_residual(residual: &[Dual]) -> f64 {
    residual.iter().map(|d| d.value() * d.value()).sum()
}

fn wrap_angle(value: f64) -> f64 {
    let two_pi = std::f64::consts::TAU;
    let pi = std::f64::consts::PI;
    let wrapped = value + pi - two_pi * ((value + pi) / two_pi).floor();
    wrapped - pi
}

fn solve_linear_system(matrix: &DMatrix<f64>, rhs: &DVector<f64>) -> Option<DVector<f64>> {
    if matrix.nrows() == 0 || matrix.ncols() == 0 {
        return Some(DVector::from_element(rhs.len(), 0.0));
    }
    // Use Cholesky decomposition since J^T*J + λI is symmetric positive definite
    // This is ~2x faster than LU decomposition
    if let Some(chol) = Cholesky::new(matrix.clone()) {
        Some(chol.solve(rhs))
    } else {
        // Fallback to LU if Cholesky fails (shouldn't happen with proper λ)
        LU::new(matrix.clone()).solve(rhs)
    }
}

/// Helper to convert Value to SolvedValue
fn value_to_solved(value: &Value, var_map: &HashMap<VarId, usize>, solver_values: &[f64]) -> SolvedValue {
    match value {
        Value::Const(var_id, v) => SolvedValue::Const(*var_id, *v),
        Value::Var(var_id) => {
            let idx = var_map.get(var_id)
                .copied()
                .expect("Variable should be in var_map");
            SolvedValue::Solved(*var_id, solver_values[idx])
        }
        Value::Free(var_id) => {
            let idx = var_map.get(var_id)
                .copied()
                .expect("Variable should be in var_map");
            SolvedValue::Free(*var_id, solver_values[idx])
        }
    }
}

/// Builds a System<Solved> from an unsolved system and solver result
pub fn build_solved_system(
    system: &System<Unsolved>,
    solver_result: &SolverResult,
) -> Result<System<Solved>, String> {
    let var_map = build_var_map(system);
    let num_vars = var_map.len();

    let position_node_map = build_position_node_map(system);

    // Convert f64 values to Dual for evaluation
    let solved_values_dual: Vec<Dual> = solver_result
        .values
        .iter()
        .map(|&v| Dual::constant(v))
        .collect();

    // Build chain cache to compute Operation node positions
    let chain_cache = build_operation_chain_map(system)?;

    // Compute positions for all nodes
    let mut solved_nodes = Vec::with_capacity(system.nodes.len());
    for (idx, (node, name)) in system.nodes.iter().enumerate() {
        let position = match node {
            Node::Position { .. } => {
                // Position nodes have their own variables
                get_node_position(NodeId(idx), num_vars, &position_node_map, &solved_values_dual)
            }
            Node::Operation { .. } => {
                // Operation nodes compute position from their chain
                let chain = chain_cache
                    .get(&idx)
                    .ok_or_else(|| format!("Operation node {} not found in chain cache", idx))?;
                apply_operation_chain(
                    chain,
                    system,
                    &var_map,
                    num_vars,
                    &position_node_map,
                    &solved_values_dual,
                )
            }
        };

        let solved_node = match node {
            Node::Position { previous, .. } => Node::Position {
                pose: position,
                previous: previous.clone(),
            },
            Node::Operation { op_type, previous } => {
                // Convert OperationType<Value> to OperationType<SolvedValue>
                let solved_op = match op_type {
                    OperationType::OneDofRot { axis, angle } => OperationType::OneDofRot {
                        axis: *axis,
                        angle: value_to_solved(angle, &var_map, &solver_result.values),
                    },
                    OperationType::TwoDofRot { a, b } => OperationType::TwoDofRot {
                        a: value_to_solved(a, &var_map, &solver_result.values),
                        b: value_to_solved(b, &var_map, &solver_result.values),
                    },
                    OperationType::ThreeDofRot { a, b, c } => OperationType::ThreeDofRot {
                        a: value_to_solved(a, &var_map, &solver_result.values),
                        b: value_to_solved(b, &var_map, &solver_result.values),
                        c: value_to_solved(c, &var_map, &solver_result.values),
                    },
                    OperationType::OneDofTrans { axis, dist } => OperationType::OneDofTrans {
                        axis: *axis,
                        dist: value_to_solved(dist, &var_map, &solver_result.values),
                    },
                    OperationType::TwoDofTrans { a, b } => OperationType::TwoDofTrans {
                        a: value_to_solved(a, &var_map, &solver_result.values),
                        b: value_to_solved(b, &var_map, &solver_result.values),
                    },
                    OperationType::ThreeDofTrans { a, b, c } => OperationType::ThreeDofTrans {
                        a: value_to_solved(a, &var_map, &solver_result.values),
                        b: value_to_solved(b, &var_map, &solver_result.values),
                        c: value_to_solved(c, &var_map, &solver_result.values),
                    },
                };
                Node::Operation {
                    op_type: solved_op,
                    previous: *previous,
                }
            }
        };

        solved_nodes.push((solved_node, name.clone()));
    }

    Ok(System::new_solved(solved_nodes, system.var_names.clone()))
}

/// Convenience function to solve a system and return the solved system.
/// Returns an error if the solver does not converge.
pub fn solve_system(
    system: &System<Unsolved>,
    initial_values: Option<&[f64]>,
    solve_mask: Option<&[bool]>,
    config: Option<SolverConfig>,
) -> Result<System<Solved>, String> {
    let config = config.unwrap_or_default();
    let residual_tol = config.residual_tol;
    let solver = build_gauss_newton_solver(system, config)?;
    let (initial_values, solve_mask) = build_default_solve_data(system, initial_values, solve_mask)?;
    let result = solver(&initial_values, &solve_mask)?;
    if !result.converged {
        return Err(format!(
            "Solver did not converge: final_loss = {:.6e} (threshold: {:.6e})",
            result.final_loss, residual_tol
        ));
    }
    build_solved_system(system, &result)
}

/// Solve a system without requiring convergence. Returns the best result found.
/// Useful for runtime solving where we want to show partial results.
pub fn solve_system_best_effort(
    system: &System<Unsolved>,
    initial_values: Option<&[f64]>,
    solve_mask: Option<&[bool]>,
    config: Option<SolverConfig>,
) -> Result<(System<Solved>, bool), String> {
    let config = config.unwrap_or_default();
    let solver = build_gauss_newton_solver(system, config)?;
    let (initial_values, solve_mask) = build_default_solve_data(system, initial_values, solve_mask)?;
    let result = solver(&initial_values, &solve_mask)?;
    let converged = result.converged;
    let solved = build_solved_system(system, &result)?;
    Ok((solved, converged))
}

fn build_default_solve_data(
    system: &System<Unsolved>,
    initial_values: Option<&[f64]>,
    solve_mask: Option<&[bool]>,
) -> Result<(Vec<f64>, Vec<bool>), String> {
    let var_map = build_var_map(system);
    let num_vars = var_map.len();
    let num_position_nodes = system
        .nodes
        .iter()
        .filter(|(node, _)| matches!(node, Node::Position { .. }))
        .count();
    let num_position_vars = num_position_nodes * 6;
    let total_vars = num_vars + num_position_vars;

    let init = match initial_values {
        Some(values) => {
            if values.len() != total_vars {
                return Err(format!(
                    "initial_values length {} does not match expected {}",
                    values.len(),
                    total_vars
                ));
            }
            values.to_vec()
        }
        None => vec![0.0; total_vars],
    };

    let mask = match solve_mask {
        Some(mask) => {
            if mask.len() != total_vars {
                return Err(format!(
                    "solve_mask length {} does not match expected {}",
                    mask.len(),
                    total_vars
                ));
            }
            mask.to_vec()
        }
        None => {
            let mut mask = vec![true; total_vars];
            if total_vars >= num_vars + 6 {
                for i in 0..6 {
                    mask[num_vars + i] = false;
                }
            }
            mask
        }
    };

    Ok((init, mask))
}

pub fn build_gauss_newton_solver(
    system: &System<Unsolved>,
    config: SolverConfig,
) -> Result<impl Fn(&[f64], &[bool]) -> Result<SolverResult, String> + 'static, String> {
    let var_map = build_var_map(system);
    let num_vars = var_map.len();

    let position_node_map = build_position_node_map(system);
    let num_position_nodes = position_node_map.len();

    println!("System has {} free variables and {} position nodes", num_vars, num_position_nodes);

    // Clone system for the residual function (it needs to own it)
    let system_clone = System::new_unsolved(system.nodes.clone(), system.var_names.clone());

    // we precompute the residual function to avoid recomputing it for each solve
    let residual_fn = make_residual_fn(system_clone, var_map, num_vars, position_node_map)?;
    let config_clone = config.clone();

    // this function should run at 60 fps bascially.
    // might have some issues due to the fact that many variables will be masked out at runtime.
    Ok(
        move |initial_values: &[f64], solve_mask: &[bool]| -> Result<SolverResult, String> {
            let start = std::time::Instant::now();
            let result = inner_gauss_newton_solve(&residual_fn, initial_values, solve_mask, &config_clone)?;
            let duration = start.elapsed();
            println!("Gauss-Newton solve took: {:?}", duration);
            Ok(result)
        },
    )
}

fn inner_gauss_newton_solve(
    residual_fn: &impl Fn(&[Dual]) -> Vec<Dual>,
    initial_values: &[f64],
    solve_mask: &[bool],
    config: &SolverConfig,
) -> Result<SolverResult, String> {
    let start = std::time::Instant::now();
    
    if initial_values.len() != solve_mask.len() {
        return Err("solve mask length does not match variable count".to_string());
    }

    if initial_values.is_empty() {
        return Err("initial values are empty".to_string());
    }

    let mut x = initial_values.to_vec();
    let mut lam = config.lam_init;
    let mut steps = 0usize;

    let mut converged_flags = vec![false; x.len()];
    let mut best_loss = f64::MAX;
    let mut solver_converged = false;

    // Timing accumulators
    let mut total_residual_time = std::time::Duration::ZERO;
    let mut total_jacobian_time = std::time::Duration::ZERO;
    let mut total_matrix_time = std::time::Duration::ZERO;
    let mut total_linear_solve_time = std::time::Duration::ZERO;
    let mut total_trial_time = std::time::Duration::ZERO;

    // Matrix dimensions (captured on first iteration)
    let mut matrix_m = 0usize;
    let mut matrix_n = 0usize;

    while steps < config.max_steps {
        let inputs = dualize(&x);
        let residual_start = std::time::Instant::now();
        let residual = residual_fn(&inputs);
        total_residual_time += residual_start.elapsed();

        if residual.is_empty() {
            solver_converged = true;
            break;
        }

        let jacobian_start = std::time::Instant::now();
        let jacobian = dual::jacobian(&residual_fn, &inputs)?;
        total_jacobian_time += jacobian_start.elapsed();
        
        let m = residual.len();
        let n = x.len();
        
        // Capture matrix dimensions on first iteration
        if steps == 0 {
            matrix_m = m;
            matrix_n = n;
        }

        let matrix_start = std::time::Instant::now();
        let mut masked_data = Vec::with_capacity(m * n);
        for row in jacobian {
            for (col_idx, value) in row.into_iter().enumerate() {
                if solve_mask[col_idx] {
                    masked_data.push(value);
                } else {
                    masked_data.push(0.0);
                }
            }
        }

        let j_mat = DMatrix::from_row_slice(m, n, &masked_data);
        let r_vec = DVector::from_iterator(m, residual.iter().map(|d| d.value()));
        let jt = j_mat.transpose();
        let jtj = &jt * &j_mat;
        let jtr = &jt * &r_vec;
        let grad_norm = jtr.norm();
        total_matrix_time += matrix_start.elapsed();

        if grad_norm < config.grad_tol {
            solver_converged = true;
            break;
        }

        let mut lam_try = lam;
        let mut step_taken = false;
        let mut step_converged = false;

        for _ in 0..config.max_retries {
            let linear_solve_start = std::time::Instant::now();
            // Compute H = J^T*J + λI efficiently
            // Add damping to diagonal directly instead of creating identity matrix
            let mut h = jtj.clone();
            for i in 0..n {
                h[(i, i)] += lam_try;
            }

            let delta_opt = solve_linear_system(&h, &jtr);
            total_linear_solve_time += linear_solve_start.elapsed();

            if let Some(delta) = delta_opt {
                let mut x_trial = x.clone();
                for i in 0..n {
                    if solve_mask[i] {
                        x_trial[i] = wrap_angle(x[i] - delta[i]);
                    }
                }

                let trial_start = std::time::Instant::now();
                let residual_trial = {
                    let inputs_trial = dualize(&x_trial);
                    residual_fn(&inputs_trial)
                };
                let loss_trial = loss_from_residual(&residual_trial);
                total_trial_time += trial_start.elapsed();

                if loss_trial.is_finite() && loss_trial < best_loss {
                    x = x_trial;
                    best_loss = loss_trial;
                    lam = lam_try * config.lam_down;
                    step_taken = true;
                    step_converged = delta.norm() < config.step_tol;
                    if step_converged {
                        solver_converged = true;
                        for (i, &mask) in solve_mask.iter().enumerate() {
                            if mask {
                                converged_flags[i] = true;
                            }
                        }
                    }
                    break;
                }
            }

            lam_try *= config.lam_up;
        }

        if !step_taken {
            break;
        }

        if step_converged {
            break;
        }

        steps += 1;
    }

    if solver_converged {
        for (i, &mask) in solve_mask.iter().enumerate() {
            if mask {
                converged_flags[i] = true;
            }
        }
    }

    let converged_indices = converged_flags
        .iter()
        .enumerate()
        .filter_map(|(idx, &flag)| if flag { Some(idx) } else { None })
        .collect();

    let final_loss = {
        let inputs = dualize(&x);
        let residual = residual_fn(&inputs);
        loss_from_residual(&residual)
    };

    let duration = start.elapsed();
    let other_time = duration
        .saturating_sub(total_residual_time)
        .saturating_sub(total_jacobian_time)
        .saturating_sub(total_matrix_time)
        .saturating_sub(total_linear_solve_time)
        .saturating_sub(total_trial_time);
    
    // Check if we actually converged based on residual tolerance
    let converged = solver_converged && final_loss <= config.residual_tol;

    println!("\n=== Gauss-Newton Solve Breakdown ===");
    println!("Matrix size: {}x{} ({} residuals, {} variables)", matrix_m, matrix_n, matrix_m, matrix_n);
    println!("Total time: {:?} ({} steps, converged: {}, final_loss: {:.6e})", duration, steps, converged, final_loss);
    if !converged {
        println!("  WARNING: Solver did not converge! (residual_tol: {:.6e})", config.residual_tol);
    }
    println!("  Residual computation: {:?} ({:.1}%)", total_residual_time,
        if duration.as_nanos() > 0 { total_residual_time.as_nanos() as f64 / duration.as_nanos() as f64 * 100.0 } else { 0.0 });
    println!("  Jacobian computation: {:?} ({:.1}%)", total_jacobian_time,
        if duration.as_nanos() > 0 { total_jacobian_time.as_nanos() as f64 / duration.as_nanos() as f64 * 100.0 } else { 0.0 });
    println!("  Matrix operations: {:?} ({:.1}%)", total_matrix_time,
        if duration.as_nanos() > 0 { total_matrix_time.as_nanos() as f64 / duration.as_nanos() as f64 * 100.0 } else { 0.0 });
    println!("  Linear system solving: {:?} ({:.1}%)", total_linear_solve_time,
        if duration.as_nanos() > 0 { total_linear_solve_time.as_nanos() as f64 / duration.as_nanos() as f64 * 100.0 } else { 0.0 });
    println!("  Trial evaluation: {:?} ({:.1}%)", total_trial_time,
        if duration.as_nanos() > 0 { total_trial_time.as_nanos() as f64 / duration.as_nanos() as f64 * 100.0 } else { 0.0 });
    println!("  Other: {:?} ({:.1}%)", other_time,
        if duration.as_nanos() > 0 { other_time.as_nanos() as f64 / duration.as_nanos() as f64 * 100.0 } else { 0.0 });
    println!("=====================================\n");

    Ok(SolverResult {
        values: x,
        converged_indices,
        final_loss,
        converged,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{System, Node, OperationType, Value, NodeId, VarId};

    #[test]
    fn test_solve_simple_chain() {
        // Create a simple system:
        // origin (position) -> op1 (variable translation) -> op2 (constant translation) -> end (position)
        // origin -> op3 (fixed translation) -> end
        // The end position has two chains converging, forcing the variable to be solved
        // to make both chains meet at the same point
        
        let origin = (
            Node::Position {
                pose: (),
                previous: vec![],
            },
            Some("origin".to_string()),
        );

        let op1 = (
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [1.0, 0.0, 0.0],
                    dist: Value::Var(VarId(0)), // Variable to solve for
                },
                previous: NodeId(0),
            },
            Some("op1".to_string()),
        );

        let op2 = (
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [0.0, 1.0, 0.0],
                    dist: Value::Const(VarId(100), 0.5), // Constant
                },
                previous: NodeId(1),
            },
            Some("op2".to_string()),
        );

        // Fixed secondary operation to position the end node
        // This creates a target position: translate 1.5 in X, 0.5 in Y
        // We use a two-DOF translation to set both X and Y
        let op3 = (
            Node::Operation {
                op_type: OperationType::TwoDofTrans {
                    a: Value::Const(VarId(101), 1.5), // Fixed: 1.5 units in X
                    b: Value::Const(VarId(102), 0.5), // Fixed: 0.5 units in Y
                },
                previous: NodeId(0),
            },
            Some("op3".to_string()),
        );

        // End position node - two chains converge here:
        // 1. origin -> op1 (variable) -> op2 (0.5 in Y) -> end
        // 2. origin -> op3 (1.5 in X) -> end
        // The solver must find the variable value so both chains meet at the same point
        // Expected: variable = 1.5 (to match op3's X translation) since op2 only moves in Y
        let end = (
            Node::Position {
                pose: (),
                previous: vec![NodeId(2), NodeId(3)], // Chains from op2 and op3
            },
            Some("end".to_string()),
        );

        let system = System::new_unsolved(vec![origin, op1, op2, op3, end], HashMap::new());

        // Initial values: variable = 1.0, and position node variables (6 DOF per Position node)
        // We have 1 free variable + 2 Position nodes (origin, end) * 6 DOF = 13 total
        let num_vars = 1;
        let num_position_nodes = 2; // origin and end
        let num_position_vars = num_position_nodes * 6;
        let total_vars = num_vars + num_position_vars;

        let mut initial_values = vec![0.0; total_vars];
        initial_values[0] = 1.0; // Initial guess for variable

        // Solve mask: solve for the variable and all position node variables except origin (which is fixed)
        let mut solve_mask = vec![true; total_vars];
        // Fix origin position node (first position node, first 6 DOF after free vars)
        for i in 0..6 {
            solve_mask[num_vars + i] = false;
        }
        
        // Solve
        let solved_system = solve_system(&system, Some(&initial_values), Some(&solve_mask), None)
            .expect("solve_system failed");
        
        // Verify we got a solved system
        assert_eq!(solved_system.nodes.len(), 5);
        
        // Check that the origin position is identity (fixed)
        match &solved_system.nodes[0].0 {
            Node::Position { pose, .. } => {
                let log = pose.log();
                assert!(log[0].value().abs() < 1e-6, "origin x should be ~0");
                assert!(log[1].value().abs() < 1e-6, "origin y should be ~0");
                assert!(log[2].value().abs() < 1e-6, "origin z should be ~0");
            }
            _ => panic!("origin should be a Position node"),
        }
        
        // Check that op1 has the solved variable value
        match &solved_system.nodes[1].0 {
            Node::Operation { op_type, .. } => {
                match op_type {
                    OperationType::OneDofTrans { dist, .. } => {
                        match dist {
                            SolvedValue::Solved(_, v) => {
                                println!("Solved variable value: {}", v);
                                // The value should be close to 1.5 (to match op3's X translation)
                                // since op2 only moves in Y, the variable must match op3's X
                                assert!((v - 1.5).abs() < 0.0001, 
                                    "variable should be close to 1.5 to match op3, got {}", v);
                            }
                            SolvedValue::Const(_, _) => panic!("variable should be Solved, not Const"),
                            SolvedValue::Free(_, _) => panic!("variable should be Solved, not Free"),
                        }
                    }
                    _ => panic!("op1 should be OneDofTrans"),
                }
            }
            _ => panic!("op1 should be an Operation node"),
        }
        
        // Verify the end position is at the expected location (1.5, 0.5, 0)
        match &solved_system.nodes[4].0 {
            Node::Position { pose, .. } => {
                let log = pose.log();
                let x = log[0].value();
                let y = log[1].value();
                let z = log[2].value();
                println!("End position: ({}, {}, {})", x, y, z);
                // Should be at (1.5, 0.5, 0) - X from op3, Y from op2
                assert!((x - 1.5).abs() < 0.0001, "end x should be ~1.5, got {}", x);
                assert!((y - 0.5).abs() < 0.0001, "end y should be ~0.5, got {}", y);
                assert!(z.abs() < 0.0001, "end z should be ~0, got {}", z);
            }
            _ => panic!("end should be a Position node"),
        }
        
        println!("Test passed! System solved successfully with fixed secondary operation.");
    }

    #[test]
    fn test_solve_two_converging_chains() {
        // Create a system with two chains converging at a position node:
        // Chain 1: origin -> op1 (variable) -> end
        // Chain 2: origin -> op2 (constant) -> end
        // The solver should find the variable value that makes both chains meet at the same point
        
        let origin = (
            Node::Position {
                pose: (),
                previous: vec![],
            },
            Some("origin".to_string()),
        );

        let op1 = (
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [1.0, 0.0, 0.0],
                    dist: Value::Var(VarId(0)), // Variable to solve
                },
                previous: NodeId(0),
            },
            Some("op1".to_string()),
        );

        let op2 = (
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [1.0, 0.0, 0.0],
                    dist: Value::Const(VarId(200), 1.0), // Constant
                },
                previous: NodeId(0),
            },
            Some("op2".to_string()),
        );

        // End position where both chains converge
        let end = (
            Node::Position {
                pose: (),
                previous: vec![NodeId(1), NodeId(2)], // Both chains converge here
            },
            Some("end".to_string()),
        );

        let system = System::new_unsolved(vec![origin, op1, op2, end], HashMap::new());

        // We have 1 free variable + 2 Position nodes (origin, end) * 6 DOF = 13 total
        let num_vars = 1;
        let num_position_nodes = 2; // origin and end
        let num_position_vars = num_position_nodes * 6;
        let total_vars = num_vars + num_position_vars;

        let mut initial_values = vec![0.0; total_vars];
        initial_values[0] = 0.5; // Initial guess

        let mut solve_mask = vec![true; total_vars];
        // Fix origin position node
        for i in 0..6 {
            solve_mask[num_vars + i] = false;
        }
        
        let solved_system = solve_system(&system, Some(&initial_values), Some(&solve_mask), None)
            .expect("solve_system failed");
        
        // The solver should have found that the variable = 1.0 (to match the constant chain)
        match &solved_system.nodes[1].0 {
            Node::Operation { op_type, .. } => {
                match op_type {
                    OperationType::OneDofTrans { dist, .. } => {
                        match dist {
                            SolvedValue::Solved(_, v) => {
                                println!("Converging chains - solved variable: {}", v);
                                // Should be close to 1.0 (matching the constant chain)
                                assert!((v - 1.0).abs() < 0.0001, "variable should be close to 1.0, got {}", v);
                            }
                            _ => panic!("variable should be Solved"),
                        }
                    }
                    _ => panic!("op1 should be OneDofTrans"),
                }
            }
            _ => panic!("op1 should be an Operation node"),
        }
        
        println!("Test passed! Converging chains solved successfully.");
    }

    #[test]
    fn test_eval_op_rotations() {
        use std::f64::consts::PI;
        use crate::dual::Dual;
        
        // Create a var_map (empty since we'll use constants)
        let var_map = HashMap::new();
        
        // Create a dummy x vector (not used for constant values)
        let x: Vec<Dual> = vec![];
        
        // Test 1: OneDofRot - 90 degree rotation around Z-axis
        let rot_90_z = eval_op(
            &OperationType::OneDofRot {
                axis: [0.0, 0.0, 1.0], // Z-axis
                angle: Value::Const(VarId(300), PI / 2.0), // 90 degrees
            },
            &var_map,
            &x,
        );
        
        // Verify translation is zero (rotation only)
        assert!(
            rot_90_z.translation.x.value().abs() < 1e-10,
            "OneDofRot should have zero translation in x"
        );
        assert!(
            rot_90_z.translation.y.value().abs() < 1e-10,
            "OneDofRot should have zero translation in y"
        );
        assert!(
            rot_90_z.translation.z.value().abs() < 1e-10,
            "OneDofRot should have zero translation in z"
        );
        
        // Verify rotation: apply to unit vector [1, 0, 0] should give [0, 1, 0]
        let test_vec = [
            Dual::constant(1.0),
            Dual::constant(0.0),
            Dual::constant(0.0),
        ];
        let rotated = rot_90_z.rotation.rotate(&test_vec);
        assert!(
            rotated[0].value().abs() < 1e-6,
            "X component should be ~0 after 90° Z rotation, got {}",
            rotated[0].value()
        );
        assert!(
            (rotated[1].value() - 1.0).abs() < 1e-6,
            "Y component should be ~1.0 after 90° Z rotation, got {}",
            rotated[1].value()
        );
        assert!(
            rotated[2].value().abs() < 1e-6,
            "Z component should be ~0 after 90° Z rotation, got {}",
            rotated[2].value()
        );
        
        // Check rotation log - should be approximately [0, 0, π/2]
        let rot_log = rot_90_z.rotation.log();
        assert!(
            rot_log[0].value().abs() < 1e-6,
            "Rotation log x should be ~0, got {}",
            rot_log[0].value()
        );
        assert!(
            rot_log[1].value().abs() < 1e-6,
            "Rotation log y should be ~0, got {}",
            rot_log[1].value()
        );
        assert!(
            (rot_log[2].value() - PI / 2.0).abs() < 1e-5,
            "Rotation log z should be ~π/2, got {}",
            rot_log[2].value()
        );
        
        println!("✓ OneDofRot test passed: 90° rotation around Z-axis");
        
        // Test 2: OneDofRot - 180 degree rotation around X-axis
        let rot_180_x = eval_op(
            &OperationType::OneDofRot {
                axis: [1.0, 0.0, 0.0], // X-axis
                angle: Value::Const(VarId(301), PI), // 180 degrees
            },
            &var_map,
            &x,
        );
        
        // Apply to unit vector [0, 1, 0] should give [0, -1, 0]
        let test_vec2 = [
            Dual::constant(0.0),
            Dual::constant(1.0),
            Dual::constant(0.0),
        ];
        let rotated2 = rot_180_x.rotation.rotate(&test_vec2);
        assert!(
            rotated2[0].value().abs() < 1e-6,
            "X component should be ~0 after 180° X rotation"
        );
        assert!(
            (rotated2[1].value() + 1.0).abs() < 1e-6,
            "Y component should be ~-1.0 after 180° X rotation, got {}",
            rotated2[1].value()
        );
        assert!(
            rotated2[2].value().abs() < 1e-6,
            "Z component should be ~0 after 180° X rotation"
        );
        
        println!("✓ OneDofRot test passed: 180° rotation around X-axis");
        
        // Test 2b: OneDofRot - 45 degree rotation around Z-axis
        let rot_45_z = eval_op(
            &OperationType::OneDofRot {
                axis: [0.0, 0.0, 1.0], // Z-axis
                angle: Value::Const(VarId(302), PI / 4.0), // 45 degrees
            },
            &var_map,
            &x,
        );
        
        // Verify translation is zero (rotation only)
        assert!(
            rot_45_z.translation.x.value().abs() < 1e-10,
            "OneDofRot should have zero translation in x"
        );
        assert!(
            rot_45_z.translation.y.value().abs() < 1e-10,
            "OneDofRot should have zero translation in y"
        );
        assert!(
            rot_45_z.translation.z.value().abs() < 1e-10,
            "OneDofRot should have zero translation in z"
        );
        
        // Verify rotation: apply to unit vector [1, 0, 0] should give [cos(45°), sin(45°), 0] ≈ [0.707, 0.707, 0]
        let test_vec_45 = [
            Dual::constant(1.0),
            Dual::constant(0.0),
            Dual::constant(0.0),
        ];
        let rotated_45 = rot_45_z.rotation.rotate(&test_vec_45);
        let cos_45 = (PI / 4.0).cos();
        let sin_45 = (PI / 4.0).sin();
        assert!(
            (rotated_45[0].value() - cos_45).abs() < 1e-6,
            "X component should be ~cos(45°) ≈ 0.707 after 45° Z rotation, got {}",
            rotated_45[0].value()
        );
        assert!(
            (rotated_45[1].value() - sin_45).abs() < 1e-6,
            "Y component should be ~sin(45°) ≈ 0.707 after 45° Z rotation, got {}",
            rotated_45[1].value()
        );
        assert!(
            rotated_45[2].value().abs() < 1e-6,
            "Z component should be ~0 after 45° Z rotation, got {}",
            rotated_45[2].value()
        );
        
        // Check rotation log - should be approximately [0, 0, π/4]
        let rot_log_45 = rot_45_z.rotation.log();
        assert!(
            rot_log_45[0].value().abs() < 1e-6,
            "Rotation log x should be ~0, got {}",
            rot_log_45[0].value()
        );
        assert!(
            rot_log_45[1].value().abs() < 1e-6,
            "Rotation log y should be ~0, got {}",
            rot_log_45[1].value()
        );
        assert!(
            (rot_log_45[2].value() - PI / 4.0).abs() < 1e-5,
            "Rotation log z should be ~π/4, got {}",
            rot_log_45[2].value()
        );
        
        println!("✓ OneDofRot test passed: 45° rotation around Z-axis");
        
        // Test 3: TwoDofRot - rotation in XY plane
        let rot_xy = eval_op(
            &OperationType::TwoDofRot {
                a: Value::Const(VarId(303), PI / 4.0), // 45 degrees in first component
                b: Value::Const(VarId(304), PI / 4.0), // 45 degrees in second component
            },
            &var_map,
            &x,
        );
        
        // Verify it's a rotation (no translation)
        assert!(
            rot_xy.translation.x.value().abs() < 1e-10,
            "TwoDofRot should have zero translation"
        );
        
        // The rotation should be non-identity
        let rot_log_xy = rot_xy.rotation.log();
        let rot_magnitude = (rot_log_xy[0].value() * rot_log_xy[0].value()
            + rot_log_xy[1].value() * rot_log_xy[1].value()
            + rot_log_xy[2].value() * rot_log_xy[2].value()).sqrt();
        assert!(
            rot_magnitude > 0.1,
            "TwoDofRot should produce a non-zero rotation, magnitude: {}",
            rot_magnitude
        );
        
        println!("✓ TwoDofRot test passed: rotation in XY plane");
        
        // Test 4: ThreeDofRot - full 3D rotation
        let rot_3d = eval_op(
            &OperationType::ThreeDofRot {
                a: Value::Const(VarId(305), PI / 6.0), // 30 degrees
                b: Value::Const(VarId(306), PI / 4.0), // 45 degrees
                c: Value::Const(VarId(307), PI / 3.0), // 60 degrees
            },
            &var_map,
            &x,
        );
        
        // Verify it's a rotation (no translation)
        assert!(
            rot_3d.translation.x.value().abs() < 1e-10,
            "ThreeDofRot should have zero translation"
        );
        
        // The rotation should be non-identity
        let rot_log_3d = rot_3d.rotation.log();
        let rot_magnitude_3d = (rot_log_3d[0].value() * rot_log_3d[0].value()
            + rot_log_3d[1].value() * rot_log_3d[1].value()
            + rot_log_3d[2].value() * rot_log_3d[2].value()).sqrt();
        assert!(
            rot_magnitude_3d > 0.1,
            "ThreeDofRot should produce a non-zero rotation, magnitude: {}",
            rot_magnitude_3d
        );
        
        // Verify quaternion is normalized (unit quaternion)
        let q = &rot_3d.rotation;
        let q_norm_sq = q.w.value() * q.w.value()
            + q.x.value() * q.x.value()
            + q.y.value() * q.y.value()
            + q.z.value() * q.z.value();
        assert!(
            (q_norm_sq - 1.0).abs() < 1e-6,
            "Quaternion should be normalized, norm² = {}",
            q_norm_sq
        );
        
        println!("✓ ThreeDofRot test passed: full 3D rotation");
        
        // Test 5: OneDofRot with zero angle should give identity
        let rot_zero = eval_op(
            &OperationType::OneDofRot {
                axis: [1.0, 0.0, 0.0],
                angle: Value::Const(VarId(308), 0.0),
            },
            &var_map,
            &x,
        );
        
        let rot_log_zero = rot_zero.rotation.log();
        let rot_magnitude_zero = (rot_log_zero[0].value() * rot_log_zero[0].value()
            + rot_log_zero[1].value() * rot_log_zero[1].value()
            + rot_log_zero[2].value() * rot_log_zero[2].value()).sqrt();
        assert!(
            rot_magnitude_zero < 1e-6,
            "Zero rotation should produce identity, magnitude: {}",
            rot_magnitude_zero
        );
        
        println!("✓ Zero rotation test passed: produces identity");
        
        // Test 6: OneDofRot with normalized axis - verify axis normalization works
        // Use a non-normalized axis [2, 0, 0] which should be normalized to [1, 0, 0]
        let rot_normalized = eval_op(
            &OperationType::OneDofRot {
                axis: [2.0, 0.0, 0.0], // Non-normalized, should be normalized internally
                angle: Value::Const(VarId(309), PI / 2.0), // 90 degrees
            },
            &var_map,
            &x,
        );
        
        // Should produce same result as normalized axis [1, 0, 0]
        let rot_normalized_expected = eval_op(
            &OperationType::OneDofRot {
                axis: [1.0, 0.0, 0.0],
                angle: Value::Const(VarId(310), PI / 2.0),
            },
            &var_map,
            &x,
        );
        
        // Compare rotation logs
        let log1 = rot_normalized.rotation.log();
        let log2 = rot_normalized_expected.rotation.log();
        for i in 0..3 {
            assert!(
                (log1[i].value() - log2[i].value()).abs() < 1e-6,
                "Normalized and non-normalized axes should produce same rotation, component {}: {} vs {}",
                i,
                log1[i].value(),
                log2[i].value()
            );
        }
        
        println!("✓ Axis normalization test passed: non-normalized axis is correctly normalized");
        
        println!("\nAll eval_op() rotation tests passed! ✓");
    }
}
