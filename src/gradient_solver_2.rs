use crate::dual::{self, Dual};
use crate::quaternion::Quaternion;
use crate::rigid_transform::{RigidTransform, mean_rigid_transform, error_between};
use crate::translation::Translation as DualTranslation;
use nalgebra::linalg::LU;
use nalgebra::{DMatrix, DVector};
use serde::Serialize;

// around an axis
#[derive(Serialize, Clone)]
pub struct OneDofRotOp {
    x: f64,
    y: f64,
    z: f64,
    value_index: Option<usize>,
    const_mag: Option<f64>,
}

#[derive(Serialize, Clone)]
pub struct TwoDofRotOp {
    value_index: Option<(usize, usize)>,
    const_mag: Option<(f64, f64)>,
}

#[derive(Serialize, Clone)]
pub struct ThreeDofRotOp {
    value_index: Option<(usize, usize, usize)>,
    const_mag: Option<(f64, f64, f64)>,
}

// along an axis
#[derive(Serialize, Clone)]
pub struct OneDofTransOp {
    x: f64,
    y: f64,
    z: f64,
    value_index: Option<usize>,
    const_mag: Option<f64>,
}

// along a given rotated plane (xyz defines the rotation)
#[derive(Serialize, Clone)]
pub struct TwoDofTransOp {
    value_index: Option<(usize, usize)>,
    const_mag: Option<(f64, f64)>,
}

// removing the rotation for this one
#[derive(Serialize, Clone)]
pub struct ThreeDofTransOp {
    value_index: Option<(usize, usize, usize)>,
    const_mag: Option<(f64, f64, f64)>,
}

#[derive(Serialize, Clone)]
pub enum SolveOp {
    OneDofRotOp(OneDofRotOp),
    TwoDofRotOp(TwoDofRotOp),
    ThreeDofRotOp(ThreeDofRotOp),
    OneDofTransOp(OneDofTransOp),
    TwoDofTransOp(TwoDofTransOp),
    ThreeDofTransOp(ThreeDofTransOp),
}

#[derive(Clone)]
pub struct OperationChain {
    prev: usize, // nodeID
    op: Vec<SolveOp>,
}

#[derive(Clone)]
pub struct Node {
    id: usize,
    previous: Vec<OperationChain>,
}

type OperationStore = Vec<SolveOp>;
type OperationChainStore = Vec<OperationChain>;
type NodeStore = Vec<Node>;

pub enum StackItem {
    SolveOp(usize),
    OperationChain(usize),
    Node(usize),
}

pub struct Model {
    vars: usize,
    operations: OperationStore,
    pub operation_chains: OperationChainStore,
    nodes: NodeStore,
}

impl Model {
    pub fn new() -> Self {
        let origin_node = Node {
            id: 0,
            previous: vec![],
        };
        let nodes = vec![origin_node.clone()];
        Self {
            vars: 0,
            operations: vec![],
            operation_chains: vec![],
            nodes,
        }
    }

    fn next_var_id(&mut self) -> usize {
        self.vars += 1;
        self.vars
    }

    fn next_node_id(&mut self) -> usize {
        self.nodes.len()
    }

    // Operation builders
    pub fn one_dof_rot(&mut self, x: f64, y: f64, z: f64, value: Option<f64>) -> usize {
        let (value_index, const_mag) = if let Some(val) = value {
            (None, Some(val))
        } else {
            let idx = self.next_var_id() - 1;
            (Some(idx), None)
        };
        let op = SolveOp::OneDofRotOp(OneDofRotOp { x, y, z, value_index, const_mag });
        self.operations.push(op);
        self.operations.len() - 1
    }

    pub fn two_dof_rot(&mut self, value: Option<(f64, f64)>) -> usize {
        let (value_index, const_mag) = if let Some(val) = value {
            (None, Some(val))
        } else {
            let idx1 = self.next_var_id() - 1;
            let idx2 = self.next_var_id() - 1;
            (Some((idx1, idx2)), None)
        };
        let op = SolveOp::TwoDofRotOp(TwoDofRotOp { value_index, const_mag });
        self.operations.push(op);
        self.operations.len() - 1
    }

    pub fn three_dof_rot(&mut self, value: Option<(f64, f64, f64)>) -> usize {
        let (value_index, const_mag) = if let Some(val) = value {
            (None, Some(val))
        } else {
            let idx1 = self.next_var_id() - 1;
            let idx2 = self.next_var_id() - 1;
            let idx3 = self.next_var_id() - 1;
            (Some((idx1, idx2, idx3)), None)
        };
        let op = SolveOp::ThreeDofRotOp(ThreeDofRotOp { value_index, const_mag });
        self.operations.push(op);
        self.operations.len() - 1
    }

    pub fn one_dof_trans(&mut self, x: f64, y: f64, z: f64, value: Option<f64>) -> usize {
        let (value_index, const_mag) = if let Some(val) = value {
            (None, Some(val))
        } else {
            let idx = self.next_var_id() - 1;
            (Some(idx), None)
        };
        let op = SolveOp::OneDofTransOp(OneDofTransOp { x, y, z, value_index, const_mag });
        self.operations.push(op);
        self.operations.len() - 1
    }

    pub fn two_dof_trans(&mut self, value: Option<(f64, f64)>) -> usize {
        let (value_index, const_mag) = if let Some(val) = value {
            (None, Some(val))
        } else {
            let idx1 = self.next_var_id() - 1;
            let idx2 = self.next_var_id() - 1;
            (Some((idx1, idx2)), None)
        };
        let op = SolveOp::TwoDofTransOp(TwoDofTransOp { value_index, const_mag });
        self.operations.push(op);
        self.operations.len() - 1
    }

    pub fn three_dof_trans(&mut self, value: Option<(f64, f64, f64)>) -> usize {
        let (value_index, const_mag) = if let Some(val) = value {
            (None, Some(val))
        } else {
            let idx1 = self.next_var_id() - 1;
            let idx2 = self.next_var_id() - 1;
            let idx3 = self.next_var_id() - 1;
            (Some((idx1, idx2, idx3)), None)
        };
        let op = SolveOp::ThreeDofTransOp(ThreeDofTransOp { value_index, const_mag });
        self.operations.push(op);
        self.operations.len() - 1
    }

    pub fn collapse(&mut self, e1: StackItem, e2: StackItem) -> StackItem {
        match (e1, e2) {
            (StackItem::OperationChain(chain1_idx), StackItem::OperationChain(chain2_idx)) => {
                let chain1 = self.operation_chains[chain1_idx].clone();
                let chain2 = self.operation_chains[chain2_idx].clone();
                let node = Node {
                    id: self.next_node_id(),
                    previous: vec![chain1, chain2],
                };
                let node_idx = self.nodes.len();
                self.nodes.push(node);
                StackItem::Node(node_idx)
            }
            (StackItem::Node(node_idx), StackItem::OperationChain(chain_idx))
            | (StackItem::OperationChain(chain_idx), StackItem::Node(node_idx)) => {
                let chain = self.operation_chains[chain_idx].clone();
                let mut node = self.nodes[node_idx].clone();
                node.previous.push(chain);
                self.nodes[node_idx] = node.clone();
                StackItem::Node(node_idx)
            }
            _ => {
                panic!("Invalid stack combination for collapse");
            }
        }
    }

    pub fn tie(&mut self, op_item: StackItem, node_item: StackItem) -> StackItem {
        match (op_item, node_item) {
            (StackItem::SolveOp(op_idx), StackItem::Node(node_idx))
            | (StackItem::Node(node_idx), StackItem::SolveOp(op_idx)) => {
                let op = self.operations[op_idx].clone();
                let mut node = self.nodes[node_idx].clone();
                let op_chain = OperationChain {
                    prev: node.id,
                    op: vec![op],
                };
                let chain_idx = self.operation_chains.len();
                self.operation_chains.push(op_chain);
                node.previous.push(self.operation_chains[chain_idx].clone());
                self.nodes[node_idx] = node.clone();
                StackItem::Node(node_idx)
            }
            _ => {
                panic!("Invalid stack combination for tie: expected SolveOp and Node");
            }
        }
    }

    pub fn compose(&mut self, chain_item: StackItem, op_item: StackItem) -> StackItem {
        match (chain_item, op_item) {
            (StackItem::OperationChain(chain_idx), StackItem::SolveOp(op_idx)) => {
                let op = self.operations[op_idx].clone();
                let mut chain = self.operation_chains[chain_idx].clone();
                chain.op.push(op);
                self.operation_chains[chain_idx] = chain;
                StackItem::OperationChain(chain_idx)
            }
            _ => {
                panic!("Invalid stack combination for compose: expected OperationChain and SolveOp");
            }
        }
    }

    pub fn solve(&mut self) -> Result<SolverState, String> {
        // Input vector: [variable_values (vars), node_positions (nodes * 6)]
        // Node positions are stored as [tx, ty, tz, rx, ry, rz] for each node
        let num_nodes = self.nodes.len();
        let num_node_vars = num_nodes * 6;
        let total_vars = self.vars + num_node_vars;
        
        // Initialize: variables start at 0, node positions start at identity (all zeros in log space)
        let initial_values = vec![0.0; total_vars];
        // All variables and node positions are solvable
        let solve_mask = vec![true; total_vars];
        let config = SolverConfig::default();
        
        gauss_newton_solve(&self.nodes, self.vars, &initial_values, &solve_mask, &config)
    }
}

// ================================

fn get_value(idx: Option<usize>, const_val: Option<f64>, x: &[Dual]) -> Dual {
    idx.map(|i| x[i]).or_else(|| const_val.map(Dual::constant)).unwrap_or(Dual::constant(0.0))
}

fn get_values_2(idx: Option<(usize, usize)>, const_val: Option<(f64, f64)>, x: &[Dual]) -> (Dual, Dual) {
    idx.map(|(i, j)| (x[i], x[j]))
        .or_else(|| const_val.map(|(a, b)| (Dual::constant(a), Dual::constant(b))))
        .unwrap_or((Dual::constant(0.0), Dual::constant(0.0)))
}

fn get_values_3(idx: Option<(usize, usize, usize)>, const_val: Option<(f64, f64, f64)>, x: &[Dual]) -> (Dual, Dual, Dual) {
    idx.map(|(i, j, k)| (x[i], x[j], x[k]))
        .or_else(|| const_val.map(|(a, b, c)| (Dual::constant(a), Dual::constant(b), Dual::constant(c))))
        .unwrap_or((Dual::constant(0.0), Dual::constant(0.0), Dual::constant(0.0)))
}

fn normalize(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let n = (x * x + y * y + z * z).sqrt();
    if n < 1e-10 { (1.0, 0.0, 0.0) } else { (x / n, y / n, z / n) }
}

fn eval_op(op: &SolveOp, x: &[Dual]) -> RigidTransform {
    match op {
        SolveOp::OneDofRotOp(r) => {
            let mag = get_value(r.value_index, r.const_mag, x);
            let (nx, ny, nz) = normalize(r.x, r.y, r.z);
            RigidTransform::from_rotation(Quaternion::exp(&[
                Dual::constant(nx) * mag, Dual::constant(ny) * mag, Dual::constant(nz) * mag
            ]))
        }
        SolveOp::TwoDofRotOp(r) => {
            let (v1, v2) = get_values_2(r.value_index, r.const_mag, x);
            RigidTransform::from_rotation(Quaternion::exp(&[v1, v2, Dual::constant(0.0)]))
        }
        SolveOp::ThreeDofRotOp(r) => {
            let (v1, v2, v3) = get_values_3(r.value_index, r.const_mag, x);
            RigidTransform::from_rotation(Quaternion::exp(&[v1, v2, v3]))
        }
        SolveOp::OneDofTransOp(t) => {
            let mag = get_value(t.value_index, t.const_mag, x);
            let (nx, ny, nz) = normalize(t.x, t.y, t.z);
            RigidTransform::from_translation(DualTranslation::new(
                Dual::constant(nx) * mag, Dual::constant(ny) * mag, Dual::constant(nz) * mag
            ))
        }
        SolveOp::TwoDofTransOp(t) => {
            let (v1, v2) = get_values_2(t.value_index, t.const_mag, x);
            RigidTransform::from_translation(DualTranslation::new(v1, v2, Dual::constant(0.0)))
        }
        SolveOp::ThreeDofTransOp(t) => {
            let (v1, v2, v3) = get_values_3(t.value_index, t.const_mag, x);
            RigidTransform::from_translation(DualTranslation::new(v1, v2, v3))
        }
    }
}

fn get_node_position(node_idx: usize, num_vars: usize, x: &[Dual]) -> RigidTransform {
    let offset = num_vars + node_idx * 6;
    let translation = DualTranslation::new(x[offset], x[offset + 1], x[offset + 2]);
    let rotation = Quaternion::exp(&[x[offset + 3], x[offset + 4], x[offset + 5]]);
    RigidTransform::new(rotation, translation)
}

fn forward_pass(chain: &OperationChain, num_vars: usize, x: &[Dual]) -> RigidTransform {
    let start_pos = get_node_position(chain.prev, num_vars, x);
    chain.op.iter().fold(start_pos, |acc, op| {
        acc.compose(&eval_op(op, x))
    })
}

fn make_residual_fn(node_store: &NodeStore, num_vars: usize) -> impl Fn(&[Dual]) -> Vec<Dual> + '_ {
    let node_store = node_store.clone();
    move |x: &[Dual]| -> Vec<Dual> {
        node_store.iter()
            .enumerate()
            .flat_map(|(node_idx, node)| {
                // Get the node's own position
                let node_pos = get_node_position(node_idx, num_vars, x);
                
                // Compute transforms from all chains converging to this node
                let mut transforms: Vec<RigidTransform> = node.previous.iter()
                    .map(|chain| forward_pass(chain, num_vars, x))
                    .collect();
                
                // Add the node's own position to the transforms list
                transforms.push(node_pos);
                
                if transforms.is_empty() {
                    return vec![];
                }
                let mean_transform = mean_rigid_transform(&transforms);
                transforms.into_iter()
                    .flat_map(|transform| error_between(&transform, &mean_transform))
                    .collect::<Vec<Dual>>()
            })
            .collect()
    }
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

#[derive(Clone)]
pub struct SolverState {
    pub values: Vec<f64>,
    pub converged_indices: Vec<usize>,
    pub final_loss: f64,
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
    LU::new(matrix.clone()).solve(rhs)
}

pub fn gauss_newton_solve(
    node_store: &NodeStore,
    num_vars: usize,
    initial_values: &[f64],
    solve_mask: &[bool],
    config: &SolverConfig,
) -> Result<SolverState, String> {
    if initial_values.len() != solve_mask.len() {
        return Err("solve mask length does not match variable count".to_string());
    }

    if initial_values.is_empty() {
        return Ok(SolverState {
            values: Vec::new(),
            converged_indices: Vec::new(),
            final_loss: 0.0,
        });
    }

    let residual_fn = make_residual_fn(node_store, num_vars);
    let mut x = initial_values.to_vec();
    let mut lam = config.lam_init;
    let mut steps = 0usize;

    let mut converged_flags = vec![false; x.len()];
    let mut best_loss = f64::MAX;
    let mut solver_converged = false;

    while steps < config.max_steps {
        let inputs = dualize(&x);
        let residual = residual_fn(&inputs);

        if residual.is_empty() {
            solver_converged = true;
            break;
        }

        let jacobian = dual::jacobian(&residual_fn, &inputs);
        let m = residual.len();
        let n = x.len();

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

        if grad_norm < config.grad_tol {
            solver_converged = true;
            break;
        }

        let mut lam_try = lam;
        let mut step_taken = false;
        let mut step_converged = false;

        for _ in 0..config.max_retries {
            let mut h = jtj.clone();
            h += DMatrix::identity(n, n) * lam_try;

            if let Some(delta) = solve_linear_system(&h, &jtr) {
                let mut x_trial = x.clone();
                for i in 0..n {
                    if solve_mask[i] {
                        x_trial[i] = wrap_angle(x[i] - delta[i]);
                    }
                }

                let residual_trial = {
                    let inputs_trial = dualize(&x_trial);
                    residual_fn(&inputs_trial)
                };
                let loss_trial = loss_from_residual(&residual_trial);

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

    Ok(SolverState {
        values: x,
        converged_indices,
        final_loss,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_model_builder_api() {
        // Create a simple model with two branches converging at a point
        // Branch 1: fixed translation (1.0, 0.0, 0.0)
        // Branch 2: variable translation in x direction
        // Goal: find variable value that makes both branches reach the same point

        let mut model = Model::new();

        // Origin node is at index 0
        let origin_node_idx = 0;

        // Branch 1: fixed translation
        let op1_idx = model.one_dof_trans(1.0, 0.0, 0.0, Some(1.0));
        let _node1 = model.tie(StackItem::SolveOp(op1_idx), StackItem::Node(origin_node_idx));
        // The chain was just created, so its index is the last one
        let chain1_idx = model.operation_chains.len() - 1;

        // Branch 2: variable translation
        let op2_idx = model.one_dof_trans(1.0, 0.0, 0.0, None);
        let _node2 = model.tie(StackItem::SolveOp(op2_idx), StackItem::Node(origin_node_idx));
        // The chain was just created, so its index is the last one
        let chain2_idx = model.operation_chains.len() - 1;

        // Collapse the two chains into a single node
        let _final_node = model.collapse(StackItem::OperationChain(chain1_idx), StackItem::OperationChain(chain2_idx));

        // Solve the model
        let result = model.solve();

        match result {
            Ok(state) => {
                println!("Model solver converged!");
                println!("Solution: x = {}", state.values[0]);
                println!("Final loss: {}", state.final_loss);
                println!("Converged indices: {:?}", state.converged_indices);

                // Verify: the variable should be close to 1.0 (matching the fixed translation)
                let expected = 1.0;
                let tolerance = 1e-5;
                assert!(
                    (state.values[0] - expected).abs() < tolerance,
                    "Expected x ≈ {}, got {}",
                    expected,
                    state.values[0]
                );

                // Verify final loss is small
                assert!(
                    state.final_loss < 1e-6,
                    "Final loss {} should be < 1e-6",
                    state.final_loss
                );
            }
            Err(e) => {
                panic!("Solver failed: {}", e);
            }
        }
    }

    #[test]
    fn test_simple_two_branch_solve() {
        // Create a simple model:
        // - Node 0: origin (identity transform)
        // - Node 1: target point
        //   - Chain 1: fixed translation (1.0, 0.0, 0.0) from node 0
        //   - Chain 2: variable translation (x, 0.0, 0.0) from node 0
        // Goal: find x such that both chains reach the same point

        let mut node_store = NodeStore::new();

        // Node 0: origin
        node_store.push(Node {
            id: 0,
            previous: vec![],
        });

        // Node 1: target (will be solved)
        let fixed_chain = OperationChain {
            prev: 0,
            op: vec![SolveOp::OneDofTransOp(OneDofTransOp {
                x: 1.0,
                y: 0.0,
                z: 0.0,
                value_index: None,
                const_mag: Some(1.0), // Fixed translation of 1.0 in x
            })],
        };

        let variable_chain = OperationChain {
            prev: 0,
            op: vec![SolveOp::OneDofTransOp(OneDofTransOp {
                x: 1.0,
                y: 0.0,
                z: 0.0,
                value_index: Some(0), // Variable at index 0
                const_mag: None,
            })],
        };

        node_store.push(Node {
            id: 1,
            previous: vec![fixed_chain, variable_chain],
        });

        // Input vector: [variable (1), node0_pos (6), node1_pos (6)]
        // All start at 0 (identity in log space for nodes)
        let num_vars = 1;
        let initial_values = vec![0.0; num_vars + node_store.len() * 6];
        let solve_mask = vec![true; initial_values.len()]; // Solve everything
        let config = SolverConfig::default();

        let result = gauss_newton_solve(&node_store, num_vars, &initial_values, &solve_mask, &config);

        match result {
            Ok(state) => {
                println!("Solver converged!");
                println!("Solution: x = {}", state.values[0]);
                println!("Final loss: {}", state.final_loss);
                println!("Converged indices: {:?}", state.converged_indices);

                // Verify: the variable should be close to 1.0 (matching the fixed translation)
                let expected = 1.0;
                let tolerance = 1e-5;
                assert!(
                    (state.values[0] - expected).abs() < tolerance,
                    "Expected x ≈ {}, got {}",
                    expected,
                    state.values[0]
                );

                // Verify final loss is small
                assert!(
                    state.final_loss < config.residual_tol,
                    "Final loss {} should be < {}",
                    state.final_loss,
                    config.residual_tol
                );
            }
            Err(e) => {
                panic!("Solver failed: {}", e);
            }
        }
    }

    #[test]
    fn test_two_branch_with_rotation() {
        // More complex: two branches with rotation
        // - Chain 1: fixed translation (1.0, 0.0, 0.0)
        // - Chain 2: rotation by variable angle, then translation (1.0, 0.0, 0.0)
        // Goal: find rotation angle that makes both reach the same point

        let mut node_store = NodeStore::new();

        // Node 0: origin
        node_store.push(Node {
            id: 0,
            previous: vec![],
        });

        // Node 1: target
        let fixed_chain = OperationChain {
            prev: 0,
            op: vec![SolveOp::OneDofTransOp(OneDofTransOp {
                x: 1.0,
                y: 0.0,
                z: 0.0,
                value_index: None,
                const_mag: Some(1.0),
            })],
        };

        let variable_chain = OperationChain {
            prev: 0,
            op: vec![
                SolveOp::OneDofRotOp(OneDofRotOp {
                    x: 0.0,
                    y: 0.0,
                    z: 1.0, // Rotate around z-axis
                    value_index: Some(0), // Variable rotation angle
                    const_mag: None,
                }),
                SolveOp::OneDofTransOp(OneDofTransOp {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                    value_index: None,
                    const_mag: Some(1.0), // Fixed translation
                }),
            ],
        };

        node_store.push(Node {
            id: 1,
            previous: vec![fixed_chain, variable_chain],
        });

        // Input vector: [variable (1), node0_pos (6), node1_pos (6)]
        // Variable starts at 1.0, node positions start at 0 (identity in log space)
        let num_vars = 1;
        let mut initial_values = vec![0.0; num_vars + node_store.len() * 6];
        initial_values[0] = 1.0; // Initial rotation angle
        let solve_mask = vec![true; initial_values.len()]; // Solve everything
        let config = SolverConfig::default();

        let result = gauss_newton_solve(&node_store, num_vars, &initial_values, &solve_mask, &config);

        match result {
            Ok(state) => {
                println!("Rotation solver converged!");
                println!("Solution: angle = {} radians", state.values[0]);
                println!("Final loss: {}", state.final_loss);

                // For this case, angle should be 0 (or 2π) to match the fixed translation
                let angle = state.values[0];
                let wrapped = wrap_angle(angle);
                assert!(
                    wrapped.abs() < 0.1,
                    "Expected angle ≈ 0, got {} (wrapped: {})",
                    angle,
                    wrapped
                );
            }
            Err(e) => {
                panic!("Solver failed: {}", e);
            }
        }
    }
} 