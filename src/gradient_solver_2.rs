use crate::dual::{self, Dual};
use crate::quaternion::Quaternion;
use crate::rigid_transform::{RigidTransform, error_between, mean_rigid_transform};
use crate::translation::Translation as DualTranslation;
use nalgebra::linalg::LU;
use nalgebra::{DMatrix, DVector};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

#[derive(Clone)]
pub enum ValueEntry {
    ActualValue(f64),
    VariableValue(usize),
}

// around an axis
#[derive(Clone)]
pub struct OneDofRotOp {
    x: f64,
    y: f64,
    z: f64,
    value: ValueEntry,
}

#[derive(Clone)]
pub struct TwoDofRotOp {
    value: (ValueEntry, ValueEntry),
}

#[derive(Clone)]
pub struct ThreeDofRotOp {
    value: (ValueEntry, ValueEntry, ValueEntry),
}

// along an axis
#[derive(Clone)]
pub struct OneDofTransOp {
    x: f64,
    y: f64,
    z: f64,
    value: ValueEntry,
}

// along a given rotated plane (xyz defines the rotation)
#[derive(Clone)]
pub struct TwoDofTransOp {
    value: (ValueEntry, ValueEntry),
}

// removing the rotation for this one
#[derive(Clone)]
pub struct ThreeDofTransOp {
    value: (ValueEntry, ValueEntry, ValueEntry),
}

#[derive(Clone)]
pub enum SolveOp {
    OneDofRotOp(OneDofRotOp),
    TwoDofRotOp(TwoDofRotOp),
    ThreeDofRotOp(ThreeDofRotOp),
    OneDofTransOp(OneDofTransOp),
    TwoDofTransOp(TwoDofTransOp),
    ThreeDofTransOp(ThreeDofTransOp),
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct OperationId(usize);

impl From<usize> for OperationId {
    fn from(value: usize) -> Self {
        OperationId(value)
    }
}

impl OperationId {
    pub fn index(&self) -> usize {
        self.0
    }
}

#[derive(Clone)]
pub struct Operation {
    id: OperationId,
    prev_node_id: Option<NodeId>, // TODO: should replace this with an either monad
    prev_operation_id: Option<OperationId>,
    current_op: SolveOp,
    program_index: usize,
}

#[derive(Clone)]
struct OperationChainCache {
    start_node: NodeId,
    operations: Vec<OperationId>,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct NodeId(usize);

impl From<usize> for NodeId {
    fn from(value: usize) -> Self {
        NodeId(value)
    }
}

impl NodeId {
    pub fn index(&self) -> usize {
        self.0
    }
}

#[derive(Clone)]
pub struct Node {
    id: NodeId,
    previous: Vec<OperationId>,
}

type OperationStore = Vec<Operation>;
type NodeStore = Vec<Node>;

#[derive(Debug)]
pub enum StackItem {
    SolveOp(usize),
    OperationChain(usize),
    Node(usize),
}

#[derive(Clone)]
pub struct Model {
    operations: OperationStore,
    nodes: NodeStore,
}

impl Model {
    pub fn new() -> Self {
        let origin_node = Node {
            id: NodeId(0),
            previous: vec![],
        };
        let nodes = vec![origin_node];
        Self {
            operations: vec![],
            nodes,
        }
    }

    pub fn get_node_ids(&self) -> Vec<NodeId> {
        self.nodes.iter().map(|node| node.id).collect()
    }

    pub fn get_operation_ids(&self) -> Vec<OperationId> {
        self.operations.iter().map(|op| op.id).collect()
    }

    fn next_node_id(&mut self) -> NodeId {
        NodeId(self.nodes.len())
    }

    fn next_operation_id(&mut self) -> OperationId {
        OperationId(self.operations.len())
    }

    // Helper functions to access elements by ID
    pub fn get_operation(&self, op_id: OperationId) -> &Operation {
        &self.operations[op_id.0]
    }

    pub fn get_node(&self, node_id: NodeId) -> &Node {
        &self.nodes[node_id.0]
    }

    // Operation builders
    pub fn one_dof_rot(&mut self, x: f64, y: f64, z: f64, value: ValueEntry, program_index: usize) -> usize {
        let op = Operation {
            id: self.next_operation_id(),
            prev_node_id: None,
            prev_operation_id: None,
            current_op: SolveOp::OneDofRotOp(OneDofRotOp { x, y, z, value }),
            program_index,
        };
        self.operations.push(op);
        self.operations.len() - 1
    }

    pub fn two_dof_rot(&mut self, value: (ValueEntry, ValueEntry), program_index: usize) -> usize {
        let op = Operation {
            id: self.next_operation_id(),
            prev_node_id: None,
            prev_operation_id: None,
            current_op: SolveOp::TwoDofRotOp(TwoDofRotOp { value }),
            program_index,
        };
        self.operations.push(op);
        self.operations.len() - 1
    }

    pub fn three_dof_rot(&mut self, value: (ValueEntry, ValueEntry, ValueEntry), program_index: usize) -> usize {
        let op = Operation {
            id: self.next_operation_id(),
            prev_node_id: None,
            prev_operation_id: None,
            current_op: SolveOp::ThreeDofRotOp(ThreeDofRotOp { value }),
            program_index,
        };
        self.operations.push(op);
        self.operations.len() - 1
    }

    pub fn one_dof_trans(&mut self, x: f64, y: f64, z: f64, value: ValueEntry, program_index: usize) -> usize {
        let op = Operation {
            id: self.next_operation_id(),
            prev_node_id: None,
            prev_operation_id: None,
            current_op: SolveOp::OneDofTransOp(OneDofTransOp { x, y, z, value }),
            program_index,
        };
        self.operations.push(op);
        self.operations.len() - 1
    }

    pub fn two_dof_trans(&mut self, value: (ValueEntry, ValueEntry), program_index: usize) -> usize {
        let op = Operation {
            id: self.next_operation_id(),
            prev_node_id: None,
            prev_operation_id: None,
            current_op: SolveOp::TwoDofTransOp(TwoDofTransOp { value }),
            program_index,
        };
        self.operations.push(op);
        self.operations.len() - 1
    }

    pub fn three_dof_trans(&mut self, value: (ValueEntry, ValueEntry, ValueEntry), program_index: usize) -> usize {
        let op = Operation {
            id: self.next_operation_id(),
            prev_node_id: None,
            prev_operation_id: None,
            current_op: SolveOp::ThreeDofTransOp(ThreeDofTransOp { value }),
            program_index,
        };
        self.operations.push(op);
        self.operations.len() - 1
    }

    // Collapse two chains into a new node
    pub fn collapse_ops(&mut self, op_id1: OperationId, op_id2: OperationId) -> NodeId {
        let node_id = self.next_node_id();
        let node = Node {
            id: node_id,
            previous: vec![op_id1, op_id2],
        };
        self.nodes.push(node);
        node_id
    }

    // Collapse a chain into an existing node (adds chain to node's previous chains)
    pub fn collapse_op_into_node(&mut self, op_id: OperationId, node_id: NodeId) -> NodeId {
        self.nodes[node_id.0].previous.push(op_id);
        node_id
    }

    pub fn tie_operation_to_node(
        &mut self,
        op_id: OperationId,
        node_id: NodeId,
    ) -> Result<OperationId, String> {
        let op = self
            .operations
            .get_mut(op_id.0)
            .ok_or_else(|| format!("Operation {} not found", op_id.index()))?;

        match (op.prev_node_id, op.prev_operation_id) {
            (None, None) => {
                op.prev_node_id = Some(node_id);
                Ok(op_id)
            }
            _ => Err(format!(
                "Operation {} already has a previous node or operation",
                op_id.index()
            )),
        }
    }

    pub fn compose(
        &mut self,
        op_id1: OperationId,
        op_id2: OperationId,
    ) -> Result<OperationId, String> {
        let op = self
            .operations
            .get_mut(op_id1.0)
            .ok_or_else(|| format!("Operation {} not found", op_id1.index()))?;
        match (op.prev_node_id, op.prev_operation_id) {
            (None, None) => {
                op.prev_operation_id = Some(op_id2);
                Ok(op_id1)
            }
            _ => {
                return Err(format!(
                    "Operation {} already has a previous node and operation",
                    op_id1.index()
                ));
            }
        }
    }

    // Solver functions

    pub fn create_solver(
        self,
        num_vars: usize,
    ) -> Result<impl Fn(&[f64], &[bool]) -> Result<SolverResult, String> + 'static, String> {
        let nodes = self.nodes;
        let ops = self.operations;

        let num_nodes_vars = nodes.len() * 6;

        let initial_node_values = vec![0.0; num_nodes_vars];
        let mut node_solve_mask = vec![true; num_nodes_vars];
        for i in 0..6 {
            node_solve_mask[i] = false;
        }

        let config = SolverConfig::default();
        let solver = build_gauss_newton_solver(nodes, ops, num_vars, config)?;

        Ok(
            move |initial_values: &[f64], solve_mask: &[bool]| -> Result<SolverResult, String> {
                let full_initial = [initial_values.to_vec(), initial_node_values.clone()].concat();

                let full_mask = [solve_mask.to_vec(), node_solve_mask.clone()].concat();

                solver(&full_initial, &full_mask)
            },
        )
    }

    pub fn num_nodes(&self) -> usize {
        self.nodes.len()
    }

    pub fn num_operations(&self) -> usize {
        self.operations.len()
    }
}

// Solved model

#[derive(Clone)]
pub struct SolvedNode {
    pub id: NodeId,
    pub position: RigidTransform,
    pub previous: Vec<OperationId>,
}

#[derive(Clone, Copy)]
pub enum SolvedStatus {
    Known,
    Estimated,
    Solved,
}

#[derive(Clone)]
pub struct SolvedOperation {
    pub program_index: usize,
    pub op: SolveOp,
    pub start_position: RigidTransform,
    pub end_position: RigidTransform,
    pub status: SolvedStatus,
}

#[derive(Clone)]
pub struct SolvedModel {
    pub nodes: Vec<SolvedNode>,
    pub operations: Vec<SolvedOperation>,
    pub status: SolvedStatus,
}

impl SolvedModel {
    pub fn build_from_model(model: &Model, num_vars: usize, solver_state: &SolverResult) -> Self {
        // Convert f64 values to Dual for evaluation
        let solved_values_dual: Vec<Dual> = solver_state
            .values
            .iter()
            .map(|&v| Dual::constant(v))
            .collect();

        let solved_nodes = model
            .nodes
            .iter()
            .map(|node| {
                let position = get_node_position(node.id, num_vars, &solved_values_dual);
                SolvedNode {
                    id: node.id,
                    position,
                    previous: node.previous.clone(),
                }
            })
            .collect();

        // Helper function to walk back from an operation to find root node and build chain
        fn resolve_operation_to_root(
            op_id: OperationId,
            operation_store: &OperationStore,
            node_store: &NodeStore,
        ) -> Result<(NodeId, Vec<OperationId>), String> {
            let mut visited = HashSet::new();
            let mut chain = Vec::new();
            let mut current_op_id = op_id;
            let mut root_node: Option<NodeId> = None;

            // Walk back to find root node
            loop {
                if !visited.insert(current_op_id.index()) {
                    return Err(format!(
                        "Cycle detected while resolving operation {}",
                        current_op_id.index()
                    ));
                }

                let op = operation_store
                    .get(current_op_id.index())
                    .ok_or_else(|| format!("Operation {} not found", current_op_id.index()))?;

                chain.push(current_op_id);

                match (op.prev_node_id, op.prev_operation_id) {
                    (Some(node_id), None) => {
                        root_node = Some(node_id);
                        break;
                    }
                    (None, Some(prev_op_id)) => {
                        current_op_id = prev_op_id;
                    }
                    (Some(_), Some(_)) => {
                        return Err(format!(
                            "Operation {} has both previous node and operation",
                            current_op_id.index()
                        ));
                    }
                    (None, None) => {
                        return Err(format!(
                            "Operation {} is missing previous node/operation",
                            current_op_id.index()
                        ));
                    }
                }
            }

            let root_node = root_node.ok_or_else(|| {
                format!(
                    "Operation {} could not be resolved to a root node",
                    op_id.index()
                )
            })?;

            // Ensure node exists
            if root_node.index() >= node_store.len() {
                return Err(format!("Root node {} not found", root_node.index()));
            }

            // Reverse chain to get forward order (from root to operation)
            chain.reverse();
            Ok((root_node, chain))
        }

        // Iterate over all operations and compute their positions
        let solved_operations: Vec<SolvedOperation> = model
            .operations
            .iter()
            .enumerate()
            .filter_map(|(idx, _)| {
                let op_id = OperationId::from(idx);
                match resolve_operation_to_root(op_id, &model.operations, &model.nodes) {
                    Ok((root_node, chain)) => {
                        // Start at root node position
                        let mut current_pos =
                            get_node_position(root_node, num_vars, &solved_values_dual);
                        let mut operations = Vec::new();

                        // Walk forward through chain to compute positions
                        for &chain_op_id in &chain {
                            let op = model.get_operation(chain_op_id);
                            let start_position = current_pos;
                            let op_transform = eval_op(&op.current_op, &solved_values_dual);
                            current_pos = start_position.compose(&op_transform);

                            operations.push(SolvedOperation {
                                program_index: op.program_index,
                                op: op.current_op.clone(),
                                start_position,
                                end_position: current_pos,
                                status: SolvedStatus::Solved,
                            });
                        }

                        Some(operations)
                    }
                    Err(e) => {
                        eprintln!("Failed to resolve operation {}: {}", idx, e);
                        None
                    }
                }
            })
            .flatten()
            .collect();

        Self {
            nodes: solved_nodes,
            operations: solved_operations,
            status: SolvedStatus::Solved,
        }
    }
}

// ================================

fn get_value(value: &ValueEntry, x: &[Dual]) -> Dual {
    match value {
        ValueEntry::ActualValue(v) => Dual::constant(*v),
        ValueEntry::VariableValue(idx) => x[*idx],
    }
}

fn get_values_2(value: &(ValueEntry, ValueEntry), x: &[Dual]) -> (Dual, Dual) {
    (get_value(&value.0, x), get_value(&value.1, x))
}

fn get_values_3(value: &(ValueEntry, ValueEntry, ValueEntry), x: &[Dual]) -> (Dual, Dual, Dual) {
    (
        get_value(&value.0, x),
        get_value(&value.1, x),
        get_value(&value.2, x),
    )
}

fn normalize(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let n = (x * x + y * y + z * z).sqrt();
    if n < 1e-10 {
        (1.0, 0.0, 0.0)
    } else {
        (x / n, y / n, z / n)
    }
}

fn eval_op(op: &SolveOp, x: &[Dual]) -> RigidTransform {
    match op {
        SolveOp::OneDofRotOp(r) => {
            let mag = get_value(&r.value, x);
            let (nx, ny, nz) = normalize(r.x, r.y, r.z);
            RigidTransform::from_rotation(Quaternion::exp(&[
                Dual::constant(nx) * mag,
                Dual::constant(ny) * mag,
                Dual::constant(nz) * mag,
            ]))
        }
        SolveOp::TwoDofRotOp(r) => {
            let (v1, v2) = get_values_2(&r.value, x);
            RigidTransform::from_rotation(Quaternion::exp(&[v1, v2, Dual::constant(0.0)]))
        }
        SolveOp::ThreeDofRotOp(r) => {
            let (v1, v2, v3) = get_values_3(&r.value, x);
            RigidTransform::from_rotation(Quaternion::exp(&[v1, v2, v3]))
        }
        SolveOp::OneDofTransOp(t) => {
            let mag = get_value(&t.value, x);
            let (nx, ny, nz) = normalize(t.x, t.y, t.z);
            RigidTransform::from_translation(DualTranslation::new(
                Dual::constant(nx) * mag,
                Dual::constant(ny) * mag,
                Dual::constant(nz) * mag,
            ))
        }
        SolveOp::TwoDofTransOp(t) => {
            let (v1, v2) = get_values_2(&t.value, x);
            RigidTransform::from_translation(DualTranslation::new(v1, v2, Dual::constant(0.0)))
        }
        SolveOp::ThreeDofTransOp(t) => {
            let (v1, v2, v3) = get_values_3(&t.value, x);
            RigidTransform::from_translation(DualTranslation::new(v1, v2, v3))
        }
    }
}

fn get_node_position(node_id: NodeId, num_vars: usize, x: &[Dual]) -> RigidTransform {
    let offset = num_vars + node_id.0 * 6;
    let translation = DualTranslation::new(x[offset], x[offset + 1], x[offset + 2]);
    let rotation = Quaternion::exp(&[x[offset + 3], x[offset + 4], x[offset + 5]]);
    RigidTransform::new(rotation, translation)
}

/// Creates all the operation chains that will be resolved at the nodes.
/// Created early to reduce compute time during the solve.
fn build_operation_chain_map(
    node_store: &NodeStore,
    operation_store: &OperationStore,
) -> Result<HashMap<usize, OperationChainCache>, String> {
    fn resolve_chain(
        op_id: OperationId,
        node_store: &NodeStore,
        operation_store: &OperationStore,
        memo: &mut HashMap<usize, OperationChainCache>,
        visiting: &mut HashSet<usize>,
    ) -> Result<OperationChainCache, String> {
        if let Some(chain) = memo.get(&op_id.index()) {
            return Ok(chain.clone());
        }
        if !visiting.insert(op_id.index()) {
            return Err(format!("Cycle detected for operation {}", op_id.index()));
        }

        let op = operation_store
            .get(op_id.index())
            .ok_or_else(|| format!("Operation {} not found", op_id.index()))?;

        let result = match (op.prev_node_id, op.prev_operation_id) {
            (Some(node_id), None) => {
                if node_id.index() >= node_store.len() {
                    visiting.remove(&op_id.index());
                    return Err(format!("Base node {} not found", node_id.index()));
                }
                OperationChainCache {
                    start_node: node_id,
                    operations: vec![op_id],
                }
            }
            (None, Some(prev_op_id)) => {
                let mut chain =
                    resolve_chain(prev_op_id, node_store, operation_store, memo, visiting)?;
                chain.operations.push(op_id);
                chain
            }
            (Some(_), Some(_)) => {
                visiting.remove(&op_id.index());
                return Err(format!(
                    "Operation {} has both previous node and operation",
                    op_id.index()
                ));
            }
            (None, None) => {
                visiting.remove(&op_id.index());
                return Err(format!(
                    "Operation {} is missing previous node or operation",
                    op_id.index()
                ));
            }
        };

        visiting.remove(&op_id.index());
        memo.insert(op_id.index(), result.clone());
        Ok(result)
    }

    let mut memo = HashMap::new();
    let mut visiting = HashSet::new();

    for node in node_store {
        for &op_id in &node.previous {
            resolve_chain(op_id, node_store, operation_store, &mut memo, &mut visiting)?;
        }
    }

    Ok(memo)
}

fn apply_operation_chain(
    chain: &OperationChainCache,
    operation_store: &OperationStore,
    num_vars: usize,
    x: &[Dual],
) -> RigidTransform {
    let start_pos = get_node_position(chain.start_node, num_vars, x);
    chain.operations.iter().fold(start_pos, |acc, &op_id| {
        let op = &operation_store[op_id.index()];
        acc.compose(&eval_op(&op.current_op, x))
    })
}

fn make_residual_fn(
    node_store: NodeStore,
    operation_store: OperationStore,
    num_vars: usize,
) -> Result<impl Fn(&[Dual]) -> Vec<Dual> + 'static, String> {
    let chain_cache = build_operation_chain_map(&node_store, &operation_store)?;

    Ok(move |x: &[Dual]| -> Vec<Dual> {
        node_store
            .iter()
            .flat_map(|node| {
                // Compute transforms from all chains converging to this node
                let transforms: Vec<RigidTransform> = node
                    .previous
                    .iter()
                    .filter_map(|&op_id| {
                        if let Some(chain) = chain_cache.get(&op_id.index()) {
                            Some(apply_operation_chain(chain, &operation_store, num_vars, x))
                        } else {
                            eprintln!(
                                "Operation {} referenced by node {} missing from chain cache",
                                op_id.index(),
                                node.id.index()
                            );
                            None
                        }
                    })
                    .chain(Some(get_node_position(node.id, num_vars, x)))
                    .collect();

                if transforms.len() <= 1 {
                    return vec![];
                }
                let mean_transform = mean_rigid_transform(&transforms);
                transforms
                    .into_iter()
                    .flat_map(move |t| error_between(&t, &mean_transform))
                    .collect::<Vec<Dual>>()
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

// pub fn gauss_newton_solve(
//     node_store: NodeStore,
//     operation_store: OperationStore,
//     num_vars: usize,
//     initial_values: &[f64],
//     solve_mask: &[bool],
//     config: &SolverConfig,
// ) -> Result<SolverResult, String> {
//     let residual_fn = make_residual_fn(node_store, operation_store, num_vars)?;
//     inner_gauss_newton_solve(&residual_fn, initial_values, solve_mask, config)
// }

pub fn build_gauss_newton_solver(
    node_store: NodeStore,
    operation_store: OperationStore,
    num_vars: usize,
    config: SolverConfig,
) -> Result<impl Fn(&[f64], &[bool]) -> Result<SolverResult, String> + 'static, String> {
    // we precompute the residual function to avoid recomputing it for each solve
    let residual_fn = make_residual_fn(node_store, operation_store, num_vars)?;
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
            let mut h = jtj.clone();
            h += DMatrix::identity(n, n) * lam_try;

            let linear_solve_start = std::time::Instant::now();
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
    
    println!("\n=== Gauss-Newton Solve Breakdown ===");
    println!("Matrix size: {}x{} ({} residuals, {} variables)", matrix_m, matrix_n, matrix_m, matrix_n);
    println!("Total time: {:?} ({} steps, converged: {}, final_loss: {:.6e})", duration, steps, solver_converged, final_loss);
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
    })
}
