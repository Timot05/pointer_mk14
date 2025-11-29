use crate::dual::{self, Dual};
use crate::quaternion::Quaternion;
use crate::rigid_transform::{RigidTransform, mean_rigid_transform, error_between};
use crate::translation::Translation as DualTranslation;
use std::collections::{HashMap, HashSet};
use nalgebra::linalg::LU;
use nalgebra::{DMatrix, DVector};
use serde::{Serialize, Deserialize};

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

// #[derive(Clone, Copy, Debug)]
// pub struct OperationChainId(usize);

// impl From<usize> for OperationChainId {
//     fn from(value: usize) -> Self {
//         OperationChainId(value)
//     }
// }

// impl OperationChainId {
//     pub fn index(&self) -> usize {
//         self.0
//     }
// }

#[derive(Clone)]
pub struct Operation {
    id: OperationId,
    prev_node_id: Option<NodeId>,
    prev_operation_id: Option<OperationId>,
    current_op: SolveOp,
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

pub struct Model {
    vars: usize,
    operations: OperationStore,
    nodes: NodeStore,
}

impl Model {
    pub fn new() -> Self {
        let origin_node = Node {
            id: NodeId(0),
            previous: vec![],
        };
        let nodes = vec![origin_node.clone()];
        Self {
            vars: 0,
            operations: vec![],
            nodes,
        }
    }

    fn next_var_id(&mut self) -> usize {
        self.vars += 1;
        self.vars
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

    // pub fn get_chain(&self, chain_id: OperationChainId) -> &OperationChain {
    //     &self.operation_chains[chain_id.0]
    // }

    pub fn get_node(&self, node_id: NodeId) -> &Node {
        &self.nodes[node_id.0]
    }

    pub fn get_node_mut(&mut self, node_id: NodeId) -> &mut Node {
        // This is safe because NodeId is just an index
        unsafe { &mut *(&mut self.nodes[node_id.0] as *mut Node) }
    }

    // Operation builders
    pub fn one_dof_rot(&mut self, x: f64, y: f64, z: f64, value: Option<f64>) -> usize {
        let (value_index, const_mag) = if let Some(val) = value {
            (None, Some(val))
        } else {
            let idx = self.next_var_id() - 1;
            (Some(idx), None)
        };
        let op = Operation {
            id: self.next_operation_id(),
            prev_node_id: None,
            prev_operation_id: None,
            current_op: SolveOp::OneDofRotOp(OneDofRotOp { x, y, z, value_index, const_mag }),
        };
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
        let op = Operation {
            id: self.next_operation_id(),
            prev_node_id: None,
            prev_operation_id: None,
            current_op: SolveOp::TwoDofRotOp(TwoDofRotOp { value_index, const_mag }),
        };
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
        let op = Operation {
            id: self.next_operation_id(),
            prev_node_id: None,
            prev_operation_id: None,
            current_op: SolveOp::ThreeDofRotOp(ThreeDofRotOp { value_index, const_mag }),
        };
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
        let op = Operation {
            id: self.next_operation_id(),
            prev_node_id: None,
            prev_operation_id: None,
            current_op: SolveOp::OneDofTransOp(OneDofTransOp { x, y, z, value_index, const_mag }),
        };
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
        let op = Operation {
            id: self.next_operation_id(),
            prev_node_id: None,
            prev_operation_id: None,
            current_op: SolveOp::TwoDofTransOp(TwoDofTransOp { value_index, const_mag }),
        };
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
        let op = Operation {
            id: self.next_operation_id(),
            prev_node_id: None,
            prev_operation_id: None,
            current_op: SolveOp::ThreeDofTransOp(ThreeDofTransOp { value_index, const_mag }),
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
        let mut node = self.nodes[node_id.0].clone();
        node.previous.push(op_id);
        self.nodes[node_id.0] = node;
        node_id
    }

    pub fn tie_operation_to_node(&mut self, op_id: OperationId, node_id: NodeId) -> Result<OperationId, String> {
        let mut op = self.operations[op_id.0].clone();
        match (op.prev_node_id, op.prev_operation_id) {
            (Some(_), Some(_)) | (Some(_), None) | (None, Some(_)) => {
                return Err(format!("Operation {} already has a previous node and operation", op_id.index()));
            }
            (None, None) => {
                op.prev_node_id = Some(node_id);
            }
        }
        self.operations[op_id.0] = op; // Update the existing operation in place
        Ok(op_id)
    }

    pub fn compose(&mut self, op_id1: OperationId, op_id2: OperationId) -> Result<OperationId, String> {
        let mut op = self.operations[op_id1.0].clone();
        match (op.prev_node_id, op.prev_operation_id) {
            (Some(_), Some(_)) | (Some(_), None) | (None, Some(_)) => {
                return Err(format!("Operation {} already has a previous node and operation", op_id1.index()));
            }
            (None, None) => {
                op.prev_operation_id = Some(op_id2);
            }
        }
        self.operations[op_id1.0] = op;
        Ok(op_id1)
    }

    pub fn solve(&mut self) -> Result<SolverState, String> {
        // Input vector: [variable_values (vars), node_positions (nodes * 6)]
        // Node positions are stored as [tx, ty, tz, rx, ry, rz] for each node
        let num_nodes = self.nodes.len();
        let num_node_vars = num_nodes * 6;
        let total_vars = self.vars + num_node_vars;
        
        // Initialize: variables start at 0, node positions start at identity (all zeros in log space)
        let initial_values = vec![0.0; total_vars];
        
        // Build solve mask: all variables are solvable, but origin node (node 0) is fixed
        let mut solve_mask = vec![true; total_vars];
        // Fix origin node position (node 0) - it should remain at identity
        let origin_offset = self.vars;
        for i in 0..6 {
            solve_mask[origin_offset + i] = false;
        }
        
        let config = SolverConfig::default();
        
        gauss_newton_solve(
            &self.nodes,
            &self.operations,
            self.vars,
            &initial_values,
            &solve_mask,
            &config,
        )
    }

    pub fn num_nodes(&self) -> usize {
        self.nodes.len()
    }

    pub fn vars(&self) -> usize {
        self.vars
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
    pub fn build_from_model(model: &Model, solver_state: &SolverState) -> Self {
        // Convert f64 values to Dual for evaluation
        let solved_values_dual: Vec<Dual> = solver_state.values.iter().map(|&v| Dual::constant(v)).collect();
        
        let solved_nodes = model.nodes.iter().map(|node| {
            let position = get_node_position(node.id, model.vars(), &solved_values_dual);
            SolvedNode {
                id: node.id,
                position,
                previous: node.previous.clone(),
            }
        }).collect();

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
                    return Err(format!("Cycle detected while resolving operation {}", current_op_id.index()));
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
                format!("Operation {} could not be resolved to a root node", op_id.index())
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
        let solved_operations: Vec<SolvedOperation> = model.operations.iter()
            .enumerate()
            .filter_map(|(idx, _)| {
                let op_id = OperationId::from(idx);
                match resolve_operation_to_root(op_id, &model.operations, &model.nodes) {
                    Ok((root_node, chain)) => {
                        // Start at root node position
                        let mut current_pos = get_node_position(root_node, model.vars(), &solved_values_dual);
                        let mut operations = Vec::new();
                        
                        // Walk forward through chain to compute positions
                        for &chain_op_id in &chain {
                            let op = model.get_operation(chain_op_id);
                            let start_position = current_pos;
                            let op_transform = eval_op(&op.current_op, &solved_values_dual);
                            current_pos = start_position.compose(&op_transform);
                            
                            operations.push(SolvedOperation {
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

fn get_node_position(node_id: NodeId, num_vars: usize, x: &[Dual]) -> RigidTransform {
    let node_idx = node_id.0;
    let offset = num_vars + node_idx * 6;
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
                let mut chain = resolve_chain(prev_op_id, node_store, operation_store, memo, visiting)?;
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
    node_store: &NodeStore,
    operation_store: &OperationStore,
    num_vars: usize,
) -> Result<impl Fn(&[Dual]) -> Vec<Dual> + 'static, String> {
    let node_store_cloned = node_store.clone();
    let operation_store_cloned = operation_store.clone();
    let chain_cache = build_operation_chain_map(&node_store_cloned, &operation_store_cloned)?;

    Ok(move |x: &[Dual]| -> Vec<Dual> {
        node_store_cloned.iter()
            .flat_map(|node| {
                // Get the node's own position
                let node_pos = get_node_position(node.id, num_vars, x);
                
                // Compute transforms from all chains converging to this node
                let mut transforms: Vec<RigidTransform> = node.previous.iter()
                    .filter_map(|&op_id| {
                        if let Some(chain) = chain_cache.get(&op_id.index()) {
                            Some(apply_operation_chain(chain, &operation_store_cloned, num_vars, x))
                        } else {
                            eprintln!(
                                "Operation {} referenced by node {} missing from chain cache",
                                op_id.index(),
                                node.id.index()
                            );
                            None
                        }
                    })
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
    operation_store: &OperationStore,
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

    let residual_fn = make_residual_fn(node_store, operation_store, num_vars)?;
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
