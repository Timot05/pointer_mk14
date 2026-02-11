use std::collections::HashMap;
use serde::{Deserialize, Serialize};

#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct NodeId(pub usize);

#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct VarId(pub usize);

#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum VarRef {
    Id(VarId),
    Name(String),
}

// -------------------------------------------------------------------------
// Operation types — reference VarId directly or by name (late binding)
// -------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum OperationType<V> {
    OneDofRot { axis: [f64; 3], angle: V, constraint_status: ConstraintStatus<V> },
    TwoDofRot { a: V, b: V, constraint_status: ConstraintStatus<V> },
    ThreeDofRot { a: V, b: V, c: V, constraint_status: ConstraintStatus<V> },

    OneDofTrans { axis: [f64; 3], dist: V, constraint_status: ConstraintStatus<V> },
    TwoDofTrans { a: V, b: V, constraint_status: ConstraintStatus<V> },
    ThreeDofTrans { a: V, b: V, c: V, constraint_status: ConstraintStatus<V> },
}

// -------------------------------------------------------------------------
// Constraints
// -------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum InputType<V> {
    OneDofInput(V),
    TwoDofInput(V, V),
    ThreeDofInput(V, V, V),
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum ConstraintStatus<V> {
    Passive,
    Active(InputType<V>),
}

// -------------------------------------------------------------------------
// Nodes and System
// -------------------------------------------------------------------------

#[derive(Clone, Debug, Serialize, Deserialize)]
pub enum Node<V> {
    Position { previous: Vec<NodeId> },
    Operation { op_type: OperationType<V>, previous: NodeId },
}

#[derive(Clone, Debug, Serialize)]
pub struct System<V> {
    pub nodes: Vec<Node<V>>,
    pub node_names: HashMap<NodeId, String>,
    pub var_names: HashMap<VarId, String>,
}

impl<V> System<V> {
    pub fn new(
        nodes: Vec<Node<V>>,
        node_names: HashMap<NodeId, String>,
        var_names: HashMap<VarId, String>,
    ) -> Self {
        Self { nodes, node_names, var_names }
    }

    pub fn get_node_name(&self, node_id: NodeId) -> Option<&str> {
        self.node_names.get(&node_id).map(|s| s.as_str())
    }

    pub fn get_var_name(&self, var_id: VarId) -> Option<&str> {
        self.var_names.get(&var_id).map(|s| s.as_str())
    }
}

// -------------------------------------------------------------------------
// Solver pipeline types
// -------------------------------------------------------------------------

#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum TangentType {
    TX, TY, TZ, RX, RY, RZ,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum OutputId {
    VarType(VarId),
    PositionType(NodeId, TangentType),
}

pub type SolverValues<T> = Vec<(T, f64)>;
pub type SolverJacobian = Vec<Vec<f64>>;
pub type SolverOutput<T> = (SolverValues<T>, SolverJacobian);
