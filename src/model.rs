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
pub enum OperationType {
    OneDofRot { axis: [f64; 3], angle: VarRef, constraint_status: ConstraintStatus },
    TwoDofRot { a: VarRef, b: VarRef, constraint_status: ConstraintStatus },
    ThreeDofRot { a: VarRef, b: VarRef, c: VarRef, constraint_status: ConstraintStatus },

    OneDofTrans { axis: [f64; 3], dist: VarRef, constraint_status: ConstraintStatus },
    TwoDofTrans { a: VarRef, b: VarRef, constraint_status: ConstraintStatus },
    ThreeDofTrans { a: VarRef, b: VarRef, c: VarRef, constraint_status: ConstraintStatus },
}

// -------------------------------------------------------------------------
// Constraints
// -------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum InputType {
    OneDofInput(VarRef),
    TwoDofInput(VarRef, VarRef),
    ThreeDofInput(VarRef, VarRef, VarRef),
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum ConstraintStatus {
    Passive,
    Fixed(InputType),
    Active(InputType),
}

// -------------------------------------------------------------------------
// Nodes and System
// -------------------------------------------------------------------------

#[derive(Clone, Debug, Serialize, Deserialize)]
pub enum Node {
    Position { previous: Vec<NodeId> },
    Operation { op_type: OperationType, previous: NodeId },
}

#[derive(Clone, Debug, Serialize)]
pub struct System {
    pub nodes: Vec<Node>,
    pub node_names: HashMap<NodeId, String>,
    pub var_names: HashMap<VarId, String>,
}

impl System {
    pub fn new(
        nodes: Vec<Node>,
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
