use std::marker::PhantomData;
use std::collections::HashMap;
use crate::rigid_transform::RigidTransform;

#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct NodeId(pub usize);

#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct VarId(pub usize);

/// Phase markers (type-state)
pub enum Unsolved {}
pub enum Solved {}

#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    /// This one stays free wathever happens
    Free(VarId),
    /// Solver unknown
    Var(VarId),
    /// DSL constant
    Const(VarId, f64),
}

/// Your "solved" scalar
#[derive(Clone, Debug)]
pub enum SolvedValue {
    Free(VarId, f64),
    Solved(VarId, f64),
    Const(VarId, f64),
}

pub type SolvedPosition = RigidTransform;

#[derive(Clone, Debug)]
pub enum OperationType<V> {
    OneDofRot { axis: [f64; 3], angle: V },
    TwoDofRot { a: V, b: V },
    ThreeDofRot { a: V, b: V, c: V },

    OneDofTrans { axis: [f64; 3], dist: V },
    TwoDofTrans { a: V, b: V },
    ThreeDofTrans { a: V, b: V, c: V },
}

/// Node is generic over Op + Pos payloads
#[derive(Clone, Debug)]
pub enum Node<Op, Pos> {
    Position { pose: Pos, previous: Vec<NodeId> },
    Operation { op_type: Op, previous: NodeId },
}

/// Phase-dependent associated types
pub trait Phase {
    type V;    // scalar inside operations (symbolic vs numeric)
    type Pos;  // position payload (expr vs rigid)
}

impl Phase for Unsolved {
    type V = Value;
    type Pos = (); // could be expression, partial pose, or left empty
}

impl Phase for Solved {
    type V = SolvedValue;
    type Pos = SolvedPosition;
}

pub struct System<P: Phase> {
    pub nodes: Vec<(Node<OperationType<P::V>, P::Pos>, Option<String>)>,
    pub var_names: HashMap<VarId, String>,
    _phase: PhantomData<P>,
}

impl<P: Phase> Clone for System<P>
where
    Node<OperationType<P::V>, P::Pos>: Clone,
{
    fn clone(&self) -> Self {
        Self {
            nodes: self.nodes.clone(),
            var_names: self.var_names.clone(),
            _phase: PhantomData,
        }
    }
}

impl System<Unsolved> {
    pub fn new_unsolved(
        nodes: Vec<(Node<OperationType<Value>, ()>, Option<String>)>,
        var_names: HashMap<VarId, String>,
    ) -> Self {
        Self { nodes, var_names, _phase: PhantomData }
    }

    /// Optional: validate DAG, ids, arity, etc.
    pub fn validate(&self) -> Result<(), String> {
        // check node ids are in range, no cycles (if required), etc.
        Ok(())
    }
}

impl<P: Phase> System<P> {
    /// Get the name of a node by its ID
    pub fn get_node_name(&self, node_id: NodeId) -> Option<&str> {
        self.nodes.get(node_id.0).and_then(|(_, name)| name.as_deref())
    }

    /// Get the name of a variable by its ID
    pub fn get_var_name(&self, var_id: VarId) -> Option<&str> {
        self.var_names.get(&var_id).map(|s| s.as_str())
    }
}

impl System<Solved> {
    pub fn new_solved(
        nodes: Vec<(Node<OperationType<SolvedValue>, SolvedPosition>, Option<String>)>,
        var_names: HashMap<VarId, String>,
    ) -> Self {
        Self { nodes, var_names, _phase: PhantomData }
    }
}

// loads

#[derive(Clone, Debug)]
pub enum ConstraintType {
    Identity,
    OneDofRot { axis: [f64; 3] },
    TwoDofRot,
    ThreeDofRot,
    OneDofTrans { axis: [f64; 3] },
    TwoDofTrans,
    ThreeDofTrans,
}

#[derive(Clone, Debug)]
pub enum ConstraintStatus {
    Fixed,
    Passive(ConstraintType),
    Active(ConstraintType, InputType),
}

#[derive(Clone, Debug)]
pub enum InputType {
    OneDofInput(f64),
    TwoDofInput(f64, f64),
    ThreeDofInput(f64, f64, f64),
}

pub struct LoadNode {
    node: NodeId,
    previous: NodeId,
    position: RigidTransform,
    status: ConstraintStatus,
}

impl LoadNode {
    pub fn new(
        node: NodeId,
        previous: NodeId,
        position: RigidTransform,
        status: ConstraintStatus,
    ) -> Self {
        Self {
            node,
            previous,
            position,
            status,
        }
    }

    pub fn node(&self) -> NodeId {
        self.node
    }

    pub fn previous(&self) -> NodeId {
        self.previous
    }

    pub fn position(&self) -> &RigidTransform {
        &self.position
    }

    pub fn status(&self) -> &ConstraintStatus {
        &self.status
    }
}
