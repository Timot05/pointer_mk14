use std::marker::PhantomData;
use crate::rigid_transform::RigidTransform;

#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct NodeId(pub usize);

#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct VarId(pub usize);

/// Phase markers (type-state)
pub enum Unsolved {}
pub enum Solved {}

#[derive(Clone, Debug)]
pub enum Value {
    /// Solver unknown
    Var(VarId),
    /// DSL constant
    Const(f64),
}

/// Your "solved" scalar
#[derive(Clone, Debug)]
pub enum SolvedValue {
    Free(f64),
    Set(f64),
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
    _phase: PhantomData<P>,
}

impl System<Unsolved> {
    pub fn new_unsolved(
        nodes: Vec<(Node<OperationType<Value>, ()>, Option<String>)>
    ) -> Self {
        Self { nodes, _phase: PhantomData }
    }

    /// Optional: validate DAG, ids, arity, etc.
    pub fn validate(&self) -> Result<(), String> {
        // check node ids are in range, no cycles (if required), etc.
        Ok(())
    }
}

impl System<Solved> {
    pub fn new_solved(
        nodes: Vec<(Node<OperationType<SolvedValue>, SolvedPosition>, Option<String>)>
    ) -> Self {
        Self { nodes, _phase: PhantomData }
    }
}


pub type IsLocked = bool;
pub type LockedConstraintNode = Vec<NodeId>;

// #[derive(Clone, Debug)]
// pub enum Node<OpType, PosType> {
//     Position {
//         pose: PosType,
//         previous: Vec<NodeId>,
//     },
//     Operation {
//         op_type: OpType,
//         previous: NodeId,
//     },
// }

// pub struct System<OpType, PosType> {
//     pub nodes: Vec<(Node<OpType, PosType>, Option<String>)>,
// }

// impl System<SolvedValueType, SolvedPosition> {
//     pub fn new(nodes: Vec<(Node<SolvedValueType, SolvedPosition>, Option<String>)>) -> Self {
//         Self { nodes }
//     }
// }

// #[derive(Clone, Debug)]
// pub enum SolvedValueType {
//     Free(f64),
//     Set(f64),
// }

// pub type SolvedPosition = RigidTransform;