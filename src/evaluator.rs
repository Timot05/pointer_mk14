// This module is responsible for evaluation the AST and produce the model.

// AST definition
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Span { pub start: usize, pub end: usize }

#[derive(Clone, Debug)]
pub struct S<T> { pub node: T, pub span: Span }

#[derive(Clone, Debug)]
pub struct Ident { pub name: String, pub span: Span }

#[derive(Clone, Debug)]
pub struct Program { pub items: Vec<Item> }

#[derive(Clone, Debug)]
pub enum Item {
    Let(S<LetBinding>),
    Expr(S<Expr>),
    Dup(Span),
    Swap(Span),
    Rotate(Span),
}

#[derive(Clone, Debug)]
pub enum Expr {
    Literal(Literal),
    Variable(Ident),
    Path(Vec<Ident>),
    StackTop,
    Lambda(Ident, Box<S<Expr>>), // unnary lambda
    Apply(Box<S<Expr>>, Box<S<Expr>>), // unary application
    Block(Block),
    List(Vec<S<Expr>>),
    Tuple(Vec<S<Expr>>),
    Infix { lhs: Box<S<Expr>>, rhs: Box<S<Expr>>, op: InfixOp },
}

#[derive(Clone, Debug)]
pub enum Literal {
    Number(f64),
    String(String),
    Unit,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InfixOp { Add, Sub, Mul, Div, Pipe, Compose }

#[derive(Clone, Debug)]
pub struct LetBinding { pub name: Ident, pub value: S<Expr> }

pub type Block = Program;

// Evaluator

use crate::model::{System, Node, OperationType, NodeId, VarId, VarRef, ConstraintStatus, InputType};
use crate::output::{OutputSection, ModelSnapshot, MeshAttachmentOutput, AnimationFrame};
use std::{collections::{HashMap, HashSet}, rc::Rc, fmt};

// Runtime value types

#[derive(Clone)]
pub struct RtFunc {
    inner: Rc<dyn Fn(&mut Ctx, RtValue) -> Result<RtValue, String>>,
    pub apply_spans: Vec<(usize, usize)>,
}

impl RtFunc {
    pub fn new(f: impl Fn(&mut Ctx, RtValue) -> Result<RtValue, String> + 'static) -> Self {
        Self { inner: Rc::new(f), apply_spans: vec![] }
    }
    pub fn call(&self, ctx: &mut Ctx, arg: RtValue) -> Result<RtValue, String> {
        (self.inner)(ctx, arg)
    }
    pub fn with_spans(mut self, spans: Vec<(usize, usize)>) -> Self {
        self.apply_spans = spans;
        self
    }
}

#[derive(Clone)]
pub enum RtValue {
    Scalar(VarId, Option<f64>, Option<String>),  // (id, Some(v)) = constant, (id, None) = unknown
    Pose(NodeId),
    Func(RtFunc),
    List(Vec<RtValue>),
    Tuple(Vec<RtValue>),
    Str(String),
    Unit,
}

impl fmt::Debug for RtValue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            RtValue::Scalar(vid, val, name) => write!(f, "Scalar({:?}, {:?}, {:?})", vid, val, name),
            RtValue::Pose(id) => write!(f, "Pose({:?})", id),
            RtValue::Func(_) => write!(f, "Func(<function>)"),
            RtValue::List(items) => write!(f, "List(len={})", items.len()),
            RtValue::Tuple(items) => write!(f, "Tuple(len={})", items.len()),
            RtValue::Str(s) => write!(f, "Str({:?})", s),
            RtValue::Unit => write!(f, "Unit"),
        }
    }
}

#[derive(Clone, Debug)]
pub struct MeshAttachment {
    pub url: String,
    pub node_id: NodeId,
}

// Context for the evaluator
pub struct Ctx {
    pub env: HashMap<String, RtValue>,
    pub stack: Vec<RtValue>,
    pub builder: ModelBuilder,
    pub next_var: usize,
    pub free_vars: HashSet<VarId>,
    pub last_solved: HashMap<VarId, f64>,
    pub sections: Vec<OutputSection>,
    pub model_snapshots: HashMap<usize, ModelSnapshot>,
    pub next_model_id: usize,
    pub mesh_attachments: Vec<MeshAttachment>,
}

impl Ctx {
    pub fn new() -> Self {
        Self {
            env: HashMap::new(),
            stack: vec![],
            builder: ModelBuilder::new(),
            next_var: 0,
            free_vars: HashSet::new(),
            last_solved: HashMap::new(),
            sections: Vec::new(),
            model_snapshots: HashMap::new(),
            next_model_id: 0,
            mesh_attachments: Vec::new(),
        }
    }

    pub fn fresh_var(&mut self) -> VarId {
        let id = VarId(self.next_var);
        self.next_var += 1;
        id
    }
}

#[derive(Clone)]
pub struct ModelBuilder {
    nodes: Vec<Node<VarRef>>,
    node_names: HashMap<NodeId, String>,
    var_names: HashMap<VarId, String>,
    constants: Vec<(VarId, f64)>,
    pub current_spans: Vec<(usize, usize)>,
    pub node_spans: HashMap<NodeId, Vec<(usize, usize)>>,
}

impl ModelBuilder {
    pub fn new() -> Self {
        Self {
            nodes: vec![],
            node_names: HashMap::new(),
            var_names: HashMap::new(),
            constants: vec![],
            current_spans: vec![],
            node_spans: HashMap::new(),
        }
    }

    pub fn push_named(&mut self, name: Option<String>, node: Node<VarRef>) -> NodeId {
        let id = NodeId(self.nodes.len());
        self.nodes.push(node);
        if let Some(n) = name {
            self.node_names.insert(id, n);
        }
        if !self.current_spans.is_empty() {
            self.node_spans.insert(id, self.current_spans.clone());
        }
        id
    }

    pub fn add_constant(&mut self, var_id: VarId, value: f64) {
        self.constants.push((var_id, value));
    }

    pub fn name_var(&mut self, var_id: VarId, name: String) {
        self.var_names.insert(var_id, name);
    }

    pub fn name_node(&mut self, node_id: NodeId, name: String) {
        self.node_names.insert(node_id, name);
    }

    pub fn finish(self) -> (System<VarRef>, Vec<(VarId, f64)>) {
        let system = System::new(self.nodes, self.node_names, self.var_names);
        (system, self.constants)
    }

    pub fn snapshot(&self) -> (System<VarRef>, Vec<(VarId, f64)>, HashMap<NodeId, Vec<(usize, usize)>>) {
        let system = System::new(
            self.nodes.clone(),
            self.node_names.clone(),
            self.var_names.clone(),
        );
        (system, self.constants.clone(), self.node_spans.clone())
    }

    pub fn set_constants(&mut self, constants: Vec<(VarId, f64)>) {
        self.constants = constants;
    }

    pub fn upsert_constant(&mut self, var_id: VarId, value: f64) {
        if let Some(entry) = self.constants.iter_mut().find(|(vid, _)| *vid == var_id) {
            entry.1 = value;
        } else {
            self.constants.push((var_id, value));
        }
    }
}

fn as_const(v: RtValue, what: &str) -> Result<f64, String> {
    match v {
        RtValue::Scalar(_, Some(x), _) => Ok(x),
        RtValue::Scalar(_, None, _) => Err(format!("{what} must be a constant (got free variable)")),
        _ => Err(format!("{what} must be a scalar constant")),
    }
}

fn as_scalar(v: RtValue, what: &str) -> Result<VarRef, String> {
    match v {
        RtValue::Scalar(_vid, _, Some(name)) => Ok(VarRef::Name(name)),
        RtValue::Scalar(vid, _, None) => Ok(VarRef::Id(vid)),
        _ => Err(format!("{what} must be a scalar")),
    }
}

fn builtin_unknown() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, _arg: RtValue| {
        let vid = ctx.fresh_var();
        Ok(RtValue::Scalar(vid, None, None))
    }))
}

fn builtin_linear_translation() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx, x| {
        let x = as_const(x, "x")?;
        Ok(RtValue::Func(RtFunc::new(move |_ctx, y| {
            let y = as_const(y, "y")?;
            Ok(RtValue::Func(RtFunc::new(move |_ctx, z| {
                let z = as_const(z, "z")?;
                Ok(RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, value| {
                    let dist = as_scalar(value, "value")?;

                    Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
                        let base = match base {
                            RtValue::Pose(id) => id,
                            _ => return Err("linear_translation expects a pose".into()),
                        };

                        let op = OperationType::OneDofTrans {
                            axis: [x, y, z],
                            dist: dist.clone(),
                            constraint_status: ConstraintStatus::Passive,
                        };

                        let nid = ctx.builder.push_named(
                            None,
                            Node::Operation { op_type: op, previous: base },
                        );

                        Ok(RtValue::Pose(nid))
                    })))
                })))
            })))
        })))
    }))
}

fn builtin_one_dof_rotation() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx, x| {
        let x = as_const(x, "x")?;
        Ok(RtValue::Func(RtFunc::new(move |_ctx, y| {
            let y = as_const(y, "y")?;
            Ok(RtValue::Func(RtFunc::new(move |_ctx, z| {
                let z = as_const(z, "z")?;
                Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
                    let base = match base {
                        RtValue::Pose(id) => id,
                        _ => return Err(format!("one_dof_rotation expects a pose, but got {:?}", base)),
                    };

                    let angle = ctx.fresh_var();
                    ctx.free_vars.insert(angle);
                    let op = OperationType::OneDofRot {
                        axis: [x, y, z],
                        angle: VarRef::Id(angle),
                        constraint_status: ConstraintStatus::Passive,
                    };

                    let nid = ctx.builder.push_named(
                        None,
                        Node::Operation { op_type: op, previous: base },
                    );

                    Ok(RtValue::Pose(nid))
                })))
            })))
        })))
    }))
}

fn builtin_two_dof_translation() -> RtValue {
    RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
        let base = match base {
            RtValue::Pose(id) => id,
            _ => return Err("two_dof_translation expects a pose".into()),
        };

        let a = ctx.fresh_var();
        let b = ctx.fresh_var();
        ctx.free_vars.insert(a);
        ctx.free_vars.insert(b);
        let op = OperationType::TwoDofTrans {
            a: VarRef::Id(a),
            b: VarRef::Id(b),
            constraint_status: ConstraintStatus::Passive,
        };

        let nid = ctx.builder.push_named(
            None,
            Node::Operation { op_type: op, previous: base },
        );

        Ok(RtValue::Pose(nid))
    }))
}

fn builtin_three_dof_translation() -> RtValue {
    RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
        let base = match base {
            RtValue::Pose(id) => id,
            _ => return Err("three_dof_translation expects a pose".into()),
        };

        let a = ctx.fresh_var();
        let b = ctx.fresh_var();
        let c = ctx.fresh_var();
        ctx.free_vars.insert(a);
        ctx.free_vars.insert(b);
        ctx.free_vars.insert(c);
        let op = OperationType::ThreeDofTrans {
            a: VarRef::Id(a),
            b: VarRef::Id(b),
            c: VarRef::Id(c),
            constraint_status: ConstraintStatus::Passive,
        };

        let nid = ctx.builder.push_named(
            None,
            Node::Operation { op_type: op, previous: base },
        );

        Ok(RtValue::Pose(nid))
    }))
}

fn builtin_two_dof_rotation() -> RtValue {
    RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
        let base = match base {
            RtValue::Pose(id) => id,
            _ => return Err("two_dof_rotation expects a pose".into()),
        };

        let a = ctx.fresh_var();
        let b = ctx.fresh_var();
        ctx.free_vars.insert(a);
        ctx.free_vars.insert(b);
        let op = OperationType::TwoDofRot {
            a: VarRef::Id(a),
            b: VarRef::Id(b),
            constraint_status: ConstraintStatus::Passive,
        };

        let nid = ctx.builder.push_named(
            None,
            Node::Operation { op_type: op, previous: base },
        );

        Ok(RtValue::Pose(nid))
    }))
}

fn builtin_three_dof_rotation() -> RtValue {
    RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
        let base = match base {
            RtValue::Pose(id) => id,
            _ => return Err("three_dof_rotation expects a pose".into()),
        };

        let a = ctx.fresh_var();
        let b = ctx.fresh_var();
        let c = ctx.fresh_var();
        ctx.free_vars.insert(a);
        ctx.free_vars.insert(b);
        ctx.free_vars.insert(c);
        let op = OperationType::ThreeDofRot {
            a: VarRef::Id(a),
            b: VarRef::Id(b),
            c: VarRef::Id(c),
            constraint_status: ConstraintStatus::Passive,
        };

        let nid = ctx.builder.push_named(
            None,
            Node::Operation { op_type: op, previous: base },
        );

        Ok(RtValue::Pose(nid))
    }))
}

fn builtin_tx() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let dist = as_scalar(value, "value")?;
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let base = match base {
                RtValue::Pose(id) => id,
                _ => return Err("tx expects a pose".into()),
            };
            let op = OperationType::OneDofTrans {
                axis: [1.0, 0.0, 0.0],
                dist: dist.clone(),
                constraint_status: ConstraintStatus::Passive,
            };
            let nid = ctx.builder.push_named(None, Node::Operation { op_type: op, previous: base });
            Ok(RtValue::Pose(nid))
        })))
    }))
}

fn builtin_ty() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let dist = as_scalar(value, "value")?;
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let base = match base {
                RtValue::Pose(id) => id,
                _ => return Err("ty expects a pose".into()),
            };
            let op = OperationType::OneDofTrans {
                axis: [0.0, 1.0, 0.0],
                dist: dist.clone(),
                constraint_status: ConstraintStatus::Passive,
            };
            let nid = ctx.builder.push_named(None, Node::Operation { op_type: op, previous: base });
            Ok(RtValue::Pose(nid))
        })))
    }))
}

fn builtin_tz() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let dist = as_scalar(value, "value")?;
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let base = match base {
                RtValue::Pose(id) => id,
                _ => return Err(format!("tz expects a pose, but got {:?}", base)),
            };
            let op = OperationType::OneDofTrans {
                axis: [0.0, 0.0, 1.0],
                dist: dist.clone(),
                constraint_status: ConstraintStatus::Passive,
            };
            let nid = ctx.builder.push_named(None, Node::Operation { op_type: op, previous: base });
            Ok(RtValue::Pose(nid))
        })))
    }))
}

fn builtin_rx() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let angle = as_scalar(value, "value")?;
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let base = match base {
                RtValue::Pose(id) => id,
                _ => return Err("rx expects a pose".into()),
            };
            let op = OperationType::OneDofRot {
                axis: [1.0, 0.0, 0.0],
                angle: angle.clone(),
                constraint_status: ConstraintStatus::Passive,
            };
            let nid = ctx.builder.push_named(None, Node::Operation { op_type: op, previous: base });
            Ok(RtValue::Pose(nid))
        })))
    }))
}

fn builtin_ry() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let angle = as_scalar(value, "value")?;
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let base = match base {
                RtValue::Pose(id) => id,
                _ => return Err("ry expects a pose".into()),
            };
            let op = OperationType::OneDofRot {
                axis: [0.0, 1.0, 0.0],
                angle: angle.clone(),
                constraint_status: ConstraintStatus::Passive,
            };
            let nid = ctx.builder.push_named(None, Node::Operation { op_type: op, previous: base });
            Ok(RtValue::Pose(nid))
        })))
    }))
}

fn builtin_rz() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let angle = as_scalar(value, "value")?;
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let base = match base {
                RtValue::Pose(id) => id,
                _ => return Err("rz expects a pose".into()),
            };
            let op = OperationType::OneDofRot {
                axis: [0.0, 0.0, 1.0],
                angle: angle.clone(),
                constraint_status: ConstraintStatus::Passive,
            };
            let nid = ctx.builder.push_named(None, Node::Operation { op_type: op, previous: base });
            Ok(RtValue::Pose(nid))
        })))
    }))
}

// Free variable versions - automatically create a free variable for the value

fn builtin_txfree() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, base| {
        let base = match base {
            RtValue::Pose(id) => id,
            _ => return Err("txfree expects a pose".into()),
        };
        let dist = ctx.fresh_var();
        ctx.free_vars.insert(dist);
        let op = OperationType::OneDofTrans {
            axis: [1.0, 0.0, 0.0],
            dist: VarRef::Id(dist),
            constraint_status: ConstraintStatus::Passive,
        };
        let nid = ctx.builder.push_named(None, Node::Operation { op_type: op, previous: base });
        Ok(RtValue::Pose(nid))
    }))
}

fn builtin_tyfree() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, base| {
        let base = match base {
            RtValue::Pose(id) => id,
            _ => return Err("tyfree expects a pose".into()),
        };
        let dist = ctx.fresh_var();
        ctx.free_vars.insert(dist);
        let op = OperationType::OneDofTrans {
            axis: [0.0, 1.0, 0.0],
            dist: VarRef::Id(dist),
            constraint_status: ConstraintStatus::Passive,
        };
        let nid = ctx.builder.push_named(None, Node::Operation { op_type: op, previous: base });
        Ok(RtValue::Pose(nid))
    }))
}

fn builtin_tzfree() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, base| {
        let base = match base {
            RtValue::Pose(id) => id,
            _ => return Err("tzfree expects a pose".into()),
        };
        let dist = ctx.fresh_var();
        ctx.free_vars.insert(dist);
        let op = OperationType::OneDofTrans {
            axis: [0.0, 0.0, 1.0],
            dist: VarRef::Id(dist),
            constraint_status: ConstraintStatus::Passive,
        };
        let nid = ctx.builder.push_named(None, Node::Operation { op_type: op, previous: base });
        Ok(RtValue::Pose(nid))
    }))
}

fn builtin_rxfree() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, base| {
        let base = match base {
            RtValue::Pose(id) => id,
            _ => return Err("rxfree expects a pose".into()),
        };
        let angle = ctx.fresh_var();
        ctx.free_vars.insert(angle);
        let op = OperationType::OneDofRot {
            axis: [1.0, 0.0, 0.0],
            angle: VarRef::Id(angle),
            constraint_status: ConstraintStatus::Passive,
        };
        let nid = ctx.builder.push_named(None, Node::Operation { op_type: op, previous: base });
        Ok(RtValue::Pose(nid))
    }))
}

fn builtin_ryfree() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, base| {
        let base = match base {
            RtValue::Pose(id) => id,
            _ => return Err("ryfree expects a pose".into()),
        };
        let angle = ctx.fresh_var();
        ctx.free_vars.insert(angle);
        let op = OperationType::OneDofRot {
            axis: [0.0, 1.0, 0.0],
            angle: VarRef::Id(angle),
            constraint_status: ConstraintStatus::Passive,
        };
        let nid = ctx.builder.push_named(None, Node::Operation { op_type: op, previous: base });
        Ok(RtValue::Pose(nid))
    }))
}

fn builtin_rzfree() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, base| {
        let base = match base {
            RtValue::Pose(id) => id,
            _ => return Err("rzfree expects a pose".into()),
        };
        let angle = ctx.fresh_var();
        ctx.free_vars.insert(angle);
        let op = OperationType::OneDofRot {
            axis: [0.0, 0.0, 1.0],
            angle: VarRef::Id(angle),
            constraint_status: ConstraintStatus::Passive,
        };
        let nid = ctx.builder.push_named(None, Node::Operation { op_type: op, previous: base });
        Ok(RtValue::Pose(nid))
    }))
}

fn op_constraint_status_mut(op: &mut OperationType<VarRef>) -> &mut ConstraintStatus<VarRef> {
    match op {
        OperationType::OneDofRot { constraint_status, .. }
        | OperationType::TwoDofRot { constraint_status, .. }
        | OperationType::ThreeDofRot { constraint_status, .. }
        | OperationType::OneDofTrans { constraint_status, .. }
        | OperationType::TwoDofTrans { constraint_status, .. }
        | OperationType::ThreeDofTrans { constraint_status, .. } => constraint_status,
    }
}

fn op_dof_count(op: &OperationType<VarRef>) -> usize {
    match op {
        OperationType::OneDofRot { .. } | OperationType::OneDofTrans { .. } => 1,
        OperationType::TwoDofRot { .. } | OperationType::TwoDofTrans { .. } => 2,
        OperationType::ThreeDofRot { .. } | OperationType::ThreeDofTrans { .. } => 3,
    }
}

fn builtin_passive() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, pose| {
        let RtValue::Pose(id) = pose else {
            return Err("passive expects a pose".into());
        };
        let Node::Operation { ref mut op_type, .. } = ctx.builder.nodes[id.0] else {
            return Err("passive expects an operation node".into());
        };
        *op_constraint_status_mut(op_type) = ConstraintStatus::Passive;
        Ok(RtValue::Pose(id))
    }))
}

fn builtin_active() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, values| {
        let value_refs: Vec<VarRef> = match values {
            RtValue::List(items) => {
                items.into_iter()
                    .map(|v| as_scalar(v, "active value"))
                    .collect::<Result<Vec<_>, _>>()?
            }
            other => vec![as_scalar(other, "active value")?],
        };
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, pose| {
            let RtValue::Pose(id) = pose else {
                return Err("active expects a pose as second argument".into());
            };
            let Node::Operation { ref mut op_type, .. } = ctx.builder.nodes[id.0] else {
                return Err("active expects an operation node".into());
            };
            let dof = op_dof_count(op_type);
            if value_refs.len() != dof {
                return Err(format!(
                    "active: expected {} value(s) for {}-DOF operation, got {}",
                    dof, dof, value_refs.len()
                ));
            }
            let input = match dof {
                1 => InputType::OneDofInput(value_refs[0].clone()),
                2 => InputType::TwoDofInput(value_refs[0].clone(), value_refs[1].clone()),
                3 => InputType::ThreeDofInput(
                    value_refs[0].clone(),
                    value_refs[1].clone(),
                    value_refs[2].clone(),
                ),
                _ => unreachable!(),
            };
            *op_constraint_status_mut(op_type) = ConstraintStatus::Active(input);
            Ok(RtValue::Pose(id))
        })))
    }))
}

fn builtin_collapse() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx, op1| {
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, op2| {
            let op1_id = match op1 {
                RtValue::Pose(id) => id,
                _ => return Err("collapse expects an operation (pose) as first argument".into()),
            };
            let op2_id = match op2 {
                RtValue::Pose(id) => id,
                _ => return Err("collapse expects an operation (pose) as second argument".into()),
            };

            let pos_node = Node::Position {
                previous: vec![op1_id, op2_id],
            };

            let nid = ctx.builder.push_named(None, pos_node);
            Ok(RtValue::Pose(nid))
        })))
    }))
}

fn builtin_mesh() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, url_arg: RtValue| {
        let url = match url_arg {
            RtValue::Str(s) => s,
            _ => return Err("mesh expects a string URL as first argument".into()),
        };
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, pose: RtValue| {
            let node_id = match pose {
                RtValue::Pose(id) => id,
                _ => return Err("mesh expects a pose as second argument".into()),
            };
            ctx.mesh_attachments.push(MeshAttachment {
                url: url.clone(),
                node_id,
            });
            Ok(RtValue::Pose(node_id))
        })))
    }))
}

fn extract_control_var_ids(items: Vec<RtValue>) -> Result<Vec<(VarId, String)>, String> {
    let mut ids = Vec::new();
    for item in items {
        match item {
            RtValue::Scalar(vid, _, Some(name)) => {
                ids.push((vid, name));
            }
            RtValue::Scalar(_, _, None) => {
                return Err("show: list items must be named variables (use `let name = ...`)".into());
            }
            _ => {
                return Err("show expects a list of scalar variables".into());
            }
        }
    }
    Ok(ids)
}

fn show_impl(ctx: &mut Ctx, control_var_ids: Vec<(VarId, String)>, root_filter: Option<NodeId>, camera_node: Option<NodeId>) -> Result<RtValue, String> {
    // 1. Snapshot the current system state
    let (system, constants, node_spans) = ctx.builder.snapshot();
    let name_map = build_name_map(ctx);
    let resolved = resolve_system(&system, &name_map)?;

    // 2. Auto-solve (same logic as builtin_solve)
    let filtered_constants: Vec<(VarId, f64)> = constants
        .iter()
        .cloned()
        .filter(|(vid, _)| !ctx.free_vars.contains(vid))
        .collect();

    let solved = crate::gradient_solver::solve_system(&resolved, &filtered_constants);
    if !solved.converged {
        ctx.sections.push(OutputSection::Text {
            content: "show: solver did not converge".into(),
            verbose: false,
        });
        return Err("show: solver did not converge".into());
    }

    // Update builder constants and env with solved values
    for (&vid, &val) in &solved.values {
        if !ctx.free_vars.contains(&vid) {
            ctx.builder.upsert_constant(vid, val);
        }
    }

    for value in ctx.env.values_mut() {
        if let RtValue::Scalar(vid, slot, _) = value {
            if let Some(v) = solved.values.get(vid) {
                *slot = Some(*v);
            }
        }
    }
    ctx.last_solved = solved.values.clone();

    let msg = format!("solved: converged, {} variables", solved.values.len());
    ctx.sections.push(OutputSection::Text { content: msg, verbose: true });

    // 3. Build all_values and 3D section
    let all_values = build_value_map(ctx, &constants);
    let (nodes, variables) = crate::output::build_3d_section(
        &resolved, &all_values, &ctx.free_vars, &node_spans, root_filter,
    );

    // 4. Build controls from the control var IDs
    let controls = crate::output::build_controls(
        &control_var_ids, &all_values, &ctx.free_vars,
    );

    // 5. Convert mesh attachments, filtering by root if needed
    let all_mesh_attachments: Vec<MeshAttachmentOutput> = ctx.mesh_attachments
        .iter()
        .map(|ma| MeshAttachmentOutput {
            url: ma.url.clone(),
            node_id: ma.node_id.0,
        })
        .collect();

    let mesh_attachments = if let Some(root) = root_filter {
        let included = crate::output::collect_downstream(&resolved.nodes, root);
        all_mesh_attachments.into_iter().filter(|m| included.contains(&m.node_id)).collect()
    } else {
        all_mesh_attachments
    };

    // 6. Compute camera transform if requested
    let camera = camera_node.map(|cam_id| {
        crate::output::compute_node_transform(&resolved, &all_values, cam_id)
    });

    // 7. Store snapshot for runtime re-solving
    let model_id = ctx.next_model_id;
    ctx.next_model_id += 1;
    ctx.model_snapshots.insert(model_id, ModelSnapshot {
        system: resolved,
        all_values,
        free_vars: ctx.free_vars.clone(),
        node_spans,
        control_var_ids,
        mesh_attachments: mesh_attachments.clone(),
        root_filter,
    });

    // 8. Push Model section
    ctx.sections.push(OutputSection::Model {
        id: model_id,
        nodes,
        variables,
        controls,
        meshes: mesh_attachments,
        camera,
    });


    Ok(RtValue::Unit)
}

fn builtin_show() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value: RtValue| {
        let root = match value {
            RtValue::Pose(node_id) => node_id,
            _ => return Err("show expects a node, e.g. `show myNode []`".into()),
        };
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, value: RtValue| {
            match value {
                RtValue::Pose(camera) => {
                    // Second arg is a camera node — return function waiting for list
                    Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, value: RtValue| {
                        let items = match value {
                            RtValue::List(items) => items,
                            _ => return Err("show <node> <camera> expects a list, e.g. `show root cam []`".into()),
                        };
                        let control_var_ids = extract_control_var_ids(items)?;
                        show_impl(ctx, control_var_ids, Some(root), Some(camera))
                    })))
                }
                RtValue::List(items) => {
                    // Second arg is list — no camera
                    let control_var_ids = extract_control_var_ids(items)?;
                    show_impl(ctx, control_var_ids, Some(root), None)
                }
                _ => Err("show <node> expects a node (camera) or list, e.g. `show myNode []` or `show myNode cam []`".into()),
            }
        })))
    }))
}


fn builtin_animate() -> RtValue {
    // animate fn steps — curried 2-arg
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, func: RtValue| {
        let RtValue::Func(f) = func else {
            return Err("animate expects a function as first argument".into());
        };
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, steps_val: RtValue| {
            let steps = as_const(steps_val, "animate steps")? as usize;
            if steps == 0 {
                return Err("animate: steps must be > 0".into());
            }

            // Save ctx state that the user function will mutate
            let saved_builder = ctx.builder.clone();
            let saved_next_var = ctx.next_var;
            let saved_free_vars = ctx.free_vars.clone();
            let saved_mesh_attachments = ctx.mesh_attachments.clone();
            let saved_last_solved = ctx.last_solved.clone();
            let saved_sections_len = ctx.sections.len();
            let saved_next_model_id = ctx.next_model_id;
            let saved_snapshot_keys: Vec<usize> = ctx.model_snapshots.keys().copied().collect();
            let saved_env = ctx.env.clone();
            let saved_stack = ctx.stack.clone();

            let mut frames = Vec::with_capacity(steps);

            for i in 0..steps {
                // Restore ctx state for each frame
                ctx.builder = saved_builder.clone();
                ctx.next_var = saved_next_var;
                ctx.free_vars = saved_free_vars.clone();
                ctx.mesh_attachments = saved_mesh_attachments.clone();
                ctx.last_solved = saved_last_solved.clone();
                ctx.sections.truncate(saved_sections_len);
                ctx.next_model_id = saved_next_model_id;
                ctx.env = saved_env.clone();
                ctx.stack = saved_stack.clone();
                // Remove any snapshots added by previous frames
                ctx.model_snapshots.retain(|k, _| saved_snapshot_keys.contains(k));

                let t = if steps == 1 { 0.0 } else { i as f64 / (steps - 1) as f64 };
                let t_var = ctx.fresh_var();
                ctx.builder.add_constant(t_var, t);
                let t_val = RtValue::Scalar(t_var, Some(t), None);

                f.call(ctx, t_val)?;

                // Drain Model sections produced by the function call
                let new_sections: Vec<OutputSection> = ctx.sections.drain(saved_sections_len..).collect();
                let mut frame_nodes = Vec::new();
                let mut frame_meshes = Vec::new();
                let mut frame_camera = None;

                for section in new_sections {
                    if let OutputSection::Model { nodes, meshes, camera, .. } = section {
                        frame_nodes.extend(nodes);
                        frame_meshes.extend(meshes);
                        if frame_camera.is_none() {
                            frame_camera = camera;
                        }
                    }
                }

                frames.push(AnimationFrame {
                    nodes: frame_nodes,
                    meshes: frame_meshes,
                    camera: frame_camera,
                });
            }

            // Final restore of ctx state
            ctx.builder = saved_builder;
            ctx.next_var = saved_next_var;
            ctx.free_vars = saved_free_vars;
            ctx.mesh_attachments = saved_mesh_attachments;
            ctx.last_solved = saved_last_solved;
            ctx.sections.truncate(saved_sections_len);
            ctx.next_model_id = saved_next_model_id;
            ctx.env = saved_env;
            ctx.stack = saved_stack;
            ctx.model_snapshots.retain(|k, _| saved_snapshot_keys.contains(k));

            ctx.sections.push(OutputSection::Animation { frames });

            Ok(RtValue::Unit)
        })))
    }))
}

fn builtin_sin() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, value: RtValue| {
        let x = as_const(value, "sin")?;
        let result = x.sin();
        let var_id = ctx.fresh_var();
        ctx.builder.add_constant(var_id, result);
        Ok(RtValue::Scalar(var_id, Some(result), None))
    }))
}

fn builtin_cos() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, value: RtValue| {
        let x = as_const(value, "cos")?;
        let result = x.cos();
        let var_id = ctx.fresh_var();
        ctx.builder.add_constant(var_id, result);
        Ok(RtValue::Scalar(var_id, Some(result), None))
    }))
}

fn builtin_len() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, value: RtValue| {
        let RtValue::List(items) = value else {
            return Err("len expects a list".into());
        };
        let var_id = ctx.fresh_var();
        let n = items.len() as f64;
        ctx.builder.add_constant(var_id, n);
        Ok(RtValue::Scalar(var_id, Some(n), None))
    }))
}

fn builtin_head() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value: RtValue| {
        let RtValue::List(items) = value else {
            return Err("head expects a list".into());
        };
        items.into_iter().next().ok_or("head: empty list".into())
    }))
}

fn builtin_tail() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value: RtValue| {
        let RtValue::List(items) = value else {
            return Err("tail expects a list".into());
        };
        if items.is_empty() {
            return Err("tail: empty list".into());
        }
        Ok(RtValue::List(items.into_iter().skip(1).collect()))
    }))
}

fn builtin_nth() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, list| {
        let RtValue::List(items) = list else {
            return Err("nth expects a list".into());
        };
        Ok(RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, idx| {
            let idx = as_const(idx, "index")?;
            let i = idx as isize;
            if i < 0 || (i as usize) >= items.len() {
                return Err("nth: index out of bounds".into());
            }
            Ok(items[i as usize].clone())
        })))
    }))
}

fn builtin_map() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, func| {
        let RtValue::Func(f) = func else {
            return Err("map expects a function".into());
        };
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, list| {
            let RtValue::List(items) = list else {
                return Err("map expects a list".into());
            };
            let mut out = Vec::with_capacity(items.len());
            for item in items {
                out.push(f.call(ctx, item)?);
            }
            Ok(RtValue::List(out))
        })))
    }))
}

fn builtin_flat_map() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, func| {
        let RtValue::Func(f) = func else {
            return Err("flat_map expects a function".into());
        };
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, list| {
            let RtValue::List(items) = list else {
                return Err("flat_map expects a list".into());
            };
            let mut out = Vec::new();
            for item in items {
                let result = f.call(ctx, item)?;
                match result {
                    RtValue::List(sub) => out.extend(sub),
                    other => out.push(other),
                }
            }
            Ok(RtValue::List(out))
        })))
    }))
}

fn builtin_zip_with() -> RtValue {
    // zip_with f [a, b] [x, y] => [f a x, f b y]
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, func| {
        let RtValue::Func(f) = func else {
            return Err("zip_with expects a function as first argument".into());
        };
        let f_outer = f.clone();
        Ok(RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, list_a| {
            let RtValue::List(items_a) = list_a else {
                return Err("zip_with expects a list as second argument".into());
            };
            let f_inner = f_outer.clone();
            Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, list_b| {
                let RtValue::List(items_b) = list_b else {
                    return Err("zip_with expects a list as third argument".into());
                };
                let len = items_a.len().min(items_b.len());
                let mut out = Vec::with_capacity(len);
                for (a, b) in items_a.iter().zip(items_b.iter()) {
                    let step = f_inner.call(ctx, a.clone())?;
                    let RtValue::Func(step2) = step else {
                        return Err("zip_with expects a curried function (f a b)".into());
                    };
                    out.push(step2.call(ctx, b.clone())?);
                }
                Ok(RtValue::List(out))
            })))
        })))
    }))
}

fn builtin_fold() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, func| {
        let RtValue::Func(f) = func else {
            return Err("fold expects a function".into());
        };
        let f_outer = f.clone();
        Ok(RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, init| {
            let f_inner = f_outer.clone();
            Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, list| {
                let RtValue::List(items) = list else {
                    return Err("fold expects a list".into());
                };
                let mut acc = init.clone();
                for item in items {
                    let step = f_inner.call(ctx, acc)?;
                    let RtValue::Func(step2) = step else {
                        return Err("fold expects a curried function".into());
                    };
                    acc = step2.call(ctx, item)?;
                }
                Ok(acc)
            })))
        })))
    }))
}

fn builtin_scan() -> RtValue {
    // scan f [a, b, c] init => [init, f init a, f (f init a) b, ...]
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, func| {
        let RtValue::Func(f) = func else {
            return Err("scan expects a function as first argument".into());
        };
        let f_outer = f.clone();
        Ok(RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, list| {
            let RtValue::List(items) = list else {
                return Err("scan expects a list as second argument".into());
            };
            let f_inner = f_outer.clone();
            Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, init| {
                let mut acc = init.clone();
                let mut results = vec![acc.clone()];
                for item in items.iter() {
                    let step = f_inner.call(ctx, acc)?;
                    let RtValue::Func(step2) = step else {
                        return Err("scan expects a curried function (f acc elem)".into());
                    };
                    acc = step2.call(ctx, item.clone())?;
                    results.push(acc.clone());
                }
                Ok(RtValue::List(results))
            })))
        })))
    }))
}

fn format_value(value: &RtValue, ctx: &Ctx) -> String {
    match value {
        RtValue::Scalar(vid, val, _) => {
            let resolved = val.or_else(|| ctx.last_solved.get(vid).copied());
            match resolved {
                Some(v) => format!("{}", v),
                None => "?".into(),
            }
        }
        RtValue::Pose(id) => format!("pose({:?})", id),
        RtValue::Func(_) => "<function>".into(),
        RtValue::List(items) => {
            let inner: Vec<String> = items.iter().map(|v| format_value(v, ctx)).collect();
            format!("[{}]", inner.join(", "))
        }
        RtValue::Tuple(items) => {
            let inner: Vec<String> = items.iter().map(|v| format_value(v, ctx)).collect();
            format!("({})", inner.join(", "))
        }
        RtValue::Str(s) => s.clone(),
        RtValue::Unit => "()".into(),
    }
}

fn builtin_printfn() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, value: RtValue| {
        let text = format_value(&value, ctx);
        ctx.sections.push(OutputSection::Text { content: text, verbose: false });
        Ok(RtValue::Unit)
    }))
}

fn builtin_solve() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, value: RtValue| {
        match value {
            RtValue::Unit => {}
            _ => return Err("solve expects unit `()`".into()),
        }

        println!("solve: starting");
        let (system, constants, _node_spans) = ctx.builder.snapshot();
        let name_map = build_name_map(ctx);
        let resolved = resolve_system(&system, &name_map)?;
        let filtered_constants: Vec<(VarId, f64)> = constants
            .into_iter()
            .filter(|(vid, _)| !ctx.free_vars.contains(vid))
            .collect();

        let solved = crate::gradient_solver::solve_system(&resolved, &filtered_constants);
        if !solved.converged {
            let msg = "solve: solver did not converge";
            ctx.sections.push(OutputSection::Text { content: msg.into(), verbose: false });
            return Err(msg.into());
        }

        for (&vid, &val) in &solved.values {
            if !ctx.free_vars.contains(&vid) {
                ctx.builder.upsert_constant(vid, val);
            }
        }

        for value in ctx.env.values_mut() {
            if let RtValue::Scalar(vid, slot, _) = value {
                if let Some(v) = solved.values.get(vid) {
                    *slot = Some(*v);
                }
            }
        }
        ctx.last_solved = solved.values.clone();

        let msg = format!("solved: converged, {} variables", solved.values.len());
        ctx.sections.push(OutputSection::Text { content: msg, verbose: true });
        Ok(RtValue::Unit)
    }))
}


fn builtin_solve_load() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, value: RtValue| {
        let incoming: Vec<VarId> = match value {
            RtValue::List(items) => {
                items
                    .into_iter()
                    .map(|item| match item {
                        RtValue::Scalar(vid, _, _) => Ok(vid),
                        other => Err(format!(
                            "solve_load: expected scalar variable in incoming list, got {:?}",
                            other
                        )),
                    })
                    .collect::<Result<Vec<_>, _>>()?
            }
            RtValue::Unit => vec![],
            _ => return Err("solve_load expects `()` or a list of variables".into()),
        };

        let (system, constants, _node_spans) = ctx.builder.snapshot();
        let name_map = build_name_map(ctx);
        let resolved = resolve_system(&system, &name_map)?;
        let all_values = build_value_map(ctx, &constants);

        let result = crate::loads::compute_reaction_forces(
            &resolved,
            &all_values,
            &ctx.free_vars,
            &incoming,
        )
        .map_err(|e| format!("solve_load: {e}"))?;

        if result.solved_vars.is_empty() {
            let msg = "solve_load: no reaction variables to solve (active constraints need unknown variables)";
            ctx.sections.push(OutputSection::Text { content: msg.into(), verbose: false });
            return Err(msg.into());
        }

        // Write solved reaction values back into env scalars
        for (vid, val) in &result.solved_vars {
            for env_val in ctx.env.values_mut() {
                if let RtValue::Scalar(ev_vid, slot, _) = env_val {
                    if ev_vid == vid {
                        *slot = Some(*val);
                    }
                }
            }
        }

        let msg = format!("solve_load: {} reaction variables solved", result.solved_vars.len());
        ctx.sections.push(OutputSection::Text { content: msg, verbose: true });

        Ok(RtValue::Unit)
    }))
}

fn resolve_scalar(v: &RtValue, ctx: &Ctx) -> Option<f64> {
    match v {
        RtValue::Scalar(_, Some(x), _) => Some(*x),
        RtValue::Scalar(vid, None, _) => ctx.last_solved.get(vid).copied(),
        _ => None,
    }
}

fn plot_data(ctx: &mut Ctx, value: RtValue, labels: Option<Vec<String>>) -> Result<RtValue, String> {
    let RtValue::List(items) = value else {
        return Err("plot expects a list of tuples".into());
    };
    if items.is_empty() {
        return Err("plot: list must not be empty".into());
    }
    // Detect grid input: list of lists of 3-tuples → SurfacePlot3D
    if matches!(&items[0], RtValue::List(_)) {
        let mut rows = Vec::with_capacity(items.len());
        for (ri, row_item) in items.iter().enumerate() {
            let RtValue::List(row) = row_item else {
                return Err(format!("plot: row {} must be a list, got {:?}", ri, row_item));
            };
            let mut row_points = Vec::with_capacity(row.len());
            for (ci, cell) in row.iter().enumerate() {
                let RtValue::Tuple(triple) = cell else {
                    return Err(format!("plot: row {} item {} must be a 3-tuple, got {:?}", ri, ci, cell));
                };
                if triple.len() != 3 {
                    return Err(format!("plot: row {} item {} must be a 3-tuple, got {}-tuple", ri, ci, triple.len()));
                }
                let x = resolve_scalar(&triple[0], ctx)
                    .ok_or_else(|| format!("plot: row {} item {} x must be a resolved scalar", ri, ci))?;
                let y = resolve_scalar(&triple[1], ctx)
                    .ok_or_else(|| format!("plot: row {} item {} y must be a resolved scalar", ri, ci))?;
                let z = resolve_scalar(&triple[2], ctx)
                    .ok_or_else(|| format!("plot: row {} item {} z must be a resolved scalar", ri, ci))?;
                row_points.push([x, y, z]);
            }
            rows.push(row_points);
        }
        ctx.sections.push(OutputSection::SurfacePlot3D { rows, labels });
        return Ok(RtValue::Unit);
    }
    // Detect tuple size from first element
    let first_len = match &items[0] {
        RtValue::Tuple(t) => t.len(),
        _ => return Err(format!("plot: item 0 must be a tuple, got {:?}", items[0])),
    };
    match first_len {
        2 => {
            let mut points = Vec::with_capacity(items.len());
            for (i, item) in items.iter().enumerate() {
                let RtValue::Tuple(pair) = item else {
                    return Err(format!("plot: item {} must be a tuple, got {:?}", i, item));
                };
                if pair.len() != 2 {
                    return Err(format!("plot: item {} must be a 2-tuple, got {}-tuple", i, pair.len()));
                }
                let x = resolve_scalar(&pair[0], ctx)
                    .ok_or_else(|| format!("plot: item {} x must be a resolved scalar", i))?;
                let y = resolve_scalar(&pair[1], ctx)
                    .ok_or_else(|| format!("plot: item {} y must be a resolved scalar", i))?;
                points.push([x, y]);
            }
            ctx.sections.push(OutputSection::Plot { points, labels });
        }
        3 => {
            let mut points = Vec::with_capacity(items.len());
            for (i, item) in items.iter().enumerate() {
                let RtValue::Tuple(triple) = item else {
                    return Err(format!("plot: item {} must be a tuple, got {:?}", i, item));
                };
                if triple.len() != 3 {
                    return Err(format!("plot: item {} must be a 3-tuple, got {}-tuple", i, triple.len()));
                }
                let x = resolve_scalar(&triple[0], ctx)
                    .ok_or_else(|| format!("plot: item {} x must be a resolved scalar", i))?;
                let y = resolve_scalar(&triple[1], ctx)
                    .ok_or_else(|| format!("plot: item {} y must be a resolved scalar", i))?;
                let z = resolve_scalar(&triple[2], ctx)
                    .ok_or_else(|| format!("plot: item {} z must be a resolved scalar", i))?;
                points.push([x, y, z]);
            }
            ctx.sections.push(OutputSection::Plot3D { points, labels });
        }
        n => {
            return Err(format!("plot: expected 2-tuples or 3-tuples, got {}-tuple", n));
        }
    }
    Ok(RtValue::Unit)
}

fn builtin_plot() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, value: RtValue| {
        // If the argument is a list of strings, treat as labels and return curried function
        if let RtValue::List(ref items) = value {
            if !items.is_empty() && matches!(&items[0], RtValue::Str(_)) {
                let labels: Vec<String> = items.iter().filter_map(|v| {
                    if let RtValue::Str(s) = v { Some(s.clone()) } else { None }
                }).collect();
                return Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, data: RtValue| {
                    plot_data(ctx, data, Some(labels.clone()))
                })));
            }
        }
        plot_data(ctx, value, None)
    }))
}

fn builtin_range() -> RtValue {
    // range start end count
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, start_val| {
        let start = as_const(start_val, "range start")?;
        Ok(RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, end_val| {
            let end = as_const(end_val, "range end")?;
            Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, count_val| {
                let count = as_const(count_val, "range count")? as usize;
                if count < 2 {
                    return Err("range: count must be at least 2".into());
                }
                let step = (end - start) / (count - 1) as f64;
                let mut items = Vec::with_capacity(count);
                for i in 0..count {
                    let v = start + step * i as f64;
                    let vid = ctx.fresh_var();
                    ctx.builder.add_constant(vid, v);
                    items.push(RtValue::Scalar(vid, Some(v), None));
                }
                Ok(RtValue::List(items))
            })))
        })))
    }))
}

fn build_name_map(ctx: &Ctx) -> HashMap<String, VarId> {
    ctx.env
        .iter()
        .filter_map(|(name, value)| {
            if let RtValue::Scalar(vid, _, _) = value {
                Some((name.clone(), *vid))
            } else {
                None
            }
        })
        .collect()
}

fn build_value_map(ctx: &Ctx, constants: &[(VarId, f64)]) -> HashMap<VarId, f64> {
    let mut values: HashMap<VarId, f64> = constants.iter().cloned().collect();
    for (vid, v) in &ctx.last_solved {
        values.insert(*vid, *v);
    }
    for value in ctx.env.values() {
        if let RtValue::Scalar(vid, Some(v), _) = value {
            values.insert(*vid, *v);
        }
    }
    values
}

fn resolve_system(system: &System<VarRef>, name_map: &HashMap<String, VarId>) -> Result<System<VarId>, String> {
    let mut nodes = Vec::with_capacity(system.nodes.len());
    for node in &system.nodes {
        let resolved = match node {
            Node::Position { previous } => Node::Position { previous: previous.clone() },
            Node::Operation { op_type, previous } => {
                let op_type = resolve_op(op_type, name_map)?;
                Node::Operation { op_type, previous: *previous }
            }
        };
        nodes.push(resolved);
    }
    Ok(System::new(
        nodes,
        system.node_names.clone(),
        system.var_names.clone(),
    ))
}

fn resolve_var(var: &VarRef, name_map: &HashMap<String, VarId>) -> Result<VarId, String> {
    match var {
        VarRef::Id(id) => Ok(*id),
        VarRef::Name(name) => name_map
            .get(name)
            .copied()
            .ok_or_else(|| format!("unbound variable name '{}'", name)),
    }
}

fn resolve_input(input: &InputType<VarRef>, name_map: &HashMap<String, VarId>) -> Result<InputType<VarId>, String> {
    Ok(match input {
        InputType::OneDofInput(a) => InputType::OneDofInput(resolve_var(a, name_map)?),
        InputType::TwoDofInput(a, b) => InputType::TwoDofInput(
            resolve_var(a, name_map)?,
            resolve_var(b, name_map)?,
        ),
        InputType::ThreeDofInput(a, b, c) => InputType::ThreeDofInput(
            resolve_var(a, name_map)?,
            resolve_var(b, name_map)?,
            resolve_var(c, name_map)?,
        ),
    })
}

fn resolve_op(op: &OperationType<VarRef>, name_map: &HashMap<String, VarId>) -> Result<OperationType<VarId>, String> {
    Ok(match op {
        OperationType::OneDofRot { axis, angle, constraint_status } => OperationType::OneDofRot {
            axis: *axis,
            angle: resolve_var(angle, name_map)?,
            constraint_status: match constraint_status {
                ConstraintStatus::Passive => ConstraintStatus::Passive,
                ConstraintStatus::Active(input) => {
                    ConstraintStatus::Active(resolve_input(input, name_map)?)
                }
            },
        },
        OperationType::TwoDofRot { a, b, constraint_status } => OperationType::TwoDofRot {
            a: resolve_var(a, name_map)?,
            b: resolve_var(b, name_map)?,
            constraint_status: match constraint_status {
                ConstraintStatus::Passive => ConstraintStatus::Passive,
                ConstraintStatus::Active(input) => {
                    ConstraintStatus::Active(resolve_input(input, name_map)?)
                }
            },
        },
        OperationType::ThreeDofRot { a, b, c, constraint_status } => OperationType::ThreeDofRot {
            a: resolve_var(a, name_map)?,
            b: resolve_var(b, name_map)?,
            c: resolve_var(c, name_map)?,
            constraint_status: match constraint_status {
                ConstraintStatus::Passive => ConstraintStatus::Passive,
                ConstraintStatus::Active(input) => {
                    ConstraintStatus::Active(resolve_input(input, name_map)?)
                }
            },
        },
        OperationType::OneDofTrans { axis, dist, constraint_status } => OperationType::OneDofTrans {
            axis: *axis,
            dist: resolve_var(dist, name_map)?,
            constraint_status: match constraint_status {
                ConstraintStatus::Passive => ConstraintStatus::Passive,
                ConstraintStatus::Active(input) => {
                    ConstraintStatus::Active(resolve_input(input, name_map)?)
                }
            },
        },
        OperationType::TwoDofTrans { a, b, constraint_status } => OperationType::TwoDofTrans {
            a: resolve_var(a, name_map)?,
            b: resolve_var(b, name_map)?,
            constraint_status: match constraint_status {
                ConstraintStatus::Passive => ConstraintStatus::Passive,
                ConstraintStatus::Active(input) => {
                    ConstraintStatus::Active(resolve_input(input, name_map)?)
                }
            },
        },
        OperationType::ThreeDofTrans { a, b, c, constraint_status } => OperationType::ThreeDofTrans {
            a: resolve_var(a, name_map)?,
            b: resolve_var(b, name_map)?,
            c: resolve_var(c, name_map)?,
            constraint_status: match constraint_status {
                ConstraintStatus::Passive => ConstraintStatus::Passive,
                ConstraintStatus::Active(input) => {
                    ConstraintStatus::Active(resolve_input(input, name_map)?)
                }
            },
        },
    })
}

fn define_origin(ctx: &mut Ctx) -> NodeId {
    ctx.builder.push_named(Some("origin".into()), Node::Position { previous: vec![] })
}

pub fn initial_ctx() -> Ctx {
    let mut ctx = Ctx::new();

    let origin_id = define_origin(&mut ctx);
    ctx.env.insert("origin".into(), RtValue::Pose(origin_id));
    ctx.env.insert("ori".into(), RtValue::Pose(origin_id));

    let pi_vid = ctx.fresh_var();
    ctx.builder.add_constant(pi_vid, std::f64::consts::PI);
    ctx.env.insert("PI".into(), RtValue::Scalar(pi_vid, Some(std::f64::consts::PI), None));

    ctx.env.insert("unknown".into(), builtin_unknown());
    ctx.env.insert("linear_translation".into(), builtin_linear_translation());
    ctx.env.insert("one_dof_rotation".into(), builtin_one_dof_rotation());
    ctx.env.insert("two_dof_rotation".into(), builtin_two_dof_rotation());
    ctx.env.insert("rxy".into(), builtin_two_dof_rotation());
    ctx.env.insert("three_dof_rotation".into(), builtin_three_dof_rotation());
    ctx.env.insert("rxyz".into(), builtin_three_dof_rotation());
    ctx.env.insert("two_dof_translation".into(), builtin_two_dof_translation());
    ctx.env.insert("txy".into(), builtin_two_dof_translation());
    ctx.env.insert("three_dof_translation".into(), builtin_three_dof_translation());
    ctx.env.insert("txyz".into(), builtin_three_dof_translation());
    ctx.env.insert("tx".into(), builtin_tx());
    ctx.env.insert("ty".into(), builtin_ty());
    ctx.env.insert("tz".into(), builtin_tz());
    ctx.env.insert("rx".into(), builtin_rx());
    ctx.env.insert("ry".into(), builtin_ry());
    ctx.env.insert("rz".into(), builtin_rz());
    ctx.env.insert("txfree".into(), builtin_txfree());
    ctx.env.insert("tyfree".into(), builtin_tyfree());
    ctx.env.insert("tzfree".into(), builtin_tzfree());
    ctx.env.insert("rxfree".into(), builtin_rxfree());
    ctx.env.insert("ryfree".into(), builtin_ryfree());
    ctx.env.insert("rzfree".into(), builtin_rzfree());
    ctx.env.insert("passive".into(), builtin_passive());
    ctx.env.insert("active".into(), builtin_active());
    ctx.env.insert("collapse".into(), builtin_collapse());
    ctx.env.insert("mesh".into(), builtin_mesh());
    ctx.env.insert("show".into(), builtin_show());
    ctx.env.insert("sin".into(), builtin_sin());
    ctx.env.insert("cos".into(), builtin_cos());
    ctx.env.insert("len".into(), builtin_len());
    ctx.env.insert("head".into(), builtin_head());
    ctx.env.insert("first".into(), builtin_head());
    ctx.env.insert("last".into(), RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, list| {
        let RtValue::List(items) = list else {
            return Err("last expects a list".into());
        };
        items.into_iter().last().ok_or_else(|| "last: empty list".into())
    })));
    ctx.env.insert("join".into(), RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, list_a| {
        let RtValue::List(mut items_a) = list_a else {
            return Err("join expects a list as first argument".into());
        };
        Ok(RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, list_b| {
            let RtValue::List(items_b) = list_b else {
                return Err("join expects a list as second argument".into());
            };
            let mut out = items_a.clone();
            out.extend(items_b);
            Ok(RtValue::List(out))
        })))
    })));
    ctx.env.insert("app".into(), RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, arg| {
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, func| {
            let RtValue::Func(f) = func else {
                return Err("app expects a function as second argument".into());
            };
            f.call(ctx, arg.clone())
        })))
    })));
    ctx.env.insert("tail".into(), builtin_tail());
    ctx.env.insert("nth".into(), builtin_nth());
    ctx.env.insert("id".into(), RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, x| Ok(x))));
    ctx.env.insert("rev".into(), RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, list| {
        let RtValue::List(mut items) = list else {
            return Err("rev expects a list".into());
        };
        items.reverse();
        Ok(RtValue::List(items))
    })));
    ctx.env.insert("drop".into(), RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, n| {
        let count = as_const(n, "drop count")? as usize;
        Ok(RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, list| {
            let RtValue::List(items) = list else {
                return Err("drop expects a list as second argument".into());
            };
            let start = count.min(items.len());
            Ok(RtValue::List(items[start..].to_vec()))
        })))
    })));
    ctx.env.insert("cons".into(), RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, elem| {
        Ok(RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, list| {
            let RtValue::List(mut items) = list else {
                return Err("cons expects a list as second argument".into());
            };
            items.insert(0, elem.clone());
            Ok(RtValue::List(items))
        })))
    })));
    ctx.env.insert("snoc".into(), RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, elem| {
        Ok(RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, list| {
            let RtValue::List(mut items) = list else {
                return Err("snoc expects a list as second argument".into());
            };
            items.push(elem.clone());
            Ok(RtValue::List(items))
        })))
    })));
    ctx.env.insert("repeat".into(), RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, n| {
        let count = as_const(n, "repeat count")? as usize;
        Ok(RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, elem| {
            Ok(RtValue::List(vec![elem; count]))
        })))
    })));
    ctx.env.insert("fork".into(), RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, f| {
        let RtValue::Func(f) = f else {
            return Err("fork expects a function as first argument".into());
        };
        let f_outer = f.clone();
        Ok(RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, g| {
            let RtValue::Func(g) = g else {
                return Err("fork expects a function as second argument".into());
            };
            let f_inner = f_outer.clone();
            Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, x| {
                let a = f_inner.call(ctx, x.clone())?;
                ctx.stack.push(a);
                g.call(ctx, x)
            })))
        })))
    })));
    ctx.env.insert("map".into(), builtin_map());
    ctx.env.insert("flat_map".into(), builtin_flat_map());
    ctx.env.insert("fold".into(), builtin_fold());
    ctx.env.insert("scan".into(), builtin_scan());
    ctx.env.insert("zip_with".into(), builtin_zip_with());
    ctx.env.insert("printfn".into(), builtin_printfn());
    ctx.env.insert("solve".into(), builtin_solve());
    ctx.env.insert("solve_load".into(), builtin_solve_load());
    ctx.env.insert("plot".into(), builtin_plot());
    ctx.env.insert("range".into(), builtin_range());
    ctx.env.insert("animate".into(), builtin_animate());

    ctx
}

pub fn eval_to_sections(program: &Program) -> Result<(Vec<OutputSection>, HashMap<usize, ModelSnapshot>), String> {
    let mut ctx = initial_ctx();
    eval_program(&mut ctx, program)?;
    Ok((ctx.sections, ctx.model_snapshots))
}

pub fn eval_to_system(program: &Program) -> Result<(System<VarRef>, Vec<(VarId, f64)>), String> {
    let mut ctx = initial_ctx();
    eval_program(&mut ctx, program)?;
    Ok(ctx.builder.finish())
}

pub fn eval_program(ctx: &mut Ctx, prog: &Program) -> Result<(), String> {
    for item in &prog.items {
        eval_item(ctx, item)?;
    }
    Ok(())
}

fn eval_item(ctx: &mut Ctx, item: &Item) -> Result<(), String> {
    match item {
        Item::Let(lb) => {
            let val = eval_expr(ctx, &lb.node.value)?;
            let name = lb.node.name.name.clone();

            // If rebinding an existing scalar name, update the original VarId's
            // constant so that nodes already referencing it see the new value.
            let val = match (&val, ctx.env.get(&name)) {
                (RtValue::Scalar(_, Some(new_value), _), Some(RtValue::Scalar(old_vid, _, _))) => {
                    let old_vid = *old_vid;
                    ctx.builder.upsert_constant(old_vid, *new_value);
                    RtValue::Scalar(old_vid, Some(*new_value), Some(name.clone()))
                }
                _ => {
                    match &val {
                        RtValue::Scalar(var_id, _, _) => { ctx.builder.name_var(*var_id, name.clone()); }
                        RtValue::Pose(node_id) => { ctx.builder.name_node(*node_id, name.clone()); }
                        _ => {}
                    }
                    match val {
                        RtValue::Scalar(var_id, value, _) => RtValue::Scalar(var_id, value, Some(name.clone())),
                        other => other,
                    }
                }
            };
            ctx.env.insert(name, val);
            Ok(())
        }
        Item::Expr(e) => {
            let val = eval_expr(ctx, e)?;
            ctx.stack.push(val);
            Ok(())
        }
        Item::Dup(_) => {
            let v = ctx.stack.last().cloned().ok_or("dup: stack underflow")?;
            ctx.stack.push(v);
            Ok(())
        }
        Item::Swap(_) => {
            if ctx.stack.len() < 2 {
                return Err("swap: stack underflow (need at least 2 elements)".into());
            }
            let len = ctx.stack.len();
            ctx.stack.swap(len - 1, len - 2);
            Ok(())
        }
        Item::Rotate(_) => {
            if ctx.stack.len() < 3 {
                return Err("rotate: stack underflow (need at least 3 elements)".into());
            }
            let len = ctx.stack.len();
            let a = ctx.stack.remove(len - 3);
            ctx.stack.push(a);
            Ok(())
        }
    }
}

fn eval_expr(ctx: &mut Ctx, e: &S<Expr>) -> Result<RtValue, String> {
    match &e.node {
        Expr::Literal(Literal::Number(x)) => {
            let var_id = ctx.fresh_var();
            ctx.builder.add_constant(var_id, *x);
            Ok(RtValue::Scalar(var_id, Some(*x), None))
        }
        Expr::Literal(Literal::String(s)) => {
            Ok(RtValue::Str(s.to_string()))
        }
        Expr::Literal(Literal::Unit) => Ok(RtValue::Unit),

        Expr::Variable(id) => ctx.env.get(&id.name).cloned()
            .ok_or_else(|| format!("unknown identifier '{}'", id.name)),

        Expr::Path(parts) => {
            if parts.len() == 1 {
                let id = &parts[0];
                ctx.env.get(&id.name).cloned()
                    .ok_or_else(|| format!("unknown identifier '{}'", id.name))
            } else {
                Err("Path/module lookup not implemented yet".into())
            }
        }

        Expr::StackTop => ctx.stack.pop().ok_or("stack underflow on '.'".into()),

        Expr::Lambda(param, body) => {
            let captured_env = ctx.env.clone();
            let param_name = param.name.clone();
            let body = body.clone();

            Ok(RtValue::Func(RtFunc::new(move |ctx2: &mut Ctx, arg: RtValue| {
                let saved = ctx2.env.clone();
                ctx2.env = captured_env.clone();
                ctx2.env.insert(param_name.clone(), arg);
                let out = eval_expr(ctx2, &body);
                ctx2.env = saved;
                out
            })))
        }

        Expr::Apply(f, x) => {
            let fv = eval_expr(ctx, f)?;
            let xv = eval_expr(ctx, x)?;
            let mut accumulated = match &fv {
                RtValue::Func(rf) => rf.apply_spans.clone(),
                _ => vec![],
            };
            accumulated.push((e.span.start, e.span.end));
            let prev_spans = std::mem::replace(&mut ctx.builder.current_spans, accumulated.clone());
            let result = match fv {
                RtValue::Func(fun) => fun.call(ctx, xv),
                _ => Err("attempted to apply a non-function".into()),
            };
            ctx.builder.current_spans = prev_spans;
            result.map(|v| match v {
                RtValue::Func(rf) => RtValue::Func(rf.with_spans(accumulated)),
                other => other,
            })
        }

        Expr::Block(block_prog) => {
            let saved_env = ctx.env.clone();
            eval_program(ctx, block_prog)?;
            ctx.env = saved_env;
            ctx.stack.pop().ok_or("block produced no value".into())
        }
        Expr::List(items) => {
            let mut values = Vec::with_capacity(items.len());
            for item in items {
                values.push(eval_expr(ctx, item)?);
            }
            Ok(RtValue::List(values))
        }
        Expr::Tuple(items) => {
            let mut values = Vec::with_capacity(items.len());
            for item in items {
                values.push(eval_expr(ctx, item)?);
            }
            Ok(RtValue::Tuple(values))
        }

        Expr::Infix { lhs, rhs, op } => {
            match op {
                InfixOp::Pipe => {
                    // a |> f  ≡  f a
                    let a = eval_expr(ctx, lhs)?;
                    let fv = eval_expr(ctx, rhs)?;
                    match fv {
                        RtValue::Func(fun) => fun.call(ctx, a),
                        _ => Err("right side of |> must be a function".into()),
                    }
                }
                InfixOp::Compose => {
                    // f >> g  ≡  fun x -> g (f x)
                    let fv = eval_expr(ctx, lhs)?;
                    let gv = eval_expr(ctx, rhs)?;
                    match (fv, gv) {
                        (RtValue::Func(f), RtValue::Func(g)) => {
                            Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, x: RtValue| {
                                let mid = f.call(ctx, x)?;
                                g.call(ctx, mid)
                            })))
                        }
                        _ => Err("both sides of >> must be functions".into()),
                    }
                }
                _ => {
                    let a = eval_expr(ctx, lhs)?;
                    let b = eval_expr(ctx, rhs)?;
                    let ax = as_const(a, "lhs")?;
                    let bx = as_const(b, "rhs")?;
                    let out = match op {
                        InfixOp::Add => ax + bx,
                        InfixOp::Sub => ax - bx,
                        InfixOp::Mul => ax * bx,
                        InfixOp::Div => ax / bx,
                        _ => unreachable!(),
                    };
                    let var_id = ctx.fresh_var();
                    ctx.builder.add_constant(var_id, out);
                    Ok(RtValue::Scalar(var_id, Some(out), None))
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{OperationType, NodeId, VarId, VarRef, ConstraintStatus};

    fn sp<T>(node: T) -> S<T> {
        S {
            node,
            span: Span { start: 0, end: 0 },
        }
    }

    fn ident(name: &str) -> Ident {
        Ident {
            name: name.to_string(),
            span: Span { start: 0, end: 0 },
        }
    }

    fn var(name: &str) -> S<Expr> {
        sp(Expr::Variable(ident(name)))
    }

    fn num(x: f64) -> S<Expr> {
        sp(Expr::Literal(Literal::Number(x)))
    }

    fn unit() -> S<Expr> {
        sp(Expr::Literal(Literal::Unit))
    }

    fn apply(func: S<Expr>, arg: S<Expr>) -> S<Expr> {
        sp(Expr::Apply(Box::new(func), Box::new(arg)))
    }

    #[test]
    fn test_variable_and_node_naming() {
        use crate::dsl_parser;

        let source = r#"
let myVar = ?
let myNode = tx ? origin
"#;
        let program = dsl_parser::parse(source).expect("parse should succeed");
        let (system, _constants) = eval_to_system(&program).expect("eval should succeed");

        assert!(system.var_names.values().any(|name| name == "myVar"),
                "myVar should be in var_names");

        let my_node_found = system.node_names.values().any(|name| name == "myNode");
        assert!(my_node_found, "myNode should be named in the system");

        let origin_found = system.node_names.values().any(|name| name == "origin");
        assert!(origin_found, "origin should be named in the system");
    }

    #[test]
    fn builds_model_with_translation() {
        // let d = unknown ()
        let unknown_call = apply(var("unknown"), unit());
        let let_d = Item::Let(sp(LetBinding { name: ident("d"), value: unknown_call }));

        // let move = linear_translation 1 0 0 d
        let lt = var("linear_translation");
        let lt1 = apply(lt, num(1.0));
        let lt2 = apply(lt1, num(0.0));
        let lt3 = apply(lt2, num(0.0));
        let lt4 = apply(lt3, var("d")); // value argument: d (unknown)
        let let_move = Item::Let(sp(LetBinding { name: ident("move"), value: lt4 }));

        // move origin
        let move_origin = Item::Expr(apply(var("move"), var("origin")));

        let program = Program {
            items: vec![let_d, let_move, move_origin],
        };

        let (sys, _constants) = eval_to_system(&program).expect("eval_to_system failed");

        // We expect 2 nodes: origin position + one operation node
        assert_eq!(sys.nodes.len(), 2);

        // Node 0: origin position
        match &sys.nodes[0] {
            Node::Position { previous } => {
                assert!(previous.is_empty());
            }
            other => panic!("expected origin Position node, got {:?}", other),
        }

        // Node 1: operation one-dof translation, previous = 0
        match &sys.nodes[1] {
            Node::Operation { op_type, previous } => {
                assert_eq!(*previous, NodeId(0));
                match op_type {
                    OperationType::OneDofTrans { axis, dist, constraint_status } => {
                        assert_eq!(axis, &[1.0, 0.0, 0.0]);
                        // dist is name-bound to "d"
                        assert_eq!(dist, &VarRef::Name("d".into()));
                        assert_eq!(constraint_status, &ConstraintStatus::Passive);
                    }
                    other => panic!("expected OneDofTrans, got {:?}", other),
                }
            }
            other => panic!("expected Operation node, got {:?}", other),
        }
    }

    #[test]
    fn curried_fun_with_map() {
        use crate::dsl_parser;

        // Multi-param fun auto-curries: `fun x y -> body end` → Lambda(x, Lambda(y, body))
        // Partial application `f 1.0` yields a function, then map applies it.
        let source = r#"
let f = fun x y -> (x, y) end
map (f 1.0) [2.0; 3.0] |> plot
"#;
        let program = dsl_parser::parse(source).expect("parse failed");
        let (sections, _) = eval_to_sections(&program).expect("eval failed");

        let plot = sections.iter().find(|s| matches!(s, OutputSection::Plot { .. }));
        assert!(plot.is_some(), "expected a Plot section, got: {:?}", sections);
        if let Some(OutputSection::Plot { points, .. }) = plot {
            assert_eq!(points.len(), 2);
            assert!((points[0][0] - 1.0).abs() < 1e-10);
            assert!((points[0][1] - 2.0).abs() < 1e-10);
            assert!((points[1][0] - 1.0).abs() < 1e-10);
            assert!((points[1][1] - 3.0).abs() < 1e-10);
        }
    }

    #[test]
    fn flat_map_2d_grid_to_plot3d() {
        use crate::dsl_parser;

        // flat_map needs its function as a let-binding since inline `fun` is not
        // supported in expression position. Inner function via curried multi-param.
        let source = r#"
let f = fun x y -> (x, y, x) end
let xs = [1.0; 2.0]
let row = fun x -> map (f x) xs end
flat_map row xs |> plot
"#;
        let program = dsl_parser::parse(source).expect("parse failed");
        let (sections, _) = eval_to_sections(&program).expect("eval failed");

        let plot3d = sections.iter().find(|s| matches!(s, OutputSection::Plot3D { .. }));
        assert!(plot3d.is_some(), "expected a Plot3D section, got: {:?}", sections);
        if let Some(OutputSection::Plot3D { points, .. }) = plot3d {
            assert_eq!(points.len(), 4); // 2×2 grid
            // (1,1,1), (1,2,1), (2,1,2), (2,2,2)
            assert!((points[0][0] - 1.0).abs() < 1e-10);
            assert!((points[0][1] - 1.0).abs() < 1e-10);
            assert!((points[0][2] - 1.0).abs() < 1e-10);
            assert!((points[3][0] - 2.0).abs() < 1e-10);
            assert!((points[3][1] - 2.0).abs() < 1e-10);
            assert!((points[3][2] - 2.0).abs() < 1e-10);
        }
    }

    #[test]
    fn nested_fun_in_let_body_parses() {
        use crate::dsl_parser;

        // Nested `fun` inside another fun body works because the body
        // is parsed as block items, and `let ... = fun ... end` is a valid item.
        let source = r#"
let f = fun a1 ->
    let g = fun a2 -> (a1, a2) end
    g
end
map (f 1.0) [2.0; 3.0] |> plot
"#;
        let program = dsl_parser::parse(source).expect("parse failed");
        let (sections, _) = eval_to_sections(&program).expect("eval failed");

        let plot = sections.iter().find(|s| matches!(s, OutputSection::Plot { .. }));
        assert!(plot.is_some(), "expected a Plot section, got: {:?}", sections);
        if let Some(OutputSection::Plot { points, .. }) = plot {
            assert_eq!(points.len(), 2);
            assert!((points[0][0] - 1.0).abs() < 1e-10);
            assert!((points[0][1] - 2.0).abs() < 1e-10);
        }
    }

    #[test]
    fn plot_grid_of_3tuples_produces_surface3d() {
        use crate::dsl_parser;
        let source = r#"
let f = fun x y -> (x, y, x) end
let xs = range 0.0 2.0 3
let row = fun x -> map (f x) xs end
map row xs |> plot
"#;
        let program = dsl_parser::parse(source).expect("parse failed");
        let (sections, _) = eval_to_sections(&program).expect("eval failed");

        let surface = sections.iter().find(|s| matches!(s, OutputSection::SurfacePlot3D { .. }));
        assert!(surface.is_some(), "expected a SurfacePlot3D section, got: {:?}", sections);
        if let Some(OutputSection::SurfacePlot3D { rows, .. }) = surface {
            assert_eq!(rows.len(), 3, "expected 3 rows");
            assert_eq!(rows[0].len(), 3, "expected 3 columns per row");
            // First point: f(0,0) = (0,0,0)
            assert!((rows[0][0][0]).abs() < 1e-10);
            assert!((rows[0][0][1]).abs() < 1e-10);
            assert!((rows[0][0][2]).abs() < 1e-10);
        }
    }

    #[test]
    fn surface3d_json_format() {
        use crate::dsl_parser;
        let source = r#"
let f = fun x y -> (x, y, x) end
let xs = range 0.0 1.0 3
let row = fun x -> map (f x) xs end
map row xs |> plot
"#;
        let program = dsl_parser::parse(source).expect("parse failed");
        let (sections, _) = eval_to_sections(&program).expect("eval failed");
        let json = serde_json::to_string_pretty(&sections).unwrap();
        println!("{}", json);
        assert!(json.contains("surface3d"));
    }

    #[test]
    fn mesh_attachment_appears_in_show_output() {
        use crate::dsl_parser;

        let source = r#"
tx 0.1 origin
mesh "http://localhost:8080/end.gltf" pop
show origin []
"#;
        let program = dsl_parser::parse(source).expect("parse failed");
        let (sections, snapshots) = eval_to_sections(&program).expect("eval failed");
        let json = serde_json::to_string_pretty(&sections).unwrap();
        println!("{}", json);

        let model = sections.iter().find(|s| matches!(s, OutputSection::Model { .. }));
        assert!(model.is_some(), "expected a Model section");
        if let Some(OutputSection::Model { meshes, .. }) = model {
            assert!(!meshes.is_empty(), "expected mesh attachments in Model section");
            assert_eq!(meshes[0].url, "http://localhost:8080/end.gltf");
            assert_eq!(meshes[0].node_id, 1); // node after origin
        }

        // Also check snapshot has the mesh
        let snapshot = snapshots.get(&0).expect("snapshot 0");
        assert!(!snapshot.mesh_attachments.is_empty(), "expected mesh attachments in snapshot");
    }

    #[test]
    fn collapse_then_tz_gives_correct_position() {
        use crate::dsl_parser;

        let source = r#"
txfree origin |> tyfree

tx 0.1 origin |> ty 0.1

collapse pop pop

tz 0.1 pop

show origin []
"#;
        let program = dsl_parser::parse(source).expect("parse failed");
        let (sections, _) = eval_to_sections(&program).expect("eval failed");

        let model = sections.iter().find(|s| matches!(s, OutputSection::Model { .. }));
        assert!(model.is_some(), "expected a Model section");
        if let Some(OutputSection::Model { nodes, .. }) = model {
            // The last node should be the tz 0.1 applied after the collapse
            let last = nodes.last().expect("should have nodes");
            let [x, y, z] = last.transform.pos;
            assert!((x - 0.1).abs() < 1e-6, "expected x ≈ 0.1, got {x}");
            assert!((y - 0.1).abs() < 1e-6, "expected y ≈ 0.1, got {y}");
            assert!((z - 0.1).abs() < 1e-6, "expected z ≈ 0.1, got {z}");
        }
    }
}
