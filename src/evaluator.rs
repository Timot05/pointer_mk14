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
    Drop(Span),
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
pub enum InfixOp { Add, Sub, Mul, Div }

#[derive(Clone, Debug)]
pub struct LetBinding { pub name: Ident, pub value: S<Expr> }

pub type Block = Program;

// Evaluator

use crate::elements::{axes2d, Line};
use crate::model::{System, Node, OperationType, NodeId, VarId, VarRef, ConstraintStatus, InputType};
use std::{collections::{HashMap, HashSet}, rc::Rc, fmt, sync::{Arc, Mutex}};

// Runtime value types
#[derive(Clone)]
pub enum RtValue {
    Scalar(VarId, Option<f64>, Option<String>),  // (id, Some(v)) = constant, (id, None) = unknown
    Pose(NodeId),
    Func(Rc<dyn Fn(&mut Ctx, RtValue) -> Result<RtValue, String>>),
    List(Vec<RtValue>),
    Tuple(Vec<RtValue>),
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
            RtValue::Unit => write!(f, "Unit"),
        }
    }
}

// Context for the evaluator
pub struct Ctx {
    pub env: HashMap<String, RtValue>,
    pub stack: Vec<RtValue>,
    pub builder: ModelBuilder,
    pub next_var: usize,
    pub free_vars: HashSet<VarId>,
    pub last_solved: HashMap<VarId, f64>,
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
    nodes: Vec<Node>,
    node_names: HashMap<NodeId, String>,
    var_names: HashMap<VarId, String>,
    constants: Vec<(VarId, f64)>,
}

impl ModelBuilder {
    pub fn new() -> Self {
        Self {
            nodes: vec![],
            node_names: HashMap::new(),
            var_names: HashMap::new(),
            constants: vec![],
        }
    }

    pub fn push_named(&mut self, name: Option<String>, node: Node) -> NodeId {
        let id = NodeId(self.nodes.len());
        self.nodes.push(node);
        if let Some(n) = name {
            self.node_names.insert(id, n);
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

    pub fn finish(self) -> (System, Vec<(VarId, f64)>) {
        let system = System::new(self.nodes, self.node_names, self.var_names);
        (system, self.constants)
    }

    pub fn snapshot(&self) -> (System, Vec<(VarId, f64)>) {
        let system = System::new(
            self.nodes.clone(),
            self.node_names.clone(),
            self.var_names.clone(),
        );
        (system, self.constants.clone())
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
    RtValue::Func(Rc::new(|ctx: &mut Ctx, _arg: RtValue| {
        let vid = ctx.fresh_var();
        ctx.free_vars.insert(vid);
        Ok(RtValue::Scalar(vid, None, None))
    }))
}

fn builtin_linear_translation() -> RtValue {
    RtValue::Func(Rc::new(|_ctx, x| {
        let x = as_const(x, "x")?;
        Ok(RtValue::Func(Rc::new(move |_ctx, y| {
            let y = as_const(y, "y")?;
            Ok(RtValue::Func(Rc::new(move |_ctx, z| {
                let z = as_const(z, "z")?;
                Ok(RtValue::Func(Rc::new(move |_ctx: &mut Ctx, value| {
                    let dist = as_scalar(value, "value")?;

                    Ok(RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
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
    RtValue::Func(Rc::new(|_ctx, x| {
        let x = as_const(x, "x")?;
        Ok(RtValue::Func(Rc::new(move |_ctx, y| {
            let y = as_const(y, "y")?;
            Ok(RtValue::Func(Rc::new(move |_ctx, z| {
                let z = as_const(z, "z")?;
                Ok(RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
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
    RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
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
    RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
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
    RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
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
    RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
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
    RtValue::Func(Rc::new(|_ctx: &mut Ctx, value| {
        let dist = as_scalar(value, "value")?;
        Ok(RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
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
    RtValue::Func(Rc::new(|_ctx: &mut Ctx, value| {
        let dist = as_scalar(value, "value")?;
        Ok(RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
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
    RtValue::Func(Rc::new(|_ctx: &mut Ctx, value| {
        let dist = as_scalar(value, "value")?;
        Ok(RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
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
    RtValue::Func(Rc::new(|_ctx: &mut Ctx, value| {
        let angle = as_scalar(value, "value")?;
        Ok(RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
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
    RtValue::Func(Rc::new(|_ctx: &mut Ctx, value| {
        let angle = as_scalar(value, "value")?;
        Ok(RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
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
    RtValue::Func(Rc::new(|_ctx: &mut Ctx, value| {
        let angle = as_scalar(value, "value")?;
        Ok(RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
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
    RtValue::Func(Rc::new(|ctx: &mut Ctx, base| {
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
    RtValue::Func(Rc::new(|ctx: &mut Ctx, base| {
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
    RtValue::Func(Rc::new(|ctx: &mut Ctx, base| {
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
    RtValue::Func(Rc::new(|ctx: &mut Ctx, base| {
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
    RtValue::Func(Rc::new(|ctx: &mut Ctx, base| {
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
    RtValue::Func(Rc::new(|ctx: &mut Ctx, base| {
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

fn builtin_collapse() -> RtValue {
    RtValue::Func(Rc::new(|_ctx, op1| {
        Ok(RtValue::Func(Rc::new(move |ctx: &mut Ctx, op2| {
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

fn builtin_show() -> RtValue {
    RtValue::Func(Rc::new(|ctx: &mut Ctx, value: RtValue| {
        match value {
            RtValue::Unit => {}
            _ => return Err("show expects unit `()`".into()),
        }
        let (system, constants) = ctx.builder.snapshot();
        let name_map = build_name_map(ctx);
        let resolved = resolve_system(&system, &name_map)?;
        let values = build_value_map(ctx, &constants);
        let lines = crate::render_model::build_render_lines_values(&resolved, &values);
        crate::renderer::render_once(lines);
        Ok(RtValue::Unit)
    }))
}

fn builtin_show_frame() -> RtValue {
    RtValue::Func(Rc::new(|ctx: &mut Ctx, value: RtValue| {
        match value {
            RtValue::Unit => {}
            _ => return Err("show_frame expects unit `()`".into()),
        }
        let (system, constants) = ctx.builder.snapshot();
        let name_map = build_name_map(ctx);
        let resolved = resolve_system(&system, &name_map)?;
        let values = build_value_map(ctx, &constants);
        let lines = crate::render_model::build_render_lines_values(&resolved, &values);
        crate::renderer::render_frame(lines);
        Ok(RtValue::Unit)
    }))
}

fn builtin_plot() -> RtValue {
    RtValue::Func(Rc::new(|_ctx: &mut Ctx, value: RtValue| {
        let RtValue::List(points) = value else {
            return Err("plot expects a list of (x, y) tuples".into());
        };
        let mut lines2d = axes2d([0.0, 0.0], 0.8);
        let mut prev: Option<[f32; 2]> = None;
        for point in points {
            let RtValue::Tuple(items) = point else {
                return Err("plot expects a list of (x, y) tuples".into());
            };
            if items.len() != 2 {
                return Err("plot expects 2-tuples".into());
            }
            let x = scalar_value(&items[0])?;
            let y = scalar_value(&items[1])?;
            let p = [x as f32, y as f32];
            if let Some(prev_p) = prev {
                if let Some(line) = line2d_from_points(prev_p, p) {
                    lines2d.push(line);
                }
            }
            prev = Some(p);
        }
        crate::renderer::render_once_with_2d(lines2d);
        Ok(RtValue::Unit)
    }))
}

fn builtin_len() -> RtValue {
    RtValue::Func(Rc::new(|ctx: &mut Ctx, value: RtValue| {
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
    RtValue::Func(Rc::new(|_ctx: &mut Ctx, value: RtValue| {
        let RtValue::List(items) = value else {
            return Err("head expects a list".into());
        };
        items.into_iter().next().ok_or("head: empty list".into())
    }))
}

fn builtin_tail() -> RtValue {
    RtValue::Func(Rc::new(|_ctx: &mut Ctx, value: RtValue| {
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
    RtValue::Func(Rc::new(|_ctx: &mut Ctx, list| {
        let RtValue::List(items) = list else {
            return Err("nth expects a list".into());
        };
        Ok(RtValue::Func(Rc::new(move |_ctx: &mut Ctx, idx| {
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
    RtValue::Func(Rc::new(|_ctx: &mut Ctx, func| {
        let RtValue::Func(f) = func else {
            return Err("map expects a function".into());
        };
        Ok(RtValue::Func(Rc::new(move |ctx: &mut Ctx, list| {
            let RtValue::List(items) = list else {
                return Err("map expects a list".into());
            };
            let mut out = Vec::with_capacity(items.len());
            for item in items {
                out.push(f(ctx, item)?);
            }
            Ok(RtValue::List(out))
        })))
    }))
}

fn builtin_fold() -> RtValue {
    RtValue::Func(Rc::new(|_ctx: &mut Ctx, func| {
        let RtValue::Func(f) = func else {
            return Err("fold expects a function".into());
        };
        let f_outer = f.clone();
        Ok(RtValue::Func(Rc::new(move |_ctx: &mut Ctx, init| {
            let f_inner = f_outer.clone();
            Ok(RtValue::Func(Rc::new(move |ctx: &mut Ctx, list| {
                let RtValue::List(items) = list else {
                    return Err("fold expects a list".into());
                };
                let mut acc = init.clone();
                for item in items {
                    let step = f_inner(ctx, acc)?;
                    let RtValue::Func(step2) = step else {
                        return Err("fold expects a curried function".into());
                    };
                    acc = step2(ctx, item)?;
                }
                Ok(acc)
            })))
        })))
    }))
}

fn builtin_solve() -> RtValue {
    RtValue::Func(Rc::new(|ctx: &mut Ctx, value: RtValue| {
        match value {
            RtValue::Unit => {}
            _ => return Err("solve expects unit `()`".into()),
        }

        println!("solve: starting");
        let (system, constants) = ctx.builder.snapshot();
        let name_map = build_name_map(ctx);
        let resolved = resolve_system(&system, &name_map)?;
        let filtered_constants: Vec<(VarId, f64)> = constants
            .into_iter()
            .filter(|(vid, _)| !ctx.free_vars.contains(vid))
            .collect();

        let solved = crate::gradient_solver::solve_system(&resolved, &filtered_constants);
        if !solved.converged {
            println!("solve: did not converge");
            return Err("solve: solver did not converge".into());
        }

        let mut new_constants: Vec<(VarId, f64)> = solved
            .values
            .iter()
            .map(|(&vid, &val)| (vid, val))
            .filter(|(vid, _)| !ctx.free_vars.contains(vid))
            .collect();
        new_constants.sort_by_key(|(vid, _)| vid.0);
        ctx.builder.set_constants(new_constants);

        for value in ctx.env.values_mut() {
            if let RtValue::Scalar(vid, slot, _) = value {
                if let Some(v) = solved.values.get(vid) {
                    *slot = Some(*v);
                }
            }
        }
        ctx.last_solved = solved.values.clone();

        println!("solve: converged ({} variables)", solved.values.len());
        Ok(RtValue::Unit)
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

fn scalar_value(value: &RtValue) -> Result<f64, String> {
    match value {
        RtValue::Scalar(_, Some(v), _) => Ok(*v),
        RtValue::Scalar(_, None, _) => Err("plot: value is not resolved".into()),
        _ => Err("plot: expected scalar".into()),
    }
}

fn line2d_from_points(start: [f32; 2], end: [f32; 2]) -> Option<crate::elements::Line2D> {
    let dir = [end[0] - start[0], end[1] - start[1]];
    let len = (dir[0] * dir[0] + dir[1] * dir[1]).sqrt();
    if len < 1e-6 {
        return None;
    }
    let ndir = [dir[0] / len, dir[1] / len];
    Some(crate::elements::Line2D {
        origin_dmin: [start[0], start[1], 0.0, 0.0],
        dir_dmax: [ndir[0], ndir[1], 0.0, len],
        color: [0.9, 0.9, 0.2, 1.0],
    })
}

fn resolve_system(system: &System, name_map: &HashMap<String, VarId>) -> Result<System, String> {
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

fn resolve_var(var: &VarRef, name_map: &HashMap<String, VarId>) -> Result<VarRef, String> {
    match var {
        VarRef::Id(id) => Ok(VarRef::Id(*id)),
        VarRef::Name(name) => name_map
            .get(name)
            .copied()
            .map(VarRef::Id)
            .ok_or_else(|| format!("unbound variable name '{}'", name)),
    }
}

fn resolve_input(input: &InputType, name_map: &HashMap<String, VarId>) -> Result<InputType, String> {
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

fn resolve_op(op: &OperationType, name_map: &HashMap<String, VarId>) -> Result<OperationType, String> {
    Ok(match op {
        OperationType::OneDofRot { axis, angle, constraint_status } => OperationType::OneDofRot {
            axis: *axis,
            angle: resolve_var(angle, name_map)?,
            constraint_status: match constraint_status {
                ConstraintStatus::Passive => ConstraintStatus::Passive,
                ConstraintStatus::Fixed(input) => {
                    ConstraintStatus::Fixed(resolve_input(input, name_map)?)
                }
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
                ConstraintStatus::Fixed(input) => {
                    ConstraintStatus::Fixed(resolve_input(input, name_map)?)
                }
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
                ConstraintStatus::Fixed(input) => {
                    ConstraintStatus::Fixed(resolve_input(input, name_map)?)
                }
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
                ConstraintStatus::Fixed(input) => {
                    ConstraintStatus::Fixed(resolve_input(input, name_map)?)
                }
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
                ConstraintStatus::Fixed(input) => {
                    ConstraintStatus::Fixed(resolve_input(input, name_map)?)
                }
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
                ConstraintStatus::Fixed(input) => {
                    ConstraintStatus::Fixed(resolve_input(input, name_map)?)
                }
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

    ctx.env.insert("unknown".into(), builtin_unknown());
    ctx.env.insert("linear_translation".into(), builtin_linear_translation());
    ctx.env.insert("one_dof_rotation".into(), builtin_one_dof_rotation());
    ctx.env.insert("two_dof_rotation".into(), builtin_two_dof_rotation());
    ctx.env.insert("three_dof_rotation".into(), builtin_three_dof_rotation());
    ctx.env.insert("two_dof_translation".into(), builtin_two_dof_translation());
    ctx.env.insert("three_dof_translation".into(), builtin_three_dof_translation());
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
    ctx.env.insert("collapse".into(), builtin_collapse());
    ctx.env.insert("show".into(), builtin_show());
    ctx.env.insert("show_frame".into(), builtin_show_frame());
    ctx.env.insert("plot".into(), builtin_plot());
    ctx.env.insert("len".into(), builtin_len());
    ctx.env.insert("head".into(), builtin_head());
    ctx.env.insert("tail".into(), builtin_tail());
    ctx.env.insert("nth".into(), builtin_nth());
    ctx.env.insert("map".into(), builtin_map());
    ctx.env.insert("fold".into(), builtin_fold());
    ctx.env.insert("solve".into(), builtin_solve());

    ctx
}

pub fn eval_to_system(program: &Program) -> Result<(System, Vec<(VarId, f64)>), String> {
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

            match &val {
                RtValue::Scalar(var_id, _, _) => {
                    ctx.builder.name_var(*var_id, name.clone());
                }
                RtValue::Pose(node_id) => {
                    ctx.builder.name_node(*node_id, name.clone());
                }
                _ => {}
            }

            let val = match val {
                RtValue::Scalar(var_id, value, _) => RtValue::Scalar(var_id, value, Some(name.clone())),
                other => other,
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
        Item::Drop(_) => {
            ctx.stack.pop().ok_or("drop: stack underflow")?;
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
        Expr::Literal(Literal::String(_s)) => {
            Err("strings not supported in runtime yet".into())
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

            Ok(RtValue::Func(Rc::new(move |ctx2: &mut Ctx, arg: RtValue| {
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
            match fv {
                RtValue::Func(fun) => fun(ctx, xv),
                _ => Err("attempted to apply a non-function".into()),
            }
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
            let a = eval_expr(ctx, lhs)?;
            let b = eval_expr(ctx, rhs)?;
            let ax = as_const(a, "lhs")?;
            let bx = as_const(b, "rhs")?;
            let out = match op {
                InfixOp::Add => ax + bx,
                InfixOp::Sub => ax - bx,
                InfixOp::Mul => ax * bx,
                InfixOp::Div => ax / bx,
            };
            let var_id = ctx.fresh_var();
            ctx.builder.add_constant(var_id, out);
            Ok(RtValue::Scalar(var_id, Some(out), None))
        }
    }
}

// --- Capturing evaluation for fidget viewer ---

fn builtin_show_capture(frames: Arc<Mutex<Vec<Vec<Line>>>>) -> RtValue {
    RtValue::Func(Rc::new(move |ctx: &mut Ctx, value: RtValue| {
        match value {
            RtValue::Unit => {}
            _ => return Err("show expects unit `()`".into()),
        }
        let (system, constants) = ctx.builder.snapshot();
        let name_map = build_name_map(ctx);
        let resolved = resolve_system(&system, &name_map)?;
        let values = build_value_map(ctx, &constants);
        let lines = crate::render_model::build_render_lines_values(&resolved, &values);
        frames.lock().unwrap().push(lines);
        Ok(RtValue::Unit)
    }))
}

fn builtin_show_frame_capture(frames: Arc<Mutex<Vec<Vec<Line>>>>) -> RtValue {
    RtValue::Func(Rc::new(move |ctx: &mut Ctx, value: RtValue| {
        match value {
            RtValue::Unit => {}
            _ => return Err("show_frame expects unit `()`".into()),
        }
        let (system, constants) = ctx.builder.snapshot();
        let name_map = build_name_map(ctx);
        let resolved = resolve_system(&system, &name_map)?;
        let values = build_value_map(ctx, &constants);
        let lines = crate::render_model::build_render_lines_values(&resolved, &values);
        frames.lock().unwrap().push(lines);
        Ok(RtValue::Unit)
    }))
}

fn builtin_plot_noop() -> RtValue {
    RtValue::Func(Rc::new(|_ctx: &mut Ctx, _value: RtValue| {
        Ok(RtValue::Unit)
    }))
}

pub fn eval_to_lines(program: &Program) -> Result<Vec<Vec<Line>>, String> {
    let frames: Arc<Mutex<Vec<Vec<Line>>>> = Arc::new(Mutex::new(Vec::new()));

    let mut ctx = initial_ctx();

    // Replace rendering builtins with capturing versions
    ctx.env.insert("show".into(), builtin_show_capture(frames.clone()));
    ctx.env.insert("show_frame".into(), builtin_show_frame_capture(frames.clone()));
    ctx.env.insert("plot".into(), builtin_plot_noop());

    eval_program(&mut ctx, program)?;

    let result = Arc::try_unwrap(frames)
        .map(|mutex| mutex.into_inner().unwrap())
        .unwrap_or_else(|arc| arc.lock().unwrap().clone());

    // If no frames were captured via show/show_frame, produce one from final state
    if result.is_empty() {
        let (system, constants) = ctx.builder.snapshot();
        let name_map = build_name_map(&ctx);
        let resolved = resolve_system(&system, &name_map)?;
        let values = build_value_map(&ctx, &constants);
        let lines = crate::render_model::build_render_lines_values(&resolved, &values);
        return Ok(vec![lines]);
    }

    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{Node, OperationType, NodeId, VarId, VarRef, ConstraintStatus};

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
    fn function_appends_local_stack_to_caller() {
        let mut ctx = Ctx::new();
        ctx.stack.push(RtValue::Scalar(VarId(0), Some(10.0), None));

        let lambda = Expr::Lambda(
            ident("x"),
            Box::new(sp(Expr::Infix {
                lhs: Box::new(var("x")),
                rhs: Box::new(num(1.0)),
                op: InfixOp::Add,
            })),
        );

        let call = apply(sp(lambda), num(2.0));
        let _ = eval_expr(&mut ctx, &call).expect("eval should succeed");

        assert_eq!(ctx.stack.len(), 2, "caller stack + function result");
        match ctx.stack.pop().expect("function result") {
            RtValue::Scalar(_, Some(v), _) => assert!((v - 3.0).abs() < 1e-9),
            other => panic!("unexpected result value: {:?}", other),
        }
        match ctx.stack.pop().expect("caller value") {
            RtValue::Scalar(_, Some(v), _) => assert!((v - 10.0).abs() < 1e-9),
            other => panic!("unexpected caller value: {:?}", other),
        }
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
}
