// This module is responsible for evaluation the AST and produce the initial unsolved model.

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

use crate::model::{System, Unsolved, Value, Node, OperationType, NodeId, VarId};
use std::{collections::HashMap, rc::Rc, fmt};

// Runtime value types
#[derive(Clone)]
pub enum RtValue {
    Scalar(Value),     // Value::Const / Value::Var
    Pose(NodeId),      // a reference to a node that represents a pose
    Func(Rc<dyn Fn(&mut Ctx, RtValue) -> Result<RtValue, String>>), // unary, curried
    Unit,
}

impl fmt::Debug for RtValue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            RtValue::Scalar(v) => write!(f, "Scalar({:?})", v),
            RtValue::Pose(id) => write!(f, "Pose({:?})", id),
            RtValue::Func(_) => write!(f, "Func(<function>)"),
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
}

impl Ctx {
    pub fn new() -> Self {
        Self {
            env: HashMap::new(),
            stack: vec![],
            builder: ModelBuilder::new(),
            next_var: 0,
        }
    }

    pub fn fresh_var(&mut self) -> VarId {
        let id = VarId(self.next_var);
        self.next_var += 1;
        id
    }
}

pub struct ModelBuilder {
    nodes: Vec<Node<OperationType<Value>, ()>>,
    node_names: HashMap<NodeId, String>,
    var_names: HashMap<VarId, String>,
}

impl ModelBuilder {
    pub fn new() -> Self {
        Self {
            nodes: vec![],
            node_names: HashMap::new(),
            var_names: HashMap::new(),
        }
    }

    pub fn push_named(&mut self, name: Option<String>, node: Node<OperationType<Value>, ()>) -> NodeId {
        let id = NodeId(self.nodes.len());
        self.nodes.push(node);
        if let Some(n) = name {
            self.node_names.insert(id, n);
        }
        id
    }

    pub fn name_var(&mut self, var_id: VarId, name: String) {
        self.var_names.insert(var_id, name);
    }

    pub fn name_node(&mut self, node_id: NodeId, name: String) {
        self.node_names.insert(node_id, name);
    }

    pub fn finish(self) -> System<Unsolved> {
        System::new_unsolved(self.nodes, self.node_names, self.var_names)
    }
}

fn as_const(v: RtValue, what: &str) -> Result<f64, String> {
    match v {
        RtValue::Scalar(Value::Const(_, x)) => Ok(x),
        RtValue::Scalar(Value::Var(_)) => Err(format!("{what} must be a constant (got free variable)")),
        _ => Err(format!("{what} must be a scalar constant")),
    }
}

fn as_scalar(v: RtValue, what: &str) -> Result<Value, String> {
    match v {
        RtValue::Scalar(s) => Ok(s),
        _ => Err(format!("{what} must be a scalar")),
    }
}

fn builtin_unknown() -> RtValue {
    RtValue::Func(Rc::new(|ctx: &mut Ctx, _arg: RtValue| {
        let v = Value::Var(ctx.fresh_var());
        Ok(RtValue::Scalar(v))
    }))
}

fn builtin_linear_translation() -> RtValue {
    use std::rc::Rc;

    RtValue::Func(Rc::new(|_ctx, x| {
        let x = as_const(x, "x")?;
        Ok(RtValue::Func(Rc::new(move |_ctx, y| {
            let y = as_const(y, "y")?;
            Ok(RtValue::Func(Rc::new(move |_ctx, z| {
                let z = as_const(z, "z")?;
                Ok(RtValue::Func(Rc::new(move |ctx: &mut Ctx, value| {
                    let dist = as_scalar(value, "value")?;

                    // return: pose -> pose
                    Ok(RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
                        let base = match base {
                            RtValue::Pose(id) => id,
                            _ => return Err("linear_translation expects a pose".into()),
                        };

                        let op = OperationType::OneDofTrans {
                            axis: [x, y, z],
                            dist: dist.clone(), // Const or Var allowed here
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
    use std::rc::Rc;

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

                    let angle = Value::Free(ctx.fresh_var());
                    let op = OperationType::OneDofRot {
                        axis: [x, y, z],
                        angle,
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
    use std::rc::Rc;

    RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
        let base = match base {
            RtValue::Pose(id) => id,
            _ => return Err("two_dof_translation expects a pose".into()),
        };

        let op = OperationType::TwoDofTrans {
            a: Value::Free(ctx.fresh_var()),
            b: Value::Free(ctx.fresh_var()),
        };

        let nid = ctx.builder.push_named(
            None,
            Node::Operation { op_type: op, previous: base },
        );

        Ok(RtValue::Pose(nid))
    }))
}

fn builtin_three_dof_translation() -> RtValue {
    use std::rc::Rc;

    RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
        let base = match base {
            RtValue::Pose(id) => id,
            _ => return Err("three_dof_translation expects a pose".into()),
        };

        let op = OperationType::ThreeDofTrans {
            a: Value::Free(ctx.fresh_var()),
            b: Value::Free(ctx.fresh_var()),
            c: Value::Free(ctx.fresh_var()),
        };

        let nid = ctx.builder.push_named(
            None,
            Node::Operation { op_type: op, previous: base },
        );

        Ok(RtValue::Pose(nid))
    }))
}

fn builtin_two_dof_rotation() -> RtValue {
    use std::rc::Rc;

    RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
        let base = match base {
            RtValue::Pose(id) => id,
            _ => return Err("two_dof_rotation expects a pose".into()),
        };

        let op = OperationType::TwoDofRot {
            a: Value::Free(ctx.fresh_var()),
            b: Value::Free(ctx.fresh_var()),
        };

        let nid = ctx.builder.push_named(
            None,
            Node::Operation { op_type: op, previous: base },
        );

        Ok(RtValue::Pose(nid))
    }))
}

fn builtin_three_dof_rotation() -> RtValue {
    use std::rc::Rc;

    RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
        let base = match base {
            RtValue::Pose(id) => id,
            _ => return Err("three_dof_rotation expects a pose".into()),
        };

        let op = OperationType::ThreeDofRot {
            a: Value::Free(ctx.fresh_var()),
            b: Value::Free(ctx.fresh_var()),
            c: Value::Free(ctx.fresh_var()),
        };

        let nid = ctx.builder.push_named(
            None,
            Node::Operation { op_type: op, previous: base },
        );

        Ok(RtValue::Pose(nid))
    }))
}

fn builtin_tx() -> RtValue {
    use std::rc::Rc;
    RtValue::Func(Rc::new(|ctx: &mut Ctx, value| {
        let dist = as_scalar(value, "value")?;
        let dist_captured = dist.clone();
        Ok(RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
            let base = match base {
                RtValue::Pose(id) => id,
                _ => return Err("tx expects a pose".into()),
            };
            let op = OperationType::OneDofTrans {
                axis: [1.0, 0.0, 0.0],
                dist: dist_captured.clone(),
            };
            let nid = ctx.builder.push_named(None, Node::Operation { op_type: op, previous: base });
            Ok(RtValue::Pose(nid))
        })))
    }))
}

fn builtin_ty() -> RtValue {
    use std::rc::Rc;
    RtValue::Func(Rc::new(|ctx: &mut Ctx, value| {
        let dist = as_scalar(value, "value")?;
        let dist_captured = dist.clone();
        Ok(RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
            let base = match base {
                RtValue::Pose(id) => id,
                _ => return Err("ty expects a pose".into()),
            };
            let op = OperationType::OneDofTrans {
                axis: [0.0, 1.0, 0.0],
                dist: dist_captured.clone(),
            };
            let nid = ctx.builder.push_named(None, Node::Operation { op_type: op, previous: base });
            Ok(RtValue::Pose(nid))
        })))
    }))
}

fn builtin_tz() -> RtValue {
    use std::rc::Rc;
    RtValue::Func(Rc::new(|ctx: &mut Ctx, value| {
        let dist = as_scalar(value, "value")?;
        let dist_captured = dist.clone();
        Ok(RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
            let base = match base {
                RtValue::Pose(id) => id,
                _ => return Err(format!("tz expects a pose, but got {:?}", base)),
            };
            let op = OperationType::OneDofTrans {
                axis: [0.0, 0.0, 1.0],
                dist: dist_captured.clone(),
            };
            let nid = ctx.builder.push_named(None, Node::Operation { op_type: op, previous: base });
            Ok(RtValue::Pose(nid))
        })))
    }))
}

fn builtin_rx() -> RtValue {
    use std::rc::Rc;
    RtValue::Func(Rc::new(|ctx: &mut Ctx, value| {
        let angle = as_scalar(value, "value")?;
        let angle_captured = angle.clone();
        Ok(RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
            let base = match base {
                RtValue::Pose(id) => id,
                _ => return Err("rx expects a pose".into()),
            };
            let op = OperationType::OneDofRot {
                axis: [1.0, 0.0, 0.0],
                angle: angle_captured.clone(),
            };
            let nid = ctx.builder.push_named(None, Node::Operation { op_type: op, previous: base });
            Ok(RtValue::Pose(nid))
        })))
    }))
}

fn builtin_ry() -> RtValue {
    use std::rc::Rc;
    RtValue::Func(Rc::new(|ctx: &mut Ctx, value| {
        let angle = as_scalar(value, "value")?;
        let angle_captured = angle.clone();
        Ok(RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
            let base = match base {
                RtValue::Pose(id) => id,
                _ => return Err("ry expects a pose".into()),
            };
            let op = OperationType::OneDofRot {
                axis: [0.0, 1.0, 0.0],
                angle: angle_captured.clone(),
            };
            let nid = ctx.builder.push_named(None, Node::Operation { op_type: op, previous: base });
            Ok(RtValue::Pose(nid))
        })))
    }))
}

fn builtin_rz() -> RtValue {
    use std::rc::Rc;
    RtValue::Func(Rc::new(|ctx: &mut Ctx, value| {
        let angle = as_scalar(value, "value")?;
        let angle_captured = angle.clone();
        Ok(RtValue::Func(Rc::new(move |ctx: &mut Ctx, base| {
            let base = match base {
                RtValue::Pose(id) => id,
                _ => return Err("rz expects a pose".into()),
            };
            let op = OperationType::OneDofRot {
                axis: [0.0, 0.0, 1.0],
                angle: angle_captured.clone(),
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
        let op = OperationType::OneDofTrans {
            axis: [1.0, 0.0, 0.0],
            dist: Value::Free(ctx.fresh_var()),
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
        let op = OperationType::OneDofTrans {
            axis: [0.0, 1.0, 0.0],
            dist: Value::Free(ctx.fresh_var()),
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
        let op = OperationType::OneDofTrans {
            axis: [0.0, 0.0, 1.0],
            dist: Value::Free(ctx.fresh_var()),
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
        let op = OperationType::OneDofRot {
            axis: [1.0, 0.0, 0.0],
            angle: Value::Free(ctx.fresh_var()),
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
        let op = OperationType::OneDofRot {
            axis: [0.0, 1.0, 0.0],
            angle: Value::Free(ctx.fresh_var()),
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
        let op = OperationType::OneDofRot {
            axis: [0.0, 0.0, 1.0],
            angle: Value::Free(ctx.fresh_var()),
        };
        let nid = ctx.builder.push_named(None, Node::Operation { op_type: op, previous: base });
        Ok(RtValue::Pose(nid))
    }))
}

fn builtin_collapse() -> RtValue {
    // collapse(operation1, operation2) - creates a position node with both operations as previous nodes
    // Takes two operations (poses) and creates a position node where they converge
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
            
            // Create a position node where both operations converge
            let pos_node = Node::Position {
                pose: (),
                previous: vec![op1_id, op2_id],
            };
            
            let nid = ctx.builder.push_named(None, pos_node);
            Ok(RtValue::Pose(nid))
        })))
    }))
}

fn define_origin(ctx: &mut Ctx) -> NodeId {
    ctx.builder.push_named(Some("origin".into()), Node::Position { pose: (), previous: vec![] })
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

    ctx
}

pub fn eval_to_unsolved(program: &Program) -> Result<System<Unsolved>, String> {
    let mut ctx = initial_ctx();
    eval_program(&mut ctx, program)?;
    let sys = ctx.builder.finish();
    sys.validate()?;
    Ok(sys)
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

            // Name variables and nodes based on what's being bound
            match &val {
                RtValue::Scalar(Value::Var(var_id)) => {
                    ctx.builder.name_var(*var_id, name.clone());
                }
                RtValue::Scalar(Value::Const(var_id, _)) => {
                    ctx.builder.name_var(*var_id, name.clone());
                }
                RtValue::Pose(node_id) => {
                    ctx.builder.name_node(*node_id, name.clone());
                }
                _ => {}
            }

            ctx.env.insert(name, val);
            Ok(())
        }
        Item::Expr(e) => {
            let val = eval_expr(ctx, e)?;
            // In your "module"/stack-based regions, you likely want expressions to push.
            // At top-level you might want to ignore, but pushing is useful for now.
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
            // Rotate: a b c -> b c a (top is last)
            // stack: [..., a, b, c] where c is top
            // After: [..., b, c, a]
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
            Ok(RtValue::Scalar(Value::Const(var_id, *x)))
        }
        Expr::Literal(Literal::String(_s)) => {
            // If you need strings at runtime, add RtValue::Str(String).
            Err("strings not supported in runtime yet".into())
        }
        Expr::Literal(Literal::Unit) => Ok(RtValue::Unit),

        Expr::Variable(id) => ctx.env.get(&id.name).cloned()
            .ok_or_else(|| format!("unknown identifier '{}'", id.name)),

        Expr::Path(parts) => {
            // Minimal: treat "a.b.c" as "a" for now, until you add modules.
            // Better: implement Module(RtValue) and field lookup.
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
            // Capture environment (simple capture-by-value)
            let captured_env = ctx.env.clone();
            let param_name = param.name.clone();
            let body = body.clone();

            Ok(RtValue::Func(Rc::new(move |ctx2: &mut Ctx, arg: RtValue| {
                let saved = ctx2.env.clone();
                ctx2.env = captured_env.clone();
                ctx2.env.insert(param_name.clone(), arg);
                let mut caller_stack = std::mem::take(&mut ctx2.stack);
                let out = eval_expr(ctx2, &body);
                let mut local_stack = std::mem::take(&mut ctx2.stack);
                caller_stack.append(&mut local_stack);
                ctx2.stack = caller_stack;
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
            // Execute nested block in same ctx (shares stack/env/builder).
            // If you want lexical scoping, snapshot env and restore.
            let saved_env = ctx.env.clone();
            eval_program(ctx, block_prog)?;
            ctx.env = saved_env;

            // Return Unit; the block effects are in stack/env/model.
            Ok(RtValue::Unit)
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
            Ok(RtValue::Scalar(Value::Const(var_id, out)))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{Node, OperationType, Value, NodeId, VarId};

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
        ctx.stack.push(RtValue::Scalar(Value::Const(VarId(0), 10.0)));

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
            RtValue::Scalar(Value::Const(_, v)) => assert!((v - 3.0).abs() < 1e-9),
            other => panic!("unexpected result value: {:?}", other),
        }
        match ctx.stack.pop().expect("caller value") {
            RtValue::Scalar(Value::Const(_, v)) => assert!((v - 10.0).abs() < 1e-9),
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
        let system = eval_to_unsolved(&program).expect("eval should succeed");

        // Check variable naming - myVar should be named
        assert!(system.var_names.values().any(|name| name == "myVar"),
                "myVar should be in var_names");

        // Check node naming - myNode should be named
        let my_node_found = system.node_names.values().any(|name| name == "myNode");
        assert!(my_node_found, "myNode should be named in the system");

        // Origin should also be named
        let origin_found = system.node_names.values().any(|name| name == "origin");
        assert!(origin_found, "origin should be named in the system");
    }

    #[test]
    fn builds_unsolved_model_with_free_translation() {
        // let d = free ()
        let free_call = apply(var("free"), unit());
        let let_d = Item::Let(sp(LetBinding { name: ident("d"), value: free_call }));

        // let move = linear_translation 1 0 0 d
        let lt = var("linear_translation");
        let lt1 = apply(lt, num(1.0));
        let lt2 = apply(lt1, num(0.0));
        let lt3 = apply(lt2, num(0.0));
        let lt4 = apply(lt3, var("d")); // value argument: d (Var)
        let let_move = Item::Let(sp(LetBinding { name: ident("move"), value: lt4 }));

        // move origin
        let move_origin = Item::Expr(apply(var("move"), var("origin")));

        let program = Program {
            items: vec![let_d, let_move, move_origin],
        };

        let sys = eval_to_unsolved(&program).expect("eval_to_unsolved failed");

        // We expect 2 nodes: origin position + one operation node
        assert_eq!(sys.nodes.len(), 2);

        // Node 0: origin position
        match &sys.nodes[0] {
            Node::Position { pose: (), previous } => {
                assert!(previous.is_empty());
            }
            other => panic!("expected origin Position node, got {:?}", other),
        }

        // Node 1: operation one-dof translation with Var(0), previous = 0
        match &sys.nodes[1] {
            Node::Operation { op_type, previous } => {
                assert_eq!(*previous, NodeId(0));
                match op_type {
                    OperationType::OneDofTrans { axis, dist } => {
                        assert_eq!(axis, &[1.0, 0.0, 0.0]);
                        assert_eq!(dist, &Value::Var(VarId(0)));
                    }
                    other => panic!("expected OneDofTrans, got {:?}", other),
                }
            }
            other => panic!("expected Operation node, got {:?}", other),
        }
    }
}
