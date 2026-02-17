// This module is responsible for evaluating the AST and producing a computation graph.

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

use crate::graph::{ExprId, GraphBuilder, Graph};
use crate::output::OutputSection;
use std::{collections::HashMap, rc::Rc, fmt};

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
    Scalar(ExprId, Option<f64>, Option<String>),  // graph node, optional const, optional name
    Pose(ExprId),                                  // graph node (Transform type)
    Func(RtFunc),
    List(Vec<RtValue>),
    Tuple(Vec<RtValue>),
    Str(String),
    Unit,
}

impl fmt::Debug for RtValue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            RtValue::Scalar(eid, val, name) => write!(f, "Scalar({:?}, {:?}, {:?})", eid, val, name),
            RtValue::Pose(id) => write!(f, "Pose({:?})", id),
            RtValue::Func(_) => write!(f, "Func(<function>)"),
            RtValue::List(items) => write!(f, "List(len={})", items.len()),
            RtValue::Tuple(items) => write!(f, "Tuple(len={})", items.len()),
            RtValue::Str(s) => write!(f, "Str({:?})", s),
            RtValue::Unit => write!(f, "Unit"),
        }
    }
}

// Context for the evaluator
pub struct Ctx {
    pub env: HashMap<String, RtValue>,
    pub stack: Vec<RtValue>,
    pub graph: GraphBuilder,
    pub next_free_var: usize,
    pub sections: Vec<OutputSection>,
}

impl Ctx {
    pub fn new() -> Self {
        Self {
            env: HashMap::new(),
            stack: vec![],
            graph: GraphBuilder::new(),
            next_free_var: 0,
            sections: Vec::new(),
        }
    }

    pub fn fresh_free_var(&mut self, name: Option<String>) -> ExprId {
        let id = self.next_free_var;
        self.next_free_var += 1;
        self.graph.free_var(id, name)
    }
}

fn as_const(v: RtValue, what: &str) -> Result<f64, String> {
    match v {
        RtValue::Scalar(_, Some(x), _) => Ok(x),
        RtValue::Scalar(_, None, _) => Err(format!("{what} must be a constant (got free variable)")),
        _ => Err(format!("{what} must be a scalar constant")),
    }
}

fn as_graph_scalar(v: RtValue, what: &str) -> Result<(ExprId, Option<f64>), String> {
    match v {
        RtValue::Scalar(eid, val, _) => Ok((eid, val)),
        _ => Err(format!("{what} must be a scalar")),
    }
}

fn as_pose(v: RtValue, what: &str) -> Result<ExprId, String> {
    match v {
        RtValue::Pose(id) => Ok(id),
        _ => Err(format!("{what} must be a pose, got {:?}", v)),
    }
}

// =========================================================================
// Kinematic builtins — emit graph ops
// =========================================================================

fn builtin_unknown() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, _arg: RtValue| {
        let expr = ctx.fresh_free_var(None);
        Ok(RtValue::Scalar(expr, None, None))
    }))
}

fn builtin_origin(ctx: &mut Ctx) -> ExprId {
    let id = ctx.graph.identity_t();
    ctx.graph.name_output("origin".into(), id);
    id
}

/// Helper: build a 1-DOF rotation about a given axis from angle ExprId, compose with pose
fn emit_axis_rotation(ctx: &mut Ctx, axis: [f64; 3], angle: ExprId, pose: ExprId) -> ExprId {
    let r = if axis == [1.0, 0.0, 0.0] {
        ctx.graph.rot_x(angle)
    } else if axis == [0.0, 1.0, 0.0] {
        ctx.graph.rot_y(angle)
    } else if axis == [0.0, 0.0, 1.0] {
        ctx.graph.rot_z(angle)
    } else {
        // General axis: scale by angle, rot_exp
        let av = ctx.graph.const_vec3(axis);
        let sv = ctx.graph.vec3_scale(angle, av);
        ctx.graph.rot_exp(sv)
    };
    let t = ctx.graph.rot_to_transform(r);
    ctx.graph.compose(pose, t)
}

/// Helper: build a 1-DOF translation along a given axis from dist ExprId, compose with pose
fn emit_axis_translation(ctx: &mut Ctx, axis: [f64; 3], dist: ExprId, pose: ExprId) -> ExprId {
    let t = if axis == [1.0, 0.0, 0.0] {
        ctx.graph.trans_x(dist)
    } else if axis == [0.0, 1.0, 0.0] {
        ctx.graph.trans_y(dist)
    } else if axis == [0.0, 0.0, 1.0] {
        ctx.graph.trans_z(dist)
    } else {
        let av = ctx.graph.const_vec3(axis);
        let sv = ctx.graph.vec3_scale(dist, av);
        ctx.graph.trans_from_vec(sv)
    };
    ctx.graph.compose(pose, t)
}

fn builtin_rx() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let (angle_id, _angle_val) = as_graph_scalar(value, "rx angle")?;
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let pose = as_pose(base, "rx base")?;
            let result = emit_axis_rotation(ctx, [1.0, 0.0, 0.0], angle_id, pose);
            Ok(RtValue::Pose(result))
        })))
    }))
}

fn builtin_ry() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let (angle_id, _angle_val) = as_graph_scalar(value, "ry angle")?;
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let pose = as_pose(base, "ry base")?;
            let result = emit_axis_rotation(ctx, [0.0, 1.0, 0.0], angle_id, pose);
            Ok(RtValue::Pose(result))
        })))
    }))
}

fn builtin_rz() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let (angle_id, _angle_val) = as_graph_scalar(value, "rz angle")?;
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let pose = as_pose(base, "rz base")?;
            let result = emit_axis_rotation(ctx, [0.0, 0.0, 1.0], angle_id, pose);
            Ok(RtValue::Pose(result))
        })))
    }))
}

fn builtin_tx() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let (dist_id, _dist_val) = as_graph_scalar(value, "tx dist")?;
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let pose = as_pose(base, "tx base")?;
            let result = emit_axis_translation(ctx, [1.0, 0.0, 0.0], dist_id, pose);
            Ok(RtValue::Pose(result))
        })))
    }))
}

fn builtin_ty() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let (dist_id, _dist_val) = as_graph_scalar(value, "ty dist")?;
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let pose = as_pose(base, "ty base")?;
            let result = emit_axis_translation(ctx, [0.0, 1.0, 0.0], dist_id, pose);
            Ok(RtValue::Pose(result))
        })))
    }))
}

fn builtin_tz() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let (dist_id, _dist_val) = as_graph_scalar(value, "tz dist")?;
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let pose = as_pose(base, "tz base")?;
            let result = emit_axis_translation(ctx, [0.0, 0.0, 1.0], dist_id, pose);
            Ok(RtValue::Pose(result))
        })))
    }))
}

// Free variable versions

fn builtin_rxfree() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, base| {
        let pose = as_pose(base, "rxfree base")?;
        let angle = ctx.fresh_free_var(None);
        let result = emit_axis_rotation(ctx, [1.0, 0.0, 0.0], angle, pose);
        Ok(RtValue::Pose(result))
    }))
}

fn builtin_ryfree() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, base| {
        let pose = as_pose(base, "ryfree base")?;
        let angle = ctx.fresh_free_var(None);
        let result = emit_axis_rotation(ctx, [0.0, 1.0, 0.0], angle, pose);
        Ok(RtValue::Pose(result))
    }))
}

fn builtin_rzfree() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, base| {
        let pose = as_pose(base, "rzfree base")?;
        let angle = ctx.fresh_free_var(None);
        let result = emit_axis_rotation(ctx, [0.0, 0.0, 1.0], angle, pose);
        Ok(RtValue::Pose(result))
    }))
}

fn builtin_txfree() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, base| {
        let pose = as_pose(base, "txfree base")?;
        let dist = ctx.fresh_free_var(None);
        let result = emit_axis_translation(ctx, [1.0, 0.0, 0.0], dist, pose);
        Ok(RtValue::Pose(result))
    }))
}

fn builtin_tyfree() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, base| {
        let pose = as_pose(base, "tyfree base")?;
        let dist = ctx.fresh_free_var(None);
        let result = emit_axis_translation(ctx, [0.0, 1.0, 0.0], dist, pose);
        Ok(RtValue::Pose(result))
    }))
}

fn builtin_tzfree() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, base| {
        let pose = as_pose(base, "tzfree base")?;
        let dist = ctx.fresh_free_var(None);
        let result = emit_axis_translation(ctx, [0.0, 0.0, 1.0], dist, pose);
        Ok(RtValue::Pose(result))
    }))
}

// General axis rotation/translation builtins

fn builtin_one_dof_rotation() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx, x| {
        let x = as_const(x, "x")?;
        Ok(RtValue::Func(RtFunc::new(move |_ctx, y| {
            let y = as_const(y, "y")?;
            Ok(RtValue::Func(RtFunc::new(move |_ctx, z| {
                let z = as_const(z, "z")?;
                Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
                    let pose = as_pose(base, "one_dof_rotation base")?;
                    let angle = ctx.fresh_free_var(None);
                    let axis = [x, y, z];
                    let av = ctx.graph.const_vec3(axis);
                    let sv = ctx.graph.vec3_scale(angle, av);
                    let r = ctx.graph.rot_exp(sv);
                    let t = ctx.graph.rot_to_transform(r);
                    let result = ctx.graph.compose(pose, t);
                    Ok(RtValue::Pose(result))
                })))
            })))
        })))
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
                    let (dist_id, _dist_val) = as_graph_scalar(value, "linear_translation dist")?;
                    Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
                        let pose = as_pose(base, "linear_translation base")?;
                        let axis = [x, y, z];
                        let result = emit_axis_translation(ctx, axis, dist_id, pose);
                        Ok(RtValue::Pose(result))
                    })))
                })))
            })))
        })))
    }))
}

fn builtin_two_dof_rotation() -> RtValue {
    RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
        let pose = as_pose(base, "two_dof_rotation base")?;
        let a = ctx.fresh_free_var(None);
        let b = ctx.fresh_free_var(None);
        let rx = ctx.graph.rot_x(a);
        let ry = ctx.graph.rot_y(b);
        let r = ctx.graph.rot_compose(rx, ry);
        let t = ctx.graph.rot_to_transform(r);
        let result = ctx.graph.compose(pose, t);
        Ok(RtValue::Pose(result))
    }))
}

fn builtin_three_dof_rotation() -> RtValue {
    RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
        let pose = as_pose(base, "three_dof_rotation base")?;
        let a = ctx.fresh_free_var(None);
        let b = ctx.fresh_free_var(None);
        let c = ctx.fresh_free_var(None);
        let rx = ctx.graph.rot_x(a);
        let ry = ctx.graph.rot_y(b);
        let rz = ctx.graph.rot_z(c);
        let rxy = ctx.graph.rot_compose(rx, ry);
        let r = ctx.graph.rot_compose(rxy, rz);
        let t = ctx.graph.rot_to_transform(r);
        let result = ctx.graph.compose(pose, t);
        Ok(RtValue::Pose(result))
    }))
}

fn builtin_two_dof_translation() -> RtValue {
    RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
        let pose = as_pose(base, "two_dof_translation base")?;
        let a = ctx.fresh_free_var(None);
        let b = ctx.fresh_free_var(None);
        let tx = ctx.graph.trans_x(a);
        let ty = ctx.graph.trans_y(b);
        let tt = ctx.graph.compose(tx, ty);
        let result = ctx.graph.compose(pose, tt);
        Ok(RtValue::Pose(result))
    }))
}

fn builtin_three_dof_translation() -> RtValue {
    RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
        let pose = as_pose(base, "three_dof_translation base")?;
        let a = ctx.fresh_free_var(None);
        let b = ctx.fresh_free_var(None);
        let c = ctx.fresh_free_var(None);
        let tx = ctx.graph.trans_x(a);
        let ty = ctx.graph.trans_y(b);
        let tz = ctx.graph.trans_z(c);
        let txy = ctx.graph.compose(tx, ty);
        let tt = ctx.graph.compose(txy, tz);
        let result = ctx.graph.compose(pose, tt);
        Ok(RtValue::Pose(result))
    }))
}

fn builtin_collapse() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx, op1| {
        let op1_id = as_pose(op1, "collapse first argument")?;
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, op2| {
            let op2_id = as_pose(op2, "collapse second argument")?;

            // Translation residuals: 3 components of (t1 - t2)
            let t1 = ctx.graph.get_translation(op1_id);
            let t2 = ctx.graph.get_translation(op2_id);
            let tdiff = ctx.graph.vec3_sub(t1, t2);
            let tx = ctx.graph.vec3_x(tdiff);
            let ty = ctx.graph.vec3_y(tdiff);
            let tz = ctx.graph.vec3_z(tdiff);
            ctx.graph.add_residual(tx);
            ctx.graph.add_residual(ty);
            ctx.graph.add_residual(tz);

            // Rotation residuals: 3 components of log(R1^-1 * R2)
            let r1 = ctx.graph.get_rotation(op1_id);
            let r2 = ctx.graph.get_rotation(op2_id);
            let r1_inv = ctx.graph.rot_invert(r1);
            let rrel = ctx.graph.rot_compose(r1_inv, r2);
            let rv = ctx.graph.rot_log(rrel);
            let rx = ctx.graph.vec3_x(rv);
            let ry = ctx.graph.vec3_y(rv);
            let rz = ctx.graph.vec3_z(rv);
            ctx.graph.add_residual(rx);
            ctx.graph.add_residual(ry);
            ctx.graph.add_residual(rz);

            // Return op1's pose (the "canonical" side)
            Ok(RtValue::Pose(op1_id))
        })))
    }))
}

// =========================================================================
// Scalar math builtins
// =========================================================================

fn builtin_sin() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, value: RtValue| {
        let (eid, val) = as_graph_scalar(value, "sin")?;
        let result_id = ctx.graph.sin(eid);
        let result_val = val.map(|x| x.sin());
        Ok(RtValue::Scalar(result_id, result_val, None))
    }))
}

fn builtin_cos() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, value: RtValue| {
        let (eid, val) = as_graph_scalar(value, "cos")?;
        let result_id = ctx.graph.cos(eid);
        let result_val = val.map(|x| x.cos());
        Ok(RtValue::Scalar(result_id, result_val, None))
    }))
}

// =========================================================================
// Collection builtins
// =========================================================================

fn builtin_len() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, value: RtValue| {
        let RtValue::List(items) = value else {
            return Err("len expects a list".into());
        };
        let n = items.len() as f64;
        let expr = ctx.graph.constant(n);
        Ok(RtValue::Scalar(expr, Some(n), None))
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

// =========================================================================
// Format / print / plot
// =========================================================================

fn format_value(value: &RtValue) -> String {
    match value {
        RtValue::Scalar(_, val, _) => {
            match val {
                Some(v) => format!("{}", v),
                None => "?".into(),
            }
        }
        RtValue::Pose(id) => format!("pose({:?})", id),
        RtValue::Func(_) => "<function>".into(),
        RtValue::List(items) => {
            let inner: Vec<String> = items.iter().map(|v| format_value(v)).collect();
            format!("[{}]", inner.join(", "))
        }
        RtValue::Tuple(items) => {
            let inner: Vec<String> = items.iter().map(|v| format_value(v)).collect();
            format!("({})", inner.join(", "))
        }
        RtValue::Str(s) => s.clone(),
        RtValue::Unit => "()".into(),
    }
}

fn builtin_printfn() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, value: RtValue| {
        let text = format_value(&value);
        ctx.sections.push(OutputSection::Text { content: text, verbose: false });
        Ok(RtValue::Unit)
    }))
}

fn resolve_scalar(v: &RtValue) -> Option<f64> {
    match v {
        RtValue::Scalar(_, Some(x), _) => Some(*x),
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
                let x = resolve_scalar(&triple[0])
                    .ok_or_else(|| format!("plot: row {} item {} x must be a resolved scalar", ri, ci))?;
                let y = resolve_scalar(&triple[1])
                    .ok_or_else(|| format!("plot: row {} item {} y must be a resolved scalar", ri, ci))?;
                let z = resolve_scalar(&triple[2])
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
                let x = resolve_scalar(&pair[0])
                    .ok_or_else(|| format!("plot: item {} x must be a resolved scalar", i))?;
                let y = resolve_scalar(&pair[1])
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
                let x = resolve_scalar(&triple[0])
                    .ok_or_else(|| format!("plot: item {} x must be a resolved scalar", i))?;
                let y = resolve_scalar(&triple[1])
                    .ok_or_else(|| format!("plot: item {} y must be a resolved scalar", i))?;
                let z = resolve_scalar(&triple[2])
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
                    let expr = ctx.graph.constant(v);
                    items.push(RtValue::Scalar(expr, Some(v), None));
                }
                Ok(RtValue::List(items))
            })))
        })))
    }))
}

// =========================================================================
// Stubbed builtins (not yet implemented)
// =========================================================================

fn builtin_stub(name: &'static str) -> RtValue {
    RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, _value: RtValue| {
        Err(format!("{} is not yet implemented", name))
    }))
}

// =========================================================================
// Initial context and public API
// =========================================================================

pub fn initial_ctx() -> Ctx {
    let mut ctx = Ctx::new();

    let origin_id = builtin_origin(&mut ctx);
    ctx.env.insert("origin".into(), RtValue::Pose(origin_id));
    ctx.env.insert("ori".into(), RtValue::Pose(origin_id));

    let pi_val = std::f64::consts::PI;
    let pi_expr = ctx.graph.constant(pi_val);
    ctx.env.insert("PI".into(), RtValue::Scalar(pi_expr, Some(pi_val), None));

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
    ctx.env.insert("passive".into(), builtin_stub("passive"));
    ctx.env.insert("active".into(), builtin_stub("active"));
    ctx.env.insert("collapse".into(), builtin_collapse());
    ctx.env.insert("mesh".into(), builtin_stub("mesh"));
    ctx.env.insert("show".into(), builtin_stub("show"));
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
        let RtValue::List(items_a) = list_a else {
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
    ctx.env.insert("solve".into(), builtin_stub("solve"));
    ctx.env.insert("solve_load".into(), builtin_stub("solve_load"));
    ctx.env.insert("animate".into(), builtin_stub("animate"));
    ctx.env.insert("plot".into(), builtin_plot());
    ctx.env.insert("range".into(), builtin_range());

    ctx
}

pub fn eval_to_graph(program: &Program) -> Result<Graph, String> {
    let mut ctx = initial_ctx();
    eval_program(&mut ctx, program)?;
    Ok(ctx.graph.build())
}

pub fn eval_to_sections(program: &Program) -> Result<Vec<OutputSection>, String> {
    let mut ctx = initial_ctx();
    eval_program(&mut ctx, program)?;
    Ok(ctx.sections)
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

            let val = match &val {
                RtValue::Pose(eid) => {
                    ctx.graph.name_output(name.clone(), *eid);
                    val
                }
                RtValue::Scalar(eid, value, _) => {
                    RtValue::Scalar(*eid, *value, Some(name.clone()))
                }
                _ => val,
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
            let expr = ctx.graph.constant(*x);
            Ok(RtValue::Scalar(expr, Some(*x), None))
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
            let result = match fv {
                RtValue::Func(fun) => fun.call(ctx, xv),
                _ => Err("attempted to apply a non-function".into()),
            };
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
                    let a = eval_expr(ctx, lhs)?;
                    let fv = eval_expr(ctx, rhs)?;
                    match fv {
                        RtValue::Func(fun) => fun.call(ctx, a),
                        _ => Err("right side of |> must be a function".into()),
                    }
                }
                InfixOp::Compose => {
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
                    // Arithmetic: emit graph ops for ALL scalars, const-propagate
                    let a = eval_expr(ctx, lhs)?;
                    let b = eval_expr(ctx, rhs)?;
                    let (a_id, a_val) = as_graph_scalar(a, "lhs")?;
                    let (b_id, b_val) = as_graph_scalar(b, "rhs")?;
                    let (result_id, result_val) = match op {
                        InfixOp::Add => {
                            let id = ctx.graph.add(a_id, b_id);
                            let val = a_val.zip(b_val).map(|(a, b)| a + b);
                            (id, val)
                        }
                        InfixOp::Sub => {
                            let id = ctx.graph.sub(a_id, b_id);
                            let val = a_val.zip(b_val).map(|(a, b)| a - b);
                            (id, val)
                        }
                        InfixOp::Mul => {
                            let id = ctx.graph.mul(a_id, b_id);
                            let val = a_val.zip(b_val).map(|(a, b)| a * b);
                            (id, val)
                        }
                        InfixOp::Div => {
                            let id = ctx.graph.div(a_id, b_id);
                            let val = a_val.zip(b_val).map(|(a, b)| a / b);
                            (id, val)
                        }
                        _ => unreachable!(),
                    };
                    Ok(RtValue::Scalar(result_id, result_val, None))
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn curried_fun_with_map() {
        use crate::dsl_parser;

        let source = r#"
let f = fun x y -> (x, y) end
map (f 1.0) [2.0; 3.0] |> plot
"#;
        let program = dsl_parser::parse(source).expect("parse failed");
        let sections = eval_to_sections(&program).expect("eval failed");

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

        let source = r#"
let f = fun x y -> (x, y, x) end
let xs = [1.0; 2.0]
let row = fun x -> map (f x) xs end
flat_map row xs |> plot
"#;
        let program = dsl_parser::parse(source).expect("parse failed");
        let sections = eval_to_sections(&program).expect("eval failed");

        let plot3d = sections.iter().find(|s| matches!(s, OutputSection::Plot3D { .. }));
        assert!(plot3d.is_some(), "expected a Plot3D section, got: {:?}", sections);
        if let Some(OutputSection::Plot3D { points, .. }) = plot3d {
            assert_eq!(points.len(), 4); // 2×2 grid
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

        let source = r#"
let f = fun a1 ->
    let g = fun a2 -> (a1, a2) end
    g
end
map (f 1.0) [2.0; 3.0] |> plot
"#;
        let program = dsl_parser::parse(source).expect("parse failed");
        let sections = eval_to_sections(&program).expect("eval failed");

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
        let sections = eval_to_sections(&program).expect("eval failed");

        let surface = sections.iter().find(|s| matches!(s, OutputSection::SurfacePlot3D { .. }));
        assert!(surface.is_some(), "expected a SurfacePlot3D section, got: {:?}", sections);
        if let Some(OutputSection::SurfacePlot3D { rows, .. }) = surface {
            assert_eq!(rows.len(), 3, "expected 3 rows");
            assert_eq!(rows[0].len(), 3, "expected 3 columns per row");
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
        let sections = eval_to_sections(&program).expect("eval failed");
        let json = serde_json::to_string_pretty(&sections).unwrap();
        println!("{}", json);
        assert!(json.contains("surface3d"));
    }

    #[test]
    fn graph_from_rx() {
        let program = crate::dsl_parser::parse("rx 0.5 origin").unwrap();
        let graph = eval_to_graph(&program).unwrap();
        assert!(graph.outputs.contains_key("origin"));
        assert!(graph.free_vars.is_empty());
    }

    #[test]
    fn graph_from_collapse() {
        let program = crate::dsl_parser::parse("rxfree origin\ntx 1.0 origin\ncollapse pop pop").unwrap();
        let graph = eval_to_graph(&program).unwrap();
        assert_eq!(graph.free_vars.len(), 1);
        assert_eq!(graph.residuals.len(), 6);
    }

    #[test]
    fn arithmetic_on_unknowns() {
        // Previously this would fail because +/-/*// required constants
        let program = crate::dsl_parser::parse("let x = unknown ()\nlet y = x + 1.0").unwrap();
        let graph = eval_to_graph(&program).unwrap();
        assert_eq!(graph.free_vars.len(), 1);
    }

    #[test]
    fn sin_cos_on_unknowns() {
        let program = crate::dsl_parser::parse("let x = unknown ()\nlet y = sin x").unwrap();
        let graph = eval_to_graph(&program).unwrap();
        assert_eq!(graph.free_vars.len(), 1);
    }
}
