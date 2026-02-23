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
pub struct LetBinding { pub names: Vec<Ident>, pub value: S<Expr> }

pub type Block = Program;

// Evaluator

use crate::graph::{ExprId, GraphBuilder, Graph, Value};
use crate::graph_solver;
use crate::output::{OutputSection, ModelNode, ModelVariable, NodeTransform, NodeVariable, MeshAttachmentOutput, InlineGeometryOutput, AnimationFrame};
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
    Rotation(ExprId),                              // graph node (Rotation/SO(3) type)
    Translation(ExprId),                           // graph node (Vector3 — pure R³ translation)
    Func(RtFunc),
    List(Vec<RtValue>),
    Tuple(Vec<RtValue>),
    Str(String),
    Unit,
    Shape(SdfTree),
}

/// Feature-independent SDF shape tree. Leaf nodes reference graph expressions
/// so parameters can be re-evaluated when controls change.
#[derive(Clone, Debug)]
pub enum SdfTree {
    Sphere(ExprId),           // radius expr
    Cube(ExprId),             // side expr
    Cylinder(ExprId, ExprId), // radius, height exprs
    Union(Box<SdfTree>, Box<SdfTree>),
    Intersection(Box<SdfTree>, Box<SdfTree>),
    Difference(Box<SdfTree>, Box<SdfTree>),
}

impl fmt::Debug for RtValue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            RtValue::Scalar(eid, val, name) => write!(f, "Scalar({:?}, {:?}, {:?})", eid, val, name),
            RtValue::Pose(id) => write!(f, "Pose({:?})", id),
            RtValue::Rotation(id) => write!(f, "Rotation({:?})", id),
            RtValue::Translation(id) => write!(f, "Translation({:?})", id),
            RtValue::Func(_) => write!(f, "Func(<function>)"),
            RtValue::List(items) => write!(f, "List(len={})", items.len()),
            RtValue::Tuple(items) => write!(f, "Tuple(len={})", items.len()),
            RtValue::Str(s) => write!(f, "Str({:?})", s),
            RtValue::Unit => write!(f, "Unit"),
            RtValue::Shape(tree) => write!(f, "Shape({:?})", tree),
        }
    }
}

// Kinematic metadata types

#[derive(Clone)]
pub struct ArcMeta {
    pub parent_expr_id: ExprId,
    pub radius_expr_id: ExprId,
    pub sweep_expr_id: ExprId,
    pub along: [f64; 3],
    pub across: [f64; 3],
    pub through: [f64; 3],
}

#[derive(Clone)]
pub struct KinematicNodeMeta {
    pub expr_id: ExprId,
    pub name: Option<String>,
    pub node_type: String,
    pub parent: Option<usize>,  // index into kinematic_nodes
    pub vars: Vec<KinematicVarMeta>,
    pub arc_meta: Option<ArcMeta>,
}

#[derive(Clone)]
pub struct KinematicVarMeta {
    pub label: String,
    pub expr_id: ExprId,
    pub is_free: bool,
}

#[derive(Clone)]
pub struct SolvedState {
    pub graph: Graph,
    pub solved_vars: Vec<f64>,
    /// ExprIds that were unknown vars before freezing (now Op::Constant).
    pub frozen_unknown_eids: Vec<ExprId>,
}

/// Snapshot of everything needed to re-evaluate a model with changed control values.
/// Stored per model ID so resolve_model can cheaply re-solve without re-tracing the DSL.
#[derive(Clone)]
pub struct GraphModelSnapshot {
    pub graph: Graph,
    pub solved_vars: Vec<f64>,
    pub kinematic_nodes: Vec<KinematicNodeMeta>,
    pub root_knode: usize,
    pub camera_id: Option<ExprId>,
    pub control_eids: Vec<ExprId>,
    pub inline_geometries: Vec<InlineGeometryData>,
    pub pose_to_knode: HashMap<usize, usize>,
}

// Mesh attachment (URL bound to a kinematic pose node)
#[derive(Clone, Debug)]
pub struct MeshAttachment {
    pub url: String,
    pub pose_id: ExprId,
}

// Inline geometry data — stores the SdfTree so it can be re-meshed when controls change
#[derive(Clone, Debug)]
pub struct InlineGeometryData {
    pub sdf: SdfTree,
    pub pose_id: ExprId,
}

// Context for the evaluator
pub struct Ctx {
    pub env: HashMap<String, RtValue>,
    pub stack: Vec<RtValue>,
    pub graph: GraphBuilder,
    pub next_free_var: usize,
    pub sections: Vec<OutputSection>,
    pub kinematic_nodes: Vec<KinematicNodeMeta>,
    pub pose_to_knode: HashMap<usize, usize>,  // ExprId.0 → kinematic_nodes index
    pub solved: Option<SolvedState>,
    pub next_model_id: usize,
    pub model_snapshots: HashMap<usize, GraphModelSnapshot>,
    pub mesh_attachments: Vec<MeshAttachment>,
    pub inline_geometries: Vec<InlineGeometryData>,
    pub last_op_axis: HashMap<usize, [f64; 3]>,  // ExprId.0 → axis of last operation
}

impl Ctx {
    pub fn new() -> Self {
        Self {
            env: HashMap::new(),
            stack: vec![],
            graph: GraphBuilder::new(),
            next_free_var: 0,
            sections: Vec::new(),
            kinematic_nodes: Vec::new(),
            pose_to_knode: HashMap::new(),
            solved: None,
            next_model_id: 0,
            model_snapshots: HashMap::new(),
            mesh_attachments: Vec::new(),
            inline_geometries: Vec::new(),
            last_op_axis: HashMap::new(),
        }
    }

    pub fn fresh_free_var(&mut self, name: Option<String>, initial: f64) -> ExprId {
        let id = self.next_free_var;
        self.next_free_var += 1;
        self.graph.free_var(id, name, initial)
    }

    pub fn fresh_unknown_var(&mut self, name: Option<String>, initial: f64) -> ExprId {
        let id = self.next_free_var;
        self.next_free_var += 1;
        self.graph.unknown_var(id, name, initial)
    }
}

fn register_kinematic_node(
    ctx: &mut Ctx,
    expr_id: ExprId,
    parent_expr_id: Option<ExprId>,
    node_type: &str,
    vars: Vec<KinematicVarMeta>,
) {
    let parent = parent_expr_id.and_then(|p| ctx.pose_to_knode.get(&p.0).copied());
    let idx = ctx.kinematic_nodes.len();
    ctx.kinematic_nodes.push(KinematicNodeMeta {
        expr_id,
        name: None,
        node_type: node_type.to_string(),
        parent,
        vars,
        arc_meta: None,
    });
    ctx.pose_to_knode.insert(expr_id.0, idx);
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

#[allow(dead_code)]
fn as_pose(v: RtValue, what: &str) -> Result<ExprId, String> {
    match v {
        RtValue::Pose(id) => Ok(id),
        _ => Err(format!("{what} must be a pose, got {:?}", v)),
    }
}

/// Like as_pose but auto-promotes Rotation → Transform via RotToTransform.
pub fn as_pose_auto(ctx: &mut Ctx, v: RtValue, what: &str) -> Result<ExprId, String> {
    match v {
        RtValue::Pose(id) => Ok(id),
        RtValue::Rotation(rot_id) => Ok(ctx.graph.rot_to_transform(rot_id)),
        RtValue::Translation(t) => Ok(ctx.graph.trans_from_vec(t)),
        _ => Err(format!("{what} must be a pose, rotation, or translation, got {:?}", v)),
    }
}

#[allow(dead_code)]
fn as_rotation(v: RtValue, what: &str) -> Result<ExprId, String> {
    match v {
        RtValue::Rotation(id) => Ok(id),
        _ => Err(format!("{what} must be a rotation, got {:?}", v)),
    }
}

// =========================================================================
// Kinematic builtins — emit graph ops
// =========================================================================

fn builtin_unknown() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, arg: RtValue| {
        let initial = match &arg {
            RtValue::Scalar(_, Some(v), _) => *v,
            _ => 0.0,
        };
        let expr = ctx.fresh_unknown_var(None, initial);
        Ok(RtValue::Scalar(expr, None, None))
    }))
}

fn builtin_free() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, arg: RtValue| {
        let initial = match &arg {
            RtValue::Scalar(_, Some(v), _) => *v,
            _ => 0.0,
        };
        let expr = ctx.fresh_free_var(None, initial);
        Ok(RtValue::Scalar(expr, None, None))
    }))
}

fn builtin_origin(ctx: &mut Ctx) -> ExprId {
    let id = ctx.graph.identity_t();
    ctx.graph.name_output("origin".into(), id);
    register_kinematic_node(ctx, id, None, "position", vec![]);
    id
}

fn builtin_rot(ctx: &mut Ctx) -> ExprId {
    ctx.graph.identity_r()
}

/// Helper: build a pure rotation (SO(3)) about a given axis from angle ExprId
fn emit_pure_rotation(ctx: &mut Ctx, axis: [f64; 3], angle: ExprId) -> ExprId {
    if axis == [1.0, 0.0, 0.0] {
        ctx.graph.rot_x(angle)
    } else if axis == [0.0, 1.0, 0.0] {
        ctx.graph.rot_y(angle)
    } else if axis == [0.0, 0.0, 1.0] {
        ctx.graph.rot_z(angle)
    } else {
        let av = ctx.graph.const_vec3(axis);
        let sv = ctx.graph.vec3_scale(angle, av);
        ctx.graph.rot_exp(sv)
    }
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
    let result = ctx.graph.compose(pose, t);
    ctx.last_op_axis.insert(result.0, axis);
    result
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
    let result = ctx.graph.compose(pose, t);
    ctx.last_op_axis.insert(result.0, axis);
    result
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]]
}

/// Given an axis, compute the orthonormal triad (along, across, through).
fn compute_triad(axis: [f64; 3]) -> Result<([f64; 3], [f64; 3], [f64; 3]), String> {
    // Axis-aligned fast path: cyclic permutation
    if axis == [1.0, 0.0, 0.0] { return Ok(([1.0,0.0,0.0], [0.0,1.0,0.0], [0.0,0.0,1.0])); }
    if axis == [0.0, 1.0, 0.0] { return Ok(([0.0,1.0,0.0], [0.0,0.0,1.0], [1.0,0.0,0.0])); }
    if axis == [0.0, 0.0, 1.0] { return Ok(([0.0,0.0,1.0], [1.0,0.0,0.0], [0.0,1.0,0.0])); }

    // General axis
    let len = (axis[0]*axis[0] + axis[1]*axis[1] + axis[2]*axis[2]).sqrt();
    if len < 1e-12 { return Err("along/across/through: previous operation axis is zero-length".into()); }
    let e1 = [axis[0]/len, axis[1]/len, axis[2]/len];

    // Pick reference vector most perpendicular to e1
    let candidates = [[1.0,0.0,0.0], [0.0,1.0,0.0], [0.0,0.0,1.0]];
    let reference = candidates.iter()
        .min_by(|a, b| {
            let da = (a[0]*e1[0] + a[1]*e1[1] + a[2]*e1[2]).abs();
            let db = (b[0]*e1[0] + b[1]*e1[1] + b[2]*e1[2]).abs();
            da.partial_cmp(&db).unwrap()
        }).unwrap();

    let c = cross3(*reference, e1);
    let cl = (c[0]*c[0] + c[1]*c[1] + c[2]*c[2]).sqrt();
    let e2 = [c[0]/cl, c[1]/cl, c[2]/cl];
    let e3 = cross3(e1, e2);

    Ok((e1, e2, e3))
}

fn builtin_relative_translation(name: &'static str, index: usize) -> RtValue {
    RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, value| {
        let (dist_id, _dist_val) = as_graph_scalar(value, &format!("{name} dist"))?;
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let pose = as_pose_auto(ctx, base, &format!("{name} base"))?;
            let axis = ctx.last_op_axis.get(&pose.0)
                .ok_or_else(|| format!("{name}: no previous operation axis on this pose (e.g. bare `origin` has no axis)"))?;
            let triad = compute_triad(*axis)?;
            let chosen = match index { 0 => triad.0, 1 => triad.1, _ => triad.2 };
            let result = emit_axis_translation(ctx, chosen, dist_id, pose);
            register_kinematic_node(ctx, result, Some(pose), "one_dof_trans",
                vec![KinematicVarMeta { label: "dist".into(), expr_id: dist_id, is_free: false }]);
            Ok(RtValue::Pose(result))
        })))
    }))
}

fn builtin_along() -> RtValue { builtin_relative_translation("along", 0) }
fn builtin_across() -> RtValue { builtin_relative_translation("across", 1) }
fn builtin_through() -> RtValue { builtin_relative_translation("through", 2) }

fn builtin_relative_rotation(name: &'static str, index: usize) -> RtValue {
    RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, value| {
        let (angle_id, _angle_val) = as_graph_scalar(value, &format!("{name} angle"))?;
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let pose = as_pose_auto(ctx, base, &format!("{name} base"))?;
            let axis = ctx.last_op_axis.get(&pose.0)
                .ok_or_else(|| format!("{name}: no previous operation axis on this pose (e.g. bare `origin` has no axis)"))?;
            let triad = compute_triad(*axis)?;
            let chosen = match index { 0 => triad.0, 1 => triad.1, _ => triad.2 };
            let result = emit_axis_rotation(ctx, chosen, angle_id, pose);
            register_kinematic_node(ctx, result, Some(pose), "one_dof_rot",
                vec![KinematicVarMeta { label: "angle".into(), expr_id: angle_id, is_free: false }]);
            Ok(RtValue::Pose(result))
        })))
    }))
}

fn builtin_ralong() -> RtValue { builtin_relative_rotation("ralong", 0) }
fn builtin_racross() -> RtValue { builtin_relative_rotation("racross", 1) }
fn builtin_rthrough() -> RtValue { builtin_relative_rotation("rthrough", 2) }

/// Translate a given distance in the perpendicular plane at a given angle.
/// `radial angle dist base` — direction = cos(angle)*across + sin(angle)*through.
/// Both angle and dist can be graph scalars (free variables for the solver).
fn builtin_radial() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let (angle_id, _angle_val) = as_graph_scalar(value, "radial angle")?;
        Ok(RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, value| {
            let (dist_id, _dist_val) = as_graph_scalar(value, "radial dist")?;
            Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
                let pose = as_pose_auto(ctx, base, "radial base")?;
                let axis = ctx.last_op_axis.get(&pose.0)
                    .ok_or_else(|| "radial: no previous operation axis on this pose (e.g. bare `origin` has no axis)".to_string())?;
                let triad = compute_triad(*axis)?;
                // dir = cos(angle)*across + sin(angle)*through
                let ca = ctx.graph.cos(angle_id);
                let sa = ctx.graph.sin(angle_id);
                let across_v = ctx.graph.const_vec3(triad.1);
                let through_v = ctx.graph.const_vec3(triad.2);
                let ca_across = ctx.graph.vec3_scale(ca, across_v);
                let sa_through = ctx.graph.vec3_scale(sa, through_v);
                let dir_v = ctx.graph.vec3_add(ca_across, sa_through);
                // scale by dist and build translation
                let scaled = ctx.graph.vec3_scale(dist_id, dir_v);
                let t = ctx.graph.trans_from_vec(scaled);
                let result = ctx.graph.compose(pose, t);
                // Record the across axis as last_op_axis (angle=0 default)
                ctx.last_op_axis.insert(result.0, triad.1);
                register_kinematic_node(ctx, result, Some(pose), "radial",
                    vec![
                        KinematicVarMeta { label: "angle".into(), expr_id: angle_id, is_free: false },
                        KinematicVarMeta { label: "dist".into(), expr_id: dist_id, is_free: false },
                    ]);
                Ok(RtValue::Pose(result))
            })))
        })))
    }))
}

/// Tangent arc: `tangent_arc radius sweep base`
/// Creates a circular arc that leaves along local X, curving in the XY plane.
fn builtin_tangent_arc() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let (radius_id, _) = as_graph_scalar(value, "tangent_arc radius")?;
        Ok(RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, value| {
            let (sweep_id, _) = as_graph_scalar(value, "tangent_arc sweep")?;
            Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
                let pose = as_pose_auto(ctx, base, "tangent_arc base")?;
                // Fixed triad: along=X, center=Y, rot_axis=Z
                let along = [1.0, 0.0, 0.0];
                let across = [0.0, 1.0, 0.0];
                let through = [0.0, 0.0, 1.0];

                let center_v = ctx.graph.const_vec3(across);
                let rot_axis_v = ctx.graph.const_vec3(through);

                // displacement = r·sin(θ)·along + r·(1-cos(θ))·center
                let sin_theta = ctx.graph.sin(sweep_id);
                let cos_theta = ctx.graph.cos(sweep_id);
                let one = ctx.graph.constant(1.0);
                let one_minus_cos = ctx.graph.sub(one, cos_theta);
                let r_sin = ctx.graph.mul(radius_id, sin_theta);
                let r_omc = ctx.graph.mul(radius_id, one_minus_cos);
                let along_v = ctx.graph.const_vec3(along);
                let disp_along = ctx.graph.vec3_scale(r_sin, along_v);
                let disp_center = ctx.graph.vec3_scale(r_omc, center_v);
                let disp = ctx.graph.vec3_add(disp_along, disp_center);

                // Translation from displacement
                let trans = ctx.graph.trans_from_vec(disp);

                // Rotation: rot_exp(θ · rot_axis)
                let rot_vec = ctx.graph.vec3_scale(sweep_id, rot_axis_v);
                let rot = ctx.graph.rot_exp(rot_vec);
                let rot_t = ctx.graph.rot_to_transform(rot);

                // arc_t = trans * rot, result = pose * arc_t
                let arc_t = ctx.graph.compose(trans, rot_t);
                let result = ctx.graph.compose(pose, arc_t);

                // Store along as last_op_axis
                ctx.last_op_axis.insert(result.0, along);

                register_kinematic_node(ctx, result, Some(pose), "tangent_arc",
                    vec![
                        KinematicVarMeta { label: "radius".into(), expr_id: radius_id, is_free: false },
                        KinematicVarMeta { label: "sweep".into(), expr_id: sweep_id, is_free: false },
                    ]);

                // Set arc_meta on the just-registered node
                let knode_idx = ctx.kinematic_nodes.len() - 1;
                ctx.kinematic_nodes[knode_idx].arc_meta = Some(ArcMeta {
                    parent_expr_id: pose,
                    radius_expr_id: radius_id,
                    sweep_expr_id: sweep_id,
                    along,
                    across,
                    through,
                });

                Ok(RtValue::Pose(result))
            })))
        })))
    }))
}

fn builtin_rx() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let (angle_id, angle_val) = as_graph_scalar(value, "rx angle")?;
        let is_free = angle_val.is_none();
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            match base {
                RtValue::Rotation(rot_id) => {
                    let r = emit_pure_rotation(ctx, [1.0, 0.0, 0.0], angle_id);
                    let result = ctx.graph.rot_compose(rot_id, r);
                    Ok(RtValue::Rotation(result))
                }
                _ => {
                    let pose = as_pose_auto(ctx, base, "rx base")?;
                    let result = emit_axis_rotation(ctx, [1.0, 0.0, 0.0], angle_id, pose);
                    register_kinematic_node(ctx, result, Some(pose), "one_dof_rot",
                        vec![KinematicVarMeta { label: "angle".into(), expr_id: angle_id, is_free }]);
                    Ok(RtValue::Pose(result))
                }
            }
        })))
    }))
}

fn builtin_ry() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let (angle_id, angle_val) = as_graph_scalar(value, "ry angle")?;
        let is_free = angle_val.is_none();
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            match base {
                RtValue::Rotation(rot_id) => {
                    let r = emit_pure_rotation(ctx, [0.0, 1.0, 0.0], angle_id);
                    let result = ctx.graph.rot_compose(rot_id, r);
                    Ok(RtValue::Rotation(result))
                }
                _ => {
                    let pose = as_pose_auto(ctx, base, "ry base")?;
                    let result = emit_axis_rotation(ctx, [0.0, 1.0, 0.0], angle_id, pose);
                    register_kinematic_node(ctx, result, Some(pose), "one_dof_rot",
                        vec![KinematicVarMeta { label: "angle".into(), expr_id: angle_id, is_free }]);
                    Ok(RtValue::Pose(result))
                }
            }
        })))
    }))
}

fn builtin_rz() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let (angle_id, angle_val) = as_graph_scalar(value, "rz angle")?;
        let is_free = angle_val.is_none();
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            match base {
                RtValue::Rotation(rot_id) => {
                    let r = emit_pure_rotation(ctx, [0.0, 0.0, 1.0], angle_id);
                    let result = ctx.graph.rot_compose(rot_id, r);
                    Ok(RtValue::Rotation(result))
                }
                _ => {
                    let pose = as_pose_auto(ctx, base, "rz base")?;
                    let result = emit_axis_rotation(ctx, [0.0, 0.0, 1.0], angle_id, pose);
                    register_kinematic_node(ctx, result, Some(pose), "one_dof_rot",
                        vec![KinematicVarMeta { label: "angle".into(), expr_id: angle_id, is_free }]);
                    Ok(RtValue::Pose(result))
                }
            }
        })))
    }))
}

fn builtin_ra() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, axis_val| {
        let items = match axis_val {
            RtValue::List(v) if v.len() == 3 => v,
            _ => return Err("ra expects a list of 3 scalars for the axis, e.g. ra [1; 0; 0]".into()),
        };
        let ax = as_const(items[0].clone(), "ra axis[0]")?;
        let ay = as_const(items[1].clone(), "ra axis[1]")?;
        let az = as_const(items[2].clone(), "ra axis[2]")?;
        let len = (ax * ax + ay * ay + az * az).sqrt();
        if len < 1e-12 {
            return Err("ra: axis vector must be non-zero".into());
        }
        let axis = [ax / len, ay / len, az / len];
        Ok(RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, angle_val| {
            let (angle_id, angle_val_opt) = as_graph_scalar(angle_val, "ra angle")?;
            let is_free = angle_val_opt.is_none();
            let axis = axis;
            Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
                match base {
                    RtValue::Rotation(rot_id) => {
                        let r = emit_pure_rotation(ctx, axis, angle_id);
                        let result = ctx.graph.rot_compose(rot_id, r);
                        Ok(RtValue::Rotation(result))
                    }
                    _ => {
                        let pose = as_pose_auto(ctx, base, "ra base")?;
                        let result = emit_axis_rotation(ctx, axis, angle_id, pose);
                        register_kinematic_node(ctx, result, Some(pose), "one_dof_rot",
                            vec![KinematicVarMeta { label: "angle".into(), expr_id: angle_id, is_free }]);
                        Ok(RtValue::Pose(result))
                    }
                }
            })))
        })))
    }))
}

fn builtin_tx() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let (dist_id, dist_val) = as_graph_scalar(value, "tx dist")?;
        let is_free = dist_val.is_none();
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let pose = as_pose_auto(ctx, base, "tx base")?;
            let result = emit_axis_translation(ctx, [1.0, 0.0, 0.0], dist_id, pose);
            register_kinematic_node(ctx, result, Some(pose), "one_dof_trans",
                vec![KinematicVarMeta { label: "dist".into(), expr_id: dist_id, is_free }]);
            Ok(RtValue::Pose(result))
        })))
    }))
}

fn builtin_ty() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let (dist_id, dist_val) = as_graph_scalar(value, "ty dist")?;
        let is_free = dist_val.is_none();
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let pose = as_pose_auto(ctx, base, "ty base")?;
            let result = emit_axis_translation(ctx, [0.0, 1.0, 0.0], dist_id, pose);
            register_kinematic_node(ctx, result, Some(pose), "one_dof_trans",
                vec![KinematicVarMeta { label: "dist".into(), expr_id: dist_id, is_free }]);
            Ok(RtValue::Pose(result))
        })))
    }))
}

fn builtin_tz() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let (dist_id, dist_val) = as_graph_scalar(value, "tz dist")?;
        let is_free = dist_val.is_none();
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let pose = as_pose_auto(ctx, base, "tz base")?;
            let result = emit_axis_translation(ctx, [0.0, 0.0, 1.0], dist_id, pose);
            register_kinematic_node(ctx, result, Some(pose), "one_dof_trans",
                vec![KinematicVarMeta { label: "dist".into(), expr_id: dist_id, is_free }]);
            Ok(RtValue::Pose(result))
        })))
    }))
}

/// t1: rotate to face Y (Rz(π/2)), then translate along X by dist
fn builtin_t1() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let (dist_id, dist_val) = as_graph_scalar(value, "t1 dist")?;
        let is_free = dist_val.is_none();
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let pose = as_pose_auto(ctx, base, "t1 base")?;
            // Rz(π/2) to face Y
            let half_pi = ctx.graph.constant(std::f64::consts::FRAC_PI_2);
            let rot = ctx.graph.rot_z(half_pi);
            let rot_t = ctx.graph.rot_to_transform(rot);
            let rotated = ctx.graph.compose(pose, rot_t);
            // Translate along X
            let trans = ctx.graph.trans_x(dist_id);
            let result = ctx.graph.compose(rotated, trans);
            ctx.last_op_axis.insert(result.0, [1.0, 0.0, 0.0]);
            register_kinematic_node(ctx, result, Some(pose), "one_dof_trans",
                vec![KinematicVarMeta { label: "dist".into(), expr_id: dist_id, is_free }]);
            Ok(RtValue::Pose(result))
        })))
    }))
}

/// t2: rotate to face Z (Ry(-π/2)), then translate along X by dist
fn builtin_t2() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let (dist_id, dist_val) = as_graph_scalar(value, "t2 dist")?;
        let is_free = dist_val.is_none();
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let pose = as_pose_auto(ctx, base, "t2 base")?;
            // Ry(-π/2) to face Z
            let neg_half_pi = ctx.graph.constant(-std::f64::consts::FRAC_PI_2);
            let rot = ctx.graph.rot_y(neg_half_pi);
            let rot_t = ctx.graph.rot_to_transform(rot);
            let rotated = ctx.graph.compose(pose, rot_t);
            // Translate along X
            let trans = ctx.graph.trans_x(dist_id);
            let result = ctx.graph.compose(rotated, trans);
            ctx.last_op_axis.insert(result.0, [1.0, 0.0, 0.0]);
            register_kinematic_node(ctx, result, Some(pose), "one_dof_trans",
                vec![KinematicVarMeta { label: "dist".into(), expr_id: dist_id, is_free }]);
            Ok(RtValue::Pose(result))
        })))
    }))
}

/// t1o: rotate to face -Y (Rz(-π/2)), then translate along X by dist
fn builtin_t1o() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let (dist_id, dist_val) = as_graph_scalar(value, "t1o dist")?;
        let is_free = dist_val.is_none();
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let pose = as_pose_auto(ctx, base, "t1o base")?;
            // Rz(-π/2) to face -Y
            let neg_half_pi = ctx.graph.constant(-std::f64::consts::FRAC_PI_2);
            let rot = ctx.graph.rot_z(neg_half_pi);
            let rot_t = ctx.graph.rot_to_transform(rot);
            let rotated = ctx.graph.compose(pose, rot_t);
            // Translate along X
            let trans = ctx.graph.trans_x(dist_id);
            let result = ctx.graph.compose(rotated, trans);
            ctx.last_op_axis.insert(result.0, [1.0, 0.0, 0.0]);
            register_kinematic_node(ctx, result, Some(pose), "one_dof_trans",
                vec![KinematicVarMeta { label: "dist".into(), expr_id: dist_id, is_free }]);
            Ok(RtValue::Pose(result))
        })))
    }))
}

/// t2o: rotate to face -Z (Ry(π/2)), then translate along X by dist
fn builtin_t2o() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, value| {
        let (dist_id, dist_val) = as_graph_scalar(value, "t2o dist")?;
        let is_free = dist_val.is_none();
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let pose = as_pose_auto(ctx, base, "t2o base")?;
            // Ry(π/2) to face -Z
            let half_pi = ctx.graph.constant(std::f64::consts::FRAC_PI_2);
            let rot = ctx.graph.rot_y(half_pi);
            let rot_t = ctx.graph.rot_to_transform(rot);
            let rotated = ctx.graph.compose(pose, rot_t);
            // Translate along X
            let trans = ctx.graph.trans_x(dist_id);
            let result = ctx.graph.compose(rotated, trans);
            ctx.last_op_axis.insert(result.0, [1.0, 0.0, 0.0]);
            register_kinematic_node(ctx, result, Some(pose), "one_dof_trans",
                vec![KinematicVarMeta { label: "dist".into(), expr_id: dist_id, is_free }]);
            Ok(RtValue::Pose(result))
        })))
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
                    let pose = as_pose_auto(ctx, base, "one_dof_rotation base")?;
                    let angle = ctx.fresh_free_var(None, 0.0);
                    let axis = [x, y, z];
                    let av = ctx.graph.const_vec3(axis);
                    let sv = ctx.graph.vec3_scale(angle, av);
                    let r = ctx.graph.rot_exp(sv);
                    let t = ctx.graph.rot_to_transform(r);
                    let result = ctx.graph.compose(pose, t);
                    ctx.last_op_axis.insert(result.0, axis);
                    register_kinematic_node(ctx, result, Some(pose), "one_dof_rot",
                        vec![KinematicVarMeta { label: "angle".into(), expr_id: angle, is_free: true }]);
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
                        let pose = as_pose_auto(ctx, base, "linear_translation base")?;
                        let axis = [x, y, z];
                        let result = emit_axis_translation(ctx, axis, dist_id, pose);
                        register_kinematic_node(ctx, result, Some(pose), "one_dof_trans",
                            vec![KinematicVarMeta { label: "dist".into(), expr_id: dist_id, is_free: false }]);
                        Ok(RtValue::Pose(result))
                    })))
                })))
            })))
        })))
    }))
}

fn builtin_two_dof_rotation() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, arr| {
        let items = match arr {
            RtValue::List(v) if v.len() == 2 => v,
            _ => return Err("rxy expects a list of 2 scalars, e.g. rxy [!; !]".into()),
        };
        let (a_id, a_val) = as_graph_scalar(items[0].clone(), "rxy[0]")?;
        let (b_id, b_val) = as_graph_scalar(items[1].clone(), "rxy[1]")?;
        let a_free = a_val.is_none();
        let b_free = b_val.is_none();
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let pose = as_pose_auto(ctx, base, "rxy base")?;
            let rx = ctx.graph.rot_x(a_id);
            let ry = ctx.graph.rot_y(b_id);
            let r = ctx.graph.rot_compose(rx, ry);
            let t = ctx.graph.rot_to_transform(r);
            let result = ctx.graph.compose(pose, t);
            register_kinematic_node(ctx, result, Some(pose), "two_dof_rot", vec![
                KinematicVarMeta { label: "a".into(), expr_id: a_id, is_free: a_free },
                KinematicVarMeta { label: "b".into(), expr_id: b_id, is_free: b_free },
            ]);
            Ok(RtValue::Pose(result))
        })))
    }))
}

fn builtin_three_dof_rotation() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, arr| {
        let items = match arr {
            RtValue::List(v) if v.len() == 3 => v,
            _ => return Err("rxyz expects a list of 3 scalars, e.g. rxyz [!; !; !]".into()),
        };
        let (a_id, a_val) = as_graph_scalar(items[0].clone(), "rxyz[0]")?;
        let (b_id, b_val) = as_graph_scalar(items[1].clone(), "rxyz[1]")?;
        let (c_id, c_val) = as_graph_scalar(items[2].clone(), "rxyz[2]")?;
        let a_free = a_val.is_none();
        let b_free = b_val.is_none();
        let c_free = c_val.is_none();
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let pose = as_pose_auto(ctx, base, "rxyz base")?;
            let rx = ctx.graph.rot_x(a_id);
            let ry = ctx.graph.rot_y(b_id);
            let rz = ctx.graph.rot_z(c_id);
            let rxy = ctx.graph.rot_compose(rx, ry);
            let r = ctx.graph.rot_compose(rxy, rz);
            let t = ctx.graph.rot_to_transform(r);
            let result = ctx.graph.compose(pose, t);
            register_kinematic_node(ctx, result, Some(pose), "three_dof_rot", vec![
                KinematicVarMeta { label: "a".into(), expr_id: a_id, is_free: a_free },
                KinematicVarMeta { label: "b".into(), expr_id: b_id, is_free: b_free },
                KinematicVarMeta { label: "c".into(), expr_id: c_id, is_free: c_free },
            ]);
            Ok(RtValue::Pose(result))
        })))
    }))
}

fn builtin_two_dof_translation() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, arr| {
        let items = match arr {
            RtValue::List(v) if v.len() == 2 => v,
            _ => return Err("txy expects a list of 2 scalars, e.g. txy [!; !]".into()),
        };
        let (a_id, a_val) = as_graph_scalar(items[0].clone(), "txy[0]")?;
        let (b_id, b_val) = as_graph_scalar(items[1].clone(), "txy[1]")?;
        let a_free = a_val.is_none();
        let b_free = b_val.is_none();
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let pose = as_pose_auto(ctx, base, "txy base")?;
            let tx = ctx.graph.trans_x(a_id);
            let ty = ctx.graph.trans_y(b_id);
            let tt = ctx.graph.compose(tx, ty);
            let result = ctx.graph.compose(pose, tt);
            register_kinematic_node(ctx, result, Some(pose), "two_dof_trans", vec![
                KinematicVarMeta { label: "a".into(), expr_id: a_id, is_free: a_free },
                KinematicVarMeta { label: "b".into(), expr_id: b_id, is_free: b_free },
            ]);
            Ok(RtValue::Pose(result))
        })))
    }))
}

fn builtin_three_dof_translation() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, arr| {
        let items = match arr {
            RtValue::List(v) if v.len() == 3 => v,
            _ => return Err("txyz expects a list of 3 scalars, e.g. txyz [!; !; !]".into()),
        };
        let (a_id, a_val) = as_graph_scalar(items[0].clone(), "txyz[0]")?;
        let (b_id, b_val) = as_graph_scalar(items[1].clone(), "txyz[1]")?;
        let (c_id, c_val) = as_graph_scalar(items[2].clone(), "txyz[2]")?;
        let a_free = a_val.is_none();
        let b_free = b_val.is_none();
        let c_free = c_val.is_none();
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, base| {
            let pose = as_pose_auto(ctx, base, "txyz base")?;
            let tx = ctx.graph.trans_x(a_id);
            let ty = ctx.graph.trans_y(b_id);
            let tz = ctx.graph.trans_z(c_id);
            let txy = ctx.graph.compose(tx, ty);
            let tt = ctx.graph.compose(txy, tz);
            let result = ctx.graph.compose(pose, tt);
            register_kinematic_node(ctx, result, Some(pose), "three_dof_trans", vec![
                KinematicVarMeta { label: "a".into(), expr_id: a_id, is_free: a_free },
                KinematicVarMeta { label: "b".into(), expr_id: b_id, is_free: b_free },
                KinematicVarMeta { label: "c".into(), expr_id: c_id, is_free: c_free },
            ]);
            Ok(RtValue::Pose(result))
        })))
    }))
}

/// Weight applied to soft (try_collapse) residuals.
const SOFT_WEIGHT: f64 = 0.01;

enum CollapseArg { Scalar(ExprId), Rotation(ExprId), Pose(ExprId), Translation(ExprId) }

fn add_residual_maybe_soft(ctx: &mut Ctx, expr: ExprId, soft: bool) {
    if soft {
        let w = ctx.graph.constant(SOFT_WEIGHT);
        let weighted = ctx.graph.mul(w, expr);
        ctx.graph.add_soft_residual(weighted);
    } else {
        ctx.graph.add_residual(expr);
    }
}

fn emit_collapse_residuals(ctx: &mut Ctx, arg1: &CollapseArg, op2: RtValue, soft: bool) -> Result<RtValue, String> {
    let name = if soft { "try_collapse" } else { "collapse" };

    // Scalar + Scalar: single residual (a - b)
    if let CollapseArg::Scalar(a_id) = arg1 {
        let (b_id, _) = as_graph_scalar(op2, &format!("{name} second argument (scalar)"))?;
        let diff = ctx.graph.sub(*a_id, b_id);
        add_residual_maybe_soft(ctx, diff, soft);
        return Ok(RtValue::Scalar(*a_id, None, None));
    }

    // Translation + Translation: 3 translation residuals only
    if let CollapseArg::Translation(t1) = arg1 {
        let t2 = match &op2 {
            RtValue::Translation(id) => *id,
            RtValue::Pose(id) => ctx.graph.get_translation(*id),
            _ => return Err(format!("{name} second argument must be a translation or pose")),
        };
        let tdiff = ctx.graph.vec3_sub(*t1, t2);
        let tx = ctx.graph.vec3_x(tdiff);
        let ty = ctx.graph.vec3_y(tdiff);
        let tz = ctx.graph.vec3_z(tdiff);
        add_residual_maybe_soft(ctx, tx, soft);
        add_residual_maybe_soft(ctx, ty, soft);
        add_residual_maybe_soft(ctx, tz, soft);
        return Ok(RtValue::Translation(*t1));
    }

    let (op1_expr, op1_is_rot) = match arg1 {
        CollapseArg::Rotation(id) => (*id, true),
        CollapseArg::Pose(id) => (*id, false),
        CollapseArg::Scalar(_) | CollapseArg::Translation(_) => unreachable!(),
    };
    let (op2_expr, op2_is_rot, op2_is_trans) = match &op2 {
        RtValue::Pose(id) => (*id, false, false),
        RtValue::Rotation(id) => (*id, true, false),
        RtValue::Translation(id) => (*id, false, true),
        _ => return Err(format!("{name} second argument must be a pose, rotation, or translation")),
    };

    if op1_is_rot && op2_is_rot {
        // Rotation-only collapse: 3 rotation residuals
        let r1_inv = ctx.graph.rot_invert(op1_expr);
        let rrel = ctx.graph.rot_compose(r1_inv, op2_expr);
        let rv = ctx.graph.rot_log(rrel);
        let rx = ctx.graph.vec3_x(rv);
        let ry = ctx.graph.vec3_y(rv);
        let rz = ctx.graph.vec3_z(rv);
        add_residual_maybe_soft(ctx, rx, soft);
        add_residual_maybe_soft(ctx, ry, soft);
        add_residual_maybe_soft(ctx, rz, soft);
        Ok(RtValue::Rotation(op1_expr))
    } else {
        // Full 6-DOF collapse: auto-promote rotations/translations to transforms
        let pose1 = if op1_is_rot { ctx.graph.rot_to_transform(op1_expr) } else { op1_expr };
        let pose2 = if op2_is_rot {
            ctx.graph.rot_to_transform(op2_expr)
        } else if op2_is_trans {
            ctx.graph.trans_from_vec(op2_expr)
        } else {
            op2_expr
        };

        // Translation residuals: 3 components of (t1 - t2)
        let t1 = ctx.graph.get_translation(pose1);
        let t2 = ctx.graph.get_translation(pose2);
        let tdiff = ctx.graph.vec3_sub(t1, t2);
        let tx = ctx.graph.vec3_x(tdiff);
        let ty = ctx.graph.vec3_y(tdiff);
        let tz = ctx.graph.vec3_z(tdiff);
        add_residual_maybe_soft(ctx, tx, soft);
        add_residual_maybe_soft(ctx, ty, soft);
        add_residual_maybe_soft(ctx, tz, soft);

        // Rotation residuals: 3 components of log(R1^-1 * R2)
        let r1 = ctx.graph.get_rotation(pose1);
        let r2 = ctx.graph.get_rotation(pose2);
        let r1_inv = ctx.graph.rot_invert(r1);
        let rrel = ctx.graph.rot_compose(r1_inv, r2);
        let rv = ctx.graph.rot_log(rrel);
        let rx = ctx.graph.vec3_x(rv);
        let ry = ctx.graph.vec3_y(rv);
        let rz = ctx.graph.vec3_z(rv);
        add_residual_maybe_soft(ctx, rx, soft);
        add_residual_maybe_soft(ctx, ry, soft);
        add_residual_maybe_soft(ctx, rz, soft);

        Ok(RtValue::Pose(pose1))
    }
}

fn builtin_collapse_impl(soft: bool) -> RtValue {
    RtValue::Func(RtFunc::new(move |_ctx, op1| {
        let arg1 = match &op1 {
            RtValue::Scalar(id, _, _) => CollapseArg::Scalar(*id),
            RtValue::Rotation(id) => CollapseArg::Rotation(*id),
            RtValue::Pose(id) => CollapseArg::Pose(*id),
            RtValue::Translation(id) => CollapseArg::Translation(*id),
            _ => {
                let name = if soft { "try_collapse" } else { "collapse" };
                return Err(format!("{name} first argument must be a scalar, rotation, translation, or pose"));
            }
        };

        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, op2| {
            emit_collapse_residuals(ctx, &arg1, op2, soft)
        })))
    }))
}

fn builtin_collapse() -> RtValue {
    builtin_collapse_impl(false)
}

fn builtin_try_collapse() -> RtValue {
    builtin_collapse_impl(true)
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

fn builtin_angle() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, value: RtValue| {
        match value {
            RtValue::Rotation(rot_id) => {
                let result_id = ctx.graph.rot_angle(rot_id);
                Ok(RtValue::Scalar(result_id, None, None))
            }
            RtValue::Pose(pose_id) => {
                let rot = ctx.graph.get_rotation(pose_id);
                let result_id = ctx.graph.rot_angle(rot);
                Ok(RtValue::Scalar(result_id, None, None))
            }
            _ => Err("angle expects a rotation or pose".into()),
        }
    }))
}

fn builtin_translation() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, value: RtValue| {
        match value {
            RtValue::Translation(_) => Ok(value),
            RtValue::Pose(pose_id) => {
                let t = ctx.graph.get_translation(pose_id);
                Ok(RtValue::Translation(t))
            }
            _ => Err("translation expects a pose or translation".into()),
        }
    }))
}

fn builtin_distance() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, value: RtValue| {
        match value {
            RtValue::Pose(pose_id) => {
                let trans = ctx.graph.get_translation(pose_id);
                let result_id = ctx.graph.vec3_norm(trans);
                Ok(RtValue::Scalar(result_id, None, None))
            }
            RtValue::Translation(t) => {
                let result_id = ctx.graph.vec3_norm(t);
                Ok(RtValue::Scalar(result_id, None, None))
            }
            _ => Err("distance expects a pose or translation".into()),
        }
    }))
}

fn builtin_log() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, value: RtValue| {
        match value {
            RtValue::Scalar(eid, val, _) => {
                // Scalar natural log
                let result_id = ctx.graph.log(eid);
                let result_val = val.map(|x| x.ln());
                Ok(RtValue::Scalar(result_id, result_val, None))
            }
            RtValue::Rotation(rot_id) => {
                // SO(3) log: rotation → 3-element list [wx, wy, wz]
                let omega = ctx.graph.rot_log(rot_id);
                let wx = ctx.graph.vec3_x(omega);
                let wy = ctx.graph.vec3_y(omega);
                let wz = ctx.graph.vec3_z(omega);

                Ok(RtValue::List(vec![
                    RtValue::Scalar(wx, None, None),
                    RtValue::Scalar(wy, None, None),
                    RtValue::Scalar(wz, None, None),
                ]))
            }
            RtValue::Pose(pose_id) => {
                // SE(3) log: rotation → log(R), translation → t
                let rot = ctx.graph.get_rotation(pose_id);
                let omega = ctx.graph.rot_log(rot);
                let wx = ctx.graph.vec3_x(omega);
                let wy = ctx.graph.vec3_y(omega);
                let wz = ctx.graph.vec3_z(omega);

                let trans = ctx.graph.get_translation(pose_id);
                let vx = ctx.graph.vec3_x(trans);
                let vy = ctx.graph.vec3_y(trans);
                let vz = ctx.graph.vec3_z(trans);

                Ok(RtValue::List(vec![
                    RtValue::Scalar(wx, None, None),
                    RtValue::Scalar(wy, None, None),
                    RtValue::Scalar(wz, None, None),
                    RtValue::Scalar(vx, None, None),
                    RtValue::Scalar(vy, None, None),
                    RtValue::Scalar(vz, None, None),
                ]))
            }
            RtValue::Translation(t) => {
                // R³ log: translation → 3-element list [tx, ty, tz]
                let tx = ctx.graph.vec3_x(t);
                let ty = ctx.graph.vec3_y(t);
                let tz = ctx.graph.vec3_z(t);

                Ok(RtValue::List(vec![
                    RtValue::Scalar(tx, None, None),
                    RtValue::Scalar(ty, None, None),
                    RtValue::Scalar(tz, None, None),
                ]))
            }
            _ => Err("log expects a scalar, rotation, translation, or pose".into()),
        }
    }))
}

fn builtin_exp() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, value: RtValue| {
        match value {
            RtValue::Scalar(eid, val, _) => {
                // Scalar exponential
                let result_id = ctx.graph.exp(eid);
                let result_val = val.map(|x| x.exp());
                Ok(RtValue::Scalar(result_id, result_val, None))
            }
            RtValue::List(items) if items.len() == 6 => {
                // SE(3) exp: [wx, wy, wz, vx, vy, vz] → Pose
                let (wx, _) = as_graph_scalar(items[0].clone(), "exp[0] (wx)")?;
                let (wy, _) = as_graph_scalar(items[1].clone(), "exp[1] (wy)")?;
                let (wz, _) = as_graph_scalar(items[2].clone(), "exp[2] (wz)")?;
                let (vx, _) = as_graph_scalar(items[3].clone(), "exp[3] (vx)")?;
                let (vy, _) = as_graph_scalar(items[4].clone(), "exp[4] (vy)")?;
                let (vz, _) = as_graph_scalar(items[5].clone(), "exp[5] (vz)")?;

                let omega = ctx.graph.vec3(wx, wy, wz);
                let rot = ctx.graph.rot_exp(omega);
                let rot_t = ctx.graph.rot_to_transform(rot);

                let trans_v = ctx.graph.vec3(vx, vy, vz);
                let trans_t = ctx.graph.trans_from_vec(trans_v);

                // T = Trans(v) * Rot(ω)  →  (R, v)
                let result = ctx.graph.compose(trans_t, rot_t);
                Ok(RtValue::Pose(result))
            }
            RtValue::List(items) if items.len() == 3 => {
                // SO(3) exp: [wx, wy, wz] → Rotation
                let (wx, _) = as_graph_scalar(items[0].clone(), "exp[0] (wx)")?;
                let (wy, _) = as_graph_scalar(items[1].clone(), "exp[1] (wy)")?;
                let (wz, _) = as_graph_scalar(items[2].clone(), "exp[2] (wz)")?;

                let omega = ctx.graph.vec3(wx, wy, wz);
                let rot = ctx.graph.rot_exp(omega);
                Ok(RtValue::Rotation(rot))
            }
            _ => Err("exp expects a scalar, a 3-element list [wx,wy,wz], or a 6-element list [wx,wy,wz,vx,vy,vz]".into()),
        }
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
        Ok(RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, init| {
            let f_inner = f_outer.clone();
            Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, list| {
                let RtValue::List(items) = list else {
                    return Err("scan expects a list as third argument".into());
                };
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
        RtValue::Rotation(id) => format!("rotation({:?})", id),
        RtValue::Translation(id) => format!("translation({:?})", id),
        RtValue::Func(_) => "[function]".into(),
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
        RtValue::Shape(_) => "[shape]".into(),
    }
}

fn resolve_with_values(value: &RtValue, values: &[Value]) -> RtValue {
    match value {
        RtValue::Scalar(eid, cached, name) => {
            let resolved = cached.or_else(|| {
                if eid.0 < values.len() {
                    if let Value::Scalar(v) = &values[eid.0] { Some(*v) } else { None }
                } else {
                    None
                }
            });
            RtValue::Scalar(*eid, resolved, name.clone())
        }
        RtValue::List(items) => {
            RtValue::List(items.iter().map(|v| resolve_with_values(v, values)).collect())
        }
        RtValue::Tuple(items) => {
            RtValue::Tuple(items.iter().map(|v| resolve_with_values(v, values)).collect())
        }
        other => other.clone(),
    }
}

fn resolve_for_display(ctx: &Ctx, value: &RtValue) -> RtValue {
    let graph = ctx.graph.clone().build();
    let vars = if let Some(solved) = &ctx.solved {
        solved.solved_vars.clone()
    } else {
        vec![0.0; graph.all_vars().len()]
    };
    let values = graph.eval(&vars);
    resolve_with_values(value, &values)
}

fn builtin_printfn() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, value: RtValue| {
        let resolved = resolve_for_display(ctx, &value);
        let text = format_value(&resolved);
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
// animate builtin
// =========================================================================

fn builtin_animate() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, func: RtValue| {
        let RtValue::Func(f) = func else {
            return Err("animate expects a function as first argument".into());
        };
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, steps_val: RtValue| {
            let steps = as_const(steps_val, "animate steps")? as usize;
            if steps == 0 { return Err("animate: steps must be > 0".into()); }

            // Save all Ctx fields that the lambda will mutate
            let saved_graph = ctx.graph.clone();
            let saved_next_free_var = ctx.next_free_var;
            let saved_kinematic_nodes = ctx.kinematic_nodes.clone();
            let saved_pose_to_knode = ctx.pose_to_knode.clone();
            let saved_solved = ctx.solved.clone();
            let saved_next_model_id = ctx.next_model_id;
            let saved_snapshot_keys: Vec<usize> = ctx.model_snapshots.keys().copied().collect();
            let saved_mesh_attachments = ctx.mesh_attachments.clone();
            let saved_inline_geometries = ctx.inline_geometries.clone();
            let saved_last_op_axis = ctx.last_op_axis.clone();
            let saved_sections_len = ctx.sections.len();
            let saved_env = ctx.env.clone();
            let saved_stack = ctx.stack.clone();

            let mut frames = Vec::with_capacity(steps);

            for i in 0..steps {
                // Restore Ctx to pre-animation state
                ctx.graph = saved_graph.clone();
                ctx.next_free_var = saved_next_free_var;
                ctx.kinematic_nodes = saved_kinematic_nodes.clone();
                ctx.pose_to_knode = saved_pose_to_knode.clone();
                ctx.solved = saved_solved.clone();
                ctx.next_model_id = saved_next_model_id;
                ctx.model_snapshots.retain(|k, _| saved_snapshot_keys.contains(k));
                ctx.mesh_attachments = saved_mesh_attachments.clone();
                ctx.inline_geometries = saved_inline_geometries.clone();
                ctx.last_op_axis = saved_last_op_axis.clone();
                ctx.sections.truncate(saved_sections_len);
                ctx.env = saved_env.clone();
                ctx.stack = saved_stack.clone();

                let t = if steps == 1 { 0.0 } else { i as f64 / (steps - 1) as f64 };
                let t_id = ctx.graph.constant(t);
                let t_val = RtValue::Scalar(t_id, Some(t), None);

                f.call(ctx, t_val)?;

                // Drain Model sections produced by this frame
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

            // Final restore
            ctx.graph = saved_graph;
            ctx.next_free_var = saved_next_free_var;
            ctx.kinematic_nodes = saved_kinematic_nodes;
            ctx.pose_to_knode = saved_pose_to_knode;
            ctx.solved = saved_solved;
            ctx.next_model_id = saved_next_model_id;
            ctx.model_snapshots.retain(|k, _| saved_snapshot_keys.contains(k));
            ctx.mesh_attachments = saved_mesh_attachments;
            ctx.inline_geometries = saved_inline_geometries;
            ctx.last_op_axis = saved_last_op_axis;
            ctx.sections.truncate(saved_sections_len);
            ctx.env = saved_env;
            ctx.stack = saved_stack;

            ctx.sections.push(OutputSection::Animation { frames });
            Ok(RtValue::Unit)
        })))
    }))
}

// =========================================================================
// Load solver builtins
// =========================================================================

/// `active force dof` — annotates a DOF with an applied force.
/// Returns the DOF value (passthrough).
fn builtin_active() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, force_arg: RtValue| {
        let (force_eid, force_name) = match force_arg {
            RtValue::Scalar(eid, _, name) => (eid, name),
            _ => return Err("active: force must be a scalar".into()),
        };
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, dof_arg: RtValue| {
            let (dof_eid, dof_val, dof_name) = match dof_arg {
                RtValue::Scalar(eid, val, name) => (eid, val, name),
                _ => return Err("active: dof must be a scalar".into()),
            };
            let active_eid = ctx.graph.active(dof_eid, force_eid, force_name.clone());
            Ok(RtValue::Scalar(active_eid, dof_val, dof_name))
        })))
    }))
}

/// `solve_load [extra1; extra2; ...]` — run the load solver.
///
/// All existing free vars (`!`) are automatically included as DOFs.
/// The list adds extra frozen vars (typically `?` unknowns) to promote
/// back to Op::Var for the load analysis.
///
/// Classification via Op::Active annotations:
///   - Active with known force → free DOF, Q = force
///   - Active with unknown force (was `?`) → constrained, reaction written back
///   - No Active annotation → passive, Q = 0
fn do_solve_loads(ctx: &mut Ctx, extra_eids: &[ExprId]) -> Result<(), String> {
    use crate::graph::{Op, ExprId as EId, DType};
    use crate::loads::{self, VarClass};

    let solved = ctx.solved.as_ref()
        .ok_or("solve_load: must call solve() first")?;

    // Clone the solved graph to build the load graph
    let mut load_graph = solved.graph.clone();

    // Track which ExprIds were originally unknown vars (now frozen to constants)
    let frozen_unknown_set: std::collections::HashSet<usize> =
        solved.frozen_unknown_eids.iter().map(|e| e.0).collect();

    // Existing free vars are already Op::Var — just collect the set to avoid duplicates
    let existing_free: std::collections::HashSet<usize> =
        load_graph.free_vars.iter().map(|e| e.0).collect();

    // Promote each extra DOF back to Op::Var and append to free_vars
    let n_existing = load_graph.free_vars.len();
    for (i, &eid) in extra_eids.iter().enumerate() {
        if existing_free.contains(&eid.0) { continue; }
        let current_val = match &load_graph.nodes[eid.0].op {
            Op::Var { initial, .. } => *initial,
            Op::Constant(v) => *v,
            Op::NameRef { value, .. } => *value,
            other => return Err(format!("solve_load: DOF node is {:?}, expected a variable", other)),
        };
        load_graph.nodes[eid.0].op = Op::Var { id: n_existing + i, name: None, initial: current_val };
        load_graph.nodes[eid.0].dtype = DType::Scalar;
        load_graph.free_vars.push(eid);
    }

    // Reassign var ids to be contiguous
    load_graph.assign_var_ids();

    // Collect initial values for all vars
    let var_values: Vec<f64> = load_graph.free_vars.iter()
        .map(|&eid| match &load_graph.nodes[eid.0].op {
            Op::Var { initial, .. } => *initial,
            _ => 0.0,
        })
        .collect();

    // Scan for Op::Active nodes → build map: dof_eid.0 → (force_eid, force_name)
    struct ActiveInfo {
        force_eid: EId,
        force_name: Option<String>,
    }
    let mut active_map: HashMap<usize, ActiveInfo> = HashMap::new();
    for node in &load_graph.nodes {
        if let Op::Active { force_name } = &node.op {
            let dof_eid = node.inputs[0];
            let force_eid = node.inputs[1];
            active_map.insert(dof_eid.0, ActiveInfo {
                force_eid,
                force_name: force_name.clone(),
            });
        }
    }

    // Evaluate graph to get concrete force values
    let values = load_graph.eval(&var_values);

    // Build var classification for each DOF
    let mut var_classes: Vec<VarClass> = Vec::new();
    // (force_name or force_eid, var_index) for reaction writebacks
    let mut reaction_writebacks: Vec<(Option<String>, EId, usize)> = Vec::new();

    for (var_idx, &var_eid) in load_graph.free_vars.iter().enumerate() {
        if let Some(info) = active_map.get(&var_eid.0) {
            // Determine if this is a reaction query:
            // 1. If force has a name, look up the CURRENT binding in ctx.env —
            //    if it's an unknown var (frozen or not), it's a reaction query.
            // 2. Fall back to the original frozen_unknown_set check by ExprId.
            let is_reaction = if let Some(ref name) = info.force_name {
                // Name-based lookup: check if the current env binding for this
                // name is an unknown var (will have cached=None for unsolved,
                // or its ExprId is in frozen_unknown_set for previously solved)
                ctx.env.get(name).is_some_and(|v| {
                    if let RtValue::Scalar(eid, cached, _) = v {
                        // Still unsolved (cached=None) means it's an unknown
                        cached.is_none() || frozen_unknown_set.contains(&eid.0)
                    } else {
                        false
                    }
                })
            } else {
                frozen_unknown_set.contains(&info.force_eid.0)
            };

            if is_reaction {
                var_classes.push(VarClass::Constrained);
                reaction_writebacks.push((info.force_name.clone(), info.force_eid, var_idx));
            } else {
                let force_val = values[info.force_eid.0].as_scalar();
                var_classes.push(VarClass::Active(force_val));
            }
        } else {
            // No Active annotation → passive (free DOF, Q=0)
            var_classes.push(VarClass::Passive);
        }
    }

    let result = loads::solve_loads(&load_graph, &var_values, &var_classes)?;

    // Write reaction values back to env
    for (force_name, force_eid, var_idx) in &reaction_writebacks {
        if let Some(&(_, reaction_val)) = result.constrained_reactions.iter()
            .find(|&&(idx, _)| idx == *var_idx)
        {
            if let Some(name) = force_name {
                // Name-based writeback: update the current env entry for this name
                if let Some(RtValue::Scalar(_, cached, _)) = ctx.env.get_mut(name) {
                    *cached = Some(reaction_val);
                }
            } else {
                // Legacy ExprId-based writeback
                for v in ctx.env.values_mut() {
                    if let RtValue::Scalar(eid, cached, _) = v {
                        if eid.0 == force_eid.0 {
                            *cached = Some(reaction_val);
                        }
                    }
                }
            }
        }
    }

    Ok(())
}

fn builtin_solve_load() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, list_arg: RtValue| {
        let dofs = match list_arg {
            RtValue::List(items) => items,
            _ => return Err("solve_load expects a list of DOF variables".into()),
        };
        let mut dof_eids = Vec::with_capacity(dofs.len());
        for (i, dof) in dofs.iter().enumerate() {
            match dof {
                RtValue::Scalar(eid, _, _) => dof_eids.push(*eid),
                _ => return Err(format!("solve_load: element {} must be a scalar", i)),
            }
        }
        do_solve_loads(ctx, &dof_eids)?;
        Ok(RtValue::Unit)
    }))
}

// =========================================================================
// Solve + Show builtins
// =========================================================================

fn do_solve(ctx: &mut Ctx) -> Result<(), String> {
    // Renumber var ids: free vars 0..n_free, unknowns n_free..n_total
    ctx.graph.assign_var_ids();

    let mut graph = ctx.graph.clone().build();

    // Collect initial values for all vars (free + unknown)
    let all_v = graph.all_vars();
    let initial: Vec<f64> = all_v.iter()
        .map(|&eid| match &graph.nodes[eid.0].op {
            crate::graph::Op::Var { initial, .. } => *initial,
            _ => 0.0,
        })
        .collect();
    let result = graph_solver::solve(&graph, &initial, &graph_solver::SolverConfig::default());
    if !result.converged {
        ctx.sections.push(OutputSection::Warning {
            content: format!("Solver did not converge (residual: {:.2e})", result.residual_norm),
        });
    }

    // Evaluate graph to get concrete values for all nodes
    let values = graph.eval(&result.variables);

    // Propagate solved values back into env so printfn etc. can see them
    for v in ctx.env.values_mut() {
        if let RtValue::Scalar(eid, cached, _) = v {
            if cached.is_none() && eid.0 < values.len() {
                if let Value::Scalar(val) = &values[eid.0] {
                    *cached = Some(*val);
                }
            }
        }
    }

    // Freeze unknowns: replace with constants in ctx.graph, clear unknown_vars
    let n_free = ctx.graph.free_vars.len();
    ctx.graph.freeze_unknowns(&result.variables);

    // Update free var initials to solved values (seed for next solve)
    let free_eids: Vec<ExprId> = ctx.graph.free_vars.clone();
    for (i, eid) in free_eids.iter().enumerate() {
        ctx.graph.update_var_initial(*eid, result.variables[i]);
    }

    // Reset next_free_var to n_free (only free vars remain)
    ctx.next_free_var = n_free;

    // Save unknown var ExprIds before freezing (for load solver).
    // If this solve has no unknowns of its own, carry forward from previous solve
    // so that solve_load can still identify reaction queries after map restores state.
    let frozen_unknown_eids = if graph.unknown_vars.is_empty() {
        ctx.solved.as_ref().map_or_else(Vec::new, |s| s.frozen_unknown_eids.clone())
    } else {
        graph.unknown_vars.clone()
    };

    // Also freeze unknowns on the built graph for the snapshot
    graph.freeze_unknowns(&result.variables);
    // Update free var initials on snapshot graph too
    let graph_free_eids: Vec<ExprId> = graph.free_vars.clone();
    for (i, eid) in graph_free_eids.iter().enumerate() {
        graph.update_var_initial(*eid, result.variables[i]);
    }
    // The snapshot's solved_vars should only contain free var values
    let free_solved: Vec<f64> = result.variables[..n_free].to_vec();

    ctx.solved = Some(SolvedState { graph, solved_vars: free_solved, frozen_unknown_eids });
    Ok(())
}

fn builtin_solve() -> RtValue {
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, _arg| {
        do_solve(ctx)?;
        Ok(RtValue::Unit)
    }))
}

fn collect_downstream_knodes(kinematic_nodes: &[KinematicNodeMeta], root_idx: usize) -> Vec<usize> {
    let mut included = vec![root_idx];
    for i in (root_idx + 1)..kinematic_nodes.len() {
        if let Some(parent) = kinematic_nodes[i].parent {
            if included.contains(&parent) {
                included.push(i);
            }
        }
    }
    included
}

fn build_model_nodes(
    kinematic_nodes: &[KinematicNodeMeta],
    values: &[Value],
    root_knode: usize,
) -> (Vec<ModelNode>, Vec<ModelVariable>) {
    let included = collect_downstream_knodes(kinematic_nodes, root_knode);

    let mut model_nodes = Vec::with_capacity(included.len());
    let mut model_variables = Vec::new();
    let mut seen_var_ids = std::collections::HashSet::new();

    for &idx in &included {
        let meta = &kinematic_nodes[idx];
        let (rot, trans) = values[meta.expr_id.0].rot_and_trans();
        let q = rot.quaternion();

        let node_variables: Vec<NodeVariable> = meta.vars.iter().map(|v| {
            let value = values[v.expr_id.0].as_scalar();
            NodeVariable {
                var_id: v.expr_id.0,
                label: v.label.clone(),
                name: String::new(),
                status: if v.is_free { "solved".into() } else { "const".into() },
                value,
            }
        }).collect();

        // Collect named free variables into the model variables list
        for v in &meta.vars {
            if !seen_var_ids.insert(v.expr_id.0) { continue; }
            if !v.is_free { continue; }
            model_variables.push(ModelVariable {
                id: v.expr_id.0,
                name: String::new(),
                status: "solved".into(),
                value: values[v.expr_id.0].as_scalar(),
            });
        }

        // Compute arc sample points if this node has arc metadata
        let arc_points = meta.arc_meta.as_ref().map(|am| {
            let r = values[am.radius_expr_id.0].as_scalar();
            let theta = values[am.sweep_expr_id.0].as_scalar();
            let along = am.along;
            let center_dir = am.across;
            // Get parent transform
            let (parent_rot, parent_trans) = values[am.parent_expr_id.0].rot_and_trans();
            let parent_mat = parent_rot.to_rotation_matrix();
            let n_samples = 20usize;
            (0..=n_samples).map(|i| {
                let t = (i as f64) / (n_samples as f64) * theta;
                let local = [
                    r * t.sin() * along[0] + r * (1.0 - t.cos()) * center_dir[0],
                    r * t.sin() * along[1] + r * (1.0 - t.cos()) * center_dir[1],
                    r * t.sin() * along[2] + r * (1.0 - t.cos()) * center_dir[2],
                ];
                let world = parent_mat * nalgebra::Vector3::new(local[0], local[1], local[2])
                    + parent_trans;
                [world.x, world.y, world.z]
            }).collect::<Vec<_>>()
        });

        model_nodes.push(ModelNode {
            id: idx,
            name: meta.name.clone(),
            node_type: meta.node_type.clone(),
            previous: meta.parent,
            transform: NodeTransform {
                pos: [trans.x, trans.y, trans.z],
                quat: [q.w, q.i, q.j, q.k],
            },
            spans: vec![],
            variables: node_variables,
            arc_points,
        });
    }

    (model_nodes, model_variables)
}

fn builtin_mesh() -> RtValue {
    RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, url_arg: RtValue| {
        let url = match url_arg {
            RtValue::Str(s) => s,
            _ => return Err("mesh expects a string URL as first argument".into()),
        };
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, pose: RtValue| {
            let pose_id = as_pose_auto(ctx, pose.clone(), "mesh second argument")?;
            ctx.mesh_attachments.push(MeshAttachment {
                url: url.clone(),
                pose_id,
            });
            Ok(pose)
        })))
    }))
}

/// Mesh all inline geometries using current evaluated graph values.
/// Returns InlineGeometryOutput with node_id resolved via pose_to_knode.
fn resolve_inline_geometries(
    geometries: &[InlineGeometryData],
    pose_to_knode: &HashMap<usize, usize>,
    values: &[Value],
) -> Result<Vec<InlineGeometryOutput>, String> {
    let mut out = Vec::new();
    for ig in geometries {
        if let Some(&knode_idx) = pose_to_knode.get(&ig.pose_id.0) {
            #[cfg(any(feature = "server", feature = "wasm"))]
            {
                let (vertices, triangles) = crate::sdf::resolve_and_mesh(&ig.sdf, values, 8)?;
                out.push(InlineGeometryOutput {
                    vertices,
                    triangles,
                    node_id: knode_idx,
                });
            }
            #[cfg(not(any(feature = "server", feature = "wasm")))]
            {
                let _ = (ig, knode_idx, values);
            }
        }
    }
    Ok(out)
}

fn emit_show(ctx: &mut Ctx, root_id: ExprId, camera_id: Option<ExprId>, controls: Vec<RtValue>) -> Result<RtValue, String> {
    // Always (re-)solve: the graph may have grown since the last solve
    do_solve(ctx)?;

    let solved = ctx.solved.as_ref().unwrap();
    let current_graph = ctx.graph.clone().build();
    let values = current_graph.eval(&solved.solved_vars);

    let root_knode = *ctx.pose_to_knode.get(&root_id.0)
        .ok_or_else(|| "show: root is not a kinematic node".to_string())?;

    let (model_nodes, model_variables) = build_model_nodes(&ctx.kinematic_nodes, &values, root_knode);

    let camera = camera_id.map(|cam_id| {
        let (rot, trans) = values[cam_id.0].rot_and_trans();
        let q = rot.quaternion();
        NodeTransform {
            pos: [trans.x, trans.y, trans.z],
            quat: [q.w, q.i, q.j, q.k],
        }
    });

    // Build controls from the scalar list
    let mut control_vars = Vec::new();
    let mut control_eids = Vec::new();
    for ctrl in &controls {
        if let RtValue::Scalar(eid, cached, name) = ctrl {
            let value = cached.unwrap_or_else(|| {
                if eid.0 < values.len() { values[eid.0].as_scalar() } else { 0.0 }
            });
            control_eids.push(*eid);
            control_vars.push(ModelVariable {
                id: eid.0,
                name: name.clone().unwrap_or_default(),
                status: "control".into(),
                value,
            });
        }
    }

    let id = ctx.next_model_id;
    ctx.next_model_id += 1;

    // Store snapshot for interactive re-solving via resolve_model
    ctx.model_snapshots.insert(id, GraphModelSnapshot {
        graph: current_graph,
        solved_vars: solved.solved_vars.clone(),
        kinematic_nodes: ctx.kinematic_nodes.clone(),
        root_knode,
        camera_id,
        control_eids,
        inline_geometries: ctx.inline_geometries.clone(),
        pose_to_knode: ctx.pose_to_knode.clone(),
    });

    let meshes: Vec<MeshAttachmentOutput> = ctx.mesh_attachments.iter().filter_map(|ma| {
        ctx.pose_to_knode.get(&ma.pose_id.0).map(|&knode_idx| {
            MeshAttachmentOutput {
                url: ma.url.clone(),
                node_id: knode_idx,
            }
        })
    }).collect();

    let geometries: Vec<InlineGeometryOutput> = resolve_inline_geometries(
        &ctx.inline_geometries,
        &ctx.pose_to_knode,
        &values,
    )?;

    ctx.sections.push(OutputSection::Model {
        id,
        nodes: model_nodes,
        variables: model_variables,
        controls: control_vars,
        meshes,
        geometries,
        camera,
    });

    Ok(RtValue::Unit)
}

fn builtin_show() -> RtValue {
    // show root [controls]       → 2 applications
    // show root camera [controls] → 3 applications
    RtValue::Func(RtFunc::new(|ctx: &mut Ctx, root| {
        let root_id = as_pose_auto(ctx, root, "show root")?;
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, second| {
            match second {
                RtValue::List(controls) => {
                    // show root [controls]
                    emit_show(ctx, root_id, None, controls)
                }
                RtValue::Pose(camera_id) => {
                    // show root camera → return func waiting for controls
                    Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, third| {
                        let RtValue::List(controls) = third else {
                            return Err("show: third argument must be a list of controls".into());
                        };
                        emit_show(ctx, root_id, Some(camera_id), controls)
                    })))
                }
                RtValue::Rotation(rot_id) => {
                    // show root rotation_camera → auto-promote, return func waiting for controls
                    let camera_id = ctx.graph.rot_to_transform(rot_id);
                    Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, third| {
                        let RtValue::List(controls) = third else {
                            return Err("show: third argument must be a list of controls".into());
                        };
                        emit_show(ctx, root_id, Some(camera_id), controls)
                    })))
                }
                _ => Err("show: second argument must be a pose (camera) or list (controls)".into()),
            }
        })))
    }))
}

// =========================================================================
// Initial context and public API
// =========================================================================

fn register_sdf_builtins(ctx: &mut Ctx) {
    ctx.env.insert("sphere".into(), RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, arg| {
        let (eid, _) = as_graph_scalar(arg, "sphere radius")?;
        Ok(RtValue::Shape(SdfTree::Sphere(eid)))
    })));

    ctx.env.insert("cube".into(), RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, arg| {
        let (eid, _) = as_graph_scalar(arg, "cube side")?;
        Ok(RtValue::Shape(SdfTree::Cube(eid)))
    })));

    // cylinder r h → Shape
    ctx.env.insert("cylinder".into(), RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, arg| {
        let (r_eid, _) = as_graph_scalar(arg, "cylinder radius")?;
        Ok(RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, arg2| {
            let (h_eid, _) = as_graph_scalar(arg2, "cylinder height")?;
            Ok(RtValue::Shape(SdfTree::Cylinder(r_eid, h_eid)))
        })))
    })));

    ctx.env.insert("union".into(), RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, a| {
        let RtValue::Shape(a_tree) = a else {
            return Err("union: first argument must be a Shape".into());
        };
        Ok(RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, b| {
            let RtValue::Shape(b_tree) = b else {
                return Err("union: second argument must be a Shape".into());
            };
            Ok(RtValue::Shape(SdfTree::Union(Box::new(a_tree.clone()), Box::new(b_tree))))
        })))
    })));

    ctx.env.insert("intersection".into(), RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, a| {
        let RtValue::Shape(a_tree) = a else {
            return Err("intersection: first argument must be a Shape".into());
        };
        Ok(RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, b| {
            let RtValue::Shape(b_tree) = b else {
                return Err("intersection: second argument must be a Shape".into());
            };
            Ok(RtValue::Shape(SdfTree::Intersection(Box::new(a_tree.clone()), Box::new(b_tree))))
        })))
    })));

    ctx.env.insert("difference".into(), RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, a| {
        let RtValue::Shape(a_tree) = a else {
            return Err("difference: first argument must be a Shape".into());
        };
        Ok(RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, b| {
            let RtValue::Shape(b_tree) = b else {
                return Err("difference: second argument must be a Shape".into());
            };
            Ok(RtValue::Shape(SdfTree::Difference(Box::new(a_tree.clone()), Box::new(b_tree))))
        })))
    })));
}

fn builtin_binop(op: InfixOp) -> RtValue {
    RtValue::Func(RtFunc::new(move |_ctx: &mut Ctx, a| {
        let (a_id, a_val) = as_graph_scalar(a, "operator first arg")?;
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, b| {
            let (b_id, b_val) = as_graph_scalar(b, "operator second arg")?;
            let (id, val) = match op {
                InfixOp::Add => (ctx.graph.add(a_id, b_id), a_val.zip(b_val).map(|(a, b)| a + b)),
                InfixOp::Sub => (ctx.graph.sub(a_id, b_id), a_val.zip(b_val).map(|(a, b)| a - b)),
                InfixOp::Mul => (ctx.graph.mul(a_id, b_id), a_val.zip(b_val).map(|(a, b)| a * b)),
                InfixOp::Div => (ctx.graph.div(a_id, b_id), a_val.zip(b_val).map(|(a, b)| a / b)),
                _ => unreachable!(),
            };
            Ok(RtValue::Scalar(id, val, None))
        })))
    }))
}

pub fn initial_ctx() -> Ctx {
    let mut ctx = Ctx::new();

    let origin_id = builtin_origin(&mut ctx);
    ctx.env.insert("origin".into(), RtValue::Pose(origin_id));
    ctx.env.insert("ori".into(), RtValue::Pose(origin_id));

    let rot_id = builtin_rot(&mut ctx);
    ctx.env.insert("rot".into(), RtValue::Rotation(rot_id));

    let pi_val = std::f64::consts::PI;
    let pi_expr = ctx.graph.constant(pi_val);
    ctx.env.insert("PI".into(), RtValue::Scalar(pi_expr, Some(pi_val), None));

    ctx.env.insert("*".into(), builtin_binop(InfixOp::Mul));
    ctx.env.insert("+".into(), builtin_binop(InfixOp::Add));
    ctx.env.insert("-".into(), builtin_binop(InfixOp::Sub));
    ctx.env.insert("/".into(), builtin_binop(InfixOp::Div));

    ctx.env.insert("unknown".into(), builtin_unknown());
    ctx.env.insert("free".into(), builtin_free());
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
    ctx.env.insert("t".into(), builtin_tx());
    ctx.env.insert("t1".into(), builtin_t1());
    ctx.env.insert("t2".into(), builtin_t2());
    ctx.env.insert("t1o".into(), builtin_t1o());
    ctx.env.insert("t2o".into(), builtin_t2o());
    ctx.env.insert("tx".into(), builtin_tx());
    ctx.env.insert("ty".into(), builtin_ty());
    ctx.env.insert("tz".into(), builtin_tz());
    ctx.env.insert("ra".into(), builtin_ra());
    ctx.env.insert("along".into(), builtin_along());
    ctx.env.insert("across".into(), builtin_across());
    ctx.env.insert("through".into(), builtin_through());
    ctx.env.insert("ralong".into(), builtin_ralong());
    ctx.env.insert("racross".into(), builtin_racross());
    ctx.env.insert("rthrough".into(), builtin_rthrough());
    ctx.env.insert("radial".into(), builtin_radial());
    ctx.env.insert("tangent_arc".into(), builtin_tangent_arc());
    ctx.env.insert("r".into(), builtin_rx());
    ctx.env.insert("rx".into(), builtin_rx());
    ctx.env.insert("r1".into(), builtin_ry());
    ctx.env.insert("ry".into(), builtin_ry());
    ctx.env.insert("r2".into(), builtin_rz());
    ctx.env.insert("rz".into(), builtin_rz());
    ctx.env.insert("collapse".into(), builtin_collapse());
    ctx.env.insert("try_collapse".into(), builtin_try_collapse());
    ctx.env.insert("mesh".into(), builtin_mesh());
    ctx.env.insert("show".into(), builtin_show());
    ctx.env.insert("sin".into(), builtin_sin());
    ctx.env.insert("cos".into(), builtin_cos());
    ctx.env.insert("log".into(), builtin_log());
    ctx.env.insert("exp".into(), builtin_exp());
    ctx.env.insert("angle".into(), builtin_angle());
    ctx.env.insert("distance".into(), builtin_distance());
    ctx.env.insert("translation".into(), builtin_translation());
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
    ctx.env.insert("solve".into(), builtin_solve());
    ctx.env.insert("active".into(), builtin_active());
    ctx.env.insert("solve_load".into(), builtin_solve_load());
    ctx.env.insert("animate".into(), builtin_animate());
    ctx.env.insert("plot".into(), builtin_plot());
    ctx.env.insert("range".into(), builtin_range());

    register_sdf_builtins(&mut ctx);

    #[cfg(any(feature = "server", feature = "wasm"))]
    crate::sdf::register_geometry_builtin(&mut ctx);

    ctx
}

pub fn eval_to_graph(program: &Program) -> Result<Graph, String> {
    let mut ctx = initial_ctx();
    eval_program(&mut ctx, program)?;
    Ok(ctx.graph.build())
}

pub fn eval_to_sections(program: &Program) -> Result<Vec<OutputSection>, String> {
    let (sections, _) = eval_to_sections_and_snapshots(program)?;
    Ok(sections)
}

pub fn eval_to_sections_and_snapshots(program: &Program) -> Result<(Vec<OutputSection>, HashMap<usize, GraphModelSnapshot>), String> {
    let mut ctx = initial_ctx();
    eval_program(&mut ctx, program)?;
    Ok((ctx.sections, ctx.model_snapshots))
}

/// Result of re-evaluating a model snapshot.
pub struct ResolveSnapshotResult {
    pub nodes: Vec<ModelNode>,
    pub variables: Vec<ModelVariable>,
    pub controls: Vec<ModelVariable>,
    pub camera: Option<NodeTransform>,
    pub geometries: Vec<InlineGeometryOutput>,
    pub warning: Option<String>,
}

/// Re-evaluate a model snapshot with patched control values.
/// `var_values` maps ExprId.0 → new constant value for controls.
pub fn resolve_snapshot(
    snapshot: &GraphModelSnapshot,
    var_values: &HashMap<usize, f64>,
) -> Result<ResolveSnapshotResult, String> {
    use crate::graph::Op;

    // Clone graph and patch constants for changed controls
    let mut graph = snapshot.graph.clone();
    for (&expr_id, &new_val) in var_values {
        if expr_id < graph.nodes.len() {
            match &mut graph.nodes[expr_id].op {
                Op::NameRef { value, .. } => *value = new_val,
                op => *op = Op::Constant(new_val),
            }
        }
    }

    // Re-solve if there are free vars and residuals (hard or soft)
    let mut warning = None;
    let solved_vars = if !graph.free_vars.is_empty() && (!graph.residuals.is_empty() || !graph.soft_residuals.is_empty()) {
        let initial = snapshot.solved_vars.clone();
        let result = graph_solver::solve(&graph, &initial, &graph_solver::SolverConfig::default());
        if !result.converged {
            warning = Some(format!("Solver did not converge (residual: {:.2e})", result.residual_norm));
        }
        result.variables
    } else {
        snapshot.solved_vars.clone()
    };

    let values = graph.eval(&solved_vars);

    // Check hard residuals even when there are no free vars — controls may
    // have moved the mechanism into an infeasible configuration.
    if warning.is_none() && !graph.residuals.is_empty() {
        let residual_norm: f64 = graph.residuals.iter()
            .map(|&rid| { let v = values[rid.0].as_scalar(); v * v })
            .sum::<f64>()
            .sqrt();
        if residual_norm > 1e-6 {
            warning = Some(format!("Constraints violated (residual: {:.2e})", residual_norm));
        }
    }

    let (model_nodes, model_variables) = build_model_nodes(
        &snapshot.kinematic_nodes,
        &values,
        snapshot.root_knode,
    );

    let camera = snapshot.camera_id.map(|cam_id| {
        let (rot, trans) = values[cam_id.0].rot_and_trans();
        let q = rot.quaternion();
        NodeTransform {
            pos: [trans.x, trans.y, trans.z],
            quat: [q.w, q.i, q.j, q.k],
        }
    });

    // Rebuild controls with updated values
    let controls: Vec<ModelVariable> = snapshot.control_eids.iter().map(|eid| {
        let value = if eid.0 < values.len() { values[eid.0].as_scalar() } else { 0.0 };
        // Look up name from the *original* snapshot graph (before patching constants)
        let name = match &snapshot.graph.nodes[eid.0].op {
            Op::Var { name: Some(n), .. } => n.clone(),
            Op::NameRef { name: n, .. } => n.clone(),
            _ => snapshot.graph.outputs.iter()
                .find(|(_, id)| id.0 == eid.0)
                .map(|(n, _)| n.clone())
                .unwrap_or_default(),
        };
        ModelVariable {
            id: eid.0,
            name,
            status: "control".into(),
            value,
        }
    }).collect();

    let geometries = resolve_inline_geometries(
        &snapshot.inline_geometries,
        &snapshot.pose_to_knode,
        &values,
    )?;

    Ok(ResolveSnapshotResult {
        nodes: model_nodes,
        variables: model_variables,
        controls,
        camera,
        geometries,
        warning,
    })
}

pub fn eval_program(ctx: &mut Ctx, prog: &Program) -> Result<(), String> {
    for item in &prog.items {
        eval_item(ctx, item)?;
    }
    Ok(())
}

/// Apply naming side-effects for a let-bound value (graph output names,
/// kinematic node names, named-param promotion for literal scalars).
fn bind_let_value(ctx: &mut Ctx, name: &str, val: RtValue) -> RtValue {
    match &val {
        RtValue::Pose(eid) => {
            ctx.graph.name_output(name.to_string(), *eid);
            if let Some(&knode_idx) = ctx.pose_to_knode.get(&eid.0) {
                ctx.kinematic_nodes[knode_idx].name = Some(name.to_string());
            }
            val
        }
        RtValue::Rotation(eid) => {
            ctx.graph.name_output(name.to_string(), *eid);
            val
        }
        RtValue::Translation(eid) => {
            ctx.graph.name_output(name.to_string(), *eid);
            val
        }
        RtValue::Scalar(eid, Some(value), _) if {
            let is_literal = eid.0 + 1 == ctx.graph.nodes.len()
                && matches!(ctx.graph.nodes[eid.0].op, crate::graph::Op::Constant(_));
            is_literal
        } => {
            let final_eid = ctx.graph.named_param(name, *value);
            ctx.graph.name_output(name.to_string(), final_eid);
            RtValue::Scalar(final_eid, Some(*value), Some(name.to_string()))
        }
        RtValue::Scalar(eid, value, _) => {
            let final_eid = if let (Some(v), Some(&nameref_eid)) =
                (value, ctx.graph.named_params.get(name))
            {
                if let crate::graph::Op::NameRef { value: ref mut nv, .. } =
                    ctx.graph.nodes[nameref_eid.0].op
                {
                    *nv = *v;
                }
                nameref_eid
            } else {
                *eid
            };
            ctx.graph.name_output(name.to_string(), final_eid);
            RtValue::Scalar(final_eid, *value, Some(name.to_string()))
        }
        _ => val,
    }
}

fn eval_item(ctx: &mut Ctx, item: &Item) -> Result<(), String> {
    match item {
        Item::Let(lb) => {
            let val = eval_expr(ctx, &lb.node.value)?;
            let names = &lb.node.names;

            if names.len() == 1 {
                // Single binding: let name = expr
                let name = names[0].name.clone();
                let val = bind_let_value(ctx, &name, val);
                ctx.env.insert(name, val);
            } else {
                // Tuple destructuring: let a, b = (x, y)
                let items = match val {
                    RtValue::Tuple(items) => items,
                    RtValue::List(items) => items,
                    other => return Err(format!(
                        "let destructuring expected a tuple/list of {} elements, got {:?}",
                        names.len(), other
                    )),
                };
                if items.len() != names.len() {
                    return Err(format!(
                        "let destructuring: expected {} elements, got {}",
                        names.len(), items.len()
                    ));
                }
                for (ident, item) in names.iter().zip(items.into_iter()) {
                    let name = ident.name.clone();
                    let val = bind_let_value(ctx, &name, item);
                    ctx.env.insert(name, val);
                }
            }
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
        let program = crate::dsl_parser::parse("rx ! origin\ntx 1.0 origin\ncollapse pop pop").unwrap();
        let graph = eval_to_graph(&program).unwrap();
        assert_eq!(graph.free_vars.len(), 1);
        assert_eq!(graph.residuals.len(), 6);
    }

    #[test]
    fn arithmetic_on_unknowns() {
        // Previously this would fail because +/-/*// required constants
        let program = crate::dsl_parser::parse("let x = unknown ()\nlet y = x + 1.0").unwrap();
        let graph = eval_to_graph(&program).unwrap();
        assert_eq!(graph.unknown_vars.len(), 1);
        assert_eq!(graph.free_vars.len(), 0);
    }

    #[test]
    fn sin_cos_on_unknowns() {
        let program = crate::dsl_parser::parse("let x = unknown ()\nlet y = sin x").unwrap();
        let graph = eval_to_graph(&program).unwrap();
        assert_eq!(graph.unknown_vars.len(), 1);
        assert_eq!(graph.free_vars.len(), 0);
    }
}
