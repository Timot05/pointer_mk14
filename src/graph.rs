//! Differentiable computation graph for kinematic programs.
//!
//! Inspired by JAX's jaxpr: a flat, typed, SSA-style dataflow graph
//! where every operation is a primitive with a known derivative rule.
//!
//! The evaluator "traces" the DSL program to produce this graph (instead of
//! computing concrete values). The solver then operates on the graph directly,
//! computing analytic Jacobians via reverse-mode AD.
//!
//! # Types
//!
//! The graph tracks four value types, mirroring the Lie group hierarchy:
//!
//! - `Scalar`    — a real number (f64)
//! - `Vector3`   — an element of R³ (translations, angular vectors, etc.)
//! - `Rotation`  — an element of SO(3) (pure rotation, 3 DOF)
//! - `Transform` — an element of SE(3) (rotation + translation, 6 DOF)
//!
//! Keeping Rotation and Vector3 separate from Transform lets the solver
//! exploit structure: SO(3) × SO(3) → SO(3) stays 3-DOF, and
//! log: SO(3) → R³ enables rotation-to-translation coupling constraints.
//!
//! # Example
//!
//! ```text
//! v0  = Var(0)                   : Scalar    — free rotation angle
//! v1  = Constant(0.01)           : Scalar
//! v2  = Mul(v0, v1)              : Scalar    — angle * 0.01
//! v3  = RotZ(v0)                 : Rotation  — pure rotation
//! v4  = IdentityT                : Transform — origin
//! v5  = RotToTransform(v3)       : Transform — promote to SE(3)
//! v6  = Compose(v4, v5)          : Transform — origin * rotz(angle)
//! v7  = TransX(v2)               : Transform — tx(angle * 0.01)
//! v8  = Compose(v4, v7)          : Transform — origin * tx(...)
//! v9  = PoseError(v6, v8)        : Scalar    — collapse residual
//!
//! free_vars: [v0]
//! residuals: [v9]
//! ```

use std::collections::HashMap;

use nalgebra as na;

// ---------------------------------------------------------------------------
// Node identity
// ---------------------------------------------------------------------------

/// Index into the graph's node arena. Nodes are topologically sorted:
/// a node's inputs always have smaller ExprIds.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct ExprId(pub usize);

// ---------------------------------------------------------------------------
// Types
// ---------------------------------------------------------------------------

/// The type of a value flowing through the graph.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum DType {
    /// A real number (f64).
    Scalar,

    /// A 3D vector in R³ — translations, rotation vectors (so(3)), forces, etc.
    Vector3,

    /// A pure rotation in SO(3). 3 DOF.
    Rotation,

    /// A rigid body transform in SE(3) — rotation + translation. 6 DOF.
    Transform,
}

// ---------------------------------------------------------------------------
// Primitives
// ---------------------------------------------------------------------------

/// A primitive operation. Every Op has a known forward evaluation rule
/// and a known derivative rule (for reverse-mode AD).
#[derive(Clone, Debug)]
pub enum Op {
    // =====================================================================
    // Sources (no inputs)
    // =====================================================================

    /// A compile-time constant.
    /// `() → Scalar`
    Constant(f64),

    /// A named parameter constant — like Constant but identified by name.
    /// When a DSL `let name = <literal>` rebinds, the existing NameRef is
    /// updated in-place (same ExprId, new value) so that downstream graph
    /// references remain valid.
    /// `() → Scalar`
    NameRef { name: String, value: f64 },

    /// A constant 3D vector.
    /// `() → Vector3`
    ConstVec3([f64; 3]),

    /// A free variable controlled by the solver.
    /// `() → Scalar`
    Var { id: usize, name: Option<String>, initial: f64 },

    /// The identity rotation.
    /// `() → Rotation`
    IdentityR,

    /// The identity rigid transform.
    /// `() → Transform`
    IdentityT,

    // =====================================================================
    // Scalar → Scalar
    // =====================================================================

    /// `Scalar → Scalar`
    Neg,
    Sin,
    Cos,
    Sqrt,
    Abs,
    Exp,
    Log,

    /// `(Scalar, Scalar) → Scalar`
    Add,
    Sub,
    Mul,
    Div,
    Atan2,

    // =====================================================================
    // Vector3 operations
    // =====================================================================

    /// Build a Vector3 from three scalars.
    /// `(Scalar, Scalar, Scalar) → Vector3`
    Vec3,

    /// Extract a component from a Vector3.
    /// `Vector3 → Scalar`
    Vec3X,
    Vec3Y,
    Vec3Z,

    /// `(Vector3, Vector3) → Vector3`
    Vec3Add,
    Vec3Sub,

    /// Scalar × Vector3.
    /// `(Scalar, Vector3) → Vector3`
    Vec3Scale,

    /// Cross product.
    /// `(Vector3, Vector3) → Vector3`
    Vec3Cross,

    /// Dot product.
    /// `(Vector3, Vector3) → Scalar`
    Vec3Dot,

    /// Euclidean norm.
    /// `Vector3 → Scalar`
    Vec3Norm,

    // =====================================================================
    // Scalar → Rotation (elementary rotations)
    // =====================================================================

    /// Rotation about X/Y/Z by the given angle.
    /// `Scalar → Rotation`
    RotX,
    RotY,
    RotZ,

    // =====================================================================
    // Rotation operations — stays in SO(3)
    // =====================================================================

    /// Compose two rotations: R_left * R_right.
    /// `(Rotation, Rotation) → Rotation`
    RotCompose,

    /// Inverse rotation: Rᵀ.
    /// `Rotation → Rotation`
    RotInvert,

    /// Logarithmic map: SO(3) → so(3) ≅ R³.
    /// Returns the rotation vector (axis × angle).
    /// `Rotation → Vector3`
    RotLog,

    /// Exponential map: so(3) → SO(3).
    /// Takes a rotation vector and produces a rotation.
    /// `Vector3 → Rotation`
    RotExp,

    /// Rotation angle: ||log(R)||.
    /// `Rotation → Scalar`
    RotAngle,

    // =====================================================================
    // Scalar → Transform (elementary rigid motions)
    // =====================================================================

    /// Translation along X/Y/Z by the given distance.
    /// `Scalar → Transform`
    TransX,
    TransY,
    TransZ,

    /// Translation from a Vector3.
    /// `Vector3 → Transform`
    TransFromVec,

    // =====================================================================
    // Promotion — lift sub-types into SE(3)
    // =====================================================================

    /// Embed a pure rotation as a rigid transform (zero translation).
    /// `Rotation → Transform`
    RotToTransform,

    // =====================================================================
    // Transform operations — SE(3)
    // =====================================================================

    /// Compose two rigid transforms: T_left * T_right.
    /// `(Transform, Transform) → Transform`
    Compose,

    /// Inverse rigid transform: T⁻¹.
    /// `Transform → Transform`
    Invert,

    // =====================================================================
    // Transform → components (extraction)
    // =====================================================================

    /// Extract the rotation part of a transform.
    /// `Transform → Rotation`
    GetRotation,

    /// Extract the translation part as a Vector3.
    /// `Transform → Vector3`
    GetTranslation,

    // =====================================================================
    // Constraint residuals
    // =====================================================================

    /// Translation error: ||t₁ - t₂||².
    /// `(Transform, Transform) → Scalar`
    TranslationError,

    /// Rotation error: ||log(R₁ᵀ R₂)||².
    /// `(Transform, Transform) → Scalar`
    RotationError,

    /// Full 6-DOF pose error (translation + rotation).
    /// `(Transform, Transform) → Scalar`
    PoseError,

    /// Load annotation: marks a kinematic DOF as having an associated force.
    /// `(Scalar, Scalar) → Scalar`  — inputs: [dof_eid, force_eid]
    /// Eval: passthrough (returns value of dof_eid).
    /// `force_name` allows solve_load to look up the current binding by name,
    /// so shadowing `let reaction = ?` inside a function works correctly.
    Active { force_name: Option<String> },
}

// ---------------------------------------------------------------------------
// Graph nodes
// ---------------------------------------------------------------------------

/// A single node in the computation graph.
#[derive(Clone, Debug)]
pub struct Expr {
    /// The primitive operation this node performs.
    pub op: Op,

    /// Indices of input nodes. Length and types depend on `op`.
    pub inputs: Vec<ExprId>,

    /// The output type of this node.
    pub dtype: DType,
}

// ---------------------------------------------------------------------------
// The graph
// ---------------------------------------------------------------------------

/// A complete differentiable computation graph.
///
/// Analogous to JAX's `Jaxpr`: a flat list of primitive operations,
/// topologically sorted, with explicit inputs (free variables) and
/// outputs (constraint residuals).
#[derive(Clone, Debug)]
pub struct Graph {
    /// Arena of expression nodes, topologically sorted.
    /// `nodes[i]` has `ExprId(i)` and may only reference `ExprId(j)` where `j < i`.
    pub nodes: Vec<Expr>,

    /// Free variables the solver controls (persist across solves).
    /// Each points to an `Op::Var` node.
    pub free_vars: Vec<ExprId>,

    /// Unknown variables (solved once, then frozen as constants).
    /// Each points to an `Op::Var` node.
    pub unknown_vars: Vec<ExprId>,

    /// Constraint residuals to minimize. Each points to a `Scalar` node.
    /// The solver drives these toward zero.
    pub residuals: Vec<ExprId>,

    /// Soft constraint residuals. The solver minimizes these but convergence
    /// is only checked against the hard `residuals`.
    pub soft_residuals: Vec<ExprId>,

    /// Named transform outputs for visualization.
    /// Maps a user-visible name to the ExprId of a Transform node.
    pub outputs: HashMap<String, ExprId>,
}

// ---------------------------------------------------------------------------
// Graph builder
// ---------------------------------------------------------------------------

/// Builder for constructing a `Graph` incrementally during tracing.
#[derive(Clone)]
pub struct GraphBuilder {
    pub nodes: Vec<Expr>,
    pub free_vars: Vec<ExprId>,
    pub unknown_vars: Vec<ExprId>,
    pub residuals: Vec<ExprId>,
    pub soft_residuals: Vec<ExprId>,
    pub outputs: HashMap<String, ExprId>,
    /// Tracks named parameter nodes so rebindings update in-place.
    pub named_params: HashMap<String, ExprId>,
}

impl GraphBuilder {
    pub fn new() -> Self {
        Self {
            nodes: Vec::new(),
            free_vars: Vec::new(),
            unknown_vars: Vec::new(),
            residuals: Vec::new(),
            soft_residuals: Vec::new(),
            outputs: HashMap::new(),
            named_params: HashMap::new(),
        }
    }

    /// Append a node and return its ExprId.
    fn push(&mut self, op: Op, inputs: Vec<ExprId>, dtype: DType) -> ExprId {
        let id = ExprId(self.nodes.len());
        self.nodes.push(Expr { op, inputs, dtype });
        id
    }

    // === Sources ===

    pub fn constant(&mut self, value: f64) -> ExprId {
        self.push(Op::Constant(value), vec![], DType::Scalar)
    }

    /// Get or create a named parameter node. If a NameRef with this name
    /// already exists, update its value in-place and return the same ExprId.
    /// Otherwise create a new NameRef node.
    pub fn named_param(&mut self, name: &str, value: f64) -> ExprId {
        if let Some(&eid) = self.named_params.get(name) {
            if let Op::NameRef { value: ref mut v, .. } = self.nodes[eid.0].op {
                *v = value;
            }
            eid
        } else {
            let eid = self.push(Op::NameRef { name: name.to_string(), value }, vec![], DType::Scalar);
            self.named_params.insert(name.to_string(), eid);
            eid
        }
    }

    pub fn const_vec3(&mut self, v: [f64; 3]) -> ExprId {
        self.push(Op::ConstVec3(v), vec![], DType::Vector3)
    }

    pub fn free_var(&mut self, id: usize, name: Option<String>, initial: f64) -> ExprId {
        let expr = self.push(Op::Var { id, name, initial }, vec![], DType::Scalar);
        self.free_vars.push(expr);
        expr
    }

    pub fn unknown_var(&mut self, id: usize, name: Option<String>, initial: f64) -> ExprId {
        let expr = self.push(Op::Var { id, name, initial }, vec![], DType::Scalar);
        self.unknown_vars.push(expr);
        expr
    }

    pub fn identity_r(&mut self) -> ExprId {
        self.push(Op::IdentityR, vec![], DType::Rotation)
    }

    pub fn identity_t(&mut self) -> ExprId {
        self.push(Op::IdentityT, vec![], DType::Transform)
    }

    // === Scalar arithmetic ===

    pub fn neg(&mut self, a: ExprId) -> ExprId {
        self.push(Op::Neg, vec![a], DType::Scalar)
    }

    pub fn add(&mut self, a: ExprId, b: ExprId) -> ExprId {
        self.push(Op::Add, vec![a, b], DType::Scalar)
    }

    pub fn sub(&mut self, a: ExprId, b: ExprId) -> ExprId {
        self.push(Op::Sub, vec![a, b], DType::Scalar)
    }

    pub fn mul(&mut self, a: ExprId, b: ExprId) -> ExprId {
        self.push(Op::Mul, vec![a, b], DType::Scalar)
    }

    pub fn div(&mut self, a: ExprId, b: ExprId) -> ExprId {
        self.push(Op::Div, vec![a, b], DType::Scalar)
    }

    pub fn sin(&mut self, a: ExprId) -> ExprId {
        self.push(Op::Sin, vec![a], DType::Scalar)
    }

    pub fn cos(&mut self, a: ExprId) -> ExprId {
        self.push(Op::Cos, vec![a], DType::Scalar)
    }

    pub fn sqrt(&mut self, a: ExprId) -> ExprId {
        self.push(Op::Sqrt, vec![a], DType::Scalar)
    }

    pub fn abs(&mut self, a: ExprId) -> ExprId {
        self.push(Op::Abs, vec![a], DType::Scalar)
    }

    pub fn exp(&mut self, a: ExprId) -> ExprId {
        self.push(Op::Exp, vec![a], DType::Scalar)
    }

    pub fn log(&mut self, a: ExprId) -> ExprId {
        self.push(Op::Log, vec![a], DType::Scalar)
    }

    pub fn atan2(&mut self, y: ExprId, x: ExprId) -> ExprId {
        self.push(Op::Atan2, vec![y, x], DType::Scalar)
    }

    // === Vector3 ===

    pub fn vec3(&mut self, x: ExprId, y: ExprId, z: ExprId) -> ExprId {
        self.push(Op::Vec3, vec![x, y, z], DType::Vector3)
    }

    pub fn vec3_x(&mut self, v: ExprId) -> ExprId {
        self.push(Op::Vec3X, vec![v], DType::Scalar)
    }

    pub fn vec3_y(&mut self, v: ExprId) -> ExprId {
        self.push(Op::Vec3Y, vec![v], DType::Scalar)
    }

    pub fn vec3_z(&mut self, v: ExprId) -> ExprId {
        self.push(Op::Vec3Z, vec![v], DType::Scalar)
    }

    pub fn vec3_add(&mut self, a: ExprId, b: ExprId) -> ExprId {
        self.push(Op::Vec3Add, vec![a, b], DType::Vector3)
    }

    pub fn vec3_sub(&mut self, a: ExprId, b: ExprId) -> ExprId {
        self.push(Op::Vec3Sub, vec![a, b], DType::Vector3)
    }

    pub fn vec3_scale(&mut self, s: ExprId, v: ExprId) -> ExprId {
        self.push(Op::Vec3Scale, vec![s, v], DType::Vector3)
    }

    pub fn vec3_cross(&mut self, a: ExprId, b: ExprId) -> ExprId {
        self.push(Op::Vec3Cross, vec![a, b], DType::Vector3)
    }

    pub fn vec3_dot(&mut self, a: ExprId, b: ExprId) -> ExprId {
        self.push(Op::Vec3Dot, vec![a, b], DType::Scalar)
    }

    pub fn vec3_norm(&mut self, v: ExprId) -> ExprId {
        self.push(Op::Vec3Norm, vec![v], DType::Scalar)
    }

    // === Elementary rotations (Scalar → Rotation) ===

    pub fn rot_x(&mut self, angle: ExprId) -> ExprId {
        self.push(Op::RotX, vec![angle], DType::Rotation)
    }

    pub fn rot_y(&mut self, angle: ExprId) -> ExprId {
        self.push(Op::RotY, vec![angle], DType::Rotation)
    }

    pub fn rot_z(&mut self, angle: ExprId) -> ExprId {
        self.push(Op::RotZ, vec![angle], DType::Rotation)
    }

    // === Rotation operations ===

    pub fn rot_compose(&mut self, left: ExprId, right: ExprId) -> ExprId {
        self.push(Op::RotCompose, vec![left, right], DType::Rotation)
    }

    pub fn rot_invert(&mut self, r: ExprId) -> ExprId {
        self.push(Op::RotInvert, vec![r], DType::Rotation)
    }

    pub fn rot_log(&mut self, r: ExprId) -> ExprId {
        self.push(Op::RotLog, vec![r], DType::Vector3)
    }

    pub fn rot_exp(&mut self, v: ExprId) -> ExprId {
        self.push(Op::RotExp, vec![v], DType::Rotation)
    }

    pub fn rot_angle(&mut self, r: ExprId) -> ExprId {
        self.push(Op::RotAngle, vec![r], DType::Scalar)
    }

    // === Elementary transforms (Scalar → Transform) ===

    pub fn trans_x(&mut self, dist: ExprId) -> ExprId {
        self.push(Op::TransX, vec![dist], DType::Transform)
    }

    pub fn trans_y(&mut self, dist: ExprId) -> ExprId {
        self.push(Op::TransY, vec![dist], DType::Transform)
    }

    pub fn trans_z(&mut self, dist: ExprId) -> ExprId {
        self.push(Op::TransZ, vec![dist], DType::Transform)
    }

    pub fn trans_from_vec(&mut self, v: ExprId) -> ExprId {
        self.push(Op::TransFromVec, vec![v], DType::Transform)
    }

    // === Promotion ===

    pub fn rot_to_transform(&mut self, r: ExprId) -> ExprId {
        self.push(Op::RotToTransform, vec![r], DType::Transform)
    }

    // === Transform operations ===

    pub fn compose(&mut self, left: ExprId, right: ExprId) -> ExprId {
        self.push(Op::Compose, vec![left, right], DType::Transform)
    }

    pub fn invert(&mut self, t: ExprId) -> ExprId {
        self.push(Op::Invert, vec![t], DType::Transform)
    }

    // === Extraction ===

    pub fn get_rotation(&mut self, t: ExprId) -> ExprId {
        self.push(Op::GetRotation, vec![t], DType::Rotation)
    }

    pub fn get_translation(&mut self, t: ExprId) -> ExprId {
        self.push(Op::GetTranslation, vec![t], DType::Vector3)
    }

    // === Constraints ===

    pub fn pose_error(&mut self, a: ExprId, b: ExprId) -> ExprId {
        let err = self.push(Op::PoseError, vec![a, b], DType::Scalar);
        self.residuals.push(err);
        err
    }

    pub fn translation_error(&mut self, a: ExprId, b: ExprId) -> ExprId {
        let err = self.push(Op::TranslationError, vec![a, b], DType::Scalar);
        self.residuals.push(err);
        err
    }

    pub fn rotation_error(&mut self, a: ExprId, b: ExprId) -> ExprId {
        let err = self.push(Op::RotationError, vec![a, b], DType::Scalar);
        self.residuals.push(err);
        err
    }

    /// Add a scalar expression as a raw residual (for the solver to drive to zero).
    pub fn add_residual(&mut self, expr: ExprId) {
        self.residuals.push(expr);
    }

    /// Add a scalar expression as a soft residual (minimized but not required for convergence).
    pub fn add_soft_residual(&mut self, expr: ExprId) {
        self.soft_residuals.push(expr);
    }

    /// Mark a DOF as having an associated force (load annotation).
    /// Returns a passthrough node that evaluates to the DOF's value.
    pub fn active(&mut self, dof: ExprId, force: ExprId, force_name: Option<String>) -> ExprId {
        self.push(Op::Active { force_name }, vec![dof, force], DType::Scalar)
    }

    // === Outputs ===

    pub fn name_output(&mut self, name: String, expr: ExprId) {
        self.outputs.insert(name, expr);
    }

    /// Renumber var ids on the builder: free vars get 0..n_free,
    /// unknowns get n_free..n_free+n_unknown.
    pub fn assign_var_ids(&mut self) {
        for (i, &eid) in self.free_vars.iter().enumerate() {
            if let Op::Var { id, .. } = &mut self.nodes[eid.0].op {
                *id = i;
            }
        }
        let n_free = self.free_vars.len();
        for (i, &eid) in self.unknown_vars.iter().enumerate() {
            if let Op::Var { id, .. } = &mut self.nodes[eid.0].op {
                *id = n_free + i;
            }
        }
    }

    /// Replace each unknown var with a constant and clear the list.
    pub fn freeze_unknowns(&mut self, solved_values: &[f64]) {
        let n_free = self.free_vars.len();
        for (i, &eid) in self.unknown_vars.iter().enumerate() {
            let val = solved_values[n_free + i];
            self.nodes[eid.0].op = Op::Constant(val);
        }
        self.unknown_vars.clear();
    }

    /// Update the initial value of a Var node.
    pub fn update_var_initial(&mut self, expr_id: ExprId, value: f64) {
        if let Op::Var { initial, .. } = &mut self.nodes[expr_id.0].op {
            *initial = value;
        }
    }

    // === Build ===

    pub fn build(self) -> Graph {
        Graph {
            nodes: self.nodes,
            free_vars: self.free_vars,
            unknown_vars: self.unknown_vars,
            residuals: self.residuals,
            soft_residuals: self.soft_residuals,
            outputs: self.outputs,
        }
    }
}

// ===========================================================================
// Value types and tangent dimensions
// ===========================================================================

impl DType {
    /// Dimension of the tangent space (for reverse-mode AD adjoints).
    pub fn tangent_dim(&self) -> usize {
        match self {
            DType::Scalar => 1,
            DType::Vector3 => 3,
            DType::Rotation => 3,  // so(3)
            DType::Transform => 6, // se(3): [ω(3); v(3)]
        }
    }
}

/// Concrete value produced by forward evaluation.
#[derive(Clone, Debug)]
pub enum Value {
    Scalar(f64),
    Vector3(na::Vector3<f64>),
    Rotation(na::UnitQuaternion<f64>),
    Transform {
        rot: na::UnitQuaternion<f64>,
        trans: na::Vector3<f64>,
    },
}

impl Value {
    pub fn as_scalar(&self) -> f64 {
        match self { Value::Scalar(v) => *v, _ => panic!("expected Scalar") }
    }
    pub fn as_vec3(&self) -> na::Vector3<f64> {
        match self { Value::Vector3(v) => *v, _ => panic!("expected Vector3") }
    }
    pub fn as_rot(&self) -> na::UnitQuaternion<f64> {
        match self { Value::Rotation(q) => *q, _ => panic!("expected Rotation") }
    }
    pub fn rot_and_trans(&self) -> (na::UnitQuaternion<f64>, na::Vector3<f64>) {
        match self {
            Value::Transform { rot, trans } => (*rot, *trans),
            _ => panic!("expected Transform"),
        }
    }
}

// ===========================================================================
// Lie group helpers
// ===========================================================================

/// Skew-symmetric matrix [v]× such that [v]× w = v × w.
fn hat(v: na::Vector3<f64>) -> na::Matrix3<f64> {
    na::Matrix3::new(
        0.0, -v.z, v.y,
        v.z, 0.0, -v.x,
        -v.y, v.x, 0.0,
    )
}

/// Exponential map SO(3): rotation vector → unit quaternion.
fn exp_so3(omega: na::Vector3<f64>) -> na::UnitQuaternion<f64> {
    na::UnitQuaternion::from_scaled_axis(omega)
}

/// Logarithmic map SO(3): unit quaternion → rotation vector.
fn log_so3(q: &na::UnitQuaternion<f64>) -> na::Vector3<f64> {
    q.scaled_axis()
}

/// Left Jacobian of SO(3): J_l(ω).
fn left_jacobian_so3(omega: na::Vector3<f64>) -> na::Matrix3<f64> {
    let theta = omega.norm();
    if theta < 1e-10 {
        na::Matrix3::identity()
    } else {
        let h = hat(omega);
        na::Matrix3::identity()
            + ((1.0 - theta.cos()) / (theta * theta)) * h
            + ((theta - theta.sin()) / (theta * theta * theta)) * (h * h)
    }
}

/// Inverse of the left Jacobian of SO(3): J_l⁻¹(ω).
fn left_jacobian_inv_so3(omega: na::Vector3<f64>) -> na::Matrix3<f64> {
    let theta = omega.norm();
    if theta < 1e-10 {
        na::Matrix3::identity()
    } else {
        let coeff = 1.0 / (theta * theta) - (1.0 + theta.cos()) / (2.0 * theta * theta.sin());
        na::Matrix3::identity() - 0.5 * hat(omega)
            + coeff * (hat(omega) * hat(omega))
    }
}

// ===========================================================================
// Forward evaluation
// ===========================================================================

/// Helper: read a scalar from the values array.
fn vs(values: &[Value], id: ExprId) -> f64 { values[id.0].as_scalar() }
/// Helper: read a Vector3 from the values array.
fn vv(values: &[Value], id: ExprId) -> na::Vector3<f64> { values[id.0].as_vec3() }
/// Helper: read a Rotation from the values array.
fn vr(values: &[Value], id: ExprId) -> na::UnitQuaternion<f64> { values[id.0].as_rot() }
/// Helper: read a Transform from the values array.
fn vt(values: &[Value], id: ExprId) -> (na::UnitQuaternion<f64>, na::Vector3<f64>) { values[id.0].rot_and_trans() }

impl Graph {
    /// All solver variables: free vars (re-solved each time) followed by
    /// unknown vars (solved once then frozen).
    pub fn all_vars(&self) -> Vec<ExprId> {
        let mut all = self.free_vars.clone();
        all.extend_from_slice(&self.unknown_vars);
        all
    }

    /// Renumber var ids so that free vars get 0..n_free and unknowns get
    /// n_free..n_free+n_unknown. This ensures free var ids are stable after
    /// unknowns are frozen.
    pub fn assign_var_ids(&mut self) {
        for (i, &eid) in self.free_vars.iter().enumerate() {
            if let Op::Var { id, .. } = &mut self.nodes[eid.0].op {
                *id = i;
            }
        }
        let n_free = self.free_vars.len();
        for (i, &eid) in self.unknown_vars.iter().enumerate() {
            if let Op::Var { id, .. } = &mut self.nodes[eid.0].op {
                *id = n_free + i;
            }
        }
    }

    /// Replace each unknown var with a constant (its solved value) and clear
    /// the unknown_vars list.
    pub fn freeze_unknowns(&mut self, solved_values: &[f64]) {
        let n_free = self.free_vars.len();
        for (i, &eid) in self.unknown_vars.iter().enumerate() {
            let val = solved_values[n_free + i];
            self.nodes[eid.0].op = Op::Constant(val);
        }
        self.unknown_vars.clear();
    }

    /// Update the initial value of a Var node (used to seed the next solve).
    pub fn update_var_initial(&mut self, expr_id: ExprId, value: f64) {
        if let Op::Var { initial, .. } = &mut self.nodes[expr_id.0].op {
            *initial = value;
        }
    }

    /// All residuals (hard followed by soft) for the solver to minimize.
    pub fn all_residuals(&self) -> Vec<ExprId> {
        let mut all = self.residuals.clone();
        all.extend_from_slice(&self.soft_residuals);
        all
    }

    /// Number of hard residuals (convergence is checked against these only).
    pub fn n_hard_residuals(&self) -> usize {
        self.residuals.len()
    }

    /// Evaluate the graph with concrete variable values. Returns one Value per node.
    pub fn eval(&self, vars: &[f64]) -> Vec<Value> {
        let mut vals: Vec<Value> = Vec::with_capacity(self.nodes.len());
        for node in &self.nodes {
            let inp = &node.inputs;
            let v = match &node.op {
                // -- Sources --
                Op::Constant(c) => Value::Scalar(*c),
                Op::NameRef { value, .. } => Value::Scalar(*value),
                Op::ConstVec3(a) => Value::Vector3(na::Vector3::new(a[0], a[1], a[2])),
                Op::Var { id, .. } => Value::Scalar(vars[*id]),
                Op::IdentityR => Value::Rotation(na::UnitQuaternion::identity()),
                Op::IdentityT => Value::Transform {
                    rot: na::UnitQuaternion::identity(),
                    trans: na::Vector3::zeros(),
                },

                // -- Scalar → Scalar (unary) --
                Op::Neg => Value::Scalar(-vs(&vals, inp[0])),
                Op::Sin => Value::Scalar(vs(&vals, inp[0]).sin()),
                Op::Cos => Value::Scalar(vs(&vals, inp[0]).cos()),
                Op::Sqrt => Value::Scalar(vs(&vals, inp[0]).sqrt()),
                Op::Abs => Value::Scalar(vs(&vals, inp[0]).abs()),
                Op::Exp => Value::Scalar(vs(&vals, inp[0]).exp()),
                Op::Log => Value::Scalar(vs(&vals, inp[0]).ln()),

                // -- Scalar × Scalar → Scalar --
                Op::Add => Value::Scalar(vs(&vals, inp[0]) + vs(&vals, inp[1])),
                Op::Sub => Value::Scalar(vs(&vals, inp[0]) - vs(&vals, inp[1])),
                Op::Mul => Value::Scalar(vs(&vals, inp[0]) * vs(&vals, inp[1])),
                Op::Div => Value::Scalar(vs(&vals, inp[0]) / vs(&vals, inp[1])),
                Op::Atan2 => Value::Scalar(vs(&vals, inp[0]).atan2(vs(&vals, inp[1]))),

                // -- Vector3 --
                Op::Vec3 => Value::Vector3(na::Vector3::new(
                    vs(&vals, inp[0]), vs(&vals, inp[1]), vs(&vals, inp[2]),
                )),
                Op::Vec3X => Value::Scalar(vv(&vals, inp[0]).x),
                Op::Vec3Y => Value::Scalar(vv(&vals, inp[0]).y),
                Op::Vec3Z => Value::Scalar(vv(&vals, inp[0]).z),
                Op::Vec3Add => Value::Vector3(vv(&vals, inp[0]) + vv(&vals, inp[1])),
                Op::Vec3Sub => Value::Vector3(vv(&vals, inp[0]) - vv(&vals, inp[1])),
                Op::Vec3Scale => Value::Vector3(vs(&vals, inp[0]) * vv(&vals, inp[1])),
                Op::Vec3Cross => Value::Vector3(vv(&vals, inp[0]).cross(&vv(&vals, inp[1]))),
                Op::Vec3Dot => Value::Scalar(vv(&vals, inp[0]).dot(&vv(&vals, inp[1]))),
                Op::Vec3Norm => Value::Scalar(vv(&vals, inp[0]).norm()),

                // -- Scalar → Rotation --
                Op::RotX => Value::Rotation(exp_so3(na::Vector3::new(vs(&vals, inp[0]), 0.0, 0.0))),
                Op::RotY => Value::Rotation(exp_so3(na::Vector3::new(0.0, vs(&vals, inp[0]), 0.0))),
                Op::RotZ => Value::Rotation(exp_so3(na::Vector3::new(0.0, 0.0, vs(&vals, inp[0])))),

                // -- Rotation ops --
                Op::RotCompose => Value::Rotation(vr(&vals, inp[0]) * vr(&vals, inp[1])),
                Op::RotInvert => Value::Rotation(vr(&vals, inp[0]).inverse()),
                Op::RotLog => Value::Vector3(log_so3(&vr(&vals, inp[0]))),
                Op::RotExp => Value::Rotation(exp_so3(vv(&vals, inp[0]))),
                Op::RotAngle => Value::Scalar(log_so3(&vr(&vals, inp[0])).norm()),

                // -- Scalar → Transform --
                Op::TransX => Value::Transform {
                    rot: na::UnitQuaternion::identity(),
                    trans: na::Vector3::new(vs(&vals, inp[0]), 0.0, 0.0),
                },
                Op::TransY => Value::Transform {
                    rot: na::UnitQuaternion::identity(),
                    trans: na::Vector3::new(0.0, vs(&vals, inp[0]), 0.0),
                },
                Op::TransZ => Value::Transform {
                    rot: na::UnitQuaternion::identity(),
                    trans: na::Vector3::new(0.0, 0.0, vs(&vals, inp[0])),
                },
                Op::TransFromVec => Value::Transform {
                    rot: na::UnitQuaternion::identity(),
                    trans: vv(&vals, inp[0]),
                },

                // -- Promotion --
                Op::RotToTransform => Value::Transform {
                    rot: vr(&vals, inp[0]),
                    trans: na::Vector3::zeros(),
                },

                // -- Transform ops --
                Op::Compose => {
                    let (r1, t1) = vt(&vals, inp[0]);
                    let (r2, t2) = vt(&vals, inp[1]);
                    Value::Transform { rot: r1 * r2, trans: r1.transform_vector(&t2) + t1 }
                }
                Op::Invert => {
                    let (r, t) = vt(&vals, inp[0]);
                    let ri = r.inverse();
                    Value::Transform { rot: ri, trans: -(ri.transform_vector(&t)) }
                }

                // -- Extraction --
                Op::GetRotation => {
                    let (r, _) = vt(&vals, inp[0]);
                    Value::Rotation(r)
                }
                Op::GetTranslation => {
                    let (_, t) = vt(&vals, inp[0]);
                    Value::Vector3(t)
                }

                // -- Constraint residuals --
                Op::TranslationError => {
                    let (_, t1) = vt(&vals, inp[0]);
                    let (_, t2) = vt(&vals, inp[1]);
                    Value::Scalar((t1 - t2).norm_squared())
                }
                Op::RotationError => {
                    let (r1, _) = vt(&vals, inp[0]);
                    let (r2, _) = vt(&vals, inp[1]);
                    Value::Scalar(log_so3(&(r1.inverse() * r2)).norm_squared())
                }
                Op::PoseError => {
                    let (r1, t1) = vt(&vals, inp[0]);
                    let (r2, t2) = vt(&vals, inp[1]);
                    let rot_err = log_so3(&(r1.inverse() * r2)).norm_squared();
                    let trans_err = (t1 - t2).norm_squared();
                    Value::Scalar(rot_err + trans_err)
                }

                // -- Load annotation (passthrough) --
                Op::Active { .. } => vals[inp[0].0].clone(),
            };
            vals.push(v);
        }
        vals
    }

    /// Compute the Jacobian ∂residuals/∂vars via reverse-mode AD.
    ///
    /// Returns an m×n matrix where m = number of residuals, n = number of all vars
    /// (free + unknown). Uses left-perturbation convention for Lie groups:
    ///   Rotation R perturbed as exp([δω]×) · R
    ///   Transform T perturbed as exp(δξ̂) · T
    /// Tangent layout for se(3): [ω₁,ω₂,ω₃, v₁,v₂,v₃] (rotation then translation).
    pub fn jacobian(&self, vars: &[f64]) -> na::DMatrix<f64> {
        let values = self.eval(vars);
        let all_res = self.all_residuals();
        let all_v = self.all_vars();
        let n_res = all_res.len();
        let n_vars = all_v.len();
        let mut jac = na::DMatrix::zeros(n_res, n_vars);

        for (i, &res_id) in all_res.iter().enumerate() {
            let adj = reverse_pass(&self.nodes, &values, res_id);
            for (j, &var_id) in all_v.iter().enumerate() {
                jac[(i, j)] = adj[var_id.0][0]; // vars are Scalar (tangent dim 1)
            }
        }
        jac
    }

    /// Compute the Jacobian numerically via central differences (for testing).
    pub fn jacobian_numerical(&self, vars: &[f64], eps: f64) -> na::DMatrix<f64> {
        let all_res = self.all_residuals();
        let all_v = self.all_vars();
        let n_res = all_res.len();
        let n_vars = all_v.len();
        let mut jac = na::DMatrix::zeros(n_res, n_vars);
        let mut vars_p = vars.to_vec();
        let mut vars_m = vars.to_vec();

        for j in 0..n_vars {
            vars_p[j] = vars[j] + eps;
            vars_m[j] = vars[j] - eps;
            let vals_p = self.eval(&vars_p);
            let vals_m = self.eval(&vars_m);
            for (i, &res_id) in all_res.iter().enumerate() {
                let fp = vals_p[res_id.0].as_scalar();
                let fm = vals_m[res_id.0].as_scalar();
                jac[(i, j)] = (fp - fm) / (2.0 * eps);
            }
            vars_p[j] = vars[j];
            vars_m[j] = vars[j];
        }
        jac
    }
}

// ===========================================================================
// Reverse-mode AD: adjoint propagation
// ===========================================================================

/// Run one reverse pass seeded at `seed_id` (a Scalar node with adjoint 1.0).
/// Returns the adjoint vector for every node in the graph.
fn reverse_pass(nodes: &[Expr], values: &[Value], seed_id: ExprId) -> Vec<Vec<f64>> {
    let n = nodes.len();
    let mut adj: Vec<Vec<f64>> = nodes.iter()
        .map(|node| vec![0.0; node.dtype.tangent_dim()])
        .collect();

    adj[seed_id.0][0] = 1.0; // seed scalar

    for i in (0..n).rev() {
        let a = adj[i].clone();
        if a.iter().all(|&x| x == 0.0) { continue; }

        let node = &nodes[i];
        let inp = &node.inputs;

        match &node.op {
            // -- Sources: no inputs to propagate to --
            Op::Constant(_) | Op::NameRef { .. } | Op::ConstVec3(_) | Op::Var { .. }
            | Op::IdentityR | Op::IdentityT => {}

            // =================================================================
            // Scalar → Scalar (unary)
            // =================================================================
            Op::Neg => {
                // f = -a → ∂f/∂a = -1
                adj[inp[0].0][0] += -a[0];
            }
            Op::Sin => {
                // f = sin(a) → ∂f/∂a = cos(a)
                adj[inp[0].0][0] += a[0] * vs(values, inp[0]).cos();
            }
            Op::Cos => {
                // f = cos(a) → ∂f/∂a = -sin(a)
                adj[inp[0].0][0] += a[0] * (-vs(values, inp[0]).sin());
            }
            Op::Sqrt => {
                // f = √a → ∂f/∂a = 1/(2√a)
                adj[inp[0].0][0] += a[0] / (2.0 * vs(values, inp[0]).sqrt());
            }
            Op::Abs => {
                // f = |a| → ∂f/∂a = sign(a)
                adj[inp[0].0][0] += a[0] * vs(values, inp[0]).signum();
            }
            Op::Exp => {
                // f = eᵃ → ∂f/∂a = eᵃ
                adj[inp[0].0][0] += a[0] * vs(values, inp[0]).exp();
            }
            Op::Log => {
                // f = ln(a) → ∂f/∂a = 1/a
                adj[inp[0].0][0] += a[0] / vs(values, inp[0]);
            }

            // =================================================================
            // Scalar × Scalar → Scalar
            // =================================================================
            Op::Add => {
                adj[inp[0].0][0] += a[0];
                adj[inp[1].0][0] += a[0];
            }
            Op::Sub => {
                adj[inp[0].0][0] += a[0];
                adj[inp[1].0][0] -= a[0];
            }
            Op::Mul => {
                let a_val = vs(values, inp[0]);
                let b_val = vs(values, inp[1]);
                adj[inp[0].0][0] += a[0] * b_val;
                adj[inp[1].0][0] += a[0] * a_val;
            }
            Op::Div => {
                let a_val = vs(values, inp[0]);
                let b_val = vs(values, inp[1]);
                adj[inp[0].0][0] += a[0] / b_val;
                adj[inp[1].0][0] -= a[0] * a_val / (b_val * b_val);
            }
            Op::Atan2 => {
                // f = atan2(y, x) → ∂f/∂y = x/(x²+y²), ∂f/∂x = -y/(x²+y²)
                let y = vs(values, inp[0]);
                let x = vs(values, inp[1]);
                let d = x * x + y * y;
                adj[inp[0].0][0] += a[0] * x / d;
                adj[inp[1].0][0] -= a[0] * y / d;
            }

            // =================================================================
            // Vector3 operations
            // =================================================================
            Op::Vec3 => {
                // (x,y,z) → Vector3. Adjoint components go to respective scalars.
                adj[inp[0].0][0] += a[0];
                adj[inp[1].0][0] += a[1];
                adj[inp[2].0][0] += a[2];
            }
            Op::Vec3X => {
                adj[inp[0].0][0] += a[0];
            }
            Op::Vec3Y => {
                adj[inp[0].0][1] += a[0];
            }
            Op::Vec3Z => {
                adj[inp[0].0][2] += a[0];
            }
            Op::Vec3Add => {
                for k in 0..3 { adj[inp[0].0][k] += a[k]; }
                for k in 0..3 { adj[inp[1].0][k] += a[k]; }
            }
            Op::Vec3Sub => {
                for k in 0..3 { adj[inp[0].0][k] += a[k]; }
                for k in 0..3 { adj[inp[1].0][k] -= a[k]; }
            }
            Op::Vec3Scale => {
                // f = s * v → ∂f/∂s = v, ∂f/∂v = s·I
                let s = vs(values, inp[0]);
                let v = vv(values, inp[1]);
                let adj_v = na::Vector3::new(a[0], a[1], a[2]);
                adj[inp[0].0][0] += v.dot(&adj_v);
                for k in 0..3 { adj[inp[1].0][k] += s * a[k]; }
            }
            Op::Vec3Cross => {
                // f = a × b → adj_a += b × adj_f, adj_b += adj_f × a
                let av = vv(values, inp[0]);
                let bv = vv(values, inp[1]);
                let adj_f = na::Vector3::new(a[0], a[1], a[2]);
                let da = bv.cross(&adj_f);
                let db = adj_f.cross(&av);
                for k in 0..3 { adj[inp[0].0][k] += da[k]; }
                for k in 0..3 { adj[inp[1].0][k] += db[k]; }
            }
            Op::Vec3Dot => {
                // f = a·b → adj_a += s*b, adj_b += s*a
                let av = vv(values, inp[0]);
                let bv = vv(values, inp[1]);
                for k in 0..3 { adj[inp[0].0][k] += a[0] * bv[k]; }
                for k in 0..3 { adj[inp[1].0][k] += a[0] * av[k]; }
            }
            Op::Vec3Norm => {
                // f = ||v|| → adj_v += s * v/||v||
                let v = vv(values, inp[0]);
                let n = v.norm();
                if n > 1e-15 {
                    for k in 0..3 { adj[inp[0].0][k] += a[0] * v[k] / n; }
                }
            }

            // =================================================================
            // Scalar → Rotation (elementary rotations)
            // Left perturbation: R(θ+δθ) = exp(δθ·eₖ) · R(θ)
            // Reverse: adj_θ += adj_ω[k]
            // =================================================================
            Op::RotX => { adj[inp[0].0][0] += a[0]; }
            Op::RotY => { adj[inp[0].0][0] += a[1]; }
            Op::RotZ => { adj[inp[0].0][0] += a[2]; }

            // =================================================================
            // Rotation operations (left perturbation convention)
            // =================================================================
            Op::RotCompose => {
                // f = R1·R2. Left perturbation:
                //   J_R1 = I  →  adj_ω1 += adj_out
                //   J_R2 = R1 →  adj_ω2 += R1⁻¹ · adj_out
                let r1 = vr(values, inp[0]);
                let adj_out = na::Vector3::new(a[0], a[1], a[2]);
                let d2 = r1.inverse().transform_vector(&adj_out);
                for k in 0..3 { adj[inp[0].0][k] += a[k]; }
                for k in 0..3 { adj[inp[1].0][k] += d2[k]; }
            }
            Op::RotInvert => {
                // f = R⁻¹. Left perturbation: J = -R⁻¹
                // Reverse: adj_ω += -R · adj_out
                let r = vr(values, inp[0]);
                let adj_out = na::Vector3::new(a[0], a[1], a[2]);
                let d = -(r.transform_vector(&adj_out));
                for k in 0..3 { adj[inp[0].0][k] += d[k]; }
            }
            Op::RotLog => {
                // f = log(R) (Rotation → Vector3)
                // J = J_l⁻¹(ω) where ω = log(R)
                // Reverse: adj_ω += J_l⁻¹(ω)ᵀ · adj_output
                let omega = values[i].as_vec3(); // the output of this node
                let jli = left_jacobian_inv_so3(omega);
                let adj_out = na::Vector3::new(a[0], a[1], a[2]);
                let d = jli.transpose() * adj_out;
                for k in 0..3 { adj[inp[0].0][k] += d[k]; }
            }
            Op::RotExp => {
                // f = exp(ω) (Vector3 → Rotation)
                // J = J_l(ω)
                // Reverse: adj_ω_input += J_l(ω)ᵀ · adj_α
                let omega = vv(values, inp[0]);
                let jl = left_jacobian_so3(omega);
                let adj_out = na::Vector3::new(a[0], a[1], a[2]);
                let d = jl.transpose() * adj_out;
                for k in 0..3 { adj[inp[0].0][k] += d[k]; }
            }
            Op::RotAngle => {
                // f = ||log(R)||. Chain: ω = log(R), θ = ||ω||.
                // Reverse: adj_ω_rot += s · J_l⁻¹(ω)ᵀ · (ω/θ)
                let q = vr(values, inp[0]);
                let omega = log_so3(&q);
                let theta = omega.norm();
                if theta > 1e-15 {
                    let jli = left_jacobian_inv_so3(omega);
                    let d = a[0] * (jli.transpose() * (omega / theta));
                    for k in 0..3 { adj[inp[0].0][k] += d[k]; }
                }
            }

            // =================================================================
            // Scalar → Transform (translations)
            // TransX: δξ = [0,0,0,δd,0,0] → adj_d += adj_out[3]
            // =================================================================
            Op::TransX => { adj[inp[0].0][0] += a[3]; }
            Op::TransY => { adj[inp[0].0][0] += a[4]; }
            Op::TransZ => { adj[inp[0].0][0] += a[5]; }
            Op::TransFromVec => {
                // δξ = [0,0,0,δv₁,δv₂,δv₃] → adj_v += adj_out[3..6]
                for k in 0..3 { adj[inp[0].0][k] += a[3 + k]; }
            }

            // =================================================================
            // Promotion: Rotation → Transform
            // =================================================================
            Op::RotToTransform => {
                // δξ = [δω, 0] → adj_ω += adj_out[0..3]
                for k in 0..3 { adj[inp[0].0][k] += a[k]; }
            }

            // =================================================================
            // Transform composition (left perturbation)
            // =================================================================
            Op::Compose => {
                // f = T1·T2. Left perturbation:
                //   J_T1 = I₆       →  adj_ξ1 += adj_out
                //   J_T2 = Ad(T1)   →  adj_ξ2 += Ad(T1)ᵀ · adj_out
                //
                // Ad(T1)ᵀ = ⎡ R1⁻¹     (−R1⁻¹ [t1]×) ⎤
                //            ⎣  0          R1⁻¹       ⎦
                let (r1, t1) = vt(values, inp[0]);
                let r1i = r1.inverse();
                let adj_w = na::Vector3::new(a[0], a[1], a[2]);
                let adj_v = na::Vector3::new(a[3], a[4], a[5]);

                // adj_T1 += adj_out
                for k in 0..6 { adj[inp[0].0][k] += a[k]; }

                // adj_T2 += Ad(T1)ᵀ · adj_out
                let d2_w = r1i.transform_vector(&(adj_w - t1.cross(&adj_v)));
                let d2_v = r1i.transform_vector(&adj_v);
                for k in 0..3 { adj[inp[1].0][k] += d2_w[k]; }
                for k in 0..3 { adj[inp[1].0][3 + k] += d2_v[k]; }
            }
            Op::Invert => {
                // f = T⁻¹. Left perturbation: J = -Ad(T⁻¹)
                // Reverse: adj_ξ += (-Ad(T⁻¹))ᵀ · adj_out
                //
                // T⁻¹ = (R⁻¹, -R⁻¹t). Let t_body = R⁻¹t.
                // Directly: -Ad(T⁻¹)ᵀ applied to [adj_w, adj_v]:
                //   ω: -R · (adj_w - t_body × adj_v)
                //   v: -R · adj_v
                let (r, t) = vt(values, inp[0]);
                let t_body = r.inverse().transform_vector(&t);
                let adj_w = na::Vector3::new(a[0], a[1], a[2]);
                let adj_v = na::Vector3::new(a[3], a[4], a[5]);
                let dw = -(r.transform_vector(&(adj_w - t_body.cross(&adj_v))));
                let dv = -(r.transform_vector(&adj_v));
                for k in 0..3 { adj[inp[0].0][k] += dw[k]; }
                for k in 0..3 { adj[inp[0].0][3 + k] += dv[k]; }
            }

            // =================================================================
            // Extraction
            // =================================================================
            Op::GetRotation => {
                // T → R. δω_out comes from δξ = (δω, δv) → only ω part.
                // adj_ξ[0..3] += adj_ω
                for k in 0..3 { adj[inp[0].0][k] += a[k]; }
            }
            Op::GetTranslation => {
                // T → t. Under left perturbation δξ = (δω, δv):
                //   δt = δω × t + δv = -[t]× δω + δv
                // J = [-[t]×, I₃]. Reverse:
                //   adj_ω += t × adj_t,  adj_v += adj_t
                let (_, t) = vt(values, inp[0]);
                let adj_t = na::Vector3::new(a[0], a[1], a[2]);
                let dw = t.cross(&adj_t);
                for k in 0..3 { adj[inp[0].0][k] += dw[k]; }
                for k in 0..3 { adj[inp[0].0][3 + k] += a[k]; }
            }

            // =================================================================
            // Constraint residuals
            // =================================================================
            Op::TranslationError => {
                // f = ||t1 - t2||². Let d = t1 - t2.
                // ∂f/∂ξ1: adj_ω1 += 2s(t1×d), adj_v1 += 2s·d
                // ∂f/∂ξ2: adj_ω2 += -2s(t2×d), adj_v2 += -2s·d
                let (_, t1) = vt(values, inp[0]);
                let (_, t2) = vt(values, inp[1]);
                let d = t1 - t2;
                let s = a[0];
                let dw1 = 2.0 * s * t1.cross(&d);
                let dv1 = 2.0 * s * d;
                let dw2 = -2.0 * s * t2.cross(&d);
                let dv2 = -2.0 * s * d;
                for k in 0..3 { adj[inp[0].0][k] += dw1[k]; }
                for k in 0..3 { adj[inp[0].0][3 + k] += dv1[k]; }
                for k in 0..3 { adj[inp[1].0][k] += dw2[k]; }
                for k in 0..3 { adj[inp[1].0][3 + k] += dv2[k]; }
            }
            Op::RotationError => {
                // f = ||log(R1⁻¹ R2)||². Let Rrel = R1⁻¹R2, ω = log(Rrel).
                // ∂f/∂α_rel = 2 J_l⁻¹(ω)ᵀ ω
                // ∂α_rel/∂ω1 = -R1⁻¹ → adj_ω1 += -R1 · g
                // ∂α_rel/∂ω2 = R1⁻¹  → adj_ω2 += R1 · g
                // (Only rotation part of transform adjoint)
                let (r1, _) = vt(values, inp[0]);
                let (r2, _) = vt(values, inp[1]);
                let rrel = r1.inverse() * r2;
                let omega = log_so3(&rrel);
                let jli = left_jacobian_inv_so3(omega);
                let g = 2.0 * a[0] * (jli.transpose() * omega);
                let d1 = -(r1.transform_vector(&g));
                let d2 = r1.transform_vector(&g);
                for k in 0..3 { adj[inp[0].0][k] += d1[k]; }
                for k in 0..3 { adj[inp[1].0][k] += d2[k]; }
            }
            Op::PoseError => {
                // PoseError = TranslationError + RotationError.
                // Propagate both parts.
                let (r1, t1) = vt(values, inp[0]);
                let (r2, t2) = vt(values, inp[1]);
                let s = a[0];

                // Translation part: ||t1 - t2||²
                let d = t1 - t2;
                let dw1_t = 2.0 * s * t1.cross(&d);
                let dv1 = 2.0 * s * d;
                let dw2_t = -2.0 * s * t2.cross(&d);
                let dv2 = -2.0 * s * d;

                // Rotation part: ||log(R1⁻¹ R2)||²
                let rrel = r1.inverse() * r2;
                let omega = log_so3(&rrel);
                let jli = left_jacobian_inv_so3(omega);
                let g = 2.0 * s * (jli.transpose() * omega);
                let dw1_r = -(r1.transform_vector(&g));
                let dw2_r = r1.transform_vector(&g);

                for k in 0..3 { adj[inp[0].0][k] += dw1_t[k] + dw1_r[k]; }
                for k in 0..3 { adj[inp[0].0][3 + k] += dv1[k]; }
                for k in 0..3 { adj[inp[1].0][k] += dw2_t[k] + dw2_r[k]; }
                for k in 0..3 { adj[inp[1].0][3 + k] += dv2[k]; }
            }

            // =================================================================
            // Load annotation (passthrough)
            // =================================================================
            Op::Active { .. } => {
                adj[inp[0].0][0] += a[0];
            }
        }
    }

    adj
}

// ===========================================================================
// Tests
// ===========================================================================

#[cfg(test)]
mod tests {
    use super::*;

    /// Check that analytic Jacobian matches numerical Jacobian.
    fn assert_jacobians_close(graph: &Graph, vars: &[f64], tol: f64) {
        let j_analytic = graph.jacobian(vars);
        let j_numeric = graph.jacobian_numerical(vars, 1e-7);
        let diff = (&j_analytic - &j_numeric).abs();
        for i in 0..diff.nrows() {
            for j in 0..diff.ncols() {
                assert!(
                    diff[(i, j)] < tol,
                    "Jacobian mismatch at ({},{}): analytic={:.8}, numeric={:.8}, diff={:.2e}",
                    i, j, j_analytic[(i, j)], j_numeric[(i, j)], diff[(i, j)]
                );
            }
        }
    }

    /// Pure scalar computation: f(x) = x² + sin(x), residual = f(x) - 2.
    /// ∂res/∂x = 2x + cos(x)
    #[test]
    fn scalar_arithmetic() {
        let mut b = GraphBuilder::new();
        let x = b.free_var(0, Some("x".into()), 0.0);
        let x2 = b.mul(x, x);
        let sx = b.sin(x);
        let fx = b.add(x2, sx);
        let two = b.constant(2.0);
        let res = b.sub(fx, two);
        b.residuals.push(res);
        let graph = b.build();

        let vars = [1.0];
        let values = graph.eval(&vars);
        let f_val = 1.0 * 1.0 + 1.0_f64.sin() - 2.0;
        assert!((values[res.0].as_scalar() - f_val).abs() < 1e-12);

        let jac = graph.jacobian(&vars);
        let expected = 2.0 * 1.0 + 1.0_f64.cos(); // 2x + cos(x) at x=1
        assert!((jac[(0, 0)] - expected).abs() < 1e-10);

        assert_jacobians_close(&graph, &vars, 1e-6);
    }

    /// Single rotating link: a rod of length 1 at angle θ.
    /// End position = (cos θ, sin θ, 0).
    /// Target = (0.5, 0.5, 0).
    /// Residual = ||end - target||² = (cosθ−0.5)² + (sinθ−0.5)²
    /// ∂res/∂θ = sinθ − cosθ
    #[test]
    fn single_link_ik() {
        let mut b = GraphBuilder::new();
        let theta = b.free_var(0, Some("theta".into()), 0.0);
        let one = b.constant(1.0);
        let half = b.constant(0.5);
        let zero = b.constant(0.0);

        // Build kinematic chain: RotZ(θ) * TransX(1)
        let r = b.rot_z(theta);
        let t_rot = b.rot_to_transform(r);
        let t_link = b.trans_x(one);
        let t_end = b.compose(t_rot, t_link);

        // Extract end position and compute error
        let pos = b.get_translation(t_end);
        let target = b.vec3(half, half, zero);
        let diff = b.vec3_sub(pos, target);
        let err = b.vec3_dot(diff, diff);
        b.residuals.push(err);

        let graph = b.build();

        // Evaluate at θ = 0.3
        let theta_val = 0.3_f64;
        let vars = [theta_val];
        let values = graph.eval(&vars);

        let expected_err =
            (theta_val.cos() - 0.5).powi(2) + (theta_val.sin() - 0.5).powi(2);
        assert!((values[err.0].as_scalar() - expected_err).abs() < 1e-12);

        let jac = graph.jacobian(&vars);
        let expected_deriv = theta_val.sin() - theta_val.cos();
        assert!(
            (jac[(0, 0)] - expected_deriv).abs() < 1e-8,
            "analytic={:.8}, expected={:.8}",
            jac[(0, 0)], expected_deriv
        );

        assert_jacobians_close(&graph, &vars, 1e-5);
    }

    /// Two-link planar arm: link1 at angle θ1, link2 at angle θ1+θ2.
    /// Tests multiple free variables and chained compositions.
    #[test]
    fn two_link_ik() {
        let mut b = GraphBuilder::new();
        let theta1 = b.free_var(0, Some("theta1".into()), 0.0);
        let theta2 = b.free_var(1, Some("theta2".into()), 0.0);
        let l1 = b.constant(1.0);
        let l2 = b.constant(0.8);
        let zero = b.constant(0.0);

        // Link 1: RotZ(θ1) * TransX(1)
        let r1 = b.rot_z(theta1);
        let t1_rot = b.rot_to_transform(r1);
        let t1_link = b.trans_x(l1);
        let t1 = b.compose(t1_rot, t1_link);

        // Link 2: RotZ(θ2) * TransX(0.8)
        let r2 = b.rot_z(theta2);
        let t2_rot = b.rot_to_transform(r2);
        let t2_link = b.trans_x(l2);
        let t2 = b.compose(t2_rot, t2_link);

        // End effector = T1 * T2
        let t_end = b.compose(t1, t2);

        // Target = (1.2, 0.8, 0)
        let tx = b.constant(1.2);
        let ty = b.constant(0.8);
        let target = b.vec3(tx, ty, zero);
        let pos = b.get_translation(t_end);
        let diff = b.vec3_sub(pos, target);
        let err = b.vec3_dot(diff, diff);
        b.residuals.push(err);

        let graph = b.build();
        let vars = [0.4, 0.3];

        // Just verify analytic matches numeric
        assert_jacobians_close(&graph, &vars, 1e-5);
    }

    /// Test rotation operations: RotCompose, RotInvert, RotLog, RotExp.
    /// Build R = RotX(α) * RotY(β), residual = ||log(R)||².
    /// Verifies rotation-specific derivative rules.
    #[test]
    fn rotation_ops() {
        let mut b = GraphBuilder::new();
        let alpha = b.free_var(0, Some("alpha".into()), 0.0);
        let beta = b.free_var(1, Some("beta".into()), 0.0);

        let rx = b.rot_x(alpha);
        let ry = b.rot_y(beta);
        let r = b.rot_compose(rx, ry);
        let omega = b.rot_log(r);
        let err = b.vec3_dot(omega, omega);
        b.residuals.push(err);

        let graph = b.build();
        let vars = [0.5, 0.3];

        assert_jacobians_close(&graph, &vars, 1e-5);
    }

    /// TranslationError residual: tests the monolithic constraint op.
    #[test]
    fn translation_error_residual() {
        let mut b = GraphBuilder::new();
        let theta = b.free_var(0, Some("theta".into()), 0.0);
        let one = b.constant(1.0);

        let r = b.rot_z(theta);
        let t_rot = b.rot_to_transform(r);
        let t_link = b.trans_x(one);
        let t_end = b.compose(t_rot, t_link);
        let t_target = b.identity_t();
        b.translation_error(t_end, t_target);

        let graph = b.build();
        let vars = [0.7];

        assert_jacobians_close(&graph, &vars, 1e-5);
    }

    /// RotationError residual with RotInvert.
    #[test]
    fn rotation_error_residual() {
        let mut b = GraphBuilder::new();
        let alpha = b.free_var(0, Some("alpha".into()), 0.0);

        let rx = b.rot_x(alpha);
        let t1 = b.rot_to_transform(rx);
        let t2 = b.identity_t();
        b.rotation_error(t1, t2);

        let graph = b.build();
        let vars = [0.6];

        assert_jacobians_close(&graph, &vars, 1e-5);
    }

    /// Full PoseError with both rotation and translation.
    #[test]
    fn pose_error_residual() {
        let mut b = GraphBuilder::new();
        let theta = b.free_var(0, Some("theta".into()), 0.0);
        let d = b.free_var(1, Some("d".into()), 0.0);

        let r = b.rot_z(theta);
        let t_rot = b.rot_to_transform(r);
        let t_link = b.trans_x(d);
        let t1 = b.compose(t_rot, t_link);
        let t2 = b.identity_t();
        b.pose_error(t1, t2);

        let graph = b.build();
        let vars = [0.5, 1.0];

        assert_jacobians_close(&graph, &vars, 1e-5);
    }

    /// Invert operation: T⁻¹.
    #[test]
    fn transform_invert() {
        let mut b = GraphBuilder::new();
        let theta = b.free_var(0, Some("theta".into()), 0.0);
        let d = b.free_var(1, Some("d".into()), 0.0);

        let r = b.rot_z(theta);
        let t_rot = b.rot_to_transform(r);
        let t_link = b.trans_x(d);
        let t1 = b.compose(t_rot, t_link);
        let t1_inv = b.invert(t1);

        // Residual: ||translation(T⁻¹)||²
        let pos = b.get_translation(t1_inv);
        let err = b.vec3_dot(pos, pos);
        b.residuals.push(err);

        let graph = b.build();
        let vars = [0.7, 1.5];

        assert_jacobians_close(&graph, &vars, 1e-5);
    }
}
