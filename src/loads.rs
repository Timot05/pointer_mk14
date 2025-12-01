use std::collections::HashMap;

use crate::dual::{self, Dual};
use crate::rigid_transform::RigidTransform;
use nalgebra::linalg::LU;
use nalgebra::{DMatrix, DVector};

type TransformFn = Box<dyn Fn(&[Dual]) -> RigidTransform + Send + Sync>;

// True means locked, False means free
// TODO: might want axis angle here?
#[derive(Clone, Copy, Debug)]
pub struct TranslationConstraintType {
    pub x_locked: bool,
    pub y_locked: bool,
    pub z_locked: bool,
}

impl TranslationConstraintType {
    pub const fn locked(x: bool, y: bool, z: bool) -> Self {
        Self {
            x_locked: x,
            y_locked: y,
            z_locked: z,
        }
    }

    pub const fn lock_all() -> Self {
        Self::locked(true, true, true)
    }

    pub const fn free() -> Self {
        Self::locked(false, false, false)
    }

    pub fn locked_count(&self) -> usize {
        self.x_locked as usize + self.y_locked as usize + self.z_locked as usize
    }

    pub fn describe(&self) -> String {
        let mut axes = Vec::new();
        if self.x_locked {
            axes.push("x");
        }
        if self.y_locked {
            axes.push("y");
        }
        if self.z_locked {
            axes.push("z");
        }
        if axes.is_empty() {
            "none".to_string()
        } else {
            axes.join("")
        }
    }
}

impl Default for TranslationConstraintType {
    fn default() -> Self {
        Self::lock_all()
    }
}

#[derive(Clone, Copy, Debug)]
pub struct RotationConstraintType {
    pub x_locked: bool,
    pub y_locked: bool,
    pub z_locked: bool,
}

impl RotationConstraintType {
    pub const fn locked(x: bool, y: bool, z: bool) -> Self {
        Self {
            x_locked: x,
            y_locked: y,
            z_locked: z,
        }
    }

    pub const fn lock_all() -> Self {
        Self::locked(true, true, true)
    }

    pub const fn free() -> Self {
        Self::locked(false, false, false)
    }

    pub fn locked_count(&self) -> usize {
        self.x_locked as usize + self.y_locked as usize + self.z_locked as usize
    }

    pub fn describe(&self) -> String {
        let mut axes = Vec::new();
        if self.x_locked {
            axes.push("x");
        }
        if self.y_locked {
            axes.push("y");
        }
        if self.z_locked {
            axes.push("z");
        }
        if axes.is_empty() {
            "none".to_string()
        } else {
            axes.join("")
        }
    }
}

impl Default for RotationConstraintType {
    fn default() -> Self {
        Self::free()
    }
}

struct Origin {
    pos: TransformFn,
}

#[derive(Clone)]
struct Constraint {
    from: String,
    from_offset: RigidTransform,
    to: String,
    to_offset: RigidTransform, // might want to just have a translation here
    translation_constraint_type: TranslationConstraintType,
    rotation_constraint_type: RotationConstraintType,
}

pub struct LoadSystem {
    variable_count: usize,
    origins: HashMap<String, Origin>,
    constraints: Vec<Constraint>,
}

impl LoadSystem {
    pub fn new(variable_count: usize) -> Self {
        Self {
            variable_count,
            origins: HashMap::new(),
            constraints: Vec::new(),
        }
    }

    pub fn add_origin<F>(&mut self, id: &str, pos: F)
    where
        F: Fn(&[Dual]) -> RigidTransform + Send + Sync + 'static,
    {
        self.origins
            .insert(id.to_string(), Origin { pos: Box::new(pos) });
    }

    pub fn add_constraint(
        &mut self,
        from: &str,
        from_offset: RigidTransform,
        to: &str,
        to_offset: RigidTransform,
        translation_constraint_type: TranslationConstraintType,
        rotation_constraint_type: RotationConstraintType,
    ) -> Result<(), String> {
        if !self.origins.contains_key(from) {
            return Err(format!("origin `{from}` is not registered"));
        }
        if !self.origins.contains_key(to) {
            return Err(format!("origin `{to}` is not registered"));
        }
        self.constraints.push(Constraint {
            from: from.to_string(),
            from_offset,
            to: to.to_string(),
            to_offset,
            translation_constraint_type,
            rotation_constraint_type,
        });
        Ok(())
    }

    fn eval_origin(&self, id: &str, q: &[Dual]) -> Result<RigidTransform, String> {
        self.origins
            .get(id)
            .map(|origin| (origin.pos.as_ref())(q))
            .ok_or_else(|| format!("origin `{id}` is not registered"))
    }

    pub fn build_residuals(&self, q: &[Dual]) -> Result<Vec<Dual>, String> {
        let mut residuals = Vec::new();
        let origin = [
            Dual::constant(0.0),
            Dual::constant(0.0),
            Dual::constant(0.0),
        ];
        for constraint in &self.constraints {
            let from_tfm = self.eval_origin(&constraint.from, q)?;
            // adding the offset to the from transform
            let from_tfm = from_tfm.compose(&constraint.from_offset);
            let to_tfm = self.eval_origin(&constraint.to, q)?;
            // adding the offset to the to transform
            let to_tfm = to_tfm.compose(&constraint.to_offset);

            let p_from = from_tfm.apply(&origin);
            let p_to = to_tfm.apply(&origin);

            if constraint.translation_constraint_type.x_locked {
                residuals.push(p_from[0] - p_to[0]);
            }
            if constraint.translation_constraint_type.y_locked {
                residuals.push(p_from[1] - p_to[1]);
            }
            if constraint.translation_constraint_type.z_locked {
                residuals.push(p_from[2] - p_to[2]);
            }

            // To avoid checking rotation if not needed.
            let rotation_locked = constraint.rotation_constraint_type.x_locked
                || constraint.rotation_constraint_type.y_locked
                || constraint.rotation_constraint_type.z_locked;
            if rotation_locked {
                let rel_rotation = to_tfm.rotation.multiply(from_tfm.rotation.conjugate());
                let rot_residual = rel_rotation.log();
                if constraint.rotation_constraint_type.x_locked {
                    residuals.push(rot_residual[0]);
                }
                if constraint.rotation_constraint_type.y_locked {
                    residuals.push(rot_residual[1]);
                }
                if constraint.rotation_constraint_type.z_locked {
                    residuals.push(rot_residual[2]);
                }
            }
        }

        Ok(residuals)
    }

    pub fn jacobian(&self, q: &[Dual]) -> Result<Vec<Vec<f64>>, String> {
        const RESIDUAL_WARN_TOL: f64 = 1e-2;
        let residual_sample = self.build_residuals(q)?;
        let residual_norm = loss_from_residual(&residual_sample).sqrt();
        if residual_norm > RESIDUAL_WARN_TOL {
            eprintln!(
                "LoadSystem warning: residual norm {:.3e} exceeds tolerance {:.3e}",
                residual_norm, RESIDUAL_WARN_TOL
            );
        }

        let residual_fn = |vars: &[Dual]| {
            self.build_residuals(vars)
                .expect("load system contains invalid constraint")
        };
        let jacobian = dual::jacobian(residual_fn, q)?;
        Ok(jacobian)
    }
}

#[derive(Clone, Debug)]
pub struct OriginIndexInfo {
    pub name: String,
    pub component_indices: [Option<usize>; 6],
}

impl OriginIndexInfo {
    pub fn iter_indices(&self) -> impl Iterator<Item = usize> + '_ {
        self.component_indices.iter().filter_map(|&idx| idx)
    }
}

#[derive(Clone, Debug)]
pub struct ConstraintRowInfo {
    pub from: String,
    pub to: String,
    pub translation: TranslationConstraintType,
    pub rotation: RotationConstraintType,
    pub row_range: std::ops::Range<usize>,
}

#[derive(Clone)]
struct TangentOriginSpec {
    base_pose: [f64; 6],
    indices: [Option<usize>; 6],
}

#[derive(Clone)]
enum OriginDefinition {
    Tangent { id: String, spec: TangentOriginSpec },
}

#[derive(Clone)]
struct ConstraintDefinition {
    from: String,
    from_offset: RigidTransform,
    to: String,
    to_offset: RigidTransform,
    translation_constraint_type: TranslationConstraintType,
    rotation_constraint_type: RotationConstraintType,
}

pub struct LoadSystemBuilder {
    origin_defs: Vec<OriginDefinition>,
    constraints: Vec<ConstraintDefinition>,
    next_index: usize,
    origin_indices: HashMap<String, OriginIndexInfo>,
}

impl LoadSystemBuilder {
    pub fn new() -> Self {
        Self {
            origin_defs: Vec::new(),
            constraints: Vec::new(),
            next_index: 0,
            origin_indices: HashMap::new(),
        }
    }

    pub fn add_tangent_origin(
        &mut self,
        id: &str,
        base_pose: [f64; 6],
        variable_mask: [bool; 6],
    ) -> Result<OriginIndexInfo, String> {
        if self.origin_indices.contains_key(id) {
            return Err(format!("origin `{id}` already registered"));
        }

        let mut indices = [None; 6];
        for (comp, uses_variable) in variable_mask.iter().enumerate() {
            if *uses_variable {
                indices[comp] = Some(self.next_index);
                self.next_index += 1;
            }
        }

        let info = OriginIndexInfo {
            name: id.to_string(),
            component_indices: indices,
        };
        self.origin_indices.insert(id.to_string(), info.clone());

        self.origin_defs.push(OriginDefinition::Tangent {
            id: id.to_string(),
            spec: TangentOriginSpec { base_pose, indices },
        });

        Ok(info)
    }

    pub fn add_constraint(
        &mut self,
        from: &str,
        from_offset: RigidTransform,
        to: &str,
        to_offset: RigidTransform,
        translation_constraint_type: TranslationConstraintType,
        rotation_constraint_type: RotationConstraintType,
    ) {
        self.constraints.push(ConstraintDefinition {
            from: from.to_string(),
            from_offset,
            to: to.to_string(),
            to_offset,
            translation_constraint_type,
            rotation_constraint_type,
        });
    }

    pub fn build(self) -> Result<LoadSystemBuildResult, String> {
        let LoadSystemBuilder {
            origin_defs,
            constraints,
            next_index,
            origin_indices,
        } = self;

        let variable_count = next_index;
        let mut system = LoadSystem::new(variable_count);

        for def in &origin_defs {
            match def {
                OriginDefinition::Tangent { id, spec } => {
                    let spec_clone = spec.clone();
                    system.add_origin(id, move |q: &[Dual]| -> RigidTransform {
                        let mut pose = [Dual::constant(0.0); 6];
                        for i in 0..6 {
                            let base = Dual::constant(spec_clone.base_pose[i]);
                            pose[i] = if let Some(idx) = spec_clone.indices[i] {
                                base + q[idx]
                            } else {
                                base
                            };
                        }
                        RigidTransform::from_tangent(&pose)
                    });
                }
            }
        }

        for constraint in &constraints {
            system
                .add_constraint(
                    &constraint.from,
                    constraint.from_offset,
                    &constraint.to,
                    constraint.to_offset,
                    constraint.translation_constraint_type,
                    constraint.rotation_constraint_type,
                )
                .map_err(|e| e.to_string())?;
        }

        let mut row_cursor = 0usize;
        let mut constraint_rows = Vec::new();
        for constraint in &system.constraints {
            let translation_rows = constraint.translation_constraint_type.locked_count();
            let rotation_rows = constraint.rotation_constraint_type.locked_count();
            let rows = translation_rows + rotation_rows;
            constraint_rows.push(ConstraintRowInfo {
                from: constraint.from.clone(),
                to: constraint.to.clone(),
                translation: constraint.translation_constraint_type,
                rotation: constraint.rotation_constraint_type,
                row_range: row_cursor..row_cursor + rows,
            });
            row_cursor += rows;
        }

        Ok(LoadSystemBuildResult {
            system,
            origin_indices,
            constraint_rows,
            variable_count,
        })
    }
}

pub struct LoadSystemBuildResult {
    pub system: LoadSystem,
    pub origin_indices: HashMap<String, OriginIndexInfo>,
    pub constraint_rows: Vec<ConstraintRowInfo>,
    pub variable_count: usize,
}

#[derive(Clone)]
pub struct LoadSolverConfig {
    pub max_steps: usize,
    pub max_retries: usize,
    pub grad_tol: f64,
    pub step_tol: f64,
    pub lam_init: f64,
    pub lam_down: f64,
    pub lam_up: f64,
    pub residual_tol: f64,
}

impl Default for LoadSolverConfig {
    fn default() -> Self {
        Self {
            max_steps: 40,
            max_retries: 6,
            grad_tol: 1e-10,
            step_tol: 1e-8,
            lam_init: 1e-2,
            lam_down: 0.5,
            lam_up: 2.0,
            residual_tol: 1e-6,
        }
    }
}

#[derive(Debug)]
pub struct LoadSolveResult {
    pub values: Vec<f64>,
    pub residual_norm: f64,
    pub jacobian: Vec<Vec<f64>>,
    pub iterations: usize,
    pub converged: bool,
}

pub fn solve_lagrange_multipliers(
    jacobian: &[Vec<f64>],
    generalized_forces: &[f64],
) -> Result<Vec<f64>, String> {
    if jacobian.is_empty() {
        return Ok(Vec::new());
    }
    let rows = jacobian.len();
    let cols = jacobian[0].len();
    if generalized_forces.len() != cols {
        return Err(format!(
            "expected {} generalized forces, got {}",
            cols,
            generalized_forces.len()
        ));
    }

    let mut data = Vec::with_capacity(rows * cols);
    for row in jacobian {
        if row.len() != cols {
            return Err("jacobian rows have inconsistent lengths".to_string());
        }
        data.extend_from_slice(row);
    }

    let j_mat = DMatrix::from_row_slice(rows, cols, &data);
    let jt = j_mat.transpose();
    let lhs = &j_mat * &jt;
    let q_vec = DVector::from_iterator(cols, generalized_forces.iter().copied());
    let rhs = -(&j_mat * &q_vec);

    solve_linear_system(&lhs, &rhs)
        .map(|lambda| lambda.iter().copied().collect())
        .ok_or_else(|| "failed to solve for reaction loads".to_string())
}

fn dualize(values: &[f64]) -> Vec<Dual> {
    values.iter().map(|&v| Dual::constant(v)).collect()
}

fn loss_from_residual(residual: &[Dual]) -> f64 {
    residual
        .iter()
        .map(|d| {
            let value = d.value();
            value * value
        })
        .sum()
}

fn solve_linear_system(matrix: &DMatrix<f64>, rhs: &DVector<f64>) -> Option<DVector<f64>> {
    if matrix.nrows() == 0 || matrix.ncols() == 0 {
        return Some(DVector::from_element(rhs.len(), 0.0));
    }
    LU::new(matrix.clone()).solve(rhs)
}
