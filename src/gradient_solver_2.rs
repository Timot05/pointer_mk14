use crate::dual::{self, Dual};
use crate::model::*;
use crate::quaternion::Quaternion;
use crate::rigid_transform::RigidTransform;
use crate::translation::Translation as DualTranslation;
use nalgebra::linalg::LU;
use nalgebra::{DMatrix, DVector};
use serde::Serialize;
use std::collections::{HashMap, HashSet};

#[derive(Serialize, Clone)]
pub struct OneDofRotOp {
    x: f64,
    y: f64,
    z: f64,
    value_index: Option<usize>,
    const_mag: Option<f64>,
}

#[derive(Serialize, Clone)]
pub struct TwoDofRotOp {
    x: f64,
    y: f64,
    z: f64,
    value_index: Option<(usize, usize)>,
    const_mag: Option<(f64, f64)>,
}

#[derive(Serialize, Clone)]
pub struct ThreeDofRotOp {
    x: f64,
    y: f64,
    z: f64,
    value_index: Option<(usize, usize, usize)>,
    const_mag: Option<(f64, f64, f64)>,
}

#[derive(Serialize, Clone)]
pub struct OneDofTransOp {
    x: f64,
    y: f64,
    z: f64,
    value_index: Option<usize>,
    const_mag: Option<f64>,
}

#[derive(Serialize, Clone)]
pub struct TwoDofTransOp {
    x: f64,
    y: f64,
    z: f64,
    value_index: Option<(usize, usize)>,
    const_mag: Option<(f64, f64)>,
}

#[derive(Serialize, Clone)]
pub struct ThreeDofTransOp {
    x: f64,
    y: f64,
    z: f64,
    value_index: Option<(usize, usize, usize)>,
    const_mag: Option<(f64, f64, f64)>,
}

#[derive(Serialize, Clone)]
pub enum SolveOp {
    OneDofRotOp(OneDofRotOp),
    TwoDofRotOp(TwoDofRotOp),
    ThreeDofRotOp(ThreeDofRotOp),
    OneDofTransOp(OneDofTransOp),
    TwoDofTransOp(TwoDofTransOp),
    ThreeDofTransOp(ThreeDofTransOp),
}

pub struct Operation {
    prev: Option<usize>,
    op: SolveOp,
}

pub struct Node {
    previous: Vec<Operation>,
}

type OperationStore = Vec<Operation>;
type NodeStore = Vec<Node>;


#[derive(Clone, Serialize)]
pub struct ConstrainedSolvePair {
    pub head_chain: Vec<SolveOp>,
    pub other_chain: Vec<SolveOp>,
    pub constraint_type: ConstraintType,
}

#[allow(dead_code)]
#[derive(Serialize)]
pub struct SolverInput {
    pub initial_values: Vec<f64>,
    pub pairs: Vec<ConstrainedSolvePair>,
    pub index_to_value_id: HashMap<usize, ValueId>,
}

#[derive(PartialEq, Copy, Clone)]
pub enum SolverRun {
    Compile,
    Runtime,
}

#[derive(Clone)]
struct SolverState {
    values: Vec<f64>,
    converged_indices: Vec<usize>,
    final_loss: f64,
}

#[derive(Clone)]
pub struct SolverConfig {
    pub max_steps: usize,
    pub max_retries: usize,
    pub grad_tol: f64,
    pub step_tol: f64,
    pub lam_init: f64,
    pub lam_down: f64,
    pub lam_up: f64,
    pub residual_tol: f64,
}

impl Default for SolverConfig {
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

#[allow(dead_code)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum ValueUsage {
    Rotation,
    Translation,
}

#[allow(dead_code)]
fn build_value_usage_map(model: &Model) -> HashMap<ValueId, ValueUsage> {
    let mut usage_map = HashMap::new();
    for operation in model.operations.values() {
        match operation {
            Operation::Translation(translation) => {
                usage_map.insert(translation.mag.clone(), ValueUsage::Translation);
            }
            Operation::Rotation(rotation) => {
                usage_map.insert(rotation.mag.clone(), ValueUsage::Rotation);
            }
        }
    }
    usage_map
}

#[allow(dead_code)]
fn linspace(min: f64, max: f64, steps: usize) -> Vec<f64> {
    if steps == 0 {
        return Vec::new();
    }

    if (max - min).abs() < std::f64::EPSILON {
        return vec![min; steps];
    }

    if steps == 1 {
        return vec![(min + max) / 2.0];
    }

    let step = (max - min) / (steps - 1) as f64;
    (0..steps).map(|idx| min + step * idx as f64).collect()
}

#[allow(dead_code)]
fn cartesian_product(value_sets: &[Vec<f64>]) -> Vec<Vec<f64>> {
    if value_sets.is_empty() {
        return vec![Vec::new()];
    }

    let mut result: Vec<Vec<f64>> = vec![Vec::new()];
    for set in value_sets {
        if set.is_empty() {
            return Vec::new();
        }
        let mut next = Vec::with_capacity(result.len() * set.len());
        for combo in &result {
            for value in set {
                let mut extended = combo.clone();
                extended.push(*value);
                next.push(extended);
            }
        }
        result = next;
    }

    result
}

#[allow(dead_code)]
pub fn generate_starting_positions(
    loop_group: &KinematicLoopGroup,
    model: &Model,
    compiled_model: &CompiledModel,
    max_translation_range: f64,
    value_ids_to_sweep: &[ValueId],
) -> (Vec<usize>, Vec<Vec<f64>>) {
    const SAMPLES_PER_VARIABLE: usize = 10;
    let translation_limit =
        if max_translation_range.is_finite() && max_translation_range.abs() > std::f64::EPSILON {
            max_translation_range.abs()
        } else {
            1.0
        };

    let usage_map = build_value_usage_map(model);

    let target_ids: HashSet<ValueId> = value_ids_to_sweep.iter().cloned().collect();

    let mut group_value_ids: Vec<(usize, ValueId)> = loop_group
        .value_id_to_index
        .iter()
        .map(|(value_id, index)| (*index, value_id.clone()))
        .collect();
    group_value_ids.sort_by_key(|(index, _)| *index);

    let mut sweep_sets = Vec::new();
    let mut free_indices = Vec::new();

    for (index, value_id) in group_value_ids {
        if !target_ids.is_empty() && !target_ids.contains(&value_id) {
            continue;
        }

        if let Some(compiled_value) = compiled_model.compiled_values.get(&value_id) {
            let runtime_value_type = &compiled_value.value.1;
            let usage = usage_map.get(&value_id).copied();
            let default_range = match usage {
                Some(ValueUsage::Rotation) => (-std::f64::consts::PI, std::f64::consts::PI),
                _ => (-translation_limit, translation_limit),
            };

            let (mut min_bound, mut max_bound) = match runtime_value_type {
                RuntimeValueType::Set(_) => continue,
                RuntimeValueType::FreeValue => default_range,
                RuntimeValueType::FreeRange(lower, upper) => (*lower, *upper),
            };

            match usage {
                Some(ValueUsage::Rotation) => {
                    let pi = std::f64::consts::PI;
                    min_bound = min_bound.max(-pi);
                    max_bound = max_bound.min(pi);
                }
                _ => {
                    min_bound = min_bound.max(-translation_limit);
                    max_bound = max_bound.min(translation_limit);
                }
            }

            if max_bound < min_bound {
                std::mem::swap(&mut min_bound, &mut max_bound);
            }

            sweep_sets.push(linspace(min_bound, max_bound, SAMPLES_PER_VARIABLE));
            free_indices.push(index);
        }
    }

    (free_indices, cartesian_product(&sweep_sets))
}


pub fn build_pairs_from_loop_group(
    loop_group: &KinematicLoopGroup,
    model: &Model,
    solver_run: SolverRun,
    compiled_model: Option<&CompiledModel>,
) -> Result<
    (
        Vec<f64>, // initial values
        Vec<ConstrainedSolvePair>,
        HashMap<usize, ValueId>, // index to value_id mapping
    ),
    String,
> {
    enum ValueType {
        Const(f64),
        Range,
        Unknown,
    }
    fn get_value_type_from_physical_value_id(
        value_id: &ValueId,
        model: &Model,
    ) -> Result<ValueType, String> {
        match model.physical_values.get(value_id) {
            Some(value) => match value.value.0 {
                PreCompilationValueType::Set(value) => Ok(ValueType::Const(value)),
                PreCompilationValueType::UnknownRange(_, _) => Ok(ValueType::Range),
                PreCompilationValueType::UnknownValue => Ok(ValueType::Unknown),
                PreCompilationValueType::FreeRange(_, _) => Ok(ValueType::Range),
                PreCompilationValueType::FreeValue => Ok(ValueType::Unknown),
            },
            None => Err(format!(
                "Value ID {} not found in physical values",
                value_id
            )),
        }
    }

    fn get_value_type_from_compiled_value_id(
        value_id: &ValueId,
        compiled_model: &CompiledModel,
    ) -> Result<ValueType, String> {
        match compiled_model.compiled_values.get(value_id) {
            Some(value) => match value.value.1 {
                RuntimeValueType::Set(value) => Ok(ValueType::Const(value)),
                RuntimeValueType::FreeRange(_, _) => Ok(ValueType::Range),
                RuntimeValueType::FreeValue => Ok(ValueType::Unknown),
            },
            None => Err(format!(
                "Value ID {} not found in compiled values",
                value_id
            )),
        }
    }

    // Track value_id -> index mapping to reuse indices for the same variable
    let mut value_id_to_index: HashMap<ValueId, usize> = HashMap::new();
    let mut next_index = 0;

    fn get_op_from_operation_id(
        operation_id: &OperationId,
        model: &Model,
        value_id_to_index: &mut HashMap<ValueId, usize>,
        next_index: &mut usize,
        solver_run: SolverRun,
        compiled_model: Option<&CompiledModel>,
    ) -> Result<(SolveOp, Option<ValueId>), String> {
        match model.operations.get(operation_id) {
            Some(operation) => {
                match operation {
                    Operation::Translation(translation) => {
                        let value_type = if solver_run == SolverRun::Compile {
                            get_value_type_from_physical_value_id(&translation.mag, model)?
                        } else {
                            match compiled_model {
                                Some(compiled_model) => get_value_type_from_compiled_value_id(
                                    &translation.mag,
                                    compiled_model,
                                )?,
                                None => return Err(format!("Compiled model not provided")),
                            }
                        };
                        let (value_index, const_mag, value_id) = match value_type {
                            ValueType::Const(v) => (None, Some(v), None),
                            ValueType::Range | ValueType::Unknown => {
                                // Check if this value_id already has an index
                                let index = value_id_to_index
                                    .entry(translation.mag.clone())
                                    .or_insert_with(|| {
                                        let idx = *next_index;
                                        *next_index += 1;
                                        idx
                                    });
                                (Some(*index), None, Some(translation.mag.clone()))
                            }
                        };
                        Ok((
                            SolveOp::TransOp(TransOp {
                                x: translation.x,
                                y: translation.y,
                                z: translation.z,
                                value_index,
                                const_mag,
                            }),
                            value_id,
                        ))
                    }
                    Operation::Rotation(rotation) => {
                        let value_type = if solver_run == SolverRun::Compile {
                            get_value_type_from_physical_value_id(&rotation.mag, model)?
                        } else {
                            match compiled_model {
                                Some(compiled_model) => get_value_type_from_compiled_value_id(
                                    &rotation.mag,
                                    compiled_model,
                                )?,
                                None => return Err(format!("Compiled model not provided")),
                            }
                        };
                        let (value_index, const_mag, value_id) = match value_type {
                            ValueType::Const(v) => (None, Some(v), None),
                            ValueType::Range | ValueType::Unknown => {
                                // Check if this value_id already has an index
                                let index = value_id_to_index
                                    .entry(rotation.mag.clone())
                                    .or_insert_with(|| {
                                        let idx = *next_index;
                                        *next_index += 1;
                                        idx
                                    });
                                (Some(*index), None, Some(rotation.mag.clone()))
                            }
                        };
                        Ok((
                            SolveOp::RotOp(RotOp {
                                x: rotation.x,
                                y: rotation.y,
                                z: rotation.z,
                                value_index,
                                const_mag,
                            }),
                            value_id,
                        ))
                    }
                }
            }
            None => Err(format!(
                "Operation ID {} not found in operations",
                operation_id
            )),
        }
    }

    fn build_chain_from_positions(
        predecessor_list: &[PositionId],
        model: &Model,
        value_id_to_index: &mut HashMap<ValueId, usize>,
        next_index: &mut usize,
        solver_run: SolverRun,
        compiled_model: Option<&CompiledModel>,
    ) -> Result<Vec<SolveOp>, String> {
        let mut solve_ops = Vec::new();

        for pos_id in predecessor_list {
            if let Some(pos) = model.positions.get(pos_id) {
                for op_id in &pos.current {
                    let (solve_op, _value_id) = get_op_from_operation_id(
                        op_id,
                        model,
                        value_id_to_index,
                        next_index,
                        solver_run,
                        compiled_model,
                    )?;
                    solve_ops.push(solve_op);
                }
            }
        }

        Ok(solve_ops)
    }

    let mut pairs = Vec::new();

    for loop_ in &loop_group.loops {
        let head_chain = build_chain_from_positions(
            &loop_.head_predecessor,
            model,
            &mut value_id_to_index,
            &mut next_index,
            solver_run,
            compiled_model,
        )?;
        let other_chain = build_chain_from_positions(
            &loop_.other_predecessor,
            model,
            &mut value_id_to_index,
            &mut next_index,
            solver_run,
            compiled_model,
        )?;
        pairs.push(ConstrainedSolvePair {
            head_chain,
            other_chain,
            constraint_type: loop_.constraint_type,
        });
    }

    // Build reverse mapping: index -> value_id
    let mut index_to_value_id = HashMap::new();
    for (value_id, &index) in &value_id_to_index {
        index_to_value_id.insert(index, value_id.clone());
    }

    let initial_values = vec![0.0; next_index];
    Ok((initial_values, pairs, index_to_value_id))
}

// ================================ RUST NATIVE SOLVER ================================

/// Normalize a 3D vector (x, y, z). Returns the normalized vector.
/// If the vector is zero or near-zero, returns a default unit vector [1, 0, 0].
fn normalize_vector(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let norm_sq = x * x + y * y + z * z;
    if norm_sq < 1e-10 {
        // Zero or near-zero vector, return default direction
        (1.0, 0.0, 0.0)
    } else {
        let norm = norm_sq.sqrt();
        (x / norm, y / norm, z / norm)
    }
}

fn magnitude_from_op(value_index: Option<usize>, const_mag: Option<f64>, x: &[Dual]) -> Dual {
    if let Some(idx) = value_index {
        if idx >= x.len() {
            panic!(
                "Value index {idx} out of bounds for input of length {}",
                x.len()
            );
        }
        x[idx]
    } else if let Some(mag) = const_mag {
        Dual::constant(mag)
    } else {
        Dual::constant(0.0)
    }
}

fn eval_op(op: &SolveOp, x: &[Dual]) -> RigidTransform {
    match op {
        SolveOp::RotOp(rot) => {
            let mag = magnitude_from_op(rot.value_index, rot.const_mag, x);
            let (nx, ny, nz) = normalize_vector(rot.x, rot.y, rot.z);
            let tangent = [
                Dual::constant(nx) * mag,
                Dual::constant(ny) * mag,
                Dual::constant(nz) * mag,
            ];
            let rotation = Quaternion::exp(&tangent);
            RigidTransform::from_rotation(rotation)
        }
        SolveOp::TransOp(trans) => {
            let mag = magnitude_from_op(trans.value_index, trans.const_mag, x);
            let (nx, ny, nz) = normalize_vector(trans.x, trans.y, trans.z);
            let direction = [
                Dual::constant(nx) * mag,
                Dual::constant(ny) * mag,
                Dual::constant(nz) * mag,
            ];
            let translation = DualTranslation::make(direction[0], direction[1], direction[2]);
            RigidTransform::from_translation(translation)
        }
    }
}

fn eval_chain_transform(x: &[Dual], chain: &[SolveOp]) -> RigidTransform {
    chain.iter().fold(RigidTransform::identity(), |acc, op| {
        let delta = eval_op(op, x);
        // TODO: will have to check why I had to change this.
        acc.compose(&delta)
        // delta.compose(&acc)
    })
}

fn residual_for_pair(pair: &ConstrainedSolvePair, x: &[Dual]) -> Vec<Dual> {
    let t1 = eval_chain_transform(x, &pair.head_chain);
    let t2 = eval_chain_transform(x, &pair.other_chain);

    let origin = [
        Dual::constant(0.0),
        Dual::constant(0.0),
        Dual::constant(0.0),
    ];
    let p1 = t1.apply(&origin);
    let p2 = t2.apply(&origin);

    let mut residuals = vec![p1[0] - p2[0], p1[1] - p2[1], p1[2] - p2[2]];

    // FIXME: changed this but not sure it's correct. Might want to check previous commit if this is wrong.
    if pair.constraint_type == ConstraintType::Tangent {
        let rel_rotation = t2.rotation.multiply(t1.rotation.conjugate());
        let rot_delta = rel_rotation.log();
        residuals.extend_from_slice(&rot_delta);
    }

    residuals
}

fn evaluate_residuals(pairs: &[ConstrainedSolvePair], x: &[Dual]) -> Vec<Dual> {
    let mut residuals = Vec::new();
    for pair in pairs {
        residuals.extend(residual_for_pair(pair, x));
    }
    residuals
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

fn wrap_angle(value: f64) -> f64 {
    let two_pi = std::f64::consts::TAU;
    let pi = std::f64::consts::PI;
    let wrapped = value + pi - two_pi * ((value + pi) / two_pi).floor();
    wrapped - pi
}

fn dualize(values: &[f64]) -> Vec<Dual> {
    values.iter().map(|&v| Dual::constant(v)).collect()
}

fn solve_linear_system(matrix: &DMatrix<f64>, rhs: &DVector<f64>) -> Option<DVector<f64>> {
    if matrix.nrows() == 0 || matrix.ncols() == 0 {
        return Some(DVector::from_element(rhs.len(), 0.0));
    }

    LU::new(matrix.clone()).solve(rhs)
}

fn gauss_newton_solve(
    pairs: &[ConstrainedSolvePair],
    initial_values: &[f64],
    solve_mask: &[bool],
    config: &SolverConfig,
) -> Result<SolverState, String> {
    if initial_values.len() != solve_mask.len() {
        return Err("solve mask length does not match variable count".to_string());
    }

    if initial_values.is_empty() {
        return Ok(SolverState {
            values: Vec::new(),
            converged_indices: Vec::new(),
            final_loss: 0.0,
        });
    }

    let residual_fn = |inputs: &[Dual]| evaluate_residuals(pairs, inputs);
    let mut x = initial_values.to_vec();
    let mut lam = config.lam_init;
    let mut steps = 0usize;

    let mut converged_flags = vec![false; x.len()];
    let mut best_loss = f64::MAX;
    let mut solver_converged = false;

    while steps < config.max_steps {
        let inputs = dualize(&x);
        let residual = residual_fn(&inputs);

        if residual.is_empty() {
            solver_converged = true;
            break;
        }

        let jacobian = dual::jacobian(&residual_fn, &inputs);
        let m = residual.len();
        let n = x.len();

        let mut masked_data = Vec::with_capacity(m * n);
        for row in jacobian {
            for (col_idx, value) in row.into_iter().enumerate() {
                if solve_mask[col_idx] {
                    masked_data.push(value);
                } else {
                    masked_data.push(0.0);
                }
            }
        }

        let j_mat = DMatrix::from_row_slice(m, n, &masked_data);
        let r_vec = DVector::from_iterator(m, residual.iter().map(|d| d.value()));
        let jt = j_mat.transpose();
        let jtj = &jt * &j_mat;
        let jtr = &jt * &r_vec;
        let grad_norm = jtr.norm();

        if grad_norm < config.grad_tol {
            solver_converged = true;
            break;
        }

        let mut lam_try = lam;
        let mut step_taken = false;
        let mut step_converged = false;

        for _ in 0..config.max_retries {
            let mut h = jtj.clone();
            h += DMatrix::identity(n, n) * lam_try;

            if let Some(delta) = solve_linear_system(&h, &jtr) {
                let mut x_trial = x.clone();
                for i in 0..n {
                    if solve_mask[i] {
                        x_trial[i] = wrap_angle(x[i] - delta[i]);
                    }
                }

                let residual_trial = {
                    let inputs_trial = dualize(&x_trial);
                    residual_fn(&inputs_trial)
                };
                let loss_trial = loss_from_residual(&residual_trial);

                if loss_trial.is_finite() && loss_trial < best_loss {
                    x = x_trial;
                    best_loss = loss_trial;
                    lam = lam_try * config.lam_down;
                    step_taken = true;
                    step_converged = delta.norm() < config.step_tol;
                    if step_converged {
                        solver_converged = true;
                        for (i, &mask) in solve_mask.iter().enumerate() {
                            if mask {
                                converged_flags[i] = true;
                            }
                        }
                    }
                    break;
                }
            }

            lam_try *= config.lam_up;
        }

        if !step_taken {
            break;
        }

        if step_converged {
            break;
        }

        steps += 1;
    }

    if solver_converged {
        for (i, &mask) in solve_mask.iter().enumerate() {
            if mask {
                converged_flags[i] = true;
            }
        }
    }

    let converged_indices = converged_flags
        .iter()
        .enumerate()
        .filter_map(|(idx, &flag)| if flag { Some(idx) } else { None })
        .collect();

    let final_loss = {
        let inputs = dualize(&x);
        let residual = residual_fn(&inputs);
        loss_from_residual(&residual)
    };

    Ok(SolverState {
        values: x,
        converged_indices,
        final_loss,
    })
}

pub fn solve_loop_group_native(
    solve_input: (Vec<f64>, Vec<ConstrainedSolvePair>), // (initial_values, constrained_pairs)
    solve_mask: Option<Vec<bool>>,
) -> Result<ExternalValueStore, String> {
    let (initial_values, constrained_pairs) = solve_input;
    let variable_count = initial_values.len();
    let mask = solve_mask.unwrap_or_else(|| vec![true; variable_count]);
    if mask.len() != variable_count {
        return Err("solve mask length does not match variable count".to_string());
    }
    let config = SolverConfig::default();
    let state = gauss_newton_solve(&constrained_pairs, &initial_values, &mask, &config)?;
    let residual_ok = state.final_loss <= config.residual_tol;

    let mut results = ExternalValueStore::new();
    for (idx, value) in state.values.iter().enumerate() {
        let solved_type = if !mask[idx] {
            SolvedValueType::ResolvedValue(*value)
        } else if residual_ok && state.converged_indices.contains(&idx) {
            SolvedValueType::ResolvedValue(*value)
        } else {
            SolvedValueType::EstimatedValue(*value)
        };
        results.insert(idx.to_string(), solved_type);
    }

    Ok(results)
}

pub fn is_near_singularity(
    op_chain: Vec<SolveOp>,
    x: Vec<f64>,
    singularity_mask: Vec<bool>, // which columns we actually care about
) -> Result<bool, String> {
    if x.len() != singularity_mask.len() {
        return Err("x length does not match singularity_mask length".to_string());
    }

    // Create a residual function that extracts the transform log components
    let residual_fn = |inputs: &[Dual]| -> Vec<Dual> {
        let tfm = eval_chain_transform(inputs, &op_chain);
        let log = tfm.log();
        log.to_vec()
    };

    let inputs = dualize(&x);
    let jacobian = dual::jacobian(&residual_fn, &inputs);

    // Prune columns from jacobian based on singularity_mask
    // jacobian is Vec<Vec<f64>> where jacobian[i][j] is derivative of residual i w.r.t. variable j
    let pruned_jacobian: Vec<Vec<f64>> = jacobian
        .into_iter()
        .map(|row| {
            row.into_iter()
                .zip(&singularity_mask)
                .filter_map(|(val, keep)| keep.then_some(val))
                .collect()
        })
        .collect();

    // Check if pruned matrix is empty
    // If no columns (all variables masked), consider it rank deficient
    if pruned_jacobian.is_empty() || pruned_jacobian[0].is_empty() {
        return Ok(true); // No variables to solve = rank deficient
    }

    let nrows = pruned_jacobian.len();
    let ncols = pruned_jacobian[0].len();

    // Convert to nalgebra DMatrix
    let mut matrix_data = Vec::with_capacity(nrows * ncols);
    for row in &pruned_jacobian {
        matrix_data.extend_from_slice(row);
    }
    let matrix = DMatrix::from_row_slice(nrows, ncols, &matrix_data);

    // Compute rank using nalgebra's rank method (uses SVD internally)
    // The rank method uses a tolerance for numerical stability
    let rank = matrix.rank(1e-10);

    // Matrix is rank deficient if rank < number of columns
    let is_rank_deficient = rank < ncols;

    Ok(is_rank_deficient)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn trans_x(mag: f64) -> SolveOp {
        SolveOp::TransOp(TransOp {
            x: 1.0,
            y: 0.0,
            z: 0.0,
            value_index: None,
            const_mag: Some(mag),
        })
    }

    fn rot_z(angle: f64) -> SolveOp {
        SolveOp::RotOp(RotOp {
            x: 0.0,
            y: 0.0,
            z: 1.0,
            value_index: None,
            const_mag: Some(angle),
        })
    }

    fn trans_x_var(value_index: usize) -> SolveOp {
        SolveOp::TransOp(TransOp {
            x: 1.0,
            y: 0.0,
            z: 0.0,
            value_index: Some(value_index),
            const_mag: None,
        })
    }

    fn rot_x_var(value_index: usize) -> SolveOp {
        SolveOp::RotOp(RotOp {
            x: 1.0,
            y: 0.0,
            z: 0.0,
            value_index: Some(value_index),
            const_mag: None,
        })
    }

    fn rot_y_var(value_index: usize) -> SolveOp {
        SolveOp::RotOp(RotOp {
            x: 0.0,
            y: 1.0,
            z: 0.0,
            value_index: Some(value_index),
            const_mag: None,
        })
    }

    fn rot_z_var(value_index: usize) -> SolveOp {
        SolveOp::RotOp(RotOp {
            x: 0.0,
            y: 0.0,
            z: 1.0,
            value_index: Some(value_index),
            const_mag: None,
        })
    }
    #[test]
    fn translation_rotation_translation_results_in_expected_offset() {
        let chain = vec![trans_x(1.0), rot_z(FRAC_PI_2), trans_x(2.0)];
        let transform = eval_chain_transform(&[], &chain);
        let x = transform.translation.x.value();
        let y = transform.translation.y.value();
        assert!(
            (x - 1.0).abs() < 1e-6,
            "expected x=1.0 after composition, got {x}"
        );
        assert!(
            (y - 2.0).abs() < 1e-6,
            "expected y=1.0 after composition, got {y}"
        );
    }

    #[test]
    fn is_near_singularity_detects_rank_deficiency() {
        // Create a chain with one variable: translation in x
        // When we mask out that variable, the jacobian should be rank deficient
        let chain = vec![trans_x_var(0)];
        let x = vec![1.0]; // single variable
        let singularity_mask = vec![false]; // mask out the variable

        let result = is_near_singularity(chain.clone(), x.clone(), singularity_mask).unwrap();
        assert!(
            result,
            "Expected rank deficiency when variable is masked out"
        );

        // When variable is included, should not be rank deficient
        let singularity_mask = vec![true];
        let result = is_near_singularity(chain, x, singularity_mask).unwrap();
        assert!(!result, "Expected full rank when variable is included");
    }

    #[test]
    fn is_near_singularity_with_multiple_variables() {
        // Create a chain with two variables: translation in x and rotation around z
        // When both are included, should be full rank
        // When one is masked, might still be full rank depending on the jacobian structure
        let chain = vec![trans_x_var(0), rot_z_var(1)];
        let x = vec![1.0, FRAC_PI_2];
        let singularity_mask = vec![true, true];

        let result = is_near_singularity(chain.clone(), x.clone(), singularity_mask).unwrap();
        // With both variables, should have full rank (rank should be >= 1, likely 2)
        // Since we have 6 outputs (from transform log) and 2 inputs, rank should be 2
        assert!(!result, "Expected full rank with both variables included");

        // When both are masked out, should be rank deficient
        let singularity_mask = vec![false, false];
        let result = is_near_singularity(chain, x, singularity_mask).unwrap();
        assert!(
            result,
            "Expected rank deficiency when all variables are masked out"
        );
    }

    #[test]
    fn single() {
        let chain = vec![rot_x_var(0), trans_x_var(1), rot_x_var(2), trans_x_var(3)];
        let x = vec![0.0, 1.0, 0.0, 1.0];
        let singularity_mask = vec![true, false, true, false];
        let result = is_near_singularity(chain, x, singularity_mask).unwrap();
        assert!(
            result,
            "Expected rank deficiency since two axis are aligned"
        );
    }
}
