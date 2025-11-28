use crate::dual::{self, Dual};
use crate::quaternion::Quaternion;
use crate::rigid_transform::{RigidTransform, mean_rigid_transform, error_between};
use crate::translation::Translation as DualTranslation;
use nalgebra::linalg::LU;
use nalgebra::{DMatrix, DVector};
use serde::Serialize;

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

#[derive(Clone)]
pub struct OperationChain {
    prev: usize, // nodeID
    op: Vec<SolveOp>,
}

#[derive(Clone)]
pub struct Node {
    current_pos: RigidTransform,
    previous: Vec<OperationChain>,
}

type NodeStore = Vec<Node>;

fn get_value(idx: Option<usize>, const_val: Option<f64>, x: &[Dual]) -> Dual {
    idx.map(|i| x[i]).or_else(|| const_val.map(Dual::constant)).unwrap_or(Dual::constant(0.0))
}

fn get_values_2(idx: Option<(usize, usize)>, const_val: Option<(f64, f64)>, x: &[Dual]) -> (Dual, Dual) {
    idx.map(|(i, j)| (x[i], x[j]))
        .or_else(|| const_val.map(|(a, b)| (Dual::constant(a), Dual::constant(b))))
        .unwrap_or((Dual::constant(0.0), Dual::constant(0.0)))
}

fn get_values_3(idx: Option<(usize, usize, usize)>, const_val: Option<(f64, f64, f64)>, x: &[Dual]) -> (Dual, Dual, Dual) {
    idx.map(|(i, j, k)| (x[i], x[j], x[k]))
        .or_else(|| const_val.map(|(a, b, c)| (Dual::constant(a), Dual::constant(b), Dual::constant(c))))
        .unwrap_or((Dual::constant(0.0), Dual::constant(0.0), Dual::constant(0.0)))
}

fn normalize(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let n = (x * x + y * y + z * z).sqrt();
    if n < 1e-10 { (1.0, 0.0, 0.0) } else { (x / n, y / n, z / n) }
}

fn eval_op(op: &SolveOp, x: &[Dual]) -> RigidTransform {
    match op {
        SolveOp::OneDofRotOp(r) => {
            let mag = get_value(r.value_index, r.const_mag, x);
            let (nx, ny, nz) = normalize(r.x, r.y, r.z);
            RigidTransform::from_rotation(Quaternion::exp(&[
                Dual::constant(nx) * mag, Dual::constant(ny) * mag, Dual::constant(nz) * mag
            ]))
        }
        SolveOp::TwoDofRotOp(r) => {
            let (v1, v2) = get_values_2(r.value_index, r.const_mag, x);
            RigidTransform::from_rotation(Quaternion::exp(&[v1, v2, Dual::constant(0.0)]))
        }
        SolveOp::ThreeDofRotOp(r) => {
            let (v1, v2, v3) = get_values_3(r.value_index, r.const_mag, x);
            RigidTransform::from_rotation(Quaternion::exp(&[v1, v2, v3]))
        }
        SolveOp::OneDofTransOp(t) => {
            let mag = get_value(t.value_index, t.const_mag, x);
            let (nx, ny, nz) = normalize(t.x, t.y, t.z);
            RigidTransform::from_translation(DualTranslation::new(
                Dual::constant(nx) * mag, Dual::constant(ny) * mag, Dual::constant(nz) * mag
            ))
        }
        SolveOp::TwoDofTransOp(t) => {
            let (v1, v2) = get_values_2(t.value_index, t.const_mag, x);
            RigidTransform::from_translation(DualTranslation::new(v1, v2, Dual::constant(0.0)))
        }
        SolveOp::ThreeDofTransOp(t) => {
            let (v1, v2, v3) = get_values_3(t.value_index, t.const_mag, x);
            RigidTransform::from_translation(DualTranslation::new(v1, v2, v3))
        }
    }
}

fn forward_pass(chain: &OperationChain, node_store: &NodeStore, x: &[Dual]) -> RigidTransform {
    chain.op.iter().fold(node_store[chain.prev].current_pos, |acc, op| {
        acc.compose(&eval_op(op, x))
    })
}

fn make_residual_fn(node_store: &NodeStore) -> impl Fn(&[Dual]) -> Vec<Dual> + '_ {
    let node_store = node_store.clone();
    move |x: &[Dual]| -> Vec<Dual> {
        node_store.iter()
            .flat_map(|node| {
                let transforms: Vec<RigidTransform> = node.previous.iter()
                    .map(|chain| forward_pass(chain, &node_store, x))
                    .collect();
                if transforms.is_empty() {
                    return vec![];
                }
                let mean_transform = mean_rigid_transform(&transforms);
                transforms.into_iter()
                    .flat_map(|transform| error_between(&transform, &mean_transform))
                    .collect::<Vec<Dual>>()
            })
            .collect()
    }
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

#[derive(Clone)]
pub struct SolverState {
    pub values: Vec<f64>,
    pub converged_indices: Vec<usize>,
    pub final_loss: f64,
}

fn dualize(values: &[f64]) -> Vec<Dual> {
    values.iter().map(|&v| Dual::constant(v)).collect()
}

fn loss_from_residual(residual: &[Dual]) -> f64 {
    residual.iter().map(|d| d.value() * d.value()).sum()
}

fn wrap_angle(value: f64) -> f64 {
    let two_pi = std::f64::consts::TAU;
    let pi = std::f64::consts::PI;
    let wrapped = value + pi - two_pi * ((value + pi) / two_pi).floor();
    wrapped - pi
}

fn solve_linear_system(matrix: &DMatrix<f64>, rhs: &DVector<f64>) -> Option<DVector<f64>> {
    if matrix.nrows() == 0 || matrix.ncols() == 0 {
        return Some(DVector::from_element(rhs.len(), 0.0));
    }
    LU::new(matrix.clone()).solve(rhs)
}

pub fn gauss_newton_solve(
    node_store: &NodeStore,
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

    let residual_fn = make_residual_fn(node_store);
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_simple_two_branch_solve() {
        // Create a simple model:
        // - Node 0: origin (identity transform)
        // - Node 1: target point
        //   - Chain 1: fixed translation (1.0, 0.0, 0.0) from node 0
        //   - Chain 2: variable translation (x, 0.0, 0.0) from node 0
        // Goal: find x such that both chains reach the same point

        let mut node_store = NodeStore::new();

        // Node 0: origin
        node_store.push(Node {
            current_pos: RigidTransform::identity(),
            previous: vec![],
        });

        // Node 1: target (will be solved)
        let fixed_chain = OperationChain {
            prev: 0,
            op: vec![SolveOp::OneDofTransOp(OneDofTransOp {
                x: 1.0,
                y: 0.0,
                z: 0.0,
                value_index: None,
                const_mag: Some(1.0), // Fixed translation of 1.0 in x
            })],
        };

        let variable_chain = OperationChain {
            prev: 0,
            op: vec![SolveOp::OneDofTransOp(OneDofTransOp {
                x: 1.0,
                y: 0.0,
                z: 0.0,
                value_index: Some(0), // Variable at index 0
                const_mag: None,
            })],
        };

        node_store.push(Node {
            current_pos: RigidTransform::identity(), // Initial guess
            previous: vec![fixed_chain, variable_chain],
        });

        // Initial value: start at 0.0
        let initial_values = vec![0.0];
        let solve_mask = vec![true]; // Solve the variable
        let config = SolverConfig::default();

        let result = gauss_newton_solve(&node_store, &initial_values, &solve_mask, &config);

        match result {
            Ok(state) => {
                println!("Solver converged!");
                println!("Solution: x = {}", state.values[0]);
                println!("Final loss: {}", state.final_loss);
                println!("Converged indices: {:?}", state.converged_indices);

                // Verify: the variable should be close to 1.0 (matching the fixed translation)
                let expected = 1.0;
                let tolerance = 1e-5;
                assert!(
                    (state.values[0] - expected).abs() < tolerance,
                    "Expected x ≈ {}, got {}",
                    expected,
                    state.values[0]
                );

                // Verify final loss is small
                assert!(
                    state.final_loss < config.residual_tol,
                    "Final loss {} should be < {}",
                    state.final_loss,
                    config.residual_tol
                );
            }
            Err(e) => {
                panic!("Solver failed: {}", e);
            }
        }
    }

    #[test]
    fn test_two_branch_with_rotation() {
        // More complex: two branches with rotation
        // - Chain 1: fixed translation (1.0, 0.0, 0.0)
        // - Chain 2: rotation by variable angle, then translation (1.0, 0.0, 0.0)
        // Goal: find rotation angle that makes both reach the same point

        let mut node_store = NodeStore::new();

        // Node 0: origin
        node_store.push(Node {
            current_pos: RigidTransform::identity(),
            previous: vec![],
        });

        // Node 1: target
        let fixed_chain = OperationChain {
            prev: 0,
            op: vec![SolveOp::OneDofTransOp(OneDofTransOp {
                x: 1.0,
                y: 0.0,
                z: 0.0,
                value_index: None,
                const_mag: Some(1.0),
            })],
        };

        let variable_chain = OperationChain {
            prev: 0,
            op: vec![
                SolveOp::OneDofRotOp(OneDofRotOp {
                    x: 0.0,
                    y: 0.0,
                    z: 1.0, // Rotate around z-axis
                    value_index: Some(0), // Variable rotation angle
                    const_mag: None,
                }),
                SolveOp::OneDofTransOp(OneDofTransOp {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                    value_index: None,
                    const_mag: Some(1.0), // Fixed translation
                }),
            ],
        };

        node_store.push(Node {
            current_pos: RigidTransform::identity(),
            previous: vec![fixed_chain, variable_chain],
        });

        // Initial value: start at 0.0 (no rotation)
        let initial_values = vec![1.0];
        let solve_mask = vec![true];
        let config = SolverConfig::default();

        let result = gauss_newton_solve(&node_store, &initial_values, &solve_mask, &config);

        match result {
            Ok(state) => {
                println!("Rotation solver converged!");
                println!("Solution: angle = {} radians", state.values[0]);
                println!("Final loss: {}", state.final_loss);

                // For this case, angle should be 0 (or 2π) to match the fixed translation
                let angle = state.values[0];
                let wrapped = wrap_angle(angle);
                assert!(
                    wrapped.abs() < 0.1,
                    "Expected angle ≈ 0, got {} (wrapped: {})",
                    angle,
                    wrapped
                );
            }
            Err(e) => {
                panic!("Solver failed: {}", e);
            }
        }
    }
} 