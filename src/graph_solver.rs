//! Levenberg-Marquardt solver for the computation graph.
//!
//! Minimizes ½‖r(x)‖² where r is the vector of residual values from the graph
//! and x is the vector of free variables.
//!
//! **Important**: residuals in the graph should be raw scalar components,
//! not squared norms. For example, to constrain two transforms to have the
//! same position, add three residuals `(t1-t2).x`, `(t1-t2).y`, `(t1-t2).z`
//! rather than one `‖t1-t2‖²`.

use crate::graph::Graph;
use nalgebra as na;

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

pub struct SolverConfig {
    /// Maximum number of outer iterations.
    pub max_iterations: usize,

    /// Convergence threshold on ‖r‖ (residual norm).
    pub residual_tol: f64,

    /// Convergence threshold on ‖Jᵀr‖ (gradient norm).
    pub gradient_tol: f64,

    /// Convergence threshold on ‖δx‖ (step size).
    pub step_tol: f64,

    /// Initial damping parameter λ.
    pub lambda_init: f64,

    /// Factor to increase λ on rejected steps.
    pub lambda_up: f64,

    /// Factor to decrease λ on accepted steps.
    pub lambda_down: f64,
}

impl Default for SolverConfig {
    fn default() -> Self {
        Self {
            max_iterations: 100,
            residual_tol: 1e-10,
            gradient_tol: 1e-10,
            step_tol: 1e-12,
            lambda_init: 1e-3,
            lambda_up: 10.0,
            lambda_down: 0.1,
        }
    }
}

// ---------------------------------------------------------------------------
// Result
// ---------------------------------------------------------------------------

pub struct SolverResult {
    /// Solved variable values.
    pub variables: Vec<f64>,

    /// Final ‖r‖.
    pub residual_norm: f64,

    /// Number of iterations performed.
    pub iterations: usize,

    /// Whether the solver converged.
    pub converged: bool,
}

// ---------------------------------------------------------------------------
// Solver
// ---------------------------------------------------------------------------

/// Solve the graph using Levenberg-Marquardt.
///
/// `initial_vars` must have one entry per free variable in the graph
/// (indexed by `Var { id, .. }`).
pub fn solve(graph: &Graph, initial_vars: &[f64], config: &SolverConfig) -> SolverResult {
    let n = graph.all_vars().len();
    let all_res = graph.all_residuals();
    let m = all_res.len();
    let n_hard = graph.n_hard_residuals();
    assert_eq!(initial_vars.len(), n, "initial_vars length must match all_vars count");

    let mut x = na::DVector::from_column_slice(initial_vars);
    let mut lambda = config.lambda_init;

    for iter in 0..config.max_iterations {
        let vars = x.as_slice();
        let values = graph.eval(vars);

        // Full residual vector (hard + soft)
        let r = na::DVector::from_iterator(
            m,
            all_res.iter().map(|&id| values[id.0].as_scalar()),
        );
        let cost = r.dot(&r);
        let r_hard_norm = r.rows(0, n_hard).norm();

        // Check residual convergence (hard only — skip when there are none)
        if n_hard > 0 && r_hard_norm < config.residual_tol {
            return SolverResult {
                variables: x.as_slice().to_vec(),
                residual_norm: r_hard_norm,
                iterations: iter,
                converged: true,
            };
        }

        // Jacobian J (m × n) and gradient Jᵀr
        let j = graph.jacobian(vars);
        let jt = j.transpose();
        let jtr = &jt * &r;

        // Check gradient convergence (stationary point)
        if jtr.norm() < config.gradient_tol {
            return SolverResult {
                variables: x.as_slice().to_vec(),
                residual_norm: r_hard_norm,
                iterations: iter,
                converged: r_hard_norm < config.residual_tol.sqrt(),
            };
        }

        // Normal matrix JᵀJ
        let jtj = &jt * &j;

        // Inner loop: try steps with increasing λ until cost decreases
        loop {
            // Solve (JᵀJ + λI) δ = -Jᵀr
            let mut a = jtj.clone();
            for i in 0..n {
                a[(i, i)] += lambda;
            }

            let neg_jtr = -&jtr;
            if let Some(delta) = a.lu().solve(&neg_jtr) {
                let x_new = &x + &delta;
                let values_new = graph.eval(x_new.as_slice());
                let r_new = na::DVector::from_iterator(
                    m,
                    all_res.iter().map(|&id| values_new[id.0].as_scalar()),
                );
                let cost_new = r_new.dot(&r_new);

                if cost_new < cost {
                    // Accept step, decrease damping
                    x = x_new;
                    lambda = (lambda * config.lambda_down).max(1e-15);
                    let r_new_hard_norm = r_new.rows(0, n_hard).norm();

                    // Check step convergence (relative to state)
                    if delta.norm() < config.step_tol * (1.0 + x.norm()) {
                        return SolverResult {
                            variables: x.as_slice().to_vec(),
                            residual_norm: r_new_hard_norm,
                            iterations: iter + 1,
                            converged: r_new_hard_norm < config.residual_tol.sqrt(),
                        };
                    }
                    break;
                }
            }

            // Reject (or solve failed), increase damping
            lambda *= config.lambda_up;
            if lambda > 1e16 {
                return SolverResult {
                    variables: x.as_slice().to_vec(),
                    residual_norm: r_hard_norm,
                    iterations: iter + 1,
                    converged: false,
                };
            }
        }
    }

    // Max iterations reached
    let values = graph.eval(x.as_slice());
    let r_hard_norm = na::DVector::from_iterator(
        n_hard,
        graph.residuals.iter().map(|&id| values[id.0].as_scalar()),
    )
    .norm();

    SolverResult {
        variables: x.as_slice().to_vec(),
        residual_norm: r_hard_norm,
        iterations: config.max_iterations,
        converged: false,
    }
}

// ===========================================================================
// Tests
// ===========================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::GraphBuilder;

    /// Single rotating link of length 1. Solve for the angle θ such that
    /// the tip reaches target (tx, ty).
    ///
    /// Residuals: (cosθ − tx, sinθ − ty)  — two raw scalar components.
    /// Solution: θ = atan2(ty, tx) (when target is on the unit circle).
    #[test]
    fn single_link_ik() {
        let mut b = GraphBuilder::new();
        let theta = b.free_var(0, Some("theta".into()), 0.0);
        let one = b.constant(1.0);

        // Kinematic chain: RotZ(θ) * TransX(1)
        let r = b.rot_z(theta);
        let t_rot = b.rot_to_transform(r);
        let t_link = b.trans_x(one);
        let t_end = b.compose(t_rot, t_link);

        // Target on the unit circle
        let tx = b.constant(0.5_f64.sqrt());
        let ty = b.constant(0.5_f64.sqrt());
        let tz = b.constant(0.0);
        let target = b.vec3(tx, ty, tz);

        // Raw residual components
        let pos = b.get_translation(t_end);
        let diff = b.vec3_sub(pos, target);
        let rx = b.vec3_x(diff);
        let ry = b.vec3_y(diff);
        let rz = b.vec3_z(diff);
        b.add_residual(rx);
        b.add_residual(ry);
        b.add_residual(rz);

        let graph = b.build();
        let result = solve(&graph, &[0.0], &SolverConfig::default());

        assert!(result.converged, "solver did not converge");
        assert!(result.residual_norm < 1e-8, "residual too large: {}", result.residual_norm);

        let expected_theta = std::f64::consts::FRAC_PI_4; // atan2(√½, √½) = π/4
        assert!(
            (result.variables[0] - expected_theta).abs() < 1e-8,
            "θ={:.6}, expected={:.6}",
            result.variables[0],
            expected_theta,
        );
    }

    /// Two-link planar arm (lengths 1.0 and 0.8).
    /// Solve for (θ1, θ2) to reach a reachable target.
    #[test]
    fn two_link_ik() {
        let mut b = GraphBuilder::new();
        let theta1 = b.free_var(0, Some("theta1".into()), 0.0);
        let theta2 = b.free_var(1, Some("theta2".into()), 0.0);
        let l1 = b.constant(1.0);
        let l2 = b.constant(0.8);

        // Link 1
        let r1 = b.rot_z(theta1);
        let r1t = b.rot_to_transform(r1);
        let l1t = b.trans_x(l1);
        let t1 = b.compose(r1t, l1t);

        // Link 2
        let r2 = b.rot_z(theta2);
        let r2t = b.rot_to_transform(r2);
        let l2t = b.trans_x(l2);
        let t2 = b.compose(r2t, l2t);

        // End effector
        let t_end = b.compose(t1, t2);
        let pos = b.get_translation(t_end);

        // Target
        let tx = b.constant(1.2);
        let ty = b.constant(0.5);
        let tz = b.constant(0.0);
        let target = b.vec3(tx, ty, tz);
        let diff = b.vec3_sub(pos, target);

        let rx = b.vec3_x(diff);
        let ry = b.vec3_y(diff);
        let rz = b.vec3_z(diff);
        b.add_residual(rx);
        b.add_residual(ry);
        b.add_residual(rz);

        let graph = b.build();
        let result = solve(&graph, &[0.1, 0.1], &SolverConfig::default());

        assert!(result.converged, "solver did not converge");
        assert!(result.residual_norm < 1e-8, "residual too large: {}", result.residual_norm);

        // Verify the end effector actually reaches the target
        let values = graph.eval(&result.variables);
        let end_pos = values[pos.0].as_vec3();
        assert!((end_pos.x - 1.2).abs() < 1e-6, "x={}", end_pos.x);
        assert!((end_pos.y - 0.5).abs() < 1e-6, "y={}", end_pos.y);
    }

    /// Closure constraint: two chains must meet at the same point.
    /// Chain A: RotZ(θ1) * TransX(1)
    /// Chain B: TransX(1) * TransY(1) * RotZ(θ2) * TransX(1)
    /// Constraint: end_A = end_B (translation only)
    ///
    /// The base of chain B is at (1,1,0) so the solution has a full-rank
    /// Jacobian (the two joint axes aren't collinear at the solution).
    #[test]
    fn closed_loop() {
        let mut b = GraphBuilder::new();
        let theta1 = b.free_var(0, Some("theta1".into()), 0.0);
        let theta2 = b.free_var(1, Some("theta2".into()), 0.0);
        let one = b.constant(1.0);

        // Chain A: RotZ(θ1) * TransX(1)
        let r1 = b.rot_z(theta1);
        let r1t = b.rot_to_transform(r1);
        let l1 = b.trans_x(one);
        let t_a = b.compose(r1t, l1);

        // Chain B: TransX(1) * TransY(1) * RotZ(θ2) * TransX(1)
        let r2 = b.rot_z(theta2);
        let r2t = b.rot_to_transform(r2);
        let l2 = b.trans_x(one);
        let link_b = b.compose(r2t, l2);
        let base_bx = b.trans_x(one);
        let base_by = b.trans_y(one);
        let base_b = b.compose(base_bx, base_by);
        let t_b = b.compose(base_b, link_b);

        // Closure: end_A = end_B (position)
        let pos_a = b.get_translation(t_a);
        let pos_b = b.get_translation(t_b);
        let diff = b.vec3_sub(pos_a, pos_b);
        let rx = b.vec3_x(diff);
        let ry = b.vec3_y(diff);
        let rz = b.vec3_z(diff);
        b.add_residual(rx);
        b.add_residual(ry);
        b.add_residual(rz);

        let graph = b.build();
        let result = solve(&graph, &[0.5, -0.5], &SolverConfig::default());

        assert!(result.converged, "solver did not converge");
        assert!(result.residual_norm < 1e-8, "residual too large: {}", result.residual_norm);

        // Verify closure: positions match
        let values = graph.eval(&result.variables);
        let pa = values[pos_a.0].as_vec3();
        let pb = values[pos_b.0].as_vec3();
        assert!((pa - pb).norm() < 1e-6, "positions don't match: {:?} vs {:?}", pa, pb);
    }

    /// 3D rotation constraint: solve for angles so that a composed rotation
    /// matches a target rotation.
    /// R = RotX(α) * RotY(β), target = RotZ(π/4)
    /// Residual: log(R⁻¹ * target) — three components.
    #[test]
    fn rotation_matching() {
        let mut b = GraphBuilder::new();
        let alpha = b.free_var(0, Some("alpha".into()), 0.0);
        let beta = b.free_var(1, Some("beta".into()), 0.0);

        let rx = b.rot_x(alpha);
        let ry = b.rot_y(beta);
        let r = b.rot_compose(rx, ry);

        // Target rotation
        let target_angle = b.constant(std::f64::consts::FRAC_PI_4);
        let r_target = b.rot_z(target_angle);

        // Error: log(R⁻¹ * target) → 3 components
        let r_inv = b.rot_invert(r);
        let r_err = b.rot_compose(r_inv, r_target);
        let omega = b.rot_log(r_err);
        let ox = b.vec3_x(omega);
        let oy = b.vec3_y(omega);
        let oz = b.vec3_z(omega);
        b.add_residual(ox);
        b.add_residual(oy);
        b.add_residual(oz);

        let graph = b.build();

        // This system is overconstrained (3 residuals, 2 vars) — the target
        // RotZ(π/4) is not reachable with RotX * RotY. The solver should
        // find the least-squares minimum.
        let config = SolverConfig {
            max_iterations: 200,
            ..SolverConfig::default()
        };
        let result = solve(&graph, &[0.1, 0.1], &config);

        // Can't reach zero residual, but verify the solver reduced it
        // and that the Jacobian gradient is near zero at the solution.
        let jac = graph.jacobian(&result.variables);
        let vals = graph.eval(&result.variables);
        let r = na::DVector::from_iterator(
            graph.residuals.len(),
            graph.residuals.iter().map(|&id| vals[id.0].as_scalar()),
        );
        let grad = jac.transpose() * &r;
        assert!(grad.norm() < 1e-6, "gradient not near zero: {:.2e}", grad.norm());
    }

    /// Full 6-DOF pose matching with 6 free variables.
    /// T = TransX(a) * TransY(b) * TransZ(c) * RotX(α) * RotY(β) * RotZ(γ)
    /// Target: some arbitrary pose.
    #[test]
    fn full_pose_solve() {
        let mut b = GraphBuilder::new();
        let a = b.free_var(0, None, 0.0);
        let bv = b.free_var(1, None, 0.0);
        let c = b.free_var(2, None, 0.0);
        let alpha = b.free_var(3, None, 0.0);
        let beta = b.free_var(4, None, 0.0);
        let gamma = b.free_var(5, None, 0.0);

        // Build transform from 6 DOFs
        let t_trans = {
            let tx = b.trans_x(a);
            let ty = b.trans_y(bv);
            let tz = b.trans_z(c);
            let t1 = b.compose(tx, ty);
            b.compose(t1, tz)
        };
        let t_rot = {
            let rx = b.rot_x(alpha);
            let ry = b.rot_y(beta);
            let rz = b.rot_z(gamma);
            let r1 = b.rot_compose(rx, ry);
            let r = b.rot_compose(r1, rz);
            b.rot_to_transform(r)
        };
        let t = b.compose(t_trans, t_rot);

        // Target: a specific pose
        let target_rot = {
            let angle = b.constant(0.3);
            let rx = b.rot_x(angle);
            let angle2 = b.constant(-0.5);
            let ry = b.rot_y(angle2);
            let r = b.rot_compose(rx, ry);
            b.rot_to_transform(r)
        };
        let target = {
            let tx = b.constant(1.0);
            let ty = b.constant(-0.5);
            let tz = b.constant(0.3);
            let tt = b.trans_x(tx);
            let tty = b.trans_y(ty);
            let ttz = b.trans_z(tz);
            let t1 = b.compose(tt, tty);
            let t2 = b.compose(t1, ttz);
            b.compose(t2, target_rot)
        };

        // Translation residual: 3 components
        let pos = b.get_translation(t);
        let pos_target = b.get_translation(target);
        let diff_t = b.vec3_sub(pos, pos_target);
        let rtx = b.vec3_x(diff_t);
        let rty = b.vec3_y(diff_t);
        let rtz = b.vec3_z(diff_t);
        b.add_residual(rtx);
        b.add_residual(rty);
        b.add_residual(rtz);

        // Rotation residual: 3 components
        let rot = b.get_rotation(t);
        let rot_target = b.get_rotation(target);
        let rot_inv = b.rot_invert(rot);
        let rot_err = b.rot_compose(rot_inv, rot_target);
        let omega = b.rot_log(rot_err);
        let rrx = b.vec3_x(omega);
        let rry = b.vec3_y(omega);
        let rrz = b.vec3_z(omega);
        b.add_residual(rrx);
        b.add_residual(rry);
        b.add_residual(rrz);

        let graph = b.build();
        let result = solve(&graph, &[0.0; 6], &SolverConfig::default());

        assert!(result.converged, "solver did not converge");
        assert!(
            result.residual_norm < 1e-8,
            "residual too large: {}",
            result.residual_norm
        );

        // Verify pose match
        let values = graph.eval(&result.variables);
        let (r_solved, t_solved) = values[t.0].rot_and_trans();
        let (r_tgt, t_tgt) = values[target.0].rot_and_trans();
        assert!((t_solved - t_tgt).norm() < 1e-6, "translation mismatch");
        assert!(
            (r_solved.inverse() * r_tgt).angle() < 1e-6,
            "rotation mismatch"
        );
    }
}
