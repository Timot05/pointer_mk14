//! Graph-native load solver.
//!
//! After kinematic solve, computes reaction forces at constrained joints
//! using the virtual work principle. Stays entirely within the graph framework:
//! uses `graph.jacobian()` (reverse-mode AD) to get ∂residuals/∂vars,
//! then solves Jᵀλ + Q = 0 for Lagrange multipliers.

use nalgebra as na;

use crate::graph::Graph;

/// Classification of a variable for the load solver.
#[derive(Clone, Debug)]
pub enum VarClass {
    /// Free DOF with no applied force (Q = 0).
    Passive,
    /// Free DOF with an applied generalized force.
    Active(f64),
    /// Locked DOF whose reaction force is unknown.
    Constrained,
}

/// Result of the load solver.
#[derive(Clone, Debug)]
pub struct LoadResult {
    pub lambdas: Vec<f64>,
    /// (var_index, reaction_value) for each constrained variable.
    pub constrained_reactions: Vec<(usize, f64)>,
}

/// Solve for Lagrange multipliers and reaction forces.
///
/// # Arguments
/// - `load_graph`: graph with all vars (including promoted constrained ones) as `Op::Var`
/// - `var_values`: concrete values for every var in `load_graph.all_vars()`
/// - `var_classes`: classification for each var (positional — matches `var_values`)
///
/// # Algorithm
/// 1. Compute full Jacobian via reverse-mode AD
/// 2. Slice to hard residual rows only
/// 3. Partition columns into free (Passive/Active) and constrained
/// 4. Build Q_free from Active forces
/// 5. Solve (J_free · J_freeᵀ) λ = −J_free · Q_free via SVD
/// 6. Reactions: R = J_constrᵀ · λ
pub fn solve_loads(
    load_graph: &Graph,
    var_values: &[f64],
    var_classes: &[VarClass],
) -> Result<LoadResult, String> {
    let n_hard = load_graph.n_hard_residuals();
    if n_hard == 0 {
        return Ok(LoadResult { lambdas: vec![], constrained_reactions: vec![] });
    }

    let full_jac = load_graph.jacobian(var_values);
    let n_vars = full_jac.ncols();

    // Slice to hard residual rows only
    let j_hard = full_jac.rows(0, n_hard);

    // Partition columns
    let mut free_cols: Vec<usize> = Vec::new();
    let mut constr_cols: Vec<usize> = Vec::new();
    for (j, class) in var_classes.iter().enumerate() {
        match class {
            VarClass::Passive | VarClass::Active(_) => free_cols.push(j),
            VarClass::Constrained => constr_cols.push(j),
        }
    }

    if free_cols.is_empty() {
        // No free DOFs → no applied forces → all reactions are zero
        let constrained_reactions = constr_cols.iter().map(|&j| (j, 0.0)).collect();
        return Ok(LoadResult { lambdas: vec![0.0; n_hard], constrained_reactions });
    }

    // Build J_free and J_constr
    let j_free = j_hard.columns_generic(0, na::Dyn(n_vars))
        .select_columns(&free_cols);
    let j_constr = j_hard.columns_generic(0, na::Dyn(n_vars))
        .select_columns(&constr_cols);

    // Build Q_free
    let mut q_free = na::DVector::zeros(free_cols.len());
    for (local_j, &global_j) in free_cols.iter().enumerate() {
        if let VarClass::Active(force) = &var_classes[global_j] {
            q_free[local_j] = *force;
        }
    }

    // Solve (J_free · J_freeᵀ) λ = −J_free · Q_free
    let lhs = &j_free * j_free.transpose();
    let rhs = -(&j_free * &q_free);

    let svd = na::linalg::SVD::new(lhs, true, true);
    let lambdas = svd.solve(&rhs, 1e-10)
        .map_err(|_| "failed to solve for Lagrange multipliers".to_string())?;

    let lambdas_vec: Vec<f64> = lambdas.iter().copied().collect();

    // Compute reactions: R = J_constrᵀ · λ
    let constrained_reactions = if !constr_cols.is_empty() {
        let r = j_constr.transpose() * &lambdas;
        constr_cols.iter().enumerate().map(|(local_j, &global_j)| {
            (global_j, r[local_j])
        }).collect()
    } else {
        vec![]
    };

    Ok(LoadResult { lambdas: lambdas_vec, constrained_reactions })
}
