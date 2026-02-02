use nalgebra::DMatrix;
use nalgebra::linalg::SVD;

use crate::dual::{self, Dual};
use crate::gradient_solver::{
    build_position_node_map, build_var_map,
    make_residual_fn,
};
use crate::model::{System, Unsolved, Node, OperationType, Value, VarId};

/// Returns the set of var indices (in the solver state vector) that correspond to Free variables.
/// These are the actuation DOFs whose effect on the rest of the system we want to understand.
pub fn build_free_var_indices(system: &System<Unsolved>) -> Vec<usize> {
    let var_map = build_var_map(system);
    let mut free_var_ids = std::collections::HashSet::new();

    for node in &system.nodes {
        if let Node::Operation { op_type, .. } = node {
            let collect_free = |v: &Value| {
                if let Value::Free(var_id) = v {
                    Some(*var_id)
                } else {
                    None
                }
            };
            match op_type {
                OperationType::OneDofRot { angle, .. }
                | OperationType::OneDofTrans { dist: angle, .. } => {
                    if let Some(id) = collect_free(angle) {
                        free_var_ids.insert(id);
                    }
                }
                OperationType::TwoDofRot { a, b }
                | OperationType::TwoDofTrans { a, b } => {
                    if let Some(id) = collect_free(a) { free_var_ids.insert(id); }
                    if let Some(id) = collect_free(b) { free_var_ids.insert(id); }
                }
                OperationType::ThreeDofRot { a, b, c }
                | OperationType::ThreeDofTrans { a, b, c } => {
                    for v in [a, b, c] {
                        if let Some(id) = collect_free(v) { free_var_ids.insert(id); }
                    }
                }
            }
        }
    }

    let mut indices: Vec<usize> = free_var_ids
        .iter()
        .filter_map(|var_id| var_map.get(var_id).copied())
        .collect();
    indices.sort();
    indices
}

/// Compute dp/dq: the Jacobian of all non-free solver variables (Var + position DOFs)
/// with respect to the Free variables, at a converged kinematic solution.
///
/// This differentiates "through" the gradient solver using the implicit function theorem.
/// At a converged point where the constraint residual r(q, p) = 0:
///
///   dr/dq * dq + dr/dp * dp = 0
///   dp/dq = -(dr/dp)^{-1} * dr/dq
///
/// where q = Free variables (actuation inputs) and p = everything else (Var + position DOFs).
///
/// Returns (dp_dq, free_indices, other_indices) where:
/// - dp_dq is an (n_other x n_free) matrix
/// - free_indices are the global indices of Free variables
/// - other_indices are the global indices of the other (non-free) active variables
pub fn compute_dpdq(
    system: &System<Unsolved>,
    solver_values: &[f64],
) -> Result<(DMatrix<f64>, Vec<usize>, Vec<usize>), String> {
    let var_map = build_var_map(system);
    let num_vars = var_map.len();
    let position_node_map = build_position_node_map(system);
    let total_vars = num_vars + position_node_map.len() * 6;

    if solver_values.len() != total_vars {
        return Err(format!(
            "solver_values length {} != expected {}",
            solver_values.len(), total_vars
        ));
    }

    // Build the kinematic residual function
    let residual_fn = make_residual_fn(
        System::new_unsolved(
            system.nodes.clone(),
            system.node_names.clone(),
            system.var_names.clone(),
        ),
        var_map,
        num_vars,
        position_node_map,
    )?;

    // Compute the full Jacobian at the converged configuration
    let dual_x: Vec<Dual> = solver_values.iter().copied().map(Dual::constant).collect();
    let jacobian_full = dual::jacobian(&residual_fn, &dual_x)?;
    let m = jacobian_full.len();
    if m == 0 {
        return Err("no constraint residuals".to_string());
    }

    // Split variable indices into free (q) and other (p)
    let free_indices = build_free_var_indices(system);
    let free_set: std::collections::HashSet<usize> = free_indices.iter().copied().collect();
    let other_indices: Vec<usize> = (0..total_vars)
        .filter(|i| !free_set.contains(i))
        .collect();

    let n_q = free_indices.len();
    let n_p = other_indices.len();

    if n_q == 0 {
        return Err("no Free variables found".to_string());
    }
    if n_p == 0 {
        return Err("no non-free variables found".to_string());
    }

    // Extract J_q and J_p from the full Jacobian
    let mut jq_data = Vec::with_capacity(m * n_q);
    let mut jp_data = Vec::with_capacity(m * n_p);
    for row in &jacobian_full {
        for &col in &free_indices {
            jq_data.push(row[col]);
        }
        for &col in &other_indices {
            jp_data.push(row[col]);
        }
    }

    let j_q = DMatrix::from_row_slice(m, n_q, &jq_data);
    let j_p = DMatrix::from_row_slice(m, n_p, &jp_data);

    // Solve dp/dq = -J_p^{-1} * J_q column by column using SVD
    let svd = SVD::new(j_p, true, true);
    let mut dpdq = DMatrix::<f64>::zeros(n_p, n_q);
    for j in 0..n_q {
        let neg_jq_col = -j_q.column(j).into_owned();
        let col = svd.solve(&neg_jq_col, 1e-10)
            .map_err(|_| format!("failed to solve for dp/dq column {}", j))?;
        dpdq.set_column(j, &col);
    }

    Ok((dpdq, free_indices, other_indices))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl_parser;
    use crate::evaluator::eval_to_unsolved;
    use crate::gradient_solver::{solve_system, build_position_node_map, build_var_map};
    use crate::model::{Node, NodeId, OperationType, SolvedValue, Solved, VarId, Value};
    use crate::runtime::{prepare_runtime_solve, RuntimeConfig};
    use std::collections::HashMap;

    /// Extract the full solver state vector from a solved system,
    /// given the corresponding unsolved system's var_map and position_node_map.
    fn extract_solver_values(
        solved: &System<Solved>,
        var_map: &HashMap<VarId, usize>,
        pos_map: &HashMap<usize, usize>,
        num_vars: usize,
        total_vars: usize,
    ) -> Vec<f64> {
        let mut values = vec![0.0; total_vars];

        // Extract variable values from solved operation nodes
        let mut solved_var_values: HashMap<VarId, f64> = HashMap::new();
        for node in &solved.nodes {
            if let Node::Operation { op_type, .. } = node {
                let record = |v: &SolvedValue, map: &mut HashMap<VarId, f64>| {
                    match v {
                        SolvedValue::Free(id, val)
                        | SolvedValue::Solved(id, val)
                        | SolvedValue::Const(id, val) => {
                            map.insert(*id, *val);
                        }
                    }
                };
                match op_type {
                    OperationType::OneDofRot { angle, .. }
                    | OperationType::OneDofTrans { dist: angle, .. } => {
                        record(angle, &mut solved_var_values);
                    }
                    OperationType::TwoDofRot { a, b }
                    | OperationType::TwoDofTrans { a, b } => {
                        record(a, &mut solved_var_values);
                        record(b, &mut solved_var_values);
                    }
                    OperationType::ThreeDofRot { a, b, c }
                    | OperationType::ThreeDofTrans { a, b, c } => {
                        for v in [a, b, c] {
                            record(v, &mut solved_var_values);
                        }
                    }
                }
            }
        }

        for (var_id, &idx) in var_map {
            if let Some(&val) = solved_var_values.get(var_id) {
                values[idx] = val;
            }
        }

        // Extract position node DOFs from solved poses
        for (node_idx, node) in solved.nodes.iter().enumerate() {
            if let Node::Position { pose, .. } = node {
                if let Some(&pos_idx) = pos_map.get(&node_idx) {
                    let log = pose.log();
                    let offset = num_vars + pos_idx * 6;
                    for i in 0..6 {
                        values[offset + i] = log[i].value();
                    }
                }
            }
        }

        values
    }

    /// Simple pendulum: rz(theta) -> tx(1.0) collapsed with tx(tip_x) -> ty(tip_y).
    /// theta is Free. Verify dp/dq gives d(tip_x)/d(theta) and d(tip_y)/d(theta).
    #[test]
    fn test_dpdq_pendulum() {
        let origin = Node::Position {
            pose: (),
            previous: vec![],
        };
        let rot = Node::Operation {
            op_type: OperationType::OneDofRot {
                axis: [0.0, 0.0, 1.0],
                angle: Value::Free(VarId(0)),
            },
            previous: NodeId(0),
        };
        let arm = Node::Operation {
            op_type: OperationType::OneDofTrans {
                axis: [1.0, 0.0, 0.0],
                dist: Value::Const(VarId(100), 1.0),
            },
            previous: NodeId(1),
        };
        let tx = Node::Operation {
            op_type: OperationType::OneDofTrans {
                axis: [1.0, 0.0, 0.0],
                dist: Value::Var(VarId(1)),
            },
            previous: NodeId(0),
        };
        let ty = Node::Operation {
            op_type: OperationType::OneDofTrans {
                axis: [0.0, 1.0, 0.0],
                dist: Value::Var(VarId(2)),
            },
            previous: NodeId(3),
        };
        let tip = Node::Position {
            pose: (),
            previous: vec![NodeId(2), NodeId(4)],
        };

        let mut var_names = HashMap::new();
        var_names.insert(VarId(0), "theta".to_string());
        var_names.insert(VarId(1), "tip_x".to_string());
        var_names.insert(VarId(2), "tip_y".to_string());

        let system = System::new_unsolved(
            vec![origin, rot, arm, tx, ty, tip],
            HashMap::new(),
            var_names,
        );

        // Solve the system kinematically first
        let solved = solve_system(&system, None, None, None).expect("solve failed");

        // Extract solver state
        let var_map = build_var_map(&system);
        let pos_map = build_position_node_map(&system);
        let num_vars = var_map.len();
        let total_vars = num_vars + pos_map.len() * 6;
        let values = extract_solver_values(&solved, &var_map, &pos_map, num_vars, total_vars);

        // Compute dp/dq
        let (dpdq, free_indices, other_indices) = compute_dpdq(&system, &values)
            .expect("compute_dpdq failed");

        println!("Free variable indices: {:?}", free_indices);
        println!("Other variable indices: {:?}", other_indices);
        println!("dp/dq ({} x {}):", dpdq.nrows(), dpdq.ncols());

        // Print with labels
        let theta_val = values[*var_map.get(&VarId(0)).unwrap()];
        println!("theta = {:.4} rad", theta_val);

        for (r, &global_idx) in other_indices.iter().enumerate() {
            let label = if global_idx < num_vars {
                // It's a variable
                var_map.iter()
                    .find(|(_, idx)| **idx == global_idx)
                    .and_then(|(var_id, _)| system.var_names.get(var_id))
                    .map(|s| s.as_str())
                    .unwrap_or("?var")
                    .to_string()
            } else {
                let pos_offset = global_idx - num_vars;
                let pos_node_idx = pos_offset / 6;
                let dof = pos_offset % 6;
                let dof_name = ["tx", "ty", "tz", "rx", "ry", "rz"][dof];
                let node_name = pos_map.iter()
                    .find(|(_, idx)| **idx == pos_node_idx)
                    .map(|(&node_idx, _)| format!("pos{}", node_idx))
                    .unwrap_or_else(|| "?".to_string());
                format!("{}_{}", node_name, dof_name)
            };

            let mut row_str = String::new();
            for c in 0..dpdq.ncols() {
                let v = dpdq[(r, c)];
                if v.abs() < 1e-8 {
                    row_str.push_str(&format!("{:>10}", "."));
                } else {
                    row_str.push_str(&format!("{:>10.4}", v));
                }
            }
            println!("  {:>15} | {}", label, row_str);
        }

        // Verify: at theta=0, d(tip_x)/d(theta) should be ~ -sin(0) = 0
        //         and d(tip_y)/d(theta) should be ~ cos(0) = 1
        let tipx_idx = *var_map.get(&VarId(1)).unwrap();
        let tipy_idx = *var_map.get(&VarId(2)).unwrap();

        // Find tip_x and tip_y rows in the other_indices
        let tipx_row = other_indices.iter().position(|&i| i == tipx_idx).unwrap();
        let tipy_row = other_indices.iter().position(|&i| i == tipy_idx).unwrap();

        let dtipx_dtheta = dpdq[(tipx_row, 0)];
        let dtipy_dtheta = dpdq[(tipy_row, 0)];

        println!("\nd(tip_x)/d(theta) = {:.6} (expected ~ -sin({:.4}) = {:.6})",
            dtipx_dtheta, theta_val, -theta_val.sin());
        println!("d(tip_y)/d(theta) = {:.6} (expected ~ cos({:.4}) = {:.6})",
            dtipy_dtheta, theta_val, theta_val.cos());

        assert!(
            (dtipx_dtheta - (-theta_val.sin())).abs() < 0.01,
            "d(tip_x)/d(theta) mismatch: got {}, expected {}",
            dtipx_dtheta, -theta_val.sin()
        );
        assert!(
            (dtipy_dtheta - theta_val.cos()).abs() < 0.01,
            "d(tip_y)/d(theta) mismatch: got {}, expected {}",
            dtipy_dtheta, theta_val.cos()
        );
    }

    /// Test dp/dq on a DSL model with runtime free vars.
    /// Two ropes of length1 and length2 constrained to sum to 0.6,
    /// with a pulley-like structure.
    #[test]
    fn test_dpdq_runtime_model() {
        let dsl = r#"
let length1 = ?
let length2 = ?
let total_length = 0.6

tx length1 origin
tx length2 pop
tx total_length origin
collapse pop pop

tz 1.0 origin
ryfree pop
let pull = tzfree pop

tx -0.2 origin
ryfree pop
let l1 = tz length1 pop
ryfree l1
collapse pop pull

tx 0.2 origin
ryfree pop
let l2 = tz length2 pop
ryfree l2
collapse pop pull
"#;

        let program = dsl_parser::parse(dsl).expect("parse failed");
        let unsolved = eval_to_unsolved(&program).expect("eval failed");
        let compile_solved = solve_system(&unsolved, None, None, None)
            .expect("compile solve failed");

        let runtime_config = RuntimeConfig {
            free_vars: vec!["length1".to_string(), "length2".to_string()],
            vars_offset: HashMap::new(),
        };
        let (runtime_unsolved, _report) =
            prepare_runtime_solve(&compile_solved, &runtime_config)
                .expect("runtime prep failed");
        let runtime_solved = solve_system(&runtime_unsolved, None, None, None)
            .expect("runtime solve failed");

        // Extract solver values
        let var_map = build_var_map(&runtime_unsolved);
        let pos_map = build_position_node_map(&runtime_unsolved);
        let num_vars = var_map.len();
        let total_vars = num_vars + pos_map.len() * 6;
        let values = extract_solver_values(
            &runtime_solved, &var_map, &pos_map, num_vars, total_vars,
        );

        // Compute dp/dq
        let (dpdq, free_indices, other_indices) = compute_dpdq(&runtime_unsolved, &values)
            .expect("compute_dpdq failed");

        // Print free variable names
        println!("Free variables:");
        for &idx in &free_indices {
            let name = var_map.iter()
                .find(|(_, i)| **i == idx)
                .and_then(|(var_id, _)| runtime_unsolved.var_names.get(var_id))
                .map(|s| s.as_str())
                .unwrap_or("?");
            println!("  [{}] {}", idx, name);
        }

        println!("\ndp/dq ({} other vars x {} free vars):", dpdq.nrows(), dpdq.ncols());

        // Print header
        let free_names: Vec<String> = free_indices.iter().map(|&idx| {
            var_map.iter()
                .find(|(_, i)| **i == idx)
                .and_then(|(var_id, _)| runtime_unsolved.var_names.get(var_id))
                .map(|s| s.clone())
                .unwrap_or_else(|| format!("q{}", idx))
        }).collect();
        print!("{:>20} |", "");
        for name in &free_names {
            print!("{:>12}", name);
        }
        println!();
        println!("{:->20}-+{}", "", "-".repeat(12 * free_names.len()));

        for (r, &global_idx) in other_indices.iter().enumerate() {
            let label = if global_idx < num_vars {
                var_map.iter()
                    .find(|(_, i)| **i == global_idx)
                    .and_then(|(var_id, _)| runtime_unsolved.var_names.get(var_id))
                    .cloned()
                    .unwrap_or_else(|| format!("var{}", global_idx))
            } else {
                let pos_offset = global_idx - num_vars;
                let pos_node_idx = pos_offset / 6;
                let dof = pos_offset % 6;
                let dof_name = ["tx", "ty", "tz", "rx", "ry", "rz"][dof];
                let node_name = pos_map.iter()
                    .find(|(_, idx)| **idx == pos_node_idx)
                    .map(|(&node_idx, _)| {
                        runtime_unsolved.node_names.get(&NodeId(node_idx))
                            .cloned()
                            .unwrap_or_else(|| format!("node{}", node_idx))
                    })
                    .unwrap_or_else(|| "?".to_string());
                format!("{}_{}", node_name, dof_name)
            };

            let mut row_str = String::new();
            for c in 0..dpdq.ncols() {
                let v = dpdq[(r, c)];
                if v.abs() < 1e-8 {
                    row_str.push_str(&format!("{:>12}", "."));
                } else {
                    row_str.push_str(&format!("{:>12.4}", v));
                }
            }
            println!("{:>20} | {}", label, row_str);
        }
    }
}
