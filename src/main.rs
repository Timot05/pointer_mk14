use pointer_mk14::dual::Dual;
use pointer_mk14::loads;
use pointer_mk14::loads::LoadSystemBuilder;
use pointer_mk14::model::ConstraintType;
use pointer_mk14::model::Model;
use pointer_mk14::rigid_transform::RigidTransform;
use pointer_mk14::translation::Translation;

mod dual;
mod gradient_solver;
mod loop_builder;
mod macros;
mod model;
mod model_to_loads;
mod quaternion;
mod rigid_transform;
mod script;
mod server;
mod translation;

// use crate::dual::Dual;
// use crate::loads::{LoadSystemBuilder, RotationConstraintType, TranslationConstraintType};
// use crate::rigid_transform::RigidTransform;
// use crate::translation::Translation;
// use crate::dual::Dual;
// use crate::loads::{LoadSystemBuilder, RotationConstraintType, TranslationConstraintType};
// use crate::model::Model;
// use crate::model_to_loads::build_operation_graph;
// use crate::rigid_transform::RigidTransform;
// use crate::translation::Translation;

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    // Start with an empty model
    let model = Model::new();
    model
        .start_server(2012)
        .await
        .map_err(|e| anyhow::anyhow!(e.to_string()))?;

    // let mut builder = LoadSystemBuilder::new();
    // let all_dofs = [true, true, true, true, true, true];
    // let fixed = [false, false, false, false, false, false];

    // builder
    //     .add_tangent_origin("ground", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], fixed)
    //     .unwrap();
    // builder
    //     .add_tangent_origin("arm1", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], all_dofs)
    //     .unwrap();
    // builder
    //     .add_tangent_origin("arm2", [-0.429, 0.904, 0.0, 0.0, 0.0, 0.0], all_dofs)
    //     .unwrap();
    // builder
    //     .add_tangent_origin("arm3", [1.0, 0.0, 0.0, 0.0, 0.0, 0.0], all_dofs)
    //     .unwrap();
    // builder
    //     .add_tangent_origin("arm4", [1.162, 0.987, 0.0, 0.0, 0.0, 0.0], all_dofs)
    //     .unwrap();
    // builder
    //     .add_tangent_origin("end_effector", [0.335, 1.549, 0.0, 0.0, 0.0, 0.0], all_dofs)
    //     .unwrap();

    // builder.add_constraint(
    //     "arm1",
    //     RigidTransform::identity(),
    //     "ground",
    //     RigidTransform::identity(),
    //     TranslationConstraintType::lock_all(),
    //     RotationConstraintType::lock_all(),
    // );
    // builder.add_constraint(
    //     "arm1",
    //     RigidTransform::from_translation(Translation::from_array([-0.429, 0.904, 0.0])),
    //     "arm2",
    //     RigidTransform::identity(),
    //     TranslationConstraintType::lock_all(),
    //     RotationConstraintType::free(),
    // );
    // builder.add_constraint(
    //     "ground",
    //     RigidTransform::from_translation(Translation::from_array([1.0, 0.0, 0.0])),
    //     "arm3",
    //     RigidTransform::identity(),
    //     TranslationConstraintType::lock_all(),
    //     RotationConstraintType::lock_all(),
    // );
    // builder.add_constraint(
    //     "arm3",
    //     RigidTransform::from_translation(Translation::from_array([0.162, 0.987, 0.0])),
    //     "arm4",
    //     RigidTransform::identity(),
    //     TranslationConstraintType::lock_all(),
    //     RotationConstraintType::free(),
    // );
    // builder.add_constraint(
    //     "arm2",
    //     RigidTransform::from_translation(Translation::from_array([0.764, 0.646, 0.0])),
    //     "arm4",
    //     RigidTransform::from_translation(Translation::from_array([-0.827, 0.562, 0.0])),
    //     TranslationConstraintType::lock_all(),
    //     RotationConstraintType::free(),
    // );
    // builder.add_constraint(
    //     "arm2",
    //     RigidTransform::from_translation(Translation::from_array([0.764, 0.646, 0.0])),
    //     "end_effector",
    //     RigidTransform::identity(),
    //     TranslationConstraintType::lock_all(),
    //     RotationConstraintType::free(),
    // );

    // let build = builder.build().expect("failed to build load system");
    // let origin_indices = build.origin_indices;
    // let constraint_rows = build.constraint_rows;
    // let loads = build.system;
    // let variable_count = build.variable_count;

    // let zero_state = vec![Dual::constant(0.0); variable_count];
    // let jacobian = loads.jacobian(&zero_state).unwrap();

    // println!(
    //     "Jacobian matrix ({} rows x {} cols):",
    //     jacobian.len(),
    //     if jacobian.is_empty() {
    //         0
    //     } else {
    //         jacobian[0].len()
    //     }
    // );
    // for (i, row) in jacobian.iter().enumerate() {
    //     print!("Row {:2}: [", i);
    //     for (j, val) in row.iter().enumerate() {
    //         if j > 0 {
    //             print!(", ");
    //         }
    //         print!("{:10.4}", val);
    //     }
    //     println!("]");
    // }

    // let mut generalized_forces = vec![0.0; variable_count];
    // if let Some(info) = origin_indices.get("end_effector") {
    //     if let Some(idx) = info.component_indices[1] {
    //         generalized_forces[idx] = 1.0;
    //     }
    // }
    // let reaction_loads = loads::solve_lagrange_multipliers(&jacobian, &generalized_forces).unwrap();

    // println!("Reaction loads: {:?}", reaction_loads);

    // let residuals = loads.build_residuals(&zero_state).unwrap();

    // println!("Residuals:");
    // for (i, val) in residuals.iter().enumerate() {
    //     println!("  {:2}: {:12.6e}", i, val.value());
    // }

    // println!("\nOrigin DOF mapping:");
    // let mut origin_names: Vec<_> = origin_indices.keys().cloned().collect();
    // origin_names.sort();
    // let labels = ["x", "y", "z", "rx", "ry", "rz"];
    // for name in origin_names {
    //     if let Some(info) = origin_indices.get(&name) {
    //         let idx_desc: Vec<String> = info
    //             .component_indices
    //             .iter()
    //             .zip(&labels)
    //             .filter_map(|(idx, label)| idx.map(|i| format!("{}:{}", label, i)))
    //             .collect();
    //         println!("  {:>12}: {}", name, idx_desc.join(", "));
    //     }
    // }

    // println!("\nConstraint row ranges:");
    // for record in &constraint_rows {
    //     println!(
    //         "  {:>12} -> {:<12} (trans locked: {}, rot locked: {}) rows {:?}",
    //         record.from,
    //         record.to,
    //         record.translation.describe(),
    //         record.rotation.describe(),
    //         record.row_range
    //     );
    // }

    // let mut builder = LoadSystemBuilder::new();
    // let all_dofs = [true, true, true, true, true, true];
    // let fixed = [false, false, false, false, false, false];

    // builder
    //     .add_tangent_origin("ground", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], fixed)
    //     .unwrap();
    // builder
    //     .add_tangent_origin("arm1", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], all_dofs)
    //     .unwrap();
    // builder
    //     .add_tangent_origin("arm2", [-0.429, 0.904, 0.0, 0.0, 0.0, 0.0], all_dofs)
    //     .unwrap();
    // builder
    //     .add_tangent_origin("arm3", [1.0, 0.0, 0.0, 0.0, 0.0, 0.0], all_dofs)
    //     .unwrap();
    // builder
    //     .add_tangent_origin("arm4", [1.162, 0.987, 0.0, 0.0, 0.0, 0.0], all_dofs)
    //     .unwrap();
    // builder
    //     .add_tangent_origin("end_effector", [0.335, 1.549, 0.0, 0.0, 0.0, 0.0], all_dofs)
    //     .unwrap();

    // builder.add_constraint(
    //     "arm1",
    //     RigidTransform::identity(),
    //     "ground",
    //     RigidTransform::identity(),
    //     TranslationConstraintType::lock_all(),
    //     RotationConstraintType::lock_all(),
    // );
    // builder.add_constraint(
    //     "arm1",
    //     RigidTransform::from_translation(Translation::from_array([-0.429, 0.904, 0.0])),
    //     "arm2",
    //     RigidTransform::identity(),
    //     TranslationConstraintType::lock_all(),
    //     RotationConstraintType::free(),
    // );
    // builder.add_constraint(
    //     "ground",
    //     RigidTransform::from_translation(Translation::from_array([1.0, 0.0, 0.0])),
    //     "arm3",
    //     RigidTransform::identity(),
    //     TranslationConstraintType::lock_all(),
    //     RotationConstraintType::lock_all(),
    // );
    // builder.add_constraint(
    //     "arm3",
    //     RigidTransform::from_translation(Translation::from_array([0.162, 0.987, 0.0])),
    //     "arm4",
    //     RigidTransform::identity(),
    //     TranslationConstraintType::lock_all(),
    //     RotationConstraintType::free(),
    // );
    // builder.add_constraint(
    //     "arm2",
    //     RigidTransform::from_translation(Translation::from_array([0.764, 0.646, 0.0])),
    //     "arm4",
    //     RigidTransform::from_translation(Translation::from_array([-0.827, 0.562, 0.0])),
    //     TranslationConstraintType::lock_all(),
    //     RotationConstraintType::free(),
    // );
    // builder.add_constraint(
    //     "arm2",
    //     RigidTransform::from_translation(Translation::from_array([0.764, 0.646, 0.0])),
    //     "end_effector",
    //     RigidTransform::identity(),
    //     TranslationConstraintType::lock_all(),
    //     RotationConstraintType::free(),
    // );

    // let build = builder.build().expect("failed to build load system");
    // let origin_indices = build.origin_indices;
    // let constraint_rows = build.constraint_rows;
    // let loads = build.system;
    // let variable_count = build.variable_count;

    // let zero_state = vec![Dual::constant(0.0); variable_count];
    // let jacobian = loads.jacobian(&zero_state).unwrap();

    // println!(
    //     "Jacobian matrix ({} rows x {} cols):",
    //     jacobian.len(),
    //     if jacobian.is_empty() {
    //         0
    //     } else {
    //         jacobian[0].len()
    //     }
    // );
    // for (i, row) in jacobian.iter().enumerate() {
    //     print!("Row {:2}: [", i);
    //     for (j, val) in row.iter().enumerate() {
    //         if j > 0 {
    //             print!(", ");
    //         }
    //         print!("{:10.4}", val);
    //     }
    //     println!("]");
    // }

    // let mut generalized_forces = vec![0.0; variable_count];
    // if let Some(info) = origin_indices.get("end_effector") {
    //     if let Some(idx) = info.component_indices[1] {
    //         generalized_forces[idx] = 1.0;
    //     }
    // }
    // let reaction_loads = loads::solve_lagrange_multipliers(&jacobian, &generalized_forces).unwrap();

    // println!("Reaction loads: {:?}", reaction_loads);

    // let residuals = loads.build_residuals(&zero_state).unwrap();

    // println!("Residuals:");
    // for (i, val) in residuals.iter().enumerate() {
    //     println!("  {:2}: {:12.6e}", i, val.value());
    // }

    // println!("\nOrigin DOF mapping:");
    // let mut origin_names: Vec<_> = origin_indices.keys().cloned().collect();
    // origin_names.sort();
    // let labels = ["x", "y", "z", "rx", "ry", "rz"];
    // for name in origin_names {
    //     if let Some(info) = origin_indices.get(&name) {
    //         let idx_desc: Vec<String> = info
    //             .component_indices
    //             .iter()
    //             .zip(&labels)
    //             .filter_map(|(idx, label)| idx.map(|i| format!("{}:{}", label, i)))
    //             .collect();
    //         println!("  {:>12}: {}", name, idx_desc.join(", "));
    //     }
    // }

    // println!("\nConstraint row ranges:");
    // for record in &constraint_rows {
    //     println!(
    //         "  {:>12} -> {:<12} (trans locked: {}, rot locked: {}) rows {:?}",
    //         record.from,
    //         record.to,
    //         record.translation.describe(),
    //         record.rotation.describe(),
    //         record.row_range
    //     );
    // }

    // println!("\nConstraint details:");
    // for record in &constraint_rows {
    //     let residual_slice: Vec<f64> = residuals[record.row_range.clone()]
    //         .iter()
    //         .map(|d| d.value())
    //         .collect();
    //     let lambda_slice: Vec<f64> = reaction_loads[record.row_range.clone()].to_vec();
    //     println!(
    //         "  {:>12} -> {:<12} (trans locked: {}, rot locked: {})",
    //         record.from,
    //         record.to,
    //         record.translation.describe(),
    //         record.rotation.describe()
    //     );
    //     println!("    residuals: {:?}", residual_slice);
    //     println!("    reactions: {:?}", lambda_slice);
    // }

    Ok(())
}
