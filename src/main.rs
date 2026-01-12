use bevy::render::render_resource::AsBindGroupShaderType;

mod constraint;

mod dual;
mod quaternion;
mod rigid_transform;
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
    // // Start the server
    // crate::server::start_server(2014)
    //     .await
    //     .map_err(|e| anyhow::anyhow!(e.to_string()))?;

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

    // // Load and test the program store
    // println!("Creating program from evaluator...");
    // let program = pointer_mk14::evaluator::create_default_program();
    
    // println!("Loading program into store...");
    // let store = program.load_program_into_store()
    //     .map_err(|e| anyhow::anyhow!("Failed to load program into store: {}", e))?;

    // store.get_compile_time_values()
    //     .map_err(|e| anyhow::anyhow!("Failed to get compile time values: {}", e))?;
    
    // println!("\n=== Program Store ===");
    // println!("Value Store ({} values):", store.value_store.len());
    // let mut value_ids: Vec<_> = store.value_store.keys().collect();
    // value_ids.sort();
    // for value_id in value_ids {
    //     let value = &store.value_store[value_id];
    //     let value_str = match value {
    //         (Some(v), status) => format!("Some({}), {:?}", v, status),
    //         (None, status) => format!("None, {:?}", status),
    //     };
    //     println!("  ValueId {}: {}", value_id, value_str);
    // }
    
    // println!("\nNodes ({} nodes):", store.nodes.len());
    // for node in &store.nodes {
    //     let op_str = match &node.program_operation {
    //         Some(pointer_mk14::evaluator::ProgramOperation::OneDofRotOp(x, y, z, v)) => {
    //             format!("OneDofRotOp({}, {}, {}, {:?})", x, y, z, v)
    //         }
    //         Some(pointer_mk14::evaluator::ProgramOperation::TwoDofRotOp(v1, v2)) => {
    //             format!("TwoDofRotOp({:?}, {:?})", v1, v2)
    //         }
    //         Some(pointer_mk14::evaluator::ProgramOperation::ThreeDofRotOp(v1, v2, v3)) => {
    //             format!("ThreeDofRotOp({:?}, {:?}, {:?})", v1, v2, v3)
    //         }
    //         Some(pointer_mk14::evaluator::ProgramOperation::OneDofTransOp(x, y, z, v)) => {
    //             format!("OneDofTransOp({}, {}, {}, {:?})", x, y, z, v)
    //         }
    //         Some(pointer_mk14::evaluator::ProgramOperation::TwoDofTransOp(v1, v2)) => {
    //             format!("TwoDofTransOp({:?}, {:?})", v1, v2)
    //         }
    //         Some(pointer_mk14::evaluator::ProgramOperation::ThreeDofTransOp(v1, v2, v3)) => {
    //             format!("ThreeDofTransOp({:?}, {:?}, {:?})", v1, v2, v3)
    //         }
    //         None => "None".to_string(),
    //     };
    //     println!("  Node {}: {} -> previous: {:?}", node.id, op_str, node.previous);
    // }

    // println!("\n=== Clustering Nodes ===");
    // let clustering_result = pointer_mk14::to_loads::cluster_nodes(&store);
    
    // println!("\nRigid Clusters ({}):", clustering_result.rigid_clusters.len());
    // for cluster in &clustering_result.rigid_clusters {
    //     println!("  Cluster {}: origin={}, operations={:?}", 
    //         cluster.id, cluster.origin_id, cluster.operations);
    // }
    
    // println!("\nFlexible Clusters ({}):", clustering_result.flexible_clusters.len());
    // for cluster in &clustering_result.flexible_clusters {
    //     println!("  Cluster {}: operations={:?}", 
    //         cluster.id, cluster.operations);
    // }

    Ok(())
}
