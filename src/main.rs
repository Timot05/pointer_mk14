// Import modules from the library
use pointer_mk14::model::{System, Node, OperationType, Value, NodeId, VarId};
use pointer_mk14::gradient_solver::solve_system;
use pointer_mk14::frontend;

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


    // Create a simple hard-coded system to test
    println!("Creating test system...");
    
    let origin = (
        Node::Position {
            pose: (),
            previous: vec![],
        },
        Some("origin".to_string()),
    );

    let op1 = (
        Node::Operation {
            op_type: OperationType::OneDofTrans {
                axis: [1.0, 0.0, 0.0],
                dist: Value::Var(VarId(0)), // Variable to solve
            },
            previous: NodeId(0),
        },
        Some("op1".to_string()),
    );

    let op2 = (
        Node::Operation {
            op_type: OperationType::OneDofTrans {
                axis: [0.0, 1.0, 0.0],
                dist: Value::Const(0.5), // Constant
            },
            previous: NodeId(1),
        },
        Some("op2".to_string()),
    );

    // Fixed secondary operation to position the end node
    let op3 = (
        Node::Operation {
            op_type: OperationType::TwoDofTrans {
                a: Value::Const(1.5), // Fixed: 1.5 units in X
                b: Value::Const(0.5), // Fixed: 0.5 units in Y
            },
            previous: NodeId(0),
        },
        Some("op3".to_string()),
    );

    // End position where chains converge
    let end = (
        Node::Position {
            pose: (),
            previous: vec![NodeId(2), NodeId(3)], // Chains from op2 and op3
        },
        Some("end".to_string()),
    );

    let system = System::new_unsolved(vec![origin, op1, op2, op3, end]);
    
    println!("Solving system...");
    
    // Initial values: 1 variable + 5 nodes * 6 DOF = 31 total
    let num_vars = 1;
    let num_nodes = 5;
    let num_node_vars = num_nodes * 6;
    let total_vars = num_vars + num_node_vars;
    
    let mut initial_values = vec![0.0; total_vars];
    initial_values[0] = 1.0; // Initial guess for variable
    
    // Solve mask: solve for variable and all node positions except origin
    let mut solve_mask = vec![true; total_vars];
    // Fix origin node (first 6 DOF)
    for i in 0..6 {
        solve_mask[num_vars + i] = false;
    }
    
    let solved_system = solve_system(&system, &initial_values, &solve_mask, None)
        .expect("Failed to solve system");
    
    println!("System solved! Launching frontend...");
    
    // Launch the frontend
    frontend::run_frontend(solved_system);

    Ok(())
}
