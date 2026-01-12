// Import modules from the library
use pointer_mk14::model::{System, Node, OperationType, Value, NodeId, VarId};
use pointer_mk14::dsl_parser;
use pointer_mk14::evaluator::eval_to_unsolved;
use pointer_mk14::gradient_solver::solve_system;
use pointer_mk14::frontend;

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    // Create hard-coded system for comparison
    println!("Creating hard-coded system...");
    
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

    let end = (
        Node::Position {
            pose: (),
            previous: vec![NodeId(2), NodeId(3)], // Chains from op2 and op3
        },
        Some("end".to_string()),
    );

    let hardcoded_system = System::new_unsolved(vec![origin, op1, op2, op3, end]);
    
    // Create DSL system
    println!("\nCreating DSL system...");
    let dsl_program = r#"
        let d = free ()
        let moveX = linear_translation 1 0 0 d
        let moveY = linear_translation 0 1 0 0.5
        let moveXY = two_dof_translation 1.5 0.5
        
        let p1 = moveX origin
        let p2 = moveY p1
        let p3 = moveXY origin
        
        let end = collapse p2 p3
    "#;

    let program = dsl_parser::parse(dsl_program)
        .map_err(|errors| {
            anyhow::anyhow!(
                "Parse errors: {}",
                errors.iter()
                    .map(|e| format!("{}: {}", e.position, e.message))
                    .collect::<Vec<_>>()
                    .join(", ")
            )
        })?;
    
    println!("Program has {} items", program.items.len());
    for (i, item) in program.items.iter().enumerate() {
        println!("  Item {}: {:?}", i, item);
    }
    let dsl_system = eval_to_unsolved(&program)
        .map_err(|e| anyhow::anyhow!("Evaluation error: {}", e))?;
    
    // Compare the two systems
    println!("\n=== COMPARISON ===");
    println!("Hard-coded system: {} nodes", hardcoded_system.nodes.len());
    println!("DSL system: {} nodes", dsl_system.nodes.len());
    
    println!("\nHard-coded nodes:");
    for (i, (node, name)) in hardcoded_system.nodes.iter().enumerate() {
        println!("  Node {} ({:?}): {:?}", i, name, node);
    }
    
    println!("\nDSL nodes:");
    for (i, (node, name)) in dsl_system.nodes.iter().enumerate() {
        println!("  Node {} ({:?}): {:?}", i, name, node);
    }
    
    // Use the DSL system
    let system = dsl_system;
    
    println!("\nSolving system...");
    
    let num_vars = 1;
    let num_nodes = system.nodes.len();
    let num_node_vars = num_nodes * 6;
    let total_vars = num_vars + num_node_vars;
    
    let mut initial_values = vec![0.0; total_vars];
    initial_values[0] = 1.0; // Initial guess for variable
    
    let mut solve_mask = vec![true; total_vars];
    for i in 0..6 {
        solve_mask[num_vars + i] = false;
    }
    
    let solved_system = solve_system(&system, &initial_values, &solve_mask, None)
        .map_err(|e| anyhow::anyhow!("Solver error: {}", e))?;
    
    println!("System solved! Launching frontend...");
    
    frontend::run_frontend(solved_system);

    Ok(())
}
