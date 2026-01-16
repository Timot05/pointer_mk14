// Import modules from the library
use pointer_mk14::dsl_parser;
use pointer_mk14::evaluator::eval_to_unsolved;
use pointer_mk14::gradient_solver::solve_system;
use pointer_mk14::frontend;
use std::path::PathBuf;
use std::fs;
use notify::{Watcher, RecommendedWatcher, RecursiveMode, Event, EventKind};
use crossbeam_channel;

fn load_and_solve_file(file_path: &str) -> anyhow::Result<pointer_mk14::model::System<pointer_mk14::model::Solved>> {
    println!("Loading and solving file: {}", file_path);
    
    let dsl_program = fs::read_to_string(file_path)
        .map_err(|e| anyhow::anyhow!("Failed to read file {}: {}", file_path, e))?;
    
    let program = dsl_parser::parse(&dsl_program)
        .map_err(|errors| {
            anyhow::anyhow!(
                "Parse errors: {}",
                errors.iter()
                    .map(|e| format!("{}: {}", e.position, e.message))
                    .collect::<Vec<_>>()
                    .join(", ")
            )
        })?;
    
    let system = eval_to_unsolved(&program)
        .map_err(|e| anyhow::anyhow!("Evaluation error: {}", e))?;
    
    println!("System created with {} nodes", system.nodes.len());
    
    // Count variables by scanning the system (same logic as build_var_map)
    use pointer_mk14::model::{Node, OperationType, Value};
    use std::collections::HashSet;
    let mut var_ids = HashSet::new();
    for (node, _) in &system.nodes {
        match node {
            Node::Position { .. } => {}
            Node::Operation { op_type, .. } => {
                match op_type {
                    OperationType::OneDofRot { angle, .. } | OperationType::OneDofTrans { dist: angle, .. } => {
                        if let Value::Var(var_id) | Value::Free(var_id) = angle {
                            var_ids.insert(*var_id);
                        }
                    }
                    OperationType::TwoDofRot { a, b } | OperationType::TwoDofTrans { a, b } => {
                        if let Value::Var(var_id) | Value::Free(var_id) = a {
                            var_ids.insert(*var_id);
                        }
                        if let Value::Var(var_id) | Value::Free(var_id) = b {
                            var_ids.insert(*var_id);
                        }
                    }
                    OperationType::ThreeDofRot { a, b, c } | OperationType::ThreeDofTrans { a, b, c } => {
                        for val in [a, b, c] {
                            if let Value::Var(var_id) | Value::Free(var_id) = val {
                                var_ids.insert(*var_id);
                            }
                        }
                    }
                }
            }
        }
    }
    let num_vars = var_ids.len();

    // Count Position nodes (only these have position variables)
    let num_position_nodes = system.nodes.iter()
        .filter(|(node, _)| matches!(node, Node::Position { .. }))
        .count();

    println!("System has {} free variables and {} position nodes", num_vars, num_position_nodes);

    let num_position_vars = num_position_nodes * 6;
    let total_vars = num_vars + num_position_vars;

    let mut initial_values = vec![0.0; total_vars];
    // Initialize all variables to 0.0 (they can be adjusted via solve_mask if needed)

    let mut solve_mask = vec![true; total_vars];
    // Fix origin (first Position node, which should be at index 0)
    for i in 0..6 {
        solve_mask[num_vars + i] = false; // Fix first position node (origin)
    }
    
    let solved_system = solve_system(&system, &initial_values, &solve_mask, None)
        .map_err(|e| anyhow::anyhow!("Solver error: {}", e))?;
    
    println!("System solved successfully!");
    Ok(solved_system)
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let file_path = "example.dek";
    
    // Load initial system
    let initial_system = load_and_solve_file(file_path)?;
    
    // Create channel for file updates
    let (sender, receiver) = crossbeam_channel::unbounded();
    
    // Spawn file watcher task
    let file_path_str = file_path.to_string();
    let sender_clone = sender.clone();
    let file_path_for_callback = file_path_str.clone();
    tokio::spawn(async move {
        let mut watcher: RecommendedWatcher = notify::recommended_watcher(move |result: Result<Event, notify::Error>| {
            let file_path = file_path_for_callback.clone();
            let sender = sender_clone.clone();
            match result {
                Ok(event) => {
                    if matches!(event.kind, EventKind::Modify(_)) {
                        println!("\nFile changed, reloading...");
                        match load_and_solve_file(&file_path) {
                            Ok(solved_system) => {
                                if sender.send(solved_system).is_err() {
                                    eprintln!("Failed to send update to frontend");
                                }
                            }
                            Err(e) => {
                                eprintln!("Error reloading file: {}", e);
                            }
                        }
                    }
                }
                Err(e) => {
                    eprintln!("File watcher error: {}", e);
                }
            }
        }).expect("Failed to create file watcher");
        
        watcher.watch(PathBuf::from(&file_path_str).as_path(), RecursiveMode::NonRecursive)
            .expect("Failed to watch file");
        
        // Keep the watcher alive
        loop {
            tokio::time::sleep(tokio::time::Duration::from_secs(1)).await;
        }
    });
    
    println!("Watching file: {}. Edit it to see live updates!", file_path);
    println!("Launching frontend...");
    
    // Run frontend with update receiver
    frontend::run_frontend_with_updates(initial_system, receiver);

    Ok(())
}
