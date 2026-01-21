// Import modules from the library
use pointer_mk14::dsl_parser;
use pointer_mk14::evaluator::eval_to_unsolved;
use pointer_mk14::gradient_solver::solve_system;
use std::fs;

fn load_and_solve_file(
    file_path: &str,
    solve_mask: Option<Vec<bool>>,
) -> anyhow::Result<pointer_mk14::model::System<pointer_mk14::model::Solved>> {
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
    
    let solved_system = solve_system(&system, None, solve_mask.as_deref(), None)
        .map_err(|e| anyhow::anyhow!("Solver error: {}", e))?;
    
    println!("System solved successfully!");
    Ok(solved_system)
}

fn main() -> anyhow::Result<()> {
    let file_path = "example.dek";
    
    let solved_system = load_and_solve_file(file_path, None)?;
    let json = serde_json::to_string_pretty(&solved_system)?;
    let output_path = "solved.json";
    fs::write(output_path, json)?;
    println!("Wrote solved model to {}", output_path);

    Ok(())
}
