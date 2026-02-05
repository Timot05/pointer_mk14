use std::fs;

use anyhow::Context;

use pointer_mk14::dsl_parser;
use pointer_mk14::evaluator::eval_to_system;
use pointer_mk14::gradient_solver::solve_system;
use pointer_mk14::render_model::build_render_lines;
use pointer_mk14::renderer;

fn main() -> anyhow::Result<()> {
    let dsl_program = fs::read_to_string("example.dek")
        .context("Failed to read example.dek")?;

    let program = dsl_parser::parse(&dsl_program)
        .map_err(|errors| {
            anyhow::anyhow!(
                "Parse errors: {}",
                errors
                    .iter()
                    .map(|e| format!("{}: {}", e.position, e.message))
                    .collect::<Vec<_>>()
                    .join(", ")
            )
        })?;

    let (system, constants) = eval_to_system(&program)
        .map_err(|e| anyhow::anyhow!("Evaluation error: {}", e))?;

    let solved = solve_system(&system, &constants);
    if !solved.converged {
        eprintln!("Warning: solver did not converge; rendering best effort result.");
    }

    let lines = build_render_lines(&system, &solved.node_transforms);
    renderer::render(lines);
    Ok(())
}
