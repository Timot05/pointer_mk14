use std::fs;

use anyhow::Context;

use pointer_mk14::dsl_parser;
use pointer_mk14::evaluator::eval_to_system;
use pointer_mk14::renderer;

fn main() -> anyhow::Result<()> {
    renderer::init_host();

    let handle = std::thread::spawn(|| run_eval());
    renderer::run_host();

    let result = handle
        .join()
        .map_err(|_| anyhow::anyhow!("Evaluation thread panicked"))?;
    renderer::shutdown_host();
    result
}

fn run_eval() -> anyhow::Result<()> {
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

    let (_system, _constants) = eval_to_system(&program)
        .map_err(|e| anyhow::anyhow!("Evaluation error: {}", e))?;

    renderer::shutdown_host();
    Ok(())
}
