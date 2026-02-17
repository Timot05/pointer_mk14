use pointer_mk14::{dsl_parser, evaluator, graph_solver};

fn solve_dsl(src: &str) -> (pointer_mk14::graph::Graph, graph_solver::SolverResult) {
    let program = dsl_parser::parse(src).unwrap();
    let graph = evaluator::eval_to_graph(&program).unwrap();
    let initial = vec![0.0; graph.free_vars.len()];
    let result = graph_solver::solve(&graph, &initial, &graph_solver::SolverConfig::default());
    (graph, result)
}

/// Two links of length 1 reaching a target at (1, 1):
///   chain A: rxfree origin → tx 1 → rxfree → tx 1
///   chain B: tx 1 origin → ty 1
/// Collapse A to B so the two-link arm tip meets (1, 1).
#[test]
fn two_link_collapse() {
    let src = "\
let a = origin
let b = rzfree a
let c = tx 1.0 b
let d = rzfree c
let e = tx 1.0 d
let target = ty 1.0 (tx 1.0 a)
collapse e target";
    let (_graph, result) = solve_dsl(src);
    assert!(result.converged, "solver did not converge");
    assert!(
        result.residual_norm < 1e-8,
        "residual too large: {}",
        result.residual_norm
    );
}
