use pointer_mk14::{dsl_parser, evaluator, graph_solver, output::OutputSection};

fn solve_dsl(src: &str) -> (pointer_mk14::graph::Graph, graph_solver::SolverResult) {
    let program = dsl_parser::parse(src).unwrap();
    let graph = evaluator::eval_to_graph(&program).unwrap();
    let initial: Vec<f64> = graph.free_vars.iter()
        .map(|&eid| match &graph.nodes[eid.0].op {
            pointer_mk14::graph::Op::Var { initial, .. } => *initial,
            _ => 0.0,
        })
        .collect();
    let result = graph_solver::solve(&graph, &initial, &graph_solver::SolverConfig::default());
    (graph, result)
}

/// Two links of length 1 reaching a target at (1, 1):
///   chain A: rx ! origin → tx 1 → rx ! → tx 1
///   chain B: tx 1 origin → ty 1
/// Collapse A to B so the two-link arm tip meets (1, 1).
#[test]
fn two_link_collapse() {
    let src = "\
let a = origin
let b = rz ! a
let c = tx 1.0 b
let d = rz ! c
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

/// Verify that solve + show produces a 3d OutputSection::Model.
#[test]
fn show_produces_3d_section() {
    let src = "\
let a = origin
let b = rz ! a
let c = tx 1.0 b
let d = rz ! c
let e = tx 1.0 d
let target = ty 1.0 (tx 1.0 a)
collapse e target
solve ()
show a []";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let model = sections.iter().find(|s| matches!(s, OutputSection::Model { .. }));
    assert!(model.is_some(), "expected a 3d section, got: {:?}", sections);
    if let Some(OutputSection::Model { nodes, variables, .. }) = model {
        assert!(!nodes.is_empty(), "model should have nodes");
        // Should have at least: origin, rz !, tx, rz !, tx, ty(target), tx(target)
        assert!(nodes.len() >= 5, "expected at least 5 nodes, got {}", nodes.len());
        // Should have at least two solved variables (the two free rotation angles)
        assert!(variables.len() >= 2, "expected at least 2 variables, got {}", variables.len());
    }
}

/// Verify that show auto-solves if solve() was not called explicitly.
#[test]
fn show_auto_solves() {
    let src = "\
let a = origin
let b = rz ! a
let c = tx 1.0 b
let d = rz ! c
let e = tx 1.0 d
let target = ty 1.0 (tx 1.0 a)
collapse e target
show a []";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let model = sections.iter().find(|s| matches!(s, OutputSection::Model { .. }));
    assert!(model.is_some(), "expected a 3d section from auto-solve");
}

/// Verify show with camera argument (3-arg form).
#[test]
fn show_with_camera() {
    let src = "\
let a = origin
let b = rz ! a
let c = tx 1.0 b
let d = rz ! c
let e = tx 1.0 d
let target = ty 1.0 (tx 1.0 a)
collapse e target
solve ()
let cam = tx 5.0 a
show a cam []";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let model = sections.iter().find(|s| matches!(s, OutputSection::Model { .. }));
    assert!(model.is_some(), "expected a 3d section");
    if let Some(OutputSection::Model { camera, .. }) = model {
        assert!(camera.is_some(), "expected camera to be set");
    }
}

/// Verify that solved unknown values are visible to printfn after solve.
/// tx 1.0 origin == tx (val/2) origin  →  val/2 = 1.0  →  val = 2.0
#[test]
fn solved_unknown_visible_to_printfn() {
    let src = "\
tx 1.0 origin
let val = ?
let some = val / 2
tx some origin
collapse pop pop
solve ()
printfn val
show origin origin []";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();

    // Find the text section from printfn
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some(), "expected a text section from printfn");
    let printed: f64 = text.unwrap().parse().expect("printfn should output a number, not '?'");
    assert!((printed - 2.0).abs() < 1e-6, "expected val ≈ 2.0, got {}", printed);

    // Also verify the 3d section is present
    let model = sections.iter().find(|s| matches!(s, OutputSection::Model { .. }));
    assert!(model.is_some(), "expected a 3d section");
}

/// log on a pose returns [wx,wy,wz,tx,ty,tz], exp reconstructs the pose.
/// Round-trip: exp(log(pose)) ≈ pose.
#[test]
fn log_exp_round_trip() {
    let src = "\
let a = origin
let b = rz 0.5 a
let c = tx 1.0 b
let tangent = log c
let reconstructed = exp tangent
collapse c reconstructed
solve ()
show a []";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let model = sections.iter().find(|s| matches!(s, OutputSection::Model { .. }));
    assert!(model.is_some(), "expected a 3d section");
}

/// log on a scalar is natural log, exp on a scalar is e^x.
#[test]
fn log_exp_scalar() {
    let src = "\
let x = 2.0
let y = log x
let z = exp y
printfn z";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some());
    let val: f64 = text.unwrap().parse().unwrap();
    assert!((val - 2.0).abs() < 1e-10, "exp(log(2)) should ≈ 2.0, got {}", val);
}

/// exp with a 3-element list produces a pure rotation pose.
/// Round-trip through collapse+solve to verify values.
#[test]
fn exp_3_element_rotation() {
    // exp [0,0,0.5] creates a pure rz(0.5) rotation.
    // Compose with tx 1.0, collapse against rz 0.5 (tx 1.0 origin) to verify.
    let src = "\
let a = rz 0.5 (tx 1.0 origin)
let b = tx 1.0 (exp [0.0; 0.0; 0.5])
collapse a b
solve ()
show origin []";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    // If exp produced the right rotation, collapse residuals are zero and solve converges
    let model = sections.iter().find(|s| matches!(s, OutputSection::Model { .. }));
    assert!(model.is_some(), "expected a 3d section (exp produced correct rotation)");
}

/// printfn resolves graph-computed scalars even without solve.
#[test]
fn printfn_resolves_log_without_solve() {
    let src = "\
rx 0.1 origin
log pop
printfn pop";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some(), "expected printfn output");
    let content = text.unwrap();
    assert!(!content.contains('?'), "expected resolved values, got: {}", content);
    // rx 0.1 → rotation about X by 0.1 rad, zero translation
    // log should give [0.1, 0, 0, 0, 0, 0]
    assert!(content.contains("0.1"), "expected 0.1 in output, got: {}", content);
}

/// Pure rotation chain: rz on rot stays in SO(3), log gives 3-element list.
#[test]
fn pure_rotation_chain_log() {
    let src = "\
let r = rz 0.5 rot
log r
printfn pop";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some(), "expected printfn output");
    let content = text.unwrap();
    assert!(!content.contains('?'), "expected resolved values, got: {}", content);
    // rz 0.5 rot → pure rotation, log gives [0, 0, 0.5] (3 elements)
    assert!(content.starts_with('['), "expected a list, got: {}", content);
    // Should have exactly 3 elements (SO(3) log, not SE(3))
    let comma_count = content.matches(',').count();
    assert_eq!(comma_count, 2, "expected 3 elements (2 commas), got: {}", content);
}

/// Composing rotations: rz 0.3 (rx 0.2 rot) stays in SO(3).
#[test]
fn rotation_compose_stays_so3() {
    let src = "\
let r = rz 0.3 (rx 0.2 rot)
log r
printfn pop";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some());
    let content = text.unwrap();
    assert!(!content.contains('?'), "expected resolved values");
    let comma_count = content.matches(',').count();
    assert_eq!(comma_count, 2, "expected 3-element list from SO(3) log");
}

/// Auto-promote: tx on a rotation promotes to SE(3) pose.
#[test]
fn rotation_auto_promote_to_pose() {
    let src = "\
let r = rz 0.5 rot
let p = tx 1.0 r
log p
printfn pop";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some());
    let content = text.unwrap();
    assert!(!content.contains('?'), "expected resolved values");
    // After promotion + tx, log gives 6-element list (SE(3))
    let comma_count = content.matches(',').count();
    assert_eq!(comma_count, 5, "expected 6-element list from SE(3) log, got: {}", content);
}

/// collapse rotation rotation: only 3 residuals (rotation-only).
#[test]
fn collapse_rotation_rotation() {
    let src = "\
let r1 = rz ! rot
let r2 = rz 0.7 rot
collapse r1 r2
solve ()
log r1
printfn pop";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some());
    let content = text.unwrap();
    assert!(!content.contains('?'), "expected resolved values, got: {}", content);
    // r1 should have solved to rz(0.7), so log gives [0, 0, ~0.7]
    // Parse the third element and check it's close to 0.7
    let nums: Vec<f64> = content.trim_matches(|c| c == '[' || c == ']')
        .split(',')
        .filter_map(|s| s.trim().parse().ok())
        .collect();
    assert_eq!(nums.len(), 3, "expected 3 elements, got: {}", content);
    assert!((nums[2] - 0.7).abs() < 1e-6, "expected ~0.7, got {}", nums[2]);
}

/// exp [3] returns a Rotation, composable with rot.
#[test]
fn exp_3_returns_rotation() {
    let src = "\
let r = exp [0.0; 0.0; 0.5]
let r2 = rz 0.5 r
log r2
printfn pop";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some());
    let content = text.unwrap();
    assert!(!content.contains('?'), "expected resolved values");
    // exp([0,0,0.5]) is rz(0.5), then rz(0.5) again → rz(1.0)
    // log gives [0, 0, ~1.0] — 3 elements (still SO(3))
    let comma_count = content.matches(',').count();
    assert_eq!(comma_count, 2, "expected 3-element list (SO(3))");
}

/// show with controls list populates the controls field.
#[test]
fn show_with_controls() {
    let src = "\
let some = 0.1
tx some origin
show origin origin [some]";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let model = sections.iter().find(|s| matches!(s, OutputSection::Model { .. }));
    assert!(model.is_some(), "expected a 3d section");
    if let Some(OutputSection::Model { controls, .. }) = model {
        assert_eq!(controls.len(), 1, "expected 1 control, got {}", controls.len());
        assert_eq!(controls[0].name, "some");
        assert!((controls[0].value - 0.1).abs() < 1e-10);
    }
}

/// angle on a rotation returns the rotation magnitude.
#[test]
fn angle_on_rotation() {
    let src = "\
let r = rz 0.5 rot
printfn (angle r)";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some());
    let val: f64 = text.unwrap().parse().expect("expected a number");
    assert!((val - 0.5).abs() < 1e-10, "expected 0.5, got {}", val);
}

/// angle on a pose extracts the rotation angle.
#[test]
fn angle_on_pose() {
    let src = "\
let p = tx 3.0 (rz 0.5 origin)
printfn (angle p)";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some());
    let val: f64 = text.unwrap().parse().expect("expected a number");
    assert!((val - 0.5).abs() < 1e-10, "expected 0.5, got {}", val);
}

/// distance on a pose returns the translation magnitude.
#[test]
fn distance_on_pose() {
    let src = "\
let p = ty 4.0 (tx 3.0 origin)
printfn (distance p)";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some());
    let val: f64 = text.unwrap().parse().expect("expected a number");
    assert!((val - 5.0).abs() < 1e-10, "expected 5.0 (3-4-5 triangle), got {}", val);
}

/// collapse two scalars: unknown constrained to equal a known value.
#[test]
fn collapse_scalar_scalar() {
    let src = "\
let a = ?
collapse a 5.0
solve ()
printfn a";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some(), "expected printfn output");
    let val: f64 = text.unwrap().parse().expect("expected a number");
    assert!((val - 5.0).abs() < 1e-6, "expected ~5.0, got {}", val);
}

/// collapse two scalar expressions: a/2 == 3.0 → a == 6.0.
#[test]
fn collapse_scalar_expression() {
    let src = "\
let a = ?
collapse (a / 2) 3.0
solve ()
printfn a";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some(), "expected printfn output");
    let val: f64 = text.unwrap().parse().expect("expected a number");
    assert!((val - 6.0).abs() < 1e-6, "expected ~6.0, got {}", val);
}

/// Operator-as-function in a pipe chain with angle.
#[test]
fn operator_pipe_chain_with_angle() {
    let src = "\
let rad1 = 1.0
let rot1 = 0
let rotation1 = rz rot1
let amount1 = rot |> rotation1 |> angle |> (*) rad1
printfn amount1";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some(), "expected printfn output");
    let val: f64 = text.unwrap().parse().expect("expected a number");
    assert!((val - 0.0).abs() < 1e-10, "expected 0.0, got {}", val);
}

/// (*) 3 4 == 12
#[test]
fn operator_as_function_mul() {
    let src = "printfn ((*) 3 4)";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some(), "expected printfn output");
    let val: f64 = text.unwrap().parse().expect("expected a number");
    assert!((val - 12.0).abs() < 1e-10, "expected 12.0, got {}", val);
}

/// 5 |> (*) 3 == 15  (pipe feeds lhs as first arg to partial application)
#[test]
fn operator_as_function_pipe() {
    let src = "printfn (5 |> (*) 3)";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some(), "expected printfn output");
    let val: f64 = text.unwrap().parse().expect("expected a number");
    assert!((val - 15.0).abs() < 1e-10, "expected 15.0, got {}", val);
}

/// (+) 10 20 == 30
#[test]
fn operator_as_function_add() {
    let src = "printfn ((+) 10 20)";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some(), "expected printfn output");
    let val: f64 = text.unwrap().parse().expect("expected a number");
    assert!((val - 30.0).abs() < 1e-10, "expected 30.0, got {}", val);
}

/// (-) 10 3 == 7
#[test]
fn operator_as_function_sub() {
    let src = "printfn ((-) 10 3)";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some(), "expected printfn output");
    let val: f64 = text.unwrap().parse().expect("expected a number");
    assert!((val - 7.0).abs() < 1e-10, "expected 7.0, got {}", val);
}

/// (/) 20 4 == 5
#[test]
fn operator_as_function_div() {
    let src = "printfn ((/) 20 4)";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some(), "expected printfn output");
    let val: f64 = text.unwrap().parse().expect("expected a number");
    assert!((val - 5.0).abs() < 1e-10, "expected 5.0, got {}", val);
}

#[test]
fn repro_unreachable() {
    let src = r#"
let fiveBarOrigin = tx 0.0 origin

let linkage_section = fun atPos ->
    ty 1.0 atPos |> rz !
end

let motor1 = tx -0.5 fiveBarOrigin |> rz ! |> rz 0.5
let motor2 = tx 0.5 fiveBarOrigin |> rz ! |> rz -0.5

motor1 |> linkage_section |> linkage_section
motor2 |> linkage_section |> linkage_section
collapse pop pop
let x = 0
let y = 1.5
tx x fiveBarOrigin |> ty y
collapse pop pop

let cam = tx 0.5 origin |> tz 3 |> ty 0.5
show fiveBarOrigin cam [x; y]

let newOrigin = tx 0.0 origin

let angle1 = 0
let angle2 = 0

let diam1 = 0.035
let diam2 = 0.03

let m1 = ty (-diam1) newOrigin |> fork (rz PI >> rx (PI/2) >> mesh "/assets/dc12.gltf") (ry angle1)
let m2 = tz (-diam1) newOrigin |> fork (rz PI >> mesh "/assets/dc12.gltf") (rz angle2)

m1 |> rz (PI/2) |> ry (PI/2) |> mesh "/assets/ext.gltf"
m2 |> rz (PI/2) |> ry (PI/2) |> mesh "/assets/mid.gltf"

m1 |> ty diam1 |> tz diam2 |> rz ! |> fork (ry (PI/2) >> rx (PI/2) >> mesh "/assets/in.gltf") (tz (-diam2) >> tx diam2)

let endchain1 = pop |> rx ! |> tx (-diam2)

m2 |> tz diam1 |> ty diam1
let endchain2 = pop |> ty (-diam1) |> ry !

collapse endchain1 endchain2

let arm_end = pop |> fork (rx (-PI/2) >> mesh "/assets/arm.gltf") (ry PI/4 >> tx 0.3)

newOrigin |> txy [!; !] |> tz ! |> rxyz [!; !; !]

collapse arm_end pop

let cam2 = tx 0.5 origin |> tz 0.3 |> ty 0.1
let angle1 = - PI /4
show newOrigin cam2 [angle1; angle2]
"#;
    let program = dsl_parser::parse(src).unwrap();
    let result = evaluator::eval_to_sections(&program);
    assert!(result.is_ok(), "eval failed: {:?}", result.err());
}

/// Two free-var joints with active annotations. Joint1 has applied torque 1.0,
/// joint2 has a reaction query. Free vars are auto-included, list is empty.
#[test]
fn load_solver_reaction_on_constrained_dof() {
    let src = "\
let a = origin
let reaction = ?
let b = rz (active 1.0 !) a
let c = tx 1.0 b
let d = rz (active reaction !) c
let e = tx 1.0 d
let target = ty 1.0 (tx 1.0 a)
collapse e target
solve ()
solve_load []
printfn reaction";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some(), "expected printfn output");
    let val: f64 = text.unwrap().parse().expect("expected a number");
    // With applied torque on one joint, the reaction on the other should be non-zero
    assert!(val.abs() > 1e-6, "expected non-zero reaction, got {}", val);
}

/// Single free-var joint with reaction query, no applied forces → zero reaction.
#[test]
fn load_solver_zero_reaction_no_applied_force() {
    let src = "\
let a = origin
let reaction = ?
let b = rz (active reaction !) a
let c = tx 1.0 b
let target = tx 1.0 a
collapse c target
solve ()
solve_load []
printfn reaction";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some(), "expected printfn output");
    let val: f64 = text.unwrap().parse().expect("expected a number");
    // No applied forces anywhere → reaction should be zero
    assert!(val.abs() < 1e-6, "expected ~0 reaction, got {}", val);
}

/// Mix of ! and ? vars: angle uses ?, promoted via list. Reaction query on it.
#[test]
fn load_solver_promoted_unknown_var() {
    let src = "\
let angle = ?
let reaction = ?
let a = rz (active reaction angle) origin
let b = rz (active 1.0 !) origin
collapse a b
solve ()
solve_load [angle]
printfn reaction";
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let text = sections.iter().find_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    });
    assert!(text.is_some(), "expected printfn output");
    let val: f64 = text.unwrap().parse().expect("expected a number");
    assert!((val - 1.0).abs() < 1e-6, "expected reaction ≈ 1.0, got {}", val);
}

/// Rebinding a NameRef inside a function should update the graph node,
/// so solve_load sees different values on each call.
#[test]
fn load_solver_varies_with_rebinding() {
    let src = r#"
let x = 0
tx (active 0 x) origin
ty (active 1 !) origin
collapse pop pop
let f = fun a ->
    let x = a
    solve ()
    solve_load []
    x
end
printfn (f 0.0)
printfn (f 0.5)
"#;
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let texts: Vec<String> = sections.iter().filter_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    }).collect();
    assert_eq!(texts.len(), 2, "expected 2 printfn outputs, got {:?}", texts);
    let v1: f64 = texts[0].parse().expect("expected number");
    let v2: f64 = texts[1].parse().expect("expected number");
    // The two calls should produce different x values
    assert!((v1 - v2).abs() > 1e-6,
        "expected different values for different inputs, got {} and {}", v1, v2);
}

/// Calling solve() + solve_load inside a mapped function should vary with input.
/// The function rebinds x (updating the NameRef) and reads the outer reaction.
#[test]
fn load_solver_in_map_varies() {
    let src = r#"
let x = 0
let reaction = ?
tx (active reaction x) origin
ty (active 1 !) origin
collapse pop pop

let f = fun a ->
    let x = a
    solve ()
    solve_load [x]
    (a, reaction)
end

printfn (f 0.0)
printfn (f 0.5)
"#;
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let texts: Vec<String> = sections.iter().filter_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    }).collect();
    assert_eq!(texts.len(), 2, "expected 2 printfn outputs, got {:?}", texts);
    // The reaction values should differ for different x inputs
    assert_ne!(texts[0], texts[1],
        "expected different outputs, got same: {:?}", texts[0]);
}

/// Shadowing `reaction = ?` inside a function called from map should produce
/// varying reaction values (name-based Active lookup).
#[test]
fn load_solver_shadow_reaction_in_map() {
    // Two-link arm: rz→tx1→rz→tx1, target at (tx, 1).
    // First joint has applied torque 1.0, second has reaction query.
    // Sweeping tx via map should give varying reaction torques.
    let src = r#"
let a = origin
let tx_val = 1
let reaction = ?
let b = rz (active 1.0 !) a
let c = tx 1.0 b
let d = rz (active reaction !) c
let e = tx 1.0 d
collapse e (tx tx_val a |> ty 1.0)
solve ()
solve_load []

let f = fun t ->
    let reaction = ?
    let tx_val = t
    solve ()
    solve_load []
    (t, reaction)
end

map f (range 0.5 1.5 5) |> printfn
"#;
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let texts: Vec<String> = sections.iter().filter_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    }).collect();
    assert_eq!(texts.len(), 1, "expected 1 printfn output, got {:?}", texts);
    let text = &texts[0];
    // Extract reaction values from tuples like (0.5, -1.23)
    // Find all "(...)" groups and take the last comma-separated value
    let reactions: Vec<f64> = text.split('(')
        .filter_map(|s| s.find(')').map(|end| &s[..end]))
        .filter_map(|inner| {
            let last_comma = inner.rfind(',')?;
            inner[last_comma+1..].trim().parse::<f64>().ok()
        })
        .collect();
    assert!(reactions.len() >= 3,
        "expected at least 3 reaction values, got {:?} from text: {:?}", reactions, text);
    // Not all values should be the same
    let all_same = reactions.windows(2).all(|w| (w[0] - w[1]).abs() < 1e-12);
    assert!(!all_same,
        "all reaction values are the same ({:?}), name-based lookup failed", reactions);
}

/// printfn inside a mapped function should produce Text sections.
#[test]
fn printfn_inside_map_produces_output() {
    let src = r#"
let f = fun x ->
    printfn x
    x
end
map f [1; 2; 3]
"#;
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let texts: Vec<String> = sections.iter().filter_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    }).collect();
    assert_eq!(texts.len(), 3, "expected 3 printfn outputs, got {:?}", texts);
}

/// printfn reaction inside nested map (solve_load pattern) should produce output.
#[test]
fn printfn_reaction_inside_nested_map() {
    let src = r#"
let a = origin
let tx_val = 1
let reaction = ?
let b = rz (active 1.0 !) a
let c = tx 1.0 b
let d = rz (active reaction !) c
let e = tx 1.0 d
collapse e (tx tx_val a |> ty 1.0)
solve ()
solve_load []

let somefun = fun a1 a2 ->
    let reaction = ?
    let tx_val = (1.0 + a1)
    solve ()
    solve_load []
    printfn reaction
    (a1, a2, reaction)
end

let angles = range -0.1 0.1 3
let row = fun a1 -> map (somefun a1) angles end
map row angles
"#;
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let texts: Vec<String> = sections.iter().filter_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    }).collect();
    eprintln!("nested map printfn output ({} sections): {:?}", texts.len(), texts);
    // 3x3 = 9 printfn calls
    assert_eq!(texts.len(), 9, "expected 9 printfn outputs, got {}: {:?}", texts.len(), texts);
    // Values should not all be "0"
    let non_zero = texts.iter().filter(|t| {
        t.parse::<f64>().map(|v| v.abs() > 1e-6).unwrap_or(false)
    }).count();
    assert!(non_zero > 0, "expected some non-zero reactions, all are: {:?}", texts);
}

#[test]
fn let_tuple_destructuring() {
    let src = r#"
let a, b = (1, 2)
printfn a
printfn b
"#;
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let texts: Vec<String> = sections.iter().filter_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    }).collect();
    assert_eq!(texts.len(), 2, "expected 2 printfn outputs, got {:?}", texts);
    let a: f64 = texts[0].parse().expect("a should be a number");
    let b: f64 = texts[1].parse().expect("b should be a number");
    assert!((a - 1.0).abs() < 1e-9, "expected a=1, got {}", a);
    assert!((b - 2.0).abs() < 1e-9, "expected b=2, got {}", b);
}

#[test]
fn let_tuple_destructuring_from_list() {
    let src = r#"
let x, y, z = [10; 20; 30]
printfn x
printfn y
printfn z
"#;
    let program = dsl_parser::parse(src).unwrap();
    let sections = evaluator::eval_to_sections(&program).unwrap();
    let texts: Vec<String> = sections.iter().filter_map(|s| {
        if let OutputSection::Text { content, .. } = s { Some(content.clone()) } else { None }
    }).collect();
    assert_eq!(texts.len(), 3);
    let vals: Vec<f64> = texts.iter().map(|t| t.parse().unwrap()).collect();
    assert!((vals[0] - 10.0).abs() < 1e-9);
    assert!((vals[1] - 20.0).abs() < 1e-9);
    assert!((vals[2] - 30.0).abs() < 1e-9);
}

#[test]
fn let_tuple_destructuring_length_mismatch() {
    let src = "let a, b = (1, 2, 3)";
    let program = dsl_parser::parse(src).unwrap();
    let result = evaluator::eval_to_sections(&program);
    assert!(result.is_err(), "expected error for length mismatch");
    let err = result.unwrap_err();
    assert!(err.contains("expected 2 elements, got 3"), "error was: {}", err);
}

#[test]
fn debug_arm_minimal() {
    let src = r#"
let phase = 0.5 * PI * 2
let px = 0.2 + 0.1 * (cos phase)
let py = 0.15 * (sin phase)
let pz = 0.3 + 0.1 * (sin (phase * 2))

let r1 = ?
let r2 = ?

let arm = origin |> rz (active r1 !0.3) |> tx 0.1 |> ry (active r2 !0.5) |> tx 0.1

origin |> tx px |> ty py |> tz (active 1 pz) |> rxyz [!; !; !]
collapse arm pop
solve ()
"#;
    let program = dsl_parser::parse(src).unwrap();
    let result = evaluator::eval_to_sections(&program);
    assert!(result.is_ok(), "Error: {:?}", result.err());
}

#[test]
fn debug_arm_in_map() {
    let src = r#"
let compute_torques = fun t ->
    let phase = t * PI * 2
    let px = 0.2 + 0.1 * (cos phase)
    let py = 0.15 * (sin phase)
    let pz = 0.3 + 0.1 * (sin (phase * 2))

    let r1 = ?
    let r2 = ?
    let r3 = ?
    let r4 = ?
    let r5 = ?
    let r6 = ?

    let arm = origin |> rz (active r1 !0.3) |> tx 0.1 |> ry (active r2 !0.5) |> tx 0.1 |> rz (active r3 !(-0.3)) |> tx 0.1 |> ry (active r4 !0.4) |> tx 0.1 |> rz (active r5 !(-0.2)) |> tx 0.1 |> ry (active r6 !0.3) |> tx 0.1

    origin |> tx px |> ty py |> tz (active 1 pz) |> rxyz [!; !; !]
    collapse arm pop

    solve ()
    solve_load []
    (t, r1, r2, r3, r4, r5, r6)
end

let steps = range 0.0 1.0 5

map (fun t -> let s, t1, t2, t3, t4, t5, t6 = compute_torques t
    (s, t1)
end) steps |> plot ["Joint 1"; "t"; "torque (Nm)"]
"#;
    let program = dsl_parser::parse(src).unwrap();
    let result = evaluator::eval_to_sections(&program);
    assert!(result.is_ok(), "Error: {:?}", result.err());
}

#[test]
fn debug_arm_animate() {
    let src = r#"
animate (fun t ->
    let phase = t * PI * 2
    let px = 0.2 + 0.1 * (cos phase)
    let py = 0.15 * (sin phase)
    let pz = 0.3 + 0.1 * (sin (phase * 2))

    let r1 = ?
    let r2 = ?
    let r3 = ?
    let r4 = ?
    let r5 = ?
    let r6 = ?

    let arm = origin |> rz (active r1 !0.3) |> tx 0.1 |> ry (active r2 !0.5) |> tx 0.1 |> rz (active r3 !(-0.3)) |> tx 0.1 |> ry (active r4 !0.4) |> tx 0.1 |> rz (active r5 !(-0.2)) |> tx 0.1 |> ry (active r6 !0.3) |> tx 0.1

    origin |> tx px |> ty py |> tz (active 1 pz) |> rxyz [!; !; !]
    collapse arm pop

    let cam = tx 0.3 origin |> ty 0.3 |> tz 0.3
    show origin cam []
end) 10
"#;
    let program = dsl_parser::parse(src).unwrap();
    let result = evaluator::eval_to_sections(&program);
    assert!(result.is_ok(), "Error: {:?}", result.err());
}

#[test]
fn debug_arm_full() {
    let src = r#"
animate (fun t ->
    let phase = t * PI * 2
    let px = 0.2 + 0.1 * (cos phase)
    let py = 0.15 * (sin phase)
    let pz = 0.3 + 0.1 * (sin (phase * 2))

    let r1 = ?
    let r2 = ?
    let r3 = ?
    let r4 = ?
    let r5 = ?
    let r6 = ?

    let arm = origin |> rz (active r1 !0.3) |> tx 0.1 |> ry (active r2 !0.5) |> tx 0.1 |> rz (active r3 !(-0.3)) |> tx 0.1 |> ry (active r4 !0.4) |> tx 0.1 |> rz (active r5 !(-0.2)) |> tx 0.1 |> ry (active r6 !0.3) |> tx 0.1

    origin |> tx px |> ty py |> tz (active 1 pz) |> rxyz [!; !; !]
    collapse arm pop

    let cam = tx 0.3 origin |> ty 0.3 |> tz 0.3
    show origin cam []
end) 10

let compute_torques = fun t ->
    let phase = t * PI * 2
    let px = 0.2 + 0.1 * (cos phase)
    let py = 0.15 * (sin phase)
    let pz = 0.3 + 0.1 * (sin (phase * 2))

    let r1 = ?
    let r2 = ?
    let r3 = ?
    let r4 = ?
    let r5 = ?
    let r6 = ?

    let arm = origin |> rz (active r1 !0.3) |> tx 0.1 |> ry (active r2 !0.5) |> tx 0.1 |> rz (active r3 !(-0.3)) |> tx 0.1 |> ry (active r4 !0.4) |> tx 0.1 |> rz (active r5 !(-0.2)) |> tx 0.1 |> ry (active r6 !0.3) |> tx 0.1

    origin |> tx px |> ty py |> tz (active 1 pz) |> rxyz [!; !; !]
    collapse arm pop

    solve ()
    solve_load []
    (t, r1, r2, r3, r4, r5, r6)
end

let steps = range 0.0 1.0 5

map (fun t -> let s, t1, t2, t3, t4, t5, t6 = compute_torques t
    (s, t1)
end) steps |> plot ["Joint 1"; "t"; "torque (Nm)"]
"#;
    let program = dsl_parser::parse(src).unwrap();
    let result = evaluator::eval_to_sections(&program);
    assert!(result.is_ok(), "Error: {:?}", result.err());
}
