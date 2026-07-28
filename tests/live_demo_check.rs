// Verifies 7_live_demo.dek in both live-demo phases:
//   - phase 1: file as shipped (planar 5 bar active)
//   - phase 2: the live swap — planar block commented out, spherical block uncommented
use pointer_mk14::{dsl_parser, evaluator, output::OutputSection};

const DEK_PATH: &str = "viewer/public/examples/7_live_demo.dek";

fn load_lines() -> Vec<String> {
    std::fs::read_to_string(DEK_PATH)
        .expect("demo file missing")
        .lines()
        .map(|l| l.to_string())
        .collect()
}

fn find_line(lines: &[String], needle: &str) -> usize {
    lines
        .iter()
        .position(|l| l.contains(needle))
        .unwrap_or_else(|| panic!("marker not found: {needle}"))
}

fn uncomment(line: &str) -> String {
    line.strip_prefix("// ").map(|s| s.to_string()).unwrap_or_else(|| line.to_string())
}

/// Comment out the planar block, uncomment the spherical block —
/// the same edit performed live during the demo.
fn swap_to_spherical(lines: &mut Vec<String>) {
    let planar_start = find_line(lines, "Design: normal 5 bar");
    let spherical_start = find_line(lines, "Design: spherical 5 bar");
    let pipeline_header = find_line(lines, "Pipeline: never changes");
    for l in lines[planar_start..spherical_start].iter_mut() {
        if !l.trim().is_empty() {
            *l = format!("// {l}");
        }
    }
    // stop before the `// ====` line directly above the pipeline header
    for l in lines[spherical_start..pipeline_header - 1].iter_mut() {
        *l = uncomment(l);
    }
}

fn run(lines: &[String], label: &str) {
    let src = lines.join("\n");
    let program = dsl_parser::parse(&src).unwrap_or_else(|e| panic!("{label}: parse failed: {e:?}"));
    let sections = evaluator::eval_to_sections(&program)
        .unwrap_or_else(|e| panic!("{label}: eval failed: {e}"));

    let warnings: Vec<_> = sections
        .iter()
        .filter_map(|s| match s {
            OutputSection::Warning { content } => Some(content.clone()),
            _ => None,
        })
        .collect();
    assert!(warnings.is_empty(), "{label}: solver warnings: {warnings:?}");

    let models = sections.iter().filter(|s| matches!(s, OutputSection::Model { .. })).count();
    assert!(models >= 1, "{label}: expected at least one 3d model section");

    let anim = sections.iter().find_map(|s| match s {
        OutputSection::Animation { frames } => Some(frames.len()),
        _ => None,
    });
    assert_eq!(anim, Some(90), "{label}: expected 90 animation frames");

    let surfaces: Vec<_> = sections
        .iter()
        .filter_map(|s| match s {
            OutputSection::SurfacePlot3D { rows, .. } => Some(rows),
            _ => None,
        })
        .collect();
    assert_eq!(surfaces.len(), 2, "{label}: expected two torque surfaces (motor 1 + motor 2)");

    for (i, rows) in surfaces.iter().enumerate() {
        let motor = i + 1;
        assert_eq!(rows.len(), 10, "{label}: motor {motor} surface should have 10 rows");
        assert!(rows.iter().all(|r| r.len() == 10), "{label}: motor {motor} rows should have 10 points");
        let torques: Vec<f64> = rows.iter().flatten().map(|p| p[2]).collect();
        assert!(
            torques.iter().all(|t| t.is_finite()),
            "{label}: motor {motor} torques not finite"
        );
        let max_abs = torques.iter().fold(0.0f64, |m, t| m.max(t.abs()));
        let spread = torques.iter().cloned().fold(f64::MIN, f64::max)
            - torques.iter().cloned().fold(f64::MAX, f64::min);
        assert!(
            max_abs > 1e-6,
            "{label}: motor {motor} torques all ~zero (load not reaching motor): {torques:?}"
        );
        assert!(
            spread > 1e-9,
            "{label}: motor {motor} torque surface is flat: {torques:?}"
        );
    }
}

#[test]
fn planar_phase() {
    let lines = load_lines();
    run(&lines, "planar");
}

#[test]
fn spherical_phase() {
    let mut lines = load_lines();
    swap_to_spherical(&mut lines);
    run(&lines, "spherical");
}
