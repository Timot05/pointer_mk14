use crate::elements::Line;
use fidget::context::Tree;

/// Extract start and end 3D points from a Line (origin + direction * length).
fn line_endpoints(line: &Line) -> ([f64; 3], [f64; 3]) {
    let ox = line.origin_dmin[0] as f64;
    let oy = line.origin_dmin[1] as f64;
    let oz = line.origin_dmin[2] as f64;
    let dx = line.dir_dmax[0] as f64;
    let dy = line.dir_dmax[1] as f64;
    let dz = line.dir_dmax[2] as f64;
    let len = line.dir_dmax[3] as f64;

    let start = [ox, oy, oz];
    let end = [ox + dx * len, oy + dy * len, oz + dz * len];
    (start, end)
}

/// Build a capsule SDF between points `a` and `b` with given `radius`.
///
/// Formula:
///   pa = P - A;  ba = B - A
///   h = clamp(dot(pa, ba) / dot(ba, ba), 0, 1)
///   distance = length(pa - h * ba) - radius
fn capsule_sdf(a: [f64; 3], b: [f64; 3], radius: f64) -> Tree {
    let x = Tree::x();
    let y = Tree::y();
    let z = Tree::z();

    // pa = P - A
    let pa_x = x - a[0];
    let pa_y = y - a[1];
    let pa_z = z - a[2];

    // ba = B - A
    let ba_x = b[0] - a[0];
    let ba_y = b[1] - a[1];
    let ba_z = b[2] - a[2];

    // dot(pa, ba)
    let dot_pa_ba = pa_x.clone() * ba_x + pa_y.clone() * ba_y + pa_z.clone() * ba_z;

    // dot(ba, ba)
    let dot_ba_ba = ba_x * ba_x + ba_y * ba_y + ba_z * ba_z;

    // h = clamp(dot(pa, ba) / dot(ba, ba), 0, 1)
    // clamp(x, 0, 1) = min(max(x, 0), 1)
    let h_raw = dot_pa_ba / dot_ba_ba;
    let h = h_raw.max(0.0).min(1.0);

    // diff = pa - h * ba
    let diff_x = pa_x - h.clone() * ba_x;
    let diff_y = pa_y - h.clone() * ba_y;
    let diff_z = pa_z - h * ba_z;

    // length(diff) - radius
    let dist_sq = diff_x.clone() * diff_x + diff_y.clone() * diff_y + diff_z.clone() * diff_z;
    dist_sq.sqrt() - radius
}

/// Convert a slice of `Line` segments into a fidget `Tree` representing
/// the union of capsule SDFs (one per line segment).
///
/// Returns `None` if the input is empty.
pub fn lines_to_tree(lines: &[Line], radius: f64) -> Option<Tree> {
    let mut result: Option<Tree> = None;

    for line in lines {
        let (a, b) = line_endpoints(line);
        // Skip degenerate lines
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let dz = b[2] - a[2];
        if dx * dx + dy * dy + dz * dz < 1e-12 {
            continue;
        }

        let capsule = capsule_sdf(a, b, radius);
        result = Some(match result {
            None => capsule,
            Some(acc) => acc.min(capsule),
        });
    }

    result
}
