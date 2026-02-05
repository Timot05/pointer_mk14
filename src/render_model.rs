use crate::dual::Dual;
use crate::elements::{axes, normalize3, Line};
use crate::model::{Node, System};
use crate::quaternion::Quaternion;
use crate::rigid_transform::RigidTransform;
use crate::translation::Translation;

pub fn build_render_lines(system: &System, transforms: &[RigidTransform]) -> Vec<Line> {
    let mut lines = Vec::new();
    let axis_size = 0.2_f32;

    for (idx, node) in system.nodes.iter().enumerate() {
        match node {
            Node::Position { .. } => {
                let tfm = transforms[idx];
                let origin = translation_to_vec3(&tfm.translation);
                let orientation = rotation_axes(tfm.rotation);
                lines.extend(axes(origin, axis_size, orientation));
            }
            Node::Operation { previous, .. } => {
                let start = translation_to_vec3(&transforms[previous.0].translation);
                let end = translation_to_vec3(&transforms[idx].translation);
                if let Some(line) = line_from_points(start, end) {
                    lines.push(line);
                }
            }
        }
    }

    lines
}

fn translation_to_vec3(t: &Translation) -> [f32; 3] {
    [t.x.value() as f32, t.y.value() as f32, -(t.z.value() as f32)]
}

fn rotation_axes(q: Quaternion) -> [[f32; 3]; 3] {
    let ex = q.rotate(&[
        Dual::constant(1.0),
        Dual::constant(0.0),
        Dual::constant(0.0),
    ]);
    let ey = q.rotate(&[
        Dual::constant(0.0),
        Dual::constant(1.0),
        Dual::constant(0.0),
    ]);
    let ez = q.rotate(&[
        Dual::constant(0.0),
        Dual::constant(0.0),
        Dual::constant(1.0),
    ]);

    [
        [ex[0].value() as f32, ex[1].value() as f32, -(ex[2].value() as f32)],
        [ey[0].value() as f32, ey[1].value() as f32, -(ey[2].value() as f32)],
        [ez[0].value() as f32, ez[1].value() as f32, -(ez[2].value() as f32)],
    ]
}

fn line_from_points(start: [f32; 3], end: [f32; 3]) -> Option<Line> {
    let dir = [end[0] - start[0], end[1] - start[1], end[2] - start[2]];
    let len = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt();
    if len < 1e-6 {
        return None;
    }
    let ndir = normalize3(dir);
    Some(Line {
        origin_dmin: [start[0], start[1], start[2], 0.0],
        dir_dmax: [ndir[0], ndir[1], ndir[2], len],
        color: [0.95, 0.8, 0.3, 1.0],
    })
}
