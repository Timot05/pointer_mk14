use crate::dual::Dual;
use crate::elements::{axes, normalize3, Line};
use crate::gradient_solver::{build_position_node_map, collect_all_var_ids, eval_op};
use crate::model::{Node, System, VarId};
use crate::quaternion::Quaternion;
use crate::rigid_transform::RigidTransform;
use crate::translation::Translation;
use std::collections::HashMap;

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

pub fn build_render_lines_raw(system: &System, constants: &[(VarId, f64)]) -> Vec<Line> {
    let nodes = &system.nodes;
    let chains: Vec<_> = (0..nodes.len()).map(|i| build_chain(nodes, i)).collect();

    let constant_map: HashMap<VarId, f64> = constants.iter().cloned().collect();
    let var_ids: Vec<VarId> = collect_all_var_ids(system)
        .into_iter()
        .filter(|vid| !constant_map.contains_key(vid))
        .collect();
    let var_map: HashMap<VarId, usize> = var_ids
        .iter()
        .copied()
        .enumerate()
        .map(|(i, vid)| (vid, i))
        .collect();
    let pos_map = build_position_node_map(system);

    let zero_values = vec![0.0; var_ids.len() + pos_map.len() * 6];

    let get_value = |var_id: VarId| -> Dual {
        if let Some(&v) = constant_map.get(&var_id) {
            Dual::constant(v)
        } else if let Some(&idx) = var_map.get(&var_id) {
            Dual::constant(zero_values[idx])
        } else {
            Dual::constant(0.0)
        }
    };

    let get_position = |node_id: usize| -> RigidTransform {
        if let Some(&pos_idx) = pos_map.get(&node_id) {
            let o = var_ids.len() + pos_idx * 6;
            RigidTransform::new(
                Quaternion::exp(&[
                    Dual::constant(zero_values[o + 3]),
                    Dual::constant(zero_values[o + 4]),
                    Dual::constant(zero_values[o + 5]),
                ]),
                Translation::new(
                    Dual::constant(zero_values[o]),
                    Dual::constant(zero_values[o + 1]),
                    Dual::constant(zero_values[o + 2]),
                ),
            )
        } else {
            RigidTransform::identity()
        }
    };

    let transforms: Vec<RigidTransform> = (0..nodes.len())
        .map(|i| {
            let (start, ref ops) = chains[i];
            apply_chain(nodes, &get_value, &get_position, start, ops)
        })
        .collect();

    build_render_lines(system, &transforms)
}

fn build_chain(nodes: &[Node], node_id: usize) -> (usize, Vec<usize>) {
    let mut current = node_id;
    let mut ops = Vec::new();
    loop {
        match &nodes[current] {
            Node::Position { .. } => {
                ops.reverse();
                return (current, ops);
            }
            Node::Operation { previous, .. } => {
                ops.push(current);
                current = previous.0;
            }
        }
    }
}

fn apply_chain(
    nodes: &[Node],
    get_value: &impl Fn(VarId) -> Dual,
    get_position: &impl Fn(usize) -> RigidTransform,
    start_node: usize,
    op_nodes: &[usize],
) -> RigidTransform {
    let mut result = get_position(start_node);
    for &op_node_id in op_nodes {
        if let Node::Operation { op_type, .. } = &nodes[op_node_id] {
            result = result.compose(&eval_op(get_value, op_type));
        }
    }
    result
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
