use serde::Serialize;
use std::collections::{HashMap, HashSet};

use crate::dual::Dual;
use crate::gradient_solver::{build_position_node_map, collect_all_var_ids, eval_op};
use crate::model::{Node, OperationType, System, VarId, VarRef};
use crate::quaternion::Quaternion;
use crate::rigid_transform::RigidTransform;
use crate::translation::Translation;

#[derive(Clone, Debug, Serialize)]
#[serde(tag = "type")]
pub enum OutputSection {
    #[serde(rename = "text")]
    Text { content: String },
    #[serde(rename = "3d")]
    View3D {
        nodes: Vec<ModelNode>,
        variables: Vec<ModelVariable>,
    },
}

#[derive(Clone, Debug, Serialize)]
pub struct ModelNode {
    pub id: usize,
    pub name: Option<String>,
    pub node_type: String,
    pub previous: Option<usize>,
    pub transform: NodeTransform,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub spans: Vec<[usize; 2]>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub variables: Vec<NodeVariable>,
}

#[derive(Clone, Debug, Serialize)]
pub struct NodeTransform {
    pub pos: [f64; 3],
    pub quat: [f64; 4], // [w, x, y, z] scalar-first
}

#[derive(Clone, Debug, Serialize)]
pub struct ModelVariable {
    pub id: usize,
    pub name: String,
    pub status: String,
    pub value: f64,
}

#[derive(Clone, Debug, Serialize)]
pub struct NodeVariable {
    pub label: String,
    pub name: String,
    pub status: String,
    pub value: f64,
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

fn transform_from_rigid(tfm: &RigidTransform) -> NodeTransform {
    NodeTransform {
        pos: [
            tfm.translation.x.value(),
            tfm.translation.y.value(),
            tfm.translation.z.value(),
        ],
        quat: [
            tfm.rotation.w.value(),
            tfm.rotation.x.value(),
            tfm.rotation.y.value(),
            tfm.rotation.z.value(),
        ],
    }
}

fn op_type_name(op: &OperationType) -> &'static str {
    match op {
        OperationType::OneDofRot { .. } => "one_dof_rot",
        OperationType::TwoDofRot { .. } => "two_dof_rot",
        OperationType::ThreeDofRot { .. } => "three_dof_rot",
        OperationType::OneDofTrans { .. } => "one_dof_trans",
        OperationType::TwoDofTrans { .. } => "two_dof_trans",
        OperationType::ThreeDofTrans { .. } => "three_dof_trans",
    }
}

fn op_var_refs_with_labels(op: &OperationType) -> Vec<(&'static str, &VarRef)> {
    match op {
        OperationType::OneDofRot { angle, .. } => vec![("angle", angle)],
        OperationType::OneDofTrans { dist, .. } => vec![("dist", dist)],
        OperationType::TwoDofRot { a, b, .. } | OperationType::TwoDofTrans { a, b, .. } => {
            vec![("a", a), ("b", b)]
        }
        OperationType::ThreeDofRot { a, b, c, .. } | OperationType::ThreeDofTrans { a, b, c, .. } => {
            vec![("a", a), ("b", b), ("c", c)]
        }
    }
}

fn var_id_from_ref(var: &VarRef) -> VarId {
    match var {
        VarRef::Id(id) => *id,
        VarRef::Name(name) => panic!("Unresolved VarRef::Name('{}') in output", name),
    }
}

pub fn build_3d_section(
    system: &System,
    values: &HashMap<VarId, f64>,
    free_vars: &HashSet<VarId>,
    node_spans: &HashMap<crate::model::NodeId, Vec<(usize, usize)>>,
) -> OutputSection {
    let nodes = &system.nodes;
    let chains: Vec<_> = (0..nodes.len()).map(|i| build_chain(nodes, i)).collect();

    let var_ids: Vec<VarId> = collect_all_var_ids(system);
    let var_map: HashMap<VarId, usize> = var_ids
        .iter()
        .copied()
        .enumerate()
        .map(|(i, vid)| (vid, i))
        .collect();
    let pos_map = build_position_node_map(system);

    let zero_values = vec![0.0; var_ids.len() + pos_map.len() * 6];

    let get_value = |var_id: VarId| -> Dual {
        values
            .get(&var_id)
            .copied()
            .map(Dual::constant)
            .or_else(|| var_map.get(&var_id).map(|&idx| Dual::constant(zero_values[idx])))
            .unwrap_or_else(|| Dual::constant(0.0))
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

    let mut model_nodes = Vec::with_capacity(nodes.len());
    for (idx, node) in nodes.iter().enumerate() {
        let (node_type, previous, node_variables) = match node {
            Node::Position { .. } => ("position".to_string(), None, Vec::new()),
            Node::Operation { op_type, previous } => {
                let vars: Vec<NodeVariable> = op_var_refs_with_labels(op_type)
                    .into_iter()
                    .map(|(label, var_ref)| {
                        let vid = var_id_from_ref(var_ref);
                        let name = system
                            .get_var_name(vid)
                            .map(|s| s.to_string())
                            .unwrap_or_default();
                        let value = values.get(&vid).copied().unwrap_or(0.0);
                        let status = if free_vars.contains(&vid) {
                            "free"
                        } else {
                            "const"
                        };
                        NodeVariable {
                            label: label.to_string(),
                            name,
                            status: status.to_string(),
                            value,
                        }
                    })
                    .collect();
                (op_type_name(op_type).to_string(), Some(previous.0), vars)
            }
        };

        let node_id = crate::model::NodeId(idx);
        model_nodes.push(ModelNode {
            id: idx,
            name: system.get_node_name(node_id).map(|s| s.to_string()),
            node_type,
            previous,
            transform: transform_from_rigid(&transforms[idx]),
            spans: node_spans.get(&node_id).cloned().unwrap_or_default().iter().map(|&(s, e)| [s, e]).collect(),
            variables: node_variables,
        });
    }

    // Extract variables
    let mut model_variables = Vec::new();
    let mut seen_vars: HashSet<usize> = HashSet::new();

    for node in nodes {
        if let Node::Operation { op_type, .. } = node {
            let refs: Vec<&VarRef> = match op_type {
                OperationType::OneDofRot { angle, .. } => vec![angle],
                OperationType::OneDofTrans { dist, .. } => vec![dist],
                OperationType::TwoDofRot { a, b, .. } | OperationType::TwoDofTrans { a, b, .. } => {
                    vec![a, b]
                }
                OperationType::ThreeDofRot { a, b, c, .. }
                | OperationType::ThreeDofTrans { a, b, c, .. } => {
                    vec![a, b, c]
                }
            };

            for var_ref in refs {
                let vid = var_id_from_ref(var_ref);
                if !seen_vars.insert(vid.0) {
                    continue;
                }

                let name = system
                    .get_var_name(vid)
                    .map(|s| s.to_string())
                    .unwrap_or_default();
                if name.is_empty() {
                    continue;
                }

                let value = values.get(&vid).copied().unwrap_or(0.0);
                let status = if free_vars.contains(&vid) {
                    if values.contains_key(&vid) {
                        "solved"
                    } else {
                        "free"
                    }
                } else {
                    "const"
                };

                model_variables.push(ModelVariable {
                    id: vid.0,
                    name,
                    status: status.to_string(),
                    value,
                });
            }
        }
    }

    OutputSection::View3D {
        nodes: model_nodes,
        variables: model_variables,
    }
}
