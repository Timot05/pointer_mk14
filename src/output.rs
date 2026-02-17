use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

use crate::dual::Dual;
use crate::gradient_solver::eval_op;
use crate::model::{Node, NodeId, OperationType, System, VarId};
use crate::rigid_transform::RigidTransform;

#[derive(Clone, Debug, Serialize)]
#[serde(tag = "type")]
pub enum OutputSection {
    #[serde(rename = "text")]
    Text {
        content: String,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        verbose: bool,
    },
    #[serde(rename = "3d")]
    Model {
        id: usize,
        nodes: Vec<ModelNode>,
        variables: Vec<ModelVariable>,
        controls: Vec<ModelVariable>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        meshes: Vec<MeshAttachmentOutput>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        camera: Option<NodeTransform>,
    },
    #[serde(rename = "plot")]
    Plot {
        points: Vec<[f64; 2]>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        labels: Option<Vec<String>>,
    },
    #[serde(rename = "plot3d")]
    Plot3D {
        points: Vec<[f64; 3]>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        labels: Option<Vec<String>>,
    },
    #[serde(rename = "surface3d")]
    SurfacePlot3D {
        rows: Vec<Vec<[f64; 3]>>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        labels: Option<Vec<String>>,
    },
    #[serde(rename = "animation")]
    Animation { frames: Vec<AnimationFrame> },
}

#[derive(Clone, Debug, Serialize)]
pub struct AnimationFrame {
    pub nodes: Vec<ModelNode>,
    pub meshes: Vec<MeshAttachmentOutput>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub camera: Option<NodeTransform>,
}

#[derive(Clone, Debug)]
pub struct ModelSnapshot {
    pub system: System<VarId>,
    pub all_values: HashMap<VarId, f64>,
    pub free_vars: HashSet<VarId>,
    pub node_spans: HashMap<NodeId, Vec<(usize, usize)>>,
    pub control_var_ids: Vec<(VarId, String)>,
    pub mesh_attachments: Vec<MeshAttachmentOutput>,
    pub root_filter: Option<NodeId>,
}

#[derive(Deserialize, Default, Debug)]
pub struct RuntimeConfig {
    #[serde(default)]
    pub free_vars: Vec<usize>,
    #[serde(default)]
    pub var_values: HashMap<usize, f64>,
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
    pub var_id: usize,
    pub label: String,
    pub name: String,
    pub status: String,
    pub value: f64,
}

#[derive(Clone, Debug, Serialize)]
pub struct MeshAttachmentOutput {
    pub url: String,
    pub node_id: usize,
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

fn op_type_name(op: &OperationType<VarId>) -> &'static str {
    match op {
        OperationType::OneDofRot { .. } => "one_dof_rot",
        OperationType::TwoDofRot { .. } => "two_dof_rot",
        OperationType::ThreeDofRot { .. } => "three_dof_rot",
        OperationType::OneDofTrans { .. } => "one_dof_trans",
        OperationType::TwoDofTrans { .. } => "two_dof_trans",
        OperationType::ThreeDofTrans { .. } => "three_dof_trans",
    }
}

fn op_var_ids_with_labels(op: &OperationType<VarId>) -> Vec<(&'static str, &VarId)> {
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

pub fn collect_downstream(nodes: &[Node<VarId>], root: NodeId) -> HashSet<usize> {
    let mut included = HashSet::new();
    included.insert(root.0);
    for i in (root.0 + 1)..nodes.len() {
        let dominated = match &nodes[i] {
            Node::Position { previous } => previous.iter().any(|p| included.contains(&p.0)),
            Node::Operation { previous, .. } => included.contains(&previous.0),
        };
        if dominated {
            included.insert(i);
        }
    }
    included
}

pub fn build_3d_section(
    system: &System<VarId>,
    values: &HashMap<VarId, f64>,
    free_vars: &HashSet<VarId>,
    node_spans: &HashMap<NodeId, Vec<(usize, usize)>>,
    root_filter: Option<NodeId>,
) -> (Vec<ModelNode>, Vec<ModelVariable>) {
    let nodes = &system.nodes;

    let get_value = |var_id: VarId| -> Dual {
        values
            .get(&var_id)
            .copied()
            .map(Dual::constant)
            .unwrap_or_else(|| Dual::constant(0.0))
    };

    // Compute transforms in node-index order (which is topological: every
    // node's parent always has a smaller index).
    let mut transforms: Vec<RigidTransform> = Vec::with_capacity(nodes.len());
    for (i, node) in nodes.iter().enumerate() {
        let tfm = match node {
            Node::Position { previous } => {
                if let Some(prev_id) = previous.first() {
                    transforms[prev_id.0].clone()
                } else {
                    RigidTransform::identity()
                }
            }
            Node::Operation { op_type, previous } => {
                transforms[previous.0].clone().compose(&eval_op(&get_value, op_type))
            }
        };
        transforms.push(tfm);
        debug_assert_eq!(transforms.len(), i + 1);
    }

    let included = root_filter.map(|root| collect_downstream(nodes, root));

    let mut model_nodes = Vec::with_capacity(nodes.len());
    for (idx, node) in nodes.iter().enumerate() {
        if let Some(ref set) = included {
            if !set.contains(&idx) {
                continue;
            }
        }
        let (node_type, previous, node_variables) = match node {
            Node::Position { .. } => ("position".to_string(), None, Vec::new()),
            Node::Operation { op_type, previous } => {
                let vars: Vec<NodeVariable> = op_var_ids_with_labels(op_type)
                    .into_iter()
                    .map(|(label, &vid)| {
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
                            var_id: vid.0,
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

    for (idx, node) in nodes.iter().enumerate() {
        if let Some(ref set) = included {
            if !set.contains(&idx) {
                continue;
            }
        }
        if let Node::Operation { op_type, .. } = node {
            let ids: Vec<&VarId> = match op_type {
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

            for &vid in ids {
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

    (model_nodes, model_variables)
}

pub fn compute_node_transform(
    system: &System<VarId>,
    values: &HashMap<VarId, f64>,
    node_id: NodeId,
) -> NodeTransform {
    let nodes = &system.nodes;

    let get_value = |var_id: VarId| -> Dual {
        values
            .get(&var_id)
            .copied()
            .map(Dual::constant)
            .unwrap_or_else(|| Dual::constant(0.0))
    };

    // Compute transforms up to and including node_id
    let mut transforms: Vec<RigidTransform> = Vec::with_capacity(node_id.0 + 1);
    for (_i, node) in nodes.iter().enumerate().take(node_id.0 + 1) {
        let tfm = match node {
            Node::Position { previous } => {
                if let Some(prev_id) = previous.first() {
                    transforms[prev_id.0].clone()
                } else {
                    RigidTransform::identity()
                }
            }
            Node::Operation { op_type, previous } => {
                transforms[previous.0].clone().compose(&eval_op(&get_value, op_type))
            }
        };
        transforms.push(tfm);
    }

    transform_from_rigid(&transforms[node_id.0])
}

pub fn resolve_with_config(
    snapshot: &ModelSnapshot,
    config: &RuntimeConfig,
) -> Result<(Vec<ModelNode>, Vec<ModelVariable>, Vec<ModelVariable>, Vec<MeshAttachmentOutput>), String> {
    let mut values = snapshot.all_values.clone();
    let mut free_vars = snapshot.free_vars.clone();

    // Apply config: add free vars by VarId
    for &id in &config.free_vars {
        free_vars.insert(VarId(id));
    }

    // Apply config: set absolute values by VarId
    for (&id, &val) in &config.var_values {
        values.insert(VarId(id), val);
    }

    // Build constants: values where VarId is NOT in free_vars
    let constants: Vec<(VarId, f64)> = values
        .iter()
        .filter(|(vid, _)| !free_vars.contains(vid))
        .map(|(&vid, &val)| (vid, val))
        .collect();

    let solved = crate::gradient_solver::solve_system(&snapshot.system, &constants);
    if !solved.converged {
        return Err("solver did not converge".into());
    }

    // Merge solved values
    for (&vid, &val) in &solved.values {
        values.insert(vid, val);
    }

    let (nodes, variables) = build_3d_section(&snapshot.system, &values, &free_vars, &snapshot.node_spans, snapshot.root_filter);

    let controls = build_controls(&snapshot.control_var_ids, &values, &free_vars);

    let meshes = if let Some(root) = snapshot.root_filter {
        let included = collect_downstream(&snapshot.system.nodes, root);
        snapshot.mesh_attachments.iter().filter(|m| included.contains(&m.node_id)).cloned().collect()
    } else {
        snapshot.mesh_attachments.clone()
    };

    Ok((nodes, variables, controls, meshes))
}

pub fn build_controls(
    control_var_ids: &[(VarId, String)],
    values: &HashMap<VarId, f64>,
    free_vars: &HashSet<VarId>,
) -> Vec<ModelVariable> {
    control_var_ids
        .iter()
        .map(|(vid, name)| {
            let value = values.get(vid).copied().unwrap_or(0.0);
            let status = if free_vars.contains(vid) {
                if values.contains_key(vid) { "solved" } else { "free" }
            } else {
                "const"
            };
            ModelVariable {
                id: vid.0,
                name: name.clone(),
                status: status.to_string(),
                value,
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[ignore = "depends on old model system (show/resolve_with_config)"]
    fn resolve_with_empty_config_returns_valid_nodes() {
        // Stubbed: requires show + ModelSnapshot which are not yet implemented
    }

    #[test]
    #[ignore = "depends on old model system (show/resolve_with_config)"]
    fn resolve_with_changed_value_produces_different_transforms() {
        // Stubbed: requires show + ModelSnapshot which are not yet implemented
    }

    #[test]
    #[ignore = "depends on old model system (solve/show)"]
    fn collapse_position_nodes_have_correct_transforms() {
        // Stubbed: requires solve + show which are not yet implemented
    }
}
