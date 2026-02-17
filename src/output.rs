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
    fn resolve_with_empty_config_returns_valid_nodes() {
        let source = "tx 0.1 origin\nshow origin []";
        let program = crate::dsl_parser::parse(source).unwrap();
        let (sections, snapshots) = crate::evaluator::eval_to_sections(&program).unwrap();

        // Should have a model section
        let model_section = sections.iter().find(|s| matches!(s, OutputSection::Model { .. }));
        assert!(model_section.is_some(), "expected a Model section");

        let (model_id, initial_nodes) = match model_section.unwrap() {
            OutputSection::Model { id, nodes, .. } => (*id, nodes.clone()),
            _ => unreachable!(),
        };

        // Snapshot should exist
        let snapshot = snapshots.get(&model_id).expect("snapshot should exist");

        // Resolve with empty config should produce same nodes
        let config = RuntimeConfig::default();
        let (resolved_nodes, _, _, _) = resolve_with_config(snapshot, &config).unwrap();
        assert_eq!(resolved_nodes.len(), initial_nodes.len());

        // Check first operation node has non-zero position (tx 0.1)
        let op_node = resolved_nodes.iter().find(|n| n.node_type != "position").unwrap();
        let has_nonzero_pos = op_node.transform.pos.iter().any(|v| v.abs() > 1e-6);
        assert!(has_nonzero_pos, "operation node should have non-zero position, got {:?}", op_node.transform.pos);
    }

    #[test]
    fn resolve_with_changed_value_produces_different_transforms() {
        let source = "tx 0.1 origin\nshow origin []";
        let program = crate::dsl_parser::parse(source).unwrap();
        let (_, snapshots) = crate::evaluator::eval_to_sections(&program).unwrap();

        let snapshot = snapshots.get(&0).expect("snapshot 0");

        // Resolve with empty config
        let (nodes_default, _, _, _) = resolve_with_config(snapshot, &RuntimeConfig::default()).unwrap();

        // Find the tx var_id from the operation node
        let op_node = nodes_default.iter().find(|n| n.node_type != "position").unwrap();
        assert!(!op_node.variables.is_empty(), "operation node should have variables");
        let var_id = op_node.variables[0].var_id;

        // Resolve with changed value
        let mut var_values = HashMap::new();
        var_values.insert(var_id, 0.5); // change from 0.1 to 0.5
        let config = RuntimeConfig { free_vars: vec![], var_values };
        let (nodes_changed, _, _, _) = resolve_with_config(snapshot, &config).unwrap();

        let op_default = nodes_default.iter().find(|n| n.node_type != "position").unwrap();
        let op_changed = nodes_changed.iter().find(|n| n.node_type != "position").unwrap();

        assert_ne!(
            op_default.transform.pos, op_changed.transform.pos,
            "transforms should differ: default={:?} changed={:?}",
            op_default.transform.pos, op_changed.transform.pos
        );
    }

    #[test]
    fn collapse_position_nodes_have_correct_transforms() {
        let source = r#"
tz 0.08 origin; dup
ry 0.349 pop
tx -0.1 pop; dup
let arrival = ty 0.02 pop
let roll_op = rx 0.0 pop
tz 0.02 roll_op
let pitch_op = ry 0.0 pop
ry 0.1745329252 pitch_op
let knee = tz 0.5 pop
ry 0.1745329252 knee
tz -0.1 pop
let pistonRef = ty -0.02 pop
three_dof_rotation pistonRef
let pistonOp = tzfree pop
two_dof_rotation pistonOp
collapse arrival pop
solve ()
show origin []
"#;
        let program = crate::dsl_parser::parse(source).unwrap();
        let (sections, _) = crate::evaluator::eval_to_sections(&program).unwrap();
        let model = sections.iter().find(|s| matches!(s, OutputSection::Model { .. })).unwrap();
        if let OutputSection::Model { nodes, .. } = model {
            let pos_nodes: Vec<_> = nodes.iter().filter(|n| n.node_type == "position").collect();
            assert!(pos_nodes.len() >= 2, "expected origin + collapse position node");
            // The collapse node should NOT be at the origin
            let collapse = pos_nodes.iter().find(|n| n.id != 0).expect("collapse node");
            let has_nonzero = collapse.transform.pos.iter().any(|v| v.abs() > 1e-6);
            assert!(has_nonzero, "collapse position node should have non-zero position, got {:?}", collapse.transform.pos);
        }
    }
}
