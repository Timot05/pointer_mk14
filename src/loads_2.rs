use std::collections::HashMap;

use crate::dual::Dual;
use crate::rigid_transform::RigidTransform;
// use crate::evaluator::ValueId;
// use crate::gradient_solver_2::OperationId;

// for the moment making this structure independent from the rest of the program

type ValueId = usize;
type NodeId = usize;
type ValueIndex = usize;

type valueVector = Vec<Dual>;


#[derive(Clone)]
pub enum ProgramOperation {
    OneDofRotOp(f64, f64, f64, ValueId), // x, y, z, value
    TwoDofRotOp(ValueId, ValueId), // value
    ThreeDofRotOp(ValueId, ValueId, ValueId), // value
    OneDofTransOp(f64, f64, f64, ValueId), // x, y, z, value
    TwoDofTransOp(ValueId, ValueId), // value
    ThreeDofTransOp(ValueId, ValueId, ValueId), // value
}

enum ValueType {
    FixedValue(ValueIndex),
    VariableValue(ValueIndex),
}

#[derive(Clone)]
enum NodeType {
    OperationNode(OperationStruct),
    CollapseNode(CollapseStruct),
}

#[derive(Clone)]
struct OperationStruct {
    pub operation: ProgramOperation,
    pub previous: NodeId,
}

#[derive(Clone)]
struct CollapseStruct {
    pub previous: Vec<NodeId>,
    pub position: (ValueIndex, ValueIndex, ValueIndex, ValueIndex, ValueIndex, ValueIndex),
}

struct Model {
    node_store: HashMap<NodeId, NodeType>,
    value_store: HashMap<ValueId, ValueType>,
}

// structures for loads

struct root_cluster {
    pub previous: Vec<NodeId>,
    
}

type cluster = (Vec<NodeId>, Option<NodeId>); // fixed operations with optional tail DOF, keyed by last operation id

fn is_value_fixed(model: &Model, value_id: ValueId) -> bool {
    matches!(model.value_store.get(&value_id), Some(ValueType::FixedValue(_)))
}

fn is_operation_fixed(model: &Model, op: &ProgramOperation) -> bool {
    let value_ids: Vec<ValueId> = match op {
        ProgramOperation::OneDofRotOp(_, _, _, v) => vec![*v],
        ProgramOperation::TwoDofRotOp(v1, v2) => vec![*v1, *v2],
        ProgramOperation::ThreeDofRotOp(v1, v2, v3) => vec![*v1, *v2, *v3],
        ProgramOperation::OneDofTransOp(_, _, _, v) => vec![*v],
        ProgramOperation::TwoDofTransOp(v1, v2) => vec![*v1, *v2],
        ProgramOperation::ThreeDofTransOp(v1, v2, v3) => vec![*v1, *v2, *v3],
        ProgramOperation::SixDofPos(v1, v2, v3, v4, v5, v6) => vec![*v1, *v2, *v3, *v4, *v5, *v6],
    };
    value_ids.iter().all(|&v| is_value_fixed(model, v))
}

fn is_node_fixed(model: &Model, node: &NodeType) -> bool {
    match node {
        NodeType::OperationNode(op) => is_operation_fixed(model, &op.operation),
        NodeType::CollapseNode(_) => true,
    }
}

// Build reverse map: node_id -> nodes that have this as their "previous"
fn build_next_map(model: &Model) -> HashMap<NodeId, Vec<NodeId>> {
    let mut next_map: HashMap<NodeId, Vec<NodeId>> = HashMap::new();
    for (&node_id, node) in &model.node_store {
        let prev_ids = match node {
            NodeType::OperationNode(op) => vec![op.previous],
            NodeType::CollapseNode(c) => c.previous.clone(),
        };
        for prev_id in prev_ids {
            next_map.entry(prev_id).or_default().push(node_id);
        }
    }
    next_map
}

fn is_cluster_start(model: &Model, node_id: NodeId) -> bool {
    let Some(node) = model.node_store.get(&node_id) else { return false };
    match node {
        NodeType::CollapseNode(_) => true,
        NodeType::OperationNode(op) => {
            // Start if previous node is variable
            model.node_store.get(&op.previous)
                .map(|prev| !is_node_fixed(model, prev))
                .unwrap_or(true) // no previous = start
        }
    }
}

fn build_cluster(model: &Model, start_id: NodeId, next_map: &HashMap<NodeId, Vec<NodeId>>) -> cluster {
    let mut result = Vec::new();
    let mut current_id = start_id;

    loop {
        let Some(node) = model.node_store.get(&current_id) else { break };
        
        result.push(node.clone());

        // Stop if variable or no next node
        if !is_node_fixed(model, node) {
            break;
        }

        let Some(nexts) = next_map.get(&current_id) else { break };
        if nexts.is_empty() { break }
        
        current_id = nexts[0];
    }

    result
}

fn build_all_clusters(model: &Model) -> Vec<cluster> {
    let next_map = build_next_map(model);
    
    model.node_store.keys()
        .filter(|&&id| is_cluster_start(model, id))
        .map(|&id| build_cluster(model, id, &next_map))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    // Chain: Collapse(0) -> Fixed(1) -> Fixed(2) -> Variable(3) -> Fixed(4)
    // Expected clusters:
    //   - Starting at node 0 (collapse): [0, 1, 2, 3] includes variable as end
    //   - Starting at node 4 (after variable): [4] stops at end
    fn create_test_model() -> Model {
        let value_store = [
            (0, ValueType::FixedValue(0)),
            (1, ValueType::FixedValue(1)),
            (2, ValueType::VariableValue(0)),
        ].into_iter().collect();

        let node_store = [
            (0, NodeType::CollapseNode(CollapseStruct { previous: vec![] })),
            (1, NodeType::OperationNode(OperationStruct {
                operation: ProgramOperation::OneDofRotOp(1.0, 0.0, 0.0, 0), // fixed
                previous: 0,
            })),
            (2, NodeType::OperationNode(OperationStruct {
                operation: ProgramOperation::OneDofTransOp(0.0, 1.0, 0.0, 1), // fixed
                previous: 1,
            })),
            (3, NodeType::OperationNode(OperationStruct {
                operation: ProgramOperation::OneDofRotOp(0.0, 0.0, 1.0, 2), // variable!
                previous: 2,
            })),
            (4, NodeType::OperationNode(OperationStruct {
                operation: ProgramOperation::OneDofTransOp(1.0, 0.0, 0.0, 0), // fixed
                previous: 3,
            })),
        ].into_iter().collect();

        Model { node_store, value_store }
    }

    #[test]
    fn test_is_cluster_start() {
        let model = create_test_model();
        
        assert!(is_cluster_start(&model, 0), "CollapseNode should be start");
        assert!(!is_cluster_start(&model, 1), "Node after collapse is not start");
        assert!(!is_cluster_start(&model, 2), "Node after fixed is not start");
        assert!(!is_cluster_start(&model, 3), "Node after fixed is not start");
        assert!(is_cluster_start(&model, 4), "Node after variable should be start");
    }

    #[test]
    fn test_build_all_clusters() {
        let model = create_test_model();
        let clusters = build_all_clusters(&model);
        
        // Should have 2 clusters
        assert_eq!(clusters.len(), 2);
        
        // Sort by length for consistent testing
        let mut clusters = clusters;
        clusters.sort_by_key(|c| c.len());
        
        // Cluster 1: [4] (length 1)
        assert_eq!(clusters[0].len(), 1);
        
        // Cluster 2: [0, 1, 2, 3] (length 4)
        assert_eq!(clusters[1].len(), 4);
        
        println!("All clusters:");
        for (i, cluster) in clusters.iter().enumerate() {
            print!("  Cluster {}: ", i);
            for node in cluster {
                match node {
                    NodeType::CollapseNode(_) => print!("Collapse "),
                    NodeType::OperationNode(_) => print!("Op "),
                }
            }
            println!();
        }
    }
}