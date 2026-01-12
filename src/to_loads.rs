// use crate::evaluator::{ProgramNodeId, ProgramStore, NodeFromProgram, ProgramOperation, RuntimeStatus};
// use std::collections::{HashMap, HashSet, VecDeque};

// type RigidClusterId = usize;
// type FlexibleClusterId = usize;

// pub struct RigidCluster {
//     pub id: RigidClusterId,
//     pub origin_id: ProgramNodeId,
//     pub operations: Vec<ProgramNodeId>,
// }

// pub struct FlexibleCluster {
//     pub id: FlexibleClusterId,
//     pub operations: Vec<ProgramNodeId>,
// }

// pub struct ClusteringResult {
//     pub rigid_clusters: Vec<RigidCluster>,
//     pub flexible_clusters: Vec<FlexibleCluster>,
// }

// /// Helper to check if a ValueType has Set status
// fn is_set(value: &(Option<f64>, RuntimeStatus)) -> bool {
//     matches!(value.1, RuntimeStatus::Set)
// }

// /// Determines if a node is rigid (all operations have Set status) or flexible (any operation has Free status)
// fn is_node_rigid(node: &NodeFromProgram) -> bool {
//     node.program_operation.as_ref().map_or(true, |op| {
//         match op {
//             ProgramOperation::OneDofRotOp(_, _, _, v) | ProgramOperation::OneDofTransOp(_, _, _, v) => is_set(v),
//             ProgramOperation::TwoDofRotOp(v1, v2) | ProgramOperation::TwoDofTransOp(v1, v2) => {
//                 is_set(v1) && is_set(v2)
//             }
//             ProgramOperation::ThreeDofRotOp(v1, v2, v3) | ProgramOperation::ThreeDofTransOp(v1, v2, v3) => {
//                 is_set(v1) && is_set(v2) && is_set(v3)
//             }
//         }
//     })
// }

// /// Builds a bidirectional adjacency list from the node graph, filtering by node type
// fn build_adjacency_list(
//     store: &ProgramStore,
//     node_rigidity: &HashMap<ProgramNodeId, bool>,
//     only_rigid: bool,
// ) -> HashMap<ProgramNodeId, HashSet<ProgramNodeId>> {
//     let mut adj: HashMap<ProgramNodeId, HashSet<ProgramNodeId>> = HashMap::new();
    
//     // Build bidirectional edges: if node A has previous nodes [B, C], then A ↔ B and A ↔ C
//     // But only include edges where both nodes match the desired type (rigid or flexible)
//     for node in &store.nodes {
//         let node_is_rigid = *node_rigidity.get(&node.id).unwrap_or(&true);
        
//         if (only_rigid && !node_is_rigid) || (!only_rigid && node_is_rigid) {
//             continue;
//         }
        
//         for &prev_id in &node.previous {
//             let prev_is_rigid = *node_rigidity.get(&prev_id).unwrap_or(&true);
            
//             // Only add edge if both nodes match the desired type
//             if (only_rigid && prev_is_rigid) || (!only_rigid && !prev_is_rigid) {
//                 adj.entry(node.id).or_insert_with(HashSet::new).insert(prev_id);
//                 adj.entry(prev_id).or_insert_with(HashSet::new).insert(node.id);
//             }
//         }
//     }
    
//     adj
// }

// /// Finds all nodes in a connected component starting from a given node
// fn find_connected_component(
//     start: ProgramNodeId,
//     adj: &HashMap<ProgramNodeId, HashSet<ProgramNodeId>>,
//     visited: &mut HashSet<ProgramNodeId>,
// ) -> Vec<ProgramNodeId> {
//     let mut component = Vec::new();
//     let mut queue = VecDeque::from([start]);
    
//     while let Some(node_id) = queue.pop_front() {
//         component.push(node_id);
//         if let Some(neighbors) = adj.get(&node_id) {
//             for &neighbor in neighbors {
//                 if visited.insert(neighbor) {
//                     queue.push_back(neighbor);
//                 }
//             }
//         }
//     }
    
//     component
// }

// /// Clusters nodes in a ProgramStore into rigid and flexible clusters
// pub fn cluster_nodes(store: &ProgramStore) -> ClusteringResult {
//     let node_rigidity: HashMap<ProgramNodeId, bool> = store.nodes
//         .iter()
//         .map(|node| (node.id, is_node_rigid(node)))
//         .collect();
    
//     // Build separate adjacency lists for rigid and flexible nodes
//     let rigid_adj = build_adjacency_list(store, &node_rigidity, true);
//     let flexible_adj = build_adjacency_list(store, &node_rigidity, false);
    
//     let mut visited_rigid = HashSet::new();
//     let mut visited_flexible = HashSet::new();
//     let mut rigid_clusters = Vec::new();
//     let mut flexible_clusters = Vec::new();
    
//     // Find rigid clusters (only connecting through rigid nodes)
//     for node in &store.nodes {
//         let is_rigid = *node_rigidity.get(&node.id).unwrap_or(&true);
        
//         if !is_rigid || !visited_rigid.insert(node.id) {
//             continue;
//         }
        
//         let component = find_connected_component(node.id, &rigid_adj, &mut visited_rigid);
        
//         if !component.is_empty() {
//             let origin_id = component
//                 .iter()
//                 .find(|&&id| store.nodes.get(id).map_or(false, |n| n.program_operation.is_none()))
//                 .copied()
//                 .unwrap_or(component[0]);
            
//             let operations: Vec<_> = component.into_iter().filter(|&id| id != origin_id).collect();
            
//             rigid_clusters.push(RigidCluster {
//                 id: rigid_clusters.len(),
//                 origin_id,
//                 operations,
//             });
//         }
//     }
    
//     // Find flexible clusters (only connecting through flexible nodes)
//     for node in &store.nodes {
//         let is_rigid = *node_rigidity.get(&node.id).unwrap_or(&true);
        
//         if is_rigid || !visited_flexible.insert(node.id) {
//             continue;
//         }
        
//         let component = find_connected_component(node.id, &flexible_adj, &mut visited_flexible);
        
//         if !component.is_empty() {
//             flexible_clusters.push(FlexibleCluster {
//                 id: flexible_clusters.len(),
//                 operations: component,
//             });
//         }
//     }
    
//     ClusteringResult { rigid_clusters, flexible_clusters }
// }
