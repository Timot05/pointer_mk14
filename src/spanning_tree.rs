//! Spanning tree extraction from constraint systems.
//!
//! Given a System with loops (Position nodes having multiple parents),
//! extracts a spanning tree where each node has exactly one parent.

use std::collections::HashSet;

use crate::model::{Node, NodeId, Solved, System};

/// A single edge in the spanning tree
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct TreeEdge {
    pub node: NodeId,
    pub parent: NodeId,
}

/// Result of spanning tree extraction
#[derive(Debug)]
pub struct SpanningTree {
    /// The edges that form the tree (each node's single parent)
    pub edges: Vec<TreeEdge>,
    /// Root node (has no parent)
    pub root: NodeId,
}

/// Extract a spanning tree from a System.
///
/// - `system`: The constraint system (may have loops via Position nodes with multiple parents)
/// - `selected_nodes`: Nodes to prefer when choosing which parent to keep
///
/// For Position nodes with multiple parents, prefers parents that are in `selected_nodes`.
/// Returns a tree structure where each node has exactly one parent.
pub fn extract_spanning_tree(
    system: &System<Solved>,
    selected_nodes: &HashSet<NodeId>,
) -> SpanningTree {
    let mut edges = Vec::new();
    let mut root = NodeId(0); // Default to node 0

    for (idx, (node, _)) in system.nodes.iter().enumerate() {
        let node_id = NodeId(idx);

        match node {
            Node::Position { previous, .. } => {
                if previous.is_empty() {
                    // This is a root node
                    root = node_id;
                } else if previous.len() == 1 {
                    // Single parent, use it
                    edges.push(TreeEdge {
                        node: node_id,
                        parent: previous[0],
                    });
                } else {
                    // Multiple parents - pick the best one
                    let best = pick_best_parent(previous, selected_nodes);
                    edges.push(TreeEdge {
                        node: node_id,
                        parent: best,
                    });
                }
            }
            Node::Operation { previous, .. } => {
                // Operations always have exactly one parent
                edges.push(TreeEdge {
                    node: node_id,
                    parent: *previous,
                });
            }
        }
    }

    SpanningTree { edges, root }
}

/// Pick the best parent from a list, preferring those in selected_nodes.
fn pick_best_parent(parents: &[NodeId], selected_nodes: &HashSet<NodeId>) -> NodeId {
    // First, try to find a parent in selected_nodes
    for &parent in parents {
        if selected_nodes.contains(&parent) {
            return parent;
        }
    }
    // Otherwise, just return the first one
    parents[0]
}

/// Print the spanning tree for debugging
pub fn print_spanning_tree(system: &System<Solved>, tree: &SpanningTree) {
    let get_name = |id: NodeId| -> String {
        system
            .get_node_name(id)
            .map(|s| s.to_string())
            .unwrap_or_else(|| format!("node{}", id.0))
    };

    println!("Spanning Tree (root: {}):", get_name(tree.root));
    for edge in &tree.edges {
        println!("  {} -> {}", get_name(edge.parent), get_name(edge.node));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dual::Dual;
    use crate::model::{OperationType, SolvedValue, VarId};
    use crate::rigid_transform::RigidTransform;
    use crate::translation::Translation as DualTranslation;
    use std::collections::HashMap;

    #[test]
    fn test_extract_spanning_tree() {
        // Build a system with a loop:
        //
        //     origin (0)
        //      /    \
        //  anchor(1) slider(2)
        //      \    /
        //       end(3)
        //
        // end has two parents, creating a loop

        let origin = (
            Node::Position {
                pose: RigidTransform::identity(),
                previous: vec![],
            },
            Some("origin".to_string()),
        );

        let anchor = (
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [1.0, 0.0, 0.0],
                    dist: SolvedValue::Const(VarId(0), 0.0),
                },
                previous: NodeId(0),
            },
            Some("anchor".to_string()),
        );

        let slider = (
            Node::Operation {
                op_type: OperationType::OneDofTrans {
                    axis: [0.0, 0.0, 1.0],
                    dist: SolvedValue::Free(VarId(1), 2.0),
                },
                previous: NodeId(0),
            },
            Some("slider".to_string()),
        );

        let end = (
            Node::Position {
                pose: RigidTransform::from_translation(DualTranslation::new(
                    Dual::constant(0.0),
                    Dual::constant(0.0),
                    Dual::constant(2.0),
                )),
                previous: vec![NodeId(2), NodeId(1)], // Both slider and anchor
            },
            Some("end".to_string()),
        );

        let system = System::new_solved(vec![origin, anchor, slider, end], HashMap::new());

        // Test 1: No preference - should pick first parent (slider, node 2)
        let tree = extract_spanning_tree(&system, &HashSet::new());
        println!("\n=== No preference ===");
        print_spanning_tree(&system, &tree);

        assert_eq!(tree.root, NodeId(0));
        assert_eq!(tree.edges.len(), 3); // anchor, slider, end

        let end_edge = tree.edges.iter().find(|e| e.node == NodeId(3)).unwrap();
        assert_eq!(end_edge.parent, NodeId(2), "Should pick first parent (slider)");

        // Test 2: Prefer anchor - should pick anchor as end's parent
        let prefer_anchor = HashSet::from([NodeId(1)]);
        let tree = extract_spanning_tree(&system, &prefer_anchor);
        println!("\n=== Prefer anchor ===");
        print_spanning_tree(&system, &tree);

        let end_edge = tree.edges.iter().find(|e| e.node == NodeId(3)).unwrap();
        assert_eq!(end_edge.parent, NodeId(1), "Should pick anchor when preferred");

        // Test 3: Prefer slider - should pick slider as end's parent
        let prefer_slider = HashSet::from([NodeId(2)]);
        let tree = extract_spanning_tree(&system, &prefer_slider);
        println!("\n=== Prefer slider ===");
        print_spanning_tree(&system, &tree);

        let end_edge = tree.edges.iter().find(|e| e.node == NodeId(3)).unwrap();
        assert_eq!(end_edge.parent, NodeId(2), "Should pick slider when preferred");
    }
}
