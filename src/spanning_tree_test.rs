//! Test binary for exploring spanning tree algorithms with petgraph
//!
//! The goal: given a graph with loops (from Position nodes having multiple parents),
//! find a spanning tree that removes redundant constraints.

use petgraph::algo::min_spanning_tree;
use petgraph::data::FromElements;
use petgraph::graph::{DiGraph, NodeIndex, UnGraph};
use petgraph::visit::EdgeRef;
use std::collections::HashSet;

/// Simplified node type for testing
#[derive(Debug, Clone)]
enum TestNode {
    Position { name: String },
    Operation { name: String },
}

/// Edge represents a parent-child relationship
/// In the model: child.previous contains parent
/// So edge direction is: parent -> child (following the kinematic chain)
#[derive(Debug, Clone)]
struct Edge {
    constraint_type: String,
}

/// Build a test graph that mirrors the simple_cantilever test structure:
/// - origin (Position, node 0)
/// - anchor (Operation, node 1) - parent: origin
/// - slider (Operation, node 2) - parent: origin
/// - end (Position, node 3) - parents: slider AND anchor (this creates a loop!)
fn build_test_graph() -> DiGraph<TestNode, Edge> {
    let mut graph = DiGraph::new();

    // Add nodes
    let origin = graph.add_node(TestNode::Position { name: "origin".to_string() });
    let anchor = graph.add_node(TestNode::Operation { name: "anchor".to_string() });
    let slider = graph.add_node(TestNode::Operation { name: "slider".to_string() });
    let end = graph.add_node(TestNode::Position { name: "end".to_string() });

    // Add edges (parent -> child direction)
    // origin -> anchor
    graph.add_edge(origin, anchor, Edge { constraint_type: "OneDofTrans".to_string() });
    // origin -> slider
    graph.add_edge(origin, slider, Edge { constraint_type: "OneDofTrans".to_string() });
    // slider -> end (first parent)
    graph.add_edge(slider, end, Edge { constraint_type: "FixedPosition".to_string() });
    // anchor -> end (second parent - creates the loop!)
    graph.add_edge(anchor, end, Edge { constraint_type: "FixedPosition".to_string() });

    graph
}

/// Build a more complex graph with multiple loops
fn build_complex_graph() -> DiGraph<TestNode, Edge> {
    let mut graph = DiGraph::new();

    // A diamond pattern with an extra cross connection:
    //
    //        origin (0)
    //       /      \
    //      A (1)    B (2)
    //       \      /
    //        C (3)
    //         |
    //        D (4)
    //
    // Plus an extra edge from A -> D creating another loop

    let origin = graph.add_node(TestNode::Position { name: "origin".to_string() });
    let a = graph.add_node(TestNode::Operation { name: "A".to_string() });
    let b = graph.add_node(TestNode::Operation { name: "B".to_string() });
    let c = graph.add_node(TestNode::Position { name: "C".to_string() });
    let d = graph.add_node(TestNode::Position { name: "D".to_string() });

    graph.add_edge(origin, a, Edge { constraint_type: "rot".to_string() });
    graph.add_edge(origin, b, Edge { constraint_type: "rot".to_string() });
    graph.add_edge(a, c, Edge { constraint_type: "fixed".to_string() });
    graph.add_edge(b, c, Edge { constraint_type: "fixed".to_string() }); // loop 1
    graph.add_edge(c, d, Edge { constraint_type: "trans".to_string() });
    graph.add_edge(a, d, Edge { constraint_type: "fixed".to_string() }); // loop 2

    graph
}

/// Use petgraph's min_spanning_tree with weighted edges.
/// Weight edges based on preference: prefer_nodes get weight 0, avoid_nodes get weight 2, others get 1.
fn find_mst_weighted(
    graph: &DiGraph<TestNode, Edge>,
    prefer_nodes: &HashSet<NodeIndex>,
    avoid_nodes: &HashSet<NodeIndex>,
) -> (HashSet<(NodeIndex, NodeIndex)>, HashSet<(NodeIndex, NodeIndex)>) {
    // Build an undirected weighted graph for MST
    // Edge weight = priority based on source node
    let mut weighted: UnGraph<(), i32> = UnGraph::new_undirected();

    // Add all nodes
    for _ in graph.node_indices() {
        weighted.add_node(());
    }

    // Add edges with weights
    let mut original_edges: Vec<(NodeIndex, NodeIndex)> = Vec::new();
    for edge in graph.edge_references() {
        let src = edge.source();
        let tgt = edge.target();
        let weight = if prefer_nodes.contains(&src) || prefer_nodes.contains(&tgt) {
            0 // prefer
        } else if avoid_nodes.contains(&src) || avoid_nodes.contains(&tgt) {
            2 // avoid
        } else {
            1 // neutral
        };
        weighted.add_edge(
            NodeIndex::new(src.index()),
            NodeIndex::new(tgt.index()),
            weight,
        );
        original_edges.push((src, tgt));
    }

    // Compute MST
    let mst: UnGraph<(), i32> = UnGraph::from_elements(min_spanning_tree(&weighted));

    // Find which original edges are in the MST
    let mut tree_edges = HashSet::new();
    let mut removed_edges = HashSet::new();

    for (src, tgt) in original_edges {
        let in_mst = mst
            .find_edge(NodeIndex::new(src.index()), NodeIndex::new(tgt.index()))
            .is_some();
        if in_mst {
            tree_edges.insert((src, tgt));
        } else {
            removed_edges.insert((src, tgt));
        }
    }

    (tree_edges, removed_edges)
}


fn print_graph(graph: &DiGraph<TestNode, Edge>) {
    println!("Graph nodes:");
    for idx in graph.node_indices() {
        let node = &graph[idx];
        let name = match node {
            TestNode::Position { name } => format!("Position({})", name),
            TestNode::Operation { name } => format!("Operation({})", name),
        };
        println!("  {:?}: {}", idx, name);
    }

    println!("\nGraph edges:");
    for edge in graph.edge_references() {
        let src = &graph[edge.source()];
        let tgt = &graph[edge.target()];
        let src_name = match src {
            TestNode::Position { name } | TestNode::Operation { name } => name,
        };
        let tgt_name = match tgt {
            TestNode::Position { name } | TestNode::Operation { name } => name,
        };
        println!(
            "  {:?}: {} -> {} ({})",
            edge.id(),
            src_name,
            tgt_name,
            edge.weight().constraint_type
        );
    }
}

fn print_mst_result(
    graph: &DiGraph<TestNode, Edge>,
    tree_edges: &HashSet<(NodeIndex, NodeIndex)>,
    removed_edges: &HashSet<(NodeIndex, NodeIndex)>,
) {
    println!("Spanning tree edges (kept):");
    for (src, tgt) in tree_edges {
        let src_name = match &graph[*src] {
            TestNode::Position { name } | TestNode::Operation { name } => name,
        };
        let tgt_name = match &graph[*tgt] {
            TestNode::Position { name } | TestNode::Operation { name } => name,
        };
        println!("  {} -> {}", src_name, tgt_name);
    }

    println!("\nRemoved edges (create loops):");
    for (src, tgt) in removed_edges {
        let src_name = match &graph[*src] {
            TestNode::Position { name } | TestNode::Operation { name } => name,
        };
        let tgt_name = match &graph[*tgt] {
            TestNode::Position { name } | TestNode::Operation { name } => name,
        };
        println!("  {} -> {} (LOOP)", src_name, tgt_name);
    }
}

fn main() {
    println!("=== Simple Cantilever Graph ===\n");
    let simple_graph = build_test_graph();
    print_graph(&simple_graph);

    let root = NodeIndex::new(0); // origin
    let slider = NodeIndex::new(2);

    println!("\n--- petgraph MST (prefer slider, avoid origin) ---");
    let prefer = HashSet::from([slider]);
    let avoid = HashSet::from([root]);
    let (tree_edges, removed_edges) = find_mst_weighted(&simple_graph, &prefer, &avoid);
    print_mst_result(&simple_graph, &tree_edges, &removed_edges);

    println!("\n\n=== Complex Graph with Multiple Loops ===\n");
    let complex_graph = build_complex_graph();
    print_graph(&complex_graph);

    println!("\n--- petgraph MST (prefer A, avoid origin) ---");
    let a = NodeIndex::new(1);
    let prefer = HashSet::from([a]);
    let (tree_edges, removed_edges) = find_mst_weighted(&complex_graph, &prefer, &avoid);
    print_mst_result(&complex_graph, &tree_edges, &removed_edges);
}
