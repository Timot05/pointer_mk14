#![allow(dead_code)]

use std::collections::{HashMap, HashSet};

use crate::model::{
    Constraint, ConstraintStore, KinematicLoop, KinematicLoopGroup, Model, Operation, OperationStore,
    PosValueStore, PositionId, PreCompilationValueType, ResidualFn, ValueId,
};

#[derive(Clone, Debug)]
pub struct RotOp {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub value_index: Option<usize>,
    pub const_mag: Option<f64>,
}

#[derive(Clone, Debug)]
pub struct TransOp {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub value_index: Option<usize>,
    pub const_mag: Option<f64>,
}

#[derive(Clone, Debug)]
pub enum SolveOp {
    RotOp(RotOp),
    TransOp(TransOp),
}

pub fn process_chain(
    predecessor_list: &[PositionId],
    model: &Model,
    value_id_to_index: &HashMap<ValueId, usize>,
) -> Vec<SolveOp> {
    let mut solve_ops = Vec::new();

    for pos_id in predecessor_list {
        let pos = model
            .positions
            .get(pos_id)
            .ok_or_else(|| format!("posid {} not found", pos_id))
            .unwrap();

        // Process the single operation in the current position
        if let Some(op_id) = &pos.current {
            let op = model
                .operations
                .get(op_id)
                .ok_or_else(|| format!("operation {} not found", op_id))
                .unwrap();

            // Get the magnitude value ID
            let mag_id = match op {
                Operation::Translation(t) => &t.mag,
                Operation::Rotation(r) => &r.mag,
            };

            // Determine if this is a variable (in value_id_to_index) or a constant
            let (value_index, const_mag) = if let Some(&index) = value_id_to_index.get(mag_id) {
                // Variable - use the index from the map
                (Some(index), None)
            } else {
                // Constant - get value from physical_values
                let phys_value = model
                    .physical_values
                    .get(mag_id)
                    .ok_or_else(|| format!("value {} not found in physical_values", mag_id))
                    .unwrap();

                match &phys_value.value.0 {
                    PreCompilationValueType::Set(value) => (None, Some(*value)),
                    _ => panic!(
                        "Constant value {} must be Set, but found {:?}",
                        mag_id, phys_value.value.0
                    ),
                }
            };

            // Convert operation to SolveOp
            match op {
                Operation::Rotation(r) => {
                    solve_ops.push(SolveOp::RotOp(RotOp {
                        x: r.x,
                        y: r.y,
                        z: r.z,
                        value_index,
                        const_mag,
                    }));
                }
                Operation::Translation(t) => {
                    solve_ops.push(SolveOp::TransOp(TransOp {
                        x: t.x,
                        y: t.y,
                        z: t.z,
                        value_index,
                        const_mag,
                    }));
                }
            }
        }
    }

    solve_ops
}

/// Get all constraints from the constraint store.
pub fn find_collapse_positions(constraint_store: &ConstraintStore) -> Vec<Constraint> {
    constraint_store.values().cloned().collect()
}

/// Walk each branch back to the root and return the two suffixes that diverge after
/// their last common ancestor.
pub fn accumulate_pos_until_common_ancestor(
    pos1: &PositionId,
    pos2: &PositionId,
    pos_store: &PosValueStore,
) -> Result<(Vec<PositionId>, Vec<PositionId>), String> {
    fn build_root_first_chain(start: &PositionId, pos_store: &PosValueStore) -> Vec<PositionId> {
        let mut chain = Vec::new();
        let mut current = start.clone();

        loop {
            chain.push(current.clone());
            match pos_store.get(&current).and_then(|pos| pos.prev.clone()) {
                Some(prev) => current = prev,
                None => break,
            }
        }

        chain.reverse();
        chain
    }

    fn walk(
        c1: &[PositionId],
        c2: &[PositionId],
        last_common: Option<PositionId>,
    ) -> Result<(Vec<PositionId>, Vec<PositionId>), String> {
        match (c1, c2) {
            ([head1, tail1 @ ..], [head2, tail2 @ ..]) if head1 == head2 => {
                walk(tail1, tail2, Some(head1.clone()))
            }
            _ => match last_common {
                Some(_) => Ok((c1.to_vec(), c2.to_vec())),
                None => Err("No common ancestor found".to_string()),
            },
        }
    }

    let chain1 = build_root_first_chain(pos1, pos_store);
    let chain2 = build_root_first_chain(pos2, pos_store);
    walk(&chain1, &chain2, None)
}

/// Collect the unique value IDs referenced by a chain of positions.
pub fn get_all_chain_value_ids(
    chain: &[PositionId],
    pos_store: &PosValueStore,
    op_store: &OperationStore,
) -> Vec<ValueId> {
    let mut value_ids = Vec::new();
    let mut seen = HashSet::new();

    for pos_id in chain {
        if let Some(pos) = pos_store.get(pos_id) {
            if let Some(op_id) = &pos.current {
                if let Some(value_id) = op_store.get(op_id).map(|op| match op {
                    Operation::Translation(t) => t.mag.clone(),
                    Operation::Rotation(r) => r.mag.clone(),
                }) {
                    if seen.insert(value_id.clone()) {
                        value_ids.push(value_id);
                    }
                }
            }
        }
    }

    value_ids
}

/// Collect the union of value IDs referenced by two chains.
pub fn get_all_chain_pair_value_ids(
    chains: (&[PositionId], &[PositionId]),
    pos_store: &PosValueStore,
    op_store: &OperationStore,
) -> Vec<ValueId> {
    let mut value_ids = get_all_chain_value_ids(chains.0, pos_store, op_store);
    let mut second = get_all_chain_value_ids(chains.1, pos_store, op_store);
    value_ids.reserve(second.len());
    for value in second.drain(..) {
        if !value_ids.contains(&value) {
            value_ids.push(value);
        }
    }
    value_ids
}

/// Union-Find helper for clustering positions/loops that share value IDs.
struct UnionFind {
    parent: HashMap<PositionId, PositionId>,
    rank: HashMap<PositionId, usize>,
}

impl UnionFind {
    fn new() -> Self {
        Self {
            parent: HashMap::new(),
            rank: HashMap::new(),
        }
    }

    fn find(&mut self, x: &PositionId) -> PositionId {
        let parent = self
            .parent
            .entry(x.clone())
            .or_insert_with(|| x.clone())
            .clone();
        if parent != *x {
            let root = self.find(&parent);
            self.parent.insert(x.clone(), root.clone());
            root
        } else {
            parent
        }
    }

    fn union(&mut self, a: &PositionId, b: &PositionId) {
        let root_a = self.find(a);
        let root_b = self.find(b);
        if root_a == root_b {
            return;
        }

        let rank_a = *self.rank.get(&root_a).unwrap_or(&0);
        let rank_b = *self.rank.get(&root_b).unwrap_or(&0);

        if rank_a < rank_b {
            self.parent.insert(root_a, root_b.clone());
        } else if rank_a > rank_b {
            self.parent.insert(root_b, root_a.clone());
        } else {
            self.parent.insert(root_b.clone(), root_a.clone());
            self.rank.insert(root_a, rank_a + 1);
        }
    }
}

/// Group positions whose chains share at least one value ID.
pub fn cluster_positions_by_shared_values(
    pos_value_map: &HashMap<PositionId, Vec<ValueId>>,
) -> Vec<(Vec<PositionId>, Vec<ValueId>)> {
    let mut value_to_positions: HashMap<ValueId, Vec<PositionId>> = HashMap::new();
    for (pos_id, value_ids) in pos_value_map {
        for value_id in value_ids {
            value_to_positions
                .entry(value_id.clone())
                .or_default()
                .push(pos_id.clone());
        }
    }

    let mut uf = UnionFind::new();
    for positions in value_to_positions.values() {
        for window in positions.windows(2) {
            if let [a, b] = window {
                uf.union(a, b);
            }
        }
    }

    let mut clusters: HashMap<PositionId, Vec<PositionId>> = HashMap::new();
    for pos_id in pos_value_map.keys() {
        let root = uf.find(pos_id);
        clusters.entry(root).or_default().push(pos_id.clone());
    }

    let mut result: Vec<(Vec<PositionId>, Vec<ValueId>)> = clusters
        .into_iter()
        .map(|(_root, mut positions)| {
            positions.sort();
            let mut seen_values = HashSet::new();
            let mut cluster_values = Vec::new();
            for pos_id in &positions {
                if let Some(values) = pos_value_map.get(pos_id) {
                    for value in values {
                        if seen_values.insert(value.clone()) {
                            cluster_values.push(value.clone());
                        }
                    }
                }
            }
            (positions, cluster_values)
        })
        .collect();

    result.sort_by(|a, b| a.0[0].cmp(&b.0[0]));
    result
}

/// Build the raw kinematic loops based on constraints.
pub fn build_loops(
    pos_store: &PosValueStore,
    op_store: &OperationStore,
    constraint_store: &ConstraintStore,
) -> Result<Vec<KinematicLoop>, String> {
    let constraints = find_collapse_positions(constraint_store);
    constraints
        .into_iter()
        .map(|constraint| {
            let (head_chain, other_chain) =
                accumulate_pos_until_common_ancestor(&constraint.pos1, &constraint.pos2, pos_store)?;

            let head_value_ids = get_all_chain_value_ids(&head_chain, pos_store, op_store);
            let other_value_ids = get_all_chain_value_ids(&other_chain, pos_store, op_store);

            Ok(KinematicLoop {
                head_predecessor: head_chain,
                other_predecessor: other_chain,
                head_value_ids,
                other_value_ids,
                constraint_type: constraint.constraint_type,
            })
        })
        .collect()
}

fn default_compile_residual_builder(_loops: &[KinematicLoop], value_ids: &[ValueId]) -> ResidualFn {
    let output_len = value_ids.len();
    Box::new(move |_| vec![0.0; output_len])
}

fn default_runtime_residual_builder(_loops: &[KinematicLoop], value_ids: &[ValueId]) -> ResidualFn {
    let output_len = value_ids.len();
    Box::new(move |_| vec![0.0; output_len])
}

/// Convenience wrapper that builds loop groups with a zero residual function.
pub fn build_loop_groups(loops: &[KinematicLoop]) -> Vec<KinematicLoopGroup> {
    build_loop_groups_with_residual_builder(
        loops,
        default_compile_residual_builder,
        default_runtime_residual_builder,
    )
}

/// Cluster loops by shared value IDs and construct groups with a caller-supplied residual builder.
pub fn build_loop_groups_with_residual_builder<F, G>(
    loops: &[KinematicLoop],
    compile_residual_builder: F,
    runtime_residual_builder: G,
) -> Vec<KinematicLoopGroup>
where
    F: Fn(&[KinematicLoop], &[ValueId]) -> ResidualFn,
    G: Fn(&[KinematicLoop], &[ValueId]) -> ResidualFn,
{
    let mut loop_value_map: HashMap<PositionId, Vec<ValueId>> = HashMap::new();

    for (idx, loop_) in loops.iter().enumerate() {
        let mut all_values = Vec::new();
        all_values.extend(loop_.head_value_ids.iter().cloned());
        all_values.extend(loop_.other_value_ids.iter().cloned());
        all_values.sort();
        all_values.dedup();
        loop_value_map.insert(format!("loop_{idx}"), all_values);
    }

    let clusters = cluster_positions_by_shared_values(&loop_value_map);

    clusters
        .into_iter()
        .map(|(cluster_ids, cluster_values)| {
            let cluster_loops: Vec<KinematicLoop> = cluster_ids
                .iter()
                .map(|id| {
                    let idx = id
                        .strip_prefix("loop_")
                        .expect("cluster id should have loop_ prefix")
                        .parse::<usize>()
                        .expect("loop index should parse");
                    loops[idx].clone()
                })
                .collect();

            let value_id_to_index = cluster_values
                .iter()
                .enumerate()
                .map(|(idx, value)| (value.clone(), idx))
                .collect();

            let compile_residual_fn = compile_residual_builder(&cluster_loops, &cluster_values);
            let runtime_residual_fn = runtime_residual_builder(&cluster_loops, &cluster_values);

            KinematicLoopGroup {
                loops: cluster_loops,
                compile_residual_fn,
                runtime_residual_fn,
                value_id_to_index,
            }
        })
        .collect()
}
