use crate::dual::{self, Dual};
use crate::rigid_transform::{self, RigidTransform};
use crate::translation::Translation as DualTranslation;
use nalgebra::linalg::LU;
use nalgebra::{DMatrix, DVector};

pub type NodeId = usize;
pub type NodeIndex = usize;

#[derive(Clone, Debug)]
pub enum OperationType {
    Free(RigidTransform, String),
    Fixed(RigidTransform),
}

#[derive(Clone, Debug)]
pub enum Node {
    Position {
        pose: RigidTransform,
        previous: Vec<NodeId>,
        name: String,
    },
    Operation {
        op_type: OperationType,
        previous: NodeId,
    },
}

pub struct System {
    pub nodes: Vec<Node>,
}

impl System {
    pub fn new(nodes: Vec<Node>) -> Self {
        Self { nodes }
    }
}

/// Create the list of all input nodes and the list of constraints
pub fn prepare_residual(system: &System) -> (Vec<NodeId>, Vec<(NodeId, NodeId)>) {
    // Free operation nodes
    let free_node_ids: Vec<NodeId> = system
        .nodes
        .iter()
        .enumerate()
        .filter_map(|(node_id, n)| match n {
            Node::Operation { op_type, .. } => match op_type {
                OperationType::Free(_, _) => Some(node_id),
                OperationType::Fixed(_) => None,
            },
            _ => None,
        })
        .collect();

    // Position nodes (excluding origin node 0)
    let position_node_ids: Vec<NodeId> = system
        .nodes
        .iter()
        .enumerate()
        .filter_map(|(node_id, n)| match n {
            Node::Position { .. } if node_id != 0 => Some(node_id),
            _ => None,
        })
        .collect();

    let input_node_ids: Vec<NodeId> = [free_node_ids, position_node_ids].concat();

    // Find ancestors for each node
    let find_ancestors = |node_id: NodeId| -> Vec<NodeId> {
        match &system.nodes[node_id] {
            Node::Position { previous, .. } => previous.clone(),
            Node::Operation { op_type, .. } => {
                match op_type {
                    OperationType::Free(_, _) => vec![node_id],
                    OperationType::Fixed(_) => vec![node_id],
                }
            }
        }
    };

    // Build constraints: for each input node, create constraints with its ancestors
    let constraints: Vec<(NodeId, NodeId)> = input_node_ids
        .iter()
        .flat_map(|&node_id| {
            find_ancestors(node_id)
                .into_iter()
                .map(move |ancestor_id| (node_id, ancestor_id))
        })
        .collect();

    (input_node_ids, constraints)
}

/// Create the names of the residual input variables and the constraint outputs
pub fn name_vectors(
    system: &System,
    vectors: &(Vec<NodeId>, Vec<(NodeId, NodeId)>),
) -> (Vec<String>, Vec<String>) {
    let get_name = |node_id: NodeId| -> String {
        match &system.nodes[node_id] {
            Node::Position { name, .. } => name.clone(),
            Node::Operation { op_type, .. } => match op_type {
                OperationType::Free(_, name) => name.clone(),
                OperationType::Fixed(_) => format!("node{}", node_id),
            },
        }
    };

    let (input_vec, output_vec) = vectors;
    let input_names: Vec<String> = input_vec.iter().map(|&id| get_name(id)).collect();
    let output_names: Vec<String> = output_vec
        .iter()
        .map(|(first, second)| format!("{} - {}", get_name(*first), get_name(*second)))
        .collect();

    (input_names, output_names)
}

/// Get tangent space representation for a node from the input vector
pub fn get_tangent(
    input_vector_ids: &[NodeId],
    input_vector_values: &[Dual],
    id: NodeId,
) -> RigidTransform {
    // Node 0 (origin) is fixed and has no disturbance
    if id == 0 {
        RigidTransform::identity()
    } else {
        match input_vector_ids.iter().position(|&x| x == id) {
            Some(index) => {
                let position = index * 6;
                let tangent = [
                    input_vector_values[position],
                    input_vector_values[position + 1],
                    input_vector_values[position + 2],
                    input_vector_values[position + 3],
                    input_vector_values[position + 4],
                    input_vector_values[position + 5],
                ];
                RigidTransform::from_tangent(&tangent)
            }
            None => panic!("Node {} not found in input_vector_ids", id),
        }
    }
}

/// Get exact position of a node (without disturbances)
pub fn get_pos_exact(system: &System, node_id: NodeId) -> RigidTransform {
    match &system.nodes[node_id] {
        Node::Position { pose, .. } => *pose,
        Node::Operation { op_type, previous } => {
            let prev_pos = get_pos_exact(system, *previous);
            match op_type {
                OperationType::Free(tfm, _) | OperationType::Fixed(tfm) => {
                    prev_pos.compose(tfm)
                }
            }
        }
    }
}

/// Get position with disturbances applied
pub fn get_pos_disturbed(
    system: &System,
    disturbed_tfms: &dyn Fn(NodeId) -> RigidTransform,
    node_id: NodeId,
) -> RigidTransform {
    match &system.nodes[node_id] {
        Node::Position { pose, .. } => pose.compose(&disturbed_tfms(node_id)),
        Node::Operation { op_type, previous } => match op_type {
            OperationType::Free(tfm, _) => {
                let last_tfm = get_pos_exact(system, *previous).compose(tfm);
                last_tfm.compose(&disturbed_tfms(node_id))
            }
            OperationType::Fixed(tfm) => {
                get_pos_disturbed(system, disturbed_tfms, *previous).compose(tfm)
            }
        },
    }
}

/// Get position at the tail (after the operation/disturbance)
pub fn get_pos_disturbed_tail(
    system: &System,
    disturbed_tfms: &dyn Fn(NodeId) -> RigidTransform,
    node_id: NodeId,
) -> RigidTransform {
    match &system.nodes[node_id] {
        Node::Position { pose, .. } => pose.compose(&disturbed_tfms(node_id)),
        Node::Operation { op_type, previous } => {
            let prev_pos = get_pos_disturbed(system, disturbed_tfms, *previous);
            match op_type {
                OperationType::Free(tfm, _) | OperationType::Fixed(tfm) => prev_pos.compose(tfm),
            }
        }
    }
}

/// Build disturbance vector from input vector IDs and disturbance function
pub fn build_disturbance_vector(
    input_vector_ids: &[NodeId],
    disturbances: &dyn Fn(NodeId) -> RigidTransform,
) -> Vec<Dual> {
    input_vector_ids
        .iter()
        .flat_map(|&id| {
            let log = disturbances(id).log();
            vec![log[0], log[1], log[2], log[3], log[4], log[5]]
        })
        .collect()
}

/// Get zero vector for input vector IDs
pub fn get_zero_vector(input_vector_ids: &[NodeId]) -> Vec<Dual> {
    vec![Dual::constant(0.0); 6 * input_vector_ids.len()]
}

/// Build residual function
pub fn build_residual<'a>(
    system: &'a System,
    input_vector_ids: &'a [NodeId],
    constraints: &'a [(NodeId, NodeId)],
) -> impl Fn(&[Dual]) -> Vec<Dual> + 'a {
    move |q: &[Dual]| -> Vec<Dual> {
        let get_tangent_fn = |id: NodeId| get_tangent(input_vector_ids, q, id);
        let get_tail = |node_id| get_pos_disturbed_tail(system, &get_tangent_fn, node_id);
        let get_disturbed = |node_id| get_pos_disturbed(system, &get_tangent_fn, node_id);

        constraints
            .iter()
            .flat_map(|(first, second)| {
                let error = rigid_transform::error_between(&get_tail(*first), &get_disturbed(*second));
                vec![error[0], error[1], error[2], error[3], error[4], error[5]]
            })
            .collect()
    }
}

/// Solve for Lagrange multipliers (reaction loads)
pub fn solve_lagrange_multipliers(
    jacobian: &[Vec<f64>],
    generalized_forces: &[f64],
) -> Result<Vec<f64>, String> {
    if jacobian.is_empty() {
        return Ok(Vec::new());
    }

    let rows = jacobian.len();
    let cols = jacobian[0].len();

    if generalized_forces.len() != cols {
        return Err(format!(
            "expected {} generalized forces, got {}",
            cols,
            generalized_forces.len()
        ));
    }

    // Check if all rows have the same length
    if jacobian.iter().any(|row| row.len() != cols) {
        return Err("jacobian rows have inconsistent lengths".to_string());
    }

    // Build matrix from jacobian
    let mut data = Vec::with_capacity(rows * cols);
    for row in jacobian {
        data.extend_from_slice(row);
    }

    let j_mat = DMatrix::from_row_slice(rows, cols, &data);
    let jt = j_mat.transpose();

    // Compute lhs = J * J^T
    let lhs = &j_mat * &jt;

    // Compute rhs = -J * q
    let q_vec = DVector::from_iterator(cols, generalized_forces.iter().copied());
    let rhs = -(&j_mat * &q_vec);

    // Solve linear system: lhs * lambda = rhs
    let lu = LU::new(lhs.clone());
    match lu.solve(&rhs) {
        Some(lambda) => {
            // Check residual
            let residual = &lhs * &lambda - &rhs;
            let residual_norm = residual.norm();
            if residual_norm < 1e-9 {
                Ok(lambda.iter().copied().collect())
            } else {
                Err(format!("invalid solution, residual = {}", residual_norm))
            }
        }
        None => Err("failed to solve for reaction loads".to_string()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_disturbances_functions() {
        // Build the system
        let origin = Node::Position {
            pose: RigidTransform::identity(),
            previous: vec![],
            name: "origin".to_string(),
        };

        let op1 = Node::Operation {
            op_type: OperationType::Free(
                RigidTransform::from_translation(DualTranslation::new(
                    Dual::constant(1.0),
                    Dual::constant(0.0),
                    Dual::constant(0.0),
                )),
                "op1".to_string(),
            ),
            previous: 0,
        };

        let opfixed = Node::Operation {
            op_type: OperationType::Fixed(RigidTransform::from_translation(
                DualTranslation::new(
                    Dual::constant(0.0),
                    Dual::constant(1.0),
                    Dual::constant(0.0),
                ),
            )),
            previous: 1,
        };

        let op2 = Node::Operation {
            op_type: OperationType::Free(
                RigidTransform::from_translation(DualTranslation::new(
                    Dual::constant(0.0),
                    Dual::constant(0.0),
                    Dual::constant(1.0),
                )),
                "op2".to_string(),
            ),
            previous: 2,
        };

        let cap = Node::Position {
            pose: RigidTransform::from_translation(DualTranslation::new(
                Dual::constant(1.0),
                Dual::constant(1.0),
                Dual::constant(1.0),
            )),
            previous: vec![3],
            name: "cap".to_string(),
        };

        let system = System::new(vec![origin, op1, opfixed, op2, cap]);

        // Test the disturbance functions
        let disturbed_tfms_fn = |node_id: NodeId| -> RigidTransform {
            match node_id {
                4 => RigidTransform::from_translation(DualTranslation::new(
                    Dual::constant(0.0),
                    Dual::constant(0.0),
                    Dual::constant(-1.0),
                )),
                3 => RigidTransform::from_translation(DualTranslation::new(
                    Dual::constant(0.0),
                    Dual::constant(-1.0),
                    Dual::constant(0.0),
                )),
                1 => RigidTransform::from_translation(DualTranslation::new(
                    Dual::constant(0.0),
                    Dual::constant(1.0),
                    Dual::constant(0.0),
                )),
                0 => RigidTransform::from_translation(DualTranslation::new(
                    Dual::constant(0.0),
                    Dual::constant(0.0),
                    Dual::constant(1.0),
                )),
                _ => panic!("Unexpected node, got: {}", node_id),
            }
        };

        let actual_tfm = get_pos_exact(&system, 3);
        let disturbed_tfm = get_pos_disturbed(&system, &disturbed_tfms_fn, 3);
        let disturbed_tfm_tail = get_pos_disturbed_tail(&system, &disturbed_tfms_fn, 3);

        println!("actual_tfm: {:?}", actual_tfm.translation);
        println!("disturbed_tfm: {:?}", disturbed_tfm.translation);
        println!("disturbed_tfm_tail: {:?}", disturbed_tfm_tail.translation);

        let cap_tfm = get_pos_exact(&system, 4);
        let cap_disturbed_tfm = get_pos_disturbed(&system, &disturbed_tfms_fn, 4);

        println!("cap_tfm: {:?}", cap_tfm.translation);
        println!("cap_disturbed_tfm: {:?}", cap_disturbed_tfm.translation);

        // Build the input vector
        let (input_vector_ids, constraints) = prepare_residual(&system);
        let (input_names, output_names) = name_vectors(&system, &(input_vector_ids.clone(), constraints.clone()));

        let input_vector = build_disturbance_vector(&input_vector_ids, &disturbed_tfms_fn);

        // Build the residual
        let residual_fn = build_residual(&system, &input_vector_ids, &constraints);

        let res = residual_fn(&input_vector);

        // Print the residual
        for (i, name) in output_names.iter().enumerate() {
            print!("constraint for {}", name);
            let position = i * 6;
            for j in 0..6 {
                print!(" {:8.4}", res[position + j].value());
            }
            println!();
        }

        // Build the jacobian
        println!("Testing jacobian...");
        let zero_vector = get_zero_vector(&input_vector_ids);
        let res = residual_fn(&zero_vector);
        let jacobian = dual::jacobian(&residual_fn, &zero_vector)
            .expect("Failed to compute jacobian");

        for (i, name) in output_names.iter().enumerate() {
            print!("constraint for {}", name);
            let position = i * 6;
            for j in 0..6 {
                print!(" {:8.4}", res[position + j].value());
            }
            println!();
        }

        // Generate column labels (input DOFs)
        let dof_names = ["x", "y", "z", "rx", "ry", "rz"];
        let column_labels: Vec<String> = input_names
            .iter()
            .flat_map(|name| {
                dof_names
                    .iter()
                    .map(move |dof| format!("{}_{}", name, dof))
            })
            .collect();

        // Generate row labels (constraint DOFs)
        let row_labels: Vec<String> = output_names
            .iter()
            .flat_map(|name| {
                dof_names
                    .iter()
                    .map(move |dof| format!("{}_{}", name, dof))
            })
            .collect();

        println!("Jacobian shape: {}x{}", jacobian.len(), jacobian[0].len());
        println!("Column labels: {:?}", column_labels);
        println!("Row labels: {:?}", row_labels);

        // Finally, test the lagrange solver
        let disturbed_tfms_fn2 = |node_id: NodeId| -> RigidTransform {
            match node_id {
                4 => RigidTransform::from_translation(DualTranslation::new(
                    Dual::constant(0.0),
                    Dual::constant(0.0),
                    Dual::constant(1.0),
                )),
                _ => RigidTransform::identity(),
            }
        };

        let generalized_forces: Vec<f64> = build_disturbance_vector(&input_vector_ids, &disturbed_tfms_fn2)
            .iter()
            .map(|d| d.value())
            .collect();

        let solution = solve_lagrange_multipliers(&jacobian, &generalized_forces)
            .expect("Failed to solve for Lagrange multipliers");

        for (i, name) in output_names.iter().enumerate() {
            print!("constraint for {}", name);
            let position = i * 6;
            for j in 0..6 {
                print!(" {:8.4}", solution[position + j]);
            }
            println!();
        }
    }

    #[test]
    fn test_disturbances() {
        test_disturbances_functions();
    }
}
