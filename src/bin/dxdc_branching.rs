// Will be useful for strings at some point!!

use std::collections::HashMap;

use pointer_mk14::dual::Dual;
use pointer_mk14::gradient_solver::{solve_system, SolveOutput};
use pointer_mk14::model::{ConstraintStatus, Node, NodeId, OperationType, System, VarId, VarRef};
use pointer_mk14::quaternion::Quaternion;
use pointer_mk14::rigid_transform::RigidTransform;

fn normalize3(v: [f64; 3]) -> [f64; 3] {
    let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if n < 1e-12 {
        [1.0, 0.0, 0.0]
    } else {
        [v[0] / n, v[1] / n, v[2] / n]
    }
}

fn rotate_to_world(q: Quaternion, v: [f64; 3]) -> [f64; 3] {
    let v_dual = [Dual::constant(v[0]), Dual::constant(v[1]), Dual::constant(v[2])];
    let r = q.rotate(&v_dual);
    [r[0].value(), r[1].value(), r[2].value()]
}

fn get_dof_directions(
    system: &System,
    transforms: &[RigidTransform],
) -> HashMap<NodeId, ([f64; 3], bool)> {
    let mut out = HashMap::new();
    for (idx, node) in system.nodes.iter().enumerate() {
        let Node::Operation { op_type, previous } = node else {
            continue;
        };
        let parent_rot = transforms[previous.0].rotation;
        let (local_axis, is_trans) = match op_type {
            OperationType::OneDofTrans { axis, .. } => (normalize3(*axis), true),
            OperationType::OneDofRot { axis, .. } => (normalize3(*axis), false),
            OperationType::TwoDofTrans { .. } | OperationType::ThreeDofTrans { .. } => {
                ([1.0, 0.0, 0.0], true)
            }
            OperationType::TwoDofRot { .. } | OperationType::ThreeDofRot { .. } => {
                ([1.0, 0.0, 0.0], false)
            }
        };
        let world_dir = rotate_to_world(parent_rot, local_axis);
        out.insert(NodeId(idx), (world_dir, is_trans));
    }
    out
}

fn virtual_work(
    dof_dirs: &HashMap<NodeId, ([f64; 3], bool)>,
    forces: &[(NodeId, f64)],
    transforms: &[RigidTransform],
) -> f64 {
    let mut total = 0.0;
    for (node_id, magnitude) in forces {
        let Some((dir, is_trans)) = dof_dirs.get(node_id) else {
            continue;
        };
        let t = transforms[node_id.0].log();
        let dot = if *is_trans {
            dir[0] * t[0].value() + dir[1] * t[1].value() + dir[2] * t[2].value()
        } else {
            dir[0] * t[3].value() + dir[1] * t[4].value() + dir[2] * t[5].value()
        };
        total += magnitude * dot;
    }
    total
}

fn eval_work(system: &System, constants: &[(VarId, f64)], forces: &[(NodeId, f64)]) -> (f64, SolveOutput) {
    let output = solve_system(system, constants);
    let dof_dirs = get_dof_directions(system, &output.node_transforms);
    let work = virtual_work(&dof_dirs, forces, &output.node_transforms);
    (work, output)
}

fn grad_work(system: &System, constants: &[(VarId, f64)], forces: &[(NodeId, f64)]) -> Vec<f64> {
    let eps = 1e-4;
    let mut grad = Vec::with_capacity(constants.len());
    for (i, (vid, val)) in constants.iter().enumerate() {
        let mut plus = constants.to_vec();
        plus[i] = (*vid, val + eps);
        let mut minus = constants.to_vec();
        minus[i] = (*vid, val - eps);
        let (w_plus, _) = eval_work(system, &plus, forces);
        let (w_minus, _) = eval_work(system, &minus, forces);
        grad.push((w_plus - w_minus) / (2.0 * eps));
    }
    grad
}

fn main() {
    let nodes = vec![
        Node::Position { previous: vec![] },
        // Branch A: tx var0
        Node::Operation {
            op_type: OperationType::OneDofTrans {
                axis: [1.0, 0.0, 0.0],
                dist: VarRef::Id(VarId(0)),
                constraint_status: ConstraintStatus::Passive,
            },
            previous: NodeId(0),
        },
        // Branch A: ty var5 (extra)
        Node::Operation {
            op_type: OperationType::OneDofTrans {
                axis: [0.0, 1.0, 0.0],
                dist: VarRef::Id(VarId(5)),
                constraint_status: ConstraintStatus::Passive,
            },
            previous: NodeId(1),
        },
        // Branch B: ty const var1 -> rz var2 -> tx var3 -> rz var4
        Node::Operation {
            op_type: OperationType::OneDofTrans {
                axis: [0.0, 1.0, 0.0],
                dist: VarRef::Id(VarId(1)),
                constraint_status: ConstraintStatus::Passive,
            },
            previous: NodeId(0),
        },
        Node::Operation {
            op_type: OperationType::OneDofRot {
                axis: [0.0, 0.0, 1.0],
                angle: VarRef::Id(VarId(2)),
                constraint_status: ConstraintStatus::Passive,
            },
            previous: NodeId(3),
        },
        Node::Operation {
            op_type: OperationType::OneDofTrans {
                axis: [1.0, 0.0, 0.0],
                dist: VarRef::Id(VarId(3)),
                constraint_status: ConstraintStatus::Passive,
            },
            previous: NodeId(4),
        },
        Node::Operation {
            op_type: OperationType::OneDofRot {
                axis: [0.0, 0.0, 1.0],
                angle: VarRef::Id(VarId(4)),
                constraint_status: ConstraintStatus::Passive,
            },
            previous: NodeId(5),
        },
        // Collapse
        Node::Position {
            previous: vec![NodeId(2), NodeId(6)],
        },
    ];

    let system = System::new(nodes, HashMap::new(), HashMap::new());

    let mut constants: Vec<(VarId, f64)> = vec![(VarId(0), 1.0), (VarId(1), 1.0)];

    let forces: Vec<(NodeId, f64)> = vec![(NodeId(5), -1.0)];

    let max_steps = 6;
    for step in 0..max_steps {
        let (work, _output) = eval_work(&system, &constants, &forces);
        println!("newton: step={} work={:.6} constants={:?}", step, work, constants);
        if work.abs() < 1e-6 {
            println!("newton: converged");
            break;
        }
        let grad = grad_work(&system, &constants, &forces);
        let denom: f64 = grad.iter().map(|v| v * v).sum();
        if denom > 1e-12 {
            for (i, (_vid, v)) in constants.iter_mut().enumerate() {
                *v += -grad[i] * work / denom;
            }
        }
    }

    let (work, output) = eval_work(&system, &constants, &forces);
    println!("\nVirtual work = {:.6}", work);

    let dof_dirs = get_dof_directions(&system, &output.node_transforms);
    if let Some((dir, is_trans)) = dof_dirs.get(&NodeId(5)) {
        println!(
            "Node 5 DOF direction (world): [{:.4}, {:.4}, {:.4}] ({})",
            dir[0],
            dir[1],
            dir[2],
            if *is_trans { "translation" } else { "rotation" }
        );
    }
}
