use std::collections::{HashMap, HashSet};

use crate::model::{Node, OperationType, Solved, SolvedValue, System, Unsolved, Value, VarId};

pub struct RuntimeConfig {
    pub free_vars: Vec<String>,
    pub vars_offset: HashMap<String, f64>,
}

fn count_free_values(system: &System<Solved>) -> usize {
    system
        .nodes
        .iter()
        .map(|(node, _)| {
            if let Node::Operation { op_type, .. } = node {
                match op_type {
                    OperationType::OneDofRot { angle, .. }
                    | OperationType::OneDofTrans { dist: angle, .. } => {
                        matches!(angle, SolvedValue::Free(_)) as usize
                    }
                    OperationType::TwoDofRot { a, b } | OperationType::TwoDofTrans { a, b } => {
                        matches!(a, SolvedValue::Free(_)) as usize
                            + matches!(b, SolvedValue::Free(_)) as usize
                    }
                    OperationType::ThreeDofRot { a, b, c }
                    | OperationType::ThreeDofTrans { a, b, c } => {
                        matches!(a, SolvedValue::Free(_)) as usize
                            + matches!(b, SolvedValue::Free(_)) as usize
                            + matches!(c, SolvedValue::Free(_)) as usize
                    }
                }
            } else {
                0
            }
        })
        .sum()
}

pub fn prepare_runtime_solve(
    system: &System<Solved>,
    runtime_config: &RuntimeConfig,
) -> Result<System<Unsolved>, String> {
    let mut ordered_vars: Vec<(VarId, String)> = system
        .var_names
        .iter()
        .map(|(var_id, name)| (*var_id, name.clone()))
        .collect();
    ordered_vars.sort_by_key(|(var_id, _)| var_id.0);

    let all_names: HashSet<&str> = ordered_vars
        .iter()
        .map(|(_, name)| name.as_str())
        .collect();
    for name in &runtime_config.free_vars {
        if !all_names.contains(name.as_str()) {
            return Err(format!("runtime free var '{name}' not found in system var_names"));
        }
    }
    for name in runtime_config.vars_offset.keys() {
        if !all_names.contains(name.as_str()) {
            return Err(format!(
                "runtime offset var '{name}' not found in system var_names"
            ));
        }
    }

    let free_value_count = count_free_values(system);
    if free_value_count != ordered_vars.len() {
        return Err(format!(
            "cannot map solved free values to var names: found {free_value_count} free values, but {} named vars",
            ordered_vars.len()
        ));
    }

    let free_name_set: HashSet<&str> = runtime_config
        .free_vars
        .iter()
        .map(|name| name.as_str())
        .collect();

    let mut var_iter = ordered_vars.into_iter();
    let mut next_var = || -> Result<(VarId, String), String> {
        var_iter.next().ok_or_else(|| {
            "ran out of var names while mapping solved free values".to_string()
        })
    };

    let mut map_value = |value: &SolvedValue| -> Result<Value, String> {
        match value {
            SolvedValue::Set(v) => Ok(Value::Const(*v)),
            SolvedValue::Free(v) => {
                let (var_id, name) = next_var()?;
                if free_name_set.contains(name.as_str()) {
                    Ok(Value::Var(var_id))
                } else {
                    let offset = runtime_config.vars_offset.get(&name).copied().unwrap_or(0.0);
                    Ok(Value::Const(v + offset))
                }
            }
        }
    };

    let mut nodes = Vec::with_capacity(system.nodes.len());
    for (node, name) in &system.nodes {
        let new_node = match node {
            Node::Position { previous, .. } => Node::Position {
                pose: (),
                previous: previous.clone(),
            },
            Node::Operation { op_type, previous } => {
                let new_op = match op_type {
                    OperationType::OneDofRot { axis, angle } => OperationType::OneDofRot {
                        axis: *axis,
                        angle: map_value(angle)?,
                    },
                    OperationType::TwoDofRot { a, b } => OperationType::TwoDofRot {
                        a: map_value(a)?,
                        b: map_value(b)?,
                    },
                    OperationType::ThreeDofRot { a, b, c } => OperationType::ThreeDofRot {
                        a: map_value(a)?,
                        b: map_value(b)?,
                        c: map_value(c)?,
                    },
                    OperationType::OneDofTrans { axis, dist } => OperationType::OneDofTrans {
                        axis: *axis,
                        dist: map_value(dist)?,
                    },
                    OperationType::TwoDofTrans { a, b } => OperationType::TwoDofTrans {
                        a: map_value(a)?,
                        b: map_value(b)?,
                    },
                    OperationType::ThreeDofTrans { a, b, c } => OperationType::ThreeDofTrans {
                        a: map_value(a)?,
                        b: map_value(b)?,
                        c: map_value(c)?,
                    },
                };
                Node::Operation {
                    op_type: new_op,
                    previous: *previous,
                }
            }
        };
        nodes.push((new_node, name.clone()));
    }

    if var_iter.next().is_some() {
        return Err("unused var names remain after mapping solved free values".to_string());
    }

    let var_names = system
        .var_names
        .iter()
        .filter(|(_, name)| free_name_set.contains(name.as_str()))
        .map(|(var_id, name)| (*var_id, name.clone()))
        .collect();

    Ok(System::new_unsolved(nodes, var_names))
}
