use crate::gradient_solver_2::{
    Model, StackItem, SolverState, OperationId, NodeId,
    SolvedModel,
    RuntimeStatus, ValueEntry,
};
use serde::{Serialize, Deserialize};
use std::collections::HashMap;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum CollapseTarget {
    Operation(OperationId),
    Node(NodeId),
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum Operation {
    OneDofRotOp(f64, f64, f64, Option<f64>), // x, y, z, value
    TwoDofRotOp(Option<(f64, f64)>), // value
    ThreeDofRotOp(Option<(f64, f64, f64)>), // value
    OneDofTransOp(f64, f64, f64, Option<f64>, RuntimeStatus), // x, y, z, value, runtime status
    TwoDofTransOp(Option<(f64, f64)>), // value
    ThreeDofTransOp(Option<(f64, f64, f64)>), // value
    Collapse(Option<OperationId>, Option<CollapseTarget>), // Can collapse op into op or op into node
    Tie(Option<OperationId>, Option<NodeId>),
    Compose(Option<OperationId>, Option<OperationId>),
}

#[derive(Serialize, Deserialize)]
pub struct Program {
    pub operations: Vec<Operation>,
}

pub struct ProgramOutput {
    pub model: Model,
    pub stack: Vec<StackItem>,
    pub num_vars: usize,
    pub runtime_val_index_map: HashMap<String, usize>,
}

impl Program {
    /// Evaluate the program by executing all operations and building up a model
    pub fn evaluate(&self, index: usize, solver_state_o: Option<SolverState>) -> Result<ProgramOutput, String> {
        let mut model = Model::new();
        let mut stack: Vec<StackItem> = vec![StackItem::Node(0)]; // Start with origin node
        let mut runtime_val_index_map = HashMap::new();

        // Helper functions to extract IDs from optional params or stack
        let get_op_id = |stack: &mut Vec<StackItem>, opt: &Option<OperationId>, idx: usize| -> Result<OperationId, String> {
            if let Some(op_id) = opt {
                Ok(*op_id)
            } else {
                let item = stack.pop().ok_or_else(|| {
                    format!("Operation {}: stack is empty, expected SolveOp", idx)
                })?;
                match item {
                    StackItem::SolveOp(op_idx) => Ok(OperationId::from(op_idx)),
                    _ => Err(format!("Operation {}: expected SolveOp on stack, got {:?}", idx, item)),
                }
            }
        };

        let get_node_id = |stack: &mut Vec<StackItem>, opt: &Option<NodeId>, idx: usize| -> Result<NodeId, String> {
            if let Some(node_id) = opt {
                Ok(*node_id)
            } else {
                let item = stack.pop().ok_or_else(|| {
                    format!("Operation {}: stack is empty, expected Node", idx)
                })?;
                match item {
                    StackItem::Node(node_idx) => Ok(NodeId::from(node_idx)),
                    _ => Err(format!("Operation {}: expected Node on stack, got {:?}", idx, item)),
                }
            }
        };

        let mut next_var_idx = 0;

        let end_index = index.min(self.operations.len());
        for (idx, op) in self.operations.iter().enumerate().take(end_index) {
            // println!("Operation {}: {:?}, stack size: {}", idx, op, stack.len());
            
            match op {
                Operation::OneDofRotOp(x, y, z, value) => {
                    let value_entry = match value {
                        Some(v) => ValueEntry::ActualValue(*v),
                        None => {
                            let idx = next_var_idx;
                            next_var_idx += 1;
                            ValueEntry::VariableValue(idx)
                        }
                    };
                    let op_idx = model.one_dof_rot(*x, *y, *z, value_entry);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::TwoDofRotOp(value) => {
                    let value_entry = match value {
                        Some((v1, v2)) => (ValueEntry::ActualValue(*v1), ValueEntry::ActualValue(*v2)),
                        None => {
                            let idx1 = next_var_idx;
                            next_var_idx += 1;
                            let idx2 = next_var_idx;
                            next_var_idx += 1;
                            (ValueEntry::VariableValue(idx1), ValueEntry::VariableValue(idx2))
                        }
                    };
                    let op_idx = model.two_dof_rot(value_entry);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::ThreeDofRotOp(value) => {
                    let value_entry = match value {
                        Some((v1, v2, v3)) => (
                            ValueEntry::ActualValue(*v1),
                            ValueEntry::ActualValue(*v2),
                            ValueEntry::ActualValue(*v3)
                        ),
                        None => {
                            let idx1 = next_var_idx;
                            next_var_idx += 1;
                            let idx2 = next_var_idx;
                            next_var_idx += 1;
                            let idx3 = next_var_idx;
                            next_var_idx += 1;
                            (
                                ValueEntry::VariableValue(idx1),
                                ValueEntry::VariableValue(idx2),
                                ValueEntry::VariableValue(idx3)
                            )
                        }
                    };
                    let op_idx = model.three_dof_rot(value_entry);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::OneDofTransOp(x, y, z, value, runtime_status) => {
                    let value_entry = if runtime_status.0 && runtime_status.1.is_some() {
                        // Runtime value with tag - need to map tag to variable index
                        let tag = runtime_status.1.as_ref().unwrap();
                        if let Some(&existing_idx) = runtime_val_index_map.get(tag) {
                            // Reuse existing variable index for this tag
                            ValueEntry::VariableValue(existing_idx)
                        } else {
                            // Create new variable index and map tag to it
                            let var_idx = next_var_idx;
                            next_var_idx += 1;
                            runtime_val_index_map.insert(tag.clone(), var_idx);
                            ValueEntry::VariableValue(var_idx)
                        }
                    } else {
                        // Regular value (fixed or variable without tag)
                        match value {
                            Some(v) => ValueEntry::ActualValue(*v),
                            None => {
                                let idx = next_var_idx;
                                next_var_idx += 1;
                                ValueEntry::VariableValue(idx)
                            }
                        }
                    };
                    let op_idx = model.one_dof_trans(*x, *y, *z, value_entry);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::TwoDofTransOp(value) => {
                    let value_entry = match value {
                        Some((v1, v2)) => (ValueEntry::ActualValue(*v1), ValueEntry::ActualValue(*v2)),
                        None => {
                            let idx1 = next_var_idx;
                            next_var_idx += 1;
                            let idx2 = next_var_idx;
                            next_var_idx += 1;
                            (ValueEntry::VariableValue(idx1), ValueEntry::VariableValue(idx2))
                        }
                    };
                    let op_idx = model.two_dof_trans(value_entry);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::ThreeDofTransOp(value) => {
                    let value_entry = match value {
                        Some((v1, v2, v3)) => (
                            ValueEntry::ActualValue(*v1),
                            ValueEntry::ActualValue(*v2),
                            ValueEntry::ActualValue(*v3)
                        ),
                        None => {
                            let idx1 = next_var_idx;
                            next_var_idx += 1;
                            let idx2 = next_var_idx;
                            next_var_idx += 1;
                            let idx3 = next_var_idx;
                            next_var_idx += 1;
                            (
                                ValueEntry::VariableValue(idx1),
                                ValueEntry::VariableValue(idx2),
                                ValueEntry::VariableValue(idx3)
                            )
                        }
                    };
                    let op_idx = model.three_dof_trans(value_entry);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::Tie(op_id_opt, node_id_opt) => {
                    let op_id = get_op_id(&mut stack, op_id_opt, idx)?;
                    let node_id = get_node_id(&mut stack, node_id_opt, idx)?;
                    let result_op_id = model.tie_operation_to_node(op_id, node_id)?;
                    stack.push(StackItem::SolveOp(result_op_id.index()));
                }
                Operation::Compose(op_id1_opt, op_id2_opt) => {
                    let op_id1 = get_op_id(&mut stack, op_id1_opt, idx)?;
                    let op_id2 = get_op_id(&mut stack, op_id2_opt, idx)?;
                    let result_op_id = model.compose(op_id1, op_id2)?;
                    stack.push(StackItem::SolveOp(result_op_id.index()));
                }
                Operation::Collapse(op1_id_opt, target_opt) => {
                    let op1_id = get_op_id(&mut stack, op1_id_opt, idx)?;
                    
                    // Second element can be either an operation or a node
                    let node_id = if let Some(target) = target_opt {
                        match target {
                            CollapseTarget::Operation(op2_id) => {
                                // Explicit operation ID provided - collapse two operations
                                model.collapse_ops(op1_id, *op2_id)
                            }
                            CollapseTarget::Node(node_id) => {
                                // Explicit node ID provided - collapse operation into node
                                model.collapse_op_into_node(op1_id, *node_id)
                            }
                        }
                    } else {
                        // Try to get from stack - check if it's an operation or node
                        let item = stack.pop().ok_or_else(|| {
                            format!("Operation {}: stack is empty, expected SolveOp or Node", idx)
                        })?;
                        match item {
                            StackItem::SolveOp(op_idx) => {
                                let op2_id = OperationId::from(op_idx);
                                model.collapse_ops(op1_id, op2_id)
                            }
                            StackItem::Node(node_idx) => {
                                let node_id = NodeId::from(node_idx);
                                model.collapse_op_into_node(op1_id, node_id)
                            }
                            _ => return Err(format!("Operation {}: expected SolveOp or Node on stack, got {:?}", idx, item)),
                        }
                    };
                    stack.push(StackItem::Node(node_id.index()));
                }
            }
        }

        // vars is the total count of variables (next_var_idx is the next available index)
        let num_vars = next_var_idx;

        Ok(ProgramOutput {
            model,
            stack,
            num_vars,
            runtime_val_index_map,
        })
    }

    /// Solve partial model
    pub fn solve_partial(&self, index: usize) -> Result<(SolvedModel, Vec<StackItem>), String> {
        let output = self.evaluate(index, None)?;
        let mut model = output.model;
        let initial_values = vec![0.0; output.num_vars];
        let solver_state = model.solve(&initial_values)?; // migh want to add the initial node positions as well.
        let solved_model = SolvedModel::build_from_model(&model, output.num_vars, &solver_state);
        Ok((solved_model, output.stack))    
    }

    /// Evaluate the full program
    pub fn evaluate_full(&self) -> Result<ProgramOutput, String> {
        let output = self.evaluate(self.operations.len(), None)?;
        Ok(output)
    }

    /// Solve the model by evaluating the program and running the solver
    /// FIXME: should make this consistent with the rest
    pub fn solve(&self) -> Result<SolverState, String> {
        let output = self.evaluate_full()?;
        let mut model = output.model;
        let initial_values = vec![0.0; output.num_vars];
        let solver_state = model.solve(&initial_values)?; // migh want to add the initial node positions as well.
        let solved_model = SolvedModel::build_from_model(&model, output.num_vars, &solver_state);
        Ok(solver_state)    
    }

    /// Save the program to a JSON file
    pub fn save(&self, path: &str) -> Result<(), String> {
        let json = serde_json::to_string_pretty(self)
            .map_err(|e| format!("Failed to serialize program: {}", e))?;
        std::fs::write(path, json)
            .map_err(|e| format!("Failed to write file: {}", e))?;
        Ok(())
    }

    /// Load a program from a JSON file
    pub fn load(path: &str) -> Result<Self, String> {
        let json = std::fs::read_to_string(path)
            .map_err(|e| format!("Failed to read file: {}", e))?;
        serde_json::from_str(&json)
            .map_err(|e| format!("Failed to deserialize program: {}", e))
    }
}

