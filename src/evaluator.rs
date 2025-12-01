use crate::gradient_solver_2::{
    Model, NodeId, OperationId, RuntimeStatus, SolvedModel, SolverResult, StackItem, ValueEntry,
};
use serde::{Deserialize, Serialize};
use std::cell::RefCell;
use std::collections::HashMap;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum CollapseTarget {
    Operation(OperationId),
    Node(NodeId),
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum Operation {
    OneDofRotOp(f64, f64, f64, Option<f64>), // x, y, z, value
    TwoDofRotOp(Option<(f64, f64)>),         // value
    ThreeDofRotOp(Option<(f64, f64, f64)>),  // value
    OneDofTransOp(f64, f64, f64, Option<f64>, RuntimeStatus), // x, y, z, value, runtime status
    TwoDofTransOp(Option<(f64, f64)>),       // value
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
    pub offsets_from_solve: Vec<f64>, // offset to apply from the solved values
}

type RuntimeValValueMap = HashMap<String, f64>;

impl Program {
    /// Evaluate the program by executing all operations and building up a model
    pub fn evaluate(
        &self,
        index: usize,
        solver_result_o: Option<SolverResult>,
    ) -> Result<ProgramOutput, String> {
        let mut model = Model::new();
        let mut stack: Vec<StackItem> = vec![StackItem::Node(0)]; // Start with origin node
        let mut runtime_val_index_map = HashMap::new();
        let mut offsets_from_solve = Vec::new();

        // Helper functions to extract IDs from optional params or stack
        let get_op_id = |stack: &mut Vec<StackItem>,
                         opt: &Option<OperationId>,
                         idx: usize|
         -> Result<OperationId, String> {
            if let Some(op_id) = opt {
                Ok(*op_id)
            } else {
                let item = stack.pop().ok_or_else(|| {
                    format!("Operation {}: stack is empty, expected SolveOp", idx)
                })?;
                match item {
                    StackItem::SolveOp(op_idx) => Ok(OperationId::from(op_idx)),
                    _ => Err(format!(
                        "Operation {}: expected SolveOp on stack, got {:?}",
                        idx, item
                    )),
                }
            }
        };

        let get_node_id = |stack: &mut Vec<StackItem>,
                           opt: &Option<NodeId>,
                           idx: usize|
         -> Result<NodeId, String> {
            if let Some(node_id) = opt {
                Ok(*node_id)
            } else {
                let item = stack
                    .pop()
                    .ok_or_else(|| format!("Operation {}: stack is empty, expected Node", idx))?;
                match item {
                    StackItem::Node(node_idx) => Ok(NodeId::from(node_idx)),
                    _ => Err(format!(
                        "Operation {}: expected Node on stack, got {:?}",
                        idx, item
                    )),
                }
            }
        };

        let next_var_idx = RefCell::new(0);
        let runtime_val_index_map_rc = RefCell::new(runtime_val_index_map);
        let offsets_from_solve_rc = RefCell::new(offsets_from_solve);

        // FIXME: Dogs breakfast here. pls fix.
        let get_value_entry = |value: Option<f64>,
                               runtime_status: Option<&RuntimeStatus>|
         -> ValueEntry {
            match solver_result_o {
                Some(ref solver_result) => {
                    // Check if this is a runtime value
                    if let Some((is_runtime, tag_opt)) = runtime_status.map(|rs| (rs.0, &rs.1)) {
                        if is_runtime {
                            // Runtime value: return an index and handle offsets
                            let var_idx = if let Some(tag) = tag_opt {
                                // Use existing index if tag exists, otherwise create new one
                                if let Some(&existing_idx) =
                                    runtime_val_index_map_rc.borrow().get(tag)
                                {
                                    existing_idx
                                } else {
                                    let mut idx_ref = next_var_idx.borrow_mut();
                                    let idx = *idx_ref;
                                    *idx_ref += 1;
                                    runtime_val_index_map_rc
                                        .borrow_mut()
                                        .insert(tag.clone(), idx);
                                    idx
                                }
                            } else {
                                // No tag, create new index
                                let mut idx_ref = next_var_idx.borrow_mut();
                                let idx = *idx_ref;
                                *idx_ref += 1;
                                idx
                            };

                            // Handle offset: if value is provided, use it; otherwise use solved value
                            if let Some(v) = value {
                                // Value provided: put it in the offset
                                let mut offsets = offsets_from_solve_rc.borrow_mut();
                                if var_idx >= offsets.len() {
                                    offsets.resize(var_idx + 1, 0.0);
                                }
                                offsets[var_idx] = v;
                            } else {
                                // No value provided: use solved value from solver_state
                                if var_idx < solver_result.values.len() {
                                    let solved_val = solver_result.values[var_idx];
                                    let mut offsets = offsets_from_solve_rc.borrow_mut();
                                    if var_idx >= offsets.len() {
                                        offsets.resize(var_idx + 1, 0.0);
                                    }
                                    offsets[var_idx] = solved_val;
                                }
                            }

                            ValueEntry::VariableValue(var_idx)
                        } else {
                            // Not runtime: if no value, use solved value; otherwise use provided value
                            match value {
                                Some(v) => ValueEntry::ActualValue(v),
                                None => {
                                    // Create new variable and use solved value if available
                                    let mut idx_ref = next_var_idx.borrow_mut();
                                    let var_idx = *idx_ref;
                                    *idx_ref += 1;
                                    if var_idx < solver_result.values.len() {
                                        ValueEntry::ActualValue(solver_result.values[var_idx])
                                    } else {
                                        ValueEntry::VariableValue(var_idx)
                                    }
                                }
                            }
                        }
                    } else {
                        // No runtime status: if no value, use solved value; otherwise use provided value
                        match value {
                            Some(v) => ValueEntry::ActualValue(v),
                            None => {
                                // Create new variable and use solved value if available
                                let var_idx = *next_var_idx.borrow();
                                *next_var_idx.borrow_mut() += 1;
                                if var_idx < solver_result.values.len() {
                                    ValueEntry::ActualValue(solver_result.values[var_idx])
                                } else {
                                    ValueEntry::VariableValue(var_idx)
                                }
                            }
                        }
                    }
                }
                None => {
                    // No solver state: if no value, return index; otherwise return actual value
                    match value {
                        Some(v) => ValueEntry::ActualValue(v),
                        None => {
                            let mut idx_ref = next_var_idx.borrow_mut();
                            let idx = *idx_ref;
                            *idx_ref += 1;
                            ValueEntry::VariableValue(idx)
                        }
                    }
                }
            }
        };

        // Helper functions for 2-value and 3-value cases
        let get_value_entry_2 = |value: Option<(f64, f64)>,
                                 runtime_status: Option<&RuntimeStatus>|
         -> (ValueEntry, ValueEntry) {
            match value {
                Some((v1, v2)) => (ValueEntry::ActualValue(v1), ValueEntry::ActualValue(v2)),
                None => (
                    get_value_entry(None, runtime_status),
                    get_value_entry(None, runtime_status),
                ),
            }
        };

        let get_value_entry_3 = |value: Option<(f64, f64, f64)>,
                                 runtime_status: Option<&RuntimeStatus>|
         -> (ValueEntry, ValueEntry, ValueEntry) {
            match value {
                Some((v1, v2, v3)) => (
                    ValueEntry::ActualValue(v1),
                    ValueEntry::ActualValue(v2),
                    ValueEntry::ActualValue(v3),
                ),
                None => (
                    get_value_entry(None, runtime_status),
                    get_value_entry(None, runtime_status),
                    get_value_entry(None, runtime_status),
                ),
            }
        };

        let end_index = index.min(self.operations.len());
        for (idx, op) in self.operations.iter().enumerate().take(end_index) {
            // println!("Operation {}: {:?}, stack size: {}", idx, op, stack.len());

            match op {
                Operation::OneDofRotOp(x, y, z, value) => {
                    let value_entry = get_value_entry(*value, None);
                    let op_idx = model.one_dof_rot(*x, *y, *z, value_entry);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::TwoDofRotOp(value) => {
                    let value_entry = get_value_entry_2(*value, None);
                    let op_idx = model.two_dof_rot(value_entry);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::ThreeDofRotOp(value) => {
                    let value_entry = get_value_entry_3(*value, None);
                    let op_idx = model.three_dof_rot(value_entry);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::OneDofTransOp(x, y, z, value, runtime_status) => {
                    let value_entry = get_value_entry(*value, Some(runtime_status));
                    let op_idx = model.one_dof_trans(*x, *y, *z, value_entry);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::TwoDofTransOp(value) => {
                    let value_entry = get_value_entry_2(*value, None);
                    let op_idx = model.two_dof_trans(value_entry);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::ThreeDofTransOp(value) => {
                    let value_entry = get_value_entry_3(*value, None);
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
                            format!(
                                "Operation {}: stack is empty, expected SolveOp or Node",
                                idx
                            )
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
                            _ => {
                                return Err(format!(
                                    "Operation {}: expected SolveOp or Node on stack, got {:?}",
                                    idx, item
                                ));
                            }
                        }
                    };
                    stack.push(StackItem::Node(node_id.index()));
                }
            }
        }

        // vars is the total count of variables (next_var_idx is the next available index)
        let num_vars = *next_var_idx.borrow();
        let runtime_val_index_map = runtime_val_index_map_rc.into_inner();
        let offsets_from_solve = offsets_from_solve_rc.into_inner();

        Ok(ProgramOutput {
            model,
            stack,
            num_vars,
            runtime_val_index_map,
            offsets_from_solve,
        })
    }

    /// Solve partial model
    pub fn solve_partial(&self, index: usize) -> Result<(SolvedModel, Vec<StackItem>), String> {
        let output = self.evaluate(index, None)?;
        let mut model = output.model;
        let initial_values = vec![0.0; output.num_vars];
        let solve_mask = vec![true; output.num_vars];
        let solver_state = model.solve(&initial_values, &solve_mask)?; // migh want to add the initial node positions as well.
        let solved_model = SolvedModel::build_from_model(&model, output.num_vars, &solver_state);
        Ok((solved_model, output.stack))
    }

    /// Evaluate the full program
    pub fn evaluate_full(
        &self,
        solver_state_o: Option<SolverResult>,
    ) -> Result<ProgramOutput, String> {
        let output = self.evaluate(self.operations.len(), solver_state_o)?;
        Ok(output)
    }

    /// Solve the model by evaluating the program and running the solver
    /// FIXME: should make this consistent with the rest
    pub fn solve(&self) -> Result<SolverResult, String> {
        let output = self.evaluate_full(None)?;
        let mut model = output.model;
        let initial_values = vec![0.0; output.num_vars];
        let solve_mask = vec![true; output.num_vars];
        let solver_result = model.solve(&initial_values, &solve_mask)?; // migh want to add the initial node positions as well.
        let solved_model = SolvedModel::build_from_model(&model, output.num_vars, &solver_result);
        Ok(solver_result)
    }

    pub fn runtime_solve(
        &self,
        solver_result: &SolverResult,
    ) -> Result<Box<dyn Fn(RuntimeValValueMap) -> Result<SolverResult, String>>, String> {
        let output = self.evaluate_full(Some(solver_result.clone()))?;
        let model = output.model;
        let runtime_val_index_map = output.runtime_val_index_map;
        let offsets_from_solve = output.offsets_from_solve;
        let num_vars = output.num_vars;

        Ok(Box::new(
            move |runtime_values: RuntimeValValueMap| -> Result<SolverResult, String> {
                let mut model = model.clone();
                let mut initial_values = offsets_from_solve.clone();

                // Apply runtime values to the initial values
                for (tag, value) in runtime_values {
                    if let Some(&var_idx) = runtime_val_index_map.get(&tag) {
                        if var_idx < initial_values.len() {
                            initial_values[var_idx] = value;
                        }
                    }
                }

                let solve_mask = vec![true; num_vars];
                model.solve(&initial_values, &solve_mask)
            },
        ))
    }

    /// Save the program to a JSON file
    pub fn save(&self, path: &str) -> Result<(), String> {
        let json = serde_json::to_string_pretty(self)
            .map_err(|e| format!("Failed to serialize program: {}", e))?;
        std::fs::write(path, json).map_err(|e| format!("Failed to write file: {}", e))?;
        Ok(())
    }

    /// Load a program from a JSON file
    pub fn load(path: &str) -> Result<Self, String> {
        let json =
            std::fs::read_to_string(path).map_err(|e| format!("Failed to read file: {}", e))?;
        serde_json::from_str(&json).map_err(|e| format!("Failed to deserialize program: {}", e))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_runtime_solve() {
        // Create a simple program with runtime values
        let program = Program {
            operations: vec![
                Operation::OneDofTransOp(1.0, 0.0, 0.0, None, (true, Some("trans1".to_string()))),
                Operation::Tie(None, Some(NodeId::from(0))),
                Operation::OneDofTransOp(0.0, 1.0, 0.0, None, (true, Some("trans2".to_string()))),
                Operation::Tie(None, Some(NodeId::from(0))),
                Operation::Collapse(None, None),
            ],
        };

        // First solve: initial solve without runtime values
        let solver_state1 = program.solve().unwrap();
        println!("First solve - Final loss: {}", solver_state1.final_loss);
        if solver_state1.values.len() > 0 {
            println!(
                "First solve - Values: {:?}",
                &solver_state1.values[..solver_state1.values.len().min(5)]
            );
        }

        // Second solve: create runtime solver function
        let runtime_solver = program.runtime_solve(&solver_state1).unwrap();

        // Test with different runtime values
        let mut runtime_values = RuntimeValValueMap::new();
        runtime_values.insert("trans1".to_string(), 0.5);
        runtime_values.insert("trans2".to_string(), 0.3);

        let solver_state2 = runtime_solver(runtime_values).unwrap();
        println!("Runtime solve - Final loss: {}", solver_state2.final_loss);
        if solver_state2.values.len() > 0 {
            println!(
                "Runtime solve - Values: {:?}",
                &solver_state2.values[..solver_state2.values.len().min(5)]
            );
        }

        // Verify that the runtime solve converged
        assert!(
            solver_state2.final_loss < 1e-5,
            "Runtime solve should converge"
        );
    }
}
