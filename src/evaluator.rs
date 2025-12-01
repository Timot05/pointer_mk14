use crate::gradient_solver_2::{
    Model, StackItem, SolverResult, OperationId, NodeId,
    SolvedModel,
    ValueEntry,
};
use serde::{Serialize, Deserialize};
use std::collections::HashMap;
use std::cell::RefCell;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum CollapseTarget {
    Operation(OperationId),
    Node(NodeId),
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub enum RuntimeStatus {
    Set,
    Free(Option<String>),
}

type ValueType = (Option<f64>, RuntimeStatus); // known or unknow - set or free with optional tag

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum Operation {
    OneDofRotOp(f64, f64, f64, ValueType), // x, y, z, value
    TwoDofRotOp(ValueType, ValueType), // value
    ThreeDofRotOp(ValueType, ValueType, ValueType), // value
    OneDofTransOp(f64, f64, f64, ValueType), // x, y, z, value
    TwoDofTransOp(ValueType, ValueType), // value
    ThreeDofTransOp(ValueType, ValueType, ValueType), // value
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

    pub fn load_model(&self) -> Result<(Vec<usize>, Vec<(usize, Option<String>, Option<f64>)>, usize, Model), String> {
        let mut compile_time_indices: Vec<usize> = Vec::new();
        let mut runtime_val_index_map: Vec<(usize, Option<String>, Option<f64>)> = Vec::new(); // index, tag, value if given at compile time
        let mut current_index: usize = 0;
        let mut model = Model::new();
        let mut stack: Vec<StackItem> = vec![StackItem::Node(0)]; // Start with origin node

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

        // Curried function that captures the mutable references and returns a ValueEntry
        let mut handle_value = |value: ValueType| -> ValueEntry {
            let value_entry = match value {
                (Some(v), runtime_status) => {
                    match runtime_status {
                        RuntimeStatus::Set => {
                            ValueEntry::ActualValue(v)
                        }
                        RuntimeStatus::Free(tag_opt) => {
                            runtime_val_index_map.push((current_index, tag_opt.clone(), Some(v)));
                            let idx = current_index;
                            current_index += 1;
                            ValueEntry::VariableValue(idx)
                        }
                    }
                }
                (None, runtime_status) => {
                    compile_time_indices.push(current_index);
                    match runtime_status {
                        RuntimeStatus::Free(tag_opt) => {
                            runtime_val_index_map.push((current_index, tag_opt.clone(), None));
                        }
                        RuntimeStatus::Set => {}
                    }
                    let idx = current_index;
                    current_index += 1;
                    ValueEntry::VariableValue(idx)
                }
            };
            value_entry
        };

        for (idx, op) in self.operations.iter().enumerate() {
            match op {
                Operation::OneDofRotOp(x, y, z, value) => {
                    let value_entry = handle_value(value.clone());
                    let op_idx = model.one_dof_rot(*x, *y, *z, value_entry);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::TwoDofRotOp(value1, value2) => {
                    let ve1 = handle_value(value1.clone());
                    let ve2 = handle_value(value2.clone());
                    let op_idx = model.two_dof_rot((ve1, ve2));
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::ThreeDofRotOp(value1, value2, value3) => {
                    let ve1 = handle_value(value1.clone());
                    let ve2 = handle_value(value2.clone());
                    let ve3 = handle_value(value3.clone());
                    let op_idx = model.three_dof_rot((ve1, ve2, ve3));
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::OneDofTransOp(x, y, z, value) => {
                    let value_entry = handle_value(value.clone());
                    let op_idx = model.one_dof_trans(*x, *y, *z, value_entry);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::TwoDofTransOp(value1, value2) => {
                    let ve1 = handle_value(value1.clone());
                    let ve2 = handle_value(value2.clone());
                    let op_idx = model.two_dof_trans((ve1, ve2));
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::ThreeDofTransOp(value1, value2, value3) => {
                    let ve1 = handle_value(value1.clone());
                    let ve2 = handle_value(value2.clone());
                    let ve3 = handle_value(value3.clone());
                    let op_idx = model.three_dof_trans((ve1, ve2, ve3));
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
        
        Ok((compile_time_indices, runtime_val_index_map, current_index, model))
    }

    fn compile_solve(compile_time_indices: &Vec<usize>, runtime_val_index_map: &Vec<(usize, Option<String>, Option<f64>)>, num_vars: usize, model: &Model) -> Result<SolverResult, String> {
        // FIXME: should probably test this function. I think it fails if value is none in runtime. Can also use a nicer masking technique.
        fn get_compile_time_values(_compile_time_indices: &Vec<usize>, runtime_val_index_map: &Vec<(usize, Option<String>, Option<f64>)>, num_vars: usize) -> Result<Vec<f64>, String> {
            // Initialize with zeros - compile_time_indices will remain 0
            let mut values = vec![0.0; num_vars];
            
            // Fill in values from runtime_val_index_map (if they have compile-time values)
            for (index, _tag, value_opt) in runtime_val_index_map {
                if let Some(value) = value_opt {
                    if *index < values.len() {
                        values[*index] = *value;
                    }
                }
                // If no compile-time value, leave it as 0.0 (already initialized)
            }
            
            Ok(values)
        }

        fn get_compile_time_mask(compile_time_indices: &Vec<usize>, num_vars: usize) -> Result<Vec<bool>, String> {
            // Initialize with false
            let mut mask = vec![false; num_vars];
            
            // Set true for all compile-time indices
            for &index in compile_time_indices {
                if index < mask.len() {
                    mask[index] = true;
                }
            }
            Ok(mask)
        }
        let solver_fn = model.clone().create_runtime_solver(num_vars)?;

        let initial_values = get_compile_time_values(&compile_time_indices, &runtime_val_index_map, num_vars)?;
        let solve_mask = get_compile_time_mask(&compile_time_indices, num_vars)?;
        let solver_result = solver_fn(&initial_values, &solve_mask)?;

        Ok(solver_result)
    }

    pub fn provide_runtime_solver(&self, compile_time_indices: Vec<usize>, runtime_val_index_map: Vec<(usize, Option<String>, Option<f64>)>, num_vars: usize, model: Model) -> Result<impl Fn(RuntimeValValueMap) -> Result<SolverResult, String>, String> {

        fn get_runtime_values(solver_values: &[f64], runtime_val_index_map: &Vec<(usize, Option<String>, Option<f64>)>, runtime_val_value_map: &RuntimeValValueMap) -> Result<Vec<(f64,bool)>, String> {
            let mut result = solver_values.iter().map(|v| (*v, false)).collect::<Vec<(f64,bool)>>();
            
            for (index, tag_opt, _) in runtime_val_index_map {
                if let Some(tag) = tag_opt {
                    if *index < result.len() {
                        let runtime_value = runtime_val_value_map.get(tag).copied().unwrap_or(0.0);
                        result[*index] = (result[*index].0 + runtime_value, result[*index].1);
                    }
                } else {
                    result[*index] = (result[*index].0, true);
                }
            }
            
            Ok(result)
        }

        // FIXME: building the model twice here is not ideal.
        // let (compile_time_indices, runtime_val_index_map, num_vars, model) = self.load_model()?;
        let model_clone = model.clone();
        let solver_fn = model_clone.create_runtime_solver(num_vars)?;

        let solver_result = Self::compile_solve(&compile_time_indices, &runtime_val_index_map, num_vars, &model)?;

        // FIXME: fix the num_vars issue here!!!
        let solver_result_clone = solver_result.clone();
        let num_vars_captured = num_vars;
        Ok(move |runtime_values: RuntimeValValueMap| {
            // Only use the first num_vars elements (variable values), not the node values
            let variable_values = &solver_result_clone.values[..num_vars_captured];
            let initial_values =
                get_runtime_values(variable_values, &runtime_val_index_map, &runtime_values)?;
            
            let (initial_values, runtime_mask): (Vec<f64>, Vec<bool>) = initial_values.into_iter().unzip();
            println!("initial_values length: {}", initial_values.len());
        
            solver_fn(&initial_values, &runtime_mask)
        })
    }

    pub fn get_runtime_solved_model(&self) -> Result<impl Fn(RuntimeValValueMap) -> Result<SolvedModel, String>, String> {
        let (compile_time_indices, runtime_val_index_map, num_vars, model) = self.load_model()?;
        let model_clone_for_solver = model.clone();
        let runtime_solver_fn = self.provide_runtime_solver(compile_time_indices, runtime_val_index_map, num_vars, model_clone_for_solver)?;
        let model_clone = model.clone();
        Ok(move |runtime_values: RuntimeValValueMap| {
            let solver_result = runtime_solver_fn(runtime_values)?;
            let solved_model = SolvedModel::build_from_model(&model_clone, num_vars, &solver_result);
            Ok(solved_model)
        })
    }

    pub fn get_compile_time_solved_model(&self) -> Result<(SolvedModel, Vec<StackItem>), String> {
        let (compile_time_indices, runtime_val_index_map, num_vars, model) = self.load_model()?;
        let solver_result = Self::compile_solve(&compile_time_indices, &runtime_val_index_map, num_vars, &model)?;
        let solved_model = SolvedModel::build_from_model(&model, num_vars, &solver_result);
        Ok((solved_model, vec![]))
    }   

    /// Solve partial model
    pub fn solve_partial(&self, index: usize) -> Result<(SolvedModel, Vec<StackItem>), String> {
        // let output = self.evaluate(index, None)?;
        // let mut model = output.model;
        // let initial_values = vec![0.0; output.num_vars];
        // let solve_mask = vec![true; output.num_vars];
        // let solver_state = model.solve(&initial_values, &solve_mask)?; // migh want to add the initial node positions as well.
        // let solved_model = SolvedModel::build_from_model(&model, output.num_vars, &solver_state);
        // Ok((solved_model, output.stack))    
        Err("Not yet implemented".to_string())
    }

    /// Evaluate the full program
    pub fn evaluate_full(&self, solver_state_o: Option<SolverResult>) -> Result<ProgramOutput, String> {
        // let output = self.evaluate(self.operations.len(), solver_state_o)?;
        // Ok(output)
        Err("Not yet implemented".to_string())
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_load_model() {
        // Create a simple program with various operations
        let program = Program {
            operations: vec![
                // Runtime value with tag and compile-time value
                Operation::OneDofTransOp(1.0, 0.0, 0.0, (Some(0.5), RuntimeStatus::Free(Some("trans1".to_string())))),
                Operation::Tie(None, None),
                // Compile-time variable (no value, Set)
                Operation::OneDofTransOp(1.0, 0.0, 0.0, (None, RuntimeStatus::Free(None))),
                Operation::Tie(None, Some(NodeId::from(0))),
                Operation::Collapse(None, None),
            ],
        };

        // let (compile_time_indices, runtime_val_index_map, num_vars, model) = program.load_model().unwrap();
        // println!("compile_time_indices: {:?}", compile_time_indices);
        // println!("runtime_val_index_map: {:?}", runtime_val_index_map);
        // println!("num_vars: {}", num_vars);

        // // Verify compile_time_indices: should have entries for operations with no value
        // // Operation 1: (None, Set) -> index 1
        // assert_eq!(compile_time_indices, vec![1], "Should have compile-time variable at index 1");

        // // Verify runtime_val_index_map: should have one entry
        // // Index 0: trans1 with value 0.5
        // assert_eq!(runtime_val_index_map.len(), 1, "Should have one runtime variable");
        
        // // Check runtime variable (trans1)
        // let (idx0, tag0, val0) = &runtime_val_index_map[0];
        // assert_eq!(*idx0, 0, "Runtime variable should be at index 0");
        // assert_eq!(tag0.as_ref(), Some(&"trans1".to_string()), "Runtime variable should have tag 'trans1'");
        // assert_eq!(*val0, Some(0.5), "Runtime variable should have value 0.5");

        // // Verify total number of variables
        // assert_eq!(num_vars, 2, "Should have 2 total variables (indices 0, 1)");

        // Test provide_solver
        println!("\nTesting provide_solver...");
        let (compile_time_indices, runtime_val_index_map, num_vars, model) = program.load_model().unwrap();
        let solver_fn = program.provide_runtime_solver(compile_time_indices, runtime_val_index_map, num_vars, model).unwrap();
        
        println!("\nCalling solver with runtime values...");
        let runtime_values = HashMap::from([
            ("trans1".to_string(), 1.0),
        ]);
        
        let start = std::time::Instant::now();
        let result = solver_fn(runtime_values);
        let duration = start.elapsed();
        println!("Solver took: {:?}", duration);
        println!("Solver result: {:#?}", result);
    }

    // #[test]
    // fn test_provide_solver() {
    //     // Create a simple program
    //     let program = Program {
    //         operations: vec![
    //             // Runtime value with tag and compile-time value
    //             Operation::OneDofTransOp(1.0, 0.0, 0.0, (Some(0.5), RuntimeStatus::Free(Some("trans1".to_string())))),
    //             Operation::Tie(None, None),
    //             // Compile-time variable (no value, Set)
    //             Operation::OneDofTransOp(1.0, 0.0, 0.0, (None, RuntimeStatus::Set)),
    //             Operation::Tie(None, Some(NodeId::from(0))),
    //             Operation::Collapse(None, None),
    //         ],
    //     };

    //     println!("Testing provide_solver...");
    //     let solver_fn = program.provide_solver().unwrap();
        
    //     println!("\nCalling solver with runtime values...");
    //     let runtime_values = HashMap::from([
    //         ("trans1".to_string(), 1.0),
    //     ]);
        
    //     let result = solver_fn(runtime_values);
    //     println!("Solver result: {:#?}", result);
    // }
}


