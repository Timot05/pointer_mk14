use crate::gradient_solver_2::{
    Model, StackItem, SolverResult, OperationId, NodeId,
    SolvedModel,
    ValueEntry,
};
use serde::{Serialize, Deserialize};
use std::collections::HashMap;
use std::sync::Arc;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum CollapseTarget {
    Operation(OperationId),
    Node(NodeId),
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum RuntimeStatus {
    Set,
    Free(Option<String>),
}

type ValueType = (Option<f64>, RuntimeStatus); // known or unknow - set or free with optional tag

type ProgramIndex = usize;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum Operation {
    OriginOp,
    OneDofRotOp(f64, f64, f64, ValueType), // x, y, z, value
    TwoDofRotOp(ValueType, ValueType), // value
    ThreeDofRotOp(ValueType, ValueType, ValueType), // value
    OneDofTransOp(f64, f64, f64, ValueType), // x, y, z, value
    TwoDofTransOp(ValueType, ValueType), // value
    ThreeDofTransOp(ValueType, ValueType, ValueType), // value
    Collapse(Option<ProgramIndex>, Option<ProgramIndex>), // Can collapse op into op or op into node TODO: change this to two different operations
    Tie(Option<ProgramIndex>, Option<ProgramIndex>),
    Compose(Option<ProgramIndex>, Option<ProgramIndex>),
}

#[derive(Serialize, Deserialize)]
pub struct Program {
    pub operations: Vec<Operation>,
}

pub struct ProgramStatus {
    pub model: Model,
    pub stack: Vec<StackItem>,
    pub num_vars: usize,
    pub compile_time_indices: Vec<usize>,
    pub runtime_val_index_map: Vec<(usize, Option<String>, Option<f64>)>, // index, tag, value if given at runtime
}

type RuntimeValValueMap = HashMap<String, f64>;

impl Program {

    pub fn load_program_into_store(&self) -> Result<ProgramStore, String> {
        let mut store = ProgramStore {
            value_store: HashMap::new(),
            nodes: Vec::new(),
        };
        
        // Stack to track node IDs during processing
        // We track ProgramNodeId values that were created by operations
        let mut stack: Vec<ProgramNodeId> = Vec::new();

        let get_program_index = |stack: &mut Vec<ProgramNodeId>, opt: &Option<ProgramIndex>, idx: usize| -> Result<ProgramIndex, String> {
            if let Some(program_index) = opt {
                Ok(*program_index)
            } else {
                stack.pop().ok_or_else(|| {
                    format!("Operation {}: stack is empty, expected ProgramIndex", idx)
                })
            }
        };
        
        // Process all operations
        for (idx, op) in self.operations.iter().enumerate() {
            let node_id = match op {
                Operation::OriginOp => {
                    store.origin_node(idx)
                }
                Operation::OneDofRotOp(x, y, z, value) => {
                    let node_id = store.one_dof_rot(*x, *y, *z, value.clone(), idx);
                    node_id
                }
                Operation::TwoDofRotOp(value1, value2) => {
                    let node_id = store.two_dof_rot((value1.clone(), value2.clone()), idx);
                    node_id
                }
                Operation::ThreeDofRotOp(value1, value2, value3) => {
                    let node_id = store.three_dof_rot((value1.clone(), value2.clone(), value3.clone()), idx);
                    node_id
                }
                Operation::OneDofTransOp(x, y, z, value) => {
                    let node_id = store.one_dof_trans(*x, *y, *z, value.clone(), idx);
                    node_id
                }
                Operation::TwoDofTransOp(value1, value2) => {
                    let node_id = store.two_dof_trans((value1.clone(), value2.clone()), idx);
                    node_id
                }
                Operation::ThreeDofTransOp(value1, value2, value3) => {
                    let node_id = store.three_dof_trans((value1.clone(), value2.clone(), value3.clone()), idx);
                    node_id
                }
                Operation::Tie(idx1_opt, idx2_opt) => {
                    let idx1 = get_program_index(&mut stack, idx1_opt, idx)?;
                    let idx2 = get_program_index(&mut stack, idx2_opt, idx)?;
                    let result_id = store.tie_operation_to_node(idx1, idx2, idx)?;
                    result_id
                }
                Operation::Compose(idx1_opt, idx2_opt) => {
                    let idx1 = get_program_index(&mut stack, idx1_opt, idx)?;
                    let idx2 = get_program_index(&mut stack, idx2_opt, idx)?;
                    let result_id = store.compose(idx1, idx2, idx)?;
                    result_id
                }
                Operation::Collapse(idx1_opt, idx2_opt) => {
                    let idx1 = get_program_index(&mut stack, idx1_opt, idx)?;
                    let idx2 = get_program_index(&mut stack, idx2_opt, idx)?;
                    let result_id = store.collapse_ops(idx1, idx2, idx)?;
                    result_id
                }
            };
            
            // Push the node ID to the stack for subsequent operations
            stack.push(node_id);
        }
        
        Ok(store)
    }

    // pub fn load_program_into_model(&self, up_to_index: Option<usize>) -> Result<ProgramStatus, String> {
    //     let mut compile_time_indices: Vec<usize> = Vec::new();
    //     let mut runtime_val_index_map: Vec<(usize, Option<String>, Option<f64>)> = Vec::new(); // index, tag, value if given at compile time
    //     let mut current_index: usize = 0;
    //     let mut model = Model::new();
    //     let mut stack: Vec<StackItem> = vec![StackItem::Node(0)]; // Start with origin node

    //     // Helper functions to extract IDs from optional params or stack
    //     let get_op_id = |stack: &mut Vec<StackItem>, opt: &Option<OperationId>, idx: usize| -> Result<OperationId, String> {
    //         if let Some(op_id) = opt {
    //             Ok(*op_id)
    //         } else {
    //             let item = stack.pop().ok_or_else(|| {
    //                 format!("Operation {}: stack is empty, expected SolveOp", idx)
    //             })?;
    //             match item {
    //                 StackItem::SolveOp(op_idx) => Ok(OperationId::from(op_idx)),
    //                 _ => Err(format!("Operation {}: expected SolveOp on stack, got {:?}", idx, item)),
    //             }
    //         }
    //     };

    //     let get_node_id = |stack: &mut Vec<StackItem>, opt: &Option<NodeId>, idx: usize| -> Result<NodeId, String> {
    //         if let Some(node_id) = opt {
    //             Ok(*node_id)
    //         } else {
    //             let item = stack.pop().ok_or_else(|| {
    //                 format!("Operation {}: stack is empty, expected Node", idx)
    //             })?;
    //             match item {
    //                 StackItem::Node(node_idx) => Ok(NodeId::from(node_idx)),
    //                 _ => Err(format!("Operation {}: expected Node on stack, got {:?}", idx, item)),
    //             }
    //         }
    //     };

    //     // Curried function that captures the mutable references and returns a ValueEntry
    //     let mut handle_value = |value: ValueType| -> ValueEntry {
    //         let value_entry = match value {
    //             (Some(v), runtime_status) => {
    //                 match runtime_status {
    //                     RuntimeStatus::Set => {
    //                         ValueEntry::ActualValue(v)
    //                     }
    //                     RuntimeStatus::Free(tag_opt) => {
    //                         runtime_val_index_map.push((current_index, tag_opt.clone(), Some(v)));
    //                         let idx = current_index;
    //                         current_index += 1;
    //                         ValueEntry::VariableValue(idx)
    //                     }
    //                 }
    //             }
    //             (None, runtime_status) => {
    //                 compile_time_indices.push(current_index);
    //                 match runtime_status {
    //                     RuntimeStatus::Free(tag_opt) => {
    //                         runtime_val_index_map.push((current_index, tag_opt.clone(), None));
    //                     }
    //                     RuntimeStatus::Set => {}
    //                 }
    //                 let idx = current_index;
    //                 current_index += 1;
    //                 ValueEntry::VariableValue(idx)
    //             }
    //         };
    //         value_entry
    //     };

    //     // load up to the given index or read the whole program if no index is given
    //     for (idx, op) in self.operations.iter().take(up_to_index.unwrap_or(self.operations.len())).enumerate() {
    //         match op {
    //             Operation::OneDofRotOp(x, y, z, value) => {
    //                 let value_entry = handle_value(value.clone());
    //                 let op_idx = model.one_dof_rot(*x, *y, *z, value_entry, idx);
    //                 stack.push(StackItem::SolveOp(op_idx));
    //             }
    //             Operation::TwoDofRotOp(value1, value2) => {
    //                 let ve1 = handle_value(value1.clone());
    //                 let ve2 = handle_value(value2.clone());
    //                 let op_idx = model.two_dof_rot((ve1, ve2), idx);
    //                 stack.push(StackItem::SolveOp(op_idx));
    //             }
    //             Operation::ThreeDofRotOp(value1, value2, value3) => {
    //                 let ve1 = handle_value(value1.clone());
    //                 let ve2 = handle_value(value2.clone());
    //                 let ve3 = handle_value(value3.clone());
    //                 let op_idx = model.three_dof_rot((ve1, ve2, ve3), idx);
    //                 stack.push(StackItem::SolveOp(op_idx));
    //             }
    //             Operation::OneDofTransOp(x, y, z, value) => {
    //                 let value_entry = handle_value(value.clone());
    //                 let op_idx = model.one_dof_trans(*x, *y, *z, value_entry, idx);
    //                 stack.push(StackItem::SolveOp(op_idx));
    //             }
    //             Operation::TwoDofTransOp(value1, value2) => {
    //                 let ve1 = handle_value(value1.clone());
    //                 let ve2 = handle_value(value2.clone());
    //                 let op_idx = model.two_dof_trans((ve1, ve2), idx);
    //                 stack.push(StackItem::SolveOp(op_idx));
    //             }
    //             Operation::ThreeDofTransOp(value1, value2, value3) => {
    //                 let ve1 = handle_value(value1.clone());
    //                 let ve2 = handle_value(value2.clone());
    //                 let ve3 = handle_value(value3.clone());
    //                 let op_idx = model.three_dof_trans((ve1, ve2, ve3), idx);
    //                 stack.push(StackItem::SolveOp(op_idx));
    //             }
    //             Operation::Tie(op_id_opt, node_id_opt) => {
    //                 let op_id = get_op_id(&mut stack, op_id_opt, idx)?;
    //                 let node_id = get_node_id(&mut stack, node_id_opt, idx)?;
    //                 let result_op_id = model.tie_operation_to_node(op_id, node_id)?;
    //                 stack.push(StackItem::SolveOp(result_op_id.index()));
    //             }
    //             Operation::Compose(op_id1_opt, op_id2_opt) => {
    //                 let op_id1 = get_op_id(&mut stack, op_id1_opt, idx)?;
    //                 let op_id2 = get_op_id(&mut stack, op_id2_opt, idx)?;
    //                 let result_op_id = model.compose(op_id1, op_id2)?;
    //                 stack.push(StackItem::SolveOp(result_op_id.index()));
    //             }
    //             Operation::Collapse(op1_id_opt, target_opt) => {
    //                 let op1_id = get_op_id(&mut stack, op1_id_opt, idx)?;
                    
    //                 // Second element can be either an operation or a node
    //                 let node_id = if let Some(target) = target_opt {
    //                     match target {
    //                         CollapseTarget::Operation(op2_id) => {
    //                             // Explicit operation ID provided - collapse two operations
    //                             model.collapse_ops(op1_id, *op2_id)
    //                         }
    //                         CollapseTarget::Node(node_id) => {
    //                             // Explicit node ID provided - collapse operation into node
    //                             model.collapse_op_into_node(op1_id, *node_id)
    //                         }
    //                     }
    //                 } else {
    //                     // Try to get from stack - check if it's an operation or node
    //                     let item = stack.pop().ok_or_else(|| {
    //                         format!("Operation {}: stack is empty, expected SolveOp or Node", idx)
    //                     })?;
    //                     match item {
    //                         StackItem::SolveOp(op_idx) => {
    //                             let op2_id = OperationId::from(op_idx);
    //                             model.collapse_ops(op1_id, op2_id)
    //                         }
    //                         StackItem::Node(node_idx) => {
    //                             let node_id = NodeId::from(node_idx);
    //                             model.collapse_op_into_node(op1_id, node_id)
    //                         }
    //                         _ => return Err(format!("Operation {}: expected SolveOp or Node on stack, got {:?}", idx, item)),
    //                     }
    //                 };
    //                 stack.push(StackItem::Node(node_id.index()));
    //             }
    //         }
    //     }
        
    //     Ok(ProgramStatus {
    //         model,
    //         stack,
    //         num_vars: current_index,
    //         compile_time_indices,
    //         runtime_val_index_map,
    //     })
    // }

    fn compile_solve(program_status: &ProgramStatus) -> Result<SolverResult, String> {
        // FIXME: should probably test this function. I think it fails if value is none in runtime. Can also use a nicer masking technique.
        fn get_compile_time_values(program_status: &ProgramStatus) -> Result<Vec<f64>, String> {
            // Initialize with zeros - compile_time_indices will remain 0
            let mut values = vec![0.0; program_status.num_vars];
            
            // Fill in values from runtime_val_index_map (if they have compile-time values)
            for (index, _tag, value_opt) in &program_status.runtime_val_index_map {
                if let Some(value) = value_opt {
                    if *index < values.len() {
                        values[*index] = *value;
                    }
                }
            }
            
            Ok(values)
        }

        fn get_compile_time_mask(program_status: &ProgramStatus) -> Result<Vec<bool>, String> {
            // Initialize with false
            let mut mask = vec![false; program_status.num_vars];
            
            // Set true for all compile-time indices
            for &index in &program_status.compile_time_indices {
                if index < mask.len() {
                    mask[index] = true;
                }
            }
            Ok(mask)
        }
        let solver_fn = program_status.model.clone().create_solver(program_status.num_vars)?;

        let initial_values = get_compile_time_values(program_status)?;
        let solve_mask = get_compile_time_mask(program_status)?;
        solver_fn(&initial_values, &solve_mask)
    }

    // pub fn provide_runtime_solver(&self, compile_time_indices: Vec<usize>, runtime_val_index_map: Vec<(usize, Option<String>, Option<f64>)>, num_vars: usize, model: Model) -> Result<impl Fn(RuntimeValValueMap) -> Result<SolverResult, String>, String> {
    // pub fn provide_runtime_solver(&self, program_status: Arc<ProgramStatus>)-> Result<impl Fn(RuntimeValValueMap) -> Result<SolverResult, String>, String> {    

    //     fn get_runtime_values(solver_values: &[f64], runtime_val_index_map: &Vec<(usize, Option<String>, Option<f64>)>, runtime_val_value_map: &RuntimeValValueMap) -> Result<Vec<(f64,bool)>, String> {
    //         let mut result = solver_values.iter().map(|v| (*v, false)).collect::<Vec<(f64,bool)>>();
            
    //         for (index, tag_opt, _) in runtime_val_index_map {
    //             if let Some(tag) = tag_opt {
    //                 if *index < result.len() {
    //                     let runtime_value = runtime_val_value_map.get(tag).copied().unwrap_or(0.0);
    //                     result[*index] = (result[*index].0 + runtime_value, result[*index].1);
    //                 }
    //             } else {
    //                 result[*index] = (result[*index].0, true);
    //             }
    //         }
            
    //         Ok(result)
    //     }

    //     let model_clone = program_status.model.clone();
    //     let solver_fn = model_clone.create_solver(program_status.num_vars)?;

    //     let solver_result = Self::compile_solve(&program_status)?;

    //     let program_status_clone = Arc::clone(&program_status);
    //     Ok(move |runtime_values: RuntimeValValueMap| {
    //         // Only use the first num_vars elements (variable values), not the node values
    //         let variable_values = &solver_result.values[..program_status.num_vars];
    //         let initial_values =
    //             get_runtime_values(variable_values, &program_status_clone.runtime_val_index_map, &runtime_values)?;
            
    //         let (initial_values, runtime_mask): (Vec<f64>, Vec<bool>) = initial_values.into_iter().unzip();
    //         println!("initial_values length: {}", initial_values.len());
        
    //         solver_fn(&initial_values, &runtime_mask)
    //     })
    // }

    // pub fn get_runtime_solved_model(&self) -> Result<impl Fn(RuntimeValValueMap) -> Result<SolvedModel, String>, String> {
    //     let program_status = Arc::new(self.load_program_into_model(None)?);
    //     let runtime_solver_fn = self.provide_runtime_solver(Arc::clone(&program_status))?;
    //     let program_status_clone = Arc::clone(&program_status);
    //     Ok(move |runtime_values: RuntimeValValueMap| {
    //         let solver_result = runtime_solver_fn(runtime_values)?;
    //         let solved_model = SolvedModel::build_from_model(&program_status_clone.model, program_status_clone.num_vars, &solver_result);
    //         Ok(solved_model)
    //     })
    // }

    // pub fn get_compile_time_solved_model(&self) -> Result<(SolvedModel, Vec<StackItem>), String> {
    //     let program_status = self.load_program_into_model(None)?;
    //     let solver_result = Self::compile_solve(&program_status)?;
    //     let solved_model = SolvedModel::build_from_model(&program_status.model, program_status.num_vars, &solver_result);
    //     Ok((solved_model, program_status.stack))
    // }   

    // /// Solve partial model
    // pub fn solve_partial(&self, index: usize) -> Result<(SolvedModel, Vec<StackItem>), String> {
    //     let program_status = self.load_program_into_model(Some(index + 1))?;
    //     let solver_result = Self::compile_solve(&program_status)?;
    //     let solved_model = SolvedModel::build_from_model(&program_status.model, program_status.num_vars, &solver_result);
    //     Ok((solved_model, program_status.stack))
    // }

    /// Evaluate the full program
    pub fn evaluate_full(&self, solver_state_o: Option<SolverResult>) -> Result<ProgramStatus, String> {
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

pub type ValueId = usize;

type ValueStore = HashMap<ValueId, ValueType>;

pub enum ProgramOperation {
    OneDofRotOp(f64, f64, f64, ValueId), // x, y, z, value
    TwoDofRotOp(ValueId, ValueId), // value
    ThreeDofRotOp(ValueId, ValueId, ValueId), // value
    OneDofTransOp(f64, f64, f64, ValueId), // x, y, z, value
    TwoDofTransOp(ValueId, ValueId), // value
    ThreeDofTransOp(ValueId, ValueId, ValueId), // value
}

pub type ProgramNodeId = usize;

pub struct NodeFromProgram {
    pub id: ProgramNodeId,
    pub program_index: Vec<usize>, // might have multiple indices leading to a program
    pub program_operation: Option<ProgramOperation>, // not putting an id here, since there should be only one per node I believe.
    pub previous: Vec<ProgramNodeId>,
}

pub struct ProgramStore {
    pub value_store: ValueStore,
    pub nodes: Vec<NodeFromProgram>,
}

impl ProgramStore {
    fn next_node_id(&mut self) -> ProgramNodeId {
        self.nodes.len()
    }
    
    fn next_value_id(&mut self) -> ValueId {
        self.value_store.len()
    }

    fn get_node_by_program_index(&mut self, program_index: ProgramIndex) -> Result<&mut NodeFromProgram, String> {
        self.nodes.iter_mut().find(|node| node.program_index.contains(&program_index)).ok_or_else(|| format!("Node with program index {} not found", program_index))
    }

    fn get_node_id_by_program_index(&self, program_index: ProgramIndex) -> Result<ProgramNodeId, String> {
        self.nodes.iter().find(|node| node.program_index.contains(&program_index)).map(|node| node.id).ok_or_else(|| format!("Node with program index {} not found", program_index))
    }

    pub fn define_value(&mut self, value: ValueType) -> ValueId {
        let value_id = self.next_value_id();
        self.value_store.insert(value_id, value);
        value_id
    }

    pub fn origin_node(&mut self, program_index: usize) -> ProgramIndex {
        let node_id = self.next_node_id();
        self.nodes.push(NodeFromProgram {
            id: node_id,
            program_index: vec![program_index],
            program_operation: None,
            previous: vec![],
        });
        program_index
    }

    // Operation builders
    pub fn one_dof_rot(&mut self, x: f64, y: f64, z: f64, value: ValueType, program_index: usize) -> ProgramIndex {
        let value_id = self.define_value(value);
        let op = ProgramOperation::OneDofRotOp(x, y, z, value_id);
        let node_id = self.next_node_id();
        self.nodes.push(NodeFromProgram {
            id: node_id,
            program_index: vec![program_index],
            program_operation: Some(op),
            previous: vec![],
        });
        program_index
    }

    pub fn two_dof_rot(&mut self, value: (ValueType, ValueType), program_index: usize) -> ProgramIndex {
        let (val1, val2) = value;
        let value_id1 = self.define_value(val1);
        let value_id2 = self.define_value(val2);
        let op = ProgramOperation::TwoDofRotOp(value_id1, value_id2);
        let node_id = self.next_node_id();
        self.nodes.push(NodeFromProgram {
            id: node_id,
            program_index: vec![program_index],
            program_operation: Some(op),
            previous: vec![],
        });
        program_index
    }

    pub fn three_dof_rot(&mut self, value: (ValueType, ValueType, ValueType), program_index: usize) -> ProgramIndex {
        let (val1, val2, val3) = value;
        let value_id1 = self.define_value(val1);
        let value_id2 = self.define_value(val2);
        let value_id3 = self.define_value(val3);
        let op = ProgramOperation::ThreeDofRotOp(value_id1, value_id2, value_id3);
        let node_id = self.next_node_id();
        self.nodes.push(NodeFromProgram {
            id: node_id,
            program_index: vec![program_index],
            program_operation: Some(op),
            previous: vec![],
        });
        program_index
    }

    pub fn one_dof_trans(&mut self, x: f64, y: f64, z: f64, value: ValueType, program_index: usize) -> ProgramIndex {
        let value_id = self.define_value(value);
        let op = ProgramOperation::OneDofTransOp(x, y, z, value_id);
        let node_id = self.next_node_id();
        self.nodes.push(NodeFromProgram {
            id: node_id,
            program_index: vec![program_index],
            program_operation: Some(op),
            previous: vec![],
        });
        program_index
    }

    pub fn two_dof_trans(&mut self, value: (ValueType, ValueType), program_index: usize) -> ProgramIndex {
        let (val1, val2) = value;
        let value_id1 = self.define_value(val1);
        let value_id2 = self.define_value(val2);
        let op = ProgramOperation::TwoDofTransOp(value_id1, value_id2);
        let node_id = self.next_node_id();
        self.nodes.push(NodeFromProgram {
            id: node_id,
            program_index: vec![program_index],
            program_operation: Some(op),
            previous: vec![],
        });
        program_index
    }

    pub fn three_dof_trans(&mut self, value: (ValueType, ValueType, ValueType), program_index: usize) -> ProgramIndex {
        let (val1, val2, val3) = value;
        let value_id1 = self.define_value(val1);
        let value_id2 = self.define_value(val2);
        let value_id3 = self.define_value(val3);
        let op = ProgramOperation::ThreeDofTransOp(value_id1, value_id2, value_id3);
        let node_id = self.next_node_id();
        self.nodes.push(NodeFromProgram {
            id: node_id,
            program_index: vec![program_index],
            program_operation: Some(op),
            previous: vec![],
        });
        program_index
    }

    // Collapse two chains into a new node
    pub fn collapse_ops(
        &mut self,
        idx1: ProgramIndex,
        idx2: ProgramIndex,
        program_index: usize,
    ) -> Result<ProgramIndex, String> {
        let node_id2 = self.get_node_id_by_program_index(idx2)?;
        let node_id1 = self.get_node_id_by_program_index(idx1)?;
        let node_id = self.next_node_id();
        self.nodes.push(NodeFromProgram {
            id: node_id,
            program_index: vec![program_index],
            program_operation: None,
            previous: vec![node_id1, node_id2],
        });
        Ok(program_index)
    }

    pub fn collapse_op_into_node(
        &mut self,
        idx1: ProgramIndex,
        idx2: ProgramIndex,
        program_index: usize,
    ) -> Result<ProgramNodeId, String> {
        let node_id2 = self.get_node_id_by_program_index(idx2)?;
        let node_id1 = self.get_node_by_program_index(idx1)?;
        node_id1.previous.push(node_id2);
        node_id1.program_index.push(program_index);
        Ok(program_index)
    }

    pub fn tie_operation_to_node(
        &mut self,
        idx1: ProgramIndex,
        idx2: ProgramIndex,
        program_index: usize,
    ) -> Result<ProgramNodeId, String> {
        let node_id2 = self.get_node_id_by_program_index(idx2)?;
        let node_id1 = self.get_node_by_program_index(idx1)?;
        node_id1.previous.push(node_id2);
        node_id1.program_index.push(program_index);
        Ok(program_index)
    }

    pub fn compose(
        &mut self,
        idx1: ProgramIndex,
        idx2: ProgramIndex,
        program_index: usize,
    ) -> Result<ProgramNodeId, String> {
        let node_id2 = self.get_node_id_by_program_index(idx2)?;
        let node_id1 = self.get_node_by_program_index(idx1)?;
        node_id1.previous.push(node_id2);
        node_id1.program_index.push(program_index);
        Ok(program_index)
    }

    fn compile_time_value_to_value_entry(&self, value: ValueType, last_index: usize) -> (ValueEntry, usize) {
        match value {
            (Some(v), _) => (ValueEntry::ActualValue(v), last_index),
            (None, _) => {
                (ValueEntry::VariableValue(last_index + 1), last_index + 1)
            }
        }
    }

    fn runtime_value_to_value_entry(
        &self,
        value: ValueType,
        compiled_solved_value: Option<f64>,
        last_index: usize,
    ) -> (ValueEntry, usize, Option<String>) {
        let mut index = last_index;
        match value {
            (_, RuntimeStatus::Set) => (ValueEntry::ActualValue(compiled_solved_value.unwrap_or(0.0)), index, None),
            (_, RuntimeStatus::Free(tag_opt)) => {
                index += 1;
                (ValueEntry::VariableValue(index), index, tag_opt.clone())
            },
        }
    }

    pub fn get_compile_time_values(&self) -> Result<Model, String> {
        // create a program node id to solver element map

        fn get_previous_node_id(node: &NodeFromProgram) -> Result<usize, String> {
            if node.previous.is_empty() || node.previous.len() > 1 {
                return Err(format!("Node {} has multiple previous nodes", node.id));
            }
            Ok(node.previous[0])
        }
        
        let (model, value_index) = self.nodes.iter().try_fold((Model::new(), 0), |(mut model, value_index), node| -> Result<(Model, usize), String> {
            let new_value_index = match &node.program_operation {
                Some(ProgramOperation::OneDofRotOp(x, y, z, value_id)) => {
                    let value = self.value_store.get(value_id).ok_or_else(|| format!("Value {} not found", value_id))?;
                    let (value_entry, new_index) = self.compile_time_value_to_value_entry(value.clone(), value_index);
                    let prev_node_id = get_previous_node_id(node)?;
                    // model.one_dof_rot(*x, *y, *z, value_entry, node.id, prev_node_id)?;
                    new_index
                }
                Some(ProgramOperation::TwoDofRotOp(value_id1, value_id2)) => {
                    let value1 = self.value_store.get(value_id1).ok_or_else(|| format!("Value {} not found", value_id1))?;
                    let value2 = self.value_store.get(value_id2).ok_or_else(|| format!("Value {} not found", value_id2))?;
                    let (value_entry1, index1) = self.compile_time_value_to_value_entry(value1.clone(), value_index);
                    let (value_entry2, new_index) = self.compile_time_value_to_value_entry(value2.clone(), index1);
                    let prev_node_id = get_previous_node_id(node)?;
                    // model.two_dof_rot((value_entry1, value_entry2), node.id, prev_node_id)?;
                    new_index
                }
                Some(ProgramOperation::ThreeDofRotOp(value_id1, value_id2, value_id3)) => {
                    let value1 = self.value_store.get(value_id1).ok_or_else(|| format!("Value {} not found", value_id1))?;
                    let value2 = self.value_store.get(value_id2).ok_or_else(|| format!("Value {} not found", value_id2))?;
                    let value3 = self.value_store.get(value_id3).ok_or_else(|| format!("Value {} not found", value_id3))?;
                    let (value_entry1, index1) = self.compile_time_value_to_value_entry(value1.clone(), value_index);
                    let (value_entry2, index2) = self.compile_time_value_to_value_entry(value2.clone(), index1);
                    let (value_entry3, new_index) = self.compile_time_value_to_value_entry(value3.clone(), index2);
                    let prev_node_id = get_previous_node_id(node)?;
                    // model.three_dof_rot((value_entry1, value_entry2, value_entry3), node.id, prev_node_id)?;
                    new_index
                }
                Some(ProgramOperation::OneDofTransOp(x, y, z, value_id)) => {
                    let value = self.value_store.get(value_id).ok_or_else(|| format!("Value {} not found", value_id))?;
                    let (value_entry, new_index) = self.compile_time_value_to_value_entry(value.clone(), value_index);
                    let prev_node_id = get_previous_node_id(node)?;
                    // model.one_dof_trans(*x, *y, *z, value_entry, node.id, prev_node_id)?;
                    new_index
                }
                Some(ProgramOperation::TwoDofTransOp(value_id1, value_id2)) => {
                    let value1 = self.value_store.get(value_id1).ok_or_else(|| format!("Value {} not found", value_id1))?;
                    let value2 = self.value_store.get(value_id2).ok_or_else(|| format!("Value {} not found", value_id2))?;
                    let (value_entry1, index1) = self.compile_time_value_to_value_entry(value1.clone(), value_index);
                    let (value_entry2, new_index) = self.compile_time_value_to_value_entry(value2.clone(), index1);
                    let prev_node_id = get_previous_node_id(node)?;
                    // model.two_dof_trans((value_entry1, value_entry2), node.id, prev_node_id)?;
                    new_index
                }
                Some(ProgramOperation::ThreeDofTransOp(value_id1, value_id2, value_id3)) => {
                    let value1 = self.value_store.get(value_id1).ok_or_else(|| format!("Value {} not found", value_id1))?;
                    let value2 = self.value_store.get(value_id2).ok_or_else(|| format!("Value {} not found", value_id2))?;
                    let value3 = self.value_store.get(value_id3).ok_or_else(|| format!("Value {} not found", value_id3))?;
                    let (value_entry1, index1) = self.compile_time_value_to_value_entry(value1.clone(), value_index);
                    let (value_entry2, index2) = self.compile_time_value_to_value_entry(value2.clone(), index1);
                    let (value_entry3, new_index) = self.compile_time_value_to_value_entry(value3.clone(), index2);
                    let prev_node_id = get_previous_node_id(node)?;
                    // model.three_dof_trans((value_entry1, value_entry2, value_entry3), node.id, prev_node_id)?;
                    new_index
                }
                None => {
                    let previous_ids: Vec<usize> = node.previous.clone();
                    // model.add_node(node.id, previous_ids)?;
                    value_index
                }
            };
            Ok((model, new_value_index))
        })?;

        println!("Value index: {}", value_index);
        println!("Model nodes: {}", model.num_nodes());
        println!("Expected solver result length: {} ({} vars + {} nodes * 6)", 
                 value_index + model.num_nodes() * 6, value_index, model.num_nodes());

        let solver_fn = model.clone().create_solver(value_index)?;
        let initial_values = vec![0.0; value_index];
        let solve_mask = vec![false; value_index];
        let solver_result = solver_fn(&initial_values, &solve_mask)?;
        println!("Solver result length: {}", solver_result.values.len());
        println!("Solver result: {:?}", solver_result);

        // model.create_solver(num_vars)?;
        
        Ok(model)
    }
}

/// Create a default program for testing
pub fn create_default_program() -> Program {
    use crate::gradient_solver_2::OperationId;
    use crate::gradient_solver_2::NodeId;
    
    // Program {
    //     operations: vec![
    //         Operation::OriginOp,
    //         Operation::OneDofTransOp(1.0, 0.0, 0.0, (Some(1.0), RuntimeStatus::Set)),
    //         Operation::Tie(None, Some(0)),
    //         Operation::OneDofTransOp(1.0, 0.0, 0.0, (None, RuntimeStatus::Free(None))),
    //         Operation::Tie(None, Some(0)),
    //         Operation::Collapse(None, None),
    //         Operation::OneDofTransOp(0.0, 1.0, 0.0, (Some(1.0), RuntimeStatus::Set)),
    //         Operation::Tie(None, None),
    //         Operation::TwoDofTransOp((None, RuntimeStatus::Set), (None, RuntimeStatus::Free(None))),
    //         Operation::Tie(None, Some(0)),
    //         Operation::Collapse(None, None),
    //     ],
    // }
    Program {
        operations: vec![
            Operation::OriginOp,
            Operation::OneDofTransOp(1.0, 0.0, 0.0, (Some(1.0), RuntimeStatus::Set)),
            Operation::Tie(None, Some(0)),
            Operation::OneDofTransOp(1.0, 0.0, 0.0, (Some(0.5), RuntimeStatus::Set)),
            Operation::Tie(None, Some(0)),
            Operation::OneDofTransOp(1.0, 0.0, 0.0, (None, RuntimeStatus::Free(None))),
            Operation::Compose(None, None),
            Operation::Collapse(None, None),
        ],
    }
}
