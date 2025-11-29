use crate::gradient_solver_2::{
    Model, StackItem, SolverState, OperationId, NodeId,
    SolvedModel,
};
use serde::{Serialize, Deserialize};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum CollapseTarget {
    Operation(OperationId),
    Node(NodeId),
}

type RuntimeStatus = (bool, Option<String>); // runtime free or not and tag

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

impl Program {
    /// Evaluate the program by executing all operations and building up a model
    pub fn evaluate(&self, index: usize) -> Result<(Model, Vec<StackItem>), String> {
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


        let end_index = index.min(self.operations.len());
        for (idx, op) in self.operations.iter().enumerate().take(end_index) {
            println!("Operation {}: {:?}, stack size: {}", idx, op, stack.len());
            
            match op {
                Operation::OneDofRotOp(x, y, z, value) => {
                    let op_idx = model.one_dof_rot(*x, *y, *z, *value);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::TwoDofRotOp(value) => {
                    let op_idx = model.two_dof_rot(*value);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::ThreeDofRotOp(value) => {
                    let op_idx = model.three_dof_rot(*value);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::OneDofTransOp(x, y, z, value, _) => {
                    let op_idx = model.one_dof_trans(*x, *y, *z, *value);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::TwoDofTransOp(value) => {
                    let op_idx = model.two_dof_trans(*value);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::ThreeDofTransOp(value) => {
                    let op_idx = model.three_dof_trans(*value);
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

        Ok((model, stack))
    }

    /// Solve partial model
    pub fn solve_partial(&self, index: usize) -> Result<(SolvedModel, Vec<StackItem>), String> {
        let (mut model, stack) = self.evaluate(index)?;
        let solver_state = model.solve()?;
        let solved_model = SolvedModel::build_from_model(&model, &solver_state);
        Ok((solved_model, stack))
    }

    /// Evaluate the full program
    pub fn evaluate_full(&self) -> Result<Model, String> {
        let (model, _) = self.evaluate(self.operations.len())?;
        Ok(model)
    }

    /// Solve the model by evaluating the program and running the solver
    pub fn solve(&self) -> Result<SolverState, String> {
        let mut model = self.evaluate_full()?;
        model.solve()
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

