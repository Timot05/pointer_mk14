use crate::gradient_solver_2::{
    Model, StackItem, SolverState, OperationId, OperationChainId, NodeId,
};
use crate::rigid_transform::RigidTransform;
use crate::dual::Dual;
use crate::translation::Translation as DualTranslation;
use crate::quaternion::Quaternion;

#[derive(Debug, Clone)]
pub enum Operation {
    OneDofRotOp(f64, f64, f64, Option<f64>), // x, y, z, value
    TwoDofRotOp(Option<(f64, f64)>), // value
    ThreeDofRotOp(Option<(f64, f64, f64)>), // value
    OneDofTransOp(f64, f64, f64, Option<f64>), // x, y, z, value
    TwoDofTransOp(Option<(f64, f64)>), // value
    ThreeDofTransOp(Option<(f64, f64, f64)>), // value
    Collapse(Option<OperationChainId>, Option<OperationChainId>),
    Tie(Option<OperationId>, Option<NodeId>),
    Compose(Option<OperationChainId>, Option<OperationId>),
}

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

        let get_chain_id = |stack: &mut Vec<StackItem>, opt: &Option<OperationChainId>, idx: usize| -> Result<OperationChainId, String> {
            if let Some(chain_id) = opt {
                Ok(*chain_id)
            } else {
                let item = stack.pop().ok_or_else(|| {
                    format!("Operation {}: stack is empty, expected OperationChain", idx)
                })?;
                match item {
                    StackItem::OperationChain(chain_idx) => Ok(OperationChainId::from(chain_idx)),
                    _ => Err(format!("Operation {}: expected OperationChain on stack, got {:?}", idx, item)),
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
                Operation::OneDofTransOp(x, y, z, value) => {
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
                    let chain_id = model.tie_operation_to_node(op_id, node_id);
                    stack.push(StackItem::OperationChain(chain_id.index()));
                }
                Operation::Compose(chain_id_opt, op_id_opt) => {
                    let op_id = get_op_id(&mut stack, op_id_opt, idx)?;
                    let chain_id = get_chain_id(&mut stack, chain_id_opt, idx)?;
                    let result_chain_id = model.compose(chain_id, op_id);
                    stack.push(StackItem::OperationChain(result_chain_id.index()));
                }
                Operation::Collapse(chain1_id_opt, chain2_id_opt) => {
                    let chain1_id = get_chain_id(&mut stack, chain1_id_opt, idx)?;
                    
                    // Second element can be either a chain or a node
                    let node_id = if let Some(chain2_id) = chain2_id_opt {
                        // Explicit chain ID provided
                        model.collapse_chains(chain1_id, *chain2_id)
                    } else {
                        // Try to get from stack - check if it's a chain or node
                        let item = stack.pop().ok_or_else(|| {
                            format!("Operation {}: stack is empty, expected OperationChain or Node", idx)
                        })?;
                        match item {
                            StackItem::OperationChain(chain_idx) => {
                                let chain2_id = OperationChainId::from(chain_idx);
                                model.collapse_chains(chain1_id, chain2_id)
                            }
                            StackItem::Node(node_idx) => {
                                let node_id = NodeId::from(node_idx);
                                model.collapse_chain_into_node(chain1_id, node_id)
                            }
                            _ => return Err(format!("Operation {}: expected OperationChain or Node on stack, got {:?}", idx, item)),
                        }
                    };
                    stack.push(StackItem::Node(node_id.index()));
                }
            }
        }

        Ok((model, stack))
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
}

