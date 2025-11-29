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
    pub fn evaluate(&self) -> Result<Model, String> {
        let mut model = Model::new();
        let mut stack: Vec<StackItem> = vec![StackItem::Node(0)]; // Start with origin node

        for (idx, op) in self.operations.iter().enumerate() {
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
                    // Get operation ID: from parameter or stack
                    let op_id = if let Some(op_id) = op_id_opt {
                        *op_id
                    } else {
                        // Get from stack - should be the most recent SolveOp
                        let item = stack.pop().ok_or_else(|| {
                            format!("Tie at operation {}: stack is empty, expected SolveOp", idx)
                        })?;
                        match item {
                            StackItem::SolveOp(op_idx) => OperationId::from(op_idx),
                            _ => return Err(format!("Tie at operation {}: expected SolveOp on stack, got {:?}", idx, item)),
                        }
                    };
                    
                    // Get node ID: from parameter or stack
                    let node_id = if let Some(node_id) = node_id_opt {
                        *node_id
                    } else {
                        // Get from stack - should be a Node
                        let item = stack.pop().ok_or_else(|| {
                            format!("Tie at operation {}: stack is empty, expected Node", idx)
                        })?;
                        match item {
                            StackItem::Node(node_idx) => NodeId::from(node_idx),
                            _ => return Err(format!("Tie at operation {}: expected Node on stack, got {:?}", idx, item)),
                        }
                    };
                    
                    let chain_id = model.tie_operation_to_node(op_id, node_id);
                    // Push the created chain onto the stack
                    stack.push(StackItem::OperationChain(chain_id.index()));
                }
                Operation::Compose(chain_id_opt, op_id_opt) => {
                    // Get operation ID: from parameter or stack
                    let op_id = if let Some(op_id) = op_id_opt {
                        *op_id
                    } else {
                        // Get from stack
                        let item = stack.pop().ok_or_else(|| {
                            format!("Compose at operation {}: stack is empty, expected SolveOp", idx)
                        })?;
                        match item {
                            StackItem::SolveOp(op_idx) => OperationId::from(op_idx),
                            _ => return Err(format!("Compose at operation {}: expected SolveOp on stack, got {:?}", idx, item)),
                        }
                    };
                    // Get chain ID: from parameter or stack
                    let chain_id = if let Some(chain_id) = chain_id_opt {
                        *chain_id
                    } else {
                        // Get from stack
                        let item = stack.pop().ok_or_else(|| {
                            format!("Compose at operation {}: stack is empty, expected OperationChain", idx)
                        })?;
                        match item {
                            StackItem::OperationChain(chain_idx) => OperationChainId::from(chain_idx),
                            _ => return Err(format!("Compose at operation {}: expected OperationChain on stack, got {:?}", idx, item)),
                        }
                    };
                    
                    
                    let result_chain_id = model.compose(chain_id, op_id);
                    // Push the result chain onto the stack
                    stack.push(StackItem::OperationChain(result_chain_id.index()));
                }
                Operation::Collapse(chain1_id_opt, chain2_id_opt) => {
                    let result = if let (Some(chain1_id), Some(chain2_id)) = (chain1_id_opt, chain2_id_opt) {
                        // Use provided IDs directly - collapse two chains into a new node
                        let node_id = model.collapse_chains(*chain1_id, *chain2_id);
                        StackItem::Node(node_id.index())
                    } else {
                        // Fall back to stack
                        if stack.len() >= 2 {
                            let item2 = stack.pop().unwrap();
                            let item1 = stack.pop().unwrap();
                            model.collapse(item1, item2)
                        } else {
                            return Err(format!("Collapse at operation {}: requires 2 items on stack or explicit chain IDs, got {} items", idx, stack.len()));
                        }
                    };
                    stack.push(result);
                }
            }
        }

        Ok(model)
    }

    /// Solve the model by evaluating the program and running the solver
    pub fn solve(&self) -> Result<SolverState, String> {
        let mut model = self.evaluate()?;
        model.solve()
    }
}

