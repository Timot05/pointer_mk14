use pointer_mk14::gradient_solver_2::{
    Model, StackItem, SolverState, OperationId, OperationChainId, NodeId,
};

#[derive(Debug)]
enum Operation {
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

struct Program {
    operations: Vec<Operation>,
}

impl Program {
    /// Evaluate the program by executing all operations and building up a model
    fn evaluate(&self) -> Model {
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
                        let item = stack.pop().unwrap();
                        match item {
                            StackItem::SolveOp(op_idx) => OperationId::from(op_idx),
                            _ => panic!("Tie: expected SolveOp on stack, got {:?}", item),
                        }
                    };
                    
                    // Get node ID: from parameter or stack
                    let node_id = if let Some(node_id) = node_id_opt {
                        *node_id
                    } else {
                        // Get from stack - should be a Node
                        let item = stack.pop().unwrap();
                        match item {
                            StackItem::Node(node_idx) => NodeId::from(node_idx),
                            _ => panic!("Tie: expected Node on stack, got {:?}", item),
                        }
                    };
                    
                    let (_node_id, chain_id) = model.tie(op_id, node_id);
                    // Push the created chain onto the stack
                    stack.push(StackItem::OperationChain(chain_id.index()));
                }
                Operation::Compose(chain_id_opt, op_id_opt) => {
                    // Get chain ID: from parameter or stack
                    let chain_id = if let Some(chain_id) = chain_id_opt {
                        *chain_id
                    } else {
                        // Get from stack
                        let item = stack.pop().unwrap();
                        match item {
                            StackItem::OperationChain(chain_idx) => OperationChainId::from(chain_idx),
                            _ => panic!("Compose: expected OperationChain on stack, got {:?}", item),
                        }
                    };
                    
                    // Get operation ID: from parameter or stack
                    let op_id = if let Some(op_id) = op_id_opt {
                        *op_id
                    } else {
                        // Get from stack
                        let item = stack.pop().unwrap();
                        match item {
                            StackItem::SolveOp(op_idx) => OperationId::from(op_idx),
                            _ => panic!("Compose: expected SolveOp on stack, got {:?}", item),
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
                            panic!("Collapse requires 2 items on stack or explicit chain IDs, got {} items", stack.len());
                        }
                    };
                    stack.push(result);
                }
            }
        }

        model
    }

    /// Solve the model by evaluating the program and running the solver
    fn solve(&self) -> Result<SolverState, String> {
        let mut model = self.evaluate();
        model.solve()
    }
}

fn main() {
    println!("Building program using operations:");
    
    // Get the origin node ID for explicit references
    let origin_node_id = NodeId::from(0);
    
    // Build the program using operations
    let program = Program {
        operations: vec![
            // Branch 1: Create a fixed translation operation (1.0, 0.0, 0.0) with value 1.0
            Operation::OneDofTransOp(1.0, 0.0, 0.0, Some(1.0)),
            // Tie the operation to the origin node (operation from stack, node explicitly specified)
            Operation::Tie(None, Some(origin_node_id)),
            
            // Branch 2: Create a variable translation operation (1.0, 0.0, 0.0) with no fixed value
            Operation::OneDofTransOp(1.0, 0.0, 0.0, None),
            // Tie the operation to the origin node (operation from stack, node explicitly specified)
            Operation::Tie(None, Some(origin_node_id)),
            
            // Collapse the two chains into a single node (both chains from stack)
            Operation::Collapse(None, None),
        ],
    };
    
    println!("Program has {} operations", program.operations.len());
    
    // Evaluate the program to build the model
    println!("\nEvaluating program...");
    let model = program.evaluate();
    
    // Print model state
    println!("\nModel state:");
    println!("  Nodes: {}", model.num_nodes());
    println!("  Chains: {}", model.operation_chains.len());
    println!("  Variables: {}", model.vars());
    
    // Solve the model
    println!("\nSolving model...");
    match program.solve() {
        Ok(state) => {
            println!("  Solver converged!");
            println!("  Solution: x = {}", state.values[0]);
            println!("  Final loss: {}", state.final_loss);
            println!("  Converged indices: {:?}", state.converged_indices);
        }
        Err(e) => {
            println!("  Solver failed: {}", e);
        }
    }
}