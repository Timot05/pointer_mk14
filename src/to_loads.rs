use crate::gradient_solver_2::OperationId;

type RigidClusterId = usize;
type JointClusterId = usize;

struct RigidCluster {
    id: RigidClusterId,
    origin_id: OperationId,
    operations: Vec<OperationId>,
}

struct JointCluster {
    id: JointClusterId,
    operations: Vec<OperationId>,
    from_cluster_id: RigidClusterId,
    to_cluster_id: RigidClusterId,
}

// algorithm:
// create a topo sort of the opeartions - with the joints as the last nodes to iterate over - possible??
// make sure to add a map of the previous flexible node if there is one
// iterate over all the operations in the model
// if rigid connection to a previous node, add it to the rigid cluster it belongs to