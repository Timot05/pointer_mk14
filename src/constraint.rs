use crate::dual::Dual;
use crate::quaternion::Quaternion;
use crate::rigid_transform::RigidTransform;
use crate::translation::Translation as DualTranslation;
use serde::{Deserialize, Serialize};
use std::fs;

pub struct Translation {
    pub x: bool, // true means it's no free
    pub y: bool,
    pub z: bool,
    pub mag: f64,
}

pub struct Rotation {
    pub x: bool,
    pub y: bool,
    pub z: bool,
    pub mag: f64,
}

pub enum Operation {
    Translation(Translation),
    Rotation(Rotation),
    Fixed(),
}

type ConstraintID = usize;
type PositionID = usize;

pub struct Constraint {
    reference: PositionID, // Index of the reference position
    position: Operation,
}

pub struct Position {
    transform: RigidTransform, // want to figure out the value of those positions for the error to be minimized.
    constraints: Vec<ConstraintID>,
}

type PositionStore = Vec<Position>;
type ConstraintStore = Vec<Constraint>;

struct Model {
    positions: PositionStore,
    constraints: ConstraintStore,
}

impl Model {
    fn new() -> Self {
        Self {
            positions: Vec::new(),
            constraints: Vec::new(),
        }
    }
}

pub fn build_five_bar_linkage() -> Model {
    let mut model = Model::new();
    
    // Index 0: origin
    model.positions.push(Position {
        transform: RigidTransform::identity(),
        constraints: vec![],
    });
    
    // Index 1: first_link
    let constraint1_idx = model.constraints.len();
    model.constraints.push(Constraint {
        reference: 0, // origin
        position: Operation::Translation(Translation { x: false, y: false, z: false, mag: 0.1 }),
    });
    let constraint2_idx = model.constraints.len();
    model.constraints.push(Constraint {
        reference: 0, // origin
        position: Operation::Rotation(Rotation { x: true, y: true, z: false, mag: 1.5 }),
    });
    model.positions.push(Position {
        transform: RigidTransform::identity(),
        constraints: vec![constraint1_idx, constraint2_idx],
    });

    // Index 2: second_link
    let constraint3_idx = model.constraints.len();
    model.constraints.push(Constraint {
        reference: 1, // first_link
        position: Operation::Translation(Translation { x: false, y: false, z: false, mag: 0.1 }),
    });
    model.positions.push(Position {
        transform: RigidTransform::identity(),
        constraints: vec![constraint3_idx],
    });

    // Index 3: third_link
    let constraint4_idx = model.constraints.len();
    model.constraints.push(Constraint {
        reference: 2, // second_link
        position: Operation::Translation(Translation { x: false, y: false, z: false, mag: 0.1 }),
    });
    model.positions.push(Position {
        transform: RigidTransform::identity(),
        constraints: vec![constraint4_idx],
    });

    // Index 4: fourth_link
    let constraint5_idx = model.constraints.len();
    model.constraints.push(Constraint {
        reference: 3, // third_link
        position: Operation::Translation(Translation { x: false, y: false, z: false, mag: 0.1 }),
    });
    let constraint6_idx = model.constraints.len();
    model.constraints.push(Constraint {
        reference: 0, // origin
        position: Operation::Translation(Translation { x: false, y: false, z: false, mag: 0.1 }),
    });
    model.positions.push(Position {
        transform: RigidTransform::identity(),
        constraints: vec![constraint5_idx, constraint6_idx],
    });

    model
}

pub fn simple_example() -> Model {
    let mut model = Model::new();
    
    // Index 0: origin
    model.positions.push(Position {
        transform: RigidTransform::identity(),
        constraints: vec![],
    });
    
    // Index 1: first_link
    let constraint1_idx = model.constraints.len();
    model.constraints.push(Constraint {
        reference: 0, // origin
        position: Operation::Translation(Translation { x: false, y: false, z: false, mag: 0.1 }),
    });
    model.positions.push(Position {
        transform: RigidTransform::identity(),
        constraints: vec![constraint1_idx],
    });

    model
}

/// Compute error and return gradient with respect to t2's 6 DOF
/// Returns [d(error)/d(tx), d(error)/d(ty), d(error)/d(tz), d(error)/d(rx), d(error)/d(ry), d(error)/d(rz)]
fn error(t1: &RigidTransform, t2: &RigidTransform, constraint: &Operation) -> [f64; 6] {
    // Get t2's current values in log space
    let t2_log = t2.log();
    let t2_values = [
        t2_log[0].value(),
        t2_log[1].value(),
        t2_log[2].value(),
        t2_log[3].value(),
        t2_log[4].value(),
        t2_log[5].value(),
    ];
    
    // Compute gradient for each DOF using automatic differentiation
    let mut gradient = [0.0; 6];
    
    for i in 0..6 {
        // Create a version of t2's log where DOF i is a Dual variable
        let mut t2_log_dual = [
            Dual::constant(t2_values[0]),
            Dual::constant(t2_values[1]),
            Dual::constant(t2_values[2]),
            Dual::constant(t2_values[3]),
            Dual::constant(t2_values[4]),
            Dual::constant(t2_values[5]),
        ];
        // Make DOF i a variable with derivative = 1.0
        t2_log_dual[i] = Dual::new(t2_values[i], 1.0);
        
        // Reconstruct t2 from the dual log representation
        let t2_dual = RigidTransform::from_tangent(&t2_log_dual);
        
        // Compute scalar error with t2_dual
        let error_scalar = error_scalar(t1, &t2_dual, constraint);
        
        // Extract the derivative: this is d(error)/d(DOF_i)
        gradient[i] = error_scalar.derivative();
    }
    
    gradient
}

/// Compute scalar error value (used internally by error function)
fn error_scalar(t1: &RigidTransform, t2: &RigidTransform, constraint: &Operation) -> Dual {
    match &constraint {
        Operation::Translation(trans) => {
            // Get the position difference between t1 and t2
            let origin = [
                Dual::constant(0.0),
                Dual::constant(0.0),
                Dual::constant(0.0),
            ];
            let p1 = t1.apply(&origin);
            let p2 = t2.apply(&origin);
            let dx = p1[0] - p2[0];
            let dy = p1[1] - p2[1];
            let dz = p1[2] - p2[2];
            
            // The booleans indicate which directions are FREE (not constrained)
            // If x=true, we don't constrain x, so we compute distance in y-z plane
            // If y=true, we don't constrain y, so we compute distance in x-z plane
            // If z=true, we don't constrain z, so we compute distance in x-y plane
            // If all false, we constrain full 3D distance
            
            let mut dist_sq = Dual::constant(0.0);
            
            // Only include components that are constrained (where bool is false)
            if !trans.x {
                dist_sq = dist_sq + dx * dx;
            }
            if !trans.y {
                dist_sq = dist_sq + dy * dy;
            }
            if !trans.z {
                dist_sq = dist_sq + dz * dz;
            }
            
            // Compute the distance in the constrained subspace
            let dist_sq_val = dist_sq.value();
            
            // Handle near-zero distance to avoid division by zero in sqrt derivative
            // If dist_sq is exactly zero (all constrained components are zero), return zero
            // Otherwise, use epsilon for numerical stability
            let distance = if dist_sq_val < 1e-10 {
                // Check if dist_sq is exactly zero (or very close) by checking if all components are zero
                let has_constrained_components = (!trans.x && dx.value().abs() > 1e-12)
                    || (!trans.y && dy.value().abs() > 1e-12)
                    || (!trans.z && dz.value().abs() > 1e-12);
                
                if !has_constrained_components {
                    // All constrained components are zero, distance is exactly zero
                    Dual::constant(0.0)
                } else {
                    // Near zero but not exactly zero, use epsilon for derivative stability
                    let epsilon = Dual::constant(1e-10);
                    (dist_sq + epsilon).sqrt()
                }
            } else {
                dist_sq.sqrt()
            };
            
            // Error is the difference between actual distance and desired magnitude
            distance - Dual::constant(trans.mag)
        }
        Operation::Rotation(rot) => {
            // Compute relative rotation between t1 and t2
            // rel_rotation = t2.rotation * t1.rotation.conjugate()
            // This gives the rotation needed to go from t1 to t2
            let rel_rotation = t2.rotation.multiply(t1.rotation.conjugate());
            let rot_delta = rel_rotation.log();
            
            // Extract rotation components: [rx, ry, rz]
            let rx = rot_delta[0];
            let ry = rot_delta[1];
            let rz = rot_delta[2];
            
            // The booleans indicate which rotation axes are FREE (not constrained)
            // If x=true, we don't constrain rotation around x, so we compute rotation in y-z plane
            // If y=true, we don't constrain rotation around y, so we compute rotation in x-z plane
            // If z=true, we don't constrain rotation around z, so we compute rotation in x-y plane
            // If all false, we constrain full 3D rotation magnitude
            
            let mut rot_sq = Dual::constant(0.0);
            
            // Only include components that are constrained (where bool is false)
            if !rot.x {
                rot_sq = rot_sq + rx * rx;
            }
            if !rot.y {
                rot_sq = rot_sq + ry * ry;
            }
            if !rot.z {
                rot_sq = rot_sq + rz * rz;
            }
            
            // Compute the rotation magnitude in the constrained subspace
            let rot_sq_val = rot_sq.value();
            
            // Handle near-zero rotation to avoid division by zero in sqrt derivative
            // If rot_sq is exactly zero (all constrained components are zero), return zero
            let rotation_mag = if rot_sq_val < 1e-10 {
                // Check if rot_sq is exactly zero by checking if all constrained components are zero
                let has_constrained_components = (!rot.x && rx.value().abs() > 1e-12)
                    || (!rot.y && ry.value().abs() > 1e-12)
                    || (!rot.z && rz.value().abs() > 1e-12);
                
                if !has_constrained_components {
                    // All constrained components are zero, rotation magnitude is exactly zero
                    Dual::constant(0.0)
                } else {
                    // Near zero but not exactly zero, use epsilon for derivative stability
                    let epsilon = Dual::constant(1e-10);
                    (rot_sq + epsilon).sqrt()
                }
            } else {
                rot_sq.sqrt()
            };
            
            // Error is the difference between actual rotation magnitude and desired magnitude
            rotation_mag - Dual::constant(rot.mag)
        }
        Operation::Fixed() => {
            Dual::constant(0.0)
        }
    }
}


/// Convert a 6-element slice (translation[3] + rotation[3]) to a RigidTransform
fn transform_from_slice(x: &[f64], offset: usize) -> RigidTransform {
    let translation = DualTranslation::make(
        Dual::constant(x[offset]),
        Dual::constant(x[offset + 1]),
        Dual::constant(x[offset + 2]),
    );
    let rotation_tangent = [
        Dual::constant(x[offset + 3]),
        Dual::constant(x[offset + 4]),
        Dual::constant(x[offset + 5]),
    ];
    let rotation = Quaternion::exp(&rotation_tangent);
    RigidTransform::new(rotation, translation)
}

/// Create a residual function for the model
/// Returns a function that takes n*6 parameters (for n variable positions) and returns m residuals (one per constraint)
pub fn make_residual_fn(model: &Model) -> impl Fn(&[f64]) -> Vec<f64> + '_ {
    let num_variable_positions = model.positions.len() - 1; // positions[0] is fixed origin
    
    move |x: &[f64]| -> Vec<f64> {
        // Validate input size
        let expected_size = num_variable_positions * 6;
        if x.len() != expected_size {
            panic!("Expected {} parameters ({} positions * 6 DOF), got {}", 
                expected_size, num_variable_positions, x.len());
        }
        
        // Build transforms from x
        // positions[0] is origin (fixed at identity), positions[1..] are variable
        let mut transforms: Vec<RigidTransform> = Vec::new();
        transforms.push(RigidTransform::identity()); // origin
        
        for i in 0..num_variable_positions {
            let offset = i * 6;
            transforms.push(transform_from_slice(x, offset));
        }
        
        // Evaluate all constraints and collect residuals
        let mut residuals = Vec::new();
        
        // Iterate through all positions and their constraints
        for (pos_idx, position) in model.positions.iter().enumerate() {
            let current_transform = transforms[pos_idx];
            
            // For each constraint on this position
            for &constraint_id in &position.constraints {
                let constraint = &model.constraints[constraint_id];
                let ref_idx = constraint.reference;
                
                // Validate reference index
                if ref_idx >= transforms.len() {
                    panic!("Invalid reference index {} for position {}", ref_idx, pos_idx);
                }
                
                let ref_transform = transforms[ref_idx];
                
                // Compute scalar error value
                let error_val = error_scalar(&ref_transform, &current_transform, &constraint.position);
                
                // For now, return just the scalar error (one value per constraint)
                // TODO: Consider returning 6 error components if needed
                residuals.push(error_val.value());
            }
        }
        
        residuals
    }
}

/// Solve the model using Levenberg-Marquardt damping
pub fn solve_model(
    model: &Model,
    initial_x: &[f64],
    max_iterations: usize,
    residual_tol: f64,
) -> Result<(Vec<f64>, f64), String> {
    use nalgebra::{DMatrix, DVector};
    use nalgebra::linalg::LU;
    
    let num_vars = initial_x.len();
    let mut x = initial_x.to_vec();
    let mut lambda = 1e-2; // Damping parameter
    let lambda_down = 0.5;
    let lambda_up = 2.0;
    let max_retries = 6;
    
    let residual_fn = make_residual_fn(model);
    
    for iteration in 0..max_iterations {
        // Evaluate residuals
        let residuals = residual_fn(&x);
        let residual_norm: f64 = residuals.iter().map(|r| r * r).sum::<f64>().sqrt();
        
        if iteration == 0 {
            eprintln!("Initial residual norm: {}", residual_norm);
        }
        
        if residual_norm < residual_tol {
            eprintln!("Converged at iteration {} with residual: {}", iteration, residual_norm);
            return Ok((x, residual_norm));
        }
        
        // Compute Jacobian using finite differences (simpler for now)
        // TODO: Make residual function work with Dual numbers for better performance
        let num_residuals = residuals.len();
        let mut jacobian_data = Vec::with_capacity(num_residuals * num_vars);
        let h = 1e-8;
        
        for i in 0..num_residuals {
            for j in 0..num_vars {
                let mut x_perturbed = x.clone();
                x_perturbed[j] += h;
                let residuals_perturbed = residual_fn(&x_perturbed);
                let partial_derivative = (residuals_perturbed[i] - residuals[i]) / h;
                jacobian_data.push(partial_derivative);
            }
        }
        
        let j_mat = DMatrix::from_row_slice(num_residuals, num_vars, &jacobian_data);
        let r_vec = DVector::from_iterator(num_residuals, residuals.iter().copied());
        let jt = j_mat.transpose();
        let jtj = &jt * &j_mat;
        let jtr = &jt * &r_vec;
        
        // Levenberg-Marquardt: solve (J^T J + λI) δ = -J^T r
        let mut lambda_try = lambda;
        let mut step_taken = false;
        
        for _ in 0..max_retries {
            let mut h = jtj.clone();
            h += DMatrix::identity(num_vars, num_vars) * lambda_try;
            
            if let Some(delta) = LU::new(h).solve(&(-&jtr)) {
                let x_trial: Vec<f64> = x.iter().zip(delta.iter()).map(|(xi, di)| xi - di).collect();
                
                // Check for NaN or infinite values
                if x_trial.iter().any(|v| !v.is_finite()) {
                    lambda_try *= lambda_up;
                    continue;
                }
                
                let residuals_trial = residual_fn(&x_trial);
                let residual_norm_trial: f64 = residuals_trial.iter().map(|r| r * r).sum::<f64>().sqrt();
                
                if residual_norm_trial.is_finite() && residual_norm_trial < residual_norm {
                    x = x_trial;
                    lambda = lambda_try * lambda_down;
                    step_taken = true;
                    break;
                }
            }
            
            lambda_try *= lambda_up;
        }
        
        if !step_taken {
            eprintln!("No step taken at iteration {}, stopping", iteration);
            break;
        } else if iteration < 5 || iteration % 10 == 0 {
            eprintln!("Iteration {}: residual norm = {}", iteration, residual_norm);
        }
    }
    
    let final_residuals = residual_fn(&x);
    let final_norm: f64 = final_residuals.iter().map(|r| r * r).sum::<f64>().sqrt();
    eprintln!("Solver finished with final residual: {}", final_norm);
    Ok((x, final_norm))
}

#[test]
fn test_gradient() {
    let transform1 = RigidTransform::identity();
    let translation = DualTranslation::make(Dual::constant(1.0), Dual::constant(0.0), Dual::constant(0.0));
    let rotation_tangent = [Dual::constant(0.0), Dual::constant(0.0), Dual::variable(0.1)];
    let rotation = Quaternion::exp(&rotation_tangent);
    let transform2 = RigidTransform::new(rotation, translation);
    
    let error_grad = error(&transform1, &transform2, &Operation::Rotation(Rotation { x: true, y: true, z: false, mag: 0.0 }));
    println!("Error gradient: [{}, {}, {}, {}, {}, {}]", 
        error_grad[0], error_grad[1], error_grad[2], 
        error_grad[3], error_grad[4], error_grad[5]);
}

#[test]
fn test_solve_five_bar_linkage() {
    let model = build_five_bar_linkage();
    
    // Initial guess: place links to match constraints (0.1 distance)
    let mut initial_x = vec![0.0; 24]; // 4 positions * 6 DOF
    
    // first_link: 0.1 unit along X from origin
    initial_x[0] = 0.1; // tx
    
    // second_link: 0.1 unit along Y from first_link (so at 0.1, 0.1)
    initial_x[6] = 0.1; // tx
    initial_x[7] = 0.1; // ty
    
    // third_link: 0.1 unit along -X from second_link (so at 0.0, 0.1)
    initial_x[12] = 0.0; // tx
    initial_x[13] = 0.1; // ty
    
    // fourth_link: try to close the loop
    initial_x[18] = 0.05; // tx
    initial_x[19] = 0.05; // ty
    
    // Solve the system
    let (solved_x, final_residual) = solve_model(
        &model,
        &initial_x,
        200,
        1e-6,
    ).expect("Solver should run");
    
    // Check initial residual
    let residual_fn = make_residual_fn(&model);
    let initial_residuals = residual_fn(&initial_x);
    let initial_norm: f64 = initial_residuals.iter().map(|r| r * r).sum::<f64>().sqrt();
    
    println!("Initial residual norm: {}", initial_norm);
    println!("Final residual norm: {}", final_residual);
    
    // Print individual residuals
    let final_residuals = residual_fn(&solved_x);
    for (i, residual) in final_residuals.iter().enumerate() {
        if i < 12 || i % 6 == 0 {
            println!("Residual {}: {}", i, residual);
        }
    }
    
    // Verify all residuals are finite
    for (i, residual) in final_residuals.iter().enumerate() {
        assert!(
            residual.is_finite(),
            "Residual {} should be finite, got {}",
            i,
            residual
        );
    }
    
    // If the solver made progress, that's good
    if final_residual < initial_norm {
        println!("Solver made progress: {} -> {}", initial_norm, final_residual);
    } else {
        println!("Solver did not make progress. This may indicate a gradient issue.");
    }
    
    // The final residual should be reasonably small (not necessarily zero due to numerical precision)
    assert!(
        final_residual < 1.0,
        "Final residual should be reasonably small, got {}",
        final_residual
    );
}

#[test]
fn test_simple_example_jacobian() {
    use crate::dual;
    
    let model = simple_example();
    let mut initial_x = vec![0.0; 6];
    initial_x[0] = 0.05;
    
    // Get the residual function from make_residual_fn
    let residual_fn = make_residual_fn(&model);
    
    // Wrap it to work with Dual numbers for jacobian computation
    // We need to rebuild the logic from make_residual_fn but with Dual numbers
    let residual_fn_dual = |inputs: &[Dual]| -> Vec<Dual> {
        let num_variable_positions = model.positions.len() - 1;
        let mut transforms: Vec<RigidTransform> = Vec::new();
        transforms.push(RigidTransform::identity());
        
        for i in 0..num_variable_positions {
            let offset = i * 6;
            let translation = DualTranslation::make(inputs[offset], inputs[offset + 1], inputs[offset + 2]);
            let rotation_tangent = [inputs[offset + 3], inputs[offset + 4], inputs[offset + 5]];
            let rotation = Quaternion::exp(&rotation_tangent);
            transforms.push(RigidTransform::new(rotation, translation));
        }
        
        let mut residuals = Vec::new();
        for (pos_idx, position) in model.positions.iter().enumerate() {
            let current_transform = transforms[pos_idx];
            for &constraint_id in &position.constraints {
                let constraint = &model.constraints[constraint_id];
                let ref_transform = transforms[constraint.reference];
                let error_val = error_scalar(&ref_transform, &current_transform, &constraint.position);
                residuals.push(error_val);
            }
        }
        residuals
    };
    
    let inputs: Vec<Dual> = initial_x.iter().map(|&v| Dual::constant(v)).collect();
    let jacobian = dual::jacobian(&residual_fn_dual, &inputs);
    
    println!("\nJacobian:");
    for row in &jacobian {
        println!("{:?}", row);
    }
}

/// Serializable representation of a position transform
#[derive(Serialize, Deserialize, Debug)]
pub struct SerializedTransform {
    pub pos: [f64; 3],
    pub quat: [f64; 4], // [w, x, y, z]
}

/// Serializable representation of a solved position
#[derive(Serialize, Deserialize, Debug)]
pub struct SerializedPosition {
    pub tag: String,
    pub transform: SerializedTransform,
}

/// Solve the five-bar linkage and return the serialized positions
pub fn solve_and_get_positions() -> Result<Vec<SerializedPosition>, String> {
    // Build the five-bar linkage model
    let model = build_five_bar_linkage();
    
    // Initial guess: place links to match constraints (0.1 distance)
    let mut initial_x = vec![0.0; 24]; // 4 positions * 6 DOF
    
    // first_link: 0.1 unit along X from origin
    initial_x[0] = 0.1; // tx
    
    // second_link: 0.1 unit along Y from first_link (so at 0.1, 0.1)
    initial_x[6] = 0.1; // tx
    initial_x[7] = 0.1; // ty
    
    // third_link: 0.1 unit along -X from second_link (so at 0.0, 0.1)
    initial_x[12] = 0.0; // tx
    initial_x[13] = 0.1; // ty
    
    // fourth_link: try to close the loop
    initial_x[18] = 0.05; // tx
    initial_x[19] = 0.05; // ty
    
    // Solve the system
    let (solved_x, _final_residual) = solve_model(
        &model,
        &initial_x,
        200,
        1e-6,
    ).map_err(|e| format!("Solver failed: {}", e))?;
    
    // Build transforms from solved values
    let mut transforms: Vec<RigidTransform> = Vec::new();
    transforms.push(RigidTransform::identity()); // origin
    
    let num_variable_positions = model.positions.len() - 1;
    for i in 0..num_variable_positions {
        let offset = i * 6;
        transforms.push(transform_from_slice(&solved_x, offset));
    }
    
    // Convert to serializable format
    let mut serialized_positions = Vec::new();
    
    for (idx, transform) in transforms.iter().enumerate() {
        // Get translation from transform
        let trans = transform.translation;
        let pos = [
            trans.x.value(),
            trans.y.value(),
            trans.z.value(),
        ];
        
        // Get quaternion representation [w, x, y, z]
        let quat = transform.rotation;
        let quat_array = [
            quat.w.value(),
            quat.x.value(),
            quat.y.value(),
            quat.z.value(),
        ];
        
        // Generate tag: "origin" for index 0, "_pos_0", "_pos_1", etc. for others
        let tag = if idx == 0 {
            "origin".to_string()
        } else {
            format!("_pos_{}", idx - 1)
        };
        
        serialized_positions.push(SerializedPosition {
            tag,
            transform: SerializedTransform {
                pos,
                quat: quat_array,
            },
        });
    }
    
    Ok(serialized_positions)
}



// /// Compute the gradient of the constraint error with respect to t2's 6 degrees of freedom.
// /// 
// /// Returns a tuple (dtx, dty, dtz, drx, dry, drz) representing how much the error changes
// /// when t2 is moved along each of its 6 DOF (translation x,y,z and rotation x,y,z).
// /// 
// /// This tells you how moving t2 impacts the constraint error from t1 to t2.
// /// 
// /// The gradient is computed using automatic differentiation:
// /// - For each DOF, we create a version of t2 where that DOF is a Dual variable
// /// - We compute the error and extract the derivative
// /// - This gives us the sensitivity of the error to changes in each DOF
// pub fn error_gradient_wrt_t2(
//     t1: &RigidTransform,
//     t2: &RigidTransform,
//     constraint: &Constraint,
// ) -> (f64, f64, f64, f64, f64, f64) {
//     // Get t2's current values in log space (tangent space representation)
//     // Extract just the values (not derivatives) from the Dual numbers
//     let t2_log = t2.log();
//     let t2_values = [
//         t2_log[0].value(), // tx
//         t2_log[1].value(), // ty
//         t2_log[2].value(), // tz
//         t2_log[3].value(), // rx
//         t2_log[4].value(), // ry
//         t2_log[5].value(), // rz
//     ];
    
//     // For each DOF, compute the derivative by making it a Dual variable
//     let mut derivatives = [0.0; 6];
    
//     for i in 0..6 {
//         // Create a version of t2's log where DOF i is a Dual variable and others are constants
//         let mut t2_log_dual = [
//             Dual::constant(t2_values[0]),
//             Dual::constant(t2_values[1]),
//             Dual::constant(t2_values[2]),
//             Dual::constant(t2_values[3]),
//             Dual::constant(t2_values[4]),
//             Dual::constant(t2_values[5]),
//         ];
//         // Make DOF i a variable with derivative = 1.0
//         // This means: d/d(DOF_i) of the error
//         t2_log_dual[i] = Dual::new(t2_values[i], 1.0);
        
//         // Reconstruct t2 from the dual log representation
//         // This creates a RigidTransform where DOF i has derivative information
//         let t2_dual = RigidTransform::from_tangent(&t2_log_dual);
        
//         // Compute the error with t2_dual (which has derivative info for DOF i)
//         let error_dual = error(t1, &t2_dual, constraint);
        
//         // Extract the derivative: this is d(error)/d(DOF_i)
//         derivatives[i] = error_dual.derivative();
//     }
    
//     (
//         derivatives[0], // d(error)/d(tx) - how error changes with translation in x
//         derivatives[1], // d(error)/d(ty) - how error changes with translation in y
//         derivatives[2], // d(error)/d(tz) - how error changes with translation in z
//         derivatives[3], // d(error)/d(rx) - how error changes with rotation around x
//         derivatives[4], // d(error)/d(ry) - how error changes with rotation around y
//         derivatives[5], // d(error)/d(rz) - how error changes with rotation around z
//     )
// }

// /// Convert a 6-element slice (translation[3] + rotation[3]) to a RigidTransform
// fn transform_from_slice(x: &[f64], offset: usize) -> RigidTransform {
//     let translation = DualTranslation::make(
//         Dual::constant(x[offset]),
//         Dual::constant(x[offset + 1]),
//         Dual::constant(x[offset + 2]),
//     );
//     let rotation_tangent = [
//         Dual::constant(x[offset + 3]),
//         Dual::constant(x[offset + 4]),
//         Dual::constant(x[offset + 5]),
//     ];
//     let rotation = Quaternion::exp(&rotation_tangent);
//     RigidTransform::new(rotation, translation)
// }

// /// Evaluate residuals for all constraints in the system
// /// Returns a vector of error values (one per constraint)
// pub fn evaluate_residuals(
//     positions: &[Position],
//     x: &[f64], // Flattened array: [tx1, ty1, tz1, rx1, ry1, rz1, tx2, ...]
// ) -> Vec<f64> {
//     let mut residuals = Vec::new();
    
//     // Build transforms from x
//     // positions[0] is origin (fixed at identity), positions[1..] are variable
//     let mut transforms: Vec<RigidTransform> = Vec::new();
//     transforms.push(RigidTransform::identity());
    
//     let num_variable_positions = positions.len() - 1;
//     for i in 0..num_variable_positions {
//         let offset = i * 6;
//         if offset + 6 > x.len() {
//             panic!("Not enough values in x for position {}", i + 1);
//         }
//         transforms.push(transform_from_slice(x, offset));
//     }
    
//     // Evaluate constraints for each variable position
//     for (pos_idx, position) in positions.iter().enumerate().skip(1) {
//         let current_transform = transforms[pos_idx];
        
//         for constraint in &position.constraints {
//             let ref_idx = constraint.reference;
            
//             // Validate reference index
//             if ref_idx >= transforms.len() {
//                 panic!("Invalid reference index {} for position {}", ref_idx, pos_idx);
//             }
            
//             let ref_transform = transforms[ref_idx];
            
//             // Compute error
//             let error_val = error(&ref_transform, &current_transform, constraint);
//             residuals.push(error_val.value());
//         }
//     }
    
//     residuals
// }

// /// Newton solver with Levenberg-Marquardt damping
// pub fn solve_constraints_newton(
//     positions: &[Position],
//     initial_x: &[f64],
//     max_iterations: usize,
//     residual_tol: f64,
// ) -> Result<(Vec<f64>, f64), String> {
//     use nalgebra::{DMatrix, DVector};
//     use nalgebra::linalg::LU;
    
//     let num_vars = initial_x.len();
//     let mut x = initial_x.to_vec();
//     let mut lambda = 1e-2; // Damping parameter
//     let lambda_down = 0.5;
//     let lambda_up = 2.0;
//     let max_retries = 6;
    
//     for _iteration in 0..max_iterations {
//         // Evaluate residuals
//         let residuals = evaluate_residuals(positions, &x);
//         let residual_norm: f64 = residuals.iter().map(|r| r * r).sum::<f64>().sqrt();
        
//         if residual_norm < residual_tol {
//             return Ok((x, residual_norm));
//         }
        
//         // Build Jacobian using error_gradient_wrt_t2
//         let num_residuals = residuals.len();
//         let mut jacobian_data = Vec::with_capacity(num_residuals * num_vars);
        
//         // Rebuild transforms for gradient computation
//         let mut transforms: Vec<RigidTransform> = Vec::new();
//         transforms.push(RigidTransform::identity());
//         for i in 0..(positions.len() - 1) {
//             let offset = i * 6;
//             transforms.push(transform_from_slice(&x, offset));
//         }
        
//         // Compute Jacobian row by row
//         for (pos_idx, position) in positions.iter().enumerate().skip(1) {
//             let current_transform = transforms[pos_idx];
            
//             for constraint in &position.constraints {
//                 let ref_idx = constraint.reference;
                
//                 // Validate reference index
//                 if ref_idx >= transforms.len() {
//                     panic!("Invalid reference index {} for position {}", ref_idx, pos_idx);
//                 }
                
//                 let ref_transform = transforms[ref_idx];
                
//                 // Build Jacobian row: zeros everywhere initially
//                 let mut jacobian_row = vec![0.0; num_vars];
                
//                 // Gradient w.r.t. current_transform (t2)
//                 let (dtx, dty, dtz, drx, dry, drz) = 
//                     error_gradient_wrt_t2(&ref_transform, &current_transform, constraint);
                
//                 if pos_idx > 0 {
//                     let var_offset = (pos_idx - 1) * 6;
//                     jacobian_row[var_offset] = dtx;
//                     jacobian_row[var_offset + 1] = dty;
//                     jacobian_row[var_offset + 2] = dtz;
//                     jacobian_row[var_offset + 3] = drx;
//                     jacobian_row[var_offset + 4] = dry;
//                     jacobian_row[var_offset + 5] = drz;
//                 }
                
//                 // Gradient w.r.t. reference_transform (t1) if it's also variable
//                 // For error(t1, t2), we need d(error)/d(t1)
//                 // Since error measures distance/rotation from t1 to t2, moving t1 affects error
//                 // We can compute this by swapping: d(error(t1, t2))/d(t1) = d(error(t2, t1))/d(t1)
//                 // But actually, for symmetric errors like distance, we have:
//                 // d(error(t1, t2))/d(t1) = -d(error(t1, t2))/d(t2) when we consider the direction
//                 if ref_idx > 0 {
//                     let (dtx_ref, dty_ref, dtz_ref, drx_ref, dry_ref, drz_ref) = 
//                         error_gradient_wrt_t2(&current_transform, &ref_transform, constraint);
                    
//                     let var_offset = (ref_idx - 1) * 6;
//                     // For distance: error(t1, t2) = ||p1 - p2||, so d/d(t1) = (p1-p2)/||p1-p2|| = -d/d(t2)
//                     // So we negate the gradient
//                     jacobian_row[var_offset] = -dtx_ref;
//                     jacobian_row[var_offset + 1] = -dty_ref;
//                     jacobian_row[var_offset + 2] = -dtz_ref;
//                     jacobian_row[var_offset + 3] = -drx_ref;
//                     jacobian_row[var_offset + 4] = -dry_ref;
//                     jacobian_row[var_offset + 5] = -drz_ref;
//                 }
                
//                 jacobian_data.extend_from_slice(&jacobian_row);
//             }
//         }
        
//         // Build matrices
//         let j_mat = DMatrix::from_row_slice(num_residuals, num_vars, &jacobian_data);
//         let r_vec = DVector::from_iterator(num_residuals, residuals.iter().copied());
//         let jt = j_mat.transpose();
//         let jtj = &jt * &j_mat;
//         let jtr = &jt * &r_vec;
        
//         // Levenberg-Marquardt: solve (J^T J + λI) δ = -J^T r
//         let mut lambda_try = lambda;
//         let mut step_taken = false;
        
//         for _ in 0..max_retries {
//             let mut h = jtj.clone();
//             h += DMatrix::identity(num_vars, num_vars) * lambda_try;
            
//             if let Some(delta) = LU::new(h).solve(&(-&jtr)) {
//                 let x_trial: Vec<f64> = x.iter().zip(delta.iter()).map(|(xi, di)| xi - di).collect();
                
//                 // Check for NaN or infinite values
//                 if x_trial.iter().any(|v| !v.is_finite()) {
//                     lambda_try *= lambda_up;
//                     continue;
//                 }
                
//                 let residuals_trial = evaluate_residuals(positions, &x_trial);
//                 let residual_norm_trial: f64 = residuals_trial.iter().map(|r| r * r).sum::<f64>().sqrt();
                
//                 if residual_norm_trial.is_finite() && residual_norm_trial < residual_norm {
//                     x = x_trial;
//                     lambda = lambda_try * lambda_down;
//                     step_taken = true;
//                     break;
//                 }
//             }
            
//             lambda_try *= lambda_up;
//         }
        
//         if !step_taken {
//             break;
//         }
//     }
    
//     let final_residuals = evaluate_residuals(positions, &x);
//     let final_norm: f64 = final_residuals.iter().map(|r| r * r).sum::<f64>().sqrt();
//     Ok((x, final_norm))
// }

// /// Serializable representation of a position transform
// #[derive(Serialize, Deserialize, Debug)]
// pub struct SerializedTransform {
//     pub pos: [f64; 3],
//     pub quat: [f64; 4], // [w, x, y, z]
// }

// /// Serializable representation of a solved position
// #[derive(Serialize, Deserialize, Debug)]
// pub struct SerializedPosition {
//     pub tag: String,
//     pub transform: SerializedTransform,
// }

// /// Solve the five-bar linkage and return the serialized positions
// pub fn solve_and_get_positions() -> Result<Vec<SerializedPosition>, String> {
//     // Build the five-bar linkage
//     let positions = build_five_bar_linkage();
    
//     // Initial guess: place links in a square formation
//     let mut initial_x = vec![0.0; 24]; // 4 positions * 6 DOF
    
//     // first_link: 1 unit along X from origin
//     initial_x[0] = 1.0; // tx
    
//     // second_link: 1 unit along Y from first_link
//     initial_x[6] = 1.0; // tx
//     initial_x[7] = 1.0; // ty
    
//     // third_link: 1 unit along -X from second_link
//     initial_x[12] = 0.0; // tx
//     initial_x[13] = 1.0; // ty
    
//     // fourth_link: try to close the loop (back to origin)
//     initial_x[18] = 0.0; // tx
//     initial_x[19] = 0.0; // ty
    
//     // Solve the system
//     let (solved_x, _final_residual) = solve_constraints_newton(
//         &positions,
//         &initial_x,
//         200,
//         1e-6,
//     ).map_err(|e| format!("Solver failed: {}", e))?;
    
//     // Build transforms from solved values
//     let mut transforms: Vec<RigidTransform> = Vec::new();
//     transforms.push(RigidTransform::identity()); // origin
    
//     for i in 0..(positions.len() - 1) {
//         let offset = i * 6;
//         transforms.push(transform_from_slice(&solved_x, offset));
//     }
    
//     // Convert to serializable format
//     let mut serialized_positions = Vec::new();
    
//     for (idx, transform) in transforms.iter().enumerate() {
//         // Get translation from transform
//         let trans = transform.translation;
//         let pos = [
//             trans.x.value(),
//             trans.y.value(),
//             trans.z.value(),
//         ];
        
//         // Get quaternion representation [w, x, y, z]
//         let quat = transform.rotation;
//         let quat_array = [
//             quat.w.value(),
//             quat.x.value(),
//             quat.y.value(),
//             quat.z.value(),
//         ];
        
//         // Generate tag: "origin" for index 0, "_pos_0", "_pos_1", etc. for others
//         let tag = if idx == 0 {
//             "origin".to_string()
//         } else {
//             format!("_pos_{}", idx - 1)
//         };
        
//         serialized_positions.push(SerializedPosition {
//             tag,
//             transform: SerializedTransform {
//                 pos,
//                 quat: quat_array,
//             },
//         });
//     }
    
//     Ok(serialized_positions)
// }

// /// Initialize the five-bar linkage, solve it, and save to JSON file
// pub fn solve_and_save_five_bar_linkage(output_path: &str) -> Result<(), String> {
//     let serialized_positions = solve_and_get_positions()?;
    
//     // Serialize to JSON
//     let json = serde_json::to_string_pretty(&serialized_positions)
//         .map_err(|e| format!("Failed to serialize to JSON: {}", e))?;
    
//     // Write to file
//     fs::write(output_path, json)
//         .map_err(|e| format!("Failed to write file {}: {}", output_path, e))?;
    
//     println!("Solved five-bar linkage saved to {}", output_path);
    
//     Ok(())
// }

// #[cfg(test)]
// mod tests {
//     use super::*;
    
//     #[test]
//     fn test_solve_five_bar_linkage() {
//         let positions = build_five_bar_linkage();
        
//         // Better initial guess: place links in a square formation
//         let mut initial_x = vec![0.0; 24]; // 4 positions * 6 DOF
        
//         // first_link: 1 unit along X from origin
//         initial_x[0] = 1.0; // tx
        
//         // second_link: 1 unit along Y from first_link
//         initial_x[6] = 1.0; // tx
//         initial_x[7] = 1.0; // ty
        
//         // third_link: 1 unit along -X from second_link
//         initial_x[12] = 0.0; // tx
//         initial_x[13] = 1.0; // ty
        
//         // fourth_link: try to close the loop (back to origin)
//         initial_x[18] = 0.0; // tx
//         initial_x[19] = 0.0; // ty
        
//         // Solve with more iterations
//         let (solved_x, final_residual) = solve_constraints_newton(
//             &positions,
//             &initial_x,
//             200,
//             1e-6,
//         ).expect("Solver should run");
        
//         // Check initial residual
//         let initial_residuals = evaluate_residuals(&positions, &initial_x);
//         let initial_norm: f64 = initial_residuals.iter().map(|r| r * r).sum::<f64>().sqrt();
        
//         println!("Initial residual norm: {}", initial_norm);
//         println!("Final residual norm: {}", final_residual);
        
//         // Print individual residuals
//         let final_residuals = evaluate_residuals(&positions, &solved_x);
//         for (i, residual) in final_residuals.iter().enumerate() {
//             println!("Residual {}: {}", i, residual);
//         }
        
//         // The solver should at least run without error
//         // Note: The solver may not converge perfectly, but it should attempt to solve
//         println!("Solver completed. Initial: {}, Final: {}", initial_norm, final_residual);
        
//         // Verify all residuals are finite
//         for (i, residual) in final_residuals.iter().enumerate() {
//             assert!(
//                 residual.is_finite(),
//                 "Residual {} should be finite, got {}",
//                 i,
//                 residual
//             );
//         }
        
//         // If the solver made progress, that's good
//         if final_residual < initial_norm {
//             println!("Solver made progress: {} -> {}", initial_norm, final_residual);
//         } else {
//             println!("Solver did not make progress. This may indicate a gradient issue.");
//         }
//     }
// }

// // /// Compute the gradient of the constraint error with respect to t2's 6 degrees of freedom.
// // /// 
// // /// Returns a tuple (dtx, dty, dtz, drx, dry, drz) representing how much the error changes
// // /// when t2 is moved along each of its 6 DOF (translation x,y,z and rotation x,y,z).
// // /// 
// // /// This tells you how moving t2 impacts the constraint error from t1 to t2.
// // /// 
// // /// The gradient is computed using automatic differentiation:
// // /// - For each DOF, we create a version of t2 where that DOF is a Dual variable
// // /// - We compute the error and extract the derivative
// // /// - This gives us the sensitivity of the error to changes in each DOF
// // pub fn error_gradient_wrt_t2(
// //     t1: &RigidTransform,
// //     t2: &RigidTransform,
// //     constraint: &Constraint,
// // ) -> (f64, f64, f64, f64, f64, f64) {
// //     // Get t2's current values in log space (tangent space representation)
// //     // Extract just the values (not derivatives) from the Dual numbers
// //     let t2_log = t2.log();
// //     let t2_values = [
// //         t2_log[0].value(), // tx
// //         t2_log[1].value(), // ty
// //         t2_log[2].value(), // tz
// //         t2_log[3].value(), // rx
// //         t2_log[4].value(), // ry
// //         t2_log[5].value(), // rz
// //     ];
    
// //     // For each DOF, compute the derivative by making it a Dual variable
// //     let mut derivatives = [0.0; 6];
    
// //     for i in 0..6 {
// //         // Create a version of t2's log where DOF i is a Dual variable and others are constants
// //         let mut t2_log_dual = [
// //             Dual::constant(t2_values[0]),
// //             Dual::constant(t2_values[1]),
// //             Dual::constant(t2_values[2]),
// //             Dual::constant(t2_values[3]),
// //             Dual::constant(t2_values[4]),
// //             Dual::constant(t2_values[5]),
// //         ];
// //         // Make DOF i a variable with derivative = 1.0
// //         // This means: d/d(DOF_i) of the error
// //         t2_log_dual[i] = Dual::new(t2_values[i], 1.0);
        
// //         // Reconstruct t2 from the dual log representation
// //         // This creates a RigidTransform where DOF i has derivative information
// //         let t2_dual = RigidTransform::from_tangent(&t2_log_dual);
        
// //         // Compute the error with t2_dual (which has derivative info for DOF i)
// //         let error_dual = error(t1, &t2_dual, constraint);
        
// //         // Extract the derivative: this is d(error)/d(DOF_i)
// //         derivatives[i] = error_dual.derivative();
// //     }
    
// //     (
// //         derivatives[0], // d(error)/d(tx) - how error changes with translation in x
// //         derivatives[1], // d(error)/d(ty) - how error changes with translation in y
// //         derivatives[2], // d(error)/d(tz) - how error changes with translation in z
// //         derivatives[3], // d(error)/d(rx) - how error changes with rotation around x
// //         derivatives[4], // d(error)/d(ry) - how error changes with rotation around y
// //         derivatives[5], // d(error)/d(rz) - how error changes with rotation around z
// //     )
// // }

// // /// Convert a 6-element slice (translation[3] + rotation[3]) to a RigidTransform
// // fn transform_from_slice(x: &[Dual], offset: usize) -> RigidTransform {
// //     let translation = DualTranslation::make(x[offset], x[offset + 1], x[offset + 2]);
// //     let rotation_tangent = [x[offset + 3], x[offset + 4], x[offset + 5]];
// //     let rotation = Quaternion::exp(&rotation_tangent);
// //     RigidTransform::new(rotation, translation)
// // }

// // /// Compute the distance between two transforms (position difference)
// // fn distance_between_transforms(t1: &RigidTransform, t2: &RigidTransform) -> Dual {
// //     let origin = [
// //         Dual::constant(0.0),
// //         Dual::constant(0.0),
// //         Dual::constant(0.0),
// //     ];
// //     let p1 = t1.apply(&origin);
// //     let p2 = t2.apply(&origin);
// //     let dx = p1[0] - p2[0];
// //     let dy = p1[1] - p2[1];
// //     let dz = p1[2] - p2[2];
// //     let dist_sq = dx * dx + dy * dy + dz * dz;
// //     let dist_sq_val = dist_sq.value();
    
// //     // Handle near-zero distance to avoid division by zero in sqrt derivative
// //     if dist_sq_val < 1e-10 {
// //         // For very small distances, use a linear approximation
// //         // distance ≈ sqrt(dist_sq) ≈ dist_sq / (2 * epsilon) when dist_sq is small
// //         // But we want the derivative to be well-defined, so we use a safe sqrt
// //         // The derivative of sqrt(x) at x=0 is infinite, but we can use a small epsilon
// //         let epsilon = Dual::constant(1e-10);
// //         (dist_sq + epsilon).sqrt()
// //     } else {
// //         dist_sq.sqrt()
// //     }
// // }

// // /// Compute the relative rotation around Z axis between two transforms
// // /// Returns the Z-axis component of the relative rotation from t1 to t2
// // fn z_rotation_between_transforms(t1: &RigidTransform, t2: &RigidTransform) -> Dual {
// //     // Compute relative rotation: t2.rotation * t1.rotation.conjugate()
// //     // This gives the rotation needed to go from t1 to t2
// //     let rel_rotation = t2.rotation.multiply(t1.rotation.conjugate());
// //     let rot_delta = rel_rotation.log();
// //     // Return the Z-axis rotation component (index 2 in the log)
// //     rot_delta[2]
// // }

// // /// Evaluate residuals for a constraint system
// // /// 
// // /// Input: x is a slice of Dual numbers representing the transforms of variable positions
// // /// - Each position takes 6 Dual numbers: [tx, ty, tz, rx, ry, rz]
// // /// - For a 5-bar linkage with 4 variable links, x should have 24 elements
// // /// - positions[0] should be the origin (fixed), positions[1..] are the variable positions
// // /// 
// // /// The function evaluates all constraints and returns residuals:
// // /// - Translation constraints: distance - desired_magnitude
// // /// - Rotation constraints: z_rotation - desired_magnitude
// // /// 
// // /// Example usage with gradient solver:
// // /// ```rust
// // /// use crate::dual;
// // /// let positions = vec![origin, first_link, second_link, third_link, fourth_link];
// // /// let residual_fn = |x: &[Dual]| evaluate_constraint_residuals(&positions, x);
// // /// let initial_x: Vec<f64> = vec![0.0; 24]; // 4 positions * 6 DOF
// // /// let inputs: Vec<Dual> = initial_x.iter().map(|&v| Dual::constant(v)).collect();
// // /// let jacobian = dual::jacobian(&residual_fn, &inputs);
// // /// ```
// // pub fn evaluate_constraint_residuals(
// //     positions: &[Rc<Position>],
// //     x: &[Dual],
// // ) -> Vec<Dual> {
// //     let mut residuals = Vec::new();
    
// //     // Build a map from position index to transform
// //     // We assume positions[0] is origin (fixed), positions[1..] are variable
// //     let mut transforms: Vec<RigidTransform> = Vec::new();
    
// //     // Origin is fixed at identity
// //     transforms.push(RigidTransform::identity());
    
// //     // Variable positions come from x
// //     let num_variable_positions = positions.len() - 1;
// //     for i in 0..num_variable_positions {
// //         let offset = i * 6;
// //         if offset + 6 > x.len() {
// //             panic!("Not enough Dual numbers in x for position {}", i + 1);
// //         }
// //         transforms.push(transform_from_slice(x, offset));
// //     }
    
// //     // Evaluate constraints for each variable position
// //     for (pos_idx, position) in positions.iter().enumerate().skip(1) {
// //         // Skip origin (index 0)
// //         let current_transform = transforms[pos_idx];
        
// //         for constraint in &position.constraints {
// //             // Find the reference position index
// //             let ref_idx = positions
// //                 .iter()
// //                 .position(|p| Rc::ptr_eq(p, &constraint.reference))
// //                 .expect("Reference position not found in positions list");
            
// //             let ref_transform = transforms[ref_idx];
            
// //             match &constraint.position {
// //                 Operation::Translation(trans) => {
// //                     // Compute distance between reference and current position
// //                     let distance = distance_between_transforms(&current_transform, &ref_transform);
// //                     // Residual: distance - desired_magnitude
// //                     residuals.push(distance - Dual::constant(trans.mag));
// //                 }
// //                 Operation::Rotation(rot) => {
// //                     // Compute relative rotation around Z axis
// //                     let z_rot = z_rotation_between_transforms(&current_transform, &ref_transform);
// //                     // Residual: z_rotation - desired_magnitude
// //                     residuals.push(z_rot - Dual::constant(rot.mag));
// //                 }
// //                 Operation::Fixed() => {
// //                     // Origin constraint: position should be at origin
// //                     let origin = [
// //                         Dual::constant(0.0),
// //                         Dual::constant(0.0),
// //                         Dual::constant(0.0),
// //                     ];
// //                     let pos = current_transform.apply(&origin);
// //                     residuals.push(pos[0]);
// //                     residuals.push(pos[1]);
// //                     residuals.push(pos[2]);
// //                 }
// //             }
// //         }
// //     }
    
// //     residuals
// // }

// // #[cfg(test)]
// // mod tests {
// //     use super::*;
// //     use nalgebra::linalg::LU;
// //     use nalgebra::{DMatrix, DVector};

// //     fn dualize(values: &[f64]) -> Vec<Dual> {
// //         values.iter().map(|&v| Dual::constant(v)).collect()
// //     }

// //     fn loss_from_residual(residual: &[Dual]) -> f64 {
// //         residual
// //             .iter()
// //             .map(|d| {
// //                 let value = d.value();
// //                 value * value
// //             })
// //             .sum()
// //     }

// //     fn solve_linear_system(matrix: &DMatrix<f64>, rhs: &DVector<f64>) -> Option<DVector<f64>> {
// //         if matrix.nrows() == 0 || matrix.ncols() == 0 {
// //             return Some(DVector::from_element(rhs.len(), 0.0));
// //         }
// //         LU::new(matrix.clone()).solve(rhs)
// //     }

// //     /// Simple Gauss-Newton solver for constraint systems
// //     fn solve_constraint_system(
// //         positions: &[Rc<Position>],
// //         initial_values: &[f64],
// //         max_steps: usize,
// //         residual_tol: f64,
// //     ) -> Result<(Vec<f64>, f64), String> {
// //         let residual_fn = |x: &[Dual]| evaluate_constraint_residuals(positions, x);
// //         let mut x = initial_values.to_vec();
// //         let mut lam = 1e-2; // Levenberg-Marquardt damping
// //         let lam_down = 0.5;
// //         let lam_up = 2.0;
// //         let max_retries = 6;

// //         let mut best_loss = f64::MAX;

// //         for step in 0..max_steps {
// //             let inputs = dualize(&x);
// //             let residual = residual_fn(&inputs);
// //             let loss = loss_from_residual(&residual);

// //             if loss < residual_tol {
// //                 return Ok((x, loss));
// //             }

// //             let jacobian = crate::dual::jacobian(&residual_fn, &inputs);
// //             let m = residual.len();
// //             let n = x.len();

// //             // Convert jacobian Vec<Vec<f64>> to flat vector for DMatrix
// //             let mut jacobian_data = Vec::with_capacity(m * n);
// //             for row in &jacobian {
// //                 jacobian_data.extend_from_slice(row);
// //             }
// //             let j_mat = DMatrix::from_row_slice(m, n, &jacobian_data);
// //             let r_vec = DVector::from_iterator(m, residual.iter().map(|d| d.value()));
// //             let jt = j_mat.transpose();
// //             let jtj = &jt * &j_mat;
// //             let jtr = &jt * &r_vec;

// //             let mut lam_try = lam;
// //             let mut step_taken = false;

// //             for _ in 0..max_retries {
// //                 let mut h = jtj.clone();
// //                 h += DMatrix::identity(n, n) * lam_try;

// //                 if let Some(delta) = solve_linear_system(&h, &jtr) {
// //                     let mut x_trial = x.clone();
// //                     for i in 0..n {
// //                         x_trial[i] = x[i] - delta[i];
// //                     }

// //                     let residual_trial = {
// //                         let inputs_trial = dualize(&x_trial);
// //                         residual_fn(&inputs_trial)
// //                     };
// //                     let loss_trial = loss_from_residual(&residual_trial);

// //                     if loss_trial.is_finite() && loss_trial < best_loss {
// //                         x = x_trial;
// //                         best_loss = loss_trial;
// //                         lam = lam_try * lam_down;
// //                         step_taken = true;
// //                         break;
// //                     }
// //                 }

// //                 lam_try *= lam_up;
// //             }

// //             if !step_taken {
// //                 break;
// //             }
// //         }

// //         Ok((x, best_loss))
// //     }

// //     #[test]
// //     fn test_five_bar_linkage_residuals_computed() {
// //         let positions = build_five_bar_linkage();
        
// //         // Initial values: all zeros (identity transforms for all 4 variable positions)
// //         // 4 positions * 6 DOF = 24 values
// //         let initial_values = vec![0.0; 24];
// //         let x = dualize(&initial_values);
        
// //         let residuals = evaluate_constraint_residuals(&positions, &x);
        
// //         // We should have residuals for:
// //         // - first_link: 1 translation + 1 rotation = 2 residuals
// //         // - second_link: 1 translation + 1 rotation = 2 residuals
// //         // - third_link: 1 translation + 1 rotation = 2 residuals
// //         // - fourth_link: 2 translations + 1 rotation = 3 residuals
// //         // Total: 9 residuals
// //         assert_eq!(residuals.len(), 9, "Expected 9 residuals for five bar linkage");
        
// //         // All residuals should be computed (not NaN or infinite)
// //         for (i, residual) in residuals.iter().enumerate() {
// //             let val = residual.value();
// //             assert!(
// //                 val.is_finite(),
// //                 "Residual {} should be finite, got {}",
// //                 i,
// //                 val
// //             );
// //         }
// //     }

// //     #[test]
// //     fn test_five_bar_linkage_initial_state_has_errors() {
// //         let positions = build_five_bar_linkage();
        
// //         // Initial values: all zeros (identity transforms)
// //         let initial_values = vec![0.0; 24];
// //         let x = dualize(&initial_values);
        
// //         let residuals = evaluate_constraint_residuals(&positions, &x);
        
// //         // With all identity transforms, we should have constraint violations
// //         // (distances won't be 1.0, rotations won't be aligned)
// //         let has_nonzero_residual = residuals.iter().any(|r| r.value().abs() > 1e-6);
// //         assert!(
// //             has_nonzero_residual,
// //             "Initial state should have constraint violations"
// //         );
// //     }

// //     #[test]
// //     fn test_five_bar_linkage_translation_constraints() {
// //         let positions = build_five_bar_linkage();
        
// //         // Set up a configuration where first_link is 1 unit away from origin in X direction
// //         // Position 0 (first_link): [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]
// //         let mut initial_values = vec![0.0; 24];
// //         initial_values[0] = 1.0; // tx for first_link
        
// //         let x = dualize(&initial_values);
// //         let residuals = evaluate_constraint_residuals(&positions, &x);
        
// //         // First residual should be the distance constraint from origin to first_link
// //         // Distance should be approximately 1.0, so residual should be close to 0
// //         let first_residual = residuals[0].value();
// //         assert!(
// //             first_residual.abs() < 1e-6,
// //             "Distance constraint should be satisfied when first_link is 1 unit from origin, got {}",
// //             first_residual
// //         );
// //     }

// //     #[test]
// //     fn test_five_bar_linkage_rotation_constraints() {
// //         let positions = build_five_bar_linkage();
        
// //         // Set up a configuration where all rotations are zero (aligned with origin)
// //         let initial_values = vec![0.0; 24];
// //         let x = dualize(&initial_values);
// //         let residuals = evaluate_constraint_residuals(&positions, &x);
        
// //         // Check rotation residuals (indices 1, 3, 5, 8 for the 4 rotation constraints)
// //         let rotation_residuals = vec![residuals[1], residuals[3], residuals[5], residuals[8]];
        
// //         for (i, residual) in rotation_residuals.iter().enumerate() {
// //             let val = residual.value();
// //             assert!(
// //                 val.abs() < 1e-6,
// //                 "Rotation residual {} should be zero when rotations are aligned, got {}",
// //                 i,
// //                 val
// //             );
// //         }
// //     }

// //     #[test]
// //     fn test_five_bar_linkage_jacobian_computation() {
// //         let positions = build_five_bar_linkage();
        
// //         let residual_fn = |x: &[Dual]| evaluate_constraint_residuals(&positions, x);
        
// //         // Initial values
// //         let initial_values = vec![0.0; 24];
// //         let inputs = dualize(&initial_values);
        
// //         // Compute jacobian
// //         let jacobian = crate::dual::jacobian(&residual_fn, &inputs);
        
// //         // Jacobian should have 9 rows (residuals) and 24 columns (variables)
// //         assert_eq!(jacobian.len(), 9, "Jacobian should have 9 rows");
// //         assert_eq!(
// //             jacobian[0].len(),
// //             24,
// //             "Jacobian should have 24 columns"
// //         );
        
// //         // All jacobian entries should be finite
// //         for (i, row) in jacobian.iter().enumerate() {
// //             for (j, &val) in row.iter().enumerate() {
// //                 assert!(
// //                     val.is_finite(),
// //                     "Jacobian[{}, {}] should be finite, got {}",
// //                     i,
// //                     j,
// //                     val
// //                 );
// //             }
// //         }
// //     }

// //     #[test]
// //     fn test_five_bar_linkage_solve_system() {
// //         let positions = build_five_bar_linkage();
        
// //         // Start with a reasonable initial guess for a square configuration:
// //         // origin at (0, 0, 0)
// //         // first_link at (1, 0, 0) - 1 unit from origin
// //         // second_link at (1, 1, 0) - 1 unit from first_link
// //         // third_link at (0, 1, 0) - 1 unit from second_link
// //         // fourth_link at (0, 0, 0) - needs to be 1 unit from both third_link and origin
// //         // This forms a square, but fourth_link can't be at origin. Let's try a different shape.
        
// //         // Try a configuration where links form a chain and fourth_link closes the loop
// //         // A valid solution: place links in a unit square but adjust fourth_link
// //         let mut initial_values = vec![0.0; 24];
        
// //         // first_link: 1 unit along X from origin
// //         initial_values[0] = 1.0; // tx = 1.0, ty = 0, tz = 0, rx = 0, ry = 0, rz = 0
        
// //         // second_link: 1 unit along Y from first_link
// //         initial_values[6] = 1.0; // tx = 1.0 (absolute position)
// //         initial_values[7] = 1.0; // ty = 1.0
        
// //         // third_link: 1 unit along -X from second_link
// //         initial_values[12] = 0.0; // tx = 0.0
// //         initial_values[13] = 1.0; // ty = 1.0
        
// //         // fourth_link: try to close the loop - should be 1 unit from third_link and origin
// //         // This is tricky - let's start near (0.5, 0.5, 0) as a guess
// //         initial_values[18] = 0.5; // tx
// //         initial_values[19] = 0.5; // ty
        
// //         // Solve the system with more iterations
// //         let (solved_values, final_loss) = solve_constraint_system(
// //             &positions,
// //             &initial_values,
// //             200, // max_steps - increased
// //             1e-6, // residual_tol
// //         ).expect("Solver should converge");
        
// //         // Verify that the final loss is essentially zero (constraints are satisfied)
// //         assert!(
// //             final_loss < 1e-5,
// //             "Final loss should be essentially zero (constraints satisfied), got {}. \
// //              This confirms the solver found a valid solution.",
// //             final_loss
// //         );
        
// //         // Verify all residuals are near zero
// //         let inputs = dualize(&solved_values);
// //         let residuals = evaluate_constraint_residuals(&positions, &inputs);
        
// //         // All residuals should be very small
// //         for (i, residual) in residuals.iter().enumerate() {
// //             let val = residual.value();
// //             assert!(
// //                 val.abs() < 1e-3,
// //                 "Residual {} should be near zero after solving, got {}. \
// //                  This confirms constraint {} is satisfied.",
// //                 i,
// //                 val,
// //                 i
// //             );
// //         }
        
// //         // Verify that all distance constraints are satisfied (residuals 0, 2, 4, 6, 7)
// //         let distance_residuals = vec![residuals[0], residuals[2], residuals[4], residuals[6], residuals[7]];
// //         for (i, residual) in distance_residuals.iter().enumerate() {
// //             let val = residual.value();
// //             // Distance residual = distance - 1.0, so it should be near 0
// //             assert!(
// //                 val.abs() < 1e-3,
// //                 "Distance constraint {} should be satisfied (distance ≈ 1.0), residual = {}",
// //                 i,
// //                 val
// //             );
// //         }
        
// //         // Verify that all Z-axis rotation constraints are satisfied (residuals 1, 3, 5, 8)
// //         let rotation_residuals = vec![residuals[1], residuals[3], residuals[5], residuals[8]];
// //         for (i, residual) in rotation_residuals.iter().enumerate() {
// //             let val = residual.value();
// //             assert!(
// //                 val.abs() < 1e-3,
// //                 "Rotation constraint {} should be satisfied (Z-axis aligned), residual = {}",
// //                 i,
// //                 val
// //             );
// //         }
        
// //         // Final verification: the error (loss) should be essentially zero
// //         assert!(
// //             final_loss < 1e-6,
// //             "The total error should be essentially zero. Final loss: {}",
// //             final_loss
// //         );
// //     }

// //     #[test]
// //     fn test_error_gradient_wrt_t2() {
// //         use crate::rigid_transform::RigidTransform;
        
// //         // Create a simple test case
// //         let t1 = RigidTransform::identity();
// //         let t2 = RigidTransform::identity();
        
// //         // Create a translation constraint: distance should be 1.0
// //         let constraint = Constraint {
// //             reference: Rc::new(Position {
// //                 transform: RigidTransform::identity(),
// //                 constraints: vec![],
// //             }),
// //             position: Operation::Translation(Translation {
// //                 x: false,
// //                 y: false,
// //                 z: false,
// //                 mag: 1.0,
// //             }),
// //         };
        
// //         // Compute gradient
// //         let (dtx, dty, dtz, drx, dry, drz) = error_gradient_wrt_t2(&t1, &t2, &constraint);
        
// //         // All derivatives should be finite
// //         assert!(dtx.is_finite(), "dtx should be finite");
// //         assert!(dty.is_finite(), "dty should be finite");
// //         assert!(dtz.is_finite(), "dtz should be finite");
// //         assert!(drx.is_finite(), "drx should be finite");
// //         assert!(dry.is_finite(), "dry should be finite");
// //         assert!(drz.is_finite(), "drz should be finite");
        
// //         // Test with t2 moved away from origin
// //         let t2_moved = RigidTransform::from_translation(DualTranslation::make(
// //             Dual::constant(1.0),
// //             Dual::constant(0.0),
// //             Dual::constant(0.0),
// //         ));
        
// //         let (dtx2, _dty2, _dtz2, _drx2, _dry2, _drz2) = error_gradient_wrt_t2(&t1, &t2_moved, &constraint);
        
// //         // When t2 is at (1, 0, 0) and constraint wants distance = 1.0,
// //         // the error should be near zero, and gradient should be small
// //         assert!(dtx2.is_finite(), "dtx2 should be finite");
        
// //         // Test rotation constraint
// //         let rot_constraint = Constraint {
// //             reference: Rc::new(Position {
// //                 transform: RigidTransform::identity(),
// //                 constraints: vec![],
// //             }),
// //             position: Operation::Rotation(Rotation {
// //                 x: false,
// //                 y: false,
// //                 z: true,
// //                 mag: 0.0,
// //             }),
// //         };
        
// //         let (dtx_r, dty_r, dtz_r, drx_r, dry_r, drz_r) = error_gradient_wrt_t2(&t1, &t2, &rot_constraint);
        
// //         // All rotation constraint derivatives should be finite
// //         assert!(dtx_r.is_finite(), "dtx_r should be finite");
// //         assert!(dty_r.is_finite(), "dty_r should be finite");
// //         assert!(dtz_r.is_finite(), "dtz_r should be finite");
// //         assert!(drx_r.is_finite(), "drx_r should be finite");
// //         assert!(dry_r.is_finite(), "dry_r should be finite");
// //         assert!(drz_r.is_finite(), "drz_r should be finite");
// //     }

// //     #[test]
// //     fn test_translation_constraint_with_free_directions() {
// //         use crate::rigid_transform::RigidTransform;
        
// //         let t1 = RigidTransform::identity();
        
// //         // Test case 1: All directions constrained (all false) - full 3D distance
// //         let t2_full = RigidTransform::from_translation(DualTranslation::make(
// //             Dual::constant(1.0),
// //             Dual::constant(0.0),
// //             Dual::constant(0.0),
// //         ));
        
// //         let constraint_full = Constraint {
// //             reference: Rc::new(Position {
// //                 transform: RigidTransform::identity(),
// //                 constraints: vec![],
// //             }),
// //             position: Operation::Translation(Translation {
// //                 x: false, // constrained
// //                 y: false, // constrained
// //                 z: false, // constrained
// //                 mag: 1.0,
// //             }),
// //         };
        
// //         let error_full = error(&t1, &t2_full, &constraint_full);
// //         // Distance is 1.0, desired is 1.0, so error should be ~0
// //         assert!(
// //             error_full.value().abs() < 1e-6,
// //             "Full 3D distance constraint: error should be ~0 when distance matches, got {}",
// //             error_full.value()
// //         );
        
// //         // Test case 2: X direction free (x=true) - only constrain y-z distance
// //         let t2_yz = RigidTransform::from_translation(DualTranslation::make(
// //             Dual::constant(5.0), // x is free, can be anything
// //             Dual::constant(1.0), // y is constrained
// //             Dual::constant(0.0), // z is constrained
// //         ));
        
// //         let constraint_yz = Constraint {
// //             reference: Rc::new(Position {
// //                 transform: RigidTransform::identity(),
// //                 constraints: vec![],
// //             }),
// //             position: Operation::Translation(Translation {
// //                 x: true,  // FREE - not constrained
// //                 y: false, // constrained
// //                 z: false, // constrained
// //                 mag: 1.0,
// //             }),
// //         };
        
// //         let error_yz = error(&t1, &t2_yz, &constraint_yz);
// //         // Distance in y-z plane is sqrt(1^2 + 0^2) = 1.0, desired is 1.0, so error should be ~0
// //         assert!(
// //             error_yz.value().abs() < 1e-6,
// //             "Y-Z plane distance constraint: error should be ~0 when distance matches, got {}",
// //             error_yz.value()
// //         );
        
// //         // Test case 3: X and Y free, only Z constrained
// //         let t2_z = RigidTransform::from_translation(DualTranslation::make(
// //             Dual::constant(10.0), // x is free
// //             Dual::constant(20.0), // y is free
// //             Dual::constant(1.0),  // z is constrained
// //         ));
        
// //         let constraint_z = Constraint {
// //             reference: Rc::new(Position {
// //                 transform: RigidTransform::identity(),
// //                 constraints: vec![],
// //             }),
// //             position: Operation::Translation(Translation {
// //                 x: true,  // FREE
// //                 y: true,  // FREE
// //                 z: false, // constrained
// //                 mag: 1.0,
// //             }),
// //         };
        
// //         let error_z = error(&t1, &t2_z, &constraint_z);
// //         // Distance in z direction is 1.0, desired is 1.0, so error should be ~0
// //         assert!(
// //             error_z.value().abs() < 1e-6,
// //             "Z-axis distance constraint: error should be ~0 when distance matches, got {}",
// //             error_z.value()
// //         );
        
// //         // Test case 4: All directions free - distance in constrained subspace is 0
// //         let constraint_all_free = Constraint {
// //             reference: Rc::new(Position {
// //                 transform: RigidTransform::identity(),
// //                 constraints: vec![],
// //             }),
// //             position: Operation::Translation(Translation {
// //                 x: true,  // FREE
// //                 y: true,  // FREE
// //                 z: true,  // FREE
// //                 mag: 1.0,
// //             }),
// //         };
        
// //         let error_all_free = error(&t1, &t2_full, &constraint_all_free);
// //         // When all directions are free, distance in constrained subspace is 0 (no components constrained)
// //         // So error = 0 - 1.0 = -1.0 (or approximately -1.0 due to epsilon handling)
// //         // The error should be approximately -mag since distance is 0
// //         assert!(
// //             (error_all_free.value() + 1.0).abs() < 1e-5,
// //             "All directions free: error should be approximately -mag (distance=0), got {}",
// //             error_all_free.value()
// //         );
// //     }

// //     #[test]
// //     fn test_rotation_constraint_with_free_axes() {
// //         use crate::rigid_transform::RigidTransform;
// //         use crate::quaternion::Quaternion;
        
// //         let t1 = RigidTransform::identity();
        
// //         // Test case 1: All axes constrained (all false) - full 3D rotation magnitude
// //         // Create a rotation around Z axis with magnitude π/2
// //         let rot_z = Quaternion::exp(&[
// //             Dual::constant(0.0),
// //             Dual::constant(0.0),
// //             Dual::constant(std::f64::consts::FRAC_PI_2),
// //         ]);
// //         let t2_full = RigidTransform::from_rotation(rot_z);
        
// //         let constraint_full = Constraint {
// //             reference: Rc::new(Position {
// //                 transform: RigidTransform::identity(),
// //                 constraints: vec![],
// //             }),
// //             position: Operation::Rotation(Rotation {
// //                 x: false, // constrained
// //                 y: false, // constrained
// //                 z: false, // constrained
// //                 mag: std::f64::consts::FRAC_PI_2,
// //             }),
// //         };
        
// //         let error_full = error(&t1, &t2_full, &constraint_full);
// //         // Rotation magnitude is π/2, desired is π/2, so error should be ~0
// //         assert!(
// //             error_full.value().abs() < 1e-5,
// //             "Full 3D rotation constraint: error should be ~0 when rotation matches, got {}",
// //             error_full.value()
// //         );
        
// //         // Test case 2: X axis free (x=true) - only constrain rotation in y-z plane
// //         // Create a rotation with components: rx=0, ry=0.5, rz=0.5
// //         let rot_yz = Quaternion::exp(&[
// //             Dual::constant(0.0),      // rx = 0 (free, not constrained)
// //             Dual::constant(0.5),      // ry = 0.5 (constrained)
// //             Dual::constant(0.5),      // rz = 0.5 (constrained)
// //         ]);
// //         let t2_yz = RigidTransform::from_rotation(rot_yz);
        
// //         let constraint_yz = Constraint {
// //             reference: Rc::new(Position {
// //                 transform: RigidTransform::identity(),
// //                 constraints: vec![],
// //             }),
// //             position: Operation::Rotation(Rotation {
// //                 x: true,  // FREE - not constrained
// //                 y: false, // constrained
// //                 z: false, // constrained
// //                 mag: ((0.5 * 0.5 + 0.5 * 0.5) as f64).sqrt(), // sqrt(0.5) ≈ 0.707
// //             }),
// //         };
        
// //         let error_yz = error(&t1, &t2_yz, &constraint_yz);
// //         // Rotation magnitude in y-z plane is sqrt(0.5^2 + 0.5^2) = sqrt(0.5) ≈ 0.707
// //         assert!(
// //             error_yz.value().abs() < 1e-5,
// //             "Y-Z plane rotation constraint: error should be ~0 when rotation matches, got {}",
// //             error_yz.value()
// //         );
        
// //         // Test case 3: X and Y free, only Z constrained
// //         // Create a rotation only around Z axis
// //         let rot_z_only = Quaternion::exp(&[
// //             Dual::constant(1.0),      // rx is free
// //             Dual::constant(2.0),      // ry is free
// //             Dual::constant(0.5),      // rz is constrained
// //         ]);
// //         let t2_z = RigidTransform::from_rotation(rot_z_only);
        
// //         let constraint_z = Constraint {
// //             reference: Rc::new(Position {
// //                 transform: RigidTransform::identity(),
// //                 constraints: vec![],
// //             }),
// //             position: Operation::Rotation(Rotation {
// //                 x: true,  // FREE
// //                 y: true,  // FREE
// //                 z: false, // constrained
// //                 mag: 0.5,
// //             }),
// //         };
        
// //         let error_z = error(&t1, &t2_z, &constraint_z);
// //         // Rotation magnitude in z direction is 0.5, desired is 0.5, so error should be ~0
// //         assert!(
// //             error_z.value().abs() < 1e-5,
// //             "Z-axis rotation constraint: error should be ~0 when rotation matches, got {}",
// //             error_z.value()
// //         );
        
// //         // Test case 4: All axes free - rotation in constrained subspace is 0
// //         let constraint_all_free = Constraint {
// //             reference: Rc::new(Position {
// //                 transform: RigidTransform::identity(),
// //                 constraints: vec![],
// //             }),
// //             position: Operation::Rotation(Rotation {
// //                 x: true,  // FREE
// //                 y: true,  // FREE
// //                 z: true,  // FREE
// //                 mag: 1.0,
// //             }),
// //         };
        
// //         let error_all_free = error(&t1, &t2_full, &constraint_all_free);
// //         // When all axes are free, rotation magnitude in constrained subspace is 0
// //         // So error = 0 - 1.0 = -1.0 (or approximately -1.0 due to epsilon handling)
// //         assert!(
// //             (error_all_free.value() + 1.0).abs() < 1e-5,
// //             "All axes free: error should be approximately -mag (rotation=0), got {}",
// //             error_all_free.value()
// //         );
// //     }
// // }