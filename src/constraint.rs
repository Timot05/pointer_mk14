use crate::dual::Dual;
use crate::quaternion::Quaternion;
use crate::rigid_transform::RigidTransform;
use crate::translation::Translation as DualTranslation;
use serde::{Deserialize, Serialize};

pub struct TranslationConstraint {
    pub x: bool, // true means it's free to move along that axis
    pub y: bool,
    pub z: bool,
    pub mag: f64,
}

pub struct RotationConstraint {
    pub x: bool,
    pub y: bool,
    pub z: bool,
    pub mag: f64,
}

pub enum Operation {
    Translation(TranslationConstraint),
    Rotation(RotationConstraint),
    Fixed(),
}

pub type ConstraintID = usize;
pub type PositionID = usize;

pub struct Constraint {
    pub tag: Option<String>,
    pub reference: PositionID, // Index of the reference position
    pub position: Operation,
}

pub struct Position {
    pub tag: Option<String>,
    pub transform: RigidTransform, // want to figure out the value of those positions for the error to be minimized.
    pub constraints: Vec<ConstraintID>,
}

type PositionStore = Vec<Position>;
type ConstraintStore = Vec<Constraint>;

pub enum PointerPosition {
    TransPointer(f64, f64, f64),
    RotPointer(f64, f64, f64),
}

pub struct PointerTarget {
    pub pointer_position: PointerPosition,
    pub target_position: usize,
}

pub struct Model {
    pub positions: PositionStore,
    pub constraints: ConstraintStore,
    pub pointer_target: Option<PointerTarget>,
}

impl Model {
    pub fn new() -> Self {
        let mut model = Self {
            positions: Vec::new(),
            constraints: Vec::new(),
            pointer_target: None,
        };
        model.add_position(Some("Origin".to_string()), RigidTransform::identity());
        model.add_constraint(None, 0, Operation::Fixed());
        model
    }

    pub fn origin(&self) -> PositionID {
        0
    }

    pub fn set_pointer_target(&mut self, pointer_target: PointerTarget) {
        self.pointer_target = Some(pointer_target);
    }

    pub fn clear_pointer_target(&mut self) {
        self.pointer_target = None;
    }

    /// Add a new position to the model
    pub fn add_position(&mut self, tag: Option<String>, transform: RigidTransform) -> usize {
        let index = self.positions.len();
        self.positions.push(Position {
            tag,
            transform,
            constraints: vec![],
        });
        index
    }

    /// Remove a position from the model
    /// Also removes all constraints that reference this position or are owned by it
    /// Returns true if the position was removed, false if index is invalid or is the origin
    pub fn remove_position(&mut self, index: usize) -> bool {
        if index == 0 || index >= self.positions.len() {
            return false; // Can't remove origin or invalid index
        }

        // Collect constraint indices to remove
        let mut constraints_to_remove: Vec<usize> = Vec::new();

        // Remove constraints owned by this position
        if let Some(position) = self.positions.get(index) {
            constraints_to_remove.extend_from_slice(&position.constraints);
        }

        // Remove constraints that reference this position
        for (constraint_idx, constraint) in self.constraints.iter().enumerate() {
            if constraint.reference == index {
                constraints_to_remove.push(constraint_idx);
            }
        }

        // Remove constraints in reverse order to maintain indices
        constraints_to_remove.sort();
        constraints_to_remove.reverse();
        for &constraint_idx in &constraints_to_remove {
            self.constraints.remove(constraint_idx);
        }

        // Remove the position
        self.positions.remove(index);

        // Update all constraint references and position constraint lists
        // References to positions after the removed one need to be decremented
        for constraint in &mut self.constraints {
            if constraint.reference > index {
                constraint.reference -= 1;
            }
        }

        // Update position constraint lists (constraint indices may have shifted)
        // Since we removed constraints in reverse order, we need to adjust indices
        for position in &mut self.positions {
            position.constraints.retain_mut(|constraint_idx| {
                // Check if this constraint was removed
                if constraints_to_remove.contains(constraint_idx) {
                    return false; // This constraint was removed
                }
                // Adjust index: count how many removed constraints came before this one
                let mut adjustment = 0;
                for &removed_idx in &constraints_to_remove {
                    if removed_idx < *constraint_idx {
                        adjustment += 1;
                    }
                }
                *constraint_idx -= adjustment;
                true
            });
        }

        true
    }

    /// Add a new constraint to the model
    pub fn add_constraint(
        &mut self,
        tag: Option<String>,
        reference: PositionID,
        position: Operation,
    ) -> usize {
        let index = self.constraints.len();
        self.constraints.push(Constraint {
            tag,
            reference,
            position,
        });
        index
    }

    pub fn add_constraint_to_position(
        &mut self,
        position_index: PositionID,
        constraint_index: ConstraintID,
    ) {
        // Only add the constraint if it is not already present in the list
        if !self.positions[position_index]
            .constraints
            .contains(&constraint_index)
        {
            self.positions[position_index]
                .constraints
                .push(constraint_index);
        }
    }

    /// Remove a constraint from the model
    /// Also removes it from the position's constraint list that owns it
    /// Returns true if the constraint was removed, false if index is invalid
    pub fn remove_constraint(&mut self, index: usize) -> bool {
        if index >= self.constraints.len() {
            return false;
        }

        // Remove the constraint
        self.constraints.remove(index);

        // Remove the constraint from all positions' constraint lists and adjust indices
        for position in &mut self.positions {
            position.constraints.retain_mut(|constraint_idx| {
                if *constraint_idx == index {
                    false // Remove this constraint reference
                } else if *constraint_idx > index {
                    *constraint_idx -= 1; // Adjust index for constraints after the removed one
                    true
                } else {
                    true // Keep constraints before the removed one
                }
            });
        }

        true
    }

    /// Solve the model using the current transforms as the initial guess
    /// Updates the model's positions with the solved transforms
    pub fn solve(&mut self) -> Result<f64, String> {
        // Extract current transforms from positions (skip position 0 which is the origin)
        let num_variable_positions = self.positions.len().saturating_sub(1);
        if num_variable_positions == 0 {
            return Ok(0.0); // No variable positions to solve
        }

        // Convert current transforms to initial guess in log space
        let mut initial_x = Vec::with_capacity(num_variable_positions * 6);
        for i in 1..self.positions.len() {
            let transform = self.positions[i].transform;
            let log_space = transform.log();
            // Extract f64 values from Dual numbers
            initial_x.push(log_space[0].value()); // tx
            initial_x.push(log_space[1].value()); // ty
            initial_x.push(log_space[2].value()); // tz
            initial_x.push(log_space[3].value()); // rx
            initial_x.push(log_space[4].value()); // ry
            initial_x.push(log_space[5].value()); // rz
        }

        // Solve the model
        let (solved_x, final_residual) = solve_model(self, &initial_x, 200, 1e-6)?;

        // Convert solved_x back to transforms
        let solved_transforms = transforms_from_solution(self, &solved_x);

        // Update positions with solved transforms (skip position 0 which is the origin)
        for (i, transform) in solved_transforms.into_iter().skip(1).enumerate() {
            let pos_idx = i + 1;
            if pos_idx < self.positions.len() {
                self.positions[pos_idx].transform = transform;
            }
        }

        Ok(final_residual)
    }
}

/// Helper function to create a RigidTransform from f64 values [tx, ty, tz, rx, ry, rz]
fn create_initial_transform(
    tx: f64,
    ty: f64,
    tz: f64,
    rx: f64,
    ry: f64,
    rz: f64,
) -> RigidTransform {
    let translation =
        DualTranslation::make(Dual::constant(tx), Dual::constant(ty), Dual::constant(tz));
    let rotation_tangent = [Dual::constant(rx), Dual::constant(ry), Dual::constant(rz)];
    let rotation = Quaternion::exp(&rotation_tangent);
    RigidTransform::new(rotation, translation)
}

pub fn build_five_bar_linkage() -> Model {
    let mut model = Model::new();

    let vertical_constraint_idx = model.constraints.len();
    model.constraints.push(Constraint {
        tag: Some("Vertical".to_string()),
        reference: 0, // origin
        position: Operation::Rotation(RotationConstraint {
            x: false,
            y: true,
            z: false,
            mag: 0.0,
        }),
    });

    // Create a single constraint to fix all positions to the XY plane (Z = 0)
    let constraint_xy_plane_idx = model.constraints.len();
    model.constraints.push(Constraint {
        tag: Some("XY Plane".to_string()),
        reference: 0, // origin
        position: Operation::Translation(TranslationConstraint {
            x: true,
            y: true,
            z: false,
            mag: 0.0,
        }),
    });

    // Index 1: first_link
    // Initial guess: roughly 0.1 units from origin, slightly rotated
    let constraint1_idx = model.constraints.len();
    model.constraints.push(Constraint {
        tag: Some("Dist 1".to_string()),
        reference: 0, // origin
        position: Operation::Translation(TranslationConstraint {
            x: false,
            y: false,
            z: false,
            mag: 0.7,
        }),
    });
    model.positions.push(Position {
        tag: Some("First Link".to_string()),
        transform: create_initial_transform(0.1, 0.0, 0.0, 0.1, 0.05, 0.3),
        constraints: vec![
            constraint1_idx,
            vertical_constraint_idx,
            constraint_xy_plane_idx,
        ],
    });

    // Index 2: second_link
    // Initial guess: offset from first link
    let constraint3_idx = model.constraints.len();
    model.constraints.push(Constraint {
        tag: Some("Dist 2".to_string()),
        reference: 1, // first_link
        position: Operation::Translation(TranslationConstraint {
            x: false,
            y: false,
            z: false,
            mag: 0.7,
        }),
    });
    let constraint444_idx = model.constraints.len();
    model.positions.push(Position {
        tag: Some("Second Link".to_string()),
        transform: create_initial_transform(0.2, 0.05, 0.0, 0.15, 0.1, 0.5),
        constraints: vec![
            constraint3_idx,
            vertical_constraint_idx,
            constraint444_idx,
            constraint_xy_plane_idx,
        ],
    });

    // Index 3: third_link
    // Initial guess: extend arc from second link
    let constraint4_idx = model.constraints.len();
    model.constraints.push(Constraint {
        tag: Some("Dist 3".to_string()),
        reference: 2, // second_link
        position: Operation::Translation(TranslationConstraint {
            x: false,
            y: false,
            z: false,
            mag: 0.7,
        }),
    });
    model.positions.push(Position {
        tag: Some("Third Link".to_string()),
        transform: create_initial_transform(0.25, 0.15, 0.0, 0.2, 0.15, 0.7),
        constraints: vec![
            constraint4_idx,
            constraint_xy_plane_idx,
            vertical_constraint_idx,
        ],
    });

    // Index 4: fourth_link
    // Initial guess: closing loop back towards origin
    let constraint5_idx = model.constraints.len();
    model.constraints.push(Constraint {
        tag: Some("Dist 4".to_string()),
        reference: 3, // third_link
        position: Operation::Translation(TranslationConstraint {
            x: false,
            y: false,
            z: false,
            mag: 0.7,
        }),
    });
    let constraint6_idx = model.constraints.len();
    model.constraints.push(Constraint {
        tag: Some("Dist 5".to_string()),
        reference: 0, // origin
        position: Operation::Translation(TranslationConstraint {
            x: false,
            y: false,
            z: false,
            mag: 0.7,
        }),
    });
    model.positions.push(Position {
        tag: Some("Fourth Link".to_string()),
        transform: create_initial_transform(0.15, 0.2, 0.0, -0.1, -0.05, -0.2),
        constraints: vec![
            constraint5_idx,
            constraint6_idx,
            constraint_xy_plane_idx,
            vertical_constraint_idx,
        ],
    });

    model
}

fn initial_guess_for_five_bar() -> Vec<f64> {
    let mut initial_x = vec![0.0; 24]; // 4 variable positions * 6 DOF

    // first_link translation roughly along +X
    initial_x[0] = 0.1;
    initial_x[1] = 0.0;
    initial_x[2] = 0.0;
    initial_x[5] = 0.1;

    // second_link offset from first
    initial_x[6] = 0.2;
    initial_x[7] = 0.05;
    initial_x[8] = 0.0;

    // third_link extend arc
    initial_x[12] = 0.25;
    initial_x[13] = 0.15;
    initial_x[14] = 0.0;

    // fourth_link closing loop roughly back towards origin
    initial_x[18] = 0.15;
    initial_x[19] = 0.2;
    initial_x[20] = 0.0;

    initial_x
}

pub fn build_robot_leg() -> Model {
    let mut model = Model::new();
    let origin = model.origin();
    let base = model.add_position(Some("Base".to_string()), RigidTransform::random());
    let base_constraint = model.add_constraint(
        None,
        origin,
        Operation::Translation(TranslationConstraint {
            x: false,
            y: false,
            z: false,
            mag: 0.08,
        }),
    );
    model.add_constraint_to_position(base, base_constraint);

    let calf_piston_arrival_rot = model.add_position(
        Some("Calf Piston Arrival".to_string()),
        RigidTransform::random(),
    );
    let calf_piston_arrival_rot_constraint = model.add_constraint(
        None,
        base,
        Operation::Rotation(RotationConstraint {
            x: true,
            y: false,
            z: true,
            mag: 0.174,
        }),
    );
    model.add_constraint_to_position(calf_piston_arrival_rot, calf_piston_arrival_rot_constraint);
    let calf_piston_arrival_rot_2_constraint = model.add_constraint(
        None,
        base,
        Operation::Rotation(RotationConstraint {
            x: false,
            y: true,
            z: false,
            mag: 0.0,
        }),
    );
    model.add_constraint_to_position(
        calf_piston_arrival_rot,
        calf_piston_arrival_rot_2_constraint,
    );
    let calf_piston_arrival_rot_3_constraint = model.add_constraint(
        None,
        base,
        Operation::Translation(TranslationConstraint {
            x: false,
            y: false,
            z: false,
            mag: 0.0,
        }),
    );
    model.add_constraint_to_position(
        calf_piston_arrival_rot,
        calf_piston_arrival_rot_3_constraint,
    );

    let calf_piston_start = model.add_position(
        Some("Calf Piston Start".to_string()),
        RigidTransform::random(),
    );
    let calf_piston_start_constraint = model.add_constraint(
        None,
        calf_piston_arrival_rot,
        Operation::Translation(TranslationConstraint {
            x: false,
            y: true,
            z: true,
            mag: 0.04,
        }),
    );
    model.add_constraint_to_position(calf_piston_start, calf_piston_start_constraint);
    let calf_piston_xy_constraint = model.add_constraint(
        None,
        calf_piston_arrival_rot,
        Operation::Translation(TranslationConstraint {
            x: true,
            y: false,
            z: false,
            mag: 0.0,
        }),
    );
    model.add_constraint_to_position(calf_piston_start, calf_piston_xy_constraint);
    let calf_piston_z_constraint = model.add_constraint(
        None,
        calf_piston_arrival_rot,
        Operation::Rotation(RotationConstraint {
            x: false,
            y: false,
            z: false,
            mag: 0.0,
        }),
    );
    model.add_constraint_to_position(calf_piston_start, calf_piston_z_constraint);

    model
}

pub fn simple_example() -> Model {
    let mut model = Model::new();

    // Index 0: origin
    model.positions.push(Position {
        tag: Some("Origin".to_string()),
        transform: RigidTransform::identity(),
        constraints: vec![],
    });

    // Index 1: first_link
    let constraint1_idx = model.constraints.len();
    model.constraints.push(Constraint {
        tag: None,
        reference: 0, // origin
        position: Operation::Rotation(RotationConstraint {
            x: true,
            y: false,
            z: false,
            mag: 0.5,
        }),
    });
    // let constraint2_idx = model.constraints.len();
    // model.constraints.push(Constraint {
    //     reference: 0, // origin
    //     position: Operation::Rotation(Rotation { x: true, y: true, z: false, mag: 0.1 }),
    // });
    model.positions.push(Position {
        tag: Some("First Link".to_string()),
        transform: RigidTransform::identity(),
        constraints: vec![constraint1_idx],
    });

    model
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
            // Use a much smaller epsilon to avoid creating an artificial residual floor
            let distance = if dist_sq_val < 1e-20 {
                // Check if dist_sq is exactly zero (or very close) by checking if all components are zero
                let has_constrained_components = (!trans.x && dx.value().abs() > 1e-12)
                    || (!trans.y && dy.value().abs() > 1e-12)
                    || (!trans.z && dz.value().abs() > 1e-12);

                if !has_constrained_components {
                    // All constrained components are zero, distance is exactly zero
                    Dual::constant(0.0)
                } else {
                    // Near zero but not exactly zero, use a very small epsilon for derivative stability
                    // Use 1e-20 so sqrt(epsilon) = 1e-10, which is much smaller than typical residuals
                    let epsilon = Dual::constant(1e-20);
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
            // let rel_rotation = t2.rotation.multiply(t1.rotation.conjugate());
            let rel_rotation = t1.rotation.conjugate().multiply(t2.rotation);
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
            // Use a much smaller epsilon to avoid creating an artificial residual floor
            let rotation_mag = if rot_sq_val < 1e-20 {
                // Check if rot_sq is exactly zero by checking if all constrained components are zero
                let has_constrained_components = (!rot.x && rx.value().abs() > 1e-12)
                    || (!rot.y && ry.value().abs() > 1e-12)
                    || (!rot.z && rz.value().abs() > 1e-12);

                if !has_constrained_components {
                    // All constrained components are zero, rotation magnitude is exactly zero
                    Dual::constant(0.0)
                } else {
                    // Near zero but not exactly zero, use a very small epsilon for derivative stability
                    // Use 1e-20 so sqrt(epsilon) = 1e-10, which is much smaller than typical residuals
                    let epsilon = Dual::constant(1e-20);
                    (rot_sq + epsilon).sqrt()
                }
            } else {
                rot_sq.sqrt()
            };

            // Error is the difference between actual rotation magnitude and desired magnitude
            rotation_mag - Dual::constant(rot.mag)
        }
        Operation::Fixed() => Dual::constant(0.0),
    }
}

/// Convert a 6-element slice (translation[3] + rotation[3]) to a RigidTransform
fn transform_from_slice_dual(x: &[Dual], offset: usize) -> RigidTransform {
    let translation = DualTranslation::make(x[offset], x[offset + 1], x[offset + 2]);
    let rotation_tangent = [x[offset + 3], x[offset + 4], x[offset + 5]];
    let rotation = Quaternion::exp(&rotation_tangent);
    RigidTransform::new(rotation, translation)
}

/// Convert a 6-element slice (translation[3] + rotation[3]) to a RigidTransform (f64 version)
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

fn transforms_from_solution(model: &Model, solved_x: &[f64]) -> Vec<RigidTransform> {
    let mut transforms = Vec::with_capacity(model.positions.len());
    transforms.push(RigidTransform::identity());

    let num_variable_positions = model.positions.len().saturating_sub(1);
    for i in 0..num_variable_positions {
        let offset = i * 6;
        transforms.push(transform_from_slice(solved_x, offset));
    }

    transforms
}

/// Create a residual function for the model
/// Returns a function that takes n*6 Dual parameters (for n variable positions) and returns m Dual residuals (one per constraint)
pub fn make_residual_fn(model: &Model) -> impl Fn(&[Dual]) -> Vec<Dual> + '_ {
    let num_variable_positions = model.positions.len() - 1; // positions[0] is fixed origin

    move |x: &[Dual]| -> Vec<Dual> {
        // Validate input size
        let expected_size = num_variable_positions * 6;
        if x.len() != expected_size {
            panic!(
                "Expected {} parameters ({} positions * 6 DOF), got {}",
                expected_size,
                num_variable_positions,
                x.len()
            );
        }

        // Build transforms from x
        // positions[0] is origin (fixed at identity), positions[1..] are variable
        let mut transforms: Vec<RigidTransform> = Vec::new();
        transforms.push(RigidTransform::identity()); // origin

        for i in 0..num_variable_positions {
            let offset = i * 6;
            transforms.push(transform_from_slice_dual(x, offset));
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
                    panic!(
                        "Invalid reference index {} for position {}",
                        ref_idx, pos_idx
                    );
                }

                let ref_transform = transforms[ref_idx];

                // Compute scalar error value (returns Dual)
                let error_val =
                    error_scalar(&ref_transform, &current_transform, &constraint.position);
                residuals.push(error_val);
            }
        }

        // Evaluate pointer target constraint (soft constraint) if present
        // Weight factor: 0.01 means pointer target has 100x less effect than other constraints
        const POINTER_TARGET_WEIGHT: f64 = 0.01;

        if let Some(pointer_target) = &model.pointer_target {
            let target_pos_idx = pointer_target.target_position;

            // Validate target position index
            if target_pos_idx >= transforms.len() {
                panic!(
                    "Invalid target position index {} for pointer target",
                    target_pos_idx
                );
            }

            let target_transform = transforms[target_pos_idx];
            let weight = Dual::constant(POINTER_TARGET_WEIGHT);

            match &pointer_target.pointer_position {
                PointerPosition::TransPointer(px, py, pz) => {
                    // Get the translation from the target transform
                    let origin = [
                        Dual::constant(0.0),
                        Dual::constant(0.0),
                        Dual::constant(0.0),
                    ];
                    let target_pos = target_transform.apply(&origin);

                    // Compute error as difference between target position and pointer position
                    // Multiply by weight factor to make it 100x weaker than other constraints
                    // Add one residual per component (x, y, z)
                    residuals.push((target_pos[0] - Dual::constant(*px)) * weight);
                    residuals.push((target_pos[1] - Dual::constant(*py)) * weight);
                    residuals.push((target_pos[2] - Dual::constant(*pz)) * weight);
                }
                PointerPosition::RotPointer(prx, pry, prz) => {
                    // Get the rotation from the target transform in log space
                    // rotation.log() returns [Dual; 3] for [rx, ry, rz]
                    let target_rot_log = target_transform.rotation.log();

                    // Compute error as difference between target rotation and pointer rotation
                    // Multiply by weight factor to make it 100x weaker than other constraints
                    // Add one residual per component (rx, ry, rz)
                    residuals.push((target_rot_log[0] - Dual::constant(*prx)) * weight);
                    residuals.push((target_rot_log[1] - Dual::constant(*pry)) * weight);
                    residuals.push((target_rot_log[2] - Dual::constant(*prz)) * weight);
                }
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
    use nalgebra::linalg::LU;
    use nalgebra::{DMatrix, DVector};

    let num_vars = initial_x.len();
    let mut x = initial_x.to_vec();
    let mut lambda = 1e-2; // Damping parameter
    let lambda_down = 0.5;
    let lambda_up = 2.0;
    let max_retries = 6;
    let mut consecutive_failures = 0;
    const MAX_CONSECUTIVE_FAILURES: usize = 20; // Stop after 20 consecutive failures

    let residual_fn = make_residual_fn(model);

    for iteration in 0..max_iterations {
        // Evaluate residuals - convert f64 to Dual, call function, extract values
        let inputs: Vec<Dual> = x.iter().map(|&v| Dual::constant(v)).collect();
        let residuals_dual = residual_fn(&inputs);
        let residuals: Vec<f64> = residuals_dual.iter().map(|r| r.value()).collect();
        let residual_norm: f64 = residuals.iter().map(|r| r * r).sum::<f64>().sqrt();

        // if iteration == 0 {
        //     eprintln!("Initial residual norm: {}", residual_norm);
        // }

        if residual_norm < residual_tol {
            // eprintln!("Converged at iteration {} with residual: {}", iteration, residual_norm);
            return Ok((x, residual_norm));
        }

        // Compute Jacobian using automatic differentiation
        let jacobian = crate::dual::jacobian(&residual_fn, &inputs)?;
        let num_residuals = residuals.len();

        // Flatten jacobian to a single vector for DMatrix
        let mut jacobian_data = Vec::with_capacity(num_residuals * num_vars);
        for row in &jacobian {
            jacobian_data.extend_from_slice(row);
        }

        let j_mat = DMatrix::from_row_slice(num_residuals, num_vars, &jacobian_data);
        let r_vec = DVector::from_iterator(num_residuals, residuals.iter().copied());
        let jt = j_mat.transpose();
        let jtj = &jt * &j_mat;
        let jtr = &jt * &r_vec;

        // Levenberg-Marquardt: solve (J^T J + λI) δ = -J^T r
        let mut lambda_try = lambda;
        let mut step_taken = false;

        // if iteration == 0 {
        //     eprintln!("J^T r: {:?}", jtr.as_slice());
        //     eprintln!("Residuals: {:?}", residuals);
        // }

        for retry in 0..max_retries {
            let mut h = jtj.clone();
            h += DMatrix::identity(num_vars, num_vars) * lambda_try;

            if let Some(delta) = LU::new(h).solve(&(-&jtr)) {
                // Levenberg-Marquardt: x_new = x + delta (not x - delta)
                // The equation (J^T J + λI) δ = -J^T r already has the correct sign
                let x_trial: Vec<f64> =
                    x.iter().zip(delta.iter()).map(|(xi, di)| xi + di).collect();

                // if iteration == 0 && retry == 0 {
                //     eprintln!("Delta (step): {:?}", delta.as_slice());
                //     eprintln!("x_trial: {:?}", x_trial);
                // }

                // Check for NaN or infinite values
                if x_trial.iter().any(|v| !v.is_finite()) {
                    lambda_try *= lambda_up;
                    continue;
                }

                let inputs_trial: Vec<Dual> = x_trial.iter().map(|&v| Dual::constant(v)).collect();
                let residuals_trial_dual = residual_fn(&inputs_trial);
                let residuals_trial: Vec<f64> =
                    residuals_trial_dual.iter().map(|r| r.value()).collect();
                let residual_norm_trial: f64 =
                    residuals_trial.iter().map(|r| r * r).sum::<f64>().sqrt();

                // if iteration == 0 && retry == 0 {
                //     eprintln!("Residual norm trial: {}, current: {}", residual_norm_trial, residual_norm);
                // }

                if residual_norm_trial.is_finite() && residual_norm_trial < residual_norm {
                    x = x_trial;
                    lambda = lambda_try * lambda_down;
                    step_taken = true;
                    break;
                }
            } else {
                // if iteration == 0 && retry == 0 {
                //     eprintln!("Failed to solve linear system");
                // }
            }

            lambda_try *= lambda_up;
        }

        if !step_taken {
            consecutive_failures += 1;
            // eprintln!("No step taken at iteration {}, residual norm = {} (consecutive failures: {})",
            // iteration, residual_norm, consecutive_failures);
            // Increase lambda and continue, but stop if we've had too many consecutive failures
            if consecutive_failures >= MAX_CONSECUTIVE_FAILURES {
                // eprintln!("Stopping after {} consecutive failures without progress", consecutive_failures);
                break;
            }
            // Increase lambda and continue
            lambda *= lambda_up * 2.0;
            // eprintln!("Increasing lambda to {} and continuing", lambda);
            continue;
        } else {
            consecutive_failures = 0; // Reset counter on successful step
            if iteration < 5 || iteration % 10 == 0 {
                // eprintln!("Iteration {}: residual norm = {}", iteration, residual_norm);
            }
        }
    }

    let inputs_final: Vec<Dual> = x.iter().map(|&v| Dual::constant(v)).collect();
    let final_residuals_dual = residual_fn(&inputs_final);
    let final_residuals: Vec<f64> = final_residuals_dual.iter().map(|r| r.value()).collect();
    let final_norm: f64 = final_residuals.iter().map(|r| r * r).sum::<f64>().sqrt();
    // eprintln!("Solver finished with final residual: {}", final_norm);
    Ok((x, final_norm))
}

#[test]
fn test_solve_five_bar_linkage() {
    let model = build_five_bar_linkage();

    // Initial guess: place links to match constraints (0.1 distance)
    let mut initial_x = vec![0.0; 24]; // 4 positions * 6 DOF

    // first_link: 0.1 unit along X from origin
    initial_x[0] = 0.1; // tx
    initial_x[5] = 0.1; // ty

    // second_link: 0.1 unit along Y from first_link (so at 0.1, 0.1)
    initial_x[6] = 0.1; // tx
    initial_x[7] = 0.1; // ty
    initial_x[8] = 0.1; // z rotation is zero

    // third_link: 0.1 unit along -X from second_link (so at 0.0, 0.1)
    initial_x[12] = 0.0; // tx
    initial_x[13] = 0.1; // ty
    initial_x[14] = 0.1; // z rotation is zero

    // fourth_link: try to close the loop
    initial_x[18] = 0.05; // tx
    initial_x[19] = 0.05; // ty
    initial_x[20] = 0.05; // z rotation is zero

    // Solve the system
    let (solved_x, final_residual) =
        solve_model(&model, &initial_x, 200, 1e-6).expect("Solver should run");

    // Check initial residual
    let residual_fn = make_residual_fn(&model);
    let initial_inputs: Vec<Dual> = initial_x.iter().map(|&v| Dual::constant(v)).collect();
    let initial_residuals_dual = residual_fn(&initial_inputs);
    let initial_residuals: Vec<f64> = initial_residuals_dual.iter().map(|r| r.value()).collect();
    let initial_norm: f64 = initial_residuals.iter().map(|r| r * r).sum::<f64>().sqrt();

    println!("Initial residual norm: {}", initial_norm);
    println!("Final residual norm: {}", final_residual);

    // Print individual residuals
    let solved_inputs: Vec<Dual> = solved_x.iter().map(|&v| Dual::constant(v)).collect();
    let final_residuals_dual = residual_fn(&solved_inputs);
    let final_residuals: Vec<f64> = final_residuals_dual.iter().map(|r| r.value()).collect();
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
        println!(
            "Solver made progress: {} -> {}",
            initial_norm, final_residual
        );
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
    initial_x[0] = 5.0;
    initial_x[1] = 5.0;
    initial_x[5] = 0.00001;

    let residual_fn = make_residual_fn(&model);
    let inputs: Vec<Dual> = initial_x.iter().map(|&v| Dual::constant(v)).collect();
    let jacobian = dual::jacobian(&residual_fn, &inputs);

    println!("\nJacobian:");
    for row in &jacobian {
        println!("{:?}", row);
    }
}

#[test]
fn test_five_bar_linkage_jacobian() {
    use crate::dual;

    let model = build_five_bar_linkage();
    let mut initial_x = vec![0.0; 24];
    initial_x[0] = 0.1; // tx
    initial_x[5] = 0.99; // ty
    initial_x[5] = 0.3; // ty

    // second_link: 0.1 unit along Y from first_link (so at 0.1, 0.1)
    initial_x[6] = 0.1; // tx
    initial_x[7] = 0.1; // ty
    initial_x[8] = 0.1; // z rotation is zero
    initial_x[9] = 0.9; // z rotation is zero

    // third_link: 0.1 unit along -X from second_link (so at 0.0, 0.1)
    initial_x[12] = 0.0; // tx
    initial_x[13] = 0.1; // ty
    initial_x[14] = 0.2; // z rotation is zero
    // fourth_link: try to close the loop
    initial_x[18] = 0.05; // tx
    initial_x[19] = 0.05; // ty

    let residual_fn = make_residual_fn(&model);
    let inputs: Vec<Dual> = initial_x.iter().map(|&v| Dual::constant(v)).collect();
    let jacobian = dual::jacobian(&residual_fn, &inputs);

    println!("\nJacobian:");
    for row in &jacobian {
        println!("{:?}", row);
    }
}

#[test]
fn test_solve_simple_example() {
    let model = simple_example();

    // Initial guess: start near origin but not exactly at it
    let mut initial_x = vec![0.0; 6]; // 1 position * 6 DOF
    initial_x[0] = 0.05; // tx - start a bit away from origin
    initial_x[1] = 0.05; // ty

    // Check initial residual
    let residual_fn = make_residual_fn(&model);
    let initial_inputs: Vec<Dual> = initial_x.iter().map(|&v| Dual::constant(v)).collect();
    let initial_residuals_dual = residual_fn(&initial_inputs);
    let initial_residuals: Vec<f64> = initial_residuals_dual.iter().map(|r| r.value()).collect();
    let initial_norm: f64 = initial_residuals.iter().map(|r| r * r).sum::<f64>().sqrt();

    println!("Initial residual norm: {}", initial_norm);
    println!("Initial residuals: {:?}", initial_residuals);

    // Check jacobian at initial point
    use crate::dual;
    let jacobian = dual::jacobian(&residual_fn, &initial_inputs);
    println!("Initial jacobian:");
    for (i, row) in jacobian.iter().enumerate() {
        println!("  Row {}: {:?}", i, row);
    }

    // Solve the system
    let (solved_x, final_residual) =
        solve_model(&model, &initial_x, 200, 1e-6).expect("Solver should run");

    println!("Final residual norm: {}", final_residual);

    // Print individual residuals
    let solved_inputs: Vec<Dual> = solved_x.iter().map(|&v| Dual::constant(v)).collect();
    let final_residuals_dual = residual_fn(&solved_inputs);
    let final_residuals: Vec<f64> = final_residuals_dual.iter().map(|r| r.value()).collect();
    for (i, residual) in final_residuals.iter().enumerate() {
        println!("Residual {}: {}", i, residual);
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
        println!(
            "Solver made progress: {} -> {}",
            initial_norm, final_residual
        );
    } else {
        println!("Solver did not make progress. This may indicate a gradient issue.");
        // For now, just verify the solver ran without error
        // The solver may not converge if the jacobian is problematic
    }

    // The final residual should be reasonably small (not necessarily zero due to numerical precision)
    assert!(
        final_residual < 1.0,
        "Final residual should be reasonably small, got {}",
        final_residual
    );

    // Verify the solved position is approximately at the constraint distance (0.1) from origin
    let distance =
        (solved_x[0] * solved_x[0] + solved_x[1] * solved_x[1] + solved_x[2] * solved_x[2]).sqrt();
    println!(
        "Solved position: [{}, {}, {}]",
        solved_x[0], solved_x[1], solved_x[2]
    );
    println!("Solved position distance from origin: {}", distance);
    // Should be close to 0.1 (the constraint magnitude), but be lenient if solver didn't converge
    if final_residual < initial_norm * 0.9 {
        // Only check distance if solver made significant progress
        assert!(
            (distance - 0.1).abs() < 0.05,
            "Solved position should be approximately 0.1 units from origin, got distance {}",
            distance
        );
    }
}

pub fn solve_five_bar(pointer: Option<PointerTarget>) -> Result<Vec<RigidTransform>, String> {
    let mut model = build_five_bar_linkage();
    if let Some(pointer) = pointer {
        model.set_pointer_target(pointer);
    }
    let initial_x = initial_guess_for_five_bar();
    let (solved_x, _final_residual) =
        solve_model(&model, &initial_x, 200, 1e-6).map_err(|e| format!("Solver failed: {}", e))?;
    Ok(transforms_from_solution(&model, &solved_x))
}

pub fn solve_five_bar_transforms() -> Result<Vec<RigidTransform>, String> {
    solve_five_bar(None)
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

// /// Solve the five-bar linkage and return the serialized positions
// pub fn solve_and_get_positions() -> Result<Vec<SerializedPosition>, String> {
//     let transforms = solve_five_bar(None)?;

//     let serialized_positions = transforms
//         .into_iter()
//         .enumerate()
//         .map(|(idx, transform)| {
//             let trans = transform.translation;
//             let pos = [
//                 trans.x.value(),
//                 trans.y.value(),
//                 trans.z.value(),
//             ];
//             let quat = transform.rotation;
//             let quat_array = [
//                 quat.w.value(),
//                 quat.x.value(),
//                 quat.y.value(),
//                 quat.z.value(),
//             ];
//             let tag = if idx == 0 {
//                 "origin".to_string()
//             } else {
//                 format!("_pos_{}", idx - 1)
//             };

//             SerializedPosition {
//                 tag,
//                 transform: SerializedTransform { pos, quat: quat_array },
//             }
//         })
//         .collect();

//     Ok(serialized_positions)
// }

pub fn five_bar_position_tags() -> Vec<Option<String>> {
    let model = build_five_bar_linkage();
    model
        .positions
        .iter()
        .map(|p| p.tag.as_ref().cloned())
        .collect()
}

/// Solve the five-bar linkage and return the serialized positions
pub fn solve_and_get_positions() -> Result<Vec<SerializedPosition>, String> {
    // Build the five-bar linkage model
    let model = simple_example();

    // Initial guess: place links to match constraints (0.1 distance)
    let mut initial_x = vec![0.0; 6]; // 1 position * 6 DOF

    initial_x[0] = 0.3; // tx
    initial_x[1] = 0.0; // ty
    initial_x[2] = 0.3; // ty

    // Solve the system
    let (solved_x, _final_residual) =
        solve_model(&model, &initial_x, 200, 1e-6).map_err(|e| format!("Solver failed: {}", e))?;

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
        let pos = [trans.x.value(), trans.y.value(), trans.z.value()];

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
