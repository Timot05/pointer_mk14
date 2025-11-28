use crate::constraint::{Model, ConstraintID, PositionID, Operation, TranslationConstraint, RotationConstraint, PointerTarget, PointerPosition};
use crate::rigid_transform::RigidTransform;
use crate::dual::Dual;
use crate::translation::Translation;
use tap::Pipe;

pub enum VisualPositionType {
    AxisSystem,
    Plane,
    Axis,
    Point,
}

pub struct VisualPosition {
    pub position: PositionID,
    pub position_type: VisualPositionType,
}

// FIXME: are we better off placing all the constraint ids in the constraint struct?
pub enum VisualConstraintType {
    Revolute(ConstraintID, ConstraintID), // translation zero, no xy rotation
    Slider(ConstraintID, ConstraintID), // no xy translation, no xyz rotation
    Planar(ConstraintID, ConstraintID), // no z translation, no xy rotation
    Coaxial(ConstraintID, ConstraintID), // no xy translation, no xy rotation
    Ball(ConstraintID), // no xyz translation
    Universal(ConstraintID, ConstraintID), // no xyz translation, no z rotation
    Parallel(ConstraintID), // no xy rotation
    Distance(ConstraintID), // translation = f
    AngleX(ConstraintID), // rotation x = f
    AngleY(ConstraintID), // rotation y = f
    AngleZ(ConstraintID), // rotation z = f
    Fixed(ConstraintID, ConstraintID), // no xyz translation, no xyz rotation
    ThreePoint(ConstraintID, ConstraintID, ConstraintID), // no z translation x 3 points
}

// Symmetry
// Midpoint
// Perpendicular
// Defined by three points
// rope constraint

pub struct VisualConstraint {
    pub constraint_type: VisualConstraintType,
    pub runtime: bool,
}

pub struct VisualModel {
    pub positions: Vec<VisualPosition>,
    pub constraints: Vec<VisualConstraint>,
    model: Model,
}

impl VisualModel {
    pub fn new() -> Self {
        let mut visual_model = Self {
            positions: Vec::new(),
            constraints: Vec::new(),
            model: Model::new(),
        };
        let visual_model_origin = VisualPosition { position: visual_model.model.origin(), position_type: VisualPositionType::AxisSystem };
        visual_model.positions.push(visual_model_origin);
        visual_model
    }

    pub fn origin(&self) -> PositionID {
        self.model.origin()
    }

    pub fn set_pointer_target(&mut self, pointer_target: PointerTarget) {
        self.model.set_pointer_target(pointer_target);
    }

    pub fn clear_pointer_target(&mut self) {
        self.model.clear_pointer_target();
    }

    pub fn add_axis_system(&mut self, transform: RigidTransform) -> PositionID {
        let position = self.model.add_position(None, transform);
        self.positions.push(VisualPosition { position, position_type: VisualPositionType::AxisSystem });
        position
    }

    pub fn add_plane(&mut self, transform: RigidTransform) -> PositionID {
        let position = self.model.add_position(None, transform);
        self.positions.push(VisualPosition { position, position_type: VisualPositionType::Plane });
        position
    }

    pub fn add_axis(&mut self, transform: RigidTransform) -> PositionID {
        let position = self.model.add_position(None, transform);
        self.positions.push(VisualPosition { position, position_type: VisualPositionType::Axis });
        position
    }

    pub fn add_point(&mut self, transform: RigidTransform) -> PositionID {
        let position = self.model.add_position(None, transform);
        self.positions.push(VisualPosition { position, position_type: VisualPositionType::Point });
        position
    }

    pub fn remove_position(&mut self, index: usize) {
        self.model.remove_position(index);
        self.positions.remove(index);
    }

    pub fn add_revolute_constraint(&mut self, position1: PositionID, position2: PositionID) {
        let translation_constraint_id = Operation::Translation(TranslationConstraint { x: false, y: false, z: false, mag: 0.0 })
        .pipe(|operation| self.model.add_constraint(None, position1, operation));
        let rotation_constraint_id = Operation::Rotation(RotationConstraint { x: false, y: false, z: true, mag: 0.0 })
        .pipe(|operation| self.model.add_constraint(None, position1, operation));
        self.model.add_constraint_to_position(position2, translation_constraint_id);
        self.model.add_constraint_to_position(position2, rotation_constraint_id);
        self.constraints.push(VisualConstraint { constraint_type: VisualConstraintType::Revolute(translation_constraint_id, rotation_constraint_id), runtime: false });
    }

    pub fn add_planar_constraint(&mut self, position1: PositionID, position2: PositionID, mag: f64) {
        let translation_constraint_id = Operation::Translation(TranslationConstraint { x: true, y: true, z: false, mag: mag })
        .pipe(|operation| self.model.add_constraint(None, position1, operation));
        let rotation_constraint_id = Operation::Rotation(RotationConstraint { x: false, y: false, z: true, mag: 0.0 })
        .pipe(|operation| self.model.add_constraint(None, position1, operation));
        self.model.add_constraint_to_position(position2, translation_constraint_id);
        self.model.add_constraint_to_position(position2, rotation_constraint_id);
        self.constraints.push(VisualConstraint { constraint_type: VisualConstraintType::Planar(translation_constraint_id, rotation_constraint_id), runtime: false });
    }
    
    pub fn solve(&mut self) -> Result<f64, String> {
        self.model.solve()
    }

    // Accessor methods for the underlying model
    pub fn get_position(&self, index: usize) -> Option<&crate::constraint::Position> {
        self.model.positions.get(index)
    }

    pub fn get_position_mut(&mut self, index: usize) -> Option<&mut crate::constraint::Position> {
        self.model.positions.get_mut(index)
    }

    pub fn positions(&self) -> &[crate::constraint::Position] {
        &self.model.positions
    }

    pub fn positions_mut(&mut self) -> &mut [crate::constraint::Position] {
        &mut self.model.positions
    }

    pub fn get_constraint(&self, index: usize) -> Option<&crate::constraint::Constraint> {
        self.model.constraints.get(index)
    }

    pub fn get_constraint_mut(&mut self, index: usize) -> Option<&mut crate::constraint::Constraint> {
        self.model.constraints.get_mut(index)
    }

    pub fn constraints(&self) -> &[crate::constraint::Constraint] {
        &self.model.constraints
    }

    pub fn constraints_mut(&mut self) -> &mut [crate::constraint::Constraint] {
        &mut self.model.constraints
    }

    pub fn add_constraint(&mut self, tag: Option<String>, reference: crate::constraint::PositionID, position: Operation) -> crate::constraint::ConstraintID {
        self.model.add_constraint(tag, reference, position)
    }

    pub fn add_constraint_to_position(&mut self, position_index: crate::constraint::PositionID, constraint_index: crate::constraint::ConstraintID) {
        self.model.add_constraint_to_position(position_index, constraint_index)
    }

    pub fn remove_constraint(&mut self, index: usize) -> bool {
        self.model.remove_constraint(index)
    }

    /// Build a VisualModel from an existing Model (for migration/compatibility)
    pub fn from_model(model: Model) -> Self {
        let mut visual_model = Self {
            positions: Vec::new(),
            constraints: Vec::new(),
            model,
        };
        // Create visual positions for all existing positions (default to Point type)
        for (idx, _) in visual_model.model.positions.iter().enumerate() {
            visual_model.positions.push(VisualPosition {
                position: idx,
                position_type: VisualPositionType::Point,
            });
        }
        visual_model
    }
}


#[test]
fn test_add_and_remove_positions() {
    let mut visual_model = VisualModel::new();
    
    // Initially, the model should be empty
    assert_eq!(visual_model.positions.len(), 0);
    
    // Add various position types
    let transform1 = RigidTransform::identity();
    visual_model.add_axis_system(transform1);
    assert_eq!(visual_model.positions.len(), 1);
    assert!(matches!(visual_model.positions[0].position_type, VisualPositionType::AxisSystem));
    
    let transform2 = RigidTransform::identity();
    visual_model.add_plane(transform2);
    assert_eq!(visual_model.positions.len(), 2);
    assert!(matches!(visual_model.positions[1].position_type, VisualPositionType::Plane));
    
    let transform3 = RigidTransform::identity();
    visual_model.add_axis(transform3);
    assert_eq!(visual_model.positions.len(), 3);
    assert!(matches!(visual_model.positions[2].position_type, VisualPositionType::Axis));
    
    let transform4 = RigidTransform::identity();
    visual_model.add_point(transform4);
    assert_eq!(visual_model.positions.len(), 4);
    assert!(matches!(visual_model.positions[3].position_type, VisualPositionType::Point));
    
    // Store the position IDs to verify they're unique
    let position_ids: Vec<PositionID> = visual_model.positions.iter().map(|p| p.position).collect();
    assert_eq!(position_ids.len(), 4);
    // All position IDs should be unique
    for i in 0..position_ids.len() {
        for j in (i + 1)..position_ids.len() {
            assert_ne!(position_ids[i], position_ids[j], "Position IDs should be unique");
        }
    }
    
    // Remove a position (remove index 1, which is the plane)
    let initial_len = visual_model.positions.len();
    visual_model.remove_position(1);
    assert_eq!(visual_model.positions.len(), initial_len - 1);
    
    // Verify the remaining positions are correct
    assert_eq!(visual_model.positions.len(), 3);
    assert!(matches!(visual_model.positions[0].position_type, VisualPositionType::AxisSystem));
    assert!(matches!(visual_model.positions[1].position_type, VisualPositionType::Axis));
    assert!(matches!(visual_model.positions[2].position_type, VisualPositionType::Point));
    
    // Remove another position (remove index 0, which is now the axis system)
    visual_model.remove_position(0);
    assert_eq!(visual_model.positions.len(), 2);
    assert!(matches!(visual_model.positions[0].position_type, VisualPositionType::Axis));
    assert!(matches!(visual_model.positions[1].position_type, VisualPositionType::Point));
}

#[test]
fn test_revolute_constraint() {
    let mut visual_model = VisualModel::new();
    let pos1 = visual_model.add_axis_system(RigidTransform::identity());
    let pos2 = visual_model.add_plane(RigidTransform::random());
    visual_model.add_revolute_constraint(pos1, pos2);
    
    // Set pointer target: rotation log space [0.0, 0.0, 0.5]
    let target_rotation = [0.0, 0.0, 0.5];
    visual_model.set_pointer_target(PointerTarget { 
        pointer_position: PointerPosition::RotPointer(target_rotation[0], target_rotation[1], target_rotation[2]), 
        target_position: pos2 
    });
    
    let result = visual_model.solve();
    assert!(result.is_ok());
    let residual = result.unwrap();
    assert!(residual < 1e-6, "revolute constraint residual too large: {}", residual);
    
    // Verify that pos2 is at the expected pointer position
    let actual_transform = visual_model.model.positions[pos2].transform;
    
    // Check rotation log space directly (pointer target is specified in log space)
    let actual_rot_log = actual_transform.rotation.log();
    let actual_rot_log_values = [
        actual_rot_log[0].value(),
        actual_rot_log[1].value(),
        actual_rot_log[2].value(),
    ];
    
    // Pointer target is a soft constraint (weight 0.001), so allow some tolerance
    let pointer_tolerance = 1e-3;
    let rot_tolerance = 1e-8; // 0.01 radians ≈ 0.57 degrees
    assert!(
        (actual_rot_log_values[0] - target_rotation[0]).abs() < rot_tolerance,
        "Rotation X log space error too large: expected {}, got {}",
        target_rotation[0],
        actual_rot_log_values[0]
    );
    assert!(
        (actual_rot_log_values[1] - target_rotation[1]).abs() < rot_tolerance,
        "Rotation Y log space error too large: expected {}, got {}",
        target_rotation[1],
        actual_rot_log_values[1]
    );
    assert!(
        (actual_rot_log_values[2] - target_rotation[2]).abs() < pointer_tolerance,
        "Rotation Z log space error too large: expected {}, got {}",
        target_rotation[2],
        actual_rot_log_values[2]
    );
    
    // Revolute constraint keeps translation at reference (pos1 is identity, so translation is zero)
    let actual_trans = actual_transform.translation.to_array();
    let trans_tolerance = 1e-8;
    assert!(
        actual_trans[0].value().abs() < trans_tolerance,
        "Translation X error too large: {}",
        actual_trans[0].value()
    );
    assert!(
        actual_trans[1].value().abs() < trans_tolerance,
        "Translation Y error too large: {}",
        actual_trans[1].value()
    );
    assert!(
        actual_trans[2].value().abs() < trans_tolerance,
        "Translation Z error too large: {}",
        actual_trans[2].value()
    );
}

// fn build_robot_leg() -> VisualModel {
//     let mut visual_model = VisualModel::new();
//     let pos1 = visual_model.add_axis_system(RigidTransform::identity());
//     visual_model.add_planar_constraint(visual_model.origin(), pos1, 0.00);


// }