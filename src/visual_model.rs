use crate::constraint::{Model, ConstraintID, PositionID};
use crate::rigid_transform::RigidTransform;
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
    Fixed(ConstraintID, ConstraintID), // no xyz translation, no xy rotation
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
        Self {
            positions: Vec::new(),
            constraints: Vec::new(),
            model: Model::new(),
        }
    }

    pub fn add_axis_system(&mut self, transform: RigidTransform) {
        self.model.add_position(None, transform)
        .pipe(|position| self.positions.push(VisualPosition { position, position_type: VisualPositionType::AxisSystem }));
    }

    pub fn add_plane(&mut self, transform: RigidTransform) {
        self.model.add_position(None, transform)
        .pipe(|position| self.positions.push(VisualPosition { position, position_type: VisualPositionType::Plane }));
    }

    pub fn add_axis(&mut self, transform: RigidTransform) {
        self.model.add_position(None, transform)
        .pipe(|position| self.positions.push(VisualPosition { position, position_type: VisualPositionType::Axis }));
    }

    pub fn add_point(&mut self, transform: RigidTransform) {
        self.model.add_position(None, transform)
        .pipe(|position| self.positions.push(VisualPosition { position, position_type: VisualPositionType::Point }));
    }

    pub fn remove_position(&mut self, index: usize) {
        self.model.remove_position(index);
        self.positions.remove(index);
    }

    pub fn add_revolute_constraint(&mut self, position1: PositionID, position2: PositionID) {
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
