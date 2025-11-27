use crate::constraint::{Model, ConstraintID, PositionID};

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

pub enum VisualConstraintType {
    Revolute, // translation zero, no xy rotation
    Slider, // no xy translation, no xyz rotation
    Planar, // no z translation, no xy rotation
    Coaxial, // no xy translation, no xy rotation
    Ball, // no xyz translation
    Universal, // no xyz translation, no z rotation
    Parallel, // no xy rotation
    Distance, // translation = f
    AngleX, // rotation x = f
    AngleY, // rotation y = f
    AngleZ, // rotation z = f
}

// Symmetry
// Midpoint
// Perpendicular
// Defined by three points

pub struct VisualConstraint {
    pub constraint_type: VisualConstraintType,
    pub used_constraint_ids: Vec<ConstraintID>,
}

pub struct VisualModel {
    pub positions: Vec<VisualPosition>,
    pub constraints: Vec<VisualConstraint>,
    model: Model,
}