#![allow(dead_code)]

use crate::dual::Dual;
use crate::quaternion::Quaternion;
use crate::translation::Translation;

/// Rigid transform consisting of rotation and translation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigidTransform {
    pub rotation: Quaternion,
    pub translation: Translation,
}

impl RigidTransform {
    #[inline]
    pub const fn new(rotation: Quaternion, translation: Translation) -> Self {
        Self {
            rotation,
            translation,
        }
    }

    #[inline]
    pub fn from_rotation(rotation: Quaternion) -> Self {
        Self {
            rotation,
            translation: Translation::zero(),
        }
    }

    #[inline]
    pub fn from_translation(translation: Translation) -> Self {
        Self {
            rotation: Quaternion::identity(),
            translation,
        }
    }

    #[inline]
    pub fn from_tangent(tangent: &[Dual; 6]) -> Self {
        let translation = Translation::new(tangent[0], tangent[1], tangent[2]);
        let rotation = Quaternion::exp(&[tangent[3], tangent[4], tangent[5]]);
        Self {
            rotation,
            translation,
        }
    }

    #[inline]
    pub fn identity() -> Self {
        Self {
            rotation: Quaternion::identity(),
            translation: Translation::zero(),
        }
    }

    #[inline]
    pub fn compose(&self, other: &Self) -> Self {
        let combined_rotation = self.rotation.multiply(other.rotation).normalize();
        let other_translation = other.translation.to_array();
        let rotated = self.rotation.rotate(&other_translation);
        let combined_translation = Translation::new(
            self.translation.x + rotated[0],
            self.translation.y + rotated[1],
            self.translation.z + rotated[2],
        );
        Self {
            rotation: combined_rotation,
            translation: combined_translation,
        }
    }

    #[inline]
    pub fn apply(&self, point: &[Dual; 3]) -> [Dual; 3] {
        let rotated = self.rotation.rotate(point);
        [
            rotated[0] + self.translation.x,
            rotated[1] + self.translation.y,
            rotated[2] + self.translation.z,
        ]
    }

    #[inline]
    pub fn exp(tangent: &[Dual; 6]) -> Self {
        let translation = Translation::new(tangent[0], tangent[1], tangent[2]);
        let rotation = Quaternion::exp(&[tangent[3], tangent[4], tangent[5]]);
        Self {
            rotation,
            translation,
        }
    }

    #[inline]
    pub fn log(&self) -> [Dual; 6] {
        let omega = self.rotation.log();
        let v = self.translation.to_array();
        [v[0], v[1], v[2], omega[0], omega[1], omega[2]]
    }
}
