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

    /// Creates a random RigidTransform with a uniformly random rotation and translation in [-1, 1] for each axis.
    pub fn random() -> Self {
        use rand::Rng;
        let mut rng = rand::thread_rng();

        // Create a random unit quaternion (rotation)
        let u1: f64 = rng.gen_range(0.0..1.0);
        let u2: f64 = rng.gen_range(0.0..1.0);
        let u3: f64 = rng.gen_range(0.0..1.0);

        let sqrt1_minus_u1 = (1.0 - u1).sqrt();
        let sqrt_u1 = u1.sqrt();

        let theta1 = 2.0 * std::f64::consts::PI * u2;
        let theta2 = 2.0 * std::f64::consts::PI * u3;

        let w = sqrt1_minus_u1 * theta1.cos();
        let x = sqrt1_minus_u1 * theta1.sin();
        let y = sqrt_u1 * theta2.cos();
        let z = sqrt_u1 * theta2.sin();

        let rotation = Quaternion::new(
            Dual::constant(w),
            Dual::constant(x),
            Dual::constant(y),
            Dual::constant(z),
        ).normalize();

        // Create a random translation in [-1, 1] for each axis
        let tx = Dual::constant(rng.gen_range(-1.0..=1.0));
        let ty = Dual::constant(rng.gen_range(-1.0..=1.0));
        let tz = Dual::constant(rng.gen_range(-1.0..=1.0));
        let translation = Translation::new(tx, ty, tz);

        Self {
            rotation,
            translation,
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


/// Returns the translational and rotational error magnitudes between two RigidTransforms.
/// Returns (translation_error, rotation_error) as f64 values.
///
/// The translation error is the Euclidean distance between the translations.
/// The rotation error is the angle (in radians) of the relative rotation.
pub fn error_between(a: &RigidTransform, b: &RigidTransform) -> (f64, f64) {
    // Compute translation error (Euclidean norm)
    let at = a.translation.to_array();
    let bt = b.translation.to_array();
    let dx = at[0] - bt[0];
    let dy = at[1] - bt[1];
    let dz = at[2] - bt[2];
    let translation_error = ((dx * dx) + (dy * dy) + (dz * dz)).sqrt();

    // Compute rotation error (angle between orientations)
    // Relative rotation: q_rel = a.rotation.inverse() * b.rotation
    let q_rel = a.rotation.conjugate().multiply(b.rotation);

    // Clamp to valid range for acos due to numerical imprecision
    let w = q_rel.w.value();
    let w_clamped = if w > 1.0 { 1.0 } else if w < -1.0 { -1.0 } else { w };
    let rotation_error = 2.0 * w_clamped.acos().abs();

    (translation_error.value(), rotation_error)
}
