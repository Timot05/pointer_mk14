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
        )
        .normalize();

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

    #[inline]
    pub fn inverse(&self) -> Self {
        let inv_rotation = self.rotation.conjugate();
        let neg_translation = [
            -self.translation.x,
            -self.translation.y,
            -self.translation.z,
        ];
        let rotated = inv_rotation.rotate(&neg_translation);
        Self {
            rotation: inv_rotation,
            translation: Translation::new(rotated[0], rotated[1], rotated[2]),
        }
    }
}

/// Returns the 6-element error vector between two RigidTransforms.
/// Returns [dx, dy, dz, rx, ry, rz] as Dual values.
///
/// The first 3 elements are the translation error components (dx, dy, dz).
/// The last 3 elements are the rotation error components from the relative rotation's log.
pub fn error_between(a: &RigidTransform, b: &RigidTransform) -> [Dual; 6] {
    // Compute translation error components
    let at = a.translation.to_array();
    let bt = b.translation.to_array();
    let dx = at[0] - bt[0];
    let dy = at[1] - bt[1];
    let dz = at[2] - bt[2];

    // Compute rotation error components from relative rotation
    // Relative rotation: q_rel = a.rotation.inverse() * b.rotation
    // let q_rel = a.rotation.conjugate().multiply(b.rotation);
    // let rotation_error = q_rel.log();
    let rel_rotation = b.rotation.multiply(a.rotation.conjugate());
    let rotation_error = rel_rotation.log();

    [
        dx,
        dy,
        dz,
        rotation_error[0],
        rotation_error[1],
        rotation_error[2],
    ]
}

pub fn mean_rigid_transform(transforms: &[RigidTransform]) -> RigidTransform {
    assert!(!transforms.is_empty(), "Cannot average zero transforms");

    // Accumulate tangent vectors
    let mut sum = [Dual::constant(0.0); 6];

    for t in transforms {
        let log = t.log();
        for i in 0..6 {
            sum[i] = sum[i] + log[i];
        }
    }

    // Divide by N to get the mean tangent vector
    let n = Dual::constant(1.0 / transforms.len() as f64);
    let mean = [
        sum[0] * n,
        sum[1] * n,
        sum[2] * n,
        sum[3] * n,
        sum[4] * n,
        sum[5] * n,
    ];

    // Map back into SE(3)
    RigidTransform::exp(&mean)
}

pub fn mean_rigid_transform_iterative(
    transforms: &[RigidTransform],
    iterations: usize,
) -> RigidTransform {
    assert!(!transforms.is_empty());

    // Start at first transform or identity
    let mut mean = transforms[0];

    for _ in 0..iterations {
        let mut sum = [Dual::constant(0.0); 6];
        for t in transforms {
            // relative transform
            let delta = mean.inverse().compose(t);
            let log = delta.log();
            for i in 0..6 {
                sum[i] = sum[i] + log[i];
            }
        }

        // Average motion in tangent space
        let n = Dual::constant(1.0 / transforms.len() as f64);
        for i in 0..6 {
            sum[i] = sum[i] * n;
        }

        // Update
        mean = mean.compose(&RigidTransform::exp(&sum));
    }

    mean
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    #[test]
    fn test_error_between_identity_and_180_rotation_z() {
        // Create identity transform
        let identity = RigidTransform::identity();

        // Create a 180 degree rotation around z-axis
        // In log space: [0, 0, π] represents rotation of π radians around z-axis
        let rotated_180_z = RigidTransform::from_tangent(&[
            Dual::constant(0.0),      // tx
            Dual::constant(0.0),      // ty
            Dual::constant(0.0),      // tz
            Dual::constant(0.0),      // rx
            Dual::constant(0.0),      // ry
            Dual::constant(PI + 0.1), // rz - 180 degrees around z-axis
        ]);

        // Compute error
        let error = error_between(&identity, &rotated_180_z);

        // Translation errors should be zero (both have zero translation)
        assert!(
            (error[0].value()).abs() < 1e-10,
            "dx should be ~0, got {}",
            error[0].value()
        );
        assert!(
            (error[1].value()).abs() < 1e-10,
            "dy should be ~0, got {}",
            error[1].value()
        );
        assert!(
            (error[2].value()).abs() < 1e-10,
            "dz should be ~0, got {}",
            error[2].value()
        );

        // Rotation errors: should be approximately [0, 0, π] (or [0, 0, -π])
        // The quaternion log returns the smallest rotation, so it could be either direction
        let rx = error[3].value();
        let ry = error[4].value();
        let rz = error[5].value();

        assert!((rx).abs() < 1e-10, "rx should be ~0, got {}", rx);
        assert!((ry).abs() < 1e-10, "ry should be ~0, got {}", ry);

        // rz should be approximately π or -π (180 degrees)
        let rz_abs = rz.abs();
        assert!(
            (rz_abs - PI).abs() < 1e-6,
            "rz should be approximately ±π (180°), got {} (abs: {})",
            rz,
            rz_abs
        );

        println!("Rotation error: rx={}, ry={}, rz={}", rx, ry, rz);
        println!("Expected: rx≈0, ry≈0, rz≈±π");
    }
}
