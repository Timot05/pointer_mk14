use crate::dual::Dual;
use serde::Serialize;

/// Quaternion representing rotations with dual numbers.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Quaternion {
    pub w: Dual,
    pub x: Dual,
    pub y: Dual,
    pub z: Dual,
}

impl Quaternion {
    #[inline]
    pub const fn new(w: Dual, x: Dual, y: Dual, z: Dual) -> Self {
        Self { w, x, y, z }
    }

    #[inline]
    pub const fn identity() -> Self {
        Self {
            w: Dual::constant(1.0),
            x: Dual::constant(0.0),
            y: Dual::constant(0.0),
            z: Dual::constant(0.0),
        }
    }

    #[inline]
    pub fn normalize(self) -> Self {
        let norm_sq = self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z;
        let norm = norm_sq.sqrt();
        let norm_val = norm.value();
        if norm_val == 0.0 {
            panic!("Quaternion::normalize: zero norm");
        }
        Self {
            w: self.w / norm,
            x: self.x / norm,
            y: self.y / norm,
            z: self.z / norm,
        }
    }

    #[inline]
    pub fn multiply(self, other: Self) -> Self {
        Self {
            w: (self.w * other.w) - (self.x * other.x) - (self.y * other.y) - (self.z * other.z),
            x: (self.w * other.x) + (self.x * other.w) + (self.y * other.z) - (self.z * other.y),
            y: (self.w * other.y) - (self.x * other.z) + (self.y * other.w) + (self.z * other.x),
            z: (self.w * other.z) + (self.x * other.y) - (self.y * other.x) + (self.z * other.w),
        }
    }

    #[inline]
    pub fn conjugate(self) -> Self {
        Self {
            w: self.w,
            x: -self.x,
            y: -self.y,
            z: -self.z,
        }
    }

    #[inline]
    pub fn rotate(&self, vec: &[Dual; 3]) -> [Dual; 3] {
        let q_vec = [self.x, self.y, self.z];

        let cross = |a: &[Dual; 3], b: &[Dual; 3]| -> [Dual; 3] {
            [
                (a[1] * b[2]) - (a[2] * b[1]),
                (a[2] * b[0]) - (a[0] * b[2]),
                (a[0] * b[1]) - (a[1] * b[0]),
            ]
        };

        let uv = cross(&q_vec, vec);
        let uuv = cross(&q_vec, &uv);
        [
            vec[0] + Dual::constant(2.0) * (self.w * uv[0] + uuv[0]),
            vec[1] + Dual::constant(2.0) * (self.w * uv[1] + uuv[1]),
            vec[2] + Dual::constant(2.0) * (self.w * uv[2] + uuv[2]),
        ]
    }

    #[inline]
    pub fn exp(tangent: &[Dual; 3]) -> Self {
        let theta_sq = tangent[0] * tangent[0] + tangent[1] * tangent[1] + tangent[2] * tangent[2];
        let theta = theta_sq.sqrt();
        let theta_val = theta.value();
        let eps = 1e-10;
        let use_taylor = theta_val * theta_val < eps;

        let (real, imag_coeff) = if use_taylor {
            let theta_sq_val = theta_sq.value();
            let real_val = 1.0 - theta_sq_val / 8.0 + theta_sq_val * theta_sq_val / 384.0;
            let imag_val = 0.5 - theta_sq_val / 48.0 + theta_sq_val * theta_sq_val / 3840.0;
            (Dual::constant(real_val), Dual::constant(imag_val))
        } else {
            let half_theta = theta / Dual::constant(2.0);
            let real = half_theta.cos();
            let imag_coeff = if theta_val > 0.0 {
                half_theta.sin() / theta
            } else {
                Dual::constant(0.0)
            };
            (real, imag_coeff)
        };

        Self {
            w: real,
            x: imag_coeff * tangent[0],
            y: imag_coeff * tangent[1],
            z: imag_coeff * tangent[2],
        }
        .normalize()
    }

    #[inline]
    pub fn log(self) -> [Dual; 3] {
        let q_norm = self.normalize();
        let vec = [q_norm.x, q_norm.y, q_norm.z];
        let norm_sq = vec[0] * vec[0] + vec[1] * vec[1] + vec[2] * vec[2];
        let norm_sq_val = norm_sq.value();
        let w_val = q_norm.w.value();
        let eps = 1e-10;
        let use_taylor = norm_sq_val < eps;

        let norm_safe = if use_taylor {
            Dual::constant(1.0)
        } else {
            norm_sq.sqrt()
        };
        let w_safe = if use_taylor {
            q_norm.w
        } else {
            Dual::constant(1.0)
        };

        let norm_safe_val = norm_safe.value();
        let w_safe_val = w_safe.value();
        let w_abs = q_norm.w.abs();

        let atan_n_over_w = if use_taylor {
            if w_val < 0.0 {
                Dual::atan2(-norm_safe, w_abs)
            } else {
                Dual::atan2(norm_safe, w_abs)
            }
        } else {
            Dual::atan2(norm_safe, w_abs)
        };

        let atan_factor = if use_taylor {
            let factor_val = 2.0 / w_safe_val
                - (2.0 / 3.0) * norm_sq_val / (w_safe_val * w_safe_val * w_safe_val);
            Dual::constant(factor_val)
        } else if w_val.abs() < eps {
            let sign = if w_val > 0.0 { 1.0 } else { -1.0 };
            Dual::constant(sign * std::f64::consts::PI / norm_safe_val)
        } else {
            Dual::constant(2.0) * atan_n_over_w / norm_safe
        };

        [
            atan_factor * vec[0],
            atan_factor * vec[1],
            atan_factor * vec[2],
        ]
    }
}
