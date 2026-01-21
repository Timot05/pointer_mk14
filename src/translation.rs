use crate::dual::Dual;
use serde::Serialize;

/// Translation component represented with dual numbers.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Translation {
    pub x: Dual,
    pub y: Dual,
    pub z: Dual,
}

impl Translation {
    #[inline]
    pub const fn new(x: Dual, y: Dual, z: Dual) -> Self {
        Self { x, y, z }
    }

    #[inline]
    pub const fn make(x: Dual, y: Dual, z: Dual) -> Self {
        Self { x, y, z }
    }

    #[inline]
    pub fn from_array(values: [f64; 3]) -> Self {
        Self {
            x: Dual::constant(values[0]),
            y: Dual::constant(values[1]),
            z: Dual::constant(values[2]),
        }
    }

    #[inline]
    pub fn zero() -> Self {
        Self::new(
            Dual::constant(0.0),
            Dual::constant(0.0),
            Dual::constant(0.0),
        )
    }

    #[inline]
    pub fn to_array(&self) -> [Dual; 3] {
        [self.x, self.y, self.z]
    }

    #[inline]
    pub fn add(&self, other: &Self) -> Self {
        Self {
            x: self.x + other.x,
            y: self.y + other.y,
            z: self.z + other.z,
        }
    }
}
