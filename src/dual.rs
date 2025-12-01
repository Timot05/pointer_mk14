use std::fmt;
use std::ops::{Add, Div, Mul, Neg, Sub};

/// Dual number for forward-mode automatic differentiation.
///
/// Represents `value + derivative * ε` with `ε² = 0`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Dual {
    pub value: f64,
    pub derivative: f64,
}

impl Dual {
    #[inline]
    pub const fn new(value: f64, derivative: f64) -> Self {
        Self { value, derivative }
    }

    #[inline]
    pub const fn constant(value: f64) -> Self {
        Self {
            value,
            derivative: 0.0,
        }
    }

    #[inline]
    pub const fn variable(value: f64) -> Self {
        Self {
            value,
            derivative: 1.0,
        }
    }

    #[inline]
    pub const fn value(self) -> f64 {
        self.value
    }

    #[inline]
    pub const fn derivative(self) -> f64 {
        self.derivative
    }

    #[inline]
    pub fn sin(self) -> Self {
        Self {
            value: self.value.sin(),
            derivative: self.derivative * self.value.cos(),
        }
    }

    #[inline]
    pub fn cos(self) -> Self {
        Self {
            value: self.value.cos(),
            derivative: -self.derivative * self.value.sin(),
        }
    }

    #[inline]
    pub fn tan(self) -> Self {
        let cos_val = self.value.cos();
        Self {
            value: self.value.tan(),
            derivative: self.derivative / (cos_val * cos_val),
        }
    }

    #[inline]
    pub fn exp(self) -> Self {
        let exp_val = self.value.exp();
        Self {
            value: exp_val,
            derivative: exp_val * self.derivative,
        }
    }

    #[inline]
    pub fn ln(self) -> Self {
        if self.value <= 0.0 {
            panic!("Dual::ln: logarithm of non-positive value");
        }
        Self {
            value: self.value.ln(),
            derivative: self.derivative / self.value,
        }
    }

    #[inline]
    pub fn powf(self, n: f64) -> Self {
        if n == 0.0 {
            return Self::constant(1.0);
        }
        Self {
            value: self.value.powf(n),
            derivative: n * self.value.powf(n - 1.0) * self.derivative,
        }
    }

    #[inline]
    pub fn sqrt(self) -> Self {
        if self.value < 0.0 {
            panic!("Dual::sqrt: negative value");
        }
        let sqrt_val = self.value.sqrt();
        Self {
            value: sqrt_val,
            derivative: self.derivative / (2.0 * sqrt_val),
        }
    }

    #[inline]
    pub fn abs(self) -> Self {
        if self.value >= 0.0 { self } else { -self }
    }

    #[inline]
    pub fn atan2(y: Dual, x: Dual) -> Dual {
        let denom = x.value * x.value + y.value * y.value;
        Self {
            value: y.value.atan2(x.value),
            derivative: (x.value * y.derivative - y.value * x.derivative) / denom,
        }
    }
}

impl fmt::Display for Dual {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "({:.6}, {:.6})", self.value, self.derivative)
    }
}

impl Add for Dual {
    type Output = Dual;

    #[inline]
    fn add(self, rhs: Dual) -> Dual {
        Dual {
            value: self.value + rhs.value,
            derivative: self.derivative + rhs.derivative,
        }
    }
}

impl Sub for Dual {
    type Output = Dual;

    #[inline]
    fn sub(self, rhs: Dual) -> Dual {
        Dual {
            value: self.value - rhs.value,
            derivative: self.derivative - rhs.derivative,
        }
    }
}

impl Mul for Dual {
    type Output = Dual;

    #[inline]
    fn mul(self, rhs: Dual) -> Dual {
        Dual {
            value: self.value * rhs.value,
            derivative: self.value * rhs.derivative + self.derivative * rhs.value,
        }
    }
}

impl Div for Dual {
    type Output = Dual;

    #[inline]
    fn div(self, rhs: Dual) -> Dual {
        if rhs.value == 0.0 {
            panic!("Dual::div: division by zero");
        }
        let denom = rhs.value * rhs.value;
        Dual {
            value: self.value / rhs.value,
            derivative: (self.derivative * rhs.value - self.value * rhs.derivative) / denom,
        }
    }
}

impl Neg for Dual {
    type Output = Dual;

    #[inline]
    fn neg(self) -> Dual {
        Dual {
            value: -self.value,
            derivative: -self.derivative,
        }
    }
}

impl Add<f64> for Dual {
    type Output = Dual;

    #[inline]
    fn add(self, rhs: f64) -> Dual {
        Dual {
            value: self.value + rhs,
            derivative: self.derivative,
        }
    }
}

impl Sub<f64> for Dual {
    type Output = Dual;

    #[inline]
    fn sub(self, rhs: f64) -> Dual {
        Dual {
            value: self.value - rhs,
            derivative: self.derivative,
        }
    }
}

impl Mul<f64> for Dual {
    type Output = Dual;

    #[inline]
    fn mul(self, rhs: f64) -> Dual {
        Dual {
            value: self.value * rhs,
            derivative: self.derivative * rhs,
        }
    }
}

impl Div<f64> for Dual {
    type Output = Dual;

    #[inline]
    fn div(self, rhs: f64) -> Dual {
        Dual {
            value: self.value / rhs,
            derivative: self.derivative / rhs,
        }
    }
}

impl Add<Dual> for f64 {
    type Output = Dual;

    #[inline]
    fn add(self, rhs: Dual) -> Dual {
        rhs + self
    }
}

impl Sub<Dual> for f64 {
    type Output = Dual;

    #[inline]
    fn sub(self, rhs: Dual) -> Dual {
        Dual {
            value: self - rhs.value,
            derivative: -rhs.derivative,
        }
    }
}

impl Mul<Dual> for f64 {
    type Output = Dual;

    #[inline]
    fn mul(self, rhs: Dual) -> Dual {
        rhs * self
    }
}

impl Div<Dual> for f64 {
    type Output = Dual;

    #[inline]
    fn div(self, rhs: Dual) -> Dual {
        if rhs.value == 0.0 {
            panic!("Dual::div: division by zero");
        }
        Dual {
            value: self / rhs.value,
            derivative: -self * rhs.derivative / (rhs.value * rhs.value),
        }
    }
}

impl From<f64> for Dual {
    #[inline]
    fn from(value: f64) -> Self {
        Self::constant(value)
    }
}

/// Compute the Jacobian matrix of a vector-valued function using forward-mode AD.
pub fn jacobian<F>(f: F, inputs: &[Dual]) -> Result<Vec<Vec<f64>>, String>
where
    F: Fn(&[Dual]) -> Vec<Dual>,
{
    let n = inputs.len();
    if n == 0 {
        return Err("inputs is empty".to_string());
    }

    let input_values: Vec<f64> = inputs.iter().map(|d| d.value).collect();
    let dual_inputs: Vec<Dual> = input_values.iter().map(|&v| Dual::new(v, 0.0)).collect();
    let m = f(&dual_inputs).len();
    if m == 0 {
        return Err("f returned an empty vector".to_string());
    }

    let mut result = vec![vec![0.0; n]; m];
    for j in 0..n {
        let mut perturbed = Vec::with_capacity(n);
        for (i, &value) in input_values.iter().enumerate() {
            let derivative = if i == j { 1.0 } else { 0.0 };
            perturbed.push(Dual::new(value, derivative));
        }
        let outputs = f(&perturbed);
        for i in 0..m {
            result[i][j] = outputs[i].derivative;
        }
    }

    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    // --- basic Dual arithmetic -------------------------------------------------

    #[test]
    fn test_add() {
        let a = Dual::new(2.0, 1.0);
        let b = Dual::new(3.0, 5.0);
        let c = a + b;
        assert_eq!(c.value, 5.0);
        assert_eq!(c.derivative, 6.0);
    }

    #[test]
    fn test_mul() {
        let a = Dual::new(2.0, 1.0);
        let b = Dual::new(5.0, 2.0);
        let c = a * b;
        assert_eq!(c.value, 10.0);
        assert_eq!(c.derivative, 2.0 * 2.0 + 1.0 * 5.0); // 9
    }

    #[test]
    fn test_sin() {
        let x = Dual::new(0.5, 1.0);
        let y = x.sin();
        assert!((y.value - 0.5_f64.sin()).abs() < 1e-12);
        assert!((y.derivative - 0.5_f64.cos()).abs() < 1e-12);
    }

    #[test]
    fn test_exp() {
        let x = Dual::new(1.0, 1.0);
        let y = x.exp();
        assert!((y.value - std::f64::consts::E).abs() < 1e-12);
        assert!((y.derivative - std::f64::consts::E).abs() < 1e-12);
    }

    // --- Jacobian tests --------------------------------------------------------

    #[test]
    fn test_jacobian_scalar_function() {
        // f(x) = x^2
        let f = |x: &[Dual]| vec![x[0] * x[0]];

        let inputs = vec![Dual::new(3.0, 0.0)];
        let jac = jacobian(f, &inputs).unwrap();

        assert_eq!(jac.len(), 1);    // 1 output
        assert_eq!(jac[0].len(), 1); // 1 input
        assert!((jac[0][0] - 6.0).abs() < 1e-12);
    }

    #[test]
    fn test_jacobian_vector_function() {
        // f(x, y) = [ x + y,
        //             x * y ]
        let f = |x: &[Dual]| vec![
            x[0] + x[1],
            x[0] * x[1],
        ];

        let inputs = vec![
            Dual::new(2.0, 0.0),
            Dual::new(3.0, 0.0),
        ];

        let jac = jacobian(f, &inputs).unwrap();

        // jacobian should be:
        // [ 1   1  ]   df1/dx = 1, df1/dy = 1
        // [ 3   2  ]   df2/dx = y = 3, df2/dy = x = 2

        assert_eq!(jac.len(), 2);
        assert_eq!(jac[0], vec![1.0, 1.0]);
        assert_eq!(jac[1], vec![3.0, 2.0]);
    }

    #[test]
    fn test_jacobian_two_inputs_three_outputs() {
        // f(x, y) = [ x, y, x*y ]
        let f = |x: &[Dual]| vec![
            x[0],
            x[1],
            x[0] * x[1],
        ];

        let inputs = vec![
            Dual::new(4.0, 0.0),
            Dual::new(5.0, 0.0),
        ];

        let jac = jacobian(f, &inputs).unwrap();

        // Should be:
        // [ 1   0 ]
        // [ 0   1 ]
        // [ 5   4 ]

        assert_eq!(jac.len(), 3);

        assert_eq!(jac[0], vec![1.0, 0.0]);
        assert_eq!(jac[1], vec![0.0, 1.0]);
        assert_eq!(jac[2], vec![5.0, 4.0]);
    }

    #[test]
    fn test_jacobian_empty_input() {
        let f = |_x: &[Dual]| vec![Dual::constant(1.0)];
        let result = jacobian(f, &[]);
        assert!(result.is_err());
    }

    #[test]
    fn test_jacobian_empty_output() {
        let f = |_x: &[Dual]| vec![];
        let inputs = vec![Dual::new(1.0, 0.0)];
        let result = jacobian(f, &inputs);
        assert!(result.is_err());
    }
}
