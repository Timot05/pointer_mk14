
pub type VecF = Vec<f64>;
pub type MatF = Vec<Vec<f64>>;

// A function that returns (value, Jacobian)
pub type DiffFn = dyn Fn(&VecF) -> (VecF, MatF);

// A bound function that threads a Jacobian through
pub type BoundDiffFn = dyn Fn(&VecF, &MatF) -> (VecF, MatF);

/// Matrix multiplication for Jacobians: C = A * B
/// A is (m x n), B is (n x p), result is (m x p)
pub fn mat_mul(a: &MatF, b: &MatF) -> MatF {
    if a.is_empty() || b.is_empty() {
        return vec![];
    }
    let m = a.len();
    let n = a[0].len();
    let p = b[0].len();

    let mut c = vec![vec![0.0; p]; m];
    for i in 0..m {
        for j in 0..p {
            for k in 0..n {
                c[i][j] += a[i][k] * b[k][j];
            }
        }
    }
    c
}

/// Bind transforms a DiffFn into a BoundDiffFn.
/// Lifts f: (&VecF) -> (VecF, MatF) 
/// to   f': (&VecF, &MatF) -> (VecF, MatF)
/// where the output Jacobian is J_f * J_in (chain rule applied)
pub fn bind<F>(f: F) -> impl Fn(&VecF, &MatF) -> (VecF, MatF)
where
    F: Fn(&VecF) -> (VecF, MatF),
{
    move |x: &VecF, j_in: &MatF| {
        let (y, j_f) = f(x);
        let j_out = mat_mul(&j_f, j_in);
        (y, j_out)
    }
}

/// Identity matrix of size n
pub fn identity(n: usize) -> MatF {
    let mut m = vec![vec![0.0; n]; n];
    for i in 0..n {
        m[i][i] = 1.0;
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn example_bind_and_compose() {
        // f(x) = [2*x[0], 3*x[1]]  (scaling)
        // Jacobian: [[2, 0], [0, 3]]
        let f = |x: &VecF| -> (VecF, MatF) {
            let y = vec![2.0 * x[0], 3.0 * x[1]];
            let j = vec![
                vec![2.0, 0.0],
                vec![0.0, 3.0],
            ];
            (y, j)
        };

        // g(x) = [x[0] + x[1], x[0] - x[1]]  (rotation-like)
        // Jacobian: [[1, 1], [1, -1]]
        let g = |x: &VecF| -> (VecF, MatF) {
            let y = vec![x[0] + x[1], x[0] - x[1]];
            let j = vec![
                vec![1.0, 1.0],
                vec![1.0, -1.0],
            ];
            (y, j)
        };

        // Lift both functions with bind
        let f_bound = bind(f);
        let g_bound = bind(g);

        // Compose: g(f(x))
        let composed = |x: &VecF, j_in: &MatF| {
            let (y, j_y) = f_bound(x, j_in);
            g_bound(&y, &j_y)
        };

        // Execute with input x = [1, 2]
        let x = vec![1.0, 2.0];
        let id = identity(2);
        let (result, jacobian) = composed(&x, &id);

        // f([1,2]) = [2, 6]
        // g([2,6]) = [8, -4]
        assert_eq!(result, vec![8.0, -4.0]);

        // Jacobian of g∘f = J_g * J_f = [[1,1],[1,-1]] * [[2,0],[0,3]] = [[2,3],[2,-3]]
        assert_eq!(jacobian, vec![vec![2.0, 3.0], vec![2.0, -3.0]]);

        println!("Input: {:?}", x);
        println!("Output: {:?}", result);
        println!("Jacobian: {:?}", jacobian);
    }
}
