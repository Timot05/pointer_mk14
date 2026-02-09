use bytemuck::{Pod, Zeroable};

#[repr(C)]
#[derive(Copy, Clone, Pod, Zeroable)]
pub struct Line {
    pub origin_dmin: [f32; 4],
    pub dir_dmax: [f32; 4],
    pub color: [f32; 4],
}

#[repr(C)]
#[derive(Copy, Clone, Pod, Zeroable)]
pub struct Line2D {
    pub origin_dmin: [f32; 4],
    pub dir_dmax: [f32; 4],
    pub color: [f32; 4],
}

pub fn normalize3(v: [f32; 3]) -> [f32; 3] {
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt().max(1e-12);
    [v[0] / len, v[1] / len, v[2] / len]
}

/// RGB axis triad at `origin` with given `size` and `orientation`.
/// Orientation columns are the local X, Y, Z directions.
/// X = red, Y = green, Z = blue.
pub fn axes(origin: [f32; 3], size: f32, orientation: [[f32; 3]; 3]) -> Vec<Line> {
    let dirs = [
        normalize3(orientation[0]),
        normalize3(orientation[1]),
        normalize3(orientation[2]),
    ];
    let colors = [
        [1.0, 0.0, 0.0, 1.0],
        [0.0, 1.0, 0.0, 1.0],
        [0.0, 0.0, 1.0, 1.0],
    ];
    (0..3)
        .map(|i| Line {
            origin_dmin: [origin[0], origin[1], origin[2], 0.0],
            dir_dmax: [dirs[i][0], dirs[i][1], dirs[i][2], size],
            color: colors[i],
        })
        .collect()
}

pub const IDENTITY: [[f32; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// Build a rotation matrix from angle (radians) around an axis.
pub fn rot(axis: [f32; 3], angle: f32) -> [[f32; 3]; 3] {
    let a = normalize3(axis);
    let c = angle.cos();
    let s = angle.sin();
    let t = 1.0 - c;
    [
        [t * a[0] * a[0] + c,        t * a[0] * a[1] + s * a[2], t * a[0] * a[2] - s * a[1]],
        [t * a[0] * a[1] - s * a[2], t * a[1] * a[1] + c,        t * a[1] * a[2] + s * a[0]],
        [t * a[0] * a[2] + s * a[1], t * a[1] * a[2] - s * a[0], t * a[2] * a[2] + c],
    ]
}

/// 2D axes in screen space centered at `origin` with given `size`.
/// X = red, Y = green.
pub fn axes2d(origin: [f32; 2], size: f32) -> Vec<Line2D> {
    let colors = [
        [1.0, 0.0, 0.0, 1.0],
        [0.0, 1.0, 0.0, 1.0],
    ];
    let dirs = [[1.0, 0.0], [0.0, 1.0]];
    (0..2)
        .map(|i| Line2D {
            origin_dmin: [origin[0], origin[1], 0.0, 0.0],
            dir_dmax: [dirs[i][0], dirs[i][1], 0.0, size],
            color: colors[i],
        })
        .collect()
}
