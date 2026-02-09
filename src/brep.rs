#![allow(dead_code)]

use crate::dual::Dual;
use crate::rigid_transform::RigidTransform;

#[derive(Clone, Debug)]
pub struct Plane {
    pub origin: [f64; 3],
    pub normal: [f64; 3],
    pub u_axis: [f64; 3],
    pub v_axis: [f64; 3],
}

#[derive(Clone, Debug)]
pub struct Face {
    pub plane: Plane,
    pub boundary: Vec<[f64; 2]>,
    pub color: [f32; 3],
}

pub struct BrepShell {
    pub faces: Vec<Face>,
}

pub fn plane_from_transform(t: &RigidTransform) -> Plane {
    let rot = &t.rotation;
    let x_axis = [Dual::constant(1.0), Dual::constant(0.0), Dual::constant(0.0)];
    let y_axis = [Dual::constant(0.0), Dual::constant(1.0), Dual::constant(0.0)];
    let z_axis = [Dual::constant(0.0), Dual::constant(0.0), Dual::constant(1.0)];

    let u = rot.rotate(&x_axis);
    let v = rot.rotate(&y_axis);
    let n = rot.rotate(&z_axis);

    Plane {
        origin: [
            t.translation.x.value(),
            t.translation.y.value(),
            t.translation.z.value(),
        ],
        normal: [n[0].value(), n[1].value(), n[2].value()],
        u_axis: [u[0].value(), u[1].value(), u[2].value()],
        v_axis: [v[0].value(), v[1].value(), v[2].value()],
    }
}

pub fn make_face(transform: &RigidTransform, half_size: f64, color: [f32; 3]) -> Face {
    let plane = plane_from_transform(transform);
    let boundary = vec![
        [-half_size, -half_size],
        [half_size, -half_size],
        [half_size, half_size],
        [-half_size, half_size],
    ];
    Face { plane, boundary, color }
}

fn dot3(a: &[f64; 3], b: &[f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: &[f64; 3], b: &[f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn sub3(a: &[f64; 3], b: &[f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add3(a: &[f64; 3], b: &[f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale3(a: &[f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn length3(a: &[f64; 3]) -> f64 {
    dot3(a, a).sqrt()
}

fn normalize3(a: &[f64; 3]) -> [f64; 3] {
    let len = length3(a);
    if len < 1e-15 {
        return [0.0, 0.0, 0.0];
    }
    scale3(a, 1.0 / len)
}

/// Compute the intersection line of two planes.
/// Returns Some((point_on_line, direction)) or None if planes are parallel.
pub fn plane_plane_intersection(a: &Plane, b: &Plane) -> Option<([f64; 3], [f64; 3])> {
    let dir = cross3(&a.normal, &b.normal);
    let dir_len = length3(&dir);
    if dir_len < 1e-10 {
        return None; // parallel planes
    }
    let dir = normalize3(&dir);

    // Find a point on the intersection line.
    // We solve: dot(n_a, p) = dot(n_a, o_a) and dot(n_b, p) = dot(n_b, o_b)
    // Use the formula: p = ((d_a * n_b - d_b * n_a) x dir) / |dir|^2
    // where d_a = dot(n_a, o_a), d_b = dot(n_b, o_b)
    let d_a = dot3(&a.normal, &a.origin);
    let d_b = dot3(&b.normal, &b.origin);

    // p = (d_a * (dir x n_b) + d_b * (n_a x dir)) / dot(dir, dir_unnormalized)
    // Actually, let's use the standard formula:
    // p = (d_a * n_b - d_b * n_a) x dir / |n_a x n_b|^2
    let dir_unnormalized = cross3(&a.normal, &b.normal);
    let denom = dot3(&dir_unnormalized, &dir_unnormalized);

    let term1 = scale3(&b.normal, d_a);
    let term2 = scale3(&a.normal, d_b);
    let diff = sub3(&term1, &term2);
    let point = cross3(&diff, &dir_unnormalized);
    let point = scale3(&point, 1.0 / denom);

    Some((point, dir))
}

/// Project a 3D world point onto a plane's (u, v) coordinate system.
pub fn project_to_uv(plane: &Plane, world_point: &[f64; 3]) -> [f64; 2] {
    let d = sub3(world_point, &plane.origin);
    [dot3(&d, &plane.u_axis), dot3(&d, &plane.v_axis)]
}

/// Convert a (u, v) point back to world coordinates on the given plane.
pub fn uv_to_world(plane: &Plane, uv: &[f64; 2]) -> [f64; 3] {
    let u_part = scale3(&plane.u_axis, uv[0]);
    let v_part = scale3(&plane.v_axis, uv[1]);
    add3(&plane.origin, &add3(&u_part, &v_part))
}

/// Clip a convex polygon (in UV space) by a half-plane using Sutherland-Hodgman.
/// The clip line passes through `line_point_uv` with direction `line_dir_uv`.
/// `keep_side`: if true, keep the left side (positive cross product side).
pub fn clip_polygon_by_line(
    polygon: &[[f64; 2]],
    line_point_uv: &[f64; 2],
    line_dir_uv: &[f64; 2],
    keep_side: bool,
) -> Vec<[f64; 2]> {
    if polygon.is_empty() {
        return vec![];
    }

    let signed_dist = |p: &[f64; 2]| -> f64 {
        let dx = p[0] - line_point_uv[0];
        let dy = p[1] - line_point_uv[1];
        // cross product: dir x (p - line_point) = dir.x * dy - dir.y * dx
        let d = line_dir_uv[0] * dy - line_dir_uv[1] * dx;
        if keep_side { d } else { -d }
    };

    let mut output = Vec::new();
    let n = polygon.len();

    for i in 0..n {
        let current = &polygon[i];
        let next = &polygon[(i + 1) % n];
        let d_current = signed_dist(current);
        let d_next = signed_dist(next);

        if d_current >= 0.0 {
            output.push(*current);
            if d_next < 0.0 {
                // Edge crosses out
                let t = d_current / (d_current - d_next);
                output.push([
                    current[0] + t * (next[0] - current[0]),
                    current[1] + t * (next[1] - current[1]),
                ]);
            }
        } else if d_next >= 0.0 {
            // Edge crosses in
            let t = d_current / (d_current - d_next);
            output.push([
                current[0] + t * (next[0] - current[0]),
                current[1] + t * (next[1] - current[1]),
            ]);
        }
    }

    output
}

/// Clip a face's boundary polygon against a clipping plane.
/// The face is clipped so that only the part on the negative side of the clip plane remains
/// (i.e., the part that does NOT extend beyond the clip plane).
pub fn clip_face(face: &mut Face, clip_plane: &Plane) {
    // Find the intersection line of the face's plane with the clip plane
    let intersection = plane_plane_intersection(&face.plane, clip_plane);
    let (world_point, _world_dir) = match intersection {
        Some(v) => v,
        None => return, // Planes are parallel — no clipping needed
    };

    // Project the intersection line into the face's UV space
    let uv_point = project_to_uv(&face.plane, &world_point);

    // The clip direction in UV space: project the clip plane's normal into this face's UV space
    // Then the intersection line direction in UV is perpendicular to that projected normal
    let clip_n_u = dot3(&clip_plane.normal, &face.plane.u_axis);
    let clip_n_v = dot3(&clip_plane.normal, &face.plane.v_axis);

    // The line direction in UV is perpendicular to the projected normal
    let line_dir_uv = [-clip_n_v, clip_n_u];

    // We want to keep the side where the clip plane's normal points away from us
    // i.e., keep points where dot(clip_normal, world_point) < dot(clip_normal, clip_origin)
    // In UV, this means keep_side should be set so we keep the correct half
    face.boundary = clip_polygon_by_line(&face.boundary, &uv_point, &line_dir_uv, true);
}

/// Fan-triangulate a convex face and return vertices as [x, y, z, nx, ny, nz].
pub fn tessellate_face(face: &Face) -> Vec<[f32; 9]> {
    let n = face.boundary.len();
    if n < 3 {
        return vec![];
    }

    let normal = face.plane.normal;
    let nx = normal[0] as f32;
    let ny = normal[1] as f32;
    let nz = normal[2] as f32;

    let world_pts: Vec<[f64; 3]> = face
        .boundary
        .iter()
        .map(|uv| uv_to_world(&face.plane, uv))
        .collect();

    let mut verts = Vec::with_capacity((n - 2) * 3);
    for i in 1..(n - 1) {
        for &idx in &[0, i, i + 1] {
            let p = &world_pts[idx];
            verts.push([
                p[0] as f32,
                p[1] as f32,
                p[2] as f32,
                nx,
                ny,
                nz,
                face.color[0],
                face.color[1],
                face.color[2],
            ]);
        }
    }

    verts
}

/// A closed 2D polygon in UV space (CCW winding).
#[derive(Clone, Debug)]
pub struct Curve2D {
    pub points: Vec<[f64; 2]>,
}

impl Curve2D {
    /// Axis-aligned rectangle centered at origin.
    pub fn rectangle(half_w: f64, half_h: f64) -> Self {
        Curve2D {
            points: vec![
                [-half_w, -half_h],
                [half_w, -half_h],
                [half_w, half_h],
                [-half_w, half_h],
            ],
        }
    }

    /// Regular polygon approximating a circle.
    pub fn circle(radius: f64, segments: usize) -> Self {
        let mut points = Vec::with_capacity(segments);
        for i in 0..segments {
            let angle = 2.0 * std::f64::consts::PI * (i as f64) / (segments as f64);
            points.push([radius * angle.cos(), radius * angle.sin()]);
        }
        Curve2D { points }
    }
}

/// Sweep a 2D profile along a direction to produce a triangulated solid.
///
/// - `profile_transform`: positions the profile plane in 3D (profile lies in the XY plane of this transform)
/// - `curve`: closed 2D polygon on the profile plane
/// - `sweep_transform`: the X axis of this transform defines the sweep direction
/// - `distance`: how far to sweep
/// - `color`: RGB color for all triangles
///
/// Returns vertices as `[x, y, z, nx, ny, nz, r, g, b]`.
pub fn sweep(
    profile_transform: &RigidTransform,
    curve: &Curve2D,
    sweep_transform: &RigidTransform,
    distance: f64,
    color: [f32; 3],
) -> Vec<[f32; 9]> {
    let plane = plane_from_transform(profile_transform);

    // Sweep direction: rotate [1,0,0] by sweep_transform's rotation
    let x_axis = [Dual::constant(1.0), Dual::constant(0.0), Dual::constant(0.0)];
    let sweep_dir_dual = sweep_transform.rotation.rotate(&x_axis);
    let sweep_dir = normalize3(&[
        sweep_dir_dual[0].value(),
        sweep_dir_dual[1].value(),
        sweep_dir_dual[2].value(),
    ]);
    let sweep_vec = scale3(&sweep_dir, distance);

    let n = curve.points.len();
    if n < 3 {
        return vec![];
    }

    // Map 2D points to 3D: front ring and back ring
    let front: Vec<[f64; 3]> = curve.points.iter().map(|uv| uv_to_world(&plane, uv)).collect();
    let back: Vec<[f64; 3]> = front.iter().map(|p| add3(p, &sweep_vec)).collect();

    let mut verts = Vec::new();

    let push_tri = |verts: &mut Vec<[f32; 9]>, a: &[f64; 3], b: &[f64; 3], c: &[f64; 3], normal: &[f64; 3]| {
        let nx = normal[0] as f32;
        let ny = normal[1] as f32;
        let nz = normal[2] as f32;
        for p in &[a, b, c] {
            verts.push([
                p[0] as f32, p[1] as f32, p[2] as f32,
                nx, ny, nz,
                color[0], color[1], color[2],
            ]);
        }
    };

    // Side walls
    for i in 0..n {
        let j = (i + 1) % n;
        // Edge direction along the profile
        let edge_dir = sub3(&front[j], &front[i]);
        // Outward normal: for CCW winding, cross(edge_dir, plane_normal) points outward
        let side_normal = normalize3(&cross3(&edge_dir, &plane.normal));

        // Two triangles per quad: front[i], front[j], back[j], back[i]
        push_tri(&mut verts, &front[i], &front[j], &back[j], &side_normal);
        push_tri(&mut verts, &front[i], &back[j], &back[i], &side_normal);
    }

    verts
}

impl BrepShell {
    pub fn new() -> Self {
        BrepShell { faces: Vec::new() }
    }

    pub fn add_face(&mut self, face: Face) {
        self.faces.push(face);
    }

    /// Clip every face against every other face's plane.
    pub fn intersect_all(&mut self) {
        let planes: Vec<Plane> = self.faces.iter().map(|f| f.plane.clone()).collect();

        for i in 0..self.faces.len() {
            for j in 0..planes.len() {
                if i == j {
                    continue;
                }
                clip_face(&mut self.faces[i], &planes[j]);
            }
        }
    }

    /// Tessellate all faces into a single vertex buffer.
    pub fn tessellate(&self) -> Vec<[f32; 9]> {
        let mut all_verts = Vec::new();
        for face in &self.faces {
            all_verts.extend_from_slice(&tessellate_face(face));
        }
        all_verts
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_plane_from_identity_transform() {
        let t = RigidTransform::identity();
        let plane = plane_from_transform(&t);
        assert!((plane.normal[2] - 1.0).abs() < 1e-10);
        assert!(plane.origin.iter().all(|&v| v.abs() < 1e-10));
    }

    #[test]
    fn test_plane_plane_intersection_orthogonal() {
        // XY plane and XZ plane should intersect along X axis
        let xy = Plane {
            origin: [0.0; 3],
            normal: [0.0, 0.0, 1.0],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 1.0, 0.0],
        };
        let xz = Plane {
            origin: [0.0; 3],
            normal: [0.0, 1.0, 0.0],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 0.0, 1.0],
        };
        let (pt, dir) = plane_plane_intersection(&xy, &xz).unwrap();
        // Direction should be along X (±)
        assert!(dir[0].abs() > 0.9);
        assert!(dir[1].abs() < 1e-10);
        assert!(dir[2].abs() < 1e-10);
        // Point should be on both planes (y=0, z=0)
        assert!(pt[1].abs() < 1e-10);
        assert!(pt[2].abs() < 1e-10);
    }

    #[test]
    fn test_clip_polygon_basic() {
        // Square from (-1,-1) to (1,1), clip along y=0 keeping y>0
        let square = vec![
            [-1.0, -1.0],
            [1.0, -1.0],
            [1.0, 1.0],
            [-1.0, 1.0],
        ];
        // Line along x-axis at origin, direction (1, 0)
        // Left side = positive y
        let result = clip_polygon_by_line(&square, &[0.0, 0.0], &[1.0, 0.0], true);
        assert_eq!(result.len(), 4);
        // All y values should be >= 0
        for p in &result {
            assert!(p[1] >= -1e-10, "y = {} should be >= 0", p[1]);
        }
    }

    #[test]
    fn test_tessellate_quad() {
        let face = Face {
            plane: Plane {
                origin: [0.0; 3],
                normal: [0.0, 0.0, 1.0],
                u_axis: [1.0, 0.0, 0.0],
                v_axis: [0.0, 1.0, 0.0],
            },
            boundary: vec![
                [-1.0, -1.0],
                [1.0, -1.0],
                [1.0, 1.0],
                [-1.0, 1.0],
            ],
            color: [1.0, 0.0, 0.0],
        };
        let verts = tessellate_face(&face);
        assert_eq!(verts.len(), 6); // 2 triangles * 3 verts
    }

    #[test]
    fn test_curve2d_circle() {
        let c = Curve2D::circle(1.0, 8);
        assert_eq!(c.points.len(), 8);
        // All points should be on the unit circle
        for p in &c.points {
            let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
            assert!((r - 1.0).abs() < 1e-10, "radius = {}", r);
        }
    }

    #[test]
    fn test_sweep_rectangle() {
        // Profile on XY plane at origin (identity transform)
        let profile_t = RigidTransform::identity();
        // Sweep along X axis (identity transform, X axis = [1,0,0])
        let sweep_t = RigidTransform::identity();
        let curve = Curve2D::rectangle(0.5, 0.5);
        let verts = sweep(&profile_t, &curve, &sweep_t, 2.0, [1.0, 0.0, 0.0]);

        // 4 side quads × 2 tris × 3 verts = 24
        // 2 caps × 2 tris × 3 verts = 12
        // Total = 36
        assert_eq!(verts.len(), 36);

        // Verify all vertices have valid normals (non-zero length)
        for v in &verts {
            let nl = (v[3] * v[3] + v[4] * v[4] + v[5] * v[5]).sqrt();
            assert!(nl > 0.5, "normal length = {}", nl);
        }
    }
}
