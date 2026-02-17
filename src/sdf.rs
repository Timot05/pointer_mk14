use fidget::context::Tree;
use fidget::mesh::{Octree, Settings};
use fidget::vm::VmShape;

use crate::evaluator::{Ctx, RtValue, RtFunc, SdfTree, InlineGeometryData, as_pose_auto};

// ---------------------------------------------------------------------------
// SdfTree → fidget Tree conversion
// ---------------------------------------------------------------------------

fn to_fidget_tree(sdf: &SdfTree) -> Tree {
    match sdf {
        SdfTree::Sphere(r) => {
            let (x, y, z) = Tree::axes();
            (x.square() + y.square() + z.square()).sqrt() - *r
        }
        SdfTree::Cylinder(r, h) => {
            let half_h = *h / 2.0;
            let (x, y, z) = Tree::axes();
            let radial = (x.square() + y.square()).sqrt() - *r;
            let axial = z.abs() - half_h;
            radial.max(axial)
        }
        SdfTree::Cube(s) => {
            let half = *s / 2.0;
            let (x, y, z) = Tree::axes();
            (x.abs() - half).max(y.abs() - half).max(z.abs() - half)
        }
        SdfTree::Union(a, b) => {
            let a = to_fidget_tree(a);
            let b = to_fidget_tree(b);
            a.min(b)
        }
        SdfTree::Intersection(a, b) => {
            let a = to_fidget_tree(a);
            let b = to_fidget_tree(b);
            a.max(b)
        }
        SdfTree::Difference(a, b) => {
            let a = to_fidget_tree(a);
            let b = to_fidget_tree(b);
            a.max(b.neg())
        }
    }
}

// ---------------------------------------------------------------------------
// Meshing
// ---------------------------------------------------------------------------

fn mesh_sdf(sdf: &SdfTree, depth: u8) -> Result<(Vec<[f32; 3]>, Vec<[u32; 3]>), String> {
    let tree = to_fidget_tree(sdf);
    let shape = VmShape::from(tree);
    #[allow(unused_mut)]
    let mut settings = Settings {
        depth,
        ..Default::default()
    };
    // WASM has no threads
    #[cfg(target_arch = "wasm32")]
    { settings.threads = None; }
    let octree = Octree::build(&shape, &settings)
        .ok_or_else(|| "geometry: octree build failed".to_string())?;
    let mesh = octree.walk_dual();

    let vertices: Vec<[f32; 3]> = mesh.vertices.iter()
        .map(|v| [v.x, v.y, v.z])
        .collect();

    let triangles: Vec<[u32; 3]> = mesh.triangles.iter()
        .map(|t| [t.x as u32, t.y as u32, t.z as u32])
        .collect();

    Ok((vertices, triangles))
}

// ---------------------------------------------------------------------------
// Register `geometry` builtin (server-only, needs fidget for meshing)
// ---------------------------------------------------------------------------

pub fn register_geometry_builtin(ctx: &mut Ctx) {
    ctx.env.insert("geometry".into(), RtValue::Func(RtFunc::new(|_ctx: &mut Ctx, shape_arg| {
        let RtValue::Shape(sdf) = shape_arg else {
            return Err("geometry: first argument must be a Shape".into());
        };
        Ok(RtValue::Func(RtFunc::new(move |ctx: &mut Ctx, pose_arg| {
            let pose_id = as_pose_auto(ctx, pose_arg, "geometry pose")?;
            let (vertices, triangles) = mesh_sdf(&sdf, 8)?;
            ctx.inline_geometries.push(InlineGeometryData {
                vertices,
                triangles,
                pose_id,
            });
            Ok(RtValue::Pose(pose_id))
        })))
    })));
}
