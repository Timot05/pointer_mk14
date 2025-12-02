use std::f32::consts::{FRAC_PI_2, PI, TAU};

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, Mesh};
use bevy::pbr::{MeshMaterial3d, StandardMaterial};
use bevy::prelude::*;
use bevy::render::render_resource::PrimitiveTopology;

use crate::gizmo::{AxisGizmoRoot, GizmoAxis, NodeGizmoMode, AXIS_THICKNESS, AXIS_TOTAL_LENGTH};

pub const ARC_RING_MAJOR_RADIUS: f32 = AXIS_TOTAL_LENGTH - AXIS_THICKNESS * 0.5;
const ARC_RING_TUBE_RADIUS: f32 = AXIS_THICKNESS * 0.4;
const ARC_RING_SEGMENTS: usize = 96;
const ARC_TUBE_SEGMENTS: usize = 20;
pub const ARC_HALF_ARC: f32 = PI - 0.04;
const ARC_HOVER_ENTER: f32 = 14.0;
const ARC_HOVER_EXIT: f32 = 20.0;
const ARC_HOVER_SAMPLES: usize = 64;

#[derive(Resource, Default)]
pub struct ArcballMeshCache {
    mesh: Option<Handle<Mesh>>,
}

#[derive(Clone)]
struct ArcballAxisMaterials {
    base: Handle<StandardMaterial>,
    highlight: Handle<StandardMaterial>,
}

#[derive(Clone)]
struct ArcballMaterials {
    x: ArcballAxisMaterials,
    y: ArcballAxisMaterials,
    z: ArcballAxisMaterials,
}

#[derive(Resource, Default)]
pub struct ArcballMaterialCache {
    materials: Option<ArcballMaterials>,
}

#[derive(Component)]
pub struct ArcballRingSegment {
    root: Entity,
    node_index: usize,
    axis: GizmoAxis,
    axis_dir: Vec3,
    base_rotation: Quat,
    base_u: Vec3,
    base_v: Vec3,
}

#[derive(Component)]
pub struct ArcballRingMaterials {
    base: Handle<StandardMaterial>,
    highlight: Handle<StandardMaterial>,
}

struct ArcballAxisSpec {
    axis: GizmoAxis,
    axis_dir: Vec3,
    base_rotation: Quat,
}

pub(crate) fn spawn_arcball_segments(
    node_index: usize,
    root: Entity,
    commands: &mut Commands,
    meshes: &mut ResMut<Assets<Mesh>>,
    materials: &mut ResMut<Assets<StandardMaterial>>,
    mesh_cache: &mut ArcballMeshCache,
    material_cache: &mut ArcballMaterialCache,
) -> Vec<Entity> {
    let mesh_handle = mesh_cache
        .mesh
        .get_or_insert_with(|| meshes.add(create_arcball_segment_mesh()))
        .clone();

    let mats = material_cache
        .materials
        .get_or_insert_with(|| create_arcball_materials(materials))
        .clone();

    let mut children = Vec::new();
    for spec in axis_specs() {
        let axis_mats = match spec.axis {
            GizmoAxis::X => &mats.x,
            GizmoAxis::Y => &mats.y,
            GizmoAxis::Z => &mats.z,
        };

        let entity = commands
            .spawn((
                ArcballRingSegment {
                    root,
                    node_index,
                    axis: spec.axis,
                    axis_dir: spec.axis_dir,
                    base_rotation: spec.base_rotation,
                    base_u: spec.base_rotation * Vec3::X,
                    base_v: spec.base_rotation * Vec3::Y,
                },
                ArcballRingMaterials {
                    base: axis_mats.base.clone(),
                    highlight: axis_mats.highlight.clone(),
                },
                Mesh3d(mesh_handle.clone()),
                MeshMaterial3d(axis_mats.base.clone()),
                Transform::from_rotation(spec.base_rotation),
                Visibility::Hidden,
                InheritedVisibility::VISIBLE,
                ChildOf(root),
                Name::new(format!("Arcball {:?} {}", spec.axis, node_index)),
            ))
            .id();
        children.push(entity);
    }

    children
}

pub(crate) fn update_arcball_segments(
    camera_query: Query<&GlobalTransform, With<Camera3d>>,
    root_transforms: Query<(&GlobalTransform, &NodeGizmoMode), With<AxisGizmoRoot>>,
    mut rings: Query<(&ArcballRingSegment, &mut Transform, &mut Visibility)>,
) {
    let Some(camera_tf) = camera_query.iter().next() else {
        return;
    };
    let camera_pos = camera_tf.translation();

    for (segment, mut transform, mut visibility) in rings.iter_mut() {
        let Ok((root_global, mode)) = root_transforms.get(segment.root) else {
            *visibility = Visibility::Hidden;
            continue;
        };
        if *mode != NodeGizmoMode::Rotation {
            *visibility = Visibility::Hidden;
            continue;
        };
        let root_tf = root_global.compute_transform();
        let mut to_camera = camera_pos - root_tf.translation;
        if to_camera.length_squared() < 1e-6 {
            *visibility = Visibility::Hidden;
            continue;
        }
        to_camera = to_camera.normalize();
        let to_camera_local = root_tf.rotation.inverse() * to_camera;
        let projected = to_camera_local
            - segment.axis_dir * to_camera_local.dot(segment.axis_dir);
        if projected.length_squared() < 1e-6 {
            *visibility = Visibility::Hidden;
            continue;
        }
        let projected_dir = projected.normalize();
        let x = projected_dir.dot(segment.base_u);
        let y = projected_dir.dot(segment.base_v);
        let angle = y.atan2(x);
        let rotation_about_axis = Quat::from_axis_angle(segment.axis_dir, angle);
        transform.rotation = rotation_about_axis * segment.base_rotation;
        *visibility = Visibility::Visible;
    }
}

pub(crate) fn compute_arcball_hover(
    segments: &Query<(&ArcballRingSegment, &GlobalTransform)>,
    gizmo_modes: &Query<&NodeGizmoMode, With<AxisGizmoRoot>>,
    camera: &Camera,
    cam_transform: &GlobalTransform,
    cursor: Vec2,
    current: Option<(usize, GizmoAxis)>,
) -> Option<(usize, GizmoAxis)> {
    let mut best: Option<(usize, GizmoAxis, f32)> = None;
    let mut current_dist: Option<f32> = None;
    for (segment, global) in segments.iter() {
        let Ok(mode) = gizmo_modes.get(segment.root) else {
            continue;
        };
        if *mode != NodeGizmoMode::Rotation {
            continue;
        }
        let tf = global.compute_transform();
        if let Some(dist) = screen_distance_to_arc(cursor, camera, cam_transform, &tf) {
            if current.map(|cur| cur == (segment.node_index, segment.axis)).unwrap_or(false) {
                current_dist = Some(dist);
            }
            match best {
                Some((_, _, best_dist)) if dist >= best_dist => {}
                _ => best = Some((segment.node_index, segment.axis, dist)),
            }
        }
    }
    if let Some((idx, axis, dist)) = best {
        if dist <= ARC_HOVER_ENTER {
            return Some((idx, axis));
        }
    }
    if let (Some((idx, axis)), Some(dist)) = (current, current_dist) {
        if dist <= ARC_HOVER_EXIT {
            return Some((idx, axis));
        }
    }
    None
}

pub(crate) fn arcball_highlight_system(
    hover: Res<crate::gizmo::AxisGizmoHoverState>,
    mut segments: Query<(
        &ArcballRingSegment,
        &ArcballRingMaterials,
        &mut MeshMaterial3d<StandardMaterial>,
    )>,
) {
    let active = hover.rotation_hover;
    for (segment, mats, mut material) in segments.iter_mut() {
        let should_highlight = active
            .map(|(idx, axis)| idx == segment.node_index && axis == segment.axis)
            .unwrap_or(false);
        let desired = if should_highlight {
            mats.highlight.clone()
        } else {
            mats.base.clone()
        };
        if material.0 != desired {
            material.0 = desired;
        }
    }
}

fn screen_distance_to_arc(
    cursor: Vec2,
    camera: &Camera,
    cam_transform: &GlobalTransform,
    tf: &Transform,
) -> Option<f32> {
    let center = tf.translation;
    let radius = tf.scale.x * ARC_RING_MAJOR_RADIUS;
    let u_world = tf.rotation * Vec3::X;
    let v_world = tf.rotation * Vec3::Y;

    let mut best: Option<f32> = None;
    for i in 0..=ARC_HOVER_SAMPLES {
        let t = -0.5 * ARC_HALF_ARC + ARC_HALF_ARC * (i as f32 / ARC_HOVER_SAMPLES as f32);
        let point = center + (u_world * t.cos() + v_world * t.sin()) * radius;
        if let Ok(screen_pos) = camera.world_to_viewport(cam_transform, point) {
            let dist = cursor.distance(screen_pos);
            best = Some(best.map_or(dist, |current| current.min(dist)));
        }
    }
    best
}

fn create_arcball_segment_mesh() -> Mesh {
    let vertex_count = (ARC_RING_SEGMENTS + 1) * (ARC_TUBE_SEGMENTS + 1);
    let mut positions = Vec::with_capacity(vertex_count);
    let mut normals = Vec::with_capacity(vertex_count);
    let mut uvs = Vec::with_capacity(vertex_count);

    for ring in 0..=ARC_RING_SEGMENTS {
        let t = ring as f32 / ARC_RING_SEGMENTS as f32;
        let theta = (-ARC_HALF_ARC * 0.5) + ARC_HALF_ARC * t;
        let cos_theta = theta.cos();
        let sin_theta = theta.sin();

        for tube in 0..=ARC_TUBE_SEGMENTS {
            let p = tube as f32 / ARC_TUBE_SEGMENTS as f32;
            let phi = TAU * p;
            let cos_phi = phi.cos();
            let sin_phi = phi.sin();

            let radius = ARC_RING_MAJOR_RADIUS + ARC_RING_TUBE_RADIUS * cos_phi;
            let x = radius * cos_theta;
            let y = radius * sin_theta;
            let z = ARC_RING_TUBE_RADIUS * sin_phi;

            positions.push([x, y, z]);
            let normal =
                Vec3::new(cos_theta * cos_phi, sin_theta * cos_phi, sin_phi).normalize_or_zero();
            normals.push(normal.to_array());
            uvs.push([t, p]);
        }
    }

    let mut indices = Vec::with_capacity(ARC_RING_SEGMENTS * ARC_TUBE_SEGMENTS * 6);
    let stride = ARC_TUBE_SEGMENTS + 1;
    for ring in 0..ARC_RING_SEGMENTS {
        for tube in 0..ARC_TUBE_SEGMENTS {
            let a = (ring * stride + tube) as u32;
            let b = ((ring + 1) * stride + tube) as u32;
            let c = ((ring + 1) * stride + tube + 1) as u32;
            let d = (ring * stride + tube + 1) as u32;
            indices.extend_from_slice(&[a, b, d]);
            indices.extend_from_slice(&[b, c, d]);
        }
    }

    let mut mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default());
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, uvs);
    mesh.insert_indices(Indices::U32(indices));
    mesh
}

fn create_arcball_materials(materials: &mut Assets<StandardMaterial>) -> ArcballMaterials {
    ArcballMaterials {
        x: make_axis_material(
            materials,
            Color::srgb(1.0, 0.2, 0.2),
            Color::srgb(1.0, 1.0, 1.0),
        ),
        y: make_axis_material(
            materials,
            Color::srgb(0.2, 1.0, 0.35),
            Color::srgb(1.0, 1.0, 1.0),
        ),
        z: make_axis_material(
            materials,
            Color::srgb(0.2, 0.55, 1.0),
            Color::srgb(1.0, 1.0, 1.0),
        ),
    }
}

fn make_axis_material(
    materials: &mut Assets<StandardMaterial>,
    color: Color,
    highlight_color: Color,
) -> ArcballAxisMaterials {
    ArcballAxisMaterials {
        base: materials.add(StandardMaterial {
            base_color: color,
            unlit: true,
            cull_mode: None,
            alpha_mode: AlphaMode::Opaque,
            double_sided: true,
            ..default()
        }),
        highlight: materials.add(StandardMaterial {
            base_color: highlight_color,
            unlit: true,
            cull_mode: None,
            alpha_mode: AlphaMode::Opaque,
            double_sided: true,
            ..default()
        }),
    }
}

fn axis_specs() -> [ArcballAxisSpec; 3] {
    [
        ArcballAxisSpec {
            axis: GizmoAxis::X,
            axis_dir: Vec3::X,
            base_rotation: Quat::from_rotation_y(-FRAC_PI_2),
        },
        ArcballAxisSpec {
            axis: GizmoAxis::Y,
            axis_dir: Vec3::Y,
            base_rotation: Quat::from_rotation_x(FRAC_PI_2),
        },
        ArcballAxisSpec {
            axis: GizmoAxis::Z,
            axis_dir: Vec3::Z,
            base_rotation: Quat::IDENTITY,
        },
    ]
}

