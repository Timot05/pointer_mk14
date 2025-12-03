use std::collections::HashMap;

use bevy::input::mouse::MouseButton;
use bevy::math::{Isometry3d, Ray3d};
use bevy::pbr::MeshMaterial3d;
use bevy::prelude::*;
use bevy::prelude::{Cuboid, Mesh3d, StandardMaterial};
use pointer_mk14::evaluator::{CollapseTarget, Operation, Program, RuntimeStatus};
use pointer_mk14::gradient_solver_2::{NodeId, OperationId, SolvedModel, SolveOp, SolvedOperation};
use pointer_mk14::rigid_transform::RigidTransform;
use std::f32::consts::PI;

use crate::{OperationHoverState, SceneState};
use crate::arcball::{
    ArcballMaterialCache, ArcballMeshCache, ArcballRingSegment, compute_arcball_hover,
    spawn_arcball_segments,
};

pub const AXIS_TOTAL_LENGTH: f32 = 0.8;
pub const AXIS_THICKNESS: f32 = 0.08;
pub const DEFAULT_AXIS_SCALE: f32 = 0.15;
pub const AXIS_HOVER_THRESHOLD: f32 = 16.0;
pub const ROTATION_RING_WORLD_RADIUS: f32 = DEFAULT_AXIS_SCALE * 0.06;
const ENABLE_GIZMO_DRAG: bool = false;
const SHOW_ARCBALL_GIZMOS: bool = false;

fn translation_hover_color() -> Color {
    Color::WHITE
}

fn rotation_hover_color() -> Color {
    Color::srgb(0.2, 1.0, 1.0)
}

const AXIS_SCALE_MIN: f32 = 0.005;
const AXIS_SCALE_MAX: f32 = 1.5;
const AXIS_SCALE_SCENE_FACTOR: f32 = 0.05;

#[derive(Resource, Default)]
pub struct NodeOverrides {
    offsets: Vec<Vec3>,
}

impl NodeOverrides {
    pub fn ensure_len(&mut self, len: usize) {
        if self.offsets.len() < len {
            self.offsets.resize(len, Vec3::ZERO);
        } else if self.offsets.len() > len {
            self.offsets.truncate(len);
        }
    }

    pub fn offset(&self, idx: usize) -> Vec3 {
        self.offsets.get(idx).copied().unwrap_or(Vec3::ZERO)
    }

    pub fn set_offset(&mut self, idx: usize, value: Vec3) {
        if idx >= self.offsets.len() {
            self.ensure_len(idx + 1);
        }
        if let Some(slot) = self.offsets.get_mut(idx) {
            *slot = value;
        }
    }
}

#[derive(Component)]
pub struct AxisGizmoRoot;

#[derive(Component, Copy, Clone, Eq, PartialEq, Debug)]
pub enum NodeGizmoMode {
    None,
    Translation,
    Rotation,
}

#[derive(Component)]
pub struct AxisGizmoArm {
    node_index: usize,
    axis: GizmoAxis,
}

#[derive(Component, Clone)]
pub struct AxisArmMaterials {
    base: Handle<StandardMaterial>,
    highlight: Handle<StandardMaterial>,
}

#[derive(Clone)]
struct AxisMaterials {
    center: Handle<StandardMaterial>,
    x_base: Handle<StandardMaterial>,
    y_base: Handle<StandardMaterial>,
    z_base: Handle<StandardMaterial>,
    x_highlight: Handle<StandardMaterial>,
    y_highlight: Handle<StandardMaterial>,
    z_highlight: Handle<StandardMaterial>,
}

#[derive(Resource, Default)]
pub struct AxisMaterialCache {
    handles: Option<AxisMaterials>,
}

impl AxisMaterialCache {
    fn get_or_create(&mut self, materials: &mut Assets<StandardMaterial>) -> AxisMaterials {
        if let Some(handles) = &self.handles {
            return handles.clone();
        }

        let center = materials.add(StandardMaterial {
            base_color: Color::srgb(0.55, 0.55, 0.55),
            unlit: true,
            cull_mode: None,
            ..default()
        });
        let x_base = materials.add(StandardMaterial {
            base_color: Color::srgb(1.0, 0.0, 0.0),
            unlit: true,
            cull_mode: None,
            ..default()
        });
        let y_base = materials.add(StandardMaterial {
            base_color: Color::srgb(0.0, 1.0, 0.0),
            unlit: true,
            cull_mode: None,
            ..default()
        });
        let z_base = materials.add(StandardMaterial {
            base_color: Color::srgb(0.2, 0.6, 1.0),
            unlit: true,
            cull_mode: None,
            ..default()
        });
        let x_highlight = materials.add(StandardMaterial {
            base_color: Color::srgb(1.0, 1.0, 1.0),
            unlit: true,
            cull_mode: None,
            ..default()
        });
        let y_highlight = materials.add(StandardMaterial {
            base_color: Color::srgb(1.0, 1.0, 1.0),
            unlit: true,
            cull_mode: None,
            ..default()
        });
        let z_highlight = materials.add(StandardMaterial {
            base_color: Color::srgb(1.0, 1.0, 1.0),
            unlit: true,
            cull_mode: None,
            ..default()
        });

        let handles = AxisMaterials {
            center,
            x_base,
            y_base,
            z_base,
            x_highlight,
            y_highlight,
            z_highlight,
        };
        self.handles = Some(handles.clone());
        handles
    }
}

struct AxisGizmoEntry {
    root: Entity,
    translation_children: Vec<Entity>,
    arcball_children: Vec<Entity>,
    initialized: bool,
}

impl AxisGizmoEntry {
    fn despawn(self, commands: &mut Commands) {
        commands.entity(self.root).despawn();
        for child in self.translation_children {
            commands.entity(child).despawn();
        }
        for child in self.arcball_children {
            commands.entity(child).despawn();
        }
    }
}

#[derive(Resource, Default)]
pub struct AxisGizmoCache {
    entries: Vec<AxisGizmoEntry>,
}

impl AxisGizmoCache {
    pub fn clear(&mut self, commands: &mut Commands) {
        for entry in self.entries.drain(..) {
            entry.despawn(commands);
        }
    }
}

#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum GizmoAxis {
    X,
    Y,
    Z,
}

#[derive(Resource, Default)]
pub struct AxisGizmoHoverState {
    pub hovered: Option<(usize, GizmoAxis)>,
    pub rotation_hover: Option<(usize, GizmoAxis)>,
}

#[derive(Resource, Default)]
pub struct AxisGizmoDragState {
    dragging: Option<(usize, GizmoAxis)>,
    grab_offset_s: f32,
}

#[derive(Resource, Default)]
pub struct DisplaySolvedModel {
    pub model: Option<SolvedModel>,
}

pub(crate) fn refresh_display_model(
    state: Res<SceneState>,
    mut display: ResMut<DisplaySolvedModel>,
) {
    display.model = state.solved_model.clone();
}

pub(crate) fn update_axis_gizmos(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut cache: ResMut<AxisGizmoCache>,
    mut material_cache: ResMut<AxisMaterialCache>,
    mut arcball_mesh_cache: ResMut<ArcballMeshCache>,
    mut arcball_material_cache: ResMut<ArcballMaterialCache>,
    mut overrides: ResMut<NodeOverrides>,
    display_model: Res<DisplaySolvedModel>,
    camera_query: Query<&GlobalTransform, With<Camera3d>>,
    mut root_nodes: Query<(&mut Transform, &mut NodeGizmoMode), With<AxisGizmoRoot>>,
    mut visibilities: Query<&mut Visibility>,
) {
    let Some(ref solved_model) = display_model.model else {
        cache.clear(&mut commands);
        overrides.ensure_len(0);
        return;
    };

    let node_count = solved_model.nodes.len();
    overrides.ensure_len(node_count);

    let gizmo_scale = compute_dynamic_gizmo_scale(solved_model);
    let camera_position = camera_query.iter().next().map(|gt| gt.translation());

    while cache.entries.len() > node_count {
        if let Some(entry) = cache.entries.pop() {
            entry.despawn(&mut commands);
        }
    }

    let materials_set = material_cache.get_or_create(&mut *materials);
    while cache.entries.len() < node_count {
        let idx = cache.entries.len();
        let mut entry = spawn_axis_gizmo(idx, &mut commands, &mut meshes, &materials_set);
        set_children_visibility(&entry.translation_children, false, &mut visibilities);
        set_children_visibility(&entry.arcball_children, false, &mut visibilities);
        let arc_children = spawn_arcball_segments(
            idx,
            entry.root,
            &mut commands,
            &mut meshes,
            &mut materials,
            &mut arcball_mesh_cache,
            &mut arcball_material_cache,
        );
        entry.arcball_children = arc_children;
        cache.entries.push(entry);
    }

    for (idx, solved_node) in solved_model.nodes.iter().enumerate() {
        let translation = Vec3::new(
            solved_node.position.translation.x.value() as f32,
            solved_node.position.translation.y.value() as f32,
            solved_node.position.translation.z.value() as f32,
        ) + overrides.offset(idx);

        let rot = &solved_node.position.rotation;
        let rotation = Quat::from_xyzw(
            rot.x.value() as f32,
            rot.y.value() as f32,
            rot.z.value() as f32,
            rot.w.value() as f32,
        );

        let desired_mode = if SHOW_ARCBALL_GIZMOS {
            determine_node_mode(solved_node, solved_model)
        } else {
            NodeGizmoMode::Translation
        };

        if let Some(entry) = cache.entries.get(idx) {
            if let Ok((mut tf, mut current_mode)) = root_nodes.get_mut(entry.root) {
                tf.translation = translation;
                tf.rotation = rotation;
                let camera_adjusted_scale =
                    adjust_scale_for_camera(gizmo_scale, camera_position, tf.translation);
                tf.scale = Vec3::splat(camera_adjusted_scale);
                if *current_mode != desired_mode {
                    *current_mode = desired_mode;
                }
            }
            let initialized = entry.initialized;
            let show_translation =
                matches!(desired_mode, NodeGizmoMode::Translation) && initialized;
            let show_arcball =
                SHOW_ARCBALL_GIZMOS && matches!(desired_mode, NodeGizmoMode::Rotation) && initialized;
            set_children_visibility(
                &entry.translation_children,
                show_translation,
                &mut visibilities,
            );
            set_children_visibility(
                &entry.arcball_children,
                show_arcball,
                &mut visibilities,
            );
            if let Some(entry_mut) = cache.entries.get_mut(idx) {
                entry_mut.initialized = true;
            }
        }
    }
}

pub(crate) fn axis_gizmo_input(
    windows: Query<&Window>,
    buttons: Res<ButtonInput<MouseButton>>,
    q_camera: Query<(&Camera, &GlobalTransform), With<Camera3d>>,
    cache: Res<AxisGizmoCache>,
    mut hover: ResMut<AxisGizmoHoverState>,
    mut drag: ResMut<AxisGizmoDragState>,
    mut overrides: ResMut<NodeOverrides>,
    mut state: ResMut<SceneState>,
    display_model: Res<DisplaySolvedModel>,
    gizmo_transforms: Query<&GlobalTransform, With<AxisGizmoRoot>>,
    gizmo_modes: Query<&NodeGizmoMode, With<AxisGizmoRoot>>,
    arcball_segments: Query<(&ArcballRingSegment, &GlobalTransform)>,
) {
    let Some(ref solved_model) = display_model.model else {
        hover.hovered = None;
        drag.dragging = None;
        return;
    };

    overrides.ensure_len(solved_model.nodes.len());

    let window = match windows.iter().next() {
        Some(w) => w,
        None => return,
    };
    let (camera, cam_transform) = match q_camera.iter().next() {
        Some(v) => v,
        None => return,
    };

    let cursor = match window.cursor_position() {
        Some(pos) => pos,
        None => {
            if !buttons.pressed(MouseButton::Left) {
                drag.dragging = None;
            }
            if drag.dragging.is_none() {
                hover.hovered = None;
                hover.rotation_hover = None;
            }
            return;
        }
    };

    let ray = match camera.viewport_to_world(cam_transform, cursor) {
        Ok(ray) => ray,
        Err(_) => return,
    };

    if drag.dragging.is_none() {
        hover.hovered = compute_axis_hover(
            &cache,
            &gizmo_transforms,
            &gizmo_modes,
            camera,
            cam_transform,
            cursor,
        );
        hover.rotation_hover = if SHOW_ARCBALL_GIZMOS {
            compute_arcball_hover(
                &arcball_segments,
                &gizmo_modes,
                camera,
                cam_transform,
                cursor,
                hover.rotation_hover,
            )
        } else {
            None
        };
    }

    if !ENABLE_GIZMO_DRAG {
        drag.dragging = None;
        return;
    }

    if buttons.just_pressed(MouseButton::Left) && drag.dragging.is_none() {
        if let Some((node_idx, axis)) = hover.hovered {
            if begin_axis_drag(
                node_idx,
                axis,
                solved_model,
                &cache,
                &gizmo_transforms,
                &gizmo_modes,
                &ray,
                &mut drag,
                &overrides,
            ) {
                hover.hovered = Some((node_idx, axis));
            }
        }
    }

    if buttons.just_released(MouseButton::Left) {
        if let Some((node_idx, axis)) = drag.dragging.take() {
            apply_gizmo_adjustment_to_program(
                node_idx,
                axis,
                &mut state,
                &mut overrides,
                &display_model,
            );
        } else {
            drag.dragging = None;
        }
    }

    if buttons.pressed(MouseButton::Left) {
        if let Some((node_idx, axis)) = drag.dragging {
            update_axis_drag(
                node_idx,
                axis,
                solved_model,
                &cache,
                &gizmo_transforms,
                &gizmo_modes,
                &ray,
                &mut overrides,
                drag.grab_offset_s,
            );
        }
    }
}

pub(crate) fn axis_highlight_system(
    hover: Res<AxisGizmoHoverState>,
    drag: Res<AxisGizmoDragState>,
    mut arms: Query<(
        &AxisGizmoArm,
        &mut MeshMaterial3d<StandardMaterial>,
        &AxisArmMaterials,
    )>,
) {
    let active = drag.dragging.or(hover.hovered);
    for (arm, mut material, mats) in arms.iter_mut() {
        let should_highlight = active
            .map(|(idx, axis)| idx == arm.node_index && axis == arm.axis)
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

pub(crate) fn render_solved_model(
    mut gizmos: Gizmos,
    display_model: Res<DisplaySolvedModel>,
    state: Res<SceneState>,
    hover_state: Res<OperationHoverState>,
) {
    let Some(ref solved_model) = display_model.model else {
        return;
    };

    let hovered_index = hover_state.hovered.map(|h| h.solve_index);

    for (solve_idx, solved_op) in solved_model.operations.iter().enumerate() {
        let is_hovered = hovered_index == Some(solve_idx);
        let start_pos = Vec3::new(
            solved_op.start_position.translation.x.value() as f32,
            solved_op.start_position.translation.y.value() as f32,
            solved_op.start_position.translation.z.value() as f32,
        );

        let end_pos = Vec3::new(
            solved_op.end_position.translation.x.value() as f32,
            solved_op.end_position.translation.y.value() as f32,
            solved_op.end_position.translation.z.value() as f32,
        );

        let translation_color = if is_hovered {
            translation_hover_color()
        } else {
            Color::srgb_u8(255, 255, 0)
        };
        gizmos.line(start_pos, end_pos, translation_color);

        match solved_op.op {
            SolveOp::OneDofRotOp(_)
            | SolveOp::TwoDofRotOp(_)
            | SolveOp::ThreeDofRotOp(_) => {
                let center = start_pos;
                let program_op = state.program.operations.get(solved_op.program_index);
                let ring_color = if is_hovered {
                    rotation_hover_color()
                } else {
                    Color::srgb(0.25, 0.8, 1.0)
                };
                for normal in rotation_ring_normals(solved_op, program_op) {
                    if normal.length_squared() <= f32::EPSILON {
                        continue;
                    }
                    draw_rotation_ring(
                        &mut gizmos,
                        center,
                        normal.normalize_or_zero(),
                        ROTATION_RING_WORLD_RADIUS,
                        ring_color,
                    );
                }
            }
            _ => {}
        }
    }
}

fn compute_axis_hover(
    cache: &AxisGizmoCache,
    gizmo_transforms: &Query<&GlobalTransform, With<AxisGizmoRoot>>,
    gizmo_modes: &Query<&NodeGizmoMode, With<AxisGizmoRoot>>,
    camera: &Camera,
    cam_transform: &GlobalTransform,
    cursor: Vec2,
) -> Option<(usize, GizmoAxis)> {
    let axes = [GizmoAxis::X, GizmoAxis::Y, GizmoAxis::Z];
    let mut best: Option<(usize, GizmoAxis, f32)> = None;
    for (idx, entry) in cache.entries.iter().enumerate() {
        let Ok(mode) = gizmo_modes.get(entry.root) else {
            continue;
        };
        if *mode != NodeGizmoMode::Translation {
            continue;
        }
        let Ok(gtf) = gizmo_transforms.get(entry.root) else {
            continue;
        };
        let tf = gtf.compute_transform();
        for axis in axes.iter().copied() {
            let (start, end) = axis_segment_from_transform(&tf, axis);
            if let (Ok(sa), Ok(sb)) = (
                camera.world_to_viewport(cam_transform, start),
                camera.world_to_viewport(cam_transform, end),
            ) {
                let dist = dist_point_to_segment(cursor, sa, sb);
                match best {
                    Some((_, _, best_dist)) if dist >= best_dist => {}
                    _ => best = Some((idx, axis, dist)),
                }
            }
        }
    }

    if let Some((idx, axis, dist)) = best {
        if dist <= AXIS_HOVER_THRESHOLD {
            Some((idx, axis))
        } else {
            None
        }
    } else {
        None
    }
}

fn draw_rotation_ring(
    gizmos: &mut Gizmos,
    center: Vec3,
    normal: Vec3,
    radius: f32,
    color: Color,
) {
    if radius <= f32::EPSILON {
        return;
    }
    if let Some(transform) = circle_isometry(center, normal) {
        gizmos.circle(transform, radius, color);
    }
}

pub(crate) fn circle_isometry(center: Vec3, normal: Vec3) -> Option<Isometry3d> {
    if !center.is_finite() || !normal.is_finite() {
        return None;
    }
    let n = normal.normalize_or_zero();
    if n.length_squared() <= f32::EPSILON {
        return None;
    }
    let rotation = if (n - Vec3::Z).length_squared() <= 1e-6 {
        Quat::IDENTITY
    } else if (n + Vec3::Z).length_squared() <= 1e-6 {
        Quat::from_rotation_x(PI)
    } else {
        Quat::from_rotation_arc(Vec3::Z, n)
    };
    if !rotation.is_finite() {
        return None;
    }
    Some(Isometry3d::new(center, rotation))
}

pub(crate) fn rotation_ring_normals(
    solved_op: &SolvedOperation,
    program_op: Option<&Operation>,
) -> Vec<Vec3> {
    let mut normals = Vec::new();
    let start_rotation = transform_rotation(&solved_op.start_position);

    match &solved_op.op {
        SolveOp::OneDofRotOp(_) => {
            let axis = match program_op {
                Some(Operation::OneDofRotOp(x, y, z, _)) => {
                    Vec3::new(*x as f32, *y as f32, *z as f32).normalize_or_zero()
                }
                _ => Vec3::X,
            };
            let axis = if axis.length_squared() <= f32::EPSILON {
                Vec3::X
            } else {
                axis
            };
            let world_axis = (start_rotation * axis).normalize_or_zero();
            if world_axis.length_squared() > f32::EPSILON {
                normals.push(world_axis);
            }
        }
        SolveOp::TwoDofRotOp(_) => {
            normals.extend(transform_axes(start_rotation, &[Vec3::X, Vec3::Y]));
        }
        SolveOp::ThreeDofRotOp(_) => {
            normals.extend(transform_axes(start_rotation, &[Vec3::X, Vec3::Y, Vec3::Z]));
        }
        _ => {}
    }

    normals
}

fn transform_axes(rotation: Quat, axes: &[Vec3]) -> Vec<Vec3> {
    axes.iter()
        .filter_map(|axis| {
            let normalized = axis.normalize_or_zero();
            if normalized.length_squared() <= f32::EPSILON {
                None
            } else {
                Some((rotation * normalized).normalize_or_zero())
            }
        })
        .collect()
}

fn transform_rotation(transform: &RigidTransform) -> Quat {
    let rot = &transform.rotation;
    Quat::from_xyzw(
        rot.x.value() as f32,
        rot.y.value() as f32,
        rot.z.value() as f32,
        rot.w.value() as f32,
    )
}

fn begin_axis_drag(
    node_idx: usize,
    axis: GizmoAxis,
    solved_model: &SolvedModel,
    cache: &AxisGizmoCache,
    gizmo_transforms: &Query<&GlobalTransform, With<AxisGizmoRoot>>,
    gizmo_modes: &Query<&NodeGizmoMode, With<AxisGizmoRoot>>,
    ray: &Ray3d,
    drag: &mut AxisGizmoDragState,
    overrides: &NodeOverrides,
) -> bool {
    let Some(entry) = cache.entries.get(node_idx) else {
        return false;
    };
    if let Ok(mode) = gizmo_modes.get(entry.root) {
        if *mode != NodeGizmoMode::Translation {
            return false;
        }
    }
    let Ok(gtf) = gizmo_transforms.get(entry.root) else {
        return false;
    };
    let tf = gtf.compute_transform();
    let axis_origin = tf.translation;
    let dir_world = (tf.rotation * axis_direction(axis)).normalize_or_zero();
    if dir_world.length_squared() <= f32::EPSILON {
        return false;
    }

    let current_position = node_world_position(solved_model, node_idx) + overrides.offset(node_idx);
    let s_point = (current_position - axis_origin).dot(dir_world);
    let (_, s_mouse) =
        closest_on_axis_to_ray(axis_origin, dir_world, ray.origin, ray.direction.into())
            .unwrap_or((axis_origin, s_point));

    drag.dragging = Some((node_idx, axis));
    drag.grab_offset_s = s_point - s_mouse;
    true
}

fn update_axis_drag(
    node_idx: usize,
    axis: GizmoAxis,
    solved_model: &SolvedModel,
    cache: &AxisGizmoCache,
    gizmo_transforms: &Query<&GlobalTransform, With<AxisGizmoRoot>>,
    gizmo_modes: &Query<&NodeGizmoMode, With<AxisGizmoRoot>>,
    ray: &Ray3d,
    overrides: &mut NodeOverrides,
    grab_offset_s: f32,
) {
    let Some(entry) = cache.entries.get(node_idx) else {
        return;
    };
    if let Ok(mode) = gizmo_modes.get(entry.root) {
        if *mode != NodeGizmoMode::Translation {
            return;
        }
    }
    let Ok(gtf) = gizmo_transforms.get(entry.root) else {
        return;
    };
    let tf = gtf.compute_transform();
    let axis_origin = tf.translation;
    let dir_world = (tf.rotation * axis_direction(axis)).normalize_or_zero();
    if dir_world.length_squared() <= f32::EPSILON {
        return;
    }

    if let Some((_, s_mouse)) =
        closest_on_axis_to_ray(axis_origin, dir_world, ray.origin, ray.direction.into())
    {
        let target_s = s_mouse + grab_offset_s;
        let target = axis_origin + dir_world * target_s;
        let base = node_world_position(solved_model, node_idx);
        overrides.set_offset(node_idx, target - base);
    }
}

fn spawn_axis_gizmo(
    node_index: usize,
    commands: &mut Commands,
    meshes: &mut ResMut<Assets<Mesh>>,
    materials: &AxisMaterials,
) -> AxisGizmoEntry {
    let root = commands
        .spawn((
            AxisGizmoRoot,
            NodeGizmoMode::None,
            Transform::IDENTITY,
            GlobalTransform::IDENTITY,
            Visibility::Visible,
            InheritedVisibility::VISIBLE,
        ))
        .id();

    let center_size = AXIS_THICKNESS;
    let axis_length = AXIS_TOTAL_LENGTH - center_size;
    let center_mesh = meshes.add(Cuboid::new(center_size, center_size, center_size));

    let mut translation_children = Vec::new();
    let center_entity = commands
        .spawn((
            Mesh3d(center_mesh),
            MeshMaterial3d(materials.center.clone()),
            Transform::IDENTITY,
            Visibility::Hidden,
            InheritedVisibility::VISIBLE,
            ChildOf(root),
        ))
        .id();
    translation_children.push(center_entity);

    for axis in [GizmoAxis::X, GizmoAxis::Y, GizmoAxis::Z] {
        let (dims, pos, base, highlight) = match axis {
            GizmoAxis::X => (
                Vec3::new(axis_length, AXIS_THICKNESS, AXIS_THICKNESS),
                Vec3::new(center_size * 0.5 + axis_length * 0.5, 0.0, 0.0),
                materials.x_base.clone(),
                materials.x_highlight.clone(),
            ),
            GizmoAxis::Y => (
                Vec3::new(AXIS_THICKNESS, axis_length, AXIS_THICKNESS),
                Vec3::new(0.0, center_size * 0.5 + axis_length * 0.5, 0.0),
                materials.y_base.clone(),
                materials.y_highlight.clone(),
            ),
            GizmoAxis::Z => (
                Vec3::new(AXIS_THICKNESS, AXIS_THICKNESS, axis_length),
                Vec3::new(0.0, 0.0, center_size * 0.5 + axis_length * 0.5),
                materials.z_base.clone(),
                materials.z_highlight.clone(),
            ),
        };
        let mesh = meshes.add(Cuboid::new(dims.x, dims.y, dims.z));
        let arm_entity = commands
            .spawn((
                Mesh3d(mesh),
                MeshMaterial3d(base.clone()),
                Transform::from_translation(pos),
                Visibility::Hidden,
                InheritedVisibility::VISIBLE,
                ChildOf(root),
                AxisGizmoArm { node_index, axis },
                AxisArmMaterials {
                    base: base.clone(),
                    highlight: highlight.clone(),
                },
            ))
            .id();
        translation_children.push(arm_entity);
    }

    AxisGizmoEntry {
        root,
        translation_children,
        arcball_children: Vec::new(),
        initialized: false,
    }
}

fn axis_direction(axis: GizmoAxis) -> Vec3 {
    match axis {
        GizmoAxis::X => Vec3::X,
        GizmoAxis::Y => Vec3::Y,
        GizmoAxis::Z => Vec3::Z,
    }
}

fn axis_segment_from_transform(tf: &Transform, axis: GizmoAxis) -> (Vec3, Vec3) {
    let dir = tf.rotation * axis_direction(axis);
    let scale = tf.scale.x;
    let start_offset = (AXIS_THICKNESS * 0.5) * scale;
    let axis_length = (AXIS_TOTAL_LENGTH - AXIS_THICKNESS) * scale;
    let start = tf.translation + dir * start_offset;
    let end = tf.translation + dir * (start_offset + axis_length);
    (start, end)
}

fn dist_point_to_segment(p: Vec2, a: Vec2, b: Vec2) -> f32 {
    let ab = b - a;
    let ab_len_sq = ab.length_squared().max(1e-6);
    let t = (p - a).dot(ab) / ab_len_sq;
    let t_clamped = t.clamp(0.0, 1.0);
    (p - (a + ab * t_clamped)).length()
}

fn closest_on_axis_to_ray(
    axis_origin: Vec3,
    axis_dir: Vec3,
    ray_origin: Vec3,
    ray_dir: Vec3,
) -> Option<(Vec3, f32)> {
    let u = ray_dir.normalize_or_zero();
    let v = axis_dir.normalize_or_zero();
    let w0 = ray_origin - axis_origin;
    let a = u.dot(u);
    let b = u.dot(v);
    let c = v.dot(v);
    let d = u.dot(w0);
    let e = v.dot(w0);
    let denom = a * c - b * b;
    if denom.abs() < 1e-6 {
        return None;
    }
    let t = (a * e - b * d) / denom;
    Some((axis_origin + v * t, t))
}

fn node_world_position(solved_model: &SolvedModel, idx: usize) -> Vec3 {
    solved_model
        .nodes
        .get(idx)
        .map(|node| {
            Vec3::new(
                node.position.translation.x.value() as f32,
                node.position.translation.y.value() as f32,
                node.position.translation.z.value() as f32,
            )
        })
        .unwrap_or(Vec3::ZERO)
}

fn apply_gizmo_adjustment_to_program(
    node_idx: usize,
    axis: GizmoAxis,
    state: &mut SceneState,
    overrides: &mut NodeOverrides,
    display_model: &DisplaySolvedModel,
) {
    let Some(ref solved_model) = display_model.model else {
        return;
    };

    if node_idx >= solved_model.nodes.len() {
        return;
    }

    let offset = overrides.offset(node_idx);
    if offset.length_squared() < 1e-8 {
        return;
    }

    let solved_node = &solved_model.nodes[node_idx];
    let rot = &solved_node.position.rotation;
    let node_rotation = Quat::from_xyzw(
        rot.x.value() as f32,
        rot.y.value() as f32,
        rot.z.value() as f32,
        rot.w.value() as f32,
    );

    let axis_world = match axis {
        GizmoAxis::X => (node_rotation * Vec3::X).normalize_or_zero(),
        GizmoAxis::Y => (node_rotation * Vec3::Y).normalize_or_zero(),
        GizmoAxis::Z => (node_rotation * Vec3::Z).normalize_or_zero(),
    };

    if axis_world.length_squared() < f32::EPSILON {
        return;
    }

    let delta = offset.dot(axis_world);
    if delta.abs() < 1e-5 {
        overrides.set_offset(node_idx, Vec3::ZERO);
        return;
    }

    if let Some((program_index, alignment_sign)) =
        find_matching_translation_op(axis_world, state, solved_node)
    {
        if let Some(Operation::OneDofTransOp(_, _, _, value)) =
            state.program.operations.get_mut(program_index)
        {
            let current = value.0.unwrap_or(0.0);
            *value = (
                Some(current + (delta as f64) * alignment_sign as f64),
                value.1.clone(),
            );
        }
    } else {
        insert_translation_op_for_node(node_idx, axis_world, delta, state, node_rotation);
    }

    overrides.set_offset(node_idx, Vec3::ZERO);
    state.needs_solve = true;
}

fn find_matching_translation_op(
    axis_world: Vec3,
    state: &SceneState,
    solved_node: &pointer_mk14::gradient_solver_2::SolvedNode,
) -> Option<(usize, f32)> {
    let target_dir = axis_world.normalize_or_zero();
    if target_dir.length_squared() < f32::EPSILON {
        return None;
    }

    let local_rotation = solved_node_world_rotation(solved_node);
    let candidates =
        gather_node_translation_ops(&state.program, solved_node.id.index(), local_rotation);
    let mut best: Option<(usize, f32, f32)> = None;
    for (program_idx, axis) in candidates {
        let dir_norm = axis.normalize_or_zero();
        if dir_norm.length_squared() < f32::EPSILON {
            continue;
        }
        let alignment = dir_norm.dot(target_dir);
        let score = alignment.abs();
        match best {
            Some((_, _, best_score)) if score <= best_score => {}
            _ => {
                best = Some((program_idx, alignment.signum(), score));
            }
        }
    }

    best.and_then(|(idx, sign, score)| if score > 0.2 { Some((idx, sign)) } else { None })
}

fn insert_translation_op_for_node(
    node_idx: usize,
    axis_world: Vec3,
    delta: f32,
    state: &mut SceneState,
    node_world_rotation: Quat,
) {
    let mut dir = node_world_rotation.inverse() * axis_world;
    dir = dir.normalize_or_zero();
    if dir.length_squared() <= f32::EPSILON {
        dir = Vec3::X;
    }

    let axis_components = (dir.x as f64, dir.y as f64, dir.z as f64);
    let base_translation = Operation::OneDofTransOp(
        axis_components.0,
        axis_components.1,
        axis_components.2,
        (Some(delta as f64), RuntimeStatus::Set),
    );
    let dof_translation = Operation::OneDofTransOp(
        axis_components.0,
        axis_components.1,
        axis_components.2,
        (None, RuntimeStatus::Set),
    );

    let tie = Operation::Tie(None, Some(NodeId::from(node_idx)));

    state.program.operations.push(base_translation);
    state.program.operations.push(tie.clone());
    state.program.operations.push(dof_translation);
    state.program.operations.push(tie);
    state
        .program
        .operations
        .push(Operation::Collapse(None, None));
}

#[derive(Clone, Copy)]
enum SimStackEntry {
    SolveOp(usize),
    Node(usize),
}

fn gather_node_translation_ops(
    program: &Program,
    target_node: usize,
    node_world_rotation: Quat,
) -> Vec<(usize, Vec3)> {
    let mut stack: Vec<SimStackEntry> = Vec::new();
    let mut next_node_id = 1usize;
    let mut dof_counter = 0usize;
    let mut op_program_index: Vec<usize> = Vec::new();
    let mut op_axes: Vec<Option<Vec3>> = Vec::new();
    let mut node_to_ops: HashMap<usize, Vec<usize>> = HashMap::new();

    let push_op = |stack: &mut Vec<SimStackEntry>,
                   op_program_index: &mut Vec<usize>,
                   op_axes: &mut Vec<Option<Vec3>>,
                   dof_counter: &mut usize,
                   idx: usize,
                   axis: Option<Vec3>| {
        op_program_index.push(idx);
        op_axes.push(axis.map(|a| a.normalize_or_zero()));
        stack.push(SimStackEntry::SolveOp(*dof_counter));
        *dof_counter += 1;
    };

    let ensure_node_exists = |node_id: usize, next_node_id: &mut usize| {
        if node_id >= *next_node_id {
            *next_node_id = node_id + 1;
        }
    };

    let record_op_for_node =
        |node_id: usize,
         op_id: usize,
         op_axes: &Vec<Option<Vec3>>,
         node_to_ops: &mut HashMap<usize, Vec<usize>>| {
            if let Some(Some(_axis)) = op_axes.get(op_id) {
                node_to_ops.entry(node_id).or_default().push(op_id);
            }
        };

    let resolve_op_id =
        |stack: &mut Vec<SimStackEntry>, op_opt: &Option<OperationId>| -> Option<usize> {
            if let Some(op_id) = op_opt {
                Some(op_id.index())
            } else {
                match stack.pop()? {
                    SimStackEntry::SolveOp(op_id) => Some(op_id),
                    _ => None,
                }
            }
        };

    let resolve_node_id = |stack: &mut Vec<SimStackEntry>,
                           node_opt: &Option<NodeId>,
                           next_node_id: &mut usize|
     -> Option<usize> {
        if let Some(node_id) = node_opt {
            let idx = node_id.index();
            ensure_node_exists(idx, next_node_id);
            Some(idx)
        } else {
            match stack.pop()? {
                SimStackEntry::Node(idx) => Some(idx),
                _ => None,
            }
        }
    };

    for (idx, op) in program.operations.iter().enumerate() {
        match op {
            Operation::OneDofRotOp(_, _, _, _) => {
                push_op(
                    &mut stack,
                    &mut op_program_index,
                    &mut op_axes,
                    &mut dof_counter,
                    idx,
                    None,
                );
            }
            Operation::TwoDofRotOp(_, _) => {
                push_op(
                    &mut stack,
                    &mut op_program_index,
                    &mut op_axes,
                    &mut dof_counter,
                    idx,
                    None,
                );
            }
            Operation::ThreeDofRotOp(_, _, _) => {
                push_op(
                    &mut stack,
                    &mut op_program_index,
                    &mut op_axes,
                    &mut dof_counter,
                    idx,
                    None,
                );
            }
            Operation::OneDofTransOp(x, y, z, _) => {
                push_op(
                    &mut stack,
                    &mut op_program_index,
                    &mut op_axes,
                    &mut dof_counter,
                    idx,
                    Some(Vec3::new(*x as f32, *y as f32, *z as f32)),
                );
            }
            Operation::TwoDofTransOp(_, _) => {
                push_op(
                    &mut stack,
                    &mut op_program_index,
                    &mut op_axes,
                    &mut dof_counter,
                    idx,
                    None,
                );
            }
            Operation::ThreeDofTransOp(_, _, _) => {
                push_op(
                    &mut stack,
                    &mut op_program_index,
                    &mut op_axes,
                    &mut dof_counter,
                    idx,
                    None,
                );
            }
            Operation::Tie(op_opt, node_opt) => {
                let op_id = match resolve_op_id(&mut stack, op_opt) {
                    Some(id) => id,
                    None => continue,
                };
                let _ = resolve_node_id(&mut stack, node_opt, &mut next_node_id);
                stack.push(SimStackEntry::SolveOp(op_id));
            }
            Operation::Compose(op1_opt, op2_opt) => {
                let op1_id = match resolve_op_id(&mut stack, op1_opt) {
                    Some(id) => id,
                    None => continue,
                };
                let _ = resolve_op_id(&mut stack, op2_opt);
                stack.push(SimStackEntry::SolveOp(op1_id));
            }
            Operation::Collapse(op1_opt, target_opt) => {
                let op1_id = match resolve_op_id(&mut stack, op1_opt) {
                    Some(id) => id,
                    None => continue,
                };

                let node_id = match target_opt {
                    Some(CollapseTarget::Operation(op2_id)) => {
                        let op2_id = op2_id.index();
                        let new_node = next_node_id;
                        next_node_id += 1;
                        record_op_for_node(new_node, op1_id, &op_axes, &mut node_to_ops);
                        record_op_for_node(new_node, op2_id, &op_axes, &mut node_to_ops);
                        new_node
                    }
                    Some(CollapseTarget::Node(node_id)) => {
                        let idx = node_id.index();
                        ensure_node_exists(idx, &mut next_node_id);
                        record_op_for_node(idx, op1_id, &op_axes, &mut node_to_ops);
                        idx
                    }
                    None => match stack.pop() {
                        Some(SimStackEntry::SolveOp(op2_id)) => {
                            let new_node = next_node_id;
                            next_node_id += 1;
                            record_op_for_node(new_node, op1_id, &op_axes, &mut node_to_ops);
                            record_op_for_node(new_node, op2_id, &op_axes, &mut node_to_ops);
                            new_node
                        }
                        Some(SimStackEntry::Node(node_idx)) => {
                            record_op_for_node(node_idx, op1_id, &op_axes, &mut node_to_ops);
                            node_idx
                        }
                        None => continue,
                    },
                };

                stack.push(SimStackEntry::Node(node_id));
            }
        }
    }

    node_to_ops
        .get(&target_node)
        .into_iter()
        .flatten()
        .filter_map(|op_id| {
            let axis = op_axes.get(*op_id)?.as_ref()?;
            let program_idx = *op_program_index.get(*op_id)?;
            Some((program_idx, node_world_rotation * *axis))
        })
        .collect()
}

fn solved_node_world_rotation(solved_node: &pointer_mk14::gradient_solver_2::SolvedNode) -> Quat {
    let rot = &solved_node.position.rotation;
    Quat::from_xyzw(
        rot.x.value() as f32,
        rot.y.value() as f32,
        rot.z.value() as f32,
        rot.w.value() as f32,
    )
}

fn compute_dynamic_gizmo_scale(solved_model: &SolvedModel) -> f32 {
    if solved_model.nodes.is_empty() {
        return DEFAULT_AXIS_SCALE;
    }

    let mut min = Vec3::splat(f32::INFINITY);
    let mut max = Vec3::splat(f32::NEG_INFINITY);
    let mut any_valid = false;

    for node in &solved_model.nodes {
        let pos = Vec3::new(
            node.position.translation.x.value() as f32,
            node.position.translation.y.value() as f32,
            node.position.translation.z.value() as f32,
        );
        if !pos.is_finite() {
            continue;
        }
        min = min.min(pos);
        max = max.max(pos);
        any_valid = true;
    }

    if !any_valid {
        return DEFAULT_AXIS_SCALE;
    }

    let extent = max - min;
    let longest_axis = extent.max_element().abs();
    let diagonal = extent.length();
    let scene_span = diagonal.max(longest_axis);
    if !scene_span.is_finite() || scene_span <= f32::EPSILON {
        return DEFAULT_AXIS_SCALE;
    }

    let target_scale = scene_span * AXIS_SCALE_SCENE_FACTOR;
    target_scale
        .clamp(AXIS_SCALE_MIN, AXIS_SCALE_MAX)
        .max(DEFAULT_AXIS_SCALE * 0.25)
}

fn adjust_scale_for_camera(
    base_scale: f32,
    camera_position: Option<Vec3>,
    node_position: Vec3,
) -> f32 {
    if let Some(camera_pos) = camera_position {
        let distance = camera_pos.distance(node_position).max(0.001);
        let distance_factor = if distance < 1.5 {
            0.12 + distance * 0.08
        } else {
            0.25 + (distance - 1.5) * 0.45
        }
        .clamp(0.12, 6.0);
        (base_scale * distance_factor)
            .clamp(AXIS_SCALE_MIN, AXIS_SCALE_MAX)
            .max(DEFAULT_AXIS_SCALE * 0.1)
    } else {
        base_scale
    }
}

fn determine_node_mode(
    solved_node: &pointer_mk14::gradient_solver_2::SolvedNode,
    solved_model: &SolvedModel,
) -> NodeGizmoMode {
    if solved_node.previous.is_empty() {
        return NodeGizmoMode::Translation;
    }
    let mut has_rotation = false;
    let mut has_translation = false;
    for op_id in &solved_node.previous {
        if let Some(solved_op) = solved_model.operations.get(op_id.index()) {
            match solved_op.op {
                SolveOp::OneDofRotOp(_)
                | SolveOp::TwoDofRotOp(_)
                | SolveOp::ThreeDofRotOp(_) => {
                    has_rotation = true;
                }
                SolveOp::OneDofTransOp(_)
                | SolveOp::TwoDofTransOp(_)
                | SolveOp::ThreeDofTransOp(_) => {
                    has_translation = true;
                }
            }
        }
        if has_rotation {
            break;
        }
    }

    if has_rotation {
        NodeGizmoMode::Rotation
    } else if has_translation {
        NodeGizmoMode::Translation
    } else {
        NodeGizmoMode::None
    }
}

fn set_children_visibility(
    children: &[Entity],
    should_show: bool,
    visibilities: &mut Query<&mut Visibility>,
) {
    for &entity in children {
        if let Ok(mut visibility) = visibilities.get_mut(entity) {
            let desired = if should_show {
                Visibility::Visible
            } else {
                Visibility::Hidden
            };
            if *visibility != desired {
                *visibility = desired;
            }
        }
    }
}

