use bevy::input::mouse::{MouseMotion, MouseWheel};
use bevy::math::Ray3d;
use bevy::pbr::MeshMaterial3d;
use bevy::prelude::*;
use bevy::prelude::{Cuboid, Mesh3d, MessageReader, StandardMaterial};
use bevy::window::{WindowPlugin, WindowResolution};
use bevy_egui::{egui, EguiContexts, EguiPlugin, EguiPrimaryContextPass};
use pointer_mk14::evaluator::{CollapseTarget, Operation, Program};
use pointer_mk14::gradient_solver_2::{NodeId, OperationId, SolvedModel};
use std::collections::HashMap;

#[derive(Resource)]
struct SceneState {
    program: Program,
    solved_model: Option<SolvedModel>,
    selected_operation: Option<usize>,
    needs_solve: bool,
    error_message: Option<String>,
    dragging_operation: Option<usize>, // Track which operation is being dragged
    save_filename: String,             // Filename for save/load
}

const AXIS_TOTAL_LENGTH: f32 = 0.8;
const AXIS_THICKNESS: f32 = 0.08;
const AXIS_SCALE: f32 = 0.4;
const AXIS_HOVER_THRESHOLD: f32 = 16.0;

#[derive(Resource, Default)]
struct NodeOverrides {
    offsets: Vec<Vec3>,
}

impl NodeOverrides {
    fn ensure_len(&mut self, len: usize) {
        if self.offsets.len() < len {
            self.offsets.resize(len, Vec3::ZERO);
        } else if self.offsets.len() > len {
            self.offsets.truncate(len);
        }
    }

    fn offset(&self, idx: usize) -> Vec3 {
        self.offsets.get(idx).copied().unwrap_or(Vec3::ZERO)
    }

    fn set_offset(&mut self, idx: usize, value: Vec3) {
        if idx >= self.offsets.len() {
            self.ensure_len(idx + 1);
        }
        if let Some(slot) = self.offsets.get_mut(idx) {
            *slot = value;
        }
    }
}

#[derive(Component)]
struct AxisGizmoRoot;

#[derive(Component)]
struct AxisGizmoArm {
    node_index: usize,
    axis: GizmoAxis,
}

#[derive(Component, Clone)]
struct AxisArmMaterials {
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
struct AxisMaterialCache {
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
    children: Vec<Entity>,
}

impl AxisGizmoEntry {
    fn despawn(self, commands: &mut Commands) {
        commands.entity(self.root).despawn();
        for child in self.children {
            commands.entity(child).despawn();
        }
    }
}

#[derive(Resource, Default)]
struct AxisGizmoCache {
    entries: Vec<AxisGizmoEntry>,
}

impl AxisGizmoCache {
    fn clear(&mut self, commands: &mut Commands) {
        for entry in self.entries.drain(..) {
            entry.despawn(commands);
        }
    }
}

#[derive(Copy, Clone, Eq, PartialEq, Debug)]
enum GizmoAxis {
    X,
    Y,
    Z,
}

#[derive(Resource, Default)]
struct AxisGizmoHoverState {
    hovered: Option<(usize, GizmoAxis)>,
}

#[derive(Resource, Default)]
struct AxisGizmoDragState {
    dragging: Option<(usize, GizmoAxis)>,
    grab_offset_s: f32,
}

#[derive(Resource, Default)]
struct DisplaySolvedModel {
    model: Option<SolvedModel>,
}

fn main() {
    println!("Building program using operations:");

    // Get the origin node ID for explicit references
    let origin_node_id = NodeId::from(0);

    // Build the program using operations
    let program = Program {
        operations: vec![
            Operation::OneDofTransOp(1.0, 0.0, 0.0, Some(1.0), (false, None)),
            Operation::Tie(None, Some(origin_node_id)),
            Operation::OneDofTransOp(1.0, 0.0, 0.0, None, (false, None)),
            Operation::Tie(None, Some(origin_node_id)),
            Operation::Collapse(None, None),
            Operation::OneDofTransOp(0.0, 1.0, 0.0, Some(1.0), (false, None)),
            Operation::Tie(None, None),
            Operation::TwoDofTransOp(None),
            Operation::Tie(None, Some(NodeId::from(1))),
            Operation::Collapse(None, None),
        ],
    };

    // Start Bevy app
    App::new()
        .insert_resource(SceneState {
            program,
            solved_model: None,
            selected_operation: None,
            needs_solve: true,
            error_message: None,
            dragging_operation: None,
            save_filename: "program.json".to_string(),
        })
        .insert_resource(NodeOverrides::default())
        .insert_resource(AxisGizmoCache::default())
        .insert_resource(AxisMaterialCache::default())
        .insert_resource(AxisGizmoHoverState::default())
        .insert_resource(AxisGizmoDragState::default())
        .insert_resource(DisplaySolvedModel::default())
        .insert_resource(ClearColor(Color::srgb(0.02, 0.02, 0.04)))
        .add_plugins((
            DefaultPlugins.set(WindowPlugin {
                primary_window: Some(Window {
                    title: "Gradient Viewer 2".to_string(),
                    resolution: WindowResolution::new(1280, 720),
                    resizable: true,
                    ..default()
                }),
                ..default()
            }),
            EguiPlugin::default(),
        ))
        .add_systems(Startup, setup_scene)
        .add_systems(
            Update,
            (
                solve_if_needed,
                refresh_display_model,
                update_axis_gizmos,
                axis_gizmo_input,
                axis_highlight_system,
                render_solved_model,
                orbit_camera_controls,
            ),
        )
        .add_systems(EguiPrimaryContextPass, draw_ui)
        .run();
}

#[derive(Component)]
struct OrbitCamera {
    focus: Vec3,
    radius: f32,
    yaw: f32,
    pitch: f32,
}

fn setup_scene(mut commands: Commands) {
    commands.spawn((
        Camera3d::default(),
        Transform::from_translation(Vec3::new(0.0, 0.0, 5.0)).looking_at(Vec3::ZERO, Vec3::Y),
        OrbitCamera {
            focus: Vec3::ZERO,
            radius: 5.0,
            yaw: 0.0,
            pitch: 0.0,
        },
    ));

    commands.spawn((
        DirectionalLight {
            illuminance: 15_000.0,
            shadows_enabled: true,
            ..default()
        },
        Transform::from_translation(Vec3::new(2.0, 4.0, 2.0)).looking_at(Vec3::ZERO, Vec3::Y),
    ));

    commands.insert_resource(AmbientLight {
        color: Color::srgb(1.0, 1.0, 1.0),
        brightness: 1200.0,
        affects_lightmapped_meshes: true,
    });
}

fn solve_if_needed(mut state: ResMut<SceneState>) {
    if state.needs_solve {
        state.needs_solve = false;
        state.error_message = None;

        // Use solve_partial to evaluate and solve the full program
        let full_index = state.program.operations.len();
        match state.program.solve_partial(full_index) {
            Ok((solved_model, _)) => {
                state.solved_model = Some(solved_model);
                println!("  Solver converged!");
            }
            Err(e) => {
                state.error_message = Some(format!("Solver error: {}", e));
                state.solved_model = None;
                println!("  Solver failed: {}", e);
            }
        }
    }
}

fn refresh_display_model(state: Res<SceneState>, mut display: ResMut<DisplaySolvedModel>) {
    if let Some(selected_idx) = state.selected_operation {
        let eval_index = selected_idx + 1;
        display.model = match state.program.solve_partial(eval_index) {
            Ok((partial_solved_model, _)) => Some(partial_solved_model),
            Err(e) => {
                eprintln!("Failed to solve partial model: {}", e);
                None
            }
        };
    } else {
        display.model = state.solved_model.clone();
    }
}

fn update_axis_gizmos(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut cache: ResMut<AxisGizmoCache>,
    mut material_cache: ResMut<AxisMaterialCache>,
    mut overrides: ResMut<NodeOverrides>,
    display_model: Res<DisplaySolvedModel>,
    mut transforms: Query<&mut Transform, With<AxisGizmoRoot>>,
) {
    let Some(ref solved_model) = display_model.model else {
        cache.clear(&mut commands);
        overrides.ensure_len(0);
        return;
    };

    let node_count = solved_model.nodes.len();
    overrides.ensure_len(node_count);

    while cache.entries.len() > node_count {
        if let Some(entry) = cache.entries.pop() {
            entry.despawn(&mut commands);
        }
    }

    let materials_set = material_cache.get_or_create(&mut *materials);
    while cache.entries.len() < node_count {
        let idx = cache.entries.len();
        let entry = spawn_axis_gizmo(idx, &mut commands, &mut meshes, &materials_set);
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

        if let Some(entry) = cache.entries.get(idx) {
            if let Ok(mut tf) = transforms.get_mut(entry.root) {
                tf.translation = translation;
                tf.rotation = rotation;
                tf.scale = Vec3::splat(AXIS_SCALE);
            }
        }
    }
}

fn axis_gizmo_input(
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
            }
            return;
        }
    };

    let ray = match camera.viewport_to_world(cam_transform, cursor) {
        Ok(ray) => ray,
        Err(_) => return,
    };

    if drag.dragging.is_none() {
        hover.hovered =
            compute_axis_hover(&cache, &gizmo_transforms, camera, cam_transform, cursor);
    }

    if buttons.just_pressed(MouseButton::Left) && drag.dragging.is_none() {
        if let Some((node_idx, axis)) = hover.hovered {
            if begin_axis_drag(
                node_idx,
                axis,
                solved_model,
                &cache,
                &gizmo_transforms,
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
                &ray,
                &mut overrides,
                drag.grab_offset_s,
            );
        }
    }
}

fn axis_highlight_system(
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

fn render_solved_model(
    mut gizmos: Gizmos,
    display_model: Res<DisplaySolvedModel>,
    offsets: Res<NodeOverrides>,
) {
    let Some(ref solved_model) = display_model.model else {
        return;
    };

    for (idx, solved_node) in solved_model.nodes.iter().enumerate() {
        let transform = &solved_node.position;
        let mut translation = Vec3::new(
            transform.translation.x.value() as f32,
            transform.translation.y.value() as f32,
            transform.translation.z.value() as f32,
        );
        translation += offsets.offset(idx);

        gizmos.sphere(translation, 0.05, Color::srgb_u8(128, 204, 255));
    }

    for solved_op in &solved_model.operations {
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

        gizmos.line(start_pos, end_pos, Color::srgb_u8(255, 255, 0));
        gizmos.sphere(start_pos, 0.03, Color::srgb_u8(255, 200, 0));
    }
}

fn orbit_camera_controls(
    mut motion_events: MessageReader<MouseMotion>,
    mut scroll_events: MessageReader<MouseWheel>,
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    mut query: Query<(&mut OrbitCamera, &mut Transform)>,
) {
    let mut mouse_delta = Vec2::ZERO;
    for event in motion_events.read() {
        mouse_delta += event.delta;
    }

    let mut scroll_delta = 0.0;
    for event in scroll_events.read() {
        scroll_delta += event.y;
    }

    for (mut orbit, mut transform) in &mut query {
        if mouse_buttons.pressed(MouseButton::Right) && mouse_delta.length_squared() > 0.0 {
            orbit.yaw -= mouse_delta.x * 0.01;
            orbit.pitch -= mouse_delta.y * 0.01;
            orbit.pitch = orbit.pitch.clamp(-1.4, 1.4);
        }

        if scroll_delta.abs() > f32::EPSILON {
            orbit.radius = (orbit.radius - scroll_delta * orbit.radius * 0.1).clamp(0.05, 100.0);
        }

        let rotation = Quat::from_rotation_y(orbit.yaw) * Quat::from_rotation_x(orbit.pitch);
        let offset = rotation * Vec3::new(0.0, 0.0, orbit.radius);
        transform.translation = orbit.focus + offset;
        transform.look_at(orbit.focus, Vec3::Y);
    }
}

fn compute_axis_hover(
    cache: &AxisGizmoCache,
    gizmo_transforms: &Query<&GlobalTransform, With<AxisGizmoRoot>>,
    camera: &Camera,
    cam_transform: &GlobalTransform,
    cursor: Vec2,
) -> Option<(usize, GizmoAxis)> {
    let axes = [GizmoAxis::X, GizmoAxis::Y, GizmoAxis::Z];
    let mut best: Option<(usize, GizmoAxis, f32)> = None;
    for (idx, entry) in cache.entries.iter().enumerate() {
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

fn begin_axis_drag(
    node_idx: usize,
    axis: GizmoAxis,
    solved_model: &SolvedModel,
    cache: &AxisGizmoCache,
    gizmo_transforms: &Query<&GlobalTransform, With<AxisGizmoRoot>>,
    ray: &Ray3d,
    drag: &mut AxisGizmoDragState,
    overrides: &NodeOverrides,
) -> bool {
    let Some(entry) = cache.entries.get(node_idx) else {
        return false;
    };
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
    ray: &Ray3d,
    overrides: &mut NodeOverrides,
    grab_offset_s: f32,
) {
    let Some(entry) = cache.entries.get(node_idx) else {
        return;
    };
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
            Transform::IDENTITY,
            GlobalTransform::IDENTITY,
            Visibility::Visible,
            InheritedVisibility::VISIBLE,
        ))
        .id();

    let center_size = AXIS_THICKNESS;
    let axis_length = AXIS_TOTAL_LENGTH - center_size;
    let center_mesh = meshes.add(Cuboid::new(center_size, center_size, center_size));

    let mut children = Vec::new();
    let center_entity = commands
        .spawn((
            Mesh3d(center_mesh),
            MeshMaterial3d(materials.center.clone()),
            Transform::IDENTITY,
            Visibility::Visible,
            InheritedVisibility::VISIBLE,
            ChildOf(root),
        ))
        .id();
    children.push(center_entity);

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
                Visibility::Visible,
                InheritedVisibility::VISIBLE,
                ChildOf(root),
                AxisGizmoArm { node_index, axis },
                AxisArmMaterials {
                    base: base.clone(),
                    highlight: highlight.clone(),
                },
            ))
            .id();
        children.push(arm_entity);
    }

    AxisGizmoEntry { root, children }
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
        if let Some(Operation::OneDofTransOp(_, _, _, value, _)) =
            state.program.operations.get_mut(program_index)
        {
            let current = value.unwrap_or(0.0);
            *value = Some(current + (delta as f64) * alignment_sign as f64);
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
    if dir.length_squared() < f32::EPSILON {
        dir = Vec3::X;
    }

    state.program.operations.push(Operation::OneDofTransOp(
        dir.x as f64,
        dir.y as f64,
        dir.z as f64,
        Some(delta as f64),
        (false, None),
    ));

    state
        .program
        .operations
        .push(Operation::Tie(None, Some(NodeId::from(node_idx))));

    state.program.operations.push(Operation::Collapse(
        None,
        Some(CollapseTarget::Node(NodeId::from(node_idx))),
    ));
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
            Operation::TwoDofRotOp(_) => {
                push_op(
                    &mut stack,
                    &mut op_program_index,
                    &mut op_axes,
                    &mut dof_counter,
                    idx,
                    None,
                );
            }
            Operation::ThreeDofRotOp(_) => {
                push_op(
                    &mut stack,
                    &mut op_program_index,
                    &mut op_axes,
                    &mut dof_counter,
                    idx,
                    None,
                );
            }
            Operation::OneDofTransOp(x, y, z, _, _) => {
                push_op(
                    &mut stack,
                    &mut op_program_index,
                    &mut op_axes,
                    &mut dof_counter,
                    idx,
                    Some(Vec3::new(*x as f32, *y as f32, *z as f32)),
                );
            }
            Operation::TwoDofTransOp(_) => {
                push_op(
                    &mut stack,
                    &mut op_program_index,
                    &mut op_axes,
                    &mut dof_counter,
                    idx,
                    None,
                );
            }
            Operation::ThreeDofTransOp(_) => {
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

// Helper function to add an operation and handle selection/insertion
fn add_operation(state: &mut SceneState, op: Operation) {
    let insert_pos = if let Some(selected_idx) = state.selected_operation {
        // Insert after the selected operation
        selected_idx + 1
    } else {
        // Insert at the end
        state.program.operations.len()
    };

    state.program.operations.insert(insert_pos, op);
    // Select the newly added operation
    state.selected_operation = Some(insert_pos);
    state.needs_solve = true;
}

// Helper function to format stack items for display
fn format_stack_item(item: &pointer_mk14::gradient_solver_2::StackItem) -> String {
    match item {
        pointer_mk14::gradient_solver_2::StackItem::SolveOp(idx) => format!("SolveOp({})", idx),
        pointer_mk14::gradient_solver_2::StackItem::OperationChain(idx) => {
            format!("Chain({})", idx)
        }
        pointer_mk14::gradient_solver_2::StackItem::Node(idx) => format!("Node({})", idx),
    }
}

fn format_operation_title(op: &Operation) -> String {
    match op {
        Operation::OneDofRotOp(_, _, _, _) => "1-DOF Rotation".to_string(),
        Operation::TwoDofRotOp(_) => "2-DOF Rotation".to_string(),
        Operation::ThreeDofRotOp(_) => "3-DOF Rotation".to_string(),
        Operation::OneDofTransOp(_, _, _, _, _) => "1-DOF Translation".to_string(),
        Operation::TwoDofTransOp(_) => "2-DOF Translation".to_string(),
        Operation::ThreeDofTransOp(_) => "3-DOF Translation".to_string(),
        Operation::Collapse(_, _) => "Collapse".to_string(),
        Operation::Tie(_, _) => "Tie".to_string(),
        Operation::Compose(_, _) => "Compose".to_string(),
    }
}

fn draw_ui(mut contexts: EguiContexts, mut state: ResMut<SceneState>, time: Res<Time>) {
    let Ok(ctx) = contexts.ctx_mut() else {
        return;
    };

    // Calculate FPS
    let fps = if time.delta_secs() > 0.0 {
        1.0 / time.delta_secs()
    } else {
        0.0
    };

    // Left panel: Operations list
    egui::SidePanel::left("operations_list")
        .resizable(true)
        .default_width(250.0)
        .show(ctx, |ui| {
            ui.heading("Operations");

            // FPS display
            ui.horizontal(|ui| {
                ui.label("FPS:");
                ui.label(format!("{:.1}", fps));
            });
            ui.separator();

            // Save/Load section
            ui.horizontal(|ui| {
                ui.text_edit_singleline(&mut state.save_filename);
                if ui.button("💾 Save").clicked() {
                    match state.program.save(&state.save_filename) {
                        Ok(_) => {
                            state.error_message = None;
                            println!("Program saved to {}", state.save_filename);
                        }
                        Err(e) => {
                            state.error_message = Some(format!("Save error: {}", e));
                        }
                    }
                }
                if ui.button("📂 Load").clicked() {
                    match Program::load(&state.save_filename) {
                        Ok(loaded_program) => {
                            state.program = loaded_program;
                            state.selected_operation = None;
                            state.needs_solve = true;
                            state.error_message = None;
                            println!("Program loaded from {}", state.save_filename);
                        }
                        Err(e) => {
                            state.error_message = Some(format!("Load error: {}", e));
                        }
                    }
                }
            });

            ui.separator();

            // Stack preview at the top - evaluate before mutable borrows
            let (stack_result, eval_index) = {
                let selected_idx = state.selected_operation;
                let num_ops = state.program.operations.len();
                let eval_idx = selected_idx.map(|idx| idx + 1).unwrap_or(num_ops);
                (state.program.evaluate(eval_idx, None), eval_idx)
            };

            ui.collapsing("Stack Preview", |ui| match stack_result {
                Ok(output) => {
                    let stack = &output.stack;
                    if stack.is_empty() {
                        ui.label("Stack is empty");
                    } else {
                        let op_idx = eval_index.saturating_sub(1);
                        ui.label(format!(
                            "Stack after operation {} ({} items):",
                            op_idx,
                            stack.len()
                        ));
                        for (idx, item) in stack.iter().rev().enumerate() {
                            ui.label(format!("  [{}] {}", idx, format_stack_item(item)));
                        }
                    }
                }
                Err(e) => {
                    ui.label(egui::RichText::new("Evaluation error:").color(egui::Color32::RED));
                    ui.label(egui::RichText::new(e).color(egui::Color32::RED));
                }
            });
            ui.separator();

            let operations_snapshot = state.program.operations.clone();
            egui::ScrollArea::vertical().show(ui, |ui| {
                let mut selected_idx = None;
                let mut delete_idx = None;
                let mut drop_target = None;
                let pointer_pos = ui.ctx().pointer_latest_pos();

                for (idx, op) in operations_snapshot.iter().enumerate() {
                    let is_selected = state.selected_operation == Some(idx);
                    let label = format!("{}: {}", idx, format_operation_title(op));

                    let row_response = ui
                        .horizontal(|ui| {
                            let drag_handle =
                                ui.add(egui::Label::new("☰").sense(egui::Sense::drag()));
                            if drag_handle.drag_started() {
                                state.dragging_operation = Some(idx);
                            }

                            let label_response = ui.selectable_label(is_selected, label);
                            if label_response.clicked() {
                                selected_idx = Some(idx);
                            }

                            if ui.small_button("✖").clicked() {
                                delete_idx = Some(idx);
                            }

                            label_response
                        })
                        .response;

                    if let Some(dragging_idx) = state.dragging_operation {
                        if dragging_idx != idx {
                            if let Some(pos) = pointer_pos {
                                if row_response.rect.contains(pos) {
                                    drop_target = Some(idx);
                                }
                            }
                        }
                    }

                    if state.dragging_operation == Some(idx) {
                        ui.painter().rect_filled(
                            row_response.rect.expand(2.0),
                            2.0,
                            egui::Color32::from_rgba_unmultiplied(255, 200, 100, 150),
                        );
                    } else if drop_target == Some(idx) {
                        ui.painter().rect_filled(
                            row_response.rect.expand(2.0),
                            2.0,
                            egui::Color32::from_rgba_unmultiplied(100, 150, 255, 80),
                        );
                    }
                }

                // Handle reordering on drag end
                if let Some(dragging_idx) = state.dragging_operation {
                    if ui.ctx().input(|i| i.pointer.primary_released()) {
                        if let Some(target_idx) = drop_target {
                            if dragging_idx != target_idx {
                                let op = state.program.operations.remove(dragging_idx);
                                let insert_pos = if target_idx > dragging_idx {
                                    target_idx.saturating_sub(1)
                                } else {
                                    target_idx
                                };
                                state.program.operations.insert(insert_pos, op);

                                // Update selection
                                if state.selected_operation == Some(dragging_idx) {
                                    state.selected_operation = Some(insert_pos);
                                } else if let Some(sel) = state.selected_operation {
                                    if sel > dragging_idx && sel <= target_idx {
                                        state.selected_operation = Some(sel - 1);
                                    } else if sel >= target_idx && sel < dragging_idx {
                                        state.selected_operation = Some(sel + 1);
                                    }
                                }
                                state.needs_solve = true;
                            }
                        }
                        state.dragging_operation = None;
                    }
                }

                if let Some(idx) = selected_idx {
                    state.selected_operation = Some(idx);
                }

                if let Some(idx) = delete_idx {
                    state.program.operations.remove(idx);
                    if state.selected_operation == Some(idx) {
                        state.selected_operation = None;
                    } else if let Some(sel) = state.selected_operation {
                        if sel > idx {
                            state.selected_operation = Some(sel - 1);
                        }
                    }
                    if state.dragging_operation == Some(idx) {
                        state.dragging_operation = None;
                    } else if let Some(drag) = state.dragging_operation {
                        if drag > idx {
                            state.dragging_operation = Some(drag - 1);
                        }
                    }
                    state.needs_solve = true;
                }
            });
        });

    // Right panel: Properties
    egui::SidePanel::right("properties")
        .resizable(true)
        .default_width(300.0)
        .show(ctx, |ui| {
            ui.heading("Properties");
            ui.separator();

            // Display error message if any
            if let Some(ref error) = state.error_message {
                ui.separator();
                ui.label(egui::RichText::new("Error:").color(egui::Color32::RED));
                ui.label(egui::RichText::new(error).color(egui::Color32::RED));
                ui.separator();
            }

            if let Some(selected_idx) = state.selected_operation {
                if selected_idx < state.program.operations.len() {
                    // Get available IDs by partially evaluating the program
                    let eval_index = selected_idx;// + 1;
                    let output = match state.program.evaluate(eval_index, None) {
                        Ok(o) => o,
                        Err(_) => {
                            // If evaluation fails, skip property editing
                            return;
                        }
                    };
                    let partial_model = &output.model;
                    let available_ops = partial_model.get_operation_ids();
                    let available_nodes = partial_model.get_node_ids();

                    let op = &mut state.program.operations[selected_idx];
                    let mut changed = false;

                    match op {
                        Operation::OneDofRotOp(x, y, z, value) => {
                            ui.label("1-DOF Rotation");
                            changed |= ui.add(egui::Slider::new(x, 0.0..=1.0).text("X")).changed();
                            changed |= ui.add(egui::Slider::new(y, 0.0..=1.0).text("Y")).changed();
                            changed |= ui.add(egui::Slider::new(z, 0.0..=1.0).text("Z")).changed();

                            let is_fixed = value.is_some();
                            let mut new_is_fixed = is_fixed;
                            if ui.checkbox(&mut new_is_fixed, "Fixed Value").changed() {
                                if new_is_fixed {
                                    *value = Some(value.unwrap_or(0.0));
                                } else {
                                    *value = None;
                                }
                                changed = true;
                            }

                            if let Some(v) = value {
                                changed |= ui.add(egui::Slider::new(v, -3.14..=3.14).text("Value")).changed();
                            } else {
                                ui.label("Value: Variable (Free)");
                            }
                        }
                        Operation::TwoDofRotOp(value) => {
                            ui.label("2-DOF Rotation");

                            let is_fixed = value.is_some();
                            let mut new_is_fixed = is_fixed;
                            if ui.checkbox(&mut new_is_fixed, "Fixed Values").changed() {
                                if new_is_fixed {
                                    *value = Some(value.unwrap_or((0.0, 0.0)));
                                } else {
                                    *value = None;
                                }
                                changed = true;
                            }

                            if let Some((v1, v2)) = value {
                                changed |= ui.add(egui::Slider::new(v1, -3.14..=3.14).text("Value 1")).changed();
                                changed |= ui.add(egui::Slider::new(v2, -3.14..=3.14).text("Value 2")).changed();
                            } else {
                                ui.label("Values: Variable (Free)");
                            }
                        }
                        Operation::ThreeDofRotOp(value) => {
                            ui.label("3-DOF Rotation");

                            let is_fixed = value.is_some();
                            let mut new_is_fixed = is_fixed;
                            if ui.checkbox(&mut new_is_fixed, "Fixed Values").changed() {
                                if new_is_fixed {
                                    *value = Some(value.unwrap_or((0.0, 0.0, 0.0)));
                                } else {
                                    *value = None;
                                }
                                changed = true;
                            }

                            if let Some((v1, v2, v3)) = value {
                                changed |= ui.add(egui::Slider::new(v1, -3.14..=3.14).text("Value 1")).changed();
                                changed |= ui.add(egui::Slider::new(v2, -3.14..=3.14).text("Value 2")).changed();
                                changed |= ui.add(egui::Slider::new(v3, -3.14..=3.14).text("Value 3")).changed();
                            } else {
                                ui.label("Values: Variable (Free)");
                            }
                        }
                        Operation::OneDofTransOp(x, y, z, value, runtime_status) => {
                            ui.label("1-DOF Translation");
                            changed |= ui.add(egui::Slider::new(x, 0.0..=1.0).text("X")).changed();
                            changed |= ui.add(egui::Slider::new(y, 0.0..=1.0).text("Y")).changed();
                            changed |= ui.add(egui::Slider::new(z, 0.0..=1.0).text("Z")).changed();

                            let is_fixed = value.is_some();
                            let mut new_is_fixed = is_fixed;
                            if ui.checkbox(&mut new_is_fixed, "Fixed Value").changed() {
                                if new_is_fixed {
                                    *value = Some(value.unwrap_or(0.0));
                                } else {
                                    *value = None;
                                }
                                changed = true;
                            }

                            if let Some(v) = value {
                                changed |= ui.add(egui::Slider::new(v, -10.0..=10.0).text("Value")).changed();
                            } else {
                                ui.label("Value: Variable (Free)");
                            }

                            ui.separator();
                            ui.label("Runtime Status:");

                            // Runtime boolean toggle
                            let mut is_runtime = runtime_status.0;
                            if ui.checkbox(&mut is_runtime, "Runtime Free").changed() {
                                runtime_status.0 = is_runtime;
                                changed = true;
                            }

                            // Tag text field (enabled only when runtime is true)
                            ui.horizontal(|ui| {
                                ui.label("Tag:");
                                let mut tag_text = runtime_status.1.as_ref().map(|s| s.clone()).unwrap_or_default();
                                let response = ui.add_enabled(is_runtime, egui::TextEdit::singleline(&mut tag_text));
                                if is_runtime && response.changed() {
                                    runtime_status.1 = if tag_text.is_empty() { None } else { Some(tag_text) };
                                    changed = true;
                                }
                            });
                        }
                        Operation::TwoDofTransOp(value) => {
                            ui.label("2-DOF Translation");

                            let is_fixed = value.is_some();
                            let mut new_is_fixed = is_fixed;
                            if ui.checkbox(&mut new_is_fixed, "Fixed Values").changed() {
                                if new_is_fixed {
                                    *value = Some(value.unwrap_or((0.0, 0.0)));
                                } else {
                                    *value = None;
                                }
                                changed = true;
                            }

                            if let Some((v1, v2)) = value {
                                changed |= ui.add(egui::Slider::new(v1, -10.0..=10.0).text("Value 1")).changed();
                                changed |= ui.add(egui::Slider::new(v2, -10.0..=10.0).text("Value 2")).changed();
                            } else {
                                ui.label("Values: Variable (Free)");
                            }
                        }
                        Operation::ThreeDofTransOp(value) => {
                            ui.label("3-DOF Translation");

                            let is_fixed = value.is_some();
                            let mut new_is_fixed = is_fixed;
                            if ui.checkbox(&mut new_is_fixed, "Fixed Values").changed() {
                                if new_is_fixed {
                                    *value = Some(value.unwrap_or((0.0, 0.0, 0.0)));
                                } else {
                                    *value = None;
                                }
                                changed = true;
                            }

                            if let Some((v1, v2, v3)) = value {
                                changed |= ui.add(egui::Slider::new(v1, -10.0..=10.0).text("Value 1")).changed();
                                changed |= ui.add(egui::Slider::new(v2, -10.0..=10.0).text("Value 2")).changed();
                                changed |= ui.add(egui::Slider::new(v3, -10.0..=10.0).text("Value 3")).changed();
                            } else {
                                ui.label("Values: Variable (Free)");
                            }
                        }
                        Operation::Collapse(op1_opt, target_opt) => {
                            ui.label("Collapse");
                            ui.label("Combines two operations into a node, or adds an operation to an existing node");

                            // Operation 1 dropdown
                            ui.horizontal(|ui| {
                                ui.label("Operation 1:");
                                let mut selected_idx = op1_opt.map(|o| o.index());

                                egui::ComboBox::from_id_source("collapse_op1")
                                    .selected_text(if let Some(idx) = selected_idx {
                                        format!("Op {}", idx)
                                    } else {
                                        "None".to_string()
                                    })
                                    .show_ui(ui, |ui| {
                                        if ui.selectable_label(selected_idx.is_none(), "None").clicked() {
                                            selected_idx = None;
                                        }
                                        for &op_id in &available_ops {
                                            let op_idx = op_id.index();
                                            if ui.selectable_label(selected_idx == Some(op_idx), format!("Op {}", op_idx)).clicked() {
                                                selected_idx = Some(op_idx);
                                            }
                                        }
                                    });

                                let new_val = selected_idx.map(|idx| OperationId::from(idx));
                                if new_val.map(|o| o.index()) != op1_opt.map(|o| o.index()) {
                                    *op1_opt = new_val;
                                    changed = true;
                                }
                            });

                            // Target dropdown (can be operation or node)
                            ui.horizontal(|ui| {
                                ui.label("Target (Operation or Node):");

                                // Determine current selection state
                                let current_text = match target_opt {
                                    Some(CollapseTarget::Operation(op_id)) => format!("Op {}", op_id.index()),
                                    Some(CollapseTarget::Node(node_id)) => format!("Node {}", node_id.index()),
                                    None => "None (use stack)".to_string(),
                                };

                                let mut is_op_selected = false;
                                let mut selected_op_idx = None;
                                let mut is_node_selected = false;
                                let mut selected_node_idx = None;

                                if let Some(CollapseTarget::Operation(op_id)) = target_opt {
                                    is_op_selected = true;
                                    selected_op_idx = Some(op_id.index());
                                } else if let Some(CollapseTarget::Node(node_id)) = target_opt {
                                    is_node_selected = true;
                                    selected_node_idx = Some(node_id.index());
                                }

                                egui::ComboBox::from_id_source("collapse_target")
                                    .selected_text(current_text)
                                    .show_ui(ui, |ui| {
                                        if ui.selectable_label(target_opt.is_none(), "None (use stack)").clicked() {
                                            *target_opt = None;
                                            changed = true;
                                        }

                                        ui.separator();
                                        ui.label("Operations:");
                                        for &op_id in &available_ops {
                                            let op_idx = op_id.index();
                                            let is_selected = is_op_selected && selected_op_idx == Some(op_idx);
                                            if ui.selectable_label(is_selected, format!("Op {}", op_idx)).clicked() {
                                                *target_opt = Some(CollapseTarget::Operation(op_id));
                                                changed = true;
                                            }
                                        }

                                        ui.separator();
                                        ui.label("Nodes:");
                                        for &node_id in &available_nodes {
                                            let node_idx = node_id.index();
                                            let is_selected = is_node_selected && selected_node_idx == Some(node_idx);
                                            if ui.selectable_label(is_selected, format!("Node {}", node_idx)).clicked() {
                                                *target_opt = Some(CollapseTarget::Node(node_id));
                                                changed = true;
                                            }
                                        }
                                    });
                            });
                        }
                        Operation::Tie(op_id_opt, node_id_opt) => {
                            ui.label("Tie");
                            ui.label("Ties an operation to a node");

                            // Operation ID dropdown
                            ui.horizontal(|ui| {
                                ui.label("Operation:");
                                let mut selected_idx = op_id_opt.map(|o| o.index());

                                egui::ComboBox::from_id_source("tie_operation")
                                    .selected_text(if let Some(idx) = selected_idx {
                                        format!("Op {}", idx)
                                    } else {
                                        "None".to_string()
                                    })
                                    .show_ui(ui, |ui| {
                                        if ui.selectable_label(selected_idx.is_none(), "None").clicked() {
                                            selected_idx = None;
                                        }
                                        for &op_id in &available_ops {
                                            let op_idx = op_id.index();
                                            if ui.selectable_label(selected_idx == Some(op_idx), format!("Op {}", op_idx)).clicked() {
                                                selected_idx = Some(op_idx);
                                            }
                                        }
                                    });

                                let new_val = selected_idx.map(|idx| OperationId::from(idx));
                                if new_val.map(|o| o.index()) != op_id_opt.map(|o| o.index()) {
                                    *op_id_opt = new_val;
                                    changed = true;
                                }
                            });

                            // Node ID dropdown
                            ui.horizontal(|ui| {
                                ui.label("Node:");
                                let mut selected_idx = node_id_opt.map(|n| n.index());

                                egui::ComboBox::from_id_source("tie_node")
                                    .selected_text(if let Some(idx) = selected_idx {
                                        format!("Node {}", idx)
                                    } else {
                                        "None".to_string()
                                    })
                                    .show_ui(ui, |ui| {
                                        if ui.selectable_label(selected_idx.is_none(), "None").clicked() {
                                            selected_idx = None;
                                        }
                                        for &node_id in &available_nodes {
                                            let node_idx = node_id.index();
                                            if ui.selectable_label(selected_idx == Some(node_idx), format!("Node {}", node_idx)).clicked() {
                                                selected_idx = Some(node_idx);
                                            }
                                        }
                                    });

                                let new_val = selected_idx.map(|idx| NodeId::from(idx));
                                if new_val.map(|n| n.index()) != node_id_opt.map(|n| n.index()) {
                                    *node_id_opt = new_val;
                                    changed = true;
                                }
                            });
                        }
                        Operation::Compose(op1_id_opt, op2_id_opt) => {
                            ui.label("Compose");
                            ui.label("Composes two operations together");

                            // Operation 1 dropdown
                            ui.horizontal(|ui| {
                                ui.label("Operation 1:");
                                let mut selected_idx = op1_id_opt.map(|o| o.index());

                                egui::ComboBox::from_id_source("compose_op1")
                                    .selected_text(if let Some(idx) = selected_idx {
                                        format!("Op {}", idx)
                                    } else {
                                        "None".to_string()
                                    })
                                    .show_ui(ui, |ui| {
                                        if ui.selectable_label(selected_idx.is_none(), "None").clicked() {
                                            selected_idx = None;
                                        }
                                        for &op_id in &available_ops {
                                            let op_idx = op_id.index();
                                            if ui.selectable_label(selected_idx == Some(op_idx), format!("Op {}", op_idx)).clicked() {
                                                selected_idx = Some(op_idx);
                                            }
                                        }
                                    });

                                let new_val = selected_idx.map(|idx| OperationId::from(idx));
                                if new_val.map(|o| o.index()) != op1_id_opt.map(|o| o.index()) {
                                    *op1_id_opt = new_val;
                                    changed = true;
                                }
                            });

                            // Operation 2 dropdown
                            ui.horizontal(|ui| {
                                ui.label("Operation 2:");
                                let mut selected_idx = op2_id_opt.map(|o| o.index());

                                egui::ComboBox::from_id_source("compose_op2")
                                    .selected_text(if let Some(idx) = selected_idx {
                                        format!("Op {}", idx)
                                    } else {
                                        "None".to_string()
                                    })
                                    .show_ui(ui, |ui| {
                                        if ui.selectable_label(selected_idx.is_none(), "None").clicked() {
                                            selected_idx = None;
                                        }
                                        for &op_id in &available_ops {
                                            let op_idx = op_id.index();
                                            if ui.selectable_label(selected_idx == Some(op_idx), format!("Op {}", op_idx)).clicked() {
                                                selected_idx = Some(op_idx);
                                            }
                                        }
                                    });

                                let new_val = selected_idx.map(|idx| OperationId::from(idx));
                                if new_val.map(|o| o.index()) != op2_id_opt.map(|o| o.index()) {
                                    *op2_id_opt = new_val;
                                    changed = true;
                                }
                            });
                        }
                    }

                    if changed {
                        state.needs_solve = true;
                    }

                    ui.separator();
                    if ui.button("Delete").clicked() {
                        state.program.operations.remove(selected_idx);
                        state.selected_operation = None;
                        state.needs_solve = true;
                    }
                }
            } else {
                ui.label("No operation selected");
            }
        });

    // Bottom panel: Operation buttons
    egui::TopBottomPanel::bottom("operation_buttons")
        .resizable(true)
        .default_height(100.0)
        .show(ctx, |ui| {
            ui.heading("Add Operations");
            ui.horizontal(|ui| {
                ui.group(|ui| {
                    ui.label("Rotations:");
                    if ui.button("1-DOF Rot").clicked() {
                        add_operation(&mut state, Operation::OneDofRotOp(1.0, 0.0, 0.0, Some(0.0)));
                    }
                    if ui.button("2-DOF Rot").clicked() {
                        add_operation(&mut state, Operation::TwoDofRotOp(Some((0.0, 0.0))));
                    }
                    if ui.button("3-DOF Rot").clicked() {
                        add_operation(&mut state, Operation::ThreeDofRotOp(Some((0.0, 0.0, 0.0))));
                    }
                });

                ui.group(|ui| {
                    ui.label("Translations:");
                    if ui.button("1-DOF Trans").clicked() {
                        add_operation(
                            &mut state,
                            Operation::OneDofTransOp(1.0, 0.0, 0.0, Some(0.0), (false, None)),
                        );
                    }
                    if ui.button("2-DOF Trans").clicked() {
                        add_operation(&mut state, Operation::TwoDofTransOp(Some((0.0, 0.0))));
                    }
                    if ui.button("3-DOF Trans").clicked() {
                        add_operation(
                            &mut state,
                            Operation::ThreeDofTransOp(Some((0.0, 0.0, 0.0))),
                        );
                    }
                });

                ui.group(|ui| {
                    ui.label("Control:");
                    if ui.button("Tie").clicked() {
                        add_operation(&mut state, Operation::Tie(None, None));
                    }
                    if ui.button("Compose").clicked() {
                        add_operation(&mut state, Operation::Compose(None, None));
                    }
                    if ui.button("Collapse").clicked() {
                        add_operation(&mut state, Operation::Collapse(None, None));
                    }
                });
            });
        });
}
