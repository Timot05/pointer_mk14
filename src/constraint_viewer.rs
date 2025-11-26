use bevy::input::mouse::{MouseMotion, MouseWheel};
use bevy::light::{NotShadowCaster, NotShadowReceiver};
use bevy::math::primitives::{Cuboid, Sphere};
use bevy::prelude::*;
use bevy::prelude::{AlphaMode, MessageReader};
use bevy::window::{WindowPlugin, WindowResolution};
use bevy_egui::{egui, EguiContexts, EguiPlugin, EguiPrimaryContextPass, PrimaryEguiContext};
use bevy_picking::prelude::{Click, Drag, MeshPickingPlugin, Out, Over, Pickable, Pointer};
use pointer_mk14::constraint::{five_bar_position_tags, solve_five_bar, PointerConfig, Model, build_five_bar_linkage};
use pointer_mk14::rigid_transform::RigidTransform;

const POINTER_AXIS_SCALE: f32 = 1.25;

fn main() {
    let scene_state = ConstraintSceneState::new();
    App::new()
        .insert_resource(scene_state)
        .insert_resource(ClearColor(Color::srgb(0.02, 0.02, 0.04)))
        .add_plugins((
            DefaultPlugins.set(WindowPlugin {
                primary_window: Some(Window {
                    title: "Constraint Gizmo Viewer".to_string(),
                    resolution: WindowResolution::new(1280, 720),
                    resizable: true,
                    ..default()
                }),
                ..default()
            }),
            MeshPickingPlugin,
            EguiPlugin::default(),
        ))
        .add_systems(Startup, setup_scene)
        .add_systems(
            Update,
            (
                orbit_camera_controls,
                handle_selection_clicks,
                handle_pointer_drag,
                update_hover_highlights,
                sync_point_transforms,
                sync_pointer_gizmo,
                draw_position_axes.after(update_hover_highlights),
            ),
        )
        .add_systems(EguiPrimaryContextPass, draw_ui)
        .run();
}

#[derive(Resource)]
struct ConstraintSceneState {
    model: Model,
    camera_offset: Vec3,
    selected_position: Option<usize>,
    selected_constraint: Option<usize>,
    centroid: Vec3,
}

impl ConstraintSceneState {
    fn new() -> Self {
        let model = build_five_bar_linkage();
        Self {
            model,
            camera_offset: Vec3::new(0.0, 0.0, 5.0),
            selected_position: None,
            selected_constraint: None,
            centroid: Vec3::ZERO,
        }
    }

    fn define_selected_position(&mut self, index: usize) {
        self.selected_position = Some(index);
    }

    fn define_selected_constraint(&mut self, index: usize) {
        self.selected_constraint = Some(index);
    }

    fn resolve(&mut self) {
        self.model.solve();
    }
}

impl PointData {
    fn new(position: Vec3, is_origin: bool) -> Self {
        Self {
            position,
            is_origin,
            hovered_point: false,
            axis_hover: [false; 3],
        }
    }
}

impl PointerState {
    fn new(target_position: usize, translation: Vec3) -> Self {
        Self {
            target_position,
            translation,
            hovered_center: false,
            axis_hover: [false; 3],
        }
    }
}

#[derive(Component)]
struct PointVisualizer {
    index: usize,
}

#[derive(Component)]
struct PointAxis {
    point_index: usize,
    axis: AxisKind,
}

#[derive(Component)]
struct PointerCenter;

#[derive(Component)]
struct PointerAxis {
    axis: AxisKind,
    length: f32,
}

#[derive(Component)]
struct OrbitCamera {
    focus: Vec3,
    radius: f32,
    yaw: f32,
    pitch: f32,
}

#[derive(Copy, Clone)]
enum AxisKind {
    X = 0,
    Y = 1,
    Z = 2,
}

impl AxisKind {
    fn index(self) -> usize {
        match self {
            AxisKind::X => 0,
            AxisKind::Y => 1,
            AxisKind::Z => 2,
        }
    }

    fn direction(self) -> Vec3 {
        match self {
            AxisKind::X => Vec3::X,
            AxisKind::Y => Vec3::Y,
            AxisKind::Z => Vec3::Z,
        }
    }

    fn cuboid_size(self, axis_length: f32, thickness: f32) -> Vec3 {
        match self {
            AxisKind::X => Vec3::new(axis_length, thickness, thickness),
            AxisKind::Y => Vec3::new(thickness, axis_length, thickness),
            AxisKind::Z => Vec3::new(thickness, thickness, axis_length),
        }
    }

    fn label(self) -> &'static str {
        match self {
            AxisKind::X => "X",
            AxisKind::Y => "Y",
            AxisKind::Z => "Z",
        }
    }
}

fn translation_vec3(transform: &RigidTransform) -> Vec3 {
    let trans = &transform.translation;
    Vec3::new(
        trans.x.value() as f32,
        trans.y.value() as f32,
        trans.z.value() as f32,
    )
}

fn setup_scene(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    state: Res<ConstraintSceneState>,
) {
    let focus = state.centroid;
    let camera_offset = state.camera_offset;
    let radius = camera_offset.length().max(0.1);
    let yaw = camera_offset.x.atan2(camera_offset.z);
    let pitch = (camera_offset.y / radius).asin();

    commands.spawn((
        Camera3d::default(),
        Transform::from_translation(focus + camera_offset).looking_at(focus, Vec3::Y),
        PrimaryEguiContext,
        OrbitCamera {
            focus,
            radius,
            yaw,
            pitch,
        },
    ));

    commands.spawn((
        DirectionalLight {
            illuminance: 15_000.0,
            shadows_enabled: true,
            ..default()
        },
        Transform::from_translation(focus + Vec3::new(2.0, 4.0, 2.0)).looking_at(focus, Vec3::Y),
    ));

    commands.insert_resource(AmbientLight {
        color: Color::srgb(1.0, 1.0, 1.0),
        brightness: 1200.0,
        affects_lightmapped_meshes: true,
    });

    let axis_length = state.centroid.length().max(0.1);
    let axis_thickness = (axis_length * 0.18).max(0.005);

    for (index, point) in state.model.positions.iter().enumerate() {
        let radius = (axis_length * 0.4).max(0.01);
        let mesh = meshes.add(Mesh::from(Sphere::new(radius)));
        let base_color = Color::srgb(0.5, 0.8, 1.0).with_alpha(0.18);
        let material = materials.add(StandardMaterial {
            base_color,
            unlit: true,
            alpha_mode: AlphaMode::Blend,
            ..default()
        });

        commands.spawn((
            Mesh3d(mesh),
            MeshMaterial3d(material),
            Transform::from_translation(translation_vec3(&point.transform)),
            NotShadowCaster,
            NotShadowReceiver,
            PointVisualizer { index },
            Pickable::default(),
        ));

        for axis in [AxisKind::X, AxisKind::Y, AxisKind::Z] {
            let mesh_handle = meshes.add(Mesh::from(Cuboid::from_size(
                axis.cuboid_size(axis_length, axis_thickness),
            )));
            let material_handle = materials.add(StandardMaterial {
                base_color: axis_material_color(axis, false).with_alpha(0.35),
                unlit: true,
                alpha_mode: AlphaMode::Blend,
                ..default()
            });
            let offset = axis.direction() * (axis_length * 0.5);
            commands.spawn((
                Mesh3d(mesh_handle),
                MeshMaterial3d(material_handle),
                Transform::from_translation(translation_vec3(&point.transform) + offset),
                NotShadowCaster,
                NotShadowReceiver,
                PointAxis {
                    point_index: index,
                    axis,
                },
                Pickable::default(),
            ));
        }
    }

    // Pointer gizmo (initially hidden)
    let pointer_radius = (axis_length * 0.5).max(0.015);
    let pointer_mesh = meshes.add(Mesh::from(Sphere::new(pointer_radius)));
    let pointer_material = materials.add(StandardMaterial {
        base_color: Color::srgb(1.0, 0.3, 0.3).with_alpha(0.3),
        unlit: true,
        alpha_mode: AlphaMode::Blend,
        ..default()
    });
    commands.spawn((
        Mesh3d(pointer_mesh),
        MeshMaterial3d(pointer_material),
        Transform::from_translation(Vec3::ZERO),
        Visibility::Hidden,
        NotShadowCaster,
        NotShadowReceiver,
        PointerCenter,
        Pickable::default(),
    ));

    let pointer_length = axis_length * POINTER_AXIS_SCALE;
    let pointer_thickness = (axis_thickness * 0.8).max(0.004);
    for axis in [AxisKind::X, AxisKind::Y, AxisKind::Z] {
        let mesh_handle = meshes.add(Mesh::from(Cuboid::from_size(
            axis.cuboid_size(pointer_length, pointer_thickness),
        )));
        let material_handle = materials.add(StandardMaterial {
            base_color: axis_material_color(axis, false).with_alpha(0.45),
            unlit: true,
            alpha_mode: AlphaMode::Blend,
            ..default()
        });
        commands.spawn((
            Mesh3d(mesh_handle),
            MeshMaterial3d(material_handle),
            Transform::from_translation(Vec3::ZERO),
            Visibility::Hidden,
            NotShadowCaster,
            NotShadowReceiver,
            PointerAxis {
                axis,
                length: pointer_length,
            },
            Pickable::default(),
        ));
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

fn handle_selection_clicks(
    mut click_events: MessageReader<Pointer<Click>>,
    mut state: ResMut<ConstraintSceneState>,
    point_visuals: Query<&PointVisualizer>,
) {
    let mut updated = false;
    for event in click_events.read() {
        if let Ok(marker) = point_visuals.get(event.entity) {
            state.define_selected_position(marker.index);
            updated = true;
        }
    }

    if updated {
        state.resolve();
    }
}

fn handle_pointer_drag(
    mut drag_events: MessageReader<Pointer<Drag>>,
    mut state: ResMut<ConstraintSceneState>,
    pointer_axes: Query<&PointerAxis>,
    pointer_center: Query<Entity, With<PointerCenter>>,
    camera_query: Query<&GlobalTransform, With<Camera3d>>,
    windows: Query<&Window>,
) {
    if state.pointer.is_none() {
        return;
    }
    let Some(camera_transform) = camera_query.iter().next() else {
        return;
    };
    let Some(window) = windows.iter().next() else {
        return;
    };
    let rotation = camera_transform.compute_transform().rotation;
    let camera_pos = camera_transform.compute_transform().translation;
    let right = rotation * Vec3::X;
    let up = rotation * Vec3::Y;
    let pointer_center_entity = pointer_center.iter().next();

    for event in drag_events.read() {
        if let Some(center_entity) = pointer_center_entity {
            if event.entity == center_entity {
                let translation = if let Some(pointer) = state.pointer.as_mut() {
                    let plane_normal = (camera_pos - pointer.translation).normalize_or_zero();
                    if plane_normal.length_squared() < 1e-6 {
                        continue;
                    }
                    let plane_right =
                        (right - plane_normal * plane_normal.dot(right)).normalize_or_zero();
                    let plane_up =
                        (up - plane_normal * plane_normal.dot(up)).normalize_or_zero();
                    if plane_right.length_squared() < 1e-6
                        || plane_up.length_squared() < 1e-6
                    {
                        continue;
                    }
                    let depth = (pointer.translation - camera_pos)
                        .dot(rotation * Vec3::Z)
                        .abs()
                        .max(0.01);
                    let scale = depth * 2.0;
                    let delta = Vec2::new(
                        event.event.delta.x / window.width(),
                        event.event.delta.y / window.height(),
                    );
                    let move_vec =
                        plane_right * delta.x * scale - plane_up * delta.y * scale;
                    pointer.translation += move_vec;
                    pointer.translation
                } else {
                    continue;
                };
                state.resolve();
                println!(
                    "Dragging pointer center | pointer at {:.3}, {:.3}, {:.3}",
                    translation.x, translation.y, translation.z
                );
                continue;
            }
        }
        if let Ok(axis_marker) = pointer_axes.get(event.entity) {
            let translation = if let Some(pointer) = state.pointer.as_mut() {
                let axis_dir = axis_marker.axis.direction();
                let depth = (pointer.translation - camera_pos)
                    .dot(rotation * Vec3::Z)
                    .abs()
                    .max(0.01);
                let scale = depth * 2.0;
                let delta = Vec2::new(
                    event.event.delta.x / window.width(),
                    event.event.delta.y / window.height(),
                );
                let screen_delta =
                    right * delta.x * scale - up * delta.y * scale;
                let move_amount = screen_delta.dot(axis_dir);
                pointer.translation += axis_dir * move_amount;
                pointer.translation
            } else {
                continue;
            };
            state.resolve();
            println!(
                "Dragging pointer axis {} | pointer at {:.3}, {:.3}, {:.3}",
                axis_marker.axis.label(),
                translation.x,
                translation.y,
                translation.z
            );
        }
    }
}

fn update_hover_highlights(
    mut over_events: MessageReader<Pointer<Over>>,
    mut out_events: MessageReader<Pointer<Out>>,
    mut state: ResMut<ConstraintSceneState>,
    point_visuals: Query<&PointVisualizer>,
    point_axes: Query<&PointAxis>,
    pointer_center: Query<Entity, With<PointerCenter>>,
    pointer_axes: Query<&PointerAxis>,
) {
    let pointer_center_entity = pointer_center.iter().next();

    for event in over_events.read() {
        if let Ok(marker) = point_visuals.get(event.entity) {
            if let Some(point) = state.points.get_mut(marker.index) {
                point.hovered_point = true;
            }
            continue;
        }
        if let Ok(axis_marker) = point_axes.get(event.entity) {
            if let Some(point) = state.points.get_mut(axis_marker.point_index) {
                point.axis_hover[axis_marker.axis.index()] = true;
            }
            continue;
        }
        if let Some(center_entity) = pointer_center_entity {
            if event.entity == center_entity {
                if let Some(pointer) = state.pointer.as_mut() {
                    pointer.hovered_center = true;
                }
                continue;
            }
        }
        if let Ok(axis_marker) = pointer_axes.get(event.entity) {
            if let Some(pointer) = state.pointer.as_mut() {
                pointer.axis_hover[axis_marker.axis.index()] = true;
            }
        }
    }

    for event in out_events.read() {
        if let Ok(marker) = point_visuals.get(event.entity) {
            if let Some(point) = state.points.get_mut(marker.index) {
                point.hovered_point = false;
            }
            continue;
        }
        if let Ok(axis_marker) = point_axes.get(event.entity) {
            if let Some(point) = state.points.get_mut(axis_marker.point_index) {
                point.axis_hover[axis_marker.axis.index()] = false;
            }
            continue;
        }
        if let Some(center_entity) = pointer_center_entity {
            if event.entity == center_entity {
                if let Some(pointer) = state.pointer.as_mut() {
                    pointer.hovered_center = false;
                }
                continue;
            }
        }
        if let Ok(axis_marker) = pointer_axes.get(event.entity) {
            if let Some(pointer) = state.pointer.as_mut() {
                pointer.axis_hover[axis_marker.axis.index()] = false;
            }
        }
    }
}

fn sync_point_transforms(
    state: Res<ConstraintSceneState>,
    mut queries: ParamSet<(
        Query<(&PointVisualizer, &mut Transform)>,
        Query<(&PointAxis, &mut Transform)>,
    )>,
) {
    if !state.is_changed() {
        return;
    }

    for (marker, mut transform) in queries.p0().iter_mut() {
        if let Some(point) = state.points.get(marker.index) {
            transform.translation = point.position;
        }
    }
    for (axis_marker, mut transform) in queries.p1().iter_mut() {
        if let Some(point) = state.points.get(axis_marker.point_index) {
            transform.translation =
                point.position + axis_marker.axis.direction() * (state.axis_length * 0.5);
        }
    }
}

fn sync_pointer_gizmo(
    state: Res<ConstraintSceneState>,
    mut queries: ParamSet<(
        Query<(&mut Transform, &mut Visibility), With<PointerCenter>>,
        Query<(&PointerAxis, &mut Transform, &mut Visibility)>,
    )>,
) {
    if let Some(pointer) = &state.pointer {
        for (mut transform, mut visibility) in queries.p0().iter_mut() {
            transform.translation = pointer.translation;
            *visibility = Visibility::Visible;
        }
        for (axis_marker, mut transform, mut visibility) in queries.p1().iter_mut() {
            transform.translation =
                pointer.translation + axis_marker.axis.direction() * (axis_marker.length * 0.5);
            *visibility = Visibility::Visible;
        }
    } else {
        for (_, mut visibility) in queries.p0().iter_mut() {
            *visibility = Visibility::Hidden;
        }
        for (_, _, mut visibility) in queries.p1().iter_mut() {
            *visibility = Visibility::Hidden;
        }
    }
}

fn draw_position_axes(mut gizmos: Gizmos, state: Res<ConstraintSceneState>) {
    for (idx, point) in state.points.iter().enumerate() {
        if !state.visible_positions[idx] {
            continue;
        }
        let origin = point.position;
        let axis = state.axis_length;
        let axis_hovered = point.axis_hover;
        let hovered = point.hovered_point || axis_hovered.iter().any(|h| *h);

        if point.is_origin {
            let hover_scale = if hovered { 1.9 } else { 1.5 };
            let highlight_axis = axis * hover_scale;
            let accent_color = if hovered {
                Color::srgb(1.0, 1.0, 0.4)
            } else {
                Color::srgb(1.0, 0.9, 0.3)
            };
            gizmos.line(
                origin,
                origin + Vec3::X * highlight_axis,
                axis_color(AxisKind::X, axis_hovered[0], true),
            );
            gizmos.line(
                origin,
                origin + Vec3::Y * highlight_axis,
                axis_color(AxisKind::Y, axis_hovered[1], true),
            );
            gizmos.line(
                origin,
                origin + Vec3::Z * highlight_axis,
                axis_color(AxisKind::Z, axis_hovered[2], true),
            );
            gizmos.sphere(origin, highlight_axis * 0.3, accent_color);
            gizmos.line(
                origin - Vec3::splat(highlight_axis * 0.4),
                origin + Vec3::splat(highlight_axis * 0.4),
                accent_color,
            );
            continue;
        }

        let hover_scale = if hovered { 1.15 } else { 1.0 };
        let axis_length = axis * hover_scale;
        let axis_factors = [
            if axis_hovered[0] { 1.2 } else { 1.0 },
            if axis_hovered[1] { 1.2 } else { 1.0 },
            if axis_hovered[2] { 1.2 } else { 1.0 },
        ];

        gizmos.line(
            origin,
            origin + Vec3::X * axis_length * axis_factors[0],
            axis_color(AxisKind::X, axis_hovered[0], false),
        );
        gizmos.line(
            origin,
            origin + Vec3::Y * axis_length * axis_factors[1],
            axis_color(AxisKind::Y, axis_hovered[1], false),
        );
        gizmos.line(
            origin,
            origin + Vec3::Z * axis_length * axis_factors[2],
            axis_color(AxisKind::Z, axis_hovered[2], false),
        );
        let sphere_scale = if hovered { 0.3 } else { 0.2 };
        gizmos.sphere(
            origin,
            axis * sphere_scale,
            if hovered {
                Color::srgb(1.0, 0.95, 0.8)
            } else {
                Color::srgb(1.0, 1.0, 1.0)
            },
        );
    }

    if let Some(pointer) = &state.pointer {
        let axis_length = state.axis_length * POINTER_AXIS_SCALE;
        let axis_hovered = pointer.axis_hover;
        gizmos.line(
            pointer.translation,
            pointer.translation + Vec3::X * axis_length,
            axis_color(AxisKind::X, axis_hovered[0], false),
        );
        gizmos.line(
            pointer.translation,
            pointer.translation + Vec3::Y * axis_length,
            axis_color(AxisKind::Y, axis_hovered[1], false),
        );
        gizmos.line(
            pointer.translation,
            pointer.translation + Vec3::Z * axis_length,
            axis_color(AxisKind::Z, axis_hovered[2], false),
        );
        let color = if pointer.hovered_center {
            Color::srgb(1.0, 0.7, 0.7)
        } else {
            Color::srgb(1.0, 0.4, 0.4)
        };
        gizmos.sphere(pointer.translation, axis_length * 0.2, color);
    }
}

fn draw_ui(mut contexts: EguiContexts, mut state: ResMut<ConstraintSceneState>) {
    let Ok(ctx) = contexts.ctx_mut() else {
        return;
    };
    egui::SidePanel::left("constraint-panel")
        .default_width(260.0)
        .show(ctx, |ui| {
            ui.heading("Positions");
            ui.add_space(8.0);
            let mut delete_position = None;
            for idx in 0..state.points.len() {
                let name = state
                    .position_names
                    .get(idx)
                    .cloned()
                    .unwrap_or_else(|| format!("Position {idx}"));
                ui.horizontal(|ui| {
                    let selected = state.selected_position == Some(idx);
                    if ui
                        .selectable_label(selected, format!("{name} ({idx})"))
                        .clicked()
                    {
                        state.selected_position = Some(idx);
                    }
                    if ui.button("✕").clicked() {
                        delete_position = Some(idx);
                    }
                });
            }
            if let Some(idx) = delete_position {
                state.delete_position(idx);
            }
            ui.add_space(12.0);
            ui.separator();
            ui.heading("Constraints");
            ui.add_space(8.0);
            let mut delete_constraint = None;
            for (idx, constraint) in state.constraints.iter().enumerate() {
                if !constraint.active {
                    continue;
                }
                ui.horizontal(|ui| {
                    ui.label(&constraint.description);
                    if ui.button("✕").clicked() {
                        delete_constraint = Some(idx);
                    }
                });
            }
            if let Some(idx) = delete_constraint {
                state.delete_constraint(idx);
            }
        });
}

fn axis_material_color(axis: AxisKind, is_origin: bool) -> Color {
    let [r, g, b] = axis_base_rgb(axis, is_origin);
    Color::srgb(r, g, b)
}

fn axis_color(axis: AxisKind, hovered: bool, is_origin: bool) -> Color {
    let [r, g, b] = axis_base_rgb(axis, is_origin);
    if hovered {
        Color::srgb((r + 0.25).min(1.0), (g + 0.25).min(1.0), (b + 0.25).min(1.0))
    } else {
        Color::srgb(r, g, b)
    }
}

fn axis_base_rgb(axis: AxisKind, is_origin: bool) -> [f32; 3] {
    match axis {
        AxisKind::X => {
            if is_origin {
                [1.0, 0.45, 0.2]
            } else {
                [0.9, 0.25, 0.25]
            }
        }
        AxisKind::Y => {
            if is_origin {
                [0.6, 0.95, 0.2]
            } else {
                [0.3, 0.9, 0.3]
            }
        }
        AxisKind::Z => {
            if is_origin {
                [0.4, 0.75, 1.0]
            } else {
                [0.3, 0.4, 1.0]
            }
        }
    }
}