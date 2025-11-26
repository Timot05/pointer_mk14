use std::collections::HashMap;

use bevy::text::{TextColor, TextFont};
use bevy::{
    input::mouse::MouseMotion,
    math::{
        Dir3, EulerRot, Isometry3d, Mat3, Ray3d,
        primitives::{Cuboid, Sphere},
    },
    pbr::{MeshMaterial3d, StandardMaterial},
    prelude::*,
    render::alpha::AlphaMode,
    ui::{Node, PositionType, Val},
    window::{PrimaryWindow, WindowResolution},
};
use bevy_egui::{EguiContexts, EguiPlugin, EguiPrimaryContextPass, egui};
use pointer_mk14::dual::Dual;
use pointer_mk14::model::{
    Operation, OperationId, CompiledModel, Model, PositionId, SolvedValueType,
    ValueId, PreCompilationValueType,
};
use pointer_mk14::quaternion::Quaternion;
use pointer_mk14::rigid_transform::RigidTransform;
use pointer_mk14::translation::Translation;

mod system_panel;

fn main() {
    App::new()
        .insert_resource(AxisState::default())
        .insert_resource(ModelWorkspace::new())
        .insert_resource(CompiledModelView::default())
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "Pointer MK12 Viewer".into(),
                resolution: WindowResolution::new(1400, 900),
                ..default()
            }),
            ..default()
        }))
        .add_plugins(EguiPlugin::default())
        .add_systems(Startup, setup_scene)
        .add_systems(
            Update,
            (
                fly_camera_controls,
                axis_interaction_system,
                sync_compiled_model_entities,
                draw_axis_gizmos,
            ),
        )
        .add_systems(EguiPrimaryContextPass, (viewer_ui, system_panel::system_panel_ui))
        .run();
}

#[derive(Resource)]
struct CompiledModelAssets {
    point_mesh: Handle<Mesh>,
    point_material: Handle<StandardMaterial>,
    link_material: Handle<StandardMaterial>,
}

#[derive(Resource, Default)]
struct CompiledModelView {
    enabled: bool,
    nodes: Vec<CompiledNode>,
    id_lookup: HashMap<PositionId, usize>,
    version: u64,
    applied_version: u64,
    point_entities: Vec<Entity>,
    link_entities: Vec<Entity>,
}

impl CompiledModelView {
    fn set_nodes(&mut self, nodes: Vec<CompiledNode>) {
        self.nodes = nodes;
        self.id_lookup.clear();
        for (index, node) in self.nodes.iter().enumerate() {
            self.id_lookup.insert(node.id.clone(), index);
        }
        self.version = self.version.wrapping_add(1);
    }

    fn link_count(&self) -> usize {
        self.nodes
            .iter()
            .filter(|node| node.prev_id.is_some())
            .count()
    }

    fn has_render(&self) -> bool {
        !(self.point_entities.is_empty() && self.link_entities.is_empty())
    }

    fn clear_render(&mut self, commands: &mut Commands) {
        for entity in self.point_entities.drain(..) {
            if let Ok(mut entity_commands) = commands.get_entity(entity) {
                entity_commands.despawn();
            }
        }
        for entity in self.link_entities.drain(..) {
            if let Ok(mut entity_commands) = commands.get_entity(entity) {
                entity_commands.despawn();
            }
        }
    }
}

struct CompiledNode {
    id: PositionId,
    prev_id: Option<PositionId>,
    position: Vec3,
}

#[derive(Clone)]
struct OperationSummary {
    position_id: PositionId,
    operation_ids: Vec<OperationId>,
    value_ids: Vec<ValueId>,
    kind: OperationKind,
    magnitude: f32,
    axis: AxisKind,
    world_axis: Vec3,
}

#[derive(Clone, Copy)]
enum OperationKind {
    Translation,
    Rotation,
}

impl OperationKind {
    fn label(&self) -> &'static str {
        match self {
            OperationKind::Translation => "Translation",
            OperationKind::Rotation => "Rotation",
        }
    }
}

#[derive(Resource)]
struct ModelWorkspace {
    model: Model,
    viewer_pos_id: PositionId,
    operations: Vec<OperationSummary>,
    position_chain: Vec<PositionId>,
    translation_count: usize,
    rotation_count: usize,
    orientation: Quat,
}

impl ModelWorkspace {
    fn new() -> Self {
        Self::from_model(Model::new())
    }

    pub(crate) fn model(&self) -> &Model {
        &self.model
    }

    fn from_model(mut model: Model) -> Self {
        let origin = model.origin();
        let viewer_pos_id = model.compose("identity".to_string(), &origin);
        let position_chain = vec![viewer_pos_id.clone()];
        Self {
            model,
            viewer_pos_id,
            operations: Vec::new(),
            position_chain,
            translation_count: 0,
            rotation_count: 0,
            orientation: Quat::IDENTITY,
        }
    }

    fn oriented_axis(&self, axis: AxisKind) -> Vec3 {
        let rotated = self.orientation.mul_vec3(axis.direction());
        if rotated.length_squared() < f32::EPSILON {
            axis.direction()
        } else {
            rotated.normalize()
        }
    }

    fn reset(&mut self) {
        *self = ModelWorkspace::new();
    }

    fn load_simple_robot(&mut self) {
        let mut model = Model::new();
        model.define_simple_robot();
        *self = ModelWorkspace::from_model(model);
    }

    fn ensure_viewer_pos(&mut self) {
        if !self.model.positions.contains_key(&self.viewer_pos_id) {
            let origin = self.model.origin();
            self.viewer_pos_id = self.model.compose("identity".to_string(), &origin);
            self.position_chain.clear();
            self.position_chain.push(self.viewer_pos_id.clone());
            self.operations.clear();
            self.orientation = Quat::IDENTITY;
        }
    }

    fn compose_current_position(&mut self) -> PositionId {
        self.ensure_viewer_pos();
        let new_pos_id = self
            .model
            .compose("identity".to_string(), &self.viewer_pos_id);
        self.viewer_pos_id = new_pos_id.clone();
        self.position_chain.push(new_pos_id.clone());
        new_pos_id
    }

    fn append_operation(&mut self, op_id: OperationId) {
        self.ensure_viewer_pos();
        if let Some(pos) = self.model.positions.get_mut(&self.viewer_pos_id) {
            pos.current = Some(op_id);
        }
    }

    fn apply_translation(&mut self, axis: AxisKind, distance: f32) -> Option<OperationSummary> {
        if distance.abs() < f32::EPSILON {
            return None;
        }

        let world_axis = self.oriented_axis(axis);
        let displacement = world_axis * distance;
        let mut operation_ids = Vec::new();
        let mut value_ids = Vec::new();

        let mut push_component = |component: f32, axis_kind: AxisKind| {
            if component.abs() < f32::EPSILON {
                return;
            }
            let value_id = self.model.fixed_value(component as f64);
            let tag = format!("viewer_tx_{}", self.translation_count);
            self.translation_count += 1;
            let _ = self.model.set_tag(&value_id, &tag);
            let op_id = match axis_kind {
                AxisKind::X => self.model.tx(value_id.clone()),
                AxisKind::Y => self.model.ty(value_id.clone()),
                AxisKind::Z => self.model.tz(value_id.clone()),
            };
            self.append_operation(op_id.clone());
            operation_ids.push(op_id);
            value_ids.push(value_id);
        };

        push_component(displacement.x, AxisKind::X);
        push_component(displacement.y, AxisKind::Y);
        push_component(displacement.z, AxisKind::Z);

        if operation_ids.is_empty() {
            return None;
        }

        let summary = OperationSummary {
            position_id: self.viewer_pos_id.clone(),
            operation_ids,
            value_ids,
            kind: OperationKind::Translation,
            magnitude: distance,
            axis,
            world_axis,
        };
        self.operations.push(summary.clone());
        Some(summary)
    }

    fn apply_rotation(&mut self, axis: AxisKind, angle: f32) -> Option<OperationSummary> {
        if angle.abs() < f32::EPSILON {
            return None;
        }

        let world_axis = self.oriented_axis(axis);
        let value_id = self.model.fixed_value(angle as f64);
        let tag = format!("viewer_rot_{}", self.rotation_count);
        self.rotation_count += 1;
        let _ = self.model.set_tag(&value_id, &tag);

        let op_id = match axis {
            AxisKind::X => self.model.rx(value_id.clone()),
            AxisKind::Y => self.model.ry(value_id.clone()),
            AxisKind::Z => self.model.rz(value_id.clone()),
        };
        self.append_operation(op_id.clone());
        let delta = Quat::from_axis_angle(world_axis, angle);
        self.orientation = (delta * self.orientation).normalize();

        let summary = OperationSummary {
            position_id: self.viewer_pos_id.clone(),
            operation_ids: vec![op_id],
            value_ids: vec![value_id],
            kind: OperationKind::Rotation,
            magnitude: angle,
            axis,
            world_axis,
        };
        self.operations.push(summary.clone());
        Some(summary)
    }
}

#[derive(Component)]
struct FlyCamera {
    speed: f32,
    sensitivity: f32,
    yaw: f32,
    pitch: f32,
    target: Vec3,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum AxisKind {
    X,
    Y,
    Z,
}

impl AxisKind {
    fn direction(self) -> Vec3 {
        match self {
            AxisKind::X => Vec3::X,
            AxisKind::Y => Vec3::Y,
            AxisKind::Z => Vec3::Z,
        }
    }

    fn color(self) -> Color {
        match self {
            AxisKind::X => Color::srgb(0.95, 0.3, 0.3),
            AxisKind::Y => Color::srgb(0.3, 0.95, 0.3),
            AxisKind::Z => Color::srgb(0.3, 0.5, 0.95),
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

#[derive(Clone, Copy)]
enum ManipulationMode {
    Translate(AxisKind),
    Rotate(AxisKind),
}

#[derive(Resource)]
struct AxisState {
    active: bool,
    mode: ManipulationMode,
    anchor: Vec3,
    cursor: f32,
    last_point: Vec3,
    preview: Option<Entity>,
    track: Vec<Vec3>,
    axis_dir: Vec3,
    placed_points: Vec<Entity>,
}

impl Default for AxisState {
    fn default() -> Self {
        Self {
            active: false,
            mode: ManipulationMode::Translate(AxisKind::X),
            anchor: Vec3::ZERO,
            cursor: 0.0,
            last_point: Vec3::ZERO,
            preview: None,
            track: vec![Vec3::ZERO],
            axis_dir: Vec3::X,
            placed_points: Vec::new(),
        }
    }
}

impl AxisState {
    fn activate_translation(&mut self, kind: AxisKind) {
        self.mode = ManipulationMode::Translate(kind);
        self.anchor = self.last_point;
        self.cursor = 0.0;
        self.active = true;
        self.axis_dir = kind.direction();
    }

    fn activate_rotation(&mut self, kind: AxisKind) {
        self.mode = ManipulationMode::Rotate(kind);
        self.anchor = self.last_point;
        self.cursor = 0.0;
        self.active = true;
        self.axis_dir = kind.direction();
    }

    fn axis_kind(&self) -> AxisKind {
        match self.mode {
            ManipulationMode::Translate(kind) | ManipulationMode::Rotate(kind) => kind,
        }
    }

    fn axis_direction(&self) -> Vec3 {
        self.axis_dir
    }

    fn axis_color(&self) -> Color {
        self.axis_kind().color()
    }

    fn translation_target(&self) -> Vec3 {
        self.anchor + self.axis_direction() * self.cursor
    }

    fn reset_gizmo(&mut self, commands: &mut Commands) {
        if let Some(entity) = self.preview.take() {
            commands.entity(entity).despawn();
        }
        for entity in self.placed_points.drain(..) {
            commands.entity(entity).despawn();
        }
        self.active = false;
        self.cursor = 0.0;
        self.anchor = Vec3::ZERO;
        self.last_point = Vec3::ZERO;
        self.track.clear();
        self.track.push(Vec3::ZERO);
        self.axis_dir = Vec3::X;
    }
}

#[derive(Resource)]
struct PointAssets {
    point_mesh: Handle<Mesh>,
    preview_material: Handle<StandardMaterial>,
    point_material: Handle<StandardMaterial>,
}

#[derive(Component)]
struct AxisPreview;

#[derive(Component)]
struct RotationLabel;

#[derive(Component)]
struct CompiledModelNode;

#[derive(Component)]
struct CompiledModelLink;

const AXIS_SENSITIVITY: f32 = 0.01;
const ORIGIN_AXIS_LENGTH: f32 = 2.0;
const ROTATION_SENSITIVITY: f32 = 0.01;
const ROTATION_HELPER_RADIUS: f32 = 1.0;
const GRID_EXTENT: i32 = 20;
const GRID_SPACING: f32 = 0.5;
const GRID_COLOR_MAJOR: Color = Color::srgb(0.25, 0.25, 0.3);
const GRID_COLOR_MINOR: Color = Color::srgb(0.15, 0.15, 0.2);
const COMPILED_NODE_RADIUS: f32 = 0.06;
const COMPILED_LINK_THICKNESS: f32 = 0.025;
const COMPILED_NODE_COLOR: Color = Color::srgb(0.3, 0.85, 0.95);
const COMPILED_LINK_COLOR: Color = Color::srgb(0.85, 0.85, 0.85);

fn setup_scene(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    asset_server: Res<AssetServer>,
) {
    commands.spawn((
        PointLight {
            intensity: 2000.0,
            shadows_enabled: true,
            ..default()
        },
        Transform::from_xyz(4.0, 6.0, 4.0),
    ));

    let transform = Transform::from_xyz(-3.0, 3.0, 8.0).looking_at(Vec3::ZERO, Vec3::Y);
    let (yaw, pitch, _) = transform.rotation.to_euler(EulerRot::YXZ);
    commands.spawn((
        Camera3d::default(),
        transform,
        FlyCamera {
            speed: 7.5,
            sensitivity: 0.0025,
            yaw,
            pitch,
            target: Vec3::ZERO,
        },
    ));

    let point_mesh = meshes.add(Mesh::from(Sphere::new(0.08)));
    let preview_material = materials.add(StandardMaterial {
        base_color: Color::srgba(0.9, 0.9, 1.0, 0.6),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        ..default()
    });
    let point_material = materials.add(StandardMaterial {
        base_color: Color::srgb(1.0, 0.8, 0.3),
        unlit: true,
        ..default()
    });
    commands.insert_resource(PointAssets {
        point_mesh,
        preview_material,
        point_material,
    });

    let compiled_point_mesh = meshes.add(Mesh::from(Sphere::new(COMPILED_NODE_RADIUS)));
    let compiled_point_material = materials.add(StandardMaterial {
        base_color: COMPILED_NODE_COLOR,
        unlit: true,
        ..default()
    });
    let compiled_link_material = materials.add(StandardMaterial {
        base_color: COMPILED_LINK_COLOR,
        unlit: true,
        ..default()
    });
    commands.insert_resource(CompiledModelAssets {
        point_mesh: compiled_point_mesh,
        point_material: compiled_point_material,
        link_material: compiled_link_material,
    });

    let font = asset_server.load("fonts/FiraSans-Bold.ttf");
    commands.spawn((
        Text::new("Rotation: 0°"),
        TextFont {
            font,
            font_size: 20.0,
            ..default()
        },
        TextColor(Color::WHITE),
        Node {
            position_type: PositionType::Absolute,
            top: Val::Px(16.0),
            left: Val::Px(16.0),
            ..default()
        },
        Visibility::Hidden,
        RotationLabel,
    ));
}

fn fly_camera_controls(
    mut query: Query<(&mut FlyCamera, &mut Transform)>,
    keyboard: Res<ButtonInput<KeyCode>>,
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    mut mouse_motion_events: MessageReader<MouseMotion>,
    time: Res<Time>,
) {
    let mut mouse_delta = Vec2::ZERO;
    let rotating = mouse_buttons.pressed(MouseButton::Right);
    for ev in mouse_motion_events.read() {
        if rotating {
            mouse_delta += ev.delta;
        }
    }

    for (mut config, mut transform) in &mut query {
        let radius = (transform.translation - config.target).length().max(0.1);

        if mouse_delta != Vec2::ZERO {
            config.yaw -= mouse_delta.x * config.sensitivity;
            config.pitch = (config.pitch - mouse_delta.y * config.sensitivity).clamp(-1.4, 1.4);
            transform.rotation = Quat::from_euler(EulerRot::YXZ, config.yaw, config.pitch, 0.0);
            let forward = transform.forward();
            transform.translation = config.target - forward * radius;
        }

        let mut axis_input = Vec3::ZERO;
        if keyboard.pressed(KeyCode::KeyW) {
            axis_input.z += 1.0;
        }
        if keyboard.pressed(KeyCode::KeyS) {
            axis_input.z -= 1.0;
        }
        if keyboard.pressed(KeyCode::KeyD) {
            axis_input.x += 1.0;
        }
        if keyboard.pressed(KeyCode::KeyA) {
            axis_input.x -= 1.0;
        }
        if keyboard.pressed(KeyCode::KeyE) {
            axis_input.y += 1.0;
        }
        if keyboard.pressed(KeyCode::KeyQ) {
            axis_input.y -= 1.0;
        }

        if axis_input != Vec3::ZERO {
            let forward = transform.forward();
            let right = transform.right();
            let up = transform.up();
            let movement = (forward * axis_input.z + right * axis_input.x + up * axis_input.y)
                * config.speed
                * time.delta_secs();
            transform.translation += movement;
            config.target += movement;
        }
    }
}

fn axis_interaction_system(
    mut commands: Commands,
    mut axis_state: ResMut<AxisState>,
    mut workspace: ResMut<ModelWorkspace>,
    mut compiled_view: ResMut<CompiledModelView>,
    keyboard: Res<ButtonInput<KeyCode>>,
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    mut mouse_motion_events: MessageReader<MouseMotion>,
    point_assets: Res<PointAssets>,
    mut preview_query: Query<
        (&mut Transform, &mut Visibility),
        (With<AxisPreview>, Without<RotationLabel>),
    >,
    camera_query: Query<(&Camera, &GlobalTransform)>,
    window_query: Query<&Window, With<PrimaryWindow>>,
    mut rotation_label_query: Query<
        (&mut Text, &mut Visibility),
        (With<RotationLabel>, Without<AxisPreview>),
    >,
) {
    let mut workspace_modified = false;

    if keyboard.just_pressed(KeyCode::Escape) {
        axis_state.active = false;
    }

    // if keyboard.just_pressed(KeyCode::KeyX) {
    //     axis_state.activate_translation(AxisKind::X);
    // }
    // if keyboard.just_pressed(KeyCode::KeyY) {
    //     axis_state.activate_translation(AxisKind::Y);
    // }
    // if keyboard.just_pressed(KeyCode::KeyZ) {
    //     axis_state.activate_translation(AxisKind::Z);
    // }

    // if keyboard.just_pressed(KeyCode::KeyA) {
    //     axis_state.activate_rotation(AxisKind::X);
    // }
    // if keyboard.just_pressed(KeyCode::KeyS) {
    //     axis_state.activate_rotation(AxisKind::Y);
    // }
    // if keyboard.just_pressed(KeyCode::KeyD) {
    //     axis_state.activate_rotation(AxisKind::Z);
    // }

    let mut rotation_label = rotation_label_query.single_mut().ok();

    if !axis_state.active {
        if let Some(entity) = axis_state.preview {
            if let Ok((_, mut visibility)) = preview_query.get_mut(entity) {
                *visibility = Visibility::Hidden;
            }
        }
        if let Some((_, visibility)) = rotation_label.as_mut() {
            **visibility = Visibility::Hidden;
        }
        for _ in mouse_motion_events.read() {}
        return;
    }

    axis_state.axis_dir = workspace.oriented_axis(axis_state.axis_kind());

    match axis_state.mode {
        ManipulationMode::Translate(_) => {
            let mut cursor_updated = false;
            if let Ok(window) = window_query.single() {
                if let Some(cursor_position) = window.cursor_position() {
                    if let Ok((camera, camera_transform)) = camera_query.single() {
                        if let Ok(ray) = camera.viewport_to_world(camera_transform, cursor_position)
                        {
                            if let Some(distance) = project_ray_onto_axis(
                                &ray,
                                axis_state.anchor,
                                axis_state.axis_direction(),
                            ) {
                                axis_state.cursor = -distance;
                                cursor_updated = true;
                            }
                        }
                    }
                }
            }
            if cursor_updated {
                mouse_motion_events.clear();
            } else {
                let mut delta = 0.0;
                for ev in mouse_motion_events.read() {
                    delta += ev.delta.y;
                }
                axis_state.cursor += -delta * AXIS_SENSITIVITY;
            }

            let Some(preview_entity) = axis_state.preview else {
                let entity = commands
                    .spawn((
                        Mesh3d(point_assets.point_mesh.clone()),
                        MeshMaterial3d(point_assets.preview_material.clone()),
                        Transform::from_translation(axis_state.translation_target()),
                        AxisPreview,
                    ))
                    .id();
                axis_state.preview = Some(entity);
                return;
            };

            if let Ok((mut preview_transform, mut visibility)) =
                preview_query.get_mut(preview_entity)
            {
                *visibility = Visibility::Visible;
                preview_transform.translation = axis_state.translation_target();
            }

            if let Some((_, visibility)) = rotation_label.as_mut() {
                **visibility = Visibility::Hidden;
            }

            if mouse_buttons.just_pressed(MouseButton::Left) {
                let new_point = axis_state.translation_target();
                let distance = axis_state.cursor;
                if workspace
                    .apply_translation(axis_state.axis_kind(), distance)
                    .is_some()
                {
                    axis_state.anchor = new_point;
                    axis_state.last_point = new_point;
                    axis_state.track.push(new_point);
                    let entity = commands.spawn((
                        Mesh3d(point_assets.point_mesh.clone()),
                        MeshMaterial3d(point_assets.point_material.clone()),
                        Transform::from_translation(new_point),
                    ));
                    axis_state.placed_points.push(entity.id());
                    workspace_modified = true;
                }
                axis_state.cursor = 0.0;
            }
        }
        ManipulationMode::Rotate(_) => {
            if let Some(entity) = axis_state.preview {
                if let Ok((_, mut visibility)) = preview_query.get_mut(entity) {
                    *visibility = Visibility::Hidden;
                }
            }

            let mut delta = 0.0;
            for ev in mouse_motion_events.read() {
                delta += ev.delta.x;
            }
            axis_state.cursor += delta * ROTATION_SENSITIVITY;

            if let Some((text, visibility)) = rotation_label.as_mut() {
                text.0 = format!(
                    "Rotate {}: {:+.1}°",
                    axis_state.axis_kind().label(),
                    axis_state.cursor.to_degrees()
                );
                **visibility = Visibility::Visible;
            }

            if mouse_buttons.just_pressed(MouseButton::Left) {
                let angle = axis_state.cursor;
                if workspace
                    .apply_rotation(axis_state.axis_kind(), angle)
                    .is_some()
                {
                    workspace_modified = true;
                }
                axis_state.cursor = 0.0;
            }
        }
    }

    if workspace_modified {
        refresh_compiled_model_view(&mut compiled_view, &workspace.model);
    }
}

fn sync_compiled_model_entities(
    mut commands: Commands,
    mut compiled_view: ResMut<CompiledModelView>,
    compiled_assets: Res<CompiledModelAssets>,
    mut meshes: ResMut<Assets<Mesh>>,
) {
    if !compiled_view.enabled {
        if compiled_view.has_render() {
            compiled_view.clear_render(&mut commands);
        }
        return;
    }

    let needs_rebuild = compiled_view.applied_version != compiled_view.version
        || (compiled_view.point_entities.is_empty() && !compiled_view.nodes.is_empty());

    if !needs_rebuild {
        return;
    }

    compiled_view.clear_render(&mut commands);

    if compiled_view.nodes.is_empty() {
        compiled_view.applied_version = compiled_view.version;
        return;
    }

    for idx in 0..compiled_view.nodes.len() {
        let position = compiled_view.nodes[idx].position;
        let entity = commands
            .spawn((
                Mesh3d(compiled_assets.point_mesh.clone()),
                MeshMaterial3d(compiled_assets.point_material.clone()),
                Transform::from_translation(position),
                CompiledModelNode,
            ))
            .id();
        compiled_view.point_entities.push(entity);
    }

    for idx in 0..compiled_view.nodes.len() {
        let Some(prev_id) = compiled_view.nodes[idx].prev_id.clone() else {
            continue;
        };
        let Some(&prev_index) = compiled_view.id_lookup.get(&prev_id) else {
            continue;
        };
        if prev_index >= compiled_view.nodes.len() {
            continue;
        }
        let node_position = compiled_view.nodes[idx].position;
        let prev_position = compiled_view.nodes[prev_index].position;
        let delta = node_position - prev_position;
        let length = delta.length();
        if length <= 1e-4 {
            continue;
        }
        let mesh = meshes.add(Cuboid::new(
            length,
            COMPILED_LINK_THICKNESS,
            COMPILED_LINK_THICKNESS,
        ));
        let rotation = Quat::from_rotation_arc(Vec3::X, delta.normalize());
        let transform = Transform {
            translation: prev_position + delta * 0.5,
            rotation,
            scale: Vec3::splat(1.0),
        };
        let entity = commands
            .spawn((
                Mesh3d(mesh),
                MeshMaterial3d(compiled_assets.link_material.clone()),
                transform,
                CompiledModelLink,
            ))
            .id();
        compiled_view.link_entities.push(entity);
    }

    compiled_view.applied_version = compiled_view.version;
}

fn refresh_compiled_model_view(compiled_view: &mut CompiledModelView, model: &Model) {
    let nodes = compute_compiled_nodes(model);
    compiled_view.set_nodes(nodes);
}

fn compute_compiled_nodes(model: &Model) -> Vec<CompiledNode> {
    if model.positions.is_empty() {
        return Vec::new();
    }

    println!("Building compiled model");
    let compiled_model = model.build_compiled_model().expect("Failed to build compiled model");
    println!("Compiled model built");
    let mut cache: HashMap<PositionId, RigidTransform> = HashMap::new();
    let mut ordered_ids: Vec<PositionId> = model.positions.keys().cloned().collect();
    ordered_ids.sort();

    let mut nodes = Vec::with_capacity(ordered_ids.len());
    for pos_id in ordered_ids {
        let transform = compute_pos_transform_cached(&pos_id, model, &compiled_model, &mut cache);
        if let Some(pos) = model.positions.get(&pos_id) {
            let translation = transform.translation;
            nodes.push(CompiledNode {
                id: pos_id.clone(),
                prev_id: pos.prev.clone(),
                position: Vec3::new(
                    translation.x.value() as f32,
                    translation.y.value() as f32,
                    translation.z.value() as f32,
                ),
            });
        }
    }
    nodes
}

fn compute_pos_transform_cached(
    pos_id: &PositionId,
    model: &Model,
    compiled_model: &CompiledModel,
    cache: &mut HashMap<PositionId, RigidTransform>,
) -> RigidTransform {
    if let Some(transform) = cache.get(pos_id) {
        return *transform;
    }

    let Some(pos) = model.positions.get(pos_id) else {
        return RigidTransform::identity();
    };

    let mut transform = if let Some(prev) = &pos.prev {
        compute_pos_transform_cached(prev, model, compiled_model, cache)
    } else {
        RigidTransform::identity()
    };

    for op_id in &pos.current {
        if let Some(operation) = model.operations.get(op_id) {
            transform = apply_compile_operation(transform, operation, model, compiled_model);
        }
    }

    cache.insert(pos_id.clone(), transform);
    transform
}

fn apply_compile_operation(
    current: RigidTransform,
    operation: &Operation,
    model: &Model,
    compiled_model: &CompiledModel,
) -> RigidTransform {
    match operation {
        Operation::Translation(t) => {
            let magnitude = resolve_operation_value(&t.mag, model, compiled_model);
            let translation = Translation::make(
                Dual::constant(t.x * magnitude),
                Dual::constant(t.y * magnitude),
                Dual::constant(t.z * magnitude),
            );
            current.compose(&RigidTransform::from_translation(translation))
        }
        Operation::Rotation(r) => {
            let angle = resolve_operation_value(&r.mag, model, compiled_model);
            let tangent = [
                Dual::constant(r.x * angle),
                Dual::constant(r.y * angle),
                Dual::constant(r.z * angle),
            ];
            let rotation = Quaternion::exp(&tangent);
            current.compose(&RigidTransform::from_rotation(rotation))
        }
    }
}

fn resolve_operation_value(
    value_id: &ValueId,
    model: &Model,
    compiled_model: &CompiledModel,
) -> f64 {

    // match compiled_model.compiled_values.get(value_id) {
    // Some(value) => match value.value.1 {
    //     RuntimeValueType::Set(value) => Ok(ValueType::Const(value)),
    //     RuntimeValueType::FreeRange(_, _) => Ok(ValueType::Range),
    //     RuntimeValueType::FreeValue => Ok(ValueType::Unknown),
    // }


    if let Some(compiled) = compiled_model.compiled_values.get(value_id) {
        return match compiled.value.0 {
            SolvedValueType::FixedValue(v) | SolvedValueType::EstimatedValue(v) => v,
            _ => 0.0,
        };
    }

    match model.physical_values.get(value_id) {
        Some(value) => match value.value.0 {
            PreCompilationValueType::Set(v) => v,
            PreCompilationValueType::UnknownRange(a, b) => (a + b) * 0.5,
            PreCompilationValueType::UnknownValue => 0.0,
            _ => 0.0,
        },
        None => 0.0,
    }
}

fn draw_axis_gizmos(mut gizmos: Gizmos, axis_state: Res<AxisState>) {
    draw_ground_grid(&mut gizmos);
    gizmos.line(
        Vec3::ZERO,
        Vec3::X * ORIGIN_AXIS_LENGTH,
        Color::srgb(1.0, 0.0, 0.0),
    );
    gizmos.line(
        Vec3::ZERO,
        Vec3::Y * ORIGIN_AXIS_LENGTH,
        Color::srgb(0.0, 1.0, 0.0),
    );
    gizmos.line(
        Vec3::ZERO,
        Vec3::Z * ORIGIN_AXIS_LENGTH,
        Color::srgb(0.0, 0.4, 1.0),
    );

    for segment in axis_state.track.windows(2) {
        if let [start, end] = segment {
            gizmos.line(*start, *end, Color::WHITE);
        }
    }

    if !axis_state.active {
        return;
    }

    match axis_state.mode {
        ManipulationMode::Translate(_) => {
            let start = axis_state.anchor;
            let end = axis_state.translation_target();
            gizmos.line(start, end, axis_state.axis_color());
        }
        ManipulationMode::Rotate(_) => {
            let axis_dir = axis_state.axis_direction();
            let Ok(normal) = Dir3::new(axis_dir) else {
                return;
            };
            let axis_vec: Vec3 = normal.into();
            let (basis_u, basis_v) = rotation_plane_axes(axis_vec);
            let circle_color = axis_state.axis_color();
            let u_norm = basis_u.normalize_or_zero();
            let v_norm = basis_v.normalize_or_zero();
            let w_norm = axis_vec.normalize_or_zero();
            let rotation = Mat3::from_cols(u_norm, v_norm, w_norm);
            let iso = Isometry3d::new(axis_state.anchor, Quat::from_mat3(&rotation));
            gizmos.circle(iso, ROTATION_HELPER_RADIUS, circle_color);
            gizmos.line(
                axis_state.anchor,
                axis_state.anchor + basis_u * ROTATION_HELPER_RADIUS,
                Color::srgb(0.6, 0.6, 0.6),
            );
            let angle = axis_state.cursor;
            let rotated_vec =
                (basis_u * angle.cos() + basis_v * angle.sin()) * ROTATION_HELPER_RADIUS;
            gizmos.line(
                axis_state.anchor,
                axis_state.anchor + rotated_vec,
                circle_color,
            );
        }
    }
}

fn viewer_ui(
    mut commands: Commands,
    mut contexts: EguiContexts,
    mut axis_state: ResMut<AxisState>,
    mut workspace: ResMut<ModelWorkspace>,
    mut compiled_view: ResMut<CompiledModelView>,
) {
    let Ok(ctx) = contexts.ctx_mut() else {
        return;
    };
    egui::SidePanel::right("viewer_panel")
        .resizable(true)
        .default_width(320.0)
        .show(ctx, |ui| {
            ui.heading("Pointer MK12 Viewer");
            ui.label("Server integration disabled. Working with local models.");
            if ui.button("Load simple robot model").clicked() {
                workspace.load_simple_robot();
                axis_state.reset_gizmo(&mut commands);
                refresh_compiled_model_view(&mut compiled_view, &workspace.model);
            }
            if ui.button("Reset local draft").clicked() {
                workspace.reset();
                axis_state.reset_gizmo(&mut commands);
                refresh_compiled_model_view(&mut compiled_view, &workspace.model);
            }

            ui.separator();
            ui.heading("Compiled Model Preview");
            let toggle_changed = ui.checkbox(
                &mut compiled_view.enabled,
                "Show compiled model positions",
            );
            if toggle_changed.changed() && !compiled_view.enabled {
                compiled_view.clear_render(&mut commands);
            }
            if compiled_view.enabled {
                if compiled_view.nodes.is_empty() {
                    ui.label("Fetch a runtime snapshot to populate positions.");
                } else {
                    ui.label(format!(
                        "{} positions | {} links",
                        compiled_view.nodes.len(),
                        compiled_view.link_count()
                    ));
                    ui.separator();
                    ui.label("Compiled positions:");
                    egui::ScrollArea::vertical()
                        .max_height(180.0)
                        .show(ui, |ui| {
                            for node in &compiled_view.nodes {
                                let prev = node
                                    .prev_id
                                    .as_deref()
                                    .filter(|id| !id.is_empty())
                                    .unwrap_or("—");
                                let pos = node.position;
                                ui.label(format!(
                                    "{} (prev: {}) | ({:.3}, {:.3}, {:.3})",
                                    node.id, prev, pos.x, pos.y, pos.z
                                ));
                            }
                        });
                }
            }

            ui.separator();
            ui.heading("Manipulator");
            ui.horizontal(|ui| {
                if ui
                    .selectable_label(
                        matches!(axis_state.mode, ManipulationMode::Translate(_)),
                        "Translate",
                    )
                    .clicked()
                {
                    let current_axis = axis_state.axis_kind();
                    axis_state.activate_translation(current_axis);
                }
                if ui
                    .selectable_label(
                        matches!(axis_state.mode, ManipulationMode::Rotate(_)),
                        "Rotate",
                    )
                    .clicked()
                {
                    let current_axis = axis_state.axis_kind();
                    axis_state.activate_rotation(current_axis);
                }
            });
            ui.horizontal(|ui| {
                for axis in [AxisKind::X, AxisKind::Y, AxisKind::Z] {
                    let selected = axis_state.axis_kind() == axis;
                    if ui.selectable_label(selected, axis.label()).clicked() {
                        match axis_state.mode {
                            ManipulationMode::Translate(_) => axis_state.activate_translation(axis),
                            ManipulationMode::Rotate(_) => axis_state.activate_rotation(axis),
                        }
                    }
                }
            });
            ui.checkbox(&mut axis_state.active, "Active");
            ui.label(format!(
                "Cursor: {:.3} ({} mode)",
                axis_state.cursor,
                match axis_state.mode {
                    ManipulationMode::Translate(_) => "units",
                    ManipulationMode::Rotate(_) => "radians",
                }
            ));

            ui.separator();
            ui.heading("Composition");
            ui.label(format!("Current position: {}", workspace.viewer_pos_id));
            if ui
                .button("Compose current chain into new position")
                .clicked()
            {
                let new_pos_id = workspace.compose_current_position();
                axis_state.active = false;
                axis_state.cursor = 0.0;
                refresh_compiled_model_view(&mut compiled_view, &workspace.model);
                ui.label(format!("Created new position {new_pos_id}"));
            }
            if workspace.position_chain.is_empty() {
                ui.label("No composed positions yet.");
            } else {
                egui::ScrollArea::vertical()
                    .max_height(140.0)
                    .show(ui, |ui| {
                        for (index, pos_id) in workspace.position_chain.iter().enumerate() {
                            let label = if let Some(pos) = workspace.model.positions.get(pos_id) {
                                let prev = pos
                                    .prev
                                    .as_deref()
                                    .filter(|id| !id.is_empty())
                                    .unwrap_or("—");
                                let op_count = pos.current.is_some() as usize;
                                format!(
                                    "#{:02} {} | prev {} | ops {}",
                                    index, pos_id, prev, op_count
                                )
                            } else {
                                format!("#{index:02} {pos_id} (missing)")
                            };
                            if index + 1 == workspace.position_chain.len() {
                                ui.label(egui::RichText::new(label).strong());
                            } else {
                                ui.label(label);
                            }
                        }
                    });
            }

            ui.separator();
            ui.heading("Point Track");
            if axis_state.track.is_empty() {
                ui.label("No points yet");
            } else {
                for (index, point) in axis_state.track.iter().enumerate().rev().take(10) {
                    let text = format!(
                        "#{index:02} ({:.2}, {:.2}, {:.2})",
                        point.x, point.y, point.z
                    );
                    if index + 1 == axis_state.track.len() {
                        ui.label(egui::RichText::new(text).strong());
                    } else {
                        ui.label(text);
                    }
                }
            }

            ui.separator();
            ui.heading("Draft Operations");
            if workspace.operations.is_empty() {
                ui.label("No operations created yet.");
            } else {
                for (index, op) in workspace.operations.iter().enumerate().rev().take(8) {
                    let world_axis = op.world_axis;
                    let op_ids = op.operation_ids.join(", ");
                    let value_ids = op.value_ids.join(", ");
                    let magnitude = if matches!(op.kind, OperationKind::Rotation) {
                        format!("{:.2}°", op.magnitude.to_degrees())
                    } else {
                        format!("{:.2}", op.magnitude)
                    };
                    ui.label(format!(
                        "#{:02} {} {} | pos {} | axis {} | world ({:.2}, {:.2}, {:.2}) | ops [{}] | values [{}]",
                        index,
                        op.kind.label(),
                        magnitude,
                        op.position_id,
                        op.axis.label(),
                        world_axis.x,
                        world_axis.y,
                        world_axis.z,
                        op_ids,
                        value_ids,
                    ));
                }
            }
        });
}

fn project_ray_onto_axis(ray: &Ray3d, anchor: Vec3, axis_dir: Vec3) -> Option<f32> {
    let d = *ray.direction;
    let a = axis_dir.normalize();
    let w0 = ray.origin - anchor;
    let a_dot_d = a.dot(d);
    let denom = 1.0 - a_dot_d * a_dot_d;

    if denom.abs() < 1e-5 {
        return None;
    }

    let a_dot_w0 = a.dot(w0);
    let d_dot_w0 = d.dot(w0);
    Some((a_dot_d * d_dot_w0 - a_dot_w0) / denom)
}

fn rotation_plane_axes(axis: Vec3) -> (Vec3, Vec3) {
    let mut u = axis.any_orthonormal_vector();
    if u == Vec3::ZERO {
        u = Vec3::X;
    }
    u = u.normalize_or_zero();
    let v = axis.cross(u).normalize_or_zero();
    (u, v)
}

fn draw_ground_grid(gizmos: &mut Gizmos) {
    let extent = GRID_EXTENT as f32;
    let color_major = GRID_COLOR_MAJOR;
    let color_minor = GRID_COLOR_MINOR;
    let spacing = GRID_SPACING;

    for i in -GRID_EXTENT..=GRID_EXTENT {
        let offset = i as f32 * spacing;
        let color = if i % 5 == 0 { color_major } else { color_minor };
        gizmos.line(
            Vec3::new(-extent * spacing, 0.0, offset),
            Vec3::new(extent * spacing, 0.0, offset),
            color,
        );
        gizmos.line(
            Vec3::new(offset, 0.0, -extent * spacing),
            Vec3::new(offset, 0.0, extent * spacing),
            color,
        );
    }
}
