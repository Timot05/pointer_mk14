use bevy::input::mouse::{MouseMotion, MouseWheel};
use bevy::light::{NotShadowCaster, NotShadowReceiver};
use bevy::math::primitives::{Cuboid, Sphere};
use bevy::prelude::*;
use bevy::prelude::{AlphaMode, MessageReader};
use bevy::window::{WindowPlugin, WindowResolution};
use bevy_egui::{egui, EguiContexts, EguiPlugin, EguiPrimaryContextPass, PrimaryEguiContext};
use bevy_picking::prelude::{Click, MeshPickingPlugin, Pickable, Pointer};
use pointer_mk14::constraint::{build_five_bar_linkage, Model, Operation};
use pointer_mk14::rigid_transform::RigidTransform;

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
                sync_point_transforms,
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
        let centroid = model_centroid(&model);
        Self {
            model,
            camera_offset: Vec3::new(0.0, 0.0, 5.0),
            selected_position: None,
            selected_constraint: None,
            centroid,
        }
    }

    fn define_selected_position(&mut self, index: usize) {
        self.selected_position = Some(index);
        self.selected_constraint = None; // Deselect constraint when selecting position
    }

    fn define_selected_constraint(&mut self, index: usize) {
        self.selected_constraint = Some(index);
        self.selected_position = None; // Deselect position when selecting constraint
    }

    fn resolve(&mut self) {
        if let Err(err) = self.model.solve() {
            eprintln!("Model solve failed: {err}");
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

}

fn translation_vec3(transform: &RigidTransform) -> Vec3 {
    let trans = &transform.translation;
    Vec3::new(
        trans.x.value() as f32,
        trans.y.value() as f32,
        trans.z.value() as f32,
    )
}

fn model_centroid(model: &Model) -> Vec3 {
    if model.positions.is_empty() {
        return Vec3::ZERO;
    }
    let mut accum = Vec3::ZERO;
    for position in &model.positions {
        accum += translation_vec3(&position.transform);
    }
    accum / model.positions.len() as f32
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
                    length: axis_length,
                },
                Pickable::default(),
            ));
        }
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
        if let Some(point) = state.model.positions.get(marker.index) {
            transform.translation = translation_vec3(&point.transform);
        }
    }
    for (axis_marker, mut transform) in queries.p1().iter_mut() {
        if let Some(point) = state.model.positions.get(axis_marker.point_index) {
            let origin = translation_vec3(&point.transform);
            transform.translation =
                origin + axis_marker.axis.direction() * (axis_marker.length * 0.5);
        }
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
            for idx in 0..state.model.positions.len() {
                let name = {
                    let position = &state.model.positions[idx];
                    position
                        .tag
                        .as_deref()
                        .map(|tag| tag.to_string())
                        .unwrap_or_else(|| format!("Position {idx}"))
                };
                let selected = state.selected_position == Some(idx);
                if ui
                    .selectable_label(selected, format!("{name} ({idx})"))
                    .clicked()
                {
                    state.define_selected_position(idx);
                }
                ui.add_space(4.0);
            }
            ui.add_space(12.0);
            ui.separator();
            ui.heading("Constraints");
            ui.add_space(8.0);
            for idx in 0..state.model.constraints.len() {
                let tag = {
                    let constraint = &state.model.constraints[idx];
                    constraint.tag.clone()
                }.unwrap_or_else(|| format!("{idx}"));
                let selected = state.selected_constraint == Some(idx);
                if ui.selectable_label(selected, format!("Constraint {idx}: {tag}")).clicked() {
                    state.define_selected_constraint(idx);
                }
                ui.add_space(6.0);
            }
        });
    egui::SidePanel::right("properties")
        .default_width(260.0)
        .show(ctx, |ui| {
            if let Some(pos_idx) = state.selected_position {
                // Show position details
                ui.heading("Position Properties");
                ui.add_space(8.0);
                
                // Get the current tag and position data first
                let (current_tag, trans, constraint_indices) = {
                    if let Some(position) = state.model.positions.get(pos_idx) {
                        (
                            position.tag.clone(),
                            translation_vec3(&position.transform),
                            position.constraints.clone(),
                        )
                    } else {
                        (None, Vec3::ZERO, Vec::new())
                    }
                };
                
                // Editable tag field
                ui.label("Tag:");
                let mut tag_text = current_tag.unwrap_or_default();
                let response = ui.text_edit_singleline(&mut tag_text);
                if response.changed() {
                    state.model.positions[pos_idx].tag = if tag_text.is_empty() {
                        None
                    } else {
                        Some(tag_text)
                    };
                }
                
                ui.add_space(8.0);
                
                // Display position
                ui.label("Position:");
                ui.label(format!("X: {:.4}", trans.x));
                ui.label(format!("Y: {:.4}", trans.y));
                ui.label(format!("Z: {:.4}", trans.z));
                
                ui.add_space(8.0);
                
                // Show associated constraints
                ui.label(format!("Constraints: {}", constraint_indices.len()));
                for &constraint_idx in &constraint_indices {
                    if let Some(constraint) = state.model.constraints.get(constraint_idx) {
                        let constraint_tag = constraint
                            .tag
                            .as_deref()
                            .unwrap_or("Unnamed");
                        ui.label(format!("  • Constraint {constraint_idx}: {constraint_tag}"));
                    }
                }
            } else if let Some(constraint_idx) = state.selected_constraint {
                // Show constraint details
                ui.heading("Constraint Properties");
                ui.add_space(8.0);
                
                // Get the current tag and reference position index first
                let (current_tag, ref_pos_idx) = {
                    if let Some(constraint) = state.model.constraints.get(constraint_idx) {
                        (constraint.tag.clone(), constraint.reference)
                    } else {
                        (None, 0)
                    }
                };
                
                // Editable tag field
                ui.label("Tag:");
                let mut tag_text = current_tag.unwrap_or_default();
                let response = ui.text_edit_singleline(&mut tag_text);
                if response.changed() {
                    state.model.constraints[constraint_idx].tag = if tag_text.is_empty() {
                        None
                    } else {
                        Some(tag_text)
                    };
                }
                
                ui.add_space(8.0);
                
                // Show what it acts on
                ui.label("Acts on:");
                if let Some(ref_position) = state.model.positions.get(ref_pos_idx) {
                    let ref_tag = ref_position
                        .tag
                        .as_deref()
                        .map(|t| format!("{t} ({ref_pos_idx})"))
                        .unwrap_or_else(|| format!("Position {ref_pos_idx}"));
                    ui.label(format!("Reference: {ref_tag}"));
                } else {
                    ui.label(format!("Reference: Position {ref_pos_idx} (invalid)"));
                }
                
                ui.add_space(8.0);
                
                // Show operation type
                ui.label("Operation:");
                if let Some(constraint) = state.model.constraints.get(constraint_idx) {
                    let op_description = describe_operation(&constraint.position);
                    ui.label(op_description);
                }
            } else {
                // Nothing selected
                ui.heading("Properties");
                ui.add_space(8.0);
                ui.label("Select a position or constraint to view details.");
            }
        });
}

fn describe_operation(operation: &Operation) -> String {
    match operation {
        Operation::Translation(translation) => format!(
            "Translation (mag {:.3}, x:{}, y:{}, z:{})",
            translation.mag, translation.x, translation.y, translation.z
        ),
        Operation::Rotation(rotation) => format!(
            "Rotation (mag {:.3}, x:{}, y:{}, z:{})",
            rotation.mag, rotation.x, rotation.y, rotation.z
        ),
        Operation::Fixed() => "Fixed".to_string(),
    }
}

fn axis_material_color(axis: AxisKind, is_origin: bool) -> Color {
    let [r, g, b] = axis_base_rgb(axis, is_origin);
    Color::srgb(r, g, b)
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
