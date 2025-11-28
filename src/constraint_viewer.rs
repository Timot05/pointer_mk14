use bevy::input::mouse::{MouseMotion, MouseWheel};
use bevy::light::{NotShadowCaster, NotShadowReceiver};
use bevy::math::primitives::{Cuboid, Rectangle, Sphere};
use bevy::prelude::*;
use bevy::prelude::{AlphaMode, MessageReader};
use bevy::window::{WindowPlugin, WindowResolution};
use bevy_egui::{egui, EguiContexts, EguiPlugin, EguiPrimaryContextPass, PrimaryEguiContext};
use bevy_picking::prelude::{Click, MeshPickingPlugin, Pickable, Pointer};
use pointer_mk14::constraint::{build_five_bar_linkage, build_robot_leg, Operation, PointerTarget, PointerPosition};
use pointer_mk14::rigid_transform::RigidTransform;
use pointer_mk14::visual_model::VisualModel;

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
                handle_drag_start,
                handle_drag,
                handle_drag_end,
                sync_point_transforms,
                update_position_colors,
                update_worksheet_plane,
                update_constraint_lines,
                update_constraint_line_colors,
                handle_add_position_click,
                cleanup_position_visuals,
                draw_infinite_axes,
            ),
        )
        .add_systems(EguiPrimaryContextPass, draw_ui)
        .run();
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum InteractionMode {
    Normal,
    AddPoint,
    AddAxis,
    AddPlane,
    AddAxisSystem,
    AddConstraintWaitingReference,
    AddConstraintWaitingTarget,
    AddMultipleConstraintsWaitingReference,
    AddMultipleConstraintsWaitingTarget,
    SelectWorksheet,
}

#[derive(Resource)]
struct ConstraintSceneState {
    visual_model: VisualModel,
    camera_offset: Vec3,
    selected_position: Option<usize>,
    selected_constraint: Option<usize>,
    centroid: Vec3,
    dragging_position: Option<usize>,
    drag_plane_offset: f32,
    worksheet_position: Option<usize>,
    mode: InteractionMode,
    error_message: Option<String>,
    constraint_reference_position: Option<usize>,
    last_button_click_time: Option<f64>,
}

impl ConstraintSceneState {
    fn new() -> Self {
        let model = build_five_bar_linkage();
        // let model = build_robot_leg();
        let mut visual_model = VisualModel::from_model(model);
        // Solve the model initially so positions are placed correctly
        if let Err(err) = visual_model.solve() {
            eprintln!("Initial model solve failed: {err}");
        }
        let centroid = model_centroid_from_visual(&visual_model);
        Self {
            visual_model,
            camera_offset: Vec3::new(0.0, 0.0, 5.0),
            selected_position: None,
            selected_constraint: None,
            centroid,
            dragging_position: None,
            drag_plane_offset: 0.0,
            worksheet_position: None,
            mode: InteractionMode::Normal,
            error_message: None,
            constraint_reference_position: None,
            last_button_click_time: None,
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
        if let Err(err) = self.visual_model.solve() {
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
struct InfiniteAxis {
    point_index: usize,
    axis: AxisKind,
}

#[derive(Component)]
struct WorksheetPlane;

#[derive(Component)]
struct ConstraintLine {
    constraint_index: usize,
    reference_position: usize,
    target_position: usize,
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

fn rotation_quat(transform: &RigidTransform) -> Quat {
    let q = &transform.rotation;
    // Convert from (w, x, y, z) to Bevy's Quat which uses (x, y, z, w)
    Quat::from_xyzw(
        q.x.value() as f32,
        q.y.value() as f32,
        q.z.value() as f32,
        q.w.value() as f32,
    )
}

fn model_centroid_from_visual(visual_model: &VisualModel) -> Vec3 {
    let positions = visual_model.positions();
    if positions.is_empty() {
        return Vec3::ZERO;
    }
    let mut accum = Vec3::ZERO;
    for position in positions {
        accum += translation_vec3(&position.transform);
    }
    accum / positions.len() as f32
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
    let axis_thickness = (axis_length * 0.08).max(0.003);
    let plane_size = axis_length * 2.0;

    // Iterate through visual positions to get the type, then get the actual position data
    for (index, visual_pos) in state.visual_model.positions.iter().enumerate() {
        let position = &state.visual_model.positions()[visual_pos.position];
        let pos_translation = translation_vec3(&position.transform);
        let pos_rotation = rotation_quat(&position.transform);
        
        use pointer_mk14::visual_model::VisualPositionType;
        match visual_pos.position_type {
            VisualPositionType::Point => {
                // Point: Small sphere
                let radius = (axis_length * 0.15).max(0.005);
                let mesh = meshes.add(Mesh::from(Sphere::new(radius)));
                let base_color = Color::srgb(0.5, 0.8, 1.0).with_alpha(0.8);
                let material = materials.add(StandardMaterial {
                    base_color,
                    unlit: true,
                    alpha_mode: AlphaMode::Blend,
                    ..default()
                });
                commands.spawn((
                    Mesh3d(mesh),
                    MeshMaterial3d(material),
                    Transform {
                        translation: pos_translation,
                        rotation: pos_rotation,
                        scale: Vec3::ONE,
                    },
                    NotShadowCaster,
                    NotShadowReceiver,
                    PointVisualizer { index },
                    Pickable::default(),
                ));
            }
            VisualPositionType::Axis => {
                // Axis: Infinite dashed line (Z axis by default)
                // We'll use a marker component and draw it with Gizmos in a separate system
                let axis = AxisKind::Z;
                commands.spawn((
                    Transform {
                        translation: pos_translation,
                        rotation: pos_rotation,
                        scale: Vec3::ONE,
                    },
                    InfiniteAxis {
                        point_index: index,
                        axis,
                    },
                ));
            }
            VisualPositionType::Plane => {
                // Plane: Rectangle/plane
                let plane_mesh = meshes.add(Mesh::from(Rectangle::new(plane_size, plane_size)));
                let plane_material = materials.add(StandardMaterial {
                    base_color: Color::srgb(0.3, 0.7, 0.9).with_alpha(0.3),
                    unlit: true,
                    alpha_mode: AlphaMode::Blend,
                    cull_mode: None, // Make it visible from both sides
                    ..default()
                });
                commands.spawn((
                    Mesh3d(plane_mesh),
                    MeshMaterial3d(plane_material),
                    Transform {
                        translation: pos_translation,
                        rotation: pos_rotation,
                        scale: Vec3::ONE,
                    },
                    NotShadowCaster,
                    NotShadowReceiver,
                    PointVisualizer { index },
                    Pickable::default(),
                ));
            }
            VisualPositionType::AxisSystem => {
                // AxisSystem: All three axes (current behavior)
                // First spawn a small sphere at the origin
                let radius = (axis_length * 0.1).max(0.003);
                let mesh = meshes.add(Mesh::from(Sphere::new(radius)));
                let base_color = Color::srgb(0.5, 0.8, 1.0).with_alpha(0.8);
                let material = materials.add(StandardMaterial {
                    base_color,
                    unlit: true,
                    alpha_mode: AlphaMode::Blend,
                    ..default()
                });
                commands.spawn((
                    Mesh3d(mesh),
                    MeshMaterial3d(material),
                    Transform {
                        translation: pos_translation,
                        rotation: pos_rotation,
                        scale: Vec3::ONE,
                    },
                    NotShadowCaster,
                    NotShadowReceiver,
                    PointVisualizer { index },
                    Pickable::default(),
                ));

                // Then spawn all three axes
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
                    let axis_dir = axis.direction();
                    let offset = pos_rotation * axis_dir * (axis_length * 0.5);
                    commands.spawn((
                        Mesh3d(mesh_handle),
                        MeshMaterial3d(material_handle),
                        Transform {
                            translation: pos_translation + offset,
                            rotation: pos_rotation,
                            scale: Vec3::ONE,
                        },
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
    }
    
    // Create worksheet plane entity (will be positioned/updated by system)
    let worksheet_size = axis_length * 3.0; // Make it large enough to be visible
    let worksheet_mesh = meshes.add(Mesh::from(Rectangle::new(worksheet_size, worksheet_size)));
    let worksheet_material = materials.add(StandardMaterial {
        base_color: Color::srgb(0.3, 0.7, 0.9).with_alpha(0.2),
        unlit: true,
        alpha_mode: AlphaMode::Blend,
        cull_mode: None, // Make it visible from both sides
        ..default()
    });
    
    commands.spawn((
        Mesh3d(worksheet_mesh),
        MeshMaterial3d(worksheet_material),
        Transform::default(),
        NotShadowCaster,
        NotShadowReceiver,
        WorksheetPlane,
        Visibility::Hidden, // Hidden by default until worksheet_position is set
    ));
    
    // Constraint lines will be spawned/updated by the update_constraint_lines system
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
    for event in click_events.read() {
        if let Ok(marker) = point_visuals.get(event.entity) {
            // If we're in worksheet selection mode, set the worksheet position
            match state.mode {
                InteractionMode::SelectWorksheet => {
                    state.worksheet_position = Some(marker.index);
                    state.mode = InteractionMode::Normal;
                    state.error_message = None; // Clear any errors
                }
                InteractionMode::AddConstraintWaitingReference | InteractionMode::AddMultipleConstraintsWaitingReference => {
                    // First click: set reference position
                    state.constraint_reference_position = Some(marker.index);
                    if state.mode == InteractionMode::AddConstraintWaitingReference {
                        state.mode = InteractionMode::AddConstraintWaitingTarget;
                    } else {
                        state.mode = InteractionMode::AddMultipleConstraintsWaitingTarget;
                    }
                    state.error_message = None;
                }
                InteractionMode::AddConstraintWaitingTarget | InteractionMode::AddMultipleConstraintsWaitingTarget => {
                    // Second click: create constraint and add to target position
                    if let Some(ref_pos) = state.constraint_reference_position {
                        // Get operation from selected constraint as template, or use default
                        use pointer_mk14::constraint::{Operation, TranslationConstraint, RotationConstraint};
                        let operation = if let Some(template_idx) = state.selected_constraint {
                            if let Some(template_constraint) = state.visual_model.get_constraint(template_idx) {
                                // Clone the operation from template
                                match &template_constraint.position {
                                    Operation::Translation(t) => Operation::Translation(TranslationConstraint {
                                        x: t.x,
                                        y: t.y,
                                        z: t.z,
                                        mag: t.mag,
                                    }),
                                    Operation::Rotation(r) => Operation::Rotation(RotationConstraint {
                                        x: r.x,
                                        y: r.y,
                                        z: r.z,
                                        mag: r.mag,
                                    }),
                                    Operation::Fixed() => Operation::Fixed(),
                                }
                            } else {
                                // Default operation
                                Operation::Translation(TranslationConstraint {
                                    x: false,
                                    y: false,
                                    z: false,
                                    mag: 0.1,
                                })
                            }
                        } else {
                            // Default operation
                            Operation::Translation(TranslationConstraint {
                                x: false,
                                y: false,
                                z: false,
                                mag: 0.1,
                            })
                        };
                        
                        // Create new constraint with reference position
                        let new_constraint_idx = state.visual_model.add_constraint(None, ref_pos, operation);
                        
                        // Add constraint to target position
                        if let Some(position) = state.visual_model.get_position_mut(marker.index) {
                            if !position.constraints.contains(&new_constraint_idx) {
                                position.constraints.push(new_constraint_idx);
                                state.define_selected_constraint(new_constraint_idx);
                                state.resolve();
                                
                                // Exit single constraint mode, stay in multiple mode
                                if state.mode == InteractionMode::AddConstraintWaitingTarget {
                                    state.mode = InteractionMode::Normal;
                                    state.constraint_reference_position = None;
                                } else {
                                    // Reset to waiting for reference for next constraint
                                    state.mode = InteractionMode::AddMultipleConstraintsWaitingReference;
                                    state.constraint_reference_position = None;
                                }
                            } else {
                                state.error_message = Some("Position already has this constraint.".to_string());
                            }
                        }
                    } else {
                        state.error_message = Some("No reference position set.".to_string());
                        state.mode = InteractionMode::Normal;
                    }
                }
                _ => {
            state.define_selected_position(marker.index);
            // Don't start dragging on click - we'll handle that separately
                }
            }
        }
    }
}

fn handle_drag_start(
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    mut state: ResMut<ConstraintSceneState>,
    windows: Query<&Window>,
    camera_query: Query<(&Camera, &GlobalTransform), With<OrbitCamera>>,
    point_visuals: Query<&PointVisualizer>,
    point_transforms: Query<&Transform, (With<PointVisualizer>, Without<Camera>)>,
) {
    // Don't start dragging if we're in a special mode
    if state.mode != InteractionMode::Normal {
        return;
    }
    // Start dragging on left mouse button press if clicking on a position
    if mouse_buttons.just_pressed(MouseButton::Left) && state.dragging_position.is_none() {
        if let Ok(window) = windows.single() {
            if let Some(cursor_pos) = window.cursor_position() {
                if let Ok((camera, camera_transform)) = camera_query.single() {
                    if let Ok(ray) = camera.viewport_to_world(camera_transform, cursor_pos) {
                        // Find the closest position sphere
                        let mut closest_dist = f32::MAX;
                        let mut closest_pos_idx = None;
                        
                        let ray_dir = *ray.direction;
                        for (marker, transform) in point_visuals.iter().zip(point_transforms.iter()) {
                            let sphere_pos = transform.translation;
                            let to_sphere = sphere_pos - ray.origin;
                            let t = to_sphere.dot(ray_dir);
                            if t > 0.0 {
                                let closest_point = ray.origin + ray_dir * t;
                                let dist = (closest_point - sphere_pos).length();
                                if dist < closest_dist && dist < 0.1 {
                                    closest_dist = dist;
                                    closest_pos_idx = Some(marker.index);
                                }
                            }
                        }
                        
                        if let Some(pos_idx) = closest_pos_idx {
                            if pos_idx > 0 {
                                // Don't drag the origin (index 0)
                                state.dragging_position = Some(pos_idx);
                                // Calculate initial distance from camera to position for drag plane
                                if let Some(position) = state.visual_model.get_position(pos_idx) {
                                    let pos_world = translation_vec3(&position.transform);
                                    let to_pos = pos_world - ray.origin;
                                    state.drag_plane_offset = to_pos.dot(ray_dir);
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

fn handle_drag(
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    mut state: ResMut<ConstraintSceneState>,
    windows: Query<&Window>,
    camera_query: Query<(&Camera, &GlobalTransform), With<OrbitCamera>>,
) {
    if let Some(pos_idx) = state.dragging_position {
        if mouse_buttons.pressed(MouseButton::Left) {
            if let Ok(window) = windows.single() {
                if let Some(cursor_pos) = window.cursor_position() {
                    if let Ok((camera, camera_transform)) = camera_query.single() {
                        if let Ok(ray) = camera.viewport_to_world(camera_transform, cursor_pos) {
                            // Calculate new position on the drag plane
                            let ray_dir = *ray.direction;
                            let new_pos = ray.origin + ray_dir * state.drag_plane_offset;
                            
                            // Check if position actually changed (avoid unnecessary solves)
                            let mut position_changed = false;
                            if let Some(position) = state.visual_model.get_position(pos_idx) {
                                let current_pos = translation_vec3(&position.transform);
                                if (current_pos - new_pos).length_squared() > 1e-6 {
                                    position_changed = true;
                                }
                            }
                            
                            // Use set_pointer_target to guide the position to the new location
                            if position_changed {
                                state.visual_model.set_pointer_target(PointerTarget {
                                    pointer_position: PointerPosition::TransPointer(
                                        new_pos.x as f64,
                                        new_pos.y as f64,
                                        new_pos.z as f64,
                                    ),
                                    target_position: pos_idx,
                                });
                                state.resolve();
                            }
                        }
                    }
                }
            }
        }
    }
}

fn handle_drag_end(
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    mut state: ResMut<ConstraintSceneState>,
) {
    if state.dragging_position.is_some() && mouse_buttons.just_released(MouseButton::Left) {
        state.dragging_position = None;
        // Clear the pointer target when dragging ends
        state.visual_model.clear_pointer_target();
        // Re-solve the model after dragging to settle into final position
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
        if let Some(point) = state.visual_model.get_position(marker.index) {
            transform.translation = translation_vec3(&point.transform);
            transform.rotation = rotation_quat(&point.transform);
        }
    }
    for (axis_marker, mut transform) in queries.p1().iter_mut() {
        if let Some(point) = state.visual_model.get_position(axis_marker.point_index) {
            let origin = translation_vec3(&point.transform);
            let rotation = rotation_quat(&point.transform);
            // Rotate the axis direction by the position's rotation
            let axis_dir = axis_marker.axis.direction();
            let offset = rotation * axis_dir * (axis_marker.length * 0.5);
            transform.translation = origin + offset;
            transform.rotation = rotation;
        }
    }
}

fn cleanup_position_visuals(
    state: Res<ConstraintSceneState>,
    mut commands: Commands,
    point_visuals: Query<(Entity, &PointVisualizer)>,
    point_axes: Query<(Entity, &PointAxis)>,
    infinite_axes: Query<(Entity, &InfiniteAxis)>,
) {
    // Build a set of valid position indices
    let valid_indices: std::collections::HashSet<usize> = 
        (0..state.visual_model.positions().len()).collect();
    
    // Despawn visualizers for positions that no longer exist
    for (entity, visualizer) in point_visuals.iter() {
        if !valid_indices.contains(&visualizer.index) {
            commands.entity(entity).despawn();
        }
    }
    
    // Despawn axes for positions that no longer exist
    for (entity, axis) in point_axes.iter() {
        if !valid_indices.contains(&axis.point_index) {
            commands.entity(entity).despawn();
        }
    }
    
    // Despawn infinite axes for positions that no longer exist
    for (entity, axis) in infinite_axes.iter() {
        if !valid_indices.contains(&axis.point_index) {
            commands.entity(entity).despawn();
        }
    }
}

fn update_position_colors(
    state: Res<ConstraintSceneState>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    point_visuals: Query<(&PointVisualizer, &MeshMaterial3d<StandardMaterial>)>,
) {
    // Update colors based on selection - run whenever state changes (including selection changes)
    for (marker, material_handle) in point_visuals.iter() {
        if let Some(material) = materials.get_mut(&material_handle.0) {
            let is_selected = state.selected_position == Some(marker.index);
            let target_color = if is_selected {
                // Selected color: brighter, more saturated orange
                Color::srgb(1.0, 0.6, 0.2).with_alpha(0.9)
            } else {
                // Default color: blue
                Color::srgb(0.5, 0.8, 1.0).with_alpha(0.8)
            };
            // Only update if color changed to avoid unnecessary work
            if material.base_color != target_color {
                material.base_color = target_color;
            }
        }
    }
}

fn update_worksheet_plane(
    state: Res<ConstraintSceneState>,
    mut worksheet_query: Query<(&mut Transform, &mut Visibility), With<WorksheetPlane>>,
) {
    if let Ok((mut transform, mut visibility)) = worksheet_query.single_mut() {
        if let Some(worksheet_pos_idx) = state.worksheet_position {
            if let Some(position) = state.visual_model.get_position(worksheet_pos_idx) {
                // Show the plane
                *visibility = Visibility::Visible;
                
                // Position the plane at the worksheet position
                let pos_translation = translation_vec3(&position.transform);
                let pos_rotation = rotation_quat(&position.transform);
                
                // The plane should be in the XY plane of the position's local coordinate system
                // Rectangle is created in the XY plane by default, so we just need to apply the position's transform
                transform.translation = pos_translation;
                transform.rotation = pos_rotation;
            } else {
                // Invalid position index, hide the plane
                *visibility = Visibility::Hidden;
            }
        } else {
            // No worksheet position set, hide the plane
            *visibility = Visibility::Hidden;
        }
    }
}

fn update_constraint_lines(
    state: Res<ConstraintSceneState>,
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut existing_lines: Query<(Entity, &ConstraintLine, &mut Transform)>,
) {
    // Build a set of expected constraint lines: (constraint_index, reference_position, target_position)
    let mut expected_lines: Vec<(usize, usize, usize)> = Vec::new();
    
    for (constraint_idx, constraint) in state.visual_model.constraints().iter().enumerate() {
        let ref_pos = constraint.reference;
        
        // Find all positions that have this constraint
        for (target_pos_idx, position) in state.visual_model.positions().iter().enumerate() {
            if position.constraints.contains(&constraint_idx) {
                expected_lines.push((constraint_idx, ref_pos, target_pos_idx));
            }
        }
    }
    
    // Create a map of existing lines by their key
    let mut existing_map: std::collections::HashMap<(usize, usize, usize), Entity> = std::collections::HashMap::new();
    for (entity, line, _) in existing_lines.iter() {
        let key = (line.constraint_index, line.reference_position, line.target_position);
        existing_map.insert(key, entity);
    }
    
    // Remove lines that are no longer needed
    for (key, entity) in &existing_map {
        if !expected_lines.contains(key) {
            commands.entity(*entity).despawn();
        }
    }
    
    // Update transforms for existing lines
    for (_, line, mut transform) in existing_lines.iter_mut() {
        let key = (line.constraint_index, line.reference_position, line.target_position);
        if expected_lines.contains(&key) {
            if let (Some(ref_pos_data), Some(target_pos_data)) = (
                state.visual_model.get_position(line.reference_position),
                state.visual_model.get_position(line.target_position),
            ) {
                let ref_translation = translation_vec3(&ref_pos_data.transform);
                let target_translation = translation_vec3(&target_pos_data.transform);
                
                let direction = target_translation - ref_translation;
                let distance = direction.length();
                
                if distance > 1e-6 {
                    let midpoint = (ref_translation + target_translation) * 0.5;
                    let rotation = Quat::from_rotation_arc(Vec3::Z, direction.normalize());
                    
                    transform.translation = midpoint;
                    transform.rotation = rotation;
                    transform.scale = Vec3::new(0.025, 0.025, distance);
                }
            }
        }
    }
    
    // Add new lines that should exist
    for (constraint_idx, ref_pos, target_pos) in &expected_lines {
        let key = (*constraint_idx, *ref_pos, *target_pos);
        
        if !existing_map.contains_key(&key) {
            // Need to spawn a new line
            if let (Some(ref_pos_data), Some(target_pos_data)) = (
                state.visual_model.get_position(*ref_pos),
                state.visual_model.get_position(*target_pos),
            ) {
                let ref_translation = translation_vec3(&ref_pos_data.transform);
                let target_translation = translation_vec3(&target_pos_data.transform);
                
                let direction = target_translation - ref_translation;
                let distance = direction.length();
                
                if distance > 1e-6 {
                    let midpoint = (ref_translation + target_translation) * 0.5;
                    let rotation = Quat::from_rotation_arc(Vec3::Z, direction.normalize());
                    
                    // Create a visible cylinder mesh for the line
                    let line_thickness = 0.025;
                    let line_mesh = meshes.add(Mesh::from(Cuboid::new(
                        line_thickness,
                        line_thickness,
                        distance,
                    )));
                    
                    // Color based on constraint selection
                    let is_selected = state.selected_constraint == Some(*constraint_idx);
                    let line_color = if is_selected {
                        Color::srgb(1.0, 0.7, 0.0).with_alpha(0.95) // Bright orange for selected
                    } else {
                        Color::srgb(0.4, 0.6, 1.0).with_alpha(0.85) // More vibrant blue for unselected
                    };
                    
                    let line_material = materials.add(StandardMaterial {
                        base_color: line_color,
                        unlit: true,
                        alpha_mode: AlphaMode::Blend,
                        ..default()
                    });
                    
                    commands.spawn((
                        Mesh3d(line_mesh),
                        MeshMaterial3d(line_material),
                        Transform {
                            translation: midpoint,
                            rotation,
                            scale: Vec3::new(0.025, 0.025, distance),
                        },
                        NotShadowCaster,
                        NotShadowReceiver,
                        ConstraintLine {
                            constraint_index: *constraint_idx,
                            reference_position: *ref_pos,
                            target_position: *target_pos,
                        },
                    ));
                }
            }
        }
    }
}

fn update_constraint_line_colors(
    state: Res<ConstraintSceneState>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    constraint_lines: Query<(&ConstraintLine, &MeshMaterial3d<StandardMaterial>)>,
) {
    for (line, material_handle) in constraint_lines.iter() {
        if let Some(material) = materials.get_mut(&material_handle.0) {
            let is_selected = state.selected_constraint == Some(line.constraint_index);
            let target_color = if is_selected {
                Color::srgb(1.0, 0.7, 0.0).with_alpha(0.95) // Bright orange for selected
            } else {
                Color::srgb(0.4, 0.6, 1.0).with_alpha(0.85) // More vibrant blue for unselected
            };
            
            // Only update if color changed to avoid unnecessary work
            if material.base_color != target_color {
                material.base_color = target_color;
            }
        }
    }
}

fn handle_add_position_click(
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    mut state: ResMut<ConstraintSceneState>,
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    windows: Query<&Window>,
    camera_query: Query<(&Camera, &GlobalTransform), With<OrbitCamera>>,
    worksheet_query: Query<&Transform, (With<WorksheetPlane>, Without<Camera>)>,
) {
    // Only handle clicks when in add position mode
    let position_type = match state.mode {
        InteractionMode::AddPoint | InteractionMode::AddAxis | InteractionMode::AddPlane | InteractionMode::AddAxisSystem => {
            state.mode
        }
        _ => return,
    };
    
    // Only handle left mouse button clicks
    if !mouse_buttons.just_pressed(MouseButton::Left) {
        return;
    }
    
    // Need a worksheet position to define the plane
    let Some(_worksheet_pos_idx) = state.worksheet_position else {
        state.error_message = Some("No worksheet position set. Please select a worksheet position first.".to_string());
        return; // Stay in add position mode
    };
    
    // Get the worksheet plane transform
    let Ok(worksheet_transform) = worksheet_query.single() else {
        state.error_message = Some("Worksheet plane not found.".to_string());
        return; // Stay in add position mode
    };
    
    // Get camera and cursor position
    let Ok(window) = windows.single() else {
        return;
    };
    let Some(cursor_pos) = window.cursor_position() else {
        return;
    };
    let Ok((camera, camera_transform)) = camera_query.single() else {
        return;
    };
    let Ok(ray) = camera.viewport_to_world(camera_transform, cursor_pos) else {
        return;
    };
    
    // Calculate ray-plane intersection
    // The worksheet plane is in the XY plane of the worksheet position's local coordinate system
    // In world space, the plane normal is the Z axis of the worksheet transform
    let plane_normal = worksheet_transform.rotation * Vec3::Z;
    let plane_point = worksheet_transform.translation;
    
    let ray_origin = ray.origin;
    let ray_dir = *ray.direction;
    
    // Ray-plane intersection: t = (plane_point - ray_origin).dot(plane_normal) / ray_dir.dot(plane_normal)
    let denom = ray_dir.dot(plane_normal);
    
    if denom.abs() < 1e-6 {
        // Ray is parallel to plane
        state.error_message = Some("Mouse ray does not intersect the worksheet plane.".to_string());
        return; // Stay in add position mode
    }
    
    let t = (plane_point - ray_origin).dot(plane_normal) / denom;
    
    if t < 0.0 {
        // Intersection is behind the camera
        state.error_message = Some("Mouse ray does not intersect the worksheet plane.".to_string());
        return; // Stay in add position mode
    }
    
    // Calculate intersection point
    let intersection_point = ray_origin + ray_dir * t;
    
    // Add the position at the intersection point
    use pointer_mk14::rigid_transform::RigidTransform;
    use pointer_mk14::dual::Dual;
    use pointer_mk14::translation::Translation as DualTranslation;
    
    // Create a transform at the intersection point with identity rotation
    let new_translation = DualTranslation::make(
        Dual::constant(intersection_point.x as f64),
        Dual::constant(intersection_point.y as f64),
        Dual::constant(intersection_point.z as f64),
    );
    let new_transform = RigidTransform::new(
        pointer_mk14::quaternion::Quaternion::identity(),
        new_translation,
    );
    
    // Add the position based on the mode
    let new_idx = match position_type {
        InteractionMode::AddPoint => state.visual_model.add_point(new_transform),
        InteractionMode::AddAxis => state.visual_model.add_axis(new_transform),
        InteractionMode::AddPlane => state.visual_model.add_plane(new_transform),
        InteractionMode::AddAxisSystem => state.visual_model.add_axis_system(new_transform),
        _ => unreachable!(),
    };
    
    // Spawn visual entities for the new position based on type
    let axis_length = state.centroid.length().max(0.1);
    let axis_thickness = (axis_length * 0.08).max(0.003);
    let plane_size = axis_length * 2.0;
    let pos_translation = intersection_point;
    let pos_rotation = Quat::IDENTITY; // New positions start with identity rotation
    
    match position_type {
        InteractionMode::AddPoint => {
            // Point: Small sphere
            let radius = (axis_length * 0.15).max(0.005);
            let mesh = meshes.add(Mesh::from(Sphere::new(radius)));
            let base_color = Color::srgb(0.5, 0.8, 1.0).with_alpha(0.8);
            let material = materials.add(StandardMaterial {
                base_color,
                unlit: true,
                alpha_mode: AlphaMode::Blend,
                ..default()
            });
            commands.spawn((
                Mesh3d(mesh),
                MeshMaterial3d(material),
                Transform {
                    translation: pos_translation,
                    rotation: pos_rotation,
                    scale: Vec3::ONE,
                },
                NotShadowCaster,
                NotShadowReceiver,
                PointVisualizer { index: new_idx },
                Pickable::default(),
            ));
        }
        InteractionMode::AddAxis => {
            // Axis: Infinite dashed line (Z axis)
            let axis = AxisKind::Z;
            commands.spawn((
                Transform {
                    translation: pos_translation,
                    rotation: pos_rotation,
                    scale: Vec3::ONE,
                },
                InfiniteAxis {
                    point_index: new_idx,
                    axis,
                },
            ));
        }
        InteractionMode::AddPlane => {
            // Plane: Rectangle/plane
            let plane_mesh = meshes.add(Mesh::from(Rectangle::new(plane_size, plane_size)));
            let plane_material = materials.add(StandardMaterial {
                base_color: Color::srgb(0.3, 0.7, 0.9).with_alpha(0.3),
                unlit: true,
                alpha_mode: AlphaMode::Blend,
                cull_mode: None,
                ..default()
            });
            commands.spawn((
                Mesh3d(plane_mesh),
                MeshMaterial3d(plane_material),
                Transform {
                    translation: pos_translation,
                    rotation: pos_rotation,
                    scale: Vec3::ONE,
                },
                NotShadowCaster,
                NotShadowReceiver,
                PointVisualizer { index: new_idx },
                Pickable::default(),
            ));
        }
        InteractionMode::AddAxisSystem => {
            // AxisSystem: Small sphere + all three axes
            let radius = (axis_length * 0.1).max(0.003);
            let mesh = meshes.add(Mesh::from(Sphere::new(radius)));
            let base_color = Color::srgb(0.5, 0.8, 1.0).with_alpha(0.8);
            let material = materials.add(StandardMaterial {
                base_color,
                unlit: true,
                alpha_mode: AlphaMode::Blend,
                ..default()
            });
            commands.spawn((
                Mesh3d(mesh),
                MeshMaterial3d(material),
                Transform {
                    translation: pos_translation,
                    rotation: pos_rotation,
                    scale: Vec3::ONE,
                },
                NotShadowCaster,
                NotShadowReceiver,
                PointVisualizer { index: new_idx },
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
                let axis_dir = axis.direction();
                let offset = pos_rotation * axis_dir * (axis_length * 0.5);
                commands.spawn((
                    Mesh3d(mesh_handle),
                    MeshMaterial3d(material_handle),
                    Transform {
                        translation: pos_translation + offset,
                        rotation: pos_rotation,
                        scale: Vec3::ONE,
                    },
                    NotShadowCaster,
                    NotShadowReceiver,
                    PointAxis {
                        point_index: new_idx,
                        axis,
                        length: axis_length,
                    },
                    Pickable::default(),
                ));
            }
        }
        _ => unreachable!(),
    }
    
    state.define_selected_position(new_idx);
    state.resolve();
    // Stay in add position mode so user can add more positions
}

fn draw_infinite_axes(
    mut gizmos: Gizmos,
    state: Res<ConstraintSceneState>,
    infinite_axes: Query<(&InfiniteAxis, &GlobalTransform)>,
) {
    const INFINITE_LENGTH: f32 = 1000.0; // Very long line, effectively infinite
    
    for (axis_comp, _transform) in infinite_axes.iter() {
        if let Some(position) = state.visual_model.get_position(axis_comp.point_index) {
            let pos_translation = translation_vec3(&position.transform);
            let pos_rotation = rotation_quat(&position.transform);
            
            // Get the axis direction in world space
            let axis_dir_world = pos_rotation * axis_comp.axis.direction();
            
            // Draw dashed infinite line in both directions
            let color = axis_material_color(axis_comp.axis, false);
            const DASH_LENGTH: f32 = 0.1;
            const GAP_LENGTH: f32 = 0.05;
            
            // Draw positive direction with dashes
            let mut current_pos = pos_translation;
            let mut t = 0.0;
            while t < INFINITE_LENGTH {
                let segment_end = current_pos + axis_dir_world * DASH_LENGTH.min(INFINITE_LENGTH - t);
                gizmos.line(current_pos, segment_end, color);
                current_pos = segment_end + axis_dir_world * GAP_LENGTH;
                t += DASH_LENGTH + GAP_LENGTH;
            }
            
            // Draw negative direction with dashes
            let mut current_pos = pos_translation;
            let mut t = 0.0;
            while t < INFINITE_LENGTH {
                let segment_end = current_pos - axis_dir_world * DASH_LENGTH.min(INFINITE_LENGTH - t);
                gizmos.line(current_pos, segment_end, color);
                current_pos = segment_end - axis_dir_world * GAP_LENGTH;
                t += DASH_LENGTH + GAP_LENGTH;
            }
        }
    }
}

fn draw_ui(
    mut contexts: EguiContexts,
    mut state: ResMut<ConstraintSceneState>,
    mut commands: Commands,
    point_visuals: Query<(Entity, &PointVisualizer)>,
    point_axes: Query<(Entity, &PointAxis)>,
) {
    let Ok(ctx) = contexts.ctx_mut() else {
        return;
    };
    egui::SidePanel::left("constraint-panel")
        .default_width(260.0)
        .show(ctx, |ui| {
            ui.heading("Positions");
            ui.add_space(8.0);
            let mut positions_to_remove = Vec::new();
            for idx in 0..state.visual_model.positions().len() {
                ui.horizontal(|ui| {
                    let name = {
                    let position = &state.visual_model.positions()[idx];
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
                    // Only show remove button for non-origin positions
                    if idx > 0 {
                        if ui.small_button("×").clicked() {
                            positions_to_remove.push(idx);
                        }
                    }
                });
                ui.add_space(4.0);
            }
            // Handle position removals
            for &idx in &positions_to_remove {
                if {
                    state.visual_model.remove_position(idx);
                    true // VisualModel.remove_position doesn't return bool, but we can assume success if index is valid
                } {
                    // Despawn visual entities for the removed position
                    for (entity, visualizer) in point_visuals.iter() {
                        if visualizer.index == idx {
                            commands.entity(entity).despawn();
                        } else if visualizer.index > idx {
                            // Update index for positions that shifted down
                            commands.entity(entity).insert(PointVisualizer {
                                index: visualizer.index - 1,
                            });
                        }
                    }
                    
                    // Despawn axis entities for the removed position
                    for (entity, axis) in point_axes.iter() {
                        if axis.point_index == idx {
                            commands.entity(entity).despawn();
                        } else if axis.point_index > idx {
                            // Update index for positions that shifted down
                            commands.entity(entity).insert(PointAxis {
                                point_index: axis.point_index - 1,
                                axis: axis.axis,
                                length: axis.length,
                            });
                        }
                    }
                    
                    // Update selection if needed
                    if state.selected_position == Some(idx) {
                        state.selected_position = None;
                    } else if let Some(selected) = state.selected_position {
                        if selected > idx {
                            state.selected_position = Some(selected - 1);
                        }
                    }
                    
                    // Update worksheet position if needed
                    if state.worksheet_position == Some(idx) {
                        state.worksheet_position = None;
                    } else if let Some(ws_pos) = state.worksheet_position {
                        if ws_pos > idx {
                            state.worksheet_position = Some(ws_pos - 1);
                        }
                    }
                    
                    state.resolve();
                }
            }
            ui.add_space(12.0);
            ui.separator();
            ui.heading("Constraints");
            ui.add_space(8.0);
            let mut constraints_to_remove = Vec::new();
            for idx in 0..state.visual_model.constraints().len() {
                ui.horizontal(|ui| {
                let tag = {
                    let constraint = &state.visual_model.constraints()[idx];
                    constraint.tag.clone()
                }.unwrap_or_else(|| format!("{idx}"));
                let selected = state.selected_constraint == Some(idx);
                if ui.selectable_label(selected, format!("Constraint {idx}: {tag}")).clicked() {
                    state.define_selected_constraint(idx);
                }
                    if ui.small_button("×").clicked() {
                        constraints_to_remove.push(idx);
                    }
                });
                ui.add_space(6.0);
            }
            // Handle constraint removals
            for &idx in &constraints_to_remove {
                if state.visual_model.remove_constraint(idx) {
                    // Update selection if needed
                    if state.selected_constraint == Some(idx) {
                        state.selected_constraint = None;
                    } else if let Some(selected) = state.selected_constraint {
                        if selected > idx {
                            state.selected_constraint = Some(selected - 1);
                        }
                    }
                    state.resolve();
                }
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
                let (current_tag, trans, rot, constraint_indices) = {
                    if let Some(position) = state.visual_model.get_position(pos_idx) {
                        (
                            position.tag.clone(),
                            translation_vec3(&position.transform),
                            rotation_quat(&position.transform),
                            position.constraints.clone(),
                        )
                    } else {
                        (None, Vec3::ZERO, Quat::IDENTITY, Vec::new())
                    }
                };
                
                // Editable tag field
                ui.label("Tag:");
                let mut tag_text = current_tag.unwrap_or_default();
                let response = ui.text_edit_singleline(&mut tag_text);
                if response.changed() {
                    if let Some(position) = state.visual_model.get_position_mut(pos_idx) {
                        position.tag = if tag_text.is_empty() {
                            None
                        } else {
                            Some(tag_text)
                        };
                    }
                }
                
                ui.add_space(8.0);
                
                // Display position
                ui.label("Translation:");
                ui.label(format!("X: {:.4}", trans.x));
                ui.label(format!("Y: {:.4}", trans.y));
                ui.label(format!("Z: {:.4}", trans.z));
                
                ui.add_space(8.0);
                
                // Display rotation
                ui.label("Rotation:");
                let euler = rot.to_euler(bevy::math::EulerRot::XYZ);
                ui.label(format!("X (pitch): {:.4}°", euler.0.to_degrees()));
                ui.label(format!("Y (yaw): {:.4}°", euler.1.to_degrees()));
                ui.label(format!("Z (roll): {:.4}°", euler.2.to_degrees()));
                ui.add_space(4.0);
                // Also show quaternion components
                ui.label("Quaternion:");
                ui.label(format!("W: {:.4}", rot.w));
                ui.label(format!("X: {:.4}", rot.x));
                ui.label(format!("Y: {:.4}", rot.y));
                ui.label(format!("Z: {:.4}", rot.z));
                
                ui.add_space(8.0);
                ui.separator();
                ui.add_space(8.0);
                
                // Constraints section
                ui.label(format!("Constraints ({})", constraint_indices.len()));
                ui.add_space(4.0);
                
                // Add constraint dropdown
                let available_constraints: Vec<(usize, String)> = state.visual_model.constraints()
                    .iter()
                    .enumerate()
                    .filter(|(idx, _)| !constraint_indices.contains(idx))
                    .map(|(idx, constraint)| {
                        let tag = constraint
                            .tag
                            .as_deref()
                            .unwrap_or("Unnamed");
                        (idx, format!("Constraint {idx}: {tag}"))
                    })
                    .collect();
                
                if !available_constraints.is_empty() {
                    egui::ComboBox::from_id_source("add_constraint")
                        .selected_text("Add constraint...")
                        .show_ui(ui, |ui| {
                            for (constraint_idx, name) in &available_constraints {
                                if ui.selectable_label(false, name.as_str()).clicked() {
                                    // Add the constraint when clicked
                                    if let Some(position) = state.visual_model.get_position_mut(pos_idx) {
                                        if !position.constraints.contains(constraint_idx) {
                                            position.constraints.push(*constraint_idx);
                                            state.resolve();
                                        }
                                    }
                                }
                            }
                        });
                } else {
                    ui.label("No available constraints to add");
                }
                
                ui.add_space(8.0);
                
                // List of assigned constraints with remove buttons
                let mut constraints_to_remove = Vec::new();
                for &constraint_idx in &constraint_indices {
                    ui.horizontal(|ui| {
                        if let Some(constraint) = state.visual_model.get_constraint(constraint_idx) {
                            let constraint_tag = constraint
                                .tag
                                .as_deref()
                                .unwrap_or("Unnamed");
                            ui.label(format!("Constraint {constraint_idx}: {constraint_tag}"));
                        } else {
                            ui.label(format!("Constraint {constraint_idx} (invalid)"));
                        }
                        if ui.small_button("×").clicked() {
                            constraints_to_remove.push(constraint_idx);
                        }
                    });
                    ui.add_space(2.0);
                }
                
                // Handle constraint removals
                for &constraint_idx in &constraints_to_remove {
                    if let Some(position) = state.visual_model.get_position_mut(pos_idx) {
                        position.constraints.retain(|&idx| idx != constraint_idx);
                        state.resolve();
                    }
                }
            } else if let Some(constraint_idx) = state.selected_constraint {
                // Show constraint details
                ui.heading("Constraint Properties");
                    ui.add_space(8.0);
                    
                // Extract constraint data first to avoid borrow conflicts
                use pointer_mk14::constraint::{TranslationConstraint, RotationConstraint};
                let (current_tag, current_ref, current_op) = {
                    if let Some(constraint) = state.visual_model.get_constraint(constraint_idx) {
                        let op_clone = match &constraint.position {
                            Operation::Translation(t) => Operation::Translation(TranslationConstraint {
                                x: t.x,
                                y: t.y,
                                z: t.z,
                                mag: t.mag,
                            }),
                            Operation::Rotation(r) => Operation::Rotation(RotationConstraint {
                                x: r.x,
                                y: r.y,
                                z: r.z,
                                mag: r.mag,
                            }),
                            Operation::Fixed() => Operation::Fixed(),
                        };
                        (
                            constraint.tag.clone(),
                            constraint.reference,
                            op_clone,
                        )
                    } else {
                        ui.label("Constraint not found");
                        return;
                    }
                };
                
                // Store original values for comparison
                let original_tag = current_tag.clone();
                let original_ref = current_ref;
                let original_op = match &current_op {
                    Operation::Translation(t) => Operation::Translation(TranslationConstraint {
                        x: t.x,
                        y: t.y,
                        z: t.z,
                        mag: t.mag,
                    }),
                    Operation::Rotation(r) => Operation::Rotation(RotationConstraint {
                        x: r.x,
                        y: r.y,
                        z: r.z,
                        mag: r.mag,
                    }),
                    Operation::Fixed() => Operation::Fixed(),
                };
                
                // Prepare reference position names
                let ref_names: Vec<String> = state.visual_model.positions()
                    .iter()
                    .enumerate()
                    .map(|(idx, pos)| {
                        pos.tag
                            .as_deref()
                            .map(|t| format!("{t} ({idx})"))
                            .unwrap_or_else(|| format!("Position {idx}"))
                    })
                    .collect();
                
                let mut needs_resolve = false;
                let mut new_tag = current_tag;
                let mut new_ref = current_ref;
                let mut new_op = current_op;
                
                // Editable tag field
                    ui.label("Tag:");
                let mut tag_text = new_tag.clone().unwrap_or_default();
                    let response = ui.text_edit_singleline(&mut tag_text);
                if response.changed() {
                    new_tag = if tag_text.is_empty() {
                        None
                    } else {
                        Some(tag_text)
                    };
                }
                
                ui.add_space(8.0);
                
                // Editable reference position (acts on)
                ui.label("Acts on:");
                let ref_display = if new_ref < ref_names.len() {
                    ref_names[new_ref].clone()
                            } else {
                    format!("Position {new_ref} (invalid)")
                };
                egui::ComboBox::from_id_source("ref_position")
                    .selected_text(ref_display)
                    .show_ui(ui, |ui| {
                        for (idx, name) in ref_names.iter().enumerate() {
                            if ui.selectable_value(&mut new_ref, idx, name.as_str()).clicked() {
                                needs_resolve = true;
                            }
                        }
                    });
                
                ui.add_space(8.0);
                
                // Operation type dropdown
                ui.label("Operation:");
                let current_op_type = match &new_op {
                    Operation::Translation(_) => "Translation",
                    Operation::Rotation(_) => "Rotation",
                    Operation::Fixed() => "Fixed",
                };
                
                let mut selected_op = current_op_type;
                egui::ComboBox::from_id_source("operation_type")
                    .selected_text(selected_op)
                    .show_ui(ui, |ui| {
                        if ui.selectable_label(selected_op == "Translation", "Translation").clicked() {
                            selected_op = "Translation";
                        }
                        if ui.selectable_label(selected_op == "Rotation", "Rotation").clicked() {
                            selected_op = "Rotation";
                        }
                        if ui.selectable_label(selected_op == "Fixed", "Fixed").clicked() {
                            selected_op = "Fixed";
                        }
                    });
                
                // If operation type changed, update the constraint
                if selected_op != current_op_type {
                    use pointer_mk14::constraint::{TranslationConstraint, RotationConstraint};
                    // Preserve current values if switching between Translation and Rotation
                    let (preserve_x, preserve_y, preserve_z, preserve_mag) = match &new_op {
                        Operation::Translation(t) => (t.x, t.y, t.z, t.mag),
                        Operation::Rotation(r) => (r.x, r.y, r.z, r.mag),
                        Operation::Fixed() => (false, false, false, 0.0),
                    };
                    new_op = match selected_op {
                        "Translation" => Operation::Translation(TranslationConstraint {
                            x: preserve_x,
                            y: preserve_y,
                            z: preserve_z,
                            mag: preserve_mag,
                        }),
                        "Rotation" => Operation::Rotation(RotationConstraint {
                            x: preserve_x,
                            y: preserve_y,
                            z: preserve_z,
                            mag: preserve_mag,
                        }),
                        "Fixed" => Operation::Fixed(),
                        _ => new_op,
                    };
                    needs_resolve = true;
                }
                
                // Show axis and magnitude controls for Translation and Rotation
                match &mut new_op {
                    Operation::Translation(trans) => {
                        ui.add_space(8.0);
                        ui.label("Axes:");
                        ui.horizontal(|ui| {
                            let mut x = !trans.x;
                            let mut y = !trans.y;
                            let mut z = !trans.z;
                            if ui.checkbox(&mut x, "X").changed() {
                                trans.x = !x;
                                needs_resolve = true;
                            }
                            if ui.checkbox(&mut y, "Y").changed() {
                                trans.y = !y;
                                needs_resolve = true;
                            }
                            if ui.checkbox(&mut z, "Z").changed() {
                                trans.z = !z;
                                needs_resolve = true;
                            }
                        });
                        ui.add_space(4.0);
                        ui.label("Magnitude:");
                        let mut mag = trans.mag as f32;
                        if ui.add(egui::Slider::new(&mut mag, 0.0..=10.0).text("mag")).changed() {
                            trans.mag = mag as f64;
                            needs_resolve = true;
                        }
                    }
                    Operation::Rotation(rot) => {
                        ui.add_space(8.0);
                        ui.label("Axes:");
                        ui.horizontal(|ui| {
                            let mut x = !rot.x;
                            let mut y = !rot.y;
                            let mut z = !rot.z;
                            if ui.checkbox(&mut x, "X").changed() {
                                rot.x = !x;
                                needs_resolve = true;
                            }
                            if ui.checkbox(&mut y, "Y").changed() {
                                rot.y = !y;
                                needs_resolve = true;
                            }
                            if ui.checkbox(&mut z, "Z").changed() {
                                rot.z = !z;
                                needs_resolve = true;
                            }
                        });
                        ui.add_space(4.0);
                        ui.label("Magnitude:");
                        let mut mag = rot.mag as f32;
                        if ui.add(egui::Slider::new(&mut mag, 0.0..=std::f64::consts::PI as f32 * 2.0).text("mag")).changed() {
                            rot.mag = mag as f64;
                            needs_resolve = true;
                        }
                    }
                    Operation::Fixed() => {
                        // No additional controls for Fixed
                    }
                }
                
                // Apply changes if any were made
                let tag_changed = new_tag != original_tag;
                let ref_changed = new_ref != original_ref;
                let op_changed = match (&new_op, &original_op) {
                    (Operation::Translation(t1), Operation::Translation(t2)) => {
                        t1.x != t2.x || t1.y != t2.y || t1.z != t2.z || (t1.mag - t2.mag).abs() > 1e-10
                    }
                    (Operation::Rotation(r1), Operation::Rotation(r2)) => {
                        r1.x != r2.x || r1.y != r2.y || r1.z != r2.z || (r1.mag - r2.mag).abs() > 1e-10
                    }
                    (Operation::Fixed(), Operation::Fixed()) => false,
                    _ => true, // Different operation types
                };
                
                if needs_resolve || tag_changed || ref_changed || op_changed {
                    if let Some(constraint) = state.visual_model.get_constraint_mut(constraint_idx) {
                        constraint.tag = new_tag;
                        constraint.reference = new_ref;
                        constraint.position = new_op;
                    }
                    state.resolve();
                }
            } else {
                // Nothing selected
                ui.heading("Properties");
                ui.add_space(8.0);
                ui.label("Select a position or constraint to view details.");
            }
        });
    
    // Floating panel at the bottom for worksheet control
    let screen_rect = ctx.content_rect();
    let panel_height = 180.0; // Increased to fit all position type buttons
    let panel_width = 500.0; // Increased to fit buttons in a row
    let panel_x = (screen_rect.width() - panel_width) / 2.0;
    let panel_y = screen_rect.height() - panel_height - 20.0;
    
    egui::Area::new(egui::Id::new("worksheet_panel"))
        .fixed_pos(egui::pos2(panel_x, panel_y))
        .show(ctx, |ui| {
            ui.set_width(panel_width);
            ui.set_height(panel_height);
            // Add a frame to make it more visible
            egui::Frame::popup(ui.style())
                .fill(egui::Color32::from_rgba_unmultiplied(30, 30, 40, 240))
                .stroke(egui::Stroke::new(1.0, egui::Color32::from_rgba_unmultiplied(100, 100, 120, 200)))
                .show(ui, |ui| {
                    ui.vertical_centered(|ui| {

                        ui.add_space(8.0);
                        // Worksheet position selection button
                        ui.horizontal(|ui| {
                            let select_button_text = if state.mode == InteractionMode::SelectWorksheet {
                                "Cancel Select"
                            } else {
                                "Select Worksheet"
                            };
                            let select_button_color = if state.mode == InteractionMode::SelectWorksheet {
                                egui::Color32::from_rgb(200, 100, 100)
                            } else {
                                egui::Color32::from_rgb(150, 150, 200)
                            };
                            
                            let select_button = egui::Button::new(egui::RichText::new(select_button_text).color(egui::Color32::BLACK))
                                .fill(select_button_color);
                            
                            if ui.add(select_button).clicked() {
                                if state.mode == InteractionMode::SelectWorksheet {
                                    state.mode = InteractionMode::Normal;
                                } else {
                                    state.mode = InteractionMode::SelectWorksheet;
                                }
                                state.error_message = None; // Clear error when toggling
                            }
                        });
                        ui.add_space(4.0);
                        // Add position type buttons
                        ui.horizontal(|ui| {
                            let add_position_modes = [
                                (InteractionMode::AddPoint, "+ Point", egui::Color32::from_rgb(100, 150, 200)),
                                (InteractionMode::AddAxis, "+ Axis", egui::Color32::from_rgb(150, 150, 200)),
                                (InteractionMode::AddPlane, "+ Plane", egui::Color32::from_rgb(150, 200, 150)),
                                (InteractionMode::AddAxisSystem, "+ Axes", egui::Color32::from_rgb(200, 150, 200)),
                            ];
                            
                            for (mode, label, default_color) in add_position_modes {
                                let is_active = state.mode == mode;
                                let button_text = if is_active { "Cancel" } else { label };
                                let button_color = if is_active {
                                    egui::Color32::from_rgb(200, 100, 100)
                                } else {
                                    default_color
                                };
                                
                                let button = egui::Button::new(egui::RichText::new(button_text).color(egui::Color32::BLACK))
                                    .fill(button_color);
                                
                                if ui.add(button).clicked() {
                                    if is_active {
                                        state.mode = InteractionMode::Normal;
                                    } else {
                                        state.mode = mode;
                                    }
                                    state.error_message = None;
                                }
                            }
                        });
                        ui.add_space(4.0);
                        ui.horizontal(|ui| {
                            // Add constraint button with double-click detection
                            let constraint_button_text = match state.mode {
                                InteractionMode::AddConstraintWaitingReference | 
                                InteractionMode::AddConstraintWaitingTarget => "Cancel",
                                InteractionMode::AddMultipleConstraintsWaitingReference |
                                InteractionMode::AddMultipleConstraintsWaitingTarget => "Cancel (Multiple)",
                                _ => "+ Add Constraint",
                            };
                            let constraint_button_color = match state.mode {
                                InteractionMode::AddConstraintWaitingReference |
                                InteractionMode::AddConstraintWaitingTarget |
                                InteractionMode::AddMultipleConstraintsWaitingReference |
                                InteractionMode::AddMultipleConstraintsWaitingTarget => {
                                    egui::Color32::from_rgb(200, 100, 100)
                                }
                                _ => egui::Color32::from_rgb(150, 200, 100),
                            };
                            
                            let constraint_button = egui::Button::new(egui::RichText::new(constraint_button_text).color(egui::Color32::BLACK))
                                .fill(constraint_button_color);
                            
                            let button_response = ui.add(constraint_button);
                            
                            // Handle button clicks with double-click detection
                            if button_response.clicked() {
                                let current_time = ctx.input(|i| i.time);
                                let is_double_click = if let Some(last_time) = state.last_button_click_time {
                                    (current_time - last_time) < 0.5 // 500ms double-click window
                                } else {
                                    false
                                };
                                
                                state.last_button_click_time = Some(current_time);
                                
                                // Check if we're canceling
                                if matches!(state.mode, 
                                    InteractionMode::AddConstraintWaitingReference |
                                    InteractionMode::AddConstraintWaitingTarget |
                                    InteractionMode::AddMultipleConstraintsWaitingReference |
                                    InteractionMode::AddMultipleConstraintsWaitingTarget) {
                                    state.mode = InteractionMode::Normal;
                                    state.constraint_reference_position = None;
                                    state.error_message = None;
                                } else {
                                    // Enter constraint creation mode (constraint selection is optional - used as template)
                                    if is_double_click {
                                        // Double click: enter multiple constraint mode
                                        state.mode = InteractionMode::AddMultipleConstraintsWaitingReference;
                                    } else {
                                        // Single click: enter single constraint mode
                                        state.mode = InteractionMode::AddConstraintWaitingReference;
                                    }
                                    state.constraint_reference_position = None;
                                    state.error_message = None;
                                }
                            }
                        });
                        ui.add_space(4.0);
                        // Status messages
                        match state.mode {
                            InteractionMode::SelectWorksheet => {
                                ui.colored_label(egui::Color32::from_rgb(200, 200, 100), "Click on a position to set as worksheet");
                            }
                            InteractionMode::AddPoint => {
                                ui.colored_label(egui::Color32::from_rgb(200, 200, 100), "Click on worksheet plane to add point");
                            }
                            InteractionMode::AddAxis => {
                                ui.colored_label(egui::Color32::from_rgb(200, 200, 100), "Click on worksheet plane to add axis");
                            }
                            InteractionMode::AddPlane => {
                                ui.colored_label(egui::Color32::from_rgb(200, 200, 100), "Click on worksheet plane to add plane");
                            }
                            InteractionMode::AddAxisSystem => {
                                ui.colored_label(egui::Color32::from_rgb(200, 200, 100), "Click on worksheet plane to add axis system");
                            }
                            InteractionMode::AddConstraintWaitingReference => {
                                ui.colored_label(egui::Color32::from_rgb(200, 200, 100), "Click on reference position (first click)");
                            }
                            InteractionMode::AddConstraintWaitingTarget => {
                                ui.colored_label(egui::Color32::from_rgb(200, 200, 100), "Click on target position (second click)");
                            }
                            InteractionMode::AddMultipleConstraintsWaitingReference => {
                                ui.colored_label(egui::Color32::from_rgb(200, 200, 100), "Multiple mode: Click on reference position");
                            }
                            InteractionMode::AddMultipleConstraintsWaitingTarget => {
                                ui.colored_label(egui::Color32::from_rgb(200, 200, 100), "Multiple mode: Click on target position");
                            }
                            _ => {}
                        }
                        
                        // Show error message if any
                        if let Some(error_msg) = &state.error_message {
                            ui.add_space(4.0);
                            ui.colored_label(egui::Color32::from_rgb(255, 100, 100), format!("Error: {error_msg}"));
                            if ui.small_button("Dismiss").clicked() {
                                state.error_message = None;
                            }
                        }
                    });
                });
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
