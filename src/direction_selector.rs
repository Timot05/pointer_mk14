use bevy::prelude::*;
use bevy::input::mouse::MouseMotion;
use bevy::window::{PrimaryWindow, WindowPlugin, WindowResolution};
use bevy_egui::{egui, EguiContexts, EguiPlugin, EguiPrimaryContextPass};

const SPHERE_RADIUS: f32 = 1.0;
const SPHERE_CENTER: Vec3 = Vec3::ZERO;
const SNAP_THRESHOLD: f32 = 0.1; // Angle threshold in radians (about 8.6 degrees)
const ROTATION_SPEED: f32 = 0.01;
const MAX_PITCH: f32 = std::f32::consts::FRAC_PI_2 - 0.01;

#[derive(Component)]
struct OrbitCamera {
    focus: Vec3,
    radius: f32,
    yaw: f32,
    pitch: f32,
}

#[derive(Resource, Default)]
struct DirectionState {
    direction: Option<Vec3>,
    snapped_axis: Option<String>,
}

fn main() {
    App::new()
        .insert_resource(DirectionState::default())
        .insert_resource(CameraDragState::default())
        .insert_resource(ClearColor(Color::srgb(0.02, 0.02, 0.04)))
        .add_plugins((
            DefaultPlugins.set(WindowPlugin {
                primary_window: Some(Window {
                    title: "Direction Selector".to_string(),
                    resolution: WindowResolution::new(1280, 720),
                    resizable: true,
                    ..default()
                }),
                ..default()
            }),
            EguiPlugin::default(),
        ))
        .add_systems(Startup, setup_scene)
        .add_systems(Update, (orbit_camera_controls, handle_mouse_input, render_direction_selector))
        .add_systems(EguiPrimaryContextPass, draw_ui)
        .run();
}

fn setup_scene(mut commands: Commands) {
    // Camera
    commands.spawn((
        Camera3d::default(),
        Transform::from_translation(Vec3::new(0.0, 0.0, 5.0)).looking_at(SPHERE_CENTER, Vec3::Y),
        OrbitCamera {
            focus: SPHERE_CENTER,
            radius: 5.0,
            yaw: 0.0,
            pitch: 0.0,
        },
    ));

    // Light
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

#[derive(Resource, Default)]
struct CameraDragState {
    is_dragging: bool,
}

fn orbit_camera_controls(
    mut motion_events: EventReader<MouseMotion>,
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    mut contexts: EguiContexts,
    mut query: Query<(&mut OrbitCamera, &mut Transform)>,
    mut drag_state: ResMut<CameraDragState>,
) {
    // Check if egui is capturing input
    let egui_capturing = contexts.ctx_mut().map(|ctx| ctx.is_pointer_over_area() || ctx.wants_pointer_input()).unwrap_or(false);
    if egui_capturing {
        drag_state.is_dragging = false;
        return;
    }

    // Start dragging on left click
    if mouse_buttons.just_pressed(MouseButton::Left) {
        drag_state.is_dragging = true;
    }
    
    // Stop dragging on left release
    if mouse_buttons.just_released(MouseButton::Left) {
        drag_state.is_dragging = false;
    }

    // Only rotate if dragging
    if !drag_state.is_dragging {
        return;
    }

    let mut mouse_delta = Vec2::ZERO;
    for event in motion_events.read() {
        mouse_delta += event.delta;
    }

    if mouse_delta.length_squared() < f32::EPSILON {
        return;
    }

    for (mut orbit, mut transform) in &mut query {
        orbit.yaw -= mouse_delta.x * ROTATION_SPEED;
        orbit.pitch -= mouse_delta.y * ROTATION_SPEED;
        orbit.pitch = orbit.pitch.clamp(-MAX_PITCH, MAX_PITCH);

        let rotation = Quat::from_rotation_y(orbit.yaw) * Quat::from_rotation_x(orbit.pitch);
        let offset = rotation * Vec3::new(0.0, 0.0, orbit.radius);
        transform.translation = orbit.focus + offset;
        transform.look_at(orbit.focus, Vec3::Y);
    }
}

fn handle_mouse_input(
    windows: Query<&Window, With<PrimaryWindow>>,
    camera_query: Query<(&Camera, &GlobalTransform), With<Camera3d>>,
    mut direction_state: ResMut<DirectionState>,
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    mut contexts: EguiContexts,
    drag_state: Res<CameraDragState>,
) {
    // Don't update direction when dragging camera
    if drag_state.is_dragging {
        return;
    }
    
    // Check if egui is capturing input
    let egui_capturing = contexts.ctx_mut().map(|ctx| ctx.is_pointer_over_area() || ctx.wants_pointer_input()).unwrap_or(false);
    if egui_capturing {
        return;
    }
    let Some(window) = windows.iter().next() else { return; };
    let Some(cursor) = window.cursor_position() else { return; };
    let Some((camera, cam_transform)) = camera_query.iter().next() else { return; };

    // Project mouse to sphere surface
    if let Some(direction) = project_mouse_to_sphere(camera, cam_transform, cursor) {
        // Apply axis snapping
        let (snapped_direction, snapped_axis) = snap_to_axes(direction);
        direction_state.direction = Some(snapped_direction);
        direction_state.snapped_axis = snapped_axis;
    }
}

fn snap_to_axes(direction: Vec3) -> (Vec3, Option<String>) {
    // Check distance to each axis (using dot product with normalized axes)
    let axes = [
        (Vec3::X, "X"),
        (Vec3::NEG_X, "-X"),
        (Vec3::Y, "Y"),
        (Vec3::NEG_Y, "-Y"),
        (Vec3::Z, "Z"),
        (Vec3::NEG_Z, "-Z"),
    ];
    
    for (axis, name) in axes.iter() {
        // Use dot product to measure angle: dot = cos(angle)
        // For unit vectors, if dot > cos(threshold), then angle < threshold
        // Don't use abs() - we want to check if direction is pointing TOWARD this axis
        let dot = direction.dot(*axis);
        let cos_threshold = SNAP_THRESHOLD.cos();
        
        // Only snap if dot is positive (pointing in same direction) and above threshold
        if dot > cos_threshold {
            return (*axis, Some(name.to_string()));
        }
    }
    
    // No snapping, return original direction
    (direction, None)
}

fn project_mouse_to_sphere(
    camera: &Camera,
    cam_transform: &GlobalTransform,
    cursor: Vec2,
) -> Option<Vec3> {
    // Get camera's view direction and position
    let camera_rotation = cam_transform.rotation();
    let camera_forward = camera_rotation * -Vec3::Z;
    let camera_pos = cam_transform.translation();
    let dist_sphere_to_camera = (SPHERE_CENTER - camera_pos).length();
    
    // Get the perspective ray from the cursor
    let perspective_ray = camera.viewport_to_world(cam_transform, cursor).ok()?;
    let ray_origin_persp = Vec3::from(perspective_ray.origin);
    let ray_dir_persp = Vec3::from(perspective_ray.direction).normalize();
    
    // Create a plane perpendicular to camera view, at sphere center
    let plane_normal = camera_forward;
    let plane_point = SPHERE_CENTER;
    
    // Find where the perspective ray intersects this plane
    let denom = ray_dir_persp.dot(plane_normal);
    if denom.abs() < 1e-6 {
        return None;
    }
    
    let t = (plane_point - ray_origin_persp).dot(plane_normal) / denom;
    if t < 0.0 {
        return None;
    }
    
    // Get the point on the plane where the perspective ray hits
    let plane_hit_point = ray_origin_persp + ray_dir_persp * t;
    
    // Now create a parallel ray from this point, going in camera forward direction
    let ray_origin = plane_hit_point;
    let ray_dir = camera_forward;
    
    // Ray-sphere intersection with parallel rays
    let oc = ray_origin - SPHERE_CENTER;
    let a = ray_dir.dot(ray_dir);
    let b = 2.0 * oc.dot(ray_dir);
    let c = oc.dot(oc) - SPHERE_RADIUS * SPHERE_RADIUS;
    let discriminant = b * b - 4.0 * a * c;

    if discriminant < 0.0 {
        // Ray doesn't intersect sphere, project to closest point on sphere
        let oc_len_sq = oc.length_squared();
        if oc_len_sq < 1e-6 {
            // Ray origin is at sphere center
            // ray_dir is camera_forward, which should always be on front hemisphere
            return Some(ray_dir);
        }
        
        // Find closest point on sphere to the ray
        let t_closest = -oc.dot(ray_dir);
        let closest_point_on_ray = ray_origin + ray_dir * t_closest;
        let to_center = closest_point_on_ray - SPHERE_CENTER;
        let to_center_len = to_center.length();
        
        if to_center_len < 1e-6 {
            // Ray passes through center
            // ray_dir is camera_forward, which should always be on front hemisphere
            return Some(ray_dir);
        }
        
        // Project to sphere surface
        let direction = to_center.normalize();
        let projected_point = SPHERE_CENTER + direction * SPHERE_RADIUS;
        
        // Check if projected point is visible to camera
        let to_projected = projected_point - camera_pos;
        let to_projected_normalized = to_projected.normalize();
        let visibility_dot = to_projected_normalized.dot(camera_forward);
        
        // If not visible, flip to front hemisphere
        if visibility_dot <= 0.0 {
            return Some(-direction);
        }
        return Some(direction);
    }

    let sqrt_discriminant = discriminant.sqrt();
    let t1 = (-b - sqrt_discriminant) / (2.0 * a);
    let t2 = (-b + sqrt_discriminant) / (2.0 * a);
    
    // Check both intersection points and pick the one closest to camera
    // This ensures we always get the point on the front hemisphere
    let mut best_t = None;
    let mut best_dist_to_camera = f32::INFINITY;
    
    // Consider both intersections, even if one has negative t
    // (negative t means intersection is behind ray origin, but might still be valid)
    for t in [t1, t2] {
        let hit = ray_origin + ray_dir * t;
        let dist_to_camera = (hit - camera_pos).length();
        let dist_sphere_to_camera = (SPHERE_CENTER - camera_pos).length();
        
        // Pick the intersection that's closer to the camera than the sphere center
        // This ensures it's on the front hemisphere
        if dist_to_camera < dist_sphere_to_camera && dist_to_camera < best_dist_to_camera {
            best_dist_to_camera = dist_to_camera;
            best_t = Some(t);
        }
    }
    
    // If we found a valid intersection on the front hemisphere, use it
    if let Some(t) = best_t {
        let hit = ray_origin + ray_dir * t;
        let direction = (hit - SPHERE_CENTER).normalize();
        return Some(direction);
    }
    
    // No valid intersection on front hemisphere, use closest point projection
    let t_closest = -oc.dot(ray_dir);
    let closest_point_on_ray = ray_origin + ray_dir * t_closest;
    let to_center = closest_point_on_ray - SPHERE_CENTER;
    let to_center_len = to_center.length();
    
    if to_center_len < 1e-6 {
        // Ray passes through center
        return Some(camera_forward);
    }
    
    let direction = to_center.normalize();
    let projected_point = SPHERE_CENTER + direction * SPHERE_RADIUS;
    
    // Check if projected point is visible to camera
    let to_projected = projected_point - camera_pos;
    let to_projected_normalized = to_projected.normalize();
    let visibility_dot = to_projected_normalized.dot(camera_forward);
    
    // If not visible, flip to front hemisphere
    if visibility_dot <= 0.0 {
        return Some(-direction);
    }
    
    Some(direction)
}

fn render_direction_selector(
    mut gizmos: Gizmos,
    direction_state: Res<DirectionState>,
    camera_query: Query<&GlobalTransform, (With<Camera3d>, With<OrbitCamera>)>,
) {
    // Get camera orientation to make circle face the camera
    let camera_transform = camera_query.iter().next();
    let (circle_right, circle_up) = if let Some(cam_transform) = camera_transform {
        let camera_rotation = cam_transform.rotation();
        // Camera's right and up vectors in world space
        let right = camera_rotation * Vec3::X;
        let up = camera_rotation * Vec3::Y;
        (right, up)
    } else {
        // Fallback to default orientation
        (Vec3::X, Vec3::Y)
    };
    
    // Draw a circle representing the sphere, facing the camera
    let segments = 64;
    let mut prev_point = None;
    for i in 0..=segments {
        let theta = (i as f32 / segments as f32) * std::f32::consts::TAU;
        let point = SPHERE_CENTER + circle_right * (SPHERE_RADIUS * theta.cos()) + circle_up * (SPHERE_RADIUS * theta.sin());
        
        if let Some(prev) = prev_point {
            gizmos.line(prev, point, Color::srgb(0.5, 0.5, 0.7));
        }
        prev_point = Some(point);
    }

    // Draw direction vector if available
    if let Some(dir) = direction_state.direction {
        let end_point = SPHERE_CENTER + dir * SPHERE_RADIUS;
        gizmos.line(SPHERE_CENTER, end_point, Color::srgb(1.0, 0.5, 0.0));
        
        // Create two perpendicular tangent vectors at the selected point
        // First tangent: perpendicular to both the normal and a reference vector
        let reference = if dir.dot(Vec3::Z).abs() > 0.9 {
            Vec3::X // If close to Z axis, use X as reference
        } else {
            Vec3::Z // Otherwise use Z as reference
        };
        
        let tangent1 = dir.cross(reference).normalize();
        let tangent2 = dir.cross(tangent1).normalize();
        
        // Draw cross: two curved arcs on the sphere surface
        let cross_angle = 0.2; // Angular length of each cross arm in radians
        let num_segments = 32;
        
        // First arm of the cross - arc along great circle
        // Rotation axis is perpendicular to both dir and tangent1
        let rotation_axis1 = dir.cross(tangent1).normalize();
        let mut prev_point1 = None;
        for i in 0..=num_segments {
            let angle = -cross_angle + (i as f32 / num_segments as f32) * 2.0 * cross_angle;
            let rotation = Quat::from_axis_angle(rotation_axis1, angle);
            let rotated_dir = rotation * dir;
            let point = SPHERE_CENTER + rotated_dir * SPHERE_RADIUS;
            
            if let Some(prev) = prev_point1 {
                gizmos.line(prev, point, Color::srgb(1.0, 0.5, 0.0));
            }
            prev_point1 = Some(point);
        }
        
        // Second arm of the cross - arc along great circle
        // Rotation axis is perpendicular to both dir and tangent2
        let rotation_axis2 = dir.cross(tangent2).normalize();
        let mut prev_point2 = None;
        for i in 0..=num_segments {
            let angle = -cross_angle + (i as f32 / num_segments as f32) * 2.0 * cross_angle;
            let rotation = Quat::from_axis_angle(rotation_axis2, angle);
            let rotated_dir = rotation * dir;
            let point = SPHERE_CENTER + rotated_dir * SPHERE_RADIUS;
            
            if let Some(prev) = prev_point2 {
                gizmos.line(prev, point, Color::srgb(1.0, 0.5, 0.0));
            }
            prev_point2 = Some(point);
        }
    }
    
    // Draw coordinate axes for reference (shorter)
    let axis_length = SPHERE_RADIUS * 1.2;
    gizmos.line(SPHERE_CENTER, SPHERE_CENTER + Vec3::X * axis_length, Color::srgb(1.0, 0.0, 0.0));
    gizmos.line(SPHERE_CENTER, SPHERE_CENTER + Vec3::Y * axis_length, Color::srgb(0.0, 1.0, 0.0));
    gizmos.line(SPHERE_CENTER, SPHERE_CENTER + Vec3::Z * axis_length, Color::srgb(0.0, 0.0, 1.0));
}

fn draw_ui(mut contexts: EguiContexts, direction_state: Res<DirectionState>) {
    let Ok(ctx) = contexts.ctx_mut() else {
        return;
    };

    egui::Window::new("Direction Selector")
        .default_pos([10.0, 10.0])
        .default_size([300.0, 200.0])
        .show(ctx, |ui| {
            ui.heading("Direction Vector");
            ui.separator();

            if let Some(dir) = direction_state.direction {
                ui.label(format!("X: {:.4}", dir.x));
                ui.label(format!("Y: {:.4}", dir.y));
                ui.label(format!("Z: {:.4}", dir.z));
                ui.separator();
                ui.label(format!("Length: {:.4}", dir.length()));
                
                if let Some(ref axis) = direction_state.snapped_axis {
                    ui.separator();
                    ui.label(egui::RichText::new(format!("Snapped to: {}", axis))
                        .color(egui::Color32::GREEN));
                }
            } else {
                ui.label("Move mouse over sphere");
            }

            ui.separator();
            ui.label("Move your mouse over the sphere");
            ui.label("to define a direction vector.");
        });
}

