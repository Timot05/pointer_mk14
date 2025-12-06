use bevy::prelude::*;
use bevy::window::{PrimaryWindow, WindowPlugin, WindowResolution};
use bevy_egui::{egui, EguiContexts, EguiPlugin, EguiPrimaryContextPass};

const SPHERE_RADIUS: f32 = 1.0;
const SPHERE_CENTER: Vec3 = Vec3::ZERO;
const SNAP_THRESHOLD: f32 = 0.1; // Angle threshold in radians (about 8.6 degrees)

#[derive(Resource, Default)]
struct DirectionState {
    direction: Option<Vec3>,
    snapped_axis: Option<String>,
}

fn main() {
    App::new()
        .insert_resource(DirectionState::default())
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
        .add_systems(Update, (handle_mouse_input, render_direction_selector))
        .add_systems(EguiPrimaryContextPass, draw_ui)
        .run();
}

fn setup_scene(mut commands: Commands) {
    // Camera
    commands.spawn((
        Camera3d::default(),
        Transform::from_translation(Vec3::new(0.0, 0.0, 5.0)).looking_at(SPHERE_CENTER, Vec3::Y),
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

fn handle_mouse_input(
    windows: Query<&Window, With<PrimaryWindow>>,
    camera_query: Query<(&Camera, &GlobalTransform), With<Camera3d>>,
    mut direction_state: ResMut<DirectionState>,
) {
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
    // Get camera's view direction
    let camera_rotation = cam_transform.rotation();
    let camera_forward = camera_rotation * -Vec3::Z;
    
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
            return Some(ray_dir);
        }
        
        // Find closest point on sphere to the ray
        let t_closest = -oc.dot(ray_dir);
        let closest_point_on_ray = ray_origin + ray_dir * t_closest;
        let to_center = closest_point_on_ray - SPHERE_CENTER;
        let to_center_len = to_center.length();
        
        if to_center_len < 1e-6 {
            return Some(ray_dir);
        }
        
        // Project to sphere surface
        let direction = to_center.normalize();
        return Some(direction);
    }

    let sqrt_discriminant = discriminant.sqrt();
    let t1 = (-b - sqrt_discriminant) / (2.0 * a);
    let t2 = (-b + sqrt_discriminant) / (2.0 * a);

    // Use the intersection point in front of the plane (positive t)
    let t = if t1 > 0.0 {
        t1
    } else if t2 > 0.0 {
        t2
    } else {
        // Both intersections are behind, use closest point projection
        let t_closest = -oc.dot(ray_dir);
        let closest_point_on_ray = ray_origin + ray_dir * t_closest;
        let to_center = closest_point_on_ray - SPHERE_CENTER;
        let to_center_len = to_center.length();
        
        if to_center_len < 1e-6 {
            return Some(ray_dir);
        }
        
        let direction = to_center.normalize();
        return Some(direction);
    };

    let hit = ray_origin + ray_dir * t;
    let direction = (hit - SPHERE_CENTER).normalize();
    Some(direction)
}

fn render_direction_selector(
    mut gizmos: Gizmos,
    direction_state: Res<DirectionState>,
) {
    // Draw a simple circle representing the sphere (in XY plane)
    let segments = 64;
    let mut prev_point = None;
    for i in 0..=segments {
        let theta = (i as f32 / segments as f32) * std::f32::consts::TAU;
        let x = SPHERE_RADIUS * theta.cos();
        let y = SPHERE_RADIUS * theta.sin();
        let point = SPHERE_CENTER + Vec3::new(x, y, 0.0);
        
        if let Some(prev) = prev_point {
            gizmos.line(prev, point, Color::srgb(0.5, 0.5, 0.7));
        }
        prev_point = Some(point);
    }

    // Draw direction vector if available
    if let Some(dir) = direction_state.direction {
        let end_point = SPHERE_CENTER + dir * SPHERE_RADIUS;
        gizmos.line(SPHERE_CENTER, end_point, Color::srgb(1.0, 0.5, 0.0));
        gizmos.sphere(end_point, 0.12, Color::srgb(1.0, 0.5, 0.0));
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

