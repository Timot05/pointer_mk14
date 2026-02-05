use bevy::prelude::*;
use bevy::input::mouse::{MouseMotion, MouseWheel};

use crate::dual::Dual;
use crate::model::{Node, System};
use crate::quaternion::Quaternion;
use crate::rigid_transform::RigidTransform;
use crate::translation::Translation;

#[derive(Resource)]
pub struct FrontendData {
    pub axes: Vec<AxisTriad>,
    pub segments: Vec<Segment>,
}

#[derive(Clone, Copy)]
pub struct Segment {
    pub start: Vec3,
    pub end: Vec3,
    pub color: Color,
}

#[derive(Clone, Copy)]
pub struct AxisTriad {
    pub origin: Vec3,
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
    pub size: f32,
}

pub fn run_frontend(system: &System, transforms: &[RigidTransform]) {
    let data = build_render_data(system, transforms);

    App::new()
        .insert_resource(data)
        .insert_resource(OrbitCamera::default())
        .insert_resource(ClearColor(Color::srgb(0.02, 0.02, 0.04)))
        .add_plugins(DefaultPlugins)
        .add_systems(Startup, setup_scene)
        .add_systems(Update, (camera_controls, draw_gizmos))
        .run();
}

fn setup_scene(mut commands: Commands) {
    commands.spawn((
        Camera3d::default(),
        Transform::from_xyz(0.0, -2.0, 0.8).looking_at(Vec3::ZERO, Vec3::Z),
        GlobalTransform::default(),
    ));

    commands.spawn((
        PointLight {
            intensity: 1500.0,
            shadows_enabled: true,
            ..default()
        },
        Transform::from_xyz(4.0, -4.0, 6.0),
        GlobalTransform::default(),
    ));
}

#[derive(Resource)]
struct OrbitCamera {
    yaw: f32,
    pitch: f32,
    radius: f32,
    target: Vec3,
}

impl Default for OrbitCamera {
    fn default() -> Self {
        Self {
            yaw: 0.0,
            pitch: 0.35,
            radius: 2.2,
            target: Vec3::ZERO,
        }
    }
}

fn camera_controls(
    mut mouse_motion: MessageReader<MouseMotion>,
    mut mouse_wheel: MessageReader<MouseWheel>,
    buttons: Res<ButtonInput<MouseButton>>,
    mut orbit: ResMut<OrbitCamera>,
    mut query: Query<&mut Transform, With<Camera3d>>,
) {
    let mut delta = Vec2::ZERO;
    for ev in mouse_motion.read() {
        delta += ev.delta;
    }

    if buttons.pressed(MouseButton::Right) {
        let sensitivity = 0.005;
        orbit.yaw -= delta.x * sensitivity;
        orbit.pitch = (orbit.pitch - delta.y * sensitivity).clamp(-1.54, 1.54);
    } else if buttons.pressed(MouseButton::Middle) {
        let pan = 0.0025 * orbit.radius;
        let right = Vec3::new(orbit.yaw.cos(), orbit.yaw.sin(), 0.0);
        let up = Vec3::Z;
        orbit.target += (-right * delta.x + up * delta.y) * pan;
    }

    for ev in mouse_wheel.read() {
        orbit.radius = (orbit.radius - ev.y * 0.2).clamp(0.2, 50.0);
    }

    let Ok(mut transform) = query.single_mut() else { return; };
    let rot = Quat::from_euler(EulerRot::ZYX, orbit.yaw, orbit.pitch, 0.0);
    let offset = rot * Vec3::new(0.0, -orbit.radius, 0.0);
    transform.translation = orbit.target + offset;
    transform.look_at(orbit.target, Vec3::Z);
}

fn draw_gizmos(mut gizmos: Gizmos, data: Res<FrontendData>) {
    let data = data.as_ref();
    for seg in &data.segments {
        gizmos.line(seg.start, seg.end, seg.color);
    }

    for axis in &data.axes {
        gizmos.line(axis.origin, axis.origin + axis.x * axis.size, Color::srgb(1.0, 0.2, 0.2));
        gizmos.line(axis.origin, axis.origin + axis.y * axis.size, Color::srgb(0.2, 1.0, 0.2));
        gizmos.line(axis.origin, axis.origin + axis.z * axis.size, Color::srgb(0.2, 0.4, 1.0));
    }
}

fn build_render_data(system: &System, transforms: &[RigidTransform]) -> FrontendData {
    let mut axes = Vec::new();
    let mut segments = Vec::new();

    for (idx, node) in system.nodes.iter().enumerate() {
        match node {
            Node::Position { .. } => {
                let tfm = transforms[idx];
                let origin = translation_to_vec3(&tfm.translation);
                let [x, y, z] = rotation_axes(tfm.rotation);
                axes.push(AxisTriad {
                    origin,
                    x: Vec3::from(x),
                    y: Vec3::from(y),
                    z: Vec3::from(z),
                    size: 0.2,
                });
            }
            Node::Operation { previous, .. } => {
                let start = translation_to_vec3(&transforms[previous.0].translation);
                let tfm = transforms[idx];
                let end = translation_to_vec3(&tfm.translation);

                if start != end {
                    segments.push(segment_from_points(start, end));
                }
            }
        }
    }

    FrontendData { axes, segments }
}

fn translation_to_vec3(t: &Translation) -> Vec3 {
    Vec3::new(t.x.value() as f32, t.y.value() as f32, t.z.value() as f32)
}

fn rotation_axes(q: Quaternion) -> [[f32; 3]; 3] {
    let ex = q.rotate(&[
        Dual::constant(1.0),
        Dual::constant(0.0),
        Dual::constant(0.0),
    ]);
    let ey = q.rotate(&[
        Dual::constant(0.0),
        Dual::constant(1.0),
        Dual::constant(0.0),
    ]);
    let ez = q.rotate(&[
        Dual::constant(0.0),
        Dual::constant(0.0),
        Dual::constant(1.0),
    ]);

    [
        [ex[0].value() as f32, ex[1].value() as f32, ex[2].value() as f32],
        [ey[0].value() as f32, ey[1].value() as f32, ey[2].value() as f32],
        [ez[0].value() as f32, ez[1].value() as f32, ez[2].value() as f32],
    ]
}

fn segment_from_points(start: Vec3, end: Vec3) -> Segment {
    Segment {
        start,
        end,
        color: Color::srgb(0.95, 0.8, 0.3),
    }
}
