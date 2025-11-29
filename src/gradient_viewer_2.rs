use bevy::input::mouse::{MouseMotion, MouseWheel};
use bevy::prelude::*;
use bevy::prelude::MessageReader;
use bevy::window::{WindowPlugin, WindowResolution};
use bevy_egui::{egui, EguiContexts, EguiPlugin, EguiPrimaryContextPass, PrimaryEguiContext};

#[derive(Debug, Clone)]
pub enum Operation {
    OneDofRotOp(f64, f64, f64, Option<f64>), // x, y, z, value
    TwoDofRotOp(Option<(f64, f64)>), // value
    ThreeDofRotOp(Option<(f64, f64, f64)>), // value
    OneDofTransOp(f64, f64, f64, Option<f64>), // x, y, z, value
    TwoDofTransOp(Option<(f64, f64)>), // value
    ThreeDofTransOp(Option<(f64, f64, f64)>), // value
    Collapse,
    Tie,
    Compose,
}

#[derive(Resource)]
pub struct Program {
    pub operations: Vec<Operation>,
    pub selected_operation_index: Option<usize>,
}

impl Program {
    pub fn new() -> Self {
        Self {
            operations: Vec::new(),
            selected_operation_index: None,
        }
    }
}

fn main() {
    App::new()
        .insert_resource(Program::new())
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
        .add_systems(Update, orbit_camera_controls)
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
        PrimaryEguiContext,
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

fn draw_ui(mut contexts: EguiContexts, mut program: ResMut<Program>) {
    let Ok(ctx) = contexts.ctx_mut() else {
        return;
    };

    // Left panel: Operations list
    egui::SidePanel::left("operations-panel")
        .default_width(300.0)
        .show(ctx, |ui| {
            ui.heading("Operations");
            ui.add_space(8.0);

            // List of operations
            let mut selected_idx = program.selected_operation_index;
            for (idx, op) in program.operations.iter().enumerate() {
                let is_selected = selected_idx == Some(idx);
                let label = format!("{}: {}", idx, operation_label(op));
                if ui.selectable_label(is_selected, label).clicked() {
                    selected_idx = Some(idx);
                }
                ui.add_space(4.0);
            }
            program.selected_operation_index = selected_idx;

            if program.operations.is_empty() {
                ui.label("No operations added yet");
            }
        });

    // Right panel: Properties
    egui::SidePanel::right("properties-panel")
        .default_width(300.0)
        .show(ctx, |ui| {
            ui.heading("Properties");
            ui.add_space(8.0);

            if let Some(selected_idx) = program.selected_operation_index {
                if let Some(op) = program.operations.get_mut(selected_idx) {
                    ui.heading(format!("Operation {}: {}", selected_idx, operation_label(op)));
                    ui.add_space(8.0);

                    match op {
                        Operation::OneDofRotOp(x, y, z, value) => {
                            ui.label("1DOF Rotation");
                            ui.add_space(4.0);
                            ui.horizontal(|ui| {
                                ui.label("Axis X:");
                                ui.add(egui::DragValue::new(x).speed(0.1));
                            });
                            ui.horizontal(|ui| {
                                ui.label("Axis Y:");
                                ui.add(egui::DragValue::new(y).speed(0.1));
                            });
                            ui.horizontal(|ui| {
                                ui.label("Axis Z:");
                                ui.add(egui::DragValue::new(z).speed(0.1));
                            });
                            ui.add_space(4.0);
                            ui.horizontal(|ui| {
                                let mut has_value = value.is_some();
                                if ui.checkbox(&mut has_value, "Fixed value").changed() {
                                    *value = if has_value { Some(0.0) } else { None };
                                }
                            });
                            if let Some(val) = value {
                                ui.horizontal(|ui| {
                                    ui.label("Value:");
                                    ui.add(egui::DragValue::new(val).speed(0.1));
                                });
                            }
                        }
                        Operation::TwoDofRotOp(value) => {
                            ui.label("2DOF Rotation");
                            ui.add_space(4.0);
                            ui.horizontal(|ui| {
                                let mut has_value = value.is_some();
                                if ui.checkbox(&mut has_value, "Fixed value").changed() {
                                    *value = if has_value { Some((0.0, 0.0)) } else { None };
                                }
                            });
                            if let Some((v1, v2)) = value {
                                ui.horizontal(|ui| {
                                    ui.label("Value 1:");
                                    ui.add(egui::DragValue::new(v1).speed(0.1));
                                });
                                ui.horizontal(|ui| {
                                    ui.label("Value 2:");
                                    ui.add(egui::DragValue::new(v2).speed(0.1));
                                });
                            }
                        }
                        Operation::ThreeDofRotOp(value) => {
                            ui.label("3DOF Rotation");
                            ui.add_space(4.0);
                            ui.horizontal(|ui| {
                                let mut has_value = value.is_some();
                                if ui.checkbox(&mut has_value, "Fixed value").changed() {
                                    *value = if has_value { Some((0.0, 0.0, 0.0)) } else { None };
                                }
                            });
                            if let Some((v1, v2, v3)) = value {
                                ui.horizontal(|ui| {
                                    ui.label("Value 1:");
                                    ui.add(egui::DragValue::new(v1).speed(0.1));
                                });
                                ui.horizontal(|ui| {
                                    ui.label("Value 2:");
                                    ui.add(egui::DragValue::new(v2).speed(0.1));
                                });
                                ui.horizontal(|ui| {
                                    ui.label("Value 3:");
                                    ui.add(egui::DragValue::new(v3).speed(0.1));
                                });
                            }
                        }
                        Operation::OneDofTransOp(x, y, z, value) => {
                            ui.label("1DOF Translation");
                            ui.add_space(4.0);
                            ui.horizontal(|ui| {
                                ui.label("Axis X:");
                                ui.add(egui::DragValue::new(x).speed(0.1));
                            });
                            ui.horizontal(|ui| {
                                ui.label("Axis Y:");
                                ui.add(egui::DragValue::new(y).speed(0.1));
                            });
                            ui.horizontal(|ui| {
                                ui.label("Axis Z:");
                                ui.add(egui::DragValue::new(z).speed(0.1));
                            });
                            ui.add_space(4.0);
                            ui.horizontal(|ui| {
                                let mut has_value = value.is_some();
                                if ui.checkbox(&mut has_value, "Fixed value").changed() {
                                    *value = if has_value { Some(0.0) } else { None };
                                }
                            });
                            if let Some(val) = value {
                                ui.horizontal(|ui| {
                                    ui.label("Value:");
                                    ui.add(egui::DragValue::new(val).speed(0.1));
                                });
                            }
                        }
                        Operation::TwoDofTransOp(value) => {
                            ui.label("2DOF Translation");
                            ui.add_space(4.0);
                            ui.horizontal(|ui| {
                                let mut has_value = value.is_some();
                                if ui.checkbox(&mut has_value, "Fixed value").changed() {
                                    *value = if has_value { Some((0.0, 0.0)) } else { None };
                                }
                            });
                            if let Some((v1, v2)) = value {
                                ui.horizontal(|ui| {
                                    ui.label("Value 1:");
                                    ui.add(egui::DragValue::new(v1).speed(0.1));
                                });
                                ui.horizontal(|ui| {
                                    ui.label("Value 2:");
                                    ui.add(egui::DragValue::new(v2).speed(0.1));
                                });
                            }
                        }
                        Operation::ThreeDofTransOp(value) => {
                            ui.label("3DOF Translation");
                            ui.add_space(4.0);
                            ui.horizontal(|ui| {
                                let mut has_value = value.is_some();
                                if ui.checkbox(&mut has_value, "Fixed value").changed() {
                                    *value = if has_value { Some((0.0, 0.0, 0.0)) } else { None };
                                }
                            });
                            if let Some((v1, v2, v3)) = value {
                                ui.horizontal(|ui| {
                                    ui.label("Value 1:");
                                    ui.add(egui::DragValue::new(v1).speed(0.1));
                                });
                                ui.horizontal(|ui| {
                                    ui.label("Value 2:");
                                    ui.add(egui::DragValue::new(v2).speed(0.1));
                                });
                                ui.horizontal(|ui| {
                                    ui.label("Value 3:");
                                    ui.add(egui::DragValue::new(v3).speed(0.1));
                                });
                            }
                        }
                        Operation::Collapse | Operation::Tie | Operation::Compose => {
                            ui.label(format!("{:?}", op));
                            ui.label("No parameters to edit");
                        }
                    }

                    // Delete button
                    ui.add_space(12.0);
                    ui.separator();
                    ui.add_space(8.0);
                    if ui.button("Delete Operation").clicked() {
                        program.operations.remove(selected_idx);
                        program.selected_operation_index = None;
                    }
                }
            } else {
                ui.label("Select an operation to view properties");
            }
        });

    // Floating panel: Operation buttons above 3D view
    let screen_rect = ctx.content_rect();
    let panel_height = 220.0;
    let panel_width = 700.0;
    let panel_x = (screen_rect.width() - panel_width) / 2.0;
    let panel_y = 20.0;

    egui::Area::new(egui::Id::new("operation_buttons_panel"))
        .fixed_pos(egui::pos2(panel_x, panel_y))
        .show(ctx, |ui| {
            ui.set_width(panel_width);
            ui.set_height(panel_height);
            egui::Frame::popup(ui.style())
                .fill(egui::Color32::from_rgba_unmultiplied(30, 30, 40, 240))
                .stroke(egui::Stroke::new(1.0, egui::Color32::from_rgba_unmultiplied(100, 100, 120, 200)))
                .show(ui, |ui| {
                    ui.vertical_centered(|ui| {
                        ui.add_space(8.0);
                        ui.heading("Add Operations");
                        ui.add_space(8.0);

                        // Rotation operations
                        ui.label("Rotations:");
                        ui.horizontal(|ui| {
                            if ui.button("1DOF Rot").clicked() {
                                program.operations.push(Operation::OneDofRotOp(0.0, 0.0, 1.0, None));
                            }
                            if ui.button("2DOF Rot").clicked() {
                                program.operations.push(Operation::TwoDofRotOp(None));
                            }
                            if ui.button("3DOF Rot").clicked() {
                                program.operations.push(Operation::ThreeDofRotOp(None));
                            }
                        });

                        ui.add_space(8.0);

                        // Translation operations
                        ui.label("Translations:");
                        ui.horizontal(|ui| {
                            if ui.button("1DOF Trans").clicked() {
                                program.operations.push(Operation::OneDofTransOp(1.0, 0.0, 0.0, None));
                            }
                            if ui.button("2DOF Trans").clicked() {
                                program.operations.push(Operation::TwoDofTransOp(None));
                            }
                            if ui.button("3DOF Trans").clicked() {
                                program.operations.push(Operation::ThreeDofTransOp(None));
                            }
                        });

                        ui.add_space(12.0);
                        ui.separator();
                        ui.add_space(8.0);

                        // Model functions
                        ui.label("Model Functions:");
                        ui.horizontal(|ui| {
                            if ui.button("Tie").clicked() {
                                program.operations.push(Operation::Tie);
                            }
                            if ui.button("Compose").clicked() {
                                program.operations.push(Operation::Compose);
                            }
                            if ui.button("Collapse").clicked() {
                                program.operations.push(Operation::Collapse);
                            }
                        });
                        ui.add_space(8.0);
                    });
                });
        });
}

fn operation_label(op: &Operation) -> String {
    match op {
        Operation::OneDofRotOp(x, y, z, val) => {
            if let Some(v) = val {
                format!("1DOF Rot ({:.1},{:.1},{:.1}) = {:.3}", x, y, z, v)
            } else {
                format!("1DOF Rot ({:.1},{:.1},{:.1}) [var]", x, y, z)
            }
        }
        Operation::TwoDofRotOp(val) => {
            if let Some((v1, v2)) = val {
                format!("2DOF Rot = ({:.3}, {:.3})", v1, v2)
            } else {
                "2DOF Rot [var]".to_string()
            }
        }
        Operation::ThreeDofRotOp(val) => {
            if let Some((v1, v2, v3)) = val {
                format!("3DOF Rot = ({:.3}, {:.3}, {:.3})", v1, v2, v3)
            } else {
                "3DOF Rot [var]".to_string()
            }
        }
        Operation::OneDofTransOp(x, y, z, val) => {
            if let Some(v) = val {
                format!("1DOF Trans ({:.1},{:.1},{:.1}) = {:.3}", x, y, z, v)
            } else {
                format!("1DOF Trans ({:.1},{:.1},{:.1}) [var]", x, y, z)
            }
        }
        Operation::TwoDofTransOp(val) => {
            if let Some((v1, v2)) = val {
                format!("2DOF Trans = ({:.3}, {:.3})", v1, v2)
            } else {
                "2DOF Trans [var]".to_string()
            }
        }
        Operation::ThreeDofTransOp(val) => {
            if let Some((v1, v2, v3)) = val {
                format!("3DOF Trans = ({:.3}, {:.3}, {:.3})", v1, v2, v3)
            } else {
                "3DOF Trans [var]".to_string()
            }
        }
        Operation::Collapse => "Collapse".to_string(),
        Operation::Tie => "Tie".to_string(),
        Operation::Compose => "Compose".to_string(),
    }
}
