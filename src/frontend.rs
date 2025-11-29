use bevy::input::mouse::{MouseMotion, MouseWheel};
use bevy::prelude::*;
use bevy::prelude::MessageReader;
use bevy::window::{WindowPlugin, WindowResolution};
use bevy_egui::{egui, EguiContexts, EguiPlugin, EguiPrimaryContextPass};
use pointer_mk14::evaluator::{Program, Operation};
use pointer_mk14::gradient_solver_2::{
    Model, SolverState, OperationId, OperationChainId, NodeId,
};
use pointer_mk14::rigid_transform::RigidTransform;
use pointer_mk14::dual::Dual;
use pointer_mk14::translation::Translation as DualTranslation;
use pointer_mk14::quaternion::Quaternion;

#[derive(Resource)]
struct SceneState {
    program: Program,
    node_positions: Vec<RigidTransform>,
    selected_operation: Option<usize>,
    needs_solve: bool,
    error_message: Option<String>,
}

fn main() {
    println!("Building program using operations:");
    
    // Get the origin node ID for explicit references
    let origin_node_id = NodeId::from(0);
    
    // Build the program using operations
    let program = Program {
        operations: vec![
            // Branch 1: Create a fixed translation operation (1.0, 0.0, 0.0) with value 1.0
            Operation::OneDofTransOp(1.0, 0.0, 0.0, Some(1.0)),
            // Tie the operation to the origin node (operation from stack, node explicitly specified)
            Operation::Tie(None, Some(origin_node_id)),
            
            // Branch 2: Create a variable translation operation (1.0, 0.0, 0.0) with no fixed value
            Operation::OneDofTransOp(1.0, 0.0, 0.0, None),
            // Tie the operation to the origin node (operation from stack, node explicitly specified)
            Operation::Tie(None, Some(origin_node_id)),
            
            // Collapse the two chains into a single node (both chains from stack)
            Operation::Collapse(None, None),

            Operation::OneDofTransOp(0.0, 1.0, 0.0, Some(1.0)),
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
            node_positions: Vec::new(),
            selected_operation: None,
            needs_solve: true,
            error_message: None,
        })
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
        .add_systems(Update, (
            orbit_camera_controls,
            draw_node_axes,
            solve_if_needed,
        ))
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
        
        // Evaluate and solve the program
        let model_result = state.program.evaluate();
        let model = match model_result {
            Ok(m) => m,
            Err(e) => {
                state.error_message = Some(format!("Evaluation error: {}", e));
                state.node_positions.clear();
                return;
            }
        };
        
        let solver_result = state.program.solve();
        
        // Extract node positions from solver result
        state.node_positions.clear();
        match solver_result {
            Ok(solver_state) => {
            let num_vars = model.vars();
            let num_nodes = model.num_nodes();
            
            for node_idx in 0..num_nodes {
                let offset = num_vars + node_idx * 6;
                if offset + 5 < solver_state.values.len() {
                    let tx = solver_state.values[offset];
                    let ty = solver_state.values[offset + 1];
                    let tz = solver_state.values[offset + 2];
                    let rx = solver_state.values[offset + 3];
                    let ry = solver_state.values[offset + 4];
                    let rz = solver_state.values[offset + 5];
                    
                    let translation = DualTranslation::new(
                        Dual::constant(tx),
                        Dual::constant(ty),
                        Dual::constant(tz),
                    );
                    let rotation = Quaternion::exp(&[
                        Dual::constant(rx),
                        Dual::constant(ry),
                        Dual::constant(rz),
                    ]);
                    let transform = RigidTransform::new(rotation, translation);
                    state.node_positions.push(transform);
                } else {
                    state.node_positions.push(RigidTransform::identity());
                }
            }
            
                println!("  Solver converged! Final loss: {}", solver_state.final_loss);
            }
            Err(e) => {
                state.error_message = Some(format!("Solver error: {}", e));
                // If solve failed, use identity transforms
                let num_nodes = model.num_nodes();
                state.node_positions = vec![RigidTransform::identity(); num_nodes];
                println!("  Solver failed: {}", e);
            }
        }
    }
}

fn draw_node_axes(mut gizmos: Gizmos, state: Res<SceneState>) {
    const AXIS_LENGTH: f32 = 0.3;
    
    for (node_idx, transform) in state.node_positions.iter().enumerate() {
        // Extract translation and rotation from RigidTransform
        let translation = Vec3::new(
            transform.translation.x.value() as f32,
            transform.translation.y.value() as f32,
            transform.translation.z.value() as f32,
        );
        
        let q = &transform.rotation;
        let rotation = Quat::from_xyzw(
            q.x.value() as f32,
            q.y.value() as f32,
            q.z.value() as f32,
            q.w.value() as f32,
        );
        
        // Draw coordinate axes at node
        let x_axis = rotation * Vec3::X * AXIS_LENGTH;
        let y_axis = rotation * Vec3::Y * AXIS_LENGTH;
        let z_axis = rotation * Vec3::Z * AXIS_LENGTH;
        
        gizmos.line(translation, translation + x_axis, Color::srgb_u8(255, 0, 0)); // Red X
        gizmos.line(translation, translation + y_axis, Color::srgb_u8(0, 255, 0)); // Green Y
        gizmos.line(translation, translation + z_axis, Color::srgb_u8(0, 0, 255)); // Blue Z
        
        // Draw a small sphere at the node position
        gizmos.sphere(translation, 0.05, Color::srgb_u8(128, 204, 255));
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

// Helper functions to get available IDs by partially evaluating the program
fn get_available_operation_ids(program: &Program, up_to_index: usize) -> Vec<usize> {
    let mut available = Vec::new();
    for (idx, op) in program.operations.iter().enumerate().take(up_to_index) {
        match op {
            Operation::OneDofRotOp(_, _, _, _)
            | Operation::TwoDofRotOp(_)
            | Operation::ThreeDofRotOp(_)
            | Operation::OneDofTransOp(_, _, _, _)
            | Operation::TwoDofTransOp(_)
            | Operation::ThreeDofTransOp(_) => {
                available.push(idx);
            }
            _ => {}
        }
    }
    available
}

fn get_available_node_ids(program: &Program, up_to_index: usize) -> Vec<usize> {
    // Always include origin node (0)
    let mut available = vec![0];
    
    // Partially evaluate to see what nodes exist
    let partial_program = Program {
        operations: program.operations[..up_to_index].to_vec(),
    };
    if let Ok(model) = partial_program.evaluate() {
        let num_nodes = model.num_nodes();
        
        // Add all nodes that exist
        for i in 1..num_nodes {
            available.push(i);
        }
    }
    
    available
}

fn get_available_chain_ids(program: &Program, up_to_index: usize) -> Vec<usize> {
    // Partially evaluate to see what chains exist
    let partial_program = Program {
        operations: program.operations[..up_to_index].to_vec(),
    };
    if let Ok(model) = partial_program.evaluate() {
        return (0..model.operation_chains.len()).collect();
    }
    
    Vec::new()
}

fn format_operation_title(op: &Operation) -> String {
    match op {
        Operation::OneDofRotOp(_, _, _, _) => "1-DOF Rotation".to_string(),
        Operation::TwoDofRotOp(_) => "2-DOF Rotation".to_string(),
        Operation::ThreeDofRotOp(_) => "3-DOF Rotation".to_string(),
        Operation::OneDofTransOp(_, _, _, _) => "1-DOF Translation".to_string(),
        Operation::TwoDofTransOp(_) => "2-DOF Translation".to_string(),
        Operation::ThreeDofTransOp(_) => "3-DOF Translation".to_string(),
        Operation::Collapse(_, _) => "Collapse".to_string(),
        Operation::Tie(_, _) => "Tie".to_string(),
        Operation::Compose(_, _) => "Compose".to_string(),
    }
}

fn draw_ui(mut contexts: EguiContexts, mut state: ResMut<SceneState>) {
    let Ok(ctx) = contexts.ctx_mut() else {
        return;
    };
    
    // Left panel: Operations list
    egui::SidePanel::left("operations_list")
        .resizable(true)
        .default_width(250.0)
        .show(ctx, |ui| {
            ui.heading("Operations");
            ui.separator();
            
            egui::ScrollArea::vertical().show(ui, |ui| {
                let mut selected_idx = None;
                let mut delete_idx = None;
                
                for (idx, op) in state.program.operations.iter().enumerate() {
                    let is_selected = state.selected_operation == Some(idx);
                    let label = format!("{}: {}", idx, format_operation_title(op));
                    
                    ui.horizontal(|ui| {
                        if ui.selectable_label(is_selected, label).clicked() {
                            selected_idx = Some(idx);
                        }
                        
                        if ui.small_button("✖").clicked() {
                            delete_idx = Some(idx);
                        }
                    });
                }
                
                if let Some(idx) = selected_idx {
                    state.selected_operation = Some(idx);
                }
                
                if let Some(idx) = delete_idx {
                    state.program.operations.remove(idx);
                    // Clear selection if deleted operation was selected
                    if state.selected_operation == Some(idx) {
                        state.selected_operation = None;
                    } else if let Some(sel) = state.selected_operation {
                        // Adjust selection if an operation before the selected one was deleted
                        if sel > idx {
                            state.selected_operation = Some(sel - 1);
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
                    // Get available IDs before mutable borrow
                    let available_ops = get_available_operation_ids(&state.program, selected_idx);
                    let available_nodes = get_available_node_ids(&state.program, selected_idx);
                    let available_chains = get_available_chain_ids(&state.program, selected_idx);
                    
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
                        Operation::OneDofTransOp(x, y, z, value) => {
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
                        Operation::Collapse(chain1_opt, chain2_opt) => {
                            ui.label("Collapse");
                            ui.label("Combines two chains into a node");
                            
                            // Chain 1 dropdown
                            ui.horizontal(|ui| {
                                ui.label("Chain 1:");
                                let mut selected_idx = chain1_opt.map(|c| c.index());
                                
                                egui::ComboBox::from_id_source("collapse_chain1")
                                    .selected_text(if let Some(idx) = selected_idx {
                                        format!("Chain {}", idx)
                                    } else {
                                        "None".to_string()
                                    })
                                    .show_ui(ui, |ui| {
                                        if ui.selectable_label(selected_idx.is_none(), "None").clicked() {
                                            selected_idx = None;
                                        }
                                        for &chain_idx in &available_chains {
                                            if ui.selectable_label(selected_idx == Some(chain_idx), format!("Chain {}", chain_idx)).clicked() {
                                                selected_idx = Some(chain_idx);
                                            }
                                        }
                                    });
                                
                                let new_val = selected_idx.map(|idx| OperationChainId::from(idx));
                                if new_val.map(|c| c.index()) != chain1_opt.map(|c| c.index()) {
                                    *chain1_opt = new_val;
                                    changed = true;
                                }
                            });
                            
                            // Chain 2 dropdown
                            ui.horizontal(|ui| {
                                ui.label("Chain 2:");
                                let mut selected_idx = chain2_opt.map(|c| c.index());
                                
                                egui::ComboBox::from_id_source("collapse_chain2")
                                    .selected_text(if let Some(idx) = selected_idx {
                                        format!("Chain {}", idx)
                                    } else {
                                        "None".to_string()
                                    })
                                    .show_ui(ui, |ui| {
                                        if ui.selectable_label(selected_idx.is_none(), "None").clicked() {
                                            selected_idx = None;
                                        }
                                        for &chain_idx in &available_chains {
                                            if ui.selectable_label(selected_idx == Some(chain_idx), format!("Chain {}", chain_idx)).clicked() {
                                                selected_idx = Some(chain_idx);
                                            }
                                        }
                                    });
                                
                                let new_val = selected_idx.map(|idx| OperationChainId::from(idx));
                                if new_val.map(|c| c.index()) != chain2_opt.map(|c| c.index()) {
                                    *chain2_opt = new_val;
                                    changed = true;
                                }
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
                                        for &op_idx in &available_ops {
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
                                        for &node_idx in &available_nodes {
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
                        Operation::Compose(chain_id_opt, op_id_opt) => {
                            ui.label("Compose");
                            ui.label("Composes an operation onto a chain");
                            
                            // Chain ID dropdown
                            ui.horizontal(|ui| {
                                ui.label("Chain:");
                                let mut selected_idx = chain_id_opt.map(|c| c.index());
                                
                                egui::ComboBox::from_id_source("compose_chain")
                                    .selected_text(if let Some(idx) = selected_idx {
                                        format!("Chain {}", idx)
                                    } else {
                                        "None".to_string()
                                    })
                                    .show_ui(ui, |ui| {
                                        if ui.selectable_label(selected_idx.is_none(), "None").clicked() {
                                            selected_idx = None;
                                        }
                                        for &chain_idx in &available_chains {
                                            if ui.selectable_label(selected_idx == Some(chain_idx), format!("Chain {}", chain_idx)).clicked() {
                                                selected_idx = Some(chain_idx);
                                            }
                                        }
                                    });
                                
                                let new_val = selected_idx.map(|idx| OperationChainId::from(idx));
                                if new_val.map(|c| c.index()) != chain_id_opt.map(|c| c.index()) {
                                    *chain_id_opt = new_val;
                                    changed = true;
                                }
                            });
                            
                            // Operation ID dropdown
                            ui.horizontal(|ui| {
                                ui.label("Operation:");
                                let mut selected_idx = op_id_opt.map(|o| o.index());
                                
                                egui::ComboBox::from_id_source("compose_operation")
                                    .selected_text(if let Some(idx) = selected_idx {
                                        format!("Op {}", idx)
                                    } else {
                                        "None".to_string()
                                    })
                                    .show_ui(ui, |ui| {
                                        if ui.selectable_label(selected_idx.is_none(), "None").clicked() {
                                            selected_idx = None;
                                        }
                                        for &op_idx in &available_ops {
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
                        state.program.operations.push(Operation::OneDofRotOp(1.0, 0.0, 0.0, Some(0.0)));
                        state.needs_solve = true;
                    }
                    if ui.button("2-DOF Rot").clicked() {
                        state.program.operations.push(Operation::TwoDofRotOp(Some((0.0, 0.0))));
                        state.needs_solve = true;
                    }
                    if ui.button("3-DOF Rot").clicked() {
                        state.program.operations.push(Operation::ThreeDofRotOp(Some((0.0, 0.0, 0.0))));
                        state.needs_solve = true;
                    }
                });
                
                ui.group(|ui| {
                    ui.label("Translations:");
                    if ui.button("1-DOF Trans").clicked() {
                        state.program.operations.push(Operation::OneDofTransOp(1.0, 0.0, 0.0, Some(0.0)));
                        state.needs_solve = true;
                    }
                    if ui.button("2-DOF Trans").clicked() {
                        state.program.operations.push(Operation::TwoDofTransOp(Some((0.0, 0.0))));
                        state.needs_solve = true;
                    }
                    if ui.button("3-DOF Trans").clicked() {
                        state.program.operations.push(Operation::ThreeDofTransOp(Some((0.0, 0.0, 0.0))));
                        state.needs_solve = true;
                    }
                });
                
                ui.group(|ui| {
                    ui.label("Control:");
                    if ui.button("Tie").clicked() {
                        state.program.operations.push(Operation::Tie(None, None));
                        state.needs_solve = true;
                    }
                    if ui.button("Compose").clicked() {
                        state.program.operations.push(Operation::Compose(None, None));
                        state.needs_solve = true;
                    }
                    if ui.button("Collapse").clicked() {
                        state.program.operations.push(Operation::Collapse(None, None));
                        state.needs_solve = true;
                    }
                });
            });
        });
}
