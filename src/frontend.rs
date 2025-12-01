use bevy::input::mouse::{MouseMotion, MouseWheel};
use bevy::prelude::*;
use bevy::prelude::MessageReader;
use bevy::window::{WindowPlugin, WindowResolution};
use bevy_egui::{egui, EguiContexts, EguiPlugin, EguiPrimaryContextPass};
use pointer_mk14::evaluator::{Program, Operation, CollapseTarget};
use pointer_mk14::gradient_solver_2::{
    OperationId, NodeId, SolvedModel,
};

// #[derive(Resource)]
// struct SceneState {
//     program: Program,
//     solved_model: Option<SolvedModel>,
//     selected_operation: Option<usize>,
//     needs_solve: bool,
//     error_message: Option<String>,
//     dragging_operation: Option<usize>, // Track which operation is being dragged
//     save_filename: String, // Filename for save/load
// }

// fn main() {
//     println!("Building program using operations:");
    
//     // Get the origin node ID for explicit references
//     let origin_node_id = NodeId::from(0);
    
//     // Build the program using operations
//     let program = Program {
//         operations: vec![
//             Operation::OneDofTransOp(1.0, 0.0, 0.0, Some(1.0), (false, None)),
//             Operation::Tie(None, Some(origin_node_id)),
            
//             Operation::OneDofTransOp(1.0, 0.0, 0.0, None, (false, None)),
//             Operation::Tie(None, Some(origin_node_id)),
            
//             Operation::Collapse(None, None),

//             Operation::OneDofTransOp(0.0, 1.0, 0.0, Some(1.0), (false, None)),
//             Operation::Tie(None, None),
//             Operation::TwoDofTransOp(None),
//             Operation::Tie(None, Some(NodeId::from(1))),
//             Operation::Collapse(None, None),
//         ],
//     };
    
//     // Start Bevy app
//     App::new()
//         .insert_resource(SceneState {
//             program,
//             solved_model: None,
//             selected_operation: None,
//             needs_solve: true,
//             error_message: None,
//             dragging_operation: None,
//             save_filename: "program.json".to_string(),
//         })
//         .insert_resource(ClearColor(Color::srgb(0.02, 0.02, 0.04)))
//         .add_plugins((
//             DefaultPlugins.set(WindowPlugin {
//                 primary_window: Some(Window {
//                     title: "Gradient Viewer 2".to_string(),
//                     resolution: WindowResolution::new(1280, 720),
//                     resizable: true,
//                     ..default()
//                 }),
//                 ..default()
//             }),
//             EguiPlugin::default(),
//         ))
//         .add_systems(Startup, setup_scene)
//         .add_systems(Update, (
//             orbit_camera_controls,
//             draw_node_axes,
//             solve_if_needed,
//         ))
//         .add_systems(EguiPrimaryContextPass, draw_ui)
//         .run();
// }

// #[derive(Component)]
// struct OrbitCamera {
//     focus: Vec3,
//     radius: f32,
//     yaw: f32,
//     pitch: f32,
// }

// fn setup_scene(mut commands: Commands) {
//     commands.spawn((
//         Camera3d::default(),
//         Transform::from_translation(Vec3::new(0.0, 0.0, 5.0)).looking_at(Vec3::ZERO, Vec3::Y),
//         OrbitCamera {
//             focus: Vec3::ZERO,
//             radius: 5.0,
//             yaw: 0.0,
//             pitch: 0.0,
//         },
//     ));

//     commands.spawn((
//         DirectionalLight {
//             illuminance: 15_000.0,
//             shadows_enabled: true,
//             ..default()
//         },
//         Transform::from_translation(Vec3::new(2.0, 4.0, 2.0)).looking_at(Vec3::ZERO, Vec3::Y),
//     ));

//     commands.insert_resource(AmbientLight {
//         color: Color::srgb(1.0, 1.0, 1.0),
//         brightness: 1200.0,
//         affects_lightmapped_meshes: true,
//     });
// }

// fn solve_if_needed(mut state: ResMut<SceneState>) {
//     if state.needs_solve {
//         state.needs_solve = false;
//         state.error_message = None;
        
//         // Use solve_partial to evaluate and solve the full program
//         let full_index = state.program.operations.len();
//         match state.program.solve_partial(full_index) {
//             Ok((solved_model, _)) => {
//                 state.solved_model = Some(solved_model);
//                 println!("  Solver converged!");
//             }
//             Err(e) => {
//                 state.error_message = Some(format!("Solver error: {}", e));
//                 state.solved_model = None;
//                 println!("  Solver failed: {}", e);
//             }
//         }
//     }
// }

// fn draw_node_axes(mut gizmos: Gizmos, state: Res<SceneState>, mut last_selection: Local<Option<usize>>) {
//     const AXIS_LENGTH: f32 = 0.3;
    
//     // Check if selection changed
//     let selection_changed = *last_selection != state.selected_operation;
//     if selection_changed {
//         *last_selection = state.selected_operation;
//     }
    
//     // Determine which solved model to use based on selection
//     let (nodes_to_show, operations_to_show): (Vec<_>, Vec<_>) = if let Some(selected_idx) = state.selected_operation {
//         // Evaluate program up to selected operation index
//         let eval_index = selected_idx + 1;
//         match state.program.solve_partial(eval_index) {
//             Ok((partial_solved_model, _)) => {
//                 (partial_solved_model.nodes.clone(), partial_solved_model.operations.clone())
//             }
//             Err(e) => {
//                 eprintln!("Failed to solve partial model: {}", e);
//                 return;
//             }
//         }
//     } else if let Some(ref solved_model) = state.solved_model {
//         // No selection, show full solved model
//         (solved_model.nodes.clone(), solved_model.operations.clone())
//     } else {
//         return; // No solved model at all
//     };
    
//     // Draw nodes with axis systems
//     for solved_node in nodes_to_show {
//         let transform = &solved_node.position;
        
//         // Extract translation and rotation from RigidTransform
//         let translation = Vec3::new(
//             transform.translation.x.value() as f32,
//             transform.translation.y.value() as f32,
//             transform.translation.z.value() as f32,
//         );
        
//         let q = &transform.rotation;
//         let rotation = Quat::from_xyzw(
//             q.x.value() as f32,
//             q.y.value() as f32,
//             q.z.value() as f32,
//             q.w.value() as f32,
//         );
        
//         // Draw coordinate axes at node
//         let x_axis = rotation * Vec3::X * AXIS_LENGTH;
//         let y_axis = rotation * Vec3::Y * AXIS_LENGTH;
//         let z_axis = rotation * Vec3::Z * AXIS_LENGTH;
        
//         gizmos.line(translation, translation + x_axis, Color::srgb_u8(255, 0, 0)); // Red X
//         gizmos.line(translation, translation + y_axis, Color::srgb_u8(0, 255, 0)); // Green Y
//         gizmos.line(translation, translation + z_axis, Color::srgb_u8(0, 0, 255)); // Blue Z
        
//         // Draw a small sphere at the node position
//         gizmos.sphere(translation, 0.05, Color::srgb_u8(128, 204, 255));
//     }
    
//     // Draw operation lines
//     for solved_op in operations_to_show {
//         let start_pos = Vec3::new(
//             solved_op.start_position.translation.x.value() as f32,
//             solved_op.start_position.translation.y.value() as f32,
//             solved_op.start_position.translation.z.value() as f32,
//         );
        
//         let end_pos = Vec3::new(
//             solved_op.end_position.translation.x.value() as f32,
//             solved_op.end_position.translation.y.value() as f32,
//             solved_op.end_position.translation.z.value() as f32,
//         );
        
//         // Draw line from start to end position
//         gizmos.line(start_pos, end_pos, Color::srgb_u8(255, 255, 0)); // Yellow line
        
//         // Draw small sphere at start position
//         gizmos.sphere(start_pos, 0.03, Color::srgb_u8(255, 200, 0));
//     }
// }

// fn orbit_camera_controls(
//     mut motion_events: MessageReader<MouseMotion>,
//     mut scroll_events: MessageReader<MouseWheel>,
//     mouse_buttons: Res<ButtonInput<MouseButton>>,
//     mut query: Query<(&mut OrbitCamera, &mut Transform)>,
// ) {
//     let mut mouse_delta = Vec2::ZERO;
//     for event in motion_events.read() {
//         mouse_delta += event.delta;
//     }

//     let mut scroll_delta = 0.0;
//     for event in scroll_events.read() {
//         scroll_delta += event.y;
//     }

//     for (mut orbit, mut transform) in &mut query {
//         if mouse_buttons.pressed(MouseButton::Right) && mouse_delta.length_squared() > 0.0 {
//             orbit.yaw -= mouse_delta.x * 0.01;
//             orbit.pitch -= mouse_delta.y * 0.01;
//             orbit.pitch = orbit.pitch.clamp(-1.4, 1.4);
//         }

//         if scroll_delta.abs() > f32::EPSILON {
//             orbit.radius = (orbit.radius - scroll_delta * orbit.radius * 0.1).clamp(0.05, 100.0);
//         }

//         let rotation = Quat::from_rotation_y(orbit.yaw) * Quat::from_rotation_x(orbit.pitch);
//         let offset = rotation * Vec3::new(0.0, 0.0, orbit.radius);
//         transform.translation = orbit.focus + offset;
//         transform.look_at(orbit.focus, Vec3::Y);
//     }
// }

// // Helper function to add an operation and handle selection/insertion
// fn add_operation(state: &mut SceneState, op: Operation) {
//     let insert_pos = if let Some(selected_idx) = state.selected_operation {
//         // Insert after the selected operation
//         selected_idx + 1
//     } else {
//         // Insert at the end
//         state.program.operations.len()
//     };
    
//     state.program.operations.insert(insert_pos, op);
//     // Select the newly added operation
//     state.selected_operation = Some(insert_pos);
//     state.needs_solve = true;
// }

// // Helper function to format stack items for display
// fn format_stack_item(item: &pointer_mk14::gradient_solver_2::StackItem) -> String {
//     match item {
//         pointer_mk14::gradient_solver_2::StackItem::SolveOp(idx) => format!("SolveOp({})", idx),
//         pointer_mk14::gradient_solver_2::StackItem::OperationChain(idx) => format!("Chain({})", idx),
//         pointer_mk14::gradient_solver_2::StackItem::Node(idx) => format!("Node({})", idx),
//     }
// }

// fn format_operation_title(op: &Operation) -> String {
//     match op {
//         Operation::OneDofRotOp(_, _, _, _) => "1-DOF Rotation".to_string(),
//         Operation::TwoDofRotOp(_) => "2-DOF Rotation".to_string(),
//         Operation::ThreeDofRotOp(_) => "3-DOF Rotation".to_string(),
//         Operation::OneDofTransOp(_, _, _, _, _) => "1-DOF Translation".to_string(),
//         Operation::TwoDofTransOp(_) => "2-DOF Translation".to_string(),
//         Operation::ThreeDofTransOp(_) => "3-DOF Translation".to_string(),
//         Operation::Collapse(_, _) => "Collapse".to_string(),
//         Operation::Tie(_, _) => "Tie".to_string(),
//         Operation::Compose(_, _) => "Compose".to_string(),
//     }
// }

// fn draw_ui(mut contexts: EguiContexts, mut state: ResMut<SceneState>, time: Res<Time>) {
//     let Ok(ctx) = contexts.ctx_mut() else {
//         return;
//     };
    
//     // Calculate FPS
//     let fps = if time.delta_secs() > 0.0 {
//         1.0 / time.delta_secs()
//     } else {
//         0.0
//     };
    
//     // Left panel: Operations list
//     egui::SidePanel::left("operations_list")
//         .resizable(true)
//         .default_width(250.0)
//         .show(ctx, |ui| {
//             ui.heading("Operations");
            
//             // FPS display
//             ui.horizontal(|ui| {
//                 ui.label("FPS:");
//                 ui.label(format!("{:.1}", fps));
//             });
//             ui.separator();
            
//             // Save/Load section
//             ui.horizontal(|ui| {
//                 ui.text_edit_singleline(&mut state.save_filename);
//                 if ui.button("💾 Save").clicked() {
//                     match state.program.save(&state.save_filename) {
//                         Ok(_) => {
//                             state.error_message = None;
//                             println!("Program saved to {}", state.save_filename);
//                         }
//                         Err(e) => {
//                             state.error_message = Some(format!("Save error: {}", e));
//                         }
//                     }
//                 }
//                 if ui.button("📂 Load").clicked() {
//                     match Program::load(&state.save_filename) {
//                         Ok(loaded_program) => {
//                             state.program = loaded_program;
//                             state.selected_operation = None;
//                             state.needs_solve = true;
//                             state.error_message = None;
//                             println!("Program loaded from {}", state.save_filename);
//                         }
//                         Err(e) => {
//                             state.error_message = Some(format!("Load error: {}", e));
//                         }
//                     }
//                 }
//             });
            
//             ui.separator();
            
//             // Stack preview at the top - evaluate before mutable borrows
//             let (stack_result, eval_index) = {
//                 let selected_idx = state.selected_operation;
//                 let num_ops = state.program.operations.len();
//                 let eval_idx = selected_idx.map(|idx| idx + 1).unwrap_or(num_ops);
//                 (state.program.evaluate(eval_idx, None), eval_idx)
//             };
            
//             ui.collapsing("Stack Preview", |ui| {
//                 match stack_result {
//                     Ok(output) => {
//                         let stack = &output.stack;
//                         if stack.is_empty() {
//                             ui.label("Stack is empty");
//                         } else {
//                             let op_idx = eval_index.saturating_sub(1);
//                             ui.label(format!("Stack after operation {} ({} items):", op_idx, stack.len()));
//                             for (idx, item) in stack.iter().rev().enumerate() {
//                                 ui.label(format!("  [{}] {}", idx, format_stack_item(item)));
//                             }
//                         }
//                     }
//                     Err(e) => {
//                         ui.label(egui::RichText::new("Evaluation error:").color(egui::Color32::RED));
//                         ui.label(egui::RichText::new(e).color(egui::Color32::RED));
//                     }
//                 }
//             });
//             ui.separator();
            
//             let operations_snapshot = state.program.operations.clone();
//             egui::ScrollArea::vertical().show(ui, |ui| {
//                 let mut selected_idx = None;
//                 let mut delete_idx = None;
//                 let mut drop_target = None;
//                 let pointer_pos = ui.ctx().pointer_latest_pos();
                
//                 for (idx, op) in operations_snapshot.iter().enumerate() {
//                     let is_selected = state.selected_operation == Some(idx);
//                     let label = format!("{}: {}", idx, format_operation_title(op));
                    
//                     let row_response = ui.horizontal(|ui| {
//                         let drag_handle = ui.add(egui::Label::new("☰").sense(egui::Sense::drag()));
//                         if drag_handle.drag_started() {
//                             state.dragging_operation = Some(idx);
//                         }
                        
//                         let label_response = ui.selectable_label(is_selected, label);
//                         if label_response.clicked() {
//                             selected_idx = Some(idx);
//                         }
                        
//                         if ui.small_button("✖").clicked() {
//                             delete_idx = Some(idx);
//                         }
                        
//                         label_response
//                     }).response;
                    
//                     if let Some(dragging_idx) = state.dragging_operation {
//                         if dragging_idx != idx {
//                             if let Some(pos) = pointer_pos {
//                                 if row_response.rect.contains(pos) {
//                                     drop_target = Some(idx);
//                                 }
//                             }
//                         }
//                     }
                    
//                     if state.dragging_operation == Some(idx) {
//                         ui.painter().rect_filled(
//                             row_response.rect.expand(2.0),
//                             2.0,
//                             egui::Color32::from_rgba_unmultiplied(255, 200, 100, 150),
//                         );
//                     } else if drop_target == Some(idx) {
//                         ui.painter().rect_filled(
//                             row_response.rect.expand(2.0),
//                             2.0,
//                             egui::Color32::from_rgba_unmultiplied(100, 150, 255, 80),
//                         );
//                     }
//                 }
                
//                 // Handle reordering on drag end
//                 if let Some(dragging_idx) = state.dragging_operation {
//                     if ui.ctx().input(|i| i.pointer.primary_released()) {
//                         if let Some(target_idx) = drop_target {
//                             if dragging_idx != target_idx {
//                                 let op = state.program.operations.remove(dragging_idx);
//                                 let insert_pos = if target_idx > dragging_idx {
//                                     target_idx.saturating_sub(1)
//                                 } else {
//                                     target_idx
//                                 };
//                                 state.program.operations.insert(insert_pos, op);
                                
//                                 // Update selection
//                                 if state.selected_operation == Some(dragging_idx) {
//                                     state.selected_operation = Some(insert_pos);
//                                 } else if let Some(sel) = state.selected_operation {
//                                     if sel > dragging_idx && sel <= target_idx {
//                                         state.selected_operation = Some(sel - 1);
//                                     } else if sel >= target_idx && sel < dragging_idx {
//                                         state.selected_operation = Some(sel + 1);
//                                     }
//                                 }
//                                 state.needs_solve = true;
//                             }
//                         }
//                         state.dragging_operation = None;
//                     }
//                 }
                
//                 if let Some(idx) = selected_idx {
//                     state.selected_operation = Some(idx);
//                 }
                
//                 if let Some(idx) = delete_idx {
//                     state.program.operations.remove(idx);
//                     if state.selected_operation == Some(idx) {
//                         state.selected_operation = None;
//                     } else if let Some(sel) = state.selected_operation {
//                         if sel > idx {
//                             state.selected_operation = Some(sel - 1);
//                         }
//                     }
//                     if state.dragging_operation == Some(idx) {
//                         state.dragging_operation = None;
//                     } else if let Some(drag) = state.dragging_operation {
//                         if drag > idx {
//                             state.dragging_operation = Some(drag - 1);
//                         }
//                     }
//                     state.needs_solve = true;
//                 }
//             });
//         });
    
//     // Right panel: Properties
//     egui::SidePanel::right("properties")
//         .resizable(true)
//         .default_width(300.0)
//         .show(ctx, |ui| {
//             ui.heading("Properties");
//             ui.separator();
            
//             // Display error message if any
//             if let Some(ref error) = state.error_message {
//                 ui.separator();
//                 ui.label(egui::RichText::new("Error:").color(egui::Color32::RED));
//                 ui.label(egui::RichText::new(error).color(egui::Color32::RED));
//                 ui.separator();
//             }
            
//             if let Some(selected_idx) = state.selected_operation {
//                 if selected_idx < state.program.operations.len() {
//                     // Get available IDs by partially evaluating the program
//                     let eval_index = selected_idx;// + 1;
//                     let output = match state.program.evaluate(eval_index, None) {
//                         Ok(o) => o,
//                         Err(_) => {
//                             // If evaluation fails, skip property editing
//                             return;
//                         }
//                     };
//                     let partial_model = &output.model;
//                     let available_ops = partial_model.get_operation_ids();
//                     let available_nodes = partial_model.get_node_ids();
                    
//                     let op = &mut state.program.operations[selected_idx];
//                     let mut changed = false;
                    
//                     match op {
//                         Operation::OneDofRotOp(x, y, z, value) => {
//                             ui.label("1-DOF Rotation");
//                             changed |= ui.add(egui::Slider::new(x, 0.0..=1.0).text("X")).changed();
//                             changed |= ui.add(egui::Slider::new(y, 0.0..=1.0).text("Y")).changed();
//                             changed |= ui.add(egui::Slider::new(z, 0.0..=1.0).text("Z")).changed();
                            
//                             let is_fixed = value.is_some();
//                             let mut new_is_fixed = is_fixed;
//                             if ui.checkbox(&mut new_is_fixed, "Fixed Value").changed() {
//                                 if new_is_fixed {
//                                     *value = Some(value.unwrap_or(0.0));
//                                 } else {
//                                     *value = None;
//                                 }
//                                 changed = true;
//                             }
                            
//                             if let Some(v) = value {
//                                 changed |= ui.add(egui::Slider::new(v, -3.14..=3.14).text("Value")).changed();
//                             } else {
//                                 ui.label("Value: Variable (Free)");
//                             }
//                         }
//                         Operation::TwoDofRotOp(value) => {
//                             ui.label("2-DOF Rotation");
                            
//                             let is_fixed = value.is_some();
//                             let mut new_is_fixed = is_fixed;
//                             if ui.checkbox(&mut new_is_fixed, "Fixed Values").changed() {
//                                 if new_is_fixed {
//                                     *value = Some(value.unwrap_or((0.0, 0.0)));
//                                 } else {
//                                     *value = None;
//                                 }
//                                 changed = true;
//                             }
                            
//                             if let Some((v1, v2)) = value {
//                                 changed |= ui.add(egui::Slider::new(v1, -3.14..=3.14).text("Value 1")).changed();
//                                 changed |= ui.add(egui::Slider::new(v2, -3.14..=3.14).text("Value 2")).changed();
//                             } else {
//                                 ui.label("Values: Variable (Free)");
//                             }
//                         }
//                         Operation::ThreeDofRotOp(value) => {
//                             ui.label("3-DOF Rotation");
                            
//                             let is_fixed = value.is_some();
//                             let mut new_is_fixed = is_fixed;
//                             if ui.checkbox(&mut new_is_fixed, "Fixed Values").changed() {
//                                 if new_is_fixed {
//                                     *value = Some(value.unwrap_or((0.0, 0.0, 0.0)));
//                                 } else {
//                                     *value = None;
//                                 }
//                                 changed = true;
//                             }
                            
//                             if let Some((v1, v2, v3)) = value {
//                                 changed |= ui.add(egui::Slider::new(v1, -3.14..=3.14).text("Value 1")).changed();
//                                 changed |= ui.add(egui::Slider::new(v2, -3.14..=3.14).text("Value 2")).changed();
//                                 changed |= ui.add(egui::Slider::new(v3, -3.14..=3.14).text("Value 3")).changed();
//                             } else {
//                                 ui.label("Values: Variable (Free)");
//                             }
//                         }
//                         Operation::OneDofTransOp(x, y, z, value, runtime_status) => {
//                             ui.label("1-DOF Translation");
//                             changed |= ui.add(egui::Slider::new(x, 0.0..=1.0).text("X")).changed();
//                             changed |= ui.add(egui::Slider::new(y, 0.0..=1.0).text("Y")).changed();
//                             changed |= ui.add(egui::Slider::new(z, 0.0..=1.0).text("Z")).changed();
                            
//                             let is_fixed = value.is_some();
//                             let mut new_is_fixed = is_fixed;
//                             if ui.checkbox(&mut new_is_fixed, "Fixed Value").changed() {
//                                 if new_is_fixed {
//                                     *value = Some(value.unwrap_or(0.0));
//                                 } else {
//                                     *value = None;
//                                 }
//                                 changed = true;
//                             }
                            
//                             if let Some(v) = value {
//                                 changed |= ui.add(egui::Slider::new(v, -10.0..=10.0).text("Value")).changed();
//                             } else {
//                                 ui.label("Value: Variable (Free)");
//                             }
                            
//                             ui.separator();
//                             ui.label("Runtime Status:");
                            
//                             // Runtime boolean toggle
//                             let mut is_runtime = runtime_status.0;
//                             if ui.checkbox(&mut is_runtime, "Runtime Free").changed() {
//                                 runtime_status.0 = is_runtime;
//                                 changed = true;
//                             }
                            
//                             // Tag text field (enabled only when runtime is true)
//                             ui.horizontal(|ui| {
//                                 ui.label("Tag:");
//                                 let mut tag_text = runtime_status.1.as_ref().map(|s| s.clone()).unwrap_or_default();
//                                 let response = ui.add_enabled(is_runtime, egui::TextEdit::singleline(&mut tag_text));
//                                 if is_runtime && response.changed() {
//                                     runtime_status.1 = if tag_text.is_empty() { None } else { Some(tag_text) };
//                                     changed = true;
//                                 }
//                             });
//                         }
//                         Operation::TwoDofTransOp(value) => {
//                             ui.label("2-DOF Translation");
                            
//                             let is_fixed = value.is_some();
//                             let mut new_is_fixed = is_fixed;
//                             if ui.checkbox(&mut new_is_fixed, "Fixed Values").changed() {
//                                 if new_is_fixed {
//                                     *value = Some(value.unwrap_or((0.0, 0.0)));
//                                 } else {
//                                     *value = None;
//                                 }
//                                 changed = true;
//                             }
                            
//                             if let Some((v1, v2)) = value {
//                                 changed |= ui.add(egui::Slider::new(v1, -10.0..=10.0).text("Value 1")).changed();
//                                 changed |= ui.add(egui::Slider::new(v2, -10.0..=10.0).text("Value 2")).changed();
//                             } else {
//                                 ui.label("Values: Variable (Free)");
//                             }
//                         }
//                         Operation::ThreeDofTransOp(value) => {
//                             ui.label("3-DOF Translation");
                            
//                             let is_fixed = value.is_some();
//                             let mut new_is_fixed = is_fixed;
//                             if ui.checkbox(&mut new_is_fixed, "Fixed Values").changed() {
//                                 if new_is_fixed {
//                                     *value = Some(value.unwrap_or((0.0, 0.0, 0.0)));
//                                 } else {
//                                     *value = None;
//                                 }
//                                 changed = true;
//                             }
                            
//                             if let Some((v1, v2, v3)) = value {
//                                 changed |= ui.add(egui::Slider::new(v1, -10.0..=10.0).text("Value 1")).changed();
//                                 changed |= ui.add(egui::Slider::new(v2, -10.0..=10.0).text("Value 2")).changed();
//                                 changed |= ui.add(egui::Slider::new(v3, -10.0..=10.0).text("Value 3")).changed();
//                             } else {
//                                 ui.label("Values: Variable (Free)");
//                             }
//                         }
//                         Operation::Collapse(op1_opt, target_opt) => {
//                             ui.label("Collapse");
//                             ui.label("Combines two operations into a node, or adds an operation to an existing node");
                            
//                             // Operation 1 dropdown
//                             ui.horizontal(|ui| {
//                                 ui.label("Operation 1:");
//                                 let mut selected_idx = op1_opt.map(|o| o.index());
                                
//                                 egui::ComboBox::from_id_source("collapse_op1")
//                                     .selected_text(if let Some(idx) = selected_idx {
//                                         format!("Op {}", idx)
//                                     } else {
//                                         "None".to_string()
//                                     })
//                                     .show_ui(ui, |ui| {
//                                         if ui.selectable_label(selected_idx.is_none(), "None").clicked() {
//                                             selected_idx = None;
//                                         }
//                                         for &op_id in &available_ops {
//                                             let op_idx = op_id.index();
//                                             if ui.selectable_label(selected_idx == Some(op_idx), format!("Op {}", op_idx)).clicked() {
//                                                 selected_idx = Some(op_idx);
//                                             }
//                                         }
//                                     });
                                
//                                 let new_val = selected_idx.map(|idx| OperationId::from(idx));
//                                 if new_val.map(|o| o.index()) != op1_opt.map(|o| o.index()) {
//                                     *op1_opt = new_val;
//                                     changed = true;
//                                 }
//                             });
                            
//                             // Target dropdown (can be operation or node)
//                             ui.horizontal(|ui| {
//                                 ui.label("Target (Operation or Node):");
                                
//                                 // Determine current selection state
//                                 let current_text = match target_opt {
//                                     Some(CollapseTarget::Operation(op_id)) => format!("Op {}", op_id.index()),
//                                     Some(CollapseTarget::Node(node_id)) => format!("Node {}", node_id.index()),
//                                     None => "None (use stack)".to_string(),
//                                 };
                                
//                                 let mut is_op_selected = false;
//                                 let mut selected_op_idx = None;
//                                 let mut is_node_selected = false;
//                                 let mut selected_node_idx = None;
                                
//                                 if let Some(CollapseTarget::Operation(op_id)) = target_opt {
//                                     is_op_selected = true;
//                                     selected_op_idx = Some(op_id.index());
//                                 } else if let Some(CollapseTarget::Node(node_id)) = target_opt {
//                                     is_node_selected = true;
//                                     selected_node_idx = Some(node_id.index());
//                                 }
                                
//                                 egui::ComboBox::from_id_source("collapse_target")
//                                     .selected_text(current_text)
//                                     .show_ui(ui, |ui| {
//                                         if ui.selectable_label(target_opt.is_none(), "None (use stack)").clicked() {
//                                             *target_opt = None;
//                                             changed = true;
//                                         }
                                        
//                                         ui.separator();
//                                         ui.label("Operations:");
//                                         for &op_id in &available_ops {
//                                             let op_idx = op_id.index();
//                                             let is_selected = is_op_selected && selected_op_idx == Some(op_idx);
//                                             if ui.selectable_label(is_selected, format!("Op {}", op_idx)).clicked() {
//                                                 *target_opt = Some(CollapseTarget::Operation(op_id));
//                                                 changed = true;
//                                             }
//                                         }
                                        
//                                         ui.separator();
//                                         ui.label("Nodes:");
//                                         for &node_id in &available_nodes {
//                                             let node_idx = node_id.index();
//                                             let is_selected = is_node_selected && selected_node_idx == Some(node_idx);
//                                             if ui.selectable_label(is_selected, format!("Node {}", node_idx)).clicked() {
//                                                 *target_opt = Some(CollapseTarget::Node(node_id));
//                                                 changed = true;
//                                             }
//                                         }
//                                     });
//                             });
//                         }
//                         Operation::Tie(op_id_opt, node_id_opt) => {
//                             ui.label("Tie");
//                             ui.label("Ties an operation to a node");
                            
//                             // Operation ID dropdown
//                             ui.horizontal(|ui| {
//                                 ui.label("Operation:");
//                                 let mut selected_idx = op_id_opt.map(|o| o.index());
                                
//                                 egui::ComboBox::from_id_source("tie_operation")
//                                     .selected_text(if let Some(idx) = selected_idx {
//                                         format!("Op {}", idx)
//                                     } else {
//                                         "None".to_string()
//                                     })
//                                     .show_ui(ui, |ui| {
//                                         if ui.selectable_label(selected_idx.is_none(), "None").clicked() {
//                                             selected_idx = None;
//                                         }
//                                         for &op_id in &available_ops {
//                                             let op_idx = op_id.index();
//                                             if ui.selectable_label(selected_idx == Some(op_idx), format!("Op {}", op_idx)).clicked() {
//                                                 selected_idx = Some(op_idx);
//                                             }
//                                         }
//                                     });
                                
//                                 let new_val = selected_idx.map(|idx| OperationId::from(idx));
//                                 if new_val.map(|o| o.index()) != op_id_opt.map(|o| o.index()) {
//                                     *op_id_opt = new_val;
//                                     changed = true;
//                                 }
//                             });
                            
//                             // Node ID dropdown
//                             ui.horizontal(|ui| {
//                                 ui.label("Node:");
//                                 let mut selected_idx = node_id_opt.map(|n| n.index());
                                
//                                 egui::ComboBox::from_id_source("tie_node")
//                                     .selected_text(if let Some(idx) = selected_idx {
//                                         format!("Node {}", idx)
//                                     } else {
//                                         "None".to_string()
//                                     })
//                                     .show_ui(ui, |ui| {
//                                         if ui.selectable_label(selected_idx.is_none(), "None").clicked() {
//                                             selected_idx = None;
//                                         }
//                                         for &node_id in &available_nodes {
//                                             let node_idx = node_id.index();
//                                             if ui.selectable_label(selected_idx == Some(node_idx), format!("Node {}", node_idx)).clicked() {
//                                                 selected_idx = Some(node_idx);
//                                             }
//                                         }
//                                     });
                                
//                                 let new_val = selected_idx.map(|idx| NodeId::from(idx));
//                                 if new_val.map(|n| n.index()) != node_id_opt.map(|n| n.index()) {
//                                     *node_id_opt = new_val;
//                                     changed = true;
//                                 }
//                             });
//                         }
//                         Operation::Compose(op1_id_opt, op2_id_opt) => {
//                             ui.label("Compose");
//                             ui.label("Composes two operations together");
                            
//                             // Operation 1 dropdown
//                             ui.horizontal(|ui| {
//                                 ui.label("Operation 1:");
//                                 let mut selected_idx = op1_id_opt.map(|o| o.index());
                                
//                                 egui::ComboBox::from_id_source("compose_op1")
//                                     .selected_text(if let Some(idx) = selected_idx {
//                                         format!("Op {}", idx)
//                                     } else {
//                                         "None".to_string()
//                                     })
//                                     .show_ui(ui, |ui| {
//                                         if ui.selectable_label(selected_idx.is_none(), "None").clicked() {
//                                             selected_idx = None;
//                                         }
//                                         for &op_id in &available_ops {
//                                             let op_idx = op_id.index();
//                                             if ui.selectable_label(selected_idx == Some(op_idx), format!("Op {}", op_idx)).clicked() {
//                                                 selected_idx = Some(op_idx);
//                                             }
//                                         }
//                                     });
                                
//                                 let new_val = selected_idx.map(|idx| OperationId::from(idx));
//                                 if new_val.map(|o| o.index()) != op1_id_opt.map(|o| o.index()) {
//                                     *op1_id_opt = new_val;
//                                     changed = true;
//                                 }
//                             });
                            
//                             // Operation 2 dropdown
//                             ui.horizontal(|ui| {
//                                 ui.label("Operation 2:");
//                                 let mut selected_idx = op2_id_opt.map(|o| o.index());
                                
//                                 egui::ComboBox::from_id_source("compose_op2")
//                                     .selected_text(if let Some(idx) = selected_idx {
//                                         format!("Op {}", idx)
//                                     } else {
//                                         "None".to_string()
//                                     })
//                                     .show_ui(ui, |ui| {
//                                         if ui.selectable_label(selected_idx.is_none(), "None").clicked() {
//                                             selected_idx = None;
//                                         }
//                                         for &op_id in &available_ops {
//                                             let op_idx = op_id.index();
//                                             if ui.selectable_label(selected_idx == Some(op_idx), format!("Op {}", op_idx)).clicked() {
//                                                 selected_idx = Some(op_idx);
//                                             }
//                                         }
//                                     });
                                
//                                 let new_val = selected_idx.map(|idx| OperationId::from(idx));
//                                 if new_val.map(|o| o.index()) != op2_id_opt.map(|o| o.index()) {
//                                     *op2_id_opt = new_val;
//                                     changed = true;
//                                 }
//                             });
//                         }
//                     }
                    
//                     if changed {
//                         state.needs_solve = true;
//                     }
                    
//                     ui.separator();
//                     if ui.button("Delete").clicked() {
//                         state.program.operations.remove(selected_idx);
//                         state.selected_operation = None;
//                         state.needs_solve = true;
//                     }
//                 }
//             } else {
//                 ui.label("No operation selected");
//             }
//         });
    
//     // Bottom panel: Operation buttons
//     egui::TopBottomPanel::bottom("operation_buttons")
//         .resizable(true)
//         .default_height(100.0)
//         .show(ctx, |ui| {
//             ui.heading("Add Operations");
//             ui.horizontal(|ui| {
//                 ui.group(|ui| {
//                     ui.label("Rotations:");
//                     if ui.button("1-DOF Rot").clicked() {
//                         add_operation(&mut state, Operation::OneDofRotOp(1.0, 0.0, 0.0, Some(0.0)));
//                     }
//                     if ui.button("2-DOF Rot").clicked() {
//                         add_operation(&mut state, Operation::TwoDofRotOp(Some((0.0, 0.0))));
//                     }
//                     if ui.button("3-DOF Rot").clicked() {
//                         add_operation(&mut state, Operation::ThreeDofRotOp(Some((0.0, 0.0, 0.0))));
//                     }
//                 });
                
//                 ui.group(|ui| {
//                     ui.label("Translations:");
//                     if ui.button("1-DOF Trans").clicked() {
//                         add_operation(&mut state, Operation::OneDofTransOp(1.0, 0.0, 0.0, Some(0.0), (false, None)));
//                     }
//                     if ui.button("2-DOF Trans").clicked() {
//                         add_operation(&mut state, Operation::TwoDofTransOp(Some((0.0, 0.0))));
//                     }
//                     if ui.button("3-DOF Trans").clicked() {
//                         add_operation(&mut state, Operation::ThreeDofTransOp(Some((0.0, 0.0, 0.0))));
//                     }
//                 });
                
//                 ui.group(|ui| {
//                     ui.label("Control:");
//                     if ui.button("Tie").clicked() {
//                         add_operation(&mut state, Operation::Tie(None, None));
//                     }
//                     if ui.button("Compose").clicked() {
//                         add_operation(&mut state, Operation::Compose(None, None));
//                     }
//                     if ui.button("Collapse").clicked() {
//                         add_operation(&mut state, Operation::Collapse(None, None));
//                     }
//                 });
//             });
//         });
// }


fn main() {
    println!("Hello, world!");
}