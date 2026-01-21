use bevy::prelude::*;
use bevy::input::mouse::{MouseMotion, MouseWheel};
use bevy::prelude::MessageReader;
use bevy::window::{PrimaryWindow, WindowPlugin, WindowResolution};
use bevy_egui::{egui, EguiContexts, EguiPlugin, EguiPrimaryContextPass};
use bevy_picking::prelude::*;
use bevy_picking::hover::HoverMap;
use std::collections::{HashMap, HashSet};
use crate::gradient_solver::solve_system_best_effort;
use crate::model::{ConstraintStatus, ConstraintType, InputType, Node, NodeId, OperationType, Solved, SolvedValue, System, Unsolved, Value, VarId};
use crate::rigid_transform::RigidTransform;
use crate::quaternion::Quaternion;
use crate::translation::Translation;
use crate::dual::{self, Dual};
use crate::loads::{
    build_constraint_plan, build_generalized_forces, build_node_statuses_from_load_config,
    build_residual_from_plan, get_zero_vector, solve_lagrange_multipliers, LoadConfig, RowSpec,
};
use crate::runtime::{prepare_runtime_solve, RuntimeConfig};

// use arcball::{
//     arcball_highlight_system, update_arcball_segments, ArcballMaterialCache, ArcballMeshCache,
// };
// use gizmo::{
//     axis_gizmo_input, axis_highlight_system, refresh_display_model, render_solved_model,
//     rotation_ring_normals, update_axis_gizmos, AxisGizmoCache, AxisGizmoDragState,
//     AxisGizmoHoverState, AxisMaterialCache, DisplaySolvedModel, NodeOverrides,
//     ROTATION_RING_WORLD_RADIUS,
// };

// const CAMERA_MIN_RADIUS: f32 = 0.05;
// const CAMERA_MAX_RADIUS: f32 = 100.0;
// const ORTHO_MIN_WORLD_HEIGHT: f32 = 1e-4;
// const ORTHO_MAX_WORLD_HEIGHT: f32 = 4000.0;
// const DEFAULT_WINDOW_HEIGHT: f32 = 720.0;
// const CAMERA_FOV: f32 = std::f32::consts::FRAC_PI_4;
// const ROTATION_SPEED: f32 = 0.01;
// const PAN_SENSITIVITY: f32 = 0.0025;
// const MAX_PITCH: f32 = std::f32::consts::FRAC_PI_2 - 0.01;
// const OPERATION_HOVER_THRESHOLD: f32 = 14.0;
// const ALWAYS_SHOW_FINAL_MODEL: bool = true;
// const ROTATION_RING_HOVER_THRESHOLD: f32 = 16.0;

// #[derive(Clone, Copy, PartialEq, Eq)]
// enum ProjectionMode {
//     Perspective,
//     Orthographic,
// }

// #[derive(Resource, Clone, Copy, PartialEq, Eq)]
// struct ProjectionState {
//     mode: ProjectionMode,
// }

// impl Default for ProjectionState {
//     fn default() -> Self {
//         Self {
//             mode: ProjectionMode::Perspective,
//         }
//     }
// }

#[derive(Resource)]
pub(crate) struct SceneState {
    pub solved_system: Option<System<Solved>>,
    pub compile_solved_system: Option<System<Solved>>,
    pub use_runtime_mode: bool,
    pub show_fixed_constraint_vectors: bool,
    pub show_positions: bool,
    pub runtime_free_vars: HashSet<String>,
    pub runtime_offsets: HashMap<String, f64>,
    pub runtime_error: Option<String>,
    pub load_operation_statuses: HashMap<String, ConstraintStatus>,
    pub load_operation_inputs: HashMap<String, InputType>,
    pub blocks: Vec<UiBlock>,
    pub next_block_id: u64,
    pub block_add_kind: UiBlockKind,
    pub dragging_block: Option<u64>,
}

// #[derive(Clone, Copy)]
// pub(crate) struct HoveredOperation {
//     program_index: usize,
//     solve_index: usize,
//     screen_distance: f32,
// }

// #[derive(Resource, Default)]
// pub(crate) struct OperationHoverState {
//     hovered: Option<HoveredOperation>,
// }

pub fn run_frontend(solved_system: System<Solved>) {
    App::new()
        .insert_resource(SceneState {
            solved_system: Some(solved_system.clone()),
            compile_solved_system: Some(solved_system),
            use_runtime_mode: false,
            show_fixed_constraint_vectors: false,
            show_positions: true,
            runtime_free_vars: HashSet::new(),
            runtime_offsets: HashMap::new(),
            runtime_error: None,
            load_operation_statuses: HashMap::new(),
            load_operation_inputs: HashMap::new(),
            blocks: vec![UiBlock::new(UiBlockKind::Script, 1)],
            next_block_id: 2,
            block_add_kind: UiBlockKind::Script,
            dragging_block: None,
        })
        .insert_resource(DisplaySolvedSystem::default())
        .insert_resource(HoveredElement::default())
        .insert_resource(ClearColor(Color::srgb(0.02, 0.02, 0.04)))
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "Gradient Viewer".to_string(),
                resolution: WindowResolution::new(1280, 720),
                resizable: true,
                ..default()
            }),
            ..default()
        }))
        .add_plugins(EguiPlugin::default())
        .add_plugins(MeshPickingPlugin)
        .add_systems(Startup, setup_scene)
        .add_systems(
            Update,
            (
                refresh_display_system,
                render_solved_system,
                update_position_axis_meshes,
                update_operation_meshes,
                update_hover_state,
                orbit_camera_controls,
            ),
        )
        .add_systems(EguiPrimaryContextPass, draw_ui)
        .run();
}

pub fn run_frontend_with_updates(
    initial_system: System<Solved>,
    update_receiver: crossbeam_channel::Receiver<System<Solved>>,
) {
    App::new()
        .insert_resource(SceneState {
            solved_system: Some(initial_system.clone()),
            compile_solved_system: Some(initial_system),
            use_runtime_mode: false,
            show_fixed_constraint_vectors: false,
            show_positions: true,
            runtime_free_vars: HashSet::new(),
            runtime_offsets: HashMap::new(),
            runtime_error: None,
            load_operation_statuses: HashMap::new(),
            load_operation_inputs: HashMap::new(),
            blocks: vec![UiBlock::new(UiBlockKind::Script, 1)],
            next_block_id: 2,
            block_add_kind: UiBlockKind::Script,
            dragging_block: None,
        })
        .insert_resource(UpdateReceiver(update_receiver))
        .insert_resource(DisplaySolvedSystem::default())
        .insert_resource(HoveredElement::default())
        .insert_resource(ClearColor(Color::srgb(0.02, 0.02, 0.04)))
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "Gradient Viewer (Live)".to_string(),
                resolution: WindowResolution::new(1280, 720),
                resizable: true,
                ..default()
            }),
            ..default()
        }))
        .add_plugins(EguiPlugin::default())
        .add_plugins(MeshPickingPlugin)
        .add_systems(Startup, setup_scene)
        .add_systems(
            Update,
            (
                handle_file_updates,
                refresh_display_system,
                render_solved_system,
                update_position_axis_meshes,
                update_operation_meshes,
                update_hover_state,
                orbit_camera_controls,
            ),
        )
        .add_systems(EguiPrimaryContextPass, draw_ui)
        .run();
}

#[derive(Resource)]
struct UpdateReceiver(crossbeam_channel::Receiver<System<Solved>>);

fn handle_file_updates(
    mut state: ResMut<SceneState>,
    receiver: Res<UpdateReceiver>,
) {
    // Try to receive all pending updates (take the latest)
    let mut latest_update = None;
    while let Ok(update) = receiver.0.try_recv() {
        latest_update = Some(update);
    }
    if let Some(update) = latest_update {
        println!("Updating system from file change...");
        state.compile_solved_system = Some(update);
        apply_runtime_mode(&mut state);
    }
}

fn apply_runtime_mode(state: &mut SceneState) {
    if !state.use_runtime_mode {
        state.solved_system = state.compile_solved_system.clone();
        state.runtime_error = None;
        return;
    }

    let Some(compile_solved) = state.compile_solved_system.as_ref() else {
        state.runtime_error = Some("No compile-time system loaded".to_string());
        return;
    };

    match build_runtime_solved(
        compile_solved,
        &state.runtime_free_vars,
        &state.runtime_offsets,
    ) {
        Ok((runtime_solved, converged)) => {
            state.solved_system = Some(runtime_solved);
            if converged {
                state.runtime_error = None;
            } else {
                state.runtime_error = Some("Warning: Solver did not converge - result may be inaccurate".to_string());
            }
        }
        Err(err) => {
            state.runtime_error = Some(err);
            state.solved_system = state.compile_solved_system.clone();
        }
    }
}

fn build_runtime_solved(
    compile_solved: &System<Solved>,
    runtime_free_vars: &HashSet<String>,
    runtime_offsets: &HashMap<String, f64>,
) -> Result<(System<Solved>, bool), String> {
    let runtime_config = RuntimeConfig {
        free_vars: runtime_free_vars.iter().cloned().collect(),
        vars_offset: runtime_offsets.clone(),
    };

    let runtime_unsolved = prepare_runtime_solve(compile_solved, &runtime_config)?;
    let var_map = build_var_map(&runtime_unsolved);
    let position_node_map = build_position_node_map(&runtime_unsolved);
    let num_vars = var_map.len();
    let num_position_nodes = position_node_map.len();
    let total_vars = num_vars + num_position_nodes * 6;

    let mut initial_values = vec![0.0; total_vars];

    let mut solved_var_values = HashMap::new();
    for (node, _) in &compile_solved.nodes {
        if let Node::Operation { op_type, .. } = node {
            match op_type {
                OperationType::OneDofRot { angle, .. }
                | OperationType::OneDofTrans { dist: angle, .. } => {
        if let SolvedValue::Free(var_id, value)
        | SolvedValue::Solved(var_id, value)
        | SolvedValue::Const(var_id, value) = angle
        {
            solved_var_values.insert(*var_id, *value);
        }
    }
    OperationType::TwoDofRot { a, b } | OperationType::TwoDofTrans { a, b } => {
        if let SolvedValue::Free(var_id, value)
        | SolvedValue::Solved(var_id, value)
        | SolvedValue::Const(var_id, value) = a
        {
            solved_var_values.insert(*var_id, *value);
        }
        if let SolvedValue::Free(var_id, value)
        | SolvedValue::Solved(var_id, value)
        | SolvedValue::Const(var_id, value) = b
        {
            solved_var_values.insert(*var_id, *value);
        }
    }
    OperationType::ThreeDofRot { a, b, c }
    | OperationType::ThreeDofTrans { a, b, c } => {
        for val in [a, b, c] {
            if let SolvedValue::Free(var_id, value)
            | SolvedValue::Solved(var_id, value)
            | SolvedValue::Const(var_id, value) = val
            {
                solved_var_values.insert(*var_id, *value);
            }
        }
    }
            }
        }
    }

    for (var_id, idx) in &var_map {
        if let Some(value) = solved_var_values.get(var_id) {
            initial_values[*idx] = *value;
        }
    }

    for (idx, (node, _)) in compile_solved.nodes.iter().enumerate() {
        if let Node::Position { pose, .. } = node {
            if let Some(position_idx) = position_node_map.get(&idx) {
                let log = pose.log();
                let offset = num_vars + position_idx * 6;
                for i in 0..6 {
                    initial_values[offset + i] = log[i].value();
                }
            }
        }
    }

    let mut solve_mask = vec![true; total_vars];
    if num_position_nodes > 0 {
        for i in 0..6 {
            solve_mask[num_vars + i] = false;
        }
    }

    // Use best-effort solver for runtime - we want to show partial results even if not converged
    solve_system_best_effort(&runtime_unsolved, &initial_values, &solve_mask, None)
}

fn build_var_map(system: &System<Unsolved>) -> HashMap<VarId, usize> {
    let mut var_map = HashMap::new();
    let mut var_idx = 0;

    for (node, _) in &system.nodes {
        if let Node::Operation { op_type, .. } = node {
            match op_type {
                OperationType::OneDofRot { angle, .. }
                | OperationType::OneDofTrans { dist: angle, .. } => {
                    if let Value::Var(var_id) | Value::Free(var_id) = angle {
                        if !var_map.contains_key(var_id) {
                            var_map.insert(*var_id, var_idx);
                            var_idx += 1;
                        }
                    }
                }
                OperationType::TwoDofRot { a, b } | OperationType::TwoDofTrans { a, b } => {
                    if let Value::Var(var_id) | Value::Free(var_id) = a {
                        if !var_map.contains_key(var_id) {
                            var_map.insert(*var_id, var_idx);
                            var_idx += 1;
                        }
                    }
                    if let Value::Var(var_id) | Value::Free(var_id) = b {
                        if !var_map.contains_key(var_id) {
                            var_map.insert(*var_id, var_idx);
                            var_idx += 1;
                        }
                    }
                }
                OperationType::ThreeDofRot { a, b, c }
                | OperationType::ThreeDofTrans { a, b, c } => {
                    for val in [a, b, c] {
                        if let Value::Var(var_id) | Value::Free(var_id) = val {
                            if !var_map.contains_key(var_id) {
                                var_map.insert(*var_id, var_idx);
                                var_idx += 1;
                            }
                        }
                    }
                }
            }
        }
    }

    var_map
}

fn build_position_node_map(system: &System<Unsolved>) -> HashMap<usize, usize> {
    let mut position_map = HashMap::new();
    let mut position_idx = 0;

    for (node_id, (node, _)) in system.nodes.iter().enumerate() {
        if matches!(node, Node::Position { .. }) {
            position_map.insert(node_id, position_idx);
            position_idx += 1;
        }
    }

    position_map
}

fn compute_fixed_operation_loads(
    system: &System<Solved>,
    load_statuses: &HashMap<String, ConstraintStatus>,
) -> Result<Vec<(String, Vec<(String, f64)>)>, String> {
    let load_config = LoadConfig {
        operation_statuses: load_statuses.clone(),
    };
    let node_statuses = build_node_statuses_from_load_config(system, &load_config)?;
    let node_status = |node_id: NodeId| {
        node_statuses
            .get(&node_id)
            .cloned()
            .unwrap_or(ConstraintStatus::Passive)
    };

    let plan = build_constraint_plan(system, &node_status)?;
    let residual_fn = build_residual_from_plan(system, &plan);
    let zero_vector = get_zero_vector(&plan.input_vector_ids);
    let jacobian = dual::jacobian(&residual_fn, &zero_vector)
        .map_err(|err| format!("failed to compute jacobian: {err}"))?;
    let generalized_forces = build_generalized_forces(system, &plan.input_vector_ids, &node_status);
    let lambda = solve_lagrange_multipliers(&jacobian, &generalized_forces)?;

    if lambda.len() < plan.total_rows {
        return Err("load solver produced fewer rows than expected".to_string());
    }

    let is_fixed_operation = |node_id: NodeId| -> bool {
        matches!(node_statuses.get(&node_id), Some(ConstraintStatus::Fixed))
            && matches!(system.nodes[node_id.0].0, Node::Operation { .. })
    };

    let mut rows = Vec::new();
    for row in &plan.rows {
        let fixed_node = if is_fixed_operation(row.second) {
            Some(row.second)
        } else if is_fixed_operation(row.first) {
            Some(row.first)
        } else {
            None
        };
        let Some(fixed_node) = fixed_node else {
            continue;
        };

        let first_name = system.get_node_name(row.first).unwrap_or("?");
        let second_name = system.get_node_name(row.second).unwrap_or("?");
        let fixed_name = system.get_node_name(fixed_node).unwrap_or("?");
        let base_name = format!("fixed {fixed_name}: {first_name} - {second_name}");
        let mut values = Vec::new();
        for (idx, label) in row.labels.iter().enumerate() {
            let value = lambda[row.row_start + idx];
            values.push((label.clone(), value));
        }
        rows.push((base_name, values));
    }

    Ok(rows)
}

fn basis_from_axis_f32(axis: Vec3) -> (Vec3, Vec3, Vec3) {
    let w = axis.normalize_or_zero();
    let helper = if w.x.abs() < 0.9 {
        Vec3::X
    } else {
        Vec3::Y
    };
    let u = w.cross(helper).normalize_or_zero();
    let v = w.cross(u);
    (u, v, w)
}

fn force_vector_from_row(row: &RowSpec, lambda: &[f64]) -> Vec3 {
    match &row.effective_ct {
        ConstraintType::FixedPosition
        | ConstraintType::ThreeDofRot
        | ConstraintType::TwoDofRot
        | ConstraintType::OneDofRot { .. } => Vec3::new(
            lambda.get(0).copied().unwrap_or(0.0) as f32,
            lambda.get(1).copied().unwrap_or(0.0) as f32,
            lambda.get(2).copied().unwrap_or(0.0) as f32,
        ),
        ConstraintType::ThreeDofTrans => Vec3::ZERO,
        ConstraintType::TwoDofTrans => {
            let z = lambda.get(0).copied().unwrap_or(0.0) as f32;
            Vec3::new(0.0, 0.0, z)
        }
        ConstraintType::OneDofTrans { axis } => {
            let axis_vec = Vec3::new(axis[0] as f32, axis[1] as f32, axis[2] as f32);
            let (u, v, _w) = basis_from_axis_f32(axis_vec);
            let t_u = lambda.get(0).copied().unwrap_or(0.0) as f32;
            let t_v = lambda.get(1).copied().unwrap_or(0.0) as f32;
            u * t_u + v * t_v
        }
    }
}

fn compute_fixed_constraint_vectors(
    system: &System<Solved>,
    load_statuses: &HashMap<String, ConstraintStatus>,
) -> Result<Vec<(NodeId, Vec3)>, String> {
    let load_config = LoadConfig {
        operation_statuses: load_statuses.clone(),
    };
    let node_statuses = build_node_statuses_from_load_config(system, &load_config)?;
    let node_status = |node_id: NodeId| {
        node_statuses
            .get(&node_id)
            .cloned()
            .unwrap_or(ConstraintStatus::Passive)
    };

    let plan = build_constraint_plan(system, &node_status)?;
    let residual_fn = build_residual_from_plan(system, &plan);
    let zero_vector = get_zero_vector(&plan.input_vector_ids);
    let jacobian = dual::jacobian(&residual_fn, &zero_vector)
        .map_err(|err| format!("failed to compute jacobian: {err}"))?;
    let generalized_forces = build_generalized_forces(system, &plan.input_vector_ids, &node_status);
    let lambda = solve_lagrange_multipliers(&jacobian, &generalized_forces)?;

    if lambda.len() < plan.total_rows {
        return Err("load solver produced fewer rows than expected".to_string());
    }

    let mut vectors = Vec::new();
    for row in &plan.rows {
        let fixed_node = match node_statuses.get(&row.second) {
            Some(ConstraintStatus::Fixed) => row.second,
            _ => continue,
        };
        if !matches!(system.nodes[fixed_node.0].0, Node::Operation { .. }) {
            continue;
        }

        let lambda_slice = &lambda[row.row_start..row.row_start + row.row_len];
        let force_local = force_vector_from_row(row, lambda_slice);
        if force_local.length_squared() > 1e-12 {
            vectors.push((fixed_node, force_local));
        }
    }

    Ok(vectors)
}

fn draw_ui(
    mut contexts: EguiContexts,
    mut state: ResMut<SceneState>,
    hovered: Res<HoveredElement>,
) {
    let Ok(ctx) = contexts.ctx_mut() else {
        return;
    };

    egui::SidePanel::left("runtime_config_panel")
        .resizable(true)
        .default_width(320.0)
        .show(ctx, |ui| {
            let mut runtime_dirty = false;

            draw_block_list(ui, &mut state);

            ui.heading("Solve Mode");
            let mut use_runtime = state.use_runtime_mode;
            if ui.checkbox(&mut use_runtime, "Runtime mode").changed() {
                state.use_runtime_mode = use_runtime;
                runtime_dirty = true;
            }

            ui.separator();
            ui.heading("Runtime Config");

            let (var_names, op_entries) = match state.compile_solved_system.as_ref() {
                Some(system) => {
                    let mut var_names: Vec<String> = system.var_names.values().cloned().collect();
                    var_names.sort();

                    let mut op_entries: Vec<(String, usize)> = system
                        .nodes
                        .iter()
                        .filter_map(|(node, name)| match (node, name) {
                            (Node::Operation { op_type, .. }, Some(name)) => {
                                let dof = match op_type {
                                    OperationType::OneDofRot { .. }
                                    | OperationType::OneDofTrans { .. } => 1,
                                    OperationType::TwoDofRot { .. }
                                    | OperationType::TwoDofTrans { .. } => 2,
                                    OperationType::ThreeDofRot { .. }
                                    | OperationType::ThreeDofTrans { .. } => 3,
                                };
                                Some((name.clone(), dof))
                            }
                            _ => None,
                        })
                        .collect();
                    op_entries.sort_by(|a, b| a.0.cmp(&b.0));

                    (var_names, op_entries)
                }
                None => {
                    ui.label("No solved system loaded.");
                    return;
                }
            };

            if var_names.is_empty() {
                ui.label("No named variables found.");
            } else {
                for name in var_names {
                    let mut is_free = state.runtime_free_vars.contains(&name);
                    let mut offset = *state.runtime_offsets.get(&name).unwrap_or(&0.0);

                    ui.horizontal(|ui| {
                        ui.label(&name);

                        if ui.checkbox(&mut is_free, "free").changed() {
                            if is_free {
                                state.runtime_free_vars.insert(name.clone());
                            } else {
                                state.runtime_free_vars.remove(&name);
                            }
                            runtime_dirty = true;
                        }

                        let offset_response = ui.add_enabled(
                            !is_free,
                            egui::DragValue::new(&mut offset)
                                .speed(0.01)
                                .prefix("offset "),
                        );
                        if offset_response.changed() {
                            state.runtime_offsets.insert(name.clone(), offset);
                            runtime_dirty = true;
                        }
                    });
                }
            }

            ui.separator();
            ui.heading("Load Config");

            if op_entries.is_empty() {
                ui.label("No named operation nodes found.");
            } else {
                let default_input = |dof: usize| match dof {
                    1 => InputType::OneDofInput(0.0),
                    2 => InputType::TwoDofInput(0.0, 0.0),
                    _ => InputType::ThreeDofInput(0.0, 0.0, 0.0),
                };

                for (name, dof) in op_entries {
                    let current_status = state.load_operation_statuses.get(&name);
                    let mut is_fixed = matches!(current_status, Some(ConstraintStatus::Fixed));
                    let mut is_active = matches!(current_status, Some(ConstraintStatus::Active(_)));
                    let mut inputs = match current_status {
                        Some(ConstraintStatus::Active(input)) => input.clone(),
                        _ => state
                            .load_operation_inputs
                            .get(&name)
                            .cloned()
                            .unwrap_or_else(|| default_input(dof)),
                    };

                    ui.horizontal(|ui| {
                        ui.label(&name);

                        if ui.checkbox(&mut is_fixed, "fixed").changed() {
                            if is_fixed {
                                is_active = false;
                                state.load_operation_statuses.insert(
                                    name.clone(),
                                    ConstraintStatus::Fixed,
                                );
                            } else if is_active {
                                state.load_operation_statuses.insert(
                                    name.clone(),
                                    ConstraintStatus::Active(inputs.clone()),
                                );
                            } else {
                                state.load_operation_statuses.remove(&name);
                            }
                        }

                        let active_response = ui.add_enabled(
                            !is_fixed,
                            egui::Checkbox::new(&mut is_active, "load"),
                        );
                        if active_response.changed() {
                            if is_active {
                                state.load_operation_statuses.insert(
                                    name.clone(),
                                    ConstraintStatus::Active(inputs.clone()),
                                );
                            } else if !is_fixed {
                                state.load_operation_statuses.remove(&name);
                            }
                        }

                        if is_active && !is_fixed {
                            match inputs.clone() {
                                InputType::OneDofInput(a) => {
                                    let mut a_mut = a;
                                    if ui.add(egui::DragValue::new(&mut a_mut).speed(0.01)).changed() {
                                        inputs = InputType::OneDofInput(a_mut);
                                    }
                                }
                                InputType::TwoDofInput(a, b) => {
                                    let mut a_mut = a;
                                    let mut b_mut = b;
                                    let mut changed = ui
                                        .add(egui::DragValue::new(&mut a_mut).speed(0.01))
                                        .changed();
                                    changed |= ui
                                        .add(egui::DragValue::new(&mut b_mut).speed(0.01))
                                        .changed();
                                    if changed {
                                        inputs = InputType::TwoDofInput(a_mut, b_mut);
                                    }
                                }
                                InputType::ThreeDofInput(a, b, c) => {
                                    let mut a_mut = a;
                                    let mut b_mut = b;
                                    let mut c_mut = c;
                                    let mut changed = ui
                                        .add(egui::DragValue::new(&mut a_mut).speed(0.01))
                                        .changed();
                                    changed |= ui
                                        .add(egui::DragValue::new(&mut b_mut).speed(0.01))
                                        .changed();
                                    changed |= ui
                                        .add(egui::DragValue::new(&mut c_mut).speed(0.01))
                                        .changed();
                                    if changed {
                                        inputs = InputType::ThreeDofInput(a_mut, b_mut, c_mut);
                                    }
                                }
                            }
                        }
                    });

                    state
                        .load_operation_inputs
                        .insert(name.clone(), inputs.clone());
                    if is_active && !is_fixed {
                        state.load_operation_statuses.insert(
                            name.clone(),
                            ConstraintStatus::Active(inputs),
                        );
                    }
                }
            }

            ui.separator();
            ui.heading("Fixed Constraint Loads");
            if !state.use_runtime_mode {
                ui.label("Enable runtime mode to compute loads.");
                state.show_fixed_constraint_vectors = false;
            } else if state.solved_system.is_some() {
                let system = state.solved_system.as_ref().unwrap().clone();
                let load_statuses = state.load_operation_statuses.clone();
                let mut show_vectors = state.show_fixed_constraint_vectors;
                if ui
                    .checkbox(&mut show_vectors, "show constraint vectors in 3D view")
                    .changed()
                {
                    state.show_fixed_constraint_vectors = show_vectors;
                }
                match compute_fixed_operation_loads(&system, &load_statuses) {
                    Ok(rows) => {
                        if rows.is_empty() {
                            ui.label("No fixed operation constraints.");
                        } else {
                            for (base_name, values) in rows {
                                let mut line = String::from(base_name);
                                for (label, value) in values {
                                    line.push_str(&format!(" {}={:.4}", label, value));
                                }
                                ui.label(line);
                            }
                        }
                    }
                    Err(err) => {
                        ui.label(egui::RichText::new(err).color(egui::Color32::RED));
                    }
                }
            } else {
                ui.label("No solved system loaded.");
            }

            if let Some(err) = state.runtime_error.as_ref() {
                ui.separator();
                ui.label(egui::RichText::new(err).color(egui::Color32::RED));
            }

            if runtime_dirty {
                apply_runtime_mode(&mut state);
            }
        });

    // Bottom panel for view controls
    egui::TopBottomPanel::bottom("view_controls")
        .resizable(false)
        .show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.label("View:");
                let mut show_pos = state.show_positions;
                if ui.checkbox(&mut show_pos, "Positions").changed() {
                    state.show_positions = show_pos;
                }
            });
        });

    if let (Some(screen_pos), Some(label)) = (
        hovered.screen_pos,
        hovered
            .operation
            .map(|idx| format!("Hovered operation {idx}"))
            .or_else(|| hovered.position.map(|idx| format!("Hovered position {idx}"))),
    ) {
        let tooltip_pos = egui::pos2(screen_pos.x + 12.0, screen_pos.y + 16.0);
        egui::Area::new(egui::Id::new("hover_tooltip"))
            .order(egui::Order::Foreground)
            .fixed_pos(tooltip_pos)
            .show(ctx, |ui| {
                egui::Frame::popup(ui.style()).show(ui, |ui| {
                    ui.label(label);
                });
            });
    }

    let view_blocks: Vec<(u64, String, UiBlockKind, bool)> = state
        .blocks
        .iter()
        .map(|block| {
            (
                block.id,
                if block.name.is_empty() {
                    format!("{} {}", block.kind.label(), block.id)
                } else {
                    block.name.clone()
                },
                block.kind,
                block.view_open,
            )
        })
        .collect();
    for (id, title, kind, is_open) in view_blocks {
        if !is_open {
            continue;
        }
        let mut open = true;
        egui::Window::new(title)
            .id(egui::Id::new(("block_view", id)))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.label(format!("{} view (placeholder)", kind.label()));
                ui.separator();
                ui.label("This will host the block output/view.");
            });
        if !open {
            if let Some(block) = state.blocks.iter_mut().find(|b| b.id == id) {
                block.view_open = false;
            }
        }
    }
}

#[derive(Resource, Default)]
pub struct DisplaySolvedSystem {
    pub system: Option<System<Solved>>,
}

#[derive(Resource)]
struct AxisMeshCache {
    mesh: Handle<Mesh>,
    red_material: Handle<StandardMaterial>,
    green_material: Handle<StandardMaterial>,
    blue_material: Handle<StandardMaterial>,
}

#[derive(Component)]
struct PositionAxisMarker {
    node_idx: usize,
}

#[derive(Resource)]
struct OperationMeshCache {
    line_mesh: Handle<Mesh>,        // Unit cylinder for lines
    segment_mesh: Handle<Mesh>,     // Small segment for dotted patterns
    pale_yellow_material: Handle<StandardMaterial>,
    pale_blue_material: Handle<StandardMaterial>,
    pale_green_material: Handle<StandardMaterial>,
    yellow_material: Handle<StandardMaterial>,  // 1 DOF
    blue_material: Handle<StandardMaterial>,    // 2 DOF
    green_material: Handle<StandardMaterial>,   // 3 DOF
}

#[derive(Component)]
struct OperationMarker {
    node_idx: usize,
}

#[derive(Resource, Default)]
struct HoveredElement {
    operation: Option<usize>,  // node_idx of hovered operation
    position: Option<usize>,   // node_idx of hovered position
    screen_pos: Option<Vec2>,  // screen position for tooltip
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum UiBlockKind {
    Script,
    Runtime,
    Analysis,
}

impl UiBlockKind {
    fn label(self) -> &'static str {
        match self {
            UiBlockKind::Script => "Script",
            UiBlockKind::Runtime => "Runtime",
            UiBlockKind::Analysis => "Analysis",
        }
    }
}

struct UiBlock {
    id: u64,
    name: String,
    kind: UiBlockKind,
    is_open: bool,
    view_open: bool,
    content: String,
}

impl UiBlock {
    fn new(kind: UiBlockKind, id: u64) -> Self {
        let name = format!("{} {}", kind.label(), id);
        Self {
            id,
            name,
            kind,
            is_open: true,
            view_open: false,
            content: String::new(),
        }
    }
}

const CAMERA_FOV: f32 = std::f32::consts::FRAC_PI_4;
const ROTATION_SPEED: f32 = 0.01;
const PAN_SENSITIVITY: f32 = 0.0025;
const MAX_PITCH: f32 = std::f32::consts::FRAC_PI_2 - 0.01;

#[derive(Component)]
struct OrbitCamera {
    focus: Vec3,
    radius: f32,
    yaw: f32,
    pitch: f32,
}

fn setup_scene(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    commands.spawn((
        Camera3d::default(),
        Projection::Perspective(PerspectiveProjection {
            near: 0.01,
            fov: CAMERA_FOV,
            ..default()
        }),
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

    // Create axis mesh cache for position markers
    let axis_mesh = meshes.add(Cuboid::new(1.0, 1.0, 1.0));
    let red_material = materials.add(StandardMaterial {
        base_color: Color::srgb(1.0, 0.0, 0.0),
        unlit: true,
        ..default()
    });
    let green_material = materials.add(StandardMaterial {
        base_color: Color::srgb(0.0, 1.0, 0.0),
        unlit: true,
        ..default()
    });
    let blue_material = materials.add(StandardMaterial {
        base_color: Color::srgb(0.0, 0.0, 1.0),
        unlit: true,
        ..default()
    });

    commands.insert_resource(AxisMeshCache {
        mesh: axis_mesh,
        red_material,
        green_material,
        blue_material,
    });

    // Create operation mesh cache
    let line_mesh = meshes.add(Cylinder::new(0.5, 1.0)); // Unit cylinder, will be scaled
    let segment_mesh = meshes.add(Cylinder::new(0.5, 1.0)); // Same mesh, different scale

    let yellow_material = materials.add(StandardMaterial {
        base_color: Color::srgb(1.0, 0.9, 0.0),
        unlit: true,
        ..default()
    });
    let pale_yellow_material = materials.add(StandardMaterial {
        base_color: Color::srgb(1.0, 0.97, 0.75),
        unlit: true,
        ..default()
    });
    let op_blue_material = materials.add(StandardMaterial {
        base_color: Color::srgb(0.3, 0.5, 1.0),
        unlit: true,
        ..default()
    });
    let pale_blue_material = materials.add(StandardMaterial {
        base_color: Color::srgb(0.78, 0.85, 1.0),
        unlit: true,
        ..default()
    });
    let op_green_material = materials.add(StandardMaterial {
        base_color: Color::srgb(0.2, 0.9, 0.3),
        unlit: true,
        ..default()
    });
    let pale_green_material = materials.add(StandardMaterial {
        base_color: Color::srgb(0.78, 1.0, 0.82),
        unlit: true,
        ..default()
    });

    commands.insert_resource(OperationMeshCache {
        line_mesh,
        segment_mesh,
        pale_yellow_material,
        pale_blue_material,
        pale_green_material,
        yellow_material,
        blue_material: op_blue_material,
        green_material: op_green_material,
    });
}

fn refresh_display_system(
    state: Res<SceneState>,
    mut display: ResMut<DisplaySolvedSystem>,
) {
    display.system = state.solved_system.clone();
}

// Helper to evaluate an operation and get the resulting transform
fn normalize(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let n = (x * x + y * y + z * z).sqrt();
    if n < 1e-10 {
        (1.0, 0.0, 0.0)
    } else {
        (x / n, y / n, z / n)
    }
}

fn eval_operation_transform(op: &OperationType<crate::model::SolvedValue>) -> (Vec3, Quat) {
    use crate::model::SolvedValue;
    
    // Convert the operation to a RigidTransform using the same logic as eval_op in gradient_solver
    let transform = match op {
        OperationType::OneDofTrans { axis, dist } => {
            let dist_val = match dist {
                SolvedValue::Free(_, v) | SolvedValue::Solved(_, v) | SolvedValue::Const(_, v) => *v,
            };
            let (nx, ny, nz) = normalize(axis[0], axis[1], axis[2]);
            RigidTransform::from_translation(Translation::new(
                Dual::constant(nx * dist_val),
                Dual::constant(ny * dist_val),
                Dual::constant(nz * dist_val),
            ))
        }
        OperationType::TwoDofTrans { a, b } => {
            let a_val = match a {
                SolvedValue::Free(_, v) | SolvedValue::Solved(_, v) | SolvedValue::Const(_, v) => *v,
            };
            let b_val = match b {
                SolvedValue::Free(_, v) | SolvedValue::Solved(_, v) | SolvedValue::Const(_, v) => *v,
            };
            RigidTransform::from_translation(Translation::new(
                Dual::constant(a_val),
                Dual::constant(b_val),
                Dual::constant(0.0),
            ))
        }
        OperationType::ThreeDofTrans { a, b, c } => {
            let a_val = match a {
                SolvedValue::Free(_, v) | SolvedValue::Solved(_, v) | SolvedValue::Const(_, v) => *v,
            };
            let b_val = match b {
                SolvedValue::Free(_, v) | SolvedValue::Solved(_, v) | SolvedValue::Const(_, v) => *v,
            };
            let c_val = match c {
                SolvedValue::Free(_, v) | SolvedValue::Solved(_, v) | SolvedValue::Const(_, v) => *v,
            };
            RigidTransform::from_translation(Translation::new(
                Dual::constant(a_val),
                Dual::constant(b_val),
                Dual::constant(c_val),
            ))
        }
        OperationType::OneDofRot { axis, angle } => {
            let angle_val = match angle {
                SolvedValue::Free(_, v) | SolvedValue::Solved(_, v) | SolvedValue::Const(_, v) => *v,
            };
            let (nx, ny, nz) = normalize(axis[0], axis[1], axis[2]);
            RigidTransform::from_rotation(Quaternion::exp(&[
                Dual::constant(nx) * Dual::constant(angle_val),
                Dual::constant(ny) * Dual::constant(angle_val),
                Dual::constant(nz) * Dual::constant(angle_val),
            ]))
        }
        OperationType::TwoDofRot { a, b } => {
            let a_val = match a {
                SolvedValue::Free(_, v) | SolvedValue::Solved(_, v) | SolvedValue::Const(_, v) => *v,
            };
            let b_val = match b {
                SolvedValue::Free(_, v) | SolvedValue::Solved(_, v) | SolvedValue::Const(_, v) => *v,
            };
            RigidTransform::from_rotation(Quaternion::exp(&[
                Dual::constant(a_val),
                Dual::constant(b_val),
                Dual::constant(0.0),
            ]))
        }
        OperationType::ThreeDofRot { a, b, c } => {
            let a_val = match a {
                SolvedValue::Free(_, v) | SolvedValue::Solved(_, v) | SolvedValue::Const(_, v) => *v,
            };
            let b_val = match b {
                SolvedValue::Free(_, v) | SolvedValue::Solved(_, v) | SolvedValue::Const(_, v) => *v,
            };
            let c_val = match c {
                SolvedValue::Free(_, v) | SolvedValue::Solved(_, v) | SolvedValue::Const(_, v) => *v,
            };
            RigidTransform::from_rotation(Quaternion::exp(&[
                Dual::constant(a_val),
                Dual::constant(b_val),
                Dual::constant(c_val),
            ]))
        }
    };
    
    // Extract translation and rotation from RigidTransform
    let translation = Vec3::new(
        transform.translation.x.value() as f32,
        transform.translation.y.value() as f32,
        transform.translation.z.value() as f32,
    );
    
    let quat = Quat::from_xyzw(
        transform.rotation.x.value() as f32,
        transform.rotation.y.value() as f32,
        transform.rotation.z.value() as f32,
        transform.rotation.w.value() as f32,
    );
    
    (translation, quat)
}
fn render_solved_system(
    mut gizmos: Gizmos,
    display: Res<DisplaySolvedSystem>,
    state: Res<SceneState>,
) {
    let Some(ref system) = display.system else {
        return;
    };

    // Build a map of node positions by traversing the graph
    let mut node_positions = vec![Vec3::ZERO; system.nodes.len()];
    let mut node_rotations = vec![Quat::IDENTITY; system.nodes.len()];
    
    // First pass: extract positions from Position nodes
    for (idx, (node, _)) in system.nodes.iter().enumerate() {
        if let Node::Position { pose, .. } = node {
            node_positions[idx] = Vec3::new(
                pose.translation.x.value() as f32,
                pose.translation.y.value() as f32,
                pose.translation.z.value() as f32,
            );
            let rot = &pose.rotation;
            node_rotations[idx] = Quat::from_xyzw(
                rot.x.value() as f32,
                rot.y.value() as f32,
                rot.z.value() as f32,
                rot.w.value() as f32,
            );
        }
    }
    
    // Second pass: compute operation positions by following chains
    // We need to process nodes in order, following the previous pointers
    let mut processed = vec![false; system.nodes.len()];
    
    // Process nodes in topological order
    for idx in 0..system.nodes.len() {
        if processed[idx] {
            continue;
        }
        
        if let Node::Operation { op_type, previous } = &system.nodes[idx].0 {
            let prev_idx = previous.0;
            if prev_idx < system.nodes.len() && processed[prev_idx] {
                let (translation, rotation) = eval_operation_transform(op_type);
                let prev_pos = node_positions[prev_idx];
                let prev_rot = node_rotations[prev_idx];
                
                // Apply operation transform
                node_positions[idx] = prev_pos + prev_rot * translation;
                node_rotations[idx] = prev_rot * rotation;
                processed[idx] = true;
            }
        } else if let Node::Position { .. } = &system.nodes[idx].0 {
            processed[idx] = true;
        }
    }

    // Note: Node rendering is now handled by:
    // - update_position_axis_meshes for Position nodes
    // - update_operation_meshes for Operation nodes

    if state.use_runtime_mode && state.show_fixed_constraint_vectors {
        if let Ok(vectors) = compute_fixed_constraint_vectors(system, &state.load_operation_statuses) {
            let mut max_len = 0.0f32;
            for (_, local) in &vectors {
                max_len = max_len.max(local.length());
            }
            let scale = if max_len > 1e-6 { 0.4 / max_len } else { 1.0 };
            let color = Color::srgb(1.0, 0.2, 0.2);

            for (node_id, local_force) in vectors {
                let idx = node_id.0;
                if idx >= node_positions.len() {
                    continue;
                }
                let pos = node_positions[idx];
                let rot = node_rotations[idx];
                let world_force = rot * (local_force * scale);
                let end = pos + world_force;
                gizmos.line(pos, end, color);
                gizmos.sphere(end, 0.04, color);
            }
        }
    }
}

fn update_position_axis_meshes(
    mut commands: Commands,
    display: Res<DisplaySolvedSystem>,
    state: Res<SceneState>,
    axis_cache: Res<AxisMeshCache>,
    existing_markers: Query<Entity, With<PositionAxisMarker>>,
) {
    // Despawn all existing axis markers
    for entity in existing_markers.iter() {
        commands.entity(entity).despawn();
    }

    // Don't spawn new markers if positions are hidden
    if !state.show_positions {
        return;
    }

    let Some(ref system) = display.system else {
        return;
    };

    // Build node positions and rotations (same logic as render_solved_system)
    let mut node_positions = vec![Vec3::ZERO; system.nodes.len()];
    let mut node_rotations = vec![Quat::IDENTITY; system.nodes.len()];

    for (idx, (node, _)) in system.nodes.iter().enumerate() {
        if let Node::Position { pose, .. } = node {
            node_positions[idx] = Vec3::new(
                pose.translation.x.value() as f32,
                pose.translation.y.value() as f32,
                pose.translation.z.value() as f32,
            );
            let rot = &pose.rotation;
            node_rotations[idx] = Quat::from_xyzw(
                rot.x.value() as f32,
                rot.y.value() as f32,
                rot.z.value() as f32,
                rot.w.value() as f32,
            );
        }
    }

    let mut processed = vec![false; system.nodes.len()];
    for idx in 0..system.nodes.len() {
        if processed[idx] {
            continue;
        }
        if let Node::Operation { op_type, previous } = &system.nodes[idx].0 {
            let prev_idx = previous.0;
            if prev_idx < system.nodes.len() && processed[prev_idx] {
                let (translation, rotation) = eval_operation_transform(op_type);
                let prev_pos = node_positions[prev_idx];
                let prev_rot = node_rotations[prev_idx];
                node_positions[idx] = prev_pos + prev_rot * translation;
                node_rotations[idx] = prev_rot * rotation;
                processed[idx] = true;
            }
        } else if let Node::Position { .. } = &system.nodes[idx].0 {
            processed[idx] = true;
        }
    }

    // Spawn axis meshes for each position node
    let axis_length = 0.15;
    let axis_thickness = 0.02;

    for (idx, (node, _)) in system.nodes.iter().enumerate() {
        if let Node::Position { .. } = node {
            let pos = node_positions[idx];
            let rot = node_rotations[idx];

            // X axis - Red
            let x_center = pos + rot * Vec3::new(axis_length / 2.0, 0.0, 0.0);
            commands.spawn((
                Mesh3d(axis_cache.mesh.clone()),
                MeshMaterial3d(axis_cache.red_material.clone()),
                Transform::from_translation(x_center)
                    .with_rotation(rot)
                    .with_scale(Vec3::new(axis_length, axis_thickness, axis_thickness)),
                PositionAxisMarker { node_idx: idx },
                Pickable::default(),
            ));

            // Y axis - Green
            let y_center = pos + rot * Vec3::new(0.0, axis_length / 2.0, 0.0);
            commands.spawn((
                Mesh3d(axis_cache.mesh.clone()),
                MeshMaterial3d(axis_cache.green_material.clone()),
                Transform::from_translation(y_center)
                    .with_rotation(rot)
                    .with_scale(Vec3::new(axis_thickness, axis_length, axis_thickness)),
                PositionAxisMarker { node_idx: idx },
                Pickable::default(),
            ));

            // Z axis - Blue
            let z_center = pos + rot * Vec3::new(0.0, 0.0, axis_length / 2.0);
            commands.spawn((
                Mesh3d(axis_cache.mesh.clone()),
                MeshMaterial3d(axis_cache.blue_material.clone()),
                Transform::from_translation(z_center)
                    .with_rotation(rot)
                    .with_scale(Vec3::new(axis_thickness, axis_thickness, axis_length)),
                PositionAxisMarker { node_idx: idx },
                Pickable::default(),
            ));
        }
    }
}

fn update_operation_meshes(
    mut commands: Commands,
    display: Res<DisplaySolvedSystem>,
    op_cache: Res<OperationMeshCache>,
    hovered: Res<HoveredElement>,
    existing_markers: Query<Entity, With<OperationMarker>>,
) {
    // Despawn all existing operation markers
    for entity in existing_markers.iter() {
        commands.entity(entity).despawn();
    }

    let Some(ref system) = display.system else {
        return;
    };

    // Build node positions and rotations
    let mut node_positions = vec![Vec3::ZERO; system.nodes.len()];
    let mut node_rotations = vec![Quat::IDENTITY; system.nodes.len()];

    for (idx, (node, _)) in system.nodes.iter().enumerate() {
        if let Node::Position { pose, .. } = node {
            node_positions[idx] = Vec3::new(
                pose.translation.x.value() as f32,
                pose.translation.y.value() as f32,
                pose.translation.z.value() as f32,
            );
            let rot = &pose.rotation;
            node_rotations[idx] = Quat::from_xyzw(
                rot.x.value() as f32,
                rot.y.value() as f32,
                rot.z.value() as f32,
                rot.w.value() as f32,
            );
        }
    }

    let mut processed = vec![false; system.nodes.len()];
    for idx in 0..system.nodes.len() {
        if processed[idx] {
            continue;
        }
        if let Node::Operation { op_type, previous } = &system.nodes[idx].0 {
            let prev_idx = previous.0;
            if prev_idx < system.nodes.len() && processed[prev_idx] {
                let (translation, rotation) = eval_operation_transform(op_type);
                let prev_pos = node_positions[prev_idx];
                let prev_rot = node_rotations[prev_idx];
                node_positions[idx] = prev_pos + prev_rot * translation;
                node_rotations[idx] = prev_rot * rotation;
                processed[idx] = true;
            }
        } else if let Node::Position { .. } = &system.nodes[idx].0 {
            processed[idx] = true;
        }
    }

    let line_thickness = 0.008;
    let indicator_size = 0.08;
    let circle_radius = 0.06;
    let rotation_visible_half_angle = 0.2;

    // Spawn meshes for each operation node
    for (idx, (node, _)) in system.nodes.iter().enumerate() {
        if let Node::Operation { op_type, previous } = node {
            let prev_idx = previous.0;
            if prev_idx >= system.nodes.len() {
                continue;
            }

            let pos = node_positions[idx];
            let prev_pos = node_positions[prev_idx];
            let rot = node_rotations[idx];

            let is_hovered = hovered.operation == Some(idx);
            let base_material = match op_type {
                OperationType::OneDofTrans { .. } | OperationType::OneDofRot { .. } => {
                    if is_hovered {
                        op_cache.yellow_material.clone()
                    } else {
                        op_cache.pale_yellow_material.clone()
                    }
                }
                OperationType::TwoDofTrans { .. } | OperationType::TwoDofRot { .. } => {
                    if is_hovered {
                        op_cache.blue_material.clone()
                    } else {
                        op_cache.pale_blue_material.clone()
                    }
                }
                OperationType::ThreeDofTrans { .. } | OperationType::ThreeDofRot { .. } => {
                    if is_hovered {
                        op_cache.green_material.clone()
                    } else {
                        op_cache.pale_green_material.clone()
                    }
                }
            };

            // Spawn main connection line
            let line_vec = pos - prev_pos;
            let line_length = line_vec.length();
            if line_length > 1e-6 {
                let line_dir = line_vec / line_length;
                let line_center = (pos + prev_pos) / 2.0;
                let line_rot = Quat::from_rotation_arc(Vec3::Y, line_dir);

                commands.spawn((
                    Mesh3d(op_cache.line_mesh.clone()),
                    MeshMaterial3d(base_material.clone()),
                    Transform::from_translation(line_center)
                        .with_rotation(line_rot)
                        .with_scale(Vec3::new(line_thickness, line_length, line_thickness)),
                    OperationMarker { node_idx: idx },
                    Pickable::default(),
                ));
            }

            // Spawn indicators based on operation type
            match op_type {
                OperationType::OneDofTrans { axis, .. } => {
                    let axis_dir = rot * Vec3::new(axis[0] as f32, axis[1] as f32, axis[2] as f32).normalize_or_zero();
                    spawn_dotted_line_meshes(&mut commands, &op_cache, pos, axis_dir, indicator_size, &base_material, idx);
                }
                OperationType::TwoDofTrans { .. } => {
                    let x_dir = rot * Vec3::X;
                    let y_dir = rot * Vec3::Y;
                    spawn_dotted_line_meshes(&mut commands, &op_cache, pos, x_dir, indicator_size, &base_material, idx);
                    spawn_dotted_line_meshes(&mut commands, &op_cache, pos, y_dir, indicator_size, &base_material, idx);
                }
                OperationType::ThreeDofTrans { .. } => {
                    let x_dir = rot * Vec3::X;
                    let y_dir = rot * Vec3::Y;
                    let z_dir = rot * Vec3::Z;
                    spawn_dotted_line_meshes(&mut commands, &op_cache, pos, x_dir, indicator_size, &base_material, idx);
                    spawn_dotted_line_meshes(&mut commands, &op_cache, pos, y_dir, indicator_size, &base_material, idx);
                    spawn_dotted_line_meshes(&mut commands, &op_cache, pos, z_dir, indicator_size, &base_material, idx);
                }
                OperationType::OneDofRot { axis, angle } => {
                    let axis_vec = rot * Vec3::new(axis[0] as f32, axis[1] as f32, axis[2] as f32).normalize_or_zero();
                    let angle_val = match angle {
                        SolvedValue::Free(_, v) | SolvedValue::Solved(_, v) | SolvedValue::Const(_, v) => v.abs() as f32,
                    };
                    spawn_rotation_circle_meshes(
                        &mut commands,
                        &op_cache,
                        pos,
                        axis_vec,
                        circle_radius,
                        angle_val,
                        &base_material,
                        idx,
                        rotation_visible_half_angle,
                        None,
                    );
                }
                OperationType::TwoDofRot { a, b } => {
                    let a_val = match a {
                        SolvedValue::Free(_, v) | SolvedValue::Solved(_, v) | SolvedValue::Const(_, v) => v.abs() as f32,
                    };
                    let b_val = match b {
                        SolvedValue::Free(_, v) | SolvedValue::Solved(_, v) | SolvedValue::Const(_, v) => v.abs() as f32,
                    };
                    let x_axis = rot * Vec3::X;
                    let y_axis = rot * Vec3::Y;
                    spawn_rotation_circle_meshes(
                        &mut commands,
                        &op_cache,
                        pos,
                        x_axis,
                        circle_radius,
                        a_val,
                        &base_material,
                        idx,
                        rotation_visible_half_angle,
                        None,
                    );
                    spawn_rotation_circle_meshes(
                        &mut commands,
                        &op_cache,
                        pos + y_axis * 0.01,
                        y_axis,
                        circle_radius,
                        b_val,
                        &base_material,
                        idx,
                        rotation_visible_half_angle,
                        None,
                    );
                }
                OperationType::ThreeDofRot { a, b, c } => {
                    let a_val = match a {
                        SolvedValue::Free(_, v) | SolvedValue::Solved(_, v) | SolvedValue::Const(_, v) => v.abs() as f32,
                    };
                    let b_val = match b {
                        SolvedValue::Free(_, v) | SolvedValue::Solved(_, v) | SolvedValue::Const(_, v) => v.abs() as f32,
                    };
                    let c_val = match c {
                        SolvedValue::Free(_, v) | SolvedValue::Solved(_, v) | SolvedValue::Const(_, v) => v.abs() as f32,
                    };
                    let x_axis = rot * Vec3::X;
                    let y_axis = rot * Vec3::Y;
                    let z_axis = rot * Vec3::Z;
                    spawn_rotation_circle_meshes(
                        &mut commands,
                        &op_cache,
                        pos,
                        x_axis,
                        circle_radius,
                        a_val,
                        &base_material,
                        idx,
                        rotation_visible_half_angle,
                        Some(z_axis),
                    );
                    spawn_rotation_circle_meshes(
                        &mut commands,
                        &op_cache,
                        pos,
                        y_axis,
                        circle_radius,
                        b_val,
                        &base_material,
                        idx,
                        rotation_visible_half_angle,
                        Some(z_axis),
                    );
                    spawn_rotation_circle_meshes(
                        &mut commands,
                        &op_cache,
                        pos,
                        z_axis,
                        circle_radius,
                        c_val,
                        &base_material,
                        idx,
                        rotation_visible_half_angle,
                        Some(x_axis),
                    );
                }
            }
        }
    }
}

/// Spawn dotted line as multiple small cylinder segments
fn spawn_dotted_line_meshes(
    commands: &mut Commands,
    op_cache: &OperationMeshCache,
    origin: Vec3,
    direction: Vec3,
    length: f32,
    material: &Handle<StandardMaterial>,
    node_idx: usize,
) {
    if direction.length_squared() < 1e-6 {
        return;
    }
    let dir = direction.normalize();
    let num_dashes = 8;
    let unit_len = length / (num_dashes as f32 * 4.0 - 3.0);
    let dash_len = unit_len;
    let gap_len = unit_len * 3.0;
    let thickness = 0.006;

    let line_rot = Quat::from_rotation_arc(Vec3::Y, dir);

    for i in 0..num_dashes {
        let start = origin + dir * (i as f32 * (dash_len + gap_len));
        let end = start + dir * dash_len;
        if (end - origin).length() <= length {
            let center = (start + end) / 2.0;
            commands.spawn((
                Mesh3d(op_cache.segment_mesh.clone()),
                MeshMaterial3d(material.clone()),
                Transform::from_translation(center)
                    .with_rotation(line_rot)
                    .with_scale(Vec3::new(thickness, dash_len, thickness)),
                OperationMarker { node_idx },
                Pickable::default(),
            ));
        }
    }
}

/// Spawn rotation circle as multiple cylinder segments
fn spawn_rotation_circle_meshes(
    commands: &mut Commands,
    op_cache: &OperationMeshCache,
    center: Vec3,
    axis: Vec3,
    radius: f32,
    angle: f32,
    material: &Handle<StandardMaterial>,
    node_idx: usize,
    visible_half_angle: f32,
    preferred_start: Option<Vec3>,
) {
    if axis.length_squared() < 1e-6 {
        return;
    }
    let axis = axis.normalize();
    let thickness = 0.005;

    // Create perpendicular vectors to form the circle plane
    let perp1 = preferred_start
        .and_then(|start| {
            let projected = start - axis * axis.dot(start);
            if projected.length_squared() > 1e-6 {
                Some(projected.normalize())
            } else {
                None
            }
        })
        .unwrap_or_else(|| {
            if axis.dot(Vec3::Y).abs() < 0.9 {
                axis.cross(Vec3::Y).normalize()
            } else {
                axis.cross(Vec3::X).normalize()
            }
        });
    let perp2 = axis.cross(perp1).normalize();

    let visible_half_angle = visible_half_angle.abs().min(std::f32::consts::PI);
    let visible_start = -visible_half_angle;
    let visible_end = visible_half_angle;
    let visible_range = visible_end - visible_start;
    let covered_angle = angle.abs().min(visible_half_angle);

    // Spawn dotted radius line at origin (angle = 0)
    spawn_dotted_line_meshes(commands, op_cache, center, perp1, radius, material, node_idx);

    // Spawn solid radius line at current angle
    if covered_angle > 1e-6 {
        let end_dir = perp1 * covered_angle.cos() + perp2 * covered_angle.sin();
        let end_point = center + end_dir * radius;
        let line_center = (center + end_point) / 2.0;
        let line_rot = Quat::from_rotation_arc(Vec3::Y, end_dir);
        commands.spawn((
            Mesh3d(op_cache.line_mesh.clone()),
            MeshMaterial3d(material.clone()),
            Transform::from_translation(line_center)
                .with_rotation(line_rot)
                .with_scale(Vec3::new(thickness, radius, thickness)),
            OperationMarker { node_idx },
            Pickable::default(),
        ));
    }

    // Spawn dotted arc for the visible portion only
    let dotted_segments = 40;
    if visible_range > 1e-6 {
        for i in 0..dotted_segments {
            if i % 4 == 0 {
                let t1 = visible_start + (i as f32 / dotted_segments as f32) * visible_range;
                let t2 = visible_start + ((i + 1) as f32 / dotted_segments as f32) * visible_range;

                let p1 = center + (perp1 * t1.cos() + perp2 * t1.sin()) * radius;
                let p2 = center + (perp1 * t2.cos() + perp2 * t2.sin()) * radius;

                let seg_center = (p1 + p2) / 2.0;
                let seg_dir = (p2 - p1).normalize_or_zero();
                let seg_len = (p2 - p1).length();
                if seg_len > 1e-6 {
                    let seg_rot = Quat::from_rotation_arc(Vec3::Y, seg_dir);
                    commands.spawn((
                        Mesh3d(op_cache.segment_mesh.clone()),
                        MeshMaterial3d(material.clone()),
                        Transform::from_translation(seg_center)
                            .with_rotation(seg_rot)
                            .with_scale(Vec3::new(thickness, seg_len, thickness)),
                        OperationMarker { node_idx },
                        Pickable::default(),
                    ));
                }
            }
        }
    }

    // Spawn solid arc for covered portion within the visible range
    let solid_segments = 20;
    if covered_angle > 1e-6 {
        let covered_segments =
            ((covered_angle / visible_range) * solid_segments as f32).ceil().max(1.0) as usize;
        for i in 0..covered_segments {
            let t1 = (i as f32 / covered_segments as f32) * covered_angle;
            let t2 = ((i + 1) as f32 / covered_segments as f32) * covered_angle;

            let p1 = center + (perp1 * t1.cos() + perp2 * t1.sin()) * radius;
            let p2 = center + (perp1 * t2.cos() + perp2 * t2.sin()) * radius;

            let seg_center = (p1 + p2) / 2.0;
            let seg_dir = (p2 - p1).normalize_or_zero();
            let seg_len = (p2 - p1).length();
            if seg_len > 1e-6 {
                let seg_rot = Quat::from_rotation_arc(Vec3::Y, seg_dir);
                commands.spawn((
                    Mesh3d(op_cache.segment_mesh.clone()),
                    MeshMaterial3d(material.clone()),
                    Transform::from_translation(seg_center)
                        .with_rotation(seg_rot)
                        .with_scale(Vec3::new(thickness, seg_len, thickness)),
                    OperationMarker { node_idx },
                    Pickable::default(),
                ));
            }
        }
    }
}

fn update_hover_state(
    mut hovered: ResMut<HoveredElement>,
    hover_map: Res<HoverMap>,
    windows: Query<&Window>,
    position_markers: Query<&PositionAxisMarker>,
    operation_markers: Query<&OperationMarker>,
) {
    // Reset hover state
    hovered.operation = None;
    hovered.position = None;
    hovered.screen_pos = None;

    // Get cursor position
    for window in windows.iter() {
        if let Some(cursor_pos) = window.cursor_position() {
            hovered.screen_pos = Some(cursor_pos);
            break;
        }
    }

    // Check what's being hovered via bevy_picking's HoverMap
    for (_pointer_id, entities) in hover_map.iter() {
        for (entity, _hit_data) in entities.iter() {
            // Check if it's a position marker
            if let Ok(marker) = position_markers.get(*entity) {
                hovered.position = Some(marker.node_idx);
                return; // Priority to first hit
            }
            // Check if it's an operation marker
            if let Ok(marker) = operation_markers.get(*entity) {
                hovered.operation = Some(marker.node_idx);
                return; // Priority to first hit
            }
        }
    }
}

fn draw_block_list(ui: &mut egui::Ui, state: &mut SceneState) {
    ui.heading("Blocks");
    ui.separator();

    let mut delete_id: Option<u64> = None;
    let mut drag_started_id: Option<u64> = None;
    let mut drag_released = false;
    let mut block_rects: Vec<(u64, egui::Rect)> = Vec::new();
    egui::ScrollArea::vertical().show(ui, |ui| {
        for block in &mut state.blocks {
            let block_id = block.id;
            let header = if block.name.is_empty() {
                format!("{} {}", block.kind.label(), block.id)
            } else {
                block.name.clone()
            };

            let scope = ui.scope(|ui| {
                ui.horizontal(|ui| {
                    let label = if state.dragging_block == Some(block_id) {
                        "≡"
                    } else {
                        "⋮⋮"
                    };
                    let handle = ui.add(egui::Button::new(label).sense(egui::Sense::drag()));
                    if handle.drag_started() {
                        drag_started_id = Some(block_id);
                    }
                    if handle.dragged() {
                        ui.output_mut(|o| o.cursor_icon = egui::CursorIcon::Grabbing);
                    } else if handle.hovered() {
                        ui.output_mut(|o| o.cursor_icon = egui::CursorIcon::Grab);
                    }

                    if ui.button("Delete").clicked() {
                        delete_id = Some(block_id);
                    }
                    if ui.button("👁").clicked() {
                        block.view_open = !block.view_open;
                    }
                });

                let collapse = egui::CollapsingHeader::new(header)
                    .id_salt(block.id)
                    .default_open(block.is_open)
                    .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label("Name:");
                ui.text_edit_singleline(&mut block.name);
            });
            ui.separator();
                        match block.kind {
                            UiBlockKind::Script => {
                                ui.label("Script");
                                ui.add(
                                    egui::TextEdit::multiline(&mut block.content)
                                        .desired_rows(6)
                                        .desired_width(f32::INFINITY)
                                        .code_editor(),
                                );
                            }
                            UiBlockKind::Runtime => {
                                ui.label("Runtime");
                                ui.add(
                                    egui::TextEdit::multiline(&mut block.content)
                                        .desired_rows(4)
                                        .desired_width(f32::INFINITY),
                                );
                            }
                            UiBlockKind::Analysis => {
                                ui.label("Analysis");
                                ui.add(
                                    egui::TextEdit::multiline(&mut block.content)
                                        .desired_rows(4)
                                        .desired_width(f32::INFINITY),
                                );
                            }
                        }
                    });
                block.is_open = collapse.body_response.is_some();
                ui.separator();
            });

            block_rects.push((block_id, scope.response.rect));
        }
    });

    if let Some(block_id) = drag_started_id {
        state.dragging_block = Some(block_id);
    }

    let mut target_index: Option<usize> = None;
    if let Some(drag_id) = state.dragging_block {
        if let Some(pos) = ui.ctx().pointer_hover_pos() {
            for (idx, (block_id, rect)) in block_rects.iter().enumerate() {
                if *block_id != drag_id && rect.contains(pos) {
                    target_index = Some(idx);
                    break;
                }
            }
        }
    }

    if state.dragging_block.is_some()
        && ui.input(|i| i.pointer.any_released())
    {
        drag_released = true;
    }

    if drag_released {
        if let Some(drag_id) = state.dragging_block.take() {
            if let Some(target) = target_index {
                if let Some(from) = state.blocks.iter().position(|b| b.id == drag_id) {
                    if from != target {
                        let block = state.blocks.remove(from);
                        let mut insert_at = target;
                        if insert_at > from {
                            insert_at -= 1;
                        }
                        state.blocks.insert(insert_at, block);
                    }
                }
            }
        }
    }

    if let Some(block_id) = delete_id {
        if let Some(pos) = state.blocks.iter().position(|b| b.id == block_id) {
            state.blocks.remove(pos);
        }
    }

    ui.separator();
    ui.horizontal(|ui| {
        egui::ComboBox::from_id_salt("block_add_kind")
            .selected_text(state.block_add_kind.label())
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut state.block_add_kind, UiBlockKind::Script, "Script");
                ui.selectable_value(&mut state.block_add_kind, UiBlockKind::Runtime, "Runtime");
                ui.selectable_value(&mut state.block_add_kind, UiBlockKind::Analysis, "Analysis");
            });
        if ui.button("Add block").clicked() {
            let id = state.next_block_id;
            let kind = state.block_add_kind;
            state.next_block_id += 1;
            state.blocks.push(UiBlock::new(kind, id));
        }
    });
    ui.separator();
}

fn orbit_camera_controls(
    mut motion_events: MessageReader<MouseMotion>,
    mut scroll_events: MessageReader<MouseWheel>,
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    keys: Res<ButtonInput<KeyCode>>,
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

    let shift_held = keys.pressed(KeyCode::ShiftLeft) || keys.pressed(KeyCode::ShiftRight);

    for (mut orbit, mut transform) in &mut query {
        let mut pan_input = Vec2::ZERO;

        if mouse_buttons.pressed(MouseButton::Right) && mouse_delta.length_squared() > 0.0 {
            if shift_held {
                pan_input = mouse_delta;
            } else {
                orbit.yaw -= mouse_delta.x * ROTATION_SPEED;
                orbit.pitch -= mouse_delta.y * ROTATION_SPEED;
            }
            orbit.pitch = orbit.pitch.clamp(-MAX_PITCH, MAX_PITCH);
        } else if mouse_buttons.pressed(MouseButton::Middle) {
            pan_input = mouse_delta;
        }

        if pan_input.length_squared() > 0.0 {
            let rotation = Quat::from_rotation_y(orbit.yaw) * Quat::from_rotation_x(orbit.pitch);
            let pan_speed = orbit.radius.max(0.05) * PAN_SENSITIVITY;
            let right = rotation * Vec3::X;
            let up = rotation * Vec3::Y;
            let world_delta = (-pan_input.x * right + pan_input.y * up) * pan_speed;
            orbit.focus += world_delta;
        }
        orbit.pitch = orbit.pitch.clamp(-MAX_PITCH, MAX_PITCH);

        if scroll_delta.abs() > f32::EPSILON {
            orbit.radius = (orbit.radius - scroll_delta * orbit.radius * 0.05)
                .clamp(0.05, 100.0);
        }

        let rotation = Quat::from_rotation_y(orbit.yaw) * Quat::from_rotation_x(orbit.pitch);
        let offset = rotation * Vec3::new(0.0, 0.0, orbit.radius);
        transform.translation = orbit.focus + offset;
        transform.look_at(orbit.focus, Vec3::Y);
    }
}

// fn solve_if_needed(mut state: ResMut<SceneState>) {
//     if state.needs_solve {
//         state.needs_solve = false;
//         state.error_message = None;

//         let solver_result = if state.use_runtime_mode {
//             // Use runtime solver - clone runtime values before borrowing state
//             let runtime_values_clone = state.runtime_values.clone();
//             state
//                 .program
//                 .get_runtime_solved_model()
//                 .and_then(|solver_fn| solver_fn(runtime_values_clone))
//                 .map(|solved_model| (solved_model, None))
//         } else if ALWAYS_SHOW_FINAL_MODEL {
//             // Always render the full solved model but optionally compute stack for the selection
//             state.program.get_compile_time_solved_model().map(|(full_model, full_stack)| {
//                 let stack_items = if let Some(selected_idx) = state.selected_operation {
//                     match state.program.solve_partial(selected_idx) {
//                         Ok((_, stack)) => Some(stack),
//                         Err(e) => {
//                             eprintln!("Partial solve failed (falling back to full stack): {}", e);
//                             Some(full_stack)
//                         }
//                     }
//                 } else {
//                     Some(full_stack)
//                 };
//                 (full_model, stack_items)
//             })
//         } else {
//             // Previous behavior: solve up to selection when requested
//             if let Some(selected_idx) = state.selected_operation {
//                 state
//                     .program
//                     .solve_partial(selected_idx)
//                     .map(|(solved_model, stack)| (solved_model, Some(stack)))
//             } else {
//                 state
//                     .program
//                     .get_compile_time_solved_model()
//                     .map(|(solved_model, stack)| (solved_model, Some(stack)))
//             }
//         };

//         // Now we can mutate state
//         match solver_result {
//             Ok((solved_model, stack_items)) => {
//                 state.solved_model = Some(solved_model);
//                 state.stack_items = stack_items;
//                 println!(
//                     "  Solver converged! (Mode: {})",
//                     if state.use_runtime_mode {
//                         "Runtime"
//                     } else {
//                         "Compile-time"
//                     }
//                 );
//             }
//             Err(e) => {
//                 state.error_message = Some(format!("Solver error: {}", e));
//                 state.solved_model = None;
//                 state.stack_items = None;
//                 println!("  Solver failed: {}", e);
//             }
//         }
//     }
// }

// fn sync_projection_state(
//     projection_state: Res<ProjectionState>,
//     window_query: Query<&Window, With<PrimaryWindow>>,
//     mut camera_query: Query<(&OrbitCamera, &mut Projection)>,
// ) {
//     if !projection_state.is_changed() {
//         return;
//     }

//     let window_height = primary_window_height(&window_query);

//     for (orbit, mut projection) in &mut camera_query {
//         let radius = orbit.radius.max(CAMERA_MIN_RADIUS);
//         apply_projection_mode(
//             projection_state.mode,
//             radius,
//             projection.as_mut(),
//             window_height,
//         );
//     }
// }


// fn orbit_camera_controls(
//     mut motion_events: MessageReader<MouseMotion>,
//     mut scroll_events: MessageReader<MouseWheel>,
//     mouse_buttons: Res<ButtonInput<MouseButton>>,
//     keys: Res<ButtonInput<KeyCode>>,
//     mut contexts: EguiContexts,
//     window_query: Query<&Window, With<PrimaryWindow>>,
//     mut query: Query<(&mut OrbitCamera, &mut Transform, &mut Projection)>,
// ) {
//     let mut mouse_delta = Vec2::ZERO;
//     for event in motion_events.read() {
//         mouse_delta += event.delta;
//     }

//     let mut scroll_delta = 0.0;
//     for event in scroll_events.read() {
//         scroll_delta += event.y;
//     }

//     let mut egui_capturing_input = false;
//     if let Ok(ctx) = contexts.ctx_mut() {
//         egui_capturing_input = ctx.is_pointer_over_area() || ctx.wants_pointer_input();
//     }

//     if egui_capturing_input {
//         mouse_delta = Vec2::ZERO;
//         scroll_delta = 0.0;
//     }

//     let window_height = primary_window_height(&window_query);
//     let shift_held = keys.pressed(KeyCode::ShiftLeft) || keys.pressed(KeyCode::ShiftRight);

//     for (mut orbit, mut transform, mut projection) in &mut query {
//         let mut pan_input = Vec2::ZERO;

//         if mouse_buttons.pressed(MouseButton::Right) && mouse_delta.length_squared() > 0.0 {
//             if shift_held {
//                 pan_input = mouse_delta;
//             } else {
//                 orbit.yaw -= mouse_delta.x * ROTATION_SPEED;
//                 orbit.pitch -= mouse_delta.y * ROTATION_SPEED;
//             }
//             orbit.pitch = orbit.pitch.clamp(-MAX_PITCH, MAX_PITCH);
//         } else if mouse_buttons.pressed(MouseButton::Middle) {
//             pan_input = mouse_delta;
//         }

//         if pan_input.length_squared() > 0.0 {
//             let rotation = Quat::from_rotation_y(orbit.yaw) * Quat::from_rotation_x(orbit.pitch);
//             let pan_speed = orbit.radius.max(CAMERA_MIN_RADIUS) * PAN_SENSITIVITY;
//             let right = rotation * Vec3::X;
//             let up = rotation * Vec3::Y;
//             let world_delta = (-pan_input.x * right + pan_input.y * up) * pan_speed;
//             orbit.focus += world_delta;
//         }
//         orbit.pitch = orbit.pitch.clamp(-MAX_PITCH, MAX_PITCH);

//         if scroll_delta.abs() > f32::EPSILON {
//             orbit.radius = (orbit.radius - scroll_delta * orbit.radius * 0.05)
//                 .clamp(CAMERA_MIN_RADIUS, CAMERA_MAX_RADIUS);

//             if let Projection::Orthographic(ortho) = projection.as_mut() {
//                 let target_height = perspective_view_height(orbit.radius)
//                     .clamp(ORTHO_MIN_WORLD_HEIGHT, ORTHO_MAX_WORLD_HEIGHT);
//                 ortho.scale = target_height / window_height.max(1.0);
//             }
//         }

//         let rotation = Quat::from_rotation_y(orbit.yaw) * Quat::from_rotation_x(orbit.pitch);
//         let offset = rotation * Vec3::new(0.0, 0.0, orbit.radius);
//         transform.translation = orbit.focus + offset;
//         transform.look_at(orbit.focus, Vec3::Y);
//     }
// }

// fn apply_projection_mode(
//     mode: ProjectionMode,
//     radius: f32,
//     projection: &mut Projection,
//     window_height: f32,
// ) {
//     match mode {
//         ProjectionMode::Perspective => {
//             let mut perspective = PerspectiveProjection::default();
//             perspective.near = 0.01;
//             perspective.far = 5000.0;
//             perspective.fov = CAMERA_FOV;
//             *projection = Projection::Perspective(perspective);
//         }
//         ProjectionMode::Orthographic => {
//             let mut ortho = OrthographicProjection::default_3d();
//             ortho.near = -5000.0;
//             ortho.far = 5000.0;
//             let target_height = perspective_view_height(radius)
//                 .clamp(ORTHO_MIN_WORLD_HEIGHT, ORTHO_MAX_WORLD_HEIGHT);
//             let window_height = window_height.max(1.0);
//             ortho.scale = target_height / window_height;
//             *projection = Projection::Orthographic(ortho);
//         }
//     }
// }

// fn perspective_view_height(radius: f32) -> f32 {
//     let height = 2.0 * radius * (CAMERA_FOV * 0.5).tan();
//     height.max(ORTHO_MIN_WORLD_HEIGHT)
// }

// fn primary_window_height(window_query: &Query<&Window, With<PrimaryWindow>>) -> f32 {
//     window_query
//         .iter()
//         .next()
//         .map(|window| window.physical_height() as f32)
//         .unwrap_or(DEFAULT_WINDOW_HEIGHT)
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
//         pointer_mk14::gradient_solver_2::StackItem::OperationChain(idx) => {
//             format!("Chain({})", idx)
//         }
//         pointer_mk14::gradient_solver_2::StackItem::Node(idx) => format!("Node({})", idx),
//     }
// }

// fn format_operation_title(op: &Operation) -> String {
//     match op {
//         Operation::OneDofRotOp(_, _, _, _) => "1-DOF Rotation".to_string(),
//         Operation::TwoDofRotOp(_, _) => "2-DOF Rotation".to_string(),
//         Operation::ThreeDofRotOp(_, _, _) => "3-DOF Rotation".to_string(),
//         Operation::OneDofTransOp(_, _, _, _) => "1-DOF Translation".to_string(),
//         Operation::TwoDofTransOp(_, _) => "2-DOF Translation".to_string(),
//         Operation::ThreeDofTransOp(_, _, _) => "3-DOF Translation".to_string(),
//         Operation::Collapse(_, _) => "Collapse".to_string(),
//         Operation::Tie(_, _) => "Tie".to_string(),
//         Operation::Compose(_, _) => "Compose".to_string(),
//     }
// }

// fn transform_translation_to_vec3(transform: &RigidTransform) -> Vec3 {
//     Vec3::new(
//         transform.translation.x.value() as f32,
//         transform.translation.y.value() as f32,
//         transform.translation.z.value() as f32,
//     )
// }

// fn viewport_segment_distance(
//     camera: &Camera,
//     cam_transform: &GlobalTransform,
//     start: Vec3,
//     end: Vec3,
//     cursor: Vec2,
// ) -> Option<f32> {
//     let start_screen = camera.world_to_viewport(cam_transform, start).ok()?;
//     let end_screen = camera.world_to_viewport(cam_transform, end).ok()?;
//     Some(cursor_distance_to_segment(cursor, start_screen, end_screen))
// }

// fn cursor_distance_to_segment(cursor: Vec2, a: Vec2, b: Vec2) -> f32 {
//     let ab = b - a;
//     let ab_len_sq = ab.length_squared().max(1e-6);
//     let t = (cursor - a).dot(ab) / ab_len_sq;
//     let t_clamped = t.clamp(0.0, 1.0);
//     (cursor - (a + ab * t_clamped)).length()
// }

// fn screen_distance_to_circle(
//     cursor: Vec2,
//     camera: &Camera,
//     cam_transform: &GlobalTransform,
//     center: Vec3,
//     normal: Vec3,
//     radius: f32,
// ) -> Option<f32> {
//     if !center.is_finite() || !normal.is_finite() || radius <= f32::EPSILON {
//         return None;
//     }
//     let normal = normal.normalize_or_zero();
//     if normal.length_squared() <= f32::EPSILON {
//         return None;
//     }
//     let ray = camera.viewport_to_world(cam_transform, cursor).ok()?;
//     let ray_origin = Vec3::from(ray.origin);
//     let ray_dir = Vec3::from(ray.direction);
//     let denom = ray_dir.dot(normal);
//     if denom.abs() <= 1e-6 {
//         return None;
//     }
//     let t = (center - ray_origin).dot(normal) / denom;
//     if t < 0.0 {
//         return None;
//     }
//     let hit = ray_origin + ray_dir * t;
//     let offset = hit - center;
//     if offset.length_squared() <= f32::EPSILON {
//         return None;
//     }
//     let closest = center + offset.normalize_or_zero() * radius;
//     let closest_screen = camera.world_to_viewport(cam_transform, closest).ok()?;
//     Some(cursor.distance(closest_screen))
// }

// fn update_operation_hover_state(
//     mut hover_state: ResMut<OperationHoverState>,
//     windows: Query<&Window, With<PrimaryWindow>>,
//     camera_query: Query<(&Camera, &GlobalTransform), With<Camera3d>>,
//     display_model: Res<DisplaySolvedModel>,
//     state: Res<SceneState>,
//     mut contexts: EguiContexts,
// ) {
//     hover_state.hovered = None;

//     let Ok(ctx) = contexts.ctx_mut() else {
//         return;
//     };
//     if ctx.is_pointer_over_area() || ctx.wants_pointer_input() {
//         return;
//     }

//     let Some(window) = windows.iter().next() else {
//         return;
//     };
//     let Some(cursor) = window.cursor_position() else {
//         return;
//     };
//     let Some((camera, cam_transform)) = camera_query.iter().next() else {
//         return;
//     };
//     let Some(solved_model) = display_model.model.as_ref() else {
//         return;
//     };

//     let mut best_translation: Option<HoveredOperation> = None;
//     let mut best_rotation: Option<HoveredOperation> = None;
//     for (solve_idx, solved_op) in solved_model.operations.iter().enumerate() {
//         let program_idx = solved_op.program_index;

//         match &solved_op.op {
//             SolveOp::OneDofTransOp(_)
//             | SolveOp::TwoDofTransOp(_)
//             | SolveOp::ThreeDofTransOp(_) => {
//                 let start_pos = transform_translation_to_vec3(&solved_op.start_position);
//                 let end_pos = transform_translation_to_vec3(&solved_op.end_position);
//                 if !start_pos.is_finite() || !end_pos.is_finite() {
//                     continue;
//                 }

//                 if let Some(dist) =
//                     viewport_segment_distance(camera, cam_transform, start_pos, end_pos, cursor)
//                 {
//                     if dist <= OPERATION_HOVER_THRESHOLD {
//                         match best_translation {
//                             Some(current) if current.screen_distance <= dist => {}
//                             _ => {
//                                 best_translation = Some(HoveredOperation {
//                                     program_index: program_idx,
//                                     solve_index: solve_idx,
//                                     screen_distance: dist,
//                                 });
//                             }
//                         }
//                     }
//                 }
//             }
//             SolveOp::OneDofRotOp(_)
//             | SolveOp::TwoDofRotOp(_)
//             | SolveOp::ThreeDofRotOp(_) => {
//                 let center = transform_translation_to_vec3(&solved_op.start_position);
//                 if !center.is_finite() {
//                     continue;
//                 }
//                 let program_op = state.program.operations.get(program_idx);
//                 for normal in rotation_ring_normals(solved_op, program_op) {
//                     if let Some(dist) = screen_distance_to_circle(
//                         cursor,
//                         camera,
//                         cam_transform,
//                         center,
//                         normal,
//                         ROTATION_RING_WORLD_RADIUS,
//                     ) {
//                         if dist <= ROTATION_RING_HOVER_THRESHOLD {
//                             match best_rotation {
//                                 Some(current) if current.screen_distance <= dist => {}
//                                 _ => {
//                                     best_rotation = Some(HoveredOperation {
//                                         program_index: program_idx,
//                                         solve_index: solve_idx,
//                                         screen_distance: dist,
//                                     });
//                                 }
//                             }
//                         }
//                     }
//                 }
//             }
//         }
//     }

//     hover_state.hovered = match (best_rotation, best_translation) {
//         (Some(rot), Some(trans)) => {
//             if rot.screen_distance <= trans.screen_distance {
//                 Some(rot)
//             } else {
//                 Some(trans)
//             }
//         }
//         (Some(rot), None) => Some(rot),
//         (None, Some(trans)) => Some(trans),
//         (None, None) => None,
//     };
// }

// fn apply_operation_click_selection(
//     buttons: Res<ButtonInput<MouseButton>>,
//     hover_state: Res<OperationHoverState>,
//     mut state: ResMut<SceneState>,
//     mut contexts: EguiContexts,
// ) {
//     if !buttons.just_pressed(MouseButton::Left) {
//         return;
//     }
//     let Some(hovered) = hover_state.hovered else {
//         return;
//     };

//     let Ok(ctx) = contexts.ctx_mut() else {
//         return;
//     };
//     if ctx.is_pointer_over_area() || ctx.wants_pointer_input() {
//         return;
//     }

//     if hovered.program_index >= state.program.operations.len() {
//         return;
//     }

//     if state.selected_operation != Some(hovered.program_index) {
//         state.selected_operation = Some(hovered.program_index);
//         state.needs_solve = true;
//     }
// }

// fn draw_ui(
//     mut contexts: EguiContexts,
//     mut state: ResMut<SceneState>,
//     time: Res<Time>,
//     mut projection_state: ResMut<ProjectionState>,
// ) {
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
//         .default_width(285.0)
//         .show(ctx, |ui| {
//             ui.heading("Operations");

//             // FPS display
//             ui.horizontal(|ui| {
//                 ui.label("FPS:");
//                 ui.label(format!("{:.1}", fps));
//             });
//             ui.separator();

//             // Save/Load section
//             ui.horizontal_wrapped(|ui| {
//                 let filename_edit = egui::TextEdit::singleline(&mut state.save_filename)
//                     .desired_width(140.0);
//                 ui.add(filename_edit);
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

//             // Stack preview at the top
//             ui.collapsing("Stack Preview", |ui| {
//                 if let Some(ref stack_items) = state.stack_items {
//                     if stack_items.is_empty() {
//                         ui.label("Stack is empty");
//                     } else {
//                         ui.label(format!("Stack ({} items):", stack_items.len()));
//                         for (idx, item) in stack_items.iter().enumerate() {
//                             ui.label(format!("  [{}] {}", idx, format_stack_item(item)));
//                         }
//                     }
//                 } else {
//                     ui.label("Stack not available (solve to see stack)");
//                 }
//             });
//             ui.separator();

//             let operations_snapshot = state.program.operations.clone();
//             let list_width = ui.available_width();
//             let focus_id = ui.make_persistent_id("operations_list_focus");
//             let _list_scope = ui.scope(|ui| {
//                 egui::ScrollArea::vertical()
//                     .auto_shrink([false, true])
//                     .show(ui, |ui| {
//                     ui.set_width(list_width);
//                     let mut selected_idx = None;
//                     let mut delete_idx = None;
//                     let mut drop_target = None;
//                     let pointer_pos = ui.ctx().pointer_latest_pos();

//                     for (idx, op) in operations_snapshot.iter().enumerate() {
//                         let is_selected = state.selected_operation == Some(idx);
//                         let label = format!("{}: {}", idx, format_operation_title(op));

//                         let row_response = ui
//                             .horizontal(|ui| {
//                                 let drag_handle =
//                                     ui.add(egui::Label::new("☰").sense(egui::Sense::drag()));
//                                 if drag_handle.drag_started() {
//                                     state.dragging_operation = Some(idx);
//                                 }

//                                 let label_response = ui.selectable_label(is_selected, label);
//                                 if label_response.clicked() {
//                                     selected_idx = Some(idx);
//                                     ui.ctx()
//                                         .memory_mut(|mem| mem.request_focus(focus_id));
//                                 }

//                                 if ui.small_button("✖").clicked() {
//                                     delete_idx = Some(idx);
//                                 }

//                                 label_response
//                             })
//                             .response;

//                         if let Some(dragging_idx) = state.dragging_operation {
//                             if dragging_idx != idx {
//                                 if let Some(pos) = pointer_pos {
//                                     if row_response.rect.contains(pos) {
//                                         drop_target = Some(idx);
//                                     }
//                                 }
//                             }
//                         }

//                         if state.dragging_operation == Some(idx) {
//                             ui.painter().rect_filled(
//                                 row_response.rect.expand(2.0),
//                                 2.0,
//                                 egui::Color32::from_rgba_unmultiplied(255, 200, 100, 150),
//                             );
//                         } else if drop_target == Some(idx) {
//                             ui.painter().rect_filled(
//                                 row_response.rect.expand(2.0),
//                                 2.0,
//                                 egui::Color32::from_rgba_unmultiplied(100, 150, 255, 80),
//                             );
//                         }
//                     }

//                     // Handle reordering on drag end
//                     if let Some(dragging_idx) = state.dragging_operation {
//                         if ui.ctx().input(|i| i.pointer.primary_released()) {
//                             if let Some(target_idx) = drop_target {
//                                 if dragging_idx != target_idx {
//                                     let op = state.program.operations.remove(dragging_idx);
//                                     let insert_pos = if target_idx > dragging_idx {
//                                         target_idx.saturating_sub(1)
//                                     } else {
//                                         target_idx
//                                     };
//                                     state.program.operations.insert(insert_pos, op);

//                                     // Update selection
//                                     if state.selected_operation == Some(dragging_idx) {
//                                         state.selected_operation = Some(insert_pos);
//                                     } else if let Some(sel) = state.selected_operation {
//                                         if sel > dragging_idx && sel <= target_idx {
//                                             state.selected_operation = Some(sel - 1);
//                                         } else if sel >= target_idx && sel < dragging_idx {
//                                             state.selected_operation = Some(sel + 1);
//                                         }
//                                     }
//                                     state.needs_solve = true;
//                                 }
//                             }
//                             state.dragging_operation = None;
//                         }
//                     }

//                     if let Some(idx) = selected_idx {
//                         if state.selected_operation != Some(idx) {
//                             state.selected_operation = Some(idx);
//                             state.needs_solve = true;
//                         }
//                     }

//                     if let Some(idx) = delete_idx {
//                         state.program.operations.remove(idx);
//                         if state.selected_operation == Some(idx) {
//                             state.selected_operation = None;
//                         } else if let Some(sel) = state.selected_operation {
//                             if sel > idx {
//                                 state.selected_operation = Some(sel - 1);
//                             }
//                         }
//                         if state.dragging_operation == Some(idx) {
//                             state.dragging_operation = None;
//                         } else if let Some(drag) = state.dragging_operation {
//                             if drag > idx {
//                                 state.dragging_operation = Some(drag - 1);
//                             }
//                         }
//                         state.needs_solve = true;
//                     }
//                 });
//             });

//             if ui.ctx().input(|i| i.pointer.any_click()) {
//                 ui.ctx()
//                     .memory_mut(|mem| mem.request_focus(focus_id));
//             }

//             if !state.program.operations.is_empty() {
//                 let len = state.program.operations.len();
//                 let arrow_down = ui
//                     .ctx()
//                     .input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::ArrowDown));
//                 let arrow_up = ui
//                     .ctx()
//                     .input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::ArrowUp));

//                 let mut new_selection = state.selected_operation;

//                 if arrow_down {
//                     new_selection = match new_selection {
//                         Some(idx) if idx + 1 < len => Some(idx + 1),
//                         None => Some(0),
//                         other => other,
//                     };
//                 } else if arrow_up {
//                     new_selection = match new_selection {
//                         Some(idx) if idx > 0 => Some(idx - 1),
//                         None => Some(len - 1),
//                         other => other,
//                     };
//                 }

//                 if new_selection != state.selected_operation {
//                     state.selected_operation = new_selection;
//                     state.needs_solve = true;
//                 }
//             }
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
//                     // Get available IDs by loading the model
//                     let program_status = match state.program.load_program_into_model(None) {
//                         Ok(result) => result,
//                         Err(_) => {
//                             // If loading fails, skip property editing
//                             return;
//                         }
//                     };
//                     let available_ops = program_status.model.get_operation_ids();
//                     let available_nodes = program_status.model.get_node_ids();
                    
//                     let op = &mut state.program.operations[selected_idx];
//                     let mut changed = false;
                    
//                     match op {
//                         Operation::OneDofRotOp(x, y, z, value) => {
//                             ui.label("1-DOF Rotation");
//                             changed |= ui.add(egui::Slider::new(x, 0.0..=1.0).text("X")).changed();
//                             changed |= ui.add(egui::Slider::new(y, 0.0..=1.0).text("Y")).changed();
//                             changed |= ui.add(egui::Slider::new(z, 0.0..=1.0).text("Z")).changed();
                            
//                             let is_fixed = value.0.is_some();
//                             let mut new_is_fixed = is_fixed;
//                             if ui.checkbox(&mut new_is_fixed, "Fixed Value").changed() {
//                                 if new_is_fixed {
//                                     *value = (Some(value.0.unwrap_or(0.0)), RuntimeStatus::Set);
//                                 } else {
//                                     *value = (None, RuntimeStatus::Set);
//                                 }
//                                 changed = true;
//                             }
                            
//                             if let Some(v) = value.0 {
//                                 let mut v_mut = v;
//                                 if ui.add(egui::Slider::new(&mut v_mut, -3.14..=3.14).text("Value")).changed() {
//                                     *value = (Some(v_mut), value.1.clone());
//                                     changed = true;
//                                 }
//                             } else {
//                                 ui.label("Value: Variable (Free)");
//                             }
                            
//                             ui.separator();
//                             ui.label("Runtime Status:");
                            
//                             // Runtime status toggle
//                             let mut is_runtime = matches!(value.1, RuntimeStatus::Free(_));
//                             if ui.checkbox(&mut is_runtime, "Runtime Free").changed() {
//                                 *value = (value.0.clone(), if is_runtime {
//                                     RuntimeStatus::Free(None)
//                                 } else {
//                                     RuntimeStatus::Set
//                                 });
//                                 changed = true;
//                             }
                            
//                             // Tag text field (enabled only when runtime is true)
//                             let tag_opt = if let RuntimeStatus::Free(tag) = &value.1 {
//                                 tag.clone()
//                             } else {
//                                 None
//                             };
//                             if tag_opt.is_some() || is_runtime {
//                                 ui.horizontal(|ui| {
//                                     ui.label("Tag:");
//                                     let mut tag_text = tag_opt.as_ref().map(|s| s.clone()).unwrap_or_default();
//                                     let response = ui.add_enabled(is_runtime, egui::TextEdit::singleline(&mut tag_text));
//                                     if is_runtime && response.changed() {
//                                         *value = (value.0.clone(), RuntimeStatus::Free(if tag_text.is_empty() { None } else { Some(tag_text) }));
//                                         changed = true;
//                                     }
//                                 });
//                             }
//                         }
//                         Operation::TwoDofRotOp(v1, v2) => {
//                             ui.label("2-DOF Rotation");
                            
//                             let (v1_opt, _) = v1;
//                             let (v2_opt, _) = v2;
//                             let is_fixed = v1_opt.is_some() && v2_opt.is_some();
//                             let mut new_is_fixed = is_fixed;
//                             if ui.checkbox(&mut new_is_fixed, "Fixed Values").changed() {
//                                 if new_is_fixed {
//                                     *v1 = (Some(v1_opt.unwrap_or(0.0)), RuntimeStatus::Set);
//                                     *v2 = (Some(v2_opt.unwrap_or(0.0)), RuntimeStatus::Set);
//                                 } else {
//                                     *v1 = (None, RuntimeStatus::Set);
//                                     *v2 = (None, RuntimeStatus::Set);
//                                 }
//                                 changed = true;
//                             }
                            
//                             if let (Some(v1_val), _) = v1 {
//                                 if let (Some(v2_val), _) = v2 {
//                                     let mut v1_mut = *v1_val;
//                                     let mut v2_mut = *v2_val;
//                                     changed |= ui.add(egui::Slider::new(&mut v1_mut, -3.14..=3.14).text("Value 1")).changed();
//                                     changed |= ui.add(egui::Slider::new(&mut v2_mut, -3.14..=3.14).text("Value 2")).changed();
//                                     if changed {
//                                         *v1 = (Some(v1_mut), RuntimeStatus::Set);
//                                         *v2 = (Some(v2_mut), RuntimeStatus::Set);
//                                     }
//                                 }
//                             } else {
//                                 ui.label("Values: Variable (Free)");
//                             }
                            
//                             ui.separator();
//                             ui.label("Runtime Status:");
                            
//                             // Runtime status toggle for all values
//                             let is_runtime = matches!(v1.1, RuntimeStatus::Free(_)) || matches!(v2.1, RuntimeStatus::Free(_));
//                             let mut new_is_runtime = is_runtime;
//                             if ui.checkbox(&mut new_is_runtime, "Runtime Free (All Values)").changed() {
//                                 *v1 = (v1.0.clone(), if new_is_runtime { RuntimeStatus::Free(None) } else { RuntimeStatus::Set });
//                                 *v2 = (v2.0.clone(), if new_is_runtime { RuntimeStatus::Free(None) } else { RuntimeStatus::Set });
//                                 changed = true;
//                             }
//                         }
//                         Operation::ThreeDofRotOp(v1, v2, v3) => {
//                             ui.label("3-DOF Rotation");
                            
//                             let (v1_opt, _) = v1;
//                             let (v2_opt, _) = v2;
//                             let (v3_opt, _) = v3;
//                             let is_fixed = v1_opt.is_some() && v2_opt.is_some() && v3_opt.is_some();
//                             let mut new_is_fixed = is_fixed;
//                             if ui.checkbox(&mut new_is_fixed, "Fixed Values").changed() {
//                                 if new_is_fixed {
//                                     *v1 = (Some(v1_opt.unwrap_or(0.0)), RuntimeStatus::Set);
//                                     *v2 = (Some(v2_opt.unwrap_or(0.0)), RuntimeStatus::Set);
//                                     *v3 = (Some(v3_opt.unwrap_or(0.0)), RuntimeStatus::Set);
//                                 } else {
//                                     *v1 = (None, RuntimeStatus::Set);
//                                     *v2 = (None, RuntimeStatus::Set);
//                                     *v3 = (None, RuntimeStatus::Set);
//                                 }
//                                 changed = true;
//                             }
                            
//                             if let (Some(v1_val), _) = v1 {
//                                 if let (Some(v2_val), _) = v2 {
//                                     if let (Some(v3_val), _) = v3 {
//                                         let mut v1_mut = *v1_val;
//                                         let mut v2_mut = *v2_val;
//                                         let mut v3_mut = *v3_val;
//                                         changed |= ui.add(egui::Slider::new(&mut v1_mut, -3.14..=3.14).text("Value 1")).changed();
//                                         changed |= ui.add(egui::Slider::new(&mut v2_mut, -3.14..=3.14).text("Value 2")).changed();
//                                         changed |= ui.add(egui::Slider::new(&mut v3_mut, -3.14..=3.14).text("Value 3")).changed();
//                                         if changed {
//                                             *v1 = (Some(v1_mut), RuntimeStatus::Set);
//                                             *v2 = (Some(v2_mut), RuntimeStatus::Set);
//                                             *v3 = (Some(v3_mut), RuntimeStatus::Set);
//                                         }
//                                     }
//                                 }
//                             } else {
//                                 ui.label("Values: Variable (Free)");
//                             }
                            
//                             ui.separator();
//                             ui.label("Runtime Status:");
                            
//                             // Runtime status toggle for all values
//                             let is_runtime = matches!(v1.1, RuntimeStatus::Free(_)) || matches!(v2.1, RuntimeStatus::Free(_)) || matches!(v3.1, RuntimeStatus::Free(_));
//                             let mut new_is_runtime = is_runtime;
//                             if ui.checkbox(&mut new_is_runtime, "Runtime Free (All Values)").changed() {
//                                 *v1 = (v1.0.clone(), if new_is_runtime { RuntimeStatus::Free(None) } else { RuntimeStatus::Set });
//                                 *v2 = (v2.0.clone(), if new_is_runtime { RuntimeStatus::Free(None) } else { RuntimeStatus::Set });
//                                 *v3 = (v3.0.clone(), if new_is_runtime { RuntimeStatus::Free(None) } else { RuntimeStatus::Set });
//                                 changed = true;
//                             }
//                         }
//                         Operation::OneDofTransOp(x, y, z, value) => {
//                             ui.label("1-DOF Translation");
//                             changed |= ui.add(egui::Slider::new(x, 0.0..=1.0).text("X")).changed();
//                             changed |= ui.add(egui::Slider::new(y, 0.0..=1.0).text("Y")).changed();
//                             changed |= ui.add(egui::Slider::new(z, 0.0..=1.0).text("Z")).changed();
                            
//                             let is_fixed = value.0.is_some();
//                             let mut new_is_fixed = is_fixed;
//                             if ui.checkbox(&mut new_is_fixed, "Fixed Value").changed() {
//                                 if new_is_fixed {
//                                     *value = (Some(value.0.unwrap_or(0.0)), value.1.clone());
//                                 } else {
//                                     *value = (None, value.1.clone());
//                                 }
//                                 changed = true;
//                             }
                            
//                             if let Some(v) = value.0 {
//                                 let mut v_mut = v;
//                                 if ui.add(egui::Slider::new(&mut v_mut, -10.0..=10.0).text("Value")).changed() {
//                                     *value = (Some(v_mut), value.1.clone());
//                                     changed = true;
//                                 }
//                             } else {
//                                 ui.label("Value: Variable (Free)");
//                             }
                            
//                             ui.separator();
//                             ui.label("Runtime Status:");
                            
//                             // Runtime status toggle
//                             let mut is_runtime = matches!(value.1, RuntimeStatus::Free(_));
//                             if ui.checkbox(&mut is_runtime, "Runtime Free").changed() {
//                                 *value = (value.0.clone(), if is_runtime {
//                                     RuntimeStatus::Free(None)
//                                 } else {
//                                     RuntimeStatus::Set
//                                 });
//                                 changed = true;
//                             }
                            
//                             // Tag text field (enabled only when runtime is true)
//                             let tag_opt = if let RuntimeStatus::Free(tag) = &value.1 {
//                                 tag.clone()
//                             } else {
//                                 None
//                             };
//                             if tag_opt.is_some() || is_runtime {
//                                 ui.horizontal(|ui| {
//                                     ui.label("Tag:");
//                                     let mut tag_text = tag_opt.as_ref().map(|s| s.clone()).unwrap_or_default();
//                                     let response = ui.add_enabled(is_runtime, egui::TextEdit::singleline(&mut tag_text));
//                                     if is_runtime && response.changed() {
//                                         *value = (value.0.clone(), RuntimeStatus::Free(if tag_text.is_empty() { None } else { Some(tag_text) }));
//                                         changed = true;
//                                     }
//                                 });
//                             }
//                         }
//                         Operation::TwoDofTransOp(v1, v2) => {
//                             ui.label("2-DOF Translation");
                            
//                             let (v1_opt, _) = v1;
//                             let (v2_opt, _) = v2;
//                             let is_fixed = v1_opt.is_some() && v2_opt.is_some();
//                             let mut new_is_fixed = is_fixed;
//                             if ui.checkbox(&mut new_is_fixed, "Fixed Values").changed() {
//                                 if new_is_fixed {
//                                     *v1 = (Some(v1_opt.unwrap_or(0.0)), RuntimeStatus::Set);
//                                     *v2 = (Some(v2_opt.unwrap_or(0.0)), RuntimeStatus::Set);
//                                 } else {
//                                     *v1 = (None, RuntimeStatus::Set);
//                                     *v2 = (None, RuntimeStatus::Set);
//                                 }
//                                 changed = true;
//                             }
                            
//                             if let (Some(v1_val), _) = v1 {
//                                 if let (Some(v2_val), _) = v2 {
//                                     let mut v1_mut = *v1_val;
//                                     let mut v2_mut = *v2_val;
//                                     changed |= ui.add(egui::Slider::new(&mut v1_mut, -10.0..=10.0).text("Value 1")).changed();
//                                     changed |= ui.add(egui::Slider::new(&mut v2_mut, -10.0..=10.0).text("Value 2")).changed();
//                                     if changed {
//                                         *v1 = (Some(v1_mut), RuntimeStatus::Set);
//                                         *v2 = (Some(v2_mut), RuntimeStatus::Set);
//                                     }
//                                 }
//                             } else {
//                                 ui.label("Values: Variable (Free)");
//                             }
                            
//                             ui.separator();
//                             ui.label("Runtime Status:");
                            
//                             // Runtime status toggle for all values
//                             let is_runtime = matches!(v1.1, RuntimeStatus::Free(_)) || matches!(v2.1, RuntimeStatus::Free(_));
//                             let mut new_is_runtime = is_runtime;
//                             if ui.checkbox(&mut new_is_runtime, "Runtime Free (All Values)").changed() {
//                                 *v1 = (v1.0.clone(), if new_is_runtime { RuntimeStatus::Free(None) } else { RuntimeStatus::Set });
//                                 *v2 = (v2.0.clone(), if new_is_runtime { RuntimeStatus::Free(None) } else { RuntimeStatus::Set });
//                                 changed = true;
//                             }
//                         }
//                         Operation::ThreeDofTransOp(v1, v2, v3) => {
//                             ui.label("3-DOF Translation");
                            
//                             let (v1_opt, _) = v1;
//                             let (v2_opt, _) = v2;
//                             let (v3_opt, _) = v3;
//                             let is_fixed = v1_opt.is_some() && v2_opt.is_some() && v3_opt.is_some();
//                             let mut new_is_fixed = is_fixed;
//                             if ui.checkbox(&mut new_is_fixed, "Fixed Values").changed() {
//                                 if new_is_fixed {
//                                     *v1 = (Some(v1_opt.unwrap_or(0.0)), RuntimeStatus::Set);
//                                     *v2 = (Some(v2_opt.unwrap_or(0.0)), RuntimeStatus::Set);
//                                     *v3 = (Some(v3_opt.unwrap_or(0.0)), RuntimeStatus::Set);
//                                 } else {
//                                     *v1 = (None, RuntimeStatus::Set);
//                                     *v2 = (None, RuntimeStatus::Set);
//                                     *v3 = (None, RuntimeStatus::Set);
//                                 }
//                                 changed = true;
//                             }
                            
//                             if let (Some(v1_val), _) = v1 {
//                                 if let (Some(v2_val), _) = v2 {
//                                     if let (Some(v3_val), _) = v3 {
//                                         let mut v1_mut = *v1_val;
//                                         let mut v2_mut = *v2_val;
//                                         let mut v3_mut = *v3_val;
//                                         changed |= ui.add(egui::Slider::new(&mut v1_mut, -10.0..=10.0).text("Value 1")).changed();
//                                         changed |= ui.add(egui::Slider::new(&mut v2_mut, -10.0..=10.0).text("Value 2")).changed();
//                                         changed |= ui.add(egui::Slider::new(&mut v3_mut, -10.0..=10.0).text("Value 3")).changed();
//                                         if changed {
//                                             *v1 = (Some(v1_mut), RuntimeStatus::Set);
//                                             *v2 = (Some(v2_mut), RuntimeStatus::Set);
//                                             *v3 = (Some(v3_mut), RuntimeStatus::Set);
//                                         }
//                                     }
//                                 }
//                             } else {
//                                 ui.label("Values: Variable (Free)");
//                             }
                            
//                             ui.separator();
//                             ui.label("Runtime Status:");
                            
//                             // Runtime status toggle for all values
//                             let is_runtime = matches!(v1.1, RuntimeStatus::Free(_)) || matches!(v2.1, RuntimeStatus::Free(_)) || matches!(v3.1, RuntimeStatus::Free(_));
//                             let mut new_is_runtime = is_runtime;
//                             if ui.checkbox(&mut new_is_runtime, "Runtime Free (All Values)").changed() {
//                                 *v1 = (v1.0.clone(), if new_is_runtime { RuntimeStatus::Free(None) } else { RuntimeStatus::Set });
//                                 *v2 = (v2.0.clone(), if new_is_runtime { RuntimeStatus::Free(None) } else { RuntimeStatus::Set });
//                                 *v3 = (v3.0.clone(), if new_is_runtime { RuntimeStatus::Free(None) } else { RuntimeStatus::Set });
//                                 changed = true;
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
            
//             // Runtime Variables Section
//             ui.separator();
//             ui.heading("3D View Mode");

//             let mut projection_mode = projection_state.mode;
//             ui.horizontal(|ui| {
//                 ui.label("Projection:");
//                 ui.selectable_value(
//                     &mut projection_mode,
//                     ProjectionMode::Perspective,
//                     "Perspective",
//                 );
//                 ui.selectable_value(
//                     &mut projection_mode,
//                     ProjectionMode::Orthographic,
//                     "Orthographic",
//                 );
//             });
//             if projection_mode != projection_state.mode {
//                 projection_state.mode = projection_mode;
//             }
            
//             // Toggle between compile-time and runtime mode
//             let mut use_runtime_mode = state.use_runtime_mode;
//             if ui.checkbox(&mut use_runtime_mode, "Runtime Mode (use runtime solver)").changed() {
//                 state.use_runtime_mode = use_runtime_mode;
//                 state.needs_solve = true;
//             }
            
//             ui.separator();
//             ui.heading("Runtime Variables");
            
//             // Collect all runtime variables with tags from the program
//             let runtime_vars = {
//                 let program_status = match state.program.load_program_into_model(None) {
//                     Ok(result) => result,
//                     Err(_) => {
//                         ui.label("Failed to load model");
//                         return;
//                     }
//                 };
                
//                 // Extract tags from runtime_val_index_map
//                 program_status.runtime_val_index_map
//                     .iter()
//                     .filter_map(|(_, tag_opt, _)| {
//                         tag_opt.as_ref().map(|tag| tag.clone())
//                     })
//                     .collect::<Vec<String>>()
//             };
            
//             if runtime_vars.is_empty() {
//                 ui.label("No runtime variables with tags");
//             } else {
//                 for tag in runtime_vars {
//                     let value = state.runtime_values.get(&tag).copied().unwrap_or(0.0);
//                     let mut value_mut = value;
//                     ui.horizontal(|ui| {
//                         ui.label(format!("{}:", tag));
//                         if ui.add(egui::Slider::new(&mut value_mut, -3.0..=3.0).text("")).changed() {
//                             state.runtime_values.insert(tag.clone(), value_mut);
//                             // Only trigger solve if in runtime mode
//                             if state.use_runtime_mode {
//                                 state.needs_solve = true;
//                             }
//                         }
//                         ui.label(format!("{:.3}", value_mut));
//                     });
//                 }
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
//                         add_operation(
//                             &mut state,
//                             Operation::OneDofRotOp(1.0, 0.0, 0.0, (Some(0.0), RuntimeStatus::Set)),
//                         );
//                     }
//                     if ui.button("2-DOF Rot").clicked() {
//                         add_operation(
//                             &mut state,
//                             Operation::TwoDofRotOp(
//                                 (Some(0.0), RuntimeStatus::Set),
//                                 (Some(0.0), RuntimeStatus::Set),
//                             ),
//                         );
//                     }
//                     if ui.button("3-DOF Rot").clicked() {
//                         add_operation(
//                             &mut state,
//                             Operation::ThreeDofRotOp(
//                                 (Some(0.0), RuntimeStatus::Set),
//                                 (Some(0.0), RuntimeStatus::Set),
//                                 (Some(0.0), RuntimeStatus::Set),
//                             ),
//                         );
//                     }
//                 });

//                 ui.group(|ui| {
//                     ui.label("Translations:");
//                     if ui.button("1-DOF Trans").clicked() {
//                         add_operation(
//                             &mut state,
//                             Operation::OneDofTransOp(
//                                 1.0,
//                                 0.0,
//                                 0.0,
//                                 (Some(0.0), RuntimeStatus::Set),
//                             ),
//                         );
//                     }
//                     if ui.button("2-DOF Trans").clicked() {
//                         add_operation(
//                             &mut state,
//                             Operation::TwoDofTransOp(
//                                 (Some(0.0), RuntimeStatus::Set),
//                                 (Some(0.0), RuntimeStatus::Set),
//                             ),
//                         );
//                     }
//                     if ui.button("3-DOF Trans").clicked() {
//                         add_operation(
//                             &mut state,
//                             Operation::ThreeDofTransOp(
//                                 (Some(0.0), RuntimeStatus::Set),
//                                 (Some(0.0), RuntimeStatus::Set),
//                                 (Some(0.0), RuntimeStatus::Set),
//                             ),
//                         );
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
