use bevy::prelude::Res;
use bevy_egui::{egui, EguiContexts};

use super::ModelWorkspace;

pub(super) fn system_panel_ui(mut contexts: EguiContexts, workspace: Res<ModelWorkspace>) {
    let Ok(ctx) = contexts.ctx_mut() else {
        return;
    };

    let model = workspace.model();
    let position_count = model.positions.len();
    let operation_count = model.operations.len();
    let value_count = model.physical_values.len();

    egui::SidePanel::left("system_panel")
        .resizable(true)
        .default_width(280.0)
        .show(ctx, |ui| {
            ui.heading("System Pane");
            ui.label("Isolated left-side panel scaffolding.");
            ui.separator();
            ui.label(format!("Physical values: {value_count}"));
            ui.label(format!("Operations: {operation_count}"));
            ui.label(format!("Positions: {position_count}"));

            ui.separator();
            ui.heading("Positions (sample)");
            if model.positions.is_empty() {
                ui.label("Model has no positions yet.");
            } else {
                egui::ScrollArea::vertical()
                    .max_height(180.0)
                    .show(ui, |ui| {
                        for pos_id in model.positions.keys().take(10) {
                            ui.label(pos_id);
                        }
                    });
            }
        });
}

