use std::fs;
use std::time::{Duration, Instant};

use eframe::egui;
use fidget::context::Tree;
use fidget::gui::{Canvas3, CursorState, DragMode, View3};
use fidget::raster::{VoxelRenderConfig, effects};
use fidget::render::{CancelToken, ThreadPool, VoxelSize};
use fidget::vm::VmShape;
use nalgebra::Vector3;

use pointer_mk14::dsl_parser;
use pointer_mk14::elements::Line;
use pointer_mk14::evaluator::eval_to_lines;
use pointer_mk14::lines_to_tree::lines_to_tree;

const CAPSULE_RADIUS: f64 = 0.01;
const INITIAL_VOXEL_SIZE: u32 = 512;
const VOXEL_DEPTH: u32 = 512;

fn main() -> eframe::Result<()> {
    env_logger::init();

    // Parse and evaluate DSL program
    let dsl_source = fs::read_to_string("example.dek")
        .expect("Failed to read example.dek");
    let program = dsl_parser::parse(&dsl_source)
        .map_err(|errors| {
            let msgs: Vec<_> = errors.iter()
                .map(|e| format!("{}: {}", e.position, e.message))
                .collect();
            format!("Parse errors: {}", msgs.join(", "))
        })
        .expect("Parse failed");

    let frames = eval_to_lines(&program).expect("Evaluation failed");
    log::info!("Evaluated {} frame(s)", frames.len());

    // Convert each frame's lines into a fidget Tree
    let frame_trees: Vec<Option<Tree>> = frames.iter()
        .map(|lines| lines_to_tree(lines, CAPSULE_RADIUS))
        .collect();

    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([800.0, 600.0])
            .with_title("Fidget Viewer"),
        ..Default::default()
    };

    eframe::run_native(
        "Fidget Viewer",
        options,
        Box::new(move |_cc| {
            Ok(Box::new(ViewerApp::new(frames, frame_trees)))
        }),
    )
}

struct RenderRequest {
    tree: Tree,
    view: View3,
    image_size: VoxelSize,
    cancel: CancelToken,
}

struct RenderResult {
    rgba: Vec<u8>,
    width: u32,
    height: u32,
    render_time: Duration,
}

struct ViewerApp {
    frames: Vec<Vec<Line>>,
    frame_trees: Vec<Option<Tree>>,
    current_frame: usize,
    playing: bool,
    last_frame_time: Instant,
    frame_interval: Duration,

    canvas: Canvas3,
    texture: Option<egui::TextureHandle>,
    last_view: Option<View3>,
    last_image_size: Option<VoxelSize>,

    // Background render thread communication
    render_tx: std::sync::mpsc::Sender<RenderRequest>,
    result_rx: std::sync::mpsc::Receiver<RenderResult>,
    pending_cancel: Option<CancelToken>,
    rendering: bool,
    last_render_time: Duration,
}

impl ViewerApp {
    fn new(frames: Vec<Vec<Line>>, frame_trees: Vec<Option<Tree>>) -> Self {
        let (render_tx, render_rx) = std::sync::mpsc::channel::<RenderRequest>();
        let (result_tx, result_rx) = std::sync::mpsc::channel::<RenderResult>();

        // Spawn background render thread
        std::thread::spawn(move || {
            while let Ok(req) = render_rx.recv() {
                let start = Instant::now();

                let shape = VmShape::from(req.tree);
                let config = VoxelRenderConfig {
                    image_size: req.image_size,
                    world_to_model: req.view.world_to_model(),
                    cancel: req.cancel,
                    ..Default::default()
                };

                if let Some(geometry) = config.run(shape) {
                    let color_image = effects::apply_shading(
                        &geometry,
                        false,
                        Some(&ThreadPool::Global),
                    );

                    let w = color_image.width() as u32;
                    let h = color_image.height() as u32;

                    // Convert RGB to RGBA
                    let mut rgba = Vec::with_capacity((w * h * 4) as usize);
                    for rgb in color_image.iter() {
                        rgba.push(rgb[0]);
                        rgba.push(rgb[1]);
                        rgba.push(rgb[2]);
                        rgba.push(255);
                    }

                    let _ = result_tx.send(RenderResult {
                        rgba,
                        width: w,
                        height: h,
                        render_time: start.elapsed(),
                    });
                }
            }
        });

        let image_size = VoxelSize::new(INITIAL_VOXEL_SIZE, INITIAL_VOXEL_SIZE, VOXEL_DEPTH);
        let view = View3::from_center_and_scale(
            Vector3::new(0.0, 0.0, 0.0),
            1.5,
        );
        let canvas = Canvas3::from_components(view, image_size);

        Self {
            frames,
            frame_trees,
            current_frame: 0,
            playing: false,
            last_frame_time: Instant::now(),
            frame_interval: Duration::from_millis(100),
            canvas,
            texture: None,
            last_view: None,
            last_image_size: None,
            render_tx,
            result_rx,
            pending_cancel: None,
            rendering: false,
            last_render_time: Duration::ZERO,
        }
    }

    fn request_render(&mut self) {
        let tree = match self.frame_trees.get(self.current_frame) {
            Some(Some(tree)) => tree.clone(),
            _ => return,
        };

        // Cancel any in-flight render
        if let Some(cancel) = self.pending_cancel.take() {
            cancel.cancel();
        }

        let cancel = CancelToken::new();
        self.pending_cancel = Some(cancel.clone());

        let view = self.canvas.view();
        let image_size = self.canvas.image_size();

        self.last_view = Some(view);
        self.last_image_size = Some(image_size);
        self.rendering = true;

        let _ = self.render_tx.send(RenderRequest {
            tree,
            view,
            image_size,
            cancel,
        });
    }

    fn needs_render(&self) -> bool {
        let current_view = self.canvas.view();
        let current_size = self.canvas.image_size();

        match (&self.last_view, &self.last_image_size) {
            (Some(v), Some(s)) => {
                let (vc, vs, vy, vp) = v.components();
                let (cc, cs, cy, cp) = current_view.components();
                vc != cc || vs != cs || vy != cy || vp != cp
                    || s.width() != current_size.width()
                    || s.height() != current_size.height()
            }
            _ => true,
        }
    }
}

impl eframe::App for ViewerApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        // Check for completed renders
        while let Ok(result) = self.result_rx.try_recv() {
            self.rendering = false;
            self.last_render_time = result.render_time;

            let image = egui::ColorImage::from_rgba_unmultiplied(
                [result.width as usize, result.height as usize],
                &result.rgba,
            );

            self.texture = Some(ctx.load_texture(
                "render",
                image,
                egui::TextureOptions::LINEAR,
            ));
        }

        // Animation
        if self.playing && self.frames.len() > 1 {
            if self.last_frame_time.elapsed() >= self.frame_interval {
                self.last_frame_time = Instant::now();
                self.current_frame = (self.current_frame + 1) % self.frames.len();
                self.last_view = None; // Force re-render
            }
            ctx.request_repaint();
        }

        // Bottom panel with controls
        egui::TopBottomPanel::bottom("controls").show(ctx, |ui| {
            ui.horizontal(|ui| {
                // Play/Pause
                if self.frames.len() > 1 {
                    let label = if self.playing { "Pause" } else { "Play" };
                    if ui.button(label).clicked() {
                        self.playing = !self.playing;
                        self.last_frame_time = Instant::now();
                    }

                    // Frame slider
                    let mut frame = self.current_frame;
                    let max_frame = self.frames.len().saturating_sub(1);
                    if ui.add(egui::Slider::new(&mut frame, 0..=max_frame).text("Frame")).changed() {
                        if frame != self.current_frame {
                            self.current_frame = frame;
                            self.last_view = None; // Force re-render
                        }
                    }
                }

                ui.separator();

                // Status
                if self.rendering {
                    ui.label("Rendering...");
                } else {
                    ui.label(format!("Render: {:.0}ms", self.last_render_time.as_millis()));
                }

                ui.label(format!(
                    "Frame {}/{} | Lines: {}",
                    self.current_frame + 1,
                    self.frames.len(),
                    self.frames.get(self.current_frame).map_or(0, |f| f.len()),
                ));
            });
        });

        // Central panel with 3D viewport
        egui::CentralPanel::default().show(ctx, |ui| {
            let available = ui.available_size();
            let size = available.x.min(available.y).max(64.0) as u32;
            let image_size = VoxelSize::new(size, size, size);

            // Handle interaction
            let (rect, response) = ui.allocate_exact_size(
                egui::vec2(size as f32, size as f32),
                egui::Sense::click_and_drag(),
            );

            // Determine cursor state for Canvas3
            let cursor_state = if let Some(pos) = response.hover_pos() {
                let local_pos = pos - rect.min;
                let screen_pos = nalgebra::Point2::new(
                    local_pos.x as i32,
                    local_pos.y as i32,
                );

                let drag = if response.dragged_by(egui::PointerButton::Primary) {
                    Some(DragMode::Rotate)
                } else if response.dragged_by(egui::PointerButton::Secondary) {
                    Some(DragMode::Pan)
                } else {
                    None
                };

                Some(CursorState {
                    screen_pos,
                    drag,
                })
            } else {
                None
            };

            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            let changed = self.canvas.interact(image_size, cursor_state, scroll);

            if changed {
                ctx.request_repaint();
            }

            // Request render if view changed
            if self.needs_render() && !self.rendering {
                self.request_render();
            }

            // Draw the texture
            if let Some(tex) = &self.texture {
                let uv = egui::Rect::from_min_max(
                    egui::pos2(0.0, 0.0),
                    egui::pos2(1.0, 1.0),
                );
                ui.painter().image(
                    tex.id(),
                    rect,
                    uv,
                    egui::Color32::WHITE,
                );
            } else {
                ui.painter().rect_filled(rect, 0.0, egui::Color32::from_gray(30));
                ui.painter().text(
                    rect.center(),
                    egui::Align2::CENTER_CENTER,
                    "Loading...",
                    egui::FontId::proportional(20.0),
                    egui::Color32::WHITE,
                );
            }
        });
    }
}
