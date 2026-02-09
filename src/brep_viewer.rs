#![allow(unused_assignments)]

use pointer_mk14::brep::{make_face, sweep, BrepShell, Curve2D};
use pointer_mk14::dual::Dual;
use pointer_mk14::quaternion::Quaternion;
use pointer_mk14::rigid_transform::RigidTransform;
use pointer_mk14::translation::Translation;

use std::f64::consts::PI;
use std::sync::Arc;
use wgpu::util::DeviceExt;
use winit::{
    event::{ElementState, Event, MouseButton, WindowEvent},
    event_loop::EventLoop,
    window::WindowBuilder,
};

// Vertex: position(3) + normal(3) + color(3) = 9 floats = 36 bytes
const VERTEX_SIZE: usize = 9 * 4;

const SHADER_SRC: &str = r#"
struct Uniforms {
    view_proj: mat4x4<f32>,
    light_dir: vec4<f32>,
    camera_pos: vec4<f32>,
};

@group(0) @binding(0) var<uniform> uniforms: Uniforms;

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) world_normal: vec3<f32>,
    @location(1) color: vec3<f32>,
    @location(2) world_pos: vec3<f32>,
};

@vertex
fn vs_main(
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec3<f32>,
) -> VsOut {
    var out: VsOut;
    out.clip_pos = uniforms.view_proj * vec4<f32>(position, 1.0);
    out.world_normal = normal;
    out.color = color;
    out.world_pos = position;
    return out;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let N = normalize(in.world_normal);
    let L = normalize(uniforms.light_dir.xyz);

    // Two-sided lighting: use abs(dot) so back faces are also lit
    let NdotL = abs(dot(N, L));

    let ambient = 0.15;
    let diffuse = 0.85 * NdotL;
    let lit = in.color * (ambient + diffuse);
    return vec4<f32>(lit, 1.0);
}
"#;

#[repr(C)]
#[derive(Copy, Clone, bytemuck::Pod, bytemuck::Zeroable)]
struct Uniforms {
    view_proj: [[f32; 4]; 4],
    light_dir: [f32; 4],
    camera_pos: [f32; 4],
}

struct Camera {
    yaw: f32,
    pitch: f32,
    distance: f32,
    target: [f32; 3],
}

impl Camera {
    fn new() -> Self {
        Camera {
            yaw: 0.4,
            pitch: 0.5,
            distance: 5.0,
            target: [0.0, 0.0, 0.0],
        }
    }

    fn eye(&self) -> [f32; 3] {
        let cy = self.yaw.cos();
        let sy = self.yaw.sin();
        let cp = self.pitch.cos();
        let sp = self.pitch.sin();
        [
            self.target[0] + self.distance * cp * sy,
            self.target[1] + self.distance * sp,
            self.target[2] + self.distance * cp * cy,
        ]
    }

    fn view_proj(&self, aspect: f32) -> [[f32; 4]; 4] {
        let eye = self.eye();
        let view = look_at(&eye, &self.target, &[0.0, 1.0, 0.0]);
        let proj = perspective(std::f32::consts::FRAC_PI_4, aspect, 0.1, 100.0);
        mat4_mul(&proj, &view)
    }
}

fn look_at(eye: &[f32; 3], target: &[f32; 3], up: &[f32; 3]) -> [[f32; 4]; 4] {
    let f = normalize_f32(&[
        target[0] - eye[0],
        target[1] - eye[1],
        target[2] - eye[2],
    ]);
    let s = normalize_f32(&cross_f32(&f, up));
    let u = cross_f32(&s, &f);

    [
        [s[0], u[0], -f[0], 0.0],
        [s[1], u[1], -f[1], 0.0],
        [s[2], u[2], -f[2], 0.0],
        [
            -(s[0] * eye[0] + s[1] * eye[1] + s[2] * eye[2]),
            -(u[0] * eye[0] + u[1] * eye[1] + u[2] * eye[2]),
            f[0] * eye[0] + f[1] * eye[1] + f[2] * eye[2],
            1.0,
        ],
    ]
}

fn perspective(fov_y: f32, aspect: f32, near: f32, far: f32) -> [[f32; 4]; 4] {
    let f = 1.0 / (fov_y / 2.0).tan();
    let nf = 1.0 / (near - far);
    [
        [f / aspect, 0.0, 0.0, 0.0],
        [0.0, f, 0.0, 0.0],
        [0.0, 0.0, far * nf, -1.0],
        [0.0, 0.0, far * near * nf, 0.0],
    ]
}

fn mat4_mul(a: &[[f32; 4]; 4], b: &[[f32; 4]; 4]) -> [[f32; 4]; 4] {
    let mut out = [[0.0f32; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            for k in 0..4 {
                out[i][j] += a[k][j] * b[i][k];
            }
        }
    }
    out
}

fn normalize_f32(v: &[f32; 3]) -> [f32; 3] {
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if len < 1e-10 {
        return [0.0; 3];
    }
    [v[0] / len, v[1] / len, v[2] / len]
}

fn cross_f32(a: &[f32; 3], b: &[f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn build_demo_scene() -> Vec<[f32; 9]> {
    let mut shell = BrepShell::new();

    // Face 1: XY plane (horizontal at z=0), colored red
    let t1 = RigidTransform::identity();
    shell.add_face(make_face(&t1, 2.0, [0.85, 0.2, 0.2]));

    // Face 2: tilted 45° around X axis, colored green
    let t2 = RigidTransform::new(
        Quaternion::exp(&[
            Dual::constant(PI / 4.0),
            Dual::constant(0.0),
            Dual::constant(0.0),
        ]),
        Translation::new(
            Dual::constant(0.0),
            Dual::constant(0.0),
            Dual::constant(0.0),
        ),
    );
    shell.add_face(make_face(&t2, 2.0, [0.2, 0.85, 0.2]));

    // Face 3: YZ plane (vertical, rotated 90° around Y), colored blue
    let t3 = RigidTransform::new(
        Quaternion::exp(&[
            Dual::constant(0.0),
            Dual::constant(PI / 2.0),
            Dual::constant(0.0),
        ]),
        Translation::new(
            Dual::constant(0.0),
            Dual::constant(0.0),
            Dual::constant(0.0),
        ),
    );
    shell.add_face(make_face(&t3, 2.0, [0.2, 0.2, 0.85]));

    shell.intersect_all();
    let mut verts = shell.tessellate();

    // Swept L-shaped profile
    let l_shape = Curve2D {
        points: vec![
            [0.0, 0.0],
            [1.0, 0.0],
            [1.0, 0.3],
            [0.3, 0.3],
            [0.3, 1.0],
            [0.0, 1.0],
        ],
    };

    // Profile plane offset to the side so it doesn't overlap with the intersecting planes
    let profile_t = RigidTransform::new(
        Quaternion::exp(&[
            Dual::constant(PI / 4.0),
            Dual::constant(0.0),
            Dual::constant(0.0),
        ]),
        Translation::new(
            Dual::constant(3.0),
            Dual::constant(0.0),
            Dual::constant(0.0),
        ),
    );

    // Sweep along Y axis (rotate 90° around Z)
    let sweep_t = RigidTransform::from_rotation(Quaternion::exp(&[
        Dual::constant(0.0),
        Dual::constant(0.0),
        Dual::constant(PI / 2.0),
    ]));

    let sweep_verts = sweep(&profile_t, &l_shape, &sweep_t, 3.0, [0.9, 0.6, 0.2]);
    verts.extend_from_slice(&sweep_verts);

    verts
}

fn main() {
    env_logger::init();

    let event_loop = EventLoop::new().unwrap();
    let window = Arc::new(
        WindowBuilder::new()
            .with_title("BRep Viewer")
            .with_inner_size(winit::dpi::PhysicalSize::new(1024u32, 768u32))
            .build(&event_loop)
            .unwrap(),
    );

    let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
        backends: wgpu::Backends::all(),
        ..Default::default()
    });

    let surface = instance.create_surface(window.clone()).unwrap();

    let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
        power_preference: wgpu::PowerPreference::default(),
        compatible_surface: Some(&surface),
        force_fallback_adapter: false,
    }))
    .expect("Failed to find adapter");

    let (device, queue) = pollster::block_on(adapter.request_device(
        &wgpu::DeviceDescriptor {
            label: Some("brep_device"),
            required_features: wgpu::Features::empty(),
            required_limits: wgpu::Limits::default(),
        },
        None,
    ))
    .expect("Failed to create device");

    let size = window.inner_size();
    let surface_caps = surface.get_capabilities(&adapter);
    let surface_format = surface_caps
        .formats
        .iter()
        .find(|f| f.is_srgb())
        .copied()
        .unwrap_or(surface_caps.formats[0]);

    let mut config = wgpu::SurfaceConfiguration {
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
        format: surface_format,
        width: size.width,
        height: size.height,
        present_mode: wgpu::PresentMode::Fifo,
        alpha_mode: surface_caps.alpha_modes[0],
        view_formats: vec![],
        desired_maximum_frame_latency: 2,
    };
    surface.configure(&device, &config);

    // Build geometry
    let vertices = build_demo_scene();
    let vertex_count = vertices.len() as u32;
    let vertex_data: Vec<f32> = vertices.iter().flat_map(|v| v.iter().copied()).collect();

    let vertex_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("Vertex Buffer"),
        contents: bytemuck::cast_slice(&vertex_data),
        usage: wgpu::BufferUsages::VERTEX,
    });

    // Uniform buffer
    let mut camera = Camera::new();
    let aspect = config.width as f32 / config.height as f32;
    let eye = camera.eye();
    let uniforms = Uniforms {
        view_proj: camera.view_proj(aspect),
        light_dir: [0.5, 0.8, 0.6, 0.0],
        camera_pos: [eye[0], eye[1], eye[2], 1.0],
    };

    let uniform_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("Uniform Buffer"),
        contents: bytemuck::cast_slice(&[uniforms]),
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
    });

    let bind_group_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("bind_group_layout"),
        entries: &[wgpu::BindGroupLayoutEntry {
            binding: 0,
            visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Uniform,
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        }],
    });

    let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("bind_group"),
        layout: &bind_group_layout,
        entries: &[wgpu::BindGroupEntry {
            binding: 0,
            resource: uniform_buffer.as_entire_binding(),
        }],
    });

    let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("pipeline_layout"),
        bind_group_layouts: &[&bind_group_layout],
        push_constant_ranges: &[],
    });

    let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("shader"),
        source: wgpu::ShaderSource::Wgsl(SHADER_SRC.into()),
    });

    let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("render_pipeline"),
        layout: Some(&pipeline_layout),
        vertex: wgpu::VertexState {
            module: &shader,
            entry_point: "vs_main",
            buffers: &[wgpu::VertexBufferLayout {
                array_stride: VERTEX_SIZE as wgpu::BufferAddress,
                step_mode: wgpu::VertexStepMode::Vertex,
                attributes: &[
                    // position
                    wgpu::VertexAttribute {
                        offset: 0,
                        shader_location: 0,
                        format: wgpu::VertexFormat::Float32x3,
                    },
                    // normal
                    wgpu::VertexAttribute {
                        offset: 12,
                        shader_location: 1,
                        format: wgpu::VertexFormat::Float32x3,
                    },
                    // color
                    wgpu::VertexAttribute {
                        offset: 24,
                        shader_location: 2,
                        format: wgpu::VertexFormat::Float32x3,
                    },
                ],
            }],
        },
        fragment: Some(wgpu::FragmentState {
            module: &shader,
            entry_point: "fs_main",
            targets: &[Some(wgpu::ColorTargetState {
                format: surface_format,
                blend: Some(wgpu::BlendState::REPLACE),
                write_mask: wgpu::ColorWrites::ALL,
            })],
        }),
        primitive: wgpu::PrimitiveState {
            topology: wgpu::PrimitiveTopology::TriangleList,
            strip_index_format: None,
            front_face: wgpu::FrontFace::Ccw,
            cull_mode: None, // No culling — show both sides
            polygon_mode: wgpu::PolygonMode::Fill,
            unclipped_depth: false,
            conservative: false,
        },
        depth_stencil: Some(wgpu::DepthStencilState {
            format: wgpu::TextureFormat::Depth32Float,
            depth_write_enabled: true,
            depth_compare: wgpu::CompareFunction::Less,
            stencil: wgpu::StencilState::default(),
            bias: wgpu::DepthBiasState::default(),
        }),
        multisample: wgpu::MultisampleState::default(),
        multiview: None,
    });

    // Depth texture
    let mut depth_texture = createdepth_texture(&device, config.width, config.height);
    let mut depth_view = depth_texture.create_view(&wgpu::TextureViewDescriptor::default());

    let mut mouse_pressed = false;
    let mut last_mouse_pos: Option<(f64, f64)> = None;

    event_loop
        .run(move |event, elwt| {
            match event {
                Event::WindowEvent { event, .. } => match event {
                    WindowEvent::CloseRequested => {
                        elwt.exit();
                    }
                    WindowEvent::Resized(new_size) => {
                        if new_size.width > 0 && new_size.height > 0 {
                            config.width = new_size.width;
                            config.height = new_size.height;
                            surface.configure(&device, &config);
                            depth_texture =
                                createdepth_texture(&device, config.width, config.height);
                            depth_view = depth_texture
                                .create_view(&wgpu::TextureViewDescriptor::default());
                        }
                    }
                    WindowEvent::MouseInput { state, button, .. } => {
                        if button == MouseButton::Left {
                            mouse_pressed = state == ElementState::Pressed;
                            if !mouse_pressed {
                                last_mouse_pos = None;
                            }
                        }
                    }
                    WindowEvent::CursorMoved { position, .. } => {
                        if mouse_pressed {
                            if let Some((lx, ly)) = last_mouse_pos {
                                let dx = (position.x - lx) as f32;
                                let dy = (position.y - ly) as f32;
                                camera.yaw += dx * 0.005;
                                camera.pitch += dy * 0.005;
                                camera.pitch = camera.pitch.clamp(
                                    -std::f32::consts::FRAC_PI_2 + 0.01,
                                    std::f32::consts::FRAC_PI_2 - 0.01,
                                );
                                window.request_redraw();
                            }
                            last_mouse_pos = Some((position.x, position.y));
                        }
                    }
                    WindowEvent::MouseWheel { delta, .. } => {
                        let scroll = match delta {
                            winit::event::MouseScrollDelta::LineDelta(_, y) => y,
                            winit::event::MouseScrollDelta::PixelDelta(p) => p.y as f32 * 0.01,
                        };
                        camera.distance = (camera.distance - scroll * 0.5).clamp(0.5, 50.0);
                        window.request_redraw();
                    }
                    WindowEvent::RedrawRequested => {
                        let output = match surface.get_current_texture() {
                            Ok(t) => t,
                            Err(wgpu::SurfaceError::Lost) => {
                                surface.configure(&device, &config);
                                return;
                            }
                            Err(wgpu::SurfaceError::OutOfMemory) => {
                                elwt.exit();
                                return;
                            }
                            Err(_) => return,
                        };

                        let view = output
                            .texture
                            .create_view(&wgpu::TextureViewDescriptor::default());

                        // Update uniforms
                        let aspect = config.width as f32 / config.height as f32;
                        let eye = camera.eye();
                        let uniforms = Uniforms {
                            view_proj: camera.view_proj(aspect),
                            light_dir: [0.5, 0.8, 0.6, 0.0],
                            camera_pos: [eye[0], eye[1], eye[2], 1.0],
                        };
                        queue.write_buffer(
                            &uniform_buffer,
                            0,
                            bytemuck::cast_slice(&[uniforms]),
                        );

                        let mut encoder =
                            device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
                                label: Some("render_encoder"),
                            });

                        {
                            let mut pass =
                                encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                                    label: Some("render_pass"),
                                    color_attachments: &[Some(
                                        wgpu::RenderPassColorAttachment {
                                            view: &view,
                                            resolve_target: None,
                                            ops: wgpu::Operations {
                                                load: wgpu::LoadOp::Clear(wgpu::Color {
                                                    r: 0.1,
                                                    g: 0.1,
                                                    b: 0.12,
                                                    a: 1.0,
                                                }),
                                                store: wgpu::StoreOp::Store,
                                            },
                                        },
                                    )],
                                    depth_stencil_attachment: Some(
                                        wgpu::RenderPassDepthStencilAttachment {
                                            view: &depth_view,
                                            depth_ops: Some(wgpu::Operations {
                                                load: wgpu::LoadOp::Clear(1.0),
                                                store: wgpu::StoreOp::Store,
                                            }),
                                            stencil_ops: None,
                                        },
                                    ),
                                    timestamp_writes: None,
                                    occlusion_query_set: None,
                                });

                            pass.set_pipeline(&pipeline);
                            pass.set_bind_group(0, &bind_group, &[]);
                            pass.set_vertex_buffer(0, vertex_buffer.slice(..));
                            pass.draw(0..vertex_count, 0..1);
                        }

                        queue.submit(std::iter::once(encoder.finish()));
                        output.present();
                    }
                    _ => {}
                },
                Event::AboutToWait => {
                    // Only redraw when needed (on input events)
                }
                _ => {}
            }
        })
        .unwrap();
}

fn createdepth_texture(device: &wgpu::Device, width: u32, height: u32) -> wgpu::Texture {
    device.create_texture(&wgpu::TextureDescriptor {
        label: Some("depth_texture"),
        size: wgpu::Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Depth32Float,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
        view_formats: &[],
    })
}
