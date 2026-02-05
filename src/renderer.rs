use std::{sync::Arc, time::Instant};

use bytemuck::{Pod, Zeroable};
use crate::elements::Line;
use winit::{
    dpi::PhysicalSize,
    event::{Event, WindowEvent},
    event_loop::EventLoop,
    window::WindowBuilder,
};

#[repr(C)]
#[derive(Copy, Clone, Pod, Zeroable)]
struct Uniforms {
    // xy=res, z=time, w=thickness (world units)
    res_time_thick: [f32; 4],
    // xyz=cam pos, w=s_min
    cam_smin: [f32; 4],
    // x=s_max, y=fovScale, z=line_count, w=unused
    rayparams: [f32; 4],
}

const MAX_LINES: usize = 4096;

const WGSL: &str = r#"
struct Uniforms {
  res_time_thick : vec4<f32>,
  cam_smin       : vec4<f32>,
  rayparams      : vec4<f32>,
};

struct Line {
  origin_dmin : vec4<f32>,
  dir_dmax    : vec4<f32>,
  color       : vec4<f32>,
};

@group(0) @binding(0) var<uniform> U : Uniforms;
@group(0) @binding(1) var<storage, read> Lines : array<Line>;

struct VsOut { @builtin(position) pos: vec4<f32> };

@vertex
fn vs(@builtin(vertex_index) i: u32) -> VsOut {
  var p = array<vec2<f32>,3>( vec2(-1.0,-1.0), vec2(3.0,-1.0), vec2(-1.0,3.0) );
  var o: VsOut;
  o.pos = vec4<f32>(p[i], 0.0, 1.0);
  return o;
}

fn ray_line_dist(
  ro: vec3<f32>, rd: vec3<f32>, smin: f32, smax: f32,
  lo: vec3<f32>, ld: vec3<f32>, dmin: f32, dmax: f32
) -> f32 {
  let w0 = ro - lo;
  let A = dot(rd, rd);
  let B = dot(rd, ld);
  let C = dot(ld, ld);
  let D = dot(rd, w0);
  let E = dot(ld, w0);
  let denom = A*C - B*B;

  var s = 0.5 * (smin + smax);
  var d = 0.5 * (dmin + dmax);

  if abs(denom) > 1e-8 {
    s = (B*E - C*D) / denom;
    d = (A*E - B*D) / denom;
  }

  s = clamp(s, smin, smax);
  d = clamp(d, dmin, dmax);

  d = clamp((E + B*s) / max(C, 1e-8), dmin, dmax);
  s = clamp((B*d - D) / max(A, 1e-8), smin, smax);

  let p = ro + rd*s;
  let q = lo + ld*d;
  return length(p - q);
}

@fragment
fn fs(in: VsOut) -> @location(0) vec4<f32> {
  let res   = U.res_time_thick.xy;
  let thick = U.res_time_thick.w;

  let ro    = U.cam_smin.xyz;
  let smin  = U.cam_smin.w;
  let smax  = U.rayparams.x;
  let fov   = U.rayparams.y;
  let n     = u32(U.rayparams.z);

  let frag = in.pos.xy;
  let uv = (frag - 0.5*res) / res.y;

  // Fixed camera looking down +Y
  let forward = vec3<f32>(0.0, 1.0, 0.0);
  let right   = vec3<f32>(1.0, 0.0, 0.0);
  let up      = vec3<f32>(0.0, 0.0, 1.0);

  let rd = normalize(forward + right*(uv.x*fov) + up*(uv.y*fov));

  var col = vec4<f32>(0.0, 0.0, 0.0, 1.0);
  for (var i: u32 = 0u; i < n; i = i + 1u) {
    let L = Lines[i];
    let lo   = L.origin_dmin.xyz;
    let dmin = L.origin_dmin.w;
    let ld   = normalize(L.dir_dmax.xyz);
    let dmax = L.dir_dmax.w;

    let dist = ray_line_dist(ro, rd, smin, smax, lo, ld, dmin, dmax);
    if dist <= thick { col = L.color; break; }
  }

  return col;
}
"#;

pub fn render(lines: Vec<Line>) {
    run_in_thread(lines, false);
}

pub fn render_once(lines: Vec<Line>) {
    run_in_thread(lines, true);
}

fn run_in_thread(lines: Vec<Line>, single_frame: bool) {
    std::thread::spawn(move || {
        pollster::block_on(run(lines, single_frame));
    })
    .join()
    .expect("renderer thread panicked");
}

async fn run(mut lines: Vec<Line>, single_frame: bool) {
    if lines.len() > MAX_LINES {
        eprintln!(
            "Line count {} exceeds MAX_LINES ({}); truncating.",
            lines.len(),
            MAX_LINES
        );
        lines.truncate(MAX_LINES);
    }

    let line_count = lines.len();

    let el = EventLoop::new().unwrap();

    let window = Arc::new(
        WindowBuilder::new()
            .with_title("wgpu: kinematic viewer")
            .with_inner_size(PhysicalSize::new(1280, 720))
            .build(&el)
            .unwrap(),
    );

    let instance = wgpu::Instance::default();
    let surface = instance.create_surface(window.clone()).unwrap();

    let adapter = instance
        .request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            compatible_surface: Some(&surface),
            force_fallback_adapter: false,
        })
        .await
        .unwrap();

    let (device, queue) = adapter
        .request_device(&wgpu::DeviceDescriptor::default(), None)
        .await
        .unwrap();

    let caps = surface.get_capabilities(&adapter);
    let mut config = {
        let size = window.inner_size();
        wgpu::SurfaceConfiguration {
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            format: caps.formats[0],
            width: size.width.max(1),
            height: size.height.max(1),
            present_mode: caps.present_modes[0],
            alpha_mode: caps.alpha_modes[0],
            view_formats: vec![],
            desired_maximum_frame_latency: 2,
        }
    };
    surface.configure(&device, &config);

    let line_buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("lines"),
        size: (MAX_LINES * std::mem::size_of::<Line>()) as u64,
        usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });

    let uni_buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("uniforms"),
        size: std::mem::size_of::<Uniforms>() as u64,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });

    let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("layout"),
        entries: &[
            wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 1,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Storage { read_only: true },
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
        ],
    });

    let bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("bind"),
        layout: &layout,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: uni_buf.as_entire_binding(),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: line_buf.as_entire_binding(),
            },
        ],
    });

    let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("shader"),
        source: wgpu::ShaderSource::Wgsl(WGSL.into()),
    });

    let pipe_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("pipe_layout"),
        bind_group_layouts: &[&layout],
        push_constant_ranges: &[],
    });

    let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("pipeline"),
        layout: Some(&pipe_layout),
        vertex: wgpu::VertexState {
            module: &shader,
            entry_point: "vs",
            buffers: &[],
        },
        fragment: Some(wgpu::FragmentState {
            module: &shader,
            entry_point: "fs",
            targets: &[Some(wgpu::ColorTargetState {
                format: config.format,
                blend: None,
                write_mask: wgpu::ColorWrites::ALL,
            })],
        }),
        primitive: wgpu::PrimitiveState::default(),
        depth_stencil: None,
        multisample: wgpu::MultisampleState::default(),
        multiview: None,
    });

    queue.write_buffer(&line_buf, 0, bytemuck::cast_slice(&lines));

    let start = Instant::now();
    let mut frame_count: u32 = 0;
    let mut last_fps_time = Instant::now();

    let mut rendered = false;
    el.run(move |event, target| {
        match event {
            Event::WindowEvent { event, .. } => match event {
                WindowEvent::CloseRequested => target.exit(),
                WindowEvent::Resized(sz) => {
                    if sz.width > 0 && sz.height > 0 {
                        config.width = sz.width;
                        config.height = sz.height;
                        surface.configure(&device, &config);
                    }
                }
                WindowEvent::RedrawRequested => {
                    if single_frame && rendered {
                        return;
                    }

                    let frame = match surface.get_current_texture() {
                        Ok(f) => f,
                        Err(_) => {
                            surface.configure(&device, &config);
                            return;
                        }
                    };

                    let time = start.elapsed().as_secs_f32();

                    let uni = Uniforms {
                        res_time_thick: [config.width as f32, config.height as f32, time, 0.008],
                        cam_smin: [0.0, -2.0, -0.5, 0.0],
                        rayparams: [100.0, 0.9, line_count as f32, 0.0],
                    };
                    queue.write_buffer(&uni_buf, 0, bytemuck::bytes_of(&uni));

                    let view = frame.texture.create_view(&wgpu::TextureViewDescriptor::default());
                    let mut enc = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
                        label: None,
                    });
                    {
                        let mut rpass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                            label: None,
                            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                                view: &view,
                                resolve_target: None,
                                ops: wgpu::Operations {
                                    load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                                    store: wgpu::StoreOp::Store,
                                },
                            })],
                            depth_stencil_attachment: None,
                            occlusion_query_set: None,
                            timestamp_writes: None,
                        });
                        rpass.set_pipeline(&pipeline);
                        rpass.set_bind_group(0, &bind, &[]);
                        rpass.draw(0..3, 0..1);
                    }
                    queue.submit(Some(enc.finish()));
                    frame.present();

                    frame_count += 1;
                    let elapsed = last_fps_time.elapsed().as_secs_f64();
                    if elapsed >= 0.5 {
                        let fps = frame_count as f64 / elapsed;
                        window.set_title(&format!(
                            "wgpu: {} lines | {:.0} fps",
                            line_count,
                            fps
                        ));
                        frame_count = 0;
                        last_fps_time = Instant::now();
                    }

                    if single_frame {
                        rendered = true;
                    }
                }
                _ => {}
            },
            Event::AboutToWait => {
                if single_frame {
                    if !rendered {
                        window.request_redraw();
                    }
                } else {
                    window.request_redraw();
                }
            }
            _ => {}
        }
    })
    .unwrap();
}
