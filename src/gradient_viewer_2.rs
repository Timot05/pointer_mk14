use bevy::input::mouse::{MouseMotion, MouseWheel};
use bevy::prelude::*;
use bevy::prelude::MessageReader;
use bevy::window::{WindowPlugin, WindowResolution};
use pointer_mk14::gradient_solver_2::{
    Model, StackItem, SolverState, OperationId, OperationChainId, NodeId,
};
use pointer_mk14::rigid_transform::RigidTransform;
use pointer_mk14::dual::Dual;
use pointer_mk14::translation::Translation as DualTranslation;
use pointer_mk14::quaternion::Quaternion;

#[derive(Debug)]
enum Operation {
    OneDofRotOp(f64, f64, f64, Option<f64>), // x, y, z, value
    TwoDofRotOp(Option<(f64, f64)>), // value
    ThreeDofRotOp(Option<(f64, f64, f64)>), // value
    OneDofTransOp(f64, f64, f64, Option<f64>), // x, y, z, value
    TwoDofTransOp(Option<(f64, f64)>), // value
    ThreeDofTransOp(Option<(f64, f64, f64)>), // value
    Collapse(Option<OperationChainId>, Option<OperationChainId>),
    Tie(Option<OperationId>, Option<NodeId>),
    Compose(Option<OperationChainId>, Option<OperationId>),
}

struct Program {
    operations: Vec<Operation>,
}

impl Program {
    /// Evaluate the program by executing all operations and building up a model
    fn evaluate(&self) -> Model {
        let mut model = Model::new();
        let mut stack: Vec<StackItem> = vec![StackItem::Node(0)]; // Start with origin node

        for (idx, op) in self.operations.iter().enumerate() {
            println!("Operation {}: {:?}, stack size: {}", idx, op, stack.len());
            match op {
                Operation::OneDofRotOp(x, y, z, value) => {
                    let op_idx = model.one_dof_rot(*x, *y, *z, *value);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::TwoDofRotOp(value) => {
                    let op_idx = model.two_dof_rot(*value);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::ThreeDofRotOp(value) => {
                    let op_idx = model.three_dof_rot(*value);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::OneDofTransOp(x, y, z, value) => {
                    let op_idx = model.one_dof_trans(*x, *y, *z, *value);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::TwoDofTransOp(value) => {
                    let op_idx = model.two_dof_trans(*value);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::ThreeDofTransOp(value) => {
                    let op_idx = model.three_dof_trans(*value);
                    stack.push(StackItem::SolveOp(op_idx));
                }
                Operation::Tie(op_id_opt, node_id_opt) => {
                    let op_id = op_id_opt.unwrap_or_else(|| match stack.pop().unwrap() {
                        StackItem::SolveOp(idx) => OperationId::from(idx),
                        item => panic!("Tie: expected SolveOp, got {:?}", item),
                    });
                    let node_id = node_id_opt.unwrap_or_else(|| match stack.pop().unwrap() {
                        StackItem::Node(idx) => NodeId::from(idx),
                        item => panic!("Tie: expected Node, got {:?}", item),
                    });
                    stack.push(StackItem::OperationChain(model.tie_operation_to_node(op_id, node_id).index()));
                }
                Operation::Compose(chain_id_opt, op_id_opt) => {
                    let chain_id = chain_id_opt.unwrap_or_else(|| match stack.pop().unwrap() {
                        StackItem::OperationChain(idx) => OperationChainId::from(idx),
                        item => panic!("Compose: expected OperationChain, got {:?}", item),
                    });
                    let op_id = op_id_opt.unwrap_or_else(|| match stack.pop().unwrap() {
                        StackItem::SolveOp(idx) => OperationId::from(idx),
                        item => panic!("Compose: expected SolveOp, got {:?}", item),
                    });
                    stack.push(StackItem::OperationChain(model.compose(chain_id, op_id).index()));
                }
                Operation::Collapse(chain1_id_opt, chain2_id_opt) => {
                    let result = if let (Some(c1), Some(c2)) = (chain1_id_opt, chain2_id_opt) {
                        StackItem::Node(model.collapse_chains(*c1, *c2).index())
                    } else {
                        let item2 = stack.pop().unwrap();
                        let item1 = stack.pop().unwrap();
                        model.collapse(item1, item2)
                    };
                    stack.push(result);
                }
            }
        }

        model
    }

    /// Solve the model by evaluating the program and running the solver
    fn solve(&self) -> Result<SolverState, String> {
        let mut model = self.evaluate();
        model.solve()
    }
}

#[derive(Resource)]
struct SceneState {
    program: Program,
    node_positions: Vec<RigidTransform>,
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
            Operation::Tie(None, Some(origin_node_id)),

            Operation::Collapse(None, None),
        ],
    };
    
    println!("Program has {} operations", program.operations.len());
    
    // Evaluate and solve the program
    let model = program.evaluate();
    let solver_result = program.solve();
    
    // Extract node positions from solver result
    let mut node_positions = Vec::new();
    if let Ok(solver_state) = solver_result {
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
                node_positions.push(transform);
            } else {
                node_positions.push(RigidTransform::identity());
            }
        }
        
        println!("  Solver converged! Final loss: {}", solver_state.final_loss);
    } else {
        // If solve failed, use identity transforms
        let num_nodes = model.num_nodes();
        node_positions = vec![RigidTransform::identity(); num_nodes];
        println!("  Solver failed");
    }
    
    // Start Bevy app
    App::new()
        .insert_resource(SceneState {
            program,
            node_positions,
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
        ))
        .add_systems(Startup, setup_scene)
        .add_systems(Update, (orbit_camera_controls, draw_node_axes))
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