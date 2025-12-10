use bevy::prelude::*;
use bevy::ui::prelude::*;

fn main() {
    App::new()
        .add_plugins(DefaultPlugins)
        .init_state::<CadState>() // ✅ Initialize state
        .add_plugins(HelloPlugin)
        .add_systems(Startup, setup_ui)
        .add_systems(Update, (
            toggle_state_with_key,
            update_state_text,
        ))
        .run();
}

/* ----------------- STATE ------------------ */

#[derive(States, Debug, Clone, Eq, PartialEq, Hash, Default)]
enum CadState {
    #[default]
    Idle,
    Editing,
}

/* ----------------- COMPONENTS ------------------ */

#[derive(Component)]
struct Person;

#[derive(Component)]
struct Name(String);

#[derive(Component)]
struct StateText;

/* ----------------- RESOURCES ------------------ */

#[derive(Resource)]
struct GreetTimer(Timer);

/* ----------------- SYSTEMS ------------------ */

fn setup_ui(mut commands: Commands) {
    // 2D Camera for text
    commands.spawn(Camera2d::default());
    
    commands.spawn((
        Text2d::new("State: Idle"),
        Transform::from_xyz(0.0, 0.0, 0.0),
        StateText,
    ));
}

fn toggle_state_with_key(
    keys: Res<ButtonInput<KeyCode>>,
    state: Res<State<CadState>>,
    mut next_state: ResMut<NextState<CadState>>,
) {
    if keys.just_pressed(KeyCode::Space) {
        match state.get() {
            CadState::Idle => next_state.set(CadState::Editing),
            CadState::Editing => next_state.set(CadState::Idle),
        }
    }
}

fn update_state_text(
    state: Res<State<CadState>>,
    mut query: Query<&mut Text2d, With<StateText>>,
) {
    if state.is_changed() {
        if let Ok(mut text) = query.single_mut() {
            text.0 = format!("State: {:?}", state.get());
        }
    }
}

fn add_people(mut commands: Commands) {
    commands.spawn((Person, Name("Elaina Proctor".to_string())));
    commands.spawn((Person, Name("Renzo Hume".to_string())));
    commands.spawn((Person, Name("Zayna Nieves".to_string())));
}

fn greet_people(
    time: Res<Time>,
    mut timer: ResMut<GreetTimer>,
    query: Query<&Name, With<Person>>,
) {
    if timer.0.tick(time.delta()).just_finished() {
        for name in &query {
            println!("hello {}!", name.0);
        }
    }
}

// ✅ Only runs while in Editing state
fn update_people(mut query: Query<&mut Name, With<Person>>) {
    for mut name in &mut query {
        if name.0 == "Elaina Proctor" {
            name.0 = "Elaina Hume".to_string();
            break;
        }
    }
}

/* ----------------- PLUGIN ------------------ */

pub struct HelloPlugin;

impl Plugin for HelloPlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(GreetTimer(Timer::from_seconds(
            2.0,
            TimerMode::Repeating,
        )));

        app.add_systems(Startup, add_people);

        // ✅ Always runs
        app.add_systems(Update, greet_people);

        // ✅ Only runs in Editing state
        app.add_systems(
            Update,
            update_people.run_if(in_state(CadState::Editing)),
        );
    }
}
