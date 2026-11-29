//! Compare one-way contact response, ordinary response, and pair exclusion.

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, Paint, palette};

const LANES: [f32; 3] = [-2.6, 0.0, 2.6];

#[derive(Resource)]
struct ExcludingPlatform(Entity);

#[derive(Component)]
struct DemoBall;

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin::default(),
            ExamplePlugin {
                description: "One-way, solid and pair-excluded platforms from left to right. Press R to launch again.",
                camera: OrbitCamera::looking_at(Vec3::new(0.0, 0.5, 0.0), 11.5),
            },
        ))
        .add_systems(Startup, setup)
        .add_systems(Update, relaunch)
        .run();
}

fn setup(mut commands: Commands) {
    commands.spawn((
        Collider::cuboid(10.0, 0.2, 6.0),
        Transform::from_xyz(0.0, -2.2, 0.0),
        Paint(GROUND),
    ));
    let platforms = LANES.map(|x| {
        commands
            .spawn((
                Collider::cuboid(1.9, 0.2, 1.9),
                Transform::from_xyz(x, 1.0, 0.0),
                Paint(Color::srgba(0.55, 0.70, 0.85, 0.55)),
            ))
            .id()
    });
    commands.entity(platforms[0]).insert(ContactModification {
        one_way: Some(OneWayContact::default()),
        ..default()
    });
    commands.insert_resource(ExcludingPlatform(platforms[2]));
    launch(&mut commands, platforms[2]);
}

fn relaunch(
    mut commands: Commands,
    keys: Res<ButtonInput<KeyCode>>,
    platform: Res<ExcludingPlatform>,
    balls: Query<Entity, With<DemoBall>>,
) {
    if keys.just_pressed(KeyCode::KeyR) {
        for ball in &balls {
            commands.entity(ball).despawn();
        }
        launch(&mut commands, platform.0);
    }
}

fn launch(commands: &mut Commands, excluding_platform: Entity) {
    for (index, x) in LANES.into_iter().enumerate() {
        let ball = commands
            .spawn((
                DemoBall,
                RigidBody::Dynamic,
                Collider::sphere(0.28),
                Transform::from_xyz(x, -0.25, 0.0),
                LinearVelocity(Vec3::Y * 8.0),
                Ccd,
                Paint(palette(index)),
            ))
            .id();
        if index == 2 {
            commands
                .entity(excluding_platform)
                .insert(CollisionExclusions(vec![ball]));
        }
    }
}
