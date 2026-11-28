//! Mass overrides and density: the same impulse moves light bodies farther.

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, Paint, palette};

const IMPULSE: f32 = 6.0;

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin::default(),
            ExamplePlugin {
                description: "Every unit box gets the same impulse. Back to front: Mass(0.5), \
                              Mass(1), Mass(2), Mass(4),\nand ColliderDensity(4), which also \
                              weighs 4. Enter: push again. R: reset.",
                camera: OrbitCamera {
                    yaw: -0.9,
                    ..OrbitCamera::looking_at(Vec3::new(4.0, 0.0, 0.0), 20.0)
                },
            },
        ))
        .add_systems(Startup, (ground, spawn))
        .add_systems(Update, (push, reset))
        .run();
}

#[derive(Component)]
struct Pushed;

fn ground(mut commands: Commands) {
    commands.spawn((Collider::half_space(Dir3::Y), Paint(GROUND)));
}

fn spawn(mut commands: Commands) {
    for i in 0..5 {
        let mut body = commands.spawn((
            RigidBody::Dynamic,
            Collider::cuboid(1.0, 1.0, 1.0),
            Transform::from_xyz(-4.0, 0.5, (i as f32 - 2.0) * 2.0),
            Paint(palette(i)),
            Pushed,
        ));
        match i {
            4 => body.insert(ColliderDensity(4.0)),
            _ => body.insert(Mass(0.5 * 2f32.powi(i as i32))),
        };
        // Applied in the first physics step, right after the body is created.
        body.apply_impulse(Vec3::X * IMPULSE);
    }
}

fn push(
    mut commands: Commands,
    keys: Res<ButtonInput<KeyCode>>,
    boxes: Query<Entity, With<Pushed>>,
) {
    if keys.just_pressed(KeyCode::Enter) {
        for entity in &boxes {
            commands.entity(entity).apply_impulse(Vec3::X * IMPULSE);
        }
    }
}

fn reset(
    mut commands: Commands,
    keys: Res<ButtonInput<KeyCode>>,
    boxes: Query<Entity, With<Pushed>>,
) {
    if keys.just_pressed(KeyCode::KeyR) {
        for entity in &boxes {
            commands.entity(entity).despawn();
        }
        spawn(commands);
    }
}
