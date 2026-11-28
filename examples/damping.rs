//! Linear and angular damping, without gravity.

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, OrbitCamera, Paint, palette};

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin::default(),
            ExamplePlugin {
                description: "Every box starts with the same velocity and spin; damping grows \
                              from 0 (back) to 2 (front). Press R to restart.",
                camera: OrbitCamera::looking_at(Vec3::new(6.0, 0.0, 0.0), 22.0),
            },
        ))
        .insert_resource(Gravity(Vec3::ZERO))
        .add_systems(Startup, spawn)
        .add_systems(Update, restart)
        .run();
}

#[derive(Component)]
struct Damped;

fn spawn(mut commands: Commands) {
    for i in 0..5 {
        let damping = i as f32 * 0.5;
        commands.spawn((
            RigidBody::Dynamic,
            Collider::cuboid(1.0, 1.0, 1.0),
            LinearDamping(damping),
            AngularDamping(damping),
            LinearVelocity(Vec3::X * 4.0),
            AngularVelocity(Vec3::new(0.0, 3.0, 2.0)),
            Transform::from_xyz(0.0, 0.0, (i as f32 - 2.0) * 2.0),
            Paint(palette(i)),
            Damped,
        ));
    }
}

fn restart(
    mut commands: Commands,
    keys: Res<ButtonInput<KeyCode>>,
    damped: Query<Entity, With<Damped>>,
) {
    if keys.just_pressed(KeyCode::KeyR) {
        for entity in &damped {
            commands.entity(entity).despawn();
        }
        spawn(commands);
    }
}
