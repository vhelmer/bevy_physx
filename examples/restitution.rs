//! Restitution from 0 to 1.

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, Paint, palette};

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin::default(),
            ExamplePlugin {
                description: "Restitution 0, 0.25, 0.5, 0.75 and 1 from left to right. The \
                              balls use CombineMode::Max, so the ground's 0 does not count.",
                camera: OrbitCamera::looking_at(Vec3::new(0.0, 2.5, 0.0), 14.0),
            },
        ))
        .add_systems(Startup, setup)
        .run();
}

fn setup(mut commands: Commands) {
    commands.spawn((Collider::half_space(Dir3::Y), Paint(GROUND)));

    for i in 0..5 {
        let restitution = i as f32 * 0.25;
        commands.spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.4),
            PhysicsMaterial {
                restitution,
                restitution_combine: CombineMode::Max,
                ..default()
            },
            Transform::from_xyz((i as f32 - 2.0) * 1.5, 5.0, 0.0),
            Paint(palette(i)),
        ));
    }
}
