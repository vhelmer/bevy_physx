//! The smallest scene: static ground and a bouncing ball.

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, Paint, palette};

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin::default(),
            ExamplePlugin {
                description: "A ball with restitution 0.7 bounces on static ground.",
                camera: OrbitCamera::looking_at(Vec3::new(0.0, 1.0, 0.0), 10.0),
            },
        ))
        .add_systems(Startup, setup)
        .run();
}

fn setup(mut commands: Commands) {
    // A collider without a rigid body is static.
    commands.spawn((Collider::half_space(Dir3::Y), Paint(GROUND)));

    commands.spawn((
        RigidBody::Dynamic,
        Collider::sphere(0.5),
        PhysicsMaterial::new(0.5, 0.7),
        Transform::from_xyz(0.0, 4.0, 0.0),
        Paint(palette(0)),
    ));
}
