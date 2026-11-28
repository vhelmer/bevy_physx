//! Kinematic bodies: one moved by its velocity, one by writing `Transform`.

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, Paint, palette};

const TABLE: f32 = 12.0;

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin::default(),
            ExamplePlugin {
                description: "The bar turns by its AngularVelocity; the paddle follows a \
                              Transform written every frame.",
                camera: OrbitCamera::looking_at(Vec3::ZERO, 24.0),
            },
        ))
        .add_systems(Startup, setup)
        .add_systems(Update, move_paddle)
        .run();
}

#[derive(Component)]
struct Paddle;

fn setup(mut commands: Commands) {
    commands.spawn((Collider::half_space(Dir3::Y), Paint(GROUND)));
    // Walls around the table.
    for (x, z, length_x, length_z) in [
        (TABLE / 2.0, 0.0, 0.5, TABLE),
        (-TABLE / 2.0, 0.0, 0.5, TABLE),
        (0.0, TABLE / 2.0, TABLE, 0.5),
        (0.0, -TABLE / 2.0, TABLE, 0.5),
    ] {
        commands.spawn((
            Collider::cuboid(length_x, 1.0, length_z),
            Transform::from_xyz(x, 0.5, z),
            Paint(GROUND),
        ));
    }

    // A rotating bar, driven by its velocity.
    commands.spawn((
        RigidBody::Kinematic,
        Collider::cuboid(TABLE * 0.8, 0.4, 0.4),
        AngularVelocity(Vec3::Y * 1.0),
        Transform::from_xyz(0.0, 0.2, 0.0),
        Paint(palette(1)),
    ));

    // A paddle that systems move by writing Transform.
    commands.spawn((
        RigidBody::Kinematic,
        Collider::cuboid(0.5, 1.0, 3.0),
        Transform::from_xyz(0.0, 0.5, 0.0),
        Paddle,
        Paint(palette(2)),
    ));

    for i in 0..80 {
        let angle = i as f32 * 0.7;
        let radius = 1.0 + (i % 8) as f32 * 0.6;
        commands.spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.3),
            Transform::from_xyz(
                angle.cos() * radius,
                0.3 + (i / 8) as f32 * 0.7,
                angle.sin() * radius,
            ),
            Paint(palette(i)),
        ));
    }
}

fn move_paddle(time: Res<Time>, mut paddle: Single<&mut Transform, With<Paddle>>) {
    let t = time.elapsed_secs();
    paddle.translation.x = (t * 0.8).sin() * TABLE * 0.35;
    paddle.translation.z = (t * 0.5).cos() * TABLE * 0.35;
}
