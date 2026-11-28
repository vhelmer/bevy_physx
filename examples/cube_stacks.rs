//! Pyramids of boxes. Click to shoot a ball from the camera with an impulse.

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, Paint, palette};

const SIZE: usize = 10;
const BOX: f32 = 1.0;

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin::default(),
            ExamplePlugin {
                description: "Five pyramids of 55 boxes each. Middle click or Enter shoots a ball.",
                camera: OrbitCamera {
                    yaw: -1.1,
                    ..OrbitCamera::looking_at(Vec3::new(0.0, 3.0, -5.0), 35.0)
                },
            },
        ))
        .add_systems(Startup, setup)
        .add_systems(Update, shoot)
        .run();
}

fn setup(mut commands: Commands) {
    commands.spawn((Collider::half_space(Dir3::Y), Paint(GROUND)));

    for stack in 0..5 {
        let z = -2.5 * stack as f32;
        for row in 0..SIZE {
            for i in 0..SIZE - row {
                let x = (i as f32 - (SIZE - row) as f32 / 2.0 + 0.5) * BOX;
                let y = (row as f32 + 0.5) * BOX;
                commands.spawn((
                    RigidBody::Dynamic,
                    Collider::cuboid(BOX, BOX, BOX),
                    Transform::from_xyz(x, y, z),
                    Paint(palette(stack)),
                ));
            }
        }
    }
}

fn shoot(
    mut commands: Commands,
    mouse: Res<ButtonInput<MouseButton>>,
    keys: Res<ButtonInput<KeyCode>>,
    camera: Single<&Transform, With<Camera3d>>,
) {
    if !(mouse.just_pressed(MouseButton::Middle) || keys.just_pressed(KeyCode::Enter)) {
        return;
    }
    let radius = 0.6;
    // Density 10: the ball has a mass of about 9.
    let mass = 10.0 * 4.0 / 3.0 * std::f32::consts::PI * radius * radius * radius;
    commands
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(radius),
            ColliderDensity(10.0),
            Ccd,
            Transform::from_translation(camera.translation),
            Paint(palette(5)),
        ))
        .apply_impulse(camera.forward() * 40.0 * mass);
}
