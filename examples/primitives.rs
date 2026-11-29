//! Every primitive collider on a slope, and bodies switched off and on without
//! despawning them.

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, Paint, palette};

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin::default(),
            ExamplePlugin {
                description: "Spheres, boxes, capsules, cylinders and cones on a slope. \
                    Press D to disable or enable the front row.",
                camera: OrbitCamera::looking_at(Vec3::new(0.0, 1.0, 0.0), 18.0),
            },
        ))
        .add_systems(Startup, setup)
        .add_systems(Update, toggle_front_row)
        .run();
}

/// Bodies that `D` disables and enables.
#[derive(Component)]
struct FrontRow;

fn setup(mut commands: Commands) {
    commands.spawn((Collider::half_space(Dir3::Y), Paint(GROUND)));
    commands.spawn((
        Collider::cuboid(14.0, 0.4, 6.0),
        Transform::from_xyz(0.0, 2.0, -4.0).with_rotation(Quat::from_rotation_x(0.35)),
        Paint(GROUND),
    ));

    let shapes = [
        Collider::sphere(0.5),
        Collider::cuboid(0.9, 0.9, 0.9),
        Collider::capsule(0.35, 0.6),
        // Lying cylinders roll down the slope; standing cones slide.
        Collider::cylinder(0.45, 1.0),
        Collider::cone(0.5, 1.0),
    ];
    for (i, shape) in shapes.into_iter().enumerate() {
        let x = -5.0 + 2.5 * i as f32;
        let rotation = if matches!(shape, Collider::Cylinder(_)) {
            Quat::from_rotation_z(std::f32::consts::FRAC_PI_2)
        } else {
            Quat::IDENTITY
        };
        for row in 0..2 {
            let mut body = commands.spawn((
                RigidBody::Dynamic,
                shape.clone(),
                PhysicsMaterial::new(0.4, 0.1),
                Transform::from_xyz(x, 5.0 + 1.5 * row as f32, -5.5 + 1.5 * row as f32)
                    .with_rotation(rotation),
                Paint(palette(i)),
            ));
            if row == 1 {
                body.insert(FrontRow);
            }
        }
    }
}

fn toggle_front_row(
    mut commands: Commands,
    keys: Res<ButtonInput<KeyCode>>,
    bodies: Query<(Entity, Has<RigidBodyDisabled>), With<FrontRow>>,
) {
    if keys.just_pressed(KeyCode::KeyD) {
        for (body, disabled) in &bodies {
            if disabled {
                commands.entity(body).remove::<RigidBodyDisabled>();
            } else {
                commands.entity(body).insert(RigidBodyDisabled);
            }
        }
    }
}
