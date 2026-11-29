//! Move a capsule controller with keyboard input and gameplay gravity, and push crates.

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, Paint, palette};

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin::default(),
            ExamplePlugin {
                description: "Move with WASD and jump with J. Try the steps, slide along the \
                              wall and the pillar, and push the crates.",
                camera: OrbitCamera::looking_at(Vec3::Y, 13.0),
            },
        ))
        .add_systems(Startup, setup)
        .add_systems(FixedUpdate, move_player)
        .run();
}

#[derive(Component, Default)]
struct VerticalSpeed(f32);

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    commands.spawn((
        Collider::cuboid(14.0, 1.0, 14.0),
        Transform::from_xyz(0.0, -0.5, 0.0),
        Paint(GROUND),
    ));
    commands.spawn((
        Collider::cuboid(0.3, 2.8, 5.0),
        Transform::from_xyz(2.0, 1.4, 1.0),
        Paint(palette(3)),
    ));
    for i in 0..3 {
        let level = i as f32 + 1.0;
        commands.spawn((
            Collider::cuboid(1.8, level * 0.18, 0.85),
            Transform::from_xyz(-1.5, level * 0.09, 1.0 - level * 0.85),
            Paint(palette(i)),
        ));
    }
    commands.spawn((
        Collider::cylinder(0.4, 3.0),
        Transform::from_xyz(4.5, 1.5, -2.5),
        Paint(palette(4)),
    ));
    for (i, x) in [-0.5, 0.6, 4.0].into_iter().enumerate() {
        commands.spawn((
            RigidBody::Dynamic,
            Collider::cuboid(0.8, 0.8, 0.8),
            Transform::from_xyz(x, 0.4, -4.0 + i as f32 * 0.3),
            Paint(palette(i + 6)),
        ));
    }
    commands.spawn((
        CharacterController {
            push_force: 8.0,
            ..CharacterController::capsule(0.3, 1.0)
        },
        VerticalSpeed::default(),
        Transform::from_xyz(-1.5, 0.9, 3.0),
        Mesh3d(meshes.add(Capsule3d::new(0.3, 1.0))),
        MeshMaterial3d(materials.add(StandardMaterial::from_color(palette(5)))),
    ));
}

fn move_player(
    mut commands: Commands,
    input: Res<ButtonInput<KeyCode>>,
    time: Res<Time<Fixed>>,
    mut player: Single<(Entity, &CharacterControllerOutput, &mut VerticalSpeed)>,
) {
    let (entity, output, vertical) = &mut *player;
    let axis = |positive, negative| {
        i32::from(input.pressed(positive)) as f32 - i32::from(input.pressed(negative)) as f32
    };
    let horizontal = Vec3::new(
        axis(KeyCode::KeyD, KeyCode::KeyA),
        0.0,
        axis(KeyCode::KeyS, KeyCode::KeyW),
    )
    .normalize_or_zero()
        * 4.0;

    if (output.hit_below && vertical.0 < 0.0) || (output.hit_above && vertical.0 > 0.0) {
        vertical.0 = 0.0;
    }
    if output.hit_below && input.just_pressed(KeyCode::KeyJ) {
        vertical.0 = 4.5;
    }
    let dt = time.delta_secs();
    vertical.0 -= 9.81 * dt;
    commands
        .entity(*entity)
        .move_character((horizontal + Vec3::Y * vertical.0) * dt);
}
