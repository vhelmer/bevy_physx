//! Force fields on sensors: an updraft, an attractor and a pool of drag, fed by a
//! stream of falling balls.

use bevy::light::NotShadowCaster;
use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, Paint, palette};

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin::default(),
            ExamplePlugin {
                description: "Left: an updraft. Middle: an attractor. Right: a pool of \
                              drag that slows falling balls.",
                camera: OrbitCamera::looking_at(Vec3::new(0.0, 3.0, 0.0), 18.0),
            },
        ))
        .add_systems(Startup, setup)
        .add_systems(FixedUpdate, (drop_balls, remove_fallen))
        .run();
}

/// The x positions of the three fields.
const COLUMNS: [f32; 3] = [-5.0, 0.0, 5.0];

fn setup(mut commands: Commands) {
    commands.spawn((
        Collider::cuboid(24.0, 1.0, 10.0),
        Transform::from_xyz(0.0, -0.5, 0.0),
        Paint(GROUND),
    ));
    // An updraft slightly stronger than gravity, tilted to throw balls sideways.
    commands.spawn((
        ForceField::local(Vec3::Y * 12.0).as_acceleration(),
        Collider::cuboid(2.0, 6.0, 2.0),
        Transform::from_xyz(COLUMNS[0], 3.0, 0.0).with_rotation(Quat::from_rotation_z(0.15)),
        Paint(palette(0).with_alpha(0.25)),
        NotShadowCaster,
    ));
    // An attractor that gathers the balls into a swarm.
    commands.spawn((
        ForceField::point(-15.0).as_acceleration(),
        Collider::sphere(2.0),
        Transform::from_xyz(COLUMNS[1], 4.0, 0.0),
        Paint(palette(2).with_alpha(0.25)),
        NotShadowCaster,
    ));
    commands.spawn((
        ForceField::damping(0.5, 0.5).as_acceleration(),
        Collider::sphere(2.0),
        Transform::from_xyz(COLUMNS[1], 4.0, 0.0),
    ));
    // Water: drag and buoyancy.
    commands.spawn((
        ForceField::drag(2.0).as_acceleration(),
        Collider::cuboid(3.0, 3.0, 3.0),
        Transform::from_xyz(COLUMNS[2], 1.5, 0.0),
        Paint(palette(3).with_alpha(0.3)),
        NotShadowCaster,
    ));
    commands.spawn((
        ForceField::directional(Vec3::Y * 7.0).as_acceleration(),
        Collider::cuboid(3.0, 3.0, 3.0),
        Transform::from_xyz(COLUMNS[2], 1.5, 0.0),
    ));
}

fn drop_balls(
    mut commands: Commands,
    time: Res<Time>,
    mut since: Local<f32>,
    mut count: Local<usize>,
) {
    *since += time.delta_secs();
    if *since < 0.3 {
        return;
    }
    *since = 0.0;
    *count += 1;
    let column = COLUMNS[*count % 3];
    let jitter = ((*count * 7) % 10) as f32 / 10.0 - 0.45;
    commands.spawn((
        RigidBody::Dynamic,
        Collider::sphere(0.2),
        Transform::from_xyz(column + jitter, 9.0, jitter * 0.6),
        Paint(palette(4 + *count % 4)),
    ));
}

/// Keeps the number of balls bounded.
fn remove_fallen(
    mut commands: Commands,
    balls: Query<(Entity, &Transform), (With<RigidBody>, With<Collider>)>,
) {
    for (entity, transform) in &balls {
        if transform.translation.y < -5.0 || transform.translation.length() > 30.0 {
            commands.entity(entity).despawn();
        }
    }
    let mut resting: Vec<_> = balls.iter().collect();
    if resting.len() > 150 {
        resting.sort_by_key(|(entity, _)| *entity);
        for (entity, _) in resting.into_iter().take(10) {
            commands.entity(entity).despawn();
        }
    }
}
