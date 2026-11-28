//! Physics runs in Bevy's fixed timestep; here at 20 Hz instead of the default 64 Hz.

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, Paint, palette};

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin::default(),
            ExamplePlugin {
                description: "Physics steps at 20 Hz, rendering at the display rate. The red \
                              line is the ball's path, drawn in the fixed schedule once per step.",
                camera: OrbitCamera::looking_at(Vec3::new(0.0, 3.0, 0.0), 14.0),
            },
        ))
        .insert_resource(Time::<Fixed>::from_hz(20.0))
        .add_systems(Startup, setup)
        .add_systems(FixedLast, record_path)
        .add_systems(Update, draw_path)
        .run();
}

#[derive(Component, Default)]
struct Path(Vec<Vec3>);

fn setup(mut commands: Commands) {
    commands.spawn((Collider::half_space(Dir3::Y), Paint(GROUND)));
    commands.spawn((
        RigidBody::Dynamic,
        Collider::sphere(0.3),
        PhysicsMaterial::new(0.5, 0.8),
        LinearVelocity(Vec3::new(2.0, 6.0, 0.0)),
        Transform::from_xyz(-5.0, 1.0, 0.0),
        Paint(palette(2)),
        Path::default(),
    ));
}

/// Runs after every physics step, so each point is one step.
fn record_path(mut paths: Query<(&Transform, &mut Path)>) {
    for (transform, mut path) in &mut paths {
        if path.0.len() < 400 {
            path.0.push(transform.translation);
        }
    }
}

fn draw_path(paths: Query<&Path>, mut gizmos: Gizmos) {
    for path in &paths {
        gizmos.linestrip(path.0.iter().copied(), Color::srgb(1.0, 0.2, 0.2));
        for &point in &path.0 {
            gizmos.sphere(Isometry3d::from_translation(point), 0.03, Color::WHITE);
        }
    }
}
