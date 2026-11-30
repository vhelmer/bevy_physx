//! SDF colliders: dynamic rings built from render meshes keep their holes, so they drop
//! over pegs like in a ring toss.

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, palette};

const PEGS: [Vec3; 3] = [
    Vec3::new(-3.0, 0.0, 0.0),
    Vec3::new(0.0, 0.0, 0.0),
    Vec3::new(3.0, 0.0, 0.0),
];

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin::default(),
            ExamplePlugin {
                description: "Dynamic rings with signed distance fields fall over pegs and \
                              onto a triangle-mesh floor, keeping their holes. R drops more.",
                camera: OrbitCamera::looking_at(Vec3::new(0.0, 1.5, 0.0), 14.0),
            },
        ))
        .add_systems(Startup, (setup, drop_rings))
        .add_systems(Update, drop_more)
        .run();
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    // SDF meshes collide with triangle meshes, primitives and convex hulls, but not with
    // height fields in CPU scenes.
    commands.spawn((
        ColliderConstructor::Triangles,
        Mesh3d(meshes.add(Plane3d::default().mesh().size(30.0, 30.0))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: GROUND,
            perceptual_roughness: 0.9,
            ..default()
        })),
    ));
    let peg = meshes.add(Cylinder::new(0.15, 2.0));
    let wood = materials.add(StandardMaterial {
        base_color: Color::srgb(0.55, 0.4, 0.3),
        perceptual_roughness: 0.8,
        ..default()
    });
    for position in PEGS {
        commands.spawn((
            Collider::cylinder(0.15, 2.0),
            Mesh3d(peg.clone()),
            MeshMaterial3d(wood.clone()),
            Transform::from_translation(position + Vec3::Y),
        ));
    }
}

/// Drops a ring over each peg and a few more beside them.
fn drop_rings(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut count: Local<usize>,
) {
    let ring = meshes.add(Torus::new(0.35, 0.6).mesh().major_resolution(32));
    let wobble = |n: usize| Quat::from_euler(EulerRot::XYZ, 0.2 * (n as f32).sin(), 0.0, 0.15);
    let spots = PEGS
        .iter()
        .map(|&peg| peg + Vec3::Y * 4.0)
        .chain((0..4).map(|i| Vec3::new(i as f32 * 2.0 - 3.0, 5.0, 3.0)));
    for (i, position) in spots.enumerate() {
        let n = *count + i;
        commands.spawn((
            RigidBody::Dynamic,
            ColliderConstructor::SdfTriangles { spacing: 0.03 },
            Mesh3d(ring.clone()),
            MeshMaterial3d(materials.add(StandardMaterial {
                base_color: palette(n),
                perceptual_roughness: 0.6,
                ..default()
            })),
            Transform::from_translation(position + Vec3::Y * (*count / 7) as f32)
                .with_rotation(wobble(n)),
        ));
    }
    *count += 7;
}

fn drop_more(
    keys: Res<ButtonInput<KeyCode>>,
    commands: Commands,
    meshes: ResMut<Assets<Mesh>>,
    materials: ResMut<Assets<StandardMaterial>>,
    count: Local<usize>,
) {
    if keys.just_pressed(KeyCode::KeyR) {
        drop_rings(commands, meshes, materials, count);
    }
}
