//! Mesh colliders: convex hulls fall onto a height-field terrain around a static
//! triangle-mesh ring, and dynamic rings keep their hole through convex decomposition.

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, palette};

/// Samples per side of the terrain.
const SAMPLES: u32 = 48;
const TERRAIN_SIZE: f32 = 40.0;

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin::default(),
            ExamplePlugin {
                description: "Convex hulls of cones, cylinders, tetrahedra and frusta fall \
                              onto a height field and a triangle-mesh torus. The small \
                              rings are convex decompositions. R drops more.",
                camera: OrbitCamera::looking_at(Vec3::new(0.0, 1.0, 0.0), 30.0),
            },
        ))
        .add_systems(Startup, (setup, drop_shapes))
        .add_systems(Update, drop_more)
        .run();
}

fn height(x: f32, z: f32) -> f32 {
    1.2 * (x * 0.25).sin() * (z * 0.2).cos() + 0.04 * (x * x + z * z).sqrt()
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut collider_meshes: ResMut<Assets<ColliderMesh>>,
) {
    // Height field: rows along X, columns along Z, centered on the entity.
    let n = SAMPLES;
    let spacing = TERRAIN_SIZE / (n - 1) as f32;
    let coordinate = |i: u32| -TERRAIN_SIZE / 2.0 + i as f32 * spacing;
    let mut heights = Vec::new();
    let mut positions = Vec::new();
    for row in 0..n {
        for column in 0..n {
            let (x, z) = (coordinate(row), coordinate(column));
            heights.push(height(x, z));
            positions.push([x, height(x, z), z]);
        }
    }
    let mut indices = Vec::new();
    for row in 0..n - 1 {
        for column in 0..n - 1 {
            let i = row * n + column;
            // Counter-clockwise seen from above.
            indices.extend([i, i + 1, i + n, i + n, i + 1, i + n + 1]);
        }
    }
    let terrain = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
    .with_inserted_indices(Indices::U32(indices))
    .with_computed_smooth_normals();
    commands.spawn((
        Collider::Mesh(collider_meshes.add(ColliderMesh::height_field(
            n,
            n,
            heights,
            Vec2::splat(TERRAIN_SIZE),
        ))),
        Mesh3d(meshes.add(terrain)),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: GROUND,
            perceptual_roughness: 0.9,
            ..default()
        })),
    ));

    // A static ring, using its render mesh's exact triangles.
    commands.spawn((
        ColliderConstructor::Triangles,
        Mesh3d(meshes.add(Torus::new(3.0, 4.5).mesh().major_resolution(48))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.45, 0.45, 0.5),
            perceptual_roughness: 0.6,
            ..default()
        })),
        Transform::from_xyz(0.0, height(0.0, 0.0) + 0.3, 0.0),
    ));
}

/// Drops a grid of convex shapes built from render meshes.
fn drop_shapes(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut count: Local<usize>,
) {
    let shapes: [Mesh; 4] = [
        Cone::new(0.5, 1.0).mesh().resolution(16).build(),
        Cylinder::new(0.4, 0.8).mesh().resolution(16).build(),
        Tetrahedron::default().mesh().build(),
        ConicalFrustum {
            radius_top: 0.25,
            radius_bottom: 0.5,
            height: 0.7,
        }
        .mesh()
        .resolution(16)
        .build(),
    ];
    let shapes = shapes.map(|m| meshes.add(m));
    for i in 0..36 {
        let (x, z) = ((i % 6) as f32 * 2.5 - 6.25, (i / 6) as f32 * 2.5 - 6.25);
        let n = *count + i;
        commands.spawn((
            RigidBody::Dynamic,
            ColliderConstructor::ConvexHull,
            Mesh3d(shapes[n % shapes.len()].clone()),
            MeshMaterial3d(materials.add(StandardMaterial {
                base_color: palette(n),
                perceptual_roughness: 0.8,
                ..default()
            })),
            Transform::from_xyz(x, 8.0 + (i % 5) as f32, z).with_rotation(Quat::from_euler(
                EulerRot::XYZ,
                n as f32,
                n as f32 * 0.7,
                0.0,
            )),
        ));
    }
    // Concave rings: one convex hull would fill the hole, a decomposition keeps it.
    let ring = meshes.add(Torus::new(0.3, 0.7).mesh().major_resolution(24));
    for i in 0..4 {
        let n = *count + i;
        commands.spawn((
            RigidBody::Dynamic,
            ColliderConstructor::ConvexDecomposition(ConvexDecompositionSettings {
                max_hulls: 16,
                ..default()
            }),
            Mesh3d(ring.clone()),
            MeshMaterial3d(materials.add(StandardMaterial {
                base_color: palette(n + 3),
                perceptual_roughness: 0.6,
                ..default()
            })),
            Transform::from_xyz(i as f32 * 2.0 - 3.0, 12.0, 8.0)
                .with_rotation(Quat::from_rotation_x(0.4 * i as f32)),
        ));
    }
    *count += 36;
}

fn drop_more(
    keys: Res<ButtonInput<KeyCode>>,
    commands: Commands,
    meshes: ResMut<Assets<Mesh>>,
    materials: ResMut<Assets<StandardMaterial>>,
    count: Local<usize>,
) {
    if keys.just_pressed(KeyCode::KeyR) {
        drop_shapes(commands, meshes, materials, count);
    }
}
