//! Soft bodies on the GPU: jelly balls and a jelly ring roll down a ramp, a pillow
//! catches falling crates, and a jelly hangs from a beam.
//!
//! Soft bodies need an NVIDIA GPU with CUDA:
//! `cargo run --release --example soft_bodies --features bevy_physx5/gpu`.

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, Paint, palette};

const RAMP: Vec3 = Vec3::new(-2.0, 0.75, 0.0);
const PILLOW: Vec3 = Vec3::new(1.0, 0.0, 0.0);
const BEAM: Vec3 = Vec3::new(3.6, 2.4, 0.0);

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin {
                gpu_mode: GpuMode::Auto,
                ..default()
            },
            ExamplePlugin {
                description: "Jelly rolls down a ramp, a pillow catches crates and a jelly \
                              hangs from a beam. R drops more crates.",
                camera: OrbitCamera::looking_at(Vec3::new(0.3, 1.0, 0.0), 8.5),
            },
        ))
        .add_systems(Startup, (setup, explain_missing_gpu))
        .add_systems(Update, drop_crates)
        .run();
}

fn jelly(
    materials: &mut Assets<StandardMaterial>,
    color: Color,
) -> MeshMaterial3d<StandardMaterial> {
    MeshMaterial3d(materials.add(StandardMaterial {
        base_color: color,
        perceptual_roughness: 0.15,
        reflectance: 0.6,
        ..default()
    }))
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    commands.spawn((
        Collider::cuboid(30.0, 1.0, 30.0),
        Transform::from_xyz(0.0, -0.5, 0.0),
        Paint(GROUND),
    ));

    // A ramp going down towards +X, with jelly dropped on its top.
    let tilt = Quat::from_rotation_z(-0.4);
    commands.spawn((
        Collider::cuboid(3.2, 0.1, 1.8),
        Transform::from_translation(RAMP).with_rotation(tilt),
        Paint(Color::srgb(0.6, 0.6, 0.65)),
    ));
    let top = RAMP + tilt * Vec3::new(-1.2, 0.0, 0.0);
    let ball = meshes.add(Sphere::new(0.25).mesh().ico(4).unwrap());
    for (i, z) in [-0.45, 0.45].into_iter().enumerate() {
        commands.spawn((
            SoftBody::default(),
            Mesh3d(ball.clone()),
            jelly(&mut materials, palette(i)),
            Transform::from_translation(top + Vec3::new(i as f32 * 0.5, 0.6 + i as f32 * 0.8, z)),
        ));
    }
    commands.spawn((
        SoftBody::default(),
        Mesh3d(
            meshes.add(
                Torus::new(0.12, 0.32)
                    .mesh()
                    .minor_resolution(16)
                    .major_resolution(32),
            ),
        ),
        jelly(&mut materials, palette(2)),
        Transform::from_translation(top + Vec3::new(0.2, 2.2, 0.0))
            .with_rotation(Quat::from_rotation_x(1.2)),
    ));

    // A soft, heavy pillow: a flattened sphere.
    commands.spawn((
        SoftBody {
            resolution: 14,
            ..SoftBody::new(300.0).with_material(SoftBodyMaterial {
                stiffness: 4e4,
                damping: 0.002,
                ..default()
            })
        },
        Mesh3d(meshes.add(Sphere::new(1.0).mesh().ico(5).unwrap())),
        jelly(&mut materials, Color::srgb(0.9, 0.9, 0.85)),
        Transform::from_translation(PILLOW + Vec3::Y * 0.3).with_scale(Vec3::new(1.0, 0.28, 0.8)),
    ));

    // A jelly hanging from a beam by its top.
    commands.spawn((
        Collider::cuboid(1.0, 0.1, 0.3),
        Transform::from_translation(BEAM),
        Paint(Color::srgb(0.45, 0.45, 0.5)),
    ));
    let capsule = Capsule3d::new(0.22, 0.7)
        .mesh()
        .longitudes(24)
        .latitudes(16)
        .build();
    let top = DeformablePin::vertices_where(&capsule, |p| p.y > 0.5);
    commands.spawn((
        SoftBody::default()
            .with_material(SoftBodyMaterial {
                stiffness: 3e4,
                ..default()
            })
            .with_pin(DeformablePin::world(top)),
        Mesh3d(meshes.add(capsule)),
        jelly(&mut materials, Color::srgb(0.3, 0.8, 0.4)),
        // Its top touches the beam, and it starts tilted, so it swings.
        Transform::from_translation(BEAM - Vec3::Y * 0.62)
            .with_rotation(Quat::from_rotation_z(0.3)),
    ));
}

fn drop_crates(keys: Res<ButtonInput<KeyCode>>, mut commands: Commands, mut count: Local<usize>) {
    if *count > 0 && !keys.just_pressed(KeyCode::KeyR) {
        return;
    }
    for i in 0..2 {
        let n = *count + i;
        commands.spawn((
            RigidBody::Dynamic,
            Collider::cuboid(0.35, 0.35, 0.35),
            ColliderDensity(800.0),
            Transform::from_translation(
                PILLOW + Vec3::new(i as f32 * 0.6 - 0.3, 2.5 + i as f32 * 0.8, 0.1),
            )
            .with_rotation(Quat::from_rotation_y(n as f32)),
            Paint(palette(n + 3)),
        ));
    }
    *count += 2;
}

fn explain_missing_gpu(mut commands: Commands, stats: Res<PhysicsStats>) {
    if stats.gpu_active {
        return;
    }
    commands.spawn((
        Text::new(
            "Soft bodies need a CUDA GPU scene. Run on an NVIDIA GPU with\n\
             cargo run --release --example soft_bodies --features bevy_physx5/gpu",
        ),
        TextColor(Color::srgb(1.0, 0.6, 0.4)),
        Node {
            position_type: PositionType::Absolute,
            bottom: Val::Px(20.0),
            left: Val::Px(20.0),
            ..default()
        },
    ));
}
