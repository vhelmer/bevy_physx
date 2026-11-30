//! Cloth on the GPU: a tablecloth falls over a round table, a hammock pinned by its
//! corners catches balls, and a curtain hangs from a sliding rail.
//!
//! Cloth needs an NVIDIA GPU with CUDA:
//! `cargo run --release --example cloth --features bevy_physx5/gpu`.

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, Paint, palette};

const HAMMOCK: Vec3 = Vec3::new(3.5, 1.6, 0.0);
const CURTAIN: Vec3 = Vec3::new(-3.5, 3.0, 0.0);

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin {
                gpu_mode: GpuMode::Auto,
                ..default()
            },
            ExamplePlugin {
                description: "A tablecloth, a hammock catching balls and a curtain on a \
                              sliding rail. R drops more balls.",
                camera: OrbitCamera::looking_at(Vec3::new(0.0, 1.2, 0.0), 8.5),
            },
        ))
        .add_systems(Startup, (setup, explain_missing_gpu))
        .add_systems(Update, drop_balls)
        .add_systems(FixedUpdate, slide_rail)
        .run();
}

/// Marks the kinematic rail that the curtain hangs from.
#[derive(Component)]
struct Rail;

fn fabric(
    materials: &mut Assets<StandardMaterial>,
    color: Color,
) -> MeshMaterial3d<StandardMaterial> {
    MeshMaterial3d(materials.add(StandardMaterial {
        base_color: color,
        perceptual_roughness: 0.9,
        // Cloth is a single surface: draw both sides.
        cull_mode: None,
        double_sided: true,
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

    // A round table and a tablecloth dropped over it.
    commands.spawn((
        Collider::cylinder(0.8, 1.0),
        Transform::from_xyz(0.0, 0.5, 0.0),
        Paint(Color::srgb(0.55, 0.4, 0.3)),
    ));
    commands.spawn((
        Cloth::new(0.8),
        Mesh3d(meshes.add(Plane3d::default().mesh().size(2.4, 2.4).subdivisions(47))),
        fabric(&mut materials, Color::srgb(0.85, 0.25, 0.25)),
        Transform::from_xyz(0.0, 1.6, 0.0).with_rotation(Quat::from_rotation_y(0.4)),
    ));

    // A hammock held by its corners.
    let hammock = Plane3d::default()
        .mesh()
        .size(2.0, 1.2)
        .subdivisions(31)
        .build();
    let corners = DeformablePin::vertices_where(&hammock, |p| p.x.abs() > 0.99 && p.z.abs() > 0.59);
    commands.spawn((
        Cloth::new(0.5).with_pin(DeformablePin::world(corners)),
        Mesh3d(meshes.add(hammock)),
        fabric(&mut materials, Color::srgb(0.3, 0.5, 0.75)),
        Transform::from_translation(HAMMOCK),
    ));
    for x in [-1.0, 1.0] {
        commands.spawn((
            Collider::cylinder(0.05, HAMMOCK.y + 0.2),
            Transform::from_translation(HAMMOCK * Vec3::new(1.0, 0.5, 1.0) + Vec3::X * x * 1.05),
            Paint(Color::srgb(0.45, 0.45, 0.5)),
        ));
    }

    // A curtain hanging from a kinematic rail that slides back and forth.
    let rail = commands
        .spawn((
            Rail,
            RigidBody::Kinematic,
            Collider::cuboid(1.8, 0.06, 0.06),
            // The rail touches nothing, so the curtain can hang from its middle.
            CollisionLayers::new(LayerMask(2), LayerMask(2)),
            Transform::from_translation(CURTAIN),
            Paint(Color::srgb(0.45, 0.45, 0.5)),
        ))
        .id();
    let curtain = Plane3d::new(Vec3::Z, Vec2::new(0.8, 1.2))
        .mesh()
        .subdivisions(31)
        .build();
    let top = DeformablePin::vertices_where(&curtain, |p| p.y > 1.19);
    commands.spawn((
        Cloth::new(0.4).with_pin(DeformablePin::body(rail, top)),
        Mesh3d(meshes.add(curtain)),
        fabric(&mut materials, Color::srgb(0.85, 0.7, 0.3)),
        Transform::from_translation(CURTAIN + Vec3::new(0.0, -1.2, 0.0)),
    ));
}

fn explain_missing_gpu(mut commands: Commands, stats: Res<PhysicsStats>) {
    if stats.gpu_active {
        return;
    }
    commands.spawn((
        Text::new(
            "Cloth needs a CUDA GPU scene. Run on an NVIDIA GPU with\n\
             cargo run --release --example cloth --features bevy_physx5/gpu",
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

fn drop_balls(keys: Res<ButtonInput<KeyCode>>, mut commands: Commands, mut count: Local<usize>) {
    if *count > 0 && !keys.just_pressed(KeyCode::KeyR) {
        return;
    }
    for i in 0..3 {
        let n = *count + i;
        commands.spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.15),
            Transform::from_translation(
                HAMMOCK + Vec3::new(i as f32 * 0.5 - 0.5, 2.0 + i as f32, 0.1),
            ),
            Paint(palette(n)),
        ));
    }
    *count += 3;
}

fn slide_rail(time: Res<Time>, mut rails: Query<&mut Transform, With<Rail>>) {
    for mut transform in &mut rails {
        transform.translation = CURTAIN + Vec3::X * 0.8 * (time.elapsed_secs() * 0.8).sin();
    }
}
