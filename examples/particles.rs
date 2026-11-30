//! Particles on the GPU: a stream of water fills a tank where crates float, and sand
//! pours onto a pile beside it.
//!
//! Particles need an NVIDIA GPU with CUDA:
//! `cargo run --release --example particles --features bevy_physx5/gpu`.

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, Paint, palette};

const SPACING: f32 = 0.06;
const TANK: Vec3 = Vec3::new(-1.3, 0.0, 0.0);
const TANK_HALF: f32 = 1.0;
const SAND: Vec3 = Vec3::new(2.2, 0.0, 0.0);

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin {
                gpu_mode: GpuMode::Auto,
                ..default()
            },
            ExamplePlugin {
                description: "Water fills a tank with floating crates; sand pours onto a \
                              pile. R drops more crates, C empties the tank.",
                camera: OrbitCamera::looking_at(Vec3::new(0.0, 0.6, 0.0), 7.5),
            },
        ))
        .add_systems(Startup, (setup, explain_missing_gpu))
        .add_systems(FixedUpdate, pour)
        .add_systems(Update, (controls, draw_particles))
        .run();
}

/// Draws the particles of this entity as small spheres.
#[derive(Component)]
struct Drops {
    mesh: Handle<Mesh>,
    material: Handle<StandardMaterial>,
    pool: Vec<Entity>,
}

#[derive(Component)]
struct Water;

#[derive(Component)]
struct Sand;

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
    // Glass walls around the tank.
    let height = 1.0;
    for (offset, size) in [
        (Vec3::X, Vec3::new(0.1, height, 2.0 * TANK_HALF + 0.2)),
        (Vec3::NEG_X, Vec3::new(0.1, height, 2.0 * TANK_HALF + 0.2)),
        (Vec3::Z, Vec3::new(2.0 * TANK_HALF, height, 0.1)),
        (Vec3::NEG_Z, Vec3::new(2.0 * TANK_HALF, height, 0.1)),
    ] {
        commands.spawn((
            Collider::cuboid(size.x, size.y, size.z),
            Transform::from_translation(
                TANK + offset * (TANK_HALF + 0.05) + Vec3::Y * height / 2.0,
            ),
            Paint(Color::srgba(0.7, 0.85, 0.95, 0.15)),
        ));
    }
    drop_crates(&mut commands, 0);

    let drop = meshes.add(Sphere::new(SPACING * 0.5).mesh().ico(1).unwrap());
    commands.spawn((
        Water,
        Particles::fluid(SPACING, 12_000),
        ParticleBounds::new(Vec3::splat(-5.0), Vec3::splat(5.0)),
        Drops {
            mesh: drop.clone(),
            material: materials.add(StandardMaterial {
                base_color: Color::srgb(0.2, 0.45, 0.85),
                perceptual_roughness: 0.2,
                ..default()
            }),
            pool: Vec::new(),
        },
    ));
    commands.spawn((
        Sand,
        Particles::granular(SPACING, 6_000),
        ParticleBounds::new(Vec3::splat(-5.0), Vec3::splat(5.0)),
        Drops {
            mesh: drop,
            material: materials.add(StandardMaterial {
                base_color: Color::srgb(0.85, 0.7, 0.45),
                perceptual_roughness: 0.9,
                ..default()
            }),
            pool: Vec::new(),
        },
    ));
}

fn drop_crates(commands: &mut Commands, first: usize) {
    for i in 0..3 {
        let x = (i as f32 - 1.0) * 0.6;
        commands.spawn((
            RigidBody::Dynamic,
            Collider::cuboid(0.3, 0.3, 0.3),
            // Lighter than water.
            ColliderDensity(300.0),
            Transform::from_translation(TANK + Vec3::new(x, 1.5 + i as f32 * 0.4, 0.3))
                .with_rotation(Quat::from_rotation_y(i as f32)),
            Paint(palette(first + i)),
        ));
    }
}

/// Adds a few particles to each stream in every step until it is full.
fn pour(
    streams: Query<(&Particles, &ParticleState, &mut ParticleSpawner, Has<Water>)>,
    mut step: Local<u32>,
) {
    *step += 1;
    // A small wobble keeps the grains from stacking in a perfect lattice.
    let n = *step as f32;
    let wobble = Vec3::new((n * 12.9898).sin(), 0.0, (n * 78.233).sin()) * SPACING * 0.3;
    for (particles, state, mut spawner, water) in streams {
        if state.len() + spawner.len() + 16 > particles.capacity as usize {
            continue;
        }
        // A wide jet of water, and a thin trickle of sand that heaps up. Each layer
        // starts fast enough to leave room for the next one.
        let (from, size, velocity) = if water {
            let from = TANK + Vec3::new(-0.6, 1.6, -0.6);
            (from, Vec3::new(4.0, 1.0, 4.0), Vec3::new(2.5, -2.5, 2.5))
        } else {
            (
                SAND + Vec3::Y * 1.2 + wobble,
                Vec3::new(2.0, 1.0, 2.0),
                Vec3::NEG_Y * 4.0,
            )
        };
        spawner.spawn_block(from, size * SPACING, SPACING, velocity);
    }
}

fn controls(
    keys: Res<ButtonInput<KeyCode>>,
    mut commands: Commands,
    mut water: Single<&mut ParticleSpawner, With<Water>>,
    mut crates: Local<usize>,
) {
    if keys.just_pressed(KeyCode::KeyR) {
        *crates += 3;
        drop_crates(&mut commands, *crates);
    }
    if keys.just_pressed(KeyCode::KeyC) {
        water.clear();
    }
}

/// Places one sphere per particle, growing the pool as needed and hiding the rest.
fn draw_particles(
    mut commands: Commands,
    mut systems: Query<(&ParticleState, &mut Drops)>,
    mut transforms: Query<(&mut Transform, &mut Visibility)>,
) {
    for (state, mut drops) in &mut systems {
        let drops = &mut *drops;
        while drops.pool.len() < state.len() {
            let entity = commands
                .spawn((
                    Mesh3d(drops.mesh.clone()),
                    MeshMaterial3d(drops.material.clone()),
                    Transform::from_translation(Vec3::splat(-100.0)),
                ))
                .id();
            drops.pool.push(entity);
        }
        for (i, &entity) in drops.pool.iter().enumerate() {
            let Ok((mut transform, mut visibility)) = transforms.get_mut(entity) else {
                continue;
            };
            match state.positions().get(i) {
                Some(&position) => {
                    transform.translation = position;
                    visibility.set_if_neq(Visibility::Inherited);
                }
                None => {
                    visibility.set_if_neq(Visibility::Hidden);
                }
            }
        }
    }
}

fn explain_missing_gpu(mut commands: Commands, stats: Res<PhysicsStats>) {
    if stats.gpu_active {
        return;
    }
    commands.spawn((
        Text::new(
            "Particles need a CUDA GPU scene. Run on an NVIDIA GPU with\n\
             cargo run --release --example particles --features bevy_physx5/gpu",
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
