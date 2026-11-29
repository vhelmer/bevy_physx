//! A fixed-base chain of spherical articulation joints.

use bevy::math::Isometry3d;
use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, Paint, palette};

const LINK_LENGTH: f32 = 0.6;

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin {
                omni_pvd_capture: std::env::var_os("EXAMPLE_OMNI_PVD").map(Into::into),
                ..default()
            },
            ExamplePlugin {
                description: "A chain of spherical joints swings from a fixed base. R adds a link.",
                camera: OrbitCamera::looking_at(Vec3::new(-2.5, 5.5, 0.0), 20.0),
            },
        ))
        .add_systems(Startup, setup)
        .add_systems(Update, extend_chain)
        .run();
}

#[derive(Resource)]
struct ChainEnd {
    entity: Entity,
    links: usize,
}

fn setup(mut commands: Commands) {
    commands.spawn((Collider::half_space(Dir3::Y), Paint(GROUND)));
    let mut end = commands
        .spawn((
            Articulation {
                fixed_base: true,
                self_collision: false,
            },
            Collider::cuboid(LINK_LENGTH, 0.25, 0.25),
            Transform::from_xyz(-2.5, 8.0, 0.0),
            Paint(Color::srgb(0.25, 0.30, 0.36)),
        ))
        .id();
    for index in 0..12 {
        end = spawn_link(&mut commands, end, index);
    }
    commands.insert_resource(ChainEnd {
        entity: end,
        links: 12,
    });
}

fn spawn_link(commands: &mut Commands, parent: Entity, index: usize) -> Entity {
    let half_span = Vec3::X * (LINK_LENGTH * 0.5);
    commands
        .spawn((
            ArticulationLink(parent),
            ArticulationJoint::spherical().with_frames(
                Isometry3d::from_translation(half_span),
                Isometry3d::from_translation(-half_span),
            ),
            Collider::cuboid(LINK_LENGTH, 0.18, 0.18),
            LinearDamping(0.5),
            AngularDamping(1.0),
            Paint(palette(index)),
        ))
        .id()
}

fn extend_chain(
    mut commands: Commands,
    keys: Res<ButtonInput<KeyCode>>,
    mut end: ResMut<ChainEnd>,
) {
    if keys.just_pressed(KeyCode::KeyR) {
        end.entity = spawn_link(&mut commands, end.entity, end.links);
        end.links += 1;
    }
}
