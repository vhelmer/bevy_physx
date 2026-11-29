//! A pair of articulated arms with position drives on their shoulder and elbow.

use bevy::math::Isometry3d;
use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, Paint, palette};

const ARM_LENGTH: f32 = 1.3;

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin::default(),
            ExamplePlugin {
                description: "Shoulder and elbow drives move both arms about their hinge axes.",
                camera: OrbitCamera::looking_at(Vec3::new(0.0, 2.2, 0.0), 8.0),
            },
        ))
        .add_systems(Startup, setup)
        .add_systems(FixedUpdate, move_arms)
        .run();
}

#[derive(Component)]
struct DriveWave {
    phase: f32,
    amplitude: f32,
}

fn setup(mut commands: Commands) {
    commands.spawn((Collider::half_space(Dir3::Y), Paint(GROUND)));
    let base = commands
        .spawn((
            Articulation {
                fixed_base: true,
                self_collision: false,
            },
            Transform::from_xyz(0.0, 3.0, 0.0),
            Collider::cuboid(1.6, 0.45, 0.6),
            Paint(Color::srgb(0.25, 0.30, 0.36)),
        ))
        .id();
    for (index, side) in [-1.0, 1.0].into_iter().enumerate() {
        let phase = index as f32 * std::f32::consts::PI;
        let shoulder = arm_link(
            &mut commands,
            base,
            Vec3::new(side * 0.8, 0.0, 0.0),
            phase,
            0.8,
            index,
        );
        arm_link(
            &mut commands,
            shoulder,
            Vec3::NEG_Y * (ARM_LENGTH * 0.5),
            phase + 0.8,
            1.0,
            index + 2,
        );
    }
}

fn arm_link(
    commands: &mut Commands,
    parent: Entity,
    parent_anchor: Vec3,
    phase: f32,
    amplitude: f32,
    color: usize,
) -> Entity {
    commands
        .spawn((
            ArticulationLink(parent),
            ArticulationJoint::revolute()
                .with_frames(
                    Isometry3d::from_translation(parent_anchor),
                    Isometry3d::from_translation(Vec3::Y * (ARM_LENGTH * 0.5)),
                )
                .with_motion(D6Axis::Twist, D6Motion::Limited(JointLimit::new(-1.4, 1.4))),
            ArticulationJointDrives::default().with_drive(
                D6Axis::Twist,
                ArticulationDrive {
                    gains: D6Drive {
                        stiffness: 160.0,
                        damping: 28.0,
                        force_limit: 200.0,
                        acceleration: true,
                    },
                    position: 0.0,
                    velocity: 0.0,
                },
            ),
            DriveWave { phase, amplitude },
            Collider::cuboid(0.25, ARM_LENGTH, 0.25),
            Paint(palette(color)),
        ))
        .id()
}

fn move_arms(time: Res<Time<Fixed>>, mut arms: Query<(&DriveWave, &mut ArticulationJointDrives)>) {
    for (wave, mut drives) in &mut arms {
        if let Some(drive) = &mut drives.0[D6Axis::Twist as usize] {
            let angle = time.elapsed_secs() + wave.phase;
            drive.position = wave.amplitude * angle.sin();
            drive.velocity = wave.amplitude * angle.cos();
        }
    }
}
