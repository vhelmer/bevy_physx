//! Ragdolls of capsules held together by limited D6 joints. The swing limits are soft,
//! so limbs ease into them instead of stopping dead. The parts of each ragdoll share an
//! aggregate without self-collision, so overlapping limbs never fight.

use bevy::math::Isometry3d;
use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, Paint, palette};

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin::default(),
            ExamplePlugin {
                description: "P: toggle powered joints, which pull the limbs back into \
                              their pose   R: drop the ragdolls again",
                camera: OrbitCamera::looking_at(Vec3::new(0.0, 1.0, 0.0), 12.0),
            },
        ))
        .add_systems(Startup, setup)
        .add_systems(Update, (toggle_power, respawn))
        .run();
}

#[derive(Component)]
struct Ragdoll;

fn setup(mut commands: Commands) {
    commands.spawn((
        Collider::cuboid(20.0, 1.0, 20.0),
        Transform::from_xyz(0.0, -0.5, 0.0),
        Paint(GROUND),
    ));
    for i in 0..4 {
        let step = i as f32;
        commands.spawn((
            Collider::cuboid(6.0, 0.4, 1.0),
            Transform::from_xyz(0.0, 0.2 + step * 0.4, -1.0 - step),
            Paint(palette(i)),
        ));
    }
    spawn_ragdolls(&mut commands);
}

fn spawn_ragdolls(commands: &mut Commands) {
    for (i, x) in [-2.0, 0.0, 2.0].into_iter().enumerate() {
        let pitch = Quat::from_rotation_x(0.3 * i as f32 - 0.3);
        spawn_ragdoll(commands, Vec3::new(x, 4.0 + i as f32, -1.5), pitch);
    }
}

/// A body part: a capsule between two points, relative to the ragdoll's origin.
struct Part {
    name: &'static str,
    from: Vec3,
    to: Vec3,
    radius: f32,
}

impl Part {
    fn axis(&self) -> Vec3 {
        (self.to - self.from).normalize()
    }
}

const PARTS: [Part; 11] = [
    part(
        "pelvis",
        Vec3::new(-0.12, 0.0, 0.0),
        Vec3::new(0.12, 0.0, 0.0),
        0.14,
    ),
    part(
        "torso",
        Vec3::new(0.0, 0.2, 0.0),
        Vec3::new(0.0, 0.55, 0.0),
        0.17,
    ),
    part(
        "head",
        Vec3::new(0.0, 0.85, 0.0),
        Vec3::new(0.0, 0.95, 0.0),
        0.12,
    ),
    part(
        "upper arm",
        Vec3::new(0.25, 0.6, 0.0),
        Vec3::new(0.55, 0.6, 0.0),
        0.06,
    ),
    part(
        "forearm",
        Vec3::new(0.62, 0.6, 0.0),
        Vec3::new(0.9, 0.6, 0.0),
        0.05,
    ),
    part(
        "upper arm",
        Vec3::new(-0.25, 0.6, 0.0),
        Vec3::new(-0.55, 0.6, 0.0),
        0.06,
    ),
    part(
        "forearm",
        Vec3::new(-0.62, 0.6, 0.0),
        Vec3::new(-0.9, 0.6, 0.0),
        0.05,
    ),
    part(
        "thigh",
        Vec3::new(0.12, -0.15, 0.0),
        Vec3::new(0.12, -0.5, 0.0),
        0.08,
    ),
    part(
        "shin",
        Vec3::new(0.12, -0.6, 0.0),
        Vec3::new(0.12, -0.95, 0.0),
        0.07,
    ),
    part(
        "thigh",
        Vec3::new(-0.12, -0.15, 0.0),
        Vec3::new(-0.12, -0.5, 0.0),
        0.08,
    ),
    part(
        "shin",
        Vec3::new(-0.12, -0.6, 0.0),
        Vec3::new(-0.12, -0.95, 0.0),
        0.07,
    ),
];

const fn part(name: &'static str, from: Vec3, to: Vec3, radius: f32) -> Part {
    Part {
        name,
        from,
        to,
        radius,
    }
}

/// Joints as (parent, child, anchor, twist axis, swing limit, twist limit).
const JOINTS: [(usize, usize, Vec3, Vec3, f32, f32); 10] = [
    (0, 1, Vec3::new(0.0, 0.12, 0.0), Vec3::Y, 0.4, 0.3),
    (1, 2, Vec3::new(0.0, 0.72, 0.0), Vec3::Y, 0.5, 0.6),
    (1, 3, Vec3::new(0.2, 0.6, 0.0), Vec3::X, 1.2, 0.6),
    (3, 4, Vec3::new(0.58, 0.6, 0.0), Vec3::X, 1.0, 0.2),
    (1, 5, Vec3::new(-0.2, 0.6, 0.0), Vec3::NEG_X, 1.2, 0.6),
    (5, 6, Vec3::new(-0.58, 0.6, 0.0), Vec3::NEG_X, 1.0, 0.2),
    (0, 7, Vec3::new(0.12, -0.1, 0.0), Vec3::NEG_Y, 0.9, 0.3),
    (7, 8, Vec3::new(0.12, -0.55, 0.0), Vec3::NEG_Y, 0.9, 0.1),
    (0, 9, Vec3::new(-0.12, -0.1, 0.0), Vec3::NEG_Y, 0.9, 0.3),
    (9, 10, Vec3::new(-0.12, -0.55, 0.0), Vec3::NEG_Y, 0.9, 0.1),
];

fn spawn_ragdoll(commands: &mut Commands, origin: Vec3, rotation: Quat) {
    let root = commands
        .spawn((
            Ragdoll,
            PhysicsAggregate::default(),
            Transform::from_translation(origin).with_rotation(rotation),
            Visibility::default(),
        ))
        .id();
    // Each part is a capsule whose axis runs from `from` to `to`.
    let rest = |part: &Part| Quat::from_rotation_arc(Vec3::Y, part.axis());
    let bodies: Vec<(Entity, Vec3)> = PARTS
        .iter()
        .enumerate()
        .map(|(i, part)| {
            let center = (part.from + part.to) / 2.0;
            let entity = commands
                .spawn((
                    Name::new(part.name),
                    RigidBody::Dynamic,
                    Collider::capsule(part.radius, part.from.distance(part.to)),
                    Transform::from_translation(center).with_rotation(rest(part)),
                    Paint(palette(5 + i % 3)),
                    ChildOf(root),
                ))
                .id();
            (entity, center)
        })
        .collect();

    // Joint frames put the twist axis along `twist`, in each body's coordinates.
    let frame = |body: usize, anchor: Vec3, twist: Vec3| {
        let inverse = rest(&PARTS[body]).inverse();
        Isometry3d::new(
            inverse * (anchor - bodies[body].1),
            inverse * Quat::from_rotation_arc(Vec3::X, twist),
        )
    };
    let limited = |limit: f32| D6Motion::Limited(JointLimit::new(-limit, limit));
    // Past a swing limit, a spring pulls the limb back.
    let soft =
        |limit: f32| D6Motion::Limited(JointLimit::new(-limit, limit).with_spring(1.0, 0.05));
    for (parent, child, anchor, twist, swing, twist_limit) in JOINTS {
        commands.spawn((
            D6Joint::new(bodies[parent].0, bodies[child].0)
                .with_local_frames(frame(parent, anchor, twist), frame(child, anchor, twist))
                .with_motion(D6Axis::Twist, limited(twist_limit))
                .with_motion(D6Axis::SwingY, soft(swing))
                .with_motion(D6Axis::SwingZ, soft(swing)),
            ChildOf(root),
        ));
    }
}

/// Powered joints drive every joint back to its rest pose with a slerp drive.
fn toggle_power(input: Res<ButtonInput<KeyCode>>, mut joints: Query<&mut D6Joint>) {
    if !input.just_pressed(KeyCode::KeyP) {
        return;
    }
    for mut joint in &mut joints {
        joint.slerp_drive = match joint.slerp_drive {
            Some(_) => None,
            None => Some(D6Drive {
                stiffness: 400.0,
                damping: 40.0,
                force_limit: 1000.0,
                acceleration: true,
            }),
        };
    }
}

fn respawn(
    mut commands: Commands,
    input: Res<ButtonInput<KeyCode>>,
    ragdolls: Query<Entity, With<Ragdoll>>,
) {
    if input.just_pressed(KeyCode::KeyR) {
        for ragdoll in &ragdolls {
            commands.entity(ragdoll).despawn();
        }
        spawn_ragdolls(&mut commands);
    }
}
