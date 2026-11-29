//! Headless tests for reduced-coordinate articulations.

mod common;

use bevy::ecs::system::RunSystemOnce;
use bevy::math::Isometry3d;
use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

fn fixed_base() -> Articulation {
    Articulation {
        fixed_base: true,
        self_collision: false,
    }
}

fn offset_joint(offset: Vec3) -> ArticulationJoint {
    ArticulationJoint::default()
        .with_frames(Isometry3d::from_translation(offset), Isometry3d::IDENTITY)
}

fn drive(axis: D6Axis, position: f32) -> ArticulationJointDrives {
    ArticulationJointDrives::default().with_drive(
        axis,
        ArticulationDrive {
            gains: D6Drive {
                stiffness: 160.0,
                damping: 24.0,
                force_limit: 100.0,
                acceleration: true,
            },
            position,
            velocity: 0.0,
        },
    )
}

fn coordinate(app: &App, link: Entity, axis: D6Axis) -> f32 {
    get::<ArticulationJointState>(app, link).position[axis as usize]
}

#[test]
fn articulation_motion_properties_apply_after_spawn_and_reset_on_removal() {
    let mut app = weightless_app();
    let root = app
        .world_mut()
        .spawn((
            Articulation::default(),
            Collider::sphere(0.25),
            Mass(1.0),
            ConstantForce(Vec3::X * 8.0),
            ConstantTorque(Vec3::Y * 0.4),
        ))
        .id();
    step(&mut app, 16);
    let linear_before = get::<LinearVelocity>(&app, root).length();
    let angular_before = get::<AngularVelocity>(&app, root).length();
    assert!(linear_before > 1.0 && angular_before > 2.0);

    app.world_mut()
        .entity_mut(root)
        .remove::<(ConstantForce, ConstantTorque)>()
        .insert((LinearDamping(2.0), AngularDamping(3.0)));
    step(&mut app, 32);
    let linear_damped = get::<LinearVelocity>(&app, root).length();
    let angular_damped = get::<AngularVelocity>(&app, root).length();
    assert!(linear_damped < linear_before * 0.5 && angular_damped < angular_before * 0.35);

    app.world_mut()
        .entity_mut(root)
        .remove::<(LinearDamping, AngularDamping)>();
    step(&mut app, 32);
    assert!((get::<LinearVelocity>(&app, root).length() - linear_damped).abs() < 0.01);
    assert!((get::<AngularVelocity>(&app, root).length() - angular_damped).abs() < 0.01);

    app.world_mut()
        .entity_mut(root)
        .insert((MaxLinearSpeed(0.3), MaxAngularSpeed(0.4)));
    step(&mut app, 4);
    assert!(get::<LinearVelocity>(&app, root).length() <= 0.31);
    assert!(get::<AngularVelocity>(&app, root).length() <= 0.41);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn damped_articulation_chain_dissipates_energy_over_twenty_seconds() {
    const LINK_LENGTH: f32 = 0.6;
    const LINK_WIDTH: f32 = 0.18;
    const BASE_HEIGHT: f32 = 8.0;
    let half_span = Vec3::X * (LINK_LENGTH * 0.5);
    // The links have equal mass. Normalize their inertia and energy by that mass.
    let width_sq = LINK_WIDTH * LINK_WIDTH;
    let length_sq = LINK_LENGTH * LINK_LENGTH;
    let inertia = Vec3::new(2.0 * width_sq, length_sq + width_sq, length_sq + width_sq) / 12.0;

    for solver in [Solver::Pgs, Solver::Tgs] {
        let mut app = test_app_with(PhysicsPlugin {
            solver,
            worker_threads: 0,
            ..default()
        });
        let root = app
            .world_mut()
            .spawn((
                fixed_base(),
                Transform::from_xyz(-2.5, BASE_HEIGHT, 0.0),
                Collider::cuboid(LINK_LENGTH, 0.25, 0.25),
            ))
            .id();
        app.world_mut().spawn(Collider::half_space(Dir3::Y));
        let mut parent = root;
        let mut links = Vec::new();
        for _ in 0..12 {
            let link = app
                .world_mut()
                .spawn((
                    ArticulationLink(parent),
                    ArticulationJoint::spherical().with_frames(
                        Isometry3d::from_translation(half_span),
                        Isometry3d::from_translation(-half_span),
                    ),
                    Collider::cuboid(LINK_LENGTH, LINK_WIDTH, LINK_WIDTH),
                    LinearDamping(0.5),
                    AngularDamping(1.0),
                ))
                .id();
            links.push(link);
            parent = link;
        }

        let mut energy = 0.0;
        for tick in 0..20 * 64 {
            step(&mut app, 1);
            energy = 0.0;
            for &link in &links {
                let pose = get::<Transform>(&app, link);
                let linear = get::<LinearVelocity>(&app, link).0;
                let angular = get::<AngularVelocity>(&app, link).0;
                assert!(
                    linear.length() < 28.0 && angular.length() < 40.0,
                    "{solver:?}, tick {tick}: linear {linear}, angular {angular}"
                );
                let local_spin = pose.rotation.inverse() * angular;
                energy += 0.5 * (linear.length_squared() + inertia.dot(local_spin * local_spin))
                    + 9.81 * (pose.translation.y - BASE_HEIGHT);
            }
            assert!(
                energy < 5.0,
                "{solver:?}, tick {tick}: energy grew to {energy}"
            );
        }
        // With positive damping the chain comes close to its minimum potential.
        assert!(energy < -390.0, "{solver:?}: final energy {energy}");
        assert_eq!(stats(&app).physx_reports, 0);
    }
}

#[test]
fn links_wait_for_a_root_and_colliders_follow_the_articulation() {
    let mut app = weightless_app();
    let root = app.world_mut().spawn_empty().id();
    let link = app
        .world_mut()
        .spawn((
            ArticulationLink(root),
            offset_joint(Vec3::Y * 2.0),
            Collider::sphere(0.25),
        ))
        .id();
    step(&mut app, 2);
    assert!(!has::<ColliderOf>(&app, link));
    assert!(!has::<ArticulationJointState>(&app, link));

    app.world_mut().entity_mut(root).insert(fixed_base());
    step(&mut app, 2);
    assert_eq!(get::<ColliderOf>(&app, link).body(), link);
    assert_near(translation(&app, link), Vec3::Y * 2.0, 0.001);

    app.world_mut()
        .entity_mut(root)
        .insert(Transform::from_translation(Vec3::X * 3.0));
    step(&mut app, 1);
    assert_near(translation(&app, link), Vec3::new(3.0, 2.0, 0.0), 0.001);
    let hit = app
        .world_mut()
        .run_system_once(|query: SpatialQuery| {
            query.cast_ray(
                Vec3::new(0.0, 2.0, 0.0),
                Dir3::X,
                5.0,
                &QueryFilter::default(),
            )
        })
        .expect("query system runs")
        .expect("the moved link is hit");
    assert_eq!((hit.collider, hit.body), (link, link));

    app.world_mut().entity_mut(root).remove::<Articulation>();
    step(&mut app, 1);
    assert!(!has::<ColliderOf>(&app, link));
    assert!(!has::<ArticulationJointState>(&app, link));
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn adding_and_removing_a_link_preserves_surviving_joint_state() {
    let mut app = weightless_app();
    let root = app.world_mut().spawn(fixed_base()).id();
    let slide = app
        .world_mut()
        .spawn((
            ArticulationLink(root),
            ArticulationJoint::prismatic(),
            drive(D6Axis::X, 0.6),
        ))
        .id();
    step(&mut app, 100);
    let x_before = coordinate(&app, slide, D6Axis::X);
    assert!((x_before - 0.6).abs() < 0.01, "{x_before}");

    // With the drive removed, re-adding the native articulation must not reset
    // the existing link to its rest pose.
    app.world_mut()
        .entity_mut(slide)
        .remove::<ArticulationJointDrives>();
    let end = app
        .world_mut()
        .spawn((ArticulationLink(slide), offset_joint(Vec3::Y)))
        .id();
    step(&mut app, 1);

    assert!((coordinate(&app, slide, D6Axis::X) - x_before).abs() < 0.01);
    assert_near(translation(&app, end), Vec3::new(x_before, 1.0, 0.0), 0.015);

    app.world_mut().despawn(end);
    step(&mut app, 2);
    assert!((coordinate(&app, slide, D6Axis::X) - x_before).abs() < 0.01);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn revolute_drive_obeys_limits_and_publishes_position_and_velocity() {
    let mut app = weightless_app();
    let root = app.world_mut().spawn(fixed_base()).id();
    let link = app
        .world_mut()
        .spawn((
            ArticulationLink(root),
            ArticulationJoint::revolute()
                .with_motion(D6Axis::Twist, D6Motion::Limited(JointLimit::new(-0.6, 0.6))),
            drive(D6Axis::Twist, 1.0),
            Collider::cuboid(0.25, 0.4, 0.5),
        ))
        .id();
    step(&mut app, 100);
    let angle = coordinate(&app, link, D6Axis::Twist);
    assert!((angle - 0.6).abs() < 0.025, "{angle}");

    app.world_mut()
        .entity_mut(link)
        .insert(drive(D6Axis::Twist, -0.35));
    step(&mut app, 2);
    let state = get::<ArticulationJointState>(&app, link);
    assert!(state.velocity[D6Axis::Twist as usize] < -0.1);
    step(&mut app, 98);
    let angle = coordinate(&app, link, D6Axis::Twist);
    assert!((angle + 0.35).abs() < 0.015, "{angle}");
    assert_near(
        get::<Transform>(&app, link).rotation.to_scaled_axis(),
        Vec3::NEG_X * 0.35,
        0.02,
    );
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn moving_a_link_between_trees_moves_its_descendants() {
    let mut app = weightless_app();
    let first = app.world_mut().spawn(fixed_base()).id();
    let second = app
        .world_mut()
        .spawn((fixed_base(), Transform::from_translation(Vec3::X * 4.0)))
        .id();
    let link = app
        .world_mut()
        .spawn((
            ArticulationLink(first),
            offset_joint(Vec3::Y),
            Collider::sphere(0.2),
        ))
        .id();
    let leaf = app
        .world_mut()
        .spawn((
            ArticulationLink(link),
            offset_joint(Vec3::Y),
            Collider::sphere(0.2),
        ))
        .id();

    step(&mut app, 2);
    assert_near(translation(&app, leaf), Vec3::Y * 2.0, 0.001);
    app.world_mut()
        .entity_mut(link)
        .insert(ArticulationLink(second));
    step(&mut app, 2);
    assert_near(translation(&app, leaf), Vec3::new(4.0, 2.0, 0.0), 0.001);
    assert_eq!(get::<ColliderOf>(&app, leaf).body(), leaf);

    app.world_mut().despawn(first);
    step(&mut app, 1);
    assert!(app.world().get_entity(link).is_ok());
    app.world_mut().despawn(second);
    step(&mut app, 1);
    assert!(app.world().get_entity(link).is_err());
    assert!(app.world().get_entity(leaf).is_err());
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn a_free_articulation_falls_while_retaining_its_fixed_offsets() {
    let mut app = test_app();
    let root = app
        .world_mut()
        .spawn((Articulation::default(), Transform::from_xyz(0.0, 4.0, 0.0)))
        .id();
    let link = app
        .world_mut()
        .spawn((ArticulationLink(root), offset_joint(Vec3::X)))
        .id();

    step(&mut app, 16);

    assert!(translation(&app, root).y < 3.8);
    assert_near(
        translation(&app, link) - translation(&app, root),
        Vec3::X,
        0.001,
    );
    assert!(get::<LinearVelocity>(&app, link).0.y < -1.0);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn readback_preserves_the_local_pose_with_a_moving_bevy_parent() {
    let mut app = test_app();
    let root = app
        .world_mut()
        .spawn((Articulation::default(), Transform::from_xyz(0.0, 4.0, 0.0)))
        .id();
    let link = app
        .world_mut()
        .spawn((ArticulationLink(root), ChildOf(root), offset_joint(Vec3::X)))
        .id();

    step(&mut app, 16);

    assert!(translation(&app, root).y < 3.8);
    assert_near(translation(&app, link), Vec3::X, 0.001);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn invalid_joint_and_drive_configuration_can_be_corrected() {
    let mut app = weightless_app();
    let root = app.world_mut().spawn(fixed_base()).id();
    let link = app
        .world_mut()
        .spawn((
            ArticulationLink(root),
            ArticulationJoint::prismatic().with_motion(D6Axis::Y, D6Motion::Free),
            drive(D6Axis::Twist, 1.0),
        ))
        .id();
    step(&mut app, 1);
    assert!(
        get::<PhysicsError>(&app, link)
            .message
            .contains("create articulation")
    );
    assert!(!has::<ArticulationJointState>(&app, link));

    app.world_mut()
        .entity_mut(link)
        .insert(ArticulationJoint::prismatic());
    step(&mut app, 1);
    assert!(
        get::<PhysicsError>(&app, link)
            .message
            .contains("articulation drives")
    );

    app.world_mut()
        .entity_mut(link)
        .insert(drive(D6Axis::X, 0.5));
    step(&mut app, 100);
    assert!((coordinate(&app, link, D6Axis::X) - 0.5).abs() < 0.015);
    assert!(!has::<PhysicsError>(&app, link));
    assert_eq!(stats(&app).physx_reports, 0);
}
