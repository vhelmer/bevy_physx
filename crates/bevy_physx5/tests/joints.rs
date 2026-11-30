//! Headless tests for rigid-body joints.

mod common;

use bevy::math::Isometry3d;
use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

fn anchor_and_ball(app: &mut App) -> (Entity, Entity) {
    let anchor = app.world_mut().spawn(RigidBody::Static).id();
    let body = app
        .world_mut()
        .spawn((RigidBody::Dynamic, Collider::sphere(0.25)))
        .id();
    (anchor, body)
}

fn suspended_body(app: &mut App) -> Entity {
    app.world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.25),
            Transform::from_xyz(0.0, -2.0, 0.0),
        ))
        .id()
}

fn suspension(anchor: Entity, body: Entity) -> FixedJoint {
    FixedJoint::new(anchor, body).with_local_frames(
        Isometry3d::from_translation(Vec3::NEG_Y * 2.0),
        Isometry3d::IDENTITY,
    )
}

#[test]
fn fixed_joint_holds_the_position_and_orientation_of_its_frames() {
    let mut app = test_app();
    let anchor = app.world_mut().spawn(RigidBody::Static).id();
    let body = suspended_body(&mut app);
    app.world_mut()
        .entity_mut(body)
        .insert(ConstantTorque(Vec3::X * 0.1));
    let rotation = Quat::from_rotation_z(0.4);
    let local_offset = Vec3::X * 0.3;
    let local_rotation = Quat::from_rotation_y(0.25);
    app.world_mut()
        .spawn(suspension(anchor, body).with_local_frames(
            Isometry3d::new(
                Vec3::NEG_Y * 2.0 + rotation * local_offset,
                rotation * local_rotation,
            ),
            Isometry3d::new(local_offset, local_rotation),
        ));

    step(&mut app, 64);

    let transform = get::<Transform>(&app, body);
    assert_near(transform.translation, Vec3::NEG_Y * 2.0, 0.01);
    assert!(transform.rotation.abs_diff_eq(rotation, 0.01));
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn joint_waits_for_an_explicit_body_and_releases_when_it_is_removed() {
    let mut app = test_app();
    let anchor = app.world_mut().spawn(Collider::sphere(0.25)).id();
    let body = suspended_body(&mut app);
    let joint = app.world_mut().spawn(suspension(anchor, body)).id();

    step(&mut app, 32);
    assert!(translation(&app, body).y < -2.5);
    assert!(!has::<PhysicsError>(&app, joint));

    app.world_mut().entity_mut(anchor).insert(RigidBody::Static);
    step(&mut app, 128);
    assert_near(translation(&app, body), Vec3::NEG_Y * 2.0, 0.01);
    assert!(has::<Sleeping>(&app, body));

    app.world_mut()
        .entity_mut(anchor)
        .insert(Transform::from_translation(Vec3::X));
    step(&mut app, 128);
    assert_near(translation(&app, body), Vec3::X + Vec3::NEG_Y * 2.0, 0.01);
    assert!(has::<Sleeping>(&app, body));

    app.world_mut().entity_mut(anchor).remove::<RigidBody>();
    step(&mut app, 32);
    assert!(has::<ColliderOf>(&app, anchor));
    assert!(translation(&app, body).y < -2.5);
    assert!(!has::<PhysicsError>(&app, joint));
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn invalid_joints_report_errors_and_recover() {
    let mut app = test_app();
    let anchor = app.world_mut().spawn(RigidBody::Static).id();
    let other = app.world_mut().spawn(RigidBody::Static).id();
    let joint = app.world_mut().spawn(FixedJoint::new(anchor, anchor)).id();

    step(&mut app, 1);
    assert!(
        get::<PhysicsError>(&app, joint)
            .message
            .contains("distinct")
    );

    let mut fixed = FixedJoint::new(anchor, other);
    fixed.local_frame1.rotation = Quat::from_xyzw(0.0, 0.0, 0.0, 0.0);
    app.world_mut().entity_mut(joint).insert(fixed);
    step(&mut app, 1);
    assert!(
        get::<PhysicsError>(&app, joint)
            .message
            .contains("rotation")
    );

    app.world_mut()
        .entity_mut(joint)
        .insert(FixedJoint::new(anchor, other).with_break_force(f32::INFINITY, 1.0));
    step(&mut app, 1);
    assert!(get::<PhysicsError>(&app, joint).message.contains("finite"));

    app.world_mut()
        .entity_mut(joint)
        .insert(FixedJoint::new(anchor, other));
    step(&mut app, 1);
    assert!(has::<PhysicsError>(&app, joint));

    app.world_mut()
        .entity_mut(other)
        .insert((RigidBody::Dynamic, Collider::sphere(0.25)));
    step(&mut app, 32);
    assert!(!has::<PhysicsError>(&app, joint));
    assert_near(translation(&app, other), Vec3::ZERO, 0.01);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[derive(Resource, Default)]
struct ObservedBreaks(Vec<JointBroken>);

#[test]
fn broken_joint_reports_once_and_can_be_rearmed() {
    let mut app = test_app();
    record::<JointBroken>(&mut app);
    app.init_resource::<ObservedBreaks>();
    let anchor = app.world_mut().spawn(RigidBody::Static).id();
    let body = suspended_body(&mut app);
    let joint = app
        .world_mut()
        .spawn(suspension(anchor, body).with_break_force(0.01, f32::MAX))
        .observe(
            |event: On<JointBroken>, mut observed: ResMut<ObservedBreaks>| {
                observed.0.push(*event);
            },
        )
        .id();

    step(&mut app, 32);
    let event = JointBroken {
        joint,
        body1: anchor,
        body2: body,
    };
    assert_eq!(take::<JointBroken>(&mut app), [event]);
    assert_eq!(app.world().resource::<ObservedBreaks>().0, [event]);
    assert!(translation(&app, body).y < -2.5);

    // A recreated actor must not rearm a broken joint.
    app.world_mut()
        .entity_mut(anchor)
        .insert(RigidBody::Kinematic);
    step(&mut app, 16);
    assert!(translation(&app, body).y < -4.0);
    assert!(take::<JointBroken>(&mut app).is_empty());

    app.world_mut()
        .entity_mut(joint)
        .insert(suspension(anchor, body));
    step(&mut app, 128);
    assert_near(translation(&app, body), Vec3::NEG_Y * 2.0, 0.01);
    assert!(take::<JointBroken>(&mut app).is_empty());
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn torque_alone_can_break_a_fixed_joint() {
    let mut app = weightless_app();
    record::<JointBroken>(&mut app);
    let anchor = app.world_mut().spawn(RigidBody::Static).id();
    let body = suspended_body(&mut app);
    let joint = app
        .world_mut()
        .spawn(suspension(anchor, body).with_break_force(f32::MAX, 0.01))
        .id();
    app.world_mut()
        .entity_mut(body)
        .insert(ConstantTorque(Vec3::X));

    step(&mut app, 8);

    assert_eq!(
        take::<JointBroken>(&mut app),
        [JointBroken {
            joint,
            body1: anchor,
            body2: body
        }],
    );
}

#[test]
fn revolute_motor_respects_its_angular_limit() {
    let mut app = weightless_app();
    let (anchor, body) = anchor_and_ball(&mut app);
    let mut joint = RevoluteJoint::new(anchor, body);
    joint.limit = Some(JointLimit::new(-0.25, 0.5));
    joint.drive = Some(RevoluteDrive {
        velocity: 2.0,
        torque_limit: 1.0,
        free_spin: false,
    });
    app.world_mut().spawn(joint);

    step(&mut app, 8);
    let rotation = get::<Transform>(&app, body).rotation.to_scaled_axis();
    assert!((0.12..0.4).contains(&rotation.x), "{rotation}");

    step(&mut app, 64);
    assert_near(translation(&app, body), Vec3::ZERO, 0.01);
    let rotation = get::<Transform>(&app, body).rotation.to_scaled_axis();
    assert_near(rotation, Vec3::X * 0.5, 0.02);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn prismatic_joint_slides_along_its_local_axis_and_stops_at_the_limit() {
    let mut app = weightless_app();
    let (anchor, body) = anchor_and_ball(&mut app);
    let frame = Isometry3d::from_rotation(Quat::from_rotation_z(std::f32::consts::FRAC_PI_2));
    let mut joint = PrismaticJoint::new(anchor, body).with_local_frames(frame, frame);
    joint.limit = Some(JointLimit::new(-0.5, 0.75));
    app.world_mut().spawn(joint);
    app.world_mut()
        .entity_mut(body)
        .insert((ConstantForce(Vec3::ONE), ConstantTorque(Vec3::X)));

    step(&mut app, 64);

    let transform = get::<Transform>(&app, body);
    assert_near(transform.translation, Vec3::Y * 0.75, 0.015);
    assert!(transform.rotation.abs_diff_eq(Quat::IDENTITY, 0.015));
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn spherical_joint_holds_the_anchor_and_limits_swing() {
    let mut app = weightless_app();
    let (anchor, body) = anchor_and_ball(&mut app);
    let mut joint = SphericalJoint::new(anchor, body);
    joint.cone = Some(SwingCone {
        y_angle: 0.35,
        z_angle: 0.55,
    });
    app.world_mut().spawn(joint);
    app.world_mut()
        .entity_mut(body)
        .insert((ConstantForce(Vec3::Z), ConstantTorque(Vec3::Y * 0.05)));

    step(&mut app, 64);

    let transform = get::<Transform>(&app, body);
    assert_near(transform.translation, Vec3::ZERO, 0.015);
    assert_near(transform.rotation.to_scaled_axis(), Vec3::Y * 0.35, 0.03);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn distance_joint_limits_separation_and_can_apply_a_spring() {
    let mut app = test_app();
    let (anchor, body) = anchor_and_ball(&mut app);
    app.world_mut()
        .entity_mut(body)
        .insert((Mass(1.0), Transform::from_xyz(0.0, -0.5, 0.0)));
    let mut joint = DistanceJoint::new(anchor, body);
    joint.min_distance = Some(1.0);
    joint.max_distance = Some(2.0);
    let joint_entity = app.world_mut().spawn(joint).id();

    step(&mut app, 8);
    assert!(translation(&app, body).length() >= 0.99);
    step(&mut app, 96);
    assert_near(translation(&app, body), Vec3::NEG_Y * 2.0, 0.025);

    joint.spring = Some(JointSpring {
        stiffness: 50.0,
        damping: 15.0,
    });
    app.world_mut().entity_mut(joint_entity).insert(joint);
    step(&mut app, 128);
    let stretched = 2.0 + 9.81 / 50.0;
    assert_near(translation(&app, body), Vec3::NEG_Y * stretched, 0.025);
    assert_eq!(stats(&app).physx_reports, 0);
}

fn spring_drive() -> D6Drive {
    D6Drive {
        stiffness: 100.0,
        damping: 20.0,
        force_limit: 100.0,
        acceleration: true,
    }
}

#[test]
fn d6_joint_drives_translation_and_respects_its_limit() {
    let mut app = weightless_app();
    let (anchor, body) = anchor_and_ball(&mut app);
    let mut joint = D6Joint::new(anchor, body)
        .with_motion(D6Axis::X, D6Motion::Limited(JointLimit::new(-0.5, 0.8)))
        .with_drive(D6Axis::X, spring_drive());
    joint.drive_pose = Isometry3d::from_translation(Vec3::X * 0.4);
    let entity = app.world_mut().spawn(joint).id();

    step(&mut app, 100);
    assert_near(translation(&app, body), Vec3::X * 0.4, 0.025);

    joint.drive_pose = Isometry3d::from_translation(Vec3::new(1.5, 2.0, 0.0));
    app.world_mut().entity_mut(entity).insert(joint);
    step(&mut app, 100);
    assert_near(translation(&app, body), Vec3::X * 0.8, 0.025);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn d6_joint_supports_slerp_drive_and_rejects_an_incompatible_axis() {
    let mut app = weightless_app();
    let (anchor, body) = anchor_and_ball(&mut app);
    let mut joint = D6Joint::new(anchor, body)
        .with_motion(D6Axis::Twist, D6Motion::Free)
        .with_motion(D6Axis::SwingZ, D6Motion::Free);
    joint.slerp_drive = Some(spring_drive());
    let target = Quat::from_rotation_z(0.5);
    joint.drive_pose = Isometry3d::from_rotation(target);
    let entity = app.world_mut().spawn(joint).id();

    step(&mut app, 1);
    assert!(has::<PhysicsError>(&app, entity));
    assert_eq!(stats(&app).physx_reports, 0);

    joint = joint.with_motion(D6Axis::SwingY, D6Motion::Free);
    app.world_mut().entity_mut(entity).insert(joint);
    step(&mut app, 100);
    assert!(!has::<PhysicsError>(&app, entity));
    let actual = get::<Transform>(&app, body).rotation;
    assert!(actual.abs_diff_eq(target, 0.02), "{actual}");
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn d6_joint_uses_the_appropriate_limit_for_single_axis_swing() {
    let mut app = weightless_app();
    let (anchor, body) = anchor_and_ball(&mut app);
    let mut joint = D6Joint::new(anchor, body)
        .with_motion(
            D6Axis::SwingY,
            D6Motion::Limited(JointLimit::new(-0.4, 0.4)),
        )
        .with_motion(D6Axis::SwingZ, D6Motion::Free);
    let entity = app.world_mut().spawn(joint).id();
    app.world_mut()
        .entity_mut(body)
        .insert(ConstantTorque(Vec3::Y * 0.05));

    step(&mut app, 64);
    let swing = get::<Transform>(&app, body).rotation.to_scaled_axis();
    assert_near(swing, Vec3::Y * 0.4, 0.03);

    joint.motion[D6Axis::SwingY as usize] = D6Motion::Limited(JointLimit::new(-0.1, 0.2));
    app.world_mut().entity_mut(entity).insert(joint);
    step(&mut app, 1);
    assert!(
        has::<PhysicsError>(&app, entity),
        "dual-cone limits must be symmetric"
    );

    joint.motion[D6Axis::SwingZ as usize] = D6Motion::Locked;
    app.world_mut().entity_mut(entity).insert(joint);
    step(&mut app, 64);
    assert!(!has::<PhysicsError>(&app, entity));
    let swing = get::<Transform>(&app, body).rotation.to_scaled_axis();
    assert_near(swing, Vec3::Y * 0.2, 0.03);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn an_entity_requires_one_joint_component_and_can_recover() {
    let mut app = test_app();
    record::<JointBroken>(&mut app);
    let (anchor, body) = anchor_and_ball(&mut app);
    let joint = app
        .world_mut()
        .spawn((
            FixedJoint::new(anchor, body),
            RevoluteJoint::new(anchor, body).with_break_force(0.01, f32::MAX),
        ))
        .id();

    step(&mut app, 1);
    assert!(
        get::<PhysicsError>(&app, joint)
            .message
            .contains("exactly one")
    );
    app.world_mut().entity_mut(joint).remove::<FixedJoint>();
    step(&mut app, 8);

    assert!(!has::<PhysicsError>(&app, joint));
    assert_eq!(
        take::<JointBroken>(&mut app),
        [JointBroken {
            joint,
            body1: anchor,
            body2: body
        }],
    );
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn joint_collision_lets_the_two_bodies_touch() {
    let mut app = test_app();
    let floor = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            Collider::cuboid(10.0, 1.0, 10.0),
            Transform::from_xyz(0.0, -0.5, 0.0),
        ))
        .id();
    let ball = |app: &mut App, x: f32| {
        app.world_mut()
            .spawn((
                RigidBody::Dynamic,
                Collider::sphere(0.25),
                Transform::from_xyz(x, 1.0, 0.0),
            ))
            .id()
    };
    let (through, resting) = (ball(&mut app, -2.0), ball(&mut app, 2.0));
    let tether = |body| {
        let mut joint = DistanceJoint::new(floor, body);
        joint.max_distance = Some(5.0);
        joint
    };
    app.world_mut().spawn(tether(through));
    let colliding = app
        .world_mut()
        .spawn((tether(resting), JointCollision))
        .id();
    step(&mut app, 90);
    assert!(
        translation(&app, through).y < -3.0,
        "fell through the floor"
    );
    assert!((translation(&app, resting).y - 0.25).abs() < 0.02);

    app.world_mut()
        .entity_mut(colliding)
        .remove::<JointCollision>();
    step(&mut app, 90);
    assert!(
        translation(&app, resting).y < -3.0,
        "the rebuilt joint ignores the floor"
    );
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn joint_force_reports_the_load_on_the_first_body() {
    let mut app = test_app();
    let anchor = app.world_mut().spawn(RigidBody::Static).id();
    let body = suspended_body(&mut app);
    app.world_mut().entity_mut(body).insert(Mass(2.0));
    let joint = app
        .world_mut()
        .spawn((suspension(anchor, body), JointForce::default()))
        .id();
    // A second body: two joints on one body would share its weight in an order that
    // differs between the CPU and GPU solvers.
    let other_anchor = app
        .world_mut()
        .spawn((RigidBody::Static, Transform::from_xyz(5.0, 0.0, 0.0)))
        .id();
    let other = suspended_body(&mut app);
    app.world_mut()
        .entity_mut(other)
        .insert(Transform::from_xyz(5.0, -2.0, 0.0));
    let silent = app.world_mut().spawn(suspension(other_anchor, other)).id();
    step(&mut app, 30);
    let JointForce { force, torque, .. } = get::<JointForce>(&app, joint);
    // The body hangs from the anchor, which the joint pulls down by its weight.
    assert_near(force, Vec3::NEG_Y * 2.0 * 9.81, 0.2);
    assert!(torque.length() < 0.05, "{torque}");
    assert!(!has::<JointForce>(&app, silent), "only on request");

    app.world_mut().despawn(body);
    step(&mut app, 2);
    assert_eq!(get::<JointForce>(&app, joint), JointForce::default());
}

/// Spawns a ball joined to a static anchor at the origin by the joint `make` builds,
/// pushes it with `push` in a weightless world, and returns its final transform.
fn settle<J: Component>(make: impl FnOnce(Entity, Entity) -> J, push: impl Bundle) -> Transform {
    let mut app = weightless_app();
    let (anchor, body) = anchor_and_ball(&mut app);
    let joint = app.world_mut().spawn(make(anchor, body)).id();
    app.world_mut().entity_mut(body).insert(push);
    step(&mut app, 192);
    assert!(!has::<PhysicsError>(&app, joint));
    assert_eq!(stats(&app).physx_reports, 0);
    get::<Transform>(&app, body)
}

#[test]
fn soft_limits_give_way_like_springs() {
    // The ball (radius 0.25, density 1) has inertia 2/5 m r² ≈ 1.64e-3. A torque of
    // 0.01 against a soft limit of stiffness 0.05 settles 0.2 rad past it.
    let revolute = |limit: JointLimit| {
        let make = |a, b| {
            let mut joint = RevoluteJoint::new(a, b);
            joint.limit = Some(limit);
            joint
        };
        settle(make, ConstantTorque(Vec3::X * 0.01))
            .rotation
            .to_scaled_axis()
            .x
    };
    let hard = revolute(JointLimit::new(-0.5, 0.5));
    assert!((hard - 0.5).abs() < 0.02, "{hard}");
    let soft = revolute(JointLimit::new(-0.5, 0.5).with_spring(0.05, 0.02));
    assert!((soft - 0.7).abs() < 0.04, "{soft}");

    // A force of 1 against a linear soft limit of stiffness 10 settles 0.1 past it.
    let frame = Isometry3d::from_rotation(Quat::from_rotation_z(std::f32::consts::FRAC_PI_2));
    let slide = settle(
        |a, b| {
            let mut joint = PrismaticJoint::new(a, b).with_local_frames(frame, frame);
            joint.limit = Some(JointLimit::new(-0.5, 0.75).with_spring(10.0, 1.6));
            joint
        },
        ConstantForce(Vec3::Y),
    );
    assert!(
        (slide.translation.y - 0.85).abs() < 0.02,
        "{}",
        slide.translation
    );

    // Soft D6 swing limits, as a cone with the other swing free and as a pyramid:
    // 0.05 / 0.5 = 0.1 past 0.35.
    let swing = JointLimit::new(-0.35, 0.35).with_spring(0.5, 0.06);
    for other in [D6Motion::Free, D6Motion::Limited(swing)] {
        let make = |a, b| {
            D6Joint::new(a, b)
                .with_motion(D6Axis::SwingY, D6Motion::Limited(swing))
                .with_motion(D6Axis::SwingZ, other)
        };
        let angle = settle(make, ConstantTorque(Vec3::Y * 0.05))
            .rotation
            .to_scaled_axis();
        assert_near(angle, Vec3::Y * 0.45, 0.02);
    }

    // Inside its range, a soft limit leaves the joint alone.
    let make = |a, b| {
        D6Joint::new(a, b).with_motion(
            D6Axis::Twist,
            D6Motion::Limited(JointLimit::new(-1.0, 1.0).with_spring(0.5, 0.06)),
        )
    };
    let angle = settle(make, ConstantTorque(Vec3::ZERO))
        .rotation
        .to_scaled_axis();
    assert!(angle.length() < 1e-4, "{angle}");
}

#[test]
fn invalid_limit_springs_report_errors() {
    let mut app = weightless_app();
    // Damping alone would let the joint pass through its limit.
    let (anchor, body) = anchor_and_ball(&mut app);
    let mut revolute = RevoluteJoint::new(anchor, body);
    revolute.limit = Some(JointLimit::new(-0.5, 0.5).with_spring(0.0, 1.0));
    let revolute = app.world_mut().spawn(revolute).id();

    // Different springs on the two swing axes of a D6 joint cannot be represented.
    let (anchor, body) = anchor_and_ball(&mut app);
    let hard = JointLimit::new(-0.3, 0.3);
    let d6 = D6Joint::new(anchor, body)
        .with_motion(
            D6Axis::SwingY,
            D6Motion::Limited(hard.with_spring(1.0, 0.1)),
        )
        .with_motion(D6Axis::SwingZ, D6Motion::Limited(hard));
    let d6 = app.world_mut().spawn(d6).id();

    // Articulation limits are always hard.
    let base = Articulation {
        fixed_base: true,
        self_collision: false,
    };
    let root = app.world_mut().spawn((base, Collider::sphere(0.25))).id();
    let mut joint = ArticulationJoint::revolute()
        .with_frames(Isometry3d::from_translation(Vec3::Y), Isometry3d::IDENTITY);
    joint.motion[D6Axis::Twist as usize] = D6Motion::Limited(hard.with_spring(1.0, 0.1));
    let link = app
        .world_mut()
        .spawn((ArticulationLink(root), joint, Collider::sphere(0.25)))
        .id();
    step(&mut app, 1);
    for entity in [revolute, d6, link] {
        assert!(has::<PhysicsError>(&app, entity), "{entity}");
    }
}
