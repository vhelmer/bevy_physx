//! Rigid bodies: creation, motion, type changes, removal and hierarchy.

mod common;

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

const G: f32 = 9.81;

#[test]
fn free_fall_matches_semi_implicit_euler() {
    let mut app = test_app();
    let ball = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(0.0, 10.0, 0.0),
        ))
        .id();

    // The body is created in the first step after spawning, and that step simulates.
    let n = 32;
    step(&mut app, n);

    let dt = FIXED_DT as f32;
    let n = n as f32;
    let expected_y = 10.0 - G * dt * dt * n * (n + 1.0) / 2.0;
    assert_near(
        translation(&app, ball),
        Vec3::new(0.0, expected_y, 0.0),
        1e-3,
    );
    assert_near(
        get::<LinearVelocity>(&app, ball).0,
        Vec3::new(0.0, -G * n * dt, 0.0),
        1e-3,
    );
    assert_eq!(stats(&app).active_bodies, 1);
    assert_eq!(get::<ColliderOf>(&app, ball).body(), ball);
}

#[test]
fn ball_comes_to_rest_on_the_ground() {
    let mut app = test_app();
    app.world_mut().spawn(Collider::half_space(Dir3::Y));
    let ball = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(0.0, 2.0, 0.0),
        ))
        .id();

    step(&mut app, 192);

    assert_near(translation(&app, ball), Vec3::new(0.0, 0.5, 0.0), 0.02);
    assert!(get::<LinearVelocity>(&app, ball).length() < 0.05);
    assert_eq!(stats(&app).rigid_actors, 2);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn despawning_releases_the_body() {
    let mut app = test_app();
    let ball = app
        .world_mut()
        .spawn((RigidBody::Dynamic, Collider::sphere(0.5)))
        .id();
    step(&mut app, 1);
    assert_eq!(stats(&app).rigid_actors, 1);

    app.world_mut().despawn(ball);
    step(&mut app, 1);
    assert_eq!(stats(&app).rigid_actors, 0);
}

#[test]
fn a_body_spawned_and_despawned_before_a_step_is_never_created() {
    let mut app = test_app();
    let ball = app
        .world_mut()
        .spawn((RigidBody::Dynamic, Collider::sphere(0.5)))
        .id();
    app.world_mut().despawn(ball);
    step(&mut app, 1);
    assert_eq!(stats(&app).rigid_actors, 0);
}

#[test]
fn removing_the_rigid_body_leaves_a_static_collider() {
    let mut app = test_app();
    let entity = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(0.0, 5.0, 0.0),
        ))
        .id();
    step(&mut app, 8);
    app.world_mut().entity_mut(entity).remove::<RigidBody>();
    step(&mut app, 1);
    let at = translation(&app, entity);

    step(&mut app, 16);

    assert_eq!(translation(&app, entity), at);
    assert_eq!(stats(&app).rigid_actors, 1);
    assert_eq!(get::<ColliderOf>(&app, entity).body(), entity);
}

#[test]
fn body_type_can_change() {
    let mut app = test_app();
    let body = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(0.0, 10.0, 0.0),
        ))
        .id();
    step(&mut app, 8);

    // Dynamic -> static, by replacing the component.
    app.world_mut().entity_mut(body).insert(RigidBody::Static);
    step(&mut app, 1);
    let frozen = translation(&app, body);
    step(&mut app, 8);
    assert_eq!(translation(&app, body), frozen);

    // Static -> kinematic, by mutating it in place; kinematic bodies follow Transform.
    *app.world_mut().get_mut::<RigidBody>(body).unwrap() = RigidBody::Kinematic;
    app.world_mut()
        .get_mut::<Transform>(body)
        .unwrap()
        .translation = Vec3::new(3.0, 3.0, 3.0);
    step(&mut app, 2);
    assert_near(translation(&app, body), Vec3::new(3.0, 3.0, 3.0), 1e-4);

    // Kinematic -> dynamic: falls again.
    app.world_mut().entity_mut(body).insert(RigidBody::Dynamic);
    step(&mut app, 8);
    assert!(translation(&app, body).y < 3.0 - 0.05);
    assert_eq!(stats(&app).rigid_actors, 1);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn kinematic_bodies_are_not_affected_by_gravity() {
    let mut app = test_app();
    let body = app
        .world_mut()
        .spawn((
            RigidBody::Kinematic,
            Collider::sphere(0.5),
            Transform::from_xyz(0.0, 1.0, 0.0),
        ))
        .id();
    step(&mut app, 16);
    assert_eq!(translation(&app, body), Vec3::new(0.0, 1.0, 0.0));
}

#[test]
fn changing_the_transform_teleports_a_dynamic_body() {
    let mut app = test_app();
    let body = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(0.0, 10.0, 0.0),
        ))
        .id();
    step(&mut app, 4);

    app.world_mut()
        .get_mut::<Transform>(body)
        .unwrap()
        .translation = Vec3::new(5.0, 20.0, 0.0);
    step(&mut app, 1);

    let at = translation(&app, body);
    assert_eq!(at.x, 5.0);
    assert!((20.0 - at.y) < 0.1, "{at}");
}

#[test]
fn setting_the_velocity_moves_the_body() {
    let mut app = weightless_app();
    let body = app
        .world_mut()
        .spawn((RigidBody::Dynamic, Collider::sphere(0.5)))
        .id();
    step(&mut app, 1);

    app.world_mut().get_mut::<LinearVelocity>(body).unwrap().0 = Vec3::new(1.0, 0.0, 0.0);
    app.world_mut().get_mut::<AngularVelocity>(body).unwrap().0 = Vec3::new(0.0, 1.0, 0.0);
    step(&mut app, 64);

    assert_near(translation(&app, body), Vec3::new(1.0, 0.0, 0.0), 1e-3);
    let (axis, angle) = get::<Transform>(&app, body).rotation.to_axis_angle();
    assert_near(axis, Vec3::Y, 1e-3);
    assert!((angle - 1.0).abs() < 1e-2, "angle {angle}");
    assert_near(get::<LinearVelocity>(&app, body).0, Vec3::X, 1e-4);
}

#[test]
fn a_body_with_a_parent_keeps_a_local_transform() {
    let mut app = weightless_app();
    let parent = app
        .world_mut()
        .spawn(Transform::from_xyz(10.0, 0.0, 0.0))
        .id();
    let body = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(0.0, 5.0, 0.0),
            LinearVelocity(Vec3::X),
            ChildOf(parent),
        ))
        .id();

    step(&mut app, 64);

    // One unit along world X, expressed relative to the parent.
    assert_near(translation(&app, body), Vec3::new(1.0, 5.0, 0.0), 1e-3);
}

#[test]
fn reparenting_a_body_moves_it_with_its_new_parent() {
    let mut app = weightless_app();
    let parent = app
        .world_mut()
        .spawn(Transform::from_xyz(0.0, 7.0, 0.0))
        .id();
    let body = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(1.0, 0.0, 0.0),
        ))
        .id();
    step(&mut app, 1);
    app.world_mut().entity_mut(body).insert(ChildOf(parent));
    // Let Bevy propagate GlobalTransform, then check what physics did.
    step(&mut app, 2);

    assert_near(translation(&app, body), Vec3::new(1.0, 0.0, 0.0), 1e-4);
    app.update();
    let world = app
        .world()
        .get::<GlobalTransform>(body)
        .unwrap()
        .translation();
    assert_near(world, Vec3::new(1.0, 7.0, 0.0), 1e-4);
}

#[test]
fn kinematic_bodies_push_dynamic_ones() {
    let mut app = weightless_app();
    let pusher = app
        .world_mut()
        .spawn((RigidBody::Kinematic, Collider::cuboid(1.0, 1.0, 1.0)))
        .id();
    let ball = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(1.5, 0.0, 0.0),
        ))
        .id();
    step(&mut app, 1);

    for i in 1..=32 {
        app.world_mut()
            .get_mut::<Transform>(pusher)
            .unwrap()
            .translation
            .x = i as f32 * 0.05;
        step(&mut app, 1);
    }

    assert_near(translation(&app, pusher), Vec3::new(1.6, 0.0, 0.0), 1e-4);
    assert!(
        translation(&app, ball).x > 2.0,
        "{}",
        translation(&app, ball)
    );
}
