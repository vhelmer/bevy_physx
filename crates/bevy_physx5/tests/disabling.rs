//! Disabled bodies and colliders, query-only and simulation-only colliders, and bodies
//! that start asleep.

mod common;

use std::f32::consts::PI;

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

fn spawn(app: &mut App, bundle: impl Bundle) -> Entity {
    app.world_mut().spawn(bundle).id()
}

fn ball(app: &mut App, y: f32, extra: impl Bundle) -> Entity {
    spawn(
        app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(0.0, y, 0.0),
            extra,
        ),
    )
}

/// The collider a downward ray from high above the origin hits first.
fn hit_from_above(app: &mut App) -> Option<Entity> {
    app.world_mut()
        .run_system_once(|q: SpatialQuery| {
            q.cast_ray(
                Vec3::new(0.0, 50.0, 0.0),
                Dir3::NEG_Y,
                100.0,
                &QueryFilter::default(),
            )
            .map(|hit| hit.collider)
        })
        .expect("the query system runs")
}

fn impulse(app: &mut App, entity: Entity, j: Vec3) {
    app.world_mut().commands().entity(entity).apply_impulse(j);
    app.world_mut().flush();
}

#[test]
fn disabled_bodies_pause_and_resume_where_they_were() {
    let mut app = test_app();
    let body = ball(&mut app, 10.0, ());
    step(&mut app, 20);
    let actors = stats(&app).rigid_actors;

    app.world_mut().entity_mut(body).insert(RigidBodyDisabled);
    step(&mut app, 1);
    let paused_at = translation(&app, body);
    let velocity = get::<LinearVelocity>(&app, body).0;
    assert!(velocity.y < -1.0, "{velocity}");
    step(&mut app, 30);
    assert_eq!(translation(&app, body), paused_at);
    assert_eq!(stats(&app).rigid_actors, actors - 1);
    assert_eq!(hit_from_above(&mut app), None);

    app.world_mut()
        .entity_mut(body)
        .remove::<RigidBodyDisabled>();
    step(&mut app, 1);
    assert_eq!(stats(&app).rigid_actors, actors);
    // It continues with the velocity it had, plus one step of gravity.
    let resumed = get::<LinearVelocity>(&app, body).0;
    assert!(
        (resumed.y - velocity.y).abs() < 0.2,
        "{resumed} vs {velocity}"
    );
    assert!(translation(&app, body).y < paused_at.y);
    assert_eq!(hit_from_above(&mut app), Some(body));
    assert!(!has::<PhysicsError>(&app, body));
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn disabling_the_ground_ends_its_contacts() {
    let mut app = test_app();
    record::<CollisionEnded>(&mut app);
    let ground = spawn(&mut app, (Collider::half_space(Dir3::Y), CollisionEvents));
    let body = ball(&mut app, 0.5, ());
    step(&mut app, 30);
    assert!(translation(&app, body).y > 0.4);
    take::<CollisionEnded>(&mut app);

    // A standalone collider is its own static body, which can be disabled too.
    app.world_mut().entity_mut(ground).insert(RigidBodyDisabled);
    step(&mut app, 30);
    let ended = take::<CollisionEnded>(&mut app);
    assert_eq!(ended.len(), 1, "{ended:?}");
    assert!(translation(&app, body).y < 0.0, "falls through");

    // The disabled ground stays disabled when its shape is rebuilt.
    app.world_mut()
        .entity_mut(ground)
        .insert(Collider::half_space(Dir3::Y));
    let fell_to = translation(&app, body).y;
    step(&mut app, 10);
    assert!(translation(&app, body).y < fell_to);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn commands_for_disabled_bodies_are_dropped() {
    let mut app = weightless_app();
    let dynamic = ball(&mut app, 0.0, RigidBodyDisabled);
    let kinematic = spawn(
        &mut app,
        (
            RigidBody::Kinematic,
            Collider::sphere(0.5),
            Transform::from_xyz(5.0, 0.0, 0.0),
            RigidBodyDisabled,
        ),
    );
    step(&mut app, 2);
    impulse(&mut app, dynamic, Vec3::X * 10.0);
    app.world_mut()
        .entity_mut(dynamic)
        .insert(ConstantForce(Vec3::Y * 10.0));
    let mut commands = app.world_mut().commands();
    commands.entity(dynamic).wake_up().put_to_sleep();
    app.world_mut().flush();
    // A disabled kinematic body teleports instead of moving to a target.
    app.world_mut()
        .get_mut::<Transform>(kinematic)
        .unwrap()
        .translation
        .x = 8.0;
    step(&mut app, 4);
    assert_eq!(translation(&app, dynamic), Vec3::ZERO);
    assert!(!has::<PhysicsError>(&app, dynamic) && !has::<PhysicsError>(&app, kinematic));
    assert_eq!(stats(&app).physx_reports, 0);

    app.world_mut()
        .entity_mut(dynamic)
        .remove::<(RigidBodyDisabled, ConstantForce)>();
    app.world_mut()
        .entity_mut(kinematic)
        .remove::<RigidBodyDisabled>();
    step(&mut app, 2);
    // The impulse was dropped.
    assert_eq!(get::<LinearVelocity>(&app, dynamic).0, Vec3::ZERO);
    assert_eq!(translation(&app, kinematic).x, 8.0);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn articulation_links_cannot_be_disabled() {
    let mut app = weightless_app();
    let root = spawn(
        &mut app,
        (
            Articulation::default(),
            Collider::sphere(0.25),
            RigidBodyDisabled,
        ),
    );
    step(&mut app, 2);
    assert!(has::<PhysicsError>(&app, root));
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn disabled_colliders_take_no_part_until_enabled() {
    let mut app = weightless_app();
    let body = spawn(&mut app, RigidBody::Dynamic);
    let core = spawn(&mut app, (Collider::sphere(1.0), ChildOf(body)));
    let shell = spawn(
        &mut app,
        (
            Collider::cuboid(2.0, 2.0, 2.0),
            Transform::from_xyz(0.0, 0.0, 3.0),
            ChildOf(body),
            ColliderDisabled,
        ),
    );
    step(&mut app, 1);
    assert!(has::<ColliderOf>(&app, core));
    assert!(!has::<ColliderOf>(&app, shell));
    assert_eq!(hit_from_above(&mut app), Some(core));

    // The disabled cube adds no mass: an impulse of 4π/3 gives velocity 1.
    let sphere_mass = 4.0 / 3.0 * PI;
    impulse(&mut app, body, Vec3::X * sphere_mass);
    step(&mut app, 1);
    assert_near(get::<LinearVelocity>(&app, body).0, Vec3::X, 1e-4);

    app.world_mut()
        .entity_mut(shell)
        .remove::<ColliderDisabled>();
    app.world_mut()
        .entity_mut(body)
        .insert(LinearVelocity(Vec3::ZERO));
    step(&mut app, 1);
    assert_eq!(get::<ColliderOf>(&app, shell).body(), body);
    impulse(&mut app, body, Vec3::X * (sphere_mass + 8.0));
    step(&mut app, 1);
    assert_near(get::<LinearVelocity>(&app, body).0, Vec3::X, 1e-3);
}

#[test]
fn query_only_and_simulation_only_colliders() {
    let mut app = test_app();
    let floor = spawn(
        &mut app,
        (
            Collider::cuboid(10.0, 1.0, 10.0),
            Transform::from_xyz(0.0, -0.5, 0.0),
            ExcludeFromQueries,
        ),
    );
    let ghost = spawn(
        &mut app,
        (
            Collider::cuboid(10.0, 1.0, 10.0),
            Transform::from_xyz(0.0, 5.0, 0.0),
            QueryOnly,
        ),
    );
    let body = ball(&mut app, 8.0, ());
    step(&mut app, 120);

    // The ball fell through the query-only box and rests on the floor.
    assert!((translation(&app, body).y - 0.5).abs() < 0.02);
    assert!(has::<ColliderOf>(&app, floor) && has::<ColliderOf>(&app, ghost));
    // Queries see the query-only box first, then the ball, but never the floor.
    assert_eq!(hit_from_above(&mut app), Some(ghost));
    app.world_mut().entity_mut(ghost).despawn();
    step(&mut app, 1);
    assert_eq!(hit_from_above(&mut app), Some(body));
    app.world_mut().entity_mut(body).despawn();
    step(&mut app, 1);
    assert_eq!(hit_from_above(&mut app), None);
}

#[test]
fn query_only_colliders_add_no_mass() {
    let mut app = weightless_app();
    let body = spawn(&mut app, (RigidBody::Dynamic, Collider::sphere(1.0)));
    spawn(
        &mut app,
        (
            Collider::cuboid(2.0, 2.0, 2.0),
            Transform::from_xyz(0.0, 3.0, 0.0),
            ChildOf(body),
            QueryOnly,
        ),
    );
    step(&mut app, 1);
    impulse(&mut app, body, Vec3::X * 4.0 / 3.0 * PI);
    step(&mut app, 1);
    assert_near(get::<LinearVelocity>(&app, body).0, Vec3::X, 1e-4);
}

#[test]
fn conflicting_collider_roles_report_an_error() {
    let mut app = test_app();
    let both = spawn(
        &mut app,
        (Collider::sphere(1.0), QueryOnly, ExcludeFromQueries),
    );
    let sensor = spawn(
        &mut app,
        (
            Collider::sphere(1.0),
            Transform::from_xyz(5.0, 0.0, 0.0),
            Sensor,
            QueryOnly,
        ),
    );
    step(&mut app, 1);
    assert!(has::<PhysicsError>(&app, both) && has::<PhysicsError>(&app, sensor));
    app.world_mut().entity_mut(both).remove::<QueryOnly>();
    app.world_mut().entity_mut(sensor).remove::<QueryOnly>();
    step(&mut app, 1);
    assert!(!has::<PhysicsError>(&app, both) && !has::<PhysicsError>(&app, sensor));
}

#[test]
fn bodies_spawned_sleeping_start_asleep() {
    let mut app = test_app();
    let sleeper = ball(&mut app, 10.0, Sleeping);
    let awake = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(5.0, 10.0, 0.0),
        ),
    );
    step(&mut app, 30);
    assert!(has::<Sleeping>(&app, sleeper));
    assert_eq!(translation(&app, sleeper).y, 10.0);
    assert!(translation(&app, awake).y < 9.0);

    app.world_mut().commands().entity(sleeper).wake_up();
    app.world_mut().flush();
    step(&mut app, 10);
    assert!(!has::<Sleeping>(&app, sleeper));
    assert!(translation(&app, sleeper).y < 10.0);
}

#[test]
fn joints_of_disabled_bodies_resume_with_them() {
    let mut app = test_app();
    let anchor = spawn(
        &mut app,
        (
            RigidBody::Static,
            Collider::sphere(0.1),
            Transform::from_xyz(0.0, 5.0, 0.0),
        ),
    );
    let held = ball(&mut app, 5.0, ());
    spawn(&mut app, FixedJoint::new(anchor, held));
    step(&mut app, 10);
    app.world_mut().entity_mut(held).insert(RigidBodyDisabled);
    // A joint created while its body is disabled waits for it.
    let late = ball(&mut app, 5.0, RigidBodyDisabled);
    app.world_mut()
        .entity_mut(late)
        .insert(Transform::from_xyz(3.0, 5.0, 0.0));
    let late_anchor = spawn(
        &mut app,
        (
            RigidBody::Static,
            Collider::sphere(0.1),
            Transform::from_xyz(3.0, 5.0, 0.0),
        ),
    );
    let late_joint = spawn(&mut app, FixedJoint::new(late_anchor, late));
    step(&mut app, 10);
    assert!(!has::<PhysicsError>(&app, late_joint));
    for body in [held, late] {
        app.world_mut()
            .entity_mut(body)
            .remove::<RigidBodyDisabled>();
    }
    step(&mut app, 60);
    assert!((translation(&app, held).y - 5.0).abs() < 0.05);
    assert!((translation(&app, late).y - 5.0).abs() < 0.05);
    assert_eq!(stats(&app).physx_reports, 0);
}
