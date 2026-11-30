//! Headless tests for aggregates.

mod common;

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

fn ground(app: &mut App) {
    app.world_mut().spawn((
        Collider::cuboid(40.0, 1.0, 40.0),
        Transform::from_xyz(0.0, -0.5, 0.0),
    ));
}

/// A box resting on the ground with another box dropped onto it, both children of
/// `parent`. Returns the top box.
fn stack(app: &mut App, parent: Entity, x: f32) -> Entity {
    let block = |y: f32| {
        (
            RigidBody::Dynamic,
            Collider::cuboid(1.0, 1.0, 1.0),
            Transform::from_xyz(x, y, 0.0),
            ChildOf(parent),
        )
    };
    app.world_mut().spawn(block(0.5));
    app.world_mut().spawn(block(2.0)).id()
}

#[test]
fn members_collide_with_each_other_only_with_self_collision() {
    let mut app = test_app();
    ground(&mut app);
    let apart = app.world_mut().spawn(PhysicsAggregate::default()).id();
    let together = app
        .world_mut()
        .spawn(PhysicsAggregate {
            self_collision: true,
        })
        .id();
    let plain = app.world_mut().spawn(Transform::default()).id();
    let through = stack(&mut app, apart, -4.0);
    let on_top = stack(&mut app, together, 0.0);
    let on_plain = stack(&mut app, plain, 4.0);
    step(&mut app, 90);
    // The top box falls through its partner onto the ground.
    assert!((translation(&app, through).y - 0.5).abs() < 0.05);
    assert!((translation(&app, on_top).y - 1.5).abs() < 0.05);
    assert!((translation(&app, on_plain).y - 1.5).abs() < 0.05);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn membership_follows_the_hierarchy_and_the_component() {
    let mut app = test_app();
    ground(&mut app);
    let ragdoll = app.world_mut().spawn(PhysicsAggregate::default()).id();
    let lower = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::cuboid(1.0, 1.0, 1.0),
            Transform::from_xyz(0.0, 0.5, 0.0),
            ChildOf(ragdoll),
        ))
        .id();
    // Not a member yet: it lands on the lower box.
    let upper = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::cuboid(1.0, 1.0, 1.0),
            Transform::from_xyz(0.3, 1.5, 0.0),
        ))
        .id();
    step(&mut app, 30);
    assert!((translation(&app, upper).y - 1.5).abs() < 0.05);

    // Joining the hierarchy drops it through the lower box.
    app.world_mut().entity_mut(upper).insert(ChildOf(ragdoll));
    step(&mut app, 60);
    assert!((translation(&app, upper).y - 0.5).abs() < 0.05);

    // Turning on self-collision rebuilds the aggregate, which pushes them apart.
    app.world_mut()
        .entity_mut(ragdoll)
        .insert(PhysicsAggregate {
            self_collision: true,
        });
    step(&mut app, 120);
    let gap = translation(&app, upper).distance(translation(&app, lower));
    assert!(gap > 0.95, "{gap}");
    assert!(!has::<PhysicsError>(&app, ragdoll));

    // Removing the component dissolves the aggregate and keeps the bodies.
    app.world_mut()
        .entity_mut(ragdoll)
        .remove::<PhysicsAggregate>();
    step(&mut app, 2);
    assert!(has::<ColliderOf>(&app, upper));
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn aggregates_grow_and_members_return_after_being_disabled() {
    let mut app = weightless_app();
    let swarm = app.world_mut().spawn(PhysicsAggregate::default()).id();
    // All bodies overlap; without self-collision nothing pushes them apart.
    // Two shapes each: a sphere and a capsule on a child entity.
    let body = |app: &mut App| {
        let body = app
            .world_mut()
            .spawn((RigidBody::Dynamic, Collider::sphere(0.5), ChildOf(swarm)))
            .id();
        app.world_mut()
            .spawn((Collider::capsule(0.2, 1.0), ChildOf(body)));
        body
    };
    let first = body(&mut app);
    step(&mut app, 2);
    let many: Vec<Entity> = (0..40).map(|_| body(&mut app)).collect();
    step(&mut app, 30);
    for &entity in many.iter().chain([&first]) {
        assert!(translation(&app, entity).length() < 1e-3);
    }

    // A disabled body leaves the aggregate and rejoins when enabled again.
    app.world_mut().entity_mut(first).insert(RigidBodyDisabled);
    step(&mut app, 2);
    app.world_mut()
        .entity_mut(first)
        .remove::<RigidBodyDisabled>();
    step(&mut app, 30);
    assert!(translation(&app, first).length() < 1e-3);
    assert!(!has::<PhysicsError>(&app, swarm));
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn nested_aggregates_and_articulations_keep_their_own_bodies() {
    let mut app = weightless_app();
    let outer = app.world_mut().spawn(PhysicsAggregate::default()).id();
    let inner = app
        .world_mut()
        .spawn((
            PhysicsAggregate {
                self_collision: true,
            },
            ChildOf(outer),
        ))
        .id();
    let ball = |app: &mut App, parent: Entity, x: f32, vx: f32| {
        app.world_mut()
            .spawn((
                RigidBody::Dynamic,
                Collider::sphere(0.5),
                Transform::from_xyz(x, 0.0, 0.0),
                LinearVelocity(Vec3::X * vx),
                ChildOf(parent),
            ))
            .id()
    };
    // Two balls in the inner aggregate meet head-on.
    let left = ball(&mut app, inner, -2.0, 4.0);
    ball(&mut app, inner, 2.0, -4.0);
    // An articulation under the outer aggregate is not a member.
    app.world_mut().spawn((
        Articulation::default(),
        Collider::sphere(0.5),
        Transform::from_xyz(0.0, 5.0, 0.0),
        ChildOf(outer),
    ));
    step(&mut app, 60);
    // Without restitution, they stop where they meet.
    assert_near(translation(&app, left), Vec3::NEG_X * 0.5, 0.01);
    assert!(!has::<PhysicsError>(&app, outer));
    assert_eq!(stats(&app).physx_reports, 0);
}
