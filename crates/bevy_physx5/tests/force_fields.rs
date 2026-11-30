//! Headless tests for force fields.

mod common;

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

/// A cubic field of side 4 centred at `center`.
fn field(app: &mut App, field: ForceField, center: Vec3) -> Entity {
    app.world_mut()
        .spawn((
            field,
            Collider::cuboid(4.0, 4.0, 4.0),
            Transform::from_translation(center),
        ))
        .id()
}

fn ball(app: &mut App, position: Vec3, velocity: Vec3) -> Entity {
    app.world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.25),
            Mass(2.0),
            Transform::from_translation(position),
            LinearVelocity(velocity),
        ))
        .id()
}

#[test]
fn directional_fields_push_only_the_bodies_inside() {
    let mut app = weightless_app();
    field(&mut app, ForceField::directional(Vec3::Y * 4.0), Vec3::ZERO);
    let inside = ball(&mut app, Vec3::ZERO, Vec3::ZERO);
    let outside = ball(&mut app, Vec3::X * 10.0, Vec3::ZERO);
    step(&mut app, 31);
    // 4 N on 2 kg, for about half a second.
    let speed = get::<LinearVelocity>(&app, inside).y;
    assert!((speed - 1.0).abs() < 0.1, "{speed}");
    assert_eq!(get::<LinearVelocity>(&app, outside).0, Vec3::ZERO);

    // As an acceleration, the mass does not matter.
    let mut app = weightless_app();
    let lift = ForceField::directional(Vec3::Y * 4.0).as_acceleration();
    field(&mut app, lift, Vec3::ZERO);
    let inside = ball(&mut app, Vec3::ZERO, Vec3::ZERO);
    step(&mut app, 31);
    let speed = get::<LinearVelocity>(&app, inside).y;
    assert!((speed - 2.0).abs() < 0.2, "{speed}");
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn a_body_stops_accelerating_when_it_leaves_the_field() {
    let mut app = weightless_app();
    let push = ForceField::directional(Vec3::X * 20.0).as_acceleration();
    field(&mut app, push, Vec3::ZERO);
    let body = ball(&mut app, Vec3::new(-1.5, 0.0, 0.0), Vec3::ZERO);
    step(&mut app, 60);
    let x = translation(&app, body).x;
    assert!(x > 3.0, "left the field: {x}");
    let speed = get::<LinearVelocity>(&app, body).x;
    step(&mut app, 30);
    assert_eq!(get::<LinearVelocity>(&app, body).x, speed);
}

#[test]
fn local_fields_turn_with_their_entity() {
    let mut app = weightless_app();
    let wind = app
        .world_mut()
        .spawn((
            ForceField::local(Vec3::Y * 4.0).as_acceleration(),
            Collider::cuboid(4.0, 4.0, 4.0),
            Transform::from_rotation(Quat::from_rotation_z(std::f32::consts::FRAC_PI_2)),
        ))
        .id();
    let body = ball(&mut app, Vec3::ZERO, Vec3::ZERO);
    step(&mut app, 20);
    let velocity = get::<LinearVelocity>(&app, body).0;
    assert!(velocity.x < -1.0 && velocity.y.abs() < 1e-3, "{velocity}");
    assert!(has::<Sensor>(&app, wind));
}

#[test]
fn point_fields_attract_or_repel() {
    let mut app = weightless_app();
    field(
        &mut app,
        ForceField::point(-6.0).as_acceleration(),
        Vec3::ZERO,
    );
    field(
        &mut app,
        ForceField::point(6.0).as_acceleration(),
        Vec3::X * 10.0,
    );
    let attracted = ball(&mut app, Vec3::new(1.0, 1.0, 0.0), Vec3::ZERO);
    let repelled = ball(&mut app, Vec3::new(11.0, 0.0, 0.0), Vec3::ZERO);
    step(&mut app, 10);
    let toward = get::<LinearVelocity>(&app, attracted).0;
    assert!(
        toward.angle_between(Vec3::new(-1.0, -1.0, 0.0)) < 0.05,
        "{toward}"
    );
    assert!(get::<LinearVelocity>(&app, repelled).x > 0.5);
}

#[test]
fn drag_and_damping_slow_bodies_down() {
    let mut app = weightless_app();
    field(
        &mut app,
        ForceField::drag(0.5).as_acceleration(),
        Vec3::ZERO,
    );
    field(
        &mut app,
        ForceField::damping(1.0, 2.0).as_acceleration(),
        Vec3::X * 10.0,
    );
    let dragged = ball(&mut app, Vec3::ZERO, Vec3::Z * 2.0);
    let damped = ball(&mut app, Vec3::X * 10.0, Vec3::Z * 2.0);
    app.world_mut()
        .entity_mut(damped)
        .insert(AngularVelocity(Vec3::Y * 3.0));
    let free = ball(&mut app, Vec3::X * -10.0, Vec3::Z * 2.0);
    step(&mut app, 30);
    // dv/dt = -0.5 v², so v = 2 / (1 + t) after about half a second.
    let speed = get::<LinearVelocity>(&app, dragged).z;
    assert!((speed - 2.0 / 1.5).abs() < 0.1, "{speed}");
    // dv/dt = -v, so v = 2 e^-t; the spin decays twice as fast.
    let speed = get::<LinearVelocity>(&app, damped).z;
    assert!((speed - 2.0 * (-0.5f32).exp()).abs() < 0.1, "{speed}");
    let spin = get::<AngularVelocity>(&app, damped).y;
    assert!((spin - 3.0 * (-1.0f32).exp()).abs() < 0.15, "{spin}");
    assert_eq!(get::<LinearVelocity>(&app, free).z, 2.0);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn a_field_on_a_body_ignores_that_body_and_counts_each_body_once() {
    let mut app = weightless_app();
    // A body carrying its own field, which must not push the carrier.
    let carrier = app
        .world_mut()
        .spawn((RigidBody::Dynamic, Collider::sphere(0.25), Mass(2.0)))
        .id();
    app.world_mut().spawn((
        ForceField::directional(Vec3::Y * 4.0),
        Collider::cuboid(4.0, 4.0, 4.0),
        ChildOf(carrier),
    ));
    // A body with two colliders inside the field.
    let twin = ball(&mut app, Vec3::X, Vec3::ZERO);
    app.world_mut().spawn((
        Collider::sphere(0.25),
        Transform::from_xyz(0.0, 0.5, 0.0),
        ChildOf(twin),
    ));
    step(&mut app, 31);
    assert_eq!(get::<LinearVelocity>(&app, carrier).0, Vec3::ZERO);
    // 4 N on 2 kg once, not twice, for about half a second.
    let speed = get::<LinearVelocity>(&app, twin).y;
    assert!((speed - 1.0).abs() < 0.1, "{speed}");
}
