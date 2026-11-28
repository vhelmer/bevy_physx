//! Collision events, sensors, contact reports and `CollidingEntities`.

mod common;

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

const DT: f32 = FIXED_DT as f32;

fn spawn(app: &mut App, bundle: impl Bundle) -> Entity {
    app.world_mut().spawn(bundle).id()
}

/// A static ground box whose top face is at y = 0.
fn ground(app: &mut App) -> Entity {
    spawn(
        app,
        (
            Collider::cuboid(20.0, 1.0, 20.0),
            Transform::from_xyz(0.0, -0.5, 0.0),
        ),
    )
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

/// An app recording every physics event.
fn app() -> App {
    let mut app = test_app();
    record::<CollisionStarted>(&mut app);
    record::<CollisionEnded>(&mut app);
    record::<SensorEntered>(&mut app);
    record::<SensorExited>(&mut app);
    record::<ContactsReported>(&mut app);
    app
}

fn pair(a: Entity, b: Entity) -> [Entity; 2] {
    if a < b { [a, b] } else { [b, a] }
}

fn colliders_of(e: &CollisionStarted) -> [Entity; 2] {
    pair(e.collider1, e.collider2)
}

fn kick_up(app: &mut App, entity: Entity) {
    app.world_mut()
        .commands()
        .entity(entity)
        .apply_impulse(Vec3::Y * 10.0);
    app.world_mut().flush();
}

#[test]
fn collisions_start_and_end_once() {
    let mut app = app();
    let ground = ground(&mut app);
    let ball = ball(&mut app, 1.0, CollisionEvents);
    step(&mut app, 64);

    let started = take::<CollisionStarted>(&mut app);
    assert_eq!(started.len(), 1, "{started:?}");
    assert_eq!(colliders_of(&started[0]), pair(ball, ground));
    // Each body belongs to its own collider here.
    let e = started[0];
    assert_eq!((e.body1, e.body2), (e.collider1, e.collider2));
    assert!(take::<CollisionEnded>(&mut app).is_empty());

    kick_up(&mut app, ball);
    step(&mut app, 8);
    let ended = take::<CollisionEnded>(&mut app);
    assert_eq!(ended.len(), 1, "{ended:?}");
    assert_eq!(
        pair(ended[0].collider1, ended[0].collider2),
        pair(ball, ground)
    );
    assert!(take::<CollisionStarted>(&mut app).is_empty());
}

#[test]
fn colliders_without_collision_events_report_nothing() {
    let mut app = app();
    ground(&mut app);
    ball(&mut app, 1.0, ());
    step(&mut app, 64);
    assert!(take::<CollisionStarted>(&mut app).is_empty());
    assert!(take::<ContactsReported>(&mut app).is_empty());
}

#[derive(Resource, Default)]
struct Seen(Vec<(Entity, CollisionStarted)>);

#[test]
fn observers_see_their_collider_first() {
    let mut app = app();
    app.init_resource::<Seen>();
    let ground = ground(&mut app);
    let ball = ball(&mut app, 1.0, CollisionEvents);
    for entity in [ground, ball] {
        app.world_mut().entity_mut(entity).observe(
            move |event: On<CollisionStarted>, mut seen: ResMut<Seen>| {
                seen.0.push((entity, *event));
            },
        );
    }
    step(&mut app, 64);

    let seen = &app.world().resource::<Seen>().0;
    assert_eq!(seen.len(), 2, "{seen:?}");
    for (observer, event) in seen {
        assert_eq!(event.collider1, *observer);
        assert_eq!(event.body1, *observer);
        let other = if *observer == ball { ground } else { ball };
        assert_eq!(event.collider2, other);
    }
}

#[test]
fn colliding_entities_track_touching_colliders() {
    let mut app = app();
    let ground = ground(&mut app);
    let ball = ball(&mut app, 1.0, CollidingEntities::default());
    assert!(has::<CollisionEvents>(&app, ball), "required component");
    step(&mut app, 64);
    assert!(get::<CollidingEntities>(&app, ball).contains(ground));

    kick_up(&mut app, ball);
    step(&mut app, 8);
    assert!(get::<CollidingEntities>(&app, ball).is_empty());
}

#[test]
fn contact_reports_carry_the_resting_weight() {
    let mut app = app();
    let ground = ground(&mut app);
    let ball = ball(&mut app, 0.5, ReportContacts);
    // Settled, but not yet asleep: sleeping pairs report nothing.
    step(&mut app, 12);
    take::<ContactsReported>(&mut app);
    step(&mut app, 1);

    let reports = take::<ContactsReported>(&mut app);
    assert_eq!(reports.len(), 1, "one report per touching pair per step");
    let report = &reports[0];
    assert_eq!(pair(report.collider1, report.collider2), pair(ball, ground));
    assert!(!report.points.is_empty());
    // The normal points from collider2 to collider1.
    let up = if report.collider1 == ball { 1.0 } else { -1.0 };
    for p in &report.points {
        assert!(p.normal.abs_diff_eq(Vec3::Y * up, 1e-3), "{p:?}");
        assert!(p.position.y.abs() < 0.05, "{p:?}");
    }
    let mass = 4.0 / 3.0 * std::f32::consts::PI * 0.125;
    let weight = mass * 9.81 * DT;
    let impulse = report.normal_impulse();
    assert!(
        (impulse - weight).abs() < 0.05 * weight,
        "{impulse} != {weight}"
    );
}

#[test]
fn despawning_a_touching_collider_ends_the_contact() {
    let mut app = app();
    app.init_resource::<Seen>();
    let ground = spawn(
        &mut app,
        (
            Collider::cuboid(20.0, 1.0, 20.0),
            Transform::from_xyz(0.0, -0.5, 0.0),
            CollidingEntities::default(),
        ),
    );
    let ball = ball(&mut app, 0.5, ());
    step(&mut app, 16);
    assert!(get::<CollidingEntities>(&app, ground).contains(ball));
    take::<CollisionEnded>(&mut app);

    app.world_mut().despawn(ball);
    step(&mut app, 1);
    let ended = take::<CollisionEnded>(&mut app);
    assert_eq!(ended.len(), 1, "{ended:?}");
    assert_eq!(
        pair(ended[0].collider1, ended[0].collider2),
        pair(ball, ground)
    );
    assert!(ended[0].body1 == ball || ended[0].body2 == ball);
    assert!(get::<CollidingEntities>(&app, ground).is_empty());
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn rebuilding_a_touching_collider_keeps_the_contact() {
    let mut app = app();
    let ground = ground(&mut app);
    let ball = ball(&mut app, 0.5, CollidingEntities::default());
    step(&mut app, 16);
    take::<CollisionStarted>(&mut app);

    // A new shape replaces the old one, but the ball never stops touching the ground.
    app.world_mut()
        .entity_mut(ball)
        .insert(ColliderDensity(2.0));
    step(&mut app, 4);
    assert!(take::<CollisionEnded>(&mut app).is_empty());
    assert!(take::<CollisionStarted>(&mut app).is_empty());
    assert!(get::<CollidingEntities>(&app, ball).contains(ground));
}

/// A static sensor box spanning y in [1, 3].
fn sensor_zone(app: &mut App) -> Entity {
    spawn(
        app,
        (
            Collider::cuboid(4.0, 2.0, 4.0),
            Transform::from_xyz(0.0, 2.0, 0.0),
            Sensor,
            CollidingEntities::default(),
        ),
    )
}

#[test]
fn sensors_report_entering_and_leaving_without_affecting_motion() {
    let mut app = app();
    let sensor = sensor_zone(&mut app);
    let ball = ball(&mut app, 5.0, CollidingEntities::default());

    let mut inside = false;
    let mut entered_at = None;
    for i in 0..64 {
        step(&mut app, 1);
        for e in take::<SensorEntered>(&mut app) {
            assert_eq!((e.collider1, e.collider2), (sensor, ball), "sensor first");
            assert!(entered_at.is_none());
            entered_at = Some(i);
            inside = true;
        }
        for e in take::<SensorExited>(&mut app) {
            assert_eq!((e.collider1, e.collider2), (sensor, ball));
            assert!(inside);
            inside = false;
        }
        if inside {
            assert!(get::<CollidingEntities>(&app, sensor).contains(ball));
            assert!(get::<CollidingEntities>(&app, ball).contains(sensor));
        }
    }
    assert!(entered_at.is_some() && !inside, "the ball fell through");
    assert!(get::<CollidingEntities>(&app, sensor).is_empty());
    // Free fall for one second: nothing slowed the ball down.
    let y = translation(&app, ball).y;
    assert!((y - (5.0 - 0.5 * 9.81)).abs() < 0.2, "{y}");
    assert!(take::<CollisionStarted>(&mut app).is_empty());
}

#[test]
fn sensors_add_no_mass() {
    let mut app = weightless_app();
    let plain = ball(&mut app, 0.0, ());
    let with_sensor = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(10.0, 0.0, 0.0),
        ),
    );
    app.world_mut()
        .entity_mut(with_sensor)
        .with_child((Collider::cuboid(4.0, 4.0, 4.0), Sensor));
    step(&mut app, 1);
    for entity in [plain, with_sensor] {
        app.world_mut()
            .commands()
            .entity(entity)
            .apply_impulse(Vec3::X);
    }
    app.world_mut().flush();
    step(&mut app, 1);
    let v = |e| get::<LinearVelocity>(&app, e).0.x;
    assert!(v(plain) > 0.0);
    assert!(
        (v(plain) - v(with_sensor)).abs() < 1e-4,
        "{} {}",
        v(plain),
        v(with_sensor)
    );
}

#[test]
fn kinematic_sensors_detect_static_colliders() {
    let mut app = app();
    let wall = spawn(
        &mut app,
        (
            Collider::cuboid(1.0, 4.0, 4.0),
            Transform::from_xyz(5.0, 0.0, 0.0),
        ),
    );
    let probe = spawn(
        &mut app,
        (
            RigidBody::Kinematic,
            Collider::sphere(0.5),
            Sensor,
            LinearVelocity(Vec3::X * 5.0),
        ),
    );
    step(&mut app, 128);
    let entered = take::<SensorEntered>(&mut app);
    assert_eq!(entered.len(), 1, "{entered:?}");
    assert_eq!((entered[0].collider1, entered[0].collider2), (probe, wall));
    assert_eq!(
        take::<SensorExited>(&mut app).len(),
        1,
        "and left on the far side"
    );
}

#[test]
fn despawning_a_sensor_reports_the_exit() {
    let mut app = app();
    let sensor = sensor_zone(&mut app);
    let inside = spawn(
        &mut app,
        (
            RigidBody::Kinematic,
            Collider::sphere(0.5),
            Transform::from_xyz(0.0, 2.0, 0.0),
            CollidingEntities::default(),
        ),
    );
    step(&mut app, 2);
    assert_eq!(take::<SensorEntered>(&mut app).len(), 1);
    assert!(get::<CollidingEntities>(&app, inside).contains(sensor));

    app.world_mut().despawn(sensor);
    step(&mut app, 1);
    let exited = take::<SensorExited>(&mut app);
    assert_eq!(exited.len(), 1, "{exited:?}");
    assert_eq!((exited[0].collider1, exited[0].collider2), (sensor, inside));
    assert!(get::<CollidingEntities>(&app, inside).is_empty());
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn turning_a_collider_into_a_sensor_lets_bodies_through() {
    let mut app = app();
    let ground = ground(&mut app);
    let ball = ball(&mut app, 0.5, ());
    step(&mut app, 16);
    assert!(translation(&app, ball).y > 0.4);

    app.world_mut().entity_mut(ground).insert(Sensor);
    step(&mut app, 64);
    assert!(translation(&app, ball).y < -1.0, "the ball fell through");
    assert_eq!(take::<SensorEntered>(&mut app).len(), 1);

    app.world_mut().entity_mut(ground).remove::<Sensor>();
    step(&mut app, 1);
    assert!(!has::<PhysicsError>(&app, ground));
}
