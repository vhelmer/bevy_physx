//! Collision layers in the filter shader.

mod common;

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

#[derive(Clone, Copy)]
enum Layer {
    Ground,
    Ball,
    Ghost,
}

impl PhysicsLayer for Layer {
    fn to_bits(&self) -> u32 {
        1 << (*self as u32 + 1)
    }
}

fn spawn(app: &mut App, bundle: impl Bundle) -> Entity {
    app.world_mut().spawn(bundle).id()
}

/// A thick static ground box whose top face is at y = 0.
fn ground(app: &mut App) -> Entity {
    spawn(
        app,
        (
            Collider::cuboid(20.0, 10.0, 20.0),
            Transform::from_xyz(0.0, -5.0, 0.0),
            CollisionLayers::new(Layer::Ground, [Layer::Ball, Layer::Ghost]),
        ),
    )
}

fn ball(app: &mut App, x: f32, y: f32, layers: CollisionLayers) -> Entity {
    spawn(
        app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(x, y, 0.0),
            layers,
        ),
    )
}

fn y(app: &App, entity: Entity) -> f32 {
    translation(app, entity).y
}

#[test]
fn layers_decide_which_pairs_collide() {
    let mut app = test_app();
    ground(&mut app);
    let ball_layers = CollisionLayers::new(Layer::Ball, [Layer::Ground, Layer::Ball]);
    let landing = ball(&mut app, 0.0, 1.0, ball_layers);
    // Lists the ground in its filters, but the ground does not list it back.
    let one_sided = ball(
        &mut app,
        3.0,
        1.0,
        CollisionLayers::new(Layer::Ball, Layer::Ghost),
    );
    // Default layers: the ground does not list `LayerMask::DEFAULT`.
    let default = ball(&mut app, 6.0, 1.0, CollisionLayers::default());
    // A ball above `landing` on the same layer stacks on it.
    let stacked = ball(&mut app, 0.0, 3.0, ball_layers);
    // A ghost passes through other balls but lands on the ground.
    let ghost = ball(
        &mut app,
        0.0,
        5.0,
        CollisionLayers::new(Layer::Ghost, Layer::Ground),
    );
    step(&mut app, 128);

    assert!(
        (y(&app, landing) - 0.5).abs() < 0.05,
        "{}",
        y(&app, landing)
    );
    assert!(
        (y(&app, stacked) - 1.5).abs() < 0.05,
        "{}",
        y(&app, stacked)
    );
    assert!(y(&app, one_sided) < -1.0, "{}", y(&app, one_sided));
    assert!(y(&app, default) < -1.0, "{}", y(&app, default));
    // The ghost went through both balls and penetrates `landing`, so it was
    // resolved against the ground alone.
    assert!((y(&app, ghost) - 0.5).abs() < 0.05, "{}", y(&app, ghost));
}

#[test]
fn changing_layers_at_runtime_enables_and_disables_collisions() {
    let mut app = test_app();
    ground(&mut app);
    let ball = ball(
        &mut app,
        0.0,
        0.5,
        CollisionLayers::new(Layer::Ball, Layer::Ground),
    );
    let mut steps = 0;
    while !has::<Sleeping>(&app, ball) {
        step(&mut app, 1);
        steps += 1;
        assert!(steps < 64 * 5, "the ball never fell asleep");
    }

    // The sleeping ball is woken and falls into the ground.
    app.world_mut()
        .entity_mut(ball)
        .insert(CollisionLayers::NONE);
    step(&mut app, 24);
    let sunk = y(&app, ball);
    assert!(sunk < 0.0, "{sunk}");

    // Re-enabled inside the ground, the pair is found again and the ball is pushed
    // out instead of falling further.
    app.world_mut()
        .entity_mut(ball)
        .insert(CollisionLayers::new(Layer::Ball, Layer::Ground));
    step(&mut app, 64);
    assert!(y(&app, ball) > sunk, "{} <= {sunk}", y(&app, ball));
    assert!(!has::<PhysicsError>(&app, ball));
}

#[test]
fn layers_filter_collision_events_and_sensors() {
    let mut app = test_app();
    record::<CollisionStarted>(&mut app);
    record::<SensorEntered>(&mut app);
    spawn(
        &mut app,
        (
            Collider::cuboid(4.0, 1.0, 4.0),
            Transform::from_xyz(0.0, 2.0, 0.0),
            Sensor,
            CollisionLayers::new(Layer::Ground, Layer::Ball),
        ),
    );
    ground(&mut app);
    ball(
        &mut app,
        0.0,
        4.0,
        CollisionLayers::new(Layer::Ball, Layer::Ground),
    );
    // Ghosts neither trigger the sensor nor report collisions with the ground.
    let ghost = ball(
        &mut app,
        1.0,
        4.0,
        CollisionLayers::new(Layer::Ghost, Layer::Ghost),
    );
    app.world_mut().entity_mut(ghost).insert(CollisionEvents);
    step(&mut app, 128);

    let entered = take::<SensorEntered>(&mut app);
    assert_eq!(entered.len(), 1, "{entered:?}");
    assert_ne!(entered[0].collider2, ghost);
    assert!(take::<CollisionStarted>(&mut app).is_empty());
    assert!(y(&app, ghost) < -1.0);
}
