//! Transform interpolation between fixed steps.

mod common;

use std::time::Duration;

use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use bevy_physx5::prelude::*;
use common::*;

/// Makes each `update()` advance time by half a fixed step, so frames alternate
/// between no step (overstep 1/2) and one step (overstep 0).
fn half_steps(app: &mut App) {
    app.insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_secs_f64(
        FIXED_DT / 2.0,
    )));
}

/// An interpolated falling body at x = 0 and a plain twin at x = 5.
fn falling_pair(app: &mut App) -> (Entity, Entity) {
    let interpolated = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(0.0, 10.0, 0.0),
            TransformInterpolation,
        ))
        .id();
    let twin = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(5.0, 10.0, 0.0),
        ))
        .id();
    (interpolated, twin)
}

#[test]
fn frames_show_poses_between_the_last_two_steps() {
    let mut app = test_app();
    let (body, twin) = falling_pair(&mut app);
    step(&mut app, 4);
    let previous = translation(&app, twin).y;
    step(&mut app, 1);
    let current = translation(&app, twin).y;
    // A frame that ends exactly on a step shows the previous step's pose.
    assert_eq!(translation(&app, body).y, previous);

    half_steps(&mut app);
    let steps = stats(&app).steps;
    app.update();
    assert_eq!(stats(&app).steps, steps, "no step in this frame");
    let halfway = (previous + current) / 2.0;
    let y = translation(&app, body).y;
    assert!((y - halfway).abs() < 1e-5, "{y} vs {halfway}");
    assert!(y < previous && y > current);
}

#[test]
fn interpolation_does_not_disturb_the_simulation() {
    let mut app = test_app();
    let (body, twin) = falling_pair(&mut app);
    // The first step has no previous pose to interpolate from.
    step(&mut app, 1);
    half_steps(&mut app);
    let mut last_twin = translation(&app, twin).y;
    let mut compared = 0;
    for _ in 0..80 {
        let steps = stats(&app).steps;
        app.update();
        if stats(&app).steps != steps {
            // Overstep 0: the interpolated body shows exactly the twin's previous pose,
            // so it has followed the same trajectory and was never teleported.
            assert_eq!(translation(&app, body).y, last_twin);
            last_twin = translation(&app, twin).y;
            compared += 1;
        }
    }
    assert!(compared >= 39, "{compared}");
    assert_eq!(
        get::<LinearVelocity>(&app, body),
        get::<LinearVelocity>(&app, twin)
    );
}

#[test]
fn fixed_update_sees_the_simulated_pose() {
    #[derive(Resource, Default)]
    struct Seen(Vec<(f32, f32)>);

    let mut app = test_app();
    let (body, twin) = falling_pair(&mut app);
    app.init_resource::<Seen>().add_systems(
        FixedUpdate,
        move |transforms: Query<&Transform>, mut seen: ResMut<Seen>| {
            let y = |e| transforms.get(e).unwrap().translation.y;
            seen.0.push((y(body), y(twin)));
        },
    );
    half_steps(&mut app);
    for _ in 0..20 {
        app.update();
    }
    let seen = &app.world().resource::<Seen>().0;
    assert!(seen.len() >= 9, "{}", seen.len());
    for &(body, twin) in seen {
        assert_eq!(body, twin);
    }
}

#[test]
fn sleeping_bodies_stay_asleep() {
    let mut app = test_app();
    app.world_mut().spawn(Collider::half_space(Dir3::Y));
    let body = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::cuboid(1.0, 1.0, 1.0),
            Transform::from_xyz(0.0, 0.5, 0.0),
            TransformInterpolation,
        ))
        .id();
    for _ in 0..300 {
        step(&mut app, 1);
        if has::<Sleeping>(&app, body) {
            break;
        }
    }
    assert!(has::<Sleeping>(&app, body));
    let rest = translation(&app, body);

    half_steps(&mut app);
    for _ in 0..60 {
        app.update();
        assert!(has::<Sleeping>(&app, body));
    }
    assert_eq!(translation(&app, body), rest);
}

#[test]
fn writing_the_transform_teleports_the_body() {
    let mut app = test_app();
    let (body, _) = falling_pair(&mut app);
    half_steps(&mut app);
    for _ in 0..10 {
        app.update();
    }
    let target = Vec3::new(20.0, 5.0, 0.0);
    app.world_mut()
        .get_mut::<Transform>(body)
        .unwrap()
        .translation = target;
    for _ in 0..4 {
        app.update();
    }
    let p = translation(&app, body);
    assert!(p.distance(target) < 0.2, "{p}");
    assert!(p.y < target.y, "still falling: {p}");
}

#[test]
fn removing_the_component_stops_interpolation() {
    let mut app = test_app();
    let (body, twin) = falling_pair(&mut app);
    step(&mut app, 3);
    half_steps(&mut app);
    app.update();
    app.world_mut()
        .entity_mut(body)
        .remove::<TransformInterpolation>();
    for _ in 0..6 {
        app.update();
    }
    // Without interpolation, the body shows the simulated pose, like its twin.
    assert_eq!(translation(&app, body).y, translation(&app, twin).y);
}
