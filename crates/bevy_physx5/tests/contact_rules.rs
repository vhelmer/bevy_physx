//! Gameplay rules applied by the native filter and contact callbacks.

mod common;

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

#[test]
fn pair_exclusions_refilter_existing_sensor_overlaps() {
    let mut app = weightless_app();
    record::<SensorEntered>(&mut app);
    record::<SensorExited>(&mut app);
    let baseline = stats(&app);
    let world = app.world_mut();
    let body = world.spawn(RigidBody::Kinematic).id();
    let child = world.spawn((Collider::sphere(0.25), ChildOf(body))).id();
    let other = world
        .spawn((
            RigidBody::Kinematic,
            Collider::sphere(0.25),
            Transform::from_xyz(0.75, 0.0, 0.0),
        ))
        .id();
    let sensor = world
        .spawn((
            Collider::cuboid(3.0, 3.0, 3.0),
            Sensor,
            CollisionExclusions(vec![body]),
        ))
        .id();
    step(&mut app, 2);
    let entered = take::<SensorEntered>(&mut app);
    assert_eq!(entered.len(), 1);
    assert_eq!(entered[0].collider2, other);

    // Both exclusion lists are nonempty, so the shader flags stay the same.
    app.world_mut()
        .get_mut::<CollisionExclusions>(sensor)
        .unwrap()
        .0[0] = other;
    step(&mut app, 2);
    let entered = take::<SensorEntered>(&mut app);
    assert_eq!(entered.len(), 1);
    assert_eq!(entered[0].collider2, child);
    assert_eq!(entered[0].body2, body);
    let exited = take::<SensorExited>(&mut app);
    assert_eq!(exited.len(), 1);
    assert_eq!(exited[0].collider2, other);

    app.world_mut()
        .entity_mut(sensor)
        .remove::<CollisionExclusions>();
    step(&mut app, 2);
    let entered = take::<SensorEntered>(&mut app);
    assert_eq!(entered.len(), 1);
    assert_eq!(entered[0].collider2, other);

    // A fresh rule on the other side is also sufficient.
    app.world_mut()
        .entity_mut(child)
        .insert(CollisionExclusions(vec![sensor]));
    step(&mut app, 2);
    let exited = take::<SensorExited>(&mut app);
    assert_eq!(exited.len(), 1);
    assert_eq!(exited[0].collider2, child);

    // A target attached after the rule was installed inherits its body's exclusion.
    app.world_mut()
        .entity_mut(sensor)
        .insert(CollisionExclusions(vec![body]));
    step(&mut app, 1);
    let late = app
        .world_mut()
        .spawn((
            Collider::sphere(0.2),
            ChildOf(body),
            Transform::from_xyz(-0.75, 0.0, 0.0),
        ))
        .id();
    step(&mut app, 2);
    assert!(take::<SensorEntered>(&mut app).is_empty());
    app.world_mut().entity_mut(late).insert(ChildOf(other));
    step(&mut app, 2);
    let entered = take::<SensorEntered>(&mut app);
    assert_eq!(entered.len(), 1);
    assert_eq!(entered[0].collider2, late);
    assert_eq!(entered[0].body2, other);

    for entity in [body, other, sensor] {
        app.world_mut().despawn(entity);
    }
    step(&mut app, 2);
    assert_eq!(stats(&app).rigid_actors, baseline.rigid_actors);
    assert_eq!(stats(&app).physx_reports, 0);
}

fn platform(app: &mut App, rule: ContactModification) -> Entity {
    app.world_mut()
        .spawn((Collider::cuboid(10.0, 0.2, 10.0), rule))
        .id()
}

#[test]
fn one_way_platform_passes_from_below_and_supports_from_above() {
    let mut app = test_app();
    platform(
        &mut app,
        ContactModification {
            one_way: Some(OneWayContact::default()),
            ..default()
        },
    );
    let ball = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.25),
            Transform::from_xyz(0.0, -1.25, 0.0),
            LinearVelocity(Vec3::Y * 8.0),
        ))
        .id();
    step(&mut app, 25);
    assert!(translation(&app, ball).y > 0.75, "ball hit the underside");
    step(&mut app, 128);
    assert_near(translation(&app, ball), Vec3::Y * 0.35, 0.03);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn one_way_platform_works_with_swept_ccd() {
    let mut app = weightless_app();
    platform(
        &mut app,
        ContactModification {
            one_way: Some(OneWayContact::default()),
            ..default()
        },
    );
    let world = app.world_mut();
    let rise = world
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.25),
            Transform::from_xyz(-2.0, -2.0, 0.0),
            LinearVelocity(Vec3::Y * 256.0),
            Ccd,
        ))
        .id();
    let fall = world
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.25),
            Transform::from_xyz(2.0, 2.0, 0.0),
            LinearVelocity(-Vec3::Y * 256.0),
            Ccd,
        ))
        .id();
    step(&mut app, 2);
    let up = translation(&app, rise).y;
    let down = translation(&app, fall).y;
    assert!(up > 0.5, "CCD blocked the underside at {up}");
    assert!(down > 0.25, "CCD crossed the supporting side at {down}");
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn contact_friction_can_be_changed_without_rebuilding_the_shape() {
    let mut app = test_app();
    let ground = platform(
        &mut app,
        ContactModification {
            friction: Some(ContactFriction::default()),
            ..default()
        },
    );
    let slider = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::cuboid(0.5, 0.5, 0.5),
            Transform::from_xyz(-2.0, 0.35, 0.0),
            LinearVelocity(Vec3::X * 3.0),
            LockedAxes::ROTATION_LOCKED,
        ))
        .id();
    step(&mut app, 20);
    assert!(get::<LinearVelocity>(&app, slider).0.x > 2.8);
    app.world_mut()
        .get_mut::<ContactModification>(ground)
        .unwrap()
        .friction = Some(ContactFriction {
        static_friction: 1.0,
        dynamic_friction: 1.0,
    });
    step(&mut app, 30);
    assert!(get::<LinearVelocity>(&app, slider).0.x.abs() < 0.1);
    assert_eq!(stats(&app).rigid_actors, 2);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn restitution_override_averages_and_preserves_unrelated_fields() {
    let mut app = test_app();
    platform(
        &mut app,
        ContactModification {
            restitution: Some(1.0),
            ..default()
        },
    );
    let mut ball = |x, restitution| {
        app.world_mut()
            .spawn((
                RigidBody::Dynamic,
                Collider::sphere(0.25),
                Transform::from_xyz(x, 1.0, 0.0),
                LinearVelocity(-Vec3::Y * 4.0),
                ContactModification {
                    restitution,
                    friction: Some(ContactFriction {
                        static_friction: f32::NAN,
                        dynamic_friction: 0.0,
                    }),
                    ..default()
                },
            ))
            .id()
    };
    let full = ball(-1.0, None);
    let averaged = ball(1.0, Some(0.0));
    step(&mut app, 13);
    let full = get::<LinearVelocity>(&app, full).0.y;
    let averaged = get::<LinearVelocity>(&app, averaged).0.y;
    assert!(
        full > 3.0 && averaged > 1.0,
        "bounce speeds {full}, {averaged}"
    );
    assert!(
        (full - averaged * 2.0).abs() < 0.85,
        "bounce speeds {full}, {averaged}"
    );
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn pair_exclusions_suppress_response_and_keep_colliders_queryable() {
    check_exclusion_response(test_app());
}

#[cfg(feature = "gpu")]
#[test]
#[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
fn direct_gpu_applies_pair_exclusions() {
    let app = test_app_with(PhysicsPlugin {
        worker_threads: 0,
        gpu_mode: GpuMode::Required,
        gpu_readback: GpuReadback::Direct,
        ..default()
    });
    assert!(stats(&app).direct_gpu_active);
    check_exclusion_response(app);
}

fn check_exclusion_response(mut app: App) {
    let ground = platform(&mut app, ContactModification::default());
    let world = app.world_mut();
    let fall = world
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.25),
            Transform::from_xyz(-1.0, 1.5, 0.0),
        ))
        .id();
    let stop = world
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.25),
            Transform::from_xyz(1.0, 1.5, 0.0),
        ))
        .id();
    world
        .entity_mut(ground)
        .insert(CollisionExclusions(vec![fall]));
    step(&mut app, 64);
    assert!(translation(&app, fall).y < -1.0);
    assert_near(translation(&app, stop), Vec3::new(1.0, 0.35, 0.0), 0.03);
    let hit = app
        .world_mut()
        .run_system_once(move |query: SpatialQuery| {
            query.cast_ray(
                -Vec3::X + Vec3::Y,
                Dir3::NEG_Y,
                2.0,
                &QueryFilter::default(),
            )
        })
        .unwrap()
        .unwrap();
    assert_eq!(hit.collider, ground);
    assert_eq!(stats(&app).physx_reports, 0);
}
