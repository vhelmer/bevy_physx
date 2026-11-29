//! Vehicle2 controls and wheel state through the physics schedule.

mod common;

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

fn road(app: &mut App) -> Entity {
    app.world_mut()
        .spawn((
            Collider::cuboid(200.0, 1.0, 200.0),
            Transform::from_xyz(0.0, -0.5, 0.0),
        ))
        .id()
}

fn vehicle(app: &mut App) -> Entity {
    app.world_mut()
        .spawn((
            Vehicle::default(),
            Collider::cuboid(1.4, 0.4, 2.6),
            Mass(1_000.0),
            Transform::from_xyz(0.0, 1.4, 0.0),
        ))
        .id()
}

fn controls(app: &mut App, entity: Entity, settings: VehicleControls) {
    app.world_mut().entity_mut(entity).insert(settings);
}

#[test]
fn suspension_supports_the_chassis_and_controls_accelerate_and_brake() {
    let mut app = test_app();
    road(&mut app);
    let car = vehicle(&mut app);
    step(&mut app, 128);

    let start = translation(&app, car);
    assert!((0.6..0.75).contains(&start.y), "{start:?}");
    let state = get::<VehicleState>(&app, car);
    assert!(state.wheels.iter().all(|wheel| wheel.grounded));
    assert!(
        state
            .wheels
            .iter()
            .all(|wheel| wheel.suspension_compression > 0.04)
    );
    assert!(!has::<PhysicsError>(&app, car));

    controls(
        &mut app,
        car,
        VehicleControls {
            throttle: 0.7,
            ..default()
        },
    );
    step(&mut app, 96);
    let moving = get::<LinearVelocity>(&app, car).0;
    assert!(moving.z > 2.0, "{moving:?}");
    assert!(translation(&app, car).z > start.z + 1.5);
    assert!(
        get::<VehicleState>(&app, car)
            .wheels
            .iter()
            .all(|wheel| wheel.angular_speed > 0.0)
    );

    controls(
        &mut app,
        car,
        VehicleControls {
            brakes: 1.0,
            ..default()
        },
    );
    step(&mut app, 96);
    let stopped = get::<LinearVelocity>(&app, car).0;
    assert!(stopped.length() < 0.2, "{stopped:?}");
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn front_wheels_steer_and_the_vehicle_can_reverse() {
    let mut app = test_app();
    road(&mut app);
    let car = vehicle(&mut app);
    step(&mut app, 90);
    controls(
        &mut app,
        car,
        VehicleControls {
            steering: 0.5,
            throttle: 0.5,
            ..default()
        },
    );
    step(&mut app, 96);
    let orientation = get::<Transform>(&app, car).rotation;
    assert!((orientation * Vec3::Z).x > 0.08, "{orientation:?}");
    for (i, wheel) in get::<VehicleState>(&app, car).wheels.iter().enumerate() {
        let axle = wheel.local_pose.rotation * Vec3::X;
        assert_eq!(axle.z.abs() > 0.2, i < 2, "{i}: {axle:?}");
    }

    let mut app = test_app();
    road(&mut app);
    let car = vehicle(&mut app);
    step(&mut app, 70);
    controls(
        &mut app,
        car,
        VehicleControls {
            throttle: -0.5,
            ..default()
        },
    );
    step(&mut app, 60);
    assert!(get::<LinearVelocity>(&app, car).0.z < -0.8);
    assert!(
        get::<VehicleState>(&app, car)
            .wheels
            .iter()
            .all(|wheel| wheel.angular_speed < 0.0)
    );
}

#[test]
fn road_mask_controls_suspension_contact() {
    let mut app = test_app();
    let surface = road(&mut app);
    let road_layer = LayerMask(1 << 4);
    app.world_mut()
        .entity_mut(surface)
        .insert(CollisionLayers::new(road_layer, LayerMask::ALL));
    let car = vehicle(&mut app);
    app.world_mut()
        .entity_mut(car)
        .get_mut::<Vehicle>()
        .unwrap()
        .road_layers = LayerMask::DEFAULT;
    step(&mut app, 90);
    assert!(
        get::<VehicleState>(&app, car)
            .wheels
            .iter()
            .all(|wheel| !wheel.grounded)
    );
    assert!((translation(&app, car).y - 0.2).abs() < 0.05);
    app.world_mut().entity_mut(car).insert((
        Vehicle {
            road_layers: road_layer,
            ..default()
        },
        Transform::from_xyz(0.0, 1.4, 0.0),
    ));
    step(&mut app, 90);
    assert!(
        get::<VehicleState>(&app, car)
            .wheels
            .iter()
            .all(|wheel| wheel.grounded)
    );
    assert!((0.6..0.75).contains(&translation(&app, car).y));
}

#[test]
fn invalid_settings_recover_and_removal_preserves_the_chassis() {
    let mut app = test_app();
    road(&mut app);
    let car = vehicle(&mut app);
    app.world_mut()
        .entity_mut(car)
        .get_mut::<Vehicle>()
        .unwrap()
        .spring_stiffness = f32::NAN;
    step(&mut app, 1);
    assert!(has::<PhysicsError>(&app, car));
    app.world_mut().entity_mut(car).insert(Vehicle::default());
    step(&mut app, 100);
    assert!(!has::<PhysicsError>(&app, car));
    assert!(
        get::<VehicleState>(&app, car)
            .wheels
            .iter()
            .all(|wheel| wheel.grounded)
    );
    app.world_mut().entity_mut(car).remove::<Vehicle>();
    step(&mut app, 100);
    assert!(!has::<VehicleState>(&app, car));
    assert!(has::<RigidBody>(&app, car) && has::<Collider>(&app, car));
    assert!((translation(&app, car).y - 0.2).abs() < 0.05);
    assert_eq!(stats(&app).rigid_actors, 2);
    assert_eq!(stats(&app).physx_reports, 0);
}
