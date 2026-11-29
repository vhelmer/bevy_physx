//! Headless use of the character controller through Bevy commands.

mod common;

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

fn move_character(app: &mut App, entity: Entity, displacement: Vec3) {
    app.world_mut()
        .commands()
        .entity(entity)
        .move_character(displacement);
    app.world_mut().flush();
    step(app, 1);
}

#[test]
fn slides_along_a_wall_and_reports_ground_contact() {
    let mut app = test_app();
    app.world_mut().spawn(Collider::half_space(Dir3::Y));
    app.world_mut().spawn((
        Collider::cuboid(0.2, 4.0, 10.0),
        Transform::from_xyz(1.5, 2.0, 0.0),
    ));
    let character = app
        .world_mut()
        .spawn((
            CharacterController::default(),
            Transform::from_xyz(0.0, 1.0, 0.0),
        ))
        .id();
    move_character(&mut app, character, -Vec3::Y);
    assert!(get::<CharacterControllerOutput>(&app, character).hit_below);
    assert_near(translation(&app, character), Vec3::Y * 0.82, 0.02);

    move_character(&mut app, character, Vec3::new(3.0, -0.1, 1.5));
    let moved = get::<CharacterControllerOutput>(&app, character);
    assert!(moved.hit_side && moved.hit_below, "{moved:?}");
    assert_near(
        translation(&app, character),
        Vec3::new(1.08, 0.82, 1.5),
        0.03,
    );
    step(&mut app, 2);
    assert_near(
        translation(&app, character),
        Vec3::new(1.08, 0.82, 1.5),
        0.03,
    );
    assert_eq!(stats(&app).rigid_actors, 2);
    assert_eq!(stats(&app).active_bodies, 0);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn controller_sweeps_respect_layers_and_pass_through_sensors() {
    let mut app = test_app();
    app.world_mut().spawn((
        Collider::cuboid(0.2, 4.0, 10.0),
        Transform::from_xyz(1.0, 2.0, 0.0),
        Sensor,
    ));
    let wall = app
        .world_mut()
        .spawn((
            Collider::cuboid(0.2, 4.0, 10.0),
            Transform::from_xyz(3.0, 2.0, 0.0),
            CollisionLayers::new(LayerMask(2), LayerMask::ALL),
        ))
        .id();
    let start = Vec3::Y;
    let character = app
        .world_mut()
        .spawn((
            CharacterController::default(),
            Transform::from_translation(start),
            CollisionLayers::new(LayerMask::DEFAULT, LayerMask::DEFAULT),
        ))
        .id();
    move_character(&mut app, character, Vec3::X * 4.0);
    assert_near(translation(&app, character), start + Vec3::X * 4.0, 0.001);
    assert!(!get::<CharacterControllerOutput>(&app, character).hit_side);

    app.world_mut().entity_mut(character).insert((
        Transform::from_translation(start),
        CollisionLayers::default(),
    ));
    move_character(&mut app, character, Vec3::X * 4.0);
    assert_near(translation(&app, character), start + Vec3::X * 2.58, 0.03);
    assert!(get::<CharacterControllerOutput>(&app, character).hit_side);

    app.world_mut()
        .entity_mut(wall)
        .insert(CollisionLayers::NONE);
    move_character(&mut app, character, Vec3::X * 0.5);
    assert_near(translation(&app, character), start + Vec3::X * 3.08, 0.03);
    assert!(!get::<CharacterControllerOutput>(&app, character).hit_side);
}

#[test]
fn configured_step_height_allows_a_low_step() {
    let mut app = test_app();
    app.world_mut().spawn(Collider::half_space(Dir3::Y));
    app.world_mut().spawn((
        Collider::cuboid(1.0, 0.15, 1.0),
        Transform::from_xyz(1.5, 0.075, 0.0),
    ));
    let character = app
        .world_mut()
        .spawn((
            CharacterController::default(),
            Transform::from_xyz(0.4, 0.83, 0.0),
        ))
        .id();
    move_character(&mut app, character, Vec3::new(1.0, -0.02, 0.0));
    let center = translation(&app, character);
    assert_near(center, Vec3::new(1.4, 0.97, 0.0), 0.03);
    assert!(get::<CharacterControllerOutput>(&app, character).hit_below);
}

#[test]
fn controllers_collide_on_shared_layers_without_exposing_proxy_shapes() {
    use bevy::ecs::system::RunSystemOnce;

    let mut app = test_app();
    let moving = app.world_mut().spawn(CharacterController::default()).id();
    let stationary = app
        .world_mut()
        .spawn((
            CharacterController::default(),
            Transform::from_xyz(2.0, 0.0, 0.0),
        ))
        .id();
    move_character(&mut app, moving, Vec3::X * 3.0);
    assert!(get::<CharacterControllerOutput>(&app, moving).hit_side);
    assert_near(translation(&app, stationary), Vec3::X * 2.0, 0.001);

    let hit = app
        .world_mut()
        .run_system_once(|queries: SpatialQuery| {
            queries.cast_ray(Vec3::NEG_X, Dir3::X, 5.0, &QueryFilter::default())
        })
        .unwrap();
    assert!(hit.is_none());

    app.world_mut()
        .entity_mut(stationary)
        .insert(CollisionLayers::NONE);
    move_character(&mut app, moving, Vec3::X * 2.0);
    assert!(translation(&app, moving).x > 2.5);
    assert!(!get::<CharacterControllerOutput>(&app, moving).hit_side);
}

#[test]
fn queued_world_space_displacement_preserves_the_visual_transform() {
    let mut app = test_app();
    let parent = app
        .world_mut()
        .spawn(
            Transform::from_xyz(4.0, 2.0, 0.0)
                .with_rotation(Quat::from_rotation_y(std::f32::consts::FRAC_PI_2))
                .with_scale(Vec3::splat(2.0)),
        )
        .id();
    let visual = Transform::from_translation(Vec3::Z)
        .with_rotation(Quat::from_rotation_z(0.25))
        .with_scale(Vec3::splat(0.5));
    let character = app
        .world_mut()
        .spawn((CharacterController::default(), ChildOf(parent), visual))
        .id();
    app.world_mut()
        .commands()
        .entity(character)
        .move_character(Vec3::Z * 0.25)
        .move_character(Vec3::Z * 0.75);
    app.world_mut().flush();
    step(&mut app, 1);
    let local = get::<Transform>(&app, character);
    assert_near(local.translation, Vec3::new(-0.5, 0.0, 1.0), 0.001);
    assert_eq!(local.rotation, visual.rotation);
    assert_eq!(local.scale, visual.scale);
    assert_near(
        get::<GlobalTransform>(&app, character).translation(),
        Vec3::new(6.0, 2.0, 1.0),
        0.001,
    );
    assert_near(
        get::<CharacterControllerOutput>(&app, character).displacement,
        Vec3::Z,
        0.001,
    );
}

#[test]
fn invalid_settings_recover_when_fixed_and_removal_clears_the_output() {
    let mut app = test_app();
    let character = app
        .world_mut()
        .spawn(CharacterController {
            radius: -1.0,
            ..default()
        })
        .id();
    move_character(&mut app, character, Vec3::X);
    assert_eq!(translation(&app, character), Vec3::ZERO);
    assert!(has::<PhysicsError>(&app, character));

    app.world_mut()
        .entity_mut(character)
        .insert(CharacterController::default());
    move_character(&mut app, character, Vec3::X);
    assert_near(translation(&app, character), Vec3::X, 0.001);
    assert!(!has::<PhysicsError>(&app, character));

    app.world_mut()
        .entity_mut(character)
        .remove::<CharacterController>();
    move_character(&mut app, character, Vec3::X);
    assert_near(translation(&app, character), Vec3::X, 0.001);
    assert!(!has::<CharacterControllerOutput>(&app, character));
    assert_eq!(stats(&app).physx_reports, 0);
}
