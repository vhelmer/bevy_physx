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
        .spawn(CharacterController::capsule(-1.0, 1.0))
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

fn spawn(app: &mut App, bundle: impl Bundle) -> Entity {
    app.world_mut().spawn(bundle).id()
}

fn output(app: &App, character: Entity) -> CharacterControllerOutput {
    get::<CharacterControllerOutput>(app, character)
}

#[test]
fn hits_name_the_ground_and_the_walls() {
    let mut app = test_app();
    let ground = spawn(&mut app, Collider::half_space(Dir3::Y));
    let wall = spawn(
        &mut app,
        (
            Collider::cuboid(0.2, 4.0, 10.0),
            Transform::from_xyz(1.5, 2.0, 0.0),
        ),
    );
    let character = spawn(
        &mut app,
        (
            CharacterController::default(),
            Transform::from_xyz(0.0, 1.0, 0.0),
        ),
    );
    move_character(&mut app, character, -Vec3::Y);
    let landed = output(&app, character);
    let floor = landed.ground.expect("standing on the ground");
    assert_eq!((floor.collider, floor.body), (ground, ground));
    assert_near(floor.normal, Vec3::Y, 1e-3);
    assert_eq!(floor.face_index, None);
    assert!(!floor.character);
    assert_eq!(landed.hits, [floor]);

    move_character(&mut app, character, Vec3::new(3.0, -0.1, 0.0));
    let walked = output(&app, character);
    let side = walked
        .hits
        .iter()
        .find(|hit| hit.collider == wall)
        .expect("a wall hit");
    assert_near(side.normal, Vec3::NEG_X, 1e-3);
    assert!((side.point.x - 1.4).abs() < 0.03, "{side:?}");
    assert!(side.direction.x > 0.9);
    assert_eq!(walked.ground.map(|g| g.collider), Some(ground));

    // Jumping leaves the ground.
    move_character(&mut app, character, Vec3::Y);
    let jumped = output(&app, character);
    assert_eq!((jumped.ground, jumped.hits.len()), (None, 0));
}

#[test]
fn the_ground_normal_follows_a_slope() {
    let mut app = test_app();
    let tilt = Quat::from_rotation_z(0.3);
    let ramp = spawn(
        &mut app,
        (
            Collider::cuboid(10.0, 1.0, 10.0),
            Transform::from_rotation(tilt),
        ),
    );
    let character = spawn(
        &mut app,
        (
            CharacterController::default(),
            Transform::from_xyz(0.0, 2.0, 0.0),
        ),
    );
    move_character(&mut app, character, Vec3::NEG_Y * 2.0);
    let ground = output(&app, character).ground.expect("on the ramp");
    assert_eq!(ground.collider, ramp);
    assert_near(ground.normal, tilt * Vec3::Y, 0.01);
}

#[test]
fn push_force_pushes_dynamic_bodies() {
    let mut app = test_app();
    spawn(&mut app, Collider::half_space(Dir3::Y));
    let crate_at = |app: &mut App, z: f32| {
        spawn(
            app,
            (
                RigidBody::Dynamic,
                Collider::cuboid(1.0, 1.0, 1.0),
                Transform::from_xyz(1.5, 0.5, z),
            ),
        )
    };
    let pushed = crate_at(&mut app, 0.0);
    let still = crate_at(&mut app, 5.0);
    let pusher = spawn(
        &mut app,
        (
            CharacterController {
                push_force: 40.0,
                ..default()
            },
            Transform::from_xyz(0.0, 0.82, 0.0),
        ),
    );
    let walker = spawn(
        &mut app,
        (
            CharacterController::default(),
            Transform::from_xyz(0.0, 0.82, 5.0),
        ),
    );
    step(&mut app, 30);
    for _ in 0..60 {
        for character in [pusher, walker] {
            app.world_mut()
                .commands()
                .entity(character)
                .move_character(Vec3::new(0.05, -0.01, 0.0));
        }
        step(&mut app, 1);
    }
    let pushed_x = translation(&app, pushed).x;
    assert!(pushed_x > 2.0, "pushed to {pushed_x}");
    assert!(translation(&app, pusher).x > 0.5);
    assert_near(translation(&app, still), Vec3::new(1.5, 0.5, 5.0), 0.01);
    assert!(translation(&app, walker).x < 0.72, "blocked by the crate");
}

#[test]
fn box_controllers_stand_on_their_half_height() {
    let mut app = test_app();
    spawn(&mut app, Collider::half_space(Dir3::Y));
    let character = spawn(
        &mut app,
        (
            CharacterController::cuboid(0.6, 1.6, 0.6),
            Transform::from_xyz(0.0, 2.0, 0.0),
        ),
    );
    move_character(&mut app, character, Vec3::NEG_Y * 2.0);
    assert!(output(&app, character).hit_below);
    assert_near(translation(&app, character), Vec3::Y * 0.82, 0.01);
}

#[test]
fn characters_collide_with_cylinders_and_cones() {
    let mut app = test_app();
    spawn(&mut app, Collider::half_space(Dir3::Y));
    let pillar = spawn(
        &mut app,
        (
            Collider::cylinder(0.5, 4.0),
            Transform::from_xyz(2.0, 2.0, 0.0),
        ),
    );
    let cone = spawn(
        &mut app,
        (Collider::cone(1.0, 2.0), Transform::from_xyz(2.0, 1.0, 5.0)),
    );
    let at = |app: &mut App, z: f32| {
        spawn(
            app,
            (
                CharacterController::default(),
                Transform::from_xyz(0.0, 0.82, z),
            ),
        )
    };
    let (by_pillar, by_cone) = (at(&mut app, 0.0), at(&mut app, 5.0));
    for character in [by_pillar, by_cone] {
        move_character(&mut app, character, Vec3::new(3.0, -0.01, 0.0));
    }
    // The capsule stops at the 32-sided stand-in, within its contact offset.
    let x = translation(&app, by_pillar).x;
    assert!((x - 1.18).abs() < 0.03, "stopped at {x}");
    assert!(
        output(&app, by_pillar)
            .hits
            .iter()
            .any(|h| h.collider == pillar)
    );
    // At the capsule's lower sphere (y = 0.52) the cone's radius is 0.74.
    let x = translation(&app, by_cone).x;
    assert!(x < 1.0 && x > 0.5, "stopped at {x}");
    assert!(
        output(&app, by_cone)
            .hits
            .iter()
            .any(|h| h.collider == cone)
    );
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn the_up_direction_orients_the_character() {
    let mut app = test_app();
    let wall = spawn(&mut app, Collider::half_space(Dir3::X));
    let character = spawn(
        &mut app,
        (
            CharacterController {
                up: Dir3::X,
                ..default()
            },
            Transform::from_xyz(3.0, 0.0, 0.0),
        ),
    );
    move_character(&mut app, character, Vec3::NEG_X * 3.0);
    let moved = output(&app, character);
    assert!(moved.hit_below, "{moved:?}");
    assert_eq!(moved.ground.map(|g| g.collider), Some(wall));
    // The capsule's half height (0.8) lies along X.
    assert_near(translation(&app, character), Vec3::X * 0.82, 0.01);
}

#[test]
fn characters_hit_each_other() {
    let mut app = test_app();
    spawn(&mut app, Collider::half_space(Dir3::Y));
    let at = |app: &mut App, x: f32| {
        spawn(
            app,
            (
                CharacterController::default(),
                Transform::from_xyz(x, 0.82, 0.0),
            ),
        )
    };
    let (walker, standing) = (at(&mut app, 0.0), at(&mut app, 2.0));
    move_character(&mut app, walker, Vec3::new(3.0, -0.01, 0.0));
    let hit = output(&app, walker)
        .hits
        .into_iter()
        .find(|hit| hit.character)
        .expect("a character hit");
    assert_eq!((hit.collider, hit.body), (standing, standing));
    assert!(translation(&app, walker).x < 1.45);
}

#[test]
fn short_moves_are_skipped() {
    let mut app = test_app();
    let character = spawn(
        &mut app,
        CharacterController {
            min_move_distance: 0.1,
            ..default()
        },
    );
    move_character(&mut app, character, Vec3::X * 0.05);
    assert_eq!(translation(&app, character), Vec3::ZERO);
    move_character(&mut app, character, Vec3::X * 0.5);
    assert_near(translation(&app, character), Vec3::X * 0.5, 1e-4);

    app.world_mut()
        .entity_mut(character)
        .insert(CharacterController {
            push_force: -1.0,
            ..default()
        });
    move_character(&mut app, character, Vec3::X);
    assert!(has::<PhysicsError>(&app, character));
}
