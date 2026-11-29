//! Colliders: compound shapes, hierarchy, scale, materials and invalid input.

mod common;

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

fn ground(app: &mut App) -> Entity {
    app.world_mut().spawn(Collider::half_space(Dir3::Y)).id()
}

#[test]
fn child_colliders_form_a_compound_body() {
    let mut app = test_app();
    ground(&mut app);
    let body = app
        .world_mut()
        .spawn((RigidBody::Dynamic, Transform::from_xyz(0.0, 5.0, 0.0)))
        .id();
    let foot = app
        .world_mut()
        .spawn((
            Collider::sphere(0.5),
            Transform::from_xyz(0.0, -1.0, 0.0),
            ChildOf(body),
        ))
        .id();

    step(&mut app, 256);

    // The body rests on its child sphere, whose center is 1 below the body origin.
    assert_near(translation(&app, body), Vec3::new(0.0, 1.5, 0.0), 0.02);
    assert_eq!(get::<ColliderOf>(&app, foot).body(), body);
    assert_eq!(stats(&app).rigid_actors, 2);
}

#[test]
fn colliders_follow_reparenting() {
    let mut app = weightless_app();
    let a = app.world_mut().spawn(RigidBody::Dynamic).id();
    let b = app.world_mut().spawn(RigidBody::Dynamic).id();
    let collider = app
        .world_mut()
        .spawn((Collider::sphere(0.5), ChildOf(a)))
        .id();
    step(&mut app, 1);
    assert_eq!(get::<ColliderOf>(&app, collider).body(), a);

    app.world_mut().entity_mut(collider).insert(ChildOf(b));
    step(&mut app, 1);
    assert_eq!(get::<ColliderOf>(&app, collider).body(), b);

    // Detached from every body, it becomes static on its own.
    app.world_mut().entity_mut(collider).remove::<ChildOf>();
    step(&mut app, 1);
    assert_eq!(get::<ColliderOf>(&app, collider).body(), collider);
    assert_eq!(stats(&app).rigid_actors, 3);
}

#[test]
fn a_body_added_above_a_static_collider_takes_it_over() {
    let mut app = test_app();
    let parent = app
        .world_mut()
        .spawn(Transform::from_xyz(0.0, 10.0, 0.0))
        .id();
    let collider = app
        .world_mut()
        .spawn((Collider::sphere(0.5), ChildOf(parent)))
        .id();
    step(&mut app, 4);
    assert_eq!(get::<ColliderOf>(&app, collider).body(), collider);
    assert_eq!(translation(&app, parent).y, 10.0);

    app.world_mut()
        .entity_mut(parent)
        .insert(RigidBody::Dynamic);
    step(&mut app, 16);

    assert_eq!(get::<ColliderOf>(&app, collider).body(), parent);
    assert_eq!(
        stats(&app).rigid_actors,
        1,
        "the implicit static body is released"
    );
    assert!(translation(&app, parent).y < 10.0);
}

#[test]
fn removing_a_collider_detaches_it() {
    let mut app = test_app();
    ground(&mut app);
    let body = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(0.0, 0.5, 0.0),
        ))
        .id();
    step(&mut app, 8);
    app.world_mut().entity_mut(body).remove::<Collider>();
    step(&mut app, 32);

    // Without a shape it falls through the ground.
    assert!(translation(&app, body).y < 0.0);
    assert!(!has::<ColliderOf>(&app, body));
}

#[test]
fn scale_is_baked_into_the_shape() {
    let mut app = test_app();
    ground(&mut app);
    let ball = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(0.0, 3.0, 0.0).with_scale(Vec3::splat(2.0)),
        ))
        .id();
    step(&mut app, 192);
    assert_near(translation(&app, ball), Vec3::new(0.0, 1.0, 0.0), 0.02);
    assert_eq!(get::<Transform>(&app, ball).scale, Vec3::splat(2.0));

    // Changing the scale rebuilds the shape.
    app.world_mut().get_mut::<Transform>(ball).unwrap().scale = Vec3::ONE;
    step(&mut app, 192);
    assert_near(translation(&app, ball), Vec3::new(0.0, 0.5, 0.0), 0.02);
}

#[test]
fn capsules_stand_along_y() {
    let mut app = test_app();
    ground(&mut app);
    let capsule = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::capsule(0.5, 2.0),
            Transform::from_xyz(0.0, 3.0, 0.0),
        ))
        .id();
    step(&mut app, 64);
    // Radius 0.5 plus half the cylinder (1.0) above the ground; balancing on its tip
    // until it tips over, so only check the first second.
    assert_near(translation(&app, capsule), Vec3::new(0.0, 1.5, 0.0), 0.05);
}

#[test]
fn invalid_colliders_report_an_error_until_fixed() {
    let mut app = test_app();
    let body = app
        .world_mut()
        .spawn((RigidBody::Dynamic, Collider::sphere(-1.0)))
        .id();
    step(&mut app, 1);
    assert!(get::<PhysicsError>(&app, body).message.contains("radius"));
    assert_eq!(
        stats(&app).rigid_actors,
        1,
        "the body exists without the shape"
    );

    app.world_mut()
        .entity_mut(body)
        .insert(Collider::sphere(1.0));
    step(&mut app, 2);
    assert!(!has::<PhysicsError>(&app, body));
    assert_eq!(get::<ColliderOf>(&app, body).body(), body);
}

#[test]
fn half_spaces_are_only_allowed_on_static_bodies() {
    let mut app = test_app();
    let body = app
        .world_mut()
        .spawn((RigidBody::Dynamic, Collider::half_space(Dir3::Y)))
        .id();
    step(&mut app, 1);
    assert!(has::<PhysicsError>(&app, body));

    app.world_mut().entity_mut(body).insert(RigidBody::Static);
    step(&mut app, 2);
    assert!(!has::<PhysicsError>(&app, body));
}

#[test]
fn invalid_transforms_do_not_panic() {
    let mut app = test_app();
    let body = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(1.0),
            Transform::from_xyz(f32::NAN, 0.0, 0.0),
        ))
        .id();
    step(&mut app, 1);
    assert!(has::<PhysicsError>(&app, body));
    assert_eq!(stats(&app).rigid_actors, 0);

    app.world_mut()
        .get_mut::<Transform>(body)
        .unwrap()
        .translation = Vec3::ZERO;
    step(&mut app, 2);
    assert!(!has::<PhysicsError>(&app, body));
    assert_eq!(stats(&app).rigid_actors, 1);
}

/// Drops a ball on the ground and returns the highest point after the first bounce.
fn bounce_height(material: PhysicsMaterial) -> f32 {
    let mut app = test_app();
    ground(&mut app);
    let ball = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            material,
            Transform::from_xyz(0.0, 2.5, 0.0),
        ))
        .id();
    let mut bounced = false;
    let mut highest = f32::MIN;
    for _ in 0..256 {
        step(&mut app, 1);
        let v = get::<LinearVelocity>(&app, ball).y;
        bounced |= v > 0.0;
        if bounced {
            highest = highest.max(translation(&app, ball).y);
        }
    }
    highest
}

#[test]
fn restitution_controls_bounciness() {
    let bouncy = PhysicsMaterial {
        restitution: 0.9,
        restitution_combine: CombineMode::Max,
        ..default()
    };
    let height = bounce_height(bouncy);
    // 0.9² of the 2 m drop, minus solver losses.
    assert!(height > 0.5 + 0.7 * 2.0, "bounced to {height}");

    let dead = bounce_height(PhysicsMaterial::new(0.5, 0.0));
    assert!(dead < 0.6, "bounced to {dead}");
}

#[test]
fn the_default_material_applies_to_colliders_without_one() {
    let mut app = test_app();
    app.world_mut().resource_mut::<DefaultMaterial>().0 = PhysicsMaterial {
        restitution: 1.0,
        restitution_combine: CombineMode::Max,
        ..default()
    };
    ground(&mut app);
    let ball = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(0.0, 2.0, 0.0),
        ))
        .id();
    let mut bounced = false;
    for _ in 0..128 {
        step(&mut app, 1);
        bounced |= get::<LinearVelocity>(&app, ball).y > 1.0;
    }
    assert!(bounced);
}

#[test]
fn removing_a_material_keeps_the_body_error() {
    let mut app = test_app();
    let body = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            PhysicsMaterial::default(),
            Transform::from_xyz(f32::NAN, 0.0, 0.0),
        ))
        .id();
    step(&mut app, 1);
    assert!(has::<PhysicsError>(&app, body));

    app.world_mut().entity_mut(body).remove::<PhysicsMaterial>();
    step(&mut app, 1);
    assert!(has::<PhysicsError>(&app, body));
}

/// The mass of a weightless body with `collider`, measured by an impulse.
fn mass_of(collider: Collider) -> f32 {
    let mut app = weightless_app();
    let body = app.world_mut().spawn((RigidBody::Dynamic, collider)).id();
    step(&mut app, 1);
    app.world_mut()
        .commands()
        .entity(body)
        .apply_impulse(Vec3::X);
    app.world_mut().flush();
    step(&mut app, 1);
    1.0 / get::<LinearVelocity>(&app, body).x
}

#[test]
fn cylinders_and_cones_have_the_mass_of_their_volume() {
    let pi = std::f32::consts::PI;
    let cylinder = mass_of(Collider::cylinder(0.5, 2.0));
    assert!((cylinder - pi * 0.25 * 2.0).abs() < 1e-3, "{cylinder}");
    let cone = mass_of(Collider::cone(0.5, 2.0));
    assert!((cone - pi * 0.25 * 2.0 / 3.0).abs() < 1e-3, "{cone}");
}

#[test]
fn cylinders_and_cones_stand_along_y() {
    let mut app = test_app();
    ground(&mut app);
    let spawn = |app: &mut App, collider, x| {
        app.world_mut()
            .spawn((
                RigidBody::Dynamic,
                collider,
                Transform::from_xyz(x, 3.0, 0.0),
            ))
            .id()
    };
    let cylinder = spawn(&mut app, Collider::cylinder(0.5, 2.0), 0.0);
    let cone = spawn(&mut app, Collider::cone(0.5, 2.0), 3.0);
    // Scaled like other primitives.
    let wide = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::cylinder(0.5, 1.0),
            Transform::from_xyz(6.0, 3.0, 0.0).with_scale(Vec3::new(2.0, 2.0, 2.0)),
        ))
        .id();
    step(&mut app, 256);
    // Each stands on its base, centered halfway up its height.
    assert_near(translation(&app, cylinder), Vec3::new(0.0, 1.0, 0.0), 0.02);
    assert_near(translation(&app, cone), Vec3::new(3.0, 1.0, 0.0), 0.02);
    assert_near(translation(&app, wide), Vec3::new(6.0, 1.0, 0.0), 0.02);
    for body in [cylinder, cone, wide] {
        let up = get::<Transform>(&app, body).rotation * Vec3::Y;
        assert!(up.y > 0.999, "{up}");
        assert!(!has::<PhysicsError>(&app, body));
    }
}

#[test]
fn invalid_cylinders_and_cones_report_an_error() {
    let mut app = test_app();
    let cylinder = app.world_mut().spawn(Collider::cylinder(0.0, 1.0)).id();
    let cone = app.world_mut().spawn(Collider::cone(1.0, f32::NAN)).id();
    step(&mut app, 1);
    assert!(has::<PhysicsError>(&app, cylinder) && has::<PhysicsError>(&app, cone));
}

fn resting_height(offsets: ColliderOffsets) -> f32 {
    let mut app = test_app();
    ground(&mut app);
    let cube = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::cuboid(1.0, 1.0, 1.0),
            Transform::from_xyz(0.0, 1.0, 0.0),
            offsets,
        ))
        .id();
    step(&mut app, 256);
    assert!(!has::<PhysicsError>(&app, cube));
    translation(&app, cube).y
}

#[test]
fn rest_offsets_change_the_resting_height() {
    let default = resting_height(ColliderOffsets::default());
    assert!((default - 0.5).abs() < 0.01, "{default}");
    let floating = resting_height(ColliderOffsets {
        contact: Some(0.2),
        rest: Some(0.1),
    });
    assert!((floating - 0.6).abs() < 0.01, "{floating}");
    let sunk = resting_height(ColliderOffsets {
        contact: None,
        rest: Some(-0.1),
    });
    assert!((sunk - 0.4).abs() < 0.01, "{sunk}");
}

#[test]
fn invalid_offsets_report_an_error_until_fixed() {
    let mut app = test_app();
    let collider = app
        .world_mut()
        .spawn((
            Collider::sphere(1.0),
            ColliderOffsets {
                contact: Some(0.1),
                rest: Some(0.1),
            },
        ))
        .id();
    // The default contact offset (0.02) does not exceed this rest offset.
    let implicit = app
        .world_mut()
        .spawn((
            Collider::sphere(1.0),
            Transform::from_xyz(5.0, 0.0, 0.0),
            ColliderOffsets {
                contact: None,
                rest: Some(0.5),
            },
        ))
        .id();
    step(&mut app, 1);
    assert!(has::<PhysicsError>(&app, collider) && has::<PhysicsError>(&app, implicit));
    app.world_mut()
        .entity_mut(collider)
        .insert(ColliderOffsets::default());
    app.world_mut()
        .entity_mut(implicit)
        .remove::<ColliderOffsets>();
    step(&mut app, 1);
    assert!(!has::<PhysicsError>(&app, collider) && !has::<PhysicsError>(&app, implicit));
    assert_eq!(stats(&app).physx_reports, 0);
}
