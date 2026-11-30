//! Mass, damping, limits, forces, impulses, CCD and sleep.

mod common;

use std::f32::consts::PI;

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

const DT: f32 = FIXED_DT as f32;

fn spawn(app: &mut App, bundle: impl Bundle) -> Entity {
    app.world_mut().spawn(bundle).id()
}

fn velocity(app: &App, entity: Entity) -> Vec3 {
    get::<LinearVelocity>(app, entity).0
}

fn impulse(app: &mut App, entity: Entity, j: Vec3) {
    app.world_mut().commands().entity(entity).apply_impulse(j);
    app.world_mut().flush();
}

#[test]
fn linear_damping_decays_velocity() {
    let mut app = weightless_app();
    let ball = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            LinearDamping(1.0),
            LinearVelocity(Vec3::X * 10.0),
        ),
    );
    step(&mut app, 32);
    let expected = 10.0 * (1.0 - DT).powi(32);
    assert!(
        (velocity(&app, ball).x - expected).abs() < 1e-3,
        "{}",
        velocity(&app, ball)
    );

    // Removing the component restores the default of no damping.
    app.world_mut().entity_mut(ball).remove::<LinearDamping>();
    step(&mut app, 1);
    let v = velocity(&app, ball).x;
    step(&mut app, 16);
    assert!((velocity(&app, ball).x - v).abs() < 1e-5);
}

#[test]
fn locked_axes_prevent_motion() {
    let mut app = test_app();
    let ball = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            LockedAxes::new().lock_translation_y(),
            Transform::from_xyz(0.0, 5.0, 0.0),
            AngularVelocity(Vec3::Y),
        ),
    );
    step(&mut app, 32);
    assert_eq!(translation(&app, ball).y, 5.0);

    app.world_mut()
        .entity_mut(ball)
        .insert(LockedAxes::ROTATION_LOCKED);
    step(&mut app, 4);
    assert_eq!(get::<AngularVelocity>(&app, ball).0, Vec3::ZERO);
    assert!(translation(&app, ball).y < 5.0, "Y is free again");
}

#[test]
fn impulses_use_the_computed_mass() {
    let mut app = weightless_app();
    let ball = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(1.0),
            ColliderDensity(2.0),
        ),
    );
    step(&mut app, 1);
    impulse(&mut app, ball, Vec3::X * 10.0);
    step(&mut app, 1);
    let mass = 2.0 * 4.0 / 3.0 * PI;
    assert_near(velocity(&app, ball), Vec3::X * 10.0 / mass, 1e-4);
}

#[test]
fn mass_overrides_replace_the_computed_mass() {
    let mut app = weightless_app();
    let ball = spawn(
        &mut app,
        (RigidBody::Dynamic, Collider::sphere(1.0), Mass(4.0)),
    );
    step(&mut app, 1);
    impulse(&mut app, ball, Vec3::X * 8.0);
    step(&mut app, 1);
    assert_near(velocity(&app, ball), Vec3::X * 2.0, 1e-4);

    // Removing the override goes back to density 1.
    app.world_mut().entity_mut(ball).remove::<Mass>();
    app.world_mut().get_mut::<LinearVelocity>(ball).unwrap().0 = Vec3::ZERO;
    step(&mut app, 1);
    impulse(&mut app, ball, Vec3::X * 8.0);
    step(&mut app, 1);
    assert_near(velocity(&app, ball), Vec3::X * 8.0 / (4.0 / 3.0 * PI), 1e-4);
}

#[test]
fn angular_inertia_override_and_angular_impulse() {
    let mut app = weightless_app();
    let body = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::cuboid(1.0, 1.0, 1.0),
            AngularInertia(Vec3::splat(2.0)),
        ),
    );
    step(&mut app, 1);
    app.world_mut()
        .commands()
        .entity(body)
        .apply_angular_impulse(Vec3::Y * 4.0);
    app.world_mut().flush();
    step(&mut app, 1);
    assert_near(get::<AngularVelocity>(&app, body).0, Vec3::Y * 2.0, 1e-4);
}

#[test]
fn constant_force_accelerates_and_speed_is_limited() {
    let mut app = weightless_app();
    let body = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Mass(2.0),
            ConstantForce(Vec3::X * 2.0),
        ),
    );
    step(&mut app, 32);
    assert_near(velocity(&app, body), Vec3::X * 32.0 * DT, 1e-4);

    app.world_mut()
        .entity_mut(body)
        .insert(MaxLinearSpeed(0.25));
    step(&mut app, 4);
    assert!(
        velocity(&app, body).length() <= 0.25 + 1e-4,
        "{}",
        velocity(&app, body)
    );
}

#[test]
fn gravity_scale_multiplies_gravity() {
    let mut app = test_app();
    let floating = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            GravityScale(0.0),
            Transform::from_xyz(0.0, 10.0, 0.0),
        ),
    );
    let heavy = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            GravityScale(2.0),
            Transform::from_xyz(5.0, 10.0, 0.0),
        ),
    );
    let n = 32;
    step(&mut app, n);

    assert_eq!(translation(&app, floating).y, 10.0);
    let n = n as f32;
    let expected = 10.0 - 2.0 * 9.81 * DT * DT * n * (n + 1.0) / 2.0;
    assert!(
        (translation(&app, heavy).y - expected).abs() < 1e-3,
        "{}",
        translation(&app, heavy)
    );

    // Removing the scale restores normal gravity.
    app.world_mut()
        .entity_mut(floating)
        .remove::<GravityScale>();
    step(&mut app, 8);
    assert!(translation(&app, floating).y < 10.0);
}

#[test]
fn kinematic_bodies_move_by_their_velocity() {
    let mut app = test_app();
    let platform = spawn(
        &mut app,
        (
            RigidBody::Kinematic,
            Collider::cuboid(2.0, 0.2, 2.0),
            LinearVelocity(Vec3::X),
            AngularVelocity(Vec3::Y * 0.5),
        ),
    );
    step(&mut app, 64);
    assert_near(translation(&app, platform), Vec3::X, 1e-3);
    let (_, angle) = get::<Transform>(&app, platform).rotation.to_axis_angle();
    assert!((angle - 0.5).abs() < 1e-3, "angle {angle}");
    // Physics leaves the velocity of kinematic bodies alone.
    assert_eq!(velocity(&app, platform), Vec3::X);
}

/// Shoots a small fast ball at a thin wall; returns where the ball ends up.
fn shoot_at_wall(ccd: impl Bundle) -> f32 {
    let mut app = weightless_app();
    spawn(
        &mut app,
        (
            Collider::cuboid(0.1, 10.0, 10.0),
            Transform::from_xyz(5.0, 0.0, 0.0),
        ),
    );
    let ball = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.1),
            LinearVelocity(Vec3::X * 300.0),
            ccd,
        ),
    );
    step(&mut app, 8);
    translation(&app, ball).x
}

#[test]
fn ccd_prevents_tunneling() {
    assert!(
        shoot_at_wall(()) > 5.0,
        "without CCD the ball tunnels (control)"
    );
    assert!(shoot_at_wall(Ccd) < 5.0, "with CCD the ball stays in front");
    assert!(
        shoot_at_wall(SpeculativeCcd) < 5.0,
        "with speculative CCD the ball stays in front"
    );
}

#[test]
fn resting_bodies_fall_asleep_and_wake_on_command() {
    let mut app = test_app();
    app.world_mut().spawn(Collider::half_space(Dir3::Y));
    let ball = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::cuboid(1.0, 1.0, 1.0),
            Transform::from_xyz(0.0, 0.6, 0.0),
        ),
    );
    let mut steps = 0;
    while !has::<Sleeping>(&app, ball) {
        step(&mut app, 1);
        steps += 1;
        assert!(steps < 64 * 5, "the box never fell asleep");
    }
    assert_eq!(velocity(&app, ball), Vec3::ZERO);

    app.world_mut().commands().entity(ball).wake_up();
    app.world_mut().flush();
    step(&mut app, 1);
    assert!(!has::<Sleeping>(&app, ball));

    app.world_mut().commands().entity(ball).put_to_sleep();
    app.world_mut().flush();
    step(&mut app, 1);
    assert!(has::<Sleeping>(&app, ball));

    // An impulse wakes it.
    impulse(&mut app, ball, Vec3::Y * 10.0);
    step(&mut app, 1);
    assert!(!has::<Sleeping>(&app, ball));
    assert!(velocity(&app, ball).y > 0.0);
}

#[test]
fn a_zero_sleep_threshold_keeps_bodies_awake() {
    let mut app = test_app();
    app.world_mut().spawn(Collider::half_space(Dir3::Y));
    let ball = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::cuboid(1.0, 1.0, 1.0),
            SleepThreshold(0.0),
            Transform::from_xyz(0.0, 0.6, 0.0),
        ),
    );
    step(&mut app, 64 * 5);
    assert!(!has::<Sleeping>(&app, ball));
}

#[test]
fn invalid_properties_report_an_error() {
    let mut app = test_app();
    let ball = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            LinearDamping(-1.0),
        ),
    );
    step(&mut app, 1);
    assert!(
        get::<PhysicsError>(&app, ball)
            .message
            .contains("motion properties")
    );

    let heavy = spawn(
        &mut app,
        (RigidBody::Dynamic, Collider::sphere(0.5), Mass(0.0)),
    );
    step(&mut app, 1);
    assert!(get::<PhysicsError>(&app, heavy).message.contains("mass"));
}

#[test]
fn a_body_that_stops_being_dynamic_is_not_sleeping() {
    let mut app = weightless_app();
    let a = spawn(&mut app, (RigidBody::Dynamic, Collider::sphere(0.5)));
    let b = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(5.0, 0.0, 0.0),
        ),
    );
    step(&mut app, 1);
    for entity in [a, b] {
        app.world_mut().commands().entity(entity).put_to_sleep();
    }
    app.world_mut().flush();
    step(&mut app, 1);
    assert!(has::<Sleeping>(&app, a) && has::<Sleeping>(&app, b));

    app.world_mut().entity_mut(a).insert(RigidBody::Static);
    app.world_mut().entity_mut(b).remove::<RigidBody>();
    step(&mut app, 1);
    assert!(!has::<Sleeping>(&app, a));
    assert!(!has::<Sleeping>(&app, b));
}

#[test]
fn solver_iterations_are_validated() {
    let mut app = test_app();
    let valid = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            SolverIterations {
                position: 16,
                velocity: 4,
            },
        ),
    );
    let invalid = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(5.0, 0.0, 0.0),
            SolverIterations {
                position: 0,
                velocity: 1,
            },
        ),
    );
    step(&mut app, 2);
    assert!(!has::<PhysicsError>(&app, valid));
    assert!(
        get::<PhysicsError>(&app, invalid)
            .message
            .contains("motion properties")
    );
}

/// The upward speed of a unit cube spawned half inside the ground, after one step.
fn push_out_speed(limit: impl Bundle) -> f32 {
    let mut app = weightless_app();
    spawn(&mut app, Collider::half_space(Dir3::Y));
    let cube = spawn(
        &mut app,
        (RigidBody::Dynamic, Collider::cuboid(1.0, 1.0, 1.0), limit),
    );
    step(&mut app, 2);
    velocity(&app, cube).y
}

#[test]
fn max_depenetration_speed_limits_the_push_out() {
    let free = push_out_speed(());
    let limited = push_out_speed(MaxDepenetrationSpeed(0.5));
    assert!(free > 2.0, "{free}");
    assert!(limited > 0.0 && limited <= 0.51, "{limited}");
}

#[test]
fn a_zero_contact_impulse_lets_bodies_pass_through() {
    let mut app = test_app();
    spawn(&mut app, Collider::half_space(Dir3::Y));
    let held = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(0.0, 1.0, 0.0),
            MaxContactImpulse(1e6),
        ),
    );
    let sinking = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(3.0, 1.0, 0.0),
            MaxContactImpulse(0.0),
        ),
    );
    step(&mut app, 120);
    assert!((translation(&app, held).y - 0.5).abs() < 0.02);
    assert!(translation(&app, sinking).y < -1.0);
}

fn bounces(plugin: PhysicsPlugin) -> bool {
    let mut app = test_app_with(plugin);
    spawn(&mut app, Collider::half_space(Dir3::Y));
    let ball = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            PhysicsMaterial::new(0.5, 1.0),
            Transform::from_xyz(0.0, 2.0, 0.0),
        ),
    );
    (0..120).any(|_| {
        step(&mut app, 1);
        velocity(&app, ball).y > 0.5
    })
}

#[test]
fn the_bounce_threshold_and_pcm_are_scene_settings() {
    assert!(bounces(PhysicsPlugin::default()));
    // The ball hits the ground at about 5 units per second.
    assert!(!bounces(PhysicsPlugin {
        bounce_threshold: Some(10.0),
        ..default()
    }));
    assert!(bounces(PhysicsPlugin {
        pcm: false,
        ..default()
    }));
}

/// Asserts that a computed inertia, rotated back into the body frame, is `expected`.
fn assert_inertia(computed: &ComputedMass, expected: Vec3) {
    let rotation = Mat3::from_quat(computed.inertia_rotation);
    let tensor = rotation * Mat3::from_diagonal(computed.principal_inertia) * rotation.transpose();
    let expected = Mat3::from_diagonal(expected);
    assert!(
        tensor.abs_diff_eq(expected, 1e-4),
        "{tensor:?} != {expected:?}"
    );
}

#[test]
fn computed_mass_reports_what_physx_simulates_with() {
    let mut app = weightless_app();
    // A 2 x 1 x 1 box of density 1.
    let block = spawn(
        &mut app,
        (RigidBody::Dynamic, Collider::cuboid(2.0, 1.0, 1.0)),
    );
    // Two equal spheres, one on a child entity, put the center between them.
    let dumbbell = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Transform::from_xyz(10.0, 0.0, 0.0),
        ),
    );
    app.world_mut().spawn((
        Collider::sphere(0.5),
        Transform::from_xyz(2.0, 0.0, 0.0),
        ChildOf(dumbbell),
    ));
    let overridden = spawn(
        &mut app,
        (
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            Mass(5.0),
            CenterOfMass(Vec3::Y),
            Transform::from_xyz(-10.0, 0.0, 0.0),
        ),
    );
    let wall = spawn(
        &mut app,
        (
            RigidBody::Static,
            Collider::cuboid(1.0, 1.0, 1.0),
            Transform::from_xyz(0.0, 10.0, 0.0),
        ),
    );
    let link = spawn(
        &mut app,
        (
            Articulation::default(),
            Collider::sphere(0.25),
            Mass(1.5),
            Transform::from_xyz(0.0, -10.0, 0.0),
        ),
    );
    step(&mut app, 1);

    let computed = get::<ComputedMass>(&app, block);
    assert!((computed.mass - 2.0).abs() < 1e-4, "{computed:?}");
    assert!(computed.center_of_mass.length() < 1e-5);
    let m = 2.0 / 12.0;
    assert_inertia(&computed, Vec3::new(m * 2.0, m * 5.0, m * 5.0));

    let computed = get::<ComputedMass>(&app, dumbbell);
    assert!(
        (computed.center_of_mass - Vec3::X).length() < 1e-4,
        "{computed:?}"
    );

    let computed = get::<ComputedMass>(&app, overridden);
    assert_eq!(computed.mass, 5.0);
    assert_eq!(computed.center_of_mass, Vec3::Y);

    assert_eq!(get::<ComputedMass>(&app, wall), ComputedMass::default());
    assert_eq!(get::<ComputedMass>(&app, link).mass, 1.5);

    // Changing an override updates it.
    app.world_mut().entity_mut(overridden).insert(Mass(2.0));
    step(&mut app, 1);
    assert_eq!(get::<ComputedMass>(&app, overridden).mass, 2.0);
}

#[test]
fn impulses_and_forces_at_a_point_also_turn_the_body() {
    let mut app = weightless_app();
    let spawn_block = |app: &mut App, x: f32| {
        spawn(
            app,
            (
                RigidBody::Dynamic,
                Collider::cuboid(2.0, 1.0, 1.0),
                Transform::from_xyz(x, 0.0, 0.0),
            ),
        )
    };
    let off_center = spawn_block(&mut app, 0.0);
    let centered = spawn_block(&mut app, 10.0);
    let pushed = spawn_block(&mut app, 20.0);
    step(&mut app, 1);
    {
        let mut commands = app.world_mut().commands();
        // At the end of the block, one unit from its center.
        commands
            .entity(off_center)
            .apply_impulse_at_point(Vec3::Y, Vec3::X);
        commands
            .entity(centered)
            .apply_impulse_at_point(Vec3::Y, Vec3::new(10.0, 0.0, 0.0));
        commands
            .entity(pushed)
            .apply_force_at_point(Vec3::Y * 4.0, Vec3::new(21.0, 0.0, 0.0));
    }
    app.world_mut().flush();
    step(&mut app, 1);

    // v = J / m, and ω = (r × J) / I with I = m (x² + y²) / 12 about Z.
    let inertia_z = 2.0 * 5.0 / 12.0;
    assert!((velocity(&app, off_center) - Vec3::Y * 0.5).length() < 1e-4);
    let spin = get::<AngularVelocity>(&app, off_center).0;
    assert!((spin - Vec3::Z / inertia_z).length() < 1e-3, "{spin}");
    assert!((velocity(&app, centered) - Vec3::Y * 0.5).length() < 1e-4);
    assert!(get::<AngularVelocity>(&app, centered).0.length() < 1e-5);

    // A force acts for one step only.
    let speed = velocity(&app, pushed).y;
    assert!((speed - 2.0 * DT).abs() < 1e-4, "{speed}");
    let spin = get::<AngularVelocity>(&app, pushed).0.z;
    assert!((spin - 4.0 * DT / inertia_z).abs() < 1e-3, "{spin}");
    step(&mut app, 4);
    assert!((velocity(&app, pushed).y - speed).abs() < 1e-5);

    // A force at the center of mass does not turn the body.
    app.world_mut()
        .commands()
        .entity(centered)
        .apply_force(Vec3::X * 2.0);
    app.world_mut().flush();
    step(&mut app, 1);
    assert!((velocity(&app, centered).x - DT).abs() < 1e-4);
    assert!(get::<AngularVelocity>(&app, centered).0.length() < 1e-5);
    assert_eq!(stats(&app).physx_reports, 0);
}
