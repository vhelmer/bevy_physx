//! The physics schedule runs once per fixed tick and reports its progress.

mod common;

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

#[test]
fn steps_once_per_fixed_tick() {
    let mut app = test_app();
    let before = stats(&app);

    step(&mut app, 10);

    let after = stats(&app);
    assert_eq!(after.steps - before.steps, 10);
    let simulated = after.simulated_seconds - before.simulated_seconds;
    assert!(
        (simulated - 10.0 * FIXED_DT).abs() < 1e-6,
        "simulated {simulated} s"
    );
    assert_eq!(after.rigid_actors, 0);
    assert_eq!(after.physx_reports, 0, "PhysX reported errors or warnings");
}

#[test]
fn custom_systems_can_be_ordered_against_physics_sets() {
    #[derive(Resource, Default)]
    struct Order(Vec<&'static str>);

    let mut app = test_app();
    app.init_resource::<Order>().add_systems(
        PhysicsSchedule,
        (
            (|mut o: ResMut<Order>| o.0.push("before")).before(PhysicsSystems::Step),
            (|mut o: ResMut<Order>, s: Res<PhysicsStats>| {
                o.0.push(if s.steps > 0 { "after" } else { "no step" });
            })
            .after(PhysicsSystems::Step),
        ),
    );

    step(&mut app, 1);

    assert_eq!(app.world().resource::<Order>().0, ["before", "after"]);
}

#[test]
fn pausing_virtual_time_pauses_physics() {
    let mut app = test_app();
    step(&mut app, 2);
    app.world_mut().resource_mut::<Time<Virtual>>().pause();
    let paused_at = stats(&app).steps;

    step(&mut app, 5);

    assert_eq!(stats(&app).steps, paused_at);
}

#[test]
fn gravity_changes_are_accepted() {
    let mut app = test_app();
    app.world_mut().resource_mut::<Gravity>().0 = Vec3::new(0.0, -1.62, 0.0);
    step(&mut app, 2);
    assert_eq!(stats(&app).physx_reports, 0);
}
