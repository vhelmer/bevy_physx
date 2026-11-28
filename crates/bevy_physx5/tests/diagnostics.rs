//! Debug render and diagnostics.

mod common;

use bevy::diagnostic::{DiagnosticPath, DiagnosticsPlugin, DiagnosticsStore};
use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

fn physics() -> PhysicsPlugin {
    PhysicsPlugin {
        worker_threads: 0,
        ..default()
    }
}

#[test]
fn diagnostics_record_each_step() {
    let mut app = test_app_with_plugins(physics(), (DiagnosticsPlugin, PhysicsDiagnosticsPlugin));
    app.world_mut()
        .spawn((RigidBody::Dynamic, Collider::sphere(0.5)));
    app.world_mut().spawn(Collider::half_space(Dir3::Y));
    step(&mut app, 3);

    let stats = stats(&app);
    assert!(stats.schedule_time >= stats.step_time);
    let store = app.world().resource::<DiagnosticsStore>();
    let value = |path: &DiagnosticPath| store.get(path).and_then(|d| d.value()).unwrap();
    assert_eq!(value(&PhysicsDiagnosticsPlugin::RIGID_ACTORS), 2.0);
    assert_eq!(value(&PhysicsDiagnosticsPlugin::ACTIVE_BODIES), 1.0);
    assert!(value(&PhysicsDiagnosticsPlugin::STEP_TIME) >= 0.0);
    let measurements = store
        .get(&PhysicsDiagnosticsPlugin::STEP_TIME)
        .unwrap()
        .measurements()
        .count();
    assert_eq!(measurements, 3, "one measurement per step");
}

#[cfg(feature = "debug-render")]
#[test]
fn debug_render_follows_the_gizmo_config() {
    use bevy::gizmos::config::GizmoConfigStore;
    use bevy_physx5::{PhysicsDebugLines, PhysicsDebugPlugin, PhysicsGizmos};

    use bevy::asset::AssetPlugin;
    use bevy::gizmos::GizmoAsset;

    let mut app = test_app_with_plugins(
        physics(),
        (
            AssetPlugin::default(),
            // The part of `GizmoPlugin` that gizmo groups need, without rendering.
            |app: &mut App| {
                app.init_asset::<GizmoAsset>();
            },
            PhysicsDebugPlugin,
        ),
    );
    app.world_mut()
        .spawn((RigidBody::Dynamic, Collider::cuboid(1.0, 1.0, 1.0)));
    step(&mut app, 2);
    let lines = app.world().resource::<PhysicsDebugLines>().lines().len();
    // A box has 12 edges.
    assert!(lines >= 12, "{lines} lines");

    // More categories draw more.
    app.world_mut()
        .resource_mut::<GizmoConfigStore>()
        .config_mut::<PhysicsGizmos>()
        .1
        .body_axes = true;
    step(&mut app, 2);
    let more = app.world().resource::<PhysicsDebugLines>().lines().len();
    assert!(more > lines, "{more} <= {lines}");

    // Disabling the group turns PhysX visualization off.
    app.world_mut()
        .resource_mut::<GizmoConfigStore>()
        .config_mut::<PhysicsGizmos>()
        .0
        .enabled = false;
    step(&mut app, 2);
    assert!(
        app.world()
            .resource::<PhysicsDebugLines>()
            .lines()
            .is_empty()
    );
    assert_eq!(stats(&app).physx_reports, 0);
}
