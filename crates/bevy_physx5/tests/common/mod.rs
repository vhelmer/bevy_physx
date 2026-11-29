//! Headless test harness: build an app, step it deterministically, assert.
#![allow(dead_code)] // each test binary uses a different subset

use std::time::Duration;

use bevy::app::Plugins;
use bevy::prelude::*;
use bevy::time::{TimePlugin, TimeUpdateStrategy};
use bevy::transform::TransformPlugin;
use bevy_physx5::prelude::*;

/// Bevy's default fixed timestep (64 Hz).
pub const FIXED_DT: f64 = 1.0 / 64.0;

/// A minimal app with physics, where every `update()` advances time by exactly one
/// fixed timestep, so each update runs the physics schedule exactly once.
pub fn test_app() -> App {
    test_app_with(PhysicsPlugin {
        worker_threads: 0,
        ..default()
    })
}

pub fn test_app_with(plugin: PhysicsPlugin) -> App {
    test_app_with_plugins(plugin, ())
}

/// A test app with `extra` plugins added after physics.
pub fn test_app_with_plugins<M>(plugin: PhysicsPlugin, extra: impl Plugins<M>) -> App {
    #[cfg(feature = "gpu")]
    let plugin =
        if plugin.gpu_mode == GpuMode::Off && std::env::var_os("BEVY_PHYSX_TEST_GPU").is_some() {
            PhysicsPlugin {
                gpu_mode: GpuMode::Required,
                ..plugin
            }
        } else {
            plugin
        };
    let mut app = App::new();
    app.add_plugins((
        TaskPoolPlugin::default(),
        TimePlugin,
        TransformPlugin,
        plugin,
    ))
    .add_plugins(extra)
    .insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_secs_f64(
        FIXED_DT,
    )));
    app.finish();
    app.cleanup();
    // The first update initializes time with a zero delta; run it so that every
    // following `step` corresponds to one fixed tick.
    app.update();
    app
}

/// Runs `n` frames, each of which runs exactly one physics step.
pub fn step(app: &mut App, n: usize) {
    for _ in 0..n {
        app.update();
    }
}

pub fn stats(app: &App) -> PhysicsStats {
    *app.world().resource::<PhysicsStats>()
}

/// A test app without gravity.
pub fn weightless_app() -> App {
    let mut app = test_app();
    app.world_mut().resource_mut::<Gravity>().0 = Vec3::ZERO;
    app
}

pub fn get<T: Component + Clone>(app: &App, entity: Entity) -> T {
    app.world()
        .get::<T>(entity)
        .unwrap_or_else(|| panic!("{entity} has no {}", std::any::type_name::<T>()))
        .clone()
}

pub fn has<T: Component>(app: &App, entity: Entity) -> bool {
    app.world().get::<T>(entity).is_some()
}

pub fn translation(app: &App, entity: Entity) -> Vec3 {
    get::<Transform>(app, entity).translation
}

/// Asserts that two vectors are within `tolerance` of each other.
#[track_caller]
pub fn assert_near(actual: Vec3, expected: Vec3, tolerance: f32) {
    assert!(
        actual.abs_diff_eq(expected, tolerance),
        "{actual} is not within {tolerance} of {expected}"
    );
}

/// Messages of type `M` sent since recording started; see [`record`].
#[derive(Resource)]
pub struct Recorded<M: Message>(pub Vec<M>);

/// Records every `M` message into [`Recorded<M>`].
pub fn record<M: Message + Clone>(app: &mut App) {
    app.insert_resource(Recorded::<M>(Vec::new())).add_systems(
        Last,
        |mut reader: MessageReader<M>, mut out: ResMut<Recorded<M>>| {
            out.0.extend(reader.read().cloned());
        },
    );
}

/// Takes the messages recorded so far.
pub fn take<M: Message>(app: &mut App) -> Vec<M> {
    std::mem::take(&mut app.world_mut().resource_mut::<Recorded<M>>().0)
}
