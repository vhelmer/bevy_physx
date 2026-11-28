//! Headless test harness: build an app, step it deterministically, assert.
#![allow(dead_code)] // each test binary uses a different subset

use std::time::Duration;

use bevy::prelude::*;
use bevy::time::{TimePlugin, TimeUpdateStrategy};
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
    let mut app = App::new();
    app.add_plugins((TaskPoolPlugin::default(), TimePlugin, plugin))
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
