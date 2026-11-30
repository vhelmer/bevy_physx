//! The physics schedule and its system sets.

use bevy::ecs::schedule::{InternedScheduleLabel, ScheduleLabel};
use bevy::platform::time::Instant;
use bevy::prelude::*;

/// Schedule containing every physics system.
///
/// It runs once per execution of its parent schedule ([`FixedPostUpdate`] by default,
/// see [`PhysicsPlugin`](crate::PhysicsPlugin)), so it inherits Bevy's fixed timestep:
/// change the rate with [`Time<Fixed>`], pause with [`Time<Virtual>`].
#[derive(ScheduleLabel, Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PhysicsSchedule;

/// Ordered stages of one physics step inside [`PhysicsSchedule`].
///
/// Each stage moves data in one direction (see `docs/adr/0003-fixed-timestep-schedule.md`).
/// Order your own systems relative to these sets.
#[derive(SystemSet, Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum PhysicsSystems {
    /// Create and release PhysX objects requested by ECS changes.
    Prepare,
    /// Push user-changed component values to PhysX.
    WriteBackend,
    /// Advance the simulation.
    Step,
    /// Copy simulation results back into components.
    ReadBackend,
    /// Turn buffered simulation events into Bevy messages and observer events.
    Events,
}

pub(crate) fn configure(app: &mut App, parent: InternedScheduleLabel) {
    app.init_schedule(PhysicsSchedule);
    app.configure_sets(
        PhysicsSchedule,
        (
            PhysicsSystems::Prepare,
            PhysicsSystems::WriteBackend,
            PhysicsSystems::Step,
            PhysicsSystems::ReadBackend,
            PhysicsSystems::Events,
        )
            .chain(),
    );
    app.add_systems(parent, run_physics_schedule);
}

/// Runs [`PhysicsSchedule`] once. Added to the parent schedule by the plugin.
pub fn run_physics_schedule(world: &mut World) {
    let start = Instant::now();
    world.run_schedule(PhysicsSchedule);
    if let Some(mut stats) = world.get_resource_mut::<crate::PhysicsStats>() {
        stats.schedule_time = start.elapsed();
    }
}
