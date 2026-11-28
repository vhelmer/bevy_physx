//! Physics measurements for Bevy's [`DiagnosticsStore`](bevy::diagnostic::DiagnosticsStore).

use bevy::diagnostic::{Diagnostic, DiagnosticPath, Diagnostics, RegisterDiagnostic};
use bevy::prelude::*;

use crate::PhysicsStats;

/// Records [`PhysicsStats`] as diagnostics after every physics step, for
/// `LogDiagnosticsPlugin`, overlays or custom tools. Add it after
/// [`PhysicsPlugin`](crate::PhysicsPlugin).
#[derive(Debug, Default)]
pub struct PhysicsDiagnosticsPlugin;

impl PhysicsDiagnosticsPlugin {
    /// Wall time of the PhysX step, in milliseconds.
    pub const STEP_TIME: DiagnosticPath = DiagnosticPath::const_new("physics/step_time");
    /// Wall time of the whole physics schedule (step and synchronization), in
    /// milliseconds.
    pub const SCHEDULE_TIME: DiagnosticPath = DiagnosticPath::const_new("physics/schedule_time");
    /// Bodies that moved during the step.
    pub const ACTIVE_BODIES: DiagnosticPath = DiagnosticPath::const_new("physics/active_bodies");
    /// Static and dynamic rigid actors in the scene.
    pub const RIGID_ACTORS: DiagnosticPath = DiagnosticPath::const_new("physics/rigid_actors");
}

impl Plugin for PhysicsDiagnosticsPlugin {
    fn build(&self, app: &mut App) {
        app.register_diagnostic(Diagnostic::new(Self::STEP_TIME).with_suffix(" ms"))
            .register_diagnostic(Diagnostic::new(Self::SCHEDULE_TIME).with_suffix(" ms"))
            .register_diagnostic(Diagnostic::new(Self::ACTIVE_BODIES))
            .register_diagnostic(Diagnostic::new(Self::RIGID_ACTORS))
            .add_systems(PostUpdate, record_diagnostics);
    }
}

/// Records one measurement per physics step, so frames without a step do not repeat
/// stale values.
fn record_diagnostics(
    stats: Res<PhysicsStats>,
    mut diagnostics: Diagnostics,
    mut last_step: Local<u64>,
) {
    if stats.steps == *last_step {
        return;
    }
    *last_step = stats.steps;
    let ms = |d: std::time::Duration| d.as_secs_f64() * 1000.0;
    diagnostics.add_measurement(&PhysicsDiagnosticsPlugin::STEP_TIME, || ms(stats.step_time));
    diagnostics.add_measurement(&PhysicsDiagnosticsPlugin::SCHEDULE_TIME, || {
        ms(stats.schedule_time)
    });
    diagnostics.add_measurement(&PhysicsDiagnosticsPlugin::ACTIVE_BODIES, || {
        f64::from(stats.active_bodies)
    });
    diagnostics.add_measurement(&PhysicsDiagnosticsPlugin::RIGID_ACTORS, || {
        f64::from(stats.rigid_actors)
    });
}
