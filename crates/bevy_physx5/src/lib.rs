//! NVIDIA PhysX 5 physics for the [Bevy](https://bevy.org) game engine.
//!
//! **Status:** early development (roadmap Phase 0). The plugin creates a PhysX scene
//! and steps it on Bevy's fixed timestep; rigid bodies and colliders arrive in Phase 1.
//! See `docs/roadmap.md` in the repository.
//!
//! ```no_run
//! use bevy::prelude::*;
//! use bevy_physx5::prelude::*;
//!
//! App::new()
//!     .add_plugins((MinimalPlugins, PhysicsPlugin::default()))
//!     .insert_resource(Gravity(Vec3::new(0.0, -3.7, 0.0))) // Mars
//!     .run();
//! ```
#![deny(unsafe_code)]

use std::num::NonZero;
use std::sync::Arc;

use bevy::ecs::schedule::{InternedScheduleLabel, ScheduleLabel};
use bevy::prelude::*;

mod backend;
mod schedule;

pub use backend::{BroadPhase, Solver};
pub use schedule::{PhysicsSchedule, PhysicsSystems, run_physics_schedule};

/// Commonly used types.
pub mod prelude {
    pub use crate::{
        BroadPhase, Gravity, PhysicsPlugin, PhysicsSchedule, PhysicsStats, PhysicsSystems, Solver,
    };
}

/// Adds PhysX simulation to an [`App`].
///
/// Creates one PhysX scene and runs [`PhysicsSchedule`] from [`Self::schedule`], which
/// defaults to [`FixedPostUpdate`].
///
/// # Panics
///
/// Panics while building the app if PhysX cannot be initialized, for example because
/// another app in the same process initialized it with different
/// [`length_scale`](Self::length_scale) or [`speed_scale`](Self::speed_scale).
#[derive(Debug, Clone)]
pub struct PhysicsPlugin {
    /// Schedule that runs [`PhysicsSchedule`].
    pub schedule: InternedScheduleLabel,
    /// Typical object size in world units (`PxTolerancesScale::length`). PhysX is
    /// process-wide, so every app in a process must use the same value.
    pub length_scale: f32,
    /// Typical object speed in units per second (`PxTolerancesScale::speed`). Same
    /// process-wide restriction as `length_scale`.
    pub speed_scale: f32,
    /// Worker threads of the scene's PhysX CPU dispatcher. `0` runs the simulation on
    /// the thread that executes [`PhysicsSchedule`].
    pub worker_threads: u32,
    pub solver: Solver,
    pub broad_phase: BroadPhase,
    /// Make results reproducible across runs of the same binary, at some cost.
    pub enhanced_determinism: bool,
    /// Simulation scratch memory, in 16 KiB blocks. Avoids allocations during steps.
    pub scratch_blocks: u32,
}

impl Default for PhysicsPlugin {
    fn default() -> Self {
        // PhysX workers compete with Bevy's task pools for cores; use half of them.
        let cores = std::thread::available_parallelism().map_or(1, NonZero::get) as u32;
        Self {
            schedule: FixedPostUpdate.intern(),
            length_scale: 1.0,
            speed_scale: 10.0,
            worker_threads: (cores / 2).clamp(1, 8),
            solver: Solver::Pgs,
            broad_phase: BroadPhase::Pabp,
            enhanced_determinism: false,
            scratch_blocks: 16,
        }
    }
}

impl PhysicsPlugin {
    /// Runs [`PhysicsSchedule`] from `schedule` instead of [`FixedPostUpdate`].
    pub fn in_schedule(mut self, schedule: impl ScheduleLabel) -> Self {
        self.schedule = schedule.intern();
        self
    }
}

impl Plugin for PhysicsPlugin {
    fn build(&self, app: &mut App) {
        let physics = backend::Physics::acquire(backend::Tolerances {
            length: self.length_scale,
            speed: self.speed_scale,
        })
        .unwrap_or_else(|e| panic!("bevy_physx5: cannot initialize PhysX: {e}"));

        let gravity = app
            .world()
            .get_resource::<Gravity>()
            .copied()
            .unwrap_or_default();

        let scene = backend::Scene::new(
            Arc::clone(&physics),
            &backend::SceneDesc {
                gravity: gravity.0,
                worker_threads: self.worker_threads,
                solver: self.solver,
                broad_phase: self.broad_phase,
                enhanced_determinism: self.enhanced_determinism,
                ccd: false,
                scratch_blocks: self.scratch_blocks,
            },
        );
        let scene = match scene {
            Ok(scene) => scene,
            Err(e) => {
                report_physx_errors_from(&physics, &mut PhysicsStats::default());
                panic!("bevy_physx5: cannot create the PhysX scene: {e}");
            }
        };

        app.register_type::<Gravity>()
            .register_type::<PhysicsStats>()
            .insert_resource(gravity)
            .init_resource::<PhysicsStats>()
            .insert_resource(PhysicsBackend { scene });

        schedule::configure(app, self.schedule);

        app.add_systems(
            PhysicsSchedule,
            (
                sync_gravity.in_set(PhysicsSystems::WriteBackend),
                step_simulation.in_set(PhysicsSystems::Step),
                report_physx_errors.in_set(PhysicsSystems::Events),
            ),
        );
    }
}

/// Gravity applied to every dynamic body, in world units per second squared.
#[derive(Resource, Reflect, Debug, Clone, Copy, PartialEq)]
#[reflect(Resource, Default, Debug, PartialEq)]
pub struct Gravity(pub Vec3);

impl Default for Gravity {
    fn default() -> Self {
        Self(Vec3::new(0.0, -9.81, 0.0))
    }
}

/// Counters describing the simulation so far.
#[derive(Resource, Reflect, Debug, Clone, Copy, Default, PartialEq)]
#[reflect(Resource, Default, Debug, PartialEq)]
pub struct PhysicsStats {
    /// Completed simulation steps.
    pub steps: u64,
    /// Total simulated time in seconds.
    pub simulated_seconds: f64,
    /// Static and dynamic rigid actors in the scene after the last step.
    pub rigid_actors: u32,
    /// Error and warning reports received from PhysX.
    pub physx_reports: u64,
}

/// Owns the PhysX scene. Systems access PhysX only through this resource, so Bevy's
/// borrow rules enforce the scene's threading contract.
#[derive(Resource, Debug)]
pub(crate) struct PhysicsBackend {
    pub(crate) scene: backend::Scene,
}

fn sync_gravity(gravity: Res<Gravity>, mut backend: ResMut<PhysicsBackend>) {
    if !gravity.is_changed() {
        return;
    }
    if gravity.0.is_finite() {
        backend.scene.set_gravity(gravity.0);
    } else {
        warn!("ignoring non-finite gravity {:?}", gravity.0);
    }
}

fn step_simulation(
    time: Res<Time>,
    mut backend: ResMut<PhysicsBackend>,
    mut stats: ResMut<PhysicsStats>,
) {
    let dt = time.delta_secs();
    if dt <= 0.0 {
        return;
    }
    match backend.scene.step(dt) {
        Ok(()) => {
            stats.steps += 1;
            stats.simulated_seconds += f64::from(dt);
            stats.rigid_actors = backend.scene.rigid_actor_count();
        }
        Err(e) => error!("physics step of {dt} s failed: {e}"),
    }
}

fn report_physx_errors(backend: Res<PhysicsBackend>, mut stats: ResMut<PhysicsStats>) {
    report_physx_errors_from(backend.scene.physics(), &mut stats);
}

fn report_physx_errors_from(physics: &backend::Physics, stats: &mut PhysicsStats) {
    use backend::PhysxErrorKind as Kind;

    physics.drain_errors(|e| {
        stats.physx_reports += 1;
        if e.dropped_before > 0 {
            warn!(target: "physx", "{} PhysX reports were dropped (queue full)", e.dropped_before);
        }
        let location = format!("{}:{}", e.file, e.line);
        match e.kind {
            Kind::DebugInfo => debug!(target: "physx", "{} ({location})", e.message),
            Kind::DebugWarning | Kind::PerfWarning => {
                warn!(target: "physx", "{:?}: {} ({location})", e.kind, e.message);
            }
            _ => error!(target: "physx", "{:?}: {} ({location})", e.kind, e.message),
        }
    });
}
