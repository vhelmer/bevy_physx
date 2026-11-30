//! NVIDIA PhysX 5 physics for the [Bevy](https://bevy.org) game engine.
//!
//! **Status:** early development in the 0.x series. See `docs/roadmap.md` in the
//! repository.
//!
//! ```no_run
//! use bevy::prelude::*;
//! use bevy_physx5::prelude::*;
//!
//! App::new()
//!     .add_plugins((MinimalPlugins, PhysicsPlugin::default()))
//!     .add_systems(Startup, |mut commands: Commands| {
//!         // A collider without a rigid body is static ground.
//!         commands.spawn(Collider::half_space(Dir3::Y));
//!         commands.spawn((
//!             RigidBody::Dynamic,
//!             Collider::sphere(0.5),
//!             Transform::from_xyz(0.0, 4.0, 0.0),
//!         ));
//!     })
//!     .run();
//! ```
//!
//! Physics runs in [`PhysicsSchedule`], driven by [`FixedPostUpdate`]. Bodies spawned
//! or changed in a frame are created or updated at the start of the next physics step,
//! and their [`Transform`] is updated after it. [`GlobalTransform`] follows in
//! `PostUpdate`, as for any other entity.
#![deny(unsafe_code)]
#![deny(missing_docs)]

use std::num::NonZero;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use bevy::ecs::schedule::{InternedScheduleLabel, ScheduleLabel};
use bevy::prelude::*;

mod aggregate;
mod articulation;
mod backend;
mod body;
mod cloth;
mod collider;
mod contact_rules;
mod controller;
#[cfg(feature = "debug-render")]
mod debug;
#[cfg(feature = "convex-decomposition")]
mod decomposition;
mod deformable;
mod diagnostics;
mod dynamics;
mod events;
mod force_field;
mod interpolation;
mod joint;
mod layers;
mod material;
mod mesh;
mod particles;
#[cfg(feature = "picking")]
mod picking;
mod query;
mod schedule;
mod soft_body;
mod sync;
mod vehicle;

pub use aggregate::PhysicsAggregate;
pub use articulation::{
    Articulation, ArticulationChildren, ArticulationDrive, ArticulationJoint,
    ArticulationJointDrives, ArticulationJointKind, ArticulationJointState, ArticulationLink,
    ArticulationMimicJoint, JointFriction,
};
pub use backend::{BroadPhase, CookedColliderMesh, MeshCookingError, MeshCookingSettings, Solver};
pub use body::{AngularVelocity, LinearVelocity, RigidBody, RigidBodyDisabled};
pub use cloth::{Cloth, ClothMaterial};
pub use collider::{
    Collider, ColliderDensity, ColliderDisabled, ColliderOf, ColliderOffsets, ExcludeFromQueries,
    PhysicsError, QueryOnly, Sensor,
};
pub use contact_rules::{CollisionExclusions, ContactFriction, ContactModification, OneWayContact};
pub use controller::{
    CharacterController, CharacterControllerOutput, CharacterHit, CharacterShape,
};
#[cfg(feature = "debug-render")]
pub use debug::{PhysicsDebugLine, PhysicsDebugLines, PhysicsDebugPlugin, PhysicsGizmos};
#[cfg(feature = "convex-decomposition")]
pub use decomposition::{
    ConvexDecompositionError, ConvexDecompositionPart, ConvexDecompositionSettings,
};
pub use deformable::{DeformablePin, PinTarget};
pub use diagnostics::PhysicsDiagnosticsPlugin;
pub use dynamics::{
    AngularDamping, AngularInertia, Ccd, CenterOfMass, ComputedMass, ConstantForce, ConstantTorque,
    GravityScale, LinearDamping, LockedAxes, Mass, MaxAngularSpeed, MaxContactImpulse,
    MaxDepenetrationSpeed, MaxLinearSpeed, PhysicsEntityCommands, SleepThreshold, Sleeping,
    SolverIterations, SpeculativeCcd,
};
pub use events::{
    CollidingEntities, CollisionEnded, CollisionEvents, CollisionStarted, ContactPoint,
    ContactsReported, ReportContacts, SensorEntered, SensorExited,
};
pub use force_field::{ForceField, ForceFieldKind, ForceFieldMode};
pub use interpolation::TransformInterpolation;
pub use joint::{
    D6Axis, D6Drive, D6Joint, D6Motion, DistanceJoint, FixedJoint, JointBroken, JointCollision,
    JointForce, JointLimit, JointSpring, PrismaticJoint, RevoluteDrive, RevoluteJoint,
    SphericalJoint, SwingCone,
};
pub use layers::{CollisionLayers, LayerMask, PhysicsLayer};
pub use material::{ColliderMaterials, CombineMode, DefaultMaterial, PhysicsMaterial};
pub use mesh::{ColliderConstructor, ColliderConstructorHierarchy, ColliderMesh, ColliderMeshKind};
pub use particles::{
    ParticleBounds, ParticleKind, ParticleMaterial, ParticleSpawner, ParticleState, Particles,
};
#[cfg(feature = "picking")]
pub use picking::{PhysicsPickingCamera, PhysicsPickingPlugin, PhysicsPickingSettings};
pub use query::{
    ClosestPoint, Penetration, QueryFilter, RayCast, RayHit, ShapeCast, ShapeHit, ShapeOverlap,
    SpatialQuery,
};
pub use schedule::{PhysicsSchedule, PhysicsSystems, run_physics_schedule};
pub use soft_body::{SoftBody, SoftBodyMaterial};
pub use vehicle::{Vehicle, VehicleControls, VehicleState, VehicleWheel, VehicleWheelState};

/// Commonly used types.
pub mod prelude {
    pub use crate::{
        AngularDamping, AngularInertia, AngularVelocity, Articulation, ArticulationChildren,
        ArticulationDrive, ArticulationJoint, ArticulationJointDrives, ArticulationJointKind,
        ArticulationJointState, ArticulationLink, ArticulationMimicJoint, BroadPhase, Ccd,
        CenterOfMass, CharacterController, CharacterControllerOutput, CharacterHit, CharacterShape,
        ClosestPoint, Cloth, ClothMaterial, Collider, ColliderConstructor,
        ColliderConstructorHierarchy, ColliderDensity, ColliderDisabled, ColliderMaterials,
        ColliderMesh, ColliderMeshKind, ColliderOf, ColliderOffsets, CollidingEntities,
        CollisionEnded, CollisionEvents, CollisionExclusions, CollisionLayers, CollisionStarted,
        CombineMode, ComputedMass, ConstantForce, ConstantTorque, ContactFriction,
        ContactModification, ContactsReported, CookedColliderMesh, D6Axis, D6Drive, D6Joint,
        D6Motion, DefaultMaterial, DeformablePin, DistanceJoint, ExcludeFromQueries, FixedJoint,
        ForceField, ForceFieldKind, ForceFieldMode, GpuMode, GpuReadback, Gravity, GravityScale,
        JointBroken, JointCollision, JointForce, JointFriction, JointLimit, JointSpring, LayerMask,
        LinearDamping, LinearVelocity, LockedAxes, Mass, MaxAngularSpeed, MaxContactImpulse,
        MaxDepenetrationSpeed, MaxLinearSpeed, MeshCookingError, MeshCookingSettings,
        OneWayContact, ParticleBounds, ParticleKind, ParticleMaterial, ParticleSpawner,
        ParticleState, Particles, Penetration, PhysicsAggregate, PhysicsDiagnosticsPlugin,
        PhysicsEntityCommands, PhysicsError, PhysicsLayer, PhysicsMaterial, PhysicsPlugin,
        PhysicsSchedule, PhysicsStats, PhysicsSystems, PinTarget, PrismaticJoint, QueryFilter,
        QueryOnly, RayCast, RayHit, ReportContacts, RevoluteDrive, RevoluteJoint, RigidBody,
        RigidBodyDisabled, Sensor, SensorEntered, SensorExited, ShapeCast, ShapeHit, ShapeOverlap,
        SleepThreshold, Sleeping, SoftBody, SoftBodyMaterial, Solver, SolverIterations,
        SpatialQuery, SpeculativeCcd, SphericalJoint, SwingCone, TransformInterpolation, Vehicle,
        VehicleControls, VehicleState, VehicleWheel, VehicleWheelState,
    };
    #[cfg(feature = "convex-decomposition")]
    pub use crate::{ConvexDecompositionPart, ConvexDecompositionSettings};
    #[cfg(feature = "debug-render")]
    pub use crate::{PhysicsDebugPlugin, PhysicsGizmos};
    #[cfg(feature = "picking")]
    pub use crate::{PhysicsPickingCamera, PhysicsPickingPlugin, PhysicsPickingSettings};
}

/// Selects GPU rigid-body dynamics and broad phase at scene initialization.
///
/// GPU execution requires the `gpu` Cargo feature and a working CUDA device.
/// Enhanced determinism requires a CPU scene.
#[derive(Reflect, Debug, Default, Clone, Copy, PartialEq, Eq)]
#[reflect(Default, Debug, PartialEq)]
pub enum GpuMode {
    /// Use CPU simulation.
    #[default]
    Off,
    /// Try GPU simulation and warn before falling back to CPU.
    Auto,
    /// Require GPU simulation. Scene initialization fails when it is unavailable.
    Required,
}

/// Selects the state readback used by a CUDA scene.
#[derive(Reflect, Debug, Default, Clone, Copy, PartialEq, Eq)]
#[reflect(Default, Debug, PartialEq)]
#[non_exhaustive]
pub enum GpuReadback {
    /// Use PhysX's standard active-actor reporting, with sleeping.
    #[default]
    Standard,
    /// Read rigid-body poses and velocities in bulk with the Direct GPU API.
    ///
    /// This applies only to GPU scenes. PhysX disables sleeping and swept CCD.
    /// Spatial queries cover static colliders. Use [`Standard`](Self::Standard) for
    /// collider events, contact reports and modification, debug visualization, force and impulse
    /// commands, gravity scales other than 0 and 1, body type changes, character
    /// controllers, vehicles, articulations, or joints other than D6.
    Direct,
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
/// [`length_scale`](Self::length_scale) or [`speed_scale`](Self::speed_scale), or
/// because [`GpuMode::Required`] could not select GPU simulation.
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
    /// Constraint solver used for contacts and joints.
    pub solver: Solver,
    /// CPU broad phase used for CPU scenes and GPU fallback.
    pub broad_phase: BroadPhase,
    /// Selects whether to use CUDA for dynamics and broad phase.
    pub gpu_mode: GpuMode,
    /// Selects how GPU scenes read rigid-body state into Bevy.
    pub gpu_readback: GpuReadback,
    /// Make results reproducible across runs of the same binary, at some cost.
    pub enhanced_determinism: bool,
    /// Simulation scratch memory, in 16 KiB blocks. Avoids allocations during steps.
    pub scratch_blocks: u32,
    /// Relative normal speed below which contacts do not bounce, in units per second.
    /// `None` keeps the PhysX default of `0.2 * speed_scale`.
    pub bounce_threshold: Option<f32>,
    /// Persistent contact manifolds (the default): stable and fast for most scenes.
    /// Turning it off uses the older contact generation, which some scenes with thin
    /// or large shapes prefer.
    pub pcm: bool,
    /// Record this process's PhysX scenes to a new OmniPVD `.ovd` file.
    ///
    /// Set on the first physics plugin initialized in the process. The recording
    /// ends when that shared PhysX instance is released. Existing files
    /// are preserved. Capture requires the `omni-pvd` Cargo feature and a native
    /// `debug`, `checked` or `profile` build. If capture cannot start, the plugin
    /// logs a warning and simulation continues.
    pub omni_pvd_capture: Option<PathBuf>,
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
            gpu_mode: GpuMode::Off,
            gpu_readback: GpuReadback::Standard,
            enhanced_determinism: false,
            scratch_blocks: 16,
            bounce_threshold: None,
            pcm: true,
            omni_pvd_capture: None,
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
        let tolerances = backend::Tolerances {
            length: self.length_scale,
            speed: self.speed_scale,
        };
        let physics = if let Some(path) = &self.omni_pvd_capture {
            backend::Physics::acquire_with_omni_pvd(tolerances, path).map(|(physics, capture)| {
                if let Err(error) = capture {
                    warn!(
                        "bevy_physx5: cannot record OmniPVD to {}: {error}",
                        path.display()
                    );
                }
                physics
            })
        } else {
            backend::Physics::acquire(tolerances)
        }
        .unwrap_or_else(|e| panic!("bevy_physx5: cannot initialize PhysX: {e}"));

        let gravity = app
            .world()
            .get_resource::<Gravity>()
            .copied()
            .unwrap_or_default();

        if let Some(threshold) = self.bounce_threshold
            && !(threshold.is_finite() && threshold > 0.0)
        {
            warn!("bevy_physx5: ignoring bounce threshold {threshold}; it must be positive");
        }
        let scene = backend::Scene::new(
            Arc::clone(&physics),
            &backend::SceneDesc {
                gravity: gravity.0,
                worker_threads: self.worker_threads,
                solver: self.solver,
                broad_phase: self.broad_phase,
                gpu_mode: self.gpu_mode,
                gpu_readback: self.gpu_readback,
                enhanced_determinism: self.enhanced_determinism,
                scratch_blocks: self.scratch_blocks,
                bounce_threshold: self.bounce_threshold,
                pcm: self.pcm,
            },
        );
        let scene = match scene {
            Ok(scene) => scene,
            Err(e) => {
                report_physx_errors_from(&physics, &mut PhysicsStats::default());
                panic!("bevy_physx5: cannot create the PhysX scene: {e}");
            }
        };

        let gpu_active = scene.uses_gpu();
        let direct_gpu_active = scene.uses_direct_gpu();
        if self.gpu_mode == GpuMode::Auto && !gpu_active {
            warn!("bevy_physx5: GPU simulation is unavailable, using the CPU");
        }

        app.register_type::<Gravity>()
            .register_type::<GpuMode>()
            .register_type::<GpuReadback>()
            .register_type::<Articulation>()
            .register_type::<ArticulationLink>()
            .register_type::<ArticulationChildren>()
            .register_type::<ArticulationJoint>()
            .register_type::<ArticulationJointDrives>()
            .register_type::<ArticulationJointState>()
            .register_type::<ArticulationMimicJoint>()
            .register_type::<PhysicsAggregate>()
            .register_type::<ForceField>()
            .register_type::<PhysicsStats>()
            .register_type::<DefaultMaterial>()
            .register_type::<RigidBody>()
            .register_type::<LinearVelocity>()
            .register_type::<AngularVelocity>()
            .register_type::<Collider>()
            .register_type::<ColliderDensity>()
            .register_type::<ColliderOf>()
            .register_type::<ColliderDisabled>()
            .register_type::<ColliderOffsets>()
            .register_type::<QueryOnly>()
            .register_type::<ExcludeFromQueries>()
            .register_type::<RigidBodyDisabled>()
            .register_type::<SolverIterations>()
            .register_type::<MaxDepenetrationSpeed>()
            .register_type::<MaxContactImpulse>()
            .register_type::<PhysicsMaterial>()
            .register_type::<ColliderMaterials>()
            .register_type::<PhysicsError>()
            .register_type::<CharacterController>()
            .register_type::<CharacterControllerOutput>()
            .register_type::<CharacterHit>()
            .register_type::<CharacterShape>()
            .register_type::<Vehicle>()
            .register_type::<VehicleWheel>()
            .register_type::<VehicleControls>()
            .register_type::<VehicleState>()
            .register_type::<VehicleWheelState>()
            .register_type::<Mass>()
            .register_type::<CenterOfMass>()
            .register_type::<AngularInertia>()
            .register_type::<ComputedMass>()
            .register_type::<LinearDamping>()
            .register_type::<AngularDamping>()
            .register_type::<MaxLinearSpeed>()
            .register_type::<MaxAngularSpeed>()
            .register_type::<LockedAxes>()
            .register_type::<Ccd>()
            .register_type::<SpeculativeCcd>()
            .register_type::<Sensor>()
            .register_type::<CollisionLayers>()
            .register_type::<CollisionEvents>()
            .register_type::<CollisionExclusions>()
            .register_type::<ContactModification>()
            .register_type::<ContactFriction>()
            .register_type::<OneWayContact>()
            .register_type::<ReportContacts>()
            .register_type::<CollidingEntities>()
            .register_type::<QueryFilter>()
            .register_type::<RayCast>()
            .register_type::<RayHit>()
            .register_type::<ShapeHit>()
            .register_type::<ShapeCast>()
            .register_type::<ShapeOverlap>()
            .register_type::<ClosestPoint>()
            .register_type::<Penetration>()
            .add_message::<CollisionStarted>()
            .add_message::<CollisionEnded>()
            .add_message::<SensorEntered>()
            .add_message::<SensorExited>()
            .add_message::<ContactsReported>()
            .register_type::<FixedJoint>()
            .register_type::<RevoluteJoint>()
            .register_type::<PrismaticJoint>()
            .register_type::<SphericalJoint>()
            .register_type::<DistanceJoint>()
            .register_type::<D6Joint>()
            .register_type::<JointBroken>()
            .register_type::<JointCollision>()
            .register_type::<JointForce>()
            .add_message::<JointBroken>()
            .register_type::<Particles>()
            .register_type::<ParticleKind>()
            .register_type::<ParticleMaterial>()
            .register_type::<ParticleSpawner>()
            .register_type::<ParticleState>()
            .register_type::<ParticleBounds>()
            .init_resource::<particles::ParticleSystems>()
            .register_type::<GravityScale>()
            .register_type::<SleepThreshold>()
            .register_type::<ConstantForce>()
            .register_type::<ConstantTorque>()
            .register_type::<Sleeping>()
            .insert_resource(gravity)
            .init_resource::<DefaultMaterial>()
            .init_resource::<PhysicsStats>()
            .init_resource::<sync::PendingChanges>()
            .init_resource::<articulation::PendingArticulations>()
            .init_resource::<joint::PendingJoints>()
            .init_resource::<aggregate::PendingAggregates>()
            .init_resource::<sync::LastReadback>()
            .init_resource::<dynamics::BodyCommands>()
            .init_resource::<controller::Controllers>()
            .init_resource::<vehicle::Vehicles>()
            .insert_resource(PhysicsBackend {
                scene,
                // PhysX's default for PxRigidDynamic::setSleepThreshold.
                default_sleep_threshold: 5e-5 * self.speed_scale * self.speed_scale,
            })
            .add_observer(sync::on_parent_inserted)
            .add_observer(sync::on_parent_discarded)
            .add_observer(articulation::on_link_discarded);
        {
            let mut stats = app.world_mut().resource_mut::<PhysicsStats>();
            stats.gpu_active = gpu_active;
            stats.direct_gpu_active = direct_gpu_active;
            stats.omni_pvd_active = physics.omni_pvd_active();
        }

        schedule::configure(app, self.schedule);
        app.register_type::<TransformInterpolation>().add_systems(
            RunFixedMainLoop,
            (
                interpolation::restore_transforms
                    .in_set(RunFixedMainLoopSystems::BeforeFixedMainLoop),
                interpolation::interpolate_transforms
                    .in_set(RunFixedMainLoopSystems::AfterFixedMainLoop),
            ),
        );

        app.add_systems(
            PhysicsSchedule,
            (
                (
                    articulation::reconcile_articulations,
                    articulation::reconcile_mimic_joints,
                    sync::apply_pending_changes,
                    contact_rules::sync_rules,
                    controller::reconcile,
                    vehicle::remove_discarded,
                    sync::apply_body_properties,
                    aggregate::reconcile_aggregates,
                    joint::reconcile_joints,
                    particles::reconcile_particles,
                    particles::write_particle_spawns,
                )
                    .chain()
                    .in_set(PhysicsSystems::Prepare),
                (
                    sync_gravity,
                    sync::write_user_changes,
                    articulation::write_articulation_drives,
                    sync::write_forces,
                    force_field::apply_force_fields,
                    controller::write_moves,
                    vehicle::write_forces,
                )
                    .chain()
                    .in_set(PhysicsSystems::WriteBackend),
                step_simulation.in_set(PhysicsSystems::Step),
                (
                    sync::read_active_bodies,
                    interpolation::settle_inactive,
                    controller::read_moves,
                    vehicle::read_state,
                    articulation::read_articulation_states,
                    joint::read_joint_forces,
                    particles::read_particles,
                )
                    .chain()
                    .in_set(PhysicsSystems::ReadBackend),
                (
                    report_physx_errors,
                    events::emit_events,
                    joint::emit_joint_breaks,
                )
                    .in_set(PhysicsSystems::Events),
            ),
        );
    }

    fn finish(&self, app: &mut App) {
        // Mesh colliders need assets. Without `AssetPlugin`, `Collider::Mesh` colliders
        // simply wait forever.
        if !app.world().contains_resource::<AssetServer>() {
            return;
        }
        app.init_asset::<ColliderMesh>()
            .register_type::<ColliderConstructor>()
            .register_type::<ColliderConstructorHierarchy>()
            .register_type::<ColliderMeshKind>()
            .register_type::<MeshCookingSettings>()
            .init_resource::<mesh::MeshCooking>()
            .add_systems(
                PreUpdate,
                (
                    mesh::construct_hierarchy_colliders,
                    mesh::construct_colliders,
                )
                    .chain(),
            )
            .add_systems(
                PhysicsSchedule,
                mesh::cook_meshes
                    .in_set(PhysicsSystems::Prepare)
                    .before(sync::apply_pending_changes),
            );
        // Cloth and soft bodies wait for `Assets<Mesh>`, which may be added after
        // `finish`.
        app.register_type::<Cloth>()
            .register_type::<ClothMaterial>()
            .register_type::<SoftBody>()
            .register_type::<SoftBodyMaterial>()
            .register_type::<DeformablePin>()
            .register_type::<PinTarget>()
            .init_resource::<deformable::Deformables<Cloth>>()
            .init_resource::<deformable::Deformables<SoftBody>>()
            .add_systems(
                PhysicsSchedule,
                (
                    (
                        deformable::reconcile_deformables::<Cloth>,
                        deformable::reconcile_deformables::<SoftBody>,
                    )
                        .chain()
                        .in_set(PhysicsSystems::Prepare)
                        .after(joint::reconcile_joints),
                    (
                        deformable::read_deformables::<Cloth>,
                        deformable::read_deformables::<SoftBody>,
                    )
                        .in_set(PhysicsSystems::ReadBackend),
                ),
            );
        #[cfg(feature = "convex-decomposition")]
        app.register_type::<ConvexDecompositionPart>()
            .register_type::<ConvexDecompositionSettings>()
            .init_resource::<decomposition::PendingDecompositions>()
            .add_systems(
                PreUpdate,
                decomposition::finish_decompositions.after(mesh::construct_colliders),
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
#[non_exhaustive]
pub struct PhysicsStats {
    /// PhysX selected GPU dynamics and the GPU broad phase for this scene.
    pub gpu_active: bool,
    /// PhysX selected the Direct GPU API for this scene.
    pub direct_gpu_active: bool,
    /// The process-wide PhysX instance is recording an OmniPVD file.
    pub omni_pvd_active: bool,
    /// Completed simulation steps.
    pub steps: u64,
    /// Total simulated time in seconds.
    pub simulated_seconds: f64,
    /// Static and dynamic rigid actors in the scene after the last step.
    pub rigid_actors: u32,
    /// Bodies read back after the last step. Direct GPU mode also includes nonmoving bodies.
    pub active_bodies: u32,
    /// Error and warning reports received from PhysX.
    pub physx_reports: u64,
    /// Wall time of the last PhysX step (`simulate` and `fetchResults`).
    pub step_time: Duration,
    /// Wall time of the last run of [`PhysicsSchedule`]: the step plus the
    /// synchronization with the ECS.
    pub schedule_time: Duration,
}

/// Owns the PhysX scene. Systems access PhysX only through this resource, so Bevy's
/// borrow rules enforce the scene's threading contract.
#[derive(Resource, Debug)]
pub(crate) struct PhysicsBackend {
    pub(crate) scene: backend::Scene,
    pub(crate) default_sleep_threshold: f32,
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
    let start = bevy::platform::time::Instant::now();
    let result = backend.scene.step(dt);
    stats.step_time = start.elapsed();
    if stats.omni_pvd_active {
        stats.omni_pvd_active = backend.scene.physics().omni_pvd_active();
    }
    match result {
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
