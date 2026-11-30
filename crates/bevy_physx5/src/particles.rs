//! Particles: fluids and granular materials simulated by PhysX on the GPU.

use bevy::ecs::entity::{EntityHashMap, EntityHashSet};
use bevy::prelude::*;

use crate::backend::{BackendError, ParticleParams, ShapeFilter};
use crate::layers::CollisionLayers;
use crate::{PhysicsBackend, PhysicsError};

/// The largest [`Particles::capacity`].
const MAX_CAPACITY: u32 = 1 << 24;

/// A system of fluid or granular particles: water, honey, sand or gravel. The
/// particles collide with each other and with bodies, which they push and which push
/// them.
///
/// Particles run only on the GPU: they need the `gpu` feature and a scene that uses
/// CUDA ([`GpuMode`](crate::GpuMode)). Elsewhere the entity gets a [`PhysicsError`].
///
/// Add particles with the entity's [`ParticleSpawner`] and read them from its
/// [`ParticleState`]; both are in world space, and the entity's transform does not
/// matter. Particles of different entities do not collide with each other. Drawing
/// them is up to the application, for example with one small mesh per particle.
/// Changing `Particles` or [`CollisionLayers`] starts the system again without
/// particles.
#[derive(Component, Reflect, Clone, Debug, PartialEq)]
#[reflect(Component, Default, Debug, PartialEq)]
#[require(ParticleState, ParticleSpawner)]
pub struct Particles {
    /// Whether the particles flow like a liquid or pile up like sand.
    pub kind: ParticleKind,
    /// Distance between neighboring particles at rest, in meters. It sets the
    /// particle size: smaller particles give more detail but cost more.
    pub spacing: f32,
    /// Density of the material in kg/m³. Each particle weighs `density * spacing³`.
    pub density: f32,
    /// Maximum number of particles, fixed when the system is created.
    pub capacity: u32,
    /// How the particles slide, stick and flow.
    pub material: ParticleMaterial,
    /// Solver iterations per step. Piles of grains need more than fluids.
    pub solver_iterations: u32,
}

impl Default for Particles {
    fn default() -> Self {
        Self::fluid(0.1, 10_000)
    }
}

impl Particles {
    /// Water with the given spacing and capacity.
    pub fn fluid(spacing: f32, capacity: u32) -> Self {
        Self {
            kind: ParticleKind::Fluid,
            spacing,
            density: 1000.0,
            capacity,
            material: ParticleMaterial::WATER,
            solver_iterations: 4,
        }
    }

    /// Sand with the given spacing and capacity.
    pub fn granular(spacing: f32, capacity: u32) -> Self {
        Self {
            kind: ParticleKind::Granular,
            spacing,
            density: 1600.0,
            capacity,
            material: ParticleMaterial::SAND,
            // Fewer iterations let a pile sink into itself.
            solver_iterations: 15,
        }
    }

    fn params(&self) -> Result<ParticleParams, &'static str> {
        let m = &self.material;
        let positive = |v: f32| v.is_finite() && v > 0.0;
        let non_negative = |v: f32| v.is_finite() && v >= 0.0;
        if !positive(self.spacing) {
            return Err("particle spacing must be positive");
        }
        if !positive(self.density) {
            return Err("particle density must be positive");
        }
        if !(1..=MAX_CAPACITY).contains(&self.capacity) {
            return Err("particle capacity must be between 1 and 16777216");
        }
        if !(1..=255).contains(&self.solver_iterations) {
            return Err("particle solver iterations must be between 1 and 255");
        }
        if ![
            m.friction,
            m.damping,
            m.adhesion,
            m.viscosity,
            m.vorticity_confinement,
            m.surface_tension,
            m.cohesion,
        ]
        .into_iter()
        .all(non_negative)
        {
            return Err("particle material values must not be negative");
        }
        let particle_mass = self.density * self.spacing.powi(3);
        if !positive(particle_mass) {
            return Err("particle mass (density * spacing³) is out of range");
        }
        Ok(ParticleParams {
            capacity: self.capacity,
            spacing: self.spacing,
            particle_mass,
            fluid: self.kind == ParticleKind::Fluid,
            friction: m.friction,
            damping: m.damping,
            adhesion: m.adhesion,
            viscosity: m.viscosity,
            vorticity_confinement: m.vorticity_confinement,
            surface_tension: m.surface_tension,
            cohesion: m.cohesion,
            solver_iterations: self.solver_iterations,
        })
    }
}

/// How the particles of [`Particles`] behave.
#[derive(Reflect, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[reflect(Default, Debug, PartialEq)]
#[non_exhaustive]
pub enum ParticleKind {
    /// A liquid: the particles keep their density and flow.
    #[default]
    Fluid,
    /// Grains: the particles only collide, so they pile up.
    Granular,
}

/// Material of [`Particles`]. The values are unitless coefficients of the PhysX PBD
/// solver.
#[derive(Reflect, Clone, Copy, Debug, PartialEq)]
#[reflect(Default, Debug, PartialEq)]
pub struct ParticleMaterial {
    /// Friction against bodies and between grains.
    pub friction: f32,
    /// Damping of the particles' velocity.
    pub damping: f32,
    /// How strongly particles stick to bodies.
    pub adhesion: f32,
    /// Resistance of a fluid to flowing; high values make honey.
    pub viscosity: f32,
    /// Keeps the swirls of a fluid alive.
    pub vorticity_confinement: f32,
    /// Pulls the surface of a fluid together, into drops.
    pub surface_tension: f32,
    /// Holds fluid particles together.
    pub cohesion: f32,
}

impl ParticleMaterial {
    /// Water, as in the PhysX fluid sample.
    pub const WATER: Self = Self {
        friction: 0.05,
        damping: 0.05,
        adhesion: 0.0,
        viscosity: 0.001,
        vorticity_confinement: 10.0,
        surface_tension: 0.00704,
        cohesion: 0.0704,
    };

    /// Dry sand.
    pub const SAND: Self = Self {
        friction: 1.2,
        damping: 0.05,
        adhesion: 0.0,
        viscosity: 0.0,
        vorticity_confinement: 0.0,
        surface_tension: 0.0,
        cohesion: 0.0,
    };
}

impl Default for ParticleMaterial {
    fn default() -> Self {
        Self::WATER
    }
}

/// Particles to add to, or remove from, the entity's [`Particles`] before the next
/// step. The plugin empties it in every step, so additions made between steps are
/// never lost.
#[derive(Component, Reflect, Clone, Debug, Default, PartialEq)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct ParticleSpawner {
    positions: Vec<Vec3>,
    velocities: Vec<Vec3>,
    clear: bool,
}

impl ParticleSpawner {
    /// Adds particles at world-space `positions`, all moving with `velocity`.
    /// Particles beyond the capacity are dropped, with a warning.
    pub fn spawn(&mut self, positions: impl IntoIterator<Item = Vec3>, velocity: Vec3) {
        self.positions.extend(positions);
        self.velocities.resize(self.positions.len(), velocity);
    }

    /// Fills the box of `size` around `center` with particles `spacing` apart, usually
    /// the spacing of the [`Particles`]. A block of more particles than the largest
    /// capacity (16777216) is not spawned, with a warning.
    pub fn spawn_block(&mut self, center: Vec3, size: Vec3, spacing: f32, velocity: Vec3) {
        if !(spacing.is_finite() && spacing > 0.0) || !size.is_finite() {
            return;
        }
        // The tolerance keeps rounding from dropping a row, as in 0.3 / 0.05.
        let counts = (size / spacing + 1e-3).floor().max(Vec3::ONE);
        if counts.x * counts.y * counts.z > MAX_CAPACITY as f32 {
            warn_once!(
                "a particle block of {counts} particles exceeds the largest capacity of \
                 {MAX_CAPACITY}; it is not spawned"
            );
            return;
        }
        let counts = counts.as_uvec3();
        let first = center - (counts - 1).as_vec3() * spacing * 0.5;
        self.spawn(
            (0..counts.x).flat_map(|x| {
                (0..counts.y).flat_map(move |y| {
                    (0..counts.z).map(move |z| first + UVec3::new(x, y, z).as_vec3() * spacing)
                })
            }),
            velocity,
        );
    }

    /// Removes every particle in the next step, before adding the ones spawned after
    /// this call.
    pub fn clear(&mut self) {
        self.positions.clear();
        self.velocities.clear();
        self.clear = true;
    }

    /// Number of particles waiting to be added.
    pub fn len(&self) -> usize {
        self.positions.len()
    }

    /// No particles are waiting to be added.
    pub fn is_empty(&self) -> bool {
        self.positions.is_empty()
    }
}

/// Positions and velocities of the entity's [`Particles`] after the last step, in world
/// space. Changes made to it are overwritten; use [`ParticleSpawner`] instead.
#[derive(Component, Reflect, Clone, Debug, Default, PartialEq)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct ParticleState {
    positions: Vec<Vec3>,
    velocities: Vec<Vec3>,
}

impl ParticleState {
    /// Particle positions.
    pub fn positions(&self) -> &[Vec3] {
        &self.positions
    }

    /// Particle velocities, in the order of the positions.
    pub fn velocities(&self) -> &[Vec3] {
        &self.velocities
    }

    /// Number of particles.
    pub fn len(&self) -> usize {
        self.positions.len()
    }

    /// There are no particles.
    pub fn is_empty(&self) -> bool {
        self.positions.is_empty()
    }
}

/// Removes the particles of the entity's [`Particles`] that leave this world-space box,
/// after each step. Use it for streams that would otherwise fill the capacity.
#[derive(Component, Reflect, Clone, Copy, Debug, PartialEq)]
#[reflect(Component, Debug, PartialEq)]
pub struct ParticleBounds {
    /// Smallest corner.
    pub min: Vec3,
    /// Largest corner.
    pub max: Vec3,
}

impl ParticleBounds {
    /// The box from `min` to `max`.
    pub fn new(min: Vec3, max: Vec3) -> Self {
        Self { min, max }
    }

    fn contains(&self, point: Vec3) -> bool {
        point.cmpge(self.min).all() && point.cmple(self.max).all()
    }
}

/// Particle systems with a native system, and the ones that failed.
#[derive(Resource, Debug, Default)]
pub(crate) struct ParticleSystems {
    /// Entities with a native particle system, and the layers it was created with.
    live: EntityHashMap<CollisionLayers>,
    /// Entities with a `PhysicsError` from this module.
    failed: EntityHashSet,
}

/// Creates, re-creates and releases native particle systems to match the
/// [`Particles`] components.
pub(crate) fn reconcile_particles(
    mut commands: Commands,
    mut backend: ResMut<PhysicsBackend>,
    mut systems: ResMut<ParticleSystems>,
    mut query: Query<(
        Entity,
        Ref<Particles>,
        Option<Ref<CollisionLayers>>,
        &mut ParticleState,
    )>,
) {
    let gone: Vec<Entity> = systems
        .live
        .keys()
        .chain(&systems.failed)
        .copied()
        .filter(|&entity| !query.contains(entity))
        .collect();
    for entity in gone {
        backend.scene.release_particles(entity);
        systems.live.remove(&entity);
        clear(&mut commands, &mut systems, entity);
    }

    for (entity, particles, layers, mut state) in &mut query {
        let current = layers.as_deref().copied().unwrap_or_default();
        // Also notices a removed `CollisionLayers`.
        let changed = particles.is_changed()
            || layers.as_ref().is_some_and(|l| l.is_changed())
            || systems
                .live
                .get(&entity)
                .is_some_and(|&built| built != current);
        if !changed {
            continue;
        }
        systems.live.remove(&entity);
        if !state.is_empty() {
            state.positions.clear();
            state.velocities.clear();
        }
        let filter = ShapeFilter {
            memberships: current.memberships.0,
            filters: current.filters.0,
            ..default()
        };
        let created = particles
            .params()
            .map_err(str::to_owned)
            .and_then(|params| {
                backend
                    .scene
                    .create_particles(entity, &params, filter)
                    .map_err(|error| match error {
                        BackendError::GpuUnavailable => {
                            "particles need a GPU scene: enable the `gpu` \
                                                     feature and use `GpuMode::Auto` or \
                                                     `GpuMode::Required` on a CUDA device"
                                .to_owned()
                        }
                        error => format!("cannot create the particles: {error}"),
                    })
            });
        match created {
            Ok(()) => {
                systems.live.insert(entity, current);
                clear(&mut commands, &mut systems, entity);
            }
            Err(message) => {
                backend.scene.release_particles(entity);
                report(&mut commands, &mut systems, entity, message);
            }
        }
    }
}

/// Adds and removes the particles queued in [`ParticleSpawner`]s.
pub(crate) fn write_particle_spawns(
    mut backend: ResMut<PhysicsBackend>,
    systems: Res<ParticleSystems>,
    mut query: Query<(Entity, &Particles, &mut ParticleSpawner, &mut ParticleState)>,
) {
    for (entity, particles, mut spawner, mut state) in &mut query {
        if spawner.is_empty() && !spawner.clear {
            continue;
        }
        let ParticleSpawner {
            positions: new_positions,
            velocities: new_velocities,
            clear,
        } = std::mem::take(spawner.bypass_change_detection());
        if !systems.live.contains_key(&entity) {
            // Without a system there is nowhere to add them.
            continue;
        }
        let (mut positions, mut velocities) = if clear {
            (Vec::new(), Vec::new())
        } else {
            (state.positions.clone(), state.velocities.clone())
        };
        positions.extend(new_positions);
        velocities.extend(new_velocities);
        let capacity = particles.capacity as usize;
        if positions.len() > capacity {
            warn_once!(
                "{entity}: dropped {} particles beyond the capacity of {capacity}",
                positions.len() - capacity
            );
            positions.truncate(capacity);
            velocities.truncate(capacity);
        }
        match backend
            .scene
            .write_particles(entity, &positions, &velocities)
        {
            Ok(()) => {
                state.positions = positions;
                state.velocities = velocities;
            }
            Err(error) => warn_once!("{entity}: cannot add particles: {error}"),
        }
    }
}

/// Copies the simulated particles into [`ParticleState`]s and removes the ones that
/// left their [`ParticleBounds`].
pub(crate) fn read_particles(
    mut backend: ResMut<PhysicsBackend>,
    systems: Res<ParticleSystems>,
    mut query: Query<(Entity, &mut ParticleState, Option<&ParticleBounds>), With<Particles>>,
) {
    for (entity, mut state, bounds) in &mut query {
        if !systems.live.contains_key(&entity) {
            continue;
        }
        let state = &mut *state;
        if let Err(error) =
            backend
                .scene
                .read_particles(entity, &mut state.positions, &mut state.velocities)
        {
            warn_once!("{entity}: cannot read the particles: {error}");
            continue;
        }
        let Some(bounds) = bounds else {
            continue;
        };
        if state.positions.iter().all(|&p| bounds.contains(p)) {
            continue;
        }
        let mut kept = 0;
        for i in 0..state.positions.len() {
            if bounds.contains(state.positions[i]) {
                state.positions.swap(kept, i);
                state.velocities.swap(kept, i);
                kept += 1;
            }
        }
        state.positions.truncate(kept);
        state.velocities.truncate(kept);
        if let Err(error) =
            backend
                .scene
                .write_particles(entity, &state.positions, &state.velocities)
        {
            warn_once!("{entity}: cannot remove particles: {error}");
        }
    }
}

fn report(commands: &mut Commands, systems: &mut ParticleSystems, entity: Entity, message: String) {
    warn!("{entity}: {message}");
    if let Ok(mut entity_commands) = commands.get_entity(entity) {
        entity_commands.try_insert(PhysicsError { message });
        systems.failed.insert(entity);
    }
}

fn clear(commands: &mut Commands, systems: &mut ParticleSystems, entity: Entity) {
    if systems.failed.remove(&entity)
        && let Ok(mut entity) = commands.get_entity(entity)
    {
        entity.try_remove::<PhysicsError>();
    }
}
