//! Particle-system ownership. Each entity with particles owns one native system with
//! one buffer of particles.

use super::*;

/// Size, material and solver settings of a particle system.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ParticleParams {
    pub capacity: u32,
    pub spacing: f32,
    pub particle_mass: f32,
    pub fluid: bool,
    pub friction: f32,
    pub damping: f32,
    pub adhesion: f32,
    pub viscosity: f32,
    pub vorticity_confinement: f32,
    pub surface_tension: f32,
    pub cohesion: f32,
    pub solver_iterations: u32,
}

#[derive(Debug)]
pub(super) struct NativeParticles {
    raw: NonNull<sys::BpxParticles>,
    capacity: u32,
}

impl Scene {
    /// Creates the empty particle system of `entity`, replacing any it had.
    pub(crate) fn create_particles(
        &mut self,
        entity: Entity,
        params: &ParticleParams,
        filter: ShapeFilter,
    ) -> Result<(), BackendError> {
        self.release_particles(entity);
        if !self.gpu_active {
            return Err(BackendError::GpuUnavailable);
        }
        let desc = sys::BpxParticlesDesc {
            capacity: params.capacity,
            spacing: params.spacing,
            particle_mass: params.particle_mass,
            fluid: params.fluid,
            friction: params.friction,
            damping: params.damping,
            adhesion: params.adhesion,
            viscosity: params.viscosity,
            vorticity_confinement: params.vorticity_confinement,
            surface_tension: params.surface_tension,
            cohesion: params.cohesion,
            solver_iterations: params.solver_iterations,
            filter: filter.raw(self.direct_gpu_active),
        };
        let mut raw = ptr::null_mut();
        // SAFETY: the scene is live and exclusively borrowed; `desc` and the
        // out-pointer are valid for the call.
        BackendError::check(unsafe {
            sys::bpx_particles_create(self.raw.as_ptr(), &desc, &mut raw)
        })?;
        self.particles.insert(
            entity,
            NativeParticles {
                raw: NonNull::new(raw).ok_or(BackendError::CreationFailed)?,
                capacity: params.capacity,
            },
        );
        Ok(())
    }

    /// Releases the particle system of `entity`, if it has one.
    pub(crate) fn release_particles(&mut self, entity: Entity) {
        if let Some(particles) = self.particles.remove(&entity) {
            release_particles(particles);
        }
    }

    pub(super) fn release_all_particles(&mut self) {
        for (_, particles) in self.particles.drain() {
            release_particles(particles);
        }
    }

    /// Replaces the particles of `entity`. `velocities` is empty or as long as
    /// `positions`, which must not exceed the capacity.
    pub(crate) fn write_particles(
        &mut self,
        entity: Entity,
        positions: &[Vec3],
        velocities: &[Vec3],
    ) -> Result<(), BackendError> {
        let particles = self
            .particles
            .get(&entity)
            .ok_or(BackendError::InvalidArgument)?;
        let count = u32::try_from(positions.len()).map_err(|_| BackendError::InvalidArgument)?;
        if count > particles.capacity
            || !(velocities.is_empty() || velocities.len() == positions.len())
        {
            return Err(BackendError::InvalidArgument);
        }
        let positions: Vec<sys::BpxVec3> = positions.iter().map(|&p| convert::vec3(p)).collect();
        let velocities: Vec<sys::BpxVec3> = velocities.iter().map(|&v| convert::vec3(v)).collect();
        let velocities_ptr = if velocities.is_empty() {
            ptr::null()
        } else {
            velocities.as_ptr()
        };
        // SAFETY: the system is live and the scene is exclusively borrowed, so no step
        // is running; both arrays hold `count` elements (or velocities is null).
        BackendError::check(unsafe {
            sys::bpx_particles_set(
                particles.raw.as_ptr(),
                positions.as_ptr(),
                velocities_ptr,
                count,
            )
        })
    }

    /// Copies the positions and velocities of the particles of `entity` after the
    /// last step.
    pub(crate) fn read_particles(
        &mut self,
        entity: Entity,
        positions: &mut Vec<Vec3>,
        velocities: &mut Vec<Vec3>,
    ) -> Result<(), BackendError> {
        let particles = self
            .particles
            .get(&entity)
            .ok_or(BackendError::InvalidArgument)?;
        let capacity = particles.capacity as usize;
        let mut raw_positions = vec![sys::BpxVec3::default(); capacity];
        let mut raw_velocities = vec![sys::BpxVec3::default(); capacity];
        let mut count = 0;
        // SAFETY: the system is live and the scene is exclusively borrowed; both
        // arrays hold `capacity` elements; the count pointer is valid.
        BackendError::check(unsafe {
            sys::bpx_particles_read(
                particles.raw.as_ptr(),
                raw_positions.as_mut_ptr(),
                raw_velocities.as_mut_ptr(),
                particles.capacity,
                &mut count,
            )
        })?;
        let count = (count as usize).min(capacity);
        positions.clear();
        positions.extend(
            raw_positions[..count]
                .iter()
                .map(|v| Vec3::new(v.x, v.y, v.z)),
        );
        velocities.clear();
        velocities.extend(
            raw_velocities[..count]
                .iter()
                .map(|v| Vec3::new(v.x, v.y, v.z)),
        );
        Ok(())
    }
}

fn release_particles(particles: NativeParticles) {
    // SAFETY: the system is live and released exactly once.
    unsafe { sys::bpx_particles_release(particles.raw.as_ptr()) };
}
