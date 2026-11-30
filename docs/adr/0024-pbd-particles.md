# ADR 0024: PBD particles

- Status: Accepted
- Date: 2026-11-30

## Context

PhysX 5 simulates fluids and granular materials with position-based dynamics on the
GPU (`PxPBDParticleSystem`). A system has one particle size (its rest and contact
offsets); particle buffers hold the particles in device memory; each particle has a
phase that selects a `PxPBDMaterial` and whether it behaves as a fluid. Particles of
one system interact with each other, and every system interacts with rigid bodies in
both directions: bodies float or sink in a fluid.

ADR 0023 settles how GPU-only features behave without a GPU. This ADR settles the
shape of the particle API.

## Decision

- **One entity, one system.** `Particles` on an entity creates one PhysX particle
  system with one buffer of `capacity` particles and one phase. Its `kind` chooses
  fluid or granular behavior, `spacing` the particle size and `density` the particle
  mass (`density * spacing³`). The system's offsets follow the PhysX fluid sample.
  Particles of different entities do not collide with each other; one system with
  several phases would allow that later without changing this API.
- **World-space data, no transform.** Particles move freely, so the entity's
  transform does not place or move them.
- **A queue, not a message, for new particles.** `ParticleSpawner` is a component the
  plugin empties in every step. A `Message` written in `Update` can expire before a
  fixed step reads it when the frame rate is higher than the physics rate; the queue
  never loses particles. `clear()` removes all particles. Particles beyond the
  capacity are dropped with a warning.
- **Read-back.** After each step, `ParticleState` receives the positions and velocities
  with one copy per system from the device. `ParticleBounds` removes particles that
  leave a box, which keeps streams from filling the capacity.
- **Rendering is the application's.** The plugin gives data, not meshes; the example
  draws one small sphere per particle, which Bevy batches. A surface reconstruction
  for fluids and the diffuse (foam and spray) particles of PhysX are left out.
- **Defaults.** Water uses the material of the PhysX fluid sample and 4 solver
  iterations. Sand uses a friction of 1.2 and 15 iterations: with fewer, a pile sinks
  into itself.

## Consequences

- Fluids and sand need no other component; bodies interact with them as they are.
- Rewriting all particles to add or remove some costs a copy of the whole buffer.
  It happens only in steps that change the particles, and is cheap for the particle
  counts games use.
- Changing `Particles` or `CollisionLayers` restarts the system without particles.
