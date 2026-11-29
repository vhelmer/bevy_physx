# ADR 0012: Drive an ECS chassis with Vehicle2 forces

## Context

The PhysX Vehicle2 library models road contact, suspension, tire forces and
wheel rotation separately from the scene solver. The Bevy plugin already
manages dynamic bodies, mass properties, colliders, and their lifecycle.

## Decision

`Vehicle` configures four independently mounted wheels on a dynamic chassis.
It requires `RigidBody` and the vehicle input and output components. The
chassis frame is right-handed with +Z forward, +X right, and +Y up. A static
road collider qualifies for a suspension raycast by its membership mask.

During `WriteBackend`, the bridge uses the SDK's Vehicle2 road query,
suspension, tire and direct-drive functions for each wheel. Wheel integration
uses four internal substeps. Their tire forces are averaged and applied with
the suspension forces to the existing chassis. PhysX integrates the chassis
once at the scene timestep alongside other rigid bodies and forces. Active
wheel forces keep the chassis awake.

The scene keeps wheel state keyed by chassis entity and clears it when the
component or actor is removed. `ReadBackend` publishes the wheel contact
state and local poses for rendering. Wheel visuals can be child entities of
the chassis.

## Consequences

Chassis collision geometry and mass use the existing Bevy components.
Suspension rays use static geometry and the vehicle's uniform tire friction.
The wheel model supports signed direct drive, steering and braking.
Engine and gearbox simulation, wheel sweep queries, and per-surface tire
friction remain follow-up work. The forces and raycasts require standard CPU
readback, so this path works with CPU simulation and standard CUDA scenes.
