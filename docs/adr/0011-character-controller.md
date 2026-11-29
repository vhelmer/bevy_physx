# ADR 0011: Own capsule character controllers separately from rigid bodies

## Context

PhysX character controllers sweep a capsule through scene-query geometry and
return a resolved displacement and contact directions. The SDK creates a
kinematic proxy actor to represent each controller. Bevy already has separate
rigid-body and spatial-query APIs.

## Decision

A standalone `CharacterController` entity owns an upright capsule centered at its
world translation. Dimensions are in world units. Rotation and scale remain
available to the renderer. The bridge lazily owns one controller manager per
scene. The existing backend reconciles creation, settings changes, and removal
by entity in `Prepare`. Proxy actors stay out of rigid-body synchronization,
public queries, and simulation contacts.

Game code queues one-shot world-space displacement through `move_character`.
Multiple requests in a tick are added before the bridge resolves movement.
`WriteBackend` runs the sweep after other pose updates. `ReadBackend` records
the actual displacement and collision directions in `CharacterControllerOutput`
and updates the entity's translation. Game code integrates gravity and jumping
into its requested movement.

The bridge applies the existing bilateral collision layer rule to scene shapes
and to other controllers. Sensors stay outside controller sweeps. Changes to
shape layers invalidate the SDK's cached sweep geometry.

## Consequences

The controller works in CPU and standard CUDA scenes. It relies on up-to-date
CPU scene queries, which limits its availability in Direct GPU mode.
Dedicated callbacks for pushing rigid bodies and generating character contact
events can be added separately. The current proxy performs neither operation.
