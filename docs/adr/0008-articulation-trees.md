# ADR 0008: Reduced-coordinate articulation trees

- Status: Accepted
- Date: 2026-11-29

## Context

PhysX owns articulation links and their inbound joints through a single
`PxArticulationReducedCoordinate`. It requires the articulation to be off-scene
before adding links or releasing leaves. The ECS may add links over several ticks
or move a subtree to a different articulation.

## Decision

- A root entity holds `Articulation`. A child points to its parent through the Bevy
  `ArticulationLink` relationship. The relationship supports linked despawn and
  keeps the physics tree independent of the optional `ChildOf` transform tree.
- The backend owns each articulation by root entity. It indexes link actors in
  the scene's existing body map for colliders, mass, queries and read-back. The
  articulation remains responsible for releasing them.
- Topology reconciliation in `Prepare` prunes all affected trees before extending
  any of them. A changed or removed branch is released leaf first. Unchanged links
  retain their actors and joint coordinates when new links arrive. A link waits
  for its parent and a valid path to a root.
- Joint frames and motion settings describe topology. Drive settings live in a
  separate component and update during `WriteBackend`. The bridge batches measured
  joint positions and velocities per articulation during `ReadBackend`.

## Consequences

- Colliders are detached and released before a native link disappears, and shape
  removal is recorded for contact callbacks when an articulation leaves the scene.
- A root transform moves the entire tree. PhysX computes child transforms from
  their inbound frames and joint state. Read-back uses the current physics pose
  of any moving Bevy ancestor when reconstructing a local transform.
- Reparenting or editing an inbound joint recreates the affected branch at its
  neutral joint coordinates. Editing drives preserves the branch and its state.
