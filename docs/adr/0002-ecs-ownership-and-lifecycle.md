# ADR 0002: Backend-owned PhysX objects with queued, explicit lifecycle

- Status: Accepted. The arena and ID detail is superseded by
  [ADR 0005](0005-backend-keyed-by-entity.md).
- Date: 2026-11-28

## Context

The inherited code stores owning PhysX wrappers directly in components. Each object is
released from `Drop`, so the release happens whenever ECS storage drops the
component: possibly during simulation, or after the `Physics` resource is gone.
Articulations work around this with `mem::forget` and leak. Removing `RigidBody`
without despawning leaves a live actor.

## Decision

- A single `backend` owns every PhysX object, in generational arenas. Components hold
  only copyable IDs.
- Component hooks and observers record create, update and release requests in a
  queue. They never call into PhysX.
- `PhysicsSystems::Prepare` drains the queue while the scene is idle. Shutdown releases
  objects in a fixed order.
- PhysX `userData` stores `Entity` bits, so callbacks and queries never dereference
  user-visible pointers.

## Consequences

- Despawn, removal and type changes share one tested path, and leaks become testable
  by comparing object counts with expected values.
- Creation is visible one physics step after spawn. This was already true and is
  documented.
- Arena lookups add an indirection. It is negligible next to the FFI calls it helps
  batch.
