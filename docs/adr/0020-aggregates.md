# ADR 0020: Aggregates

- Status: Accepted
- Date: 2026-11-30

## Context

A ragdoll, vehicle or machine is a group of bodies that stay close together and often
should not collide with each other. Excluding every pair (`CollisionExclusions`) costs
filtering work per pair, and the broad phase still tracks every body. PhysX offers
`PxAggregate`: the broad phase handles the group as one bound, and an aggregate
without self-collision drops its internal pairs before filtering. O3DE builds ragdolls
on aggregates. PhysX constrains them: an aggregate has a fixed actor and shape
capacity (the GPU broad phase requires a finite one), an actor must leave the scene
before it joins, and new pairs between sleeping bodies do not wake them.

## Decision

- **Membership from the hierarchy.** `PhysicsAggregate { self_collision }` on an
  entity makes the explicit rigid bodies of that entity and its descendants members.
  A nested `PhysicsAggregate` owns its own subtree, since an actor joins at most one
  aggregate. Articulations are excluded: they already have a self-collision setting,
  and PhysX adds them to aggregates differently.
- **The bridge owns capacity.** `BpxAggregate` wraps the PhysX aggregate, starts with
  the expected member count and moves the members to a larger aggregate when actors or
  shapes would exceed it, including shapes attached to a member later. Rust code never
  sees a capacity.
- **Membership is reconciled.** The backend keeps the desired and the native members
  of each aggregate. Recreating a body (a type change), disabling it or releasing it
  drops it from the native set, and the next reconcile in `Prepare` adds it back when
  it is enabled. Changing `self_collision` rebuilds the aggregate.
- **Wake on change.** Adding, removing or releasing members wakes them, so that
  overlapping sleeping bodies resolve the new pairs.
- Direct GPU scenes reject aggregates, like disabled actors, because both move actors
  out of the scene.

## Consequences

- Joining an aggregate, and capacity growth, move actors out of the scene and back:
  their touching pairs report an end and a new start in the next step.
- Membership changes cost a walk of each aggregate's hierarchy, done only when the
  hierarchy, a body or an aggregate changed.
