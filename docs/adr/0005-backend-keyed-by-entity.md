# ADR 0005: Key backend objects by entity and reconcile dirty entities

- Status: Accepted
- Date: 2026-11-28
- Supersedes: the "generational arenas, components hold IDs" detail of ADR 0002, and
  the `ColliderOf` relationship in `architecture.md`

## Context

ADR 0002 put every PhysX object into generational arenas, with components holding
copyable IDs. Implementing Phase 1 showed problems with that detail:

- A component hook that runs on despawn sees one component at a time. It cannot
  reliably read an ID stored in a *sibling* component, which may already be gone.
- PhysX `userData` already stores the entity, so the read-back after a step resolves
  entities without arenas.
- Handle components have to be inserted after creation (deferred), so there is a window
  in which a body exists in PhysX but its entity has no handle.
- Bevy relationships reject an entity related to itself. A collider on its own body's
  entity, which is the common case, therefore cannot use a `ColliderOf` relationship.

## Decision

- The backend `Scene` owns all actors, shapes and materials in maps keyed by `Entity`
  (`EntityHashMap`). Components hold no PhysX handles or IDs.
- Lifecycle is **reconciliation, not a command queue.** Hooks (`on_discard` on
  `RigidBody`, `Collider`, `ColliderDensity`, `PhysicsMaterial`), observers on
  `ChildOf`, and change filters only mark entities as dirty. `Prepare` compares the ECS
  state of each dirty entity with the backend and creates, rebuilds or releases what
  differs: bodies first, then colliders, then mass. Marking is idempotent, so the order
  and number of ECS events do not matter.
- Changing a body between dynamic and kinematic flips a flag. Changing it to or from
  static recreates the actor and re-attaches its colliders.
- `ColliderOf { body }` is a plain read-only component that physics maintains. It is
  not a relationship.
- Materials are deduplicated by value and reference-counted by the shapes using them.

## Consequences

- The PhysX object count is a direct function of the ECS state. The leak test checks
  exactly that.
- A lookup costs one hash of an `Entity`, which is negligible next to the FFI call it
  precedes.
- If Bevy later allows self-relationships, `ColliderOf` can become a relationship
  without changing the backend.
