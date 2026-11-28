# ADR 0006: Contact events, filtering and removed shapes

- Status: Accepted
- Date: 2026-11-28

## Context

Phase 2 adds collision events, sensors and collision layers. Several PhysX behaviours
shape the design:

- `PxSimulationEventCallback` runs during `fetchResults`. Rust code must not run there
  (AGENTS.md), so the bridge has to buffer the events.
- When a shape or actor is released while it touches something, PhysX still reports
  the lost touch in the next step, but the shape pointers in that report are
  dangling. Only the `eREMOVED_SHAPE_*` flags say so.
- A pair rejected with `eKILL` stays rejected until the shapes leave each other's
  bounds. `eSUPPRESS` keeps the pair in the broad phase, so changed filter data can
  enable it again.
- By default, PhysX never shows the filter shader kinematic–static and
  kinematic–kinematic pairs, so a sensor on a kinematic body would miss static
  geometry.
- Reporting contacts for every pair costs time and memory that most pairs do not need.

## Decision

- **Filter data.** `word0` holds the memberships, `word1` the filters and `word2` the
  `BPX_FILTER_*` flags (report events, report contact points). Query filter data
  carries the memberships for Phase 2b. The C++ shader suppresses a pair unless each
  shape's memberships intersect the other's filters. It also suppresses sensor–sensor
  pairs, and kinematic–static and kinematic–kinematic pairs unless one side is a
  trigger or asks for events. Notify flags are set only for pairs that ask. The
  shader is a pure function of its inputs, so it stays GPU-compatible.
- The scene keeps those kinematic pairs (`kineKineFilteringMode` and
  `staticKineFilteringMode` = `eKEEP`), so the shader decides.
- **Event buffers.** The callback copies contact pairs, contact points and trigger
  pairs into POD vectors that the bridge clears at the start of each step. Rust drains
  them after the step, using the count-then-copy buffer contract.
- **Removed shapes.** Before releasing an actor or detaching a shape, the bridge
  records `shape pointer → (shape user data, actor user data)` in a per-scene table.
  For pairs flagged `eREMOVED_*`, the callback resolves the entities from this table
  and never dereferences the pointer. The table is cleared after the next
  `fetchResults`. If an address is reused before the step, the first entry wins,
  because only the shape that existed during the previous step can have touched
  anything.
- **Opt-in events.** `CollisionEvents` and `ReportContacts` on a collider set the
  flags. A pair reports if either collider asks. Sensors always report.
- **Delivery.** Each event is sent once as a `Message`. It is also triggered as an
  `EntityEvent` on each participating collider that still exists, with the observed
  collider as `collider1`. A message may name entities that were despawned since the
  step.
- **Rebuilt shapes.** Rebuilding a touching collider (for example a changed size or
  density) makes PhysX report the end for the old shape and the start for the new one
  in the same step. Ends are processed before starts, and an end-only and a start of
  the same collider pair in one step cancel out, so users see an unbroken contact.

## Consequences

- No pointer from a callback reaches Rust. Events of removed colliders are safe and
  are covered by the ASan job.
- Changing `CollisionLayers`, `CollisionEvents` or `ReportContacts` updates the
  filter data in place without rebuilding the shape. PhysX filters the pairs again in
  the next step. Physics also wakes the body, so a sleeping body notices the change.
- Sleeping pairs do not report persisting contacts. `ContactsReported` therefore comes
  only while at least one of the bodies is awake.
- Custom per-pair Rust callbacks remain out of scope. They would run on PhysX worker
  threads and need their own opt-in design.
