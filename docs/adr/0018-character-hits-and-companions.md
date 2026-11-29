# ADR 0018: Character controller hits, pushing and convex-core companions

- Status: Accepted
- Date: 2026-11-29

## Context

ADR 0011 left two gaps in the character controller: it reports only contact
directions, not what it touched, and it does not affect the bodies it walks into.
O3DE reports shape hits with the touched entity and lets characters push bodies.
PhysX reports hits through `PxUserControllerHitReport`, which runs inside
`PxController::move`.

The PhysX controller builds its collision geometry from a fixed list of geometry
types. `PxConvexCoreGeometry`, which backs `Collider::cylinder` and `Collider::cone`
(ADR 0017), is not on that list, so characters walked through cylinders and cones.
The vendored SDK is not edited.

## Decision

- **Hits.** The bridge's hit report only appends to a per-controller buffer, once per
  touched shape or controller. No Rust runs inside the callback. After `move`, the
  backend reads the buffer and `CharacterControllerOutput` lists the hits with the
  collider and body entities, point, normal, motion direction and triangle index.
  `ground` is the hit that PhysX's controller state says the character stands on.
- **Pushing.** `CharacterController::push_force` (newtons, zero by default) is
  applied in Rust after the move, as an impulse of `push_force · dt` on each dynamic
  body hit while moving into it, across the up direction and scaled by how steep the
  contact is. It acts in the coming step. Standing on a body does not push it.
- **Shapes and settings.** `CharacterShape` selects a capsule or a box. `up`,
  `min_move_distance` and the shape map to PhysX settings; changes to settings that
  PhysX fixes at creation recreate the controller at its current center.
- **Companions.** Each cylinder or cone shape that is in scene queries and not a
  trigger gets a companion: a 32-sided convex hull on the same actor, with only the
  scene-query flag. It is marked in word 3 of its query filter data. User queries
  always set a nonzero word 0 and never word 3, so PhysX's filter equation skips
  companions; controller queries set both, and the controller filter skips the
  convex cores themselves. The companion follows its primary shape's pose, layers
  and detachment, and hits on it report the primary shape. The two unit hulls are
  cooked once per process and are not counted as convex meshes.
- **Maximum speed** is not added: game code supplies the displacement and can clamp
  it. O3DE needs it because its component integrates velocity itself.

## Consequences

- Cylinders and cones block characters with a slightly smaller (inscribed) outline,
  within 0.5 % of the radius.
- Every such collider costs a second, query-only shape. It shows in PhysX object
  counts but not in queries, events, mass or debug render.
- Pushing is a gameplay approximation: the controller stays kinematic and bodies do
  not push back.
