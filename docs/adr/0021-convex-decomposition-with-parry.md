# ADR 0021: Convex decomposition with parry3d

- Status: Accepted
- Date: 2026-11-30

## Context

PhysX rejects triangle-mesh colliders on dynamic bodies. A single convex hull fills
every hole and hollow of a concave prop: a mug becomes a cylinder, a ring a disc.
O3DE and Avian decompose such meshes into several convex hulls with V-HACD. PhysX
5.13 has no decomposition of its own (the V-HACD extension of PhysX 4 was removed).
Writing V-HACD from scratch is a large job with little to gain, and the C++ original
would add another vendored library to the `-sys` crate.

`parry3d` (Apache-2.0, maintained by Dimforge, the authors of Rapier) has a pure Rust
port of V-HACD. Since 0.26 it uses `glam` through `glamx`, the same `glam` that Bevy
uses, so points convert without copying through another math library.

## Decision

- **An optional dependency.** `parry3d` is enabled only by the
  `convex-decomposition` feature, which is off by default. Only `dim3`, `f32`, `std`
  and `alloc` are enabled; `spade`, `parallel` and serialization stay off. Users who
  do not decompose meshes do not compile `parry3d`.
- **Plugin side only.** Decomposition produces convex hull point sets, which go
  through the existing `ColliderMesh::convex_hull` cooking. The bridge and the backend
  do not change, and PhysX never sees parry types. No parry type appears in the
  public API.
- **Off the main thread.** `ColliderConstructor::ConvexDecomposition(settings)` runs
  V-HACD on `AsyncComputeTaskPool`. The finished hulls become child entities with
  `Collider::Mesh` and the `ConvexDecompositionPart` marker; the existing hierarchy
  rules attach them to the nearest body, which gives a compound shape. If the entity
  is despawned first, the result is dropped.
- **No panics on user input.** Input is validated, V-HACD runs inside
  `catch_unwind`, and a failure inserts `PhysicsError` and logs a warning.
- **Offline use.** `ColliderMesh::convex_decomposition` returns the hulls directly,
  so a build step can decompose once and store the result as `CookedColliderMesh`
  files.

## Consequences

- Fourteen more crates (`parry3d`, `simba`, `glamx`, `wide`, `rstar` and smaller
  ones) for those who enable the feature. All are MIT and/or Apache-2.0.
- Decomposition quality and speed follow `parry3d`. The settings expose only the
  resolution, the concavity and the hull count, so a later swap of the implementation
  would not break the API.
- `ColliderConstructor` became `#[non_exhaustive]` and lost `Eq`, because the
  settings hold an `f32`.
- Fitting primitives (boxes, capsules) to meshes, as O3DE's asset pipeline does, is
  not part of this decision.
