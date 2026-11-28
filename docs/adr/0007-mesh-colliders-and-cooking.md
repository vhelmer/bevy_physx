# ADR 0007: Mesh colliders and background cooking

- Status: Accepted
- Date: 2026-11-28

## Context

Phase 2c adds convex hulls, triangle meshes and height fields. Several constraints
shape the design:

- Cooking (`PxCookConvexMesh`, `PxCookTriangleMesh`) can take milliseconds for large
  meshes. It must not stall the main thread, but it is a pure computation that is
  safe on any thread.
- The backend owns every PhysX object (ADR 0002, ADR 0005), and objects are created
  and released only on the main thread through it.
- PhysX meshes are reference counted. A shape keeps its mesh alive, so a mesh may
  outlive the data it was made from.
- Dynamic bodies cannot have triangle meshes or height fields: they have no volume,
  and PhysX rejects them on simulation shapes of dynamic actors.
- Headless apps (tests, servers) may run without `AssetPlugin`.

## Decision

- **One asset, one variant.** `ColliderMesh` is a Bevy asset holding points, triangles
  or a height grid, built with `convex_hull`, `triangles`, `height_field` or
  `from_mesh`. `Collider::Mesh(Handle<ColliderMesh>)` uses it. The asset decides the
  kind, so one variant covers all three, and `Collider` is no longer `Copy`.
- **Cooking.** Adding or changing an asset validates its data in Rust and cooks it on
  the `AsyncComputeTaskPool` through `Physics::cook_convex` and `cook_triangles`. The
  bridge returns bytes, which it allocated and Rust frees with `bpx_bytes_free`.
  Height fields need no cooking: their heights are quantized to 16-bit samples with a
  height scale.
- **Creation on the main thread.** `cook_meshes` runs in `Prepare`, before
  reconciliation. It creates the PhysX mesh of each finished task in the scene, keyed
  by `AssetId`, and marks the colliders that use it for rebuilding. Replacing a
  running task drops it, so only the newest version of an asset is created.
- **References.** The scene keeps one reference per asset and releases it when the
  asset is removed or the scene drops. Shapes hold their own references, so removing
  an asset does not affect colliders that already use it.
- **Pending colliders.** A collider whose mesh is not created yet has no shape and no
  error, and it is built once cooking finishes. A failed cooking gives its colliders a
  `PhysicsError`.
- **Body rules.** Triangle meshes and height fields are allowed on static and
  kinematic bodies. `shape_desc` rejects them on dynamic bodies, and the bridge checks
  again. A kinematic body that becomes dynamic loses those shapes, and its colliders
  get a `PhysicsError`.
- **Scale.** The entity scale goes into `PxMeshScale`, so non-uniform scale is exact.
  A height field's row, height and column spacing is its own scale. It is centered on
  the collider through a shape offset.
- **Without assets.** `ColliderMesh` and its systems are registered in
  `Plugin::finish`, only when an `AssetServer` exists.
- **Render meshes.** `ColliderConstructor` replaces itself with a `Collider::Mesh`
  built from the entity's `Mesh3d` once that mesh is loaded, for glTF scenes.

## Consequences

- Cooking never blocks a frame, and colliders appear one or more frames after their
  asset. Tests wait for them in real time.
- Changing a shape wakes its body. Without that, a sleeping body would keep resting on
  its old shape.
- Queries can cast and overlap convex meshes. Triangle meshes and height fields can be
  hit, but not cast.
- Cooked data is not cached across runs yet. Serializing cooked bytes is a later
  addition (Phase 5).
