# Target architecture

This is the architecture we are moving toward. The reasons behind the key choices are
in [`adr/`](adr/). The current code still follows the inherited design described in
[analysis.md](analysis.md). When implementation diverges from this document, update
the document in the same change.

## Goals

1. **Correct and sound.** No undefined behaviour reachable from safe code. PhysX
   objects have a well-defined lifecycle. Simulation results match PhysX's own
   behaviour.
2. **Fast at scale.** Per-step cost is proportional to what changed or moved, not to
   the number of entities. The FFI boundary is crossed in batches.
3. **Idiomatic Bevy.** Components and required components, hooks and observers, fixed
   timestep, `SystemParam` queries, `Reflect` on every public component, and gizmo
   debug rendering.
4. **Uses PhysX fully.** GPU rigid bodies and broad phase, articulations, joints,
   character controllers, vehicles, scene queries, contact modification, and later
   GPU-only features such as particles and deformables.
5. **Maintainable.** Unsafe code is confined to one crate, the SDK is pinned and
   upgraded deliberately, and every feature is covered by headless tests.

## Non-goals (for 1.0)

- 2D physics, `f64` precision, WebAssembly.
- Source compatibility with `bevy_mod_physx` 0.9. A migration guide is enough.
- API parity with Avian or Rapier. We borrow their ergonomics where they fit PhysX,
  not their names for the sake of it.
- macOS GPU support. PhysX GPU requires CUDA, and macOS CPU support is best effort.

## Layers

```
┌──────────────────────────────────────────────────────────────┐
│ bevy_physx5  (plugin crate, #![deny(unsafe_code)] except     │
│             in `backend`)                                    │
│   components · schedule · sync · events · query · debug ·    │
│   diagnostics                                                │
│   ───────────────────────────────────────────────────────    │
│   backend: safe, owned wrappers over the -sys crate          │
│            (arenas of actors/shapes/joints, buffers)         │
├──────────────────────────────────────────────────────────────┤
│ bevy_physx5_sys  (the only crate whose purpose is unsafe)    │
│   build.rs: CMake build of vendored PhysX (+ CUDA if `gpu`)  │
│   bridge/: hand-written C++ → C ABI shim                     │
│   src/: bindgen output for bridge/*.h only                   │
├──────────────────────────────────────────────────────────────┤
│ NVIDIA PhysX SDK 5.13 (vendored subtree, pinned upstream tag)│
└──────────────────────────────────────────────────────────────┘
```

### `bevy_physx5_sys`

- **Vendored SDK.** `physx/` holds the build inputs of an upstream release tag,
  copied by `scripts/vendor-physx.sh` and recorded in `physx/VENDORED.toml`. `build.rs`
  copies it into `OUT_DIR` and builds it with PhysX's own CMake project
  (`PX_GENERATE_STATIC_LIBRARIES`, and the GPU projects when the `gpu` feature is on),
  without packman. `PHYSX5_CONFIG` selects the PhysX configuration, and
  `PHYSX5_PREBUILT_DIR` links a prebuilt SDK instead. See ADR 0004.
- **Bridge, not full bindings.** `bridge/` is a curated C ABI written in C++. It
  exposes PhysX in units that suit the ECS: creation descriptors, batched state
  setters and getters, and drained event buffers. All C++ virtual interfaces live in
  the bridge as C++ classes: `PxSimulationEventCallback`, the filter shader,
  `PxQueryFilterCallback`, the error callback, the allocator and `PxCpuDispatcher`.
  Rust never implements a C++ vtable.
- **Bindgen runs only on the bridge headers, ahead of time.** They are small, plain
  C11 and stable. The output is committed (`src/bindings.rs`), and CI checks it, so
  users and docs.rs need no libclang.
- **One C function per bridge operation.** These functions take and return POD types
  and opaque pointers. Errors are status codes. No C++ exception crosses the boundary.

### `backend` module (inside the plugin crate)

- Owns every PhysX object. It uses **generational arenas** (`ActorId`, `ShapeId`,
  `JointId`, ...) that map to raw pointers. ECS components store only IDs.
- `PxActor::userData` stores `Entity::to_bits()`. Events and queries resolve entities
  without dereferencing anything except arena entries.
- **Release is explicit.** Removal requests go into a queue that is drained only while
  the scene is not simulating. `Drop` of the backend performs an ordered shutdown:
  joints, then articulations, then actors, then shapes, materials and meshes, then the
  scene, then the dispatcher and CUDA context, then the physics object and the
  foundation.
- This is the **only** module where `unsafe` is allowed in the plugin crate. Each
  block carries a `// SAFETY:` comment.

## ECS data model

User-facing components are plain data with `Reflect` and optional `serde`. Required
components fill in defaults.

| Concept | Components |
|---|---|
| Body | `RigidBody::{Dynamic, Kinematic, Static}`. It requires `Transform`, `LinearVelocity`, `AngularVelocity` and internal handle components. |
| Collider | `Collider` (from Bevy primitives, or a handle to a cooked `ColliderMesh` asset), `PhysicsMaterial` (friction, restitution, combine modes; deduplicated internally by value), `Sensor`, `CollisionLayers`, `ColliderDensity` |
| Mass | `Mass`, `CenterOfMass`, `AngularInertia`. When absent, they are computed from colliders. |
| Motion | `LinearDamping`, `AngularDamping`, `MaxLinearSpeed`, `MaxAngularSpeed`, `LockedAxes`, `Ccd`, `GravityScale` |
| Forces | `ConstantForce` and `ConstantTorque` for persistent forces. Impulses are one-shot commands (`commands.entity(e).apply_impulse(..)`) and are never re-applied. |
| Sleep | `Sleeping` (read-only marker maintained by physics), `SleepThreshold`, and the `WakeUp` / `PutToSleep` commands |
| Joints | A joint is its own entity holding `FixedJoint`, `RevoluteJoint`, `PrismaticJoint`, `SphericalJoint`, `DistanceJoint` or `D6Joint`, each with `body1`/`body2` entities, local frames, limits, drives and break force |
| Articulations | `Articulation` on the root, `ArticulationLink` and `ArticulationJoint` on links, with the parent expressed through a Bevy **relationship**, so links can arrive over several ticks |
| Controllers | `CharacterController` (PxController) with a move-and-slide command API |
| Vehicles | Later: Vehicle2 SDK components |

Rules:

- A collider attaches to the body on its own entity or on its nearest ancestor. The
  link is kept as a relationship (`ColliderOf`), so compound colliders follow the Bevy
  hierarchy.
- Changing `RigidBody` variant, `Collider` or `PhysicsMaterial` rebuilds only what is
  affected.
- **Scale is supported.** Entity scale is baked into the shape geometry, using mesh
  scale for meshes. A non-uniform scale that a primitive cannot represent produces a
  warning once per entity.
- PhysX types never appear in the public API. Raw access is available through an
  explicitly unsafe `backend::raw` escape hatch for advanced users.

## Lifecycle

Component hooks (`on_add`, `on_replace`, `on_remove`) on `RigidBody`, `Collider` and
the joint components do no FFI work. They push requests into a `PendingChanges`
resource. Systems in `PhysicsSystems::Prepare` drain the queue in a deterministic
order: release, then create bodies, then attach shapes, then joints, then
articulations. Despawn, component removal and type changes all go through the same
path. This decouples FFI timing from ECS storage timing.

## Schedule

Everything runs inside `PhysicsSchedule`. By default it is driven from
`FixedPostUpdate`, and the parent schedule is configurable. The system sets run in
this order:

1. **`Prepare`**: drain lifecycle requests and propagate transforms of affected
   hierarchies.
2. **`WriteBackend`**: push changed components to PhysX. Use `Changed<T>` filters that
   ignore the changes physics made itself (see the next section).
3. **`Step`**: `simulate(dt)` and then `fetchResults`, with optional substeps. A
   scratch memory block is allocated once.
4. **`ReadBackend`**: read the **active actors** list, then write `Transform`, the
   velocities and the `Sleeping` markers only for bodies that moved or changed state.
5. **`Events`**: drain the bridge's event buffers into `Message`s and entity-targeted
   observer events (`CollisionStart`, `CollisionEnd`, `TriggerEnter`, `TriggerExit`,
   `JointBroken`).

Users order their own systems against these sets. A later, optional
**overlapped step** runs `simulate` at the end of one fixed tick and `fetchResults`
at the start of the next, so PhysX runs alongside rendering and `Update`. It ships
only after the buffered-write semantics are tested.

### Ignoring physics' own changes

`ReadBackend` writes components through `Mut<T>`. Bevy's change ticks would then make
those writes look like user changes in the next `WriteBackend`. To prevent that, the
plugin records the tick at which `ReadBackend` last ran. `WriteBackend` uses
`Ref::last_changed()` and treats a component as user-modified only if it changed after
that tick. One-way flows have one-way systems. Nothing is written back in the same
system that reads it.

### Rendering smoothness

Transform interpolation between fixed steps is opt-in per entity
(`TransformInterpolation`). It uses a stored previous and current pose and runs in
`RunFixedMainLoop` / `PostUpdate`. We evaluate reusing `bevy_transform_interpolation`
before writing our own.

## Events and filtering

- The bridge's `PxSimulationEventCallback` copies contact and trigger pairs into
  pre-allocated POD buffers during `fetchResults`. These hold entity bits, shape IDs,
  flags, aggregated impulse, and contact points when requested. No Rust code runs
  inside PhysX callbacks.
- The default filter shader lives in C++. It reads `CollisionLayers` from
  `PxFilterData` (memberships and filters bitmasks) and reads event-reporting flags
  from the remaining words. It is GPU-compatible.
- Per-pair user hooks (`PxSimulationFilterCallback`, contact modification) are opt-in.
  They are `Send + Sync` Rust callbacks with no `World` access, and they are
  documented as running on PhysX worker threads.

## Scene queries

A `SpatialQuery` `SystemParam` offers `raycast`, `raycast_all`, `shape_cast` (sweep),
`overlap` and `closest_point`. It takes a `QueryFilter` (layers, excluded entities,
static/dynamic selection, an optional predicate). Results contain `Entity` values,
never pointers. Queries see the state as of the last `fetchResults`. A batched API
serves many queries per system.

## GPU acceleration

- The cargo feature **`gpu`** builds PhysX GPU code from source (CUDA toolkit
  required) as a static library.
- A runtime setting `GpuMode::{Off, Auto, Required}` controls GPU use. `Auto`
  creates a `PxCudaContextManager`, enables GPU dynamics and the GPU broad phase, and
  falls back to CPU with a warning.
- For large scenes, **Direct GPU API** paths replace per-actor getters in
  `ReadBackend` with bulk device-to-host copies.
- Later research: GPU-only features (particles, deformables, SDF colliders) and
  CUDA–wgpu interop to render simulation buffers without a host round trip.

## Cross-cutting concerns

- **Threading.** PhysX's default CPU dispatcher starts with a configurable thread
  count. We research a dispatcher that runs PhysX tasks on Bevy's `ComputeTaskPool`
  to avoid oversubscribing cores.
- **Errors.** The PhysX error callback routes to `bevy::log` with error codes. Failed
  creation or cooking logs the entity and inserts a `PhysicsError` component. It never
  panics.
- **Determinism.** A `PhysicsConfig::enhanced_determinism` setting covers determinism
  across runs of the same binary.
- **Diagnostics.** Step time, active bodies, contact pairs and broad-phase pairs are
  reported through `DiagnosticsStore`.
- **Debugging.** Gizmo debug render reads `PxRenderBuffer` (lines, triangles, points).
  OmniPVD and PVD support sit behind a `pvd` feature.
- **Cooking.** `ColliderMesh` assets are cooked on `AsyncComputeTaskPool`. They can
  be serialized, so cooked data can be cached.

## Platform support

| Tier | Platform | GPU |
|---|---|---|
| 1 (CI-tested) | Linux x86_64, Windows x86_64 (MSVC) | `gpu` feature built in CI, run on a self-hosted or manual runner |
| 2 (builds) | Linux aarch64 | Same as upstream |
| 3 (best effort) | macOS | CPU only |
