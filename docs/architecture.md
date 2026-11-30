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

## Non-goals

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
│            (objects keyed by Entity, read-back buffers)      │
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
  without packman. `PHYSX5_CONFIG` selects the PhysX configuration and its output
  directory. `PHYSX5_PREBUILT_DIR` links a prebuilt SDK instead. See ADR 0004.
- **Bridge, not full bindings.** `bridge/` is a curated C ABI written in C++. It
  exposes PhysX in units that suit the ECS: creation descriptors, batched state
  setters and getters, and drained event buffers. All C++ virtual interfaces live in
  the bridge as C++ classes: `PxSimulationEventCallback`, the contact modifiers,
  `PxQueryFilterCallback`, the error callback, the allocator and `PxCpuDispatcher`.
  Rust never implements a C++ vtable.
- **Bindgen runs only on the bridge headers, ahead of time.** They are small, plain
  C11 and stable. The output is committed (`src/bindings.rs`), and CI checks it, so
  users and docs.rs need no libclang.
- **One C function per bridge operation.** These functions take and return POD types
  and opaque pointers. Errors are status codes. No C++ exception crosses the boundary.

### `backend` module (inside the plugin crate)

- Owns every PhysX object in maps keyed by the `Entity` it represents (ADR 0005). ECS
  components store no PhysX handles or IDs.
- `PxActor::userData` and `PxShape::userData` store `Entity::to_bits()`. Events and
  queries resolve entities without dereferencing anything the backend does not own.
- **Release is explicit.** Removal requests go into a queue that is drained only while
  the scene is not simulating. `Drop` of the backend performs an ordered shutdown:
  joints, then articulations, then actors, then aggregates, then shapes, materials and
  meshes, then the scene, then the dispatcher and CUDA context, then the physics object and the
  foundation.
- This is the **only** module where `unsafe` is allowed in the plugin crate. Each
  block carries a `// SAFETY:` comment.

## ECS data model

User-facing components are plain data with `Reflect` and optional `serde`. Required
components fill in defaults.

| Concept | Components |
|---|---|
| Body | `RigidBody::{Dynamic, Kinematic, Static}`. It requires `Transform`, `LinearVelocity`, `AngularVelocity` and internal handle components. `RigidBodyDisabled` takes it out of the simulation without despawning it ([ADR 0017](adr/0017-disabled-bodies-and-collider-roles.md)). |
| Collider | `Collider` (sphere, cuboid, capsule, cylinder, cone, half-space, or a handle to a cooked `ColliderMesh` asset), `PhysicsMaterial` (friction, restitution, combine modes; deduplicated internally by value), `ColliderMaterials` (material slots selected by mesh and height-field material indices, [ADR 0019](adr/0019-material-slots-and-holes.md)), `Sensor`, `CollisionLayers`, `ColliderDensity`, `ColliderOffsets`, and the role markers `ColliderDisabled`, `QueryOnly` and `ExcludeFromQueries`. `ColliderConstructor` builds a mesh collider from an entity's render mesh, and `ColliderConstructorHierarchy` does it for every mesh in a hierarchy, such as a glTF scene, including meshes spawned later. With the `convex-decomposition` feature, `ColliderConstructor::ConvexDecomposition` splits a concave mesh into child hull colliders on a background thread ([ADR 0021](adr/0021-convex-decomposition-with-parry.md)). `ColliderMesh::with_sdf` and `ColliderConstructor::SdfTriangles` cook a signed distance field, which lets dynamic bodies use triangle meshes ([ADR 0022](adr/0022-sdf-triangle-meshes.md)) |
| Mass | `Mass`, `CenterOfMass`, `AngularInertia`. When absent, they are computed from colliders. `ComputedMass` (maintained by physics, required by bodies and links) holds the values PhysX simulates with and is updated only when they change. |
| Motion | `LinearDamping`, `AngularDamping`, `MaxLinearSpeed`, `MaxAngularSpeed`, `LockedAxes`, `Ccd`, `SpeculativeCcd`, `GravityScale`, `SolverIterations`, `MaxDepenetrationSpeed`, `MaxContactImpulse` |
| Events | `CollisionEvents` and `ReportContacts` (opt-in markers on colliders), `CollidingEntities` (maintained by physics) |
| Forces | `ConstantForce` and `ConstantTorque` for persistent forces. Impulses and forces are one-shot commands (`apply_impulse`, `apply_impulse_at_point`, `apply_force`, `apply_force_at_point`) for the next physics step and are never re-applied. A force at a point adds the torque about the center of mass, computed in the bridge from the body's current pose. |
| Sleep | `Sleeping` (read-only marker maintained by physics), `SleepThreshold`, and the `WakeUp` / `PutToSleep` commands |
| Aggregates | `PhysicsAggregate { self_collision }` groups the rigid bodies of an entity's hierarchy for the broad phase ([ADR 0020](adr/0020-aggregates.md)) |
| Force fields | `ForceField` on a sensor collider pushes the dynamic bodies inside it, once per body: a world or local direction, a point, quadratic drag or linear damping, as forces or accelerations. Occupancy comes from the sensor's `CollidingEntities`, and the forces are added in `WriteBackend`. Directional and point fields wake the bodies they push; drag and damping leave sleeping bodies asleep. |
| Joints | A joint is its own entity holding one of `FixedJoint`, `RevoluteJoint`, `PrismaticJoint`, `SphericalJoint`, `DistanceJoint` or `D6Joint`. All have two body references, local frames and break thresholds. Revolute and D6 joints expose drives, and distance joints can use a spring. Limits on revolute, prismatic and D6 joints can be soft (`JointLimit::with_spring`); the two D6 swing axes share one PhysX limit, so their springs must match. Spherical-joint cones and articulation limits are always hard. `JointCollision` lets the two bodies collide, and an inserted `JointForce` is overwritten with the joint's force after every step. |
| Articulations | `Articulation` on the root, the `ArticulationLink` relationship and `ArticulationJoint` (with per-axis armature, friction and speed limit) on links, optional `ArticulationJointDrives`, measured `ArticulationJointState` with the force through the joint ([ADR 0008](adr/0008-articulation-trees.md)), and `ArticulationMimicJoint` entities that couple two joint axes |
| Controllers | `CharacterController` (upright PhysX capsule or box), `move_character` command and `CharacterControllerOutput` with hits and ground ([ADR 0011](adr/0011-character-controller.md), [ADR 0018](adr/0018-character-hits-and-companions.md)) |
| Vehicles | `Vehicle`, `VehicleControls` and `VehicleState` for Vehicle2 four-wheel direct drive ([ADR 0012](adr/0012-vehicle2-direct-drive.md)) |

Rules:

- A collider attaches to the rigid body or articulation link on its own entity or
  on its nearest Bevy ancestor, so
  compound colliders follow the Bevy hierarchy. Physics records the link in the
  read-only `ColliderOf` component. A collider with no body above it gets its own
  implicit static body. Adding a body above it later takes the collider over.
- Changing `RigidBody` variant, `Collider` or `PhysicsMaterial` rebuilds only what is
  affected.
- **Scale is supported.** Entity scale is baked into the shape geometry, using mesh
  scale for meshes. A non-uniform scale that a primitive cannot represent produces a
  warning whenever the shape is built.
- **Transforms.** A body's pose is its world transform, computed from its own and its
  ancestors' `Transform`s at the time it is needed. This is correct for entities
  spawned earlier in the same frame, before `GlobalTransform` is propagated. Read-back
  writes the body's local `Transform` (relative to its parent) and keeps its scale.
  Changes to the `Transform` of intermediate entities between a body and its colliders
  are not tracked.
- **Invalid input** (non-positive sizes, non-finite transforms, a half-space on a
  moving body) never panics. The entity gets a `PhysicsError` component with the
  reason, and the component is removed once the input is valid.
- **Defaults.** Density is 1. Bodies start with no linear or angular damping (PhysX's
  own default angular damping of 0.05 is overridden). Colliders use their own
  `ColliderMaterials` or `PhysicsMaterial`, then their body's `PhysicsMaterial`, then
  the `DefaultMaterial` resource. Removing
  a mass or motion component restores the default: the computed mass, no damping, a
  linear speed limit of 1e16, PhysX's angular speed limit of 100 rad/s and its sleep
  threshold of `5e-5 * speed_scale²`.
- **Dynamics.** Changing a motion property wakes the body, so that the change takes
  effect. `LinearDamping`, `AngularDamping`, `MaxLinearSpeed` and `MaxAngularSpeed`
  apply to standalone rigid bodies and articulation links. `GravityScale` disables
  PhysX gravity for the body and adds `g * scale` as
  an acceleration before each step, without waking a sleeping body. `ConstantForce`
  and `ConstantTorque` are added before each step and wake the body only when they
  change. A kinematic body with a non-zero velocity moves by it, starting from its
  current `Transform`. CCD is always enabled on the scene, so the `Ccd` marker only
  costs time for the bodies that carry it.
- **Sleep.** The bridge buffers PhysX's sleep and wake notifications, and `ReadBackend`
  inserts or removes `Sleeping` from them. A body that falls asleep gets zero
  velocities. Wake and sleep requests take effect in the next step. A dynamic body
  spawned with `Sleeping` starts asleep.
- **Cylinders and cones** use `PxConvexCoreGeometry`: exact shapes, not cooked hulls,
  with exact mass and support in queries, contacts and GPU scenes. The PhysX character
  controller does not collide with them yet (planned for 6e).
- **Disabling.** `RigidBodyDisabled` removes the actor from the PhysX scene and keeps
  its state; `ColliderDisabled` detaches the shape. `QueryOnly` and
  `ExcludeFromQueries` set the shape flags when the shape is built, and only
  simulation shapes add mass (ADR 0017).
- **Cloth** is a component on a render-mesh entity, not a body: it has no
  `RigidBody`, mass properties or transform sync. See GPU acceleration.
- **Scene settings.** `PhysicsPlugin::bounce_threshold` and `PhysicsPlugin::pcm` set
  the bounce threshold velocity and persistent contact manifolds when the scene is
  created.
- Public components and resources use Bevy and Rust types. Native scene and actor
  access lives in the internal backend.

## Lifecycle

Lifecycle is reconciliation of dirty entities (ADR 0005). Component hooks
(`on_discard` on body, collider, joint and articulation settings), relationship
observers, and change filters mark entities for
reconciliation. `PhysicsSystems::Prepare` compares the ECS state of each dirty
entity with the backend in this order. It processes articulation trees, bodies (release, create,
change type), colliders (detach, re-resolve the body, attach), mass and motion
properties, aggregate membership, then rigid-body joints. Despawn,
component removal, type changes and re-parenting go through the same path. This
decouples FFI timing from ECS storage timing.

Standalone character controllers are reconciled after colliders. The bridge creates
a controller manager on demand and releases it with the scene. Each controller
owns its capsule or box geometry. The internal proxy actor stays outside rigid-body
readback, collision events, and public spatial queries. PhysX's hit report fills a
per-controller buffer during the move, which the backend reads afterwards; pushing
dynamic bodies is applied in Rust from those hits. Cylinder and cone shapes carry a
hidden query-only convex companion that only controller queries see, because the
PhysX controller ignores convex-core geometry.

Vehicles reuse a dynamic actor and its colliders. The backend stores wheel
integration state by chassis entity and clears it when the vehicle component or
chassis is released. Suspension and tire forces feed the ordinary rigid-body solve.

The backend indexes joints by both endpoint entities, including joints waiting for
an explicit rigid body. It releases native joints before releasing an endpoint
actor, then reconciles those joints against any recreated actors. A change to a
static actor's pose wakes dynamic bodies connected to it by an active joint. A
broken joint stays broken until its component changes. Creating or releasing a joint
without collision refilters the contact pairs of its dynamic body when the two
bodies' bounds overlap, because PhysX does not refilter an existing pair itself.

The backend temporarily removes an articulation from the scene to edit the tree.
Unaffected links retain their actors and joint coordinates. Drive changes take effect
in `WriteBackend` without editing the tree. The bridge reads the measured coordinates
and velocities in batches after the step, and the incoming joint forces through an
articulation cache that it recreates after every topology edit. Mimic joints can only
be created and released while their articulation is off-scene, and must be released
before their links. The backend releases an articulation's mimic joints before every
topology edit and recreates them afterwards; a mimic joint whose links do not exist
yet waits without an error. An articulation is woken up whenever it returns to the
scene.

## Schedule

Everything runs inside `PhysicsSchedule`. By default it is driven from
`FixedPostUpdate`, and the parent schedule is configurable. The system sets run in
this order:

1. **`Prepare`**: reconcile dirty entities, computing world transforms of affected
   hierarchies on demand.
2. **`WriteBackend`**: push changed components to PhysX. Use `Changed<T>` filters that
   ignore the changes physics made itself (see the next section). Character
   movement sweeps and vehicle suspension raycasts run after rigid-body writes,
   while the scene is idle.
3. **`Step`**: `simulate(dt)` and then `fetchResults` once per schedule run. A
   scratch memory block is allocated once.
4. **`ReadBackend`**: read the **active actors** list, then write `Transform`, the
   velocities and the `Sleeping` markers only for bodies that moved or changed state.
   Write the resolved translations and collision flags of requested character moves.
   Publish local wheel poses and suspension state for vehicles.
5. **`Events`**: drain the bridge's event buffers into `Message`s and entity-targeted
   observer events (`CollisionStarted`, `CollisionEnded`, `SensorEntered`,
   `SensorExited`, `ContactsReported`, and `JointBroken`).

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

Transform interpolation between fixed steps is opt-in per body
(`TransformInterpolation`). Read-back records the previous and current simulated
pose. After the fixed main loop, the body's `Transform` shows the pose between them
at the overstep fraction. Before the next fixed main loop, the simulated pose is put
back without change detection, and values written by interpolation are never
mistaken for teleports (ADR 0016).

## Events and filtering

See [ADR 0006](adr/0006-contact-events-and-removed-shapes.md) and
[ADR 0013](adr/0013-native-contact-rules.md).

- The bridge's `PxSimulationEventCallback` copies contact and trigger pairs into POD
  buffers during `fetchResults`. These hold the entity bits of both colliders and
  bodies, the start, persist and end flags, and contact points with normal impulses
  when requested. No Rust code runs inside PhysX callbacks. Shapes released before
  the step are resolved from a per-scene table, never through their dangling
  pointers.
- The default filter shader lives in C++. It reads `CollisionLayers` from
  `PxFilterData` (memberships and filters bitmasks) and reads event-reporting flags
  from the third word. Rejected pairs are suppressed, not killed, so changed layers
  take effect in the next step. It is GPU-compatible.
- Events are opt-in per collider (`CollisionEvents`, `ReportContacts`). Sensors always
  report. Each event is a `Message` once per pair and an `EntityEvent` on each
  participating collider that still exists, which sees itself as `collider1`.
- The bridge also buffers the entity bits of broken joints. Each break yields a
  `JointBroken` message and an entity event targeting the joint entity.
- After collider reconciliation, `Prepare` publishes changed `CollisionExclusions`
  and `ContactModification` as scene-owned native data. The shader checks explicit
  collider and owning-body exclusions in either direction after the layer check.
  The same filter serves solid pairs and sensor pairs. Entity generations are
  checked in the snapshot.
- PhysX contact modifiers run only for opted-in pairs. They apply one-way
  rules and material overrides to discrete contacts and swept CCD impacts. Events
  can still report touching when the solver ignores a contact. Contact modification
  uses CPU or standard CUDA scenes. Pair exclusions also work with Direct GPU.

## Scene queries

A `SpatialQuery` `SystemParam` offers `cast_ray`, `ray_hits` (all hits, sorted),
`cast_rays` (a batch in one FFI call), `cast_shape` (sweep), `cast_shapes` (a batch),
`overlap`, `overlaps` (a batch), `colliders_containing_point`, `closest_point`,
`penetration` and `cast_ray_predicate`. A `QueryFilter` selects layers (against
`CollisionLayers` memberships), excludes colliders or bodies, selects static or
dynamic bodies, and can accept any hit instead of the closest. Exclusion runs in the bridge as a C++ pre-filter
that binary-searches a sorted list of entity bits, so no Rust code runs inside PhysX.
The predicate of `cast_ray_predicate` runs in Rust over the sorted hits after PhysX
returned them, so no Rust runs inside PhysX. Ray and shape hits on triangle meshes and
height fields carry the triangle index, mapped back to the order given to cooking, and
ray hits carry barycentric coordinates. `PhysicsPickingPlugin` (feature `picking`) is a
`bevy_picking` backend built on `ray_hits`; it reports collider entities, and pointer
events bubble up to bodies through the hierarchy.
Results contain `Entity` values, never pointers. Sensors, disabled bodies and colliders
with `ExcludeFromQueries` are never hit; `QueryOnly` colliders are. Convex meshes can be cast and overlapped; triangle meshes and height fields
can only be hit.

Queries see the state as of the last `fetchResults`. The bridge calls
`flushQueryUpdates` right after it, so queries only read the scene. `SpatialQuery`
holds `Res<PhysicsBackend>`, and systems using it run in parallel with each other.

## GPU acceleration

- The Cargo feature **`gpu`** builds PhysX's loadable GPU module from source with
  CUDA. Loading it on demand lets a GPU-enabled application start on a host without
  the NVIDIA driver ([ADR 0009](adr/0009-loadable-physx-gpu.md)).
- `PhysicsPlugin::gpu_mode` selects `Off`, `Auto` or `Required` when the scene is
  created. GPU scenes own their CUDA context and enable both GPU dynamics and the
  GPU broad phase. `Auto` falls back to CPU with a warning. `Required` fails scene
  initialization when the GPU cannot be selected. `PhysicsStats::gpu_active` reports
  which backend PhysX selected. Enhanced determinism uses CPU simulation.
- For large scenes, opting into `GpuReadback::Direct` makes `ReadBackend` gather
  all dynamic and kinematic actor states from the device. The bridge reuses CUDA
  and pinned host buffers for packed transfers. PhysX disables sleeping and swept
  CCD, and the bridge limits spatial queries to static shapes. See
  [ADR 0010](adr/0010-direct-gpu-readback.md) for the mode's supported operations.
- GPU-only features compile in every build and give a `PhysicsError` in CPU scenes
  ([ADR 0023](adr/0023-gpu-only-features.md)). **Cloth** (`Cloth` on an entity with
  `Mesh3d`) welds the render mesh into a simulation mesh, creates a
  `PxDeformableSurface` in world space and pins vertices with deformable attachments.
  `ReadBackend` copies the positions from the device and writes them, with smooth
  normals, into the entity's own copy of the mesh. Pins to a body are released with
  the body and re-created when it exists again. Deformables and particles collide
  but raise no sensor or collision events. **Particles** (`Particles`) are one
  PBD particle system with one buffer per entity, in world space. `Prepare` creates
  the system and writes what `ParticleSpawner` queued; `ReadBackend` copies positions
  and velocities into `ParticleState` and removes particles outside `ParticleBounds`
  ([ADR 0024](adr/0024-pbd-particles.md)). **Soft bodies** (`SoftBody`) work like
  cloth, through the same generic systems and pins, but cook their tetrahedron meshes
  on the `AsyncComputeTaskPool` first; the render vertices are embedded in the
  collision mesh and interpolated after each step
  ([ADR 0025](adr/0025-soft-bodies.md)).

## Cross-cutting concerns

- **Threading.** PhysX's default CPU dispatcher starts with a configurable thread
  count. We research a dispatcher that runs PhysX tasks on Bevy's `ComputeTaskPool`
  to avoid oversubscribing cores.
- **Errors.** The PhysX error callback routes to `bevy::log` with error codes. Failed
  creation or cooking logs the entity and inserts a `PhysicsError` component. It never
  panics.
- **Determinism.** A `PhysicsConfig::enhanced_determinism` setting covers determinism
  across runs of the same binary.
- **Diagnostics.** `PhysicsStats` records the wall time of the PhysX step and of the
  whole physics schedule. `PhysicsDiagnosticsPlugin` reports them, with the active and
  total body counts, through `DiagnosticsStore`, one measurement per step. Contact and
  broad-phase pair counts follow with contacts.
- **Debugging.** `PhysicsDebugPlugin` (feature `debug-render`) draws PhysX's own
  `PxRenderBuffer` with gizmos. The `PhysicsGizmos` gizmo group selects what PhysX
  visualizes; disabling the group sets the visualization scale to 0, so it costs
  nothing. The `omni-pvd` feature links the SDK's OmniPVD runtime in supported
  native configurations. The first `PhysicsPlugin` can request a process-wide
  file capture before any scenes exist. The bridge writes it from PhysX and
  finalizes it when the last reference to the SDK is released.
  See [ADR 0014](adr/0014-omnipvd-file-capture.md).
- **Sync cost.** `benches/sync.rs` measures it. Read-back and writes scale with the
  number of active bodies (about 75 ns each on a desktop CPU). Every body also costs a
  change-detection tick comparison per query and step (about 6 ns in total).
- **Cooking.** `ColliderMesh` assets are cooked on `AsyncComputeTaskPool`, and the
  PhysX meshes are created on the main thread in `Prepare` (ADR 0007). A collider
  waits without an error until its mesh exists. Triangle meshes and height fields are
  for static and kinematic bodies only. Assets from a compatible
  `CookedColliderMesh` skip the cooking task and go through the same native mesh
  ownership path. The file format and trust requirements are recorded in
  [ADR 0015](adr/0015-persistent-cooked-meshes.md). Triangle meshes and height fields
  can carry material indices and height fields holes; the backend records each mesh's
  highest index to validate `ColliderMaterials` ([ADR 0019](adr/0019-material-slots-and-holes.md)).

## Platform support

| Tier | Platform | GPU |
|---|---|---|
| 1 (CI-tested) | Linux x86_64, Windows x86_64 (MSVC) | `gpu` feature built in CI, run on a self-hosted or manual runner |
| 2 (builds) | Linux aarch64 | Same as upstream |
| 3 (best effort) | macOS | CPU only |

PhysX is built with precise floating-point math on every platform (it defaults to
`/fp:fast` on Windows), so that tier-1 platforms produce the same simulation.
