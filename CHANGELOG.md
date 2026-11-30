## Unreleased

## 0.10.0-alpha.4 - Bevy 0.20 - 2026-11-30

This alpha fixes cloth, soft bodies and particles from `0.10.0-alpha.3` and marks
public types that may grow as `#[non_exhaustive]`, which is a breaking change for
exhaustive matches and patterns. Native Windows GPU runs are still to be checked
before `0.10.0`.

### Changed

- **Breaking:** public enums that may gain variants and structs that only the plugin
  fills are `#[non_exhaustive]`, so they can grow without breaking changes after
  `0.10.0`. Matches on these enums need a wildcard arm, and patterns on these structs
  need `..`.
  - Enums: `PhysicsSystems`, `MeshCookingError`, `ColliderMeshKind`, `PinTarget`,
    `ParticleKind`, `ArticulationJointKind`, `BroadPhase`, `ForceFieldKind`,
    `CharacterShape`, `Solver` and `GpuReadback`.
  - Structs: `PhysicsStats`, `RayHit`, `ShapeHit`, `ClosestPoint`, `Penetration`,
    `CharacterHit`, `CharacterControllerOutput`, `ContactPoint`, `VehicleState`,
    `VehicleWheelState`, `JointForce`, `ArticulationJointState` and `ComputedMass`.
- Bridge ABI 27: `bpx_cloth_pin` and `bpx_soft_body_pin` take the body's current
  pose, and cloth rejects vertices that belong to no triangle.
- Granular and fluid particles find their neighbors a little before they touch, as
  in the PhysX fluid sample, so fast particles do not pass into each other.
- `ParticleSpawner::spawn_block` skips a block of more particles than the largest
  capacity (16777216), with a warning, instead of running out of memory.

### Fixed

- Pins of `Cloth` and `SoftBody` to a body follow entity mapping, so they point at the
  right body after scene loading or entity cloning.
- In Direct GPU scenes, a pin to a body that had moved held the vertices where the body
  started.
- Changing the `Mesh3d` of a cloth or soft body to a mesh that cannot be built no
  longer puts the old mesh back and simulates it again; the entity keeps the new mesh
  and its `PhysicsError`.
- Cloth from a mesh with vertices that no triangle uses, or that only collapsed
  triangles use, no longer gets vertices without mass that turn the simulation into
  NaN. Such vertices follow a vertex they collapsed with, or are not simulated.
- Removing `CollisionLayers` from `Cloth`, `SoftBody` or `Particles` restores the
  default layers.
- Cloth, soft bodies and particles never ask for sensor or contact reports, which
  could name an unrelated entity. PhysX 5.13 did not report such pairs in our tests.
- A failed allocation of pinned memory for cloth is reported as a creation failure
  instead of crashing, and a soft body checks all of its buffers.
- A particle system that failed to join the scene no longer reports a spurious PhysX
  error while it is cleaned up.
- Reading cloth, soft bodies and particles back reuses its buffers, so particles no
  longer allocate and zero their whole capacity every step.

## 0.10.0-alpha.3 - Bevy 0.20 - 2026-11-30

This alpha adds Phase 8 of the [roadmap](docs/roadmap.md): convex decomposition, SDF
colliders for dynamic bodies, and the GPU-only cloth, particles and soft bodies. The
GPU features and the CUDA suite pass on Linux; native Windows GPU runs are still to
be checked before `0.10.0`.

### Added

- `ColliderConstructor::ConvexDecomposition`, behind the new optional
  `convex-decomposition` feature: splits a concave render mesh into convex hulls with
  V-HACD from `parry3d`, on a background thread, and spawns them as child colliders
  marked `ConvexDecompositionPart`. Dynamic bodies keep their holes and hollows.
  `ColliderMesh::convex_decomposition` returns the hulls for offline pipelines
  ([ADR 0021](docs/adr/0021-convex-decomposition-with-parry.md)).
- Signed distance fields for triangle meshes: `ColliderMesh::with_sdf(spacing)` and
  `ColliderConstructor::SdfTriangles`. Dynamic bodies may use such meshes, which
  collide as solids and get a mass, in CPU and GPU scenes. Seams of render meshes are
  welded before cooking. In CPU scenes they do not collide with height fields, which
  is logged once ([ADR 0022](docs/adr/0022-sdf-triangle-meshes.md)). The
  `sdf_colliders` example drops rings over pegs.
- `Cloth`: simulates a render mesh as cloth on the GPU, with `ClothMaterial`, pins to
  the world or to bodies (`DeformablePin`, `PinTarget`), self-collision and
  `CollisionLayers`. The mesh follows the simulation after every step. Cloth needs
  the `gpu` feature and a CUDA scene; elsewhere the entity gets a `PhysicsError`
  ([ADR 0023](docs/adr/0023-gpu-only-features.md)). The `cloth` example shows a
  tablecloth, a hammock and a curtain on a moving rail.
- `Particles`: fluid and granular PBD particles on the GPU, which push and carry
  bodies. `ParticleSpawner` adds or clears particles, `ParticleState` holds their
  positions and velocities after each step, and `ParticleBounds` removes the ones
  that leave a box. `ParticleMaterial::WATER` and `SAND` are the defaults of
  `Particles::fluid` and `Particles::granular`
  ([ADR 0024](docs/adr/0024-pbd-particles.md)). The `particles` example fills a tank
  with floating crates and pours a pile of sand.
- `SoftBody`: simulates a closed render mesh as a soft body on the GPU, with
  `SoftBodyMaterial`, a resolution for its simulation mesh, and pins shared with
  cloth. Its tetrahedron meshes are cooked on a background thread, and the render
  mesh follows the collision mesh after every step
  ([ADR 0025](docs/adr/0025-soft-bodies.md)). The `soft_bodies` example rolls jelly
  down a ramp, drops crates on a pillow and hangs a jelly from a beam.

### Changed

- `ColliderConstructor` is `#[non_exhaustive]` and no longer implements `Eq`.
- The bridge ABI is 26 (was 22): `bpx_cook_triangle_mesh` takes an SDF spacing;
  `bpx_mesh_has_sdf`, `bpx_cook_soft_body`, the `bpx_cloth_*`, `bpx_particles_*` and
  `bpx_soft_body_*` functions are new, and `BpxObjectCounts` counts cloths, particle
  systems and soft bodies, with their pins and materials.

## 0.10.0-alpha.2 - Bevy 0.20 - 2026-11-30

This alpha adds Phases 6 and 7 of the [roadmap](docs/roadmap.md): parity with mature
PhysX integrations, and the conveniences Bevy users expect from Avian. The
[gap analysis](docs/gap-analysis.md) lists what was compared and what is left out on
purpose. GPU simulation of the new features has not been tested yet.

### Added

 - `TransformInterpolation`: smooths the rendered motion of a body between fixed
   physics steps; the examples enable it for dynamic bodies
 - `Collider::cylinder` and `Collider::cone`, exact PhysX convex-core shapes
 - `RigidBodyDisabled` takes a body out of the simulation, queries and events
   without despawning it, and `ColliderDisabled` does the same for a collider
 - `QueryOnly` and `ExcludeFromQueries` colliders
 - `ColliderOffsets` for per-collider contact and rest offsets
 - `SolverIterations`, `MaxDepenetrationSpeed` and `MaxContactImpulse`
 - dynamic bodies spawned with `Sleeping` start asleep
 - `PhysicsPlugin::bounce_threshold` and `PhysicsPlugin::pcm`
 - `SpatialQuery::cast_shapes` and `SpatialQuery::overlaps` for batches,
   `colliders_containing_point`, `closest_point`, `penetration` and
   `cast_ray_predicate`
 - `face_index` in `RayHit` and `ShapeHit`, `barycentric` in `RayHit`, and
   `QueryFilter::any_hit`
 - `PhysicsPickingPlugin`, a `bevy_picking` backend for colliders, behind the new
   `picking` feature; the `raycast` example uses it
 - material indices on triangle meshes and height fields
   (`ColliderMesh::with_material_indices`), `ColliderMaterials` slots that they
   select, height-field holes (`ColliderMesh::HOLE`), and `material_index` in
   `RayHit` and `ShapeHit`
 - `apply_impulse_at_point`, `apply_force` and `apply_force_at_point` commands; the
   forces act for the next physics step only
 - soft joint limits: `JointLimit::with_spring` on revolute, prismatic and D6 joints;
   the `ragdoll` example uses soft swing limits
 - `ComputedMass`, maintained by physics on bodies and articulation links: the mass,
   center of mass and principal inertia that PhysX simulates with
 - `ColliderConstructorHierarchy` builds colliders for every render mesh in a
   hierarchy, such as a glTF scene, with per-name overrides; meshes under a dynamic
   body get convex hulls instead of triangle meshes
 - `ForceField` on a sensor pushes the dynamic bodies inside it with a directional,
   point, drag or damping field, and the `force_fields` example shows them
 - `PhysicsAggregate` puts the bodies of a hierarchy into one PhysX aggregate, with or
   without collisions between them, and the `ragdoll` example uses it
 - `JointCollision` lets the bodies of a joint collide, and `JointForce` reports the
   force and torque a joint applied in the last step
 - articulation joints have per-axis `armature`, `friction` (`JointFriction`) and
   `max_velocity`; `ArticulationJointState` reports the `force` and `torque` through
   the link's joint; `ArticulationMimicJoint` couples two joint axes
 - character controllers report their `hits` and `ground` with entities, push
   dynamic bodies with `push_force`, can be boxes (`CharacterShape`,
   `CharacterController::cuboid`), have an `up` direction and a `min_move_distance`,
   and collide with cylinders and cones

### Changed

 - `RayHit` and `ShapeHit` have new public fields
 - `CharacterController::radius` and `cylinder_height` moved into `shape`; use
   `CharacterController::capsule`. `CharacterControllerOutput` is no longer `Copy`
 - `PhysicsPlugin` has two new public fields; construct it with `..default()`
 - the bridge ABI is 22 (was 14), and the `bevy_physx5_sys` bindings changed with it
 - `JointLimit` has a new public field, `spring`; construct it with `JointLimit::new`
 - `ArticulationJoint` and `ArticulationJointState` have new public fields; construct
   them with `..default()`
 - an articulation wakes up when it returns to the scene after a topology change
 - the cooked mesh file format is version 2, which adds height-field materials;
   version 1 files still load

### Fixed

 - creating or removing a joint between two touching bodies now starts or stops
   their contacts at once; PhysX does not refilter an existing contact pair
 - creating or releasing character controllers on several threads at once could
   corrupt the PhysX foundation's reference count, after which PhysX could not be
   initialized again

## 0.10.0-alpha.1 - Bevy 0.20 - 2026-11-29

The crate is renamed to `bevy_physx5` and rewritten from scratch. The 0.9.0 code is kept
in `legacy/` as a porting reference. See the [migration guide](docs/migration-0.9.md)
and [roadmap](docs/roadmap.md).

### Added

 - Cargo workspace with `bevy_physx5` (plugin) and `bevy_physx5_sys` (FFI)
 - NVIDIA PhysX SDK 5.13.0, vendored and built from source with CMake; no
   `physx-sys`, packman or libclang needed
 - a C++ bridge with a C ABI, in which PhysX errors are queued and drained by Rust
   instead of running Rust code inside PhysX callbacks
 - `PhysicsPlugin`: creates a PhysX scene and steps it in `FixedPostUpdate`, with the
   `PhysicsSchedule` and the ordered `PhysicsSystems` sets
 - `Gravity` and `PhysicsStats` resources
 - optional `GpuReadback::Direct` for bulk CUDA rigid-body pose and velocity
   readback, with the selected mode reported by `PhysicsStats::direct_gpu_active`
 - PhysX error and warning reports forwarded to `log` under the `physx` target
 - headless integration tests, a leak test, and CI with sanitizers
 - `RigidBody` (dynamic, kinematic, static) with `LinearVelocity` and
   `AngularVelocity`; changing `Transform` teleports or moves a body, and bodies may
   have parents
 - `Collider` (sphere, cuboid, capsule, half-space) on the body or on its descendants
   for compound shapes; a collider without a body is static; entity scale is baked
   into the shape
 - `PhysicsMaterial` (friction, restitution, combine modes), `DefaultMaterial`, and
   `ColliderDensity` for mass computation
 - `ColliderOf` and `PhysicsError` components maintained by physics; invalid input
   is reported and never panics
 - `Mass`, `CenterOfMass` and `AngularInertia` overrides of the computed mass
 - `LinearDamping`, `AngularDamping`, `MaxLinearSpeed`, `MaxAngularSpeed`,
   `LockedAxes`, `Ccd`, `GravityScale` and `SleepThreshold`
 - `ConstantForce` and `ConstantTorque`, and the `PhysicsEntityCommands` extension
   with `apply_impulse`, `apply_angular_impulse`, `wake_up` and `put_to_sleep`
 - the `Sleeping` marker, maintained from PhysX sleep notifications
 - kinematic bodies move by their `LinearVelocity` and `AngularVelocity`
 - `PhysicsDebugPlugin` (feature `debug-render`): draws PhysX's debug visualization
   with gizmos, configured through the `PhysicsGizmos` gizmo group
 - `PhysicsDiagnosticsPlugin`, and step and schedule times in `PhysicsStats`
 - examples (`getting_started`, `cube_stacks`, `kinematic`, `mass`, `damping`,
   `restitution`, `fixed_timestep`) and a synchronization benchmark
 - `CollisionLayers` with `LayerMask` and the `PhysicsLayer` trait, applied by the
   filter shader and changeable at runtime
 - `Sensor` colliders, which report `SensorEntered` and `SensorExited`
 - opt-in `CollisionEvents` (`CollisionStarted`, `CollisionEnded`) and
   `ReportContacts` (`ContactsReported` with points and impulses), sent as messages
   and as entity events for observers; `CollidingEntities`
 - `SpeculativeCcd`
 - the `detect_contacts` example
 - `SpatialQuery` with `cast_ray`, `ray_hits`, batched `cast_rays`, `cast_shape` and
   `overlap`, filtered by `QueryFilter` (layer mask, excluded colliders or bodies,
   static or dynamic bodies)
 - the `raycast` example
 - mesh colliders: the `ColliderMesh` asset (convex hulls, triangle meshes, height
   fields), cooked in the background and used through `Collider::Mesh`, and
   `ColliderConstructor` for colliders from render meshes; needs `AssetPlugin`
 - the `mesh_colliders` example
 - `FixedJoint` to lock two rigid bodies at their local frames, with optional force
   and torque break thresholds and a `JointBroken` message and observer event
 - `RevoluteJoint`, `PrismaticJoint`, `SphericalJoint`, `DistanceJoint` and
   `D6Joint` with motion limits, native drives where supported, and the same break
   thresholds and events as fixed joints
 - reduced-coordinate `Articulation` trees with incremental link changes, fixed,
   revolute, prismatic and spherical joints, per-axis drives and joint-state read-back
 - `articulation` and `test_articulation_drives` examples
 - optional `gpu` feature for CUDA dynamics and broad phase, with `GpuMode` scene
   selection, CPU fallback and `PhysicsStats::gpu_active`
 - upright capsule `CharacterController` with one-shot world-space movement
   commands, collision layers, movement results and a keyboard-controlled example
 - Vehicle2 `Vehicle` with four-wheel raycast suspension, direct drive, steering,
   braking, and local wheel poses for rendering
 - `CollisionExclusions` for collider and body pairs, including sensor overlaps
 - `ContactModification` for friction, restitution and one-way contacts, with a
   `contact_rules` example
 - `omni-pvd` feature and `PhysicsPlugin::omni_pvd_capture` for offline PhysX
   inspection from a recorded `.ovd` file
 - Offline cooking and serialization of convex, triangle and height-field
   colliders through `CookedColliderMesh`, with compatibility checks on load
 - Documentation for public plugin items and CI semver checks against release tags

### Changed

 - updated Bevy to 0.20
 - `Collider` is no longer `Copy`, since `Collider::Mesh` holds an asset handle
 - license is now `MIT OR Apache-2.0` (the inherited code stays available under MIT)
 - PhysX is built with precise floating-point math on Windows too, so Windows and
   Linux simulate alike

### Fixed

 - Windows GPU module paths use the separators expected by the PhysX DLL loader
 - source builds link libraries and load a GPU module from the selected
   `PHYSX5_CONFIG` when other configurations also exist
 - damping and speed limits now apply to articulation links
 - the articulation chain example uses damping to prevent numerical instability

### Removed

 - the legacy plugin group, native ECS handles, raw scene callbacks and custom
   `TimestepMode`. See the [migration guide](docs/migration-0.9.md) for replacements

## 0.9.0 - bevy 0.17 - 2025-10-12

### Changed

 - updated Bevy to 0.17
 - changed Rust edition to 2024

## 0.8.0 - bevy 0.16 - 2025-05-15

### Changed

 - updated Bevy to 0.16

## 0.7.0 - bevy 0.15 - 2024-12-16

### Changed

 - updated Bevy to 0.15
 - disabled bevy's default-features, enabling only features this crate needs

## 0.6.0 - bevy 0.14 - 2024-07-07

### Added

 - added functions to create geometry from bevy mesh, [#8](https://github.com/rlidwka/bevy_mod_physx/pull/8)

### Changed

 - updated Bevy to 0.14

## 0.5.0 - bevy 0.13 - 2024-03-03

### Changed

 - updated Bevy to 0.13

## 0.4.1 - bevy 0.12 - 2024-03-02

### Fixed

 - fixed null pointer handling in debug visualization (it now crashes as debug assertion in newer Rust versions)

## 0.4.0 - bevy 0.12 - 2023-11-17

### Changed

 - updated Bevy to 0.12

## 0.3.2 - bevy 0.11 - 2023-11-17

### Added

 - added `lock_flags` plugin (`RigidDynamicLockFlags`)

## 0.3.1 - bevy 0.11 - 2023-10-13

### Fixed

 - updated physx-rs to newer version, removed workarounds for now fixed issues there

## 0.3.0 - bevy 0.11 - 2023-08-07

### Added

 - added default material as an argument for `PhysicsCore` plugin
 - added articulation joint velocity and position sync

### Changed

 - crate structure has been reworked, so many structs are moved to different places
   - `bevy_mod_physx::SceneDescriptor` -> `bevy_mod_physx::core::scene::SceneDescriptor`
   - `bevy_mod_physx::components::Geometry` -> `bevy_mod_physx::core::geometry::Geometry`
   - `bevy_mod_physx::callbacks::OnAdvance` -> `bevy_mod_physx::types::OnAdvance`
   - `bevy_mod_physx::plugins::Velocity` -> `bevy_mod_physx::plugins::velocity::Velocity`
   - etc.
 - visual debugger is disabled by default, add plugin `PhysicsCore::new().with_pvd()` to enable
 - in articulations, `drive_xxx` is renamed to simply `xxx` (e.g. `drive_swing1` -> `swing1`)

### Fixed

 - changing Transform of an articulation root now correctly syncs to physx
 - fixed API for scaling an existing convex mesh

## 0.2.1 - bevy 0.11 - 2023-07-26

### Fixed

 - fix PhysX warning when using Velocity plugin with kinematic bodies

## 0.2.0 - bevy 0.11 - 2023-07-23

Initial release.

## 0.1.0 - bevy 0.10 - 2023-03-14

This is a different crate, which is now deprecated.

See [MasterOfMarkets/bevy_mod_physx](https://github.com/MasterOfMarkets/bevy_mod_physx) for details.
