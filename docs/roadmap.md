# Roadmap

Phases describe the implementation order. Record remaining platform verification
with the phase that introduced the feature. Tag a pre-release once the work for
that milestone reaches its exit criteria. The target design is in
[architecture.md](architecture.md).

## Phase 0: Foundations

- Convert the repository to a Cargo workspace: `crates/bevy_physx5`,
  `crates/bevy_physx5_sys`, plus examples and benches.
- `bevy_physx5_sys`: the newest SDK release vendored and pinned (ADR 0004), a CMake
  build with static libraries on Linux and Windows, a prebuilt-SDK override, and a
  minimal bridge (foundation, physics, scene, error callback, allocator, dispatcher).
- CI: fmt, clippy (`-D warnings`), tests and docs on Linux and Windows, plus an
  ASan/LSan job on Linux. Update the action versions and add a cache.
- Add the test harness: a headless `App` stepped manually, with helpers for "spawn,
  step N times, assert".
- **Exit:** an empty scene steps headlessly in CI on both tier-1 platforms with no
  leaks reported.
- **Status (2026-11-28): done.** The first CI run on `master` passed on Linux and
  Windows (debug and release), on the MSRV, and under ASan/LSan.

## Phase 1: Core rigid bodies (MVP)

- Port to Bevy 0.20, with the ECS data model and lifecycle from ADR 0002.
- Bodies (dynamic, kinematic, static), primitive colliders, materials, mass, the
  velocity components, forces and impulses, damping, locked axes, sleep, and scale
  support.
- The fixed-timestep pipeline from ADR 0003 with active-actor read-back.
- Gizmo debug render, and basic diagnostics.
- Port the examples (getting started, cube stacks, kinematic, mass, damping,
  restitution, fixed timestep).
- **Exit:** examples run on Bevy 0.20, integration tests cover spawn, despawn, type
  change and parenting, and the leak test is green. A benchmark shows sync cost scaling
  with active bodies.
- **Status (2026-11-28): done.** 1a: bodies, the primitive colliders (sphere, cuboid,
  capsule, half-space), materials, density-based mass, velocities, scale, hierarchy
  and the lifecycle from ADR 0005, with read-back of active actors. 1b: mass
  overrides, damping, speed limits, locked axes, gravity scale, constant forces,
  impulses, swept CCD, sleep, and kinematic velocities. 1c: the gizmo debug render,
  `PhysicsDiagnosticsPlugin`, the seven examples in `examples/`, and `benches/sync.rs`.
  With 10,000 bodies, sync time grows from 0.07 ms to 0.82 ms per step as active
  bodies grow from 100 to 10,000. Each sleeping body adds about 6 ns of change
  detection.

## Phase 2: Interaction

- Contact and trigger events (`Message`s and observers), collision layers in the C++
  filter shader (which exists since Phase 1), and contact points on request.
- `SpatialQuery`: raycast, shape cast, overlap and batched queries.
- Mesh colliders (convex, triangle, height field) with async cooking and the
  `ColliderMesh` asset.
- Speculative CCD (swept CCD exists since Phase 1).
- **Exit:** a safe event and query API with no raw pointers in examples. The ported
  `detect_contacts` and `raycast` examples work, and the tests cover filtering.
- **Status (2026-11-28): done.** 2a: collision layers, sensors, collision events and
  contact reports (ADR 0006), speculative CCD, and the `detect_contacts` example. 2b:
  `SpatialQuery` with ray casts, batched ray casts, shape casts and overlaps, and the
  `raycast` example. 2c: the `ColliderMesh` asset with convex hulls, triangle meshes
  and height fields cooked in the background (ADR 0007), `ColliderConstructor`, and
  the `mesh_colliders` example.

## Phase 3: Constraints and articulated bodies

- Joints: fixed, revolute, prismatic, spherical, distance and D6, with limits, drives
  and breakage events.
- Reduced-coordinate articulations through relationships, with incremental link
  addition, drives, joint state and correct release (fixes the inherited leak).
- **Exit:** the articulation examples are ported, and joint and articulation
  lifecycle tests pass with no leaks.
- **Implementation status (2026-11-29): complete.** All six rigid-body joint types
  support local frames, break thresholds and breakage events. Reduced-coordinate
  articulation trees support incremental link changes, drives and joint-state
  read-back. The `articulation` and `test_articulation_drives` examples are ported.
  Headless tests check the native joint, articulation and shape counts during
  removal, replacement and shutdown.

## Phase 4: GPU acceleration

- The `gpu` feature builds the loadable PhysX GPU module from source with CUDA.
  `GpuMode` controls use at runtime, with fallback to CPU
  ([ADR 0009](adr/0009-loadable-physx-gpu.md)).
- GPU dynamics and the GPU broad phase. Opt-in Direct GPU API bulk readback for
  large rigid-body scenes ([ADR 0010](adr/0010-direct-gpu-readback.md)).
- A benchmark suite comparing CPU and GPU at 10k–100k bodies.
- **Exit:** the GPU path passes the same integration tests as the CPU path on a CUDA
  machine. The benchmarks are published.
- **Status (2026-11-29): in progress.** The optional build and GPU scene selection
  work on Linux. The ECS integration suite passed with GPU simulation required
  on an RTX 5060 Ti. Dedicated Direct GPU tests cover bulk readback, actor changes
  and teardown. [CPU and CUDA measurements](gpu-benchmark.md) cover 10,000 to
  100,000 active bodies. `scripts/test-gpu.sh` runs the fallback, standard CUDA
  and Direct GPU checks from Windows Git Bash or Linux. A native Windows
  build and runtime test with a CUDA device are pending.

## Phase 5: Gameplay features and API hardening

- Character controller (PxController), and the Vehicle2 SDK.
- Overlapped simulation (async step) and a dispatcher on Bevy's task pool, if the
  measurements justify them.
- Contact modification and explicit collider/body pair exclusions.
- OmniPVD support, serialization of cooked meshes, a migration guide from
  `bevy_mod_physx` 0.9, and an API review.
- **Exit:** a 0.x release with documented public items, gameplay examples, and
  semver checks (`cargo-semver-checks`).
- **Status (2026-11-29): in progress.** Capsule character controllers support
  command-driven movement, collision layers, and collision results. The
  `character_controller` example demonstrates input, gravity and jumping.
  The `vehicle` example exercises four-wheel Vehicle2 direct drive, steering,
  braking and raycast suspension on CPU and standard CUDA scenes.
  The `contact_rules` example compares one-way and solid platforms and pair
  exclusions. Tests cover runtime rule changes, sensors, material overrides and
  swept CCD on CPU and standard CUDA, plus pair exclusions with Direct GPU.
  The optional `omni-pvd` feature records scenes to an `.ovd` file from startup.
  The `articulation` example can record a swinging chain for inspection.
  `CookedColliderMesh` lets an asset build persist convex, triangle and height-field
  data and install it in Bevy without runtime cooking.
  The [0.9 migration guide](migration-0.9.md) maps the legacy API to the current
  plugin and documents the behavior changes and gaps.
  Public plugin items are documented. The
  [API job](api-compatibility.md) builds the docs and checks both crates against
  release tags. The first tag without a pre-release suffix establishes the
  automatic semver baseline. `0.10.0-alpha.2` ships Phases 6 and 7,
  `0.10.0-alpha.3` Phase 8, and `0.10.0-alpha.4` fixes to the Phase 8 GPU features;
  `0.10.0` follows once the GPU path passes on native Windows as it does on Linux,
  and the public API has been reviewed.

## Phase 6: Parity with mature integrations

A comparison with the O3DE PhysX gem and the PhysX SDK found gaps that common games
need. [gap-analysis.md](gap-analysis.md) lists them with their sources and
priorities.

- **6a.** The gap analysis and this phase.
- **6b.** Transform interpolation between fixed steps (`TransformInterpolation`),
  which `architecture.md` already describes.
- **6c.** Colliders, bodies and scene settings: contact and rest offsets, disabled and
  query-only colliders, disabled bodies, starting asleep, solver iterations, maximum
  depenetration speed and contact impulse, cylinder and cone primitives, the bounce
  threshold and the PCM switch.
- **6d.** Queries: batched shape casts and overlaps, face indices and barycentric
  coordinates in hits, any-hit mode, closest point, point containment, penetration
  depth, a Rust predicate filter and a `bevy_picking` backend.
- **6e.** Character controller: hit reports with entities, pushing dynamic bodies, a
  box shape, an up direction, ground detection, minimum move distance, maximum speed,
  and collision with cylinder and cone colliders.
- **6f.** Several materials per triangle mesh or height field, and height-field
  holes.
- **6g.** Joints and articulations: collision between jointed bodies, joint force
  read-back, articulation joint friction, armature and maximum velocity, incoming
  joint forces and mimic joints.
- **6h.** Aggregates (`PxAggregate`) and a ragdoll example.
- **6i.** Force fields on sensors: directional, point, drag and damping.
- **Exit:** every gap marked for Phase 6 in the gap analysis is closed or moved to
  Later with a reason. Each increment has headless tests, and lifecycle changes have
  leak checks.
- **Status (2026-11-30): done.** 6a to 6i are done. Asynchronous queries moved
  to Later: queries are read-only and already run in parallel systems. A maximum
  character speed is not added, because game code supplies the displacement
  ([ADR 0018](adr/0018-character-hits-and-companions.md)).

## Phase 7: Bevy ergonomics

The [review after Phase 6](gap-analysis.md#review-after-phase-6-2026-11-30) found
the gaps that Bevy users coming from Avian will notice first. It also lists what is
deliberately not planned, and why.

- **7a.** Colliders for a whole spawned scene from one component, for glTF levels.
  Dynamic bodies get convex hulls, because PhysX rejects triangle meshes on them;
  unsupported meshes log and are skipped.
- **7b.** Forces and impulses at a world point and read-back of the computed mass
  properties. Both need the bridge, which did not report the center of mass.
  Colliders from Bevy primitives already existed (`impl From<Cuboid> for Collider`).
- **7c.** Soft joint limits on revolute, prismatic and D6 joints. Spherical-joint
  cones stay hard, and limit restitution is not offered; the gap analysis says why.
- **Exit:** each increment has headless tests; the ragdoll example uses soft limits.
- **Status (2026-11-30): done.** 7a to 7c are done.

## Phase 8: Convex decomposition and GPU deformables

The [review of the Later items](gap-analysis.md#later-items-reviewed-2026-11-30)
kept these and gives the reasons for everything it dropped. Cloth, particles and soft
bodies need the PhysX GPU module and a CUDA device. Their GPU tests
are ignored by default and run with `scripts/test-gpu.sh`; CI tests the error paths
of CPU scenes.

- **8a.** Convex decomposition with V-HACD from `parry3d`, behind the
  `convex-decomposition` feature ([ADR 0021](adr/0021-convex-decomposition-with-parry.md)).
  `ColliderConstructor::ConvexDecomposition` runs on a background thread and spawns
  one child collider per hull. No FFI.
- **8b.** SDF triangle-mesh colliders, which dynamic bodies may use
  ([ADR 0022](adr/0022-sdf-triangle-meshes.md)). Contrary to the PhysX header, they
  also work in CPU scenes, so CI tests them; only height fields do not collide with
  them on the CPU.
- **8c.** The policy for GPU-only features ([ADR 0023](adr/0023-gpu-only-features.md)),
  and cloth (`PxDeformableSurface`) from a render mesh, with pins to bodies or the
  world and read-back into the mesh after every step. It also works in Direct GPU
  scenes.
- **8d.** PBD particles (fluid and granular) with read-back of positions
  ([ADR 0024](adr/0024-pbd-particles.md)): one system per entity, a spawn queue,
  bounds that remove particles, and two-way coupling with bodies.
- **8e.** Soft bodies (`PxDeformableVolume`) from a closed render mesh, which follows
  the collision mesh it is embedded in ([ADR 0025](adr/0025-soft-bodies.md)). The
  tetrahedra are cooked on a background thread; pins and the plugin's systems are
  shared with cloth.
- **Exit:** each increment has CPU error-path tests in CI, ignored GPU tests with leak
  checks, and an example.
- **Status (2026-11-30): done.**

## Later and research

Nothing is planned beyond Phase 8. The [gap analysis](gap-analysis.md#later-items-reviewed-2026-11-30)
lists what was left out and why.

## Ongoing policy

- Track the latest Bevy release. Each Bevy minor version gets a crate minor version.
- Stay in the 0.x series while usage in real projects informs the public API.
  Evaluate a 1.0 release once that experience supports a stable API commitment.
- Upgrade PhysX at least once per Bevy cycle, as a separate pull request that changes
  only the vendored SDK and the bridge.
- Keep `CHANGELOG.md` up to date in every user-visible change.

## Decisions (2026-11-28)

1. **Crate name.** We publish as **`bevy_physx5`**, with the FFI crate named
   **`bevy_physx5_sys`**. `bevy_mod_physx` belongs to the upstream author, and
   `bevy_physx` is reserved on crates.io by the Bevy project. Both new names were free
   on 2026-11-28. The rename (package, lib name, example imports, repository URLs)
   happens in Phase 0 together with the workspace conversion.
2. **License.** `MIT OR Apache-2.0`. See [licensing.md](licensing.md).
3. **PhysX version.** PhysX has no LTS line. NVIDIA ships 5.x minor releases every few
   weeks to months, with deprecations removed along the way (5.12 removed the separate
   `PhysXCooking` library and several deprecated APIs). We have no users to keep
   compatible yet, so we start on the **newest SDK release**: **5.13.0**, the
   `physx/` tree at tag `ovphysx-0.8.0`. If it does not build standalone, fall back
   to **5.9.1** (tag `110.3-omni-and-physx-5.9.1`), the newest standalone SDK tag.
   After that, follow the upgrade policy above. *Outcome:* the CPU build works
   standalone with plain CMake and no packman (ADR 0004), so 5.13.0 stays. The
   GPU-from-source build is checked in Phase 4.
4. **MSRV.** Follow Bevy's MSRV.
