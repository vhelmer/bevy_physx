# Gap analysis against mature PhysX integrations

Date: 2026-11-29. Baseline: `0.10.0-alpha.1` (commit `730d0d0`), the end of Phases 0–5.

This is a dated snapshot. It records what the plugin lacks compared with mature PhysX
integrations, so that the gaps are planned instead of forgotten. Phase 6 of the
[roadmap](roadmap.md) tracks the work. Update the status column as increments land.

## Method

- **O3DE.** The PhysX gem (`Gems/PhysX`, branch `development`) and the engine-neutral
  physics API it implements (`Code/Framework/AzFramework/AzFramework/Physics`). It is
  the most complete open-source PhysX 5 integration in a general-purpose engine. We
  compared configuration structures, component APIs, scene queries, characters,
  joints and articulations.
- **PhysX SDK 5.13.** The vendored headers, checked against the bridge
  (`bpx_bridge.h`, `bridge.cpp`) for SDK features that we do not use.
- **Avian.** Not a PhysX integration, but the reference Bevy users compare us with.
  It sets expectations for Bevy idioms such as transform interpolation and disabled
  bodies.

Editor tooling (component modes, asset builders, camera collision) is out of scope,
because Bevy exposes components through `Reflect` and inspectors.

## Where we are ahead of O3DE

- GPU dynamics and broad phase, and Direct GPU bulk readback (ADR 0009, ADR 0010).
- Vehicle2 direct-drive vehicles (ADR 0012). The O3DE PhysX gem has no vehicles.
- Native contact modification, one-way contacts and explicit pair exclusions
  (ADR 0013).
- Speculative CCD, OmniPVD file capture, and persistent cooked meshes (ADR 0014,
  ADR 0015).
- Mesh colliders cooked in the background as Bevy assets (ADR 0007).

## Gaps

Priority: **high** means common games need it; **medium** means many games need it
or it is a notable difference from O3DE; **low** means it is useful but optional.

| Area | Gap | Reference | Priority | Increment |
|---|---|---|---|---|
| Rendering | Transform interpolation between fixed steps. `architecture.md` describes `TransformInterpolation`, but it is not implemented. | O3DE `m_interpolateMotion`, Avian | high | 6b (done) |
| Colliders | Per-collider contact and rest offsets | O3DE `ColliderConfiguration` | high | 6c (done) |
| Colliders | Simulation-only and query-only colliders; disabling a collider without removing it | O3DE `m_isSimulated`, `m_isInSceneQueries`; Avian `ColliderDisabled` | high | 6c (done) |
| Bodies | Disabling a body without despawning it; starting asleep | O3DE `SetSimulationEnabled`, `m_startAsleep`; Avian `RigidBodyDisabled` | high | 6c (done) |
| Bodies | Solver iteration counts, max depenetration velocity, max contact impulse | O3DE `setSolverIterationCounts`; PhysX SDK | high | 6c (done) |
| Colliders | Cylinder and cone primitives (now only through `ColliderMesh`) | O3DE `ShapeType::Cylinder`; PhysX `PxConvexCoreGeometry` | high | 6c (done) |
| Scene | Bounce threshold velocity and the PCM switch | O3DE `SceneConfiguration` | medium | 6c (done) |
| Queries | Batched shape casts and overlaps; asynchronous queries (moved to Later: queries are read-only and run in parallel systems) | O3DE `QuerySceneBatch`, `QuerySceneAsyncBatch` | medium | 6d (done) |
| Queries | Face index and barycentric coordinates in hits; any-hit mode | O3DE `HitFlags` | medium | 6d (done) |
| Queries | Closest point, point containment and penetration depth | PhysX `PxGeometryQuery`; Avian `project_point` | medium | 6d (done) |
| Queries | A Rust predicate filter (promised by `architecture.md`) | O3DE filter callback | medium | 6d (done) |
| Queries | A `bevy_picking` backend | Avian | medium | 6d (done) |
| Characters | Hit reports with the entities touched; pushing dynamic bodies | O3DE `onShapeHit` | medium | 6e (done) |
| Characters | Box controller, up direction, minimum move distance, maximum speed (not needed: game code supplies the displacement), ground detection | O3DE `Character`, `CharacterGameplayComponent` | medium | 6e (done) |
| Characters | Collision with cylinder and cone colliders, which the PhysX controller ignores (`PxConvexCoreGeometry`) | PhysX CCT | high | 6e (done) |
| Meshes | Several materials per triangle mesh or height field; height-field holes | O3DE material slots, per-sample height-field materials | high | 6f (done) |
| Joints | Collision between jointed bodies; joint force read-back | PhysX `eCOLLISION_ENABLED`, `PxConstraint::getForce` | medium | 6g (done) |
| Articulations | Joint friction, armature and maximum joint velocity; incoming joint force (O3DE force sensors); mimic joints | O3DE `ArticulationLinkConfiguration`, sensors; PhysX `PxArticulationMimicJoint` | medium | 6g (done) |
| Characters | Ragdolls, and `PxAggregate` for groups of bodies | O3DE `Ragdoll`, `RagdollComponent` | medium | 6h (done) |
| Gameplay | Force regions (directional, point, drag, damping) and wind | O3DE `ForceRegion`, `WindProvider` | medium | 6i (done; wind is a large directional field) |

## Review after Phase 6 (2026-11-30)

A second pass against O3DE and Avian, at commit `b018e79`, after Phase 6. Physics
coverage now matches the O3DE PhysX gem. The remaining gaps are mostly ergonomics
that Bevy users expect from Avian.

| Area | Gap | Reference | Priority | Increment |
|---|---|---|---|---|
| Colliders | Colliders for a whole spawned scene, such as a glTF level, from one component | Avian `ColliderConstructorHierarchy` | high | 7a (done) |
| Dynamics | Forces and impulses at a world point | Avian `apply_impulse_at_point`; PhysX `PxRigidBodyExt::addForceAtPos` | high | 7b (done) |
| Dynamics | Reading the mass, centre of mass and inertia that PhysX computed from density | Avian `ComputedMass`, `ComputedCenterOfMass` | medium | 7b (done) |
| Colliders | Colliders from Bevy primitives (`Collider::from(Cuboid)`) | Avian | low | already present; the review missed the `From` impls |
| Joints | Soft limits (stiffness, damping, restitution) on revolute, prismatic, spherical and D6 joints | O3DE joint limits; PhysX `PxJointLimitParameters` | medium | 7c (done for revolute, prismatic and D6 springs; see below) |

Deliberately not planned. Each would cost time or add confusion without enough
benefit:

- **An AABB component per collider.** It would copy every shape's bounds every step,
  even when nothing reads them. A query on demand is cheaper, if users ask for one.
- **A persistent contact list** (Avian `Collisions`). Copying every contact each step
  costs time even when unused. Collision events, `CollidingEntities` and contact
  reporting already cover the use cases.
- **Transform extrapolation.** It overshoots on impacts. Interpolation (6b) is the
  safe default.
- **A body-to-colliders relationship.** `ColliderOf` is maintained by physics, and
  making it a Bevy relationship would change lifecycle code for a convenience that a
  query already gives.
- **`JointDisabled`.** Removing the joint component does the same.
- **Disabling sleep per body.** `SleepThreshold(0.0)` already does it.
- **Dominance groups.** Rarely needed; one-way contacts and contact modification
  (ADR 0013) cover the common cases.

Found while implementing 7c, and left out on purpose:

- **Soft spherical-joint cones.** With a spring, PhysX pulls a `PxSphericalJoint`
  cone toward its surface even when the joint is inside it, so a resting joint jumps
  to the edge. Soft swing limits work correctly on D6 joints, which `SwingCone`'s
  documentation points to.
- **Limit restitution.** PhysX bounces a limit only when it is already violated
  (`computeBounceVelocity` in `DyCpuGpu1dConstraint.h`). Limits stop joints exactly at
  the limit, so in practice they never bounce.
- **A damping-only limit spring.** It would turn the limit into a damper that the
  joint passes through, so the bridge requires a positive stiffness.

Kept in Later: material assets shared between colliders, force fields that follow a
spline, and cloth and destruction (separate gems in O3DE, deformables here).

## Later items reviewed (2026-11-30)

Every item left in Later was reviewed again after Phase 7, with the same rule: an
item that would mislead users or cost more than it gives is left out.

Planned as [Phase 8](roadmap.md#phase-8-convex-decomposition-and-gpu-deformables):

- **Convex decomposition** with V-HACD from `parry3d`, behind an optional feature
  ([ADR 0021](adr/0021-convex-decomposition-with-parry.md)). Concave props on
  dynamic bodies otherwise lose their holes.
- **SDF colliders**, which let dynamic bodies use triangle meshes. They work in CPU
  and GPU scenes ([ADR 0022](adr/0022-sdf-triangle-meshes.md)).
- **Cloth, PBD particles and soft bodies.** These work only on the GPU in PhysX 5.
  They give errors in CPU scenes, never silent fallbacks.

Left out, with the reason:

- **CUDA–wgpu interop** for rendering GPU particles without a copy. wgpu has no stable
  API to import CUDA memory; a copy through the host is fast enough for the particle
  counts games use.
- **Diffuse particles and fluid surfaces.** PhysX can add foam and spray particles to a
  fluid, and applications draw fluids as surfaces. Both are rendering concerns that a
  game tunes to its look; the plugin gives particle positions
  ([ADR 0024](adr/0024-pbd-particles.md)).
- **Particles of different systems interacting.** Each `Particles` entity is its own
  PhysX system. Mixing water and sand in one system needs several phases per system,
  which can be added later without changing the API.
- **Soft body extras.** Tetrahedron meshes supplied by the application, kinematic
  soft bodies, stress tensors and pins between two deformables. Soft bodies build
  their meshes from the render mesh and pin to bodies or the world, which covers
  games; the rest can be added without changing the API
  ([ADR 0025](adr/0025-soft-bodies.md)).
- **A live PVD connection.** NVIDIA replaced PVD with OmniPVD, which we already record
  to files.
- **Origin shifting** (`PxScene::shiftOrigin`). Bevy has no floating origin, so the
  ECS transforms would no longer match the scene. Big Space style plugins need their
  own design first.
- **Multiple scenes.** One scene per world covers games; separate worlds (sub-apps)
  already give separate scenes.
- **Rollback for networking.** PhysX cannot save and restore solver state, so
  rollback would never be deterministic. Promising it would mislead.
- **Asynchronous scene queries.** Queries are read-only and already run in parallel
  systems.
- **Articulation tendons.** A niche robotics feature with a large API.
- **`PxCustomGeometry`.** Its callbacks would run Rust code inside PhysX, which
  ADR 0002 forbids.
- **Material assets shared between colliders.** `PhysicsMaterial` is already
  deduplicated by value; an asset would add a second way to do the same thing.
- **Force fields along a spline.** Game-specific; `ForceField` with a custom system
  covers it.
- **Fitting primitives to meshes** and **a custom allocator.** Little benefit for
  the effort.

## Out of scope for Phase 6

These remain in [Later and research](roadmap.md#later-and-research):

- Convex decomposition (V-HACD) and fitting primitives to meshes, as in O3DE's mesh
  asset pipeline. Decomposition needs a new dependency, which must be agreed first.
- A live PVD connection over the network. We record OmniPVD files.
- Multiple scenes, a dispatcher on Bevy's task pool and a custom allocator. O3DE runs
  PhysX on its own job system and allocators.
- Origin shifting for large worlds (`PxScene::shiftOrigin`). O3DE does not have it
  either.
- Articulation tendons, `PxCustomGeometry`, particles, deformables and SDF colliders.
- The 64 collision layers and named collision groups of O3DE. We use 32-bit masks,
  which is enough for now.
