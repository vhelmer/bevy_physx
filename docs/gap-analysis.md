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
