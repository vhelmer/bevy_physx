# ADR 0017: Disabled bodies and collider roles

- Status: Accepted
- Date: 2026-11-29

## Context

Games switch objects off without despawning them: pooled projectiles, objects in
unloaded areas, a door that opens and must stop colliding, a trigger volume that only
scripts query. O3DE exposes this as `SetSimulationEnabled`, `m_isSimulated` and
`m_isInSceneQueries`; Avian has `RigidBodyDisabled` and `ColliderDisabled`. PhysX
offers two mechanisms:

- `PxActorFlag::eDISABLE_SIMULATION` keeps the actor in scene queries, clears its
  velocities and is not supported by every actor type or by GPU scenes.
- `PxScene::removeActor` and `addActor` keep the actor object with its shapes, pose
  and velocities. PhysX removes its joints from the scene and adds them back with
  it.

Shape flags (`eSIMULATION_SHAPE`, `eSCENE_QUERY_SHAPE`) can be changed in place, but
PhysX reports lost touches of a shape whose simulation flag is cleared only in some
cases, and a cleared shape still counts for mass unless the mass is recomputed.

## Decision

- **Bodies.** `RigidBodyDisabled` removes the actor from the scene
  (`bpx_scene_set_actor_enabled`) and adds it back when the component is removed. The
  backend keeps the body record, marks it disabled, and drops forces, impulses, wake
  and sleep requests for it, because PhysX forbids them on an actor outside a scene.
  A kinematic body teleports instead of moving to a target. Pairs it touched report
  their end through the removed-shape table of ADR 0006. Joints may be created for a
  disabled body and join the simulation when both bodies are in the scene. Recreating
  an actor (a change to or from static) reapplies the state. Articulation links and
  Direct GPU scenes are rejected with a `PhysicsError`.
- **Colliders.** A collider's role is decided when its shape is built: solid, sensor,
  `QueryOnly` (scene-query flag only) or `ExcludeFromQueries` (simulation flag only).
  `ColliderDisabled` detaches the shape as if the collider were removed. A change of
  any of these markers rebuilds the shape, like a change of `Sensor`, so events and
  mass are always consistent. No `bpx_shape_set_flags` is needed. Contradictory
  markers (`QueryOnly` with `Sensor` or `ExcludeFromQueries`) produce a
  `PhysicsError`.
- **Starting asleep.** A dynamic body spawned with `Sleeping` is put to sleep after
  the user changes of its first step, which would otherwise wake it.

## Consequences

- Disabling and enabling a body costs one `removeActor` or `addActor` and keeps all
  its state; toggling a collider rebuilds one shape.
- A disabled body is absent from `PhysicsStats::rigid_actors`, queries, debug render
  and events.
- Commands sent to a disabled body are lost, not deferred.
