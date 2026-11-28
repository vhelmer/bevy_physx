# Analysis of the inherited codebase

Snapshot of `bevy_mod_physx` 0.9.0 (commit `c4a39a6`, Bevy 0.17, Rust 2024), taken
on 2026-11-28 as the starting point of the fork. This document explains *why* the
[architecture](architecture.md) departs from the existing code. It is a historical
record. Do not update it as the code changes.

## Size and layout

About 4,650 lines of library code and 2,300 lines of examples. The build needs
`clang++` on Linux (`physx-sys` compiles PhysX through `cc`). There are no tests.
CI runs `cargo clippy` only.

| Area | Files | Role |
|---|---|---|
| `src/lib.rs` | 1 | `PhysicsCore` plugin, `PhysicsSchedule`, `PhysicsSet`, `TimestepMode`, schedule runner |
| `src/core/` | 10 | Foundation, scene, actors, shapes, geometry, materials, actor creation and transform sync |
| `src/plugins/` | 12 | One plugin per feature (velocity, damping, sleep, mass, kinematic, articulation, debug render, ...) |
| `src/utils/` | 4 | Raycast, mpsc-to-`Message` bridge, Bevy/PhysX math conversions, entity-from-pointer helpers |
| `src/types.rs` | 1 | Monomorphized `physx` generics and callback wrappers |

## Dependencies

- **`physx` 0.19 / `physx-sys` 0.11.5** (Embark Studios). They wrap **PhysX 5.1**.
  Both were last released in October 2023. The upstream repository was **archived on
  2026-05-21**. Nothing exposes GPU features, Vehicle2 or newer SDK APIs. This is the
  most serious constraint on the project. See
  [ADR 0001](adr/0001-own-physx-bindings.md).
- **Bevy 0.17.2**. The current release is 0.20.1, three minor versions ahead.
- `enumflags2`, and `serde` behind the optional `serialize` feature.

## What works and is worth keeping

- Mapping one entity to one actor, with child entities holding the shapes. This
  matches how Bevy users expect compound colliders to work.
- Using Bevy primitives (`Sphere`, `Cuboid`, `Capsule3d`, `Plane3d`) as collider
  sources, and cooking convex and triangle meshes from a Bevy `Mesh`.
- Broad coverage of PhysX concepts for a small crate: articulations with drives,
  kinematics, sleep control, mass properties, lock flags, debug visualization and PVD.
- Feature-sized plugins that can be toggled through a `PluginGroup`.
- The example set (stacks, articulations, contacts, raycast, kinematics). It is a
  useful starting point for regression and visual tests.

## Defects

Verified by reading the code. Items marked *(design)* are structural, not local bugs.

### Memory safety and soundness

1. **Use after free in `SceneQueryFilter::drop`** (`src/utils/raycast.rs`). It calls
   `PxQueryFilterCallback_delete(ptr)` and then `drop_in_place(ptr)` on the freed C++
   object.
2. **Out-of-bounds contact extraction in `examples/detect_contacts.rs`**. The buffer
   is sized with `pairs.len()` rather than `pair.contactCount`, and then `set_len`
   trusts that size. The crate offers no safe contact API, so users copy this pattern.
3. **Unsound callback wrappers** (`src/types.rs`). `RefCell<Box<dyn FnMut>>` is marked
   `unsafe impl Send + Sync`. PhysX may invoke some callbacks (for example
   `onAdvance`) from simulation worker threads, so `RefCell` gives no protection.
4. **`transmute_copy` of `PxBounds3`** to work around a missing `Clone` in the bindings
   (`src/core/scene.rs`).
5. **Raw-pointer `Entity` lookup** (`utils::get_actor_entity_from_ptr`) is exposed as the
   public way to handle events. A wrong pointer is undefined behaviour in user code.

### Resource lifecycle

6. **Articulations are never released.** `ArticulationRootHandle` and
   `ArticulationLinkHandle` call `mem::forget` in `Drop`, and `Scene::drop` removes
   articulations without releasing them. These are documented TODOs.
7. **Lifecycle depends on `Drop` order** *(design)*. PhysX objects are released when a
   component is dropped. That ties FFI release to ECS storage timing: it can happen
   while the scene is simulating, or after `Physics` is gone during app teardown. The
   ordering of `Scene` and `Physics` is enforced only by "insert physics last".
8. **Removing `RigidBody`** (as opposed to despawning) leaves the PhysX actor alive. No
   path handles changing a body's type.
9. **All links of an articulation must be spawned in the same tick.** Otherwise the
   hierarchy is reported as broken and silently skipped.

### Correctness

10. **`PhysicsCore::default_material` is ignored.** `finish()` hard-codes friction and
    restitution `(0.5, 0.5, 0.6)`.
11. **Scale is silently dropped.** `GlobalTransform` scale is discarded on conversion,
    and colliders do not follow entity scale.
12. **Only `sync_simple_transforms` runs before physics.** Hierarchy propagation is
    commented out, so `GlobalTransform` of nested bodies can be stale when the physics
    step reads it.
13. **Every sync is two-way and adds a tick of delay** *(design)*. Each sync system
    either writes a user change to PhysX or reads PhysX state back, decided by
    comparing against a "predicted" value. A user write is applied one tick late, and
    simultaneous edits are lost.
14. **`ExternalForce` in `Impulse` or `VelocityChange` mode is re-applied every step**
    while it is non-zero, which surprises users.
15. **Cooking failures panic** (`expect` in height-field creation, `unwrap` on actor
    and shape creation). They should surface as errors or diagnostics.

### Performance

16. **Full scans each step** *(design)*. Transform and velocity sync iterate over every
    non-sleeping body and make several FFI calls per body. PhysX's active-actor list
    (`PxSceneFlag::eENABLE_ACTIVE_ACTORS`) and batched reads are not used.
17. **Blocking simulation.** `simulate()` is immediately followed by
    `fetch_results(true)`. No scratch memory block is provided, and the step never
    overlaps with other Bevy work.
18. **`Arc<Mutex<_>>` around cooked meshes** is locked on every shape creation.

### Integration with Bevy

19. **Custom `PreUpdate` runner and `TimestepMode`** *(design)* instead of Bevy's
    `FixedMain` and `Time<Fixed>`. The `Interpolated` mode does not interpolate.
20. **The prelude conflicts with Bevy** (`Material`, `Scene`, `Shape`), so users need
    aliasing workarounds.
21. **Events use an `mpsc` channel bridge** that the code itself flags as possibly
    broken since Bevy 0.14. There are no observer-based collision events.
22. **Raw PhysX types leak into the public API** (`PxArticulationDrive`, `ShapeFlags`,
    `PxHitFlags`, filter shader function pointers). Users have to depend on
    `physx-sys` directly.
23. **No required components, hooks or observers.** These are the idiomatic Bevy tools
    for lifecycle management since 0.15/0.16.

### Project hygiene

24. No unit or integration tests, no benchmarks, no `cargo test` or `cargo doc` in CI,
    and the workflow uses outdated `actions/*@v3`.
25. The README example uses APIs removed from Bevy (`Camera3dBundle`, `SpatialBundle`).
26. `.rustfmt.toml` only formats imports and asks for nightly range formatting. The
    project's standard formatting policy is set in [`AGENTS.md`](../AGENTS.md).

## Conclusion

The crate is a useful proof of concept and a good catalogue of the features users
need. It is not a sound base for a production integration: the bindings are frozen at
PhysX 5.1 with no GPU path, lifecycle is built on `Drop`, sync is full-scan and
two-way, and the public API exposes raw FFI types. The rewrite keeps the feature
catalogue, the examples and the entity/shape model, and replaces the core. See the
[roadmap](roadmap.md).
