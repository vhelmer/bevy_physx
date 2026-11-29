# bevy_physx5

NVIDIA PhysX 5 physics for the [Bevy](https://bevy.org) game engine.

**Early development.** The crate supports rigid bodies (dynamic, kinematic, static),
primitive and compound colliders, materials, mass, velocities, damping, forces and
impulses, CCD, sleep and scale, collision layers, sensors, collision events, spatial
queries, mesh colliders, six rigid-body joint types and reduced-coordinate articulations,
with a gizmo debug render (feature `debug-render`). See the
[roadmap](https://github.com/vhelmer/bevy_physx/blob/master/docs/roadmap.md).

```rust,no_run
use bevy::prelude::*;
use bevy_physx5::prelude::*;

App::new()
    .add_plugins((MinimalPlugins, PhysicsPlugin::default()))
    .add_systems(Startup, |mut commands: Commands| {
        // A collider without a rigid body is static ground.
        commands.spawn(Collider::half_space(Dir3::Y));
        commands.spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.5),
            PhysicsMaterial::new(0.5, 0.8),
            Transform::from_xyz(0.0, 4.0, 0.0),
        ));
    })
    .run();
```

Building needs CMake and a C++17 compiler (see `bevy_physx5_sys`).

Licensed under `MIT OR Apache-2.0`.
