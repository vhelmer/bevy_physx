# bevy_physx5

NVIDIA PhysX 5 physics for the [Bevy](https://bevy.org) game engine.

**Early development.** The crate currently creates a PhysX 5.13 scene and steps it on
Bevy's fixed timestep. Rigid bodies, colliders, events and queries are next. See the
[roadmap](https://github.com/vhelmer/bevy_physx/blob/master/docs/roadmap.md).

```rust,no_run
use bevy::prelude::*;
use bevy_physx5::prelude::*;

App::new()
    .add_plugins((MinimalPlugins, PhysicsPlugin::default()))
    .run();
```

Building needs CMake and a C++17 compiler (see `bevy_physx5_sys`).

Licensed under `MIT OR Apache-2.0`.
