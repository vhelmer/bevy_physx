# bevy_physx5

NVIDIA PhysX 5 physics for the [Bevy](https://bevy.org) game engine.

**Early development.** The crate supports rigid bodies (dynamic, kinematic, static),
primitive and compound colliders, materials, mass, velocities, damping, forces and
impulses, CCD, sleep and scale, collision layers, sensors, collision events, spatial
queries, pair exclusions, contact modification, mesh colliders, six rigid-body joint
types, reduced-coordinate articulations,
capsule character controllers and four-wheel Vehicle2 vehicles, with a gizmo debug render
(feature `debug-render`). See the
[roadmap](https://github.com/vhelmer/bevy_physx/blob/master/docs/roadmap.md).

The optional `gpu` feature builds the PhysX GPU module with the CUDA toolkit.
Set `PhysicsPlugin { gpu_mode: GpuMode::Auto, ..default() }` to prefer CUDA with
CPU fallback. `PhysicsStats::gpu_active` reports the selected backend.

For large scenes of awake rigid bodies, set `gpu_readback: GpuReadback::Direct`
on that plugin. `PhysicsStats::direct_gpu_active` confirms that PhysX selected
Direct GPU readback. The mode disables sleeping and swept CCD and exposes only
static shapes to spatial queries. Use the default `GpuReadback::Standard` for
collider events, contact reports and modification, native debug drawing, forces and impulses,
body type changes, character controllers, vehicles, articulations, and joints other than
D6. Direct GPU supports gravity scales of 0 and 1.

From a repository checkout, run the CUDA verification script with an installed
toolkit. On Windows, use Git Bash and install the Visual Studio integration
from the CUDA installer for the default CMake generator. Set `CUDAARCHS` if you
want to build only for the compute capability of your test GPU.

```sh
scripts/test-gpu.sh
cargo bench -p bevy_physx5 --features gpu --bench sync -- --gpu
```

The script tests CPU fallback and required-mode startup with an intentionally
missing module, then runs the standard CUDA integration suite and Direct GPU
tests. Use `scripts/test-gpu.sh --fallback-only` on a host with a toolkit and
without a working CUDA device. Leave `PHYSX5_GPU_LIBRARY` unset to verify
automatic module discovery, or set it to the absolute path of the matching
module to verify an explicit deployment path.

## OmniPVD capture

Enable the `omni-pvd` Cargo feature and request a new `.ovd` file on the
first physics plugin initialized in the process.

```rust
use bevy_physx5::prelude::*;

let physics = PhysicsPlugin {
    omni_pvd_capture: Some("simulation.ovd".into()),
    ..Default::default()
};
```

PhysX records all scenes until the shared instance is released.
Existing files are preserved. If the capture cannot start, the app
logs a warning and continues simulating. Check `PhysicsStats::omni_pvd_active`
to confirm recording. Use a native `debug`, `checked` or `profile` SDK build.
`PHYSX5_CONFIG=profile` enables capture with Cargo's `--release`.
Import the completed file in a compatible
[NVIDIA OmniPVD viewer](https://nvidia-omniverse.github.io/PhysX/ovphysx/0.8.0/tutorials/omnipvd_recording.html#capture-format-and-compatibility).

## Quick start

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
