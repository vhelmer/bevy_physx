# bevy_physx5

NVIDIA PhysX 5 physics for the [Bevy](https://bevy.org) game engine.

**Early development.** The crate supports rigid bodies (dynamic, kinematic, static),
primitive and compound colliders, materials, mass, velocities, damping, forces and
impulses, CCD, sleep and scale, collision layers, sensors, collision events, spatial
queries, pair exclusions, contact modification, mesh colliders with material slots, signed distance fields
and height-field holes, six rigid-body joint types with force read-back,
reduced-coordinate articulations with mimic joints, aggregates, force fields,
capsule and box character controllers and four-wheel Vehicle2 vehicles, transform
interpolation and disabled bodies, with a gizmo debug render (feature `debug-render`),
a `bevy_picking` backend (feature `picking`) and convex decomposition of concave
meshes (feature `convex-decomposition`). See the
[roadmap](https://github.com/vhelmer/bevy_physx/blob/master/docs/roadmap.md).
For upgrades from `bevy_mod_physx` 0.9, see the
[migration guide](https://github.com/vhelmer/bevy_physx/blob/master/docs/migration-0.9.md).

Add the alpha to a Bevy 0.20 project:

```sh
cargo add bevy_physx5@0.10.0-alpha.4
```

The vendored SDK build requires CMake 3.21 or newer and a C++17 compiler
(GCC or Clang on Linux, MSVC on Windows).

The optional `gpu` feature builds the PhysX GPU module with the CUDA toolkit.
Set `PhysicsPlugin { gpu_mode: GpuMode::Auto, ..default() }` to prefer CUDA with
CPU fallback. `PhysicsStats::gpu_active` reports the selected backend. `Cloth`
simulates a render mesh as cloth, `SoftBody` a closed one as a soft body, and
`Particles` simulates fluids and sand; they work only in such GPU scenes, and
elsewhere the entity gets a `PhysicsError`.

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
missing module, then runs the standard CUDA integration suite, the Direct GPU, cloth, particle
and soft body tests. Use `scripts/test-gpu.sh --fallback-only` on a host with a toolkit and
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

## Pre-cooked mesh colliders

Cook convex hulls, triangle meshes and height fields during an asset build.
Store the output in a file and add the decoded mesh to `Assets<ColliderMesh>`
when the game starts. PhysX installs the prepared mesh in the physics schedule
without starting a cooking task.

```rust,no_run
use bevy::prelude::*;
use bevy_physx5::prelude::*;

fn bake(source: &ColliderMesh, plugin: &PhysicsPlugin) -> Result<(), Box<dyn std::error::Error>> {
    let cooked = source.cook(MeshCookingSettings::from(plugin))?;
    std::fs::write("terrain.bpxmesh", cooked.to_bytes())?;
    Ok(())
}

fn terrain(assets: &mut Assets<ColliderMesh>) -> Result<Collider, Box<dyn std::error::Error>> {
    let bytes = std::fs::read("terrain.bpxmesh")?;
    // SAFETY: This packaged asset was produced by our trusted build pipeline.
    let mesh = unsafe { CookedColliderMesh::from_bytes(&bytes) }?;
    Ok(Collider::Mesh(assets.add(mesh)))
}
```

Rebuild these files when the PhysX SDK revision, target platform or cooking
scales change. A scene using CUDA requires the extra GPU data in convex and
triangle meshes. `MeshCookingSettings::from(&plugin)` requests that data when
the plugin selects `GpuMode::Auto` or `GpuMode::Required`. Height fields use the
same prepared samples for both backends. Import only files from a trusted
pipeline. The checksum detects accidental corruption.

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
