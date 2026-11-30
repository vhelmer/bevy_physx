# bevy_physx5 examples

Run an example from the repository root:

```sh
cargo run --release --example cube_stacks
```

| Example | Shows |
|---|---|
| `getting_started` | The smallest scene: static ground and a bouncing ball |
| `primitives` | Every primitive collider, including cylinders and cones, on a slope. Press `D` to disable or enable the front row. |
| `cube_stacks` | Pyramids of boxes knocked over by balls shot with impulses |
| `kinematic` | Kinematic bodies driven by velocity and by `Transform` |
| `mass` | Mass overrides and density: one impulse, different masses |
| `damping` | Linear and angular damping side by side |
| `restitution` | Bounciness from 0 to 1 and combine modes |
| `fixed_timestep` | Physics driven by Bevy's fixed timestep at a custom rate |
| `detect_contacts` | Collision events, a sensor and `CollidingEntities` |
| `raycast` | `PhysicsPickingPlugin` for hover and click, and a batch of rays with `SpatialQuery` |
| `mesh_colliders` | Convex hulls, a triangle mesh, a height field and convex decomposition |
| `sdf_colliders` | Dynamic triangle meshes with signed distance fields: rings dropped over pegs |
| `cloth` | GPU cloth: a tablecloth, a hammock catching balls and a curtain on a sliding rail. Press `R` to drop more balls. Needs `--features bevy_physx5/gpu` and an NVIDIA GPU. |
| `particles` | GPU particles: water fills a tank with floating crates and sand pours onto a pile. Press `R` for more crates and `C` to empty the tank. Needs `--features bevy_physx5/gpu` and an NVIDIA GPU. |
| `soft_bodies` | GPU soft bodies: jelly rolls down a ramp, a pillow catches crates and a jelly hangs from a beam. Press `R` to drop more crates. Needs `--features bevy_physx5/gpu` and an NVIDIA GPU. |
| `articulation` | A swinging fixed-base chain. Press `R` to extend it. |
| `test_articulation_drives` | Position and velocity drives on articulated arms |
| `character_controller` | Capsule movement, steps, wall sliding, a cylinder pillar and pushing crates. Move with WASD and jump with J. |
| `vehicle` | Vehicle2 raycast suspension and direct drive. Drive with W/S, steer with A/D, brake with B. |
| `ragdoll` | Capsule ragdolls with limited D6 joints in aggregates without self-collision. Toggle powered joints with P and drop them again with R. |
| `force_fields` | Force fields on sensors: an updraft, an attractor and a pool of drag and buoyancy. |
| `contact_rules` | One-way, solid and pair-excluded platforms side by side. Press `R` to launch the balls again. |

Controls in every example: drag with the left or right mouse button to orbit, scroll to
zoom, `Space` to pause, `F1` to toggle the PhysX debug render, `Esc` to quit.

Record the articulation scene to a new OmniPVD file:

```sh
EXAMPLE_OMNI_PVD=target/articulation.ovd cargo run --example articulation --features bevy_physx5/omni-pvd
```

Close the example to finalize the file, then import it with a compatible
[NVIDIA OmniPVD viewer](https://nvidia-omniverse.github.io/PhysX/ovphysx/0.8.0/tutorials/omnipvd_recording.html#capture-format-and-compatibility).
