# ADR 0010: Direct GPU readback is a scene option

## Context

In a standard CUDA scene PhysX copies the state of its actors back to the CPU.
The plugin then reads the active actors and updates their Bevy components. In
large scenes with mostly awake bodies, the device can gather only the state the
ECS needs. PhysX exposes those gathers through the Direct GPU API, which disables
its standard CPU-side copy and requires a different scene configuration.

## Decision

`PhysicsPlugin::gpu_readback` defaults to `Standard`. `Direct` enables the
Direct GPU API when CUDA is selected. With `GpuMode::Auto`, failed initialization
falls back to the standard CPU scene. `PhysicsStats::direct_gpu_active` reports
the actual mode.

After `fetchResults`, the bridge gathers the pose, linear velocity and angular
velocity of each rigid dynamic actor by GPU index. This includes kinematic actors.
The bridge uses one device allocation and one pinned host allocation, both
reused across steps. A single device-to-host copy transfers all three arrays.
ECS writeback still uses the existing transform hierarchy and velocity rules.
Ordinary dynamic pose and velocity edits are batch uploads before the next
simulation step. Initial pose and velocities are set before inserting a new
actor, including actors added after the CUDA scene has started.

## Consequences

Direct GPU disables sleeping and swept CCD. The CPU scene-query structure lacks
current poses for moving actors, so spatial queries cover static colliders.
Collider notifications, contact reports, native debug visualization, forces and
impulses, body type changes, and articulations use the standard path. The Direct
path supports gravity scales of 0 and 1 and the GPU-compatible D6 joint.
`PhysicsStats::active_bodies` counts all rigid dynamic actors read back in this
mode, including those at rest.

The benchmark includes both GPU paths. Even with a faster native step, copying
state to the host and applying it to the ECS still costs time. Workloads with
many sleeping bodies should be measured separately.
