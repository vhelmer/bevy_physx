# ADR 0009: Load the PhysX GPU module on demand

- Status: Accepted
- Date: 2026-11-29

## Context

Phase 4 needs GPU rigid-body simulation and CPU fallback on hosts without
CUDA. A static GPU archive has references to the CUDA driver. In particular on
Linux, resolving those references against the driver at executable link time
would make the driver a startup dependency.

## Decision

- Keep the CPU SDK and bridge statically linked. With the `gpu` Cargo feature,
  build the SDK's loadable `PhysXGpu` module from the same vendored sources and
  with the same PhysX configuration. Cargo does not link the GPU module or the
  CUDA driver into the executable.
- Let the SDK load the module on the first GPU scene request. An explicit
  `PHYSX5_GPU_LIBRARY` path overrides discovery. Automatic discovery uses the
  module in Cargo's build output when present and the SDK's default filename
  through the system loader when absent. Shipping a GPU build involves
  distributing the matching module where the loader can find it or setting
  `PHYSX5_GPU_LIBRARY` to its absolute path at startup.
  On Windows the bridge normalizes path separators for the SDK's DLL loader.
- `GpuMode::Off` preserves CPU startup. `Auto` falls back whenever the requested
  GPU scene cannot be created. `Required` fails explicitly. Accept a GPU scene
  only when the SDK reports both GPU dynamics and GPU broad phase, and release
  the CUDA context after the scene. Enhanced determinism takes the CPU path.
- The upstream architecture list remains the default. When a build explicitly
  sets `CUDAARCHS`, CMake generates device code only for that list. For example,
  `CUDAARCHS=120` targets a compute capability 12.0 device.

## Consequences

- CPU builds require only the existing C++ toolchain. GPU builds require a CUDA
  toolkit that supports the requested architecture list. The CPU fallback in a
  GPU-enabled executable runs independently of the presence of a CUDA driver.
- Existing ECS writes, events and actor read-back also drive the standard GPU scene.
  Convex and triangle mesh cooking produces GPU narrow-phase data when the
  scene is using CUDA. [ADR 0010](0010-direct-gpu-readback.md) describes the
  separate opt-in Direct GPU scene configuration.
