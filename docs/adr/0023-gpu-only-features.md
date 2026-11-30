# ADR 0023: GPU-only features, starting with cloth

- Status: Accepted
- Date: 2026-11-30

## Context

PhysX 5 simulates cloth (`PxDeformableSurface`), soft bodies (`PxDeformableVolume`)
and PBD particles only on the GPU. They need the PhysX GPU module, which the `gpu`
feature builds with the CUDA toolkit (ADR 0009), and a scene that selected CUDA at
run time. Without the feature, the bridge is compiled with `PX_SUPPORT_GPU_PHYSX`
off and these classes do not exist. The CUDA toolkit is large, so the feature stays
opt-in, and CI has no CUDA device.

These objects also differ from rigid bodies: their state lives in device buffers,
which the application copies to the host; they attach to bodies and the world through
`PxDeformableAttachment`, whose points are fixed once created.

## Decision

- **API does not depend on features.** GPU-only components, such as `Cloth`, always
  compile. In a CPU scene, or a build without `gpu`, the entity gets a `PhysicsError`
  saying that the feature needs a GPU scene, and a warning is logged. There is no
  panic and no silent fallback to something that behaves differently.
- **Bridge.** The functions exist in every build. Without GPU support they return
  `BPX_ERR_GPU_UNAVAILABLE`, as they do in a CPU scene of a GPU build. The bridge
  counts the objects it creates (`BpxObjectCounts::cloths`, `cloth_pins`) and reports
  PhysX's count of their materials, for leak checks.
- **Ownership.** Native objects belong to the backend and are created and released in
  `Prepare`, like every other object (ADR 0002). A pin to a body is released before
  the body; the backend re-creates it once the body exists again, holding the
  vertices where they were last read. The scene releases cloth before bodies.
- **Read-back.** After `fetchResults`, `ReadBackend` copies each cloth's positions
  from the device into a pinned host buffer with one synchronous copy. The plugin
  writes them into a per-entity copy of the render mesh, with normals recomputed on
  the welded simulation mesh, so seams do not show. Bevy recomputes the bounds of a
  changed mesh asset. This copy through the host is fast enough for the vertex counts
  games use; CUDA–wgpu interop stays out (see the gap analysis).
- **Filtering.** The filter shader lets deformables and particles collide like
  dynamic bodies, so `CollisionLayers` work for them. They are not entities with
  colliders, so the shader never asks for sensor or contact reports of their pairs:
  sensors do not detect them and they raise no collision events.
- **Tests.** CI runs the error paths in CPU scenes. GPU tests are ignored by default
  and run with `scripts/test-gpu.sh`, including leak checks with a single test thread.
  Examples run in CPU scenes and say on screen that the feature needs a GPU.

## Consequences

- Applications can ship one code path; whether cloth simulates depends on the build
  and the device, and the entity says why when it does not.
- Cloth works in Direct GPU scenes too, since it does not use rigid-body read-back.
  Pins to a body take the body's pose from the last Direct GPU read-back, since the
  CPU pose of a body is not updated there.
- GPU behaviour is verified only on developer machines with CUDA, not in CI.
- PBD particles and soft bodies (Phase 8d and 8e) follow the same pattern.
