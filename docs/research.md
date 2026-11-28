# Ecosystem research

Collected on **2026-11-28**. Version numbers go stale quickly, so re-check them before
you act on them. Sources are listed at the end.

## Versions

| Component | Current | Notes |
|---|---|---|
| Bevy | **0.20.1** (2026-10-28) | 0.20.0 shipped on 2026-10-08. No 0.21 release candidate yet. 0.19 introduced BSN scenes. |
| PhysX SDK (standalone tags) | **5.9.1** (`110.3-omni-and-physx-5.9.1`) | Tags `107.0-physx-5.6.0` → 5.6.1 → 5.7.0 → 5.8.0 → 5.9.0 → 5.9.1 |
| PhysX SDK (inside `ovphysx`) | 5.13.0 (`ovphysx-0.8.0`) | `ovphysx` is a USD-centric C/Python API. It is not a fit for a Bevy integration, but its `physx/` tree is the newest SDK source. |
| `physx-sys` / `physx` | 0.11.5 / 0.19.0 (2023-10-11) | Wrap PhysX **5.1**. The repository was archived on 2026-05-21. There is no GPU feature. |
| Avian (`avian3d`) | 0.8.0 (2026-10-20) | Targets Bevy `^0.20` and uses `parry3d` 0.31 |
| `bevy_rapier3d` | 0.37.0 (2026-10-10) | |
| Local toolchain | rustc 1.100.0 | |

## NVIDIA PhysX

- **No LTS.** Neither the README nor the docs define a support policy or release
  cadence. 5.9.1, 5.10, 5.11, 5.12 and 5.13 all appeared within about four months.
  `main` is at `5.13.0` (`physx/version.txt`).
- **Recent breaking changes worth knowing:**
  - 5.8: pinned-memory containers removed from the public headers.
  - 5.9: CMake ≥ 3.21. The PxSoftBody compatibility layer and particle-based rigids
    removed.
  - 5.12: the `PhysXCooking` library merged into `PhysXCommon`. `PxFrictionType`,
    `PxArticulationDrive::maxForce` and `eDRIVE_LIMITS_ARE_FORCES` removed.
    `eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS` on by default.
  - 5.13: `createShape()` returns NULL for GPU-only geometries in non-GPU builds.
- **GPU runtime requirements:** a driver supporting CUDA 12.8 and a Volta or newer
  GPU. Blackwell SASS has been generated since 5.6.1, and a Blackwell debug-build fix
  landed in 5.9.0. By default the build scripts fetch GPU binaries and dependencies
  through `packman` (CloudFront). A reproducible offline build must avoid that and
  build GPU code from source.
- **GPU source is public since 5.6.0.** The 5.6.0 release notes say: "releasing GPU source
  code for both [Flow and PhysX]". Before that, GPU support meant a prebuilt binary
  `PhysXGpu` library. A from-source GPU build needs the CUDA toolkit.
- **Licensing changed.** `physx/LICENSE.md` is **Apache-2.0** from 5.9.1/5.11 onward.
  Older SDK releases were BSD-3-Clause, and the docs welcome page still says BSD-3,
  which is out of date. Apache-2.0 requires keeping the license and NOTICE files.
- **Build system:** CMake via `generate_projects` with presets. The scripts are thin
  wrappers: `compiler/public/CMakeLists.txt` can be configured directly with
  `TARGET_BUILD_PLATFORM` and `PHYSX_ROOT_DIR`, which avoids packman (verified for the
  CPU libraries of 5.13.0 with GCC 13 and CMake 4; see ADR 0004). The configurations are
  `debug`, `checked`, `profile` and `release`. Relevant switches:
  - `PX_GENERATE_STATIC_LIBRARIES` builds everything except the GPU library statically.
  - `PX_GENERATE_GPU_PROJECTS` and `PX_GENERATE_GPU_STATIC_LIBRARIES` build the GPU code
    as a static library instead of a shared one.
  - `PX_GENERATE_GPU_REDUCED_ARCHITECTURES` gives faster CUDA builds.
- **Platforms documented upstream:** Windows x86_64, Linux x86_64 and aarch64. macOS is
  not an upstream PhysX 5 target. `physx-rs` patched in some support, which we must
  re-evaluate.
- **GPU concepts to expose:**
  - `PxCudaContextManager`
  - `PxSceneFlag::eENABLE_GPU_DYNAMICS`
  - `PxBroadPhaseType::eGPU`
  - the **Direct GPU API**: bulk read and write of rigid-body and articulation state as
    device buffers, with no per-actor CPU round trips.
  - GPU-only features: particles (PBD), deformable bodies and SDF collisions.

  The exact API names have changed between 5.x releases. Verify them against the
  vendored headers.

## Rust bindings landscape

- `physx-sys` generates a flat C ABI over the whole C++ API. Its own tool, `pxbind`,
  walks a clang AST, and `structgen` produces struct layouts. Regeneration is manual
  and Unix-only, and upstream issue #218 says `pxbind` itself needs updating.
- The high-level `physx` crate is generic over user data and owner types. That is where
  the monomorphization boilerplate in our `src/types.rs` comes from. Upstream calls it
  "work in progress, covers a part of PhysX".
- Known forks (`superdump/physx-rs`, `aguerrieri82/physx-rs`) show no evidence of a newer
  SDK or of GPU support.
- On Linux the build needs `clang++`. The inherited crate fails to build without it.
- Conclusion: we must own the binding layer. See
  [ADR 0001](adr/0001-own-physx-bindings.md).

## Patterns from other Bevy physics integrations

These are taken from Avian and `bevy_rapier` and from current Bevy idioms.

- **Fixed timestep in `FixedPostUpdate`** driven by `Time<Fixed>`, plus optional
  transform interpolation and extrapolation for rendering. Avian ships this through
  `bevy_transform_interpolation`.
- **Dedicated physics components as the source of truth** (position, rotation,
  velocities) and a `Transform` sync step at the boundaries. Use change detection with
  a "written by physics" guard so physics writes do not echo back as user writes.
- **Required components** (`#[require(...)]`) instead of bundles. Use **component
  hooks and observers** (`on_add`, `on_remove`, `on_replace`) to create and destroy
  backend objects, and observer events for collision start and end.
- **A `SystemParam` for spatial queries** (`SpatialQuery`): ray, shape cast and
  overlap queries with a safe filter type and no pointer exposure.
- **Collision layers** as a typed bitmask component, plus **collision hooks** for
  per-pair filtering and contact modification.
- **Diagnostics** through Bevy's diagnostics store (step time, body and contact counts)
  and **debug rendering** through gizmos.
- Exposing a way to skip or replace sub-steps (`PhysicsSchedule` sets) so users can
  insert systems at exact points of the pipeline.

## Rust FFI practices relevant here

- **Keep unsafe code in one narrow crate.** Give it a small, safe, owned API and
  forbid `unsafe` in the plugin crate where possible (`#![deny(unsafe_code)]` with
  justified exceptions).
- **Use a C ABI shim instead of binding C++ directly.** C++ callbacks such as the
  simulation event callback, filter shader and CPU dispatcher are implemented in C++.
  They fill plain C buffers that Rust drains after `fetchResults`. Calls do not
  cross the boundary per event or per actor.
- **Every `unsafe` block carries a `// SAFETY:` comment.** Enable
  `clippy::undocumented_unsafe_blocks` and `unsafe_op_in_unsafe_fn`.
- **Release explicitly at defined points** (queued and drained while the scene is not
  simulating), never from a destructor at an arbitrary time.
- **Pass opaque handles to user code**, never raw pointers. Generation-checked IDs
  stop stale handles from aliasing a reused slot.
- **Validate with sanitizers** (ASan/LSan on Linux CI) and with PhysX `checked` builds,
  which report API misuse through the error callback.

## Sources

- Bevy 0.20 release notes: <https://bevy.org/news/bevy-0-20/>
- crates.io API: <https://crates.io/api/v1/crates/bevy>, <https://crates.io/api/v1/crates/avian3d>, <https://crates.io/api/v1/crates/bevy_rapier3d>, <https://crates.io/api/v1/crates/physx-sys>, <https://crates.io/api/v1/crates/physx>
- PhysX releases: <https://github.com/NVIDIA-Omniverse/PhysX/releases>
- PhysX README and licensing: <https://github.com/NVIDIA-Omniverse/PhysX/blob/main/README.md>
- Building with PhysX: <https://nvidia-omniverse.github.io/PhysX/physx/latest/docs/BuildingWithPhysX.html>
- physx-rs (archived): <https://github.com/EmbarkStudios/physx-rs>
- Avian 0.8 announcement: <https://joonaa.dev/blog/14/avian-0-8>
