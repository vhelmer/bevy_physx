# bevy_physx5_sys

The FFI layer of [`bevy_physx5`](https://crates.io/crates/bevy_physx5). It contains:

- the **NVIDIA PhysX SDK 5.13.0**, vendored in `physx/` (see `physx/VENDORED.toml`) and
  built with PhysX's own CMake project as static libraries;
- a small hand-written **C++ bridge** (`bridge/`) that exposes a C ABI shaped around
  ECS needs, with all PhysX callbacks implemented in C++;
- Rust declarations of that C ABI, pre-generated with bindgen.

Every function is `unsafe`. Use `bevy_physx5` unless you are extending the bridge.

## Build requirements

- CMake 3.21 or newer, and Ninja (optional, faster).
- A C++17 compiler: GCC or Clang on Linux, MSVC on Windows.
- libclang is **not** needed to build, only to regenerate the bindings.

Environment variables (see `build.rs`):

| Variable | Effect |
|---|---|
| `PHYSX5_CONFIG` | `debug`, `checked`, `profile` or `release`. Defaults to `checked` in Cargo's debug profile and to `release` otherwise. |
| `PHYSX5_PREBUILT_DIR` | Link a prebuilt SDK (`include/` with `PxConfig.h`, plus static libraries) instead of building one. It must match the vendored version and config. |
| `PHYSX5_CMAKE_GENERATOR` | Override the CMake generator. |
| `CUDAToolkit_ROOT`, `CUDACXX` | Locate the CUDA toolkit and compiler for the optional `gpu` feature. |
| `CUDAARCHS` | Override the SDK's GPU targets with a semicolon-separated list of CMake CUDA architectures. |

With the `gpu` feature, the build also produces `libPhysXGpu_64.so` on Linux or
`PhysXGpu_64.dll` on Windows. A prebuilt SDK for that feature must contain the
matching module as well as the static CPU libraries. The host executable loads the
module when it requests a GPU scene. See the deployment details in
[ADR 0009](../../docs/adr/0009-loadable-physx-gpu.md).

The `omni-pvd` feature statically links `PVDRuntime` in native `debug`,
`checked` and `profile` configurations. A prebuilt SDK must match this
configuration and include its `PVDRuntime` archive. Native `release` builds
report capture as unavailable.

## License

The bridge and the Rust code are licensed under `MIT OR Apache-2.0`. The vendored PhysX
SDK is © NVIDIA Corporation under the Apache License 2.0. See `physx/LICENSE.md` and
`physx/THIRD_PARTY_NOTICES.md`.
