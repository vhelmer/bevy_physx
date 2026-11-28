# ADR 0001: Own the PhysX binding layer with a curated C++ bridge

- Status: Accepted. The vendoring and bindgen details are superseded by
  [ADR 0004](0004-vendored-sdk-and-build.md).
- Date: 2026-11-28

## Context

The inherited crate depends on `physx` 0.19 and `physx-sys` 0.11.5 from Embark Studios.
They wrap PhysX 5.1, and the upstream repository was archived on 2026-05-21. The
current PhysX SDK is 5.9.1, or 5.13 inside the `ovphysx` tree. GPU source code has been
public since 5.6. Our goals need newer SDK features (GPU dynamics, the Direct GPU API,
Vehicle2), and those require a binding layer we control.

We considered three options:

1. **Fork `physx-sys` and regenerate it with `pxbind`** for a newer SDK. This covers the
   whole API mechanically. However, `pxbind` itself needs work (upstream #218), and
   regeneration is manual and Unix-only. The result is a huge unsafe surface of
   one call per C++ method, which pushes per-actor FFI calls into hot loops. Every C++
   interface we implement (event callback, filter shader, dispatcher) still needs
   hand-written glue.
2. **Use the `cxx` crate.** It gives a safe-ish bridge, but its type restrictions fit
   PhysX's class hierarchy and callbacks poorly. It also adds a code generator to the
   build and does not reduce the glue work.
3. **Write our own C++ bridge with a C ABI, plus bindgen over the bridge headers
   only.**

## Decision

Option 3. We create `bevy_physx5_sys`, which:

- vendors the PhysX SDK as a git submodule pinned to a release tag, and builds it
  with upstream CMake (CUDA when the `gpu` feature is on);
- contains `bridge/`, a curated C ABI designed around ECS needs: creation descriptors,
  batched getters and setters, and event and query buffers;
- implements every C++ virtual interface in C++.

The high-level `physx` crate is dropped.

## Consequences

- We gain full control over the SDK version, the build flags and GPU support. The
  number of FFI calls per step falls by orders of magnitude through batching.
- We must write bridge functions for each feature we expose. API coverage grows with
  the roadmap, not all at once. Advanced users get an unsafe raw-pointer escape hatch
  for anything not yet covered.
- SDK upgrades are our responsibility: bump the submodule, fix the bridge, and run the
  test suite. The bridge is small, so upgrades stay tractable.
- The build needs CMake and a C++17 compiler (clang for bindgen). `gpu` also needs the
  CUDA toolkit. A prebuilt-SDK path keeps iteration fast.
