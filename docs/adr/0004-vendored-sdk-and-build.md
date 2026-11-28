# ADR 0004: Vendor the SDK subtree, build it with CMake in OUT_DIR, commit the bindings

- Status: Accepted
- Date: 2026-11-28
- Supersedes: the "git submodule" and "clang for bindgen" parts of ADR 0001

## Context

ADR 0001 planned to pull the PhysX SDK in as a git submodule and to run bindgen at
build time. Phase 0 tested both against what crates.io and docs.rs need:

- crates.io packages only the files of the crate directory. A submodule outside the
  crate directory is not published, so `bevy_physx5_sys` would not build from
  crates.io. The tag we pin (`ovphysx-0.8.0`) also carries the whole Omniverse tree,
  most of which we do not use.
- Running bindgen at build time makes every user install libclang, and docs.rs
  builds need it too.
- PhysX's `generate_projects` scripts bootstrap `packman`, which downloads tools and
  binaries from a CDN. That breaks offline and reproducible builds.
- CMake writes the generated `include/PxConfig.h` into the SDK source tree, and Cargo
  forbids build scripts from modifying package sources.

## Decision

- **Vendor a subtree.** `scripts/vendor-physx.sh <tag>` copies only the build inputs
  from the upstream `physx/` directory into `crates/bevy_physx5_sys/physx`: `include`,
  `source` (CPU and GPU), `compiler/public`, `pvdruntime` headers, the
  `buildtools/templates`, and the license and notice files. It records the tag and
  commit in `physx/VENDORED.toml`. The vendored tree is committed and published with the
  crate: 4.3 MiB compressed for 5.13.0, under the 10 MiB crates.io limit.
- **Call upstream CMake directly, without packman.** `build.rs` copies the SDK into
  `OUT_DIR` (skipping unchanged files) and configures
  `compiler/public/CMakeLists.txt` with `TARGET_BUILD_PLATFORM`, static libraries, no
  snippets and no PVD runtime. It then builds with `cmake --build`. The PhysX
  configuration follows `PHYSX5_CONFIG`, defaulting to `checked` for Cargo's debug
  profile and `release` otherwise.
- **Commit pre-generated bindings.** `scripts/regen-bindings.sh` runs a pinned
  bindgen-cli over `bridge/include/bpx_bridge.h`, and CI checks that the committed
  `src/bindings.rs` is current. The bridge header is plain C11 with fixed-width types,
  so the output is the same on every 64-bit tier-1 target.
- **Prebuilt override.** `PHYSX5_PREBUILT_DIR` links an already built SDK and skips the
  CMake build. `build.rs` skips the native build completely when `DOCS_RS` is set.

## Consequences

- Users need CMake ≥ 3.21 and a C++17 compiler. They do not need libclang, Python or
  network access. The first build compiles PhysX (about 25 s of wall time on 16 cores
  for the CPU libraries), and later builds reuse `OUT_DIR`.
- An SDK upgrade is a re-run of `vendor-physx.sh` plus bridge fixes. The diff is large
  but mechanical, and `VENDORED.toml` shows exactly which upstream commit it is.
- The GPU projects (`PX_GENERATE_GPU_PROJECTS`) are vendored but not built yet. They
  need the CUDA toolkit, and the `gpu` feature in Phase 4 will enable them. Building
  GPU code from source with this setup has **not** been verified yet. That is an open
  risk for Phase 4, not for the CPU path.
- Bindgen-specific types cannot leak into the public API anyway (AGENTS.md), so pinning
  one bindgen version costs nothing.
