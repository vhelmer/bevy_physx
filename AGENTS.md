# AGENTS.md

Instructions for AI coding agents and human contributors working in this repository.

## Project

A Bevy integration of NVIDIA PhysX 5. It aims to be a production-grade alternative to
Avian and Rapier, including GPU-accelerated simulation. The repository is a fork of
`rlidwka/bevy_mod_physx` that is being re-architected, and it publishes `bevy_physx5`
and the FFI crate `bevy_physx5_sys`.

- `crates/bevy_physx5`: the plugin. The safe wrappers over FFI live in `src/backend/`.
- `crates/bevy_physx5_sys`: the vendored PhysX SDK (`physx/`, never edit it by hand;
  use `scripts/vendor-physx.sh`), the C++ bridge (`bridge/`) and the committed bindings
  (`src/bindings.rs`, regenerated with `scripts/regen-bindings.sh`).
- `examples/`: the runnable examples (`bevy_physx5_examples`, not published). They
  enable Bevy's default features, so on Linux they need its system libraries; CI
  builds and lints them in the lint job only.
- `legacy/`: the inherited 0.9.0 crate, outside the workspace. It is a porting
  reference only. Do not build on it, and do not copy its patterns
  (`docs/analysis.md` lists its defects).

Read these before any non-trivial change:

- `docs/architecture.md`: the target design. New code follows it.
- `docs/roadmap.md`: the current phase and its exit criteria.
- `docs/adr/`: decisions that are settled. Do not reopen them without writing a new ADR.

## Language

Everything committed is written in **English**: code, comments, docs, commit messages,
issue and PR text, and agent instruction files.

## Build and test

Prerequisites: Rust at Bevy's MSRV or newer, CMake ≥ 3.21, a C++17 compiler (GCC or
Clang on Linux, MSVC on Windows) and, optionally, Ninja. The first build compiles
PhysX from source into `target/` (about half a minute on many cores). Later builds
are incremental.

```sh
cargo check --workspace                             # fastest feedback
cargo clippy --workspace --all-targets -- -D warnings   # must pass (CI gate)
cargo fmt --all --check                             # must pass (CI gate)
cargo test --workspace                              # all tests
cargo test -p bevy_physx5 --test <name>             # one integration test file
cargo test -p bevy_physx5 --features debug-render   # include the debug render
cargo run --example <name>                          # an example (see examples/)
cargo bench -p bevy_physx5 --bench sync             # sync cost by active bodies
RUSTDOCFLAGS="-D warnings" cargo doc --workspace --no-deps
```

- `PHYSX5_CONFIG=debug|checked|profile|release` selects the PhysX build. The default is
  `checked` for debug builds, which validates API use and reports problems through the
  error queue.
- After changing `bridge/include/bpx_bridge.h`, run `scripts/regen-bindings.sh`. It
  needs bindgen-cli and libclang; see the script header.
- The sanitizer job in `.github/workflows/ci.yml` shows how to run the tests under
  ASan/LSan on nightly. `scripts/lsan.supp` may only suppress intentional leaks in
  dependencies.

## Rules

- **Unsafe code.** It is allowed only in the `-sys` crate and in the plugin's
  `backend` module. Every `unsafe` block needs a `// SAFETY:` comment stating the
  invariant it relies on. Never expose raw PhysX pointers or `physx-sys` types in
  the public API, except through an explicitly unsafe raw-access escape hatch.
- **FFI lifecycle.** Never release PhysX objects from a component's `Drop`. Lifecycle
  goes through the backend queue (ADR 0002). Rust code must never run inside PhysX
  callbacks. Callbacks fill buffers that are drained after `fetchResults`.
- **No panics on user input.** Invalid geometry, failed cooking or missing assets
  must log and degrade, not panic. `unwrap`/`expect` are acceptable only for internal
  invariants, with a message explaining why the invariant holds.
- **Bevy idioms.** Use required components, hooks and observers, `Message`s, and
  `Reflect` on every public component and resource. Do not add new bundles or custom
  timestep machinery.
- **Tests.** Every behavioural change needs a headless integration test: spawn,
  step, assert. A change to lifecycle code also needs a leak check (PhysX object
  counts back to baseline).
- **Formatting.** New and rewritten files use standard `cargo fmt`. Do not
  mass-reformat inherited files that are scheduled for replacement. Change only the
  lines you touch.
- **Dependencies.** Ask before adding a new dependency. Prefer what Bevy already
  pulls in.
- **Licensing.** The project is `MIT OR Apache-2.0`. `LICENSE-MIT` is the unmodified
  upstream license; keep it, along with the upstream authorship and attribution.
  Record any adapted third-party code in `docs/licensing.md`.

## Changes and commits

- Keep commits focused, with an imperative English subject line (for example
  `add active-actor readback`).
- Update `CHANGELOG.md` (under an `Unreleased` heading) for user-visible changes.
- Update `docs/architecture.md` in the same change when the design moves. Record a
  new or superseded decision as a new ADR.
- Never commit `CLAUDE.local.md`, `.env` files, or editor and agent local settings.
