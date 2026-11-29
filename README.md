# bevy_physx5

[NVIDIA PhysX 5](https://github.com/NVIDIA-Omniverse/PhysX) physics for the
[Bevy](https://bevy.org) game engine. The goal is a production-grade alternative to
Avian and Rapier that uses PhysX fully, including GPU-accelerated simulation.

> [!WARNING]
> **Early development.** The PhysX 5.13 SDK is vendored and built from source. The
> plugin simulates rigid bodies with primitive and compound colliders, materials,
> mass, damping, forces, CCD and sleep on Bevy 0.20's fixed timestep, with a gizmo
> debug render, plus collision layers, sensors, collision events, spatial queries,
> contact modification and explicit pair exclusions, as well as
> mesh colliders, rigid-body joints, reduced-coordinate articulations, capsule
> character controllers and four-wheel vehicles. Releases stay in the 0.x series
> while real-world use informs the API. See the [roadmap](docs/roadmap.md).

If your app uses `bevy_mod_physx` 0.9, start with the
[migration guide](docs/migration-0.9.md).

## Install

Add the alpha to a Bevy 0.20 project. Cargo pulls in the matching FFI crate
and builds the vendored PhysX SDK using the tools listed below.

```sh
cargo add bevy_physx5@0.10.0-alpha.1
```

## Repository layout

| Path | Contents |
|---|---|
| [`crates/bevy_physx5`](crates/bevy_physx5) | The Bevy plugin |
| [`crates/bevy_physx5_sys`](crates/bevy_physx5_sys) | Vendored PhysX SDK, C++ bridge, FFI declarations |
| [`examples/`](examples/README.md) | Runnable examples |
| [`docs/`](docs/README.md) | Architecture, roadmap, decision records, research |
| [`legacy/`](legacy/README.md) | The inherited `bevy_mod_physx` 0.9.0, kept as a porting reference |

## Building

Requirements: Rust (MSRV follows Bevy, currently 1.97.1), CMake ≥ 3.21, a C++17
compiler (GCC or Clang on Linux, MSVC on Windows), and optionally Ninja. The first build
compiles PhysX and takes a minute or two. Later builds reuse it.

```sh
cargo test --workspace
cargo run --release --example cube_stacks
```

The examples render, so on Linux they need Bevy's
[dependencies](https://github.com/bevyengine/bevy/blob/main/docs/linux_dependencies.md).

Linux x86_64 and Windows x86_64 are the supported platforms. See
[architecture](docs/architecture.md#platform-support).

## Acknowledgments

Thanks to Alex Kocharin and the contributors to
[rlidwka/bevy_mod_physx](https://github.com/rlidwka/bevy_mod_physx), the project
that `bevy_physx5` started from. It bridged Bevy and Embark Studios'
[physx-rs](https://github.com/EmbarkStudios/physx-rs) bindings. The current
workspace builds the PhysX SDK from source and owns its binding layer. See
[the design analysis](docs/analysis.md) for the reasons behind the rewrite.

### Original release history

|[]()           |[]()                                                                                                    |[]()          |[]()           |
|---------------|--------------------------------------------------------------------------------------------------------|--------------|---------------|
| published     | [0.9.x](https://crates.io/crates/bevy_mod_physx)                                                       | Bevy 0.17    | PhysX 5       |
|               | [0.8.x](https://crates.io/crates/bevy_mod_physx)                                                       | Bevy 0.16    | PhysX 5       |
|               | [0.7.x](https://crates.io/crates/bevy_mod_physx)                                                       | Bevy 0.15    | PhysX 5       |
|               | [0.6.x](https://crates.io/crates/bevy_mod_physx)                                                       | Bevy 0.14    | PhysX 5       |
|               | [0.5.x](https://crates.io/crates/bevy_mod_physx)                                                       | Bevy 0.13    | PhysX 5       |
|               | [0.4.x](https://crates.io/crates/bevy_mod_physx)                                                       | Bevy 0.12    | PhysX 5       |
|               | [0.2.x - 0.3.x](https://crates.io/crates/bevy_mod_physx)                                               | Bevy 0.11    | PhysX 5       |
|               |                                                                                                        |              |               |
| git tags      | [git:a21b570](https://github.com/rlidwka/bevy_mod_physx/tree/a21b570b20a1e7ac22b5c86c54fcc1597760f2ec) | Bevy 0.11    | PhysX 4       |
| (unpublished) | [git:43ae89e](https://github.com/rlidwka/bevy_mod_physx/tree/43ae89e013daf00ef841611149420fb4d04c2a4f) | Bevy 0.10    | PhysX 5       |
|               | [git:8f66a99](https://github.com/rlidwka/bevy_mod_physx/tree/8f66a9965eb461794856898ca44a1faf13c295ab) | Bevy 0.10    | PhysX 4       |
|               |                                                                                                        |              |               |
| other crates  | [bevy_mod_physx](https://github.com/MasterOfMarkets/bevy_mod_physx) v0.1.0                             | Bevy 0.10    | deprecated    |
|               | [bevy_prototype_physx](https://github.com/superdump/bevy_prototype_physx)                              | Bevy 0.2-0.5 | unknown       |
|               | [bevy_physx](https://crates.io/crates/bevy_physx)                                                      |              | never existed |
|               |                                                                                                        |              |               |

*Note from the original project: you can find PhysX 4 version of this crate. It exists because PhysX 5 bindings don't have Vehicle API. It is not officially supported nor published to crates.io, and may get removed in the future.*

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or <https://www.apache.org/licenses/LICENSE-2.0>)
- MIT license ([LICENSE-MIT](LICENSE-MIT) or <https://opensource.org/licenses/MIT>)

at your option. The code inherited from [rlidwka/bevy_mod_physx](https://github.com/rlidwka/bevy_mod_physx) was released under the MIT license by its original authors; see [docs/licensing.md](docs/licensing.md).

Unless you explicitly state otherwise, any contribution intentionally submitted for inclusion in the work by you, as defined in the Apache-2.0 license, shall be dual licensed as above, without any additional terms or conditions.

NVIDIA PhysX is a separate product licensed by NVIDIA under its own terms.
