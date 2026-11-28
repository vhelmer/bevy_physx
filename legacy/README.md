# Legacy `bevy_mod_physx` 0.9.0

This directory is the inherited crate, the last upstream release from
[rlidwka/bevy_mod_physx](https://github.com/rlidwka/bevy_mod_physx), kept unchanged
as a **reference** while features are ported to `crates/bevy_physx5`. The workspace
excludes it and CI does not build it.

- It targets Bevy 0.17 and the archived `physx`/`physx-sys` crates (PhysX 5.1). Its
  build needs `clang++`.
- `docs/analysis.md` lists its known defects. Port behaviour from it, not its patterns.
- A feature leaves this directory once it is ported and covered by tests. The whole
  directory is deleted when the roadmap's Phase 3 is complete.

The code is MIT-licensed by its original authors. See `../LICENSE-MIT`.
