# Licensing and attribution

## This project

- The project is licensed under **`MIT OR Apache-2.0`**, at the user's option. This is
  the Bevy ecosystem norm. It lets anyone use the code, and the Apache-2.0 option adds
  an explicit patent grant. The texts are in [`LICENSE-MIT`](../LICENSE-MIT) and
  [`LICENSE-APACHE`](../LICENSE-APACHE).
- The project originated as a fork of [`rlidwka/bevy_mod_physx`](https://github.com/rlidwka/bevy_mod_physx),
  created by **Alex Kocharin** and contributors and released under the **MIT License**.
  `LICENSE-MIT` is that upstream license file, renamed and with its text unchanged.
  The MIT License permits sublicensing, so inherited code can be distributed under
  either option. Its MIT notice must still always ship with it. Do not delete or
  modify `LICENSE-MIT`.
- Do not remove or rewrite upstream attribution in `Cargo.toml` (`authors`), the
  README or the changelog history. New authors are added, never substituted.
- Contributions are accepted under the same dual license. The README states this, and
  it follows the standard Rust and Bevy wording.

## Third-party code

| Component | License | Obligations |
|---|---|---|
| NVIDIA PhysX SDK (vendored in `crates/bevy_physx5_sys/physx`, 5.13.0) | Apache-2.0 (`physx/LICENSE.md`, since 5.9.1/5.11). Some bundled parts have their own terms in `physx/THIRD_PARTY_NOTICES.md` where present. | Keep the license and notice files. Ship them with source and binary distributions. Do not use NVIDIA names for endorsement. Check again on every SDK bump. |
| `parry3d` (optional dependency behind the `convex-decomposition` feature, [ADR 0021](adr/0021-convex-decomposition-with-parry.md)) | Apache-2.0 (Dimforge) | Linked as a crates.io dependency; no code is copied. Its license ships with the crate. |
| `physx-rs` (if any code is copied or adapted) | MIT OR Apache-2.0 (Embark Studios) | Keep the copyright header in each adapted file and list the files here. |

When code is adapted from another project, record the source URL and license in the
file header and in this table, in the same commit.
