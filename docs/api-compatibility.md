# Public API compatibility

`bevy_physx5` exposes Bevy-facing components, resources and systems through the
crate root and its prelude. Those paths and their documented Cargo features are
part of the Rust API. `bevy_physx5_sys` exposes generated Rust bindings to the C
bridge. The native bridge also reports `BPX_BRIDGE_ABI_VERSION`, which is
incremented for incompatible changes to the bridge header.

The first `bevy_physx5` tag without a pre-release suffix establishes the
automatic baseline for the rewritten plugin. Applications using the earlier crate
can follow the [0.9 migration guide](migration-0.9.md).

## Release lines

Patch releases within a 0.x minor line preserve the published Rust API. A new
0.x minor release may change the API, including Bevy types in public signatures
when the supported Bevy version changes. The two workspace crates share a
version and a release tag. Record breaking changes in the changelog and update
the migration notes when application code needs to change.

## Continuous integration

The Public API job builds the documentation with all Cargo features and checks
both crates with `cargo-semver-checks` using default and all features. It uses
the highest reachable release tag of the form `vX.Y.Z`. A manual workflow run
can select a different tag or commit with the `semver_baseline` input. Before
there is a release tag, the job builds the documentation and reports that the
comparison was skipped.

The job determines the release type from the numeric workspace versions so
that a development suffix such as `-dev` cannot bypass the patch checks.
`DOCS_RS=1` skips the native build for Rust API checks, including the CUDA
feature. Runtime and native ABI coverage comes from the build and test jobs.
[cargo-semver-checks documentation](https://github.com/obi1kenobi/cargo-semver-checks#usage)

## Local checks

Given a release tag, run the same checks with a recent `cargo-semver-checks`
and Python 3.11 or later. For a specific baseline revision, pass it as an
argument to the baseline script.

```bash
(
    set -e
    baseline=$(python3 scripts/semver-baseline.py)
    revision=$(sed -n 's/^revision=//p' <<< "$baseline")
    release_type=$(sed -n 's/^release_type=//p' <<< "$baseline")
    if [[ -n "$revision" ]]; then
        for features in --default-features --all-features; do
            DOCS_RS=1 cargo semver-checks check-release \
                -p bevy_physx5 -p bevy_physx5_sys "$features" \
                --baseline-rev "$revision" --release-type "$release_type"
        done
    fi
)
```
