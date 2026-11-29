# ADR 0014: Record OmniPVD files from the shared PhysX instance

- Status: Accepted
- Date: 2026-11-29
- Supersedes: the disabled OmniPVD runtime build in [ADR 0004](0004-vendored-sdk-and-build.md)

## Context

OmniPVD writes PhysX state as a versioned binary stream. The SDK associates
one writer with its process-wide physics instance. Starting capture requires
every scene to be idle and must be synchronized with SDK object creation and
destruction. Separate Bevy worlds can step their scenes independently.

## Decision

The `omni-pvd` Cargo feature builds and statically links the vendored
`PVDRuntime` in `debug`, `checked` and `profile` SDK configurations. The
first app to acquire PhysX can request capture via
`PhysicsPlugin::omni_pvd_capture`. The bridge attaches the recorder to
`PxPhysics` and starts sampling while initialization is still exclusive.

The bridge owns a native write stream that creates a new file using the
platform's pathname encoding. It flushes completed simulation steps under the
SDK writer lock. The stream stays alive through physics and recorder teardown
and closes before the foundation is released.

## Consequences

The file includes all scenes on that PhysX instance until its last owner is
released. The plugin reports capture errors through logging and
`PhysicsStats::omni_pvd_active` while physics continues. Native `release`
builds lack OmniPVD instrumentation. An optimized Cargo build can use
the native `profile` configuration.

Use a compatible OmniPVD reader for file inspection. The bridge supports file
capture configured at startup.
