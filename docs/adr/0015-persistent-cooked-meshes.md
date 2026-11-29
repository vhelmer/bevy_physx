# ADR 0015: Store prepared collider meshes for a specific PhysX build

- Status: Accepted
- Date: 2026-11-29
- Extends: [ADR 0007](0007-mesh-colliders-and-cooking.md)

## Context

Bevy apps currently cook source mesh assets on the task pool. Shipped assets
can avoid that work by supplying the output of the same cooking path.
PhysX's native convex and triangle mesh readers use internal counts, offsets
and indices from the input stream.

## Decision

`ColliderMesh::cook` runs the existing cooking logic with explicit scene
tolerances and optional CUDA mesh data. It returns a `CookedColliderMesh` whose
clones share the prepared data. The versioned file format stores native cooked
bytes for convex and triangle meshes and quantized samples, dimensions, scale
and offset for height fields. The header carries a fingerprint of the vendored
PhysX build ID and target platform, the cooking scales and the GPU data flag.
A checksum detects accidental corruption.

Decoding is an explicit unsafe operation for trusted files. Envelope validation
does not authenticate native bytes or validate every PhysX structure. Runtime
assets use the existing `Assets<ColliderMesh>` entry point. `Prepare` checks
scene compatibility and installs cooked data directly. Native mesh references
use the existing scene and shape lifetime rules.

## Consequences

An asset pipeline prepares files once for the intended PhysX build and target.
The user can retain source geometry for recooking after changes to the SDK or
scene tolerances. CUDA-ready convex and triangle meshes can also load on CPU.
An incompatible replacement removes the invalid mesh from the scene and marks
affected colliders with a `PhysicsError`. A compatible replacement rebuilds
those colliders and clears the error.
