# ADR 0022: Signed distance fields for dynamic triangle meshes

- Status: Accepted
- Date: 2026-11-30

## Context

Dynamic bodies could not have triangle-mesh colliders: PhysX cannot simulate a hollow
surface or compute its mass. Concave props therefore needed convex hulls or, since
ADR 0021, a convex decomposition. PhysX 5 can cook a signed distance field (SDF) into
a triangle mesh. The mesh then collides as a solid and has a mass. The `PxSDFDesc`
header still says that SDF colliders need the GPU solver, but the PhysX changelog
(5.5) added SDF contacts on the CPU, and our tests confirm them.

Measured limits, CPU contact generation:

- SDF meshes collide with primitives, convex hulls, planes, other SDF meshes and
  triangle meshes. For a triangle mesh without an SDF, the vertices of the coarser
  mesh are tested against the other's field.
- There is no triangle-mesh against height-field pair on the CPU
  (`PxcInvalidContactPair` in `PxcContactMethodImpl.cpp`). The GPU narrow phase has
  one.
- The field must describe a closed surface. Render meshes repeat positions along
  normal and UV seams, which PhysX reports as holes ("Input mesh is not watertight").

## Decision

- `ColliderMesh::with_sdf(spacing)` and `ColliderConstructor::SdfTriangles { spacing }`
  cook a triangle mesh with an SDF of that cell size. Settings PhysX offers beyond the
  spacing (sparse subgrids of 6 cells with 16-bit samples, as in the PhysX snippets)
  stay internal.
- The bridge allows triangle meshes with an SDF wherever a convex shape is allowed
  on rigid bodies, and computes their mass. `bpx_mesh_has_sdf` tells the plugin, so
  cooked-mesh files need no new format: the SDF is part of the PhysX stream.
- Before cooking an SDF, the plugin welds vertices closer than 1e-5 of the mesh
  diagonal. The triangle order is unchanged, so face indices in hits stay valid.
- The field is limited to 256 cells along each axis of the mesh bounds, which keeps
  cooking time and memory bounded. Larger requests are errors, not silent clamps.
- SDF meshes take no material indices (PhysX uses material 0 for them) and cannot be
  query shapes.
- In CPU scenes that hold both an SDF mesh and a height field, a one-time warning says
  they do not collide. The documentation says the same.

## Consequences

- Concave dynamic props work in CPU and GPU scenes, without the dependency of
  ADR 0021. Decomposition remains useful for cheaper collision, for queries with the
  parts, and for meshes that are not closed.
- Cooking an SDF costs far more than cooking triangles. It runs on the async compute
  pool like other cooking, and `CookedColliderMesh` stores the result.
- Bridge ABI 23 adds the spacing parameter to `bpx_cook_triangle_mesh` and
  `bpx_mesh_has_sdf`.
- The GPU-only feature policy planned for Phase 8 is decided with the first feature
  that needs it (cloth, 8c), not here.
