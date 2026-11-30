# ADR 0025: Soft bodies

- Status: Accepted
- Date: 2026-11-30

## Context

PhysX 5 simulates soft bodies with the finite element method on the GPU
(`PxDeformableVolume`). A soft body needs two tetrahedron meshes: a collision mesh
that follows its surface, and a coarser simulation mesh of voxels. PhysX extensions
build both from a closed triangle mesh, which takes tens of milliseconds for the
meshes games use. Render meshes have no tetrahedra, so they have to follow the
simulation some other way.

Cloth (ADR 0023) already copies a render mesh per entity, pins vertices to bodies and
re-creates those pins when the bodies are re-created. This ADR settles what soft
bodies reuse from cloth and how they differ.

## Decision

- **A render mesh drives it.** `SoftBody` on an entity with a closed `Mesh3d` builds
  the soft body from the welded mesh in world space. Like cloth, the entity draws its
  own copy, whose positions and normals follow the simulation, and removing the
  component restores the original mesh.
- **Embedding, not skinning.** Each welded render vertex is bound to the closest
  tetrahedron of the collision mesh with barycentric coordinates. After each step,
  the bridge copies the collision mesh positions from the device and interpolates
  the render vertices. Applications need no tetrahedra, and the render mesh keeps its
  own detail.
- **Surface subdivision.** Before building the tetrahedra, the surface is subdivided
  to edges no longer than one simulation voxel, as the PhysX box helper does. Large
  triangles, like the faces of a box, otherwise give slivers that blow up.
- **Cooking in the background.** `bpx_cook_soft_body` builds both meshes into bytes
  without touching a scene, so it runs on the `AsyncComputeTaskPool` like collider
  meshes. Creating the soft body from the bytes takes about a millisecond. A new soft
  body starts a few steps after it is spawned, and a changed one keeps simulating
  until its replacement is ready. Cloth needs no cooking and is still created in
  place.
- **Shared pins.** `ClothPin` and `ClothPinTarget` become `DeformablePin` and
  `PinTarget`, used by both components. The backend keeps one pin list per
  deformable, released before the bodies it holds on to. The plugin's systems for
  both components are one generic implementation.
- **Defaults.** Soft rubber: a stiffness (Young's modulus) of 1e5 Pa, a Poisson's
  ratio of 0.45, 10 voxels along the longest side and 30 solver iterations.
  Self-collision is off, since few shapes fold into themselves and it costs time.

## Consequences

- A render mesh whose vertices only sit at the corners, such as a Bevy cuboid, is
  simulated correctly but drawn with linear faces; subdivided meshes show the
  deformation.
- The volume mesh behind a soft body is not counted by PhysX: `BpxObjectCounts`
  counts soft bodies, which own their meshes, and their materials.
- Renaming the pin types is a breaking change only against unreleased cloth API.
