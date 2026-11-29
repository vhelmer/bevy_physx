# ADR 0019: Material slots for meshes and height-field holes

- Status: Accepted
- Date: 2026-11-30

## Context

Terrain and level geometry mix surfaces, such as ice and rock on one triangle mesh
or grass and mud on one height field. O3DE assigns materials to mesh slots and to
height-field samples, and cuts holes in terrain for caves and tunnels. PhysX stores
a material index per triangle in a cooked triangle mesh and per triangle in a height
field, where the index `PxHeightFieldMaterial::eHOLE` removes the triangle. A shape
holds a material table that the indices select from; with one material, PhysX
ignores the indices.

## Decision

- **Indices on the asset.** `ColliderMesh::with_material_indices` gives a triangle
  mesh one index per triangle and a height field one per cell (both triangles of the
  cell), with `ColliderMesh::HOLE` for a hole. Cooking validates the counts and
  ranges, so bad data becomes a cooking error, not a panic. Cooked triangle meshes
  carry the indices inside PhysX's data; height fields store them in the cached
  file, whose format moves to version 2. Version 1 files still load.
- **Slots on the collider.** `ColliderMaterials(Vec<PhysicsMaterial>)` replaces the
  collider's single material with a table. The backend shares each slot's PhysX
  material by value like any other material. It records the highest index of each
  mesh once when the mesh is created, and a collider whose mesh uses an index without
  a slot, or a primitive with several slots, gets a `PhysicsError`. One slot serves
  every index, as in PhysX.
- **Hits.** Ray and shape hits report `material_index`, read from the mesh before
  the triangle index is mapped back to the cooking order, so game code can find the
  surface without the asset.

## Consequences

- Indices are part of the asset: two colliders sharing a mesh share its indices but
  may use different slot tables.
- Holes are geometry: they apply whether or not the collider has slots, to
  simulation, queries and character controllers.
- Changing slots rebuilds the shape, like changing its material.
