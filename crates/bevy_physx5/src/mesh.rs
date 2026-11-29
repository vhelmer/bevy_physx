//! Mesh colliders: the [`ColliderMesh`] asset, its background cooking, and
//! [`ColliderConstructor`] for building colliders from render meshes.

use std::sync::Arc;

use bevy::asset::{AssetEvent, AssetId};
use bevy::mesh::{Indices, Mesh, Mesh3d, PrimitiveTopology, VertexAttributeValues};
use bevy::platform::collections::HashMap;
use bevy::prelude::*;
use bevy::tasks::{AsyncComputeTaskPool, Task, block_on};

use crate::backend::{CookedMesh, MeshInfo, MeshKind, Physics};
use crate::sync::PendingChanges;
use crate::{Collider, PhysicsBackend};

/// Collision geometry made from vertices, used through [`Collider::Mesh`].
///
/// Adding or changing the asset cooks it into PhysX's format on the
/// [`AsyncComputeTaskPool`]; colliders using it are built once cooking finishes, and
/// rebuilt when the asset changes. A mesh that cannot be cooked gives its colliders a
/// [`PhysicsError`](crate::PhysicsError).
///
/// Mesh colliders need Bevy's `AssetPlugin`, which `DefaultPlugins` include.
#[derive(Asset, TypePath, Debug, Clone, PartialEq)]
pub struct ColliderMesh {
    data: MeshData,
}

#[derive(Debug, Clone, PartialEq)]
enum MeshData {
    ConvexHull {
        points: Vec<Vec3>,
    },
    Triangles {
        vertices: Vec<Vec3>,
        triangles: Vec<[u32; 3]>,
    },
    HeightField {
        rows: u32,
        columns: u32,
        heights: Vec<f32>,
        size: Vec2,
    },
}

/// The kinds of [`ColliderMesh`].
#[derive(Reflect, Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[reflect(Debug, PartialEq, Hash)]
pub enum ColliderMeshKind {
    /// The convex hull of the points: cheap, and allowed on every body.
    ConvexHull,
    /// The exact triangles, hollow inside. Only for static and kinematic bodies.
    Triangles,
    /// A grid of heights. Only for static and kinematic bodies.
    HeightField,
}

impl ColliderMesh {
    /// The convex hull of at least four points that do not lie in one plane. PhysX
    /// reduces hulls to at most 255 vertices.
    pub fn convex_hull(points: impl Into<Vec<Vec3>>) -> Self {
        Self {
            data: MeshData::ConvexHull {
                points: points.into(),
            },
        }
    }

    /// A triangle mesh. Each triangle lists three indices into `vertices`,
    /// counter-clockwise when seen from outside.
    pub fn triangles(vertices: impl Into<Vec<Vec3>>, triangles: impl Into<Vec<[u32; 3]>>) -> Self {
        Self {
            data: MeshData::Triangles {
                vertices: vertices.into(),
                triangles: triangles.into(),
            },
        }
    }

    /// A height field of `rows * columns` heights in row-major order: the height at
    /// row `r` and column `c` is `heights[r * columns + c]`. Rows run along X and
    /// columns along Z; the field spans `size` and is centered on the collider.
    pub fn height_field(rows: u32, columns: u32, heights: impl Into<Vec<f32>>, size: Vec2) -> Self {
        Self {
            data: MeshData::HeightField {
                rows,
                columns,
                heights: heights.into(),
                size,
            },
        }
    }

    /// Collision geometry from a render mesh's positions and, for
    /// [`ColliderMeshKind::Triangles`], its triangle list. Returns `None` if the mesh
    /// has no `Float32x3` positions, is not a triangle list, or `kind` is
    /// [`ColliderMeshKind::HeightField`].
    pub fn from_mesh(mesh: &Mesh, kind: ColliderMeshKind) -> Option<Self> {
        let Some(VertexAttributeValues::Float32x3(positions)) =
            mesh.attribute(Mesh::ATTRIBUTE_POSITION)
        else {
            return None;
        };
        let vertices: Vec<Vec3> = positions.iter().map(|&p| Vec3::from(p)).collect();
        match kind {
            ColliderMeshKind::ConvexHull => Some(Self::convex_hull(vertices)),
            ColliderMeshKind::Triangles => {
                if mesh.primitive_topology() != PrimitiveTopology::TriangleList {
                    return None;
                }
                let indices: Vec<u32> = match mesh.indices() {
                    Some(Indices::U16(i)) => i.iter().map(|&i| u32::from(i)).collect(),
                    Some(Indices::U32(i)) => i.clone(),
                    None => (0..vertices.len() as u32).collect(),
                };
                let (triangles, _) = indices.as_chunks::<3>();
                Some(Self::triangles(vertices, triangles.to_vec()))
            }
            ColliderMeshKind::HeightField => None,
        }
    }

    pub fn kind(&self) -> ColliderMeshKind {
        match self.data {
            MeshData::ConvexHull { .. } => ColliderMeshKind::ConvexHull,
            MeshData::Triangles { .. } => ColliderMeshKind::Triangles,
            MeshData::HeightField { .. } => ColliderMeshKind::HeightField,
        }
    }
}

/// Builds a [`Collider::Mesh`] from the entity's [`Mesh3d`] once the mesh is loaded,
/// then removes itself. Useful for meshes loaded from glTF files.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Eq)]
#[reflect(Component, Debug, PartialEq)]
pub enum ColliderConstructor {
    ConvexHull,
    Triangles,
}

/// Validates the data and cooks it. Runs on a task pool thread.
fn cook(physics: &Physics, data: &MeshData, gpu: bool) -> Result<CookedMesh, String> {
    let finite = |points: &[Vec3]| points.iter().all(|p| p.is_finite());
    match data {
        MeshData::ConvexHull { points } => {
            if points.len() < 4 || !finite(points) {
                return Err(format!(
                    "a convex hull needs at least 4 finite points, got {}",
                    points.len()
                ));
            }
            physics
                .cook_convex(points, gpu)
                .map(CookedMesh::Convex)
                .map_err(|e| format!("cannot cook the convex hull (are the points coplanar?): {e}"))
        }
        MeshData::Triangles {
            vertices,
            triangles,
        } => {
            if vertices.len() < 3 || triangles.is_empty() || !finite(vertices) {
                return Err(
                    "a triangle mesh needs finite vertices and at least one triangle".into(),
                );
            }
            if let Some(t) = triangles
                .iter()
                .flatten()
                .find(|&&i| i as usize >= vertices.len())
            {
                return Err(format!(
                    "triangle index {t} is out of range for {} vertices",
                    vertices.len()
                ));
            }
            physics
                .cook_triangles(vertices, triangles, gpu)
                .map(CookedMesh::Triangles)
                .map_err(|e| format!("cannot cook the triangle mesh: {e}"))
        }
        MeshData::HeightField {
            rows,
            columns,
            heights,
            size,
        } => {
            if *rows < 2 || *columns < 2 {
                return Err(format!(
                    "a height field needs at least 2 x 2 heights, got {rows} x {columns}"
                ));
            }
            if heights.len() as u64 != u64::from(*rows) * u64::from(*columns) {
                return Err(format!(
                    "a {rows} x {columns} height field needs {} heights, got {}",
                    u64::from(*rows) * u64::from(*columns),
                    heights.len()
                ));
            }
            if !(size.is_finite() && size.x > 0.0 && size.y > 0.0)
                || !heights.iter().all(|h| h.is_finite())
            {
                return Err("height field heights must be finite and its size positive".into());
            }
            // PhysX stores heights as 16-bit integers times a scale.
            let max = heights.iter().fold(0.0f32, |m, h| m.max(h.abs()));
            let height_scale = if max > 0.0 {
                max / f32::from(i16::MAX)
            } else {
                1.0
            };
            Ok(CookedMesh::HeightField {
                rows: *rows,
                columns: *columns,
                heights: heights
                    .iter()
                    .map(|h| (h / height_scale).round() as i16)
                    .collect(),
                info: MeshInfo {
                    kind: MeshKind::HeightField,
                    scale: Vec3::new(
                        size.x / (*rows - 1) as f32,
                        height_scale,
                        size.y / (*columns - 1) as f32,
                    ),
                    offset: Vec3::new(-size.x / 2.0, 0.0, -size.y / 2.0),
                },
            })
        }
    }
}

/// Cooking tasks and failures by asset.
#[derive(Resource, Default)]
pub(crate) struct MeshCooking {
    tasks: HashMap<AssetId<ColliderMesh>, Task<Result<CookedMesh, String>>>,
    failures: HashMap<AssetId<ColliderMesh>, String>,
}

impl MeshCooking {
    /// Why the mesh of `id` could not be created, if it failed.
    pub(crate) fn failure(&self, id: AssetId<ColliderMesh>) -> Option<&str> {
        self.failures.get(&id).map(String::as_str)
    }
}

/// Starts cooking new and changed meshes, creates the PhysX meshes of finished tasks,
/// and marks the colliders that use them. Runs in `Prepare` before reconciliation.
pub(crate) fn cook_meshes(
    mut events: MessageReader<AssetEvent<ColliderMesh>>,
    assets: Res<Assets<ColliderMesh>>,
    mut cooking: ResMut<MeshCooking>,
    mut backend: ResMut<PhysicsBackend>,
    mut pending: ResMut<PendingChanges>,
    colliders: Query<(Entity, &Collider)>,
) {
    let cooking = &mut *cooking;
    let physics = Arc::clone(backend.scene.physics());
    let gpu = backend.scene.uses_gpu();
    for event in events.read() {
        match *event {
            AssetEvent::Added { id } | AssetEvent::Modified { id } => {
                let Some(asset) = assets.get(id) else {
                    continue;
                };
                let (physics, data) = (Arc::clone(&physics), asset.data.clone());
                // Replacing a running task drops it, which cancels it.
                cooking.tasks.insert(
                    id,
                    AsyncComputeTaskPool::get().spawn(async move { cook(&physics, &data, gpu) }),
                );
            }
            AssetEvent::Removed { id } => {
                cooking.tasks.remove(&id);
                cooking.failures.remove(&id);
                backend.scene.release_mesh(id);
            }
            AssetEvent::Unused { .. } | AssetEvent::LoadedWithDependencies { .. } => {}
        }
    }

    let finished: Vec<_> = cooking
        .tasks
        .iter()
        .filter(|(_, task)| task.is_finished())
        .map(|(&id, _)| id)
        .collect();
    if finished.is_empty() {
        return;
    }
    for &id in &finished {
        let task = cooking.tasks.remove(&id).expect("listed above");
        let result = block_on(task).and_then(|cooked| {
            backend
                .scene
                .create_mesh(id, &cooked)
                .map_err(|e| format!("PhysX cannot create the mesh: {e}"))
        });
        match result {
            Ok(()) => {
                cooking.failures.remove(&id);
            }
            Err(message) => {
                warn!("collider mesh {id}: {message}");
                cooking.failures.insert(id, message);
            }
        }
    }
    for (entity, collider) in &colliders {
        if let Collider::Mesh(handle) = collider
            && finished.contains(&handle.id())
        {
            pending.mark_collider(entity);
        }
    }
}

/// Replaces [`ColliderConstructor`]s whose render mesh is loaded with colliders.
pub(crate) fn construct_colliders(
    mut commands: Commands,
    constructors: Query<(Entity, &ColliderConstructor, &Mesh3d)>,
    meshes: Option<Res<Assets<Mesh>>>,
    mut collider_meshes: ResMut<Assets<ColliderMesh>>,
) {
    let Some(meshes) = meshes else {
        return;
    };
    for (entity, constructor, mesh) in &constructors {
        let Some(mesh) = meshes.get(&mesh.0) else {
            continue;
        };
        let kind = match constructor {
            ColliderConstructor::ConvexHull => ColliderMeshKind::ConvexHull,
            ColliderConstructor::Triangles => ColliderMeshKind::Triangles,
        };
        let mut e = commands.entity(entity);
        e.remove::<ColliderConstructor>();
        match ColliderMesh::from_mesh(mesh, kind) {
            Some(collider_mesh) => {
                e.insert(Collider::Mesh(collider_meshes.add(collider_mesh)));
            }
            None => {
                let message =
                    "ColliderConstructor needs a triangle-list mesh with Float32x3 positions";
                warn!("{entity}: {message}");
                e.insert(crate::PhysicsError {
                    message: message.into(),
                });
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn render_meshes_convert() {
        let cube = Mesh::from(Cuboid::new(1.0, 2.0, 3.0));
        let hull = ColliderMesh::from_mesh(&cube, ColliderMeshKind::ConvexHull).unwrap();
        assert_eq!(hull.kind(), ColliderMeshKind::ConvexHull);
        let MeshData::Triangles { triangles, .. } =
            ColliderMesh::from_mesh(&cube, ColliderMeshKind::Triangles)
                .unwrap()
                .data
        else {
            panic!("expected triangles");
        };
        assert_eq!(triangles.len(), 12);
        assert!(ColliderMesh::from_mesh(&cube, ColliderMeshKind::HeightField).is_none());
    }
}
