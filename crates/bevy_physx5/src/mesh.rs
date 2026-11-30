//! Mesh colliders: the [`ColliderMesh`] asset, its background cooking, and
//! [`ColliderConstructor`] for building colliders from render meshes.

use std::sync::Arc;

use bevy::asset::{AssetEvent, AssetId};
use bevy::mesh::{Indices, Mesh, Mesh3d, PrimitiveTopology, VertexAttributeValues};
use bevy::platform::collections::{HashMap, HashSet};
use bevy::prelude::*;
use bevy::tasks::{AsyncComputeTaskPool, Task, block_on};

use bevy_physx5_sys as sys;

use crate::backend::{CookedMesh, MeshInfo, MeshKind, Physics, Scene};
use crate::sync::PendingChanges;
use crate::{Collider, CookedColliderMesh, MeshCookingError, MeshCookingSettings, PhysicsBackend};

/// Collision geometry made from vertices, used through [`Collider::Mesh`].
///
/// Adding or changing the asset cooks it into PhysX's format on the
/// [`AsyncComputeTaskPool`]; colliders using it are built once cooking finishes, and
/// rebuilt when the asset changes. A mesh that cannot be cooked gives its colliders a
/// [`PhysicsError`](crate::PhysicsError).
///
/// Assets made from a [`CookedColliderMesh`] are installed in the next physics step
/// that receives their asset event.
///
/// Mesh colliders need Bevy's `AssetPlugin`, which `DefaultPlugins` include.
#[derive(Asset, TypePath, Debug, Clone, PartialEq)]
pub struct ColliderMesh {
    data: MeshData,
    /// Material indices: one per triangle or height-field cell, or none.
    materials: Vec<u16>,
    /// The cell size of the signed distance field to cook, if any.
    sdf: Option<f32>,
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
    Cooked(CookedColliderMesh),
}

/// The kinds of [`ColliderMesh`].
#[derive(Reflect, Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[reflect(Debug, PartialEq, Hash)]
#[non_exhaustive]
pub enum ColliderMeshKind {
    /// The convex hull of the points: cheap, and allowed on every body.
    ConvexHull,
    /// The exact triangles, hollow inside. Only for static and kinematic bodies, unless
    /// cooked with a signed distance field ([`ColliderMesh::with_sdf`]).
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
            materials: Vec::new(),
            sdf: None,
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
            materials: Vec::new(),
            sdf: None,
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
            materials: Vec::new(),
            sdf: None,
        }
    }

    /// The largest number of signed-distance-field cells along any axis of a mesh's
    /// bounds; see [`with_sdf`](Self::with_sdf).
    pub const MAX_SDF_CELLS: u32 = bevy_physx5_sys::BPX_SDF_MAX_CELLS;

    /// Also cooks a signed distance field (SDF) for a triangle mesh, with cubic cells
    /// of size `spacing` in the mesh's own units. Dynamic bodies may then use the
    /// mesh, which collides as a solid: concave props, containers and gears keep their
    /// shape instead of becoming convex hulls. Works in CPU and GPU scenes.
    ///
    /// The mesh must be closed. A smaller spacing follows fine details more closely,
    /// takes longer to cook and uses more memory; at most
    /// [`MAX_SDF_CELLS`](Self::MAX_SDF_CELLS) cells fit along any axis of the mesh's
    /// bounds. SDF meshes take no material indices and cannot be query shapes. Has no
    /// effect on other kinds of mesh, which report an error when cooked.
    pub fn with_sdf(mut self, spacing: f32) -> Self {
        self.sdf = Some(spacing);
        self
    }

    /// Marks a height-field cell in [`with_material_indices`](Self::with_material_indices)
    /// as a hole: nothing collides with it or is hit by queries there.
    pub const HOLE: u16 = u16::MAX;

    /// Gives each triangle, or each height-field cell, a material index: the slot of
    /// [`ColliderMaterials`](crate::ColliderMaterials) it uses. A triangle mesh takes
    /// one index per triangle; a height field one per cell, `(rows - 1) * (columns - 1)`
    /// in row-major order, each below 127 or [`HOLE`](Self::HOLE). Convex hulls and
    /// already cooked meshes take none. Ray and shape hits report the index as
    /// `material_index`.
    pub fn with_material_indices(mut self, indices: impl Into<Vec<u16>>) -> Self {
        self.materials = indices.into();
        self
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
        match kind {
            ColliderMeshKind::ConvexHull => Some(Self::convex_hull(
                positions.iter().map(|&p| Vec3::from(p)).collect::<Vec<_>>(),
            )),
            ColliderMeshKind::Triangles => {
                let (vertices, triangles) = mesh_triangles(mesh)?;
                Some(Self::triangles(vertices, triangles))
            }
            ColliderMeshKind::HeightField => None,
        }
    }

    /// The collision geometry represented by this asset.
    pub fn kind(&self) -> ColliderMeshKind {
        match &self.data {
            MeshData::ConvexHull { .. } => ColliderMeshKind::ConvexHull,
            MeshData::Triangles { .. } => ColliderMeshKind::Triangles,
            MeshData::HeightField { .. } => ColliderMeshKind::HeightField,
            MeshData::Cooked(cooked) => cooked.kind(),
        }
    }

    /// Cooks this collider for persistent storage with the given settings.
    ///
    /// This runs synchronously. Use it in an asset build or on a background worker.
    /// If a PhysX app is already running in this process, its tolerances must match
    /// the requested settings. Already cooked assets can be reused with compatible
    /// settings.
    pub fn cook(
        &self,
        settings: MeshCookingSettings,
    ) -> Result<CookedColliderMesh, MeshCookingError> {
        if !settings.is_valid() {
            return Err(MeshCookingError::InvalidSettings);
        }
        let tolerances = settings.tolerances();
        if let MeshData::Cooked(cooked) = &self.data
            && self.sdf.is_none()
        {
            cooked.data_for(tolerances, settings.gpu)?;
            return Ok(cooked.clone());
        }
        let physics = Physics::acquire(tolerances).map_err(|error| {
            MeshCookingError::CookingFailed(format!(
                "cannot initialize PhysX for mesh cooking: {error}"
            ))
        })?;
        cook(
            &physics,
            &self.data,
            &self.materials,
            self.sdf,
            settings.gpu,
        )
        .map(|cooked| CookedColliderMesh::new(cooked, settings))
        .map_err(MeshCookingError::CookingFailed)
    }
}

impl From<CookedColliderMesh> for ColliderMesh {
    fn from(cooked: CookedColliderMesh) -> Self {
        Self {
            data: MeshData::Cooked(cooked),
            materials: Vec::new(),
            sdf: None,
        }
    }
}

/// Builds a [`Collider::Mesh`] from the entity's [`Mesh3d`] once the mesh is loaded,
/// then removes itself. Useful for meshes loaded from glTF files.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq)]
#[reflect(Component, Debug, PartialEq)]
#[non_exhaustive]
pub enum ColliderConstructor {
    /// Builds a convex hull from the render mesh's vertices.
    ConvexHull,
    /// Builds a triangle collider from the render mesh's faces.
    Triangles,
    /// Builds a triangle collider with a signed distance field of the given cell size,
    /// which dynamic bodies may have; see [`ColliderMesh::with_sdf`]. The render mesh
    /// must be closed.
    SdfTriangles {
        /// The cell size, in the render mesh's units.
        spacing: f32,
    },
    /// Splits the render mesh into convex hulls with V-HACD, on a background thread,
    /// and spawns one child collider per hull, marked
    /// [`ConvexDecompositionPart`](crate::ConvexDecompositionPart). The children join
    /// the entity's body, so a dynamic body gets a concave compound shape.
    #[cfg(feature = "convex-decomposition")]
    ConvexDecomposition(crate::ConvexDecompositionSettings),
}

/// Builds colliders for the render meshes in an entity's hierarchy, such as a glTF
/// scene: every descendant with a [`Mesh3d`] and no collider gets a
/// [`ColliderConstructor`], and so does the entity itself.
///
/// A mesh's constructor comes from the first [`Name`] found in `by_name`, looking at
/// the mesh entity and then its ancestors up to this entity, because glTF puts node
/// names on the parents of the mesh entities. Without a match, `constructor` applies;
/// `None` in either place builds no collider. Meshes under a dynamic body get a convex
/// hull where [`ColliderConstructor::Triangles`] was asked for, because dynamic bodies
/// cannot have triangle meshes without a signed distance field;
/// [`ColliderConstructor::SdfTriangles`] keeps the triangles. The nearest such
/// component above a mesh decides for it.
///
/// The component stays on the entity, so meshes spawned below it later, for example
/// when a scene finishes loading, get colliders too. Remove it to stop that. Changing
/// it builds colliders for the meshes that have none yet; it does not rebuild existing
/// colliders.
#[derive(Component, Reflect, Debug, Clone, Default, PartialEq)]
#[reflect(Component, Debug, Default, PartialEq)]
pub struct ColliderConstructorHierarchy {
    /// The constructor for meshes without an entry in `by_name`.
    pub constructor: Option<ColliderConstructor>,
    /// Constructors by entity name. `None` builds no collider for that mesh.
    pub by_name: HashMap<String, Option<ColliderConstructor>>,
}

impl ColliderConstructorHierarchy {
    /// Builds colliders with `constructor` for every mesh in the hierarchy.
    pub fn new(constructor: ColliderConstructor) -> Self {
        Self {
            constructor: Some(constructor),
            by_name: HashMap::default(),
        }
    }

    /// Uses `constructor` for the meshes named `name` or below an entity of that name.
    pub fn with_constructor_for(
        mut self,
        name: impl Into<String>,
        constructor: ColliderConstructor,
    ) -> Self {
        self.by_name.insert(name.into(), Some(constructor));
        self
    }

    /// Builds no collider for the meshes named `name` or below an entity of that name.
    pub fn without_collider_for(mut self, name: impl Into<String>) -> Self {
        self.by_name.insert(name.into(), None);
        self
    }
}

/// Validates the data and cooks it. Runs on a task pool thread.
fn cook(
    physics: &Physics,
    data: &MeshData,
    materials: &[u16],
    sdf: Option<f32>,
    gpu: bool,
) -> Result<CookedMesh, String> {
    let finite = |points: &[Vec3]| points.iter().all(|p| p.is_finite());
    match data {
        MeshData::ConvexHull { .. } | MeshData::Cooked(_) if !materials.is_empty() => {
            Err("only triangle meshes and height fields take material indices".into())
        }
        MeshData::ConvexHull { .. } | MeshData::HeightField { .. } | MeshData::Cooked(_)
            if sdf.is_some() =>
        {
            Err("only triangle meshes take a signed distance field".into())
        }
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
            if !(materials.is_empty() || materials.len() == triangles.len()) {
                return Err(format!(
                    "{} triangles need as many material indices, got {}",
                    triangles.len(),
                    materials.len()
                ));
            }
            if materials.contains(&ColliderMesh::HOLE) {
                return Err("only height fields have holes".into());
            }
            let sdf_spacing = match sdf {
                None => 0.0,
                Some(spacing) => {
                    if !(spacing.is_finite() && spacing > 0.0) {
                        return Err(format!("the SDF spacing must be positive, got {spacing}"));
                    }
                    if !materials.is_empty() {
                        return Err("meshes with a signed distance field take no material \
                                    indices"
                            .into());
                    }
                    let (min, max) = vertices
                        .iter()
                        .fold((Vec3::MAX, Vec3::MIN), |(min, max), &v| {
                            (min.min(v), max.max(v))
                        });
                    let cells = ((max - min) / spacing).max_element();
                    if cells > ColliderMesh::MAX_SDF_CELLS as f32 {
                        return Err(format!(
                            "the SDF spacing {spacing} needs {cells:.0} cells across the \
                             mesh; at most {} are allowed",
                            ColliderMesh::MAX_SDF_CELLS
                        ));
                    }
                    spacing
                }
            };
            // Render meshes repeat positions along seams of normals and UVs. A signed
            // distance field needs the closed surface those repeats break up.
            let welded;
            let (vertices, triangles) = if sdf_spacing > 0.0 {
                let (vertices, triangles, _) = weld(vertices, triangles);
                welded = (vertices, triangles);
                (&welded.0[..], &welded.1[..])
            } else {
                (&vertices[..], &triangles[..])
            };
            physics
                .cook_triangles(vertices, triangles, materials, sdf_spacing, gpu)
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
            let sample_count = rows
                .checked_mul(*columns)
                .ok_or("height field has too many samples")?;
            if heights.len() != sample_count as usize {
                return Err(format!(
                    "a {rows} x {columns} height field needs {sample_count} heights, got {}",
                    heights.len()
                ));
            }
            if !(size.is_finite() && size.x > 0.0 && size.y > 0.0)
                || !heights.iter().all(|h| h.is_finite())
            {
                return Err("height field heights must be finite and its size positive".into());
            }
            let cells = (*rows as usize - 1) * (*columns as usize - 1);
            if !(materials.is_empty() || materials.len() == cells) {
                return Err(format!(
                    "a {rows} x {columns} height field has {cells} cells, got {} material indices",
                    materials.len()
                ));
            }
            let hole = sys::BPX_HEIGHT_FIELD_HOLE as u16;
            let materials = materials
                .iter()
                .map(|&m| match m {
                    ColliderMesh::HOLE => Ok(hole as u8),
                    m if m < hole => Ok(m as u8),
                    m => Err(format!(
                        "height-field material indices must be below {hole}, got {m}"
                    )),
                })
                .collect::<Result<Vec<u8>, String>>()?;
            // PhysX stores heights as 16-bit integers times a scale.
            let max = heights.iter().fold(0.0f32, |m, h| m.max(h.abs()));
            let height_scale = if max > 0.0 {
                max / f32::from(i16::MAX)
            } else {
                1.0
            };
            let spacing = *size / Vec2::new((*rows - 1) as f32, (*columns - 1) as f32);
            if height_scale == 0.0 || spacing.min_element() == 0.0 {
                return Err("height field scale underflowed to zero".into());
            }
            Ok(CookedMesh::HeightField {
                rows: *rows,
                columns: *columns,
                heights: heights
                    .iter()
                    .map(|h| (h / height_scale).round() as i16)
                    .collect(),
                materials,
                info: MeshInfo {
                    kind: MeshKind::HeightField,
                    scale: Vec3::new(spacing.x, height_scale, spacing.y),
                    offset: Vec3::new(-size.x / 2.0, 0.0, -size.y / 2.0),
                },
            })
        }
        MeshData::Cooked(_) => unreachable!("cooked meshes are installed directly"),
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

    fn record_result(
        &mut self,
        scene: &mut Scene,
        id: AssetId<ColliderMesh>,
        result: Result<(), String>,
    ) {
        match result {
            Ok(()) => {
                self.failures.remove(&id);
            }
            Err(message) => {
                scene.release_mesh(id);
                warn!("collider mesh {id}: {message}");
                self.failures.insert(id, message);
            }
        }
    }
}

fn create_mesh(
    scene: &mut Scene,
    id: AssetId<ColliderMesh>,
    data: &CookedMesh,
) -> Result<(), String> {
    scene
        .create_mesh(id, data)
        .map_err(|e| format!("PhysX cannot create the mesh: {e}"))?;
    // CPU contact generation has no triangle-mesh-against-height-field pair.
    let pair = |a, b| scene.has_mesh_of_kind(a) && scene.has_mesh_of_kind(b);
    if !scene.uses_gpu() && pair(MeshKind::SdfTriangles, MeshKind::HeightField) {
        warn_once!(
            "SDF triangle meshes do not collide with height fields in CPU scenes; \
             use a triangle mesh for the terrain, or a GPU scene"
        );
    }
    Ok(())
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
    let scene = &mut backend.scene;
    let physics = Arc::clone(scene.physics());
    let gpu = scene.uses_gpu();
    let mut changed = HashSet::<AssetId<ColliderMesh>>::default();
    let updated: HashSet<_> = events
        .read()
        .filter_map(|event| match *event {
            AssetEvent::Added { id } | AssetEvent::Modified { id } | AssetEvent::Removed { id } => {
                Some(id)
            }
            AssetEvent::Unused { .. } | AssetEvent::LoadedWithDependencies { .. } => None,
        })
        .collect();
    for id in updated {
        // Dropping the old task cancels it. Only the latest asset can be installed.
        cooking.tasks.remove(&id);
        let Some(asset) = assets.get(id) else {
            cooking.failures.remove(&id);
            scene.release_mesh(id);
            continue;
        };
        if let MeshData::Cooked(cooked) = &asset.data
            && asset.sdf.is_none()
        {
            let result = cooked
                .data_for(physics.tolerances, gpu)
                .map_err(|e| e.to_string())
                .and_then(|data| create_mesh(scene, id, data));
            cooking.record_result(scene, id, result);
            changed.insert(id);
        } else {
            let (physics, data, materials, sdf) = (
                Arc::clone(&physics),
                asset.data.clone(),
                asset.materials.clone(),
                asset.sdf,
            );
            cooking.tasks.insert(
                id,
                AsyncComputeTaskPool::get()
                    .spawn(async move { cook(&physics, &data, &materials, sdf, gpu) }),
            );
        }
    }

    let finished: Vec<_> = cooking
        .tasks
        .iter()
        .filter(|(_, task)| task.is_finished())
        .map(|(&id, _)| id)
        .collect();
    for id in finished {
        let task = cooking.tasks.remove(&id).expect("listed above");
        let result = block_on(task).and_then(|data| create_mesh(scene, id, &data));
        cooking.record_result(scene, id, result);
        changed.insert(id);
    }
    if changed.is_empty() {
        return;
    }
    for (entity, collider) in &colliders {
        if let Collider::Mesh(handle) = collider
            && changed.contains(&handle.id())
        {
            pending.mark_collider(entity);
        }
    }
}

/// Gives the meshes below each [`ColliderConstructorHierarchy`] their
/// [`ColliderConstructor`]: all of them when the component is added or changed, and
/// new meshes as they appear.
#[allow(clippy::type_complexity)]
pub(crate) fn construct_hierarchy_colliders(
    mut commands: Commands,
    roots: Query<(Entity, Ref<ColliderConstructorHierarchy>)>,
    new_meshes: Query<Entity, Added<Mesh3d>>,
    parents: Query<&ChildOf>,
    children: Query<&Children>,
    candidates: Query<
        (),
        (
            With<Mesh3d>,
            Without<Collider>,
            Without<ColliderConstructor>,
        ),
    >,
    names: Query<&Name>,
    bodies: Query<&crate::RigidBody>,
    mut seen: Local<HashSet<Entity>>,
) {
    if roots.is_empty() {
        return;
    }
    seen.clear();
    let mut meshes: Vec<Entity> = new_meshes.iter().collect();
    for (root, hierarchy) in &roots {
        if hierarchy.is_changed() {
            meshes.push(root);
            meshes.extend(children.iter_descendants(root));
        }
    }
    for mesh in meshes {
        if !seen.insert(mesh) || !candidates.contains(mesh) {
            continue;
        }
        // The entity and its ancestors, nearest first.
        let lineage = || std::iter::once(mesh).chain(parents.iter_ancestors(mesh));
        let Some((root, hierarchy)) = lineage().find_map(|e| roots.get(e).ok()) else {
            continue;
        };
        let named = lineage()
            .take_while(|&e| e != root)
            .chain([root])
            .filter_map(|e| names.get(e).ok())
            .find_map(|name| hierarchy.by_name.get(name.as_str()));
        let Some(mut constructor) = named.copied().unwrap_or(hierarchy.constructor) else {
            continue;
        };
        let body = lineage().find_map(|e| bodies.get(e).ok());
        if constructor == ColliderConstructor::Triangles && body == Some(&crate::RigidBody::Dynamic)
        {
            constructor = ColliderConstructor::ConvexHull;
        }
        commands.entity(mesh).insert(constructor);
    }
}

/// The vertices and triangles of a triangle-list render mesh with `Float32x3`
/// positions.
pub(crate) fn mesh_triangles(mesh: &Mesh) -> Option<(Vec<Vec3>, Vec<[u32; 3]>)> {
    let Some(VertexAttributeValues::Float32x3(positions)) =
        mesh.attribute(Mesh::ATTRIBUTE_POSITION)
    else {
        return None;
    };
    if mesh.primitive_topology() != PrimitiveTopology::TriangleList {
        return None;
    }
    let vertices: Vec<Vec3> = positions.iter().map(|&p| Vec3::from(p)).collect();
    let indices: Vec<u32> = match mesh.indices() {
        Some(Indices::U16(i)) => i.iter().map(|&i| u32::from(i)).collect(),
        Some(Indices::U32(i)) => i.clone(),
        None => (0..vertices.len() as u32).collect(),
    };
    let (triangles, _) = indices.as_chunks::<3>();
    Some((vertices, triangles.to_vec()))
}

/// Merges vertices closer than a millionth-scale tolerance of the mesh size, keeping the
/// triangle order. Render meshes repeat positions along normal and UV seams, sometimes
/// with rounding differences, and a signed distance field needs a closed surface.
/// Also returns the welded index of each input vertex.
pub(crate) fn weld(
    vertices: &[Vec3],
    triangles: &[[u32; 3]],
) -> (Vec<Vec3>, Vec<[u32; 3]>, Vec<u32>) {
    let (min, max) = vertices
        .iter()
        .fold((Vec3::MAX, Vec3::MIN), |(lo, hi), &v| {
            (lo.min(v), hi.max(v))
        });
    let tolerance = (max - min).length().max(f32::MIN_POSITIVE) * 1e-5;
    let cell = |v: Vec3| ((v - min) / tolerance).floor().as_ivec3();
    let mut unique: Vec<Vec3> = Vec::with_capacity(vertices.len());
    let mut grid: HashMap<IVec3, Vec<u32>> = HashMap::default();
    let remap: Vec<u32> = vertices
        .iter()
        .map(|&v| {
            let c = cell(v);
            for offset in (0..27).map(|i| IVec3::new(i % 3, i / 3 % 3, i / 9) - IVec3::ONE) {
                if let Some(found) = grid.get(&(c + offset)).and_then(|indices| {
                    indices
                        .iter()
                        .find(|&&i| unique[i as usize].distance(v) <= tolerance)
                }) {
                    return *found;
                }
            }
            unique.push(v);
            let index = unique.len() as u32 - 1;
            grid.entry(c).or_default().push(index);
            index
        })
        .collect();
    let triangles = triangles
        .iter()
        .map(|t| t.map(|i| remap[i as usize]))
        .collect();
    (unique, triangles, remap)
}

/// Replaces [`ColliderConstructor`]s whose render mesh is loaded with colliders.
pub(crate) fn construct_colliders(
    mut commands: Commands,
    constructors: Query<(Entity, &ColliderConstructor, &Mesh3d)>,
    meshes: Option<Res<Assets<Mesh>>>,
    mut collider_meshes: ResMut<Assets<ColliderMesh>>,
    #[cfg(feature = "convex-decomposition")] mut decompositions: ResMut<
        crate::decomposition::PendingDecompositions,
    >,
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
            ColliderConstructor::Triangles | ColliderConstructor::SdfTriangles { .. } => {
                ColliderMeshKind::Triangles
            }
            #[cfg(feature = "convex-decomposition")]
            ColliderConstructor::ConvexDecomposition(settings) => {
                commands.entity(entity).remove::<ColliderConstructor>();
                if let Some((vertices, triangles)) = mesh_triangles(mesh) {
                    crate::decomposition::start(
                        &mut decompositions,
                        entity,
                        vertices,
                        triangles,
                        *settings,
                    );
                } else {
                    let message = "ColliderConstructor::ConvexDecomposition needs a \
                                   triangle-list mesh with Float32x3 positions";
                    warn!("{entity}: {message}");
                    commands.entity(entity).insert(crate::PhysicsError {
                        message: message.into(),
                    });
                }
                continue;
            }
        };
        let mut e = commands.entity(entity);
        e.remove::<ColliderConstructor>();
        match ColliderMesh::from_mesh(mesh, kind) {
            Some(mut collider_mesh) => {
                if let ColliderConstructor::SdfTriangles { spacing } = *constructor {
                    collider_mesh = collider_mesh.with_sdf(spacing);
                }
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
