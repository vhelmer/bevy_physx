//! What cloth and soft bodies share: a render mesh copied per entity that follows the
//! simulation, pins, and the systems that keep native objects in step with the
//! components.

use std::marker::PhantomData;
use std::sync::Arc;

use bevy::asset::{AssetId, RenderAssetUsages};
use bevy::ecs::entity::{EntityHashMap, EntityHashSet, MapEntities};
use bevy::mesh::{Mesh, Mesh3d};
use bevy::prelude::*;
use bevy::tasks::{AsyncComputeTaskPool, Task, block_on};

use crate::backend::{BackendError, Physics, PinDesc, Scene, ShapeFilter};
use crate::layers::CollisionLayers;
use crate::mesh::{mesh_triangles, weld};
use crate::sync::{TransformTree, world_transform};
use crate::{PhysicsBackend, PhysicsError};

/// Vertices of a [`Cloth`](crate::Cloth) or [`SoftBody`](crate::SoftBody) held in
/// place where the simulation starts.
#[derive(Reflect, MapEntities, Clone, Debug, PartialEq)]
#[reflect(Debug, PartialEq)]
pub struct DeformablePin {
    /// Indices of vertices of the entity's mesh.
    pub vertices: Vec<u32>,
    /// What holds the vertices.
    #[entities]
    pub target: PinTarget,
}

impl DeformablePin {
    /// Pins the vertices to the world.
    pub fn world(vertices: impl IntoIterator<Item = u32>) -> Self {
        Self {
            vertices: vertices.into_iter().collect(),
            target: PinTarget::World,
        }
    }

    /// Pins the vertices to `body`, so they follow it.
    pub fn body(body: Entity, vertices: impl IntoIterator<Item = u32>) -> Self {
        Self {
            vertices: vertices.into_iter().collect(),
            target: PinTarget::Body(body),
        }
    }

    /// Indices of the vertices of `mesh` whose positions satisfy `select`, for example
    /// the vertices along one edge.
    pub fn vertices_where(mesh: &Mesh, mut select: impl FnMut(Vec3) -> bool) -> Vec<u32> {
        mesh.attribute(Mesh::ATTRIBUTE_POSITION)
            .and_then(|positions| positions.as_float3())
            .map(|positions| {
                (0u32..)
                    .zip(positions)
                    .filter(|&(_, &p)| select(Vec3::from(p)))
                    .map(|(i, _)| i)
                    .collect()
            })
            .unwrap_or_default()
    }
}

/// What a [`DeformablePin`] holds its vertices to.
#[derive(Reflect, MapEntities, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[reflect(Default, Debug, PartialEq)]
#[non_exhaustive]
pub enum PinTarget {
    /// Fixed points in space.
    #[default]
    World,
    /// A [`RigidBody`](crate::RigidBody) entity. The pin waits until the body exists,
    /// and holds the vertices where they are when the body appears again after being
    /// removed or re-created.
    Body(#[entities] Entity),
}

/// A component that simulates the entity's mesh as a deformable on the GPU.
pub(crate) trait Deformable: Component + Clone + Sized {
    /// The name used in messages, such as "cloth".
    const NAME: &'static str;
    /// Added to the message when the native object cannot be created.
    const CREATION_HINT: &'static str = "";
    /// Whether [`Self::cook`] is slow enough to run on the [`AsyncComputeTaskPool`].
    const COOK_IN_BACKGROUND: bool;

    /// Data prepared from the mesh for [`Self::create`].
    type Cooked: Send + 'static;

    fn validate(&self) -> Result<(), &'static str>;

    fn pins(&self) -> &[DeformablePin];

    /// Prepares the welded world-space surface for creation. Thread-safe.
    fn cook(
        &self,
        physics: &Physics,
        vertices: &[Vec3],
        triangles: &[[u32; 3]],
    ) -> Result<Self::Cooked, BackendError>;

    /// Creates the native object, replacing any the entity had.
    fn create(
        &self,
        scene: &mut Scene,
        entity: Entity,
        cooked: Self::Cooked,
        surface: &Surface,
    ) -> Result<(), BackendError>;

    fn release(scene: &mut Scene, entity: Entity);

    fn read(scene: &mut Scene, entity: Entity, out: &mut Vec<Vec3>) -> Result<(), BackendError>;

    fn reconcile_pins(scene: &mut Scene) -> Vec<(Entity, BackendError)>;
}

/// The welded world-space surface of a deformable and how it is held.
#[derive(Debug, Clone)]
pub(crate) struct Surface {
    pub vertices: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
    /// The surface vertex of each render vertex.
    remap: Vec<u32>,
    /// The layers `filter` comes from.
    layers: CollisionLayers,
    pub filter: ShapeFilter,
    pub pins: Vec<PinDesc>,
}

type CookTask<K> = Task<(Result<<K as Deformable>::Cooked, BackendError>, Surface)>;

struct Cooking<K: Deformable> {
    task: CookTask<K>,
    /// The user's mesh it was cooked from.
    source: Handle<Mesh>,
    layers: CollisionLayers,
}

/// Deformables of one kind with a native simulation, and the ones that failed.
#[derive(Resource)]
pub(crate) struct Deformables<K: Deformable> {
    entries: EntityHashMap<Entry>,
    /// Entities waiting for a cooking task.
    cooking: EntityHashMap<Cooking<K>>,
    /// Entities that could not be built from the mesh, until they or the mesh change.
    unbuilt: EntityHashMap<AssetId<Mesh>>,
    /// Entities with a `PhysicsError` from this module.
    failed: EntityHashSet,
    positions: Vec<Vec3>,
    normals: Vec<Vec3>,
    local: Vec<[f32; 3]>,
    local_normals: Vec<[f32; 3]>,
    kind: PhantomData<fn() -> K>,
}

impl<K: Deformable> Default for Deformables<K> {
    fn default() -> Self {
        Self {
            entries: EntityHashMap::default(),
            cooking: EntityHashMap::default(),
            unbuilt: EntityHashMap::default(),
            failed: EntityHashSet::default(),
            positions: Vec::new(),
            normals: Vec::new(),
            local: Vec::new(),
            local_normals: Vec::new(),
            kind: PhantomData,
        }
    }
}

#[derive(Debug)]
struct Entry {
    /// The user's mesh.
    source: Handle<Mesh>,
    /// The copy that follows the simulation.
    mesh: Handle<Mesh>,
    /// The simulation vertex of each render vertex.
    remap: Vec<u32>,
    /// Triangles of the simulation surface.
    triangles: Vec<[u32; 3]>,
    /// The layers it was created with.
    layers: CollisionLayers,
}

/// Creates, re-creates and releases native objects to match the `K` components.
#[allow(clippy::type_complexity)]
pub(crate) fn reconcile_deformables<K: Deformable>(
    mut commands: Commands,
    mut backend: ResMut<PhysicsBackend>,
    mut state: ResMut<Deformables<K>>,
    deformables: Query<(Entity, Ref<K>, &Mesh3d, Option<Ref<CollisionLayers>>)>,
    drawn: Query<&Mesh3d>,
    meshes: Option<ResMut<Assets<Mesh>>>,
    tree: TransformTree,
) {
    let Some(mut meshes) = meshes else {
        return;
    };
    let state = &mut *state;
    let gone: Vec<Entity> = state
        .entries
        .keys()
        .chain(state.unbuilt.keys())
        .chain(state.cooking.keys())
        .chain(&state.failed)
        .copied()
        .filter(|&entity| !deformables.contains(entity))
        .collect();
    for entity in gone {
        K::release(&mut backend.scene, entity);
        clear(&mut commands, state, entity);
        state.unbuilt.remove(&entity);
        // Dropping the task cancels it.
        state.cooking.remove(&entity);
        // Restores the original mesh, unless the entity no longer draws the copy.
        if let Some(entry) = state.entries.remove(&entity)
            && drawn.get(entity).is_ok_and(|mesh| mesh.0 == entry.mesh)
        {
            commands.entity(entity).try_insert(Mesh3d(entry.source));
        }
    }

    for (entity, deformable, mesh3d, layers) in &deformables {
        let entry = state.entries.get(&entity);
        let mesh_changed = entry.is_none_or(|entry| mesh3d.0 != entry.mesh);
        let current = layers.as_deref().copied().unwrap_or_default();
        let built_layers = match state.cooking.get(&entity) {
            Some(cooking) => Some(cooking.layers),
            None => entry.map(|entry| entry.layers),
        };
        // Comparing the layers also notices a removed `CollisionLayers`.
        let changed = deformable.is_changed()
            || layers.as_ref().is_some_and(|l| l.is_changed())
            || built_layers.is_some_and(|built| built != current);
        // Built from the current mesh, failed with it, or cooking it.
        let waiting = (entry.is_some() && !mesh_changed)
            || state.unbuilt.get(&entity) == Some(&mesh3d.0.id())
            || state
                .cooking
                .get(&entity)
                .is_some_and(|cooking| cooking.source == mesh3d.0);
        if !changed && waiting {
            continue;
        }
        let source = match entry {
            Some(entry) if !mesh_changed => entry.source.clone(),
            _ => mesh3d.0.clone(),
        };
        let Some(source_mesh) = meshes.get(&source) else {
            // Waits for the mesh to load.
            continue;
        };
        state.cooking.remove(&entity);
        let world = world_transform(entity, &tree).unwrap_or_default();
        let surface = match prepare(&backend.scene, &*deformable, source_mesh, &world, current) {
            Ok(surface) => surface,
            Err(message) => {
                fail(
                    &mut commands,
                    &mut backend.scene,
                    state,
                    entity,
                    &mesh3d.0,
                    source,
                    message,
                );
                continue;
            }
        };
        if K::COOK_IN_BACKGROUND {
            let physics = Arc::clone(backend.scene.physics());
            let deformable = K::clone(&deformable);
            let task = AsyncComputeTaskPool::get().spawn(async move {
                let cooked = deformable.cook(&physics, &surface.vertices, &surface.triangles);
                (cooked, surface)
            });
            state.cooking.insert(
                entity,
                Cooking {
                    task,
                    source,
                    layers: current,
                },
            );
            continue;
        }
        let physics = Arc::clone(backend.scene.physics());
        let cooked = deformable.cook(&physics, &surface.vertices, &surface.triangles);
        let built = Built {
            entity,
            mesh3d: &mesh3d.0,
            source,
            surface,
        };
        finish(
            &mut commands,
            &mut backend.scene,
            state,
            &mut meshes,
            &*deformable,
            built,
            cooked,
        );
    }

    let finished: Vec<Entity> = state
        .cooking
        .iter()
        .filter(|(_, cooking)| cooking.task.is_finished())
        .map(|(&entity, _)| entity)
        .collect();
    for entity in finished {
        let cooking = state.cooking.remove(&entity).expect("listed above");
        let (cooked, surface) = block_on(cooking.task);
        let Ok((_, deformable, mesh3d, _)) = deformables.get(entity) else {
            continue;
        };
        let built = Built {
            entity,
            mesh3d: &mesh3d.0,
            source: cooking.source,
            surface,
        };
        finish(
            &mut commands,
            &mut backend.scene,
            state,
            &mut meshes,
            &*deformable,
            built,
            cooked,
        );
    }

    for (entity, error) in K::reconcile_pins(&mut backend.scene) {
        report(
            &mut commands,
            state,
            entity,
            format!("cannot pin the {}: {error}", K::NAME),
        );
    }
}

/// A surface ready to become a native object.
struct Built<'a> {
    entity: Entity,
    /// The mesh the entity draws now.
    mesh3d: &'a Handle<Mesh>,
    /// The user's mesh the surface comes from.
    source: Handle<Mesh>,
    surface: Surface,
}

/// Creates the native object from cooked data and gives the entity its copy of the
/// mesh.
fn finish<K: Deformable>(
    commands: &mut Commands,
    scene: &mut Scene,
    state: &mut Deformables<K>,
    meshes: &mut Assets<Mesh>,
    deformable: &K,
    built: Built,
    cooked: Result<K::Cooked, BackendError>,
) {
    let Built {
        entity,
        mesh3d,
        source,
        surface,
    } = built;
    let Some(mut copy) = meshes.get(&source).cloned() else {
        // The mesh is gone; the entity is built again once it has one.
        K::release(scene, entity);
        restore(commands, state, entity, mesh3d);
        return;
    };
    let created = cooked.and_then(|cooked| deformable.create(scene, entity, cooked, &surface));
    if let Err(error) = created {
        let message = match error {
            BackendError::GpuUnavailable => gpu_message::<K>(),
            error => format!("cannot create the {}: {error}{}", K::NAME, K::CREATION_HINT),
        };
        fail(commands, scene, state, entity, mesh3d, source, message);
        return;
    }
    copy.asset_usage = RenderAssetUsages::default();
    let mesh = match state.entries.get(&entity) {
        Some(entry) if *mesh3d == entry.mesh => {
            let handle = entry.mesh.clone();
            // Cannot fail: the handle is strong, so the asset exists.
            let _ = meshes.insert(&handle, copy);
            handle
        }
        _ => {
            let handle = meshes.add(copy);
            commands.entity(entity).try_insert(Mesh3d(handle.clone()));
            handle
        }
    };
    state.entries.insert(
        entity,
        Entry {
            source,
            mesh,
            remap: surface.remap,
            triangles: surface.triangles,
            layers: surface.layers,
        },
    );
    state.unbuilt.remove(&entity);
    clear(commands, state, entity);
}

/// Releases what the entity had, restores its mesh and reports why it cannot be built
/// from `source`. `drawn` is the mesh the entity draws now.
fn fail<K: Deformable>(
    commands: &mut Commands,
    scene: &mut Scene,
    state: &mut Deformables<K>,
    entity: Entity,
    drawn: &Handle<Mesh>,
    source: Handle<Mesh>,
    message: String,
) {
    K::release(scene, entity);
    restore(commands, state, entity, drawn);
    state.unbuilt.insert(entity, source.id());
    report(commands, state, entity, message);
}

/// Forgets the entity's copy of its mesh, and draws the user's mesh again unless the
/// user has since given the entity another mesh.
fn restore<K: Deformable>(
    commands: &mut Commands,
    state: &mut Deformables<K>,
    entity: Entity,
    drawn: &Handle<Mesh>,
) {
    if let Some(entry) = state.entries.remove(&entity)
        && *drawn == entry.mesh
    {
        commands.entity(entity).try_insert(Mesh3d(entry.source));
    }
}

fn gpu_message<K: Deformable>() -> String {
    format!(
        "{} needs a GPU scene: enable the `gpu` feature and use `GpuMode::Auto` or \
         `GpuMode::Required` on a CUDA device",
        K::NAME
    )
}

/// Welds the mesh and places it in the world.
fn prepare<K: Deformable>(
    scene: &Scene,
    deformable: &K,
    mesh: &Mesh,
    world: &GlobalTransform,
    layers: CollisionLayers,
) -> Result<Surface, String> {
    let name = K::NAME;
    deformable.validate()?;
    let Some((vertices, triangles)) = mesh_triangles(mesh) else {
        return Err(format!(
            "{name} needs a triangle-list mesh with 32-bit float positions kept in the main \
             world"
        ));
    };
    if let Some(&index) = triangles
        .as_flattened()
        .iter()
        .find(|&&i| i as usize >= vertices.len())
    {
        return Err(format!("{name} mesh index {index} is out of range"));
    }
    let (vertices, triangles, welded) = weld(&vertices, &triangles);
    // Welding collapses triangles smaller than its tolerance.
    let (triangles, collapsed): (Vec<[u32; 3]>, Vec<[u32; 3]>) = triangles
        .into_iter()
        .partition(|&[a, b, c]| a != b && b != c && a != c);
    if triangles.is_empty() {
        return Err(format!("{name} mesh has no triangles"));
    }
    let (vertices, triangles, compacted) = compact(&vertices, &triangles, &collapsed);
    let mut pins = Vec::with_capacity(deformable.pins().len());
    for pin in deformable.pins() {
        let mut vertices = Vec::with_capacity(pin.vertices.len());
        for &index in &pin.vertices {
            let Some(&vertex) = welded.get(index as usize) else {
                return Err(format!(
                    "{name} pin vertex {index} is out of range of the mesh's {} vertices",
                    welded.len()
                ));
            };
            // A vertex of no triangle is not simulated, so there is nothing to pin.
            vertices.extend(compacted[vertex as usize]);
        }
        vertices.sort_unstable();
        vertices.dedup();
        if vertices.is_empty() {
            continue;
        }
        pins.push(PinDesc {
            vertices,
            body: match pin.target {
                PinTarget::World => None,
                PinTarget::Body(body) => Some(body),
            },
        });
    }
    // Cooking would be wasted without a scene that can simulate the result.
    if !scene.uses_gpu() {
        return Err(gpu_message::<K>());
    }
    Ok(Surface {
        vertices: vertices.iter().map(|&v| world.transform_point(v)).collect(),
        triangles,
        // A vertex of no triangle is drawn at the first vertex, as no triangle shows it.
        remap: welded
            .iter()
            .map(|&vertex| compacted[vertex as usize].unwrap_or(0))
            .collect(),
        layers,
        filter: ShapeFilter {
            memberships: layers.memberships.0,
            filters: layers.filters.0,
            ..default()
        },
        pins,
    })
}

/// Keeps the vertices that triangles use, since a vertex without a triangle gets no
/// mass. Returns the kept vertices, the triangles renumbered for them and the new index
/// of each old vertex. A vertex left only in `collapsed` triangles follows a vertex it
/// collapsed with; a vertex of no triangle at all gets no index.
fn compact(
    vertices: &[Vec3],
    triangles: &[[u32; 3]],
    collapsed: &[[u32; 3]],
) -> (Vec<Vec3>, Vec<[u32; 3]>, Vec<Option<u32>>) {
    let mut index = vec![None; vertices.len()];
    let mut kept = Vec::with_capacity(vertices.len());
    let triangles = triangles
        .iter()
        .map(|triangle| {
            triangle.map(|vertex| {
                *index[vertex as usize].get_or_insert_with(|| {
                    kept.push(vertices[vertex as usize]);
                    kept.len() as u32 - 1
                })
            })
        })
        .collect();
    // Collapsed triangles may chain, so this repeats until nothing changes. Each pass
    // but the last gives at least one more vertex an index.
    let mut changed = true;
    while changed {
        changed = false;
        for triangle in collapsed {
            let Some(target) = triangle.iter().find_map(|&vertex| index[vertex as usize]) else {
                continue;
            };
            for &vertex in triangle {
                if index[vertex as usize].is_none() {
                    index[vertex as usize] = Some(target);
                    changed = true;
                }
            }
        }
    }
    (kept, triangles, index)
}

/// Copies the simulated positions into the meshes, with smooth normals.
pub(crate) fn read_deformables<K: Deformable>(
    mut backend: ResMut<PhysicsBackend>,
    mut state: ResMut<Deformables<K>>,
    meshes: Option<ResMut<Assets<Mesh>>>,
    tree: TransformTree,
) {
    let Some(mut meshes) = meshes else {
        return;
    };
    let Deformables {
        entries,
        positions,
        normals,
        local,
        local_normals,
        ..
    } = &mut *state;
    for (&entity, entry) in entries.iter() {
        if let Err(error) = K::read(&mut backend.scene, entity, positions) {
            warn_once!("{entity}: cannot read the {}: {error}", K::NAME);
            continue;
        }
        normals.clear();
        normals.resize(positions.len(), Vec3::ZERO);
        for triangle in &entry.triangles {
            let [a, b, c] = triangle.map(|i| positions[i as usize]);
            // Area-weighted: the cross product's length is twice the area.
            let normal = (b - a).cross(c - a);
            for i in triangle {
                normals[*i as usize] += normal;
            }
        }
        let world = world_transform(entity, &tree).unwrap_or_default();
        let to_local = world.affine().inverse();
        // Normals transform by the inverse transpose of the local-to-world matrix.
        let normal_to_local = world.affine().matrix3.transpose();
        local.clear();
        local.extend(
            entry
                .remap
                .iter()
                .map(|&i| to_local.transform_point3(positions[i as usize]).to_array()),
        );
        local_normals.clear();
        local_normals.extend(entry.remap.iter().map(|&i| {
            (normal_to_local * Vec3A::from(normals[i as usize]))
                .normalize_or(Vec3A::Y)
                .to_array()
        }));
        let Some(mut mesh) = meshes.get_mut(&entry.mesh) else {
            continue;
        };
        mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, local.clone());
        mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, local_normals.clone());
    }
}

fn report<K: Deformable>(
    commands: &mut Commands,
    state: &mut Deformables<K>,
    entity: Entity,
    message: String,
) {
    warn!("{entity}: {message}");
    if let Ok(mut entity_commands) = commands.get_entity(entity) {
        entity_commands.try_insert(PhysicsError { message });
        state.failed.insert(entity);
    }
}

fn clear<K: Deformable>(commands: &mut Commands, state: &mut Deformables<K>, entity: Entity) {
    if state.failed.remove(&entity)
        && let Ok(mut entity) = commands.get_entity(entity)
    {
        entity.try_remove::<PhysicsError>();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compact_drops_vertices_without_triangles() {
        let vertices: Vec<Vec3> = (0..6).map(|i| Vec3::splat(i as f32)).collect();
        // Vertex 4 is only in a collapsed triangle, vertex 5 in none.
        let (kept, triangles, index) = compact(&vertices, &[[3, 1, 2], [1, 0, 2]], &[[2, 2, 4]]);
        assert_eq!(kept, [3.0, 1.0, 2.0, 0.0].map(Vec3::splat));
        assert_eq!(triangles, [[0, 1, 2], [1, 3, 2]]);
        assert_eq!(index, [Some(3), Some(1), Some(2), Some(0), Some(2), None]);
    }

    #[test]
    fn compact_follows_chains_of_collapsed_triangles() {
        let vertices = vec![Vec3::ZERO; 6];
        // 5 reaches a kept vertex only through 4, listed after it.
        let (kept, _, index) = compact(&vertices, &[[0, 1, 2]], &[[5, 5, 4], [4, 4, 2]]);
        assert_eq!(kept.len(), 3);
        assert_eq!(index[3], None);
        assert_eq!(index[4], Some(2));
        assert_eq!(index[5], Some(2));
    }
}
