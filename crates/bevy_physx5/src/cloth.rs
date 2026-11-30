//! Cloth: deformable surfaces simulated by PhysX on the GPU.

use bevy::asset::{AssetId, RenderAssetUsages};
use bevy::ecs::entity::{EntityHashMap, EntityHashSet};
use bevy::mesh::{Mesh, Mesh3d};
use bevy::prelude::*;

use crate::backend::{BackendError, ClothParams, ClothPinDesc, ShapeFilter};
use crate::layers::CollisionLayers;
use crate::mesh::{mesh_triangles, weld};
use crate::sync::{TransformTree, world_transform};
use crate::{PhysicsBackend, PhysicsError};

/// Simulates the entity's [`Mesh3d`] as cloth: a surface that stretches, bends and
/// collides with bodies and other cloth.
///
/// Cloth runs only on the GPU: it needs the `gpu` feature and a scene that uses CUDA
/// ([`GpuMode`](crate::GpuMode)). Elsewhere the entity gets a [`PhysicsError`] and
/// stays as it is.
///
/// The mesh must be a triangle list whose positions are kept in the main world
/// ([`RenderAssetUsages::MAIN_WORLD`]). The simulation starts from the mesh placed by
/// the entity's transform. Vertices at the same position, such as along UV seams, move
/// as one. The entity gets its own copy of the mesh, whose positions and normals follow
/// the simulation after every step, so other entities using the same mesh stay
/// unchanged; removing `Cloth` restores the original mesh. Changes of the transform
/// after that do not move the cloth, which lives in world space: they only move where
/// it is drawn, so keep it fixed. Changing `Cloth`, the mesh or [`CollisionLayers`]
/// restarts the simulation from the original mesh.
///
/// Cloth is a single-sided surface: use a material with `cull_mode: None` and
/// `double_sided: true` to draw both sides.
#[derive(Component, Reflect, Clone, Debug, PartialEq)]
#[reflect(Component, Default, Debug, PartialEq)]
#[require(Transform)]
pub struct Cloth {
    /// Total mass in kilograms, spread over the vertices by the area around them.
    pub mass: f32,
    /// How the cloth stretches, bends and slides.
    pub material: ClothMaterial,
    /// Damping of the vertices' velocity, like air drag, per second.
    pub linear_damping: f32,
    /// Solver iterations per step. More keep stiff cloth from stretching.
    pub solver_iterations: u32,
    /// Lets the cloth collide with itself, so folds do not pass through each other.
    pub self_collision: bool,
    /// Vertices held in place.
    pub pins: Vec<ClothPin>,
}

impl Default for Cloth {
    fn default() -> Self {
        Self {
            mass: 1.0,
            material: ClothMaterial::default(),
            linear_damping: 0.05,
            solver_iterations: 30,
            self_collision: true,
            pins: Vec::new(),
        }
    }
}

impl Cloth {
    /// Cloth with the given total mass.
    pub fn new(mass: f32) -> Self {
        Self { mass, ..default() }
    }

    /// Replaces the material.
    pub fn with_material(mut self, material: ClothMaterial) -> Self {
        self.material = material;
        self
    }

    /// Adds a pin.
    pub fn with_pin(mut self, pin: ClothPin) -> Self {
        self.pins.push(pin);
        self
    }

    fn validate(&self) -> Result<(), &'static str> {
        let m = &self.material;
        let non_negative = |v: f32| v.is_finite() && v >= 0.0;
        if !(self.mass.is_finite() && self.mass > 0.0) {
            Err("cloth mass must be positive")
        } else if !(m.stretch_stiffness.is_finite() && m.stretch_stiffness > 0.0) {
            Err("cloth stretch stiffness must be positive")
        } else if !(non_negative(m.poissons_ratio) && m.poissons_ratio < 0.5) {
            Err("cloth Poisson's ratio must be in [0, 0.5)")
        } else if !(m.thickness.is_finite() && m.thickness > 0.0) {
            Err("cloth thickness must be positive")
        } else if ![
            m.friction,
            m.bending_stiffness,
            m.stretch_damping,
            m.bending_damping,
            self.linear_damping,
        ]
        .into_iter()
        .all(non_negative)
        {
            Err("cloth friction, bending stiffness and damping must not be negative")
        } else if !(1..=255).contains(&self.solver_iterations) {
            Err("cloth solver iterations must be between 1 and 255")
        } else {
            Ok(())
        }
    }
}

/// How a [`Cloth`] stretches, bends and slides.
#[derive(Reflect, Clone, Copy, Debug, PartialEq)]
#[reflect(Default, Debug, PartialEq)]
pub struct ClothMaterial {
    /// Resistance to stretching and shearing: Young's modulus, in pascals. Together
    /// with `thickness`, it sets how much the cloth gives under load.
    pub stretch_stiffness: f32,
    /// How much the cloth narrows when stretched, in `[0, 0.5)`.
    pub poissons_ratio: f32,
    /// Friction against bodies and other cloth.
    pub friction: f32,
    /// Thickness in meters. Contacts keep the surface this far apart.
    pub thickness: f32,
    /// Resistance to bending. Zero lets the cloth fold freely.
    pub bending_stiffness: f32,
    /// Damping of stretching motion.
    pub stretch_damping: f32,
    /// Damping of bending motion.
    pub bending_damping: f32,
}

impl Default for ClothMaterial {
    /// Light cotton: hardly stretches, folds easily.
    fn default() -> Self {
        Self {
            stretch_stiffness: 1e7,
            poissons_ratio: 0.3,
            friction: 0.5,
            thickness: 0.002,
            bending_stiffness: 1e-4,
            stretch_damping: 0.0,
            bending_damping: 0.0,
        }
    }
}

/// Vertices of a [`Cloth`] held in place where the simulation starts.
#[derive(Reflect, Clone, Debug, PartialEq)]
#[reflect(Debug, PartialEq)]
pub struct ClothPin {
    /// Indices of vertices of the entity's mesh.
    pub vertices: Vec<u32>,
    /// What holds the vertices.
    pub target: ClothPinTarget,
}

impl ClothPin {
    /// Pins the vertices to the world.
    pub fn world(vertices: impl IntoIterator<Item = u32>) -> Self {
        Self {
            vertices: vertices.into_iter().collect(),
            target: ClothPinTarget::World,
        }
    }

    /// Pins the vertices to `body`, so they follow it.
    pub fn body(body: Entity, vertices: impl IntoIterator<Item = u32>) -> Self {
        Self {
            vertices: vertices.into_iter().collect(),
            target: ClothPinTarget::Body(body),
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

/// What a [`ClothPin`] holds its vertices to.
#[derive(Reflect, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[reflect(Default, Debug, PartialEq)]
pub enum ClothPinTarget {
    /// Fixed points in space.
    #[default]
    World,
    /// A [`RigidBody`](crate::RigidBody) entity. The pin waits until the body exists,
    /// and holds the vertices where they are when the body appears again after being
    /// removed or re-created.
    Body(Entity),
}

/// Cloths with a native simulation, and the ones that failed.
#[derive(Resource, Debug, Default)]
pub(crate) struct Cloths {
    entries: EntityHashMap<ClothEntry>,
    /// Cloths that could not be built from the mesh, until they or the mesh change.
    unbuilt: EntityHashMap<AssetId<Mesh>>,
    /// Entities with a `PhysicsError` from this module.
    failed: EntityHashSet,
    positions: Vec<Vec3>,
    normals: Vec<Vec3>,
    local: Vec<[f32; 3]>,
    local_normals: Vec<[f32; 3]>,
}

#[derive(Debug)]
struct ClothEntry {
    /// The user's mesh.
    source: Handle<Mesh>,
    /// The copy that follows the simulation.
    mesh: Handle<Mesh>,
    /// The simulation vertex of each render vertex.
    remap: Vec<u32>,
    /// Triangles of the simulation mesh.
    triangles: Vec<[u32; 3]>,
}

/// Creates, re-creates and releases native cloths to match the [`Cloth`] components.
#[allow(clippy::type_complexity)]
pub(crate) fn reconcile_cloths(
    mut commands: Commands,
    mut backend: ResMut<PhysicsBackend>,
    mut state: ResMut<Cloths>,
    cloths: Query<(Entity, Ref<Cloth>, &Mesh3d, Option<Ref<CollisionLayers>>)>,
    drawn: Query<&Mesh3d>,
    meshes: Option<ResMut<Assets<Mesh>>>,
    tree: TransformTree,
) {
    let Some(mut meshes) = meshes else {
        return;
    };
    let gone: Vec<Entity> = state
        .entries
        .keys()
        .chain(state.unbuilt.keys())
        .chain(&state.failed)
        .copied()
        .filter(|&entity| !cloths.contains(entity))
        .collect();
    for entity in gone {
        backend.scene.release_cloth(entity);
        clear(&mut commands, &mut state, entity);
        state.unbuilt.remove(&entity);
        // Restores the original mesh, unless the entity no longer draws the copy.
        if let Some(entry) = state.entries.remove(&entity)
            && drawn.get(entity).is_ok_and(|mesh| mesh.0 == entry.mesh)
        {
            commands.entity(entity).try_insert(Mesh3d(entry.source));
        }
    }

    for (entity, cloth, mesh3d, layers) in &cloths {
        let entry = state.entries.get(&entity);
        let mesh_changed = entry.is_none_or(|entry| mesh3d.0 != entry.mesh);
        let changed = cloth.is_changed() || layers.as_ref().is_some_and(|l| l.is_changed());
        if !changed
            && match entry {
                Some(_) => !mesh_changed,
                None => state.unbuilt.get(&entity) == Some(&mesh3d.0.id()),
            }
        {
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
        let world = world_transform(entity, &tree).unwrap_or_default();
        let layers = layers.map(|layers| *layers).unwrap_or_default();
        let built = build(&mut backend, entity, &cloth, source_mesh, &world, layers);
        let (remap, triangles) = match built {
            Ok(built) => built,
            Err(message) => {
                if let Some(entry) = state.entries.remove(&entity) {
                    commands.entity(entity).try_insert(Mesh3d(entry.source));
                }
                state.unbuilt.insert(entity, source.id());
                report(&mut commands, &mut state, entity, message);
                continue;
            }
        };
        let mut copy = source_mesh.clone();
        copy.asset_usage = RenderAssetUsages::default();
        let mesh = match state.entries.get(&entity) {
            Some(entry) if !mesh_changed => {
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
            ClothEntry {
                source,
                mesh,
                remap,
                triangles,
            },
        );
        state.unbuilt.remove(&entity);
        clear(&mut commands, &mut state, entity);
    }

    for (entity, error) in backend.scene.reconcile_cloth_pins() {
        report(
            &mut commands,
            &mut state,
            entity,
            format!("cannot pin the cloth: {error}"),
        );
    }
}

/// Creates the native cloth. Returns the simulation vertex of each render vertex and
/// the simulation triangles.
fn build(
    backend: &mut PhysicsBackend,
    entity: Entity,
    cloth: &Cloth,
    mesh: &Mesh,
    world: &GlobalTransform,
    layers: CollisionLayers,
) -> Result<(Vec<u32>, Vec<[u32; 3]>), String> {
    cloth.validate()?;
    let Some((vertices, triangles)) = mesh_triangles(mesh) else {
        return Err(
            "cloth needs a triangle-list mesh with 32-bit float positions \
                    kept in the main world"
                .into(),
        );
    };
    if let Some(&index) = triangles
        .as_flattened()
        .iter()
        .find(|&&i| i as usize >= vertices.len())
    {
        return Err(format!("cloth mesh index {index} is out of range"));
    }
    let (vertices, triangles, remap) = weld(&vertices, &triangles);
    // Welding collapses triangles smaller than its tolerance.
    let triangles: Vec<[u32; 3]> = triangles
        .into_iter()
        .filter(|&[a, b, c]| a != b && b != c && a != c)
        .collect();
    if triangles.is_empty() {
        return Err("cloth mesh has no triangles".into());
    }
    let mut pins = Vec::with_capacity(cloth.pins.len());
    for pin in &cloth.pins {
        let mut vertices = Vec::with_capacity(pin.vertices.len());
        for &index in &pin.vertices {
            let Some(&vertex) = remap.get(index as usize) else {
                return Err(format!(
                    "cloth pin vertex {index} is out of range of the mesh's {} vertices",
                    remap.len()
                ));
            };
            vertices.push(vertex);
        }
        vertices.sort_unstable();
        vertices.dedup();
        if vertices.is_empty() {
            continue;
        }
        pins.push(ClothPinDesc {
            vertices,
            body: match pin.target {
                ClothPinTarget::World => None,
                ClothPinTarget::Body(body) => Some(body),
            },
        });
    }
    let world_vertices: Vec<Vec3> = vertices.iter().map(|&v| world.transform_point(v)).collect();
    let m = &cloth.material;
    let params = ClothParams {
        mass: cloth.mass,
        stretch_stiffness: m.stretch_stiffness,
        poissons_ratio: m.poissons_ratio,
        friction: m.friction,
        thickness: m.thickness,
        bending_stiffness: m.bending_stiffness,
        stretch_damping: m.stretch_damping,
        bending_damping: m.bending_damping,
        linear_damping: cloth.linear_damping,
        solver_iterations: cloth.solver_iterations,
        self_collision: cloth.self_collision,
    };
    let filter = ShapeFilter {
        memberships: layers.memberships.0,
        filters: layers.filters.0,
        ..default()
    };
    backend
        .scene
        .create_cloth(entity, &world_vertices, &triangles, &params, filter, pins)
        .map_err(|error| match error {
            BackendError::GpuUnavailable => "cloth needs a GPU scene: enable the `gpu` feature \
                                             and use `GpuMode::Auto` or `GpuMode::Required` on \
                                             a CUDA device"
                .to_owned(),
            error => format!("cannot create the cloth: {error}"),
        })?;
    Ok((remap, triangles))
}

/// Copies the simulated positions into the cloths' meshes, with smooth normals.
pub(crate) fn read_cloths(
    mut backend: ResMut<PhysicsBackend>,
    mut state: ResMut<Cloths>,
    meshes: Option<ResMut<Assets<Mesh>>>,
    tree: TransformTree,
) {
    let Some(mut meshes) = meshes else {
        return;
    };
    let Cloths {
        entries,
        positions,
        normals,
        local,
        local_normals,
        ..
    } = &mut *state;
    for (&entity, entry) in entries.iter() {
        if let Err(error) = backend.scene.read_cloth(entity, positions) {
            warn_once!("{entity}: cannot read the cloth: {error}");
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

fn report(commands: &mut Commands, state: &mut Cloths, entity: Entity, message: String) {
    warn!("{entity}: {message}");
    if let Ok(mut entity_commands) = commands.get_entity(entity) {
        entity_commands.try_insert(PhysicsError { message });
        state.failed.insert(entity);
    }
}

fn clear(commands: &mut Commands, state: &mut Cloths, entity: Entity) {
    if state.failed.remove(&entity)
        && let Ok(mut entity) = commands.get_entity(entity)
    {
        entity.try_remove::<PhysicsError>();
    }
}
