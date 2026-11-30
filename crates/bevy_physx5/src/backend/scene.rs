//! The PhysX scene and every object in it.

use std::collections::HashMap;
use std::fmt;
use std::ptr::{self, NonNull};
use std::sync::Arc;

use bevy::ecs::entity::{Entity, EntityHashMap, EntityHashSet};
use bevy::math::{Isometry3d, Vec2, Vec3};

use super::convert;
use super::{BackendError, BroadPhase, Physics, Solver};
use crate::joint::JointDescription;
use crate::{
    ArticulationJointState, ColliderMesh, CombineMode, ContactModification, GpuMode, GpuReadback,
    JointBroken, PhysicsMaterial, RigidBody,
};
use bevy::asset::AssetId;
use bevy_physx5_sys as sys;

mod aggregate;
mod articulation;
mod cloth;
mod controller;
mod particles;
mod pins;
mod soft_body;
mod vehicle;
pub(crate) use articulation::{ArticulationNode, DesiredArticulation, MimicError};
pub(crate) use cloth::ClothParams;
pub(crate) use particles::ParticleParams;
pub(crate) use pins::PinDesc;
pub(crate) use soft_body::SoftBodyParams;

/// Parameters for [`Scene::new`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SceneDesc {
    pub gravity: Vec3,
    pub worker_threads: u32,
    pub solver: Solver,
    pub broad_phase: BroadPhase,
    pub gpu_mode: GpuMode,
    pub gpu_readback: GpuReadback,
    pub enhanced_determinism: bool,
    /// Simulation scratch memory in 16 KiB blocks.
    pub scratch_blocks: u32,
    /// Relative normal speed below which contacts do not bounce; `None` keeps the
    /// PhysX default.
    pub bounce_threshold: Option<f32>,
    /// Persistent contact manifolds; off uses the classic contact generation.
    pub pcm: bool,
}

/// Shape geometry in PhysX conventions (capsules along X, planes `x = 0` with normal
/// +X), already scaled.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Geometry {
    Sphere {
        radius: f32,
    },
    Box {
        half_extents: Vec3,
    },
    Capsule {
        radius: f32,
        half_height: f32,
    },
    /// Along X.
    Cylinder {
        radius: f32,
        height: f32,
    },
    /// Along X with the apex at +X, centered halfway between apex and base.
    Cone {
        radius: f32,
        height: f32,
    },
    Plane,
    /// A mesh created with [`Scene::create_mesh`]. `scale` is the PhysX scale: for a
    /// height field, the row (X), height (Y) and column (Z) spacing.
    Mesh {
        mesh: MeshId,
        scale: Vec3,
    },
}

impl Geometry {
    /// Triangle meshes and height fields, which only static and kinematic bodies may
    /// have.
    fn is_volumeless(&self, meshes: &HashMap<MeshId, Mesh>) -> bool {
        match self {
            Geometry::Mesh { mesh, .. } => meshes
                .get(mesh)
                .is_some_and(|m| m.info.kind.is_volumeless()),
            _ => false,
        }
    }
}

/// The asset a mesh was created from.
pub type MeshId = AssetId<ColliderMesh>;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MeshKind {
    Convex,
    Triangles,
    /// A triangle mesh with a signed distance field, which dynamic bodies may have.
    SdfTriangles,
    HeightField,
}

impl MeshKind {
    /// Triangle meshes without a signed distance field and height fields, which only
    /// static and kinematic bodies may have.
    pub fn is_volumeless(self) -> bool {
        matches!(self, MeshKind::Triangles | MeshKind::HeightField)
    }
}

/// A mesh ready to be created on the main thread.
#[derive(Debug, Clone, PartialEq)]
pub enum CookedMesh {
    Convex(Vec<u8>),
    Triangles(Vec<u8>),
    HeightField {
        rows: u32,
        columns: u32,
        /// `rows * columns` samples in row-major order.
        heights: Vec<i16>,
        /// The material index of each cell in row-major order, or
        /// `sys::BPX_HEIGHT_FIELD_HOLE`; empty for all zero.
        materials: Vec<u8>,
        info: MeshInfo,
    },
}

/// How to place a mesh: its geometry is scaled by `scale` and offset by `offset`
/// (both in the collider's frame, before the entity's scale).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MeshInfo {
    pub kind: MeshKind,
    pub scale: Vec3,
    pub offset: Vec3,
}

struct Mesh {
    raw: NonNull<sys::BpxMesh>,
    info: MeshInfo,
    /// The highest material index of its triangles or cells.
    max_material: u32,
}

/// What a scene query may hit.
#[derive(Debug, Clone, Copy)]
pub struct QueryFilterDesc<'a> {
    /// Hits shapes whose memberships intersect the mask.
    pub mask: u32,
    pub static_bodies: bool,
    /// Dynamic and kinematic bodies.
    pub dynamic_bodies: bool,
    /// Entity bits of colliders or bodies to skip, sorted ascending.
    pub exclude: &'a [u64],
    /// Raycasts and sweeps return any hit, not the closest.
    pub any_hit: bool,
}

impl QueryFilterDesc<'_> {
    fn raw(&self) -> sys::BpxQueryFilter {
        let mut flags = 0;
        if self.static_bodies {
            flags |= sys::BPX_QUERY_STATIC;
        }
        if self.dynamic_bodies {
            flags |= sys::BPX_QUERY_DYNAMIC;
        }
        if self.any_hit {
            flags |= sys::BPX_QUERY_ANY_HIT;
        }
        debug_assert!(self.exclude.is_sorted(), "the bridge binary-searches it");
        sys::BpxQueryFilter {
            mask: self.mask,
            flags,
            exclude: self.exclude.as_ptr(),
            exclude_count: self.exclude.len() as u32,
        }
    }
}

/// A ray for [`Scene::raycast`]; `direction` has unit length.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ray {
    pub origin: Vec3,
    pub direction: Vec3,
    pub max_distance: f32,
}

impl Ray {
    fn raw(&self) -> sys::BpxRay {
        sys::BpxRay {
            origin: convert::vec3(self.origin),
            direction: convert::vec3(self.direction),
            max_distance: self.max_distance,
        }
    }
}

/// A shape hit by a scene query. Overlap queries set only the entities.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QueryHit {
    pub collider: Entity,
    pub body: Entity,
    pub position: Vec3,
    pub normal: Vec3,
    pub distance: f32,
    /// The query started inside the shape; position and normal are not meaningful.
    pub initial_overlap: bool,
    /// The triangle hit on a triangle mesh or height field.
    pub face_index: Option<u32>,
    /// Barycentric coordinates of a ray hit on that triangle.
    pub barycentric: Option<Vec2>,
    /// The material slot of that triangle.
    pub material_index: Option<u16>,
}

/// A shape for [`Scene::sweep_batch`]; `direction` has unit length.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShapeCastDesc {
    pub geometry: Geometry,
    pub pose: Isometry3d,
    pub direction: Vec3,
    pub max_distance: f32,
}

impl QueryHit {
    fn from_raw(hit: &sys::BpxQueryHit) -> Option<Self> {
        if hit.flags & sys::BPX_HIT_FOUND == 0 {
            return None;
        }
        Some(Self {
            collider: Entity::try_from_bits(hit.collider)?,
            body: Entity::try_from_bits(hit.body)?,
            position: convert::to_vec3(hit.position),
            normal: convert::to_vec3(hit.normal),
            distance: hit.distance,
            initial_overlap: hit.flags & sys::BPX_HIT_INITIAL_OVERLAP != 0,
            face_index: (hit.face_index != sys::BPX_NO_FACE).then_some(hit.face_index),
            barycentric: (hit.face_index != sys::BPX_NO_FACE).then_some(Vec2::new(hit.u, hit.v)),
            material_index: u16::try_from(hit.material_index).ok(),
        })
    }
}

/// Runs a query that copies at most `capacity` hits and returns the total, growing the
/// buffer and repeating it if needed.
fn collect_hits(out: &mut Vec<QueryHit>, mut query: impl FnMut(*mut sys::BpxQueryHit, u32) -> u32) {
    let mut stack = [sys::BpxQueryHit::default(); 32];
    let total = query(stack.as_mut_ptr(), stack.len() as u32);
    if total as usize <= stack.len() {
        out.extend(
            stack[..total as usize]
                .iter()
                .filter_map(QueryHit::from_raw),
        );
        return;
    }
    let mut heap = vec![sys::BpxQueryHit::default(); total as usize];
    // The scene does not change between the calls, so the total stays the same.
    let total = query(heap.as_mut_ptr(), total).min(heap.len() as u32);
    out.extend(heap[..total as usize].iter().filter_map(QueryHit::from_raw));
}

/// Everything needed to attach a shape to a body.
#[derive(Debug, Clone, PartialEq)]
pub struct ShapeDesc {
    pub geometry: Geometry,
    /// Pose of the shape in the body's frame.
    pub local_pose: Isometry3d,
    /// Material slot 0.
    pub material: PhysicsMaterial,
    /// Material slots 1 and up, for triangle meshes and height fields.
    pub extra_materials: Vec<PhysicsMaterial>,
    pub density: f32,
    pub role: ShapeRole,
    pub filter: ShapeFilter,
    /// Distance at which contacts are generated; `None` keeps the PhysX default.
    pub contact_offset: Option<f32>,
    /// Distance at which bodies come to rest (negative: inside); `None` keeps the
    /// PhysX default of 0.
    pub rest_offset: Option<f32>,
}

/// What a shape takes part in.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum ShapeRole {
    /// Simulation and scene queries.
    #[default]
    Solid,
    /// A trigger: reports overlaps, takes no part in the simulation or in scene
    /// queries, and adds no mass.
    Sensor,
    /// Scene queries only; adds no mass.
    QueryOnly,
    /// Simulation only.
    SimulationOnly,
}

/// Collision filtering and event reporting of a shape.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ShapeFilter {
    /// Two shapes interact only if each one's `memberships` intersect the other's
    /// `filters`.
    pub memberships: u32,
    pub filters: u32,
    /// Report contact starts and ends of pairs with this shape.
    pub events: bool,
    /// Report contact points of pairs with this shape in every step they touch.
    pub contact_points: bool,
    pub exclusions: bool,
    pub modify_contacts: bool,
}

impl Default for ShapeFilter {
    fn default() -> Self {
        Self {
            memberships: !0,
            filters: !0,
            events: false,
            contact_points: false,
            exclusions: false,
            modify_contacts: false,
        }
    }
}

impl ShapeFilter {
    fn raw(&self, direct_gpu: bool) -> sys::BpxFilter {
        let mut flags = 0;
        if self.events {
            flags |= sys::BPX_FILTER_EVENTS;
        }
        if self.contact_points {
            flags |= sys::BPX_FILTER_CONTACT_POINTS;
        }
        if self.exclusions {
            flags |= sys::BPX_FILTER_EXCLUSIONS;
        }
        if self.modify_contacts && !direct_gpu {
            flags |= sys::BPX_FILTER_MODIFY_CONTACTS;
        }
        sys::BpxFilter {
            memberships: self.memberships,
            filters: self.filters,
            flags,
        }
    }
}

fn filter_id(collider: Entity) -> u32 {
    // Bevy reserves u32::MAX as a raw entity index. Zero is reserved by the bridge.
    collider.index_u32() + 1
}

/// A change in the contact between two shapes during the last step. The entities may
/// have been despawned since.
#[derive(Debug, Clone, PartialEq)]
pub struct ContactEvent {
    pub colliders: [Entity; 2],
    pub bodies: [Entity; 2],
    pub started: bool,
    pub ended: bool,
    /// Range of this pair's points in [`Scene::contact_points`].
    pub points: std::ops::Range<usize>,
}

/// A contact point; the normal points from the second shape of its pair towards the
/// first.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContactPoint {
    pub position: Vec3,
    pub normal: Vec3,
    /// Negative when the shapes penetrate.
    pub separation: f32,
    /// Impulse the solver applied along the normal in the last step.
    pub impulse: f32,
}

/// A shape entered or left a trigger shape during the last step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TriggerEvent {
    /// The trigger first.
    pub colliders: [Entity; 2],
    pub bodies: [Entity; 2],
    pub entered: bool,
}

/// Motion properties of a dynamic or kinematic body.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BodyProperties {
    pub linear_damping: f32,
    pub angular_damping: f32,
    pub max_linear_speed: f32,
    pub max_angular_speed: f32,
    pub sleep_threshold: f32,
    /// `BPX_LOCK_*` bits: linear X, Y, Z, then angular X, Y, Z.
    pub locked_axes: u8,
    pub ccd: bool,
    pub speculative_ccd: bool,
    pub gravity: bool,
    /// Solver position iterations, `1..=255`.
    pub position_iterations: u8,
    /// Solver velocity iterations.
    pub velocity_iterations: u8,
    pub max_depenetration_speed: f32,
    pub max_contact_impulse: f32,
}

/// Mass properties that replace the computed ones.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct MassOverride {
    pub mass: Option<f32>,
    pub center: Option<Vec3>,
    pub inertia: Option<Vec3>,
}

/// The mass properties a body simulates with.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MassProperties {
    pub mass: f32,
    /// Center of mass and principal inertia axes, in the body frame.
    pub center: Isometry3d,
    /// Principal moments of inertia along the axes of `center`.
    pub inertia: Vec3,
}

/// How [`Scene::add_force`] interprets its values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ForceMode {
    Force,
    Impulse,
    Acceleration,
}

#[cfg(feature = "debug-render")]
/// A line of PhysX's debug visualization, in world space. Colors are `0xAARRGGBB`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DebugLine {
    pub start: Vec3,
    pub start_color: u32,
    pub end: Vec3,
    pub end_color: u32,
}

/// A body that moved during the last step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ActiveBody {
    pub entity: Entity,
    pub pose: Isometry3d,
    pub linear_velocity: Vec3,
    pub angular_velocity: Vec3,
}

#[derive(Debug)]
struct Body {
    raw: NonNull<sys::BpxActor>,
    kind: RigidBody,
    /// Created for a collider without a rigid body; owned by that collider entity.
    implicit: bool,
    colliders: Vec<Entity>,
    /// The articulation owns this actor when set.
    articulation: Option<Entity>,
    /// Removed from the PhysX scene by [`Scene::set_body_enabled`].
    disabled: bool,
}

#[derive(Debug)]
struct Shape {
    raw: NonNull<sys::BpxShape>,
    body: Entity,
    density: f32,
    material: MaterialKey,
    extra_materials: Vec<MaterialKey>,
    /// A triangle mesh or height field, which dynamic bodies cannot have.
    volumeless: bool,
}

/// Materials are shared by value: equal [`PhysicsMaterial`]s use one PhysX material.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct MaterialKey([u32; 5]);

impl MaterialKey {
    fn of(m: &PhysicsMaterial) -> Self {
        Self([
            m.static_friction.to_bits(),
            m.dynamic_friction.to_bits(),
            m.restitution.to_bits(),
            combine(m.friction_combine),
            combine(m.restitution_combine),
        ])
    }
}

#[derive(Debug)]
struct Material {
    raw: NonNull<sys::BpxMaterial>,
    users: u32,
}

fn combine(mode: CombineMode) -> u32 {
    match mode {
        CombineMode::Average => sys::BPX_COMBINE_AVERAGE,
        CombineMode::Min => sys::BPX_COMBINE_MIN,
        CombineMode::Multiply => sys::BPX_COMBINE_MULTIPLY,
        CombineMode::Max => sys::BPX_COMBINE_MAX,
    }
}

fn body_type(kind: RigidBody) -> u32 {
    match kind {
        RigidBody::Static => sys::BPX_BODY_STATIC,
        RigidBody::Dynamic => sys::BPX_BODY_DYNAMIC,
        RigidBody::Kinematic => sys::BPX_BODY_KINEMATIC,
    }
}

#[derive(Debug)]
struct Joint {
    bodies: [Entity; 2],
    raw: Option<NonNull<sys::BpxJoint>>,
    broken: bool,
}

impl Joint {
    fn release(&mut self) {
        if let Some(raw) = self.raw.take() {
            // SAFETY: this joint owns the handle and is released while both actors
            // are live and the scene is exclusively borrowed.
            unsafe { sys::bpx_joint_release(raw.as_ptr()) };
        }
    }
}

/// A PhysX scene with its own CPU dispatcher. Bodies, shapes and joints are keyed by
/// the entities they represent.
pub struct Scene {
    raw: NonNull<sys::BpxScene>,
    gpu_active: bool,
    direct_gpu_active: bool,
    bodies: EntityHashMap<Body>,
    controllers: EntityHashMap<controller::NativeController>,
    vehicles: EntityHashMap<vehicle::VehicleRecord>,
    articulations: EntityHashMap<articulation::NativeArticulation>,
    articulation_states_raw: Vec<sys::BpxArticulationJointState>,
    articulation_states: Vec<(Entity, ArticulationJointState)>,
    mimics: EntityHashMap<articulation::Mimic>,
    aggregates: EntityHashMap<aggregate::NativeAggregate>,
    /// Set when bodies or desired members change.
    aggregates_dirty: bool,
    cloths: EntityHashMap<cloth::NativeCloth>,
    /// Set when cloth pins may be created.
    cloth_pins_dirty: bool,
    particles: EntityHashMap<particles::NativeParticles>,
    soft_bodies: EntityHashMap<soft_body::NativeSoftBody>,
    /// Set when soft body pins may be created.
    soft_body_pins_dirty: bool,
    /// Mimic joints to create, or to report as waiting.
    dirty_mimics: EntityHashSet,
    joints: EntityHashMap<Joint>,
    /// Includes joints still waiting for an actor to be created.
    joints_by_body: EntityHashMap<EntityHashSet>,
    dirty_joints: EntityHashSet,
    joint_breaks_raw: Vec<u64>,
    shapes: EntityHashMap<Shape>,
    pair_identities_dirty: bool,
    pair_exclusions_active: bool,
    materials: HashMap<MaterialKey, Material>,
    /// One reference to each mesh; shapes hold their own.
    meshes: HashMap<MeshId, Mesh>,
    kinematic: EntityHashSet,
    active_raw: Vec<sys::BpxActiveActor>,
    active: Vec<ActiveBody>,
    sleep_raw: Vec<sys::BpxSleepEvent>,
    /// Scratch space for reading deformables and particles, which only grows.
    readback: [Vec<sys::BpxVec3>; 2],
    #[cfg(feature = "debug-render")]
    debug_raw: Vec<sys::BpxDebugLine>,
    sleep: Vec<(Entity, bool)>,
    contacts_raw: Vec<sys::BpxContactEvent>,
    points_raw: Vec<sys::BpxContactPoint>,
    triggers_raw: Vec<sys::BpxTriggerEvent>,
    contacts: Vec<ContactEvent>,
    points: Vec<ContactPoint>,
    triggers: Vec<TriggerEvent>,
    // Declared last so it is dropped after `Drop::drop` released everything above.
    physics: Arc<Physics>,
}

// SAFETY: the bridge allows a scene and its objects to be used from any thread as long
// as mutation is exclusive; every mutating method here takes `&mut self`, and the raw
// pointers are owned by this struct alone.
unsafe impl Send for Scene {}
// SAFETY: `&self` methods only perform reads, which PhysX allows concurrently while no
// write is in progress, and `&mut self` excludes concurrent writes.
unsafe impl Sync for Scene {}

impl Scene {
    pub fn new(physics: Arc<Physics>, desc: &SceneDesc) -> Result<Self, BackendError> {
        let mut flags = 0;
        if desc.enhanced_determinism {
            flags |= sys::BPX_SCENE_FLAG_ENHANCED_DETERMINISM;
        }
        if desc.gpu_readback == GpuReadback::Direct {
            flags |= sys::BPX_SCENE_FLAG_DIRECT_GPU;
        }
        if !desc.pcm {
            flags |= sys::BPX_SCENE_FLAG_DISABLE_PCM;
        }
        let raw_desc = sys::BpxSceneDesc {
            gravity: convert::vec3(desc.gravity),
            worker_threads: desc.worker_threads,
            solver: match desc.solver {
                Solver::Pgs => sys::BPX_SOLVER_PGS,
                Solver::Tgs => sys::BPX_SOLVER_TGS,
            },
            broad_phase: match desc.broad_phase {
                BroadPhase::Pabp => sys::BPX_BROAD_PHASE_PABP,
                BroadPhase::Abp => sys::BPX_BROAD_PHASE_ABP,
                BroadPhase::Sap => sys::BPX_BROAD_PHASE_SAP,
            },
            gpu_mode: match desc.gpu_mode {
                GpuMode::Off => sys::BPX_GPU_OFF,
                GpuMode::Auto => sys::BPX_GPU_AUTO,
                GpuMode::Required => sys::BPX_GPU_REQUIRED,
            },
            flags,
            scratch_blocks: desc.scratch_blocks,
            bounce_threshold_velocity: desc.bounce_threshold.unwrap_or(0.0),
        };
        let mut raw = ptr::null_mut();
        // SAFETY: `physics.raw` is live (kept alive by the Arc); `raw_desc` and `raw`
        // are valid for the duration of the call.
        BackendError::check(unsafe {
            sys::bpx_scene_create(physics.raw.as_ptr(), &raw_desc, &mut raw)
        })?;
        let raw = NonNull::new(raw).ok_or(BackendError::CreationFailed)?;
        // SAFETY: the scene is live and querying its flags is read-only.
        let gpu_active = unsafe { sys::bpx_scene_uses_gpu(raw.as_ptr()) };
        // SAFETY: the scene is live and querying its flags is read-only.
        let direct_gpu_active = unsafe { sys::bpx_scene_uses_direct_gpu(raw.as_ptr()) };
        Ok(Self {
            raw,
            gpu_active,
            direct_gpu_active,
            bodies: EntityHashMap::default(),
            controllers: EntityHashMap::default(),
            vehicles: EntityHashMap::default(),
            articulations: EntityHashMap::default(),
            articulation_states_raw: Vec::new(),
            articulation_states: Vec::new(),
            mimics: EntityHashMap::default(),
            aggregates: EntityHashMap::default(),
            aggregates_dirty: false,
            cloths: EntityHashMap::default(),
            cloth_pins_dirty: false,
            soft_bodies: EntityHashMap::default(),
            soft_body_pins_dirty: false,
            particles: EntityHashMap::default(),
            dirty_mimics: EntityHashSet::default(),
            joints: EntityHashMap::default(),
            joints_by_body: EntityHashMap::default(),
            dirty_joints: EntityHashSet::default(),
            joint_breaks_raw: Vec::new(),
            shapes: EntityHashMap::default(),
            pair_identities_dirty: false,
            pair_exclusions_active: false,
            materials: HashMap::new(),
            meshes: HashMap::new(),
            kinematic: EntityHashSet::default(),
            active_raw: Vec::new(),
            active: Vec::new(),
            sleep_raw: Vec::new(),
            readback: [Vec::new(), Vec::new()],
            #[cfg(feature = "debug-render")]
            debug_raw: Vec::new(),
            sleep: Vec::new(),
            contacts_raw: Vec::new(),
            points_raw: Vec::new(),
            triggers_raw: Vec::new(),
            contacts: Vec::new(),
            points: Vec::new(),
            triggers: Vec::new(),
            physics,
        })
    }

    pub fn physics(&self) -> &Arc<Physics> {
        &self.physics
    }

    pub(crate) fn uses_gpu(&self) -> bool {
        self.gpu_active
    }

    pub(crate) fn uses_direct_gpu(&self) -> bool {
        self.direct_gpu_active
    }

    /// Advances the simulation by `dt` seconds and waits for the results.
    pub fn step(&mut self, dt: f32) -> Result<(), BackendError> {
        // SAFETY: `self.raw` is live and `&mut self` guarantees exclusive access.
        BackendError::check(unsafe { sys::bpx_scene_step(self.raw.as_ptr(), dt) })
    }

    #[cfg(feature = "debug-render")]
    /// Enables debug visualization (`BPX_DEBUG_*` flags) for the following steps; a
    /// `scale` of 0 disables it.
    pub fn set_debug_visualization(&mut self, scale: f32, flags: u32) -> Result<(), BackendError> {
        // SAFETY: `self.raw` is live and `&mut self` guarantees exclusive access.
        BackendError::check(unsafe {
            sys::bpx_scene_set_debug_visualization(self.raw.as_ptr(), scale, flags)
        })
    }

    #[cfg(feature = "debug-render")]
    /// Appends the debug lines of the last step to `out`.
    pub fn debug_lines(&mut self, out: &mut Vec<DebugLine>) {
        let raw = self.raw.as_ptr();
        // SAFETY: `raw` is live; a null buffer only queries the count.
        let count = unsafe { sys::bpx_scene_debug_lines(raw, std::ptr::null_mut(), 0) } as usize;
        if count == 0 {
            return;
        }
        self.debug_raw.clear();
        self.debug_raw.resize(count, sys::BpxDebugLine::default());
        // SAFETY: `debug_raw` has `count` elements, the count just reported for the
        // unchanged render buffer.
        let copied =
            unsafe { sys::bpx_scene_debug_lines(raw, self.debug_raw.as_mut_ptr(), count as u32) };
        debug_assert_eq!(copied as usize, count);
        out.extend(self.debug_raw.iter().map(|l| DebugLine {
            start: convert::to_vec3(l.start),
            start_color: l.start_color,
            end: convert::to_vec3(l.end),
            end_color: l.end_color,
        }));
    }

    pub fn set_gravity(&mut self, gravity: Vec3) {
        // SAFETY: `self.raw` is live and `&mut self` guarantees exclusive access.
        unsafe { sys::bpx_scene_set_gravity(self.raw.as_ptr(), convert::vec3(gravity)) };
    }

    #[cfg(test)]
    pub fn gravity(&self) -> Vec3 {
        // SAFETY: `self.raw` is live; this is a read.
        convert::to_vec3(unsafe { sys::bpx_scene_get_gravity(self.raw.as_ptr()) })
    }

    pub fn rigid_actor_count(&self) -> u32 {
        // SAFETY: `self.raw` is live; this is a read.
        unsafe { sys::bpx_scene_rigid_actor_count(self.raw.as_ptr()) }
    }

    // --- Joints -------------------------------------------------------------------

    pub(crate) fn update_joint(&mut self, entity: Entity, bodies: Option<[Entity; 2]>) {
        if let Some(mut joint) = self.joints.remove(&entity) {
            joint.release();
            for body in joint.bodies {
                if let Some(joints) = self.joints_by_body.get_mut(&body) {
                    joints.remove(&entity);
                    if joints.is_empty() {
                        self.joints_by_body.remove(&body);
                    }
                }
            }
        }

        if let Some(bodies) = bodies {
            for body in bodies {
                self.joints_by_body.entry(body).or_default().insert(entity);
            }
            self.joints.insert(
                entity,
                Joint {
                    bodies,
                    raw: None,
                    broken: false,
                },
            );
            self.dirty_joints.insert(entity);
        } else {
            self.dirty_joints.remove(&entity);
        }
    }

    pub(crate) fn take_dirty_joints(&mut self) -> EntityHashSet {
        std::mem::take(&mut self.dirty_joints)
    }

    pub(crate) fn reconcile_joint(
        &mut self,
        entity: Entity,
        desc: &JointDescription,
    ) -> Result<(), BackendError> {
        let joint = self
            .joints
            .get_mut(&entity)
            .ok_or(BackendError::InvalidArgument)?;
        if joint.broken || joint.raw.is_some() {
            return Ok(());
        }
        let [a, b] = joint.bodies.map(|body| self.bodies.get(&body));
        let (Some(a), Some(b)) = (a, b) else {
            return Ok(());
        };
        if a.implicit || b.implicit || a.articulation.is_some() || b.articulation.is_some() {
            return Ok(());
        }
        let desc = super::joint::descriptor(entity, desc);
        let mut raw = ptr::null_mut();
        // SAFETY: both actors are live in this exclusively borrowed scene, and
        // the descriptor initializes the options selected by its kind, and it and
        // the out-pointer remain valid for the call.
        BackendError::check(unsafe {
            sys::bpx_joint_create(
                self.raw.as_ptr(),
                a.raw.as_ptr(),
                b.raw.as_ptr(),
                &desc,
                &mut raw,
            )
        })?;
        joint.raw = Some(NonNull::new(raw).ok_or(BackendError::CreationFailed)?);
        Ok(())
    }

    /// The force and torque of a live joint on its first body in the last step.
    pub(crate) fn joint_force(&self, entity: Entity) -> Option<(Vec3, Vec3)> {
        let raw = self.joints.get(&entity)?.raw?;
        let (mut force, mut torque) = Default::default();
        // SAFETY: the joint handle is live and owned by this scene, which is idle
        // between steps; both out-pointers are valid.
        let status = unsafe { sys::bpx_joint_force(raw.as_ptr(), &mut force, &mut torque) };
        BackendError::check(status).ok()?;
        Some((convert::to_vec3(force), convert::to_vec3(torque)))
    }

    pub(crate) fn joint_breaks(&mut self) -> impl Iterator<Item = JointBroken> + '_ {
        let raw = self.raw.as_ptr();
        drain(&mut self.joint_breaks_raw, |out, capacity| {
            // SAFETY: the scene is live and idle, and the buffer holds `capacity` entries.
            unsafe { sys::bpx_scene_joint_breaks(raw, out, capacity) }
        });
        self.joint_breaks_raw.iter().filter_map(|&bits| {
            let entity = Entity::try_from_bits(bits)?;
            let joint = self.joints.get_mut(&entity)?;
            if joint.broken || joint.raw.is_none() {
                return None;
            }
            joint.broken = true;
            let [body1, body2] = joint.bodies;
            Some(JointBroken {
                joint: entity,
                body1,
                body2,
            })
        })
    }

    // --- Bodies -------------------------------------------------------------------

    pub fn body_kind(&self, entity: Entity) -> Option<RigidBody> {
        self.bodies.get(&entity).map(|b| b.kind)
    }

    pub fn is_implicit(&self, entity: Entity) -> bool {
        self.bodies.get(&entity).is_some_and(|b| b.implicit)
    }

    pub fn colliders_of(&self, body: Entity) -> &[Entity] {
        self.bodies.get(&body).map_or(&[], |b| &b.colliders)
    }

    /// Creates a body for `entity`, which must not have one yet.
    pub fn create_body(
        &mut self,
        entity: Entity,
        kind: RigidBody,
        pose: Isometry3d,
        implicit: bool,
        initial_velocities: (Vec3, Vec3),
    ) -> Result<(), BackendError> {
        if self.bodies.contains_key(&entity) {
            return Err(BackendError::InvalidArgument);
        }
        let desc = sys::BpxActorDesc {
            body_type: body_type(kind),
            pose: convert::pose(pose),
            user_data: entity.to_bits(),
            linear_velocity: convert::vec3(initial_velocities.0),
            angular_velocity: convert::vec3(initial_velocities.1),
        };
        let mut raw = ptr::null_mut();
        // SAFETY: `self.raw` is live and exclusively borrowed; `desc` and `raw` are
        // valid for the duration of the call.
        BackendError::check(unsafe { sys::bpx_actor_create(self.raw.as_ptr(), &desc, &mut raw) })?;
        let raw = NonNull::new(raw).ok_or(BackendError::CreationFailed)?;
        self.bodies.insert(
            entity,
            Body {
                raw,
                kind,
                implicit,
                colliders: Vec::new(),
                articulation: None,
                disabled: false,
            },
        );
        if kind == RigidBody::Kinematic {
            self.kinematic.insert(entity);
        }
        if !implicit && let Some(joints) = self.joints_by_body.get(&entity) {
            self.dirty_joints.extend(joints);
        }
        self.aggregates_dirty |= !self.aggregates.is_empty();
        self.mark_pins_dirty();
        Ok(())
    }

    /// Entities of all kinematic bodies.
    pub fn kinematic_bodies(&self) -> &EntityHashSet {
        &self.kinematic
    }

    /// Releases the body of `entity`, its joints and its shapes. Returns the
    /// colliders that were attached to it, so the caller can attach them elsewhere.
    pub fn release_body(&mut self, entity: Entity) -> Vec<Entity> {
        if self.articulation_owner(entity).is_some() {
            return Vec::new();
        }
        let Some(body) = self.bodies.remove(&entity) else {
            return Vec::new();
        };
        self.vehicles.remove(&entity);
        self.forget_aggregate_member(entity);
        self.release_pins_of(entity);
        if !body.implicit
            && let Some(joints) = self.joints_by_body.get(&entity)
        {
            for joint in joints {
                if let Some(joint) = self.joints.get_mut(joint) {
                    joint.release();
                }
            }
            self.dirty_joints.extend(joints);
        }
        self.kinematic.remove(&entity);
        for collider in &body.colliders {
            if let Some(shape) = self.shapes.remove(collider) {
                self.pair_identities_dirty = true;
                self.release_shape_materials(shape);
            }
        }
        // SAFETY: the actor was created by this scene and is released exactly once,
        // here; its shapes go with it and were just removed from `self.shapes`.
        unsafe { sys::bpx_actor_release(body.raw.as_ptr()) };
        body.colliders
    }

    /// Changes the body type. Between dynamic and kinematic this only flips a flag;
    /// to or from static the actor is recreated at its current pose, and the colliders
    /// that were attached are returned for re-attachment.
    pub fn set_body_kind(
        &mut self,
        entity: Entity,
        kind: RigidBody,
    ) -> Result<Vec<Entity>, BackendError> {
        if self.articulation_owner(entity).is_some() {
            return Err(BackendError::InvalidArgument);
        }
        let body = self
            .bodies
            .get_mut(&entity)
            .ok_or(BackendError::InvalidArgument)?;
        if body.kind == kind {
            return Ok(Vec::new());
        }
        if self.direct_gpu_active {
            return Err(BackendError::DirectGpuUnsupported);
        }
        if body.kind != RigidBody::Static && kind != RigidBody::Static {
            // A dynamic body cannot keep triangle meshes or height fields; they are
            // returned to be rebuilt, which then reports why they are invalid.
            let mut detached = Vec::new();
            if kind == RigidBody::Dynamic {
                detached = body
                    .colliders
                    .iter()
                    .copied()
                    .filter(|c| self.shapes.get(c).is_some_and(|s| s.volumeless))
                    .collect();
                for &collider in &detached {
                    self.detach_shape(collider);
                }
            }
            let body = self
                .bodies
                .get_mut(&entity)
                .expect("checked above and not removed by detaching shapes");
            // SAFETY: `body.raw` is a live dynamic actor of this exclusively borrowed scene.
            BackendError::check(unsafe {
                sys::bpx_actor_set_body_type(body.raw.as_ptr(), body_type(kind))
            })?;
            body.kind = kind;
            if kind == RigidBody::Kinematic {
                self.kinematic.insert(entity);
            } else {
                self.kinematic.remove(&entity);
            }
            return Ok(detached);
        }
        // SAFETY: `body.raw` is live; this is a read.
        let pose = convert::isometry(unsafe { sys::bpx_actor_get_pose(body.raw.as_ptr()) });
        let implicit = body.implicit;
        let colliders = self.release_body(entity);
        self.create_body(entity, kind, pose, implicit, (Vec3::ZERO, Vec3::ZERO))?;
        Ok(colliders)
    }

    /// Teleports a static or dynamic body, or sets the target of a kinematic one.
    pub fn set_pose(&mut self, entity: Entity, pose: Isometry3d) -> Result<(), BackendError> {
        let body = self
            .bodies
            .get(&entity)
            .ok_or(BackendError::InvalidArgument)?;
        let pose = convert::pose(pose);
        // SAFETY: `body.raw` is live and the scene is exclusively borrowed.
        BackendError::check(unsafe {
            // Kinematic targets need the actor in the scene; a disabled one teleports.
            if body.kind == RigidBody::Kinematic && !body.disabled {
                sys::bpx_actor_set_kinematic_target(body.raw.as_ptr(), pose)
            } else {
                sys::bpx_actor_set_global_pose(body.raw.as_ptr(), pose, true)
            }
        })
    }

    /// Sets the velocities of a dynamic body.
    pub fn set_velocities(
        &mut self,
        entity: Entity,
        linear: Vec3,
        angular: Vec3,
    ) -> Result<(), BackendError> {
        let body = self
            .bodies
            .get(&entity)
            .ok_or(BackendError::InvalidArgument)?;
        // SAFETY: `body.raw` is live and the scene is exclusively borrowed.
        BackendError::check(unsafe {
            sys::bpx_actor_set_velocities(
                body.raw.as_ptr(),
                convert::vec3(linear),
                convert::vec3(angular),
                true,
            )
        })
    }

    /// Recomputes mass and inertia of a dynamic or kinematic body from its shapes, then
    /// applies the overrides.
    pub fn update_mass(
        &mut self,
        entity: Entity,
        overrides: &MassOverride,
    ) -> Result<(), BackendError> {
        let body = self
            .bodies
            .get(&entity)
            .ok_or(BackendError::InvalidArgument)?;
        if body.kind == RigidBody::Static {
            return Ok(());
        }
        let (shapes, densities): (Vec<_>, Vec<_>) = body
            .colliders
            .iter()
            .filter_map(|c| self.shapes.get(c))
            .map(|s| (s.raw.as_ptr().cast_const(), s.density))
            .unzip();
        let mut raw_override = sys::BpxMassOverride::default();
        if let Some(mass) = overrides.mass {
            raw_override.flags |= sys::BPX_MASS_OVERRIDE_MASS;
            raw_override.mass = mass;
        }
        if let Some(center) = overrides.center {
            raw_override.flags |= sys::BPX_MASS_OVERRIDE_CENTER;
            raw_override.center = convert::vec3(center);
        }
        if let Some(inertia) = overrides.inertia {
            raw_override.flags |= sys::BPX_MASS_OVERRIDE_INERTIA;
            raw_override.inertia = convert::vec3(inertia);
        }
        // SAFETY: `body.raw` is live; `shapes` and `densities` have `len()` elements
        // each and point to shapes attached to this body; `raw_override` is valid for
        // the call.
        BackendError::check(unsafe {
            sys::bpx_actor_update_mass(
                body.raw.as_ptr(),
                shapes.as_ptr(),
                densities.as_ptr(),
                shapes.len() as u32,
                &raw_override,
            )
        })
    }

    fn dynamic_raw(&self, entity: Entity) -> Result<NonNull<sys::BpxActor>, BackendError> {
        match self.bodies.get(&entity) {
            Some(body) if body.kind != RigidBody::Static => Ok(body.raw),
            _ => Err(BackendError::InvalidArgument),
        }
    }

    /// Like [`Self::dynamic_raw`], but `None` for a disabled body, which PhysX does
    /// not simulate: forces, wake-up and sleep do not apply to it.
    fn simulated_raw(
        &self,
        entity: Entity,
    ) -> Result<Option<NonNull<sys::BpxActor>>, BackendError> {
        let raw = self.dynamic_raw(entity)?;
        Ok((!self.bodies[&entity].disabled).then_some(raw))
    }

    /// Removes a body from the simulation, scene queries and events, or adds it back.
    /// The body keeps its shapes, pose and velocities; its joints pause with it.
    /// Articulation links cannot be disabled.
    pub fn set_body_enabled(&mut self, entity: Entity, enabled: bool) -> Result<(), BackendError> {
        let body = self
            .bodies
            .get_mut(&entity)
            .ok_or(BackendError::InvalidArgument)?;
        if body.articulation.is_some() {
            return Err(BackendError::InvalidArgument);
        }
        if body.disabled != enabled {
            return Ok(());
        }
        // SAFETY: `self.raw` and `body.raw`, a standalone actor of this scene, are live
        // and the scene is exclusively borrowed.
        BackendError::check(unsafe {
            sys::bpx_scene_set_actor_enabled(self.raw.as_ptr(), body.raw.as_ptr(), enabled)
        })?;
        body.disabled = !enabled;
        // Removing an actor from the scene removes it from its aggregate.
        self.forget_aggregate_member(entity);
        Ok(())
    }

    pub fn set_properties(
        &mut self,
        entity: Entity,
        p: &BodyProperties,
    ) -> Result<(), BackendError> {
        let raw = self.dynamic_raw(entity)?;
        let mut flags = 0;
        if p.speculative_ccd {
            flags |= sys::BPX_BODY_FLAG_SPECULATIVE_CCD;
        }
        if p.ccd {
            flags |= sys::BPX_BODY_FLAG_CCD;
        }
        if !p.gravity {
            flags |= sys::BPX_BODY_FLAG_DISABLE_GRAVITY;
        }
        let raw_properties = sys::BpxBodyProperties {
            linear_damping: p.linear_damping,
            angular_damping: p.angular_damping,
            max_linear_velocity: p.max_linear_speed,
            max_angular_velocity: p.max_angular_speed,
            sleep_threshold: p.sleep_threshold,
            lock_flags: u32::from(p.locked_axes),
            flags,
            position_iterations: u32::from(p.position_iterations),
            velocity_iterations: u32::from(p.velocity_iterations),
            max_depenetration_velocity: p.max_depenetration_speed,
            max_contact_impulse: p.max_contact_impulse,
        };
        // SAFETY: `raw` is a live non-static actor of this exclusively borrowed scene.
        // The bridge applies the properties supported by that actor type.
        BackendError::check(unsafe { sys::bpx_actor_set_properties(raw.as_ptr(), &raw_properties) })
    }

    /// Adds a world-space force and torque for the next step. With `wake` false, a
    /// sleeping body ignores it.
    pub fn add_force(
        &mut self,
        entity: Entity,
        force: Vec3,
        torque: Vec3,
        mode: ForceMode,
        wake: bool,
    ) -> Result<(), BackendError> {
        let Some(raw) = self.simulated_raw(entity)? else {
            return Ok(());
        };
        let mode = match mode {
            ForceMode::Force => sys::BPX_FORCE_MODE_FORCE,
            ForceMode::Impulse => sys::BPX_FORCE_MODE_IMPULSE,
            ForceMode::Acceleration => sys::BPX_FORCE_MODE_ACCELERATION,
        };
        // SAFETY: `raw` is a live actor of this exclusively borrowed scene.
        BackendError::check(unsafe {
            sys::bpx_actor_add_force(
                raw.as_ptr(),
                convert::vec3(force),
                convert::vec3(torque),
                mode,
                wake,
            )
        })
    }

    /// Adds a world-space force at a world-space point for the next step, which also
    /// adds the torque about the center of mass. With `wake` false, a sleeping body
    /// ignores it.
    pub fn add_force_at_point(
        &mut self,
        entity: Entity,
        force: Vec3,
        point: Vec3,
        mode: ForceMode,
        wake: bool,
    ) -> Result<(), BackendError> {
        let Some(raw) = self.simulated_raw(entity)? else {
            return Ok(());
        };
        let mode = match mode {
            ForceMode::Force => sys::BPX_FORCE_MODE_FORCE,
            ForceMode::Impulse => sys::BPX_FORCE_MODE_IMPULSE,
            ForceMode::Acceleration => sys::BPX_FORCE_MODE_ACCELERATION,
        };
        // SAFETY: `raw` is a live actor of this exclusively borrowed scene.
        BackendError::check(unsafe {
            sys::bpx_actor_add_force_at_point(
                raw.as_ptr(),
                convert::vec3(force),
                convert::vec3(point),
                mode,
                wake,
            )
        })
    }

    /// The mass properties of a dynamic or kinematic body or an articulation link.
    pub fn mass_properties(&self, entity: Entity) -> Option<MassProperties> {
        let body = self.bodies.get(&entity)?;
        if body.kind == RigidBody::Static {
            return None;
        }
        let mut raw = sys::BpxMassProperties::default();
        // SAFETY: `body.raw` is live; `raw` is a valid out-pointer.
        let status = unsafe { sys::bpx_actor_get_mass_properties(body.raw.as_ptr(), &mut raw) };
        BackendError::check(status).ok()?;
        Some(MassProperties {
            mass: raw.mass,
            center: convert::isometry(raw.center_frame),
            inertia: convert::to_vec3(raw.inertia),
        })
    }

    pub fn wake_up(&mut self, entity: Entity) -> Result<(), BackendError> {
        let Some(raw) = self.simulated_raw(entity)? else {
            return Ok(());
        };
        // SAFETY: `raw` is a live actor of this exclusively borrowed scene.
        BackendError::check(unsafe { sys::bpx_actor_wake_up(raw.as_ptr()) })
    }

    pub fn put_to_sleep(&mut self, entity: Entity) -> Result<(), BackendError> {
        let Some(raw) = self.simulated_raw(entity)? else {
            return Ok(());
        };
        // SAFETY: `raw` is a live actor of this exclusively borrowed scene.
        BackendError::check(unsafe { sys::bpx_actor_put_to_sleep(raw.as_ptr()) })
    }

    /// Sleep state changes of the last step: `(entity, asleep)`, in order.
    pub fn sleep_events(&mut self) -> &[(Entity, bool)] {
        loop {
            let capacity = self.sleep_raw.len() as u32;
            // SAFETY: `self.raw` is live; `sleep_raw` has `capacity` elements.
            let total = unsafe {
                sys::bpx_scene_sleep_events(
                    self.raw.as_ptr(),
                    self.sleep_raw.as_mut_ptr(),
                    capacity,
                )
            };
            if total <= capacity {
                self.sleep.clear();
                self.sleep.extend(
                    self.sleep_raw[..total as usize]
                        .iter()
                        .filter_map(|e| Some((Entity::try_from_bits(e.user_data)?, e.asleep != 0))),
                );
                return &self.sleep;
            }
            self.sleep_raw
                .resize(total as usize * 2, sys::BpxSleepEvent::default());
        }
    }

    /// The closest hit of each ray, appended to `out` in order. Queries see the scene
    /// as of the last step.
    pub fn raycast(&self, rays: &[Ray], filter: &QueryFilterDesc, out: &mut Vec<Option<QueryHit>>) {
        let raw_filter = filter.raw();
        let mut one = [sys::BpxQueryHit::default()];
        let mut many = Vec::new();
        let hits: &mut [sys::BpxQueryHit] = if rays.len() <= 1 {
            &mut one[..rays.len()]
        } else {
            many.resize(rays.len(), sys::BpxQueryHit::default());
            &mut many
        };
        let raw_rays: Vec<sys::BpxRay>;
        let one_ray;
        let rays_ptr = if let [ray] = rays {
            one_ray = ray.raw();
            &one_ray as *const sys::BpxRay
        } else {
            raw_rays = rays.iter().map(Ray::raw).collect();
            raw_rays.as_ptr()
        };
        // SAFETY: `self.raw` is live and queries only read it; `rays_ptr` and `hits`
        // both have `rays.len()` elements; `raw_filter.exclude` points into
        // `filter.exclude`, which outlives the call.
        unsafe {
            sys::bpx_scene_raycast(
                self.raw.as_ptr(),
                rays_ptr,
                rays.len() as u32,
                &raw_filter,
                hits.as_mut_ptr(),
            )
        };
        out.extend(hits.iter().map(QueryHit::from_raw));
    }

    /// Every hit along the ray, appended to `out` in no particular order.
    pub fn raycast_all(&self, ray: &Ray, filter: &QueryFilterDesc, out: &mut Vec<QueryHit>) {
        let (raw_ray, raw_filter) = (ray.raw(), filter.raw());
        collect_hits(out, |buffer, capacity| {
            // SAFETY: `self.raw` is live and queries only read it; `buffer` has
            // `capacity` elements; the filter's exclude list outlives the call.
            unsafe {
                sys::bpx_scene_raycast_all(
                    self.raw.as_ptr(),
                    &raw_ray,
                    &raw_filter,
                    buffer,
                    capacity,
                )
            }
        });
    }

    /// The closest hit of `geometry` at `pose` moved along the unit vector `direction`.
    /// Planes cannot be swept.
    pub fn sweep(
        &self,
        geometry: &Geometry,
        pose: Isometry3d,
        direction: Vec3,
        max_distance: f32,
        filter: &QueryFilterDesc,
    ) -> Option<QueryHit> {
        let raw_geometry = self.raw_geometry(geometry).ok()?;
        let raw_filter = filter.raw();
        let mut hit = sys::BpxQueryHit::default();
        // SAFETY: `self.raw` is live and queries only read it; all pointers are valid
        // for the call.
        let found = unsafe {
            sys::bpx_scene_sweep(
                self.raw.as_ptr(),
                &raw_geometry,
                convert::pose(pose),
                convert::vec3(direction),
                max_distance,
                &raw_filter,
                &mut hit,
            )
        };
        found.then(|| QueryHit::from_raw(&hit)).flatten()
    }

    /// Every shape overlapping `geometry` at `pose`, appended to `out`. Planes cannot
    /// be used.
    pub fn overlap(
        &self,
        geometry: &Geometry,
        pose: Isometry3d,
        filter: &QueryFilterDesc,
        out: &mut Vec<QueryHit>,
    ) {
        let Ok(raw_geometry) = self.raw_geometry(geometry) else {
            return;
        };
        let (raw_pose, raw_filter) = (convert::pose(pose), filter.raw());
        collect_hits(out, |buffer, capacity| {
            // SAFETY: `self.raw` is live and queries only read it; `buffer` has
            // `capacity` elements; the other pointers are valid for the call.
            unsafe {
                sys::bpx_scene_overlap(
                    self.raw.as_ptr(),
                    &raw_geometry,
                    raw_pose,
                    &raw_filter,
                    buffer,
                    capacity,
                )
            }
        });
    }

    /// The closest hit of each sweep, appended to `out` in order. A sweep of a plane or
    /// an unknown mesh has no hit.
    pub fn sweep_batch(
        &self,
        casts: &[ShapeCastDesc],
        filter: &QueryFilterDesc,
        out: &mut Vec<Option<QueryHit>>,
    ) {
        let invalid = sys::BpxGeometry {
            kind: sys::BPX_GEOMETRY_PLANE,
            ..Default::default()
        };
        let raw_casts: Vec<sys::BpxShapeCast> = casts
            .iter()
            .map(|c| sys::BpxShapeCast {
                // Planes cannot be swept, so the bridge reports no hit.
                geometry: self.raw_geometry(&c.geometry).unwrap_or(invalid),
                pose: convert::pose(c.pose),
                direction: convert::vec3(c.direction),
                max_distance: c.max_distance,
            })
            .collect();
        let mut hits = vec![sys::BpxQueryHit::default(); casts.len()];
        let raw_filter = filter.raw();
        // SAFETY: `self.raw` is live and queries only read it; `raw_casts` and `hits`
        // have `casts.len()` elements; the filter's exclude list outlives the call.
        unsafe {
            sys::bpx_scene_sweep_batch(
                self.raw.as_ptr(),
                raw_casts.as_ptr(),
                raw_casts.len() as u32,
                &raw_filter,
                hits.as_mut_ptr(),
            )
        };
        out.extend(hits.iter().map(QueryHit::from_raw));
    }

    /// The overlaps of each shape: `out[i]` is replaced with the colliders that the
    /// `i`th shape overlaps. Planes and unknown meshes overlap nothing.
    pub fn overlap_batch(
        &self,
        shapes: &[(Geometry, Isometry3d)],
        filter: &QueryFilterDesc,
        out: &mut [Vec<Entity>],
    ) {
        let invalid = sys::BpxGeometry {
            kind: sys::BPX_GEOMETRY_PLANE,
            ..Default::default()
        };
        let queries: Vec<sys::BpxShapeOverlap> = shapes
            .iter()
            .map(|(geometry, pose)| sys::BpxShapeOverlap {
                geometry: self.raw_geometry(geometry).unwrap_or(invalid),
                pose: convert::pose(*pose),
            })
            .collect();
        let raw_filter = filter.raw();
        let mut ends = vec![0u32; queries.len()];
        let mut hits = Vec::new();
        collect_hits(&mut hits, |buffer, capacity| {
            // SAFETY: `self.raw` is live and queries only read it; `queries` and `ends`
            // have the same length; `buffer` has `capacity` elements.
            unsafe {
                sys::bpx_scene_overlap_batch(
                    self.raw.as_ptr(),
                    queries.as_ptr(),
                    queries.len() as u32,
                    &raw_filter,
                    buffer,
                    capacity,
                    ends.as_mut_ptr(),
                )
            }
        });
        // Hits whose entities did not decode were dropped, so count by the raw ends.
        let mut start = 0;
        for (list, &end) in out.iter_mut().zip(&ends) {
            list.clear();
            let end = (end as usize).min(hits.len());
            list.extend(hits[start.min(end)..end].iter().map(|h| h.collider));
            start = end;
        }
    }

    /// Every solid collider (not a triangle mesh, height field) containing `point`,
    /// appended to `out`.
    pub fn point_overlap(&self, point: Vec3, filter: &QueryFilterDesc, out: &mut Vec<QueryHit>) {
        let raw_filter = filter.raw();
        collect_hits(out, |buffer, capacity| {
            // SAFETY: `self.raw` is live and queries only read it; `buffer` has
            // `capacity` elements; the filter outlives the call.
            unsafe {
                sys::bpx_scene_point_overlap(
                    self.raw.as_ptr(),
                    convert::vec3(point),
                    &raw_filter,
                    buffer,
                    capacity,
                )
            }
        });
    }

    /// The point of `collider`'s shape closest to `point`, and their distance (0
    /// inside). `None` without a shape or for a height field.
    pub fn closest_point(&self, collider: Entity, point: Vec3) -> Option<(Vec3, f32)> {
        let shape = self.shapes.get(&collider)?;
        let (mut closest, mut distance) = (sys::BpxVec3::default(), 0.0);
        // SAFETY: `shape.raw` is a live shape of this scene, which queries only read;
        // the out-pointers are valid.
        let status = unsafe {
            sys::bpx_shape_closest_point(
                shape.raw.as_ptr(),
                convert::vec3(point),
                &mut closest,
                &mut distance,
            )
        };
        (status == sys::BPX_OK).then(|| (convert::to_vec3(closest), distance))
    }

    /// The unit direction and depth that move `geometry` at `pose` out of `collider`'s
    /// shape, if they overlap.
    pub fn penetration(
        &self,
        collider: Entity,
        geometry: &Geometry,
        pose: Isometry3d,
    ) -> Option<(Vec3, f32)> {
        let shape = self.shapes.get(&collider)?;
        let raw_geometry = self.raw_geometry(geometry).ok()?;
        let (mut direction, mut depth) = (sys::BpxVec3::default(), 0.0);
        // SAFETY: as in `closest_point`; `raw_geometry` is valid for the call.
        let found = unsafe {
            sys::bpx_shape_penetration(
                shape.raw.as_ptr(),
                &raw_geometry,
                convert::pose(pose),
                &mut direction,
                &mut depth,
            )
        };
        found.then(|| (convert::to_vec3(direction), depth))
    }

    /// Contact changes of the last step, with their points (see
    /// [`ContactEvent::points`]).
    pub fn contact_events(&mut self) -> (&[ContactEvent], &[ContactPoint]) {
        let raw = self.raw.as_ptr();
        // SAFETY: `raw` is live; the bridge writes at most `capacity` elements.
        drain(&mut self.contacts_raw, |out, capacity| unsafe {
            sys::bpx_scene_contact_events(raw, out, capacity)
        });
        // SAFETY: as above.
        drain(&mut self.points_raw, |out, capacity| unsafe {
            sys::bpx_scene_contact_points(raw, out, capacity)
        });
        self.points.clear();
        self.points
            .extend(self.points_raw.iter().map(|p| ContactPoint {
                position: convert::to_vec3(p.position),
                normal: convert::to_vec3(p.normal),
                separation: p.separation,
                impulse: p.impulse,
            }));
        let points = self.points.len();
        self.contacts.clear();
        self.contacts
            .extend(self.contacts_raw.iter().filter_map(|e| {
                let start = (e.point_start as usize).min(points);
                let end = (start + e.point_count as usize).min(points);
                Some(ContactEvent {
                    colliders: [
                        Entity::try_from_bits(e.collider0)?,
                        Entity::try_from_bits(e.collider1)?,
                    ],
                    bodies: [
                        Entity::try_from_bits(e.body0)?,
                        Entity::try_from_bits(e.body1)?,
                    ],
                    started: e.events & sys::BPX_CONTACT_STARTED != 0,
                    ended: e.events & sys::BPX_CONTACT_ENDED != 0,
                    points: start..end,
                })
            }));
        (&self.contacts, &self.points)
    }

    /// Trigger enters and exits of the last step.
    pub fn trigger_events(&mut self) -> &[TriggerEvent] {
        let raw = self.raw.as_ptr();
        // SAFETY: `raw` is live; the bridge writes at most `capacity` elements.
        drain(&mut self.triggers_raw, |out, capacity| unsafe {
            sys::bpx_scene_trigger_events(raw, out, capacity)
        });
        self.triggers.clear();
        self.triggers
            .extend(self.triggers_raw.iter().filter_map(|e| {
                Some(TriggerEvent {
                    colliders: [
                        Entity::try_from_bits(e.trigger)?,
                        Entity::try_from_bits(e.other)?,
                    ],
                    bodies: [
                        Entity::try_from_bits(e.trigger_body)?,
                        Entity::try_from_bits(e.other_body)?,
                    ],
                    entered: e.entered != 0,
                })
            }));
        &self.triggers
    }

    /// Mass of a dynamic or kinematic body.
    #[cfg(test)]
    pub fn mass(&self, entity: Entity) -> Option<f32> {
        let body = self.bodies.get(&entity)?;
        let mut mass = 0.0;
        // SAFETY: `body.raw` is live; `mass` is a valid out-pointer.
        let status = unsafe { sys::bpx_actor_get_mass(body.raw.as_ptr(), &mut mass) };
        BackendError::check(status).ok().map(|()| mass)
    }

    /// The active bodies of the last step, or all nonstatic bodies in Direct GPU mode.
    pub fn active_bodies(&mut self) -> Result<&[ActiveBody], BackendError> {
        loop {
            let capacity = self.active_raw.len() as u32;
            // SAFETY: `self.raw` is live; `active_raw` has `capacity` elements.
            let total = unsafe {
                if self.direct_gpu_active {
                    let mut count = 0;
                    BackendError::check(sys::bpx_scene_read_direct_gpu(
                        self.raw.as_ptr(),
                        self.active_raw.as_mut_ptr(),
                        capacity,
                        &mut count,
                    ))?;
                    count
                } else {
                    sys::bpx_scene_active_actors(
                        self.raw.as_ptr(),
                        self.active_raw.as_mut_ptr(),
                        capacity,
                    )
                }
            };
            if total <= capacity {
                self.active.clear();
                self.active
                    .extend(self.active_raw[..total as usize].iter().filter_map(|a| {
                        Some(ActiveBody {
                            entity: Entity::try_from_bits(a.user_data)?,
                            pose: convert::isometry(a.pose),
                            linear_velocity: convert::to_vec3(a.linear_velocity),
                            angular_velocity: convert::to_vec3(a.angular_velocity),
                        })
                    }));
                return Ok(&self.active);
            }
            self.active_raw
                .resize(total as usize * 2, sys::BpxActiveActor::default());
        }
    }

    // --- Shapes -------------------------------------------------------------------

    /// The body `collider`'s shape is attached to.
    /// Creates the PhysX mesh for `id` from cooked data, replacing any previous one.
    /// Shapes built from the previous mesh keep it until they are rebuilt.
    pub fn create_mesh(&mut self, id: MeshId, cooked: &CookedMesh) -> Result<(), BackendError> {
        let physics = self.physics.raw.as_ptr();
        let mut raw = ptr::null_mut();
        let (status, info) = match cooked {
            CookedMesh::Convex(bytes) | CookedMesh::Triangles(bytes) => {
                let (kind, mesh_kind) = match cooked {
                    CookedMesh::Convex(_) => (sys::BPX_MESH_CONVEX, MeshKind::Convex),
                    _ => (sys::BPX_MESH_TRIANGLES, MeshKind::Triangles),
                };
                // SAFETY: `physics` is live and `raw` is a valid out-pointer. These
                // bytes came from PhysX cooking or a compatible, trusted cache file.
                let status = unsafe {
                    sys::bpx_mesh_create(physics, kind, bytes.as_ptr(), bytes.len(), &mut raw)
                };
                // SAFETY: `raw` is null or the mesh just created.
                let mesh_kind = if mesh_kind == MeshKind::Triangles
                    && unsafe { sys::bpx_mesh_has_sdf(raw.cast_const()) }
                {
                    MeshKind::SdfTriangles
                } else {
                    mesh_kind
                };
                let info = MeshInfo {
                    kind: mesh_kind,
                    scale: Vec3::ONE,
                    offset: Vec3::ZERO,
                };
                (status, info)
            }
            CookedMesh::HeightField {
                rows,
                columns,
                heights,
                materials,
                info,
            } => {
                let cells =
                    u64::from(rows.saturating_sub(1)) * u64::from(columns.saturating_sub(1));
                if heights.len() as u64 != u64::from(*rows) * u64::from(*columns)
                    || !(materials.is_empty() || materials.len() as u64 == cells)
                {
                    return Err(BackendError::InvalidArgument);
                }
                let materials = if materials.is_empty() {
                    ptr::null()
                } else {
                    materials.as_ptr()
                };
                // SAFETY: `physics` is live; `heights` has `rows * columns` samples and
                // `materials` is null or has one entry per cell; `raw` is a valid
                // out-pointer.
                let status = unsafe {
                    sys::bpx_height_field_create(
                        physics,
                        *rows,
                        *columns,
                        heights.as_ptr(),
                        materials,
                        &mut raw,
                    )
                };
                (status, *info)
            }
        };
        BackendError::check(status)?;
        let raw = NonNull::new(raw).ok_or(BackendError::CreationFailed)?;
        // SAFETY: `raw` is a live mesh created above.
        let max_material = unsafe { sys::bpx_mesh_max_material_index(raw.as_ptr()) };
        self.release_mesh(id);
        self.meshes.insert(
            id,
            Mesh {
                raw,
                info,
                max_material,
            },
        );
        Ok(())
    }

    /// The highest material index of the triangles or cells of the mesh of `id`.
    pub fn mesh_max_material(&self, id: MeshId) -> Option<u32> {
        self.meshes.get(&id).map(|m| m.max_material)
    }

    /// Releases this scene's reference to the mesh of `id`.
    pub fn release_mesh(&mut self, id: MeshId) {
        if let Some(mesh) = self.meshes.remove(&id) {
            // SAFETY: our own reference, released once; shapes hold their own.
            unsafe { sys::bpx_mesh_release(mesh.raw.as_ptr()) };
        }
    }

    /// How to place the mesh of `id`, if it was created.
    pub fn mesh_info(&self, id: MeshId) -> Option<MeshInfo> {
        self.meshes.get(&id).map(|m| m.info)
    }

    /// Whether any created mesh is of `kind`.
    pub fn has_mesh_of_kind(&self, kind: MeshKind) -> bool {
        self.meshes.values().any(|m| m.info.kind == kind)
    }

    fn raw_geometry(&self, geometry: &Geometry) -> Result<sys::BpxGeometry, BackendError> {
        let (kind, params, mesh) = match *geometry {
            Geometry::Sphere { radius } => {
                (sys::BPX_GEOMETRY_SPHERE, [radius, 0.0, 0.0], ptr::null())
            }
            Geometry::Box { half_extents: h } => {
                (sys::BPX_GEOMETRY_BOX, [h.x, h.y, h.z], ptr::null())
            }
            Geometry::Capsule {
                radius,
                half_height,
            } => (
                sys::BPX_GEOMETRY_CAPSULE,
                [radius, half_height, 0.0],
                ptr::null(),
            ),
            Geometry::Cylinder { radius, height } => (
                sys::BPX_GEOMETRY_CYLINDER,
                [radius, height, 0.0],
                ptr::null(),
            ),
            Geometry::Cone { radius, height } => {
                (sys::BPX_GEOMETRY_CONE, [radius, height, 0.0], ptr::null())
            }
            Geometry::Plane => (sys::BPX_GEOMETRY_PLANE, [0.0; 3], ptr::null()),
            Geometry::Mesh { mesh, scale } => {
                let mesh = self
                    .meshes
                    .get(&mesh)
                    .ok_or(BackendError::InvalidArgument)?;
                let kind = match mesh.info.kind {
                    MeshKind::Convex => sys::BPX_GEOMETRY_CONVEX,
                    MeshKind::Triangles | MeshKind::SdfTriangles => sys::BPX_GEOMETRY_TRIANGLE_MESH,
                    MeshKind::HeightField => sys::BPX_GEOMETRY_HEIGHT_FIELD,
                };
                (kind, scale.to_array(), mesh.raw.as_ptr().cast_const())
            }
        };
        Ok(sys::BpxGeometry { kind, params, mesh })
    }

    pub(crate) fn pair_rule_identities_changed(&self) -> bool {
        self.pair_exclusions_active && self.pair_identities_dirty
    }

    pub(crate) fn set_pair_rules<'a>(
        &mut self,
        rules: impl Iterator<Item = (Entity, &'a [Entity], ContactModification)>,
    ) -> Result<(), BackendError> {
        let count = |len| u32::try_from(len).map_err(|_| BackendError::InvalidArgument);
        let mut raw_rules = Vec::new();
        let mut exclusions = Vec::new();
        for (collider, excluded, contact) in rules {
            if excluded.is_empty() && contact.is_empty() {
                continue;
            }
            let mut rule = sys::BpxColliderRule {
                collider: collider.to_bits(),
                exclusion_start: count(exclusions.len())?,
                exclusion_count: count(excluded.len())?,
                ..Default::default()
            };
            exclusions.extend(excluded.iter().map(|entity| entity.to_bits()));
            if let Some(friction) = contact.friction {
                rule.flags |= sys::BPX_CONTACT_RULE_FRICTION;
                rule.static_friction = friction.static_friction;
                rule.dynamic_friction = friction.dynamic_friction;
            }
            if let Some(restitution) = contact.restitution {
                rule.flags |= sys::BPX_CONTACT_RULE_RESTITUTION;
                rule.restitution = restitution;
            }
            if let Some(one_way) = contact.one_way {
                rule.flags |= sys::BPX_CONTACT_RULE_ONE_WAY;
                rule.normal = convert::vec3(one_way.normal.as_vec3());
                rule.min_alignment = one_way.min_alignment;
            }
            raw_rules.push(rule);
        }
        let rules_count = count(raw_rules.len())?;
        let exclusions_count = count(exclusions.len())?;
        let mut identities = Vec::new();
        if exclusions_count != 0 {
            identities.extend(
                self.shapes
                    .iter()
                    .map(|(&collider, shape)| sys::BpxShapeIdentity {
                        collider: collider.to_bits(),
                        body: shape.body.to_bits(),
                        filter_id: filter_id(collider),
                    }),
            );
        }
        let identity_count = count(identities.len())?;
        // SAFETY: All slices remain valid for the call; the bridge copies them.
        // Exclusive scene access ensures simulation is not running.
        BackendError::check(unsafe {
            sys::bpx_scene_set_pair_rules(
                self.raw.as_ptr(),
                raw_rules.as_ptr(),
                rules_count,
                exclusions.as_ptr(),
                exclusions_count,
                identities.as_ptr(),
                identity_count,
            )
        })?;
        self.pair_identities_dirty = false;
        self.pair_exclusions_active = exclusions_count != 0;
        Ok(())
    }

    /// Changes the filtering of an attached shape; pairs are filtered again in the
    /// next step.
    pub fn set_filter(
        &mut self,
        collider: Entity,
        filter: &ShapeFilter,
    ) -> Result<(), BackendError> {
        let shape = self
            .shapes
            .get(&collider)
            .ok_or(BackendError::InvalidArgument)?;
        // SAFETY: `shape.raw` is live and `&mut self` guarantees exclusive access.
        BackendError::check(unsafe {
            sys::bpx_shape_set_filter(shape.raw.as_ptr(), filter.raw(self.uses_direct_gpu()))
        })
    }

    pub fn shape_body(&self, collider: Entity) -> Option<Entity> {
        self.shapes.get(&collider).map(|s| s.body)
    }

    /// Attaches a shape for `collider` to `body`. An existing shape of `collider` is
    /// detached first. Mass is not recomputed.
    pub fn attach_shape(
        &mut self,
        collider: Entity,
        body: Entity,
        desc: &ShapeDesc,
    ) -> Result<(), BackendError> {
        self.detach_shape(collider);
        let actor = self
            .bodies
            .get(&body)
            .ok_or(BackendError::InvalidArgument)?
            .raw;
        if !(desc.density.is_finite() && desc.density > 0.0) {
            return Err(BackendError::InvalidArgument);
        }
        let geometry = self.raw_geometry(&desc.geometry)?;
        let volumeless = desc.geometry.is_volumeless(&self.meshes);
        let key = self.acquire_material(&desc.material)?;
        let material = self.materials[&key].raw;
        let mut extra_keys = Vec::with_capacity(desc.extra_materials.len());
        for extra in &desc.extra_materials {
            match self.acquire_material(extra) {
                Ok(extra) => extra_keys.push(extra),
                Err(e) => {
                    for key in extra_keys.into_iter().chain([key]) {
                        self.release_material_use(key);
                    }
                    return Err(e);
                }
            }
        }
        let extra_raw: Vec<*const sys::BpxMaterial> = extra_keys
            .iter()
            .map(|key| self.materials[key].raw.as_ptr().cast_const())
            .collect();

        let flags = match desc.role {
            ShapeRole::Solid => sys::BPX_SHAPE_FLAG_SIMULATION | sys::BPX_SHAPE_FLAG_SCENE_QUERY,
            ShapeRole::Sensor => sys::BPX_SHAPE_FLAG_TRIGGER,
            ShapeRole::QueryOnly => sys::BPX_SHAPE_FLAG_SCENE_QUERY,
            ShapeRole::SimulationOnly => sys::BPX_SHAPE_FLAG_SIMULATION,
        };
        let raw_desc = sys::BpxShapeDesc {
            geometry,
            local_pose: convert::pose(desc.local_pose),
            material: material.as_ptr(),
            flags: flags | sys::BPX_SHAPE_FLAG_VISUALIZATION,
            filter: desc.filter.raw(self.uses_direct_gpu()),
            user_data: collider.to_bits(),
            filter_id: filter_id(collider),
            contact_offset: desc.contact_offset.unwrap_or(f32::NAN),
            rest_offset: desc.rest_offset.unwrap_or(f32::NAN),
            extra_materials: extra_raw.as_ptr(),
            extra_material_count: u32::try_from(extra_raw.len())
                .map_err(|_| BackendError::InvalidArgument)?,
        };
        let mut raw = ptr::null_mut();
        // SAFETY: `actor` and the materials are live objects of this exclusively
        // borrowed scene; `raw_desc`, `extra_raw` and `raw` are valid for the duration
        // of the call.
        let status = unsafe { sys::bpx_actor_attach_shape(actor.as_ptr(), &raw_desc, &mut raw) };
        let raw = match BackendError::check(status)
            .and_then(|()| NonNull::new(raw).ok_or(BackendError::CreationFailed))
        {
            Ok(raw) => raw,
            Err(e) => {
                for key in extra_keys.into_iter().chain([key]) {
                    self.release_material_use(key);
                }
                return Err(e);
            }
        };
        self.shapes.insert(
            collider,
            Shape {
                raw,
                body,
                density: desc.density,
                material: key,
                extra_materials: extra_keys,
                volumeless,
            },
        );
        self.pair_identities_dirty = true;
        self.bodies
            .get_mut(&body)
            .expect("checked above")
            .colliders
            .push(collider);
        Ok(())
    }

    /// Detaches and releases the shape of `collider`. Returns the body it was attached
    /// to. Mass is not recomputed.
    pub fn detach_shape(&mut self, collider: Entity) -> Option<Entity> {
        let shape = self.shapes.remove(&collider)?;
        self.pair_identities_dirty = true;
        let body = self
            .bodies
            .get_mut(&shape.body)
            .expect("a shape is always attached to a live body");
        body.colliders.retain(|&c| c != collider);
        // SAFETY: `shape.raw` is attached to `body.raw`, both live; the shape record
        // was removed above, so the shape is detached exactly once.
        unsafe { sys::bpx_actor_detach_shape(body.raw.as_ptr(), shape.raw.as_ptr()) };
        let body = shape.body;
        self.release_shape_materials(shape);
        Some(body)
    }

    fn acquire_material(&mut self, m: &PhysicsMaterial) -> Result<MaterialKey, BackendError> {
        let key = MaterialKey::of(m);
        if let Some(entry) = self.materials.get_mut(&key) {
            entry.users += 1;
            return Ok(key);
        }
        let desc = sys::BpxMaterialDesc {
            static_friction: m.static_friction,
            dynamic_friction: m.dynamic_friction,
            restitution: m.restitution,
            friction_combine: key.0[3],
            restitution_combine: key.0[4],
        };
        let mut raw = ptr::null_mut();
        // SAFETY: `self.physics.raw` is live; `desc` and `raw` are valid for the call.
        BackendError::check(unsafe {
            sys::bpx_material_create(self.physics.raw.as_ptr(), &desc, &mut raw)
        })?;
        let raw = NonNull::new(raw).ok_or(BackendError::CreationFailed)?;
        self.materials.insert(key, Material { raw, users: 1 });
        Ok(key)
    }

    fn release_shape_materials(&mut self, shape: Shape) {
        for key in shape.extra_materials.into_iter().chain([shape.material]) {
            self.release_material_use(key);
        }
    }

    fn release_material_use(&mut self, key: MaterialKey) {
        let entry = self
            .materials
            .get_mut(&key)
            .expect("every shape holds a counted material use");
        entry.users -= 1;
        if entry.users == 0 {
            let raw = entry.raw;
            self.materials.remove(&key);
            // SAFETY: our own reference, released once; shapes that still use the
            // material (none, since `users` is 0) would keep it alive inside PhysX.
            unsafe { sys::bpx_material_release(raw.as_ptr()) };
        }
    }
}

/// Fills `buffer` from a bridge function with the contract of `bpx_scene_active_actors`:
/// it returns the total count and copies at most `capacity` elements.
fn drain<T: Default + Clone>(buffer: &mut Vec<T>, mut copy: impl FnMut(*mut T, u32) -> u32) {
    loop {
        buffer.resize(buffer.capacity().max(16), T::default());
        let capacity = buffer.len() as u32;
        let total = copy(buffer.as_mut_ptr(), capacity);
        if total <= capacity {
            buffer.truncate(total as usize);
            return;
        }
        buffer.resize(total as usize, T::default());
    }
}

impl Drop for Scene {
    fn drop(&mut self) {
        // Release joints, cloths, soft bodies, particles, articulations and actors (with their
        // shapes), then the remaining materials and meshes, the scene, and finally
        // physics.
        for (_, mut joint) in self.joints.drain() {
            joint.release();
        }
        self.joints_by_body.clear();
        self.release_all_cloths();
        self.release_all_soft_bodies();
        self.release_all_particles();
        self.release_all_articulations();
        self.release_all_controllers();
        let bodies: Vec<Entity> = self.bodies.keys().copied().collect();
        for entity in bodies {
            self.release_body(entity);
        }
        self.release_all_aggregates();
        debug_assert!(self.shapes.is_empty() && self.materials.is_empty());
        for (_, mesh) in self.meshes.drain() {
            // SAFETY: our own reference, released once; no shape is left.
            unsafe { sys::bpx_mesh_release(mesh.raw.as_ptr()) };
        }
        for (_, material) in self.materials.drain() {
            // SAFETY: our own reference, released once.
            unsafe { sys::bpx_material_release(material.raw.as_ptr()) };
        }
        // SAFETY: `self.raw` came from `bpx_scene_create` and is released exactly once,
        // after every actor in it.
        unsafe { sys::bpx_scene_release(self.raw.as_ptr()) };
    }
}

impl fmt::Debug for Scene {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Scene")
            .field("bodies", &self.bodies.len())
            .field("joints", &self.joints.len())
            .field("shapes", &self.shapes.len())
            .field("materials", &self.materials.len())
            .finish_non_exhaustive()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::backend::Tolerances;

    fn scene() -> Scene {
        let physics = Physics::acquire(Tolerances {
            length: 1.0,
            speed: 10.0,
        })
        .unwrap();
        Scene::new(
            physics,
            &SceneDesc {
                gravity: Vec3::new(0.0, -9.81, 0.0),
                worker_threads: 0,
                solver: Solver::Pgs,
                broad_phase: BroadPhase::Pabp,
                gpu_mode: GpuMode::Off,
                gpu_readback: GpuReadback::Standard,
                enhanced_determinism: false,
                scratch_blocks: 0,
                bounce_threshold: None,
                pcm: true,
            },
        )
        .unwrap()
    }

    fn sphere(radius: f32, density: f32) -> ShapeDesc {
        ShapeDesc {
            geometry: Geometry::Sphere { radius },
            local_pose: Isometry3d::IDENTITY,
            material: PhysicsMaterial::default(),
            extra_materials: Vec::new(),
            density,
            role: ShapeRole::Solid,
            filter: ShapeFilter::default(),
            contact_offset: None,
            rest_offset: None,
        }
    }

    const BODY: Entity = Entity::from_raw_u32(1).unwrap();
    const A: Entity = Entity::from_raw_u32(2).unwrap();
    const B: Entity = Entity::from_raw_u32(3).unwrap();

    #[test]
    fn shapes_attach_detach_and_share_materials() {
        let mut scene = scene();
        scene
            .create_body(
                BODY,
                RigidBody::Dynamic,
                Isometry3d::IDENTITY,
                false,
                (Vec3::ZERO, Vec3::ZERO),
            )
            .unwrap();
        assert_eq!(
            scene.create_body(
                BODY,
                RigidBody::Dynamic,
                Isometry3d::IDENTITY,
                false,
                (Vec3::ZERO, Vec3::ZERO)
            ),
            Err(BackendError::InvalidArgument)
        );
        scene.attach_shape(A, BODY, &sphere(1.0, 2.0)).unwrap();
        scene.attach_shape(B, BODY, &sphere(1.0, 1.0)).unwrap();
        assert_eq!(scene.materials.len(), 1);
        scene.update_mass(BODY, &MassOverride::default()).unwrap();
        let unit_sphere = 4.0 / 3.0 * std::f32::consts::PI;
        assert!((scene.mass(BODY).unwrap() - 3.0 * unit_sphere).abs() < 1e-3);

        assert_eq!(scene.detach_shape(A), Some(BODY));
        assert_eq!(scene.detach_shape(A), None);
        scene.update_mass(BODY, &MassOverride::default()).unwrap();
        assert!((scene.mass(BODY).unwrap() - unit_sphere).abs() < 1e-3);

        assert_eq!(scene.release_body(BODY), vec![B]);
        assert!(scene.shapes.is_empty() && scene.materials.is_empty());
    }

    #[test]
    fn static_type_changes_recreate_the_actor() {
        let mut scene = scene();
        let pose = Isometry3d::from_translation(Vec3::new(1.0, 2.0, 3.0));
        scene
            .create_body(
                BODY,
                RigidBody::Dynamic,
                pose,
                false,
                (Vec3::ZERO, Vec3::ZERO),
            )
            .unwrap();
        scene.attach_shape(A, BODY, &sphere(1.0, 1.0)).unwrap();

        assert_eq!(scene.set_body_kind(BODY, RigidBody::Kinematic), Ok(vec![]));
        assert_eq!(scene.set_body_kind(BODY, RigidBody::Static), Ok(vec![A]));
        assert_eq!(scene.body_kind(BODY), Some(RigidBody::Static));
        assert_eq!(scene.shape_body(A), None);
        assert_eq!(scene.rigid_actor_count(), 1);
    }

    #[test]
    fn invalid_shapes_leave_no_trace() {
        let mut scene = scene();
        scene
            .create_body(
                BODY,
                RigidBody::Dynamic,
                Isometry3d::IDENTITY,
                false,
                (Vec3::ZERO, Vec3::ZERO),
            )
            .unwrap();
        let plane = ShapeDesc {
            geometry: Geometry::Plane,
            ..sphere(1.0, 1.0)
        };
        assert!(scene.attach_shape(A, BODY, &plane).is_err());
        assert!(scene.attach_shape(A, BODY, &sphere(-1.0, 1.0)).is_err());
        assert!(scene.attach_shape(A, BODY, &sphere(1.0, 0.0)).is_err());
        assert!(scene.attach_shape(A, B, &sphere(1.0, 1.0)).is_err());
        assert!(scene.shapes.is_empty() && scene.materials.is_empty());
        assert!(scene.colliders_of(BODY).is_empty());
    }
}
