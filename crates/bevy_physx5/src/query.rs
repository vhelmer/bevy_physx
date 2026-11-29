//! Spatial queries: ray casts, shape casts and overlap tests.

use bevy::ecs::system::SystemParam;
use bevy::math::Isometry3d;
use bevy::prelude::*;

use crate::backend::{self, QueryFilterDesc};
use crate::collider::{GeometryError, geometry};
use crate::{Collider, LayerMask, PhysicsBackend};

/// Queries against the physics scene.
///
/// Queries see the scene as of the last physics step: a collider spawned or moved
/// since then is found only after the next step. [`Sensor`](crate::Sensor)s are never
/// hit. Queries only read, so systems using them run in parallel.
///
/// With [Direct GPU readback](crate::GpuReadback::Direct), only static colliders
/// participate in spatial queries.
///
/// Invalid arguments, such as a non-finite origin or a negative distance, find
/// nothing.
///
/// ```
/// # use bevy::prelude::*;
/// # use bevy_physx5::prelude::*;
/// #[derive(Component)]
/// struct Player;
///
/// fn ground_below(query: SpatialQuery, players: Query<(Entity, &Transform), With<Player>>) {
///     for (player, transform) in &players {
///         // Skip the player's own colliders.
///         let filter = QueryFilter::default().excluding([player]);
///         if let Some(hit) = query.cast_ray(transform.translation, Dir3::NEG_Y, 100.0, &filter) {
///             info!("ground {} m below, normal {}", hit.distance, hit.normal);
///         }
///     }
/// }
/// # bevy::ecs::system::assert_is_system(ground_below);
/// ```
#[derive(SystemParam, Debug)]
pub struct SpatialQuery<'w> {
    backend: Res<'w, PhysicsBackend>,
}

impl SpatialQuery<'_> {
    /// The closest collider hit by a ray. A ray starting inside a collider hits it at
    /// distance 0.
    pub fn cast_ray(
        &self,
        origin: Vec3,
        direction: Dir3,
        max_distance: f32,
        filter: &QueryFilter,
    ) -> Option<RayHit> {
        let mut out = Vec::with_capacity(1);
        self.backend.scene.raycast(
            &[ray(origin, direction, max_distance)],
            &filter.desc(),
            &mut out,
        );
        out.pop().flatten().map(RayHit::from)
    }

    /// Every collider hit by a ray, sorted by distance. Replaces the contents of `out`.
    pub fn ray_hits(
        &self,
        origin: Vec3,
        direction: Dir3,
        max_distance: f32,
        filter: &QueryFilter,
        out: &mut Vec<RayHit>,
    ) {
        let mut hits = Vec::new();
        self.backend.scene.raycast_all(
            &ray(origin, direction, max_distance),
            &filter.desc(),
            &mut hits,
        );
        out.clear();
        out.extend(hits.into_iter().map(RayHit::from));
        out.sort_by(|a, b| a.distance.total_cmp(&b.distance));
    }

    /// The closest hit of each ray, in one call into PhysX. Replaces the contents of
    /// `out` with one entry per ray.
    pub fn cast_rays(&self, rays: &[RayCast], filter: &QueryFilter, out: &mut Vec<Option<RayHit>>) {
        let rays: Vec<_> = rays
            .iter()
            .map(|r| ray(r.origin, r.direction, r.max_distance))
            .collect();
        let mut hits = Vec::with_capacity(rays.len());
        self.backend.scene.raycast(&rays, &filter.desc(), &mut hits);
        out.clear();
        out.extend(hits.into_iter().map(|h| h.map(RayHit::from)));
    }

    /// The first collider hit by `shape` at `pose` moving along `direction`.
    ///
    /// The shape is used at unit scale. Half-spaces cannot be cast and find nothing.
    pub fn cast_shape(
        &self,
        shape: &Collider,
        pose: Isometry3d,
        direction: Dir3,
        max_distance: f32,
        filter: &QueryFilter,
    ) -> Option<ShapeHit> {
        let (geometry, pose) = query_shape(shape, pose, &self.backend.scene)?;
        self.backend
            .scene
            .sweep(
                &geometry,
                pose,
                direction.into(),
                max_distance,
                &filter.desc(),
            )
            .map(|hit| ShapeHit {
                collider: hit.collider,
                body: hit.body,
                distance: hit.distance,
                point: hit.position,
                normal: hit.normal,
                initial_overlap: hit.initial_overlap,
            })
    }

    /// The colliders that overlap `shape` at `pose`, in no particular order. Replaces
    /// the contents of `out`.
    ///
    /// The shape is used at unit scale. Half-spaces cannot be used and find nothing.
    pub fn overlap(
        &self,
        shape: &Collider,
        pose: Isometry3d,
        filter: &QueryFilter,
        out: &mut Vec<Entity>,
    ) {
        out.clear();
        let Some((geometry, pose)) = query_shape(shape, pose, &self.backend.scene) else {
            return;
        };
        let mut hits = Vec::new();
        self.backend
            .scene
            .overlap(&geometry, pose, &filter.desc(), &mut hits);
        out.extend(hits.iter().map(|h| h.collider));
    }
}

fn ray(origin: Vec3, direction: Dir3, max_distance: f32) -> backend::Ray {
    backend::Ray {
        origin,
        direction: direction.into(),
        max_distance,
    }
}

/// The PhysX geometry and pose of a query shape.
fn query_shape(
    shape: &Collider,
    pose: Isometry3d,
    scene: &backend::Scene,
) -> Option<(backend::Geometry, Isometry3d)> {
    if matches!(shape, Collider::HalfSpace(_)) {
        warn_once!("half-spaces cannot be used as query shapes");
        return None;
    }
    match geometry(shape, Vec3::ONE, |id| scene.mesh_info(id)) {
        Ok(shape) if shape.volumeless => {
            warn_once!("only convex meshes can be used as query shapes");
            None
        }
        Ok(shape) => Some((shape.geometry, pose * shape.pose)),
        // Not cooked yet.
        Err(GeometryError::Pending(_)) => None,
        Err(GeometryError::Invalid(e)) => {
            warn_once!("invalid query shape: {e}");
            None
        }
    }
}

/// Which colliders a query may hit. The default hits every non-sensor collider.
#[derive(Reflect, Debug, Clone, PartialEq)]
#[reflect(Default, Debug, PartialEq)]
pub struct QueryFilter {
    /// Hits colliders whose [`CollisionLayers`](crate::CollisionLayers) memberships
    /// intersect the mask.
    pub mask: LayerMask,
    /// Hit static colliders.
    pub static_bodies: bool,
    /// Hit colliders of dynamic and kinematic bodies.
    pub dynamic_bodies: bool,
    /// Entity bits, sorted and deduplicated.
    excluded: Vec<u64>,
}

impl Default for QueryFilter {
    fn default() -> Self {
        Self {
            mask: LayerMask::ALL,
            static_bodies: true,
            dynamic_bodies: true,
            excluded: Vec::new(),
        }
    }
}

impl QueryFilter {
    /// Only hits colliders whose memberships intersect this mask.
    pub fn with_mask(mut self, mask: impl Into<LayerMask>) -> Self {
        self.mask = mask.into();
        self
    }

    /// Skips these colliders, and every collider of these bodies.
    pub fn excluding(mut self, entities: impl IntoIterator<Item = Entity>) -> Self {
        self.excluded
            .extend(entities.into_iter().map(Entity::to_bits));
        self.excluded.sort_unstable();
        self.excluded.dedup();
        self
    }

    /// Hits only static colliders.
    pub fn only_static(mut self) -> Self {
        (self.static_bodies, self.dynamic_bodies) = (true, false);
        self
    }

    /// Hits only colliders of dynamic and kinematic bodies.
    pub fn only_dynamic(mut self) -> Self {
        (self.static_bodies, self.dynamic_bodies) = (false, true);
        self
    }

    /// The excluded colliders and bodies.
    pub fn excluded(&self) -> impl Iterator<Item = Entity> + '_ {
        self.excluded
            .iter()
            .filter_map(|&b| Entity::try_from_bits(b))
    }

    fn desc(&self) -> QueryFilterDesc<'_> {
        QueryFilterDesc {
            mask: self.mask.0,
            static_bodies: self.static_bodies,
            dynamic_bodies: self.dynamic_bodies,
            exclude: &self.excluded,
        }
    }
}

/// A ray for [`SpatialQuery::cast_rays`].
#[derive(Reflect, Debug, Clone, Copy, PartialEq)]
#[reflect(Debug, PartialEq)]
pub struct RayCast {
    /// Ray origin in world space.
    pub origin: Vec3,
    /// Unit direction in world space.
    pub direction: Dir3,
    /// Maximum distance from the origin in world units.
    pub max_distance: f32,
}

/// Where a ray hit a collider.
#[derive(Reflect, Debug, Clone, Copy, PartialEq)]
#[reflect(Debug, PartialEq)]
pub struct RayHit {
    /// The collider entity struck by the ray.
    pub collider: Entity,
    /// The body of the collider; the collider itself if it has no
    /// [`RigidBody`](crate::RigidBody).
    pub body: Entity,
    /// Distance from the ray's origin.
    pub distance: f32,
    /// In world space.
    pub point: Vec3,
    /// The surface normal at `point`.
    pub normal: Vec3,
}

impl From<backend::QueryHit> for RayHit {
    fn from(hit: backend::QueryHit) -> Self {
        Self {
            collider: hit.collider,
            body: hit.body,
            distance: hit.distance,
            point: hit.position,
            normal: hit.normal,
        }
    }
}

/// Where a cast shape first touched a collider.
#[derive(Reflect, Debug, Clone, Copy, PartialEq)]
#[reflect(Debug, PartialEq)]
pub struct ShapeHit {
    /// The collider entity struck by the sweep.
    pub collider: Entity,
    /// The body of the hit collider, or the collider itself for an implicit static body.
    pub body: Entity,
    /// How far the shape moved before touching.
    pub distance: f32,
    /// The point of contact, in world space.
    pub point: Vec3,
    /// The collider's surface normal at `point`.
    pub normal: Vec3,
    /// The shape already overlapped the collider at its start; `distance` is 0 and
    /// `point` and `normal` are not meaningful.
    pub initial_overlap: bool,
}
