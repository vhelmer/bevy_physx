//! Spatial queries: ray casts, shape casts and overlap tests.

use bevy::ecs::system::SystemParam;
use bevy::math::Isometry3d;
use bevy::prelude::*;

use crate::backend::{self, QueryFilterDesc, ShapeCastDesc};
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

    /// The closest collider hit by a ray for which `predicate` returns true. Use it
    /// for conditions that layers and exclusions cannot express; the predicate runs in
    /// Rust after PhysX found all hits along the ray, never inside PhysX.
    pub fn cast_ray_predicate(
        &self,
        origin: Vec3,
        direction: Dir3,
        max_distance: f32,
        filter: &QueryFilter,
        mut predicate: impl FnMut(&RayHit) -> bool,
    ) -> Option<RayHit> {
        let mut hits = Vec::new();
        self.ray_hits(origin, direction, max_distance, filter, &mut hits);
        hits.into_iter().find(|hit| predicate(hit))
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
            .map(ShapeHit::from)
    }

    /// The first hit of each shape cast, in one call into PhysX. Replaces the contents
    /// of `out` with one entry per cast; invalid casts have no hit.
    pub fn cast_shapes(
        &self,
        casts: &[ShapeCast],
        filter: &QueryFilter,
        out: &mut Vec<Option<ShapeHit>>,
    ) {
        let scene = &self.backend.scene;
        let descs: Vec<_> = casts
            .iter()
            .map(|c| {
                // An invalid shape becomes a half-space, which the bridge never hits.
                let (geometry, pose) = query_shape(&c.shape, c.pose, scene)
                    .unwrap_or((backend::Geometry::Plane, c.pose));
                ShapeCastDesc {
                    geometry,
                    pose,
                    direction: c.direction.into(),
                    max_distance: c.max_distance,
                }
            })
            .collect();
        let mut hits = Vec::with_capacity(descs.len());
        scene.sweep_batch(&descs, &filter.desc(), &mut hits);
        out.clear();
        out.extend(hits.into_iter().map(|h| h.map(ShapeHit::from)));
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

    /// The overlaps of many shapes, in one call into PhysX: `out[i]` lists the
    /// colliders that `shapes[i]` overlaps. Reuses the vectors already in `out`.
    pub fn overlaps(
        &self,
        shapes: &[ShapeOverlap],
        filter: &QueryFilter,
        out: &mut Vec<Vec<Entity>>,
    ) {
        let scene = &self.backend.scene;
        let queries: Vec<_> = shapes
            .iter()
            .map(|o| {
                query_shape(&o.shape, o.pose, scene).unwrap_or((backend::Geometry::Plane, o.pose))
            })
            .collect();
        out.resize_with(shapes.len(), Vec::new);
        scene.overlap_batch(&queries, &filter.desc(), out);
    }

    /// The colliders that contain `point`, in no particular order. Replaces the
    /// contents of `out`. Triangle meshes and height fields have no inside and are
    /// never found; a half-space contains the points on its solid side.
    pub fn colliders_containing_point(
        &self,
        point: Vec3,
        filter: &QueryFilter,
        out: &mut Vec<Entity>,
    ) {
        let mut hits = Vec::new();
        self.backend
            .scene
            .point_overlap(point, &filter.desc(), &mut hits);
        out.clear();
        out.extend(hits.iter().map(|h| h.collider));
    }

    /// The point on `collider` closest to `point`, in world space. A point inside the
    /// collider is its own closest point. For a triangle mesh, the closest point on its
    /// surface. `None` if `collider` has no shape or is a height field.
    ///
    /// Unlike the scene queries, this also works for sensors and disabled bodies.
    pub fn closest_point(&self, collider: Entity, point: Vec3) -> Option<ClosestPoint> {
        self.backend
            .scene
            .closest_point(collider, point)
            .map(|(point, distance)| ClosestPoint { point, distance })
    }

    /// How far and in which direction `shape` at `pose` must move to stop overlapping
    /// `collider`, or `None` if they do not overlap. The shape is used at unit scale.
    pub fn penetration(
        &self,
        shape: &Collider,
        pose: Isometry3d,
        collider: Entity,
    ) -> Option<Penetration> {
        let scene = &self.backend.scene;
        let (geometry, pose) = query_shape(shape, pose, scene)?;
        let (direction, depth) = scene.penetration(collider, &geometry, pose)?;
        Some(Penetration {
            direction: Dir3::new(direction).ok()?,
            depth,
        })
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
        Ok(shape) if shape.triangles => {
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
    /// Ray and shape casts return the first hit PhysX finds instead of the closest,
    /// which is cheaper; use it for line-of-sight tests. Lists of hits and overlaps
    /// ignore it.
    pub any_hit: bool,
    /// Entity bits, sorted and deduplicated.
    excluded: Vec<u64>,
}

impl Default for QueryFilter {
    fn default() -> Self {
        Self {
            mask: LayerMask::ALL,
            static_bodies: true,
            dynamic_bodies: true,
            any_hit: false,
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

    /// Returns any hit instead of the closest; see [`QueryFilter::any_hit`].
    pub fn any_hit(mut self) -> Self {
        self.any_hit = true;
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
            any_hit: self.any_hit,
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
#[non_exhaustive]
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
    /// The triangle hit, for triangle meshes and height fields: an index into the
    /// triangles of the [`ColliderMesh`](crate::ColliderMesh).
    pub face_index: Option<u32>,
    /// Where on that triangle: `point` is `(1 - u - v) * a + u * b + v * c` for its
    /// corners `a`, `b` and `c`, with `(u, v)` stored here.
    pub barycentric: Option<Vec2>,
    /// That triangle's material index: its slot in
    /// [`ColliderMaterials`](crate::ColliderMaterials), 0 if the mesh has none.
    pub material_index: Option<u16>,
}

impl From<backend::QueryHit> for RayHit {
    fn from(hit: backend::QueryHit) -> Self {
        Self {
            collider: hit.collider,
            body: hit.body,
            distance: hit.distance,
            point: hit.position,
            normal: hit.normal,
            face_index: hit.face_index,
            barycentric: hit.barycentric,
            material_index: hit.material_index,
        }
    }
}

/// Where a cast shape first touched a collider.
#[derive(Reflect, Debug, Clone, Copy, PartialEq)]
#[reflect(Debug, PartialEq)]
#[non_exhaustive]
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
    /// The triangle touched, for triangle meshes and height fields.
    pub face_index: Option<u32>,
    /// That triangle's material index: its slot in
    /// [`ColliderMaterials`](crate::ColliderMaterials), 0 if the mesh has none.
    pub material_index: Option<u16>,
}

impl From<backend::QueryHit> for ShapeHit {
    fn from(hit: backend::QueryHit) -> Self {
        Self {
            collider: hit.collider,
            body: hit.body,
            distance: hit.distance,
            point: hit.position,
            normal: hit.normal,
            initial_overlap: hit.initial_overlap,
            face_index: hit.face_index,
            material_index: hit.material_index,
        }
    }
}

/// A shape cast for [`SpatialQuery::cast_shapes`].
#[derive(Reflect, Debug, Clone, PartialEq)]
#[reflect(Debug, PartialEq)]
pub struct ShapeCast {
    /// The shape, used at unit scale.
    pub shape: Collider,
    /// Where the shape starts, in world space.
    pub pose: Isometry3d,
    /// Unit direction in world space.
    pub direction: Dir3,
    /// Maximum distance in world units.
    pub max_distance: f32,
}

/// A shape for [`SpatialQuery::overlaps`].
#[derive(Reflect, Debug, Clone, PartialEq)]
#[reflect(Debug, PartialEq)]
pub struct ShapeOverlap {
    /// The shape, used at unit scale.
    pub shape: Collider,
    /// Where the shape is, in world space.
    pub pose: Isometry3d,
}

/// The result of [`SpatialQuery::closest_point`].
#[derive(Reflect, Debug, Clone, Copy, PartialEq)]
#[reflect(Debug, PartialEq)]
#[non_exhaustive]
pub struct ClosestPoint {
    /// The closest point on the collider, in world space.
    pub point: Vec3,
    /// Its distance from the queried point; 0 if that point is inside.
    pub distance: f32,
}

impl ClosestPoint {
    /// Whether the queried point is inside the collider (or on its surface).
    pub fn is_inside(&self) -> bool {
        self.distance == 0.0
    }
}

/// The result of [`SpatialQuery::penetration`]: moving the shape by
/// `direction * depth` separates it from the collider.
#[derive(Reflect, Debug, Clone, Copy, PartialEq)]
#[reflect(Debug, PartialEq)]
#[non_exhaustive]
pub struct Penetration {
    /// Unit direction in world space.
    pub direction: Dir3,
    /// Penetration depth, `>= 0`.
    pub depth: f32,
}
