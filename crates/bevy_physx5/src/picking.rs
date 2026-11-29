//! A `bevy_picking` backend that ray casts against colliders.

use bevy::camera::Camera;
use bevy::picking::Pickable;
use bevy::picking::PickingSystems;
use bevy::picking::backend::ray::RayMap;
use bevy::picking::backend::{HitData, PointerHits};
use bevy::prelude::*;

use crate::{QueryFilter, RayHit, SpatialQuery};

/// Makes colliders pickable with [`bevy_picking`](bevy::picking): pointer events such as
/// `PointerClick` and `PointerOver` reach the collider entity, and bubble up to its
/// ancestors, such as the rigid body.
///
/// Every pointer casts a ray from every camera through the physics scene as of the
/// last step. Sensors are never picked. [`Pickable`] on a collider is respected: a
/// collider that is not hoverable is skipped, and one that does not block lower
/// entities lets the next hit through. Add `PickingPlugin` (part of `DefaultPlugins`)
/// as well.
#[derive(Debug, Default, Clone, Copy)]
pub struct PhysicsPickingPlugin;

impl Plugin for PhysicsPickingPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<PhysicsPickingSettings>()
            .register_type::<PhysicsPickingSettings>()
            .register_type::<PhysicsPickingCamera>()
            .add_systems(PreUpdate, update_hits.in_set(PickingSystems::Backend));
    }
}

/// Settings of [`PhysicsPickingPlugin`].
#[derive(Resource, Reflect, Debug, Clone, PartialEq)]
#[reflect(Resource, Default, Debug, PartialEq)]
pub struct PhysicsPickingSettings {
    /// Only cameras with [`PhysicsPickingCamera`] cast rays, and only colliders with
    /// [`Pickable`] are hit.
    pub require_markers: bool,
    /// Which colliders rays may hit.
    pub filter: QueryFilter,
    /// How far rays reach, in world units.
    pub max_distance: f32,
}

impl Default for PhysicsPickingSettings {
    fn default() -> Self {
        Self {
            require_markers: false,
            filter: QueryFilter::default(),
            max_distance: 1e6,
        }
    }
}

/// Marks a camera whose pointers pick colliders when
/// [`PhysicsPickingSettings::require_markers`] is set.
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Eq)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct PhysicsPickingCamera;

fn update_hits(
    settings: Res<PhysicsPickingSettings>,
    rays: Res<RayMap>,
    cameras: Query<(&Camera, Has<PhysicsPickingCamera>)>,
    pickables: Query<&Pickable>,
    query: SpatialQuery,
    mut hits_writer: MessageWriter<PointerHits>,
    mut hits: Local<Vec<RayHit>>,
) {
    for (&ray_id, ray) in rays.iter() {
        let Ok((camera, marked)) = cameras.get(ray_id.camera) else {
            continue;
        };
        if settings.require_markers && !marked {
            continue;
        }
        query.ray_hits(
            ray.origin,
            ray.direction,
            settings.max_distance,
            &settings.filter,
            &mut hits,
        );
        let mut picks = Vec::new();
        for hit in hits.iter() {
            let pickable = pickables.get(hit.collider).ok();
            if settings.require_markers && pickable.is_none() {
                continue;
            }
            if pickable.is_some_and(|p| !p.is_hoverable) {
                continue;
            }
            picks.push((
                hit.collider,
                HitData::new(
                    ray_id.camera,
                    hit.distance,
                    Some(hit.point),
                    Some(hit.normal),
                ),
            ));
            // `Pickable` blocks lower entities by default.
            if pickable.is_none_or(|p| p.should_block_lower) {
                break;
            }
        }
        if !picks.is_empty() {
            hits_writer.write(PointerHits::new(ray_id.pointer, picks, camera.order as f32));
        }
    }
}
