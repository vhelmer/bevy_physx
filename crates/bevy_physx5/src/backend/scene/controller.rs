use std::ptr::{self, NonNull};

use bevy::prelude::*;
use bevy_physx5_sys as sys;

use super::{BackendError, Scene, convert};
use crate::{
    CharacterController, CharacterControllerOutput, CharacterHit, CharacterShape, CollisionLayers,
};

pub(super) struct NativeController {
    raw: NonNull<sys::BpxController>,
    settings: CharacterController,
    layers: CollisionLayers,
    center: Vec3,
    hits: Vec<sys::BpxControllerHit>,
}

/// Whether the settings that PhysX fixes at creation are the same.
fn same_native(a: &CharacterController, b: &CharacterController) -> bool {
    a.shape == b.shape
        && a.up == b.up
        && a.step_offset == b.step_offset
        && a.contact_offset == b.contact_offset
        && a.max_slope_angle == b.max_slope_angle
}

fn hit(raw: &sys::BpxControllerHit) -> Option<CharacterHit> {
    Some(CharacterHit {
        collider: Entity::try_from_bits(raw.collider)?,
        body: Entity::try_from_bits(raw.body)?,
        point: convert::to_vec3(raw.point),
        normal: convert::to_vec3(raw.normal),
        direction: convert::to_vec3(raw.direction),
        face_index: (raw.face_index != sys::BPX_NO_FACE).then_some(raw.face_index),
        character: raw.flags & sys::BPX_CONTROLLER_HIT_CONTROLLER != 0,
    })
}

impl Scene {
    /// Returns true when the controller was created or replaced.
    pub(crate) fn reconcile_controller(
        &mut self,
        entity: Entity,
        settings: CharacterController,
        layers: CollisionLayers,
        center: impl FnOnce() -> Vec3,
    ) -> Result<bool, BackendError> {
        if !(settings.min_move_distance >= 0.0 && settings.min_move_distance.is_finite())
            || !(settings.push_force >= 0.0 && settings.push_force.is_finite())
        {
            self.release_controller(entity);
            return Err(BackendError::InvalidArgument);
        }
        if let Some(controller) = self.controllers.get_mut(&entity)
            && same_native(&controller.settings, &settings)
        {
            controller.settings = settings;
            if controller.layers != layers {
                // SAFETY: this scene exclusively owns the live controller.
                unsafe {
                    sys::bpx_controller_set_layers(
                        controller.raw.as_ptr(),
                        layers.memberships.0,
                        layers.filters.0,
                    );
                }
                controller.layers = layers;
            }
            return Ok(false);
        }

        self.release_controller(entity);
        if !(0.0..=std::f32::consts::FRAC_PI_2).contains(&settings.max_slope_angle) {
            return Err(BackendError::InvalidArgument);
        }
        let (shape, size) = match settings.shape {
            CharacterShape::Capsule {
                radius,
                cylinder_height,
            } => (sys::BPX_CONTROLLER_CAPSULE, [radius, cylinder_height, 0.0]),
            CharacterShape::Cuboid { half_extents } => {
                (sys::BPX_CONTROLLER_BOX, half_extents.to_array())
            }
        };
        let center = center();
        let desc = sys::BpxControllerDesc {
            center: convert::vec3(center),
            up: convert::vec3(*settings.up),
            shape,
            size,
            step_offset: settings.step_offset,
            contact_offset: settings.contact_offset,
            slope_cosine: settings.max_slope_angle.cos().max(0.0),
            memberships: layers.memberships.0,
            filters: layers.filters.0,
            user_data: entity.to_bits(),
        };
        let mut raw = ptr::null_mut();
        // SAFETY: this scene is live and exclusively borrowed. The input and output
        // locations are valid for the duration of the call.
        BackendError::check(unsafe {
            sys::bpx_controller_create(self.raw.as_ptr(), &desc, &mut raw)
        })?;
        let raw = NonNull::new(raw).ok_or(BackendError::CreationFailed)?;
        self.controllers.insert(
            entity,
            NativeController {
                raw,
                settings,
                layers,
                center,
                hits: Vec::new(),
            },
        );
        Ok(true)
    }

    pub(crate) fn position_controller(
        &mut self,
        entity: Entity,
        center: Vec3,
    ) -> Result<bool, BackendError> {
        let Some(controller) = self.controllers.get_mut(&entity) else {
            return Ok(false);
        };
        if controller.center != center {
            // SAFETY: this scene exclusively owns the live controller.
            BackendError::check(unsafe {
                sys::bpx_controller_set_center(controller.raw.as_ptr(), convert::vec3(center))
            })?;
            controller.center = center;
        }
        Ok(true)
    }

    pub(crate) fn move_controller(
        &mut self,
        entity: Entity,
        displacement: Vec3,
        dt: f32,
    ) -> Result<(Vec3, CharacterControllerOutput), BackendError> {
        let controller = self
            .controllers
            .get_mut(&entity)
            .ok_or(BackendError::InvalidArgument)?;
        let mut moved = sys::BpxControllerMove::default();
        // SAFETY: this scene exclusively owns the live controller. `moved` is a valid out-pointer.
        BackendError::check(unsafe {
            sys::bpx_controller_move(
                controller.raw.as_ptr(),
                convert::vec3(displacement),
                controller.settings.min_move_distance,
                dt,
                &mut moved,
            )
        })?;
        let hits = &mut controller.hits;
        hits.clear();
        hits.resize(moved.hit_count as usize, sys::BpxControllerHit::default());
        // SAFETY: the controller is live; `hits` holds `hit_count` elements.
        unsafe {
            sys::bpx_controller_hits(controller.raw.as_ptr(), hits.as_mut_ptr(), moved.hit_count);
        }
        let center = convert::to_vec3(moved.center);
        let result = CharacterControllerOutput {
            displacement: center - controller.center,
            hit_side: moved.collisions & sys::BPX_CONTROLLER_HIT_SIDE != 0,
            hit_above: moved.collisions & sys::BPX_CONTROLLER_HIT_ABOVE != 0,
            hit_below: moved.collisions & sys::BPX_CONTROLLER_HIT_BELOW != 0,
            hits: hits.iter().filter_map(hit).collect(),
            ground: hits.get(moved.ground as usize).and_then(hit),
        };
        controller.center = center;
        Ok((center, result))
    }

    pub(crate) fn release_controller(&mut self, entity: Entity) {
        if let Some(controller) = self.controllers.remove(&entity) {
            // SAFETY: the removed handle belongs to this scene and is released exactly once.
            unsafe { sys::bpx_controller_release(controller.raw.as_ptr()) };
        }
    }

    pub(super) fn release_all_controllers(&mut self) {
        for (_, controller) in self.controllers.drain() {
            // SAFETY: each live controller is owned by this scene and released before it.
            unsafe { sys::bpx_controller_release(controller.raw.as_ptr()) };
        }
    }
}
