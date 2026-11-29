use std::ptr::{self, NonNull};

use bevy::prelude::*;
use bevy_physx5_sys as sys;

use super::{BackendError, Scene, convert};
use crate::{CharacterController, CharacterControllerOutput, CollisionLayers};

pub(super) struct NativeController {
    raw: NonNull<sys::BpxController>,
    settings: CharacterController,
    layers: CollisionLayers,
    center: Vec3,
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
        if let Some(controller) = self.controllers.get_mut(&entity)
            && controller.settings == settings
        {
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
        let center = center();
        let desc = sys::BpxControllerDesc {
            center: convert::vec3(center),
            radius: settings.radius,
            cylinder_height: settings.cylinder_height,
            step_offset: settings.step_offset,
            contact_offset: settings.contact_offset,
            slope_cosine: settings.max_slope_angle.cos().max(0.0),
            memberships: layers.memberships.0,
            filters: layers.filters.0,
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
                dt,
                &mut moved,
            )
        })?;
        let center = convert::to_vec3(moved.center);
        let result = CharacterControllerOutput {
            displacement: center - controller.center,
            hit_side: moved.collisions & sys::BPX_CONTROLLER_HIT_SIDE != 0,
            hit_above: moved.collisions & sys::BPX_CONTROLLER_HIT_ABOVE != 0,
            hit_below: moved.collisions & sys::BPX_CONTROLLER_HIT_BELOW != 0,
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
