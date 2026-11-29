use bevy::prelude::*;
use bevy_physx5_sys as sys;

use super::{BackendError, Scene, convert};
use crate::{RigidBody, Vehicle, VehicleControls, VehicleState, VehicleWheelState};

#[derive(Default)]
pub(super) struct VehicleRecord {
    settings: Option<Vehicle>,
    state: sys::BpxVehicleState,
}

impl Scene {
    pub(crate) fn step_vehicle(
        &mut self,
        entity: Entity,
        settings: Vehicle,
        controls: VehicleControls,
        gravity: Vec3,
        dt: f32,
    ) -> Result<VehicleState, BackendError> {
        if self.uses_direct_gpu() {
            return Err(BackendError::DirectGpuUnsupported);
        }
        let body = self
            .bodies
            .get(&entity)
            .filter(|body| body.kind == RigidBody::Dynamic && !body.implicit)
            .filter(|body| body.articulation.is_none())
            .ok_or(BackendError::InvalidArgument)?;
        let raw = body.raw;
        let input = sys::BpxVehicleInput {
            throttle: clamp(controls.throttle, -1.0),
            brakes: clamp(controls.brakes, 0.0),
            steering: clamp(controls.steering, -1.0),
            gravity: convert::vec3(gravity),
        };
        let desc = sys::BpxVehicleDesc {
            wheels: settings.wheels.map(|wheel| sys::BpxVehicleWheelDesc {
                mount: convert::vec3(wheel.mount),
                radius: wheel.radius,
                width: wheel.width,
                mass: wheel.mass,
                flags: u32::from(wheel.driven) * sys::BPX_VEHICLE_WHEEL_DRIVEN
                    + u32::from(wheel.steered) * sys::BPX_VEHICLE_WHEEL_STEERED,
            }),
            suspension_travel: settings.suspension_travel,
            spring_stiffness: settings.spring_stiffness,
            damping: settings.damping,
            tire_friction: settings.tire_friction,
            drive_torque: settings.drive_torque,
            brake_torque: settings.brake_torque,
            steering_angle: settings.steering_angle,
            road_layers: settings.road_layers.0,
        };
        let record = self.vehicles.entry(entity).or_default();
        if record.settings != Some(settings) {
            record.settings = Some(settings);
            record.state = sys::BpxVehicleState::default();
        }
        // SAFETY: this scene has exclusive access to the live actor. The bridge
        // borrows the inputs and wheel state only for this call.
        BackendError::check(unsafe {
            sys::bpx_actor_step_vehicle(raw.as_ptr(), &desc, &input, dt, &mut record.state)
        })?;
        Ok(VehicleState {
            wheels: record.state.wheels.map(|wheel| VehicleWheelState {
                local_pose: convert::isometry(wheel.local_pose),
                angular_speed: wheel.rotation_speed,
                suspension_compression: wheel.suspension_compression,
                grounded: wheel.grounded != 0,
            }),
        })
    }

    pub(crate) fn reset_vehicle(&mut self, entity: Entity) {
        self.vehicles.remove(&entity);
    }
}

fn clamp(value: f32, min: f32) -> f32 {
    if value.is_finite() {
        value.clamp(min, 1.0)
    } else {
        value
    }
}
