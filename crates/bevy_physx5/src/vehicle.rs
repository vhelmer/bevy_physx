//! Four-wheel direct-drive vehicles backed by PhysX Vehicle2.

use bevy::ecs::entity::EntityHashSet;
use bevy::ecs::lifecycle::HookContext;
use bevy::ecs::world::DeferredWorld;
use bevy::math::Isometry3d;
use bevy::prelude::*;

use crate::{Gravity, GravityScale, LayerMask, PhysicsBackend, PhysicsError, RigidBody};

/// A wheel mounted in a vehicle's chassis frame, with +Z forward, +X right, +Y up.
#[derive(Reflect, Debug, Clone, Copy, PartialEq)]
#[reflect(Debug, PartialEq)]
pub struct VehicleWheel {
    /// Center of the wheel at maximum suspension compression, in world units
    /// relative to the unscaled chassis frame.
    pub mount: Vec3,
    /// Tire radius in world units.
    pub radius: f32,
    /// Full tire width in world units.
    pub width: f32,
    /// Wheel and tire mass used for the wheel's rotational inertia. The chassis
    /// mass includes the weight of the wheels.
    pub mass: f32,
    /// Whether drive torque acts on this wheel.
    pub driven: bool,
    /// Whether steering changes this wheel's yaw.
    pub steered: bool,
}

/// A four-wheel Vehicle2 vehicle with raycast suspension.
///
/// Attach this to a dynamic [`RigidBody`] with the usual chassis colliders and mass
/// properties. The chassis frame uses +Z forward, +X right and +Y up. Use
/// [`VehicleControls`] to drive it and [`VehicleState`] to position visual wheels.
/// The wheels find static road geometry by raycast. Supports CPU and standard CUDA
/// scenes. Wheel poses are ready to use on child transforms when the chassis
/// transform has unit scale.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq)]
#[component(on_discard = mark_vehicle)]
#[require(RigidBody, VehicleControls, VehicleState)]
#[reflect(Component, Debug, PartialEq, Default)]
pub struct Vehicle {
    /// Wheel settings. The default order is front left, front right, rear left, rear right.
    pub wheels: [VehicleWheel; 4],
    /// Suspension distance from maximum compression to maximum extension.
    pub suspension_travel: f32,
    /// Per-wheel suspension spring stiffness.
    pub spring_stiffness: f32,
    /// Per-wheel suspension damping.
    pub damping: f32,
    /// Tire friction coefficient on qualifying road geometry.
    pub tire_friction: f32,
    /// Drive torque at full throttle, for each driven wheel.
    pub drive_torque: f32,
    /// Brake torque at full braking, for each wheel.
    pub brake_torque: f32,
    /// Maximum steering angle in radians.
    pub steering_angle: f32,
    /// Static collider memberships that the suspension rays can hit.
    pub road_layers: LayerMask,
}

impl Default for Vehicle {
    fn default() -> Self {
        let front = VehicleWheel {
            mount: Vec3::new(-0.85, -0.05, 1.15),
            radius: 0.35,
            width: 0.25,
            mass: 20.0,
            driven: true,
            steered: true,
        };
        let rear = VehicleWheel {
            mount: Vec3::new(front.mount.x, front.mount.y, -front.mount.z),
            steered: false,
            ..front
        };
        Self {
            wheels: [
                front,
                VehicleWheel {
                    mount: Vec3::new(-front.mount.x, front.mount.y, front.mount.z),
                    ..front
                },
                rear,
                VehicleWheel {
                    mount: Vec3::new(-rear.mount.x, rear.mount.y, rear.mount.z),
                    ..rear
                },
            ],
            suspension_travel: 0.35,
            spring_stiffness: 30_000.0,
            damping: 3_500.0,
            tire_friction: 1.0,
            drive_torque: 450.0,
            brake_torque: 1_500.0,
            steering_angle: 0.5,
            road_layers: LayerMask::ALL,
        }
    }
}

/// Persistent driving inputs applied every physics step. Finite values are clamped
/// to their documented ranges.
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq)]
#[reflect(Component, Debug, PartialEq, Default)]
pub struct VehicleControls {
    /// Signed drive input in [-1, 1]. Negative throttle drives in reverse.
    pub throttle: f32,
    /// Brake input in [0, 1].
    pub brakes: f32,
    /// Steering input in [-1, 1].
    pub steering: f32,
}

/// Read-only state of one wheel after the latest vehicle update.
#[derive(Reflect, Debug, Default, Clone, Copy, PartialEq)]
#[reflect(Debug, PartialEq, Default)]
#[non_exhaustive]
pub struct VehicleWheelState {
    /// Wheel pose relative to the unscaled chassis frame. The axle lies along +X
    /// when the wheel is neither steered nor rotated.
    pub local_pose: Isometry3d,
    /// Wheel spin in radians per second.
    pub angular_speed: f32,
    /// Distance compressed from maximum suspension extension.
    pub suspension_compression: f32,
    /// The tire can contact the road at the current extension.
    pub grounded: bool,
}

/// Read-only wheel state in the order of [`Vehicle::wheels`].
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq)]
#[reflect(Component, Debug, PartialEq, Default)]
#[non_exhaustive]
pub struct VehicleState {
    /// The four resolved wheel states.
    pub wheels: [VehicleWheelState; 4],
}

#[derive(Resource, Debug, Default)]
pub(crate) struct Vehicles {
    discarded: EntityHashSet,
    states: Vec<(Entity, VehicleState)>,
}

const ERROR_PREFIX: &str = "cannot step vehicle";

fn mark_vehicle(mut world: DeferredWorld, context: HookContext) {
    if let Some(mut vehicles) = world.get_resource_mut::<Vehicles>() {
        vehicles.discarded.insert(context.entity);
    }
}

pub(crate) fn remove_discarded(
    mut commands: Commands,
    mut backend: ResMut<PhysicsBackend>,
    mut vehicles: ResMut<Vehicles>,
    settings: Query<(), With<Vehicle>>,
    errors: Query<&PhysicsError>,
) {
    for entity in vehicles.discarded.drain() {
        if !settings.contains(entity) {
            backend.scene.reset_vehicle(entity);
            if let Ok(mut entity_commands) = commands.get_entity(entity) {
                entity_commands.try_remove::<VehicleState>();
                if errors
                    .get(entity)
                    .is_ok_and(|error| error.message.starts_with(ERROR_PREFIX))
                {
                    entity_commands.try_remove::<PhysicsError>();
                }
            }
        }
    }
}

pub(crate) fn write_forces(
    mut commands: Commands,
    mut backend: ResMut<PhysicsBackend>,
    mut vehicles: ResMut<Vehicles>,
    time: Res<Time>,
    gravity: Res<Gravity>,
    settings: Query<(
        Entity,
        &Vehicle,
        Option<&VehicleControls>,
        Option<&GravityScale>,
        Option<&PhysicsError>,
    )>,
) {
    let dt = time.delta_secs();
    if dt <= 0.0 {
        return;
    }
    for (entity, config, controls, gravity_scale, error) in &settings {
        let acceleration = gravity.0 * gravity_scale.map_or(1.0, |scale| scale.0);
        match backend.scene.step_vehicle(
            entity,
            *config,
            controls.copied().unwrap_or_default(),
            acceleration,
            dt,
        ) {
            Ok(state) => {
                vehicles.states.push((entity, state));
                if error.is_some_and(|error| error.message.starts_with(ERROR_PREFIX)) {
                    commands.entity(entity).try_remove::<PhysicsError>();
                }
            }
            Err(error_value) => {
                backend.scene.reset_vehicle(entity);
                let message = format!("{ERROR_PREFIX}: {error_value}");
                if error.is_none_or(|error| error.message != message) {
                    warn!("{entity}: {message}");
                    commands
                        .entity(entity)
                        .try_insert((PhysicsError { message }, VehicleState::default()));
                }
            }
        }
    }
}

pub(crate) fn read_state(
    mut commands: Commands,
    mut vehicles: ResMut<Vehicles>,
    mut states: Query<Option<&mut VehicleState>, With<Vehicle>>,
) {
    for (entity, state) in vehicles.states.drain(..) {
        match states.get_mut(entity) {
            Ok(Some(mut current)) => {
                current.set_if_neq(state);
            }
            Ok(None) => {
                commands.entity(entity).try_insert(state);
            }
            Err(_) => {}
        }
    }
}
