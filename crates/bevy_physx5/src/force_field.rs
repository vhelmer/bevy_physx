//! Forces applied to the bodies inside sensors.

use bevy::ecs::entity::EntityHashSet;
use bevy::prelude::*;

use crate::backend::ForceMode;
use crate::{
    AngularVelocity, ColliderOf, CollidingEntities, LinearVelocity, PhysicsBackend, RigidBody,
    Sensor,
};

/// Pushes the dynamic bodies whose colliders are inside this sensor collider.
///
/// Each body inside receives the field once per step, however many of its colliders
/// overlap the sensor. The body that owns the sensor is not affected. Fields on
/// separate entities add up. Directional and point fields wake the bodies they push,
/// so those bodies do not sleep inside them; drag and damping only act on moving bodies
/// and leave sleeping ones asleep.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq)]
#[require(Sensor, CollidingEntities)]
#[reflect(Component, Debug, PartialEq)]
pub struct ForceField {
    /// What the field does.
    pub kind: ForceFieldKind,
    /// Whether the field's values are forces, or accelerations that move every body
    /// alike regardless of its mass.
    pub mode: ForceFieldMode,
}

/// The effect of a [`ForceField`].
#[derive(Reflect, Debug, Clone, Copy, PartialEq)]
#[reflect(Debug, PartialEq)]
#[non_exhaustive]
pub enum ForceFieldKind {
    /// A constant vector, in world space or rotated with the field entity.
    Directional {
        /// The force or acceleration.
        value: Vec3,
        /// `value` is in the field entity's local frame.
        local: bool,
    },
    /// Away from the field entity's origin, or toward it for a negative strength.
    Point {
        /// The magnitude of the force or acceleration.
        strength: f32,
    },
    /// Quadratic drag against the body's velocity: `-coefficient * |v| * v`.
    Drag {
        /// Non-negative drag coefficient.
        coefficient: f32,
    },
    /// Linear damping against the body's velocities: `-linear * v` and
    /// `-angular * ω`.
    Damping {
        /// Non-negative coefficient for the linear velocity.
        linear: f32,
        /// Non-negative coefficient for the angular velocity.
        angular: f32,
    },
}

/// How a [`ForceField`] scales with the bodies it acts on.
#[derive(Reflect, Debug, Default, Clone, Copy, PartialEq, Eq)]
#[reflect(Default, Debug, PartialEq)]
pub enum ForceFieldMode {
    /// Forces and torques; heavier bodies respond less.
    #[default]
    Force,
    /// Accelerations, in units per second squared, the same for every body.
    Acceleration,
}

impl ForceField {
    /// A world-space force.
    pub fn directional(force: Vec3) -> Self {
        Self::new(ForceFieldKind::Directional {
            value: force,
            local: false,
        })
    }

    /// A force in the field entity's local frame.
    pub fn local(force: Vec3) -> Self {
        Self::new(ForceFieldKind::Directional {
            value: force,
            local: true,
        })
    }

    /// A radial force away from the field's origin, or toward it when negative.
    pub fn point(strength: f32) -> Self {
        Self::new(ForceFieldKind::Point { strength })
    }

    /// Quadratic drag.
    pub fn drag(coefficient: f32) -> Self {
        Self::new(ForceFieldKind::Drag { coefficient })
    }

    /// Linear and angular damping.
    pub fn damping(linear: f32, angular: f32) -> Self {
        Self::new(ForceFieldKind::Damping { linear, angular })
    }

    /// Makes the values accelerations.
    pub fn as_acceleration(mut self) -> Self {
        self.mode = ForceFieldMode::Acceleration;
        self
    }

    fn new(kind: ForceFieldKind) -> Self {
        Self {
            kind,
            mode: ForceFieldMode::Force,
        }
    }

    /// The force and torque on a body at `position` with the given velocities, and
    /// whether it wakes the body.
    fn effect(
        &self,
        field: &GlobalTransform,
        position: Vec3,
        linear: Vec3,
        angular: Vec3,
    ) -> (Vec3, Vec3, bool) {
        match self.kind {
            ForceFieldKind::Directional { value, local } => {
                let value = if local {
                    field.rotation() * value
                } else {
                    value
                };
                (value, Vec3::ZERO, true)
            }
            ForceFieldKind::Point { strength } => {
                let away = (position - field.translation()).normalize_or_zero();
                (away * strength, Vec3::ZERO, true)
            }
            ForceFieldKind::Drag { coefficient } => (
                -coefficient.max(0.0) * linear.length() * linear,
                Vec3::ZERO,
                false,
            ),
            ForceFieldKind::Damping {
                linear: k,
                angular: k_angular,
            } => (-k.max(0.0) * linear, -k_angular.max(0.0) * angular, false),
        }
    }
}

pub(crate) fn apply_force_fields(
    mut backend: ResMut<PhysicsBackend>,
    fields: Query<(
        &ForceField,
        &CollidingEntities,
        &GlobalTransform,
        Option<&ColliderOf>,
    )>,
    colliders: Query<&ColliderOf>,
    bodies: Query<(&GlobalTransform, &LinearVelocity, &AngularVelocity), With<RigidBody>>,
    mut inside: Local<EntityHashSet>,
) {
    let scene = &mut backend.scene;
    for (field, colliding, transform, own) in &fields {
        let own_body = own.map(ColliderOf::body);
        inside.clear();
        inside.extend(
            colliding
                .iter()
                .filter_map(|&collider| colliders.get(collider).ok())
                .map(ColliderOf::body)
                .filter(|&body| Some(body) != own_body),
        );
        let mode = match field.mode {
            ForceFieldMode::Force => ForceMode::Force,
            ForceFieldMode::Acceleration => ForceMode::Acceleration,
        };
        for &body in inside.iter() {
            if scene.body_kind(body) != Some(RigidBody::Dynamic) {
                continue;
            }
            let Ok((body_transform, linear, angular)) = bodies.get(body) else {
                continue;
            };
            let (force, torque, wake) =
                field.effect(transform, body_transform.translation(), linear.0, angular.0);
            if !(force.is_finite() && torque.is_finite())
                || (force == Vec3::ZERO && torque == Vec3::ZERO)
            {
                continue;
            }
            if let Err(error) = scene.add_force(body, force, torque, mode, wake) {
                warn_once!("bevy_physx5: a force field cannot push {body}: {error}");
            }
        }
    }
}
