//! Rigid bodies and their velocities.

use bevy::prelude::*;

use crate::ComputedMass;

/// Makes an entity a rigid body simulated by PhysX.
///
/// The body's pose is the entity's world transform, computed from its own and its
/// ancestors' [`Transform`]s. Physics writes the result back into [`Transform`] after
/// every step, so a body may have a parent, but PhysX owns its pose: changing
/// [`Transform`] teleports a dynamic or static body and moves a kinematic one.
///
/// Colliders on this entity and on descendants without their own body make up its
/// shape. A body without colliders has a mass of 1 and unit inertia.
///
/// Creation, type changes and removal take effect in the next physics step.
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
#[component(on_discard = crate::sync::mark_body)]
#[require(Transform, LinearVelocity, AngularVelocity, ComputedMass)]
#[reflect(Component, Default, Debug, PartialEq, Hash)]
pub enum RigidBody {
    /// Moved by forces, contacts and gravity.
    #[default]
    Dynamic,
    /// Moved only by changing its [`Transform`]; pushes dynamic bodies but is not
    /// affected by them.
    Kinematic,
    /// Never moves on its own. Moving it is allowed but more expensive than moving a
    /// kinematic body.
    Static,
}

/// Takes a rigid body out of the simulation without despawning it.
///
/// The body keeps its colliders, pose and velocities, but does not move, collide,
/// appear in scene queries or report events; pairs it touched report their end.
/// Joints attached to it pause. Removing the component puts the body back where it
/// was, with the velocities it had. Forces, impulses and sleep commands sent while it
/// is disabled are dropped. Moving its [`Transform`] teleports it.
///
/// Also disables a standalone collider (the implicit static body). Articulation links
/// cannot be disabled; they get a [`PhysicsError`](crate::PhysicsError).
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Eq)]
#[component(on_discard = crate::sync::mark_enabled)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct RigidBodyDisabled;

/// Linear velocity of a rigid body in world space, in units per second.
///
/// Physics updates it for dynamic bodies after every step. Setting it on a dynamic
/// body overrides the simulated velocity.
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Deref, DerefMut)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct LinearVelocity(pub Vec3);

/// Angular velocity of a rigid body in world space, in radians per second.
///
/// Physics updates it for dynamic bodies after every step. Setting it on a dynamic
/// body overrides the simulated velocity.
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Deref, DerefMut)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct AngularVelocity(pub Vec3);
