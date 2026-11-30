//! Mass, damping, limits, forces and sleep of rigid bodies.
//!
//! All of these apply to dynamic bodies; motion properties also apply to kinematic
//! bodies where PhysX supports it. They are read from the body's entity and take
//! effect in the next physics step. Removing a component restores the default.

use bevy::prelude::*;

/// Overrides the mass of a body, which is otherwise computed from the volume and
/// [`ColliderDensity`](crate::ColliderDensity) of its colliders. The computed inertia is
/// scaled to match, unless [`AngularInertia`] overrides it too.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Deref, DerefMut)]
#[component(on_discard = crate::sync::mark_mass)]
#[reflect(Component, Debug, PartialEq)]
pub struct Mass(pub f32);

/// Overrides the center of mass of a body, in the body's local frame.
///
/// The inertia is not shifted to the new center; override [`AngularInertia`] as well
/// if that matters.
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Deref, DerefMut)]
#[component(on_discard = crate::sync::mark_mass)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct CenterOfMass(pub Vec3);

/// Overrides the principal moments of inertia of a body, along its local axes.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Deref, DerefMut)]
#[component(on_discard = crate::sync::mark_mass)]
#[reflect(Component, Debug, PartialEq)]
pub struct AngularInertia(pub Vec3);

/// The mass properties a body simulates with: computed from its colliders, with
/// [`Mass`], [`CenterOfMass`] and [`AngularInertia`] applied. Maintained by physics
/// whenever they change; do not insert or modify it. All zero for static bodies.
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq)]
#[reflect(Component, Debug, Default, PartialEq)]
#[non_exhaustive]
pub struct ComputedMass {
    /// The mass.
    pub mass: f32,
    /// The center of mass, in the body's local frame.
    pub center_of_mass: Vec3,
    /// The principal moments of inertia, along the axes given by `inertia_rotation`.
    pub principal_inertia: Vec3,
    /// The orientation of the principal inertia axes in the body's local frame.
    pub inertia_rotation: Quat,
}

/// Linear velocity damping coefficient (`>= 0`, default 0): every step multiplies the
/// velocity by `max(0, 1 - damping * dt)`.
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Deref, DerefMut)]
#[component(on_discard = crate::sync::mark_properties)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct LinearDamping(pub f32);

/// Angular velocity damping coefficient (`>= 0`, default 0), applied like
/// [`LinearDamping`].
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Deref, DerefMut)]
#[component(on_discard = crate::sync::mark_properties)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct AngularDamping(pub f32);

/// Upper limit of a body's linear speed, in units per second. Without it the limit is
/// effectively infinite (1e16).
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Deref, DerefMut)]
#[component(on_discard = crate::sync::mark_properties)]
#[reflect(Component, Debug, PartialEq)]
pub struct MaxLinearSpeed(pub f32);

/// Upper limit of a body's angular speed, in radians per second. Without it PhysX's
/// default of 100 rad/s applies, which keeps fast-spinning bodies stable; raise it for
/// wheels and similar.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Deref, DerefMut)]
#[component(on_discard = crate::sync::mark_properties)]
#[reflect(Component, Debug, PartialEq)]
pub struct MaxAngularSpeed(pub f32);

/// Prevents a body from moving along or rotating about the chosen world axes.
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
#[component(on_discard = crate::sync::mark_properties)]
#[reflect(Component, Default, Debug, PartialEq, Hash)]
pub struct LockedAxes(u8);

impl LockedAxes {
    /// Prevents all translation.
    pub const TRANSLATION_LOCKED: Self = Self(0b000_111);
    /// Prevents all rotation.
    pub const ROTATION_LOCKED: Self = Self(0b111_000);
    /// Prevents all translation and rotation.
    pub const ALL_LOCKED: Self = Self(0b111_111);

    /// Starts with every axis unlocked.
    pub const fn new() -> Self {
        Self(0)
    }

    /// Also prevents translation along X.
    pub const fn lock_translation_x(self) -> Self {
        Self(self.0 | 1 << 0)
    }
    /// Also prevents translation along Y.
    pub const fn lock_translation_y(self) -> Self {
        Self(self.0 | 1 << 1)
    }
    /// Also prevents translation along Z.
    pub const fn lock_translation_z(self) -> Self {
        Self(self.0 | 1 << 2)
    }
    /// Also prevents rotation around X.
    pub const fn lock_rotation_x(self) -> Self {
        Self(self.0 | 1 << 3)
    }
    /// Also prevents rotation around Y.
    pub const fn lock_rotation_y(self) -> Self {
        Self(self.0 | 1 << 4)
    }
    /// Also prevents rotation around Z.
    pub const fn lock_rotation_z(self) -> Self {
        Self(self.0 | 1 << 5)
    }

    /// The locked axes as `BPX_LOCK_*` bits.
    pub(crate) const fn bits(self) -> u8 {
        self.0
    }
}

/// Enables swept continuous collision detection, so a fast dynamic body does not
/// tunnel through thin geometry. Costs extra time per step; ignored for kinematic
/// bodies.
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Eq)]
#[component(on_discard = crate::sync::mark_properties)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct Ccd;

/// Enables speculative continuous collision detection: contacts are generated ahead
/// of fast motion, at little extra cost. Unlike [`Ccd`], it also works for kinematic
/// bodies, but fast rotation can produce contacts slightly early ("ghost" collisions).
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Eq)]
#[component(on_discard = crate::sync::mark_properties)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct SpeculativeCcd;

/// Multiplies [`Gravity`](crate::Gravity) for one body. `0` disables gravity for it.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Deref, DerefMut)]
#[component(on_discard = crate::sync::mark_properties)]
#[reflect(Component, Debug, PartialEq)]
pub struct GravityScale(pub f32);

/// Mass-normalized kinetic energy below which a body may fall asleep (`>= 0`). `0`
/// keeps the body awake. Without it, PhysX's default of `5e-5 * speed_scale²` applies.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Deref, DerefMut)]
#[component(on_discard = crate::sync::mark_properties)]
#[reflect(Component, Debug, PartialEq)]
pub struct SleepThreshold(pub f32);

/// Solver iterations of a body (PhysX defaults: 4 position, 1 velocity). More
/// iterations make stacks, joints and fast contacts stiffer at a higher cost; the
/// solver uses the largest counts among the bodies of an island. `position` must be at
/// least 1.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[component(on_discard = crate::sync::mark_properties)]
#[reflect(Component, Default, Debug, PartialEq, Hash)]
pub struct SolverIterations {
    /// Position iterations, at least 1: resolve penetration and joint errors.
    pub position: u8,
    /// Velocity iterations: refine velocities after the position solve.
    pub velocity: u8,
}

impl Default for SolverIterations {
    fn default() -> Self {
        Self {
            position: 4,
            velocity: 1,
        }
    }
}

/// Upper limit of the speed at which the solver pushes a body out of overlaps, in
/// units per second (`> 0`). Without it the limit is effectively infinite; lower it to
/// keep bodies that spawn inside each other from flying apart.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Deref, DerefMut)]
#[component(on_discard = crate::sync::mark_properties)]
#[reflect(Component, Debug, PartialEq)]
pub struct MaxDepenetrationSpeed(pub f32);

/// Upper limit of the impulse of each contact on a body (`>= 0`). Without it the limit
/// is effectively infinite. Low values make the body push through what it touches.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Deref, DerefMut)]
#[component(on_discard = crate::sync::mark_properties)]
#[reflect(Component, Debug, PartialEq)]
pub struct MaxContactImpulse(pub f32);

/// A force in world space, applied at the center of mass in every step. Changing it
/// wakes the body.
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Deref, DerefMut)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct ConstantForce(pub Vec3);

/// A torque in world space, applied in every step. Changing it wakes the body.
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Deref, DerefMut)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct ConstantTorque(pub Vec3);

/// Marks a body that PhysX has put to sleep: it does not move and costs almost
/// nothing until something wakes it. Maintained by physics; use
/// [`PhysicsEntityCommands::wake_up`] and [`PhysicsEntityCommands::put_to_sleep`] to
/// change the state.
///
/// A dynamic body spawned with `Sleeping` starts asleep, for example a stack that
/// should stay still until something hits it.
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Eq)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct Sleeping;

/// One-shot operations on a body, applied in the next physics step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum BodyCommand {
    Impulse(Vec3),
    ImpulseAtPoint(Vec3, Vec3),
    AngularImpulse(Vec3),
    Force(Vec3),
    ForceAtPoint(Vec3, Vec3),
    WakeUp,
    PutToSleep,
}

/// Body commands queued since the last physics step.
#[derive(Resource, Debug, Default)]
pub(crate) struct BodyCommands(pub(crate) Vec<(Entity, BodyCommand)>);

/// Physics operations on an entity through [`Commands`].
///
/// Commands are applied once in the next physics step. Force, impulse and sleep
/// commands act on dynamic bodies; forces and impulses wake the body. Points are in
/// world space.
pub trait PhysicsEntityCommands {
    /// Changes the linear momentum by `impulse` (world space, applied at the center of
    /// mass).
    fn apply_impulse(&mut self, impulse: Vec3) -> &mut Self;
    /// Changes the linear momentum by `impulse` (world space) applied at `point`,
    /// which also changes the angular momentum unless `point` is on the line of
    /// action through the center of mass.
    fn apply_impulse_at_point(&mut self, impulse: Vec3, point: Vec3) -> &mut Self;
    /// Changes the angular momentum by `impulse` (world space).
    fn apply_angular_impulse(&mut self, impulse: Vec3) -> &mut Self;
    /// Applies `force` (world space) at the center of mass during the next physics
    /// step only. Queue it every fixed step for a continuous push, or use
    /// [`ConstantForce`](crate::ConstantForce).
    fn apply_force(&mut self, force: Vec3) -> &mut Self;
    /// Applies `force` (world space) at `point` during the next physics step only, with
    /// the torque that results about the center of mass.
    fn apply_force_at_point(&mut self, force: Vec3, point: Vec3) -> &mut Self;
    /// Requests that a sleeping dynamic body resume simulation.
    fn wake_up(&mut self) -> &mut Self;
    /// Requests that a dynamic body go to sleep and clears its velocities.
    fn put_to_sleep(&mut self) -> &mut Self;

    /// Requests a world-space displacement for a [`CharacterController`](crate::CharacterController).
    /// Multiple requests for one entity in a tick are summed before resolving collisions.
    fn move_character(&mut self, displacement: Vec3) -> &mut Self;
}

impl PhysicsEntityCommands for EntityCommands<'_> {
    fn apply_impulse(&mut self, impulse: Vec3) -> &mut Self {
        queue(self, BodyCommand::Impulse(impulse))
    }

    fn apply_impulse_at_point(&mut self, impulse: Vec3, point: Vec3) -> &mut Self {
        queue(self, BodyCommand::ImpulseAtPoint(impulse, point))
    }

    fn apply_angular_impulse(&mut self, impulse: Vec3) -> &mut Self {
        queue(self, BodyCommand::AngularImpulse(impulse))
    }

    fn apply_force(&mut self, force: Vec3) -> &mut Self {
        queue(self, BodyCommand::Force(force))
    }

    fn apply_force_at_point(&mut self, force: Vec3, point: Vec3) -> &mut Self {
        queue(self, BodyCommand::ForceAtPoint(force, point))
    }

    fn wake_up(&mut self) -> &mut Self {
        queue(self, BodyCommand::WakeUp)
    }

    fn put_to_sleep(&mut self) -> &mut Self {
        queue(self, BodyCommand::PutToSleep)
    }

    fn move_character(&mut self, displacement: Vec3) -> &mut Self {
        crate::controller::queue_move(self, displacement)
    }
}

fn queue<'a, 'b>(
    commands: &'a mut EntityCommands<'b>,
    command: BodyCommand,
) -> &'a mut EntityCommands<'b> {
    commands.queue(move |mut entity: EntityWorldMut| {
        let id = entity.id();
        entity.world_scope(|world| {
            if let Some(mut queue) = world.get_resource_mut::<BodyCommands>() {
                queue.0.push((id, command));
            }
        });
    })
}
