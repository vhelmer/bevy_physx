//! Constraints between rigid bodies.

use bevy::ecs::entity::EntityHashSet;
use bevy::ecs::lifecycle::HookContext;
use bevy::ecs::query::QueryData;
use bevy::ecs::world::DeferredWorld;
use bevy::math::Isometry3d;
use bevy::prelude::*;

use crate::{PhysicsBackend, PhysicsError, PhysicsStats};

/// Locks the relative position and orientation of two rigid bodies.
///
/// Spawn this component on a separate joint entity. The joint waits until both
/// entities have live, explicit [`RigidBody`](crate::RigidBody)s. At least one must
/// be dynamic or kinematic. The solver brings the two local frames into alignment.
///
/// The joint is rebuilt when the component changes. After it breaks, it stays
/// broken until the component is changed or reinserted.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq)]
#[component(on_discard = mark_joint)]
#[reflect(Component, Debug, PartialEq)]
pub struct FixedJoint {
    /// First rigid body.
    #[entities]
    pub body1: Entity,
    /// Second rigid body.
    #[entities]
    pub body2: Entity,
    /// Joint frame relative to `body1`, in physics units without entity scale.
    pub local_frame1: Isometry3d,
    /// Joint frame relative to `body2`, in physics units without entity scale.
    pub local_frame2: Isometry3d,
    /// Linear force threshold. Use `f32::MAX` to disable breakage from force.
    pub break_force: f32,
    /// Torque threshold. Use `f32::MAX` to disable breakage from torque.
    pub break_torque: f32,
}

impl FixedJoint {
    /// Creates an unbreakable joint with identity frames at the two body origins.
    pub fn new(body1: Entity, body2: Entity) -> Self {
        Self {
            body1,
            body2,
            local_frame1: Isometry3d::IDENTITY,
            local_frame2: Isometry3d::IDENTITY,
            break_force: f32::MAX,
            break_torque: f32::MAX,
        }
    }

    /// Sets the two body-local frames.
    pub fn with_local_frames(mut self, frame1: Isometry3d, frame2: Isometry3d) -> Self {
        self.local_frame1 = frame1;
        self.local_frame2 = frame2;
        self
    }

    /// Sets the non-negative, finite force and torque thresholds for breakage.
    pub fn with_break_force(mut self, force: f32, torque: f32) -> Self {
        self.break_force = force;
        self.break_torque = torque;
        self
    }
}

/// Lets the two bodies of the joint on this entity collide with each other.
///
/// By default, PhysX disables contacts between the bodies of a joint. Adding or
/// removing the marker rebuilds the joint.
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq)]
#[component(on_add = mark_joint, on_discard = mark_joint)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct JointCollision;

/// The force and torque the joint on this entity applied in the last simulation step.
///
/// Insert it to opt in; physics overwrites it after every step. The values are the
/// joint's action on `body1`, in world space, with the torque taken about the origin
/// of `local_frame1`. Its action on `body2` is the opposite. A joint that is broken or
/// not simulated reports zero.
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq)]
#[reflect(Component, Default, Debug, PartialEq)]
#[non_exhaustive]
pub struct JointForce {
    /// Linear force, in newtons for the default scales.
    pub force: Vec3,
    /// Torque.
    pub torque: Vec3,
}

/// An inclusive range of joint motion. Angular limits are in radians.
///
/// A limit is hard by default: the joint stops at it. With a `spring` it is soft, and
/// the joint may move past it while the spring pulls it back. Bouncing limits are not
/// offered, because PhysX bounces only limits that are already violated, and a joint
/// that its limit stops exactly never bounces.
#[derive(Reflect, Debug, Clone, Copy, PartialEq)]
#[reflect(Debug, PartialEq)]
pub struct JointLimit {
    /// Lower bound.
    pub min: f32,
    /// Upper bound.
    pub max: f32,
    /// Makes the limit soft. The stiffness must be positive and the damping
    /// non-negative. Articulation limits cannot be soft.
    pub spring: Option<JointSpring>,
}

impl JointLimit {
    /// Creates a hard limit with the given lower and upper bounds.
    pub const fn new(min: f32, max: f32) -> Self {
        Self {
            min,
            max,
            spring: None,
        }
    }

    /// Makes the limit soft, with the given spring stiffness and damping.
    pub const fn with_spring(mut self, stiffness: f32, damping: f32) -> Self {
        self.spring = Some(JointSpring { stiffness, damping });
        self
    }
}

/// A velocity motor for a revolute joint.
#[derive(Reflect, Debug, Clone, Copy, PartialEq)]
#[reflect(Debug, PartialEq)]
pub struct RevoluteDrive {
    /// Target angular velocity around the joint's X axis, in radians per second.
    pub velocity: f32,
    /// Maximum torque the motor applies.
    pub torque_limit: f32,
    /// Lets the joint keep rotating faster than the target in the same direction.
    pub free_spin: bool,
}

/// Maximum swing angles for a spherical joint, in radians. The cone is always hard:
/// PhysX pulls a soft spherical-joint cone toward its surface even from inside. For a
/// soft swing limit, use a [`D6Joint`] with limited swing axes.
#[derive(Reflect, Debug, Clone, Copy, PartialEq)]
#[reflect(Debug, PartialEq)]
pub struct SwingCone {
    /// Rotation around the joint's Y axis. Must be between zero and π, exclusive.
    pub y_angle: f32,
    /// Rotation around the joint's Z axis. Must be between zero and π, exclusive.
    pub z_angle: f32,
}

/// A spring that acts when a joint passes a soft limit or a distance joint leaves its
/// allowed range.
#[derive(Reflect, Debug, Clone, Copy, PartialEq)]
#[reflect(Debug, PartialEq)]
pub struct JointSpring {
    /// Restoring force coefficient.
    pub stiffness: f32,
    /// Force coefficient opposing relative velocity.
    pub damping: f32,
}

/// Degree of freedom of a D6 joint in its first local frame.
#[derive(Reflect, Debug, Clone, Copy, PartialEq, Eq)]
#[reflect(Debug, PartialEq)]
pub enum D6Axis {
    /// Translation on X.
    X = 0,
    /// Translation on Y.
    Y = 1,
    /// Translation on Z.
    Z = 2,
    /// Rotation around X.
    Twist = 3,
    /// Swing around Y.
    SwingY = 4,
    /// Swing around Z.
    SwingZ = 5,
}

/// Allowed motion on a D6 joint axis.
#[derive(Reflect, Debug, Default, Clone, Copy, PartialEq)]
#[reflect(Debug, Default, PartialEq)]
pub enum D6Motion {
    /// Holds this degree of freedom at its origin.
    #[default]
    Locked,
    /// Allows motion within these bounds.
    Limited(JointLimit),
    /// Allows the full range of motion.
    Free,
}

/// A force-limited damped spring that drives a D6 joint toward its target.
#[derive(Reflect, Debug, Clone, Copy, PartialEq)]
#[reflect(Debug, PartialEq)]
pub struct D6Drive {
    /// Coefficient for position or angle error.
    pub stiffness: f32,
    /// Coefficient for velocity error.
    pub damping: f32,
    /// Maximum force or torque.
    pub force_limit: f32,
    /// Makes the spring coefficients target acceleration.
    pub acceleration: bool,
}

// Keep the shared component fields and constructors identical across joint types.
macro_rules! joint_component {
    ($(#[$doc:meta])* $name:ident { $($(#[$field_doc:meta])* $field:ident: $ty:ty = $default:expr),* $(,)? }) => {
        $(#[$doc])*
        ///
        /// Spawn on a separate entity with one joint component. See [`FixedJoint`]
        /// for endpoint, update and breakage behavior.
        #[derive(Component, Reflect, Debug, Clone, Copy, PartialEq)]
        #[component(on_discard = mark_joint)]
        #[reflect(Component, Debug, PartialEq)]
        pub struct $name {
            /// First rigid body.
            #[entities]
            pub body1: Entity,
            /// Second rigid body.
            #[entities]
            pub body2: Entity,
            /// Joint frame relative to `body1`, in physics units without entity scale.
            pub local_frame1: Isometry3d,
            /// Joint frame relative to `body2`, in physics units without entity scale.
            pub local_frame2: Isometry3d,
            /// Linear force threshold. Use `f32::MAX` to disable breakage from force.
            pub break_force: f32,
            /// Torque threshold. Use `f32::MAX` to disable breakage from torque.
            pub break_torque: f32,
            $($(#[$field_doc])* pub $field: $ty,)*
        }

        impl $name {
            /// Creates an unbreakable joint with identity frames at the two body origins.
            pub fn new(body1: Entity, body2: Entity) -> Self {
                Self {
                    body1,
                    body2,
                    local_frame1: Isometry3d::IDENTITY,
                    local_frame2: Isometry3d::IDENTITY,
                    break_force: f32::MAX,
                    break_torque: f32::MAX,
                    $($field: $default,)*
                }
            }

            /// Sets the two body-local frames.
            pub fn with_local_frames(mut self, frame1: Isometry3d, frame2: Isometry3d) -> Self {
                self.local_frame1 = frame1;
                self.local_frame2 = frame2;
                self
            }

            /// Sets the non-negative, finite force and torque thresholds for breakage.
            pub fn with_break_force(mut self, force: f32, torque: f32) -> Self {
                self.break_force = force;
                self.break_torque = torque;
                self
            }
        }
    };
}

joint_component! {
    /// A hinge that permits rotation about the local X axis.
    RevoluteJoint {
        /// Optional angular range around the hinge in radians, strictly within ±2π.
        limit: Option<JointLimit> = None,
        /// Optional velocity motor.
        drive: Option<RevoluteDrive> = None,
    }
}

joint_component! {
    /// A slider that permits translation along the local X axis.
    ///
    /// For a powered slider, use a [`D6Joint`] with a linear X drive.
    PrismaticJoint {
        /// Optional range of travel along the joint axis.
        limit: Option<JointLimit> = None,
    }
}

joint_component! {
    /// A ball-and-socket joint that holds two anchors together while permitting rotation.
    SphericalJoint {
        /// Optional swing cone. Twist around X remains free.
        cone: Option<SwingCone> = None,
    }
}

joint_component! {
    /// Constrains the distance between two anchors and permits free rotation.
    DistanceJoint {
        /// Optional minimum separation.
        min_distance: Option<f32> = None,
        /// Optional maximum separation. Defaults to zero.
        max_distance: Option<f32> = Some(0.0),
        /// Distance outside the range before the joint acts.
        tolerance: f32 = 0.001,
        /// Optional spring for soft distance limits.
        spring: Option<JointSpring> = None,
    }
}

joint_component! {
    /// A configurable six-degree-of-freedom joint. All axes start locked.
    ///
    /// Swing limits are strictly within ±π. With one swing axis free, a limit
    /// on the other must be symmetric around zero and strictly within ±π/2.
    /// Twist limits are strictly within ±2π. The two swing axes share one PhysX
    /// limit, so when both are limited their springs must match.
    D6Joint {
        /// Motion settings in X, Y, Z, twist, swing Y and swing Z order.
        motion: [D6Motion; 6] = [D6Motion::Locked; 6],
        /// Per-axis drives in the same order as motion.
        drives: [Option<D6Drive>; 6] = [None; 6],
        /// Drives orientation with spherical interpolation. All three angular axes
        /// must allow motion and their individual drives must be disabled.
        slerp_drive: Option<D6Drive> = None,
        /// Drive target pose expressed in the first joint frame.
        drive_pose: Isometry3d = Isometry3d::IDENTITY,
        /// Target velocity in the first joint frame, in units per second.
        drive_linear_velocity: Vec3 = Vec3::ZERO,
        /// Target angular velocity in the first joint frame, in radians per second.
        drive_angular_velocity: Vec3 = Vec3::ZERO,
    }
}

impl D6Joint {
    /// Sets the motion of one axis.
    pub fn with_motion(mut self, axis: D6Axis, motion: D6Motion) -> Self {
        self.motion[axis as usize] = motion;
        self
    }

    /// Sets a drive for one axis. The axis must allow motion.
    pub fn with_drive(mut self, axis: D6Axis, drive: D6Drive) -> Self {
        self.drives[axis as usize] = Some(drive);
        self
    }
}

pub(crate) enum JointKind<'a> {
    Fixed,
    Revolute(&'a RevoluteJoint),
    Prismatic(&'a PrismaticJoint),
    Spherical(&'a SphericalJoint),
    Distance(&'a DistanceJoint),
    D6(&'a D6Joint),
}

pub(crate) struct JointDescription<'a> {
    pub bodies: [Entity; 2],
    pub frames: [Isometry3d; 2],
    pub break_force: f32,
    pub break_torque: f32,
    pub collision: bool,
    pub kind: JointKind<'a>,
}

pub(crate) fn valid_frame(frame: Isometry3d) -> bool {
    let norm_squared = frame.rotation.length_squared();
    frame.translation.is_finite() && norm_squared.is_finite() && norm_squared > 0.0
}

impl JointDescription<'_> {
    fn validate(&self) -> Result<(), &'static str> {
        if self.bodies[0] == self.bodies[1] {
            return Err("the two bodies must be distinct");
        }
        if !self.frames.into_iter().all(valid_frame) {
            return Err("local frames must have finite positions and valid rotations");
        }
        if let JointKind::D6(joint) = self.kind
            && !valid_frame(joint.drive_pose)
        {
            return Err("drive target must have a finite position and valid rotation");
        }
        if [self.break_force, self.break_torque]
            .into_iter()
            .any(|threshold| !threshold.is_finite() || threshold < 0.0)
        {
            return Err("break force and torque must be finite and non-negative");
        }
        Ok(())
    }
}

/// A joint exceeded either of its configured break thresholds. Sent once as a
/// [`Message`] and as an [`EntityEvent`] targeting the joint entity.
#[derive(Message, EntityEvent, Reflect, Debug, Clone, Copy, PartialEq, Eq)]
#[reflect(Debug, PartialEq)]
pub struct JointBroken {
    /// The joint that broke.
    #[event_target]
    pub joint: Entity,
    /// First body the joint connected.
    pub body1: Entity,
    /// Second body the joint connected.
    pub body2: Entity,
}

#[derive(Resource, Debug, Default)]
pub(crate) struct PendingJoints(EntityHashSet);

fn mark_joint(mut world: DeferredWorld, context: HookContext) {
    if let Some(mut pending) = world.get_resource_mut::<PendingJoints>() {
        pending.0.insert(context.entity);
    }
}

#[derive(QueryData)]
pub(crate) struct JointComponents {
    fixed: Option<&'static FixedJoint>,
    revolute: Option<&'static RevoluteJoint>,
    prismatic: Option<&'static PrismaticJoint>,
    spherical: Option<&'static SphericalJoint>,
    distance: Option<&'static DistanceJoint>,
    d6: Option<&'static D6Joint>,
    collision: Has<JointCollision>,
}

impl<'w> JointComponentsItem<'w, '_> {
    fn description(self) -> Result<Option<JointDescription<'w>>, &'static str> {
        macro_rules! describe {
            ($field:ident, $kind:expr) => {
                self.$field.map(|joint| JointDescription {
                    bodies: [joint.body1, joint.body2],
                    frames: [joint.local_frame1, joint.local_frame2],
                    break_force: joint.break_force,
                    break_torque: joint.break_torque,
                    collision: self.collision,
                    kind: $kind(joint),
                })
            };
        }
        let mut descriptions = [
            describe!(fixed, |_| JointKind::Fixed),
            describe!(revolute, JointKind::Revolute),
            describe!(prismatic, JointKind::Prismatic),
            describe!(spherical, JointKind::Spherical),
            describe!(distance, JointKind::Distance),
            describe!(d6, JointKind::D6),
        ]
        .into_iter()
        .flatten();
        let description = descriptions.next();
        if descriptions.next().is_some() {
            return Err("a joint entity must have exactly one joint component");
        }
        Ok(description)
    }
}

pub(crate) fn reconcile_joints(
    mut commands: Commands,
    mut backend: ResMut<PhysicsBackend>,
    mut pending: ResMut<PendingJoints>,
    changes: Query<
        Entity,
        Or<(
            Changed<FixedJoint>,
            Changed<RevoluteJoint>,
            Changed<PrismaticJoint>,
            Changed<SphericalJoint>,
            Changed<DistanceJoint>,
            Changed<D6Joint>,
        )>,
    >,
    joints: Query<JointComponents>,
    errors: Query<(), With<PhysicsError>>,
) {
    pending.0.extend(&changes);
    let scene = &mut backend.scene;
    for entity in pending.0.drain() {
        let description = joints
            .get(entity)
            .map_or(Ok(None), |joint| joint.description());
        scene.update_joint(
            entity,
            description
                .as_ref()
                .ok()
                .and_then(|d| d.as_ref().map(|d| d.bodies)),
        );
        match description {
            Err(error) => report_joint_error(entity, error, &mut commands),
            Ok(None) if errors.contains(entity) => {
                commands.entity(entity).try_remove::<PhysicsError>();
            }
            Ok(_) => {}
        }
    }

    for entity in scene.take_dirty_joints() {
        let Ok(Some(joint)) = joints
            .get(entity)
            .map_or(Ok(None), |joint| joint.description())
        else {
            continue;
        };
        let result = joint.validate().map_err(String::from).and_then(|()| {
            scene
                .reconcile_joint(entity, &joint)
                .map_err(|error| error.to_string())
        });
        match result {
            Err(error) => report_joint_error(entity, error, &mut commands),
            Ok(()) if errors.contains(entity) => {
                commands.entity(entity).try_remove::<PhysicsError>();
            }
            Ok(()) => {}
        }
    }
}

fn report_joint_error(entity: Entity, error: impl std::fmt::Display, commands: &mut Commands) {
    let message = format!("cannot create the joint: {error}");
    warn!("{entity}: {message}");
    commands.entity(entity).try_insert(PhysicsError { message });
}

pub(crate) fn emit_joint_breaks(
    mut commands: Commands,
    mut backend: ResMut<PhysicsBackend>,
    mut writer: MessageWriter<JointBroken>,
    stats: Res<PhysicsStats>,
    mut last_step: Local<u64>,
) {
    if *last_step == stats.steps {
        return;
    }
    *last_step = stats.steps;
    for event in backend.scene.joint_breaks() {
        writer.write(event);
        if commands.get_entity(event.joint).is_ok() {
            commands.trigger(event);
        }
    }
}

pub(crate) fn read_joint_forces(
    backend: Res<PhysicsBackend>,
    stats: Res<PhysicsStats>,
    mut last_step: Local<u64>,
    mut forces: Query<(Entity, &mut JointForce)>,
) {
    if *last_step == stats.steps {
        return;
    }
    *last_step = stats.steps;
    for (entity, mut force) in &mut forces {
        let (linear, angular) = backend.scene.joint_force(entity).unwrap_or_default();
        force.set_if_neq(JointForce {
            force: linear,
            torque: angular,
        });
    }
}
