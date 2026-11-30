//! Reduced-coordinate trees of rigid links.

use bevy::ecs::entity::{EntityHashMap, EntityHashSet};
use bevy::ecs::lifecycle::HookContext;
use bevy::ecs::system::SystemParam;
use bevy::ecs::world::DeferredWorld;
use bevy::math::Isometry3d;
use bevy::prelude::*;

use crate::backend::{ArticulationNode, DesiredArticulation, MimicError};
use crate::joint::valid_frame;
use crate::sync::{PendingChanges, TransformTree, pose, world_transform};
use crate::{
    AngularVelocity, Collider, ComputedMass, D6Axis, D6Drive, D6Motion, LinearVelocity,
    PhysicsBackend, PhysicsError, PhysicsStats,
};

/// The root link and settings of a reduced-coordinate articulation.
///
/// Put colliders on this entity and its links. The root transform sets the world
/// pose of the articulation. Child link poses are derived from their joint frames.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Eq)]
#[component(on_discard = mark_topology)]
#[require(Transform, LinearVelocity, AngularVelocity, ComputedMass)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct Articulation {
    /// Anchors the root to the world.
    pub fixed_base: bool,
    /// Allows contacts between links that do not share an inbound joint.
    pub self_collision: bool,
}

impl Default for Articulation {
    fn default() -> Self {
        Self {
            fixed_base: false,
            self_collision: true,
        }
    }
}

/// A link whose parent is an articulation root or another articulation link.
///
/// This relationship defines the physics tree. The link waits until its parent
/// belongs to an articulation. Its [`Transform`] is written by physics. Despawning
/// the parent also despawns its links.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Eq)]
#[relationship(relationship_target = ArticulationChildren)]
#[require(
    Transform,
    LinearVelocity,
    AngularVelocity,
    ArticulationJoint,
    ComputedMass
)]
#[reflect(Component, Debug, PartialEq)]
pub struct ArticulationLink(#[entities] pub Entity);

/// The inverse link relationship maintained by Bevy.
#[derive(Component, Reflect, Debug, Default)]
#[relationship_target(relationship = ArticulationLink, linked_spawn)]
#[reflect(Component, Default, Debug)]
pub struct ArticulationChildren(Vec<Entity>);

impl ArticulationChildren {
    /// The direct child links of this entity.
    pub fn as_slice(&self) -> &[Entity] {
        &self.0
    }
}

/// Type of inbound joint on an articulation link.
#[derive(Reflect, Debug, Default, Clone, Copy, PartialEq, Eq)]
#[reflect(Default, Debug, PartialEq)]
#[non_exhaustive]
pub enum ArticulationJointKind {
    /// All axes are locked.
    #[default]
    Fixed,
    /// Exactly one angular axis is limited or free.
    Revolute,
    /// Exactly one linear axis is limited or free.
    Prismatic,
    /// One or more angular axes are limited or free.
    Spherical,
}

/// Friction that resists motion on an articulation joint axis.
///
/// Efforts are forces on linear axes and torques on angular ones.
#[derive(Reflect, Debug, Default, Clone, Copy, PartialEq)]
#[reflect(Default, Debug, PartialEq)]
pub struct JointFriction {
    /// Effort below which a resting axis does not start to move.
    pub static_effort: f32,
    /// Effort that opposes a moving axis. At most `static_effort`.
    pub dynamic_effort: f32,
    /// Effort per unit of axis velocity that opposes a moving axis.
    pub viscous_coefficient: f32,
}

/// The frames and degrees of freedom of the link's joint to its parent.
///
/// The per-axis arrays are in X, Y, Z, twist, swing Y and swing Z order, and apply
/// only to axes that are not locked.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq)]
#[component(on_discard = mark_topology)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct ArticulationJoint {
    /// Kind of joint.
    pub kind: ArticulationJointKind,
    /// Joint frame in the parent link's coordinates, without scale.
    pub parent_frame: Isometry3d,
    /// Joint frame in this link's coordinates, without scale.
    pub child_frame: Isometry3d,
    /// Motion for X, Y, Z, twist, swing Y and swing Z. Articulation limits are always
    /// hard: a limit with a spring is an error.
    pub motion: [D6Motion; 6],
    /// Extra inertia of each axis, which stabilizes light links driven by strong
    /// drives. Zero by default.
    pub armature: [f32; 6],
    /// Friction of each axis. None by default.
    pub friction: [JointFriction; 6],
    /// Speed limit of each axis, in scene units or radians per second. 100 by
    /// default, as in PhysX.
    pub max_velocity: [f32; 6],
}

impl Default for ArticulationJoint {
    fn default() -> Self {
        Self {
            kind: ArticulationJointKind::default(),
            parent_frame: Isometry3d::IDENTITY,
            child_frame: Isometry3d::IDENTITY,
            motion: [D6Motion::Locked; 6],
            armature: [0.0; 6],
            friction: [JointFriction::default(); 6],
            max_velocity: [100.0; 6],
        }
    }
}

impl ArticulationJoint {
    /// A hinge rotating around the local X axis.
    pub fn revolute() -> Self {
        Self {
            kind: ArticulationJointKind::Revolute,
            ..default()
        }
        .with_motion(D6Axis::Twist, D6Motion::Free)
    }

    /// A slider translating along the local X axis.
    pub fn prismatic() -> Self {
        Self {
            kind: ArticulationJointKind::Prismatic,
            ..default()
        }
        .with_motion(D6Axis::X, D6Motion::Free)
    }

    /// A ball joint with all three angular axes free.
    pub fn spherical() -> Self {
        Self {
            kind: ArticulationJointKind::Spherical,
            motion: [
                D6Motion::Locked,
                D6Motion::Locked,
                D6Motion::Locked,
                D6Motion::Free,
                D6Motion::Free,
                D6Motion::Free,
            ],
            ..default()
        }
    }

    /// Sets the frames relative to the parent and child link.
    pub fn with_frames(mut self, parent_frame: Isometry3d, child_frame: Isometry3d) -> Self {
        self.parent_frame = parent_frame;
        self.child_frame = child_frame;
        self
    }

    /// Sets the allowed motion of the given axis.
    pub fn with_motion(mut self, axis: D6Axis, motion: D6Motion) -> Self {
        self.motion[axis as usize] = motion;
        self
    }

    /// Sets the armature of the given axis.
    pub fn with_armature(mut self, axis: D6Axis, armature: f32) -> Self {
        self.armature[axis as usize] = armature;
        self
    }

    /// Sets the friction of the given axis.
    pub fn with_friction(mut self, axis: D6Axis, friction: JointFriction) -> Self {
        self.friction[axis as usize] = friction;
        self
    }

    /// Sets the speed limit of the given axis.
    pub fn with_max_velocity(mut self, axis: D6Axis, max_velocity: f32) -> Self {
        self.max_velocity[axis as usize] = max_velocity;
        self
    }
}

/// A damped spring drive operating on a single joint coordinate.
#[derive(Reflect, Debug, Clone, Copy, PartialEq)]
#[reflect(Debug, PartialEq)]
pub struct ArticulationDrive {
    /// Spring coefficients and effort limit.
    pub gains: D6Drive,
    /// Target position, in scene units or radians.
    pub position: f32,
    /// Target velocity, in scene units or radians per second.
    pub velocity: f32,
}

/// Drives on an articulation link. Changes take effect without rebuilding the link.
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq)]
#[component(on_discard = mark_drives)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct ArticulationJointDrives(
    /// Drives in X, Y, Z, twist, swing Y and swing Z order.
    pub [Option<ArticulationDrive>; 6],
);

impl ArticulationJointDrives {
    /// Sets the drive of the given axis. That axis must allow motion.
    pub fn with_drive(mut self, axis: D6Axis, drive: ArticulationDrive) -> Self {
        self.0[axis as usize] = Some(drive);
        self
    }
}

/// The measured joint coordinates of a link after the last simulation step.
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq)]
#[reflect(Component, Default, Debug, PartialEq)]
#[non_exhaustive]
pub struct ArticulationJointState {
    /// Positions in X, Y, Z, twist, swing Y and swing Z order.
    pub position: [f32; 6],
    /// Velocities in the same order. Locked axes report zero.
    pub velocity: [f32; 6],
    /// The force the parent link transmitted to this link through the joint, in the
    /// joint's child frame. It includes the drive, limit and friction efforts and
    /// what holds the link against gravity, as a force sensor at the joint would.
    pub force: Vec3,
    /// The torque transmitted in the same way, about the child frame's origin.
    pub torque: Vec3,
}

/// Couples one joint axis of an articulation link to another.
///
/// Spawn it on its own entity. Both links must be child links of the same
/// articulation, and both axes must allow motion. Without compliance, the joint
/// keeps `position_a + gear_ratio * position_b + offset` at zero, so a gear ratio of
/// -1 makes the two axes move together, as in a parallel gripper. With a positive
/// natural frequency and damping ratio, the coupling is a spring instead.
///
/// The joint waits until both links exist. Changing it rebuilds it.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq)]
#[component(on_discard = mark_mimic)]
#[reflect(Component, Debug, PartialEq)]
pub struct ArticulationMimicJoint {
    /// The first link, whose inbound joint is coupled.
    #[entities]
    pub link_a: Entity,
    /// The coupled axis of the first link's joint.
    pub axis_a: D6Axis,
    /// The second link.
    #[entities]
    pub link_b: Entity,
    /// The coupled axis of the second link's joint.
    pub axis_b: D6Axis,
    /// Non-zero ratio between the two axes.
    pub gear_ratio: f32,
    /// Constant term of the coupling, in scene units or radians.
    pub offset: f32,
    /// Oscillation frequency of a compliant coupling, in hertz. Zero for a rigid one.
    pub natural_frequency: f32,
    /// Damping ratio of a compliant coupling. Zero for a rigid one.
    pub damping_ratio: f32,
}

impl ArticulationMimicJoint {
    /// A rigid coupling with no offset.
    pub fn new(
        link_a: Entity,
        axis_a: D6Axis,
        link_b: Entity,
        axis_b: D6Axis,
        gear_ratio: f32,
    ) -> Self {
        Self {
            link_a,
            axis_a,
            link_b,
            axis_b,
            gear_ratio,
            offset: 0.0,
            natural_frequency: 0.0,
            damping_ratio: 0.0,
        }
    }

    /// Sets the offset.
    pub fn with_offset(mut self, offset: f32) -> Self {
        self.offset = offset;
        self
    }

    /// Makes the coupling a spring with the given natural frequency and damping
    /// ratio. A damping ratio of at least 1 is recommended.
    pub fn with_compliance(mut self, natural_frequency: f32, damping_ratio: f32) -> Self {
        self.natural_frequency = natural_frequency;
        self.damping_ratio = damping_ratio;
        self
    }
}

#[derive(Resource, Debug, Default)]
pub(crate) struct PendingArticulations {
    topology: EntityHashSet,
    drives: EntityHashSet,
    mimics: EntityHashSet,
}

fn mark_mimic(mut world: DeferredWorld, context: HookContext) {
    if let Some(mut pending) = world.get_resource_mut::<PendingArticulations>() {
        pending.mimics.insert(context.entity);
    }
}

pub(crate) fn reconcile_mimic_joints(
    mut commands: Commands,
    mut backend: ResMut<PhysicsBackend>,
    mut pending: ResMut<PendingArticulations>,
    changed: Query<Entity, Changed<ArticulationMimicJoint>>,
    mimics: Query<&ArticulationMimicJoint>,
    errors: Query<(), With<PhysicsError>>,
) {
    pending.mimics.extend(&changed);
    let scene = &mut backend.scene;
    let mut outcomes = Vec::new();
    for entity in std::mem::take(&mut pending.mimics) {
        if let Err(error) = scene.update_mimic(entity, mimics.get(entity).ok().copied()) {
            outcomes.push((entity, Err(MimicError::Backend(error))));
        }
    }
    outcomes.extend(scene.reconcile_mimics());
    for (entity, outcome) in outcomes {
        let Ok(mut entity_commands) = commands.get_entity(entity) else {
            continue;
        };
        let message = match outcome {
            Ok(()) | Err(MimicError::Waiting) => {
                if errors.contains(entity) && mimics.contains(entity) {
                    entity_commands.try_remove::<PhysicsError>();
                }
                continue;
            }
            Err(MimicError::Invalid(reason)) => reason.to_owned(),
            Err(MimicError::Backend(error)) => error.to_string(),
        };
        let message = format!("cannot create the mimic joint: {message}");
        warn!("{entity}: {message}");
        entity_commands.try_insert(PhysicsError { message });
    }
}

fn mark_topology(mut world: DeferredWorld, context: HookContext) {
    if let Some(mut pending) = world.get_resource_mut::<PendingArticulations>() {
        pending.topology.insert(context.entity);
    }
}

fn mark_drives(mut world: DeferredWorld, context: HookContext) {
    if let Some(mut pending) = world.get_resource_mut::<PendingArticulations>() {
        pending.drives.insert(context.entity);
    }
}

pub(crate) fn on_link_discarded(
    event: On<Discard<ArticulationLink>>,
    mut pending: ResMut<PendingArticulations>,
) {
    pending.topology.insert(event.entity);
}

#[derive(SystemParam)]
pub(crate) struct ArticulationTree<'w, 's> {
    roots: Query<'w, 's, (Entity, &'static Articulation)>,
    links: Query<
        'w,
        's,
        (
            &'static ArticulationLink,
            Option<&'static ArticulationJoint>,
        ),
        Without<Articulation>,
    >,
    articulation_children: Query<'w, 's, &'static ArticulationChildren>,
    children: Query<'w, 's, &'static Children>,
    colliders: Query<'w, 's, (), With<Collider>>,
    transforms: TransformTree<'w, 's>,
}

pub(crate) fn reconcile_articulations(
    mut commands: Commands,
    mut backend: ResMut<PhysicsBackend>,
    mut pending: ResMut<PendingArticulations>,
    mut bodies: ResMut<PendingChanges>,
    changed: Query<
        Entity,
        Or<(
            Changed<Articulation>,
            Changed<ArticulationLink>,
            Changed<ArticulationJoint>,
            (With<Articulation>, With<PhysicsError>, Changed<Transform>),
        )>,
    >,
    tree: ArticulationTree,
    mut previous_errors: Local<EntityHashSet>,
) {
    let mut changed_actors = std::mem::take(&mut pending.topology);
    changed_actors.extend(&changed);
    if changed_actors.is_empty() {
        return;
    }
    let mut desired = EntityHashMap::default();
    let mut errors = EntityHashMap::default();
    for (root, config) in &tree.roots {
        let Some(root_pose) = world_transform(root, &tree.transforms)
            .map(|world| pose(&world))
            .filter(|pose| valid_frame(*pose))
        else {
            errors.insert(root, "its root pose is invalid".to_owned());
            continue;
        };
        let mut nodes = vec![ArticulationNode {
            entity: root,
            parent: None,
        }];
        let mut i = 0;
        while let Some(node) = nodes.get(i) {
            let parent = node.entity;
            i += 1;
            let Ok(children) = tree.articulation_children.get(parent) else {
                continue;
            };
            for &child in &children.0 {
                let Ok((ArticulationLink(actual_parent), joint)) = tree.links.get(child) else {
                    continue;
                };
                if *actual_parent != parent {
                    continue;
                }
                let Some(joint) = joint else {
                    continue;
                };
                if !valid_frame(joint.parent_frame) || !valid_frame(joint.child_frame) {
                    errors.insert(child, "its joint frames are invalid".to_owned());
                    continue;
                }
                nodes.push(ArticulationNode {
                    entity: child,
                    parent: Some((parent, *joint)),
                });
            }
        }
        desired.insert(
            root,
            DesiredArticulation {
                config: *config,
                root_pose,
                nodes,
            },
        );
    }

    let changes = backend.scene.reconcile_articulation_trees(&desired);
    for (entity, error) in changes.failures {
        errors.insert(entity, error.to_string());
    }
    for collider in changes.detached_colliders {
        bodies.mark_collider(collider);
    }
    changed_actors.extend(changes.changed_actors);
    for entity in changed_actors {
        bodies.mark_articulation_body(entity);
        pending.drives.insert(entity);
        if let Ok(mut entity_commands) = commands.get_entity(entity) {
            entity_commands.try_remove::<ArticulationJointState>();
        }
        for child in std::iter::once(entity).chain(tree.children.iter_descendants(entity)) {
            if tree.colliders.contains(child) {
                bodies.mark_collider(child);
            }
        }
    }
    for entity in previous_errors.drain() {
        if !errors.contains_key(&entity)
            && let Ok(mut entity_commands) = commands.get_entity(entity)
        {
            entity_commands.try_remove::<PhysicsError>();
        }
    }
    for (entity, error) in errors {
        if let Ok(mut commands) = commands.get_entity(entity) {
            let message = format!("cannot create articulation link: {error}");
            warn!("{entity}: {message}");
            commands.try_insert(PhysicsError { message });
            previous_errors.insert(entity);
        }
    }
}

pub(crate) fn write_articulation_drives(
    mut commands: Commands,
    mut backend: ResMut<PhysicsBackend>,
    mut pending: ResMut<PendingArticulations>,
    changed: Query<Entity, Changed<ArticulationJointDrives>>,
    drives: Query<&ArticulationJointDrives>,
    mut invalid: Local<EntityHashSet>,
) {
    pending.drives.extend(&changed);
    for entity in pending.drives.drain() {
        if !backend.scene.is_child_articulation_link(entity) {
            invalid.remove(&entity);
            continue;
        }
        let drives = drives.get(entity).copied().unwrap_or_default();
        match backend.scene.set_articulation_drives(entity, &drives) {
            Err(error) => {
                let message = format!("cannot set articulation drives: {error}");
                warn!("{entity}: {message}");
                commands.entity(entity).try_insert(PhysicsError { message });
                invalid.insert(entity);
            }
            Ok(()) if invalid.remove(&entity) => {
                commands.entity(entity).try_remove::<PhysicsError>();
            }
            Ok(()) => {}
        }
    }
}

pub(crate) fn read_articulation_states(
    mut commands: Commands,
    mut backend: ResMut<PhysicsBackend>,
    stats: Res<PhysicsStats>,
    mut step: Local<u64>,
    mut states: Query<&mut ArticulationJointState>,
) {
    if *step == stats.steps {
        return;
    }
    *step = stats.steps;
    for &(entity, state) in backend.scene.articulation_joint_states() {
        if let Ok(mut current) = states.get_mut(entity) {
            current.set_if_neq(state);
        } else if let Ok(mut entity) = commands.get_entity(entity) {
            entity.try_insert(state);
        }
    }
}
