//! Articulation ownership and reconciliation. Each articulation owns its native links,
//! while the scene's body map indexes them for colliders and simulation read-back.

use super::*;
use crate::{
    Articulation, ArticulationJoint, ArticulationJointDrives, ArticulationJointKind,
    ArticulationJointState, ArticulationMimicJoint,
};

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct ArticulationNode {
    pub entity: Entity,
    pub parent: Option<(Entity, ArticulationJoint)>,
}

#[derive(Debug)]
pub(crate) struct DesiredArticulation {
    pub config: Articulation,
    pub root_pose: Isometry3d,
    /// Parents precede their children.
    pub nodes: Vec<ArticulationNode>,
}

#[derive(Debug)]
pub(super) struct NativeArticulation {
    raw: NonNull<sys::BpxArticulation>,
    config: Articulation,
    active: bool,
    /// In creation order, so reversed iteration visits children first.
    nodes: Vec<ArticulationNode>,
}

#[derive(Debug)]
pub(crate) struct Mimic {
    config: ArticulationMimicJoint,
    /// The native joint and the root of the articulation that owns it.
    native: Option<(Entity, NonNull<sys::BpxArticulationMimic>)>,
}

/// Why a mimic joint does not exist.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum MimicError {
    /// A link is not, or not yet, part of an articulation.
    Waiting,
    Invalid(&'static str),
    Backend(BackendError),
}

#[derive(Default, Debug)]
pub(crate) struct ArticulationChanges {
    pub changed_actors: Vec<Entity>,
    pub detached_colliders: Vec<Entity>,
    pub failures: Vec<(Entity, BackendError)>,
}

impl Scene {
    pub(crate) fn articulation_owner(&self, entity: Entity) -> Option<Entity> {
        self.bodies.get(&entity)?.articulation
    }

    pub(crate) fn is_child_articulation_link(&self, entity: Entity) -> bool {
        self.articulation_owner(entity)
            .is_some_and(|root| root != entity)
    }

    pub(crate) fn reconcile_articulation_trees(
        &mut self,
        desired: &EntityHashMap<DesiredArticulation>,
    ) -> ArticulationChanges {
        use bevy::platform::collections::hash_map::Entry;

        let mut changes = ArticulationChanges::default();
        let mut current = std::mem::take(&mut self.articulations);

        // Prune every tree before adding anything. A reparented entity can move
        // between roots, and must release its old actor before acquiring a new one.
        current.retain(|root, entry| {
            if let Some(tree) = desired.get(root)
                && tree.config == entry.config
            {
                match self.prune_articulation(*root, entry, &tree.nodes, &mut changes) {
                    Ok(()) => return true,
                    Err(error) => changes.failures.push((*root, error)),
                }
            }
            self.release_articulation(*root, entry, &mut changes);
            false
        });

        for (&root, tree) in desired {
            let entry = match current.entry(root) {
                Entry::Occupied(entry) => entry.into_mut(),
                Entry::Vacant(entry) => match self.create_articulation(tree.config) {
                    Ok(articulation) => entry.insert(articulation),
                    Err(error) => {
                        changes.failures.push((root, error));
                        continue;
                    }
                },
            };
            if let Err(error) = self.extend_articulation(root, entry, tree, &mut changes) {
                changes.failures.push((root, error));
                self.release_articulation(root, entry, &mut changes);
                current.remove(&root);
            }
        }
        self.articulations = current;
        if !changes.changed_actors.is_empty() {
            // New links may complete waiting mimic joints.
            let waiting = self.mimics.iter().filter(|(_, m)| m.native.is_none());
            self.dirty_mimics.extend(waiting.map(|(&entity, _)| entity));
        }
        changes
    }

    fn create_articulation(
        &mut self,
        config: Articulation,
    ) -> Result<NativeArticulation, BackendError> {
        let mut raw = ptr::null_mut();
        // SAFETY: the scene is exclusively borrowed and the out-pointer is valid.
        BackendError::check(unsafe {
            sys::bpx_articulation_create(
                self.raw.as_ptr(),
                config.fixed_base,
                config.self_collision,
                &mut raw,
            )
        })?;
        Ok(NativeArticulation {
            raw: NonNull::new(raw).ok_or(BackendError::CreationFailed)?,
            config,
            active: false,
            nodes: Vec::new(),
        })
    }

    fn set_articulation_active(
        &mut self,
        entry: &mut NativeArticulation,
        active: bool,
    ) -> Result<(), BackendError> {
        set_active(self.raw, entry, active)
    }

    /// Releases the mimic joints of an inactive articulation before a topology
    /// edit, and marks them for recreation.
    fn release_mimics_of(&mut self, root: Entity) -> Result<(), BackendError> {
        for (&entity, mimic) in &mut self.mimics {
            if let Some((owner, raw)) = mimic.native
                && owner == root
            {
                // SAFETY: the mimic joint belongs to this scene's articulation, which
                // the caller removed from the scene.
                BackendError::check(unsafe { sys::bpx_articulation_mimic_release(raw.as_ptr()) })?;
                mimic.native = None;
                self.dirty_mimics.insert(entity);
            }
        }
        Ok(())
    }

    /// Replaces the mimic joint of `entity`, or removes it for `None`.
    pub(crate) fn update_mimic(
        &mut self,
        entity: Entity,
        config: Option<ArticulationMimicJoint>,
    ) -> Result<(), BackendError> {
        if let Some(Mimic {
            native: Some((root, raw)),
            ..
        }) = self.mimics.remove(&entity)
            && let Some(entry) = self.articulations.get_mut(&root)
        {
            set_active(self.raw, entry, false)?;
            // SAFETY: the mimic joint belongs to this inactive articulation.
            let released =
                BackendError::check(unsafe { sys::bpx_articulation_mimic_release(raw.as_ptr()) });
            set_active(self.raw, entry, true)?;
            released?;
        }
        match config {
            Some(config) => {
                self.mimics.insert(
                    entity,
                    Mimic {
                        config,
                        native: None,
                    },
                );
                self.dirty_mimics.insert(entity);
            }
            None => {
                self.dirty_mimics.remove(&entity);
            }
        }
        Ok(())
    }

    /// Creates the dirty mimic joints whose links exist. Returns the outcome for
    /// each of them.
    pub(crate) fn reconcile_mimics(&mut self) -> Vec<(Entity, Result<(), MimicError>)> {
        let mut outcomes = Vec::new();
        let mut reactivate = EntityHashSet::default();
        for entity in std::mem::take(&mut self.dirty_mimics) {
            let Some(mimic) = self.mimics.get(&entity) else {
                continue;
            };
            let result = self.create_mimic(entity, mimic.config, &mut reactivate);
            outcomes.push((entity, result));
        }
        for root in reactivate {
            if let Some(entry) = self.articulations.get_mut(&root)
                && let Err(error) = set_active(self.raw, entry, true)
            {
                outcomes.push((root, Err(MimicError::Backend(error))));
            }
        }
        outcomes
    }

    fn create_mimic(
        &mut self,
        entity: Entity,
        config: ArticulationMimicJoint,
        reactivate: &mut EntityHashSet,
    ) -> Result<(), MimicError> {
        let links = [config.link_a, config.link_b];
        let [root_a, root_b] = links.map(|link| self.articulation_owner(link));
        let (Some(root), Some(root_b)) = (root_a, root_b) else {
            return Err(MimicError::Waiting);
        };
        if root != root_b {
            return Err(MimicError::Invalid(
                "its links belong to different articulations",
            ));
        }
        if links.contains(&root) {
            return Err(MimicError::Invalid(
                "the articulation root has no joint to couple",
            ));
        }
        let [link_a, link_b] = links.map(|link| self.bodies[&link].raw.as_ptr());
        let entry = self
            .articulations
            .get_mut(&root)
            .ok_or(MimicError::Backend(BackendError::InvalidArgument))?;
        set_active(self.raw, entry, false).map_err(MimicError::Backend)?;
        reactivate.insert(root);
        let desc = sys::BpxArticulationMimicDesc {
            link_a,
            axis_a: config.axis_a as u32,
            link_b,
            axis_b: config.axis_b as u32,
            gear_ratio: config.gear_ratio,
            offset: config.offset,
            natural_frequency: config.natural_frequency,
            damping_ratio: config.damping_ratio,
        };
        let mut raw = ptr::null_mut();
        // SAFETY: the articulation is owned here and off-scene, both links are its
        // live child links, and the descriptor and out-pointer outlive the call.
        BackendError::check(unsafe {
            sys::bpx_articulation_mimic_create(entry.raw.as_ptr(), &desc, &mut raw)
        })
        .map_err(MimicError::Backend)?;
        let raw = NonNull::new(raw).ok_or(MimicError::Backend(BackendError::CreationFailed))?;
        if let Some(mimic) = self.mimics.get_mut(&entity) {
            mimic.native = Some((root, raw));
        }
        Ok(())
    }

    fn prune_articulation(
        &mut self,
        root: Entity,
        entry: &mut NativeArticulation,
        desired: &[ArticulationNode],
        changes: &mut ArticulationChanges,
    ) -> Result<(), BackendError> {
        let desired: EntityHashMap<_> = desired.iter().map(|node| (node.entity, node)).collect();
        let mut removed = EntityHashSet::default();
        for node in &entry.nodes {
            if desired.get(&node.entity).copied() != Some(node)
                || node
                    .parent
                    .is_some_and(|(parent, _)| removed.contains(&parent))
            {
                removed.insert(node.entity);
            }
        }
        if removed.is_empty() {
            return Ok(());
        }
        self.set_articulation_active(entry, false)?;
        self.release_mimics_of(root)?;
        for node in entry
            .nodes
            .iter()
            .rev()
            .filter(|node| removed.contains(&node.entity))
        {
            let raw = self
                .remove_articulation_body(node.entity, changes)
                .ok_or(BackendError::InvalidArgument)?;
            // SAFETY: the handle came from this articulation, which is off-scene.
            // In reverse creation order, all of a removed link's children are gone.
            BackendError::check(unsafe { sys::bpx_articulation_link_release(raw.as_ptr()) })?;
        }
        entry.nodes.retain(|node| !removed.contains(&node.entity));
        Ok(())
    }

    fn extend_articulation(
        &mut self,
        root: Entity,
        entry: &mut NativeArticulation,
        tree: &DesiredArticulation,
        changes: &mut ArticulationChanges,
    ) -> Result<(), BackendError> {
        for &node in &tree.nodes {
            if self.articulation_owner(node.entity) == Some(root) {
                continue;
            }
            let parent = if let Some((parent, _)) = node.parent {
                let Some(parent) = self
                    .bodies
                    .get(&parent)
                    .filter(|body| body.articulation == Some(root))
                else {
                    continue;
                };
                parent.raw.as_ptr()
            } else {
                ptr::null_mut()
            };
            self.set_articulation_active(entry, false)?;
            self.release_mimics_of(root)?;
            match self.create_articulation_link(root, entry, node, parent, tree.root_pose, changes)
            {
                Ok(()) => entry.nodes.push(node),
                Err(error) if node.entity == root => return Err(error),
                Err(error) => changes.failures.push((node.entity, error)),
            }
        }
        self.set_articulation_active(entry, true)
    }

    fn create_articulation_link(
        &mut self,
        root: Entity,
        entry: &NativeArticulation,
        node: ArticulationNode,
        parent: *mut sys::BpxActor,
        root_pose: Isometry3d,
        changes: &mut ArticulationChanges,
    ) -> Result<(), BackendError> {
        let desired_pose = if node.parent.is_none() {
            root_pose
        } else {
            Isometry3d::IDENTITY
        };
        let joint = node.parent.map(|(_, joint)| joint_descriptor(joint));
        let mut raw = ptr::null_mut();
        // SAFETY: the articulation is inactive, parent is null or its live parent
        // link, and the descriptor and out-pointer stay valid through the call.
        BackendError::check(unsafe {
            sys::bpx_articulation_link_create(
                entry.raw.as_ptr(),
                parent,
                convert::pose(desired_pose),
                node.entity.to_bits(),
                joint.as_ref().map_or(ptr::null(), std::ptr::from_ref),
                &mut raw,
            )
        })?;
        let raw = NonNull::new(raw).ok_or(BackendError::CreationFailed)?;

        // A collider may have had an implicit actor before the link could attach.
        changes
            .detached_colliders
            .extend(self.release_body(node.entity));
        self.bodies.insert(
            node.entity,
            Body {
                raw,
                kind: RigidBody::Dynamic,
                implicit: false,
                colliders: Vec::new(),
                articulation: Some(root),
                disabled: false,
            },
        );
        changes.changed_actors.push(node.entity);
        self.cloth_pins_dirty |= !self.cloths.is_empty();
        Ok(())
    }

    fn remove_articulation_body(
        &mut self,
        entity: Entity,
        changes: &mut ArticulationChanges,
    ) -> Option<NonNull<sys::BpxActor>> {
        self.release_cloth_pins_of(entity);
        let body = self.bodies.get_mut(&entity)?;
        let colliders = std::mem::take(&mut body.colliders);
        for &collider in &colliders {
            self.detach_shape(collider);
        }
        changes.detached_colliders.extend(colliders);
        changes.changed_actors.push(entity);
        self.bodies.remove(&entity).map(|body| body.raw)
    }

    fn release_articulation(
        &mut self,
        root: Entity,
        entry: &mut NativeArticulation,
        changes: &mut ArticulationChanges,
    ) {
        // Releasing the articulation releases its mimic joints.
        for (&entity, mimic) in &mut self.mimics {
            if mimic.native.is_some_and(|(owner, _)| owner == root) {
                mimic.native = None;
                self.dirty_mimics.insert(entity);
            }
        }
        for node in entry.nodes.drain(..) {
            self.remove_articulation_body(node.entity, changes);
        }
        // SAFETY: the articulation and any remaining native links are owned here.
        // Rust no longer holds their actor or shape handles, and the scene is idle.
        unsafe { sys::bpx_articulation_release(entry.raw.as_ptr()) };
    }

    pub(super) fn release_all_articulations(&mut self) {
        let mut changes = ArticulationChanges::default();
        for (root, mut entry) in std::mem::take(&mut self.articulations) {
            self.release_articulation(root, &mut entry, &mut changes);
        }
    }

    pub(crate) fn set_articulation_drives(
        &mut self,
        entity: Entity,
        drives: &ArticulationJointDrives,
    ) -> Result<(), BackendError> {
        if !self.is_child_articulation_link(entity) {
            return Err(BackendError::InvalidArgument);
        }
        let raw = self.dynamic_raw(entity)?;
        let drives = drives.0.map(|drive| {
            drive.map_or_else(sys::BpxArticulationDrive::default, |drive| {
                sys::BpxArticulationDrive {
                    drive: super::super::joint::d6_drive(Some(drive.gains)),
                    position: drive.position,
                    velocity: drive.velocity,
                }
            })
        });
        // SAFETY: the handle is a live child link in this exclusive scene, and
        // drives supplies all six entries for the call.
        BackendError::check(unsafe {
            sys::bpx_articulation_set_drives(raw.as_ptr(), drives.as_ptr())
        })
    }

    pub(crate) fn articulation_joint_states(&mut self) -> &[(Entity, ArticulationJointState)] {
        self.articulation_states.clear();
        for entry in self.articulations.values() {
            if entry.nodes.len() <= 1 {
                continue;
            }
            drain(&mut self.articulation_states_raw, |out, capacity| {
                // SAFETY: the articulation is live in this idle scene and out
                // points to capacity writable state entries.
                unsafe { sys::bpx_articulation_joint_states(entry.raw.as_ptr(), out, capacity) }
            });
            self.articulation_states
                .extend(self.articulation_states_raw.iter().filter_map(|state| {
                    Some((
                        Entity::try_from_bits(state.link)?,
                        ArticulationJointState {
                            position: state.position,
                            velocity: state.velocity,
                            force: convert::to_vec3(state.force),
                            torque: convert::to_vec3(state.torque),
                        },
                    ))
                }));
        }
        &self.articulation_states
    }
}

fn set_active(
    scene: NonNull<sys::BpxScene>,
    entry: &mut NativeArticulation,
    active: bool,
) -> Result<(), BackendError> {
    if active != entry.active {
        // SAFETY: both handles are owned by the scene, which is exclusively
        // borrowed between steps. Only a populated articulation is activated.
        BackendError::check(unsafe {
            sys::bpx_articulation_set_active(scene.as_ptr(), entry.raw.as_ptr(), active)
        })?;
        entry.active = active;
    }
    Ok(())
}

fn joint_descriptor(joint: ArticulationJoint) -> sys::BpxArticulationJointDesc {
    sys::BpxArticulationJointDesc {
        kind: match joint.kind {
            ArticulationJointKind::Fixed => sys::BPX_ARTICULATION_FIXED,
            ArticulationJointKind::Revolute => sys::BPX_ARTICULATION_REVOLUTE,
            ArticulationJointKind::Prismatic => sys::BPX_ARTICULATION_PRISMATIC,
            ArticulationJointKind::Spherical => sys::BPX_ARTICULATION_SPHERICAL,
        },
        parent_frame: convert::pose(joint.parent_frame),
        child_frame: convert::pose(joint.child_frame),
        motion: joint.motion.map(super::super::joint::axis_motion),
        axes: std::array::from_fn(|i| sys::BpxArticulationAxis {
            armature: joint.armature[i],
            max_velocity: joint.max_velocity[i],
            static_friction: joint.friction[i].static_effort,
            dynamic_friction: joint.friction[i].dynamic_effort,
            viscous_friction: joint.friction[i].viscous_coefficient,
        }),
    }
}
