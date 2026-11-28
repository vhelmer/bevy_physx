//! Moves data between the ECS and the backend.
//!
//! - **Lifecycle** (`Prepare`): component hooks, observers and change filters mark
//!   entities as dirty; [`apply_pending_changes`] reconciles the backend with the
//!   current ECS state of exactly those entities. Despawn, removal, type changes and
//!   re-parenting all take that path (ADR 0002, ADR 0005).
//! - **Writes** (`WriteBackend`): [`write_user_changes`] pushes poses and velocities
//!   that changed after the last read-back, so physics never re-reads its own writes
//!   (ADR 0003).
//! - **Reads** (`ReadBackend`): [`read_active_bodies`] copies the state of the bodies
//!   that moved during the step.

use bevy::ecs::change_detection::Tick;
use bevy::ecs::entity::{EntityHashMap, EntityHashSet};
use bevy::ecs::lifecycle::HookContext;
use bevy::ecs::system::{SystemChangeTick, SystemParam};
use bevy::ecs::world::DeferredWorld;
use bevy::math::Isometry3d;
use bevy::prelude::*;

use crate::backend::ActiveBody;
use crate::collider::{ColliderOf, PhysicsError, shape_desc};
use crate::{
    AngularVelocity, Collider, ColliderDensity, DefaultMaterial, LinearVelocity, PhysicsBackend,
    PhysicsMaterial, PhysicsStats, RigidBody,
};

/// Entities whose physics objects must be reconciled in the next `Prepare`.
#[derive(Resource, Debug, Default)]
pub(crate) struct PendingChanges {
    bodies: EntityHashSet,
    colliders: EntityHashSet,
    /// Entities whose [`PhysicsMaterial`] was removed or replaced.
    materials: EntityHashSet,
    /// Entities whose parent changed.
    hierarchy: EntityHashSet,
}

/// Change tick of the last read-back. Component changes after it were made by users.
#[derive(Resource, Debug, Clone, Copy)]
pub(crate) struct LastReadback(Tick);

impl Default for LastReadback {
    fn default() -> Self {
        Self(Tick::new(0))
    }
}

// --- Change capture --------------------------------------------------------------
//
// Hooks see removal, replacement and despawn, which change filters cannot. Inserts and
// in-place mutations are picked up by change filters in `apply_pending_changes`.

fn mark(
    mut world: DeferredWorld,
    entity: Entity,
    f: fn(&mut PendingChanges) -> &mut EntityHashSet,
) {
    // The resource is missing if the plugin is not added; then there is nothing to do.
    if let Some(mut pending) = world.get_resource_mut::<PendingChanges>() {
        f(&mut pending).insert(entity);
    }
}

pub(crate) fn mark_body(world: DeferredWorld, ctx: HookContext) {
    mark(world, ctx.entity, |p| &mut p.bodies);
}

pub(crate) fn mark_collider(world: DeferredWorld, ctx: HookContext) {
    mark(world, ctx.entity, |p| &mut p.colliders);
}

pub(crate) fn mark_material(world: DeferredWorld, ctx: HookContext) {
    mark(world, ctx.entity, |p| &mut p.materials);
}

pub(crate) fn on_parent_inserted(event: On<Insert<ChildOf>>, mut pending: ResMut<PendingChanges>) {
    pending.hierarchy.insert(event.entity);
}

pub(crate) fn on_parent_discarded(
    event: On<Discard<ChildOf>>,
    mut pending: ResMut<PendingChanges>,
) {
    pending.hierarchy.insert(event.entity);
}

// --- Transform helpers -----------------------------------------------------------

type TransformTree<'w, 's> = Query<'w, 's, (&'static Transform, Option<&'static ChildOf>)>;

/// World transform of `entity` from its own and its ancestors' [`Transform`]s.
///
/// Unlike [`GlobalTransform`], which Bevy updates in `PostUpdate`, this is current
/// for entities spawned or moved earlier in the same frame.
fn world_transform(entity: Entity, tree: &TransformTree) -> Option<GlobalTransform> {
    let (transform, mut parent) = tree.get(entity).ok()?;
    let mut world = GlobalTransform::from(*transform);
    while let Some(child_of) = parent {
        let Ok((transform, next)) = tree.get(child_of.parent()) else {
            break;
        };
        world = GlobalTransform::from(*transform) * world;
        parent = next;
    }
    Some(world)
}

fn pose(world: &GlobalTransform) -> Isometry3d {
    let (_, rotation, translation) = world.to_scale_rotation_translation();
    Isometry3d::new(translation, rotation)
}

// --- Prepare ---------------------------------------------------------------------

/// Change filters that mark entities dirty.
#[derive(SystemParam)]
pub(crate) struct ChangeFilters<'w, 's> {
    bodies: Query<'w, 's, Entity, Changed<RigidBody>>,
    colliders: Query<
        'w,
        's,
        Entity,
        (
            With<Collider>,
            Or<(
                Changed<Collider>,
                Changed<ColliderDensity>,
                Changed<PhysicsMaterial>,
            )>,
        ),
    >,
    body_materials: Query<'w, 's, Entity, (With<RigidBody>, Changed<PhysicsMaterial>)>,
    failed_bodies: Query<'w, 's, Entity, (With<RigidBody>, With<PhysicsError>, Changed<Transform>)>,
    collider_transforms:
        Query<'w, 's, (Entity, Ref<'static, Transform>), (With<Collider>, Changed<Transform>)>,
    default_material: Res<'w, DefaultMaterial>,
    last_readback: Res<'w, LastReadback>,
    ticks: SystemChangeTick,
}

/// Read-only views of the ECS state that the reconciliation works from.
#[derive(SystemParam)]
pub(crate) struct EcsState<'w, 's> {
    bodies: Query<'w, 's, &'static RigidBody>,
    colliders: Query<'w, 's, (&'static Collider, Option<&'static ColliderDensity>)>,
    collider_entities: Query<'w, 's, Entity, With<Collider>>,
    materials: Query<'w, 's, &'static PhysicsMaterial>,
    errors: Query<'w, 's, (), With<PhysicsError>>,
    tree: TransformTree<'w, 's>,
    children: Query<'w, 's, &'static Children>,
    default_material: Res<'w, DefaultMaterial>,
}

impl EcsState<'_, '_> {
    /// The entity whose body `collider` belongs to: itself or its nearest ancestor
    /// with a [`RigidBody`].
    fn body_of_collider(&self, collider: Entity) -> Option<Entity> {
        let mut current = Some(collider);
        while let Some(entity) = current {
            if self.bodies.contains(entity) {
                return Some(entity);
            }
            current = self
                .tree
                .get(entity)
                .ok()
                .and_then(|(_, p)| p.map(ChildOf::parent));
        }
        None
    }

    fn material(&self, collider: Entity, body: Entity) -> PhysicsMaterial {
        self.materials
            .get(collider)
            .or_else(|_| self.materials.get(body))
            .copied()
            .unwrap_or(self.default_material.0)
    }

    /// `entity` and its descendants.
    fn subtree(&self, entity: Entity) -> impl Iterator<Item = Entity> + '_ {
        std::iter::once(entity).chain(self.children.iter_descendants(entity))
    }
}

/// Component updates decided during reconciliation, applied at its end.
#[derive(Default)]
struct Outcomes(Vec<(Entity, Outcome)>);

enum Outcome {
    Error(String),
    Ok,
    Attached(Entity),
    /// The collider is gone; its error is cleared unless the entity is also a body,
    /// which may have an error of its own.
    ColliderRemoved {
        clear_error: bool,
    },
}

impl Outcomes {
    fn error(&mut self, entity: Entity, message: String) {
        warn!("{entity}: {message}");
        self.0.push((entity, Outcome::Error(message)));
    }

    fn ok(&mut self, entity: Entity) {
        self.0.push((entity, Outcome::Ok));
    }

    fn apply(self, commands: &mut Commands, errors: &Query<(), With<PhysicsError>>) {
        for (entity, outcome) in self.0 {
            let Ok(mut e) = commands.get_entity(entity) else {
                continue;
            };
            match outcome {
                Outcome::Error(message) => {
                    e.try_insert(PhysicsError { message });
                }
                Outcome::Ok => {
                    if errors.contains(entity) {
                        e.try_remove::<PhysicsError>();
                    }
                }
                Outcome::Attached(body) => {
                    e.try_insert(ColliderOf { body });
                    if errors.contains(entity) {
                        e.try_remove::<PhysicsError>();
                    }
                }
                Outcome::ColliderRemoved { clear_error } => {
                    e.try_remove::<ColliderOf>();
                    if clear_error {
                        e.try_remove::<PhysicsError>();
                    }
                }
            }
        }
    }
}

/// Creates, rebuilds and releases physics objects for every dirty entity.
pub(crate) fn apply_pending_changes(
    mut commands: Commands,
    mut pending: ResMut<PendingChanges>,
    mut backend: ResMut<PhysicsBackend>,
    changes: ChangeFilters,
    ecs: EcsState,
    // World scale each collider was built with, to notice scale changes.
    mut built_scale: Local<EntityHashMap<Vec3>>,
) {
    let mut pending = std::mem::take(&mut *pending);
    let scene = &mut backend.scene;

    // Collect dirty entities.
    pending.bodies.extend(&changes.bodies);
    pending.bodies.extend(&changes.failed_bodies);
    pending.colliders.extend(&changes.colliders);
    for entity in pending
        .materials
        .iter()
        .copied()
        .chain(&changes.body_materials)
    {
        pending.colliders.extend(scene.colliders_of(entity));
        if ecs.colliders.contains(entity) {
            pending.colliders.insert(entity);
        }
    }
    if changes.default_material.is_changed() && !changes.default_material.is_added() {
        pending.colliders.extend(ecs.collider_entities.iter());
    }
    let this_run = changes.ticks.this_run();
    for (entity, transform) in &changes.collider_transforms {
        if !transform
            .last_changed()
            .is_newer_than(changes.last_readback.0, this_run)
        {
            continue;
        }
        // A collider on its body's own entity moves with the body; only its scale
        // matters. Any other collider changed its pose relative to the body.
        let on_body = scene.shape_body(entity) == Some(entity) && !scene.is_implicit(entity);
        let rescaled = world_transform(entity, &ecs.tree)
            .map(|w| w.to_scale_rotation_translation().0)
            != built_scale.get(&entity).copied();
        if !on_body || rescaled {
            pending.colliders.insert(entity);
        }
    }
    for entity in std::mem::take(&mut pending.hierarchy) {
        for e in ecs.subtree(entity) {
            if ecs.bodies.contains(e) {
                pending.bodies.insert(e);
            }
            if ecs.colliders.contains(e) {
                pending.colliders.insert(e);
            }
        }
    }

    let mut outcomes = Outcomes::default();
    let mut mass_dirty = EntityHashSet::default();

    // Bodies first, so colliders find the body they belong to.
    for entity in std::mem::take(&mut pending.bodies) {
        let desired = ecs.bodies.get(entity).ok().copied();
        let current = scene.body_kind(entity);
        let implicit = scene.is_implicit(entity);
        match (current, desired) {
            (None, None) => {}
            (Some(_), None) => {
                if !implicit {
                    pending.colliders.extend(scene.release_body(entity));
                }
            }
            (Some(current), Some(kind)) if !implicit => {
                if current != kind {
                    match scene.set_body_kind(entity, kind) {
                        Ok(detached) => pending.colliders.extend(detached),
                        Err(e) => outcomes.error(entity, format!("cannot change body type: {e}")),
                    }
                    mass_dirty.insert(entity);
                    // Shapes that were invalid for the old type may be valid now.
                    pending
                        .colliders
                        .extend(ecs.subtree(entity).filter(|&e| ecs.colliders.contains(e)));
                }
                // Re-parenting moves the body even though its `Transform` did not change.
                if let Some(world) = world_transform(entity, &ecs.tree)
                    && let Err(e) = scene.set_pose(entity, pose(&world))
                {
                    outcomes.error(entity, format!("cannot move the body: {e}"));
                }
            }
            (_, Some(kind)) => {
                // Either no body yet, or an implicit static one that a real body replaces.
                pending.colliders.extend(scene.release_body(entity));
                let world = world_transform(entity, &ecs.tree).unwrap_or_default();
                match scene.create_body(entity, kind, pose(&world), false) {
                    Ok(()) => {
                        outcomes.ok(entity);
                        mass_dirty.insert(entity);
                        // Colliders below may now belong to this body.
                        pending
                            .colliders
                            .extend(ecs.subtree(entity).filter(|&e| ecs.colliders.contains(e)));
                    }
                    Err(e) => outcomes.error(
                        entity,
                        format!("cannot create the rigid body (is its transform finite?): {e}"),
                    ),
                }
            }
        }
    }

    for collider in std::mem::take(&mut pending.colliders) {
        if let Some(old) = scene.detach_shape(collider) {
            mass_dirty.insert(old);
        }
        let Ok((shape, density)) = ecs.colliders.get(collider) else {
            // The collider is gone.
            if scene.is_implicit(collider) {
                scene.release_body(collider);
            }
            built_scale.remove(&collider);
            let clear_error = !ecs.bodies.contains(collider);
            outcomes
                .0
                .push((collider, Outcome::ColliderRemoved { clear_error }));
            continue;
        };
        let Some(collider_world) = world_transform(collider, &ecs.tree) else {
            continue;
        };

        let body = match ecs.body_of_collider(collider) {
            Some(body) => {
                if scene.is_implicit(collider) {
                    scene.release_body(collider);
                }
                if scene.body_kind(body).is_none() {
                    outcomes.error(collider, "its rigid body could not be created".into());
                    continue;
                }
                body
            }
            None => {
                // No body anywhere above: the collider is its own static body.
                if scene.body_kind(collider).is_none() {
                    let pose = pose(&collider_world);
                    if let Err(e) = scene.create_body(collider, RigidBody::Static, pose, true) {
                        outcomes.error(collider, format!("cannot create a static body: {e}"));
                        continue;
                    }
                } else if let Err(e) = scene.set_pose(collider, pose(&collider_world)) {
                    outcomes.error(collider, format!("cannot move the static body: {e}"));
                }
                collider
            }
        };

        let body_pose = if body == collider {
            pose(&collider_world)
        } else {
            world_transform(body, &ecs.tree).map_or(Isometry3d::IDENTITY, |w| pose(&w))
        };
        let kind = scene.body_kind(body).unwrap_or_default();
        let result = shape_desc(
            shape,
            &collider_world,
            body_pose,
            kind,
            ecs.material(collider, body),
            density.copied().unwrap_or_default().0,
        )
        .and_then(|(desc, warning)| {
            if let Some(warning) = warning {
                warn!("{collider}: {warning}");
            }
            scene
                .attach_shape(collider, body, &desc)
                .map_err(|e| format!("PhysX rejected the shape: {e}"))
        });
        match result {
            Ok(()) => {
                mass_dirty.insert(body);
                built_scale.insert(collider, collider_world.to_scale_rotation_translation().0);
                outcomes.0.push((collider, Outcome::Attached(body)));
            }
            Err(message) => {
                built_scale.remove(&collider);
                outcomes.error(collider, message);
            }
        }
    }

    for body in mass_dirty {
        if scene
            .body_kind(body)
            .is_some_and(|k| k != RigidBody::Static)
            && let Err(e) = scene.update_mass(body)
        {
            outcomes.error(body, format!("cannot compute mass: {e}"));
        }
    }

    outcomes.apply(&mut commands, &ecs.errors);
}

// --- WriteBackend ----------------------------------------------------------------

/// Pushes poses and velocities that users changed since the last read-back.
pub(crate) fn write_user_changes(
    mut backend: ResMut<PhysicsBackend>,
    last_readback: Res<LastReadback>,
    ticks: SystemChangeTick,
    poses: Query<(Entity, Ref<Transform>), (With<RigidBody>, Changed<Transform>)>,
    velocities: Query<
        (
            Entity,
            Ref<LinearVelocity>,
            Ref<AngularVelocity>,
            &RigidBody,
        ),
        Or<(Changed<LinearVelocity>, Changed<AngularVelocity>)>,
    >,
    tree: TransformTree,
) {
    let scene = &mut backend.scene;
    let user_changed = |tick: Tick| tick.is_newer_than(last_readback.0, ticks.this_run());

    for (entity, transform) in &poses {
        if !user_changed(transform.last_changed()) || scene.is_implicit(entity) {
            continue;
        }
        if scene.body_kind(entity).is_none() {
            continue;
        }
        if let Some(world) = world_transform(entity, &tree)
            && let Err(e) = scene.set_pose(entity, pose(&world))
        {
            warn!("{entity}: ignoring invalid transform: {e}");
        }
    }

    for (entity, linear, angular, kind) in &velocities {
        if *kind != RigidBody::Dynamic
            || scene.body_kind(entity) != Some(RigidBody::Dynamic)
            || !(user_changed(linear.last_changed()) || user_changed(angular.last_changed()))
        {
            continue;
        }
        if let Err(e) = scene.set_velocities(entity, linear.0, angular.0) {
            warn!("{entity}: ignoring invalid velocity: {e}");
        }
    }
}

// --- ReadBackend -----------------------------------------------------------------

type BodyState<'a> = (
    &'a mut Transform,
    &'a RigidBody,
    &'a mut LinearVelocity,
    &'a mut AngularVelocity,
);

/// Writes the state of the bodies that moved during the last step.
pub(crate) fn read_active_bodies(
    mut backend: ResMut<PhysicsBackend>,
    mut last_readback: ResMut<LastReadback>,
    mut stats: ResMut<PhysicsStats>,
    ticks: SystemChangeTick,
    mut queries: ParamSet<(TransformTree, Query<BodyState>)>,
    mut active: Local<Vec<(ActiveBody, Option<GlobalTransform>)>>,
) {
    active.clear();
    {
        let tree = queries.p0();
        active.extend(backend.scene.active_bodies().iter().map(|body| {
            // Bodies with a parent store their pose relative to it.
            let parent = tree
                .get(body.entity)
                .ok()
                .and_then(|(_, p)| p)
                .and_then(|p| world_transform(p.parent(), &tree));
            (*body, parent)
        }));
    }
    stats.active_bodies = active.len() as u32;

    let mut bodies = queries.p1();
    for (body, parent) in active.drain(..) {
        let Ok((mut transform, kind, mut linear, mut angular)) = bodies.get_mut(body.entity) else {
            continue;
        };
        let mut new = Transform {
            translation: body.pose.translation.into(),
            rotation: body.pose.rotation,
            scale: transform.scale,
        };
        if let Some(parent) = parent {
            let local = GlobalTransform::from(Transform {
                scale: Vec3::ONE,
                ..new
            })
            .reparented_to(&parent);
            new.translation = local.translation;
            new.rotation = local.rotation;
        }
        transform.set_if_neq(new);
        if *kind == RigidBody::Dynamic {
            linear.set_if_neq(LinearVelocity(body.linear_velocity));
            angular.set_if_neq(AngularVelocity(body.angular_velocity));
        }
    }
    last_readback.0 = ticks.this_run();
}
