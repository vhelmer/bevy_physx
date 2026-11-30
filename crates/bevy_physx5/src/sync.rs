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
use bevy::math::{Isometry3d, Vec3A};
use bevy::prelude::*;

use bevy::asset::AssetId;

use crate::backend::{
    ActiveBody, BodyProperties, ForceMode, Geometry, MassOverride, ShapeDesc, ShapeFilter,
    ShapeRole,
};
use crate::collider::{
    ColliderDisabled, ColliderOf, ColliderOffsets, ExcludeFromQueries, GeometryError, PhysicsError,
    QueryOnly, Sensor, shape_desc,
};
use crate::contact_rules::{CollisionExclusions, ContactModification};
use crate::dynamics::SpeculativeCcd;
use crate::dynamics::{BodyCommand, BodyCommands};
use crate::events::{CollisionEvents, ReportContacts};
use crate::interpolation::InterpolationState;
use crate::layers::CollisionLayers;
use crate::mesh::{ColliderMesh, MeshCooking};
use crate::{
    AngularDamping, AngularInertia, AngularVelocity, Articulation, ArticulationLink, Ccd,
    CenterOfMass, Collider, ColliderDensity, ColliderMaterials, ComputedMass, ConstantForce,
    ConstantTorque, DefaultMaterial, Gravity, GravityScale, LinearDamping, LinearVelocity,
    LockedAxes, Mass, MaxAngularSpeed, MaxContactImpulse, MaxDepenetrationSpeed, MaxLinearSpeed,
    PhysicsBackend, PhysicsMaterial, PhysicsStats, RigidBody, RigidBodyDisabled, SleepThreshold,
    Sleeping, SolverIterations,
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
    /// Bodies whose mass must be recomputed.
    mass: EntityHashSet,
    /// Bodies whose motion properties must be pushed.
    properties: EntityHashSet,
    /// Colliders whose filtering or event reporting changed.
    filters: EntityHashSet,
    /// Bodies whose [`RigidBodyDisabled`] state must be applied.
    enabled: EntityHashSet,
    /// New dynamic bodies spawned with [`Sleeping`], put to sleep after the user
    /// changes of their first step are written.
    start_asleep: EntityHashSet,
}

impl PendingChanges {
    pub(crate) fn mark_collider(&mut self, entity: Entity) {
        self.colliders.insert(entity);
    }

    pub(crate) fn mark_articulation_body(&mut self, entity: Entity) {
        self.bodies.insert(entity);
        self.mass.insert(entity);
        self.properties.insert(entity);
    }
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

pub(crate) fn mark_mass(world: DeferredWorld, ctx: HookContext) {
    mark(world, ctx.entity, |p| &mut p.mass);
}

pub(crate) fn mark_properties(world: DeferredWorld, ctx: HookContext) {
    mark(world, ctx.entity, |p| &mut p.properties);
}

pub(crate) fn mark_enabled(world: DeferredWorld, ctx: HookContext) {
    mark(world, ctx.entity, |p| &mut p.enabled);
}

pub(crate) fn mark_filter(world: DeferredWorld, ctx: HookContext) {
    mark(world, ctx.entity, |p| &mut p.filters);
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

pub(crate) type TransformTree<'w, 's> =
    Query<'w, 's, (&'static Transform, Option<&'static ChildOf>)>;

/// World transform of `entity` from its own and its ancestors' [`Transform`]s.
///
/// Unlike [`GlobalTransform`], which Bevy updates in `PostUpdate`, this is current
/// for entities spawned or moved earlier in the same frame.
pub(crate) fn world_transform(entity: Entity, tree: &TransformTree) -> Option<GlobalTransform> {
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

pub(crate) fn pose(world: &GlobalTransform) -> Isometry3d {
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
                Changed<ColliderMaterials>,
                Changed<Sensor>,
                Changed<ColliderDisabled>,
                Changed<QueryOnly>,
                Changed<ExcludeFromQueries>,
                Changed<ColliderOffsets>,
            )>,
        ),
    >,
    filters: Query<
        'w,
        's,
        Entity,
        (
            With<Collider>,
            Or<(
                Changed<CollisionLayers>,
                Changed<CollisionEvents>,
                Changed<ReportContacts>,
                Changed<CollisionExclusions>,
                Changed<ContactModification>,
            )>,
        ),
    >,
    body_materials: Query<
        'w,
        's,
        Entity,
        (
            Or<(With<RigidBody>, With<Articulation>, With<ArticulationLink>)>,
            Changed<PhysicsMaterial>,
        ),
    >,
    failed_bodies: Query<'w, 's, Entity, (With<RigidBody>, With<PhysicsError>, Changed<Transform>)>,
    disabled_bodies: Query<'w, 's, Entity, Changed<RigidBodyDisabled>>,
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
    velocities: Query<'w, 's, (&'static LinearVelocity, &'static AngularVelocity)>,
    articulation_bodies: Query<'w, 's, (), Or<(With<Articulation>, With<ArticulationLink>)>>,
    colliders: Query<'w, 's, (&'static Collider, Option<&'static ColliderDensity>)>,
    filters: Query<
        'w,
        's,
        (
            Option<&'static CollisionLayers>,
            Has<Sensor>,
            Has<CollisionEvents>,
            Has<ReportContacts>,
            Option<&'static CollisionExclusions>,
            Option<&'static ContactModification>,
        ),
    >,
    collider_entities: Query<'w, 's, Entity, With<Collider>>,
    roles: Query<
        'w,
        's,
        (
            Has<ColliderDisabled>,
            Has<QueryOnly>,
            Has<ExcludeFromQueries>,
            Option<&'static ColliderOffsets>,
        ),
    >,
    disabled_bodies: Query<'w, 's, (), With<RigidBodyDisabled>>,
    asleep: Query<'w, 's, (), With<Sleeping>>,
    materials: Query<'w, 's, &'static PhysicsMaterial>,
    collider_materials: Query<'w, 's, &'static ColliderMaterials>,
    errors: Query<'w, 's, (), With<PhysicsError>>,
    tree: TransformTree<'w, 's>,
    children: Query<'w, 's, &'static Children>,
    default_material: Res<'w, DefaultMaterial>,
}

impl EcsState<'_, '_> {
    /// The entity whose body `collider` belongs to: itself or its nearest ancestor
    /// with a rigid body or articulation.
    fn body_of_collider(&self, collider: Entity) -> Option<Entity> {
        let mut current = Some(collider);
        while let Some(entity) = current {
            if self.bodies.contains(entity) || self.articulation_bodies.contains(entity) {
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

    /// Applies `collider`'s [`ColliderMaterials`] to `desc`, checking them against the
    /// highest material index of its mesh.
    fn apply_slots(
        &self,
        collider: Entity,
        desc: &mut ShapeDesc,
        max_material: impl Fn(AssetId<ColliderMesh>) -> Option<u32>,
    ) -> Result<(), GeometryError> {
        let Ok(slots) = self.collider_materials.get(collider) else {
            return Ok(());
        };
        let Some((&first, rest)) = slots.0.split_first() else {
            return Err("ColliderMaterials needs at least one material"
                .to_string()
                .into());
        };
        desc.material = first;
        desc.extra_materials = rest.to_vec();
        if rest.is_empty() {
            return Ok(());
        }
        let highest = match desc.geometry {
            Geometry::Mesh { mesh, .. } => max_material(mesh),
            _ => None,
        };
        match highest {
            None => Err(
                "only triangle-mesh and height-field colliders take more than one \
                         material"
                    .to_string()
                    .into(),
            ),
            Some(highest) if highest as usize >= slots.len() => Err(format!(
                "the mesh uses material index {highest}, but ColliderMaterials has {} slots",
                slots.len()
            )
            .into()),
            Some(_) => Ok(()),
        }
    }

    /// Whether `collider` is a sensor, and its filtering.
    fn filter(&self, collider: Entity) -> (bool, ShapeFilter) {
        let (layers, sensor, events, contact_points, exclusions, modification) =
            self.filters.get(collider).unwrap_or_default();
        let layers = layers.copied().unwrap_or_default();
        let filter = ShapeFilter {
            memberships: layers.memberships.0,
            filters: layers.filters.0,
            events,
            contact_points,
            exclusions: exclusions.is_some_and(|rule| !rule.0.is_empty()),
            modify_contacts: modification.is_some_and(|rule| !rule.is_empty()),
        };
        (sensor, filter)
    }

    /// What `collider` takes part in, given whether it is a sensor, and its offsets.
    fn role(&self, collider: Entity, sensor: bool) -> Result<(ShapeRole, ColliderOffsets), String> {
        let (_, query_only, no_queries, offsets) = self.roles.get(collider).unwrap_or_default();
        let role = match (sensor, query_only, no_queries) {
            (true, true, _) => return Err("a sensor cannot be QueryOnly".into()),
            (_, true, true) => {
                return Err("QueryOnly and ExcludeFromQueries exclude each other".into());
            }
            (true, false, _) => ShapeRole::Sensor,
            (false, true, false) => ShapeRole::QueryOnly,
            (false, false, true) => ShapeRole::SimulationOnly,
            (false, false, false) => ShapeRole::Solid,
        };
        Ok((role, offsets.copied().unwrap_or_default()))
    }

    fn is_collider_disabled(&self, collider: Entity) -> bool {
        self.roles
            .get(collider)
            .is_ok_and(|(disabled, ..)| disabled)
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
    /// The body became static or was removed: its velocities and sleep state no longer
    /// apply.
    Stopped,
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
                Outcome::Stopped => {
                    e.try_insert((LinearVelocity::default(), AngularVelocity::default()));
                    e.try_remove::<Sleeping>();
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
    mut pending_changes: ResMut<PendingChanges>,
    mut backend: ResMut<PhysicsBackend>,
    changes: ChangeFilters,
    ecs: EcsState,
    cooking: Option<Res<MeshCooking>>,
    // World scale each collider was built with, to notice scale changes.
    mut built_scale: Local<EntityHashMap<Vec3>>,
) {
    let mut pending = std::mem::take(&mut *pending_changes);
    let scene = &mut backend.scene;

    // Collect dirty entities.
    pending.bodies.extend(&changes.bodies);
    pending.bodies.extend(&changes.failed_bodies);
    pending.enabled.extend(&changes.disabled_bodies);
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
            if ecs.bodies.contains(e) || scene.articulation_owner(e) == Some(e) {
                pending.bodies.insert(e);
            }
            if ecs.colliders.contains(e) {
                pending.colliders.insert(e);
            }
        }
    }

    let mut outcomes = Outcomes::default();
    let mut mass_dirty = std::mem::take(&mut pending.mass);
    let mut properties_dirty = std::mem::take(&mut pending.properties);

    // Bodies first, so colliders find the body they belong to.
    for entity in std::mem::take(&mut pending.bodies) {
        if let Some(root) = scene.articulation_owner(entity) {
            if root == entity
                && let Some(world) = world_transform(entity, &ecs.tree)
                && let Err(error) = scene.set_pose(entity, pose(&world))
            {
                outcomes.error(entity, format!("cannot move the articulation: {error}"));
            }
            continue;
        }
        let desired = if ecs.articulation_bodies.contains(entity) {
            None
        } else {
            ecs.bodies.get(entity).ok().copied()
        };
        let current = scene.body_kind(entity);
        let implicit = scene.is_implicit(entity);
        match (current, desired) {
            (None, None) => {}
            (Some(_), None) => {
                if !implicit {
                    pending.colliders.extend(scene.release_body(entity));
                    outcomes.0.push((entity, Outcome::Stopped));
                }
            }
            (Some(current), Some(kind)) if !implicit => {
                if current != kind {
                    match scene.set_body_kind(entity, kind) {
                        Ok(detached) => pending.colliders.extend(detached),
                        Err(e) => {
                            outcomes.error(entity, format!("cannot change body type: {e}"));
                            if e == crate::backend::BackendError::DirectGpuUnsupported {
                                continue;
                            }
                        }
                    }
                    mass_dirty.insert(entity);
                    properties_dirty.insert(entity);
                    // A body made static or no longer static is a new actor.
                    pending.enabled.insert(entity);
                    if kind == RigidBody::Static {
                        outcomes.0.push((entity, Outcome::Stopped));
                    }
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
                let mut initial_velocities = (Vec3::ZERO, Vec3::ZERO);
                if scene.uses_direct_gpu()
                    && kind == RigidBody::Dynamic
                    && let Ok((linear, angular)) = ecs.velocities.get(entity)
                {
                    if linear.0.is_finite() && angular.0.is_finite() {
                        initial_velocities = (linear.0, angular.0);
                    } else {
                        warn!("{entity}: ignoring non-finite initial velocities");
                    }
                }
                match scene.create_body(entity, kind, pose(&world), false, initial_velocities) {
                    Ok(()) => {
                        outcomes.ok(entity);
                        mass_dirty.insert(entity);
                        properties_dirty.insert(entity);
                        pending.enabled.insert(entity);
                        if kind == RigidBody::Dynamic && ecs.asleep.contains(entity) {
                            pending.start_asleep.insert(entity);
                        }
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

    // Shapes that are not rebuilt below get their new filtering in place.
    pending.filters.extend(&changes.filters);
    for collider in std::mem::take(&mut pending.filters) {
        if pending.colliders.contains(&collider) || scene.shape_body(collider).is_none() {
            continue;
        }
        let (_, filter) = ecs.filter(collider);
        if let Err(e) = scene.set_filter(collider, &filter) {
            outcomes.error(collider, format!("cannot change the collision filter: {e}"));
        }
        // Pairs that are allowed again must be found even if the body sleeps.
        if let Some(body) = scene.shape_body(collider)
            && scene.body_kind(body) == Some(RigidBody::Dynamic)
            && let Err(e) = scene.wake_up(body)
        {
            outcomes.error(body, format!("cannot wake the body: {e}"));
        }
    }

    // Bodies whose shapes changed; PhysX does not wake them.
    let mut reshaped = EntityHashSet::default();
    for collider in std::mem::take(&mut pending.colliders) {
        if let Some(old) = scene.detach_shape(collider) {
            mass_dirty.insert(old);
            reshaped.insert(old);
        }
        let Some((shape, density)) = ecs
            .colliders
            .get(collider)
            .ok()
            .filter(|_| !ecs.is_collider_disabled(collider))
        else {
            // The collider is gone or disabled.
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
                    if ecs.articulation_bodies.contains(body) {
                        built_scale.remove(&collider);
                        outcomes
                            .0
                            .push((collider, Outcome::ColliderRemoved { clear_error: false }));
                    } else {
                        outcomes.error(collider, "its rigid body could not be created".into());
                    }
                    continue;
                }
                body
            }
            None => {
                // No body anywhere above: the collider is its own static body.
                if scene.body_kind(collider).is_none() {
                    let pose = pose(&collider_world);
                    if let Err(e) = scene.create_body(
                        collider,
                        RigidBody::Static,
                        pose,
                        true,
                        (Vec3::ZERO, Vec3::ZERO),
                    ) {
                        outcomes.error(collider, format!("cannot create a static body: {e}"));
                        continue;
                    }
                    pending.enabled.insert(collider);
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
            |id| scene.mesh_info(id),
        )
        .and_then(|(mut desc, warning)| {
            let sensor;
            (sensor, desc.filter) = ecs.filter(collider);
            let offsets;
            (desc.role, offsets) = ecs.role(collider, sensor)?;
            desc.contact_offset = offsets.contact;
            desc.rest_offset = offsets.rest;
            ecs.apply_slots(collider, &mut desc, |id| scene.mesh_max_material(id))?;
            if scene.uses_direct_gpu()
                && (sensor || desc.filter.events || desc.filter.contact_points)
            {
                warn_once!(
                    "bevy_physx5: use standard GPU readback for collider events and contact reports"
                );
                desc.filter.events = false;
                desc.filter.contact_points = false;
            }
            if let Some(warning) = warning {
                warn!("{collider}: {warning}");
            }
            scene
                .attach_shape(collider, body, &desc)
                .map_err(|e| GeometryError::Invalid(format!("PhysX rejected the shape: {e}")))
        });
        match result {
            Ok(()) => {
                mass_dirty.insert(body);
                reshaped.insert(body);
                built_scale.insert(collider, collider_world.to_scale_rotation_translation().0);
                outcomes.0.push((collider, Outcome::Attached(body)));
            }
            Err(GeometryError::Invalid(message)) => {
                built_scale.remove(&collider);
                // A collider whose rebuild failed no longer belongs to its body.
                outcomes
                    .0
                    .push((collider, Outcome::ColliderRemoved { clear_error: false }));
                outcomes.error(collider, message);
            }
            Err(GeometryError::Pending(id)) => {
                built_scale.remove(&collider);
                outcomes
                    .0
                    .push((collider, Outcome::ColliderRemoved { clear_error: false }));
                // Otherwise built once the mesh is cooked (see `mesh::cook_meshes`).
                if let Some(failure) = cooking.as_deref().and_then(|c| c.failure(id)) {
                    outcomes.error(collider, failure.to_string());
                }
            }
        }
    }

    for entity in std::mem::take(&mut pending.enabled) {
        if scene.body_kind(entity).is_none() {
            continue;
        }
        let disabled = ecs.disabled_bodies.contains(entity);
        if scene.articulation_owner(entity).is_some() {
            if disabled {
                outcomes.error(entity, "articulation links cannot be disabled".into());
            }
            continue;
        }
        if let Err(e) = scene.set_body_enabled(entity, !disabled) {
            let action = if disabled { "disable" } else { "enable" };
            outcomes.error(entity, format!("cannot {action} the body: {e}"));
        }
    }

    for body in reshaped {
        if scene.body_kind(body) == Some(RigidBody::Dynamic)
            && let Err(e) = scene.wake_up(body)
        {
            outcomes.error(body, format!("cannot wake the body: {e}"));
        }
    }

    outcomes.apply(&mut commands, &ecs.errors);
    // Mass and properties are applied by `apply_body_properties`, which runs next.
    pending_changes.mass = mass_dirty;
    pending_changes.properties = properties_dirty;
    pending_changes.start_asleep = pending.start_asleep;
}

type MassQuery = (
    Option<&'static Mass>,
    Option<&'static CenterOfMass>,
    Option<&'static AngularInertia>,
);

type PropertiesQuery = (
    Option<&'static LinearDamping>,
    Option<&'static AngularDamping>,
    Option<&'static MaxLinearSpeed>,
    Option<&'static MaxAngularSpeed>,
    Option<&'static LockedAxes>,
    Has<Ccd>,
    Has<SpeculativeCcd>,
    Option<&'static GravityScale>,
    Option<&'static SleepThreshold>,
    Option<&'static SolverIterations>,
    Option<&'static MaxDepenetrationSpeed>,
    Option<&'static MaxContactImpulse>,
);

/// Pushes mass overrides and motion properties of new and changed bodies.
pub(crate) fn apply_body_properties(
    mut commands: Commands,
    mut pending: ResMut<PendingChanges>,
    mut backend: ResMut<PhysicsBackend>,
    changed_mass: Query<
        Entity,
        (
            Or<(With<RigidBody>, With<Articulation>, With<ArticulationLink>)>,
            Or<(
                Changed<Mass>,
                Changed<CenterOfMass>,
                Changed<AngularInertia>,
            )>,
        ),
    >,
    changed_properties: Query<
        Entity,
        Or<(
            (
                With<RigidBody>,
                Or<(
                    Changed<LinearDamping>,
                    Changed<AngularDamping>,
                    Changed<MaxLinearSpeed>,
                    Changed<MaxAngularSpeed>,
                    Changed<LockedAxes>,
                    Changed<Ccd>,
                    Changed<SpeculativeCcd>,
                    Changed<GravityScale>,
                    Changed<SleepThreshold>,
                    Changed<SolverIterations>,
                    Changed<MaxDepenetrationSpeed>,
                    Changed<MaxContactImpulse>,
                )>,
            ),
            (
                Or<(With<Articulation>, With<ArticulationLink>)>,
                Or<(
                    Changed<LinearDamping>,
                    Changed<AngularDamping>,
                    Changed<MaxLinearSpeed>,
                    Changed<MaxAngularSpeed>,
                )>,
            ),
        )>,
    >,
    masses: Query<MassQuery>,
    properties: Query<PropertiesQuery>,
    mut computed_masses: Query<&mut ComputedMass>,
) {
    let mut mass_dirty = std::mem::take(&mut pending.mass);
    let mut properties_dirty = std::mem::take(&mut pending.properties);
    mass_dirty.extend(&changed_mass);
    properties_dirty.extend(&changed_properties);
    let default_sleep_threshold = backend.default_sleep_threshold;
    let scene = &mut backend.scene;
    let mut error = |entity: Entity, message: String| {
        warn!("{entity}: {message}");
        if let Ok(mut e) = commands.get_entity(entity) {
            e.try_insert(PhysicsError { message });
        }
    };

    for body in mass_dirty {
        match scene.body_kind(body) {
            None => continue,
            Some(RigidBody::Static) => {
                if let Ok(mut computed) = computed_masses.get_mut(body) {
                    computed.set_if_neq(ComputedMass::default());
                }
                continue;
            }
            Some(_) => {}
        }
        let (mass, center, inertia) = masses.get(body).unwrap_or_default();
        let overrides = MassOverride {
            mass: mass.map(|m| m.0),
            center: center.map(|c| c.0),
            inertia: inertia.map(|i| i.0),
        };
        if let Err(e) = scene.update_mass(body, &overrides) {
            error(
                body,
                format!("cannot set the mass properties {overrides:?}: {e}"),
            );
        }
        if let (Some(properties), Ok(mut computed)) =
            (scene.mass_properties(body), computed_masses.get_mut(body))
        {
            computed.set_if_neq(ComputedMass {
                mass: properties.mass,
                center_of_mass: properties.center.translation.into(),
                principal_inertia: properties.inertia,
                inertia_rotation: properties.center.rotation,
            });
        }
    }

    for body in properties_dirty {
        if scene.body_kind(body).is_none_or(|k| k == RigidBody::Static) {
            continue;
        }
        let Ok((
            linear,
            angular,
            max_linear,
            max_angular,
            locked,
            ccd,
            speculative_ccd,
            gravity,
            sleep,
            iterations,
            max_depenetration,
            max_impulse,
        )) = properties.get(body)
        else {
            continue;
        };
        let p = BodyProperties {
            linear_damping: linear.map_or(0.0, |d| d.0),
            angular_damping: angular.map_or(0.0, |d| d.0),
            max_linear_speed: max_linear.map_or(1e16, |m| m.0),
            max_angular_speed: max_angular.map_or(100.0, |m| m.0),
            sleep_threshold: sleep.map_or(default_sleep_threshold, |s| s.0),
            locked_axes: locked.copied().unwrap_or_default().bits(),
            ccd,
            speculative_ccd,
            // Scaled gravity is applied as an acceleration in `write_forces`.
            // Direct GPU still supports switching the scene's gravity off per body.
            gravity: gravity.is_none_or(|g| scene.uses_direct_gpu() && g.0 != 0.0),
            position_iterations: iterations.copied().unwrap_or_default().position,
            velocity_iterations: iterations.copied().unwrap_or_default().velocity,
            max_depenetration_speed: max_depenetration.map_or(f32::MAX, |m| m.0),
            max_contact_impulse: max_impulse.map_or(f32::MAX, |m| m.0),
        };
        match scene.set_properties(body, &p) {
            // PhysX does not wake sleeping bodies when, for example, gravity is
            // re-enabled; a changed property should take effect.
            Ok(()) if scene.body_kind(body) == Some(RigidBody::Dynamic) => {
                if let Err(e) = scene.wake_up(body) {
                    error(body, format!("cannot wake the body: {e}"));
                }
            }
            Ok(()) => {}
            Err(e) => error(body, format!("invalid motion properties {p:?}: {e}")),
        }
    }
}

// --- WriteBackend ----------------------------------------------------------------

/// Pushes poses and velocities that users changed since the last read-back.
pub(crate) fn write_user_changes(
    mut backend: ResMut<PhysicsBackend>,
    mut pending: ResMut<PendingChanges>,
    last_readback: Res<LastReadback>,
    ticks: SystemChangeTick,
    mut poses: Query<
        (Entity, Ref<Transform>, Option<&mut InterpolationState>),
        (
            Or<(With<RigidBody>, With<Articulation>)>,
            Changed<Transform>,
        ),
    >,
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

    for (entity, transform, interpolation) in &mut poses {
        if !user_changed(transform.last_changed())
            || scene.is_implicit(entity)
            || scene.is_child_articulation_link(entity)
        {
            continue;
        }
        // Interpolation writes `Transform` every frame; only other values are teleports.
        if let Some(mut state) = interpolation {
            if state.is_own(&transform) {
                continue;
            }
            state.reset();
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
            || scene.articulation_owner(entity).is_some()
            || !(user_changed(linear.last_changed()) || user_changed(angular.last_changed()))
        {
            continue;
        }
        if let Err(e) = scene.set_velocities(entity, linear.0, angular.0) {
            warn!("{entity}: ignoring invalid velocity: {e}");
        }
    }

    // After the initial velocities, which wake the body.
    for entity in std::mem::take(&mut pending.start_asleep) {
        if scene.body_kind(entity) == Some(RigidBody::Dynamic)
            && let Err(e) = scene.put_to_sleep(entity)
        {
            warn!("{entity}: cannot start asleep: {e}");
        }
    }
}

/// Applies scaled gravity, constant forces, body commands and kinematic velocities.
pub(crate) fn write_forces(
    mut backend: ResMut<PhysicsBackend>,
    mut queue: ResMut<BodyCommands>,
    gravity: Res<Gravity>,
    time: Res<Time>,
    scaled: Query<(Entity, &GravityScale)>,
    constant: Query<
        (
            Entity,
            Option<Ref<ConstantForce>>,
            Option<Ref<ConstantTorque>>,
        ),
        Or<(With<ConstantForce>, With<ConstantTorque>)>,
    >,
    kinematic: Query<(&LinearVelocity, &AngularVelocity)>,
    tree: TransformTree,
    mut targets: Local<Vec<(Entity, Isometry3d)>>,
) {
    let scene = &mut backend.scene;
    let is_dynamic =
        |scene: &crate::backend::Scene, e| scene.body_kind(e) == Some(RigidBody::Dynamic);

    for (entity, scale) in &scaled {
        if scale.0 != 0.0 && is_dynamic(scene, entity) && scene.articulation_owner(entity).is_none()
        {
            if scene.uses_direct_gpu() {
                if scale.0 != 1.0 {
                    warn_once!(
                        "bevy_physx5: only gravity scales 0 and 1 are supported with Direct GPU readback"
                    );
                }
                continue;
            }
            // Like gravity itself, this does not wake a sleeping body.
            let acceleration = gravity.0 * scale.0;
            if let Err(e) = scene.add_force(
                entity,
                acceleration,
                Vec3::ZERO,
                ForceMode::Acceleration,
                false,
            ) {
                warn!("{entity}: ignoring gravity scale {}: {e}", scale.0);
            }
        }
    }

    for (entity, force, torque) in &constant {
        if !is_dynamic(scene, entity) {
            continue;
        }
        let wake = force.as_ref().is_some_and(|f| f.is_changed())
            || torque.as_ref().is_some_and(|t| t.is_changed());
        let force = force.map_or(Vec3::ZERO, |f| f.0);
        let torque = torque.map_or(Vec3::ZERO, |t| t.0);
        if (force != Vec3::ZERO || torque != Vec3::ZERO)
            && let Err(e) = scene.add_force(entity, force, torque, ForceMode::Force, wake)
        {
            if scene.uses_direct_gpu() {
                warn_once!(
                    "bevy_physx5: constant forces and torques are unsupported with Direct GPU readback"
                );
            } else {
                warn!("{entity}: ignoring constant force {force} / torque {torque}: {e}");
            }
        }
    }

    for (entity, command) in queue.0.drain(..) {
        let result = match command {
            BodyCommand::Impulse(j) => {
                scene.add_force(entity, j, Vec3::ZERO, ForceMode::Impulse, true)
            }
            BodyCommand::ImpulseAtPoint(j, point) => {
                scene.add_force_at_point(entity, j, point, ForceMode::Impulse, true)
            }
            BodyCommand::AngularImpulse(j) => {
                scene.add_force(entity, Vec3::ZERO, j, ForceMode::Impulse, true)
            }
            BodyCommand::Force(f) => scene.add_force(entity, f, Vec3::ZERO, ForceMode::Force, true),
            BodyCommand::ForceAtPoint(f, point) => {
                scene.add_force_at_point(entity, f, point, ForceMode::Force, true)
            }
            BodyCommand::WakeUp => scene.wake_up(entity),
            BodyCommand::PutToSleep => scene.put_to_sleep(entity),
        };
        if let Err(e) = result {
            warn!("{entity}: cannot apply {command:?}: {e}");
        }
    }

    // Kinematic bodies with a velocity move by it from their current transform, which
    // may have just been set by the user.
    let dt = time.delta_secs();
    targets.clear();
    for &entity in scene.kinematic_bodies() {
        let Ok((linear, angular)) = kinematic.get(entity) else {
            continue;
        };
        if linear.0 == Vec3::ZERO && angular.0 == Vec3::ZERO {
            continue;
        }
        if let Some(world) = world_transform(entity, &tree) {
            let current = pose(&world);
            targets.push((
                entity,
                Isometry3d {
                    rotation: (Quat::from_scaled_axis(angular.0 * dt) * current.rotation)
                        .normalize(),
                    translation: current.translation + Vec3A::from(linear.0 * dt),
                },
            ));
        }
    }
    for (entity, target) in targets.drain(..) {
        if let Err(e) = scene.set_pose(entity, target) {
            warn!("{entity}: ignoring kinematic velocity: {e}");
        }
    }
}

// --- ReadBackend -----------------------------------------------------------------

type BodyState<'a> = (
    &'a mut Transform,
    Option<&'a RigidBody>,
    &'a mut LinearVelocity,
    &'a mut AngularVelocity,
);

fn readback_parent_transform(
    mut entity: Entity,
    tree: &TransformTree,
    poses: &EntityHashMap<Isometry3d>,
) -> Option<GlobalTransform> {
    let mut descendants = GlobalTransform::IDENTITY;
    let (mut transform, mut parent) = tree.get(entity).ok()?;
    loop {
        if let Some(pose) = poses.get(&entity) {
            let scale = world_transform(entity, tree)?
                .to_scale_rotation_translation()
                .0;
            let world = GlobalTransform::from(Transform {
                translation: pose.translation.into(),
                rotation: pose.rotation,
                scale,
            });
            return Some(world * descendants);
        }
        descendants = GlobalTransform::from(*transform) * descendants;
        let Some(ancestor) = parent else {
            return Some(descendants);
        };
        entity = ancestor.parent();
        let Ok(next) = tree.get(entity) else {
            return Some(descendants);
        };
        (transform, parent) = next;
    }
}

/// Writes the state of the bodies that moved during the last step, and their sleep
/// state changes.
///
/// This must be the last system that writes body components in `ReadBackend`: its
/// change tick separates physics writes from user writes.
pub(crate) fn read_active_bodies(
    mut commands: Commands,
    mut backend: ResMut<PhysicsBackend>,
    mut last_readback: ResMut<LastReadback>,
    mut stats: ResMut<PhysicsStats>,
    ticks: SystemChangeTick,
    mut queries: ParamSet<(TransformTree, Query<BodyState>)>,
    mut active: Local<Vec<(ActiveBody, Option<GlobalTransform>)>>,
    mut poses: Local<EntityHashMap<Isometry3d>>,
    mut sleep: Local<Vec<(Entity, bool)>>,
    mut interpolated: Query<&mut InterpolationState>,
) {
    active.clear();
    {
        let tree = queries.p0();
        let bodies = match backend.scene.active_bodies() {
            Ok(bodies) => bodies,
            Err(error) => {
                warn!("bevy_physx5: cannot read rigid-body state: {error}");
                &[]
            }
        };
        let mut poses_indexed = false;
        active.extend(bodies.iter().map(|body| {
            // Bodies with a parent store their pose relative to it.
            let parent = tree
                .get(body.entity)
                .ok()
                .and_then(|(_, p)| p)
                .and_then(|p| {
                    // Parent and child can move in the same step. Build the pose
                    // index only when an active body has a Bevy parent.
                    if !poses_indexed {
                        poses.clear();
                        poses.extend(bodies.iter().map(|body| (body.entity, body.pose)));
                        poses_indexed = true;
                    }
                    readback_parent_transform(p.parent(), &tree, &poses)
                });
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
        if let Ok(mut state) = interpolated.get_mut(body.entity) {
            state.record(&new, stats.steps);
        }
        if kind.is_none_or(|kind| *kind == RigidBody::Dynamic) {
            linear.set_if_neq(LinearVelocity(body.linear_velocity));
            angular.set_if_neq(AngularVelocity(body.angular_velocity));
        }
    }

    sleep.clear();
    sleep.extend_from_slice(backend.scene.sleep_events());
    for (entity, asleep) in sleep.drain(..) {
        let Ok(mut e) = commands.get_entity(entity) else {
            continue;
        };
        if asleep {
            e.try_insert(Sleeping);
            // PhysX zeroes the velocities of sleeping bodies.
            if let Ok((_, _, mut linear, mut angular)) = bodies.get_mut(entity) {
                linear.set_if_neq(LinearVelocity(Vec3::ZERO));
                angular.set_if_neq(AngularVelocity(Vec3::ZERO));
            }
        } else {
            e.try_remove::<Sleeping>();
        }
    }
    last_readback.0 = ticks.this_run();
}
