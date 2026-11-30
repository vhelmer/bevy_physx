//! Groups of bodies that the broad phase treats as one.

use bevy::ecs::entity::{EntityHashMap, EntityHashSet};
use bevy::ecs::lifecycle::HookContext;
use bevy::ecs::world::DeferredWorld;
use bevy::prelude::*;

use crate::{Articulation, ArticulationLink, PhysicsBackend, PhysicsError, RigidBody};

/// Puts the rigid bodies of this entity and its descendants into one PhysX aggregate.
///
/// The broad phase handles an aggregate as a single bound, which is cheaper for
/// bodies that stay close together, such as the parts of a ragdoll, a vehicle or a
/// machine. Without `self_collision`, the members never collide with each other,
/// which is cheaper than excluding their pairs one by one.
///
/// Members are the entities in the hierarchy with an explicit [`RigidBody`],
/// except articulations, whose links have their own self-collision setting, and the
/// descendants of a nested `PhysicsAggregate`, which belong to that one. A disabled
/// body leaves the aggregate until it is enabled. Adding a body that already touches
/// others ends and restarts its contacts. Direct GPU scenes do not support aggregates.
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq)]
#[component(on_add = mark_aggregates, on_discard = mark_aggregates)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct PhysicsAggregate {
    /// Lets the members collide with each other.
    pub self_collision: bool,
}

#[derive(Resource, Debug, Default)]
pub(crate) struct PendingAggregates {
    dirty: bool,
    /// Aggregates that exist in the backend.
    current: EntityHashSet,
    /// Roots that have a `PhysicsError` from this module.
    failed: EntityHashSet,
}

fn mark_aggregates(mut world: DeferredWorld, _context: HookContext) {
    if let Some(mut pending) = world.get_resource_mut::<PendingAggregates>() {
        pending.dirty = true;
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn reconcile_aggregates(
    mut commands: Commands,
    mut backend: ResMut<PhysicsBackend>,
    mut pending: ResMut<PendingAggregates>,
    aggregates: Query<(Entity, Ref<PhysicsAggregate>)>,
    hierarchy_changes: Query<(), Or<(Changed<ChildOf>, Added<RigidBody>, Added<Articulation>)>>,
    mut removed_parents: RemovedComponents<ChildOf>,
    mut removed_bodies: RemovedComponents<RigidBody>,
    children: Query<&Children>,
    bodies: Query<
        (),
        (
            With<RigidBody>,
            Without<Articulation>,
            Without<ArticulationLink>,
        ),
    >,
    nested: Query<(), With<PhysicsAggregate>>,
) {
    let removed = removed_parents.read().count() + removed_bodies.read().count() > 0;
    let changed = aggregates
        .iter()
        .any(|(_, aggregate)| aggregate.is_changed());
    if std::mem::take(&mut pending.dirty)
        || changed
        || removed
        || (!aggregates.is_empty() && !hierarchy_changes.is_empty())
    {
        let mut desired = EntityHashMap::default();
        for (root, aggregate) in &aggregates {
            let mut members = EntityHashSet::default();
            let mut stack = vec![root];
            while let Some(entity) = stack.pop() {
                if entity != root && nested.contains(entity) {
                    continue;
                }
                if bodies.contains(entity) {
                    members.insert(entity);
                }
                if let Ok(children) = children.get(entity) {
                    stack.extend(children.iter());
                }
            }
            desired.insert(root, (aggregate.self_collision, members));
        }
        let gone: Vec<Entity> = pending
            .current
            .iter()
            .copied()
            .filter(|root| !desired.contains_key(root))
            .collect();
        for root in gone {
            pending.current.remove(&root);
            // Releasing cannot fail.
            let _ = backend.scene.set_aggregate(root, None);
            clear(&mut commands, &mut pending, root);
        }
        for (root, config) in desired {
            match backend.scene.set_aggregate(root, Some(config)) {
                Ok(()) => {
                    pending.current.insert(root);
                    clear(&mut commands, &mut pending, root);
                }
                Err(error) => report(&mut commands, &mut pending, root, error),
            }
        }
    }
    for (root, error) in backend.scene.reconcile_aggregate_members() {
        report(&mut commands, &mut pending, root, error);
    }
}

fn report(
    commands: &mut Commands,
    pending: &mut PendingAggregates,
    root: Entity,
    error: impl std::fmt::Display,
) {
    let message = format!("cannot build the aggregate: {error}");
    warn!("{root}: {message}");
    if let Ok(mut entity) = commands.get_entity(root) {
        entity.try_insert(PhysicsError { message });
        pending.failed.insert(root);
    }
}

fn clear(commands: &mut Commands, pending: &mut PendingAggregates, root: Entity) {
    if pending.failed.remove(&root)
        && let Ok(mut entity) = commands.get_entity(root)
    {
        entity.try_remove::<PhysicsError>();
    }
}
