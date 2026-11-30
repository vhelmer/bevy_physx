//! Aggregate ownership. An aggregate is keyed by the entity with `PhysicsAggregate`
//! and tracks which of its desired members are native members.

use super::*;

#[derive(Debug)]
pub(super) struct NativeAggregate {
    raw: NonNull<sys::BpxAggregate>,
    self_collision: bool,
    /// Bodies that should be members.
    desired: EntityHashSet,
    /// Bodies whose actors are members.
    members: EntityHashSet,
}

impl Scene {
    /// Creates, updates or (for `None`) releases the aggregate of `root`.
    pub(crate) fn set_aggregate(
        &mut self,
        root: Entity,
        config: Option<(bool, EntityHashSet)>,
    ) -> Result<(), BackendError> {
        let Some((self_collision, desired)) = config else {
            if let Some(aggregate) = self.aggregates.remove(&root) {
                release_aggregate(aggregate);
            }
            return Ok(());
        };
        if let Some(aggregate) = self.aggregates.get_mut(&root)
            && aggregate.self_collision == self_collision
        {
            if aggregate.desired != desired {
                aggregate.desired = desired;
                self.aggregates_dirty = true;
            }
            return Ok(());
        }
        if let Some(aggregate) = self.aggregates.remove(&root) {
            release_aggregate(aggregate);
        }
        let mut raw = ptr::null_mut();
        let capacity = u32::try_from(desired.len()).unwrap_or(u32::MAX);
        // SAFETY: the scene is live and exclusively borrowed; the out-pointer is valid.
        BackendError::check(unsafe {
            sys::bpx_aggregate_create(self.raw.as_ptr(), self_collision, capacity, &mut raw)
        })?;
        self.aggregates.insert(
            root,
            NativeAggregate {
                raw: NonNull::new(raw).ok_or(BackendError::CreationFailed)?,
                self_collision,
                desired,
                members: EntityHashSet::default(),
            },
        );
        self.aggregates_dirty = true;
        Ok(())
    }

    /// Adds and removes members to match the desired bodies. Returns the aggregates
    /// that failed to take a member.
    pub(crate) fn reconcile_aggregate_members(&mut self) -> Vec<(Entity, BackendError)> {
        let mut failures = Vec::new();
        if !std::mem::take(&mut self.aggregates_dirty) {
            return failures;
        }
        for (&root, aggregate) in &mut self.aggregates {
            let stale: Vec<Entity> = aggregate
                .members
                .difference(&aggregate.desired)
                .copied()
                .collect();
            for entity in stale {
                aggregate.members.remove(&entity);
                if let Some(body) = self.bodies.get(&entity) {
                    // SAFETY: both handles are live in this exclusively borrowed scene.
                    let status = unsafe {
                        sys::bpx_aggregate_remove_actor(aggregate.raw.as_ptr(), body.raw.as_ptr())
                    };
                    if let Err(error) = BackendError::check(status) {
                        failures.push((root, error));
                    }
                }
            }
            for &entity in &aggregate.desired {
                let Some(body) = self.bodies.get(&entity) else {
                    continue;
                };
                if aggregate.members.contains(&entity)
                    || body.implicit
                    || body.disabled
                    || body.articulation.is_some()
                {
                    continue;
                }
                // SAFETY: both handles are live in this exclusively borrowed scene, and
                // the actor is a standalone actor in the scene.
                let status = unsafe {
                    sys::bpx_aggregate_add_actor(aggregate.raw.as_ptr(), body.raw.as_ptr())
                };
                match BackendError::check(status) {
                    Ok(()) => {
                        aggregate.members.insert(entity);
                    }
                    Err(error) => failures.push((root, error)),
                }
            }
        }
        failures
    }

    /// The actor of `entity` left its aggregate: it was released or removed from the
    /// scene. A recreated or re-enabled actor rejoins on the next reconcile.
    pub(super) fn forget_aggregate_member(&mut self, entity: Entity) {
        for aggregate in self.aggregates.values_mut() {
            aggregate.members.remove(&entity);
        }
        self.aggregates_dirty = !self.aggregates.is_empty();
    }

    pub(super) fn release_all_aggregates(&mut self) {
        for (_, aggregate) in self.aggregates.drain() {
            release_aggregate(aggregate);
        }
    }
}

fn release_aggregate(aggregate: NativeAggregate) {
    // SAFETY: the aggregate is owned here and released once, while its scene is live
    // and idle. Its members stay in the scene.
    unsafe { sys::bpx_aggregate_release(aggregate.raw.as_ptr()) };
}
