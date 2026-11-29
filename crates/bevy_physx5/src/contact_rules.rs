//! Per-collider rules evaluated by the native simulation.

use bevy::prelude::*;

use crate::{Collider, PhysicsBackend};

/// Suppresses simulation pairs with the listed colliders or owning rigid bodies.
///
/// An entry on either collider suppresses the pair, including sensor overlaps.
/// Existing collision layers still apply. Spatial queries are unaffected.
#[derive(Component, Reflect, Debug, Default, Clone, PartialEq, Eq)]
#[component(on_discard = crate::sync::mark_filter)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct CollisionExclusions(#[entities] pub Vec<Entity>);

/// Overrides solver contact properties for pairs involving this collider.
///
/// Unset properties use the combined collider materials. If both colliders
/// override the same property, their values are averaged. A contact must pass
/// every one-way rule in the pair to receive solver impulses.
///
/// This affects awake bodies in CPU or standard GPU scenes. Use
/// [`CollisionExclusions`] to suppress events as well as impulses. Queries,
/// character controller sweeps, and vehicle road queries are unaffected.
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq)]
#[component(on_discard = crate::sync::mark_filter)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct ContactModification {
    /// Replacement static and dynamic friction coefficients.
    pub friction: Option<ContactFriction>,
    /// Replacement restitution in `[0, 1]`.
    pub restitution: Option<f32>,
    /// Only contacts on the configured side of this shape receive impulses.
    pub one_way: Option<OneWayContact>,
}

impl ContactModification {
    pub(crate) fn is_empty(&self) -> bool {
        self.friction.is_none() && self.restitution.is_none() && self.one_way.is_none()
    }

    pub(crate) fn validated(mut self, collider: Entity) -> Self {
        if self.friction.is_some_and(|f| {
            !f.static_friction.is_finite()
                || f.static_friction < 0.0
                || !f.dynamic_friction.is_finite()
                || f.dynamic_friction < 0.0
        }) {
            warn!("{collider}: contact friction coefficients must be finite and nonnegative");
            self.friction = None;
        }
        if self.restitution.is_some_and(|r| !(0.0..=1.0).contains(&r)) {
            warn!("{collider}: contact restitution must be in [0, 1]");
            self.restitution = None;
        }
        if self.one_way.is_some_and(|rule| {
            !(0.0..=1.0).contains(&rule.min_alignment) || !rule.normal.as_vec3().is_normalized()
        }) {
            warn!("{collider}: one-way contacts require a unit normal and alignment in [0, 1]");
            self.one_way = None;
        }
        self
    }
}

/// Friction coefficients used by [`ContactModification`].
#[derive(Reflect, Debug, Default, Clone, Copy, PartialEq)]
#[reflect(Default, Debug, PartialEq)]
pub struct ContactFriction {
    /// Finite, nonnegative static friction.
    pub static_friction: f32,
    /// Finite, nonnegative dynamic friction.
    pub dynamic_friction: f32,
}

/// A one-way surface rule with a world-space outward normal.
///
/// The contact normal must align with this direction. For discrete contacts the
/// other shape's origin must also lie on the outward side of a plane through
/// this shape's origin.
/// A positive Y normal makes the top of a horizontal platform solid.
#[derive(Reflect, Debug, Clone, Copy, PartialEq)]
#[reflect(Default, Debug, PartialEq)]
pub struct OneWayContact {
    /// The outward direction of the solid side, in world space.
    pub normal: Dir3,
    /// Minimum dot product with the outward contact normal, in `[0, 1]`.
    pub min_alignment: f32,
}

impl Default for OneWayContact {
    fn default() -> Self {
        Self {
            normal: Dir3::Y,
            min_alignment: 0.5,
        }
    }
}

type ColliderRules<'w, 's> = Query<
    'w,
    's,
    (
        Entity,
        Ref<'static, Collider>,
        Option<Ref<'static, CollisionExclusions>>,
        Option<Ref<'static, ContactModification>>,
    ),
    Or<(With<CollisionExclusions>, With<ContactModification>)>,
>;

pub(crate) fn sync_rules(
    mut backend: ResMut<PhysicsBackend>,
    rules: ColliderRules,
    mut previous_counts: Local<(usize, usize)>,
) {
    let mut counts = (0, 0);
    let mut changed = false;
    for (_, collider, exclusions, modification) in &rules {
        counts.0 += usize::from(exclusions.is_some());
        counts.1 += usize::from(modification.is_some());
        changed |= collider.is_added()
            || exclusions.is_some_and(|r| r.is_changed())
            || modification.is_some_and(|r| r.is_changed());
    }
    let scene = &mut backend.scene;
    if !changed && counts == *previous_counts && !scene.pair_rule_identities_changed() {
        return;
    }

    let direct = scene.uses_direct_gpu();
    let entries = rules.iter().map(|(entity, _, exclusions, modification)| {
        let modification = modification.map(|rule| *rule).unwrap_or_default();
        let modification = if direct && !modification.is_empty() {
            warn_once!("bevy_physx5: use standard GPU readback for contact modification");
            ContactModification::default()
        } else {
            modification.validated(entity)
        };
        (
            entity,
            exclusions.map_or(&[][..], |r| r.into_inner().0.as_slice()),
            modification,
        )
    });
    match scene.set_pair_rules(entries) {
        Ok(()) => *previous_counts = counts,
        Err(error) => error!("bevy_physx5: cannot update collider rules: {error}"),
    }
}
