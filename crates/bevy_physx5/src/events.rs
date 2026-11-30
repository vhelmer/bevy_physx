//! Collision and sensor events.
//!
//! Events of a physics step are sent in [`PhysicsSystems::Events`](crate::PhysicsSystems)
//! in two forms:
//!
//! - as a [`Message`], once per pair, for systems with a [`MessageReader`];
//! - as an [`EntityEvent`] on each participating collider that still exists, for
//!   observers. The observed collider is always `collider1`. A global observer
//!   therefore sees each pair twice, once from each side.
//!
//! Collision events are opt-in per collider with [`CollisionEvents`]; a pair reports
//! if either collider asks. [`Sensor`](crate::Sensor)s always report.
//!
//! Entities in a message may have been despawned since the step: removing a touching
//! collider ends its contacts, and the end is reported in the next step.

use bevy::ecs::entity::EntityHashSet;
use bevy::platform::collections::HashMap;
use bevy::prelude::*;

use crate::backend::{self, ContactEvent, TriggerEvent};
use crate::{Collider, PhysicsBackend, PhysicsStats};

/// Reports [`CollisionStarted`] and [`CollisionEnded`] for the pairs this collider
/// takes part in. Touching cloth, soft bodies or particles is not reported.
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Eq)]
#[component(on_discard = crate::sync::mark_filter)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct CollisionEvents;

/// Also reports [`ContactsReported`], with contact points and impulses, in every step
/// this collider touches another. Costs more than [`CollisionEvents`].
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Eq)]
#[component(on_discard = crate::sync::mark_filter)]
#[require(CollisionEvents)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct ReportContacts;

/// The colliders this collider touches, or, for a sensor, the colliders inside it.
/// A collider inside a sensor lists the sensor too. Maintained by physics.
#[derive(Component, Reflect, Debug, Clone, Default, PartialEq, Eq, Deref)]
#[require(CollisionEvents)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct CollidingEntities(#[reflect(ignore)] pub(crate) EntityHashSet);

impl CollidingEntities {
    /// Whether this set contains the given collider entity.
    pub fn contains(&self, entity: Entity) -> bool {
        self.0.contains(&entity)
    }
}

/// Two colliders started touching.
#[derive(Message, EntityEvent, Reflect, Debug, Clone, Copy, PartialEq, Eq)]
#[reflect(Debug, PartialEq)]
pub struct CollisionStarted {
    /// First collider. This is the entity targeted by an observer event.
    #[event_target]
    pub collider1: Entity,
    /// The collider that touched `collider1`.
    pub collider2: Entity,
    /// The body of `collider1`, which is `collider1` itself for a static collider
    /// without a [`RigidBody`](crate::RigidBody).
    pub body1: Entity,
    /// The body of `collider2`, or the collider itself for an implicit static body.
    pub body2: Entity,
}

/// Two colliders stopped touching, or one of them was removed.
#[derive(Message, EntityEvent, Reflect, Debug, Clone, Copy, PartialEq, Eq)]
#[reflect(Debug, PartialEq)]
pub struct CollisionEnded {
    /// First collider. This is the entity targeted by an observer event.
    #[event_target]
    pub collider1: Entity,
    /// The collider that separated from `collider1`.
    pub collider2: Entity,
    /// The body that owned `collider1` when the pair was tracked.
    pub body1: Entity,
    /// The body that owned `collider2` when the pair was tracked.
    pub body2: Entity,
}

/// A collider entered a sensor. In the message, `collider1` is the sensor.
#[derive(Message, EntityEvent, Reflect, Debug, Clone, Copy, PartialEq, Eq)]
#[reflect(Debug, PartialEq)]
pub struct SensorEntered {
    /// The sensor in a message, or the target collider in an observer event.
    #[event_target]
    pub collider1: Entity,
    /// The other collider in the overlap.
    pub collider2: Entity,
    /// The body of `collider1`, or the collider itself for an implicit static body.
    pub body1: Entity,
    /// The body of `collider2`, or the collider itself for an implicit static body.
    pub body2: Entity,
}

/// A collider left a sensor, or one of them was removed. In the message, `collider1`
/// is the sensor.
#[derive(Message, EntityEvent, Reflect, Debug, Clone, Copy, PartialEq, Eq)]
#[reflect(Debug, PartialEq)]
pub struct SensorExited {
    /// The sensor in a message, or the target collider in an observer event.
    #[event_target]
    pub collider1: Entity,
    /// The other collider in the ended overlap.
    pub collider2: Entity,
    /// The body that owned `collider1` when the overlap was tracked.
    pub body1: Entity,
    /// The body that owned `collider2` when the overlap was tracked.
    pub body2: Entity,
}

/// The contact points between two touching colliders after a step, for pairs where a
/// collider has [`ReportContacts`].
#[derive(Message, EntityEvent, Reflect, Debug, Clone, PartialEq)]
#[reflect(Debug, PartialEq)]
pub struct ContactsReported {
    /// First collider. Contact normals point towards this collider.
    #[event_target]
    pub collider1: Entity,
    /// Second collider. Contact normals point away from this collider.
    pub collider2: Entity,
    /// The body of `collider1`, or the collider itself for an implicit static body.
    pub body1: Entity,
    /// The body of `collider2`, or the collider itself for an implicit static body.
    pub body2: Entity,
    /// Contact locations, normals and normal impulses from this step.
    pub points: Vec<ContactPoint>,
}

impl ContactsReported {
    /// The sum of the normal impulses; divided by the timestep, the force with which
    /// the colliders press on each other.
    pub fn normal_impulse(&self) -> f32 {
        self.points.iter().map(|p| p.impulse).sum()
    }
}

/// A point of contact between two colliders.
#[derive(Reflect, Debug, Clone, Copy, PartialEq)]
#[reflect(Debug, PartialEq)]
#[non_exhaustive]
pub struct ContactPoint {
    /// In world space.
    pub position: Vec3,
    /// Points from `collider2` towards `collider1`.
    pub normal: Vec3,
    /// Negative when the colliders penetrate.
    pub separation: f32,
    /// The impulse the solver applied along the normal in the step.
    pub impulse: f32,
}

/// An event about a pair of colliders that can be addressed to either side.
trait PairEvent: Message + EntityEvent<Trigger<'static>: Default> + Clone {
    fn new(colliders: [Entity; 2], bodies: [Entity; 2]) -> Self;
    fn swapped(&self) -> Self;
}

macro_rules! pair_event {
    ($($ty:ident),*) => {$(
        impl PairEvent for $ty {
            fn new([collider1, collider2]: [Entity; 2], [body1, body2]: [Entity; 2]) -> Self {
                Self { collider1, collider2, body1, body2 }
            }
            fn swapped(&self) -> Self {
                Self::new([self.collider2, self.collider1], [self.body2, self.body1])
            }
        }
    )*};
}
pair_event!(
    CollisionStarted,
    CollisionEnded,
    SensorEntered,
    SensorExited
);

/// Key of an unordered pair of colliders.
fn pair_key([a, b]: [Entity; 2]) -> (Entity, Entity) {
    if a < b { (a, b) } else { (b, a) }
}

/// Reusable buffers of [`emit_events`].
#[derive(Default)]
pub(crate) struct Scratch {
    /// [`PhysicsStats::steps`] when events were last sent.
    step: u64,
    contacts: Vec<ContactEvent>,
    points: Vec<backend::ContactPoint>,
    triggers: Vec<TriggerEvent>,
    /// Index of the end-only event of each pair, for [`cancel_rebuilt`].
    ended: HashMap<(Entity, Entity), usize>,
    cancelled: Vec<bool>,
}

/// Sends the events of the last step and maintains [`CollidingEntities`].
pub(crate) fn emit_events(
    mut commands: Commands,
    mut backend: ResMut<PhysicsBackend>,
    mut messages: (
        MessageWriter<CollisionStarted>,
        MessageWriter<CollisionEnded>,
        MessageWriter<SensorEntered>,
        MessageWriter<SensorExited>,
        MessageWriter<ContactsReported>,
    ),
    live: Query<(), With<Collider>>,
    mut colliding: Query<&mut CollidingEntities>,
    stats: Res<PhysicsStats>,
    mut scratch: Local<Scratch>,
) {
    // The buffers hold the events of the last step; send them once.
    if stats.steps == scratch.step {
        return;
    }
    scratch.step = stats.steps;
    let scratch = &mut *scratch;
    {
        let (contacts, points) = backend.scene.contact_events();
        scratch.contacts.clear();
        scratch.contacts.extend_from_slice(contacts);
        scratch.points.clear();
        scratch.points.extend_from_slice(points);
    }
    scratch.triggers.clear();
    scratch
        .triggers
        .extend_from_slice(backend.scene.trigger_events());
    if scratch.contacts.is_empty() && scratch.triggers.is_empty() {
        return;
    }

    let mut touch = |colliders: [Entity; 2], touching: bool| {
        for (this, other) in [(colliders[0], colliders[1]), (colliders[1], colliders[0])] {
            if let Ok(mut set) = colliding.get_mut(this) {
                if touching {
                    set.0.insert(other);
                } else {
                    set.0.remove(&other);
                }
            }
        }
    };

    // Ends come before starts, so that a pair's end and start in the same step
    // (possible only when a shape was rebuilt) can be cancelled out.
    cancel_rebuilt(
        scratch
            .contacts
            .iter()
            .map(|e| (e.colliders, e.started, e.ended)),
        &mut scratch.ended,
        &mut scratch.cancelled,
    );
    for (i, e) in scratch.contacts.iter().enumerate() {
        if e.ended && !e.started && !scratch.cancelled[i] {
            touch(e.colliders, false);
            send(
                &mut commands,
                &mut messages.1,
                &live,
                CollisionEnded::new(e.colliders, e.bodies),
            );
        }
    }
    for (i, e) in scratch.contacts.iter().enumerate() {
        if e.started && !scratch.cancelled[i] {
            touch(e.colliders, true);
            send(
                &mut commands,
                &mut messages.0,
                &live,
                CollisionStarted::new(e.colliders, e.bodies),
            );
        }
        if !e.points.is_empty() {
            let points = &scratch.points[e.points.clone()];
            let event = ContactsReported {
                collider1: e.colliders[0],
                collider2: e.colliders[1],
                body1: e.bodies[0],
                body2: e.bodies[1],
                points: points
                    .iter()
                    .map(|p| ContactPoint {
                        position: p.position,
                        normal: p.normal,
                        separation: p.separation,
                        impulse: p.impulse,
                    })
                    .collect(),
            };
            for (target, flip) in [(e.colliders[0], false), (e.colliders[1], true)] {
                if !live.contains(target) {
                    continue;
                }
                let mut event = event.clone();
                if flip {
                    std::mem::swap(&mut event.collider1, &mut event.collider2);
                    std::mem::swap(&mut event.body1, &mut event.body2);
                    event.points.iter_mut().for_each(|p| p.normal = -p.normal);
                }
                commands.trigger(event);
            }
            messages.4.write(event);
        }
        if e.started && e.ended && !scratch.cancelled[i] {
            touch(e.colliders, false);
            send(
                &mut commands,
                &mut messages.1,
                &live,
                CollisionEnded::new(e.colliders, e.bodies),
            );
        }
    }

    cancel_rebuilt(
        scratch
            .triggers
            .iter()
            .map(|e| (e.colliders, e.entered, !e.entered)),
        &mut scratch.ended,
        &mut scratch.cancelled,
    );
    for (i, e) in scratch.triggers.iter().enumerate() {
        if !e.entered && !scratch.cancelled[i] {
            touch(e.colliders, false);
            send(
                &mut commands,
                &mut messages.3,
                &live,
                SensorExited::new(e.colliders, e.bodies),
            );
        }
    }
    for (i, e) in scratch.triggers.iter().enumerate() {
        if e.entered && !scratch.cancelled[i] {
            touch(e.colliders, true);
            send(
                &mut commands,
                &mut messages.2,
                &live,
                SensorEntered::new(e.colliders, e.bodies),
            );
        }
    }
}

/// Marks pairs that both end (only) and start in the same step. That happens only when
/// a collider's shape was rebuilt while touching, and the pair is still touching.
fn cancel_rebuilt(
    events: impl Iterator<Item = ([Entity; 2], bool, bool)> + Clone,
    ended: &mut HashMap<(Entity, Entity), usize>,
    cancelled: &mut Vec<bool>,
) {
    ended.clear();
    cancelled.clear();
    for (i, (colliders, started, end)) in events.clone().enumerate() {
        cancelled.push(false);
        if end && !started {
            ended.insert(pair_key(colliders), i);
        }
    }
    for (i, (colliders, started, end)) in events.enumerate() {
        if started
            && !end
            && let Some(j) = ended.remove(&pair_key(colliders))
        {
            cancelled[i] = true;
            cancelled[j] = true;
        }
    }
}

fn send<E: PairEvent>(
    commands: &mut Commands,
    writer: &mut MessageWriter<E>,
    live: &Query<(), With<Collider>>,
    event: E,
) {
    let swapped = event.swapped();
    for e in [event.clone(), swapped] {
        if live.contains(e.event_target()) {
            commands.trigger(e);
        }
    }
    writer.write(event);
}
