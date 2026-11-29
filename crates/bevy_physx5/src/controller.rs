//! Upright PhysX capsule characters.

use bevy::ecs::entity::{EntityHashMap, EntityHashSet};
use bevy::ecs::lifecycle::HookContext;
use bevy::ecs::world::{DeferredWorld, EntityWorldMut};
use bevy::prelude::*;

use crate::sync::{TransformTree, world_transform};
use crate::{
    Articulation, ArticulationLink, Collider, CollisionLayers, PhysicsBackend, PhysicsError,
    RigidBody,
};

/// An upright capsule moved by [`PhysicsEntityCommands::move_character`](crate::PhysicsEntityCommands::move_character).
///
/// The world translation of [`Transform`] is the capsule center. Rotation and scale
/// are available for rendering. The capsule dimensions are in world units. Gameplay
/// code supplies gravity, jumping and input as part of the requested displacement.
/// Spawn the controller on its own entity, with no collider, rigid body or articulation
/// component on that entity. Supports CPU and standard CUDA scenes.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq)]
#[component(on_discard = mark_controller)]
#[require(Transform, CharacterControllerOutput)]
#[reflect(Component, Debug, PartialEq, Default)]
pub struct CharacterController {
    /// Radius of the capsule's hemispherical ends.
    pub radius: f32,
    /// Height of the cylinder between the hemispherical ends.
    pub cylinder_height: f32,
    /// Height of obstacles the controller can step over.
    pub step_offset: f32,
    /// Contact skin around the capsule.
    pub contact_offset: f32,
    /// Maximum walkable slope in radians, from 0 to π/2. At π/2 the slope limit is disabled.
    pub max_slope_angle: f32,
}

impl Default for CharacterController {
    fn default() -> Self {
        Self {
            radius: 0.3,
            cylinder_height: 1.0,
            step_offset: 0.25,
            contact_offset: 0.02,
            max_slope_angle: std::f32::consts::FRAC_PI_4,
        }
    }
}

/// Read-only result of the controller's most recent move.
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq)]
#[reflect(Component, Debug, PartialEq, Default)]
pub struct CharacterControllerOutput {
    /// Actual world-space displacement after collision resolution.
    pub displacement: Vec3,
    /// The capsule hit an obstacle to the side.
    pub hit_side: bool,
    /// The capsule hit an obstacle overhead.
    pub hit_above: bool,
    /// The capsule hit a surface below during the move.
    pub hit_below: bool,
}

#[derive(Resource, Debug, Default)]
pub(crate) struct Controllers {
    discarded: EntityHashSet,
    moves: Vec<(Entity, Vec3)>,
    results: Vec<(Entity, Vec3, CharacterControllerOutput)>,
}

fn mark_controller(mut world: DeferredWorld, context: HookContext) {
    if let Some(mut controllers) = world.get_resource_mut::<Controllers>() {
        controllers.discarded.insert(context.entity);
    }
}

pub(crate) fn queue_move<'a, 'b>(
    commands: &'a mut EntityCommands<'b>,
    displacement: Vec3,
) -> &'a mut EntityCommands<'b> {
    commands.queue(move |mut entity: EntityWorldMut| {
        let id = entity.id();
        entity.world_scope(|world| {
            if let Some(mut controllers) = world.get_resource_mut::<Controllers>() {
                controllers.moves.push((id, displacement));
            }
        });
    })
}

const ERROR_PREFIX: &str = "cannot create character controller";

pub(crate) fn reconcile(
    mut commands: Commands,
    mut backend: ResMut<PhysicsBackend>,
    mut controllers: ResMut<Controllers>,
    settings: Query<(
        Entity,
        &CharacterController,
        Option<&CollisionLayers>,
        Option<&PhysicsError>,
    )>,
    conflicts: Query<
        (),
        Or<(
            With<RigidBody>,
            With<Collider>,
            With<Articulation>,
            With<ArticulationLink>,
        )>,
    >,
    errors: Query<&PhysicsError>,
    tree: TransformTree,
) {
    for entity in controllers.discarded.drain() {
        if !settings.contains(entity) {
            backend.scene.release_controller(entity);
            if let Ok(mut entity_commands) = commands.get_entity(entity) {
                entity_commands.try_remove::<CharacterControllerOutput>();
                if errors
                    .get(entity)
                    .is_ok_and(|e| e.message.starts_with(ERROR_PREFIX))
                {
                    entity_commands.try_remove::<PhysicsError>();
                }
            }
        }
    }

    for (entity, config, layers, error) in &settings {
        let result = if conflicts.contains(entity) {
            backend.scene.release_controller(entity);
            Err("the entity also owns a collider, rigid body or articulation".to_owned())
        } else {
            backend
                .scene
                .reconcile_controller(entity, *config, layers.copied().unwrap_or_default(), || {
                    world_transform(entity, &tree).map_or(Vec3::NAN, |world| world.translation())
                })
                .map_err(|e| e.to_string())
        };
        match result {
            Ok(true) => {
                let mut entity = commands.entity(entity);
                entity.try_insert(CharacterControllerOutput::default());
                if error.is_some_and(|e| e.message.starts_with(ERROR_PREFIX)) {
                    entity.try_remove::<PhysicsError>();
                }
            }
            Ok(false) => {}
            Err(error_text) => {
                let message = format!("{ERROR_PREFIX}: {error_text}");
                if error.is_none_or(|e| e.message != message) {
                    warn!("{entity}: {message}");
                    commands.entity(entity).try_insert((
                        PhysicsError { message },
                        CharacterControllerOutput::default(),
                    ));
                }
            }
        }
    }
}

pub(crate) fn write_moves(
    mut backend: ResMut<PhysicsBackend>,
    mut controllers: ResMut<Controllers>,
    time: Res<Time>,
    entities: Query<Entity, With<CharacterController>>,
    tree: TransformTree,
    mut moves: Local<EntityHashMap<Vec3>>,
) {
    let dt = time.delta_secs();
    if dt <= 0.0 {
        return;
    }
    moves.clear();
    for (entity, displacement) in controllers.moves.drain(..) {
        if !entities.contains(entity) {
            continue;
        }
        if displacement.is_finite() {
            *moves.entry(entity).or_default() += displacement;
        } else {
            warn!("{entity}: ignoring non-finite character displacement");
        }
    }

    for entity in &entities {
        let center = world_transform(entity, &tree).map_or(Vec3::NAN, |world| world.translation());
        match backend.scene.position_controller(entity, center) {
            Ok(false) => {
                moves.remove(&entity);
            }
            Err(error) => {
                warn!("{entity}: cannot move character controller: {error}");
                moves.remove(&entity);
            }
            Ok(true) => {}
        }
    }
    // Synchronize every controller's starting pose before testing any movement.
    for entity in &entities {
        let Some(displacement) = moves.remove(&entity) else {
            continue;
        };
        let Ok((_, parent)) = tree.get(entity) else {
            continue;
        };
        let parent = parent.and_then(|p| world_transform(p.parent(), &tree));
        if parent.is_some_and(|p| {
            let determinant = p.affine().matrix3.determinant();
            !determinant.is_finite() || determinant == 0.0
        }) {
            warn!("{entity}: cannot move character controller under a singular transform");
            continue;
        }
        match backend.scene.move_controller(entity, displacement, dt) {
            Ok((center, output)) => {
                let translation =
                    parent.map_or(center, |p| p.affine().inverse().transform_point3(center));
                controllers.results.push((entity, translation, output));
            }
            Err(error) => warn!("{entity}: cannot move character controller: {error}"),
        }
    }
}

pub(crate) fn read_moves(
    mut commands: Commands,
    mut controllers: ResMut<Controllers>,
    mut entities: Query<
        (&mut Transform, Option<&mut CharacterControllerOutput>),
        With<CharacterController>,
    >,
) {
    for (entity, translation, output) in controllers.results.drain(..) {
        if let Ok((transform, result)) = entities.get_mut(entity) {
            transform
                .map_unchanged(|t| &mut t.translation)
                .set_if_neq(translation);
            if let Some(mut result) = result {
                result.set_if_neq(output);
            } else {
                commands.entity(entity).try_insert(output);
            }
        }
    }
}
