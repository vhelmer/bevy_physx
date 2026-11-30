//! Approximate convex decomposition of concave meshes with V-HACD, from `parry3d`.

use std::fmt;
use std::panic::{AssertUnwindSafe, catch_unwind};

use bevy::ecs::entity::EntityHashMap;
use bevy::prelude::*;
use bevy::tasks::{AsyncComputeTaskPool, Task, block_on, poll_once};
use parry3d::transformation::vhacd::{VHACD, VHACDParameters};

use crate::{Collider, ColliderMesh, PhysicsError};

/// Settings for [`ColliderMesh::convex_decomposition`] and
/// [`ColliderConstructor::ConvexDecomposition`](crate::ColliderConstructor::ConvexDecomposition).
///
/// The defaults suit most props. Raise `resolution` for thin features, and lower
/// `max_hulls` to trade accuracy for cheaper collision.
#[derive(Reflect, Debug, Clone, Copy, PartialEq)]
#[reflect(Debug, Default, PartialEq)]
pub struct ConvexDecompositionSettings {
    /// Voxels along the longest axis of the mesh. Higher values follow the shape more
    /// closely and take longer. At least 8.
    pub resolution: u32,
    /// The largest concavity a part may keep, relative to the size of the mesh. Lower
    /// values split the mesh into more parts.
    pub concavity: f32,
    /// The most hulls to produce. At least 1.
    pub max_hulls: u32,
}

impl Default for ConvexDecompositionSettings {
    fn default() -> Self {
        let parameters = VHACDParameters::default();
        Self {
            resolution: parameters.resolution,
            concavity: parameters.concavity,
            max_hulls: parameters.max_convex_hulls,
        }
    }
}

/// Why a mesh could not be decomposed.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ConvexDecompositionError(String);

impl fmt::Display for ConvexDecompositionError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "convex decomposition failed: {}", self.0)
    }
}

impl std::error::Error for ConvexDecompositionError {}

impl ColliderMesh {
    /// Splits a closed triangle mesh into convex hulls that approximate it, with V-HACD.
    ///
    /// Dynamic bodies cannot have triangle colliders; give one a collider per hull
    /// instead, for example on child entities. Decomposition can take seconds for
    /// detailed meshes, so run it off the main thread or ahead of time and store the
    /// result with [`CookedColliderMesh`](crate::CookedColliderMesh).
    pub fn convex_decomposition(
        vertices: &[Vec3],
        triangles: &[[u32; 3]],
        settings: &ConvexDecompositionSettings,
    ) -> Result<Vec<Self>, ConvexDecompositionError> {
        let fail = |message: &str| Err(ConvexDecompositionError(message.into()));
        if vertices.len() < 4 || !vertices.iter().all(|v| v.is_finite()) {
            return fail("the mesh needs at least 4 finite vertices");
        }
        let count = vertices.len() as u32;
        if triangles.is_empty() || triangles.iter().flatten().any(|&i| i >= count) {
            return fail("the mesh needs triangles that index its vertices");
        }
        if settings.resolution < 8
            || settings.max_hulls == 0
            || !(settings.concavity.is_finite() && settings.concavity >= 0.0)
        {
            return fail("the settings are out of range");
        }
        let parameters = VHACDParameters {
            resolution: settings.resolution,
            concavity: settings.concavity,
            max_convex_hulls: settings.max_hulls,
            ..default()
        };
        // V-HACD may panic on degenerate input; that must not take the app down.
        let hulls = catch_unwind(AssertUnwindSafe(|| {
            let decomposition = VHACD::decompose(&parameters, vertices, triangles, true);
            decomposition.compute_exact_convex_hulls(vertices, triangles)
        }))
        .map_err(|_| ConvexDecompositionError("V-HACD could not process the mesh".into()))?;
        let hulls: Vec<Self> = hulls
            .into_iter()
            .filter(|(points, _)| points.len() >= 4)
            .map(|(points, _)| Self::convex_hull(points))
            .collect();
        if hulls.is_empty() {
            return fail("the mesh has no volume");
        }
        Ok(hulls)
    }
}

/// Marks a collider that [`ColliderConstructor::ConvexDecomposition`] spawned as a
/// child of the entity it decomposed.
///
/// [`ColliderConstructor::ConvexDecomposition`]: crate::ColliderConstructor::ConvexDecomposition
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Eq)]
#[reflect(Component, Debug, Default, PartialEq)]
pub struct ConvexDecompositionPart;

type DecompositionTask = Task<Result<Vec<ColliderMesh>, ConvexDecompositionError>>;

/// Decompositions running on the task pool, by the entity that receives the parts.
#[derive(Resource, Default)]
pub(crate) struct PendingDecompositions(EntityHashMap<DecompositionTask>);

/// Starts decomposing `vertices` and `triangles` for `entity`.
pub(crate) fn start(
    pending: &mut PendingDecompositions,
    entity: Entity,
    vertices: Vec<Vec3>,
    triangles: Vec<[u32; 3]>,
    settings: ConvexDecompositionSettings,
) {
    let task = AsyncComputeTaskPool::get()
        .spawn(async move { ColliderMesh::convex_decomposition(&vertices, &triangles, &settings) });
    pending.0.insert(entity, task);
}

/// Spawns the parts of finished decompositions as child colliders.
pub(crate) fn finish_decompositions(
    mut commands: Commands,
    mut pending: ResMut<PendingDecompositions>,
    mut collider_meshes: ResMut<Assets<ColliderMesh>>,
) {
    if pending.0.is_empty() {
        return;
    }
    let finished: Vec<Entity> = pending
        .0
        .iter()
        .filter(|(_, task)| task.is_finished())
        .map(|(&entity, _)| entity)
        .collect();
    for entity in finished {
        let task = pending.0.remove(&entity).expect("listed above");
        let Some(result) = block_on(poll_once(task)) else {
            continue;
        };
        // The entity may have been despawned while the task ran.
        let Ok(mut parent) = commands.get_entity(entity) else {
            continue;
        };
        match result {
            Ok(hulls) => {
                parent.with_children(|children| {
                    for hull in hulls {
                        children.spawn((
                            ConvexDecompositionPart,
                            Collider::Mesh(collider_meshes.add(hull)),
                        ));
                    }
                });
            }
            Err(error) => {
                warn!("{entity}: {error}");
                parent.try_insert(PhysicsError {
                    message: error.to_string(),
                });
            }
        }
    }
}
