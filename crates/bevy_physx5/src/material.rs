//! Surface materials.

use bevy::prelude::*;

/// Friction and restitution of a collider's surface.
///
/// A collider uses its own material, otherwise the material of its rigid body's
/// entity, otherwise [`DefaultMaterial`]. Equal materials share one PhysX material.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq)]
#[component(on_discard = crate::sync::mark_material)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct PhysicsMaterial {
    /// Friction coefficient against starting to slide (`>= 0`).
    pub static_friction: f32,
    /// Friction coefficient while sliding (`>= 0`).
    pub dynamic_friction: f32,
    /// Bounciness: `0` absorbs the impact, `1` keeps all energy.
    pub restitution: f32,
    /// How the friction of two touching materials is combined.
    pub friction_combine: CombineMode,
    /// How the restitution of two touching materials is combined.
    pub restitution_combine: CombineMode,
}

impl Default for PhysicsMaterial {
    fn default() -> Self {
        Self {
            static_friction: 0.5,
            dynamic_friction: 0.5,
            restitution: 0.0,
            friction_combine: CombineMode::Average,
            restitution_combine: CombineMode::Average,
        }
    }
}

impl PhysicsMaterial {
    /// A material with the same static and dynamic friction.
    pub fn new(friction: f32, restitution: f32) -> Self {
        Self {
            static_friction: friction,
            dynamic_friction: friction,
            restitution,
            ..default()
        }
    }
}

/// How a property of two touching materials is combined. When the two materials use
/// different modes, PhysX uses the one listed later here.
#[derive(Reflect, Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
#[reflect(Default, Debug, PartialEq, Hash)]
pub enum CombineMode {
    /// Uses the arithmetic mean of the two values.
    #[default]
    Average,
    /// Uses the lower value.
    Min,
    /// Uses the product of the two values.
    Multiply,
    /// Uses the higher value.
    Max,
}

/// Material slots of a triangle-mesh or height-field collider: a triangle or cell with
/// material index `i` (see
/// [`ColliderMesh::with_material_indices`](crate::ColliderMesh::with_material_indices))
/// uses slot `i`, and ray and shape hits report the index as `material_index`.
///
/// The slots replace the collider's [`PhysicsMaterial`]. Every index of the mesh must
/// have a slot, unless there is only one slot, which all triangles then use. Other
/// colliders accept only one slot. Violations give the collider a
/// [`PhysicsError`](crate::PhysicsError).
#[derive(Component, Reflect, Debug, Clone, Default, PartialEq, Deref, DerefMut)]
#[component(on_discard = crate::sync::mark_material)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct ColliderMaterials(pub Vec<PhysicsMaterial>);

/// Material of colliders that neither have a [`PhysicsMaterial`] nor belong to a body
/// with one.
#[derive(Resource, Reflect, Debug, Clone, Copy, Default, PartialEq, Deref, DerefMut)]
#[reflect(Resource, Default, Debug, PartialEq)]
pub struct DefaultMaterial(pub PhysicsMaterial);
