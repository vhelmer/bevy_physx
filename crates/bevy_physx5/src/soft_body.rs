//! Soft bodies: deformable volumes simulated by PhysX on the GPU.

use bevy::prelude::*;

use crate::backend::{BackendError, Physics, Scene, SoftBodyParams};
use crate::deformable::{Deformable, DeformablePin, Surface};

/// Simulates the entity's closed [`Mesh3d`] as a soft body: a volume that squashes,
/// wobbles and springs back, and collides with bodies, cloth and other soft bodies.
///
/// Soft bodies run only on the GPU: they need the `gpu` feature and a scene that uses
/// CUDA ([`GpuMode`](crate::GpuMode)). Elsewhere the entity gets a [`PhysicsError`]
/// and stays as it is.
///
/// The mesh must be a closed triangle list whose positions are kept in the main world
/// ([`RenderAssetUsages::MAIN_WORLD`]); vertices at the same position, such as along UV
/// seams, move as one. PhysX fills the volume with tetrahedra: a collision mesh that
/// follows the surface, and a coarser simulation mesh of `resolution` cells along the
/// longest side. They are built on the [`AsyncComputeTaskPool`], which takes tens of
/// milliseconds for the meshes games use, so the soft body starts a few steps after
/// it is spawned or changed; until then the entity is drawn as it is.
///
/// Like [`Cloth`](crate::Cloth), the simulation starts from the mesh placed by the
/// entity's transform and lives in world space. The entity gets its own copy of the
/// mesh, whose positions and normals follow the simulation after every step; removing
/// `SoftBody` restores the original mesh. Changes of the transform after that do not
/// move the soft body, only where it is drawn, so keep it fixed. Changing `SoftBody`,
/// the mesh or [`CollisionLayers`] restarts the simulation from the original mesh.
///
/// [`Mesh3d`]: bevy::mesh::Mesh3d
/// [`AsyncComputeTaskPool`]: bevy::tasks::AsyncComputeTaskPool
/// [`PhysicsError`]: crate::PhysicsError
/// [`RenderAssetUsages::MAIN_WORLD`]: bevy::asset::RenderAssetUsages::MAIN_WORLD
/// [`CollisionLayers`]: crate::CollisionLayers
#[derive(Component, Reflect, Clone, Debug, PartialEq)]
#[reflect(Component, Default, Debug, PartialEq)]
#[require(Transform)]
pub struct SoftBody {
    /// Density in kilograms per cubic meter.
    pub density: f32,
    /// How the soft body deforms and slides.
    pub material: SoftBodyMaterial,
    /// Cells of the simulation mesh along the longest side of the mesh's bounds, from
    /// 1 to 64. More cells deform in more detail and cost more.
    pub resolution: u32,
    /// Damping of the vertices' velocity, like air drag, per second.
    pub linear_damping: f32,
    /// Solver iterations per step. More keep stiff soft bodies from giving.
    pub solver_iterations: u32,
    /// Lets the soft body collide with itself, so folds do not pass through each other.
    pub self_collision: bool,
    /// Vertices held in place.
    #[entities]
    pub pins: Vec<DeformablePin>,
}

impl Default for SoftBody {
    fn default() -> Self {
        Self {
            density: 1000.0,
            material: SoftBodyMaterial::default(),
            resolution: 10,
            linear_damping: 0.05,
            solver_iterations: 30,
            self_collision: false,
            pins: Vec::new(),
        }
    }
}

impl SoftBody {
    /// A soft body with the given density, in kilograms per cubic meter.
    pub fn new(density: f32) -> Self {
        Self {
            density,
            ..default()
        }
    }

    /// Replaces the material.
    pub fn with_material(mut self, material: SoftBodyMaterial) -> Self {
        self.material = material;
        self
    }

    /// Adds a pin.
    pub fn with_pin(mut self, pin: DeformablePin) -> Self {
        self.pins.push(pin);
        self
    }

    fn validate(&self) -> Result<(), &'static str> {
        let m = &self.material;
        let non_negative = |v: f32| v.is_finite() && v >= 0.0;
        if !(self.density.is_finite() && self.density > 0.0) {
            Err("soft body density must be positive")
        } else if !(m.stiffness.is_finite() && m.stiffness > 0.0) {
            Err("soft body stiffness must be positive")
        } else if !(non_negative(m.poissons_ratio) && m.poissons_ratio < 0.5) {
            Err("soft body Poisson's ratio must be in [0, 0.5)")
        } else if ![m.friction, m.damping, self.linear_damping]
            .into_iter()
            .all(non_negative)
        {
            Err("soft body friction and damping must not be negative")
        } else if !(1..=64).contains(&self.resolution) {
            Err("soft body resolution must be between 1 and 64")
        } else if !(1..=255).contains(&self.solver_iterations) {
            Err("soft body solver iterations must be between 1 and 255")
        } else {
            Ok(())
        }
    }
}

/// How a [`SoftBody`] deforms and slides.
#[derive(Reflect, Clone, Copy, Debug, PartialEq)]
#[reflect(Default, Debug, PartialEq)]
pub struct SoftBodyMaterial {
    /// Resistance to deformation: Young's modulus, in pascals. Rubber is around 1e6
    /// to 1e7, jelly far lower.
    pub stiffness: f32,
    /// How much the volume bulges sideways when squashed, in `[0, 0.5)`. Close to 0.5
    /// keeps the volume, as rubber does.
    pub poissons_ratio: f32,
    /// Friction against bodies and other deformables.
    pub friction: f32,
    /// Damping of the elastic motion: higher values stop the wobble sooner.
    pub damping: f32,
}

impl Default for SoftBodyMaterial {
    /// Soft rubber that keeps its shape under its own weight and wobbles on impact.
    fn default() -> Self {
        Self {
            stiffness: 1e5,
            poissons_ratio: 0.45,
            friction: 0.5,
            damping: 0.0,
        }
    }
}

impl Deformable for SoftBody {
    const NAME: &'static str = "soft body";
    const CREATION_HINT: &'static str = " (is the mesh closed?)";
    const COOK_IN_BACKGROUND: bool = true;

    /// The cooked tetrahedron meshes.
    type Cooked = Vec<u8>;

    fn validate(&self) -> Result<(), &'static str> {
        SoftBody::validate(self)
    }

    fn pins(&self) -> &[DeformablePin] {
        &self.pins
    }

    fn cook(
        &self,
        physics: &Physics,
        vertices: &[Vec3],
        triangles: &[[u32; 3]],
    ) -> Result<Vec<u8>, BackendError> {
        physics.cook_soft_body(vertices, triangles, self.resolution)
    }

    fn create(
        &self,
        scene: &mut Scene,
        entity: Entity,
        cooked: Vec<u8>,
        surface: &Surface,
    ) -> Result<(), BackendError> {
        let m = &self.material;
        let params = SoftBodyParams {
            density: self.density,
            stiffness: m.stiffness,
            poissons_ratio: m.poissons_ratio,
            friction: m.friction,
            damping: m.damping,
            linear_damping: self.linear_damping,
            solver_iterations: self.solver_iterations,
            self_collision: self.self_collision,
        };
        scene.create_soft_body(
            entity,
            &cooked,
            &surface.vertices,
            &params,
            surface.filter,
            surface.pins.clone(),
        )
    }

    fn release(scene: &mut Scene, entity: Entity) {
        scene.release_soft_body(entity);
    }

    fn read(scene: &mut Scene, entity: Entity, out: &mut Vec<Vec3>) -> Result<(), BackendError> {
        scene.read_soft_body(entity, out)
    }

    fn reconcile_pins(scene: &mut Scene) -> Vec<(Entity, BackendError)> {
        scene.reconcile_soft_body_pins()
    }
}
