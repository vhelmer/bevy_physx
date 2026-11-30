//! Cloth: deformable surfaces simulated by PhysX on the GPU.

use bevy::prelude::*;

use crate::backend::{BackendError, ClothParams, Physics, Scene};
use crate::deformable::{Deformable, DeformablePin, Surface};

/// Simulates the entity's [`Mesh3d`] as cloth: a surface that stretches, bends and
/// collides with bodies and other cloth.
///
/// Cloth runs only on the GPU: it needs the `gpu` feature and a scene that uses CUDA
/// ([`GpuMode`](crate::GpuMode)). Elsewhere the entity gets a [`PhysicsError`] and
/// stays as it is.
///
/// The mesh must be a triangle list whose positions are kept in the main world
/// ([`RenderAssetUsages::MAIN_WORLD`]). The simulation starts from the mesh placed by
/// the entity's transform. Vertices at the same position, such as along UV seams, move
/// as one. The entity gets its own copy of the mesh, whose positions and normals follow
/// the simulation after every step, so other entities using the same mesh stay
/// unchanged; removing `Cloth` restores the original mesh. Changes of the transform
/// after that do not move the cloth, which lives in world space: they only move where
/// it is drawn, so keep it fixed. Changing `Cloth`, the mesh or [`CollisionLayers`]
/// restarts the simulation from the original mesh.
///
/// Cloth is a single-sided surface: use a material with `cull_mode: None` and
/// `double_sided: true` to draw both sides.
///
/// [`Mesh3d`]: bevy::mesh::Mesh3d
/// [`PhysicsError`]: crate::PhysicsError
/// [`RenderAssetUsages::MAIN_WORLD`]: bevy::asset::RenderAssetUsages::MAIN_WORLD
/// [`CollisionLayers`]: crate::CollisionLayers
#[derive(Component, Reflect, Clone, Debug, PartialEq)]
#[reflect(Component, Default, Debug, PartialEq)]
#[require(Transform)]
pub struct Cloth {
    /// Total mass in kilograms, spread over the vertices by the area around them.
    pub mass: f32,
    /// How the cloth stretches, bends and slides.
    pub material: ClothMaterial,
    /// Damping of the vertices' velocity, like air drag, per second.
    pub linear_damping: f32,
    /// Solver iterations per step. More keep stiff cloth from stretching.
    pub solver_iterations: u32,
    /// Lets the cloth collide with itself, so folds do not pass through each other.
    pub self_collision: bool,
    /// Vertices held in place.
    #[entities]
    pub pins: Vec<DeformablePin>,
}

impl Default for Cloth {
    fn default() -> Self {
        Self {
            mass: 1.0,
            material: ClothMaterial::default(),
            linear_damping: 0.05,
            solver_iterations: 30,
            self_collision: true,
            pins: Vec::new(),
        }
    }
}

impl Cloth {
    /// Cloth with the given total mass.
    pub fn new(mass: f32) -> Self {
        Self { mass, ..default() }
    }

    /// Replaces the material.
    pub fn with_material(mut self, material: ClothMaterial) -> Self {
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
        if !(self.mass.is_finite() && self.mass > 0.0) {
            Err("cloth mass must be positive")
        } else if !(m.stretch_stiffness.is_finite() && m.stretch_stiffness > 0.0) {
            Err("cloth stretch stiffness must be positive")
        } else if !(non_negative(m.poissons_ratio) && m.poissons_ratio < 0.5) {
            Err("cloth Poisson's ratio must be in [0, 0.5)")
        } else if !(m.thickness.is_finite() && m.thickness > 0.0) {
            Err("cloth thickness must be positive")
        } else if ![
            m.friction,
            m.bending_stiffness,
            m.stretch_damping,
            m.bending_damping,
            self.linear_damping,
        ]
        .into_iter()
        .all(non_negative)
        {
            Err("cloth friction, bending stiffness and damping must not be negative")
        } else if !(1..=255).contains(&self.solver_iterations) {
            Err("cloth solver iterations must be between 1 and 255")
        } else {
            Ok(())
        }
    }
}

/// How a [`Cloth`] stretches, bends and slides.
#[derive(Reflect, Clone, Copy, Debug, PartialEq)]
#[reflect(Default, Debug, PartialEq)]
pub struct ClothMaterial {
    /// Resistance to stretching and shearing: Young's modulus, in pascals. Together
    /// with `thickness`, it sets how much the cloth gives under load.
    pub stretch_stiffness: f32,
    /// How much the cloth narrows when stretched, in `[0, 0.5)`.
    pub poissons_ratio: f32,
    /// Friction against bodies and other cloth.
    pub friction: f32,
    /// Thickness in meters. Contacts keep the surface this far apart.
    pub thickness: f32,
    /// Resistance to bending. Zero lets the cloth fold freely.
    pub bending_stiffness: f32,
    /// Damping of stretching motion.
    pub stretch_damping: f32,
    /// Damping of bending motion.
    pub bending_damping: f32,
}

impl Default for ClothMaterial {
    /// Light cotton: hardly stretches, folds easily.
    fn default() -> Self {
        Self {
            stretch_stiffness: 1e7,
            poissons_ratio: 0.3,
            friction: 0.5,
            thickness: 0.002,
            bending_stiffness: 1e-4,
            stretch_damping: 0.0,
            bending_damping: 0.0,
        }
    }
}

impl Deformable for Cloth {
    const NAME: &'static str = "cloth";
    const COOK_IN_BACKGROUND: bool = false;

    type Cooked = ();

    fn validate(&self) -> Result<(), &'static str> {
        Cloth::validate(self)
    }

    fn pins(&self) -> &[DeformablePin] {
        &self.pins
    }

    fn cook(&self, _: &Physics, _: &[Vec3], _: &[[u32; 3]]) -> Result<(), BackendError> {
        Ok(())
    }

    fn create(
        &self,
        scene: &mut Scene,
        entity: Entity,
        (): (),
        surface: &Surface,
    ) -> Result<(), BackendError> {
        let m = &self.material;
        let params = ClothParams {
            mass: self.mass,
            stretch_stiffness: m.stretch_stiffness,
            poissons_ratio: m.poissons_ratio,
            friction: m.friction,
            thickness: m.thickness,
            bending_stiffness: m.bending_stiffness,
            stretch_damping: m.stretch_damping,
            bending_damping: m.bending_damping,
            linear_damping: self.linear_damping,
            solver_iterations: self.solver_iterations,
            self_collision: self.self_collision,
        };
        scene.create_cloth(
            entity,
            &surface.vertices,
            &surface.triangles,
            &params,
            surface.filter,
            surface.pins.clone(),
        )
    }

    fn release(scene: &mut Scene, entity: Entity) {
        scene.release_cloth(entity);
    }

    fn read(scene: &mut Scene, entity: Entity, out: &mut Vec<Vec3>) -> Result<(), BackendError> {
        scene.read_cloth(entity, out)
    }

    fn reconcile_pins(scene: &mut Scene) -> Vec<(Entity, BackendError)> {
        scene.reconcile_cloth_pins()
    }
}
