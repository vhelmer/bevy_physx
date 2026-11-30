//! Collision shapes.

use std::f32::consts::FRAC_PI_2;

use bevy::math::Isometry3d;
use bevy::prelude::*;

use bevy::asset::AssetId;

use crate::backend::{Geometry, MeshInfo, MeshKind, ShapeDesc, ShapeFilter, ShapeRole};
use crate::{ColliderMesh, RigidBody};

/// The collision shape of an entity.
///
/// A collider belongs to the [`RigidBody`] on the same entity or, failing that, on its
/// nearest ancestor, so compound shapes follow the entity hierarchy. A collider with
/// no body anywhere above it is static. The entity's [`Transform`] places the shape,
/// and its scale is baked into the geometry.
///
/// Invalid shapes (non-positive or non-finite sizes, a half-space on a moving body) are
/// not simulated: the entity gets a [`PhysicsError`] instead, which is removed once the
/// collider is valid again.
#[derive(Component, Reflect, Debug, Clone, PartialEq)]
#[component(on_discard = crate::sync::mark_collider)]
#[require(Transform)]
#[reflect(Component, Debug, PartialEq)]
#[non_exhaustive]
pub enum Collider {
    /// A sphere centered on the collider's origin.
    Sphere(Sphere),
    /// A box aligned with the collider's local axes.
    Cuboid(Cuboid),
    /// A capsule along the local Y axis.
    Capsule(Capsule3d),
    /// A cylinder along the local Y axis, centered on the collider's origin.
    Cylinder(Cylinder),
    /// A cone along the local Y axis with its apex at +Y, centered halfway between
    /// apex and base.
    Cone(Cone),
    /// Everything below an infinite plane through the entity's origin, whose normal
    /// points out of the solid side. Only for static bodies.
    HalfSpace(InfinitePlane3d),
    /// A convex hull, triangle mesh or height field. The collider is built once the
    /// asset is cooked; see [`ColliderMesh`].
    Mesh(Handle<ColliderMesh>),
}

impl Collider {
    /// A sphere with the given radius.
    pub fn sphere(radius: f32) -> Self {
        Self::Sphere(Sphere::new(radius))
    }

    /// A box with the given full side lengths.
    pub fn cuboid(x_length: f32, y_length: f32, z_length: f32) -> Self {
        Self::Cuboid(Cuboid::new(x_length, y_length, z_length))
    }

    /// A capsule along Y with the given radius and length of its cylindrical part.
    pub fn capsule(radius: f32, length: f32) -> Self {
        Self::Capsule(Capsule3d::new(radius, length))
    }

    /// A cylinder along Y with the given radius and full height.
    pub fn cylinder(radius: f32, height: f32) -> Self {
        Self::Cylinder(Cylinder::new(radius, height))
    }

    /// A cone along Y with the given base radius and full height, apex at +Y.
    pub fn cone(radius: f32, height: f32) -> Self {
        Self::Cone(Cone { radius, height })
    }

    /// A half-space whose surface passes through the entity's origin.
    pub fn half_space(normal: Dir3) -> Self {
        Self::HalfSpace(InfinitePlane3d { normal })
    }

    /// Uses the collision geometry of a [`ColliderMesh`] asset.
    pub fn mesh(mesh: Handle<ColliderMesh>) -> Self {
        Self::Mesh(mesh)
    }
}

impl From<Sphere> for Collider {
    fn from(shape: Sphere) -> Self {
        Self::Sphere(shape)
    }
}

impl From<Cuboid> for Collider {
    fn from(shape: Cuboid) -> Self {
        Self::Cuboid(shape)
    }
}

impl From<Capsule3d> for Collider {
    fn from(shape: Capsule3d) -> Self {
        Self::Capsule(shape)
    }
}

impl From<Cylinder> for Collider {
    fn from(shape: Cylinder) -> Self {
        Self::Cylinder(shape)
    }
}

impl From<Cone> for Collider {
    fn from(shape: Cone) -> Self {
        Self::Cone(shape)
    }
}

impl From<InfinitePlane3d> for Collider {
    fn from(shape: InfinitePlane3d) -> Self {
        Self::HalfSpace(shape)
    }
}

/// Density of a collider in mass per cubic unit, used to compute the mass of its body.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Deref, DerefMut)]
#[component(on_discard = crate::sync::mark_collider)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct ColliderDensity(pub f32);

impl Default for ColliderDensity {
    fn default() -> Self {
        Self(1.0)
    }
}

/// Makes a collider a sensor: it detects overlapping colliders, reported as
/// [`SensorEntered`](crate::SensorEntered) and [`SensorExited`](crate::SensorExited),
/// but nothing collides with it, it adds no mass to its body and scene queries do not
/// see it. Sensors do not detect other sensors.
///
/// A sensor without a [`RigidBody`] is static, and like any static collider it only
/// detects dynamic and kinematic bodies. Sensors do not detect cloth, soft bodies or
/// particles.
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Eq)]
#[component(on_discard = crate::sync::mark_collider)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct Sensor;

/// Takes a collider out of physics without removing it: it does not collide, is not
/// seen by scene queries, reports no events and adds no mass. Removing the component
/// restores it.
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Eq)]
#[component(on_discard = crate::sync::mark_collider)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct ColliderDisabled;

/// Makes a collider visible to scene queries only: nothing collides with it and it
/// adds no mass to its body. Cannot be combined with [`Sensor`] or
/// [`ExcludeFromQueries`].
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Eq)]
#[component(on_discard = crate::sync::mark_collider)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct QueryOnly;

/// Hides a collider from scene queries; it still collides, and characters still
/// collide with it.
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Eq)]
#[component(on_discard = crate::sync::mark_collider)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct ExcludeFromQueries;

/// Distances that control when contacts start and where bodies come to rest. The
/// resulting contact offset must exceed the rest offset, otherwise the collider gets a
/// [`PhysicsError`]. Offsets are not scaled with the entity.
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq)]
#[component(on_discard = crate::sync::mark_collider)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct ColliderOffsets {
    /// Contacts are generated once shapes are closer than this (`>= 0`). Larger values
    /// catch fast motion earlier but create more contacts. `None` keeps the PhysX
    /// default of `0.02 * length_scale`.
    pub contact: Option<f32>,
    /// Shapes come to rest at this distance from each other; negative values let them
    /// sink in. `None` keeps 0.
    pub rest: Option<f32>,
}

/// The rigid body a collider is attached to. Maintained by physics; do not insert it.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Eq)]
#[reflect(Component, Debug, PartialEq)]
pub struct ColliderOf {
    pub(crate) body: Entity,
}

impl ColliderOf {
    /// The entity of the rigid body or articulation link. A standalone collider
    /// acts as its own static body.
    pub fn body(&self) -> Entity {
        self.body
    }
}

/// Why physics could not create the PhysX object for this entity. Maintained by
/// physics: removed once the problem is fixed.
#[derive(Component, Reflect, Debug, Clone, PartialEq, Eq)]
#[reflect(Component, Debug, PartialEq)]
pub struct PhysicsError {
    /// The reason physics could not use the entity's current configuration.
    pub message: String,
}

/// Why a collider has no PhysX geometry.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum GeometryError {
    Invalid(String),
    /// The collider's mesh is not created yet.
    Pending(AssetId<ColliderMesh>),
}

impl From<String> for GeometryError {
    fn from(message: String) -> Self {
        Self::Invalid(message)
    }
}

/// The PhysX geometry of a collider and its pose in the collider's frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct ShapeGeometry {
    pub geometry: Geometry,
    /// Maps the PhysX convention onto the collider's: capsules along Y, half-spaces
    /// along their normal, height fields centered.
    pub pose: Isometry3d,
    /// A triangle mesh without a signed distance field or a height field, which
    /// dynamic bodies cannot have.
    pub volumeless: bool,
    /// A triangle mesh or height field, which cannot be a query shape.
    pub triangles: bool,
    /// Scale that could not be represented exactly.
    pub warning: Option<&'static str>,
}

/// Builds the PhysX shape for `collider`.
///
/// `collider_world` is the collider entity's world transform and `body_pose` the
/// pose of its body; `mesh_info` looks up created meshes. Returns the description and
/// an optional warning about scale that could not be represented exactly.
pub(crate) fn shape_desc(
    collider: &Collider,
    collider_world: &GlobalTransform,
    body_pose: Isometry3d,
    body_kind: RigidBody,
    material: crate::PhysicsMaterial,
    density: f32,
    mesh_info: impl Fn(AssetId<ColliderMesh>) -> Option<MeshInfo>,
) -> Result<(ShapeDesc, Option<&'static str>), GeometryError> {
    let (scale, rotation, translation) = collider_world.to_scale_rotation_translation();
    if matches!(collider, Collider::HalfSpace(_)) && body_kind != RigidBody::Static {
        return Err("half-space colliders can only belong to static bodies"
            .to_string()
            .into());
    }
    let shape = geometry(collider, scale, mesh_info)?;
    if shape.volumeless && body_kind == RigidBody::Dynamic {
        return Err(
            "height fields, and triangle meshes without a signed distance field \
             (`ColliderMesh::with_sdf`), can only belong to static or kinematic bodies"
                .to_string()
                .into(),
        );
    }

    if !(density.is_finite() && density > 0.0) {
        return Err(format!("collider density must be positive, got {density}").into());
    }
    if !(rotation.is_finite() && translation.is_finite()) {
        return Err("collider transform is not finite".to_string().into());
    }
    let inverse = body_pose.rotation.inverse();
    let shape_translation = translation + rotation * Vec3::from(shape.pose.translation);
    let local_pose = Isometry3d {
        rotation: inverse * rotation * shape.pose.rotation,
        translation: (inverse * (shape_translation - Vec3::from(body_pose.translation))).into(),
    };
    Ok((
        ShapeDesc {
            geometry: shape.geometry,
            local_pose,
            material,
            extra_materials: Vec::new(),
            density,
            role: ShapeRole::Solid,
            filter: ShapeFilter::default(),
            contact_offset: None,
            rest_offset: None,
        },
        shape.warning,
    ))
}

/// The PhysX geometry of `collider` at `scale`; `mesh_info` looks up created meshes.
pub(crate) fn geometry(
    collider: &Collider,
    scale: Vec3,
    mesh_info: impl Fn(AssetId<ColliderMesh>) -> Option<MeshInfo>,
) -> Result<ShapeGeometry, GeometryError> {
    let scale = scale.abs();
    let mut warning = None;
    let mut volumeless = false;
    let mut triangles = false;
    let uniform = |a: f32, b: f32| (a - b).abs() <= 1e-4 * a.max(b);
    let rotated = |rotation| Isometry3d::from_rotation(rotation);

    let (geometry, pose) = match collider {
        Collider::Sphere(s) => {
            if !(uniform(scale.x, scale.y) && uniform(scale.y, scale.z)) {
                warning = Some("non-uniform scale on a sphere; using the largest axis");
            }
            let radius = s.radius * scale.max_element();
            positive("sphere radius", radius)?;
            (Geometry::Sphere { radius }, Isometry3d::IDENTITY)
        }
        Collider::Cuboid(c) => {
            let half_extents = c.half_size * scale;
            positive("cuboid half size x", half_extents.x)?;
            positive("cuboid half size y", half_extents.y)?;
            positive("cuboid half size z", half_extents.z)?;
            (Geometry::Box { half_extents }, Isometry3d::IDENTITY)
        }
        Collider::Capsule(c) => {
            if !uniform(scale.x, scale.z) {
                warning = Some("non-uniform X/Z scale on a capsule; using the larger one");
            }
            let radius = c.radius * scale.x.max(scale.z);
            let half_height = c.half_length * scale.y;
            positive("capsule radius", radius)?;
            if half_height == 0.0 {
                (Geometry::Sphere { radius }, Isometry3d::IDENTITY)
            } else {
                positive("capsule half length", half_height)?;
                // PhysX capsules lie along X; rotate X onto Y.
                (
                    Geometry::Capsule {
                        radius,
                        half_height,
                    },
                    rotated(Quat::from_rotation_z(FRAC_PI_2)),
                )
            }
        }
        Collider::Cylinder(c) => {
            if !uniform(scale.x, scale.z) {
                warning = Some("non-uniform X/Z scale on a cylinder; using the larger one");
            }
            let radius = c.radius * scale.x.max(scale.z);
            let height = 2.0 * c.half_height * scale.y;
            positive("cylinder radius", radius)?;
            positive("cylinder height", height)?;
            // PhysX cylinders lie along X; rotate X onto Y.
            (
                Geometry::Cylinder { radius, height },
                rotated(Quat::from_rotation_z(FRAC_PI_2)),
            )
        }
        Collider::Cone(c) => {
            if !uniform(scale.x, scale.z) {
                warning = Some("non-uniform X/Z scale on a cone; using the larger one");
            }
            let radius = c.radius * scale.x.max(scale.z);
            let height = c.height * scale.y;
            positive("cone radius", radius)?;
            positive("cone height", height)?;
            // PhysX cones point along +X; rotate X onto Y.
            (
                Geometry::Cone { radius, height },
                rotated(Quat::from_rotation_z(FRAC_PI_2)),
            )
        }
        Collider::HalfSpace(plane) => {
            // PhysX planes are `x = 0` with normal +X; rotate X onto the normal.
            (
                Geometry::Plane,
                rotated(Quat::from_rotation_arc(Vec3::X, *plane.normal)),
            )
        }
        Collider::Mesh(handle) => {
            let id = handle.id();
            let info = mesh_info(id).ok_or(GeometryError::Pending(id))?;
            let mesh_scale = info.scale * scale;
            positive("mesh scale x", mesh_scale.x)?;
            positive("mesh scale y", mesh_scale.y)?;
            positive("mesh scale z", mesh_scale.z)?;
            volumeless = info.kind.is_volumeless();
            triangles = info.kind != MeshKind::Convex;
            (
                Geometry::Mesh {
                    mesh: id,
                    scale: mesh_scale,
                },
                Isometry3d::from_translation(info.offset * scale),
            )
        }
    };
    Ok(ShapeGeometry {
        geometry,
        pose,
        volumeless,
        triangles,
        warning,
    })
}

fn positive(what: &str, value: f32) -> Result<(), String> {
    if value.is_finite() && value > 0.0 {
        Ok(())
    } else {
        Err(format!("{what} must be positive and finite, got {value}"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn build(collider: Collider, transform: Transform) -> Result<ShapeDesc, GeometryError> {
        shape_desc(
            &collider,
            &GlobalTransform::from(transform),
            Isometry3d::IDENTITY,
            RigidBody::Dynamic,
            default(),
            1.0,
            |_| None,
        )
        .map(|(desc, _)| desc)
    }

    #[test]
    fn scale_is_baked_into_geometry() {
        let desc = build(
            Collider::sphere(0.5),
            Transform::from_scale(Vec3::splat(2.0)),
        )
        .unwrap();
        assert_eq!(desc.geometry, Geometry::Sphere { radius: 1.0 });

        let desc = build(
            Collider::cuboid(1.0, 2.0, 3.0),
            Transform::from_scale(Vec3::new(2.0, -1.0, 1.0)),
        )
        .unwrap();
        assert_eq!(
            desc.geometry,
            Geometry::Box {
                half_extents: Vec3::new(1.0, 1.0, 1.5)
            }
        );
    }

    #[test]
    fn capsule_is_rotated_onto_y() {
        let desc = build(Collider::capsule(0.5, 2.0), Transform::IDENTITY).unwrap();
        assert_eq!(
            desc.geometry,
            Geometry::Capsule {
                radius: 0.5,
                half_height: 1.0
            }
        );
        let axis = desc.local_pose.rotation * Vec3::X;
        assert!(axis.abs_diff_eq(Vec3::Y, 1e-6), "{axis}");
    }

    #[test]
    fn local_pose_is_relative_to_the_body() {
        let body = Isometry3d::new(Vec3::new(0.0, 1.0, 0.0), Quat::from_rotation_y(FRAC_PI_2));
        let (desc, _) = shape_desc(
            &Collider::sphere(1.0),
            &GlobalTransform::from_xyz(1.0, 1.0, 0.0),
            body,
            RigidBody::Dynamic,
            default(),
            1.0,
            |_| None,
        )
        .unwrap();
        // World +X is the body's local +Z after a quarter turn about Y.
        let local = Vec3::from(desc.local_pose.translation);
        assert!(local.abs_diff_eq(Vec3::Z, 1e-6), "{local}");
    }

    #[test]
    fn invalid_shapes_are_rejected() {
        assert!(build(Collider::sphere(0.0), Transform::IDENTITY).is_err());
        assert!(build(Collider::sphere(f32::NAN), Transform::IDENTITY).is_err());
        assert!(
            build(
                Collider::cuboid(1.0, 1.0, 1.0),
                Transform::from_scale(Vec3::ZERO)
            )
            .is_err()
        );
        assert!(build(Collider::half_space(Dir3::Y), Transform::IDENTITY).is_err());
    }

    #[test]
    fn mesh_colliders_wait_for_their_mesh_and_respect_body_types() {
        let handle = Handle::<ColliderMesh>::default();
        let id = handle.id();
        let collider = Collider::Mesh(handle);
        assert_eq!(
            build(collider.clone(), Transform::IDENTITY),
            Err(GeometryError::Pending(id))
        );

        let with = |info: MeshInfo, kind, transform: Transform| {
            shape_desc(
                &collider,
                &GlobalTransform::from(transform),
                Isometry3d::IDENTITY,
                kind,
                default(),
                1.0,
                move |_| Some(info),
            )
            .map(|(desc, _)| desc)
        };
        let triangles = MeshInfo {
            kind: MeshKind::Triangles,
            scale: Vec3::ONE,
            offset: Vec3::ZERO,
        };
        let dynamic = with(triangles, RigidBody::Dynamic, Transform::IDENTITY);
        assert!(
            matches!(dynamic, Err(GeometryError::Invalid(_))),
            "{dynamic:?}"
        );
        assert!(with(triangles, RigidBody::Kinematic, Transform::IDENTITY).is_ok());
        let sdf = MeshInfo {
            kind: MeshKind::SdfTriangles,
            ..triangles
        };
        assert!(with(sdf, RigidBody::Dynamic, Transform::IDENTITY).is_ok());

        // A height field's spacing and centering offset scale with the entity.
        let field = MeshInfo {
            kind: MeshKind::HeightField,
            scale: Vec3::new(0.5, 0.01, 0.25),
            offset: Vec3::new(-2.0, 0.0, -1.0),
        };
        let desc = with(
            field,
            RigidBody::Static,
            Transform::from_scale(Vec3::splat(2.0)),
        )
        .unwrap();
        assert_eq!(
            desc.geometry,
            Geometry::Mesh {
                mesh: id,
                scale: Vec3::new(1.0, 0.02, 0.5)
            }
        );
        let offset = Vec3::from(desc.local_pose.translation);
        assert!(
            offset.abs_diff_eq(Vec3::new(-4.0, 0.0, -2.0), 1e-6),
            "{offset}"
        );
    }
}
