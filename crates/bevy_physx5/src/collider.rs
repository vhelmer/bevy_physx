//! Collision shapes.

use std::f32::consts::FRAC_PI_2;

use bevy::math::Isometry3d;
use bevy::prelude::*;

use crate::RigidBody;
use crate::backend::{Geometry, ShapeDesc, ShapeFilter};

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
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq)]
#[component(on_discard = crate::sync::mark_collider)]
#[require(Transform)]
#[reflect(Component, Debug, PartialEq)]
#[non_exhaustive]
pub enum Collider {
    Sphere(Sphere),
    Cuboid(Cuboid),
    /// A capsule along the local Y axis.
    Capsule(Capsule3d),
    /// Everything below an infinite plane through the entity's origin, whose normal
    /// points out of the solid side. Only for static bodies.
    HalfSpace(InfinitePlane3d),
}

impl Collider {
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

    /// A half-space whose surface passes through the entity's origin.
    pub fn half_space(normal: Dir3) -> Self {
        Self::HalfSpace(InfinitePlane3d { normal })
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
/// detects dynamic and kinematic bodies.
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Eq)]
#[component(on_discard = crate::sync::mark_collider)]
#[reflect(Component, Default, Debug, PartialEq)]
pub struct Sensor;

/// The rigid body a collider is attached to. Maintained by physics; do not insert it.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Eq)]
#[reflect(Component, Debug, PartialEq)]
pub struct ColliderOf {
    pub(crate) body: Entity,
}

impl ColliderOf {
    /// The entity of the body. For a collider without a [`RigidBody`] above it, this
    /// is the collider itself, which then acts as a static body.
    pub fn body(&self) -> Entity {
        self.body
    }
}

/// Why physics could not create the PhysX object for this entity. Maintained by
/// physics: removed once the problem is fixed.
#[derive(Component, Reflect, Debug, Clone, PartialEq, Eq)]
#[reflect(Component, Debug, PartialEq)]
pub struct PhysicsError {
    pub message: String,
}

/// Builds the PhysX shape for `collider`.
///
/// `collider_world` is the collider entity's world transform and `body_pose` the
/// pose of its body. Returns the description and an optional warning about scale that
/// could not be represented exactly.
pub(crate) fn shape_desc(
    collider: &Collider,
    collider_world: &GlobalTransform,
    body_pose: Isometry3d,
    body_kind: RigidBody,
    material: crate::PhysicsMaterial,
    density: f32,
) -> Result<(ShapeDesc, Option<&'static str>), String> {
    let (scale, rotation, translation) = collider_world.to_scale_rotation_translation();
    if matches!(collider, Collider::HalfSpace(_)) && body_kind != RigidBody::Static {
        return Err("half-space colliders can only belong to static bodies".into());
    }
    let (geometry, shape_rotation, warning) = geometry(collider, scale)?;

    if !(density.is_finite() && density > 0.0) {
        return Err(format!("collider density must be positive, got {density}"));
    }
    if !(rotation.is_finite() && translation.is_finite()) {
        return Err("collider transform is not finite".into());
    }
    let inverse = body_pose.rotation.inverse();
    let local_pose = Isometry3d {
        rotation: inverse * rotation * shape_rotation,
        translation: (inverse * (translation - Vec3::from(body_pose.translation))).into(),
    };
    Ok((
        ShapeDesc {
            geometry,
            local_pose,
            material,
            density,
            sensor: false,
            filter: ShapeFilter::default(),
        },
        warning,
    ))
}

/// The PhysX geometry of `collider` at `scale`, the rotation that maps the PhysX
/// convention onto the collider's (capsules along Y, half-spaces along their normal),
/// and an optional warning about scale that could not be represented exactly.
pub(crate) fn geometry(
    collider: &Collider,
    scale: Vec3,
) -> Result<(Geometry, Quat, Option<&'static str>), String> {
    let scale = scale.abs();
    let mut warning = None;
    let uniform = |a: f32, b: f32| (a - b).abs() <= 1e-4 * a.max(b);

    let (geometry, rotation) = match *collider {
        Collider::Sphere(s) => {
            if !(uniform(scale.x, scale.y) && uniform(scale.y, scale.z)) {
                warning = Some("non-uniform scale on a sphere; using the largest axis");
            }
            let radius = s.radius * scale.max_element();
            positive("sphere radius", radius)?;
            (Geometry::Sphere { radius }, Quat::IDENTITY)
        }
        Collider::Cuboid(c) => {
            let half_extents = c.half_size * scale;
            positive("cuboid half size x", half_extents.x)?;
            positive("cuboid half size y", half_extents.y)?;
            positive("cuboid half size z", half_extents.z)?;
            (Geometry::Box { half_extents }, Quat::IDENTITY)
        }
        Collider::Capsule(c) => {
            if !uniform(scale.x, scale.z) {
                warning = Some("non-uniform X/Z scale on a capsule; using the larger one");
            }
            let radius = c.radius * scale.x.max(scale.z);
            let half_height = c.half_length * scale.y;
            positive("capsule radius", radius)?;
            if half_height == 0.0 {
                (Geometry::Sphere { radius }, Quat::IDENTITY)
            } else {
                positive("capsule half length", half_height)?;
                // PhysX capsules lie along X; rotate X onto Y.
                (
                    Geometry::Capsule {
                        radius,
                        half_height,
                    },
                    Quat::from_rotation_z(FRAC_PI_2),
                )
            }
        }
        Collider::HalfSpace(plane) => {
            // PhysX planes are `x = 0` with normal +X; rotate X onto the normal.
            (
                Geometry::Plane,
                Quat::from_rotation_arc(Vec3::X, *plane.normal),
            )
        }
    };
    Ok((geometry, rotation, warning))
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

    fn build(collider: Collider, transform: Transform) -> Result<ShapeDesc, String> {
        shape_desc(
            &collider,
            &GlobalTransform::from(transform),
            Isometry3d::IDENTITY,
            RigidBody::Dynamic,
            default(),
            1.0,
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
}
