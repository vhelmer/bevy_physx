//! Conversions between Bevy math types and bridge PODs.

use bevy::math::{Isometry3d, Quat, Vec3, Vec3A};
use bevy_physx5_sys as sys;

pub(crate) fn vec3(v: Vec3) -> sys::BpxVec3 {
    sys::BpxVec3 {
        x: v.x,
        y: v.y,
        z: v.z,
    }
}

pub(crate) fn to_vec3(v: sys::BpxVec3) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

/// Converts a pose, renormalizing the rotation: PhysX rejects quaternions that drifted
/// away from unit length, which accumulated Bevy rotations do.
pub(crate) fn pose(iso: Isometry3d) -> sys::BpxTransform {
    let q = iso.rotation.normalize();
    sys::BpxTransform {
        rotation: sys::BpxQuat {
            x: q.x,
            y: q.y,
            z: q.z,
            w: q.w,
        },
        translation: vec3(iso.translation.into()),
    }
}

pub(crate) fn isometry(t: sys::BpxTransform) -> Isometry3d {
    let q = t.rotation;
    Isometry3d {
        rotation: Quat::from_xyzw(q.x, q.y, q.z, q.w),
        translation: Vec3A::from(to_vec3(t.translation)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vec3_round_trips() {
        let v = Vec3::new(1.0, -2.0, 3.5);
        assert_eq!(to_vec3(vec3(v)), v);
    }

    #[test]
    fn pose_round_trips_and_normalizes() {
        let iso = Isometry3d::new(Vec3::new(1.0, 2.0, 3.0), Quat::from_rotation_y(0.5));
        let back = isometry(pose(iso));
        assert!(back.rotation.abs_diff_eq(iso.rotation, 1e-6));
        assert_eq!(back.translation, iso.translation);

        let drifted = Isometry3d::from_rotation(Quat::from_xyzw(0.0, 0.0, 0.0, 2.0));
        let q = pose(drifted).rotation;
        assert_eq!((q.x, q.y, q.z, q.w), (0.0, 0.0, 0.0, 1.0));
    }
}
