//! Conversions between Bevy math types and bridge PODs.

use bevy::math::Vec3;
use bevy_physx5_sys as sys;

pub(crate) fn vec3(v: Vec3) -> sys::BpxVec3 {
    sys::BpxVec3 {
        x: v.x,
        y: v.y,
        z: v.z,
    }
}

#[cfg(test)]
pub(crate) fn to_vec3(v: sys::BpxVec3) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vec3_round_trips() {
        let v = Vec3::new(1.0, -2.0, 3.5);
        assert_eq!(to_vec3(vec3(v)), v);
    }
}
