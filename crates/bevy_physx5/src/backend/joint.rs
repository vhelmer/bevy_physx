//! Converts joint configurations into bridge descriptors.

use bevy::prelude::Entity;
use bevy_physx5_sys as sys;

use super::convert;
use crate::joint::{JointDescription, JointKind};
use crate::{D6Drive, D6Motion, JointLimit, JointSpring};

fn limit_spring(spring: Option<JointSpring>) -> sys::BpxLimitSpring {
    spring.map_or_else(sys::BpxLimitSpring::default, |s| sys::BpxLimitSpring {
        stiffness: s.stiffness,
        damping: s.damping,
    })
}

fn range(limit: Option<JointLimit>) -> sys::BpxJointRange {
    limit.map_or_else(sys::BpxJointRange::default, |limit| sys::BpxJointRange {
        min: limit.min,
        max: limit.max,
        spring: limit_spring(limit.spring),
        enabled: true,
    })
}

pub(super) fn axis_motion(motion: D6Motion) -> sys::BpxD6AxisMotion {
    match motion {
        D6Motion::Locked => sys::BpxD6AxisMotion {
            mode: sys::BPX_D6_LOCKED,
            ..Default::default()
        },
        D6Motion::Limited(limit) => sys::BpxD6AxisMotion {
            mode: sys::BPX_D6_LIMITED,
            min: limit.min,
            max: limit.max,
            spring: limit_spring(limit.spring),
        },
        D6Motion::Free => sys::BpxD6AxisMotion {
            mode: sys::BPX_D6_FREE,
            ..Default::default()
        },
    }
}

pub(super) fn d6_drive(drive: Option<D6Drive>) -> sys::BpxD6Drive {
    drive.map_or_else(sys::BpxD6Drive::default, |drive| sys::BpxD6Drive {
        stiffness: drive.stiffness,
        damping: drive.damping,
        force_limit: drive.force_limit,
        acceleration: drive.acceleration,
        enabled: true,
    })
}

pub(super) fn descriptor(entity: Entity, desc: &JointDescription) -> sys::BpxJointDesc {
    let (kind, options) = match desc.kind {
        JointKind::Fixed => (sys::BPX_JOINT_FIXED, sys::BpxJointOptions::default()),
        JointKind::Revolute(joint) => {
            let mut revolute = sys::BpxRevoluteJointOptions {
                limit: range(joint.limit),
                ..Default::default()
            };
            if let Some(drive) = joint.drive {
                revolute.drive_enabled = true;
                revolute.target_velocity = drive.velocity;
                revolute.torque_limit = drive.torque_limit;
                revolute.free_spin = drive.free_spin;
            }
            (sys::BPX_JOINT_REVOLUTE, sys::BpxJointOptions { revolute })
        }
        JointKind::Prismatic(joint) => (
            sys::BPX_JOINT_PRISMATIC,
            sys::BpxJointOptions {
                prismatic: range(joint.limit),
            },
        ),
        JointKind::Spherical(joint) => {
            let spherical =
                joint
                    .cone
                    .map_or_else(sys::BpxSphericalJointOptions::default, |cone| {
                        sys::BpxSphericalJointOptions {
                            y_angle: cone.y_angle,
                            z_angle: cone.z_angle,
                            cone_enabled: true,
                        }
                    });
            (sys::BPX_JOINT_SPHERICAL, sys::BpxJointOptions { spherical })
        }
        JointKind::Distance(joint) => {
            let mut distance = sys::BpxDistanceJointOptions {
                min_distance: joint.min_distance.unwrap_or_default(),
                max_distance: joint.max_distance.unwrap_or_default(),
                min_enabled: joint.min_distance.is_some(),
                max_enabled: joint.max_distance.is_some(),
                tolerance: joint.tolerance,
                ..Default::default()
            };
            if let Some(spring) = joint.spring {
                distance.spring_enabled = true;
                distance.stiffness = spring.stiffness;
                distance.damping = spring.damping;
            }
            (sys::BPX_JOINT_DISTANCE, sys::BpxJointOptions { distance })
        }
        JointKind::D6(joint) => (
            sys::BPX_JOINT_D6,
            sys::BpxJointOptions {
                d6: sys::BpxD6JointOptions {
                    motion: joint.motion.map(axis_motion),
                    drives: joint.drives.map(d6_drive),
                    slerp_drive: d6_drive(joint.slerp_drive),
                    drive_pose: convert::pose(joint.drive_pose),
                    drive_linear_velocity: convert::vec3(joint.drive_linear_velocity),
                    drive_angular_velocity: convert::vec3(joint.drive_angular_velocity),
                },
            },
        ),
    };

    sys::BpxJointDesc {
        base: sys::BpxFixedJointDesc {
            local_frame0: convert::pose(desc.frames[0]),
            local_frame1: convert::pose(desc.frames[1]),
            break_force: desc.break_force,
            break_torque: desc.break_torque,
            user_data: entity.to_bits(),
            flags: if desc.collision {
                sys::BPX_JOINT_FLAG_COLLISION
            } else {
                0
            },
        },
        kind,
        options,
    }
}
