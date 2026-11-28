//! Creating and dropping apps must not leak PhysX objects.
//!
//! This file has a single test: PhysX object counts are process-wide, so parallel tests
//! in the same binary would disturb them.

mod common;

use core::ptr;

use bevy_physx5_sys as sys;
use common::*;

fn object_counts(physics: *mut sys::BpxPhysics) -> sys::BpxObjectCounts {
    let mut counts = sys::BpxObjectCounts::default();
    // SAFETY: `physics` is a live handle held by this test; `counts` is a valid out-pointer.
    unsafe { sys::bpx_physics_object_counts(physics, &mut counts) };
    counts
}

#[test]
fn apps_release_their_physx_objects() {
    // Hold our own reference so the counts stay observable after the apps drop theirs.
    let desc = sys::BpxPhysicsDesc {
        length_scale: 1.0,
        speed_scale: 10.0,
    };
    let mut physics = ptr::null_mut();
    // SAFETY: valid descriptor and out-pointer.
    let status = unsafe { sys::bpx_physics_acquire(&desc, &mut physics) };
    assert_eq!(status, sys::BPX_OK);
    let baseline = object_counts(physics);

    {
        let mut first = test_app();
        let mut second = test_app();
        step(&mut first, 3);
        step(&mut second, 3);
        assert_eq!(object_counts(physics).scenes, baseline.scenes + 2);
    }

    let after = object_counts(physics);
    assert_eq!(after.scenes, baseline.scenes);
    assert_eq!(after.shapes, baseline.shapes);
    assert_eq!(after.materials, baseline.materials);

    // SAFETY: releases the reference acquired above, exactly once.
    unsafe { sys::bpx_physics_release(physics) };
}
