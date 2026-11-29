//! Concurrent use of the process-wide PhysX foundation.
//!
//! Its own test binary, so that no other test holds the shared physics while this
//! one releases and recreates it.

use core::ptr;
use std::thread;

use bevy_physx5_sys::*;

const DESC: BpxPhysicsDesc = BpxPhysicsDesc {
    length_scale: 1.0,
    speed_scale: 10.0,
};

fn assert_ok(status: BpxStatus, what: &str) {
    assert_eq!(status, BPX_OK, "{what} failed with status {status}");
}

/// Acquires physics and creates a scene with a controller, which creates the
/// scene's controller manager, then releases everything.
fn scene_with_controller() {
    let mut physics = ptr::null_mut();
    // SAFETY: valid descriptor and out-pointer.
    unsafe { assert_ok(bpx_physics_acquire(&DESC, &mut physics), "acquire") };
    let scene_desc = BpxSceneDesc {
        gravity: BpxVec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        },
        worker_threads: 0,
        solver: BPX_SOLVER_PGS,
        broad_phase: BPX_BROAD_PHASE_PABP,
        flags: 0,
        scratch_blocks: 0,
        gpu_mode: BPX_GPU_OFF,
        bounce_threshold_velocity: 0.0,
    };
    let mut scene = ptr::null_mut();
    // SAFETY: live physics; valid descriptor and out-pointer.
    unsafe { assert_ok(bpx_scene_create(physics, &scene_desc, &mut scene), "scene") };
    let desc = BpxControllerDesc {
        center: BpxVec3 {
            x: 0.0,
            y: 1.0,
            z: 0.0,
        },
        up: BpxVec3 {
            x: 0.0,
            y: 1.0,
            z: 0.0,
        },
        shape: BPX_CONTROLLER_CAPSULE,
        size: [0.3, 1.0, 0.0],
        step_offset: 0.2,
        contact_offset: 0.02,
        slope_cosine: 0.7,
        memberships: !0,
        filters: !0,
        user_data: 1,
    };
    let mut controller = ptr::null_mut();
    // SAFETY: live scene; valid descriptor and out-pointer. The controller, scene
    // and physics are released in reverse order of creation.
    unsafe {
        assert_ok(
            bpx_controller_create(scene, &desc, &mut controller),
            "controller",
        );
        bpx_controller_release(controller);
        bpx_scene_release(scene);
        bpx_physics_release(physics);
    }
}

#[test]
fn controller_managers_on_many_threads_keep_the_foundation_consistent() {
    // Holds physics, so that the threads share one foundation.
    let mut physics = ptr::null_mut();
    // SAFETY: valid descriptor and out-pointer.
    unsafe { assert_ok(bpx_physics_acquire(&DESC, &mut physics), "acquire") };
    thread::scope(|scope| {
        for _ in 0..16 {
            scope.spawn(|| {
                for _ in 0..500 {
                    scene_with_controller();
                }
            });
        }
    });
    let mut report = BpxErrorReport::default();
    // SAFETY: live physics; valid out-pointer.
    let error = unsafe { bpx_physics_pop_error(physics, &mut report) };
    assert!(!error, "PhysX reported an error with code {}", report.code);
    // SAFETY: the reference acquired above.
    unsafe { bpx_physics_release(physics) };

    // The foundation was destroyed with the last reference, so it can be created again.
    let mut again = ptr::null_mut();
    // SAFETY: valid descriptor and out-pointer.
    unsafe {
        assert_ok(
            bpx_physics_acquire(&DESC, &mut again),
            "acquire after release",
        );
        bpx_physics_release(again);
    }
}
