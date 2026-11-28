//! End-to-end checks of the bridge against the linked PhysX SDK.
//!
//! All checks live in one test function: the PhysX foundation is process-wide, so the
//! object-count assertions would race with other tests running in parallel threads.

use core::ptr;

use bevy_physx5_sys::*;

const IDENTITY: BpxTransform = BpxTransform {
    rotation: BpxQuat {
        x: 0.0,
        y: 0.0,
        z: 0.0,
        w: 1.0,
    },
    translation: BpxVec3 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    },
};

fn assert_ok(status: BpxStatus, what: &str) {
    assert_eq!(status, BPX_OK, "{what} failed with status {status}");
}

fn drain_errors(physics: *mut BpxPhysics) -> Vec<String> {
    let mut out = Vec::new();
    // SAFETY: BpxErrorReport is plain data; all-zero is a valid value.
    let mut report: BpxErrorReport = unsafe { core::mem::zeroed() };
    // SAFETY: `physics` is a live handle and `report` is a valid out-pointer.
    while unsafe { bpx_physics_pop_error(physics, &mut report) } {
        // SAFETY: the bridge always NUL-terminates `message`.
        let message = unsafe { core::ffi::CStr::from_ptr(report.message.as_ptr()) };
        out.push(format!("[{}] {}", report.code, message.to_string_lossy()));
    }
    out
}

#[test]
fn bridge_end_to_end() {
    // SAFETY: plain getters without preconditions.
    let (abi, version) = unsafe { (bpx_bridge_abi_version(), bpx_physx_version()) };
    assert_eq!(abi, BPX_BRIDGE_ABI_VERSION);
    assert_eq!(decode_physx_version(version), (5, 13, 0));

    let desc = BpxPhysicsDesc {
        length_scale: 1.0,
        speed_scale: 10.0,
    };
    let mut physics = ptr::null_mut();
    let mut second = ptr::null_mut();
    // SAFETY: valid descriptor and out-pointers.
    unsafe {
        assert_ok(bpx_physics_acquire(&desc, &mut physics), "acquire");
        assert_ok(bpx_physics_acquire(&desc, &mut second), "second acquire");
    }
    assert_eq!(physics, second, "physics is a shared singleton");

    let incompatible = BpxPhysicsDesc {
        length_scale: 2.0,
        speed_scale: 10.0,
    };
    let mut third = ptr::null_mut();
    // SAFETY: valid descriptor and out-pointer.
    let status = unsafe { bpx_physics_acquire(&incompatible, &mut third) };
    assert_eq!(status, BPX_ERR_INCOMPATIBLE);
    assert!(third.is_null(), "out-parameter untouched on failure");

    // SAFETY: the extra reference was acquired above.
    unsafe { bpx_physics_release(second) };

    let mut baseline = BpxObjectCounts::default();
    // SAFETY: live handle, valid out-pointer.
    unsafe { bpx_physics_object_counts(physics, &mut baseline) };

    let scene_desc = BpxSceneDesc {
        gravity: BpxVec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        },
        worker_threads: 2,
        solver: BPX_SOLVER_PGS,
        broad_phase: BPX_BROAD_PHASE_PABP,
        flags: 0,
        scratch_blocks: 4,
    };
    let mut scene = ptr::null_mut();
    // SAFETY: valid physics handle, descriptor and out-pointer.
    unsafe { assert_ok(bpx_scene_create(physics, &scene_desc, &mut scene), "scene") };

    let mut material = ptr::null_mut();
    let material_desc = BpxMaterialDesc {
        static_friction: 0.5,
        dynamic_friction: 0.5,
        restitution: 0.0,
        friction_combine: BPX_COMBINE_AVERAGE,
        restitution_combine: BPX_COMBINE_MAX,
    };
    // SAFETY: valid handle, descriptor and out-pointer.
    let status = unsafe { bpx_material_create(physics, &material_desc, &mut material) };
    assert_ok(status, "material");

    // A ball dropped from 10 m; no ground, so it is in free fall for the whole test.
    let ball_desc = BpxActorDesc {
        body_type: BPX_BODY_DYNAMIC,
        pose: BpxTransform {
            translation: BpxVec3 {
                x: 0.0,
                y: 10.0,
                z: 0.0,
            },
            ..IDENTITY
        },
        user_data: 42,
    };
    let mut ball = ptr::null_mut();
    let mut shape = ptr::null_mut();
    let sphere = BpxShapeDesc {
        geometry: BpxGeometry {
            kind: BPX_GEOMETRY_SPHERE,
            params: [0.5, 0.0, 0.0],
        },
        local_pose: IDENTITY,
        material,
        flags: BPX_SHAPE_FLAG_SIMULATION | BPX_SHAPE_FLAG_SCENE_QUERY,
        user_data: 7,
    };
    // SAFETY: valid scene, descriptors and out-pointers; `ball` is live after create.
    unsafe {
        assert_ok(bpx_actor_create(scene, &ball_desc, &mut ball), "ball");
        assert_ok(
            bpx_actor_attach_shape(ball, &sphere, &mut shape),
            "ball shape",
        );
        let shapes = [shape.cast_const()];
        assert_ok(
            bpx_actor_update_mass(ball, shapes.as_ptr(), [1000.0].as_ptr(), 1, ptr::null()),
            "ball mass",
        );
    }

    // A plane geometry on a dynamic body is rejected by the bridge before PhysX sees it.
    let plane = BpxShapeDesc {
        geometry: BpxGeometry {
            kind: BPX_GEOMETRY_PLANE,
            params: [0.0; 3],
        },
        ..sphere
    };
    let mut rejected = ptr::null_mut();
    // SAFETY: valid actor, descriptor and out-pointer.
    let status = unsafe { bpx_actor_attach_shape(ball, &plane, &mut rejected) };
    assert_eq!(status, BPX_ERR_INVALID_ARGUMENT);

    let mut mass = 0.0;
    // SAFETY: valid actor and out-pointer.
    unsafe { assert_ok(bpx_actor_get_mass(ball, &mut mass), "mass") };
    let expected_mass = 1000.0 * 4.0 / 3.0 * core::f32::consts::PI * 0.5f32.powi(3);
    assert!(
        (mass - expected_mass).abs() < 1e-2,
        "mass {mass} != {expected_mass}"
    );

    // SAFETY: valid scene handle.
    assert_eq!(unsafe { bpx_scene_rigid_actor_count(scene) }, 1);

    // One second of simulation at 60 Hz.
    let dt = 1.0 / 60.0;
    for _ in 0..60 {
        // SAFETY: valid scene; no other access to it is in progress.
        unsafe { assert_ok(bpx_scene_step(scene, dt), "step") };
    }
    // SAFETY: invalid dt is rejected without touching the scene.
    let status = unsafe { bpx_scene_step(scene, -1.0) };
    assert_eq!(status, BPX_ERR_INVALID_ARGUMENT);

    // SAFETY: `ball` is live.
    let pose = unsafe { bpx_actor_get_pose(ball) };
    // Semi-implicit Euler over 60 steps: y = 10 - g * dt^2 * n(n+1)/2.
    let expected_y = 10.0 - 9.81 * dt * dt * (60.0 * 61.0 / 2.0);
    assert!(
        (pose.translation.y - expected_y).abs() < 1e-2,
        "y {} != {expected_y}",
        pose.translation.y
    );

    let mut velocity = BpxVec3::default();
    let mut angular = BpxVec3::default();
    // SAFETY: valid actor and out-pointers.
    let status = unsafe { bpx_actor_get_velocities(ball, &mut velocity, &mut angular) };
    assert_ok(status, "velocity");
    assert!((velocity.y + 9.81).abs() < 1e-2, "vy {}", velocity.y);

    // The falling ball is reported as active, with its user data, pose and velocity.
    let mut active = [BpxActiveActor::default(); 4];
    // SAFETY: valid scene; buffer of the stated capacity.
    let count = unsafe { bpx_scene_active_actors(scene, active.as_mut_ptr(), active.len() as u32) };
    assert_eq!(count, 1);
    assert_eq!(active[0].user_data, 42);
    assert_eq!(active[0].pose.translation.y, pose.translation.y);
    assert_eq!(active[0].linear_velocity.y, velocity.y);
    // SAFETY: `ball` is live.
    assert_eq!(unsafe { bpx_actor_get_user_data(ball) }, 42);

    // Kinematic bodies move to their target and reject teleports and velocities.
    let target = BpxTransform {
        translation: BpxVec3 {
            x: 1.0,
            y: 2.0,
            z: 3.0,
        },
        ..IDENTITY
    };
    let zero = BpxVec3::default();
    // SAFETY: `ball` is live and the scene is idle.
    unsafe {
        assert_ok(
            bpx_actor_set_body_type(ball, BPX_BODY_KINEMATIC),
            "to kinematic",
        );
        assert_eq!(
            bpx_actor_set_global_pose(ball, target, true),
            BPX_ERR_INVALID_ARGUMENT
        );
        assert_eq!(
            bpx_actor_set_velocities(ball, zero, zero, true),
            BPX_ERR_INVALID_ARGUMENT
        );
        assert_ok(bpx_actor_set_kinematic_target(ball, target), "target");
        assert_ok(bpx_scene_step(scene, dt), "kinematic step");
        let moved = bpx_actor_get_pose(ball);
        assert!(
            (moved.translation.x - 1.0).abs() < 1e-5,
            "{:?}",
            moved.translation
        );
        assert!(
            (moved.translation.z - 3.0).abs() < 1e-5,
            "{:?}",
            moved.translation
        );
        assert_ok(
            bpx_actor_set_body_type(ball, BPX_BODY_DYNAMIC),
            "to dynamic",
        );
        assert_ok(
            bpx_actor_set_velocities(ball, zero, zero, true),
            "velocities",
        );
    }

    // Unnormalized rotations are rejected.
    let skewed = BpxTransform {
        rotation: BpxQuat {
            x: 1.0,
            y: 1.0,
            z: 0.0,
            w: 1.0,
        },
        ..IDENTITY
    };
    // SAFETY: `ball` is live.
    let status = unsafe { bpx_actor_set_global_pose(ball, skewed, true) };
    assert_eq!(status, BPX_ERR_INVALID_ARGUMENT);

    // Detaching the only shape releases it; mass falls back to 1.
    let mut counts = BpxObjectCounts::default();
    // SAFETY: live handles; `shape` belongs to `ball` and is detached exactly once.
    unsafe {
        bpx_actor_detach_shape(ball, shape);
        bpx_physics_object_counts(physics, &mut counts);
        assert_eq!(counts.shapes, baseline.shapes);
        let status = bpx_actor_update_mass(ball, ptr::null(), ptr::null(), 0, ptr::null());
        assert_ok(status, "mass");
        assert_ok(bpx_actor_get_mass(ball, &mut mass), "mass");
    }
    assert_eq!(mass, 1.0);

    // Mass overrides replace the computed values.
    let heavy = BpxMassOverride {
        flags: BPX_MASS_OVERRIDE_MASS,
        mass: 4.0,
        ..Default::default()
    };
    // SAFETY: `ball` is live; `heavy` and `invalid` are valid pointers for the calls.
    unsafe {
        let status = bpx_actor_update_mass(ball, ptr::null(), ptr::null(), 0, &heavy);
        assert_ok(status, "override");
        assert_ok(bpx_actor_get_mass(ball, &mut mass), "mass");
        let invalid = BpxMassOverride {
            mass: -1.0,
            ..heavy
        };
        let status = bpx_actor_update_mass(ball, ptr::null(), ptr::null(), 0, &invalid);
        assert_eq!(status, BPX_ERR_INVALID_ARGUMENT);
    }
    assert_eq!(mass, 4.0);

    // Without gravity, an impulse of 8 changes the velocity of a mass of 4 by 2.
    let properties = BpxBodyProperties {
        linear_damping: 0.0,
        angular_damping: 0.0,
        max_linear_velocity: 1e16,
        max_angular_velocity: 100.0,
        sleep_threshold: 0.0,
        lock_flags: BPX_LOCK_LINEAR_Y,
        flags: BPX_BODY_FLAG_DISABLE_GRAVITY | BPX_BODY_FLAG_CCD,
    };
    let impulse = BpxVec3 {
        x: 8.0,
        y: 8.0,
        z: 0.0,
    };
    // SAFETY: `ball` is live and the scene is idle between calls.
    unsafe {
        assert_ok(bpx_actor_set_properties(ball, &properties), "properties");
        let invalid = BpxBodyProperties {
            linear_damping: -1.0,
            ..properties
        };
        let status = bpx_actor_set_properties(ball, &invalid);
        assert_eq!(status, BPX_ERR_INVALID_ARGUMENT);
        assert_ok(
            bpx_actor_set_velocities(ball, zero, zero, true),
            "velocities",
        );
        let status = bpx_actor_add_force(ball, impulse, zero, BPX_FORCE_MODE_IMPULSE, true);
        assert_ok(status, "impulse");
        assert_ok(bpx_scene_step(scene, dt), "impulse step");
        let status = bpx_actor_get_velocities(ball, &mut velocity, &mut angular);
        assert_ok(status, "velocity");
    }
    // Y is locked, so only the X part acts.
    assert!((velocity.x - 2.0).abs() < 1e-4, "{velocity:?}");
    assert_eq!(velocity.y, 0.0);

    // Sleep requests are reported by the next step.
    let mut sleeping = false;
    let mut events = [BpxSleepEvent::default(); 4];
    // SAFETY: `ball` is live; buffers have the stated capacity.
    unsafe {
        assert_ok(bpx_actor_put_to_sleep(ball), "sleep");
        assert_ok(bpx_actor_is_sleeping(ball, &mut sleeping), "is sleeping");
        assert!(sleeping);
        assert_ok(bpx_scene_step(scene, dt), "sleep step");
        let n = bpx_scene_sleep_events(scene, events.as_mut_ptr(), 4);
        assert_eq!(n, 1);
        assert_eq!((events[0].user_data, events[0].asleep), (42, 1));

        assert_ok(bpx_actor_wake_up(ball), "wake");
        assert_ok(bpx_scene_step(scene, dt), "wake step");
        let n = bpx_scene_sleep_events(scene, events.as_mut_ptr(), 4);
        assert_eq!(n, 1);
        assert_eq!((events[0].user_data, events[0].asleep), (42, 0));
        assert_ok(bpx_scene_step(scene, dt), "quiet step");
        assert_eq!(bpx_scene_sleep_events(scene, ptr::null_mut(), 0), 0);
    }

    // Debug visualization draws the ball's sphere once enabled, and nothing otherwise.
    // SAFETY: `scene` is live; the buffer has `lines.len()` elements.
    unsafe {
        assert_eq!(bpx_scene_debug_lines(scene, ptr::null_mut(), 0), 0);
        let flags = BPX_DEBUG_COLLISION_SHAPES | BPX_DEBUG_ACTOR_AXES;
        assert_ok(
            bpx_scene_set_debug_visualization(scene, 1.0, flags),
            "debug on",
        );
        let status = bpx_scene_set_debug_visualization(scene, -1.0, flags);
        assert_eq!(status, BPX_ERR_INVALID_ARGUMENT);
        assert_ok(bpx_scene_step(scene, dt), "debug step");
        let n = bpx_scene_debug_lines(scene, ptr::null_mut(), 0);
        assert!(n > 3, "{n} debug lines");
        let mut lines = vec![BpxDebugLine::default(); n as usize];
        assert_eq!(bpx_scene_debug_lines(scene, lines.as_mut_ptr(), n), n);
        assert!(
            lines
                .iter()
                .all(|l| l.start.x.is_finite() && l.end.y.is_finite())
        );
        assert!(lines.iter().any(|l| l.start_color != 0));

        assert_ok(
            bpx_scene_set_debug_visualization(scene, 0.0, flags),
            "debug off",
        );
        assert_ok(bpx_scene_step(scene, dt), "quiet step");
        assert_eq!(bpx_scene_debug_lines(scene, ptr::null_mut(), 0), 0);
    }

    let errors = drain_errors(physics);
    assert!(errors.is_empty(), "unexpected PhysX errors: {errors:?}");

    // Tear down and verify that nothing leaked.
    // SAFETY: each handle is released exactly once, children before parents.
    unsafe {
        bpx_actor_release(ball);
        bpx_material_release(material);
        bpx_scene_release(scene);
    }
    let mut after = BpxObjectCounts::default();
    // SAFETY: live handle, valid out-pointer.
    unsafe { bpx_physics_object_counts(physics, &mut after) };
    assert_eq!(after.scenes, baseline.scenes);
    assert_eq!(after.shapes, baseline.shapes);
    assert_eq!(after.materials, baseline.materials);

    // SAFETY: last reference.
    unsafe { bpx_physics_release(physics) };
}
