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

const ALL: BpxFilter = BpxFilter {
    memberships: !0,
    filters: !0,
    flags: 0,
};

fn at(x: f32, y: f32) -> BpxTransform {
    BpxTransform {
        translation: BpxVec3 { x, y, z: 0.0 },
        ..IDENTITY
    }
}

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
        gpu_mode: BPX_GPU_OFF,
        bounce_threshold_velocity: 0.0,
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
        ..Default::default()
    };
    let mut ball = ptr::null_mut();
    let mut shape = ptr::null_mut();
    let sphere = BpxShapeDesc {
        geometry: BpxGeometry {
            kind: BPX_GEOMETRY_SPHERE,
            params: [0.5, 0.0, 0.0],
            mesh: ptr::null(),
        },
        local_pose: IDENTITY,
        material,
        flags: BPX_SHAPE_FLAG_SIMULATION | BPX_SHAPE_FLAG_SCENE_QUERY,
        filter: ALL,
        user_data: 7,
        filter_id: 0,
        contact_offset: f32::NAN,
        rest_offset: f32::NAN,
        extra_materials: ptr::null(),
        extra_material_count: 0,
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
            mesh: ptr::null(),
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
    let mut mass_properties = BpxMassProperties::default();
    // SAFETY: `ball` is live; the out-pointer is valid.
    unsafe {
        let status = bpx_actor_get_mass_properties(ball, &mut mass_properties);
        assert_ok(status, "mass properties");
    }
    assert_eq!(mass_properties.mass, 4.0);
    assert_eq!(mass_properties.center_frame.rotation.w.abs(), 1.0);
    let nan = BpxVec3 {
        x: f32::NAN,
        y: 0.0,
        z: 0.0,
    };
    // SAFETY: `ball` is live.
    let status =
        unsafe { bpx_actor_add_force_at_point(ball, zero, nan, BPX_FORCE_MODE_FORCE, true) };
    assert_eq!(status, BPX_ERR_INVALID_ARGUMENT);

    // Without gravity, an impulse of 8 changes the velocity of a mass of 4 by 2.
    let properties = BpxBodyProperties {
        linear_damping: 0.0,
        angular_damping: 0.0,
        max_linear_velocity: 1e16,
        max_angular_velocity: 100.0,
        sleep_threshold: 0.0,
        lock_flags: BPX_LOCK_LINEAR_Y,
        flags: BPX_BODY_FLAG_DISABLE_GRAVITY | BPX_BODY_FLAG_CCD,
        position_iterations: 4,
        velocity_iterations: 1,
        max_depenetration_velocity: f32::MAX,
        max_contact_impulse: f32::MAX,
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

    check_events(scene, material);
    check_queries(scene, material);

    check_meshes(physics, scene, material, &baseline);
    check_convex_cores_offsets_and_enabling(scene, material);
    check_controllers(physics, scene, material);
    check_cloth_needs_gpu(physics, scene);
    check_particles_need_gpu(physics, scene);
    check_soft_bodies_need_gpu(physics, scene);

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

/// Creates an actor with one shape; returns the actor.
fn spawn(
    scene: *mut BpxScene,
    body_type: u32,
    pose: BpxTransform,
    user_data: u64,
    shape: BpxShapeDesc,
) -> *mut BpxActor {
    spawn_with_shape(scene, body_type, pose, user_data, shape).0
}

/// Creates an actor with one shape; returns the actor and the shape.
fn spawn_with_shape(
    scene: *mut BpxScene,
    body_type: u32,
    pose: BpxTransform,
    user_data: u64,
    shape: BpxShapeDesc,
) -> (*mut BpxActor, *mut BpxShape) {
    let desc = BpxActorDesc {
        body_type,
        pose,
        user_data,
        ..Default::default()
    };
    let (mut actor, mut raw_shape) = (ptr::null_mut(), ptr::null_mut());
    // SAFETY: valid scene, descriptors and out-pointers.
    unsafe {
        assert_ok(bpx_actor_create(scene, &desc, &mut actor), "actor");
        assert_ok(
            bpx_actor_attach_shape(actor, &shape, &mut raw_shape),
            "shape",
        );
    }
    (actor, raw_shape)
}

fn contact_events(scene: *mut BpxScene) -> (Vec<BpxContactEvent>, Vec<BpxContactPoint>) {
    // SAFETY: `scene` is live; buffers have the reported sizes.
    unsafe {
        let n = bpx_scene_contact_events(scene, ptr::null_mut(), 0);
        let mut events = vec![BpxContactEvent::default(); n as usize];
        bpx_scene_contact_events(scene, events.as_mut_ptr(), n);
        let n = bpx_scene_contact_points(scene, ptr::null_mut(), 0);
        let mut points = vec![BpxContactPoint::default(); n as usize];
        bpx_scene_contact_points(scene, points.as_mut_ptr(), n);
        (events, points)
    }
}

fn trigger_events(scene: *mut BpxScene) -> Vec<BpxTriggerEvent> {
    // SAFETY: `scene` is live; the buffer has the reported size.
    unsafe {
        let n = bpx_scene_trigger_events(scene, ptr::null_mut(), 0);
        let mut events = vec![BpxTriggerEvent::default(); n as usize];
        bpx_scene_trigger_events(scene, events.as_mut_ptr(), n);
        events
    }
}

/// A ball falls through a trigger onto ground that reports contacts, then is released
/// while touching it. Far from the rest of the scene, at x = 100.
fn check_events(scene: *mut BpxScene, material: *mut BpxMaterial) {
    let dt = 1.0 / 60.0;
    let shape = |kind, params, flags, filter, user_data| BpxShapeDesc {
        geometry: BpxGeometry {
            kind,
            params,
            mesh: ptr::null(),
        },
        local_pose: IDENTITY,
        material,
        flags,
        filter,
        user_data,
        filter_id: 0,
        contact_offset: f32::NAN,
        rest_offset: f32::NAN,
        extra_materials: ptr::null(),
        extra_material_count: 0,
    };
    let solid = BPX_SHAPE_FLAG_SIMULATION | BPX_SHAPE_FLAG_SCENE_QUERY;
    let reporting = BpxFilter {
        flags: BPX_FILTER_EVENTS | BPX_FILTER_CONTACT_POINTS,
        ..ALL
    };
    let ground = spawn(
        scene,
        BPX_BODY_STATIC,
        at(100.0, 0.0),
        100,
        shape(BPX_GEOMETRY_BOX, [5.0, 0.5, 5.0], solid, reporting, 101),
    );
    let trigger = spawn(
        scene,
        BPX_BODY_STATIC,
        at(100.0, 2.0),
        200,
        shape(
            BPX_GEOMETRY_BOX,
            [1.0, 0.2, 1.0],
            BPX_SHAPE_FLAG_TRIGGER,
            ALL,
            201,
        ),
    );
    let ball = spawn(
        scene,
        BPX_BODY_DYNAMIC,
        at(100.0, 4.0),
        300,
        shape(BPX_GEOMETRY_SPHERE, [0.25, 0.0, 0.0], solid, ALL, 301),
    );
    // Filters nothing, so it falls through the ground.
    let ghost = spawn(
        scene,
        BPX_BODY_DYNAMIC,
        at(103.0, 2.0),
        400,
        shape(
            BPX_GEOMETRY_SPHERE,
            [0.25, 0.0, 0.0],
            solid,
            BpxFilter { filters: 0, ..ALL },
            401,
        ),
    );

    let (mut entered, mut exited, mut started, mut impulse) = (false, false, false, 0.0);
    for _ in 0..120 {
        // SAFETY: `scene` is live.
        unsafe { assert_ok(bpx_scene_step(scene, dt), "event step") };
        for e in trigger_events(scene) {
            assert_eq!(
                (e.trigger, e.trigger_body, e.other, e.other_body),
                (201, 200, 301, 300)
            );
            entered |= e.entered == 1;
            exited |= e.entered == 0;
        }
        let (contacts, points) = contact_events(scene);
        for e in &contacts {
            let mut ids = [e.collider0, e.collider1];
            ids.sort_unstable();
            assert_eq!(ids, [101, 301], "only the ground reports");
            started |= e.events & BPX_CONTACT_STARTED != 0;
            let pair = &points[e.point_start as usize..][..e.point_count as usize];
            impulse = pair.iter().map(|p| p.impulse).sum::<f32>();
        }
    }
    assert!(entered && exited, "the ball passed the trigger");
    assert!(started, "the ball landed");
    // At rest, the ground carries the ball's weight: impulse = m * g * dt.
    let mut mass = 0.0;
    // SAFETY: `ball` is live.
    unsafe { assert_ok(bpx_actor_get_mass(ball, &mut mass), "mass") };
    let weight = mass * 9.81 * dt;
    assert!(
        (impulse - weight).abs() < 0.05 * weight,
        "{impulse} != {weight}"
    );
    // SAFETY: `ghost` is live.
    let fell = unsafe { bpx_actor_get_pose(ghost) }.translation.y;
    assert!(fell < -2.0, "the ghost fell through: {fell}");

    // Releasing the ball while it touches the ground reports the end of the contact
    // with the released shape's user data.
    // SAFETY: each actor is released once; `scene` is live.
    unsafe {
        bpx_actor_release(ball);
        assert_ok(bpx_scene_step(scene, dt), "release step");
    }
    let (contacts, _) = contact_events(scene);
    let ended: Vec<_> = contacts
        .iter()
        .filter(|e| e.events & BPX_CONTACT_ENDED != 0)
        .map(|e| {
            let mut ids = [(e.collider0, e.body0), (e.collider1, e.body1)];
            ids.sort_unstable();
            ids
        })
        .collect();
    assert_eq!(ended, vec![[(101, 100), (301, 300)]]);

    // SAFETY: each actor is released once.
    unsafe {
        bpx_actor_release(ghost);
        bpx_actor_release(trigger);
        bpx_actor_release(ground);
        assert_ok(bpx_scene_step(scene, dt), "cleanup step");
    }
}

/// Queries against two boxes on the ground, far from the rest of the scene (x = 200).
fn check_queries(scene: *mut BpxScene, material: *mut BpxMaterial) {
    let shape = |half: [f32; 3], memberships| BpxShapeDesc {
        geometry: BpxGeometry {
            kind: BPX_GEOMETRY_BOX,
            params: half,
            mesh: ptr::null(),
        },
        local_pose: IDENTITY,
        material,
        flags: BPX_SHAPE_FLAG_SIMULATION | BPX_SHAPE_FLAG_SCENE_QUERY,
        filter: BpxFilter { memberships, ..ALL },
        user_data: 0,
        filter_id: 0,
        contact_offset: f32::NAN,
        rest_offset: f32::NAN,
        extra_materials: ptr::null(),
        extra_material_count: 0,
    };
    let mut ground_shape = shape([10.0, 0.5, 10.0], 1);
    ground_shape.user_data = 501;
    let ground = spawn(scene, BPX_BODY_STATIC, at(200.0, -0.5), 500, ground_shape);
    let mut crate_shape = shape([0.5, 0.5, 0.5], 2);
    crate_shape.user_data = 601;
    let (crate_, crate_raw) =
        spawn_with_shape(scene, BPX_BODY_KINEMATIC, at(203.0, 0.5), 600, crate_shape);
    // Queries see the scene after a step.
    // SAFETY: `scene` is live.
    unsafe { assert_ok(bpx_scene_step(scene, 1.0 / 60.0), "query step") };

    let all = |mask| BpxQueryFilter {
        mask,
        flags: BPX_QUERY_STATIC | BPX_QUERY_DYNAMIC,
        exclude: ptr::null(),
        exclude_count: 0,
    };
    let down = |x: f32| BpxRay {
        origin: BpxVec3 { x, y: 5.0, z: 0.0 },
        direction: BpxVec3 {
            x: 0.0,
            y: -1.0,
            z: 0.0,
        },
        max_distance: 10.0,
    };
    let rays = [down(200.0), down(203.0), down(230.0)];
    let mut hits = [BpxQueryHit::default(); 3];
    // SAFETY: `scene` is live; `rays` and `hits` have three elements.
    let found = unsafe { bpx_scene_raycast(scene, rays.as_ptr(), 3, &all(!0), hits.as_mut_ptr()) };
    assert_eq!(found, 2);
    assert_eq!((hits[0].collider, hits[0].body), (501, 500));
    assert!((hits[0].distance - 5.0).abs() < 1e-4, "{:?}", hits[0]);
    assert!((hits[0].normal.y - 1.0).abs() < 1e-4);
    assert_eq!((hits[1].collider, hits[1].distance), (601, 4.0));
    assert_eq!(hits[2].flags & BPX_HIT_FOUND, 0, "past the ground");

    // Masks, the static/dynamic selection and exclusion.
    let only = |filter: &BpxQueryFilter| {
        let mut hit = BpxQueryHit::default();
        // SAFETY: `scene` is live; one ray, one hit.
        unsafe { bpx_scene_raycast(scene, &rays[1], 1, filter, &mut hit) };
        hit.collider
    };
    assert_eq!(only(&all(1)), 501, "the crate is not in layer 1");
    assert_eq!(only(&all(0)), 0, "an empty mask hits nothing");
    let static_only = BpxQueryFilter {
        flags: BPX_QUERY_STATIC,
        ..all(!0)
    };
    assert_eq!(only(&static_only), 501);
    let excluded = [100u64, 600];
    let excluding = BpxQueryFilter {
        exclude: excluded.as_ptr(),
        exclude_count: 2,
        ..all(!0)
    };
    assert_eq!(only(&excluding), 501, "excluded by its body");

    // Every hit along the ray, with the count-then-copy contract.
    // SAFETY: `scene` is live; capacity 0 with a null buffer, then a buffer of `n`.
    let mut through = unsafe {
        let n = bpx_scene_raycast_all(scene, &rays[1], &all(!0), ptr::null_mut(), 0);
        let mut out = vec![BpxQueryHit::default(); n as usize];
        bpx_scene_raycast_all(scene, &rays[1], &all(!0), out.as_mut_ptr(), n);
        out.iter().map(|h| h.collider).collect::<Vec<_>>()
    };
    through.sort_unstable();
    assert_eq!(through, [501, 601]);

    // A unit sphere swept down from above the crate stops on top of it.
    let sphere = BpxGeometry {
        kind: BPX_GEOMETRY_SPHERE,
        params: [1.0, 0.0, 0.0],
        mesh: ptr::null(),
    };
    let mut hit = BpxQueryHit::default();
    // SAFETY: `scene` is live; valid geometry and out-pointer.
    let swept = unsafe {
        bpx_scene_sweep(
            scene,
            &sphere,
            at(203.0, 5.0),
            rays[1].direction,
            10.0,
            &all(!0),
            &mut hit,
        )
    };
    assert!(swept);
    assert_eq!(hit.collider, 601);
    assert!((hit.distance - 3.0).abs() < 1e-3, "{hit:?}");
    let plane = BpxGeometry {
        kind: BPX_GEOMETRY_PLANE,
        params: [0.0; 3],
        mesh: ptr::null(),
    };
    // SAFETY: as above; planes are rejected.
    assert!(!unsafe {
        bpx_scene_sweep(
            scene,
            &plane,
            at(203.0, 5.0),
            rays[1].direction,
            10.0,
            &all(!0),
            &mut hit,
        )
    });

    // A sphere at the crate overlaps the crate and the ground.
    let mut out = [BpxQueryHit::default(); 4];
    // SAFETY: `scene` is live; `out` has four elements.
    let n = unsafe {
        bpx_scene_overlap(
            scene,
            &sphere,
            at(203.0, 0.5),
            &all(!0),
            out.as_mut_ptr(),
            4,
        )
    };
    let mut overlapping: Vec<_> = out[..n as usize].iter().map(|h| h.collider).collect();
    overlapping.sort_unstable();
    assert_eq!(overlapping, [501, 601]);
    assert!(hits[..2].iter().all(|h| h.face_index == BPX_NO_FACE));

    // Any-hit raycasts still find something, but not necessarily the closest.
    let any = BpxQueryFilter {
        flags: BPX_QUERY_STATIC | BPX_QUERY_DYNAMIC | BPX_QUERY_ANY_HIT,
        ..all(!0)
    };
    assert_ne!(only(&any), 0);

    // A batch of sweeps matches single sweeps; the invalid one has no hit.
    let cast = |x: f32, geometry| BpxShapeCast {
        geometry,
        pose: at(x, 5.0),
        direction: rays[1].direction,
        max_distance: 10.0,
    };
    let casts = [cast(203.0, sphere), cast(200.0, sphere), cast(203.0, plane)];
    let mut swept = [BpxQueryHit::default(); 3];
    // SAFETY: `scene` is live; `casts` and `swept` have three elements.
    let found =
        unsafe { bpx_scene_sweep_batch(scene, casts.as_ptr(), 3, &all(!0), swept.as_mut_ptr()) };
    assert_eq!(found, 2);
    assert_eq!((swept[0].collider, swept[1].collider), (601, 501));
    assert!((swept[0].distance - 3.0).abs() < 1e-3, "{:?}", swept[0]);
    assert_eq!(swept[2].flags & BPX_HIT_FOUND, 0);

    // A batch of overlaps: the crate and ground, nothing, then the ground only.
    let queries = [
        BpxShapeOverlap {
            geometry: sphere,
            pose: at(203.0, 0.5),
        },
        BpxShapeOverlap {
            geometry: sphere,
            pose: at(203.0, 20.0),
        },
        BpxShapeOverlap {
            geometry: sphere,
            pose: at(196.0, 0.0),
        },
    ];
    let mut ends = [u32::MAX; 3];
    // SAFETY: `scene` is live; count first with a null buffer, then copy.
    let batch = unsafe {
        let n = bpx_scene_overlap_batch(
            scene,
            queries.as_ptr(),
            3,
            &all(!0),
            ptr::null_mut(),
            0,
            ends.as_mut_ptr(),
        );
        let mut out = vec![BpxQueryHit::default(); n as usize];
        bpx_scene_overlap_batch(
            scene,
            queries.as_ptr(),
            3,
            &all(!0),
            out.as_mut_ptr(),
            n,
            ends.as_mut_ptr(),
        );
        out
    };
    assert_eq!(ends, [2, 2, 3]);
    assert_eq!(batch[2].collider, 501);

    // Points inside the crate and inside the ground.
    let contains = |p: BpxVec3| {
        let mut out = [BpxQueryHit::default(); 4];
        // SAFETY: `scene` is live; `out` has four elements.
        let n = unsafe { bpx_scene_point_overlap(scene, p, &all(!0), out.as_mut_ptr(), 4) };
        let mut found: Vec<_> = out[..n as usize].iter().map(|h| h.collider).collect();
        found.sort_unstable();
        found
    };
    let p = |x, y, z| BpxVec3 { x, y, z };
    assert_eq!(contains(p(203.0, 0.5, 0.0)), [601]);
    assert_eq!(contains(p(200.0, -0.5, 0.0)), [501]);
    assert_eq!(contains(p(203.0, 0.5, 0.6)), Vec::<u64>::new());

    // The closest point on the crate, and a point inside it.
    let (mut closest, mut distance) = (p(0.0, 0.0, 0.0), -1.0);
    // SAFETY: `crate_raw` is a live shape of a live actor; valid out-pointers.
    unsafe {
        assert_ok(
            bpx_shape_closest_point(crate_raw, p(206.0, 0.5, 0.0), &mut closest, &mut distance),
            "closest point",
        );
        assert!((closest.x - 203.5).abs() < 1e-4 && (distance - 2.5).abs() < 1e-4);
        assert_ok(
            bpx_shape_closest_point(crate_raw, p(203.1, 0.5, 0.0), &mut closest, &mut distance),
            "closest point inside",
        );
        assert_eq!((closest.x, distance), (203.1, 0.0));
    }

    // A unit sphere centred 0.5 above the crate's top penetrates it by 0.5.
    let (mut direction, mut depth) = (p(0.0, 0.0, 0.0), 0.0);
    // SAFETY: as above.
    unsafe {
        assert!(bpx_shape_penetration(
            crate_raw,
            &sphere,
            at(203.0, 1.5),
            &mut direction,
            &mut depth
        ));
        assert!((direction.y - 1.0).abs() < 1e-3 && (depth - 0.5).abs() < 1e-3);
        assert!(!bpx_shape_penetration(
            crate_raw,
            &sphere,
            at(203.0, 5.0),
            &mut direction,
            &mut depth
        ));
    }

    // SAFETY: each actor is released once.
    unsafe {
        bpx_actor_release(crate_);
        bpx_actor_release(ground);
        assert_ok(bpx_scene_step(scene, 1.0 / 60.0), "query cleanup step");
    }
}

fn cook(cooked: impl FnOnce(*mut BpxBytes) -> BpxStatus) -> Vec<u8> {
    let mut bytes = BpxBytes {
        data: ptr::null_mut(),
        len: 0,
    };
    assert_ok(cooked(&mut bytes), "cooking");
    // SAFETY: the bridge allocated `len` bytes at `data`; they are copied and then
    // freed once.
    unsafe {
        let copy = core::slice::from_raw_parts(bytes.data, bytes.len).to_vec();
        bpx_bytes_free(bytes);
        copy
    }
}

/// Cooks and creates every kind of mesh, simulates with them, and checks that they
/// are released with their last user (x = 300).
fn check_meshes(
    physics: *mut BpxPhysics,
    scene: *mut BpxScene,
    material: *mut BpxMaterial,
    baseline: &BpxObjectCounts,
) {
    let v = |x, y, z| BpxVec3 { x, y, z };
    let corners: Vec<BpxVec3> = (0..8)
        .map(|i| {
            let c = |bit| if i & bit == 0 { -0.5 } else { 0.5 };
            v(c(1), c(2), c(4))
        })
        .collect();
    // SAFETY: `physics` is live; `corners` has 8 points; `out` is valid.
    let convex_bytes =
        cook(|out| unsafe { bpx_cook_convex(physics, corners.as_ptr(), 8, false, out) });
    // SAFETY: as above, with too few points.
    let status = unsafe {
        bpx_cook_convex(
            physics,
            corners.as_ptr(),
            3,
            false,
            &mut BpxBytes {
                data: ptr::null_mut(),
                len: 0,
            },
        )
    };
    assert_eq!(status, BPX_ERR_INVALID_ARGUMENT);

    // A 20 x 20 floor of two triangles.
    let floor = [
        v(-10.0, 0.0, -10.0),
        v(10.0, 0.0, -10.0),
        v(10.0, 0.0, 10.0),
        v(-10.0, 0.0, 10.0),
    ];
    let indices = [0u32, 2, 1, 0, 3, 2];
    // SAFETY: `physics` is live; 4 vertices, 2 triangles.
    let floor_bytes = cook(|out| unsafe {
        bpx_cook_triangle_mesh(
            physics,
            floor.as_ptr(),
            4,
            indices.as_ptr(),
            2,
            ptr::null(),
            0.0,
            false,
            out,
        )
    });

    let (mut convex, mut triangles, mut field) =
        (ptr::null_mut(), ptr::null_mut(), ptr::null_mut());
    let heights = [0i16; 9];
    // SAFETY: `physics` is live; the inputs and out-pointers are valid.
    unsafe {
        assert_ok(
            bpx_mesh_create(
                physics,
                BPX_MESH_CONVEX,
                convex_bytes.as_ptr(),
                convex_bytes.len(),
                &mut convex,
            ),
            "convex mesh",
        );
        assert_ok(
            bpx_mesh_create(
                physics,
                BPX_MESH_TRIANGLES,
                floor_bytes.as_ptr(),
                floor_bytes.len(),
                &mut triangles,
            ),
            "triangle mesh",
        );
        assert_ok(
            bpx_height_field_create(physics, 3, 3, heights.as_ptr(), ptr::null(), &mut field),
            "height field",
        );
    }
    let mut counts = BpxObjectCounts::default();
    // SAFETY: live handle, valid out-pointer.
    unsafe { bpx_physics_object_counts(physics, &mut counts) };
    assert_eq!(counts.convex_meshes, baseline.convex_meshes + 1);
    assert_eq!(counts.triangle_meshes, baseline.triangle_meshes + 1);
    assert_eq!(counts.height_fields, baseline.height_fields + 1);

    let shape = |kind, params, mesh: *mut BpxMesh| BpxShapeDesc {
        geometry: BpxGeometry {
            kind,
            params,
            mesh: mesh.cast_const(),
        },
        local_pose: IDENTITY,
        material,
        flags: BPX_SHAPE_FLAG_SIMULATION | BPX_SHAPE_FLAG_SCENE_QUERY,
        filter: ALL,
        user_data: 0,
        filter_id: 0,
        contact_offset: f32::NAN,
        rest_offset: f32::NAN,
        extra_materials: ptr::null(),
        extra_material_count: 0,
    };
    let ground = spawn(
        scene,
        BPX_BODY_STATIC,
        at(300.0, 0.0),
        700,
        shape(BPX_GEOMETRY_TRIANGLE_MESH, [1.0; 3], triangles),
    );
    // The height field spans 2 x 2 at a height of 0, beside the floor's centre.
    let terrain = spawn(
        scene,
        BPX_BODY_STATIC,
        at(305.0, 0.0),
        800,
        shape(BPX_GEOMETRY_HEIGHT_FIELD, [1.0, 1.0, 1.0], field),
    );
    // A cube twice as tall as wide, dropped onto the floor.
    let cube = spawn(
        scene,
        BPX_BODY_DYNAMIC,
        at(300.0, 3.0),
        900,
        shape(BPX_GEOMETRY_CONVEX, [1.0, 2.0, 1.0], convex),
    );
    let mut rejected = ptr::null_mut();
    // SAFETY: valid actor, descriptor and out-pointer; triangle meshes are rejected
    // on dynamic bodies, and a convex mesh is not a triangle mesh.
    unsafe {
        let status = bpx_actor_attach_shape(
            cube,
            &shape(BPX_GEOMETRY_TRIANGLE_MESH, [1.0; 3], triangles),
            &mut rejected,
        );
        assert_eq!(status, BPX_ERR_INVALID_ARGUMENT);
        let status = bpx_actor_attach_shape(
            ground,
            &shape(BPX_GEOMETRY_TRIANGLE_MESH, [1.0; 3], convex),
            &mut rejected,
        );
        assert_eq!(status, BPX_ERR_INVALID_ARGUMENT);
    }

    let mut mass = 0.0;
    // SAFETY: live actor; the shape pointer is not needed for a density of 1.
    unsafe {
        assert_ok(
            bpx_actor_update_mass(cube, ptr::null(), ptr::null(), 0, ptr::null()),
            "convex mass",
        );
        assert_ok(bpx_actor_get_mass(cube, &mut mass), "mass");
    }
    assert!(
        (mass - 2.0).abs() < 1e-3,
        "a 1 x 2 x 1 box of density 1: {mass}"
    );
    for _ in 0..120 {
        // SAFETY: `scene` is live.
        unsafe { assert_ok(bpx_scene_step(scene, 1.0 / 60.0), "mesh step") };
    }
    // SAFETY: live actor.
    let y = unsafe { bpx_actor_get_pose(cube) }.translation.y;
    assert!((y - 1.0).abs() < 0.05, "the cube rests on the floor: {y}");

    // Ray hits on triangles report the triangle and barycentric coordinates.
    let down = |x: f32, z: f32| BpxRay {
        origin: v(x, 5.0, z),
        direction: v(0.0, -1.0, 0.0),
        max_distance: 10.0,
    };
    let rays = [down(297.0, 5.0), down(303.0, -5.0), down(305.5, 0.5)];
    let mut hits = [BpxQueryHit::default(); 3];
    let filter = BpxQueryFilter {
        mask: !0,
        flags: BPX_QUERY_STATIC,
        exclude: ptr::null(),
        exclude_count: 0,
    };
    // SAFETY: `scene` is live; `rays` and `hits` have three elements.
    let found = unsafe { bpx_scene_raycast(scene, rays.as_ptr(), 3, &filter, hits.as_mut_ptr()) };
    assert_eq!(found, 3);
    assert_eq!(hits[0].collider, 0);
    let faces = [hits[0].face_index, hits[1].face_index];
    assert!(faces == [1, 0] || faces == [0, 1], "{faces:?}");
    for hit in hits {
        assert_ne!(hit.face_index, BPX_NO_FACE, "{hit:?}");
        assert!(
            hit.u >= 0.0 && hit.v >= 0.0 && hit.u + hit.v <= 1.0,
            "{hit:?}"
        );
    }
    assert_eq!(hits[2].flags & BPX_HIT_FOUND, BPX_HIT_FOUND);
    assert!(hits.iter().all(|h| h.material_index == 0), "{hits:?}");
    // SAFETY: live meshes.
    unsafe {
        assert_eq!(bpx_mesh_max_material_index(triangles), 0);
        assert_eq!(bpx_mesh_max_material_index(field), 0);
    }

    // A floor whose two triangles use material slots 1 and 0, and a 3 x 3 height
    // field whose cells use slots 0 and 1, with one hole.
    let slots = [0u16, 1];
    // SAFETY: `physics` is live; 4 vertices, 2 triangles, 2 material indices.
    let slotted_bytes = cook(|out| unsafe {
        bpx_cook_triangle_mesh(
            physics,
            floor.as_ptr(),
            4,
            indices.as_ptr(),
            2,
            slots.as_ptr(),
            0.0,
            false,
            out,
        )
    });
    let cells = [1u8, BPX_HEIGHT_FIELD_HOLE as u8, 0, 1];
    let (mut slotted, mut holey) = (ptr::null_mut(), ptr::null_mut());
    // SAFETY: `physics` is live; the inputs and out-pointers are valid.
    unsafe {
        assert_ok(
            bpx_mesh_create(
                physics,
                BPX_MESH_TRIANGLES,
                slotted_bytes.as_ptr(),
                slotted_bytes.len(),
                &mut slotted,
            ),
            "slotted mesh",
        );
        assert_ok(
            bpx_height_field_create(physics, 3, 3, heights.as_ptr(), cells.as_ptr(), &mut holey),
            "holey field",
        );
        assert_eq!(bpx_mesh_max_material_index(slotted), 1);
        assert_eq!(bpx_mesh_max_material_index(holey), 1);
        let bad = [128u8; 4];
        assert_eq!(
            bpx_height_field_create(physics, 3, 3, heights.as_ptr(), bad.as_ptr(), &mut field),
            BPX_ERR_INVALID_ARGUMENT
        );
    }
    let extra = [material.cast_const()];
    let slotted_shape = |kind, mesh| BpxShapeDesc {
        extra_materials: extra.as_ptr(),
        extra_material_count: 1,
        ..shape(kind, [1.0; 3], mesh)
    };
    let slotted_floor = spawn(
        scene,
        BPX_BODY_STATIC,
        at(330.0, 0.0),
        710,
        slotted_shape(BPX_GEOMETRY_TRIANGLE_MESH, slotted),
    );
    let holey_terrain = spawn(
        scene,
        BPX_BODY_STATIC,
        at(360.0, 0.0),
        810,
        slotted_shape(BPX_GEOMETRY_HEIGHT_FIELD, holey),
    );
    // SAFETY: valid actor, descriptor and out-pointer; primitives take one material.
    unsafe {
        let status = bpx_actor_attach_shape(
            cube,
            &slotted_shape(BPX_GEOMETRY_CONVEX, convex),
            &mut rejected,
        );
        assert_eq!(status, BPX_ERR_INVALID_ARGUMENT);
        assert_ok(bpx_scene_step(scene, 1.0 / 60.0), "material step");
    }
    // Rows run along X and columns along Z; the bridge places the field's first
    // sample at the actor's origin.
    let rays = [
        down(333.0, -5.0),
        down(327.0, 5.0),
        down(360.5, 0.5),
        down(360.5, 1.5),
        down(361.5, 0.5),
    ];
    let mut hits = [BpxQueryHit::default(); 5];
    // SAFETY: `scene` is live; `rays` and `hits` have five elements.
    let found = unsafe { bpx_scene_raycast(scene, rays.as_ptr(), 5, &filter, hits.as_mut_ptr()) };
    assert_eq!(found, 4, "{hits:?}");
    // Triangle 0 is (0, 2, 1), the half with z < x.
    let by_face = |hit: &BpxQueryHit| slots[hit.face_index as usize] as u32;
    for hit in &hits[..2] {
        assert_eq!(hit.collider, 0);
        assert_eq!(hit.material_index, by_face(hit), "{hit:?}");
    }
    assert_ne!(hits[0].material_index, hits[1].material_index);
    assert_eq!(hits[2].material_index, 1, "{:?}", hits[2]);
    assert_eq!(hits[3].flags & BPX_HIT_FOUND, 0, "the hole: {:?}", hits[3]);
    assert_eq!(hits[4].material_index, 0, "{:?}", hits[4]);

    // A closed cube cooked with a signed distance field.
    let cube_indices = [
        0u32, 6, 2, 0, 4, 6, 1, 3, 7, 1, 7, 5, 0, 1, 5, 0, 5, 4, 2, 7, 3, 2, 6, 7, 0, 3, 1, 0, 2,
        3, 4, 5, 7, 4, 7, 6,
    ];
    let cook_cube = |spacing: f32, materials: *const u16, out| {
        // SAFETY: `physics` is live; 8 vertices, 12 triangles, and `materials` is
        // null or has 12 entries.
        unsafe {
            bpx_cook_triangle_mesh(
                physics,
                corners.as_ptr(),
                8,
                cube_indices.as_ptr(),
                12,
                materials,
                spacing,
                false,
                out,
            )
        }
    };
    let sdf_bytes = cook(|out| cook_cube(0.05, ptr::null(), out));
    let mut empty = BpxBytes {
        data: ptr::null_mut(),
        len: 0,
    };
    let twelve = [0u16; 12];
    for (spacing, materials) in [
        (-1.0, ptr::null()),
        (f32::NAN, ptr::null()),
        (1e-4, ptr::null()),
        (0.05, twelve.as_ptr()),
    ] {
        assert_eq!(
            cook_cube(spacing, materials, &mut empty),
            BPX_ERR_INVALID_ARGUMENT,
            "spacing {spacing}"
        );
    }
    let mut sdf_mesh = ptr::null_mut();
    // SAFETY: `physics` is live; the inputs and out-pointer are valid.
    unsafe {
        assert_ok(
            bpx_mesh_create(
                physics,
                BPX_MESH_TRIANGLES,
                sdf_bytes.as_ptr(),
                sdf_bytes.len(),
                &mut sdf_mesh,
            ),
            "SDF mesh",
        );
        assert!(bpx_mesh_has_sdf(sdf_mesh));
        assert!(!bpx_mesh_has_sdf(triangles));
        assert!(!bpx_mesh_has_sdf(convex));
        assert!(!bpx_mesh_has_sdf(ptr::null()));
        bpx_mesh_release(sdf_mesh);
    }

    // Shapes keep their meshes alive after the creator's references are released.
    // SAFETY: each reference and actor is released once.
    unsafe {
        bpx_mesh_release(convex);
        bpx_mesh_release(triangles);
        bpx_mesh_release(field);
        bpx_mesh_release(slotted);
        bpx_mesh_release(holey);
        bpx_physics_object_counts(physics, &mut counts);
        assert_eq!(counts.convex_meshes, baseline.convex_meshes + 1);
        bpx_actor_release(cube);
        bpx_actor_release(ground);
        bpx_actor_release(terrain);
        bpx_actor_release(slotted_floor);
        bpx_actor_release(holey_terrain);
        assert_ok(bpx_scene_step(scene, 1.0 / 60.0), "mesh cleanup step");
        bpx_physics_object_counts(physics, &mut counts);
    }
    assert_eq!(counts.convex_meshes, baseline.convex_meshes);
    assert_eq!(counts.triangle_meshes, baseline.triangle_meshes);
    assert_eq!(counts.height_fields, baseline.height_fields);
}

/// Cloth needs a CUDA scene; this one simulates on the CPU.
fn check_cloth_needs_gpu(physics: *mut BpxPhysics, scene: *mut BpxScene) {
    let v = |x, z| BpxVec3 { x, y: 1.0, z };
    let vertices = [v(0.0, 0.0), v(1.0, 0.0), v(1.0, 1.0), v(0.0, 1.0)];
    let indices = [0u32, 1, 2, 0, 2, 3];
    let mut desc = BpxClothDesc {
        vertices: vertices.as_ptr(),
        vertex_count: 4,
        indices: indices.as_ptr(),
        triangle_count: 2,
        mass: 1.0,
        stretch_stiffness: 1e4,
        poissons_ratio: 0.3,
        friction: 0.5,
        thickness: 0.01,
        bending_stiffness: 0.0,
        stretch_damping: 0.0,
        bending_damping: 0.0,
        linear_damping: 0.0,
        solver_iterations: 10,
        self_collision: false,
        filter: ALL,
    };
    let mut cloth = ptr::null_mut();
    let mut before = BpxObjectCounts::default();
    let mut after = BpxObjectCounts::default();
    // SAFETY: the handles are live; `desc` points to valid arrays; `cloth` is valid.
    unsafe {
        bpx_physics_object_counts(physics, &mut before);
        assert_eq!(
            bpx_cloth_create(scene, &desc, &mut cloth),
            BPX_ERR_GPU_UNAVAILABLE
        );
        // A vertex without a triangle would get no mass.
        let orphan = [
            v(0.0, 0.0),
            v(1.0, 0.0),
            v(1.0, 1.0),
            v(0.0, 1.0),
            v(2.0, 2.0),
        ];
        let orphan_desc = BpxClothDesc {
            vertices: orphan.as_ptr(),
            vertex_count: 5,
            ..desc
        };
        let invalid = bpx_cloth_create(scene, &orphan_desc, &mut cloth);
        assert!(invalid == BPX_ERR_INVALID_ARGUMENT || invalid == BPX_ERR_GPU_UNAVAILABLE);
        // So would the corners of a triangle that is only an edge.
        let degenerate = [0u32, 1, 2, 0, 2, 2];
        let degenerate_desc = BpxClothDesc {
            indices: degenerate.as_ptr(),
            ..desc
        };
        let invalid = bpx_cloth_create(scene, &degenerate_desc, &mut cloth);
        assert!(invalid == BPX_ERR_INVALID_ARGUMENT || invalid == BPX_ERR_GPU_UNAVAILABLE);
        desc.mass = -1.0;
        let invalid = bpx_cloth_create(scene, &desc, &mut cloth);
        assert!(invalid == BPX_ERR_INVALID_ARGUMENT || invalid == BPX_ERR_GPU_UNAVAILABLE);
        let mut pin = ptr::null_mut();
        let index = 0u32;
        let pose = BpxTransform::default();
        let invalid = bpx_cloth_pin(ptr::null_mut(), &index, 1, ptr::null_mut(), &pose, &mut pin);
        assert!(invalid == BPX_ERR_INVALID_ARGUMENT || invalid == BPX_ERR_GPU_UNAVAILABLE);
        assert!(pin.is_null());
        bpx_physics_object_counts(physics, &mut after);
    }
    assert!(cloth.is_null());
    assert_eq!(format!("{before:?}"), format!("{after:?}"));
    assert_eq!(after.cloths, 0);
}

/// Particles need a CUDA scene; this one simulates on the CPU.
fn check_particles_need_gpu(physics: *mut BpxPhysics, scene: *mut BpxScene) {
    let desc = BpxParticlesDesc {
        capacity: 64,
        spacing: 0.1,
        particle_mass: 0.001,
        fluid: true,
        friction: 0.05,
        damping: 0.0,
        adhesion: 0.0,
        viscosity: 0.001,
        vorticity_confinement: 0.0,
        surface_tension: 0.0,
        cohesion: 0.0,
        solver_iterations: 4,
        filter: ALL,
    };
    let mut particles = ptr::null_mut();
    let mut before = BpxObjectCounts::default();
    let mut after = BpxObjectCounts::default();
    // SAFETY: the handles are live; `desc` and `particles` are valid.
    unsafe {
        bpx_physics_object_counts(physics, &mut before);
        assert_eq!(
            bpx_particles_create(scene, &desc, &mut particles),
            BPX_ERR_GPU_UNAVAILABLE
        );
        bpx_physics_object_counts(physics, &mut after);
    }
    assert!(particles.is_null());
    assert_eq!(format!("{before:?}"), format!("{after:?}"));
    assert_eq!(after.particle_systems, 0);
}

fn check_soft_bodies_need_gpu(physics: *mut BpxPhysics, scene: *mut BpxScene) {
    // A closed tetrahedron.
    let vertices = [
        BpxVec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        },
        BpxVec3 {
            x: 1.0,
            y: 0.0,
            z: 0.0,
        },
        BpxVec3 {
            x: 0.0,
            y: 1.0,
            z: 0.0,
        },
        BpxVec3 {
            x: 0.0,
            y: 0.0,
            z: 1.0,
        },
    ];
    let indices: [u32; 12] = [0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3];
    // Cooking needs no GPU. An open surface cannot be filled with tetrahedra.
    let cooked = cook(|out| {
        // SAFETY: `physics` is live; the arrays have the stated lengths.
        unsafe { bpx_cook_soft_body(physics, vertices.as_ptr(), 4, indices.as_ptr(), 4, 4, out) }
    });
    assert!(!cooked.is_empty());
    let mut open = BpxBytes {
        data: ptr::null_mut(),
        len: 0,
    };
    // SAFETY: as above, with one triangle fewer.
    let status = unsafe {
        bpx_cook_soft_body(
            physics,
            vertices.as_ptr(),
            4,
            indices.as_ptr(),
            3,
            4,
            &mut open,
        )
    };
    assert_eq!(status, BPX_ERR_INVALID_ARGUMENT);
    assert!(open.data.is_null());
    let desc = BpxSoftBodyDesc {
        cooked: cooked.as_ptr(),
        cooked_len: cooked.len(),
        vertices: vertices.as_ptr(),
        vertex_count: 4,
        density: 1000.0,
        stiffness: 1e5,
        poissons_ratio: 0.45,
        friction: 0.5,
        damping: 0.0,
        linear_damping: 0.0,
        solver_iterations: 30,
        self_collision: false,
        filter: ALL,
    };
    let mut body = ptr::null_mut();
    let mut before = BpxObjectCounts::default();
    let mut after = BpxObjectCounts::default();
    // SAFETY: the handles are live; `desc` points to buffers of the stated lengths and
    // `body` is valid.
    unsafe {
        bpx_physics_object_counts(physics, &mut before);
        assert_eq!(
            bpx_soft_body_create(scene, &desc, &mut body),
            BPX_ERR_GPU_UNAVAILABLE
        );
        bpx_physics_object_counts(physics, &mut after);
    }
    assert!(body.is_null());
    assert_eq!(format!("{before:?}"), format!("{after:?}"));
    assert_eq!(after.soft_bodies, 0);
}

/// Cylinders and cones, shape offsets, solver properties, and removing an actor from
/// the scene and adding it back.
fn check_convex_cores_offsets_and_enabling(scene: *mut BpxScene, material: *mut BpxMaterial) {
    let shape = |kind, params: [f32; 3], contact_offset, rest_offset| BpxShapeDesc {
        geometry: BpxGeometry {
            kind,
            params,
            mesh: ptr::null(),
        },
        local_pose: IDENTITY,
        material,
        flags: BPX_SHAPE_FLAG_SIMULATION | BPX_SHAPE_FLAG_SCENE_QUERY,
        filter: ALL,
        user_data: 0,
        filter_id: 0,
        contact_offset,
        rest_offset,
        extra_materials: ptr::null(),
        extra_material_count: 0,
    };
    let mass_of = |actor: *mut BpxActor| {
        let mut mass = 0.0;
        // SAFETY: live actor; null shapes with count 0 use density 1; valid out-pointer.
        unsafe {
            assert_ok(
                bpx_actor_update_mass(actor, ptr::null(), ptr::null(), 0, ptr::null()),
                "mass",
            );
            assert_ok(bpx_actor_get_mass(actor, &mut mass), "get mass");
        }
        mass
    };
    let pi = std::f32::consts::PI;
    let cylinder = spawn(
        scene,
        BPX_BODY_DYNAMIC,
        at(500.0, 5.0),
        900,
        shape(BPX_GEOMETRY_CYLINDER, [0.5, 2.0, 0.0], f32::NAN, f32::NAN),
    );
    let expected = pi * 0.25 * 2.0;
    assert!((mass_of(cylinder) - expected).abs() < 1e-3 * expected);
    let cone = spawn(
        scene,
        BPX_BODY_DYNAMIC,
        at(510.0, 5.0),
        901,
        shape(BPX_GEOMETRY_CONE, [0.5, 2.0, 0.0], 0.1, 0.05),
    );
    let expected = pi * 0.25 * 2.0 / 3.0;
    assert!((mass_of(cone) - expected).abs() < 1e-3 * expected);

    let mut raw_shape = ptr::null_mut();
    let invalid = [
        shape(BPX_GEOMETRY_CYLINDER, [0.0, 1.0, 0.0], f32::NAN, f32::NAN),
        shape(BPX_GEOMETRY_SPHERE, [0.5, 0.0, 0.0], 0.1, 0.1),
        shape(BPX_GEOMETRY_SPHERE, [0.5, 0.0, 0.0], -0.1, f32::NAN),
    ];
    for desc in invalid {
        // SAFETY: live actor; valid descriptor and out-pointer.
        let status = unsafe { bpx_actor_attach_shape(cone, &desc, &mut raw_shape) };
        assert_eq!(status, BPX_ERR_INVALID_ARGUMENT);
    }

    let mut properties = BpxBodyProperties {
        linear_damping: 0.0,
        angular_damping: 0.05,
        max_linear_velocity: 1e16,
        max_angular_velocity: 100.0,
        sleep_threshold: 0.0,
        lock_flags: 0,
        flags: 0,
        position_iterations: 8,
        velocity_iterations: 2,
        max_depenetration_velocity: 1.0,
        max_contact_impulse: 100.0,
    };
    // SAFETY: live actor and valid properties.
    unsafe {
        assert_ok(
            bpx_actor_set_properties(cylinder, &properties),
            "solver properties",
        );
        properties.position_iterations = 0;
        assert_eq!(
            bpx_actor_set_properties(cylinder, &properties),
            BPX_ERR_INVALID_ARGUMENT
        );

        let actors = bpx_scene_rigid_actor_count(scene);
        assert_ok(
            bpx_scene_set_actor_enabled(scene, cylinder, false),
            "disable",
        );
        assert_ok(
            bpx_scene_set_actor_enabled(scene, cylinder, false),
            "disable twice",
        );
        assert_eq!(bpx_scene_rigid_actor_count(scene), actors - 1);
        assert_ok(bpx_scene_step(scene, 1.0 / 60.0), "step without it");
        assert_ok(bpx_scene_set_actor_enabled(scene, cylinder, true), "enable");
        assert_eq!(bpx_scene_rigid_actor_count(scene), actors);
        assert_ok(bpx_scene_step(scene, 1.0 / 60.0), "step with it");

        // A disabled actor can still be released.
        assert_ok(bpx_scene_set_actor_enabled(scene, cone, false), "disable");
        bpx_actor_release(cylinder);
        bpx_actor_release(cone);
        assert_eq!(bpx_scene_rigid_actor_count(scene), actors - 2);
    }
}

fn check_controllers(physics: *mut BpxPhysics, scene: *mut BpxScene, material: *mut BpxMaterial) {
    let shape = |kind, params: [f32; 3], user_data| BpxShapeDesc {
        geometry: BpxGeometry {
            kind,
            params,
            mesh: ptr::null(),
        },
        local_pose: IDENTITY,
        material,
        flags: BPX_SHAPE_FLAG_SIMULATION | BPX_SHAPE_FLAG_SCENE_QUERY,
        filter: ALL,
        user_data,
        filter_id: 0,
        contact_offset: f32::NAN,
        rest_offset: f32::NAN,
        extra_materials: ptr::null(),
        extra_material_count: 0,
    };
    let counts = || {
        let mut counts = BpxObjectCounts::default();
        // SAFETY: live handle, valid out-pointer.
        unsafe { bpx_physics_object_counts(physics, &mut counts) };
        counts
    };
    let before = counts();
    let ground = spawn(
        scene,
        BPX_BODY_STATIC,
        at(1000.0, -0.5),
        700,
        shape(BPX_GEOMETRY_BOX, [10.0, 0.5, 10.0], 701),
    );
    // An upright pillar: the cylinder axis is X, so turn it onto Y.
    let half = std::f32::consts::FRAC_1_SQRT_2;
    let mut pillar_shape = shape(BPX_GEOMETRY_CYLINDER, [0.5, 4.0, 0.0], 711);
    pillar_shape.local_pose.rotation = BpxQuat {
        x: 0.0,
        y: 0.0,
        z: half,
        w: half,
    };
    let (pillar, pillar_raw) =
        spawn_with_shape(scene, BPX_BODY_STATIC, at(1003.0, 2.0), 710, pillar_shape);
    // The cylinder has a hidden companion shape; no convex mesh is counted for it.
    let with_pillar = counts();
    assert_eq!(with_pillar.shapes, before.shapes + 3);
    assert_eq!(with_pillar.convex_meshes, before.convex_meshes);

    let all = BpxQueryFilter {
        mask: !0,
        flags: BPX_QUERY_STATIC | BPX_QUERY_DYNAMIC,
        exclude: ptr::null(),
        exclude_count: 0,
    };
    let sphere = BpxGeometry {
        kind: BPX_GEOMETRY_SPHERE,
        params: [0.2, 0.0, 0.0],
        mesh: ptr::null(),
    };
    // SAFETY: `scene` is live; `out` has four elements.
    unsafe {
        assert_ok(bpx_scene_step(scene, 1.0 / 60.0), "controller step");
        let mut out = [BpxQueryHit::default(); 4];
        let n = bpx_scene_overlap(scene, &sphere, at(1003.0, 2.0), &all, out.as_mut_ptr(), 4);
        assert_eq!(n, 1, "user queries never see companions");
        assert_eq!(out[0].collider, 711);
    }

    let desc = |shape, size, x: f32, user_data| BpxControllerDesc {
        center: BpxVec3 { x, y: 1.5, z: 0.0 },
        up: BpxVec3 {
            x: 0.0,
            y: 1.0,
            z: 0.0,
        },
        shape,
        size,
        step_offset: 0.2,
        contact_offset: 0.02,
        slope_cosine: 0.7,
        memberships: !0,
        filters: !0,
        user_data,
    };
    let create = |desc: BpxControllerDesc| {
        let mut controller = ptr::null_mut();
        // SAFETY: live scene; valid descriptor and out-pointer.
        let status = unsafe { bpx_controller_create(scene, &desc, &mut controller) };
        (status, controller)
    };
    let invalid = [
        desc(BPX_CONTROLLER_CAPSULE, [0.0, 1.0, 0.0], 1000.0, 1),
        desc(BPX_CONTROLLER_BOX, [0.3, 0.9, -1.0], 1000.0, 1),
        desc(7, [0.3, 0.9, 0.3], 1000.0, 1),
        BpxControllerDesc {
            up: BpxVec3 {
                x: 0.0,
                y: 2.0,
                z: 0.0,
            },
            ..desc(BPX_CONTROLLER_CAPSULE, [0.3, 1.0, 0.0], 1000.0, 1)
        },
    ];
    for desc in invalid {
        assert_eq!(create(desc).0, BPX_ERR_INVALID_ARGUMENT);
    }
    let (status, capsule) = create(desc(BPX_CONTROLLER_CAPSULE, [0.3, 1.0, 0.0], 1000.0, 801));
    assert_ok(status, "capsule controller");
    let (status, boxy) = create(desc(BPX_CONTROLLER_BOX, [0.3, 0.8, 0.3], 1000.0, 802));
    assert_ok(status, "box controller");
    let mv = |controller, x: f32, y: f32| {
        let mut moved = BpxControllerMove::default();
        // SAFETY: live controller; valid out-pointers sized by the reported count.
        unsafe {
            assert_ok(
                bpx_controller_move(
                    controller,
                    BpxVec3 { x, y, z: 0.0 },
                    0.0,
                    1.0 / 60.0,
                    &mut moved,
                ),
                "move",
            );
            let n = bpx_controller_hits(controller, ptr::null_mut(), 0);
            assert_eq!(n, moved.hit_count);
            let mut hits = vec![BpxControllerHit::default(); n as usize];
            assert_eq!(bpx_controller_hits(controller, hits.as_mut_ptr(), n), n);
            (moved, hits)
        }
    };

    // Both start at x = 1000; move the box out of the way first.
    // SAFETY: live controller.
    unsafe {
        assert_ok(
            bpx_controller_set_center(
                boxy,
                BpxVec3 {
                    x: 997.0,
                    y: 1.0,
                    z: 0.0,
                },
            ),
            "box center",
        );
    }
    let (moved, hits) = mv(capsule, 0.0, -1.0);
    assert_ne!(moved.collisions & BPX_CONTROLLER_HIT_BELOW, 0);
    let ground_hit = hits[moved.ground as usize];
    assert_eq!((ground_hit.collider, ground_hit.body), (701, 700));
    assert!(ground_hit.normal.y > 0.99, "{ground_hit:?}");
    assert!((moved.center.y - 0.82).abs() < 0.02, "{moved:?}");

    // The capsule walks into the pillar through its companion.
    let (moved, hits) = mv(capsule, 4.0, -0.1);
    assert_ne!(moved.collisions & BPX_CONTROLLER_HIT_SIDE, 0, "{moved:?}");
    assert!((moved.center.x - 1002.18).abs() < 0.03, "{moved:?}");
    let side = hits
        .iter()
        .find(|h| h.collider == 711)
        .expect("a pillar hit");
    assert!(side.normal.x < -0.99 && side.body == 710, "{side:?}");
    assert_eq!(hits.iter().filter(|h| h.collider == 711).count(), 1);

    // The box walks into the capsule.
    let (moved, hits) = mv(boxy, 8.0, -0.5);
    let other = hits
        .iter()
        .find(|h| h.collider == 801)
        .expect("a controller hit");
    assert_eq!(other.flags, BPX_CONTROLLER_HIT_CONTROLLER);
    assert!(moved.center.x < 1001.6, "{moved:?}");
    assert!(
        (moved.center.y - 0.82).abs() < 0.03,
        "the box stands at its half height: {moved:?}"
    );

    // Short moves are skipped.
    let mut moved = BpxControllerMove::default();
    // SAFETY: live controllers and pillar; valid out-pointers.
    unsafe {
        assert_ok(
            bpx_controller_move(
                capsule,
                BpxVec3 {
                    x: -0.01,
                    y: 0.0,
                    z: 0.0,
                },
                0.1,
                1.0 / 60.0,
                &mut moved,
            ),
            "short move",
        );
        assert_eq!(moved.hit_count, 0);

        // Detaching the cylinder detaches its companion.
        let shapes = counts().shapes;
        bpx_actor_detach_shape(pillar, pillar_raw);
        assert_eq!(counts().shapes, shapes - 2);
        bpx_controller_release(capsule);
        bpx_controller_release(boxy);
        bpx_actor_release(pillar);
        bpx_actor_release(ground);
    }
    let after = counts();
    assert_eq!(after.shapes, before.shapes);
    assert_eq!(after.convex_meshes, before.convex_meshes);
}
