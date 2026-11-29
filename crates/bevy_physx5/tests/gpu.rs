//! Scene initialization and rigid-body simulation with optional CUDA.

mod common;

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

fn falling_sphere(app: &mut App) -> Entity {
    app.world_mut()
        .spawn(Collider::cuboid(10.0, 1.0, 10.0))
        .insert(Transform::from_xyz(0.0, -0.5, 0.0));
    app.world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.25),
            Transform::from_xyz(0.0, 3.0, 0.0),
        ))
        .id()
}

fn plugin(gpu_mode: GpuMode) -> PhysicsPlugin {
    PhysicsPlugin {
        gpu_mode,
        worker_threads: 0,
        ..default()
    }
}

#[test]
fn enhanced_determinism_keeps_auto_on_the_cpu() {
    let mut app = test_app_with(PhysicsPlugin {
        enhanced_determinism: true,
        ..plugin(GpuMode::Auto)
    });
    let ball = falling_sphere(&mut app);
    step(&mut app, 128);
    assert!(!stats(&app).gpu_active);
    assert_near(translation(&app, ball), Vec3::Y * 0.25, 0.02);
}

#[test]
#[should_panic(expected = "GPU simulation unavailable")]
fn enhanced_determinism_rejects_required_gpu() {
    let _ = test_app_with(PhysicsPlugin {
        enhanced_determinism: true,
        ..plugin(GpuMode::Required)
    });
}

#[cfg(not(feature = "gpu"))]
#[test]
fn auto_runs_on_a_cpu_only_build() {
    let mut app = test_app_with(PhysicsPlugin {
        gpu_readback: GpuReadback::Direct,
        ..plugin(GpuMode::Auto)
    });
    step(&mut app, 1);
    assert_eq!(stats(&app).steps, 1);
    assert!(!stats(&app).gpu_active);
    assert!(!stats(&app).direct_gpu_active);
}

#[cfg(not(feature = "gpu"))]
#[test]
#[should_panic(expected = "GPU simulation unavailable")]
fn required_reports_missing_gpu_feature() {
    let _ = test_app_with(plugin(GpuMode::Required));
}

#[cfg(feature = "gpu")]
#[test]
#[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
fn gpu_dynamics_and_broad_phase_step_a_rigid_body() {
    let mut gpu = test_app_with(plugin(GpuMode::Required));
    assert!(stats(&gpu).gpu_active);
    assert!(!stats(&gpu).direct_gpu_active);
    let ball = falling_sphere(&mut gpu);

    step(&mut gpu, 16);
    assert!(translation(&gpu, ball).y < 2.9);
    step(&mut gpu, 112);
    assert_near(translation(&gpu, ball), Vec3::Y * 0.25, 0.02);
    assert_eq!(stats(&gpu).physx_reports, 0);
}

#[cfg(feature = "gpu")]
#[test]
#[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
fn direct_gpu_reads_poses_and_velocities() {
    let mut app = test_app_with(PhysicsPlugin {
        gpu_readback: GpuReadback::Direct,
        ..plugin(GpuMode::Required)
    });
    assert!(stats(&app).gpu_active);
    assert!(stats(&app).direct_gpu_active);
    record::<CollisionStarted>(&mut app);
    record::<ContactsReported>(&mut app);
    let ball = falling_sphere(&mut app);
    app.world_mut()
        .entity_mut(ball)
        .insert((CollisionEvents, ReportContacts));
    let spinning = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::cuboid(0.3, 0.5, 0.7),
            Transform::from_xyz(20.0, 3.0, 0.0),
            LinearVelocity(Vec3::X),
            AngularVelocity(Vec3::Y),
        ))
        .id();
    step(&mut app, 16);
    assert!(translation(&app, ball).y < 2.9);
    assert!(translation(&app, spinning).x > 20.1);
    assert!(app.world().get::<Transform>(spinning).unwrap().rotation.y > 0.1);
    assert_near(
        app.world().get::<AngularVelocity>(spinning).unwrap().0,
        Vec3::Y,
        0.001,
    );
    assert!(app.world().get::<LinearVelocity>(spinning).unwrap().0.y < -2.0);
    step(&mut app, 112);
    assert_near(translation(&app, ball), Vec3::Y * 0.25, 0.02);
    assert!(take::<CollisionStarted>(&mut app).is_empty());
    assert!(take::<ContactsReported>(&mut app).is_empty());
    assert_eq!(stats(&app).active_bodies, 2);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[cfg(feature = "gpu")]
#[test]
#[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
fn direct_gpu_handles_runtime_edits_and_actor_reuse() {
    use bevy::ecs::system::RunSystemOnce;

    let mut app = test_app_with(PhysicsPlugin {
        gpu_readback: GpuReadback::Direct,
        ..plugin(GpuMode::Required)
    });
    app.world_mut().resource_mut::<Gravity>().0 = Vec3::ZERO;
    let floor = app
        .world_mut()
        .spawn((
            Collider::cuboid(30.0, 0.5, 5.0),
            Transform::from_xyz(0.0, -1.0, 0.0),
        ))
        .id();
    step(&mut app, 1);
    let spawn = |app: &mut App, x: f32| {
        app.world_mut()
            .spawn((
                RigidBody::Dynamic,
                Collider::sphere(0.25),
                Transform::from_xyz(x, 0.0, 0.0),
                LinearVelocity(Vec3::X),
            ))
            .id()
    };
    let body = spawn(&mut app, 2.0);
    let kinematic = app
        .world_mut()
        .spawn((
            RigidBody::Kinematic,
            Collider::sphere(0.25),
            Transform::from_xyz(0.0, 4.0, 0.0),
            LinearVelocity(Vec3::X),
        ))
        .id();
    step(&mut app, 1);
    assert_near(
        translation(&app, body),
        Vec3::X * (2.0 + FIXED_DT as f32),
        0.001,
    );
    assert_near(
        translation(&app, kinematic),
        Vec3::new(FIXED_DT as f32, 4.0, 0.0),
        0.001,
    );
    app.world_mut().entity_mut(body).insert((
        Transform::from_xyz(10.0, 0.0, 0.0),
        LinearVelocity(Vec3::Z * 2.0),
        AngularVelocity(Vec3::Y),
    ));
    step(&mut app, 2);
    assert_near(
        translation(&app, body),
        Vec3::new(10.0, 0.0, 4.0 * FIXED_DT as f32),
        0.001,
    );
    assert_near(get::<LinearVelocity>(&app, body).0, Vec3::Z * 2.0, 0.001);
    assert_near(get::<AngularVelocity>(&app, body).0, Vec3::Y, 0.001);
    let (hit, old_pose_hit) = app
        .world_mut()
        .run_system_once(|query: SpatialQuery| {
            (
                query.cast_ray(
                    Vec3::new(10.0, 1.0, 0.0),
                    Dir3::NEG_Y,
                    3.0,
                    &QueryFilter::default(),
                ),
                query.cast_ray(
                    Vec3::new(2.0, 1.0, 0.0),
                    Dir3::NEG_Y,
                    3.0,
                    &QueryFilter::default().only_dynamic(),
                ),
            )
        })
        .unwrap();
    assert_eq!(hit.map(|hit| hit.collider), Some(floor));
    assert!(old_pose_hit.is_none());
    app.world_mut().despawn(body);
    let replacement = spawn(&mut app, -2.0);
    step(&mut app, 1);
    assert_near(
        translation(&app, replacement),
        Vec3::X * (-2.0 + FIXED_DT as f32),
        0.001,
    );
    assert_eq!(stats(&app).rigid_actors, 3);
    assert_eq!(stats(&app).active_bodies, 2);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[cfg(feature = "gpu")]
#[test]
#[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
fn direct_gpu_solves_d6_constraints_and_rejects_fixed_joint() {
    let mut app = test_app_with(PhysicsPlugin {
        gpu_readback: GpuReadback::Direct,
        ..plugin(GpuMode::Required)
    });
    let anchor = app
        .world_mut()
        .spawn((RigidBody::Static, Transform::default()))
        .id();
    let body = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.25),
            Transform::default(),
        ))
        .id();
    let joint = app.world_mut().spawn(D6Joint::new(anchor, body)).id();
    let unsupported = app.world_mut().spawn(FixedJoint::new(anchor, body)).id();
    step(&mut app, 32);
    assert_near(translation(&app, body), Vec3::ZERO, 0.02);
    assert!(!has::<PhysicsError>(&app, joint));
    assert!(
        get::<PhysicsError>(&app, unsupported)
            .message
            .contains("unsupported with Direct GPU readback")
    );
    assert_eq!(stats(&app).physx_reports, 0);
}

#[cfg(feature = "gpu")]
#[test]
#[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
fn direct_gpu_disables_swept_ccd_and_sleeping() {
    let mut app = test_app_with(PhysicsPlugin {
        gpu_readback: GpuReadback::Direct,
        ..plugin(GpuMode::Required)
    });
    let body = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.25),
            GravityScale(0.0),
            Ccd,
        ))
        .id();
    step(&mut app, 64);
    assert_near(translation(&app, body), Vec3::ZERO, 0.001);
    assert!(
        get::<PhysicsError>(&app, body)
            .message
            .contains("unsupported with Direct GPU readback")
    );
    assert!(!has::<Sleeping>(&app, body));
    assert_eq!(stats(&app).active_bodies, 1);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[cfg(feature = "gpu")]
#[test]
#[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
fn direct_gpu_reports_that_character_controllers_are_unavailable() {
    let mut app = test_app_with(PhysicsPlugin {
        gpu_readback: GpuReadback::Direct,
        ..plugin(GpuMode::Required)
    });
    let controller = app.world_mut().spawn(CharacterController::default()).id();
    step(&mut app, 1);
    assert!(
        get::<PhysicsError>(&app, controller)
            .message
            .contains("unsupported with Direct GPU readback")
    );
    assert_eq!(stats(&app).rigid_actors, 0);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[cfg(feature = "gpu")]
#[test]
#[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
fn direct_gpu_reports_that_vehicle_updates_are_unavailable() {
    let mut app = test_app_with(PhysicsPlugin {
        gpu_readback: GpuReadback::Direct,
        ..plugin(GpuMode::Required)
    });
    let car = app
        .world_mut()
        .spawn((Vehicle::default(), Collider::cuboid(1.4, 0.4, 2.6)))
        .id();
    step(&mut app, 4);
    assert!(
        get::<PhysicsError>(&app, car)
            .message
            .contains("unsupported with Direct GPU readback")
    );
    assert!(translation(&app, car).y < 0.0);
    assert_eq!(stats(&app).physx_reports, 0);
}

#[cfg(feature = "gpu")]
#[test]
#[ignore = "run separately with PHYSX5_GPU_LIBRARY pointing to a missing file"]
fn missing_gpu_module_falls_back_in_auto_mode() {
    let mut app = test_app_with(PhysicsPlugin {
        gpu_readback: GpuReadback::Direct,
        ..plugin(GpuMode::Auto)
    });
    let ball = falling_sphere(&mut app);
    step(&mut app, 128);
    assert!(!stats(&app).gpu_active);
    assert!(!stats(&app).direct_gpu_active);
    assert_near(translation(&app, ball), Vec3::Y * 0.25, 0.02);
}

#[cfg(feature = "gpu")]
#[test]
#[ignore = "run separately with PHYSX5_GPU_LIBRARY pointing to a missing file"]
#[should_panic(expected = "GPU simulation unavailable")]
fn missing_gpu_module_is_rejected_in_required_mode() {
    let _ = test_app_with(plugin(GpuMode::Required));
}
