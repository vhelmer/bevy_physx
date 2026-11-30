//! Cloth: deformable surfaces simulated on the GPU.
//!
//! Only the error paths run without a GPU. The GPU tests check process-wide PhysX
//! object counts, so `scripts/test-gpu.sh` runs them with a single test thread.

mod common;

use bevy::asset::AssetPlugin;
use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

fn app(gpu_mode: GpuMode) -> App {
    let mut app = test_app_with_plugins(
        PhysicsPlugin {
            worker_threads: 0,
            gpu_mode,
            ..default()
        },
        AssetPlugin::default(),
    );
    app.init_asset::<Mesh>();
    app
}

/// A horizontal square of `size` with `cells` quads along each side.
fn sheet(app: &mut App, size: f32, cells: u32) -> Handle<Mesh> {
    let mesh = Plane3d::default()
        .mesh()
        .size(size, size)
        .subdivisions(cells - 1)
        .build();
    app.world_mut().resource_mut::<Assets<Mesh>>().add(mesh)
}

fn mesh(app: &App, handle: &Handle<Mesh>) -> Mesh {
    app.world()
        .resource::<Assets<Mesh>>()
        .get(handle)
        .expect("the mesh is alive")
        .clone()
}

fn error(app: &App, entity: Entity) -> Option<String> {
    app.world()
        .get::<PhysicsError>(entity)
        .map(|error| error.message.clone())
}

#[test]
fn cloth_needs_a_gpu_scene() {
    let mut app = app(GpuMode::Off);
    if stats(&app).gpu_active {
        // `BEVY_PHYSX_TEST_GPU` turned this scene into a GPU scene.
        return;
    }
    let source = sheet(&mut app, 1.0, 4);
    let cloth = app
        .world_mut()
        .spawn((
            Cloth::default(),
            Mesh3d(source.clone()),
            Transform::from_xyz(0.0, 1.0, 0.0),
        ))
        .id();
    step(&mut app, 2);
    let message = error(&app, cloth).expect("the cloth has an error");
    assert!(message.contains("GPU scene"), "{message}");
    // The entity keeps its mesh, which stays unchanged.
    assert_eq!(get::<Mesh3d>(&app, cloth).0, source);
    assert_eq!(stats(&app).physx_reports, 0);

    // Removing the component clears the error.
    app.world_mut().entity_mut(cloth).remove::<Cloth>();
    step(&mut app, 1);
    assert!(!has::<PhysicsError>(&app, cloth));
}

#[test]
fn cloth_reports_invalid_meshes_and_settings() {
    let mut app = app(GpuMode::Off);
    let lines = app.world_mut().resource_mut::<Assets<Mesh>>().add(
        Mesh::new(bevy::mesh::PrimitiveTopology::LineList, Default::default())
            .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, vec![[0.0f32; 3]; 2]),
    );
    let source = sheet(&mut app, 1.0, 4);
    let spawn = |app: &mut App, cloth: Cloth, mesh: &Handle<Mesh>| {
        app.world_mut().spawn((cloth, Mesh3d(mesh.clone()))).id()
    };
    let not_triangles = spawn(&mut app, Cloth::default(), &lines);
    let massless = spawn(&mut app, Cloth::new(0.0), &source);
    let bad_pin = spawn(
        &mut app,
        Cloth::default().with_pin(DeformablePin::world([25])),
        &source,
    );
    step(&mut app, 2);
    let message = error(&app, not_triangles).unwrap();
    assert!(message.contains("triangle-list"), "{message}");
    let message = error(&app, massless).unwrap();
    assert!(message.contains("mass"), "{message}");
    let message = error(&app, bad_pin).unwrap();
    assert!(message.contains("out of range"), "{message}");
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn pin_vertices_are_selected_by_position() {
    let mut app = app(GpuMode::Off);
    let handle = sheet(&mut app, 1.0, 2);
    let mesh = mesh(&app, &handle);
    // Three vertices along each side.
    assert_eq!(
        DeformablePin::vertices_where(&mesh, |p| p.z < -0.49).len(),
        3
    );
    assert_eq!(DeformablePin::vertices_where(&mesh, |_| true).len(), 9);
}

#[cfg(feature = "gpu")]
mod gpu {
    use super::*;
    use bevy_physx5_sys as sys;
    use core::ptr;

    fn gpu_app() -> App {
        let app = app(GpuMode::Required);
        assert!(stats(&app).gpu_active);
        app
    }

    /// World positions of the vertices of a cloth whose transform is a translation.
    fn positions(app: &App, cloth: Entity) -> Vec<Vec3> {
        let offset = get::<Transform>(app, cloth).translation;
        let mesh = mesh(app, &get::<Mesh3d>(app, cloth).0);
        let positions = mesh.attribute(Mesh::ATTRIBUTE_POSITION).unwrap();
        positions
            .as_float3()
            .unwrap()
            .iter()
            .map(|&p| Vec3::from(p) + offset)
            .collect()
    }

    fn assert_clean(app: &App, cloth: Entity) {
        assert_eq!(error(app, cloth), None);
        assert_eq!(stats(app).physx_reports, 0);
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
    fn pinned_cloth_hangs_down() {
        let mut app = gpu_app();
        let source = sheet(&mut app, 1.0, 16);
        let edge = DeformablePin::vertices_where(&mesh(&app, &source), |p| p.z < -0.49);
        let cloth = app
            .world_mut()
            .spawn((
                Cloth::default().with_pin(DeformablePin::world(edge.clone())),
                Mesh3d(source.clone()),
                Transform::from_xyz(0.0, 2.0, 0.0),
            ))
            .id();
        let start = {
            step(&mut app, 1);
            positions(&app, cloth)
        };
        // The entity draws its own copy.
        assert_ne!(get::<Mesh3d>(&app, cloth).0, source);
        step(&mut app, 192);
        assert_clean(&app, cloth);
        let end = positions(&app, cloth);
        assert!(end.iter().all(|p| p.is_finite()));
        for &i in &edge {
            assert_near(end[i as usize], start[i as usize], 0.01);
        }
        let lowest = end.iter().map(|p| p.y).fold(f32::MAX, f32::min);
        // The free edge hangs about the cloth's length below the pinned one.
        assert!(lowest < 1.2, "lowest vertex at {lowest}");
        assert!(lowest > 0.85, "the cloth stretched to {lowest}");
        // The source mesh is unchanged.
        let source = mesh(&app, &source);
        let flat = source.attribute(Mesh::ATTRIBUTE_POSITION).unwrap();
        assert!(flat.as_float3().unwrap().iter().all(|p| p[1] == 0.0));
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
    fn cloth_drapes_over_a_sphere() {
        let mut app = gpu_app();
        app.world_mut().spawn(Collider::sphere(0.5));
        let source = sheet(&mut app, 2.0, 32);
        let cloth = app
            .world_mut()
            .spawn((
                Cloth::default(),
                Mesh3d(source),
                Transform::from_xyz(0.0, 1.0, 0.0),
            ))
            .id();
        step(&mut app, 256);
        assert_clean(&app, cloth);
        let end = positions(&app, cloth);
        let top = end
            .iter()
            .filter(|p| p.xz().length() < 0.05)
            .map(|p| p.y)
            .fold(f32::MIN, f32::max);
        assert!((0.48..0.6).contains(&top), "the top rests at {top}");
        let lowest = end.iter().map(|p| p.y).fold(f32::MAX, f32::min);
        assert!(lowest < 0.0, "the corners only fell to {lowest}");
        let deepest = end.iter().map(|p| p.length()).fold(f32::MAX, f32::min);
        assert!(deepest > 0.47, "a vertex is {deepest} from the center");
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
    fn pins_follow_their_body() {
        let mut app = gpu_app();
        let bar = app
            .world_mut()
            .spawn((
                RigidBody::Kinematic,
                Collider::cuboid(1.2, 0.05, 0.05),
                Transform::from_xyz(0.0, 2.0, -0.5),
            ))
            .id();
        let source = sheet(&mut app, 1.0, 12);
        let edge = DeformablePin::vertices_where(&mesh(&app, &source), |p| p.z < -0.49);
        let cloth = app
            .world_mut()
            .spawn((
                Cloth::default().with_pin(DeformablePin::body(bar, edge.clone())),
                Mesh3d(source),
                Transform::from_xyz(0.0, 2.0, 0.0),
                // The cloth does not touch the bar it hangs from.
                CollisionLayers::new(LayerMask(2), LayerMask(2)),
            ))
            .id();
        step(&mut app, 64);
        let before = positions(&app, cloth);
        app.world_mut()
            .get_mut::<Transform>(bar)
            .unwrap()
            .translation
            .x += 1.0;
        step(&mut app, 64);
        assert_clean(&app, cloth);
        let after = positions(&app, cloth);
        for &i in &edge {
            assert_near(after[i as usize], before[i as usize] + Vec3::X, 0.02);
        }
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
    fn cloth_works_with_direct_gpu_readback() {
        let mut app = test_app_with_plugins(
            PhysicsPlugin {
                worker_threads: 0,
                gpu_mode: GpuMode::Required,
                gpu_readback: GpuReadback::Direct,
                ..default()
            },
            AssetPlugin::default(),
        );
        app.init_asset::<Mesh>();
        assert!(stats(&app).direct_gpu_active);
        let ball = app
            .world_mut()
            .spawn((
                RigidBody::Dynamic,
                Collider::sphere(0.1),
                Transform::from_xyz(0.0, 3.0, 0.0),
            ))
            .id();
        let source = sheet(&mut app, 1.0, 12);
        let corners = DeformablePin::vertices_where(&mesh(&app, &source), |p| {
            p.x.abs() > 0.49 && p.z.abs() > 0.49
        });
        let cloth = app
            .world_mut()
            .spawn((
                Cloth::default().with_pin(DeformablePin::world(corners)),
                Mesh3d(source),
                Transform::from_xyz(0.0, 2.0, 0.0),
            ))
            .id();
        step(&mut app, 128);
        assert_clean(&app, cloth);
        // The ball lands in the cloth and is read back from the device.
        let y = translation(&app, ball).y;
        assert!((1.0..1.95).contains(&y), "the ball is at {y}");
    }

    fn object_counts(physics: *mut sys::BpxPhysics) -> sys::BpxObjectCounts {
        let mut counts = sys::BpxObjectCounts::default();
        // SAFETY: `physics` is a live reference and `counts` is valid.
        unsafe { sys::bpx_physics_object_counts(physics, &mut counts) };
        counts
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver; run separately for process-wide counts"]
    fn cloth_lifecycle_releases_everything() {
        let desc = sys::BpxPhysicsDesc {
            length_scale: 1.0,
            speed_scale: 10.0,
        };
        let mut physics = ptr::null_mut();
        // SAFETY: valid descriptor and out-pointer. The reference keeps the counts
        // observable.
        let status = unsafe { sys::bpx_physics_acquire(&desc, &mut physics) };
        assert_eq!(status, sys::BPX_OK);
        let baseline = object_counts(physics);
        {
            let mut app = gpu_app();
            let body = app
                .world_mut()
                .spawn((
                    RigidBody::Kinematic,
                    Collider::sphere(0.1),
                    Transform::from_xyz(0.0, 2.0, -0.5),
                ))
                .id();
            let source = sheet(&mut app, 1.0, 8);
            let edge = DeformablePin::vertices_where(&mesh(&app, &source), |p| p.z < -0.49);
            let cloth = app
                .world_mut()
                .spawn((
                    Cloth::default()
                        .with_pin(DeformablePin::body(body, edge.clone()))
                        .with_pin(DeformablePin::world([0])),
                    Mesh3d(source.clone()),
                    Transform::from_xyz(0.0, 2.0, 0.0),
                ))
                .id();
            step(&mut app, 8);
            assert_clean(&app, cloth);
            let counts = object_counts(physics);
            assert_eq!(counts.cloths, baseline.cloths + 1);
            assert_eq!(counts.cloth_pins, baseline.cloth_pins + 2);

            // Without its body the body pin goes, and comes back with a new body.
            app.world_mut()
                .entity_mut(body)
                .remove::<(RigidBody, Collider)>();
            step(&mut app, 2);
            assert_eq!(object_counts(physics).cloth_pins, baseline.cloth_pins + 1);
            app.world_mut()
                .entity_mut(body)
                .insert((RigidBody::Kinematic, Collider::sphere(0.1)));
            step(&mut app, 2);
            assert_eq!(object_counts(physics).cloth_pins, baseline.cloth_pins + 2);

            // A change re-creates the cloth.
            let copy = get::<Mesh3d>(&app, cloth).0;
            app.world_mut().get_mut::<Cloth>(cloth).unwrap().mass = 2.0;
            step(&mut app, 2);
            let counts = object_counts(physics);
            assert_eq!(counts.cloths, baseline.cloths + 1);
            assert_eq!(counts.cloth_pins, baseline.cloth_pins + 2);
            assert_eq!(get::<Mesh3d>(&app, cloth).0, copy);

            // Despawning the body releases its pin.
            app.world_mut().despawn(body);
            step(&mut app, 2);
            assert_eq!(object_counts(physics).cloth_pins, baseline.cloth_pins + 1);

            // Removing the cloth releases it and restores the mesh.
            app.world_mut().entity_mut(cloth).remove::<Cloth>();
            step(&mut app, 2);
            let counts = object_counts(physics);
            assert_eq!(counts.cloths, baseline.cloths);
            assert_eq!(counts.cloth_pins, baseline.cloth_pins);
            assert_eq!(get::<Mesh3d>(&app, cloth).0, source);

            // A scene dropped with a live cloth releases it.
            app.world_mut().entity_mut(cloth).insert(Cloth::default());
            step(&mut app, 2);
            assert_eq!(object_counts(physics).cloths, baseline.cloths + 1);
            assert_eq!(stats(&app).physx_reports, 0);
        }
        let after = object_counts(physics);
        assert_eq!(after.cloths, baseline.cloths);
        assert_eq!(after.cloth_pins, baseline.cloth_pins);
        assert_eq!(after.cloth_materials, baseline.cloth_materials);
        assert_eq!(after.scenes, baseline.scenes);
        assert_eq!(after.shapes, baseline.shapes);
        assert_eq!(after.triangle_meshes, baseline.triangle_meshes);
        assert_eq!(after.materials, baseline.materials);
        // SAFETY: releases the reference acquired above, exactly once.
        unsafe { sys::bpx_physics_release(physics) };
    }
}
