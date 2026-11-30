//! Soft bodies: deformable volumes simulated on the GPU.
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

fn add_mesh(app: &mut App, mesh: impl Into<Mesh>) -> Handle<Mesh> {
    app.world_mut().resource_mut::<Assets<Mesh>>().add(mesh)
}

fn ball(app: &mut App, radius: f32) -> Handle<Mesh> {
    let mesh = Sphere::new(radius)
        .mesh()
        .ico(3)
        .expect("a valid subdivision");
    add_mesh(app, mesh)
}

fn error(app: &App, entity: Entity) -> Option<String> {
    app.world()
        .get::<PhysicsError>(entity)
        .map(|error| error.message.clone())
}

#[test]
fn soft_bodies_need_a_gpu_scene() {
    let mut app = app(GpuMode::Off);
    if stats(&app).gpu_active {
        // `BEVY_PHYSX_TEST_GPU` turned this scene into a GPU scene.
        return;
    }
    let source = ball(&mut app, 0.3);
    let body = app
        .world_mut()
        .spawn((
            SoftBody::default(),
            Mesh3d(source.clone()),
            Transform::from_xyz(0.0, 1.0, 0.0),
        ))
        .id();
    step(&mut app, 2);
    let message = error(&app, body).expect("the soft body has an error");
    assert!(message.contains("GPU scene"), "{message}");
    assert_eq!(get::<Mesh3d>(&app, body).0, source);
    assert_eq!(stats(&app).physx_reports, 0);

    // Removing the component clears the error.
    app.world_mut().entity_mut(body).remove::<SoftBody>();
    step(&mut app, 1);
    assert!(!has::<PhysicsError>(&app, body));
}

#[test]
fn soft_body_settings_are_validated() {
    let mut app = app(GpuMode::Off);
    let source = ball(&mut app, 0.3);
    let cases = [
        (SoftBody::new(0.0), "density"),
        (
            SoftBody::default().with_material(SoftBodyMaterial {
                stiffness: -1.0,
                ..default()
            }),
            "stiffness",
        ),
        (
            SoftBody::default().with_material(SoftBodyMaterial {
                poissons_ratio: 0.5,
                ..default()
            }),
            "Poisson",
        ),
        (
            SoftBody {
                resolution: 0,
                ..default()
            },
            "resolution",
        ),
        (
            SoftBody::default().with_pin(DeformablePin::world([100_000])),
            "out of range",
        ),
    ];
    let entities: Vec<(Entity, &str)> = cases
        .into_iter()
        .map(|(body, expected)| {
            let entity = app.world_mut().spawn((body, Mesh3d(source.clone()))).id();
            (entity, expected)
        })
        .collect();
    step(&mut app, 2);
    for (entity, expected) in entities {
        let message = error(&app, entity).expect("the soft body has an error");
        assert!(message.contains(expected), "{message}");
    }
    assert_eq!(stats(&app).physx_reports, 0);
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

    fn block(app: &mut App, size: Vec3) -> Handle<Mesh> {
        add_mesh(app, Cuboid::from_size(size).mesh().build())
    }

    fn mesh(app: &App, handle: &Handle<Mesh>) -> Mesh {
        app.world()
            .resource::<Assets<Mesh>>()
            .get(handle)
            .expect("the mesh is alive")
            .clone()
    }

    /// Steps until the soft body draws its own copy of `source` or has an error. Its
    /// meshes are cooked in the background.
    fn wait_until_built(app: &mut App, body: Entity, source: &Handle<Mesh>) {
        for _ in 0..1000 {
            if get::<Mesh3d>(app, body).0 != *source || has::<PhysicsError>(app, body) {
                return;
            }
            step(app, 1);
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        panic!("the soft body was never built");
    }

    fn ground(app: &mut App) {
        app.world_mut().spawn((
            Collider::cuboid(10.0, 1.0, 10.0),
            Transform::from_xyz(0.0, -0.5, 0.0),
        ));
    }

    /// World positions of the vertices of a soft body whose transform is a
    /// translation.
    fn positions(app: &App, body: Entity) -> Vec<Vec3> {
        let offset = get::<Transform>(app, body).translation;
        let mesh = mesh(app, &get::<Mesh3d>(app, body).0);
        let positions = mesh.attribute(Mesh::ATTRIBUTE_POSITION).unwrap();
        positions
            .as_float3()
            .unwrap()
            .iter()
            .map(|&p| Vec3::from(p) + offset)
            .collect()
    }

    fn bounds(points: &[Vec3]) -> (Vec3, Vec3) {
        points.iter().fold(
            (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)),
            |(min, max), &p| (min.min(p), max.max(p)),
        )
    }

    fn assert_clean(app: &App, body: Entity) {
        assert_eq!(error(app, body), None);
        assert_eq!(stats(app).physx_reports, 0);
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
    fn ball_squashes_on_impact_and_comes_to_rest() {
        let mut app = gpu_app();
        ground(&mut app);
        let source = ball(&mut app, 0.3);
        let body = app
            .world_mut()
            .spawn((
                SoftBody::default(),
                Mesh3d(source.clone()),
                Transform::from_xyz(0.0, 1.5, 0.0),
            ))
            .id();
        wait_until_built(&mut app, body, &source);
        assert_clean(&app, body);
        // The entity draws its own copy.
        assert_ne!(get::<Mesh3d>(&app, body).0, source);
        let mut flattest = f32::MAX;
        let mut lowest = f32::MAX;
        for _ in 0..240 {
            step(&mut app, 1);
            let points = positions(&app, body);
            assert!(points.iter().all(|p| p.is_finite()));
            let (min, max) = bounds(&points);
            let size = max - min;
            flattest = flattest.min(size.y / size.x.max(size.z));
            lowest = lowest.min(min.y);
        }
        assert_clean(&app, body);
        assert!(flattest < 0.95, "the ball only squashed to {flattest}");
        assert!(lowest > -0.03, "the ball sank to {lowest}");
        let (min, max) = bounds(&positions(&app, body));
        let center = (min + max) / 2.0;
        assert!(
            (0.24..0.34).contains(&center.y),
            "the ball rests at {center}"
        );
        assert!(max.y - min.y > 0.5, "the ball stays flat: {min} {max}");
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
    fn pinned_beam_sags() {
        let mut app = gpu_app();
        let source = block(&mut app, Vec3::new(1.0, 0.2, 0.2));
        let end = DeformablePin::vertices_where(&mesh(&app, &source), |p| p.x < -0.49);
        let body = app
            .world_mut()
            .spawn((
                SoftBody::default()
                    // Stiff enough to hold out sideways.
                    .with_material(SoftBodyMaterial {
                        stiffness: 5e6,
                        damping: 0.001,
                        ..default()
                    })
                    .with_pin(DeformablePin::world(end.clone())),
                Mesh3d(source.clone()),
                Transform::from_xyz(0.0, 2.0, 0.0),
            ))
            .id();
        wait_until_built(&mut app, body, &source);
        let start = positions(&app, body);
        step(&mut app, 240);
        assert_clean(&app, body);
        let points = positions(&app, body);
        for &i in &end {
            assert_near(points[i as usize], start[i as usize], 0.01);
        }
        let tip = points
            .iter()
            .filter(|p| p.x > 0.4)
            .map(|p| p.y)
            .fold(f32::MIN, f32::max);
        // The free end sags but the beam holds out.
        assert!(tip < 2.08, "the tip only sagged to {tip}");
        // Hanging straight down would put it near 1.0.
        assert!(tip > 1.5, "the beam bent down to {tip}");
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
    fn heavy_box_sinks_into_a_cushion() {
        let mut app = gpu_app();
        ground(&mut app);
        let source = block(&mut app, Vec3::new(1.2, 0.3, 1.2));
        let cushion = app
            .world_mut()
            .spawn((
                SoftBody {
                    resolution: 12,
                    ..default()
                }
                .with_material(SoftBodyMaterial {
                    stiffness: 3e4,
                    ..default()
                }),
                Mesh3d(source.clone()),
                Transform::from_xyz(0.0, 0.16, 0.0),
            ))
            .id();
        wait_until_built(&mut app, cushion, &source);
        step(&mut app, 60);
        let weight = app
            .world_mut()
            .spawn((
                RigidBody::Dynamic,
                Collider::cuboid(0.3, 0.3, 0.3),
                ColliderDensity(8000.0),
                Transform::from_xyz(0.0, 0.8, 0.0),
            ))
            .id();
        step(&mut app, 180);
        assert_clean(&app, cushion);
        // The box rests in a dent it presses into the cushion, whose top was at 0.31.
        let y = translation(&app, weight).y;
        assert!((0.2..0.44).contains(&y), "the box is at {y}");
        let points = positions(&app, cushion);
        assert!(points.iter().all(|p| p.is_finite()));
        let corners = points.iter().filter(|p| p.y > 0.1).map(|p| p.y);
        let lowest = corners.fold(f32::MAX, f32::min);
        assert!(lowest > 0.28, "the corners sank to {lowest}");
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
    fn pins_follow_their_body() {
        let mut app = gpu_app();
        let bar = app
            .world_mut()
            .spawn((
                RigidBody::Kinematic,
                Collider::cuboid(0.6, 0.05, 0.05),
                Transform::from_xyz(0.0, 2.0, 0.0),
            ))
            .id();
        let source = block(&mut app, Vec3::splat(0.4));
        let top = DeformablePin::vertices_where(&mesh(&app, &source), |p| p.y > 0.19);
        let body = app
            .world_mut()
            .spawn((
                SoftBody::default().with_pin(DeformablePin::body(bar, top.clone())),
                Mesh3d(source.clone()),
                Transform::from_xyz(0.0, 1.8, 0.0),
                // The soft body does not touch the bar it hangs from.
                CollisionLayers::new(LayerMask(2), LayerMask(2)),
            ))
            .id();
        wait_until_built(&mut app, body, &source);
        step(&mut app, 64);
        let before = positions(&app, body);
        app.world_mut()
            .get_mut::<Transform>(bar)
            .unwrap()
            .translation
            .x += 1.0;
        step(&mut app, 64);
        assert_clean(&app, body);
        let after = positions(&app, body);
        for &i in &top {
            assert_near(after[i as usize], before[i as usize] + Vec3::X, 0.02);
        }
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
    fn a_new_mesh_rebuilds_the_soft_body() {
        let mut app = gpu_app();
        let sphere = ball(&mut app, 0.3);
        let body = app
            .world_mut()
            .spawn((
                SoftBody::default(),
                Mesh3d(sphere.clone()),
                Transform::from_xyz(0.0, 2.0, 0.0),
            ))
            .id();
        wait_until_built(&mut app, body, &sphere);
        let cube = block(&mut app, Vec3::splat(0.4));
        app.world_mut()
            .entity_mut(body)
            .insert(Mesh3d(cube.clone()));
        wait_until_built(&mut app, body, &cube);
        assert_clean(&app, body);
        // The copy follows the cube, which starts again where the entity is.
        let points = positions(&app, body);
        assert_eq!(points.len(), mesh(&app, &cube).count_vertices());
        let (min, max) = bounds(&points);
        assert_near(max - min, Vec3::splat(0.4), 0.02);
        assert!((min.y - 1.8).abs() < 0.1, "the cube starts at {min}");
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
    fn open_meshes_are_rejected() {
        let mut app = gpu_app();
        let sheet = Plane3d::default()
            .mesh()
            .size(1.0, 1.0)
            .subdivisions(3)
            .build();
        let sheet = add_mesh(&mut app, sheet);
        let body = app
            .world_mut()
            .spawn((SoftBody::default(), Mesh3d(sheet.clone())))
            .id();
        wait_until_built(&mut app, body, &sheet);
        let message = error(&app, body).expect("the soft body has an error");
        assert!(message.contains("closed"), "{message}");
        assert_eq!(get::<Mesh3d>(&app, body).0, sheet);
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
    fn soft_bodies_work_with_direct_gpu_readback() {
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
        ground(&mut app);
        let source = block(&mut app, Vec3::new(1.0, 0.3, 1.0));
        let cushion = app
            .world_mut()
            .spawn((
                SoftBody::default(),
                Mesh3d(source.clone()),
                Transform::from_xyz(0.0, 0.16, 0.0),
            ))
            .id();
        wait_until_built(&mut app, cushion, &source);
        let ball = app
            .world_mut()
            .spawn((
                RigidBody::Dynamic,
                Collider::sphere(0.1),
                Transform::from_xyz(0.0, 1.5, 0.0),
            ))
            .id();
        step(&mut app, 180);
        assert_clean(&app, cushion);
        // The ball lands on the cushion and is read back from the device.
        let y = translation(&app, ball).y;
        assert!((0.3..0.5).contains(&y), "the ball is at {y}");
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
    fn soft_bodies_report_no_sensor_or_contact_events() {
        let mut app = gpu_app();
        record::<SensorEntered>(&mut app);
        record::<SensorExited>(&mut app);
        record::<CollisionStarted>(&mut app);
        record::<CollisionEnded>(&mut app);
        let ground = app
            .world_mut()
            .spawn((
                Collider::cuboid(10.0, 1.0, 10.0),
                Transform::from_xyz(0.0, -0.5, 0.0),
                CollisionEvents,
            ))
            .id();
        let sensor = app
            .world_mut()
            .spawn((
                Collider::cuboid(3.0, 0.4, 3.0),
                Transform::from_xyz(0.0, 1.0, 0.0),
                Sensor,
            ))
            .id();
        // A rigid ball beside the soft body shows that the events are reported.
        let rigid = app
            .world_mut()
            .spawn((
                RigidBody::Dynamic,
                Collider::sphere(0.1),
                Transform::from_xyz(1.2, 2.0, 0.0),
                CollisionEvents,
            ))
            .id();
        let source = ball(&mut app, 0.3);
        let body = app
            .world_mut()
            .spawn((
                SoftBody::default(),
                Mesh3d(source.clone()),
                Transform::from_xyz(0.0, 2.0, 0.0),
            ))
            .id();
        wait_until_built(&mut app, body, &source);
        step(&mut app, 120);
        assert_clean(&app, body);
        let (min, _) = bounds(&positions(&app, body));
        assert!(
            min.y < 0.1,
            "the soft body fell through the sensor to {}",
            min.y
        );

        let known = [ground, sensor, rigid];
        let entered = take::<SensorEntered>(&mut app);
        assert!(entered.iter().any(|e| e.collider2 == rigid), "{entered:?}");
        let started = take::<CollisionStarted>(&mut app);
        assert!(
            started
                .iter()
                .any(|e| e.collider2 == rigid || e.collider1 == rigid)
        );
        let named: Vec<[Entity; 4]> = entered
            .iter()
            .map(|e| [e.collider1, e.collider2, e.body1, e.body2])
            .chain(
                take::<SensorExited>(&mut app)
                    .iter()
                    .map(|e| [e.collider1, e.collider2, e.body1, e.body2]),
            )
            .chain(
                started
                    .iter()
                    .map(|e| [e.collider1, e.collider2, e.body1, e.body2]),
            )
            .chain(
                take::<CollisionEnded>(&mut app)
                    .iter()
                    .map(|e| [e.collider1, e.collider2, e.body1, e.body2]),
            )
            .collect();
        for entity in named.into_iter().flatten() {
            assert!(known.contains(&entity), "an event names {entity}");
        }
    }

    fn object_counts(physics: *mut sys::BpxPhysics) -> sys::BpxObjectCounts {
        let mut counts = sys::BpxObjectCounts::default();
        // SAFETY: `physics` is a live reference and `counts` is valid.
        unsafe { sys::bpx_physics_object_counts(physics, &mut counts) };
        counts
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver; run separately for process-wide counts"]
    fn soft_body_lifecycle_releases_everything() {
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
            let bar = app
                .world_mut()
                .spawn((
                    RigidBody::Kinematic,
                    Collider::sphere(0.1),
                    Transform::from_xyz(0.0, 2.3, 0.0),
                ))
                .id();
            let source = block(&mut app, Vec3::splat(0.4));
            let top = DeformablePin::vertices_where(&mesh(&app, &source), |p| p.y > 0.19);
            let body = app
                .world_mut()
                .spawn((
                    SoftBody::default()
                        .with_pin(DeformablePin::body(bar, top.clone()))
                        .with_pin(DeformablePin::world([0])),
                    Mesh3d(source.clone()),
                    Transform::from_xyz(0.0, 2.0, 0.0),
                ))
                .id();
            wait_until_built(&mut app, body, &source);
            step(&mut app, 2);
            assert_clean(&app, body);
            let counts = object_counts(physics);
            assert_eq!(counts.soft_bodies, baseline.soft_bodies + 1);
            assert_eq!(counts.soft_body_pins, baseline.soft_body_pins + 2);

            // Without its body the body pin goes, and comes back with a new body.
            app.world_mut()
                .entity_mut(bar)
                .remove::<(RigidBody, Collider)>();
            step(&mut app, 2);
            let pins = object_counts(physics).soft_body_pins;
            assert_eq!(pins, baseline.soft_body_pins + 1);
            app.world_mut()
                .entity_mut(bar)
                .insert((RigidBody::Kinematic, Collider::sphere(0.1)));
            step(&mut app, 2);
            let pins = object_counts(physics).soft_body_pins;
            assert_eq!(pins, baseline.soft_body_pins + 2);

            // A change re-creates the soft body once its meshes are cooked again; the old
            // one lives until then.
            let copy = get::<Mesh3d>(&app, body).0;
            app.world_mut().get_mut::<SoftBody>(body).unwrap().density = 500.0;
            for _ in 0..200 {
                step(&mut app, 1);
                std::thread::sleep(std::time::Duration::from_millis(1));
            }
            let counts = object_counts(physics);
            assert_eq!(counts.soft_bodies, baseline.soft_bodies + 1);
            assert_eq!(counts.soft_body_pins, baseline.soft_body_pins + 2);
            assert_eq!(get::<Mesh3d>(&app, body).0, copy);

            // Despawning the body releases its pin.
            app.world_mut().despawn(bar);
            step(&mut app, 2);
            let pins = object_counts(physics).soft_body_pins;
            assert_eq!(pins, baseline.soft_body_pins + 1);

            // Removing the soft body releases it and restores the mesh.
            app.world_mut().entity_mut(body).remove::<SoftBody>();
            step(&mut app, 2);
            let counts = object_counts(physics);
            assert_eq!(counts.soft_bodies, baseline.soft_bodies);
            assert_eq!(counts.soft_body_pins, baseline.soft_body_pins);
            assert_eq!(get::<Mesh3d>(&app, body).0, source);

            // A scene dropped with a live soft body releases it.
            app.world_mut().entity_mut(body).insert(SoftBody::default());
            wait_until_built(&mut app, body, &source);
            assert_eq!(object_counts(physics).soft_bodies, baseline.soft_bodies + 1);
            assert_eq!(stats(&app).physx_reports, 0);
        }
        let after = object_counts(physics);
        assert_eq!(after.soft_bodies, baseline.soft_bodies);
        assert_eq!(after.soft_body_pins, baseline.soft_body_pins);
        assert_eq!(after.soft_body_materials, baseline.soft_body_materials);
        assert_eq!(after.scenes, baseline.scenes);
        assert_eq!(after.shapes, baseline.shapes);
        assert_eq!(after.materials, baseline.materials);
        // SAFETY: releases the reference acquired above, exactly once.
        unsafe { sys::bpx_physics_release(physics) };
    }
}
