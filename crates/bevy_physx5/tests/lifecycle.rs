//! Creating and dropping apps must not leak PhysX objects.
//!
//! PhysX object counts are process-wide. Run separately or with a single test thread.

mod common;

use core::ptr;

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_sys as sys;
use common::*;

#[cfg(feature = "gpu")]
#[test]
#[ignore = "requires a compatible NVIDIA GPU and CUDA driver; run separately for process-wide counts"]
fn direct_gpu_releases_actors_and_scenes() {
    let desc = sys::BpxPhysicsDesc {
        length_scale: 1.0,
        speed_scale: 10.0,
    };
    let mut physics = ptr::null_mut();
    // SAFETY: valid descriptor and out-pointer. The reference keeps the counts observable.
    let status = unsafe { sys::bpx_physics_acquire(&desc, &mut physics) };
    assert_eq!(status, sys::BPX_OK);
    let baseline = object_counts(physics);
    for _ in 0..3 {
        let mut app = test_app_with(PhysicsPlugin {
            worker_threads: 0,
            gpu_mode: GpuMode::Required,
            gpu_readback: GpuReadback::Direct,
            ..default()
        });
        let mut bodies = Vec::new();
        // Grow the readback buffers between steps, then drop a scene with live bodies.
        for n in [1, 32] {
            for _ in 0..n {
                let x = 2.0 * bodies.len() as f32;
                bodies.push(
                    app.world_mut()
                        .spawn((
                            RigidBody::Dynamic,
                            Collider::sphere(0.25),
                            Transform::from_xyz(x, 0.0, 0.0),
                        ))
                        .id(),
                );
            }
            step(&mut app, 1);
            assert_eq!(stats(&app).active_bodies as usize, bodies.len());
        }
        app.world_mut().despawn(bodies[0]);
        step(&mut app, 1);
        assert_eq!(stats(&app).rigid_actors, 32);
        assert_eq!(object_counts(physics).shapes, baseline.shapes + 32);
        assert_eq!(stats(&app).physx_reports, 0);
        drop(app);
        let after = object_counts(physics);
        assert_eq!(after.scenes, baseline.scenes);
        assert_eq!(after.shapes, baseline.shapes);
        assert_eq!(after.materials, baseline.materials);
    }
    // SAFETY: releases the reference acquired above, exactly once.
    unsafe { sys::bpx_physics_release(physics) };
}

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

        churn(&mut first, physics, &baseline);
        joint_churn(&mut second, physics, &baseline);
    }
    for pre_cooked in [false, true] {
        // Dropped with meshes still alive.
        let mut app = mesh_app();
        mesh_churn(&mut app, physics, &baseline, pre_cooked);
    }
    {
        let mut app = weightless_app();
        articulation_churn(&mut app, physics, &baseline);
    }
    {
        // Dropped with an aggregate still alive.
        let mut app = weightless_app();
        aggregate_churn(&mut app, physics, &baseline);
    }
    {
        let mut app = weightless_app();
        let spawn = |app: &mut App| app.world_mut().spawn(CharacterController::default()).id();
        let controller = spawn(&mut app);
        for _ in 0..3 {
            step(&mut app, 1);
            let counts = object_counts(physics);
            assert_eq!(counts.shapes, baseline.shapes + 1);
            assert_eq!(counts.materials, baseline.materials + 1);
            app.world_mut()
                .entity_mut(controller)
                .remove::<CharacterController>();
            step(&mut app, 1);
            let counts = object_counts(physics);
            assert_eq!(counts.shapes, baseline.shapes);
            assert_eq!(counts.materials, baseline.materials);
            app.world_mut()
                .entity_mut(controller)
                .insert(CharacterController::default());
        }
        // Scene shutdown also releases a controller whose entity is still alive.
        step(&mut app, 1);
    }
    {
        let mut app = weightless_app();
        for _ in 0..3 {
            let car = app
                .world_mut()
                .spawn((Vehicle::default(), Collider::cuboid(1.4, 0.4, 2.6)))
                .id();
            step(&mut app, 1);
            assert_eq!(object_counts(physics).shapes, baseline.shapes + 1);
            assert_eq!(object_counts(physics).constraints, baseline.constraints);
            app.world_mut().despawn(car);
            step(&mut app, 1);
            assert_eq!(object_counts(physics).shapes, baseline.shapes);
            assert_eq!(stats(&app).rigid_actors, 0);
        }
    }
    {
        let mut app = weightless_app();
        let target = app.world_mut().spawn(Collider::sphere(0.25)).id();
        let platform = app
            .world_mut()
            .spawn((
                Collider::cuboid(1.0, 0.2, 1.0),
                CollisionExclusions(vec![target]),
                ContactModification {
                    one_way: Some(OneWayContact::default()),
                    ..default()
                },
            ))
            .id();
        step(&mut app, 1);
        assert_eq!(object_counts(physics).shapes, baseline.shapes + 2);
        app.world_mut().despawn(target);
        step(&mut app, 1);
        assert_eq!(object_counts(physics).shapes, baseline.shapes + 1);
        app.world_mut().despawn(platform);
        step(&mut app, 1);
        assert_eq!(object_counts(physics).shapes, baseline.shapes);
        assert_eq!(object_counts(physics).materials, baseline.materials);
    }
    {
        // Disabled bodies and colliders are released whether or not they are enabled
        // again, and an app may be dropped while they are disabled.
        let mut app = weightless_app();
        let mut bodies = Vec::new();
        for i in 0..8 {
            let body = app
                .world_mut()
                .spawn((
                    RigidBody::Dynamic,
                    Collider::cylinder(0.5, 1.0),
                    Transform::from_xyz(2.0 * i as f32, 0.0, 0.0),
                ))
                .with_child((Collider::cone(0.5, 1.0), ColliderDisabled))
                .id();
            bodies.push(body);
        }
        let joint = app
            .world_mut()
            .spawn(FixedJoint::new(bodies[0], bodies[1]))
            .id();
        step(&mut app, 1);
        // Each cylinder has a hidden companion shape for character controllers.
        assert_eq!(object_counts(physics).shapes, baseline.shapes + 16);
        for &body in &bodies {
            app.world_mut().entity_mut(body).insert(RigidBodyDisabled);
        }
        step(&mut app, 1);
        assert_eq!(stats(&app).rigid_actors, 0);
        for (i, &body) in bodies.iter().enumerate() {
            match i % 4 {
                0 => {
                    app.world_mut().despawn(body);
                }
                1 => {
                    app.world_mut()
                        .entity_mut(body)
                        .remove::<RigidBodyDisabled>();
                }
                2 => {
                    app.world_mut().entity_mut(body).insert(RigidBody::Static);
                }
                _ => {}
            }
        }
        app.world_mut().despawn(joint);
        step(&mut app, 1);
        assert_eq!(object_counts(physics).shapes, baseline.shapes + 12);
        assert_eq!(object_counts(physics).constraints, baseline.constraints);
        assert_eq!(stats(&app).physx_reports, 0);
    }

    let after = object_counts(physics);
    assert_eq!(after.scenes, baseline.scenes);
    assert_eq!(after.shapes, baseline.shapes);
    assert_eq!(after.materials, baseline.materials);
    assert_eq!(after.convex_meshes, baseline.convex_meshes);
    assert_eq!(after.triangle_meshes, baseline.triangle_meshes);
    assert_eq!(after.height_fields, baseline.height_fields);
    assert_eq!(after.constraints, baseline.constraints);
    assert_eq!(after.articulations, baseline.articulations);
    assert_eq!(after.aggregates, baseline.aggregates);

    // SAFETY: releases the reference acquired above, exactly once.
    unsafe { sys::bpx_physics_release(physics) };
}

fn articulation_churn(
    app: &mut App,
    physics: *mut sys::BpxPhysics,
    baseline: &sys::BpxObjectCounts,
) {
    let counts = |app: &mut App| {
        step(app, 1);
        let counts = object_counts(physics);
        (
            counts.articulations - baseline.articulations,
            counts.shapes - baseline.shapes,
            counts.mimic_joints - baseline.mimic_joints,
        )
    };
    let root = app
        .world_mut()
        .spawn(Articulation {
            fixed_base: true,
            self_collision: false,
        })
        .id();
    assert_eq!(counts(app), (1, 0, 0));
    let hinge = || ArticulationJoint::revolute();
    for i in 0..12 {
        let link = app
            .world_mut()
            .spawn((ArticulationLink(root), hinge(), Collider::sphere(0.25)))
            .id();
        let leaf = app
            .world_mut()
            .spawn((ArticulationLink(link), hinge(), Collider::sphere(0.25)))
            .id();
        let mimic = app
            .world_mut()
            .spawn(ArticulationMimicJoint::new(
                link,
                D6Axis::Twist,
                leaf,
                D6Axis::Twist,
                -1.0,
            ))
            .id();
        assert_eq!(counts(app), (1, 2, 1));
        // Alternately remove the mimic joint first and the links first.
        if i % 2 == 0 {
            app.world_mut().despawn(mimic);
            assert_eq!(counts(app), (1, 2, 0));
        }
        app.world_mut().despawn(link);
        assert!(app.world().get_entity(leaf).is_err());
        assert_eq!(counts(app), (1, 0, 0));
        if i % 2 == 1 {
            assert!(!has::<PhysicsError>(app, mimic), "waits for its links");
            app.world_mut().despawn(mimic);
        }
    }

    // Releasing an articulation releases its mimic joints.
    let link = app
        .world_mut()
        .spawn((ArticulationLink(root), hinge(), Collider::sphere(0.25)))
        .id();
    let leaf = app
        .world_mut()
        .spawn((ArticulationLink(link), hinge()))
        .id();
    app.world_mut().spawn(ArticulationMimicJoint::new(
        link,
        D6Axis::Twist,
        leaf,
        D6Axis::Twist,
        2.0,
    ));
    assert_eq!(counts(app), (1, 1, 1));
    app.world_mut().despawn(root);
    assert_eq!(counts(app), (0, 0, 0));
    let root = app.world_mut().spawn(Articulation::default()).id();
    app.world_mut()
        .spawn((ArticulationLink(root), Collider::sphere(0.25)));
    assert_eq!(counts(app), (1, 1, 0));
    assert_eq!(stats(app).physx_reports, 0);
}

/// Aggregates live while their component does, and outlive their members.
fn aggregate_churn(app: &mut App, physics: *mut sys::BpxPhysics, baseline: &sys::BpxObjectCounts) {
    let counts = |app: &mut App| {
        step(app, 1);
        let counts = object_counts(physics);
        (
            counts.aggregates - baseline.aggregates,
            counts.shapes - baseline.shapes,
        )
    };
    for i in 0..6 {
        let root = app.world_mut().spawn(PhysicsAggregate::default()).id();
        let bodies: Vec<Entity> = (0..10)
            .map(|_| {
                app.world_mut()
                    .spawn((RigidBody::Dynamic, Collider::sphere(0.25), ChildOf(root)))
                    .id()
            })
            .collect();
        assert_eq!(counts(app), (1, 10));
        // Alternately release the members first and the aggregate first.
        if i % 2 == 0 {
            for body in bodies {
                app.world_mut().despawn(body);
            }
            assert_eq!(counts(app), (1, 0));
            app.world_mut()
                .entity_mut(root)
                .remove::<PhysicsAggregate>();
            assert_eq!(counts(app), (0, 0));
            app.world_mut().despawn(root);
        } else {
            app.world_mut()
                .entity_mut(root)
                .remove::<PhysicsAggregate>();
            assert_eq!(counts(app), (0, 10));
            app.world_mut().despawn(root);
            assert_eq!(counts(app), (0, 0));
        }
    }
    let root = app.world_mut().spawn(PhysicsAggregate::default()).id();
    app.world_mut()
        .spawn((RigidBody::Dynamic, Collider::sphere(0.25), ChildOf(root)));
    assert_eq!(counts(app), (1, 1));
    assert_eq!(stats(app).physx_reports, 0);
}

fn joint_churn(app: &mut App, physics: *mut sys::BpxPhysics, baseline: &sys::BpxObjectCounts) {
    let constraints = |app: &mut App| {
        step(app, 1);
        object_counts(physics).constraints - baseline.constraints
    };
    let a = app.world_mut().spawn(RigidBody::Static).id();
    let b = app.world_mut().spawn(RigidBody::Dynamic).id();
    let c = app.world_mut().spawn(RigidBody::Kinematic).id();
    let first = app.world_mut().spawn(FixedJoint::new(a, b)).id();
    let second = app.world_mut().spawn(RevoluteJoint::new(b, c)).id();
    assert_eq!(constraints(app), 2);

    // Swapping an endpoint leaves one constraint for that joint and moves its
    // lifetime to the new actor.
    app.world_mut().get_mut::<FixedJoint>(first).unwrap().body2 = c;
    assert_eq!(constraints(app), 2);
    app.world_mut().despawn(b);
    assert_eq!(constraints(app), 1);
    app.world_mut().despawn(second);
    assert_eq!(constraints(app), 1);

    // Both a failed and a successful type swap replace the native actor.
    app.world_mut().entity_mut(c).insert(RigidBody::Static);
    assert_eq!(constraints(app), 0);
    app.world_mut().entity_mut(c).insert(RigidBody::Dynamic);
    assert_eq!(constraints(app), 1);

    app.world_mut().entity_mut(first).remove::<FixedJoint>();
    assert_eq!(constraints(app), 0);

    let joint = app.world_mut().spawn(FixedJoint::new(a, c)).id();
    assert_eq!(constraints(app), 1);
    app.world_mut().despawn(joint);
    assert_eq!(constraints(app), 0);

    // Drop the app with every kind still live to check the scene shutdown order.
    app.world_mut().spawn(FixedJoint::new(a, c));
    app.world_mut().spawn(RevoluteJoint::new(a, c));
    app.world_mut().spawn(PrismaticJoint::new(a, c));
    app.world_mut().spawn(SphericalJoint::new(a, c));
    app.world_mut().spawn(DistanceJoint::new(a, c));
    app.world_mut().spawn(D6Joint::new(a, c));
    assert_eq!(constraints(app), 6);
    assert_eq!(stats(app).physx_reports, 0);
}

/// Creates, changes and destroys bodies and colliders in every supported way, checking
/// that PhysX object counts track the ECS state exactly.
fn churn(app: &mut App, physics: *mut sys::BpxPhysics, baseline: &sys::BpxObjectCounts) {
    let shapes = |app: &mut App| {
        step(app, 1);
        object_counts(physics).shapes - baseline.shapes
    };

    app.world_mut().spawn(Collider::half_space(Dir3::Y));
    let mut bodies = Vec::new();
    for i in 0..100 {
        let kind = [RigidBody::Dynamic, RigidBody::Kinematic, RigidBody::Static][i % 3];
        let material = PhysicsMaterial::new((i % 4) as f32 * 0.25, 0.0);
        let body = app
            .world_mut()
            .spawn((kind, material, Transform::from_xyz(i as f32, 2.0, 0.0)))
            .with_children(|c| {
                let mut sphere = c.spawn(Collider::sphere(0.5));
                if i % 2 == 0 {
                    sphere.insert((Sensor, CollidingEntities::default()));
                }
                c.spawn((
                    Collider::cuboid(1.0, 1.0, 1.0),
                    Transform::from_xyz(0.0, 1.0, 0.0),
                    CollisionLayers::new(LayerMask(1 << (i % 3)), LayerMask::ALL),
                    ReportContacts,
                ));
            })
            .id();
        bodies.push(body);
    }
    assert_eq!(shapes(app), 201);
    // Four distinct materials; the ground's default material equals one of them, and
    // materials are shared by value.
    assert_eq!(object_counts(physics).materials - baseline.materials, 4);

    for (i, &body) in bodies.iter().enumerate() {
        match i % 4 {
            0 => {
                app.world_mut().despawn(body);
            }
            1 => {
                app.world_mut().entity_mut(body).remove::<RigidBody>();
            }
            2 => {
                app.world_mut().entity_mut(body).insert(RigidBody::Static);
            }
            _ => {
                app.world_mut()
                    .entity_mut(body)
                    .insert(PhysicsMaterial::default());
            }
        }
    }
    // Despawned bodies took their two child colliders with them.
    assert_eq!(shapes(app), 201 - 25 * 2);
    assert_eq!(stats(app).physx_reports, 0);

    // Bodies without `RigidBody` kept their children as static colliders; despawning
    // the rest releases everything but the ground.
    for body in bodies {
        if let Ok(e) = app.world_mut().get_entity_mut(body) {
            e.despawn();
        }
    }
    assert_eq!(shapes(app), 1);
    assert_eq!(object_counts(physics).materials - baseline.materials, 1);
}

fn mesh_app() -> App {
    test_app_with_plugins(
        PhysicsPlugin {
            worker_threads: 0,
            ..default()
        },
        bevy::asset::AssetPlugin::default(),
    )
}

/// Mesh counts: (convex, triangle, height field) above the baseline.
fn mesh_counts(physics: *mut sys::BpxPhysics, baseline: &sys::BpxObjectCounts) -> [u32; 3] {
    let c = object_counts(physics);
    [
        c.convex_meshes - baseline.convex_meshes,
        c.triangle_meshes - baseline.triangle_meshes,
        c.height_fields - baseline.height_fields,
    ]
}

/// Meshes live while their asset or a shape uses them.
fn mesh_churn(
    app: &mut App,
    physics: *mut sys::BpxPhysics,
    baseline: &sys::BpxObjectCounts,
    pre_cooked: bool,
) {
    let gpu = stats(app).gpu_active;
    let mut assets = app.world_mut().resource_mut::<Assets<ColliderMesh>>();
    let mut add = |source: ColliderMesh| {
        let mesh = if pre_cooked {
            source
                .cook(MeshCookingSettings { gpu, ..default() })
                .unwrap()
                .into()
        } else {
            source
        };
        assets.add(mesh)
    };
    let hull = add(ColliderMesh::convex_hull([
        Vec3::ZERO,
        Vec3::X,
        Vec3::Y,
        Vec3::Z,
    ]));
    let floor = add(ColliderMesh::triangles(
        [Vec3::ZERO, Vec3::X, Vec3::Z],
        [[0, 2, 1]],
    ));
    let field =
        add(ColliderMesh::height_field(2, 2, [0.0; 4], Vec2::ONE).with_material_indices([1]));

    let mut colliders = Vec::new();
    for i in 0..10 {
        let x = i as f32 * 3.0;
        colliders.push(
            app.world_mut()
                .spawn((
                    RigidBody::Dynamic,
                    Collider::Mesh(hull.clone()),
                    Transform::from_xyz(x, 2.0, 0.0),
                ))
                .id(),
        );
        colliders.push(
            app.world_mut()
                .spawn((
                    Collider::Mesh(floor.clone()),
                    Transform::from_xyz(x, 0.0, 0.0),
                ))
                .id(),
        );
    }
    let materials = object_counts(physics).materials;
    let ground = app
        .world_mut()
        .spawn((
            Collider::Mesh(field.clone()),
            ColliderMaterials(vec![
                PhysicsMaterial::new(0.1, 0.0),
                PhysicsMaterial::new(0.9, 0.0),
            ]),
        ))
        .id();
    colliders.push(ground);
    for _ in 0..500 {
        step(app, 1);
        if colliders.iter().all(|&c| has::<ColliderOf>(app, c)) {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    assert!(colliders.iter().all(|&c| has::<ColliderOf>(app, c)));
    assert_eq!(object_counts(physics).shapes - baseline.shapes, 21);
    // The default material of the other colliders, and the ground's two slots.
    assert_eq!(object_counts(physics).materials - materials, 3);
    assert_eq!(
        mesh_counts(physics, baseline),
        [1, 1, 1],
        "shared by every shape"
    );

    // Removing an asset keeps the mesh while shapes use it.
    app.world_mut()
        .resource_mut::<Assets<ColliderMesh>>()
        .remove(&floor);
    step(app, 1);
    assert_eq!(mesh_counts(physics, baseline), [1, 1, 1]);

    for c in colliders.drain(..) {
        if c != ground {
            app.world_mut().despawn(c);
        }
    }
    step(app, 1);
    assert_eq!(object_counts(physics).shapes - baseline.shapes, 1);
    assert_eq!(
        mesh_counts(physics, baseline),
        [1, 0, 1],
        "the hull asset still exists"
    );
    app.world_mut().despawn(ground);
    step(app, 1);
    assert_eq!(object_counts(physics).materials, materials);
    assert_eq!(stats(app).physx_reports, 0);
}
