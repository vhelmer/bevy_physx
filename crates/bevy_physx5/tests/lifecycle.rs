//! Creating and dropping apps must not leak PhysX objects.
//!
//! This file has a single test: PhysX object counts are process-wide, so parallel tests
//! in the same binary would disturb them.

mod common;

use core::ptr;

use bevy::prelude::*;
use bevy_physx5::prelude::*;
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

        churn(&mut first, physics, &baseline);
    }

    let after = object_counts(physics);
    assert_eq!(after.scenes, baseline.scenes);
    assert_eq!(after.shapes, baseline.shapes);
    assert_eq!(after.materials, baseline.materials);

    // SAFETY: releases the reference acquired above, exactly once.
    unsafe { sys::bpx_physics_release(physics) };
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
