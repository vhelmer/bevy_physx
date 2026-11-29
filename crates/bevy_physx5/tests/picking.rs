//! The `bevy_picking` backend.
#![cfg(feature = "picking")]

mod common;

use bevy::camera::Camera;
use bevy::picking::Pickable;
use bevy::picking::backend::PointerHits;
use bevy::picking::backend::ray::{RayId, RayMap};
use bevy::picking::pointer::PointerId;
use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

/// An app with the backend, a camera, and walls at x = 5 and x = 10 on the mouse's
/// ray along +X. `RayMap` is filled by hand: without a window, cameras make no rays.
fn app() -> (App, Entity, [Entity; 2]) {
    // What `PickingPlugin` would provide.
    fn picking_input(app: &mut App) {
        app.init_resource::<RayMap>().add_message::<PointerHits>();
    }
    let mut app = test_app_with_plugins(
        PhysicsPlugin {
            worker_threads: 0,
            ..default()
        },
        (picking_input, PhysicsPickingPlugin),
    );
    record::<PointerHits>(&mut app);
    let camera = app.world_mut().spawn(Camera::default()).id();
    let wall = |app: &mut App, x: f32| {
        app.world_mut()
            .spawn((
                Collider::cuboid(1.0, 4.0, 4.0),
                Transform::from_xyz(x, 0.0, 0.0),
            ))
            .id()
    };
    let walls = [wall(&mut app, 5.0), wall(&mut app, 10.0)];
    step(&mut app, 1);
    app.world_mut().resource_mut::<RayMap>().map.insert(
        RayId::new(camera, PointerId::Mouse),
        Ray3d::new(Vec3::ZERO, Dir3::X),
    );
    (app, camera, walls)
}

fn picks(app: &mut App) -> Vec<(Entity, f32)> {
    app.update();
    take::<PointerHits>(app)
        .into_iter()
        .flat_map(|hits| hits.picks)
        .map(|(entity, hit)| (entity, hit.depth))
        .collect()
}

#[test]
fn the_nearest_collider_is_picked() {
    let (mut app, camera, [near, _]) = app();
    app.update();
    let hits = take::<PointerHits>(&mut app);
    assert_eq!(hits.len(), 1);
    assert_eq!(hits[0].pointer, PointerId::Mouse);
    let (entity, hit) = &hits[0].picks[0];
    assert_eq!((*entity, hit.camera, hit.depth), (near, camera, 4.5));
    assert_eq!(hit.position, Some(Vec3::new(4.5, 0.0, 0.0)));
}

#[test]
fn pickable_lets_hits_through_or_hides_colliders() {
    let (mut app, _, [near, far]) = app();
    app.world_mut().entity_mut(near).insert(Pickable {
        should_block_lower: false,
        is_hoverable: true,
    });
    assert_eq!(picks(&mut app), [(near, 4.5), (far, 9.5)]);
    app.world_mut().entity_mut(near).insert(Pickable::IGNORE);
    assert_eq!(picks(&mut app), [(far, 9.5)]);
}

#[test]
fn markers_can_be_required() {
    let (mut app, camera, [near, _]) = app();
    app.world_mut()
        .resource_mut::<PhysicsPickingSettings>()
        .require_markers = true;
    assert_eq!(picks(&mut app), []);
    app.world_mut()
        .entity_mut(camera)
        .insert(PhysicsPickingCamera);
    assert_eq!(picks(&mut app), [], "the colliders lack `Pickable`");
    app.world_mut().entity_mut(near).insert(Pickable::default());
    assert_eq!(picks(&mut app), [(near, 4.5)]);
}
