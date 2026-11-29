//! Stored collider geometry survives application restarts and asset changes.

mod common;

use bevy::asset::AssetPlugin;
use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

fn persisted(source: &ColliderMesh, settings: MeshCookingSettings) -> CookedColliderMesh {
    let original = source.cook(settings).unwrap();
    let bytes = original.to_bytes();
    // SAFETY: These are the unchanged bytes just emitted by this build of the plugin.
    let decoded = unsafe { CookedColliderMesh::from_bytes(&bytes) }.unwrap();
    assert_eq!(decoded, original);
    assert_eq!(decoded.settings(), settings);
    assert_eq!(decoded.kind(), source.kind());
    decoded
}

#[test]
fn stored_meshes_attach_without_cooking_and_recover_after_incompatible_updates() {
    let settings = MeshCookingSettings {
        // Building GPU mesh data is supported even on a machine without CUDA.
        gpu: true,
        ..default()
    };
    let mut points = Vec::new();
    for x in [-0.5, 0.5] {
        for y in [-0.5, 0.5] {
            for z in [-0.5, 0.5] {
                points.push(Vec3::new(x, y, z));
            }
        }
    }
    let floor_source = ColliderMesh::triangles(
        [
            Vec3::new(-4.0, 0.0, -4.0),
            Vec3::new(4.0, 0.0, -4.0),
            Vec3::new(4.0, 0.0, 4.0),
            Vec3::new(-4.0, 0.0, 4.0),
        ],
        [[0, 2, 1], [0, 3, 2]],
    );
    let hull = persisted(&ColliderMesh::convex_hull(points), settings);
    let floor = persisted(&floor_source, settings);
    let wrong_scale = persisted(
        &floor_source,
        MeshCookingSettings {
            speed_scale: 42.0,
            ..settings
        },
    );
    let terrain = persisted(
        &ColliderMesh::height_field(
            3,
            2,
            [-0.75, -0.75, 0.5, 0.5, 1.75, 1.75],
            Vec2::new(8.0, 4.0),
        ),
        MeshCookingSettings::default(),
    );

    let mut app = test_app_with_plugins(
        PhysicsPlugin {
            worker_threads: 0,
            ..default()
        },
        AssetPlugin::default(),
    );
    let [hull, floor_handle, terrain] = {
        let mut assets = app.world_mut().resource_mut::<Assets<ColliderMesh>>();
        [hull, floor.clone(), terrain].map(|mesh| assets.add(mesh))
    };
    let cube = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::Mesh(hull),
            Transform::from_xyz(0.0, 2.0, 0.0),
        ))
        .id();
    let ground = app
        .world_mut()
        .spawn(Collider::Mesh(floor_handle.clone()))
        .id();
    let hill = app
        .world_mut()
        .spawn((Collider::Mesh(terrain), Transform::from_xyz(16.0, 0.0, 0.0)))
        .id();

    // Assets emit their events after the first fixed update. The next physics step
    // installs all three files synchronously without waiting for worker tasks.
    step(&mut app, 2);
    for collider in [cube, ground, hill] {
        assert!(has::<ColliderOf>(&app, collider), "{collider}");
        assert!(!has::<PhysicsError>(&app, collider), "{collider}");
    }
    step(&mut app, 128);
    assert_near(translation(&app, cube), Vec3::Y * 0.5, 0.02);
    let hit = app
        .world_mut()
        .run_system_once(|query: SpatialQuery| {
            query.cast_ray(
                Vec3::new(16.0, 5.0, 0.0),
                Dir3::NEG_Y,
                10.0,
                &QueryFilter::default(),
            )
        })
        .unwrap()
        .unwrap();
    assert_eq!(hit.collider, hill);
    assert!((hit.distance - 4.5).abs() < 0.002);

    let replace_floor = |app: &mut App, mesh: CookedColliderMesh| {
        *app.world_mut()
            .resource_mut::<Assets<ColliderMesh>>()
            .get_mut(&floor_handle)
            .unwrap() = mesh.into();
        step(app, 2);
    };
    replace_floor(&mut app, wrong_scale);
    assert!(
        get::<PhysicsError>(&app, ground)
            .message
            .contains("tolerances")
    );
    assert!(!has::<ColliderOf>(&app, ground));
    replace_floor(&mut app, floor);
    assert!(has::<ColliderOf>(&app, ground));
    assert!(!has::<PhysicsError>(&app, ground));
    assert_eq!(stats(&app).physx_reports, 0);
}
