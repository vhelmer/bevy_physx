//! Ray casts: picking under the cursor and a batched "lidar" sweep.

use std::f32::consts::TAU;

use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, Paint, palette};

const HOVERED: Color = Color::srgb(1.0, 0.9, 0.2);
const LIDAR_RAYS: usize = 90;

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin::default(),
            ExamplePlugin {
                description: "The body under the cursor is highlighted, with the hit point \
                              and normal; I pushes it. The lidar in the middle casts a batch \
                              of rays every frame and ignores the ground.",
                camera: OrbitCamera::looking_at(Vec3::new(0.0, 1.0, 0.0), 16.0),
            },
        ))
        .add_systems(Startup, setup)
        .add_systems(Update, (pick, lidar))
        .run();
}

#[derive(Component)]
struct Ground;

#[derive(Component)]
struct Lidar;

fn setup(mut commands: Commands) {
    commands.spawn((
        Collider::cuboid(30.0, 0.5, 30.0),
        Transform::from_xyz(0.0, -0.25, 0.0),
        Paint(GROUND),
        Ground,
    ));
    commands.spawn((
        Lidar,
        Collider::cuboid(0.4, 0.6, 0.4),
        Transform::from_xyz(0.0, 0.3, 0.0),
        Paint(Color::srgb(0.2, 0.2, 0.25)),
    ));

    for i in 0..12 {
        let angle = i as f32 / 12.0 * TAU;
        let radius = 3.0 + (i % 3) as f32 * 2.0;
        let position = Vec3::new(radius * angle.cos(), 0.5, radius * angle.sin());
        let collider = match i % 3 {
            0 => Collider::cuboid(1.0, 1.0, 1.0),
            1 => Collider::sphere(0.5),
            _ => Collider::capsule(0.35, 0.6),
        };
        commands.spawn((
            RigidBody::Dynamic,
            collider,
            Transform::from_translation(position + Vec3::Y * i as f32 * 0.2),
            Paint(palette(i)),
        ));
    }
}

/// Highlights the body under the cursor and draws the hit.
#[allow(clippy::too_many_arguments)]
fn pick(
    query: SpatialQuery,
    windows: Query<&Window, With<PrimaryWindow>>,
    cameras: Query<(&Camera, &GlobalTransform)>,
    ground: Query<Entity, With<Ground>>,
    keys: Res<ButtonInput<KeyCode>>,
    mut commands: Commands,
    mut materials: ResMut<Assets<StandardMaterial>>,
    handles: Query<&MeshMaterial3d<StandardMaterial>>,
    mut gizmos: Gizmos,
    mut hovered: Local<Option<(Entity, Color)>>,
) {
    let mut set_color = |entity: Entity, color: Color| -> Option<Color> {
        let mut material = materials.get_mut(&handles.get(entity).ok()?.0)?;
        Some(std::mem::replace(&mut material.base_color, color))
    };

    let ray = windows
        .single()
        .ok()
        .and_then(Window::cursor_position)
        .zip(cameras.single().ok())
        .and_then(|(cursor, (camera, transform))| camera.viewport_to_world(transform, cursor).ok());
    let filter = QueryFilter::default().excluding(ground.iter());
    let hit = ray.and_then(|ray| {
        query
            .cast_ray(ray.origin, ray.direction, 100.0, &filter)
            .map(|hit| (ray, hit))
    });

    let target = hit.map(|(_, hit)| hit.body);
    if hovered.map(|(entity, _)| entity) != target {
        if let Some((entity, color)) = hovered.take() {
            set_color(entity, color);
        }
        if let Some(entity) = target {
            *hovered = set_color(entity, HOVERED).map(|old| (entity, old));
        }
    }

    if let Some((ray, hit)) = hit {
        gizmos.sphere(hit.point, 0.06, Color::WHITE);
        gizmos.arrow(hit.point, hit.point + hit.normal, Color::WHITE);
        if keys.just_pressed(KeyCode::KeyI) {
            commands
                .entity(hit.body)
                .apply_impulse(*ray.direction * 5.0);
        }
    }
}

/// Casts a rotating fan of rays from the lidar in one batch.
fn lidar(
    query: SpatialQuery,
    time: Res<Time>,
    lidar: Query<(Entity, &Transform), With<Lidar>>,
    ground: Query<Entity, With<Ground>>,
    mut gizmos: Gizmos,
    mut rays: Local<Vec<RayCast>>,
    mut hits: Local<Vec<Option<RayHit>>>,
) {
    let Ok((lidar, transform)) = lidar.single() else {
        return;
    };
    let origin = transform.translation + Vec3::Y * 0.4;
    let spin = time.elapsed_secs() * 0.5;
    rays.clear();
    rays.extend((0..LIDAR_RAYS).map(|i| {
        let angle = spin + i as f32 / LIDAR_RAYS as f32 * TAU * 0.5;
        RayCast {
            origin,
            direction: Dir3::new(Vec3::new(angle.cos(), -0.03, angle.sin()))
                .expect("a nonzero direction"),
            max_distance: 12.0,
        }
    }));
    let filter = QueryFilter::default().excluding(ground.iter().chain([lidar]));
    query.cast_rays(&rays, &filter, &mut hits);

    let color = Color::srgb(1.0, 0.25, 0.2);
    for (ray, hit) in rays.iter().zip(hits.iter()) {
        match hit {
            Some(hit) => {
                gizmos.line(ray.origin, hit.point, color.with_alpha(0.5));
                gizmos.sphere(hit.point, 0.04, color);
            }
            None => {
                let end = ray.origin + *ray.direction * ray.max_distance;
                gizmos.line(ray.origin, end, color.with_alpha(0.08));
            }
        }
    }
}
