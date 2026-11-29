//! Ray casts: picking with `bevy_picking` and a batched "lidar" sweep.

use std::f32::consts::TAU;

use bevy::picking::events::{PointerClick, PointerOut, PointerOver};
use bevy::picking::hover::HoverMap;
use bevy::picking::pointer::PointerId;
use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, Paint, palette};

const HOVERED: Color = Color::srgb(1.0, 0.9, 0.2);
const LIDAR_RAYS: usize = 90;

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin::default(),
            PhysicsPickingPlugin,
            ExamplePlugin {
                description: "The body under the cursor is highlighted, with the hit point \
                              and normal; a click pushes it. The lidar in the middle casts a \
                              batch of rays every frame and ignores the ground.",
                camera: OrbitCamera::looking_at(Vec3::new(0.0, 1.0, 0.0), 16.0),
            },
        ))
        .add_systems(Startup, setup)
        .add_systems(Update, (draw_hover, lidar))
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
        // Neither hovered nor blocking: the pointer sees through it.
        Pickable::IGNORE,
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
        commands
            .spawn((
                RigidBody::Dynamic,
                collider,
                Transform::from_translation(position + Vec3::Y * i as f32 * 0.2),
                Paint(palette(i)),
            ))
            .observe(highlight)
            .observe(unhighlight)
            .observe(push);
    }
}

/// Highlights a body while the pointer is over it, with `PhysicsPickingPlugin`.
fn highlight(
    over: On<PointerOver>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    handles: Query<&MeshMaterial3d<StandardMaterial>>,
    mut commands: Commands,
) {
    let entity = over.entity;
    if let Ok(handle) = handles.get(entity)
        && let Some(mut material) = materials.get_mut(&handle.0)
    {
        let old = std::mem::replace(&mut material.base_color, HOVERED);
        commands.entity(entity).insert(Highlighted(old));
    }
}

/// The color a highlighted body had.
#[derive(Component)]
struct Highlighted(Color);

fn unhighlight(
    out: On<PointerOut>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    bodies: Query<(&MeshMaterial3d<StandardMaterial>, &Highlighted)>,
    mut commands: Commands,
) {
    if let Ok((handle, old)) = bodies.get(out.entity) {
        if let Some(mut material) = materials.get_mut(&handle.0) {
            material.base_color = old.0;
        }
        commands.entity(out.entity).remove::<Highlighted>();
    }
}

/// Pushes a clicked body away from the camera.
fn push(click: On<PointerClick>, mut commands: Commands) {
    if let Some(normal) = click.hit.normal {
        commands.entity(click.entity).apply_impulse(-normal * 5.0);
    }
}

/// Draws where the mouse pointer hits the hovered body.
fn draw_hover(hover: Res<HoverMap>, mut gizmos: Gizmos) {
    let Some(hits) = hover.get(&PointerId::Mouse) else {
        return;
    };
    for hit in hits.values() {
        if let (Some(point), Some(normal)) = (hit.position, hit.normal) {
            gizmos.sphere(point, 0.06, Color::WHITE);
            gizmos.arrow(point, point + normal, Color::WHITE);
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
