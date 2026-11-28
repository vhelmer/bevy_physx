//! Collision events and sensors.

use bevy::light::NotShadowCaster;
use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, Paint};

const FALLING: Color = Color::srgb(0.85, 0.85, 0.85);
const SENSED: Color = Color::srgb(0.30, 0.60, 0.90);
const LANDED: Color = Color::srgb(0.90, 0.45, 0.25);
const ZONE: Color = Color::srgba(0.30, 0.60, 0.90, 0.25);

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin::default(),
            ExamplePlugin {
                description: "Balls turn blue when they enter the sensor (SensorEntered) and \
                              orange when they hit the ground (CollisionStarted). The ground's \
                              CollidingEntities counts the balls on it.",
                camera: OrbitCamera::looking_at(Vec3::new(0.0, 3.0, 0.0), 18.0),
            },
        ))
        .add_systems(Startup, setup)
        .add_systems(Update, (spawn_balls, show_count))
        .run();
}

#[derive(Component)]
struct Ball {
    spawned_at: f32,
}

#[derive(Component)]
struct Counter;

fn setup(mut commands: Commands) {
    commands
        .spawn((
            Collider::cuboid(16.0, 0.5, 16.0),
            Transform::from_xyz(0.0, -0.25, 0.0),
            CollidingEntities::default(),
            Paint(GROUND),
        ))
        .observe(
            |event: On<CollisionStarted>, balls: Query<(), With<Ball>>, commands: Commands| {
                if balls.contains(event.collider2) {
                    recolor(commands, event.collider2, LANDED);
                }
            },
        );

    commands
        .spawn((
            Collider::cuboid(6.0, 1.5, 6.0),
            Transform::from_xyz(0.0, 4.0, 0.0),
            Sensor,
            Paint(ZONE),
            NotShadowCaster,
        ))
        .observe(|event: On<SensorEntered>, commands: Commands| {
            recolor(commands, event.collider2, SENSED);
        });

    commands.spawn((
        Counter,
        Text::default(),
        Node {
            position_type: PositionType::Absolute,
            bottom: Val::Px(10.0),
            left: Val::Px(10.0),
            ..default()
        },
    ));
}

/// Gives the entity's own material a new color; see [`Paint`].
fn recolor(mut commands: Commands, entity: Entity, color: Color) {
    commands.queue(move |world: &mut World| {
        let Some(handle) = world
            .get::<MeshMaterial3d<StandardMaterial>>(entity)
            .map(|m| m.0.clone())
        else {
            return;
        };
        if let Some(mut material) = world
            .resource_mut::<Assets<StandardMaterial>>()
            .get_mut(&handle)
        {
            material.base_color = color;
        }
    });
}

/// Drops a ball every 0.25 s over the sensor and removes balls after 6 s.
fn spawn_balls(
    mut commands: Commands,
    time: Res<Time>,
    balls: Query<(Entity, &Ball)>,
    mut next: Local<(f32, u32)>,
) {
    let now = time.elapsed_secs();
    for (entity, ball) in &balls {
        if now - ball.spawned_at > 6.0 {
            commands.entity(entity).despawn();
        }
    }
    let (due, count) = &mut *next;
    if now < *due {
        return;
    }
    *due = now + 0.25;
    *count += 1;
    // A deterministic scatter over the sensor's footprint.
    let angle = *count as f32 * 2.4;
    let radius = 2.5 * ((*count % 7) as f32 / 7.0).sqrt();
    commands.spawn((
        Ball { spawned_at: now },
        RigidBody::Dynamic,
        Collider::sphere(0.3),
        Transform::from_xyz(radius * angle.cos(), 9.0, radius * angle.sin()),
        Paint(FALLING),
    ));
}

fn show_count(
    ground: Query<&CollidingEntities, Without<Sensor>>,
    mut text: Query<&mut Text, With<Counter>>,
) {
    let (Ok(colliding), Ok(mut text)) = (ground.single(), text.single_mut()) else {
        return;
    };
    text.0 = format!("Balls on the ground: {}", colliding.len());
}
