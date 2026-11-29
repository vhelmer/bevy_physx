//! Drive a four-wheel Vehicle2 vehicle with raycast suspension.

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_examples::{ExamplePlugin, GROUND, OrbitCamera, Paint, palette};

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugin::default(),
            ExamplePlugin {
                description: "W/S drive forward or reverse. A/D steer. B brakes.",
                camera: OrbitCamera::looking_at(Vec3::Y, 12.0),
            },
        ))
        .add_systems(Startup, setup)
        .add_systems(FixedUpdate, read_input)
        .add_systems(Update, show_wheels)
        .run();
}

#[derive(Component)]
struct WheelVisual(usize);

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    commands.spawn((
        Collider::cuboid(100.0, 1.0, 100.0),
        Transform::from_xyz(0.0, -0.5, 0.0),
        Paint(GROUND),
    ));
    commands.spawn((
        Collider::cuboid(4.0, 0.3, 4.0),
        Transform::from_xyz(0.0, 0.16, 9.0).with_rotation(Quat::from_rotation_x(-0.14)),
        Paint(palette(2)),
    ));
    for x in [-3.5, 3.5] {
        for z in [1.0, 7.0, 14.0] {
            commands.spawn((
                Collider::cuboid(0.35, 0.45, 0.35),
                Transform::from_xyz(x, 0.225, z),
                Paint(palette(3)),
            ));
        }
    }

    let settings = Vehicle::default();
    let chassis = commands
        .spawn((
            settings,
            Collider::cuboid(1.4, 0.4, 2.6),
            Mass(1_000.0),
            Transform::from_xyz(0.0, 1.2, -2.0),
            Paint(palette(1)),
        ))
        .id();
    let tire = materials.add(StandardMaterial::from_color(Color::srgb(0.08, 0.08, 0.09)));
    for (index, wheel) in settings.wheels.into_iter().enumerate() {
        commands.spawn((
            ChildOf(chassis),
            WheelVisual(index),
            Mesh3d(meshes.add(Cylinder::new(wheel.radius, wheel.width))),
            MeshMaterial3d(tire.clone()),
        ));
    }
}

fn read_input(input: Res<ButtonInput<KeyCode>>, mut controls: Single<&mut VehicleControls>) {
    let axis = |positive, negative| {
        i32::from(input.pressed(positive)) as f32 - i32::from(input.pressed(negative)) as f32
    };
    let brakes = if input.pressed(KeyCode::KeyB) {
        1.0
    } else {
        0.0
    };
    controls.set_if_neq(VehicleControls {
        throttle: axis(KeyCode::KeyW, KeyCode::KeyS),
        steering: axis(KeyCode::KeyD, KeyCode::KeyA),
        brakes,
    });
}

fn show_wheels(
    car: Single<(&GlobalTransform, &VehicleState)>,
    mut wheels: Query<(&WheelVisual, &mut Transform)>,
    mut camera: Single<&mut OrbitCamera>,
) {
    let (chassis, state) = *car;
    let axle = Quat::from_rotation_z(-std::f32::consts::FRAC_PI_2);
    for (index, mut transform) in &mut wheels {
        let pose = state.wheels[index.0].local_pose;
        transform.set_if_neq(
            Transform::from_translation(pose.translation.into())
                .with_rotation(pose.rotation * axle),
        );
    }
    camera.focus = chassis.translation();
}
