//! Shared setup for the bevy_physx5 examples: camera, lights, controls and meshes
//! generated from colliders.

use std::f32::consts::FRAC_PI_2;
use std::time::Duration;

use bevy::diagnostic::{FrameTimeDiagnosticsPlugin, LogDiagnosticsPlugin};
use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll};
use bevy::prelude::*;
use bevy_physx5::prelude::*;

/// Camera, lights, help text and controls for an example scene.
///
/// Drag with a mouse button to orbit, scroll to zoom, `Space` pauses, `F1` toggles
/// the PhysX debug render and `Esc` quits.
#[derive(Debug)]
pub struct ExamplePlugin {
    /// Text shown under the controls.
    pub description: &'static str,
    pub camera: OrbitCamera,
}

impl Plugin for ExamplePlugin {
    fn build(&self, app: &mut App) {
        let description = self.description;
        let camera = self.camera;
        app.add_plugins((
            PhysicsDebugPlugin,
            PhysicsDiagnosticsPlugin,
            FrameTimeDiagnosticsPlugin::default(),
            LogDiagnosticsPlugin {
                wait_duration: Duration::from_secs(5),
                ..default()
            },
        ))
        .insert_resource(GlobalAmbientLight {
            brightness: 300.0,
            ..default()
        })
        .add_systems(
            Startup,
            move |mut commands: Commands, mut store: ResMut<GizmoConfigStore>| {
                store.config_mut::<PhysicsGizmos>().0.enabled =
                    std::env::var_os("EXAMPLE_DEBUG_RENDER").is_some();
                setup(&mut commands, camera, description);
            },
        )
        .add_systems(Update, (orbit_camera, controls))
        .add_observer(paint)
        .add_observer(interpolate_dynamic_bodies);
        if let Ok(path) = std::env::var("EXAMPLE_SCREENSHOT") {
            app.add_systems(Update, screenshot_and_exit(path));
        }
    }
}

/// An orbit camera looking at `focus`.
#[derive(Component, Debug, Clone, Copy)]
pub struct OrbitCamera {
    pub focus: Vec3,
    pub distance: f32,
    /// Rotation about the vertical axis, in radians.
    pub yaw: f32,
    /// Elevation above the horizon, in radians.
    pub pitch: f32,
}

impl OrbitCamera {
    pub fn looking_at(focus: Vec3, distance: f32) -> Self {
        Self {
            focus,
            distance,
            yaw: -0.5,
            pitch: 0.4,
        }
    }

    fn transform(&self) -> Transform {
        let rotation = Quat::from_euler(EulerRot::YXZ, self.yaw, -self.pitch, 0.0);
        Transform::from_translation(self.focus + rotation * Vec3::Z * self.distance)
            .looking_at(self.focus, Vec3::Y)
    }
}

/// Gives an entity with a [`Collider`] a mesh of the same shape in this color, with its
/// own material. Colors with alpha below 1 are blended.
#[derive(Component, Debug, Clone, Copy)]
pub struct Paint(pub Color);

fn setup(commands: &mut Commands, camera: OrbitCamera, description: &str) {
    commands.spawn((Camera3d::default(), camera.transform(), camera));
    commands.spawn((
        DirectionalLight {
            illuminance: 8000.0,
            shadow_maps_enabled: true,
            ..default()
        },
        Transform::from_xyz(8.0, 20.0, 6.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));
    commands.spawn((
        Text::new(format!(
            "Drag: orbit   Scroll: zoom   Space: pause   F1: debug render   Esc: quit\n{description}"
        )),
        TextFont {
            font_size: bevy::text::FontSize::Px(15.0),
            ..default()
        },
        Node {
            position_type: PositionType::Absolute,
            top: Val::Px(10.0),
            left: Val::Px(10.0),
            ..default()
        },
    ));
}

fn orbit_camera(
    buttons: Res<ButtonInput<MouseButton>>,
    motion: Res<AccumulatedMouseMotion>,
    scroll: Res<AccumulatedMouseScroll>,
    mut cameras: Query<(&mut OrbitCamera, &mut Transform)>,
) {
    let dragging = buttons.any_pressed([MouseButton::Left, MouseButton::Right]);
    for (mut camera, mut transform) in &mut cameras {
        if dragging {
            camera.yaw -= motion.delta.x * 0.005;
            camera.pitch = (camera.pitch + motion.delta.y * 0.005).clamp(-0.1, FRAC_PI_2 - 0.05);
        }
        camera.distance = (camera.distance * (1.0 - scroll.delta.y * 0.1)).clamp(2.0, 200.0);
        *transform = camera.transform();
    }
}

fn controls(
    keys: Res<ButtonInput<KeyCode>>,
    mut time: ResMut<Time<Virtual>>,
    mut store: ResMut<GizmoConfigStore>,
    mut exit: MessageWriter<AppExit>,
) {
    if keys.just_pressed(KeyCode::Space) {
        if time.is_paused() {
            time.unpause();
        } else {
            time.pause();
        }
    }
    if keys.just_pressed(KeyCode::F1) {
        let config = store.config_mut::<PhysicsGizmos>().0;
        config.enabled = !config.enabled;
    }
    if keys.just_pressed(KeyCode::Escape) {
        exit.write(AppExit::Success);
    }
}

/// Smooths the rendered motion of every dynamic body between physics steps.
fn interpolate_dynamic_bodies(
    add: On<Add<RigidBody>>,
    bodies: Query<&RigidBody>,
    mut commands: Commands,
) {
    if bodies.get(add.entity) == Ok(&RigidBody::Dynamic) {
        commands.entity(add.entity).insert(TransformInterpolation);
    }
}

fn paint(
    add: On<Add<Paint>>,
    painted: Query<(&Paint, &Collider)>,
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let Ok((paint, collider)) = painted.get(add.entity) else {
        return;
    };
    let mesh = match *collider {
        Collider::Sphere(s) => s.mesh().ico(4).unwrap_or_else(|_| s.mesh().build()),
        Collider::Cuboid(c) => c.mesh().build(),
        Collider::Capsule(c) => c.mesh().build(),
        Collider::Cylinder(c) => c.mesh().build(),
        Collider::Cone(c) => c.mesh().build(),
        Collider::HalfSpace(h) => Plane3d::new(*h.normal, Vec2::splat(50.0)).mesh().build(),
        _ => return,
    };
    commands.entity(add.entity).insert((
        Mesh3d(meshes.add(mesh)),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: paint.0,
            perceptual_roughness: 0.8,
            alpha_mode: if paint.0.alpha() < 1.0 {
                AlphaMode::Blend
            } else {
                AlphaMode::Opaque
            },
            ..default()
        })),
    ));
}

/// With `EXAMPLE_SCREENSHOT=<path>` set, saves a screenshot after a few seconds of
/// simulation and quits. Used to check the examples without a person watching.
fn screenshot_and_exit(
    path: String,
) -> impl FnMut(Commands, Res<Time<Virtual>>, MessageWriter<AppExit>, Local<Option<f32>>) {
    move |mut commands, time, mut exit, mut taken_at| {
        let seconds: f32 = std::env::var("EXAMPLE_SCREENSHOT_AFTER")
            .ok()
            .and_then(|s| s.parse().ok())
            .unwrap_or(3.0);
        let now = time.elapsed_secs();
        match *taken_at {
            None if now >= seconds => {
                commands
                    .spawn(bevy::render::view::screenshot::Screenshot::primary_window())
                    .observe(bevy::render::view::screenshot::save_to_disk(path.clone()));
                *taken_at = Some(now);
            }
            Some(at) if now >= at + 1.0 => {
                exit.write(AppExit::Success);
            }
            _ => {}
        }
    }
}

/// A color from a palette, for telling bodies apart.
pub fn palette(i: usize) -> Color {
    const COLORS: [Color; 6] = [
        Color::srgb(0.90, 0.40, 0.30),
        Color::srgb(0.30, 0.60, 0.90),
        Color::srgb(0.95, 0.75, 0.30),
        Color::srgb(0.40, 0.80, 0.50),
        Color::srgb(0.70, 0.45, 0.85),
        Color::srgb(0.85, 0.85, 0.85),
    ];
    COLORS[i % COLORS.len()]
}

/// The color of static geometry.
pub const GROUND: Color = Color::srgb(0.35, 0.37, 0.40);
