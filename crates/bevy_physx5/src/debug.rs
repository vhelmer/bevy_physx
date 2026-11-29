//! Debug rendering of what PhysX simulates, drawn with gizmos.

use bevy::prelude::*;

use crate::backend::DebugLine;
use crate::{PhysicsBackend, PhysicsSchedule, PhysicsSystems};

/// Draws PhysX's own view of the scene: collision shapes, bounds, axes, velocities and
/// contacts. Add it after [`PhysicsPlugin`](crate::PhysicsPlugin). It needs Bevy's
/// `GizmoPlugin`, which `DefaultPlugins` include.
///
/// What is drawn is set by the [`PhysicsGizmos`] gizmo group in
/// [`GizmoConfigStore`]. Disabling the group turns PhysX's visualization off, which
/// then costs nothing.
#[derive(Debug, Default)]
pub struct PhysicsDebugPlugin;

impl Plugin for PhysicsDebugPlugin {
    fn build(&self, app: &mut App) {
        app.init_gizmo_group::<PhysicsGizmos>()
            .register_type::<PhysicsDebugLines>()
            .init_resource::<PhysicsDebugLines>()
            .add_systems(
                PhysicsSchedule,
                (
                    configure_visualization.in_set(PhysicsSystems::WriteBackend),
                    collect_debug_lines.in_set(PhysicsSystems::ReadBackend),
                ),
            )
            .add_systems(PostUpdate, draw_debug_lines);
    }
}

/// The gizmo group of [`PhysicsDebugPlugin`], with what to draw.
#[derive(Reflect, GizmoConfigGroup, Debug, Clone, Copy, PartialEq)]
#[reflect(Default, Debug, PartialEq)]
pub struct PhysicsGizmos {
    /// Collision shapes.
    pub shapes: bool,
    /// Bounding boxes of the collision shapes.
    pub aabbs: bool,
    /// Coordinate axes of every actor.
    pub body_axes: bool,
    /// Principal axes of inertia at the center of mass.
    pub mass_axes: bool,
    /// Linear velocity vectors.
    pub linear_velocity: bool,
    /// Angular velocity vectors.
    pub angular_velocity: bool,
    /// Locations of generated contacts.
    pub contact_points: bool,
    /// Normals at generated contacts.
    pub contact_normals: bool,
    /// Length of axes, normals and velocity vectors (finite, `> 0`).
    pub scale: f32,
}

impl Default for PhysicsGizmos {
    fn default() -> Self {
        Self {
            shapes: true,
            aabbs: false,
            body_axes: false,
            mass_axes: false,
            linear_velocity: false,
            angular_velocity: false,
            contact_points: false,
            contact_normals: false,
            scale: 1.0,
        }
    }
}

impl PhysicsGizmos {
    /// Everything PhysX can draw.
    pub fn all() -> Self {
        Self {
            shapes: true,
            aabbs: true,
            body_axes: true,
            mass_axes: true,
            linear_velocity: true,
            angular_velocity: true,
            contact_points: true,
            contact_normals: true,
            scale: 1.0,
        }
    }

    fn flags(&self) -> u32 {
        use bevy_physx5_sys as sys;
        [
            (self.shapes, sys::BPX_DEBUG_COLLISION_SHAPES),
            (self.aabbs, sys::BPX_DEBUG_COLLISION_AABBS),
            (self.body_axes, sys::BPX_DEBUG_ACTOR_AXES),
            (self.mass_axes, sys::BPX_DEBUG_MASS_AXES),
            (self.linear_velocity, sys::BPX_DEBUG_LINEAR_VELOCITY),
            (self.angular_velocity, sys::BPX_DEBUG_ANGULAR_VELOCITY),
            (self.contact_points, sys::BPX_DEBUG_CONTACT_POINTS),
            (self.contact_normals, sys::BPX_DEBUG_CONTACT_NORMALS),
        ]
        .into_iter()
        .filter(|(on, _)| *on)
        .fold(0, |flags, (_, flag)| flags | flag)
    }
}

/// A line of the debug visualization, in world space.
#[derive(Reflect, Debug, Clone, Copy, PartialEq)]
#[reflect(Debug, PartialEq)]
pub struct PhysicsDebugLine {
    /// World-space position of the first endpoint.
    pub start: Vec3,
    /// World-space position of the second endpoint.
    pub end: Vec3,
    /// Color at [`Self::start`].
    pub start_color: Color,
    /// Color at [`Self::end`].
    pub end_color: Color,
}

/// The debug lines of the last physics step, which [`PhysicsDebugPlugin`] draws every
/// frame. Empty while the [`PhysicsGizmos`] group is disabled.
#[derive(Resource, Reflect, Debug, Default)]
#[reflect(Resource, Default, Debug)]
pub struct PhysicsDebugLines {
    lines: Vec<PhysicsDebugLine>,
    #[reflect(ignore)]
    raw: Vec<DebugLine>,
}

impl PhysicsDebugLines {
    /// The collected segments in draw order.
    pub fn lines(&self) -> &[PhysicsDebugLine] {
        &self.lines
    }
}

/// The `(scale, flags)` last pushed to PhysX.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
struct Applied(f32, u32);

fn configure_visualization(
    store: Res<GizmoConfigStore>,
    mut backend: ResMut<PhysicsBackend>,
    mut applied: Local<Applied>,
) {
    let (config, group) = store.config::<PhysicsGizmos>();
    let wanted = match group.flags() {
        flags if config.enabled && flags != 0 => Applied(group.scale, flags),
        _ => Applied(0.0, 0),
    };
    if wanted == *applied {
        return;
    }
    if !(wanted.0.is_finite() && wanted.0 > 0.0) && wanted.1 != 0 {
        warn_once!(
            "PhysicsGizmos::scale must be positive and finite, got {}",
            wanted.0
        );
        return;
    }
    match backend.scene.set_debug_visualization(wanted.0, wanted.1) {
        Ok(()) => *applied = wanted,
        Err(e) => warn_once!("cannot configure debug visualization: {e}"),
    }
}

fn collect_debug_lines(mut backend: ResMut<PhysicsBackend>, mut debug: ResMut<PhysicsDebugLines>) {
    let debug = &mut *debug;
    debug.raw.clear();
    backend.scene.debug_lines(&mut debug.raw);
    if debug.raw.is_empty() && debug.lines.is_empty() {
        return;
    }
    debug.lines.clear();
    debug
        .lines
        .extend(debug.raw.iter().map(|l| PhysicsDebugLine {
            start: l.start,
            end: l.end,
            start_color: argb(l.start_color),
            end_color: argb(l.end_color),
        }));
}

fn argb(color: u32) -> Color {
    let [a, r, g, b] = color.to_be_bytes();
    Color::srgba_u8(r, g, b, a)
}

fn draw_debug_lines(debug: Res<PhysicsDebugLines>, mut gizmos: Gizmos<PhysicsGizmos>) {
    for line in &debug.lines {
        if line.start_color == line.end_color {
            gizmos.line(line.start, line.end, line.start_color);
        } else {
            gizmos.line_gradient(line.start, line.end, line.start_color, line.end_color);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn argb_colors_are_decoded() {
        assert_eq!(argb(0xFFFF0000), Color::srgba_u8(255, 0, 0, 255));
        assert_eq!(argb(0x8000FF00), Color::srgba_u8(0, 255, 0, 128));
    }

    #[test]
    fn disabled_groups_have_no_flags() {
        let none = PhysicsGizmos {
            shapes: false,
            ..default()
        };
        assert_eq!(none.flags(), 0);
        assert_eq!(PhysicsGizmos::all().flags(), 0xFF);
    }
}
