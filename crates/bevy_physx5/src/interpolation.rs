//! Transform interpolation between fixed physics steps.

use bevy::prelude::*;

use crate::PhysicsStats;

/// Smooths the rendered motion of a body by interpolating its [`Transform`] between
/// the last two physics steps.
///
/// Physics runs at a fixed rate, which rarely matches the frame rate, so a body's
/// `Transform` would otherwise change in uneven jumps. With this component, every
/// frame shows the body between its previous and current simulated pose, according to
/// [`Time<Fixed>::overstep_fraction`]. The rendered pose lags the simulation by up to
/// one step.
///
/// - Systems in `FixedUpdate` see the simulated pose: it is put back before the fixed
///   main loop. Systems in `Update` and later see the interpolated pose.
/// - Writing the `Transform` still teleports the body, and interpolation restarts
///   from the new pose. To move a kinematic body by small steps, write its
///   `Transform` in `FixedUpdate` or set its velocity; in `Update`, the steps would
///   start from the interpolated pose.
/// - Interpolation needs physics in a fixed-timestep schedule, which is the default.
#[derive(Component, Reflect, Debug, Clone, Copy, Default, PartialEq, Eq)]
#[reflect(Component, Default, Debug, PartialEq)]
#[require(InterpolationState)]
pub struct TransformInterpolation;

/// The two most recent simulated poses, in the entity's local space.
#[derive(Component, Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct InterpolationState {
    previous: Option<Pose>,
    current: Option<Pose>,
    /// The `Transform` this module last wrote, to tell it apart from user changes.
    written: Option<Transform>,
    /// `PhysicsStats::steps` when `current` was read back.
    step: u64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Pose {
    translation: Vec3,
    rotation: Quat,
}

impl InterpolationState {
    /// Records a pose read back from physics in step `step`.
    pub(crate) fn record(&mut self, transform: &Transform, step: u64) {
        let pose = Pose {
            translation: transform.translation,
            rotation: transform.rotation,
        };
        self.previous = Some(self.current.unwrap_or(pose));
        self.current = Some(pose);
        self.step = step;
    }

    /// Whether `transform` is the value interpolation wrote, rather than a user change.
    fn wrote(&self, transform: &Transform) -> bool {
        self.written.as_ref() == Some(transform)
    }

    /// Whether `transform` holds the simulated pose.
    fn holds_current(&self, transform: &Transform) -> bool {
        self.current.is_some_and(|c| {
            transform.translation == c.translation && transform.rotation == c.rotation
        })
    }

    /// Whether a change to `transform` came from physics or interpolation, so it is
    /// not a user teleport.
    pub(crate) fn is_own(&self, transform: &Transform) -> bool {
        self.wrote(transform) || self.holds_current(transform)
    }

    /// Forgets the poses after a teleport.
    pub(crate) fn reset(&mut self) {
        *self = Self::default();
    }
}

/// Puts the simulated pose back before the fixed main loop, so fixed-step systems and
/// physics see it. Bypasses change detection: this is not a user change.
pub(crate) fn restore_transforms(
    mut bodies: Query<(&mut Transform, &InterpolationState), With<TransformInterpolation>>,
) {
    for (mut transform, state) in &mut bodies {
        if let Some(current) = state.current
            && state.wrote(&transform)
        {
            let transform = transform.bypass_change_detection();
            transform.translation = current.translation;
            transform.rotation = current.rotation;
        }
    }
}

/// Holds bodies that did not move in the last step at their current pose. Runs after
/// read-back.
pub(crate) fn settle_inactive(
    stats: Res<PhysicsStats>,
    mut states: Query<&mut InterpolationState>,
) {
    for mut state in &mut states {
        if state.step != stats.steps && state.previous != state.current {
            state.previous = state.current;
            state.step = stats.steps;
        }
    }
}

/// Writes the interpolated pose of each body. Runs after the fixed main loop.
pub(crate) fn interpolate_transforms(
    time: Res<Time<Fixed>>,
    mut bodies: Query<(&mut Transform, &mut InterpolationState), With<TransformInterpolation>>,
) {
    let fraction = time.overstep_fraction().clamp(0.0, 1.0);
    for (mut transform, mut state) in &mut bodies {
        let (Some(previous), Some(current)) = (state.previous, state.current) else {
            continue;
        };
        // Physics wrote `current` (or it was restored), or nothing touched our last
        // value. Anything else is a user change, applied in the next step.
        if !state.is_own(&transform) {
            state.reset();
            continue;
        }
        let interpolated = Transform {
            translation: previous.translation.lerp(current.translation, fraction),
            rotation: previous.rotation.slerp(current.rotation, fraction),
            scale: transform.scale,
        };
        transform.set_if_neq(interpolated);
        state.written = Some(interpolated);
    }
}
