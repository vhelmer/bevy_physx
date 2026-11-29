# ADR 0016: Transform interpolation

- Status: Accepted
- Date: 2026-11-29

## Context

Physics steps at a fixed rate, which rarely matches the frame rate, so bodies move in
uneven jumps on screen. `architecture.md` planned an opt-in `TransformInterpolation`
component and suggested evaluating `bevy_transform_interpolation` first.

Two properties of the plugin shape the design:

- Physics reads user teleports from `Changed<Transform>` that is newer than the last
  read-back. Interpolation writes `Transform` every frame, so it must not look like a
  teleport, or it would move bodies back to their rendered pose and wake them.
- Transform propagation and rendering need change detection on `Transform`, so the
  rendered value cannot be written with change detection bypassed.

## Decision

- **Opt-in marker.** `TransformInterpolation` on a body requires an internal
  `InterpolationState` with the previous and current simulated pose (local space),
  the `Transform` that interpolation last wrote, and the step of the last read-back.
- **Recording.** `read_active_bodies` records the pose of each active interpolated
  body. `settle_inactive` holds bodies that did not move in the step at their current
  pose, so a sleeping body stops interpolating.
- **Rendering.** `interpolate_transforms` runs in `RunFixedMainLoop` after the fixed
  main loop. It writes `previous.lerp(current)` (slerp for rotation) at
  `Time<Fixed>::overstep_fraction`, with normal change detection.
- **Restoring.** `restore_transforms` runs before the fixed main loop and puts the
  simulated pose back with change detection bypassed, so `FixedUpdate` and physics see
  the simulated pose.
- **Teleports.** A changed `Transform` whose value is the one interpolation wrote, or
  the simulated pose, is not a teleport. Any other value is: physics applies it, and
  interpolation restarts from the new pose.
- **No new dependency.** The implementation is about a hundred lines. Reusing
  `bevy_transform_interpolation` would add a dependency and still need the teleport
  integration above.

## Consequences

- Rendered motion lags the simulation by up to one step.
- Systems in `Update` see the interpolated pose. A kinematic body moved by small
  `Transform` increments should be moved in `FixedUpdate` or by its velocity.
- Interpolation needs physics in a fixed-timestep schedule, which is the default.
- Bodies without the marker pay nothing.
