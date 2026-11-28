# ADR 0003: Run physics in Bevy's fixed timestep with one-way sync stages

- Status: Accepted
- Date: 2026-11-28

## Context

The inherited crate runs `PhysicsSchedule` from `PreUpdate` with its own
`TimestepMode` and its own clock (`PhysicsTime`). Every sync system is two-way and
detects user changes by comparing values with a "predicted" copy, which adds a tick of
latency and loses simultaneous edits.

## Decision

- Drive `PhysicsSchedule` from `FixedPostUpdate` by default, using `Time<Fixed>`. The
  parent schedule stays configurable, and manual stepping remains possible for tests
  and tools.
- Split the pipeline into the one-way sets `Prepare → WriteBackend → Step →
  ReadBackend → Events`.
- Tell user changes from physics write-back by comparing the component's change tick
  with the last tick at which `ReadBackend` ran.
- Read back only **active actors** reported by PhysX.
- Make rendering interpolation opt-in and keep it separate from simulation.

## Consequences

- Timestep, pausing and speed control use Bevy's standard `Time<Fixed>` and
  `Time<Virtual>` APIs. The custom `TimestepMode` and `PhysicsTime` are removed.
- User writes take effect in the next step, with no extra tick of delay.
- Per-step cost scales with moving bodies, not with all bodies.
- Sleeping bodies keep their last `Transform`, which matches PhysX semantics.
