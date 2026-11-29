# ADR 0013: Publish collider rules to the native simulation

- **Status** Accepted
- **Date** 2026-11-29

## Context

Gameplay needs to ignore individual collider or rigid-body pairs even when
they share collision layers. It also needs to change solver contacts for
one-way surfaces and material overrides. PhysX can evaluate these rules on
worker threads. Its initial trigger path evaluates the filter shader without
dispatching the simulation filter callback.

## Decision

`CollisionExclusions` and `ContactModification` are opt-in collider
components. After shape reconciliation and before simulation, Bevy copies
changed rules to a scene-owned snapshot. Active exclusions also refresh the
snapshot when a shape is attached, removed, or moves to a different owner.
The shader uses a compact collider ID in the fourth filter word to look up
full collider and body entity IDs. This preserves entity generations and
lets the shader suppress solid and sensor pairs symmetrically. Pairs with
no exclusions keep the layer-only path.

Native discrete and swept contact callbacks modify opted-in pairs. A
one-way rule checks an outward normal in world space. Discrete contacts check
which side of the collider origin contains the opposing shape origin as well.
Swept contacts use the impact normal because the supplied poses can be past
the impact plane. Two overrides of the same material property are averaged
independently of pair order.

## Consequences

Gameplay systems can calculate rule data in Bevy before `PhysicsSystems::Prepare`.
Worker threads read native data for the duration of the step. Pair exclusions
suppress simulation response and events, including sensor overlaps. Contact
modification changes solver response for awake contacts. Queries still see
the original geometry and layers. Contact modification works on CPU and
standard CUDA scenes. Pair exclusions also work with Direct GPU.
