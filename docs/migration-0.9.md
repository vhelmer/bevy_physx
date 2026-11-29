# Migrate from bevy_mod_physx 0.9

`bevy_physx5` targets Bevy 0.20 and builds the vendored PhysX 5.13 SDK. This guide
covers the changes from `bevy_mod_physx` 0.9, which used Bevy 0.17 and exposed
PhysX objects through ECS handles.

## Dependencies and plugin setup

Replace `bevy_mod_physx` with `bevy_physx5`. During development, point Cargo
at a checkout containing the new workspace. This example assumes a sibling
`bevy_physx` checkout.

```toml
[dependencies]
bevy = "0.20.1"
bevy_physx5 = { path = "../bevy_physx/crates/bevy_physx5" }
```

Build with Rust 1.97.1 or later, CMake 3.21 or later, and a C++17 compiler.
The workspace builds its own PhysX bindings. Remove the legacy `physx` and
`physx-sys` dependencies once the application has migrated its raw calls.
For application-level Bevy changes, follow the Bevy migration guides.
[0.17 to 0.18](https://bevy.org/learn/migration-guides/0-17-to-0-18/) ·
[0.18 to 0.19](https://bevy.org/learn/migration-guides/0-18-to-0-19/) ·
[0.19 to 0.20](https://bevy.org/learn/migration-guides/0-19-to-0-20/)

Replace the `PhysicsPlugins` group, `PhysicsCore`, and the legacy motion plugins
with `PhysicsPlugin`. Move `FoundationDescriptor` tolerances into the
`length_scale` and `speed_scale` fields. Choose `solver`, `broad_phase` and
`worker_threads` there as needed. Set scene gravity through the `Gravity`
resource.

```rust,no_run
use bevy::prelude::*;
use bevy_physx5::prelude::*;

fn main() {
    App::new()
        .add_plugins((MinimalPlugins, PhysicsPlugin::default()))
        .insert_resource(Time::<Fixed>::from_hz(60.0))
        .insert_resource(Gravity(Vec3::new(0.0, -9.81, 0.0)))
        .insert_resource(DefaultMaterial(PhysicsMaterial::new(0.5, 0.6)))
        .add_systems(Startup, spawn_scene)
        .run();
}

fn spawn_scene(mut commands: Commands) {
    commands.spawn((
        Collider::half_space(Dir3::Y),
        Transform::from_xyz(0.0, -2.0, 0.0),
    ));
    commands.spawn((
        RigidBody::Dynamic,
        Collider::sphere(0.5),
        Transform::from_xyz(0.0, 4.0, 0.0),
    ));
}
```

The example preserves the legacy default 60 Hz and restitution of 0.6. The new
defaults are Bevy's 64 Hz fixed timestep and restitution of 0.0. For a rendered
scene, see [getting_started](../examples/getting_started.rs).

## Shapes, materials and ownership

| 0.9 | bevy_physx5 |
|---|---|
| `Shape` and `Assets<Geometry>` for primitives | Insert a `Collider` component directly. |
| `Geometry::cuboid(hx, hy, hz)` | `Collider::cuboid(2.0 * hx, 2.0 * hy, 2.0 * hz)` takes full side lengths. |
| `Geometry::from(Capsule3d::new(radius, length))` | `Collider::capsule(radius, length)` takes the full cylindrical length and lies along local Y. |
| Plane geometry | `Collider::half_space(normal)`, with a `Dir3` normal and the plane through the entity origin. |
| `Geometry::convex_mesh`, `trimesh`, `cylinder` | Add a `ColliderMesh::convex_hull` or `ColliderMesh::triangles` asset and use `Collider::Mesh(handle)`. A cylinder can use a hull of its sampled vertices. |
| `Geometry::bevy_convex_mesh` or `bevy_trimesh` | Use `ColliderMesh::from_mesh` or insert `ColliderConstructor` alongside `Mesh3d`. |
| `Geometry::heightfield` | Use `ColliderMesh::height_field(rows, columns, heights, size)` with heights in world units and size along X and Z. |
| `Material` assets and the default material handle | Insert `PhysicsMaterial` on the collider or body, or set the `DefaultMaterial` resource. Set both friction fields explicitly for different coefficients. |
| `RigidDynamicHandle`, `RigidStaticHandle`, `ShapeHandle` | Write ECS components and use entity IDs. `ColliderOf::body()` is available after the collider is attached. |

If a legacy capsule ran along local X, rotate the new collider by
`Quat::from_rotation_z(-std::f32::consts::FRAC_PI_2)` to keep that orientation.
The deprecated `Geometry::capsule` took its length first and radius second.
Apply the rotation to a child collider when the body's orientation must stay
the same.

A collider on a body belongs to that body. For a compound body, attach colliders
with `ChildOf(body)` and place them with local `Transform`s. A collider without
a body ancestor is static. Scale is now baked from the transform hierarchy, so
check old visual scaling and `Geometry::with_scale` together. For a rotated
non-uniform mesh scale, preserve the geometry by baking the old scale into the
source vertices. Height fields are centered in X and Z and use row-major samples
with rows along X. Convert old integer samples using their height scale and
adjust the origin for the new centering.

Enable Bevy's `AssetPlugin` for mesh colliders. Convex hulls can be dynamic.
Triangle meshes and height fields belong to static or kinematic bodies, and
half-spaces are static. Check `PhysicsError` when a collider fails to attach.
For assets prepared during a build, see
[pre-cooked mesh colliders](../crates/bevy_physx5/README.md#pre-cooked-mesh-colliders).

## Motion, forces and timing

| 0.9 | bevy_physx5 |
|---|---|
| `Velocity { linear, angular }` | `LinearVelocity(linear)` and `AngularVelocity(angular)` |
| `MaxVelocity` and `Damping` | `MaxLinearSpeed`, `MaxAngularSpeed`, `LinearDamping`, `AngularDamping` |
| Dynamic body with `Kinematic { target }` | `RigidBody::Kinematic`. Write its `Transform` for a pose target, or drive its motion with velocity components. |
| `MassProperties::Density` | `ColliderDensity` on each collider and an optional `CenterOfMass` on the body |
| `MassProperties::Mass` | `Mass` and an optional `CenterOfMass` on the body. Use `AngularInertia` for an explicit inertia tensor diagonal. |
| `RigidDynamicLockFlags` | `LockedAxes`, for example `LockedAxes::new().lock_translation_y().lock_rotation_z()` |
| `SleepControl` | `SleepThreshold` and the `wake_up()` or `put_to_sleep()` entity commands. Read `Sleeping` as state. |
| `ExternalForce` in force mode | `ConstantForce` and `ConstantTorque` components in world space |
| `ExternalForce` in impulse mode | `apply_impulse()` and `apply_angular_impulse()` entity commands |

```rust,no_run
use bevy::prelude::*;
use bevy_physx5::prelude::*;

fn launch(mut commands: Commands) {
    let body = commands
        .spawn((
            RigidBody::Dynamic,
            Transform::from_xyz(0.0, 2.0, 0.0),
            Mass(2.0),
        ))
        .id();
    commands.spawn((
        Collider::cuboid(1.0, 0.5, 0.5),
        Transform::from_xyz(0.0, -0.25, 0.0),
        ChildOf(body),
    ));
    commands.entity(body).apply_impulse(Vec3::Y * 4.0);
}
```

An impulse command applies once at the next step. Add a desired velocity change
to `LinearVelocity` or multiply it by the body's known mass to obtain an impulse.
For a persistent linear acceleration at known mass, use force equal to mass
times acceleration. Use `GravityScale` for a gravity multiplier.

For a parented kinematic body, express pose targets in parent-local coordinates.
Replace wake and sleep listeners with checks for changes to `Sleeping`.
Check that a body still exists before treating a marker removal as a wake-up.

`PhysicsSchedule` runs from `FixedPostUpdate` by default. Replace
`TimestepMode` and `PhysicsTime` with `Time<Fixed>` for step rate and
`Time<Virtual>` for pause and speed. Each schedule run advances one step.
If the old setup divided a tick into substeps, set the fixed rate to the
desired solver step interval and review any gameplay systems that also run on
that clock. Use `PhysicsPlugin::in_schedule` for a different parent schedule.
For manual stepping from a dedicated parent schedule, advance the active
`Time` resource and run that schedule once per requested step.

Replace the old `PhysicsSet` ordering with `PhysicsSystems`. Write input before
`Prepare` when spawning or changing colliders and before `WriteBackend` for
motion inputs. Read solved transforms after `ReadBackend` and step-local messages
after `Events`. Writes to a dynamic body's `Transform` teleport it, so put
render-only interpolation on separate visual entities.

## Filtering, contact reports and queries

Translate legacy `ShapeFilterData` and filter shaders by intent. Put
`CollisionLayers::new(memberships, filters)` on colliders. Both sides must
accept a layer of the other side. Use `CollisionExclusions` for specific
collider or body pairs and `ContactModification` for supported solver overrides.
Use `QueryFilter` for query-specific masks and exclusions. Its mask matches
collider memberships.

Replace trigger flags with `Sensor` and consume `SensorEntered` or
`SensorExited`. Sensors appear in overlap messages and are skipped by
`SpatialQuery`. Replace legacy scene callbacks and channel forwarding with
the messages already registered by the plugin. Insert `CollisionEvents` to
report solid contact starts and ends, `ReportContacts` for contact points and
normal impulses, or `CollidingEntities::default()` to track the current set
of touching colliders on an entity. Replace constraint-break callbacks with
`JointBroken` for breakable rigid-body joints.

```rust,no_run
use bevy::prelude::*;
use bevy_physx5::prelude::*;

fn read_collisions(mut started: MessageReader<CollisionStarted>) {
    for pair in started.read() {
        println!("Body {:?} touched body {:?}", pair.body1, pair.body2);
    }
}

fn ground_below(query: &SpatialQuery, body: Entity, origin: Vec3) -> Option<RayHit> {
    let filter = QueryFilter::default().only_static().excluding([body]);
    query.cast_ray(origin, Dir3::NEG_Y, 3.0, &filter)
}
```

Entity-local observers can receive `On<CollisionStarted>`, with the observed
collider in `collider1`. A global observer sees both live sides, while a
`MessageReader` sees the pair once per report. Use `body1` and `body2` for
actor IDs. Despawn can invalidate an entity mentioned in an end message.
Replace `Scene::raycast` and `SceneQueryFilter` with the `SpatialQuery` system
parameter and `QueryFilter`. Former hit fields `actor`, `shape` and
`position` correspond to `body`, `collider` and `point`.

## Articulations

Replace `RigidBody::ArticulationLink` on the root with `Articulation`. Rename
`fix_base` to `fixed_base` and invert `disable_self_collision` to obtain
`self_collision`. Each child link uses `ArticulationLink(parent)` alongside
its inbound `ArticulationJoint`. The link relationship defines the physics tree.
Use `ChildOf` separately for visual or transform parenting. Move
`parent_pose` and `child_pose` to unscaled `Isometry3d` joint frames.

```rust,no_run
use bevy::{math::Isometry3d, prelude::*};
use bevy_physx5::prelude::*;

fn spawn_arm(mut commands: Commands) {
    let root = commands
        .spawn((
            Articulation {
                fixed_base: true,
                self_collision: false,
            },
            Transform::from_xyz(0.0, 3.0, 0.0),
        ))
        .id();
    commands.spawn((
        ArticulationLink(root),
        ArticulationJoint::revolute()
            .with_frames(Isometry3d::IDENTITY, Isometry3d::from_translation(Vec3::Y * 0.5))
            .with_motion(D6Axis::Twist, D6Motion::Limited(JointLimit::new(-0.8, 0.8))),
        ArticulationJointDrives::default().with_drive(
            D6Axis::Twist,
            ArticulationDrive {
                gains: D6Drive {
                    stiffness: 30.0,
                    damping: 4.0,
                    force_limit: 20.0,
                    acceleration: false,
                },
                position: 0.5,
                velocity: 0.0,
            },
        ),
        Collider::cuboid(0.2, 1.0, 0.2),
    ));
}
```

Map `twist`, `swing1` and `swing2` to `D6Axis::Twist`, `SwingY` and
`SwingZ`. Merge the old drive gains, position target and velocity target into
one `ArticulationDrive` for each driven axis. Review force limits when the old
root used impulse-based limits. Read measured positions and velocities through
`ArticulationJointState`. Angular values use radians and radians per second.
Edit drive targets on `ArticulationJointDrives`. A change to joint frames or
motion settings rebuilds the affected branch.

## Debugging and compatibility gaps

- With `debug-render`, add `PhysicsDebugPlugin` after `PhysicsPlugin` and use
  Bevy's gizmo configuration for the `PhysicsGizmos` group.
- For an offline capture in place of the legacy live PVD connection, enable
  `omni-pvd` and set `PhysicsPlugin::omni_pvd_capture` on the first physics
  plugin in the process. Use native debug, checked or profile PhysX.
  [Capture setup](../crates/bevy_physx5/README.md#omnipvd-capture)
- Review code that depends on raw scene or actor access, arbitrary native
  callbacks, custom shape offsets, `NameFormatter`, or the old `serialize`
  feature. These have no direct replacement. Migrate saved application data
  explicitly to the new components and resources.
- Review uncommon mesh flags, such as tight bounds or double-sided raycasts,
  and articulation settings such as unwrapped revolute joints, per-joint
  friction, and solver-force readback. The current plugin has no matching public
  settings. [Articulation drive examples](../examples/test_articulation_drives.rs)

Verify shape dimensions, default material, fixed rate and filters on CPU first.
That gives you a baseline before enabling optional CUDA simulation.
