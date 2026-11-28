//! Measures how the cost of a physics step splits between PhysX and the
//! synchronization with the ECS, for scenes where most bodies sleep.
//!
//! Run with `cargo bench -p bevy_physx5 --bench sync`. The synchronization should grow
//! with the number of *active* bodies; the total body count only adds change
//! detection, which is a tick comparison per entity.

use std::time::Duration;

use bevy::prelude::*;
use bevy::time::{TimePlugin, TimeUpdateStrategy};
use bevy::transform::TransformPlugin;
use bevy_physx5::prelude::*;

const WARMUP_STEPS: usize = 60;
const MEASURED_STEPS: usize = 200;

struct Sample {
    bodies: usize,
    active: u32,
    step: Duration,
    schedule: Duration,
}

fn app() -> App {
    let mut app = App::new();
    app.add_plugins((
        TaskPoolPlugin::default(),
        TimePlugin,
        TransformPlugin,
        PhysicsPlugin {
            worker_threads: 0,
            ..default()
        },
    ))
    .insert_resource(Gravity(Vec3::ZERO))
    .insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_secs_f64(
        1.0 / 64.0,
    )));
    app.finish();
    app.cleanup();
    app.update();
    app
}

/// `bodies` boxes on a grid, out of contact. `moving` of them spin forever; the rest
/// fall asleep during the warm-up.
fn run(bodies: usize, moving: usize) -> Sample {
    let mut app = app();
    let side = (bodies as f32).cbrt().ceil() as usize;
    let world = app.world_mut();
    for i in 0..bodies {
        let (x, y, z) = (i % side, (i / side) % side, i / (side * side));
        let mut body = world.spawn((
            RigidBody::Dynamic,
            Collider::cuboid(1.0, 1.0, 1.0),
            Transform::from_xyz(x as f32 * 2.0, y as f32 * 2.0, z as f32 * 2.0),
        ));
        // Spread the moving bodies over the grid.
        if moving > 0 && i % (bodies / moving) == 0 && i / (bodies / moving) < moving {
            body.insert((SleepThreshold(0.0), AngularVelocity(Vec3::Y)));
        }
    }

    for _ in 0..WARMUP_STEPS {
        app.update();
    }
    let (mut step, mut schedule, mut active) = (Duration::ZERO, Duration::ZERO, 0);
    for _ in 0..MEASURED_STEPS {
        app.update();
        let stats = app.world().resource::<PhysicsStats>();
        step += stats.step_time;
        schedule += stats.schedule_time;
        active = active.max(stats.active_bodies);
    }
    Sample {
        bodies,
        active,
        step: step / MEASURED_STEPS as u32,
        schedule: schedule / MEASURED_STEPS as u32,
    }
}

fn main() {
    let cases = [
        (1_000, 100),
        (10_000, 100),
        (50_000, 100),
        (10_000, 1_000),
        (10_000, 10_000),
    ];
    println!(
        "{:>8} {:>8} {:>12} {:>12} {:>12}",
        "bodies", "active", "step (ms)", "sync (ms)", "total (ms)"
    );
    for (bodies, moving) in cases {
        let s = run(bodies, moving);
        let ms = |d: Duration| d.as_secs_f64() * 1000.0;
        println!(
            "{:>8} {:>8} {:>12.3} {:>12.3} {:>12.3}",
            s.bodies,
            s.active,
            ms(s.step),
            ms(s.schedule.saturating_sub(s.step)),
            ms(s.schedule)
        );
    }
}
