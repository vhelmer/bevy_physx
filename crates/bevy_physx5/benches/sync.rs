//! Measures how the cost of a physics step splits between PhysX and the
//! synchronization with the ECS, for scenes where most bodies sleep.
//!
//! Run with `cargo bench -p bevy_physx5 --bench sync`. The synchronization should grow
//! with the number of *active* bodies; the total body count only adds change
//! detection, which is a tick comparison per entity.
//! Add `--features gpu -- --gpu` to compare CPU, GPU and Direct GPU with 10k–100k active bodies.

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

fn app(mode: GpuMode, readback: GpuReadback, worker_threads: u32) -> App {
    let mut app = App::new();
    app.add_plugins((
        TaskPoolPlugin::default(),
        TimePlugin,
        TransformPlugin,
        PhysicsPlugin {
            worker_threads,
            gpu_mode: mode,
            gpu_readback: readback,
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
fn run(
    bodies: usize,
    moving: usize,
    mode: GpuMode,
    readback: GpuReadback,
    worker_threads: u32,
) -> Sample {
    let mut app = app(mode, readback, worker_threads);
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
    let stats = app.world().resource::<PhysicsStats>();
    assert_eq!(stats.gpu_active, mode == GpuMode::Required);
    assert_eq!(stats.direct_gpu_active, readback == GpuReadback::Direct);
    assert_eq!(stats.rigid_actors as usize, bodies);
    assert_eq!(active as usize, moving);
    assert_eq!(stats.physx_reports, 0, "PhysX reported a benchmark error");
    Sample {
        bodies,
        active,
        step: step / MEASURED_STEPS as u32,
        schedule: schedule / MEASURED_STEPS as u32,
    }
}

fn main() {
    if std::env::args().any(|arg| arg == "--gpu") {
        let worker_threads = PhysicsPlugin::default().worker_threads;
        println!("CPU, GPU and Direct GPU, {worker_threads} PhysX dispatcher workers each");
        print_header();
        for bodies in [10_000, 30_000, 100_000] {
            for (backend, mode, readback) in [
                ("CPU", GpuMode::Off, GpuReadback::Standard),
                ("GPU", GpuMode::Required, GpuReadback::Standard),
                ("Direct", GpuMode::Required, GpuReadback::Direct),
            ] {
                print_sample(backend, run(bodies, bodies, mode, readback, worker_threads));
            }
        }
        return;
    }

    let cases = [
        (1_000, 100),
        (10_000, 100),
        (50_000, 100),
        (10_000, 1_000),
        (10_000, 10_000),
    ];
    print_header();
    for (bodies, moving) in cases {
        print_sample(
            "CPU",
            run(bodies, moving, GpuMode::Off, GpuReadback::Standard, 0),
        );
    }
}

fn print_header() {
    println!(
        "{:>7} {:>8} {:>8} {:>12} {:>12} {:>12}",
        "backend", "bodies", "active", "step (ms)", "sync (ms)", "total (ms)"
    );
}

fn print_sample(backend: &str, sample: Sample) {
    let ms = |d: Duration| d.as_secs_f64() * 1000.0;
    println!(
        "{backend:>7} {:>8} {:>8} {:>12.3} {:>12.3} {:>12.3}",
        sample.bodies,
        sample.active,
        ms(sample.step),
        ms(sample.schedule.saturating_sub(sample.step)),
        ms(sample.schedule)
    );
}
