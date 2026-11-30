//! Particles: fluids and granular materials simulated on the GPU.
//!
//! Only the error paths run without a GPU. The GPU tests check process-wide PhysX
//! object counts, so `scripts/test-gpu.sh` runs them with a single test thread.

mod common;

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use common::*;

fn app(gpu_mode: GpuMode) -> App {
    test_app_with(PhysicsPlugin {
        worker_threads: 0,
        gpu_mode,
        ..default()
    })
}

fn error(app: &App, entity: Entity) -> Option<String> {
    app.world()
        .get::<PhysicsError>(entity)
        .map(|error| error.message.clone())
}

fn spawner(app: &mut App, entity: Entity) -> Mut<'_, ParticleSpawner> {
    app.world_mut()
        .get_mut::<ParticleSpawner>(entity)
        .expect("particles require a spawner")
}

#[test]
fn particles_need_a_gpu_scene() {
    let mut app = app(GpuMode::Off);
    if stats(&app).gpu_active {
        // `BEVY_PHYSX_TEST_GPU` turned this scene into a GPU scene.
        return;
    }
    let water = app.world_mut().spawn(Particles::fluid(0.1, 100)).id();
    spawner(&mut app, water).spawn_block(Vec3::ZERO, Vec3::splat(0.3), 0.1, Vec3::ZERO);
    step(&mut app, 2);
    let message = error(&app, water).expect("the particles have an error");
    assert!(message.contains("GPU scene"), "{message}");
    // The queue is emptied, and nothing is simulated.
    assert!(get::<ParticleSpawner>(&app, water).is_empty());
    assert!(get::<ParticleState>(&app, water).is_empty());
    assert_eq!(stats(&app).physx_reports, 0);

    app.world_mut().entity_mut(water).remove::<Particles>();
    step(&mut app, 1);
    assert!(!has::<PhysicsError>(&app, water));
}

#[test]
fn particle_settings_are_validated() {
    let mut app = app(GpuMode::Off);
    let cases = [
        (Particles::fluid(0.0, 100), "spacing"),
        (Particles::fluid(0.1, 0), "capacity"),
        (
            Particles {
                density: -1.0,
                ..Particles::granular(0.1, 100)
            },
            "density",
        ),
        (
            Particles {
                material: ParticleMaterial {
                    viscosity: -1.0,
                    ..ParticleMaterial::WATER
                },
                ..default()
            },
            "material",
        ),
    ];
    let entities: Vec<_> = cases
        .iter()
        .map(|(particles, _)| app.world_mut().spawn(particles.clone()).id())
        .collect();
    step(&mut app, 1);
    for (entity, (_, expected)) in entities.into_iter().zip(cases) {
        let message = error(&app, entity).unwrap();
        assert!(message.contains(expected), "{message}");
    }
    assert_eq!(stats(&app).physx_reports, 0);
}

#[test]
fn spawn_blocks_fill_a_grid() {
    let mut spawner = ParticleSpawner::default();
    spawner.spawn_block(Vec3::ZERO, Vec3::new(0.4, 0.2, 0.1), 0.1, Vec3::X);
    assert_eq!(spawner.len(), 4 * 2);
    spawner.spawn([Vec3::ONE], Vec3::ZERO);
    assert_eq!(spawner.len(), 9);
    spawner.clear();
    assert!(spawner.is_empty());
}

#[test]
fn oversized_spawn_blocks_are_skipped() {
    let mut spawner = ParticleSpawner::default();
    // 10^12 particles would exhaust memory; the largest capacity is 2^24.
    spawner.spawn_block(Vec3::ZERO, Vec3::splat(100.0), 0.01, Vec3::ZERO);
    assert!(spawner.is_empty());
    spawner.spawn_block(Vec3::ZERO, Vec3::splat(1e30), 1e-30, Vec3::ZERO);
    assert!(spawner.is_empty());
    // Just over: 257^3 > 2^24.
    spawner.spawn_block(Vec3::ZERO, Vec3::splat(2.57), 0.01, Vec3::ZERO);
    assert!(spawner.is_empty());
    spawner.spawn_block(Vec3::ZERO, Vec3::splat(0.2), 0.1, Vec3::ZERO);
    assert_eq!(spawner.len(), 8);
}

#[cfg(feature = "gpu")]
mod gpu {
    use super::*;
    use bevy_physx5_sys as sys;
    use core::ptr;

    const HALF: f32 = 0.5;

    fn gpu_app(readback: GpuReadback) -> App {
        let app = test_app_with(PhysicsPlugin {
            worker_threads: 0,
            gpu_mode: GpuMode::Required,
            gpu_readback: readback,
            ..default()
        });
        assert!(stats(&app).gpu_active);
        app
    }

    /// An open box of `2 * HALF` square with its floor at y = 0.
    fn tank(app: &mut App) {
        app.world_mut().spawn((
            Collider::cuboid(4.0, 0.2, 4.0),
            Transform::from_xyz(0.0, -0.1, 0.0),
        ));
        for (offset, size) in [
            (Vec3::X, Vec3::new(0.2, 1.5, 2.0 * HALF + 0.4)),
            (Vec3::NEG_X, Vec3::new(0.2, 1.5, 2.0 * HALF + 0.4)),
            (Vec3::Z, Vec3::new(2.0 * HALF + 0.4, 1.5, 0.2)),
            (Vec3::NEG_Z, Vec3::new(2.0 * HALF + 0.4, 1.5, 0.2)),
        ] {
            app.world_mut().spawn((
                Collider::cuboid(size.x, size.y, size.z),
                Transform::from_translation(offset * (HALF + 0.1) + Vec3::Y * 0.75),
            ));
        }
    }

    /// Drops a column of particles into the tank and lets it settle.
    fn settled_column(kind: ParticleKind) -> (App, Entity) {
        let mut app = gpu_app(GpuReadback::Standard);
        tank(&mut app);
        let particles = if kind == ParticleKind::Granular {
            Particles::granular(0.05, 4000)
        } else {
            Particles::fluid(0.05, 4000)
        };
        let entity = app.world_mut().spawn(particles).id();
        spawner(&mut app, entity).spawn_block(
            Vec3::new(0.0, 0.42, 0.0),
            Vec3::new(0.3, 0.8, 0.3),
            0.05,
            Vec3::ZERO,
        );
        step(&mut app, 256);
        assert_eq!(error(&app, entity), None);
        assert_eq!(stats(&app).physx_reports, 0);
        (app, entity)
    }

    /// Height below which 98% of the particles are, ignoring splashes.
    fn top(state: &ParticleState) -> f32 {
        let mut heights: Vec<f32> = state.positions().iter().map(|p| p.y).collect();
        heights.sort_by(f32::total_cmp);
        heights[heights.len() * 98 / 100]
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
    fn fluid_spreads_over_the_floor() {
        let (app, water) = settled_column(ParticleKind::Fluid);
        let state = get::<ParticleState>(&app, water);
        assert_eq!(state.len(), 6 * 16 * 6);
        for p in state.positions() {
            assert!(p.is_finite());
            assert!(
                p.y > -0.01 && p.x.abs() < HALF + 0.01 && p.z.abs() < HALF + 0.01,
                "{p}"
            );
        }
        // The column of 0.8 flows out into a layer.
        let top = top(&state);
        assert!(top < 0.35, "the water still stands {top} high");
        let width = state
            .positions()
            .iter()
            .map(|p| p.x)
            .fold(f32::MIN, f32::max);
        assert!(width > 0.4, "the water only reaches x = {width}");
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
    fn removing_collision_layers_restores_the_defaults() {
        let mut app = gpu_app(GpuReadback::Standard);
        tank(&mut app);
        // A layer that the tank does not collide with.
        let sand = app
            .world_mut()
            .spawn((
                Particles::granular(0.05, 500),
                CollisionLayers::new(LayerMask(2), LayerMask(2)),
            ))
            .id();
        let drop = |app: &mut App| {
            spawner(app, sand).spawn_block(
                Vec3::new(0.0, 0.3, 0.0),
                Vec3::splat(0.2),
                0.05,
                Vec3::ZERO,
            );
            step(app, 90);
            get::<ParticleState>(app, sand)
        };
        let state = drop(&mut app);
        assert!(!state.is_empty());
        assert!(
            state.positions().iter().all(|p| p.y < -0.5),
            "the sand fell through"
        );

        app.world_mut().entity_mut(sand).remove::<CollisionLayers>();
        step(&mut app, 1);
        let state = drop(&mut app);
        assert_eq!(state.len(), 4 * 4 * 4);
        assert!(
            state.positions().iter().all(|p| p.y > -0.01),
            "the sand lands on the floor"
        );
        assert_eq!(error(&app, sand), None);
        assert_eq!(stats(&app).physx_reports, 0);
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
    fn granular_particles_pile_up() {
        let (fluid_app, water) = settled_column(ParticleKind::Fluid);
        let (app, sand) = settled_column(ParticleKind::Granular);
        let state = get::<ParticleState>(&app, sand);
        let water_top = top(&get::<ParticleState>(&fluid_app, water));
        let sand_top = top(&state);
        assert!(
            sand_top > water_top + 0.08,
            "sand at {sand_top}, water at {water_top}"
        );
        let fastest = state
            .velocities()
            .iter()
            .map(|v| v.length())
            .fold(0.0, f32::max);
        assert!(fastest < 0.5, "a grain still moves at {fastest} m/s");
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
    fn spawners_fill_up_to_the_capacity_and_bounds_remove() {
        let mut app = gpu_app(GpuReadback::Standard);
        let water = app
            .world_mut()
            .spawn((
                Particles::fluid(0.05, 300),
                // Everything below the floor is removed.
                ParticleBounds::new(Vec3::splat(-10.0), Vec3::splat(10.0)),
            ))
            .id();
        for i in 0..5 {
            let center = Vec3::new(0.0, 2.0 + i as f32, 0.0);
            spawner(&mut app, water).spawn_block(center, Vec3::splat(0.2), 0.05, Vec3::ZERO);
            step(&mut app, 1);
            let expected = (64 * (i + 1)).min(300);
            assert_eq!(get::<ParticleState>(&app, water).len(), expected);
        }
        // Without a floor they fall out of the bounds.
        step(&mut app, 160);
        assert_eq!(get::<ParticleState>(&app, water).len(), 0);

        spawner(&mut app, water).spawn([Vec3::Y], Vec3::X);
        step(&mut app, 1);
        let state = get::<ParticleState>(&app, water);
        assert_eq!(state.len(), 1);
        assert!(state.velocities()[0].x > 0.5);
        spawner(&mut app, water).clear();
        step(&mut app, 1);
        assert!(get::<ParticleState>(&app, water).is_empty());
        assert_eq!(error(&app, water), None);
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
    fn light_boxes_float_and_heavy_ones_sink() {
        let mut app = gpu_app(GpuReadback::Standard);
        tank(&mut app);
        let water = app.world_mut().spawn(Particles::fluid(0.05, 8000)).id();
        spawner(&mut app, water).spawn_block(
            Vec3::new(0.0, 0.25, 0.0),
            Vec3::new(2.0 * HALF - 0.05, 0.5, 2.0 * HALF - 0.05),
            0.05,
            Vec3::ZERO,
        );
        step(&mut app, 64);
        let cube = |app: &mut App, x: f32, density: f32| {
            app.world_mut()
                .spawn((
                    RigidBody::Dynamic,
                    Collider::cuboid(0.2, 0.2, 0.2),
                    ColliderDensity(density),
                    Transform::from_xyz(x, 0.8, 0.0),
                ))
                .id()
        };
        let light = cube(&mut app, -0.2, 200.0);
        let heavy = cube(&mut app, 0.2, 5000.0);
        step(&mut app, 256);
        assert_eq!(error(&app, water), None);
        let surface = top(&get::<ParticleState>(&app, water));
        let light_y = translation(&app, light).y;
        let heavy_y = translation(&app, heavy).y;
        assert!(
            light_y > surface - 0.15,
            "the light box is at {light_y}, the surface at {surface}"
        );
        assert!(heavy_y < 0.2, "the heavy box is at {heavy_y}");
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver"]
    fn particles_work_with_direct_gpu_readback() {
        let mut app = gpu_app(GpuReadback::Direct);
        assert!(stats(&app).direct_gpu_active);
        tank(&mut app);
        let sand = app.world_mut().spawn(Particles::granular(0.05, 1000)).id();
        spawner(&mut app, sand).spawn_block(Vec3::Y * 0.3, Vec3::splat(0.3), 0.05, Vec3::ZERO);
        step(&mut app, 128);
        assert_eq!(error(&app, sand), None);
        assert_eq!(stats(&app).physx_reports, 0);
        let state = get::<ParticleState>(&app, sand);
        assert_eq!(state.len(), 216);
        assert!(state.positions().iter().all(|p| p.y > -0.01 && p.y < 0.4));
    }

    fn object_counts(physics: *mut sys::BpxPhysics) -> sys::BpxObjectCounts {
        let mut counts = sys::BpxObjectCounts::default();
        // SAFETY: `physics` is a live reference and `counts` is valid.
        unsafe { sys::bpx_physics_object_counts(physics, &mut counts) };
        counts
    }

    #[test]
    #[ignore = "requires a compatible NVIDIA GPU and CUDA driver; run separately for process-wide counts"]
    fn particle_lifecycle_releases_everything() {
        let desc = sys::BpxPhysicsDesc {
            length_scale: 1.0,
            speed_scale: 10.0,
        };
        let mut physics = ptr::null_mut();
        // SAFETY: valid descriptor and out-pointer. The reference keeps the counts
        // observable.
        let status = unsafe { sys::bpx_physics_acquire(&desc, &mut physics) };
        assert_eq!(status, sys::BPX_OK);
        let baseline = object_counts(physics);
        {
            let mut app = gpu_app(GpuReadback::Standard);
            let water = app.world_mut().spawn(Particles::fluid(0.1, 100)).id();
            let sand = app.world_mut().spawn(Particles::granular(0.1, 100)).id();
            for entity in [water, sand] {
                spawner(&mut app, entity).spawn_block(Vec3::Y, Vec3::splat(0.3), 0.1, Vec3::ZERO);
            }
            step(&mut app, 2);
            let counts = object_counts(physics);
            assert_eq!(counts.particle_systems, baseline.particle_systems + 2);
            assert_eq!(counts.particle_materials, baseline.particle_materials + 2);
            assert_eq!(get::<ParticleState>(&app, water).len(), 27);

            // A change re-creates the system without particles.
            app.world_mut()
                .get_mut::<Particles>(water)
                .unwrap()
                .capacity = 200;
            step(&mut app, 2);
            assert_eq!(
                object_counts(physics).particle_systems,
                baseline.particle_systems + 2
            );
            assert!(get::<ParticleState>(&app, water).is_empty());

            app.world_mut().despawn(water);
            step(&mut app, 1);
            let counts = object_counts(physics);
            assert_eq!(counts.particle_systems, baseline.particle_systems + 1);
            assert_eq!(counts.particle_materials, baseline.particle_materials + 1);
            assert_eq!(stats(&app).physx_reports, 0);
            // The scene is dropped with the sand alive.
        }
        let after = object_counts(physics);
        assert_eq!(after.particle_systems, baseline.particle_systems);
        assert_eq!(after.particle_materials, baseline.particle_materials);
        assert_eq!(after.scenes, baseline.scenes);
        assert_eq!(after.shapes, baseline.shapes);
        // SAFETY: releases the reference acquired above, exactly once.
        unsafe { sys::bpx_physics_release(physics) };
    }
}
