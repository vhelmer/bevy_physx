//! OmniPVD uses process-wide state, so exercise its lifecycle in one test.

mod common;

use std::fs;
use std::path::{Path, PathBuf};
use std::ptr;
use std::time::{SystemTime, UNIX_EPOCH};

use bevy::prelude::*;
use bevy_physx5::prelude::*;
use bevy_physx5_sys as sys;
use common::*;

struct CaptureDir(PathBuf);

impl CaptureDir {
    fn new() -> Self {
        let id = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let path =
            std::env::temp_dir().join(format!("bevy_physx5_ovd_{}_{id}", std::process::id()));
        fs::create_dir(&path).unwrap();
        Self(path)
    }
}

impl Drop for CaptureDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn capture_app(path: &Path) -> App {
    test_app_with(PhysicsPlugin {
        worker_threads: 0,
        omni_pvd_capture: Some(path.to_owned()),
        ..default()
    })
}

fn spawn_ball(app: &mut App) -> Entity {
    app.world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.25),
            Transform::from_xyz(0.0, 4.0, 0.0),
        ))
        .id()
}

fn capture_available() -> bool {
    cfg!(feature = "omni-pvd")
        && match option_env!("PHYSX5_CONFIG") {
            Some("release") => false,
            Some(_) => true,
            None => cfg!(debug_assertions),
        }
}

#[test]
fn captures_steps_and_releases_process_state() {
    let dir = CaptureDir::new();
    let existing = dir.0.join("existing.ovd");
    fs::write(&existing, b"existing contents").unwrap();
    {
        let mut app = capture_app(&existing);
        assert!(!stats(&app).omni_pvd_active);
        let ball = spawn_ball(&mut app);
        step(&mut app, 12);
        assert!(translation(&app, ball).y < 4.0);
    }
    assert_eq!(fs::read(existing).unwrap(), b"existing contents");

    let recording = dir.0.join("pád.ovd");
    let mut app = capture_app(&recording);
    assert_eq!(stats(&app).omni_pvd_active, capture_available());
    let ball = spawn_ball(&mut app);
    step(&mut app, 24);
    assert!(translation(&app, ball).y < 3.5);

    if !capture_available() {
        assert!(!recording.exists());
        return;
    }
    assert!(stats(&app).omni_pvd_active);
    assert_eq!(stats(&app).physx_reports, 0);

    let competing = dir.0.join("competing.ovd");
    let mut second_scene = capture_app(&competing);
    assert!(stats(&second_scene).omni_pvd_active);
    spawn_ball(&mut second_scene);
    step(&mut second_scene, 4);
    assert!(!competing.exists());
    drop(second_scene);

    // Keep the instance alive briefly after dropping the captured scenes so we
    // can verify that the recorder does not keep their native objects alive.
    let desc = sys::BpxPhysicsDesc {
        length_scale: 1.0,
        speed_scale: 10.0,
    };
    let mut physics = ptr::null_mut();
    // SAFETY: The descriptor and out-pointer are valid. We release this reference below.
    let status = unsafe { sys::bpx_physics_acquire(&desc, &mut physics) };
    assert_eq!(status, sys::BPX_OK);
    drop(app);
    let mut counts = sys::BpxObjectCounts::default();
    // SAFETY: The test holds a live physics reference and counts points to writable storage.
    unsafe { sys::bpx_physics_object_counts(physics, &mut counts) };
    // SAFETY: Releases the reference acquired by this test, exactly once.
    unsafe { sys::bpx_physics_release(physics) };
    assert_eq!(counts.scenes, 0);
    assert_eq!(counts.shapes, 0);
    assert_eq!(counts.materials, 0);

    let bytes = fs::read(&recording).unwrap();
    // The vendored SDK writes stream version 0.4.0 in three little-endian u32s.
    assert!(bytes.starts_with(&[0, 0, 0, 0, 4, 0, 0, 0, 0, 0, 0, 0]));
    let schema = b"PxRigidDynamic";
    assert!(bytes.windows(schema.len()).any(|window| window == schema));
    let next_recording = dir.0.join("next.ovd");
    let mut restart = capture_app(&next_recording);
    assert!(stats(&restart).omni_pvd_active);
    spawn_ball(&mut restart);
    step(&mut restart, 1);
    assert_eq!(stats(&restart).physx_reports, 0);
    drop(restart);

    let next = fs::read(next_recording).unwrap();
    assert_eq!(next[..12], bytes[..12]);
    assert!(bytes.len() > next.len());
}
