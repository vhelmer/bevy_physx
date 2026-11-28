//! Safe, owning wrappers over `bevy_physx5_sys`.
//!
//! This is the only module of the plugin crate that may contain `unsafe` code.
//! Every PhysX object is owned here; ECS components only ever hold copyable ids
//! (see `docs/adr/0002-ecs-ownership-and-lifecycle.md`). Ownership also encodes the
//! release order: a [`Scene`] keeps its [`Physics`] alive, so PhysX is never shut
//! down while a scene still exists.
#![allow(unsafe_code)]

use std::ffi::CStr;
use std::fmt;
use std::ptr::{self, NonNull};
use std::sync::Arc;

use bevy::math::Vec3;
use bevy_physx5_sys as sys;

mod convert;

/// Why a backend operation failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BackendError {
    /// An argument was rejected by the bridge before reaching PhysX.
    InvalidArgument,
    /// PhysX failed to create an object; details were reported as PhysX errors.
    CreationFailed,
    /// The process-wide PhysX instance exists with different tolerances.
    Incompatible,
    /// Simulation failed; details were reported as PhysX errors.
    Simulation,
    /// The bridge returned a status code this crate does not know.
    Unknown(u32),
}

impl BackendError {
    fn check(status: sys::BpxStatus) -> Result<(), Self> {
        match status {
            sys::BPX_OK => Ok(()),
            sys::BPX_ERR_INVALID_ARGUMENT => Err(Self::InvalidArgument),
            sys::BPX_ERR_CREATION_FAILED => Err(Self::CreationFailed),
            sys::BPX_ERR_INCOMPATIBLE => Err(Self::Incompatible),
            sys::BPX_ERR_SIMULATION => Err(Self::Simulation),
            other => Err(Self::Unknown(other)),
        }
    }
}

impl fmt::Display for BackendError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidArgument => f.write_str("invalid argument"),
            Self::CreationFailed => f.write_str("PhysX failed to create the object"),
            Self::Incompatible => {
                f.write_str("PhysX is already initialized with different tolerances")
            }
            Self::Simulation => f.write_str("PhysX simulation step failed"),
            Self::Unknown(code) => write!(f, "unknown bridge status {code}"),
        }
    }
}

impl std::error::Error for BackendError {}

/// Severity of a message reported by PhysX.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhysxErrorKind {
    DebugInfo,
    DebugWarning,
    InvalidParameter,
    InvalidOperation,
    OutOfMemory,
    Internal,
    Abort,
    PerfWarning,
    Unknown(u32),
}

impl PhysxErrorKind {
    fn from_code(code: u32) -> Self {
        match code {
            sys::BPX_ERROR_DEBUG_INFO => Self::DebugInfo,
            sys::BPX_ERROR_DEBUG_WARNING => Self::DebugWarning,
            sys::BPX_ERROR_INVALID_PARAMETER => Self::InvalidParameter,
            sys::BPX_ERROR_INVALID_OPERATION => Self::InvalidOperation,
            sys::BPX_ERROR_OUT_OF_MEMORY => Self::OutOfMemory,
            sys::BPX_ERROR_INTERNAL_ERROR => Self::Internal,
            sys::BPX_ERROR_ABORT => Self::Abort,
            sys::BPX_ERROR_PERF_WARNING => Self::PerfWarning,
            other => Self::Unknown(other),
        }
    }
}

/// A message reported by PhysX through its error callback.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PhysxError {
    pub kind: PhysxErrorKind,
    pub message: String,
    pub file: String,
    pub line: u32,
    /// Messages dropped before this one because the bridge's queue overflowed.
    pub dropped_before: u32,
}

/// Tolerances PhysX uses to derive its internal thresholds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tolerances {
    pub length: f32,
    pub speed: f32,
}

/// One reference to the process-wide PhysX foundation and physics object.
pub struct Physics {
    raw: NonNull<sys::BpxPhysics>,
}

// SAFETY: the bridge documents all BpxPhysics functions as thread-safe; the handle is
// only a counted reference to process-wide state.
unsafe impl Send for Physics {}
// SAFETY: see `Send`; no method takes `&self` and mutates unsynchronized state.
unsafe impl Sync for Physics {}

impl Physics {
    /// Acquires the shared PhysX instance, creating it on first use.
    pub fn acquire(tolerances: Tolerances) -> Result<Arc<Self>, BackendError> {
        let desc = sys::BpxPhysicsDesc {
            length_scale: tolerances.length,
            speed_scale: tolerances.speed,
        };
        let mut raw = ptr::null_mut();
        // SAFETY: `desc` and `raw` are valid for the duration of the call.
        BackendError::check(unsafe { sys::bpx_physics_acquire(&desc, &mut raw) })?;
        let raw = NonNull::new(raw).ok_or(BackendError::CreationFailed)?;
        Ok(Arc::new(Self { raw }))
    }

    /// Pops every queued PhysX error report, oldest first.
    pub fn drain_errors(&self, mut f: impl FnMut(PhysxError)) {
        // SAFETY: BpxErrorReport is plain data for which all-zero bytes are valid.
        let mut report: sys::BpxErrorReport = unsafe { std::mem::zeroed() };
        // SAFETY: `self.raw` is a live handle; `report` is a valid out-pointer.
        while unsafe { sys::bpx_physics_pop_error(self.raw.as_ptr(), &mut report) } {
            f(PhysxError {
                kind: PhysxErrorKind::from_code(report.code),
                message: c_buf_to_string(&report.message),
                file: c_buf_to_string(&report.file),
                line: report.line,
                dropped_before: report.dropped_before,
            });
        }
    }
}

impl Drop for Physics {
    fn drop(&mut self) {
        // SAFETY: each `Physics` owns exactly one reference from `bpx_physics_acquire`;
        // scenes hold an `Arc<Physics>`, so none can outlive this release.
        unsafe { sys::bpx_physics_release(self.raw.as_ptr()) };
    }
}

impl fmt::Debug for Physics {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Physics").finish_non_exhaustive()
    }
}

fn c_buf_to_string(buf: &[std::ffi::c_char]) -> String {
    // SAFETY: c_char and u8 have the same size and alignment.
    let bytes: &[u8] = unsafe { std::slice::from_raw_parts(buf.as_ptr().cast(), buf.len()) };
    CStr::from_bytes_until_nul(bytes)
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|_| String::from_utf8_lossy(bytes).into_owned())
}

/// Constraint solver algorithm.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Solver {
    Pgs,
    Tgs,
}

/// Broad-phase algorithm.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BroadPhase {
    Pabp,
    Abp,
    Sap,
}

/// Parameters for [`Scene::new`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SceneDesc {
    pub gravity: Vec3,
    pub worker_threads: u32,
    pub solver: Solver,
    pub broad_phase: BroadPhase,
    pub enhanced_determinism: bool,
    pub ccd: bool,
    /// Simulation scratch memory in 16 KiB blocks.
    pub scratch_blocks: u32,
}

/// A PhysX scene with its own CPU dispatcher.
pub struct Scene {
    raw: NonNull<sys::BpxScene>,
    physics: Arc<Physics>,
}

// SAFETY: the bridge allows a scene to be used from any thread as long as mutation is
// exclusive; every mutating method here takes `&mut self`.
unsafe impl Send for Scene {}
// SAFETY: `&self` methods only perform reads, which PhysX allows concurrently while no
// write is in progress, and `&mut self` excludes concurrent writes.
unsafe impl Sync for Scene {}

impl Scene {
    pub fn new(physics: Arc<Physics>, desc: &SceneDesc) -> Result<Self, BackendError> {
        let raw_desc = sys::BpxSceneDesc {
            gravity: convert::vec3(desc.gravity),
            worker_threads: desc.worker_threads,
            solver: match desc.solver {
                Solver::Pgs => sys::BPX_SOLVER_PGS,
                Solver::Tgs => sys::BPX_SOLVER_TGS,
            },
            broad_phase: match desc.broad_phase {
                BroadPhase::Pabp => sys::BPX_BROAD_PHASE_PABP,
                BroadPhase::Abp => sys::BPX_BROAD_PHASE_ABP,
                BroadPhase::Sap => sys::BPX_BROAD_PHASE_SAP,
            },
            flags: if desc.enhanced_determinism {
                sys::BPX_SCENE_FLAG_ENHANCED_DETERMINISM
            } else {
                0
            } | if desc.ccd {
                sys::BPX_SCENE_FLAG_ENABLE_CCD
            } else {
                0
            },
            scratch_blocks: desc.scratch_blocks,
        };
        let mut raw = ptr::null_mut();
        // SAFETY: `physics.raw` is live (kept alive by the Arc); `raw_desc` and `raw`
        // are valid for the duration of the call.
        BackendError::check(unsafe {
            sys::bpx_scene_create(physics.raw.as_ptr(), &raw_desc, &mut raw)
        })?;
        let raw = NonNull::new(raw).ok_or(BackendError::CreationFailed)?;
        Ok(Self { raw, physics })
    }

    pub fn physics(&self) -> &Arc<Physics> {
        &self.physics
    }

    /// Advances the simulation by `dt` seconds and waits for the results.
    pub fn step(&mut self, dt: f32) -> Result<(), BackendError> {
        // SAFETY: `self.raw` is live and `&mut self` guarantees exclusive access.
        BackendError::check(unsafe { sys::bpx_scene_step(self.raw.as_ptr(), dt) })
    }

    pub fn set_gravity(&mut self, gravity: Vec3) {
        // SAFETY: `self.raw` is live and `&mut self` guarantees exclusive access.
        unsafe { sys::bpx_scene_set_gravity(self.raw.as_ptr(), convert::vec3(gravity)) };
    }

    #[cfg(test)]
    pub fn gravity(&self) -> Vec3 {
        // SAFETY: `self.raw` is live; this is a read.
        convert::to_vec3(unsafe { sys::bpx_scene_get_gravity(self.raw.as_ptr()) })
    }

    pub fn rigid_actor_count(&self) -> u32 {
        // SAFETY: `self.raw` is live; this is a read.
        unsafe { sys::bpx_scene_rigid_actor_count(self.raw.as_ptr()) }
    }
}

impl Drop for Scene {
    fn drop(&mut self) {
        // SAFETY: `self.raw` came from `bpx_scene_create` and is released exactly once,
        // before `self.physics` (a field) is dropped.
        unsafe { sys::bpx_scene_release(self.raw.as_ptr()) };
    }
}

impl fmt::Debug for Scene {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Scene").finish_non_exhaustive()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TOLERANCES: Tolerances = Tolerances {
        length: 1.0,
        speed: 10.0,
    };

    fn scene_desc() -> SceneDesc {
        SceneDesc {
            gravity: Vec3::new(0.0, -9.81, 0.0),
            worker_threads: 0,
            solver: Solver::Pgs,
            broad_phase: BroadPhase::Pabp,
            enhanced_determinism: false,
            ccd: false,
            scratch_blocks: 0,
        }
    }

    #[test]
    fn scene_round_trips_gravity() {
        let physics = Physics::acquire(TOLERANCES).unwrap();
        let mut scene = Scene::new(physics, &scene_desc()).unwrap();
        assert_eq!(scene.gravity(), Vec3::new(0.0, -9.81, 0.0));
        scene.set_gravity(Vec3::Z);
        assert_eq!(scene.gravity(), Vec3::Z);
        scene.step(1.0 / 60.0).unwrap();
        assert_eq!(scene.rigid_actor_count(), 0);
    }

    #[test]
    fn invalid_step_is_rejected() {
        let physics = Physics::acquire(TOLERANCES).unwrap();
        let mut scene = Scene::new(physics, &scene_desc()).unwrap();
        assert_eq!(scene.step(0.0), Err(BackendError::InvalidArgument));
        assert_eq!(scene.step(f32::NAN), Err(BackendError::InvalidArgument));
    }

    #[test]
    fn non_finite_gravity_is_rejected() {
        let physics = Physics::acquire(TOLERANCES).unwrap();
        let desc = SceneDesc {
            gravity: Vec3::NAN,
            ..scene_desc()
        };
        assert_eq!(
            Scene::new(physics, &desc).unwrap_err(),
            BackendError::InvalidArgument
        );
    }

    #[test]
    fn c_buffer_conversion_stops_at_nul() {
        let mut buf = [0 as std::ffi::c_char; 8];
        for (dst, src) in buf.iter_mut().zip(b"abc") {
            *dst = *src as std::ffi::c_char;
        }
        assert_eq!(c_buf_to_string(&buf), "abc");
    }
}
