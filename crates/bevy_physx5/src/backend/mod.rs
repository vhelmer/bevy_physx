//! Safe, owning wrappers over `bevy_physx5_sys`.
//!
//! This is the only module of the plugin crate that may contain `unsafe` code.
//! Every PhysX object is owned here, keyed by the ECS entity it represents; components
//! hold no PhysX handles (ADR 0002 and ADR 0005). Ownership also encodes the release
//! order: a [`Scene`] owns its actors and materials and keeps its [`Physics`] alive,
//! so PhysX is never shut down while a scene or one of its objects still exists.
#![allow(unsafe_code)]

use std::ffi::CStr;
use std::fmt;
use std::path::Path;
use std::ptr::{self, NonNull};
use std::sync::Arc;

use bevy::math::Vec3;
use bevy_physx5_sys as sys;

mod convert;
mod joint;
mod mesh_cache;
mod scene;

pub use mesh_cache::{CookedColliderMesh, MeshCookingError, MeshCookingSettings};
pub(crate) use scene::{
    ArticulationNode, ClothParams, DesiredArticulation, MimicError, ParticleParams, PinDesc,
    SoftBodyParams,
};

#[cfg(feature = "debug-render")]
pub use scene::DebugLine;
pub use scene::{
    ActiveBody, BodyProperties, ContactEvent, ContactPoint, CookedMesh, ForceMode, Geometry,
    MassOverride, MeshInfo, MeshKind, QueryFilterDesc, QueryHit, Ray, Scene, SceneDesc,
    ShapeCastDesc, ShapeDesc, ShapeFilter, ShapeRole, TriggerEvent,
};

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
    /// A required GPU scene could not be created.
    GpuUnavailable,
    /// Direct GPU state could not be transferred.
    GpuTransfer,
    /// PhysX cannot perform this operation in a Direct GPU scene.
    DirectGpuUnsupported,
    /// The linked SDK has no OmniPVD support.
    OmniPvdUnavailable,
    /// The process-wide PhysX instance already exists.
    OmniPvdBusy,
    /// The capture file could not be created or written.
    OmniPvdIo,
    /// The bridge returned a status code this crate does not know.
    Unknown(u32),
}

impl BackendError {
    pub(crate) fn check(status: sys::BpxStatus) -> Result<(), Self> {
        match status {
            sys::BPX_OK => Ok(()),
            sys::BPX_ERR_INVALID_ARGUMENT => Err(Self::InvalidArgument),
            sys::BPX_ERR_CREATION_FAILED => Err(Self::CreationFailed),
            sys::BPX_ERR_INCOMPATIBLE => Err(Self::Incompatible),
            sys::BPX_ERR_SIMULATION => Err(Self::Simulation),
            sys::BPX_ERR_GPU_UNAVAILABLE => Err(Self::GpuUnavailable),
            sys::BPX_ERR_GPU_TRANSFER => Err(Self::GpuTransfer),
            sys::BPX_ERR_DIRECT_GPU_UNSUPPORTED => Err(Self::DirectGpuUnsupported),
            sys::BPX_ERR_OMNI_PVD_UNAVAILABLE => Err(Self::OmniPvdUnavailable),
            sys::BPX_ERR_OMNI_PVD_BUSY => Err(Self::OmniPvdBusy),
            sys::BPX_ERR_OMNI_PVD_IO => Err(Self::OmniPvdIo),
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
            Self::GpuUnavailable => f.write_str("GPU simulation unavailable (requires the gpu feature, a working CUDA device and disabled enhanced determinism)"),
            Self::GpuTransfer => f.write_str("Direct GPU transfer failed"),
            Self::DirectGpuUnsupported => f.write_str("unsupported with Direct GPU readback"),
            Self::OmniPvdUnavailable => f.write_str("requires the omni-pvd feature and a debug, checked or profile PhysX build"),
            Self::OmniPvdBusy => f.write_str("capture must be requested by the first PhysicsPlugin in the process"),
            Self::OmniPvdIo => f.write_str("could not create or write a new capture file"),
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
    pub(crate) raw: NonNull<sys::BpxPhysics>,
    pub(crate) tolerances: Tolerances,
}

// SAFETY: the bridge documents all BpxPhysics functions as thread-safe; the handle is
// only a counted reference to process-wide state.
unsafe impl Send for Physics {}
// SAFETY: see `Send`; no method takes `&self` and mutates unsynchronized state.
unsafe impl Sync for Physics {}

impl Physics {
    /// Acquires the shared PhysX instance, creating it on first use.
    pub fn acquire(tolerances: Tolerances) -> Result<Arc<Self>, BackendError> {
        Self::acquire_using(tolerances, |desc, out| {
            // SAFETY: Both pointers are valid for the duration of the call.
            unsafe { sys::bpx_physics_acquire(desc, out) }
        })
    }

    pub(crate) fn acquire_with_omni_pvd(
        tolerances: Tolerances,
        path: &Path,
    ) -> Result<(Arc<Self>, Result<(), BackendError>), BackendError> {
        #[cfg(not(windows))]
        let mut path = {
            use std::os::unix::ffi::OsStrExt;
            path.as_os_str().as_bytes().to_vec()
        };
        #[cfg(windows)]
        let mut path: Vec<u16> = {
            use std::os::windows::ffi::OsStrExt;
            path.as_os_str().encode_wide().collect()
        };
        if path.is_empty() || path.contains(&0) {
            return Self::acquire(tolerances)
                .map(|physics| (physics, Err(BackendError::InvalidArgument)));
        }
        path.push(0);
        let mut capture = sys::BPX_OK;
        let physics = Self::acquire_using(tolerances, |desc, out| {
            // SAFETY: All pointers are valid for the duration of the call. The path
            // is NUL-terminated, with the target's native character width.
            unsafe {
                sys::bpx_physics_acquire_with_omni_pvd(
                    desc,
                    path.as_ptr().cast(),
                    out,
                    &mut capture,
                )
            }
        })?;
        Ok((physics, BackendError::check(capture)))
    }

    fn acquire_using(
        tolerances: Tolerances,
        acquire: impl FnOnce(&sys::BpxPhysicsDesc, &mut *mut sys::BpxPhysics) -> sys::BpxStatus,
    ) -> Result<Arc<Self>, BackendError> {
        let desc = sys::BpxPhysicsDesc {
            length_scale: tolerances.length,
            speed_scale: tolerances.speed,
        };
        let mut raw = ptr::null_mut();
        BackendError::check(acquire(&desc, &mut raw))?;
        let raw = NonNull::new(raw).ok_or(BackendError::CreationFailed)?;
        Ok(Arc::new(Self { raw, tolerances }))
    }

    pub(crate) fn omni_pvd_active(&self) -> bool {
        // SAFETY: This counted reference keeps the shared physics instance alive.
        unsafe { sys::bpx_physics_omni_pvd_active(self.raw.as_ptr()) }
    }

    /// Cooks the convex hull of `points`. Thread-safe; problems are also reported as
    /// PhysX errors.
    pub fn cook_convex(&self, points: &[Vec3], gpu: bool) -> Result<Vec<u8>, BackendError> {
        let points: Vec<sys::BpxVec3> = points.iter().copied().map(convert::vec3).collect();
        let count = u32::try_from(points.len()).map_err(|_| BackendError::InvalidArgument)?;
        self.cook(|out| {
            // SAFETY: `self.raw` is live; `points` has `count` elements; `out` is valid.
            unsafe { sys::bpx_cook_convex(self.raw.as_ptr(), points.as_ptr(), count, gpu, out) }
        })
    }

    /// Cooks a triangle mesh with one material index per triangle, or none if
    /// `materials` is empty, and a signed distance field if `sdf_spacing` is positive.
    /// Thread-safe; problems are also reported as PhysX errors.
    pub fn cook_triangles(
        &self,
        vertices: &[Vec3],
        triangles: &[[u32; 3]],
        materials: &[u16],
        sdf_spacing: f32,
        gpu: bool,
    ) -> Result<Vec<u8>, BackendError> {
        if !(materials.is_empty() || materials.len() == triangles.len()) {
            return Err(BackendError::InvalidArgument);
        }
        let materials = if materials.is_empty() {
            ptr::null()
        } else {
            materials.as_ptr()
        };
        let vertices: Vec<sys::BpxVec3> = vertices.iter().copied().map(convert::vec3).collect();
        let vertex_count =
            u32::try_from(vertices.len()).map_err(|_| BackendError::InvalidArgument)?;
        let triangle_count =
            u32::try_from(triangles.len()).map_err(|_| BackendError::InvalidArgument)?;
        self.cook(|out| {
            // SAFETY: `self.raw` is live; `vertices` has `vertex_count` elements,
            // `triangles` holds `3 * triangle_count` contiguous indices (`[u32; 3]` has
            // no padding) and `materials` is null or has one entry per triangle; `out`
            // is valid.
            unsafe {
                sys::bpx_cook_triangle_mesh(
                    self.raw.as_ptr(),
                    vertices.as_ptr(),
                    vertex_count,
                    triangles.as_ptr().cast(),
                    triangle_count,
                    materials,
                    sdf_spacing,
                    gpu,
                    out,
                )
            }
        })
    }

    /// Cooks the tetrahedron meshes of a soft body from a closed surface, with
    /// `resolution` simulation cells along its longest side. Thread-safe; also works
    /// without GPU support.
    pub(crate) fn cook_soft_body(
        &self,
        vertices: &[Vec3],
        triangles: &[[u32; 3]],
        resolution: u32,
    ) -> Result<Vec<u8>, BackendError> {
        let vertices: Vec<sys::BpxVec3> = vertices.iter().copied().map(convert::vec3).collect();
        let vertex_count =
            u32::try_from(vertices.len()).map_err(|_| BackendError::InvalidArgument)?;
        let triangle_count =
            u32::try_from(triangles.len()).map_err(|_| BackendError::InvalidArgument)?;
        self.cook(|out| {
            // SAFETY: `self.raw` is live; `vertices` has `vertex_count` elements and
            // `triangles` holds `3 * triangle_count` contiguous indices (`[u32; 3]` has
            // no padding); `out` is valid.
            unsafe {
                sys::bpx_cook_soft_body(
                    self.raw.as_ptr(),
                    vertices.as_ptr(),
                    vertex_count,
                    triangles.as_ptr().cast(),
                    triangle_count,
                    resolution,
                    out,
                )
            }
        })
    }

    fn cook(
        &self,
        cook: impl FnOnce(*mut sys::BpxBytes) -> sys::BpxStatus,
    ) -> Result<Vec<u8>, BackendError> {
        let mut bytes = sys::BpxBytes {
            data: ptr::null_mut(),
            len: 0,
        };
        BackendError::check(cook(&mut bytes))?;
        if bytes.data.is_null() {
            return Err(BackendError::CreationFailed);
        }
        // SAFETY: on success the bridge allocated `len` bytes at `data`; they are
        // copied and then freed exactly once.
        unsafe {
            let copy = std::slice::from_raw_parts(bytes.data, bytes.len).to_vec();
            sys::bpx_bytes_free(bytes);
            Ok(copy)
        }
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
        // SAFETY: each `Physics` owns exactly one shared instance reference;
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
#[non_exhaustive]
pub enum Solver {
    /// Projected Gauss–Seidel, the default iterative solver.
    Pgs,
    /// Temporal Gauss–Seidel, which can improve convergence for joints and large mass ratios.
    Tgs,
}

/// Broad-phase algorithm.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum BroadPhase {
    /// Parallel automatic box pruning.
    Pabp,
    /// Automatic box pruning with regions managed by PhysX.
    Abp,
    /// Sweep and prune.
    Sap,
}

#[cfg(test)]
mod tests {
    use super::*;
    use bevy::math::Vec3;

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
            gpu_mode: crate::GpuMode::Off,
            gpu_readback: crate::GpuReadback::Standard,
            enhanced_determinism: false,
            scratch_blocks: 0,
            bounce_threshold: None,
            pcm: true,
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
