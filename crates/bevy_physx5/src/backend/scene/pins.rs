//! Pins that hold vertices of cloth or soft bodies to bodies or the world. A pin to a
//! body is released before the body and created again once the body exists again.

use super::*;

/// Vertices of a deformable held in place: by a body, in its frame, or by the world.
#[derive(Debug, Clone, PartialEq)]
pub struct PinDesc {
    pub vertices: Vec<u32>,
    pub body: Option<Entity>,
}

/// A bridge function that creates a pin on an owner of type `O`.
pub(super) type CreatePin<O, P> = unsafe extern "C" fn(
    *mut O,
    *const u32,
    u32,
    *mut sys::BpxActor,
    *const sys::BpxTransform,
    *mut *mut P,
) -> sys::BpxStatus;

impl Scene {
    /// The scratch arrays for reading `len` vectors, without clearing them.
    pub(super) fn readback(&mut self, len: usize) -> [&mut [sys::BpxVec3]; 2] {
        self.readback.each_mut().map(|buffer| {
            if buffer.len() < len {
                buffer.resize(len, sys::BpxVec3::default());
            }
            &mut buffer[..len]
        })
    }

    /// The poses pins take bodies at, where the CPU pose is stale: in Direct GPU scenes,
    /// those of the last readback. Bodies not read back yet have not moved.
    pub(super) fn pin_poses(&self) -> EntityHashMap<sys::BpxTransform> {
        if !self.direct_gpu_active {
            return EntityHashMap::default();
        }
        self.active
            .iter()
            .map(|body| (body.entity, convert::pose(body.pose)))
            .collect()
    }
}

#[derive(Debug)]
struct NativePin<P> {
    desc: PinDesc,
    raw: Option<NonNull<P>>,
    /// Failed to be created; not retried until the owner changes.
    failed: bool,
}

/// The pins of one deformable.
#[derive(Debug)]
pub(super) struct NativePins<P>(Vec<NativePin<P>>);

impl<P> NativePins<P> {
    pub(super) fn new(descs: Vec<PinDesc>) -> Self {
        Self(
            descs
                .into_iter()
                .map(|desc| NativePin {
                    desc,
                    raw: None,
                    failed: false,
                })
                .collect(),
        )
    }

    /// Releases the pins that hold on to `body`. Returns whether any was released.
    ///
    /// # Safety
    ///
    /// `release` must release a pin of type `P`, and the pins must be live.
    pub(super) unsafe fn release_of(
        &mut self,
        body: Entity,
        release: unsafe extern "C" fn(*mut P),
    ) -> bool {
        let mut released = false;
        for pin in &mut self.0 {
            if pin.desc.body == Some(body)
                && let Some(raw) = pin.raw.take()
            {
                // SAFETY: the caller guarantees that `release` matches the pin, which
                // is live and released exactly once, before its body.
                unsafe { release(raw.as_ptr()) };
                released = true;
            }
        }
        released
    }

    /// Creates the pins whose bodies exist. `poses` holds the current poses of bodies
    /// whose CPU pose is stale (Direct GPU); the others use their CPU pose. Returns the
    /// errors of the pins that failed.
    ///
    /// # Safety
    ///
    /// `owner` must be live, `create` must create a pin of type `P` on it, and no step
    /// may be running.
    pub(super) unsafe fn reconcile<O>(
        &mut self,
        owner: NonNull<O>,
        bodies: &EntityHashMap<Body>,
        poses: &EntityHashMap<sys::BpxTransform>,
        create: CreatePin<O, P>,
    ) -> Vec<BackendError> {
        let mut failures = Vec::new();
        for pin in &mut self.0 {
            if pin.raw.is_some() || pin.failed {
                continue;
            }
            let (body, pose) = match pin.desc.body {
                None => (ptr::null_mut(), ptr::null()),
                Some(entity) => match bodies.get(&entity) {
                    Some(body) => (
                        body.raw.as_ptr(),
                        poses.get(&entity).map_or(ptr::null(), ptr::from_ref),
                    ),
                    // Waits for the body to be created.
                    None => continue,
                },
            };
            let Ok(count) = u32::try_from(pin.desc.vertices.len()) else {
                pin.failed = true;
                failures.push(BackendError::InvalidArgument);
                continue;
            };
            let mut raw = ptr::null_mut();
            // SAFETY: the caller guarantees the owner is live and `create` matches it;
            // the body is live; the vertex array has `count` elements; the pose is null
            // or points into `poses`; the out-pointer is valid.
            let status = unsafe {
                create(
                    owner.as_ptr(),
                    pin.desc.vertices.as_ptr(),
                    count,
                    body,
                    pose,
                    &mut raw,
                )
            };
            match BackendError::check(status)
                .and_then(|()| NonNull::new(raw).ok_or(BackendError::CreationFailed))
            {
                Ok(raw) => pin.raw = Some(raw),
                Err(error) => {
                    pin.failed = true;
                    failures.push(error);
                }
            }
        }
        failures
    }
}
