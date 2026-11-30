//! Soft body ownership. A soft body is keyed by its entity; its pins are re-created
//! after the bodies they hold on to are re-created.

use super::*;
use pins::NativePins;

/// Material and solver settings of a soft body.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SoftBodyParams {
    pub density: f32,
    pub stiffness: f32,
    pub poissons_ratio: f32,
    pub friction: f32,
    pub damping: f32,
    pub linear_damping: f32,
    pub solver_iterations: u32,
    pub self_collision: bool,
}

#[derive(Debug)]
pub(super) struct NativeSoftBody {
    raw: NonNull<sys::BpxSoftBody>,
    vertex_count: u32,
    pins: NativePins<sys::BpxSoftBodyPin>,
}

impl Scene {
    /// Creates the soft body of `entity` from meshes cooked by
    /// [`Physics::cook_soft_body`], replacing any it had. `vertices` are the
    /// world-space points that follow it. Its pins are created by the next
    /// [`Self::reconcile_soft_body_pins`].
    pub(crate) fn create_soft_body(
        &mut self,
        entity: Entity,
        cooked: &[u8],
        vertices: &[Vec3],
        params: &SoftBodyParams,
        filter: ShapeFilter,
        pins: Vec<PinDesc>,
    ) -> Result<(), BackendError> {
        self.release_soft_body(entity);
        if !self.gpu_active {
            return Err(BackendError::GpuUnavailable);
        }
        let vertex_count =
            u32::try_from(vertices.len()).map_err(|_| BackendError::InvalidArgument)?;
        let raw_vertices: Vec<sys::BpxVec3> = vertices.iter().map(|&v| convert::vec3(v)).collect();
        let desc = sys::BpxSoftBodyDesc {
            cooked: cooked.as_ptr(),
            cooked_len: cooked.len(),
            vertices: raw_vertices.as_ptr(),
            vertex_count,
            density: params.density,
            stiffness: params.stiffness,
            poissons_ratio: params.poissons_ratio,
            friction: params.friction,
            damping: params.damping,
            linear_damping: params.linear_damping,
            solver_iterations: params.solver_iterations,
            self_collision: params.self_collision,
            filter: filter.raw(self.direct_gpu_active),
        };
        let mut raw = ptr::null_mut();
        // SAFETY: the scene is live and exclusively borrowed; `desc` points to buffers
        // of the stated lengths, which outlive the call; the out-pointer is valid.
        BackendError::check(unsafe {
            sys::bpx_soft_body_create(self.raw.as_ptr(), &desc, &mut raw)
        })?;
        self.soft_bodies.insert(
            entity,
            NativeSoftBody {
                raw: NonNull::new(raw).ok_or(BackendError::CreationFailed)?,
                vertex_count,
                pins: NativePins::new(pins),
            },
        );
        self.soft_body_pins_dirty = true;
        Ok(())
    }

    /// Releases the soft body of `entity` and its pins, if it has one.
    pub(crate) fn release_soft_body(&mut self, entity: Entity) {
        if let Some(soft_body) = self.soft_bodies.remove(&entity) {
            release_soft_body(soft_body);
        }
    }

    pub(super) fn release_all_soft_bodies(&mut self) {
        for (_, soft_body) in self.soft_bodies.drain() {
            release_soft_body(soft_body);
        }
    }

    /// Releases the soft body pins that hold on to `body`, which is about to be
    /// released.
    fn release_soft_body_pins_of(&mut self, body: Entity) {
        for soft_body in self.soft_bodies.values_mut() {
            // SAFETY: soft body pins are live and released by the matching function.
            if unsafe {
                soft_body
                    .pins
                    .release_of(body, sys::bpx_soft_body_pin_release)
            } {
                self.soft_body_pins_dirty = true;
            }
        }
    }

    /// Releases the pins of cloth and soft bodies that hold on to `body`, which is
    /// about to be released. They are created again once the body exists again.
    pub(super) fn release_pins_of(&mut self, body: Entity) {
        self.release_cloth_pins_of(body);
        self.release_soft_body_pins_of(body);
    }

    /// Notes that a body was created, so pins waiting for it may be created.
    pub(super) fn mark_pins_dirty(&mut self) {
        self.cloth_pins_dirty |= !self.cloths.is_empty();
        self.soft_body_pins_dirty |= !self.soft_bodies.is_empty();
    }

    /// Creates the soft body pins whose bodies exist. Returns the soft bodies that
    /// failed to take a pin.
    pub(crate) fn reconcile_soft_body_pins(&mut self) -> Vec<(Entity, BackendError)> {
        let mut failures = Vec::new();
        if !std::mem::take(&mut self.soft_body_pins_dirty) {
            return failures;
        }
        let poses = self.pin_poses();
        for (&entity, soft_body) in &mut self.soft_bodies {
            // SAFETY: the soft body is live in this exclusively borrowed scene, so no
            // step is running, and `bpx_soft_body_pin` creates soft body pins.
            let errors = unsafe {
                soft_body.pins.reconcile(
                    soft_body.raw,
                    &self.bodies,
                    &poses,
                    sys::bpx_soft_body_pin,
                )
            };
            failures.extend(errors.into_iter().map(|error| (entity, error)));
        }
        failures
    }

    /// Copies the world-space positions of the surface vertices of the soft body of
    /// `entity` after the last step into `out`.
    pub(crate) fn read_soft_body(
        &mut self,
        entity: Entity,
        out: &mut Vec<Vec3>,
    ) -> Result<(), BackendError> {
        let soft_body = self
            .soft_bodies
            .get(&entity)
            .ok_or(BackendError::InvalidArgument)?;
        let (soft_body, count) = (soft_body.raw, soft_body.vertex_count);
        let [raw, _] = self.readback(count as usize);
        // SAFETY: the soft body is live and the scene is exclusively borrowed, so no
        // step is running; `raw` holds `count` elements.
        BackendError::check(unsafe {
            sys::bpx_soft_body_read(soft_body.as_ptr(), raw.as_mut_ptr(), count)
        })?;
        out.clear();
        out.extend(raw.iter().map(|&v| Vec3::new(v.x, v.y, v.z)));
        Ok(())
    }
}

fn release_soft_body(soft_body: NativeSoftBody) {
    // SAFETY: the soft body is live and released exactly once; the bridge releases the
    // pins it still has along with it.
    unsafe { sys::bpx_soft_body_release(soft_body.raw.as_ptr()) };
}
