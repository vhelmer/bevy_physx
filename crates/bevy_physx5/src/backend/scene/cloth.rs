//! Cloth ownership. A cloth is keyed by its entity; its pins are re-created after the
//! bodies they hold on to are re-created.

use super::*;

/// Material and solver settings of a cloth.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClothParams {
    pub mass: f32,
    pub stretch_stiffness: f32,
    pub poissons_ratio: f32,
    pub friction: f32,
    pub thickness: f32,
    pub bending_stiffness: f32,
    pub stretch_damping: f32,
    pub bending_damping: f32,
    pub linear_damping: f32,
    pub solver_iterations: u32,
    pub self_collision: bool,
}

/// Vertices of a cloth held in place: by a body, in its frame, or by the world.
#[derive(Debug, Clone, PartialEq)]
pub struct ClothPinDesc {
    pub vertices: Vec<u32>,
    pub body: Option<Entity>,
}

#[derive(Debug)]
struct NativePin {
    desc: ClothPinDesc,
    raw: Option<NonNull<sys::BpxClothPin>>,
    /// Failed to be created; not retried until the cloth changes.
    failed: bool,
}

#[derive(Debug)]
pub(super) struct NativeCloth {
    raw: NonNull<sys::BpxCloth>,
    vertex_count: u32,
    pins: Vec<NativePin>,
}

impl Scene {
    /// Creates the cloth of `entity` from world-space vertices, replacing any it had.
    /// Its pins are created by the next [`Self::reconcile_cloth_pins`].
    pub(crate) fn create_cloth(
        &mut self,
        entity: Entity,
        vertices: &[Vec3],
        triangles: &[[u32; 3]],
        params: &ClothParams,
        filter: ShapeFilter,
        pins: Vec<ClothPinDesc>,
    ) -> Result<(), BackendError> {
        self.release_cloth(entity);
        if !self.gpu_active {
            return Err(BackendError::GpuUnavailable);
        }
        let vertex_count =
            u32::try_from(vertices.len()).map_err(|_| BackendError::InvalidArgument)?;
        let triangle_count =
            u32::try_from(triangles.len()).map_err(|_| BackendError::InvalidArgument)?;
        let raw_vertices: Vec<sys::BpxVec3> = vertices.iter().map(|&v| convert::vec3(v)).collect();
        let desc = sys::BpxClothDesc {
            vertices: raw_vertices.as_ptr(),
            vertex_count,
            indices: triangles.as_ptr().cast(),
            triangle_count,
            mass: params.mass,
            stretch_stiffness: params.stretch_stiffness,
            poissons_ratio: params.poissons_ratio,
            friction: params.friction,
            thickness: params.thickness,
            bending_stiffness: params.bending_stiffness,
            stretch_damping: params.stretch_damping,
            bending_damping: params.bending_damping,
            linear_damping: params.linear_damping,
            solver_iterations: params.solver_iterations,
            self_collision: params.self_collision,
            filter: filter.raw(self.direct_gpu_active),
        };
        let mut raw = ptr::null_mut();
        // SAFETY: the scene is live and exclusively borrowed; `desc` points to arrays of
        // the stated lengths (`[u32; 3]` is three contiguous u32s), which outlive the
        // call; the out-pointer is valid.
        BackendError::check(unsafe { sys::bpx_cloth_create(self.raw.as_ptr(), &desc, &mut raw) })?;
        self.cloths.insert(
            entity,
            NativeCloth {
                raw: NonNull::new(raw).ok_or(BackendError::CreationFailed)?,
                vertex_count,
                pins: pins
                    .into_iter()
                    .map(|desc| NativePin {
                        desc,
                        raw: None,
                        failed: false,
                    })
                    .collect(),
            },
        );
        self.cloth_pins_dirty = true;
        Ok(())
    }

    /// Releases the cloth of `entity` and its pins, if it has one.
    pub(crate) fn release_cloth(&mut self, entity: Entity) {
        if let Some(cloth) = self.cloths.remove(&entity) {
            release_cloth(cloth);
        }
    }

    pub(super) fn release_all_cloths(&mut self) {
        for (_, cloth) in self.cloths.drain() {
            release_cloth(cloth);
        }
    }

    /// Releases the pins that hold on to `body`, which is about to be released. They
    /// are created again once the body exists again.
    pub(super) fn release_cloth_pins_of(&mut self, body: Entity) {
        for cloth in self.cloths.values_mut() {
            for pin in &mut cloth.pins {
                if pin.desc.body == Some(body)
                    && let Some(raw) = pin.raw.take()
                {
                    // SAFETY: the pin is live and released exactly once, before its body.
                    unsafe { sys::bpx_cloth_pin_release(raw.as_ptr()) };
                    self.cloth_pins_dirty = true;
                }
            }
        }
    }

    /// Creates the pins whose bodies exist. Returns the cloths that failed to take a
    /// pin.
    pub(crate) fn reconcile_cloth_pins(&mut self) -> Vec<(Entity, BackendError)> {
        let mut failures = Vec::new();
        if !std::mem::take(&mut self.cloth_pins_dirty) {
            return failures;
        }
        for (&entity, cloth) in &mut self.cloths {
            for pin in &mut cloth.pins {
                if pin.raw.is_some() || pin.failed {
                    continue;
                }
                let body = match pin.desc.body {
                    None => ptr::null_mut(),
                    Some(body) => match self.bodies.get(&body) {
                        Some(body) => body.raw.as_ptr(),
                        // Waits for the body to be created.
                        None => continue,
                    },
                };
                let Ok(count) = u32::try_from(pin.desc.vertices.len()) else {
                    pin.failed = true;
                    failures.push((entity, BackendError::InvalidArgument));
                    continue;
                };
                let mut raw = ptr::null_mut();
                // SAFETY: the cloth and body are live in this exclusively borrowed
                // scene; the vertex array has `count` elements; the out-pointer is valid.
                let status = unsafe {
                    sys::bpx_cloth_pin(
                        cloth.raw.as_ptr(),
                        pin.desc.vertices.as_ptr(),
                        count,
                        body,
                        &mut raw,
                    )
                };
                match BackendError::check(status)
                    .and_then(|()| NonNull::new(raw).ok_or(BackendError::CreationFailed))
                {
                    Ok(raw) => pin.raw = Some(raw),
                    Err(error) => {
                        pin.failed = true;
                        failures.push((entity, error));
                    }
                }
            }
        }
        failures
    }

    /// Copies the world-space vertex positions of the cloth of `entity` after the last
    /// step into `out`.
    pub(crate) fn read_cloth(
        &mut self,
        entity: Entity,
        out: &mut Vec<Vec3>,
    ) -> Result<(), BackendError> {
        let cloth = self
            .cloths
            .get(&entity)
            .ok_or(BackendError::InvalidArgument)?;
        let mut raw = vec![sys::BpxVec3::default(); cloth.vertex_count as usize];
        // SAFETY: the cloth is live and the scene is exclusively borrowed, so no step is
        // running; `raw` holds `vertex_count` elements.
        BackendError::check(unsafe {
            sys::bpx_cloth_read_positions(cloth.raw.as_ptr(), raw.as_mut_ptr(), cloth.vertex_count)
        })?;
        out.clear();
        out.extend(raw.iter().map(|&v| Vec3::new(v.x, v.y, v.z)));
        Ok(())
    }
}

fn release_cloth(cloth: NativeCloth) {
    // SAFETY: the cloth is live and released exactly once; the bridge releases the
    // pins it still has along with it.
    unsafe { sys::bpx_cloth_release(cloth.raw.as_ptr()) };
}
