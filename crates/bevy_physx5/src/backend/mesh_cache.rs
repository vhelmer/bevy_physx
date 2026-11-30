//! Persistent storage for cooked mesh data. Native mesh streams require trusted input.

use std::fmt;
use std::sync::Arc;

use bevy::math::Vec3;
use bevy::prelude::{Reflect, ReflectDefault};

use super::{CookedMesh, MeshInfo, MeshKind, Tolerances};
use crate::{ColliderMeshKind, GpuMode, PhysicsPlugin};

const MAGIC: u32 = u32::from_le_bytes(*b"BPXM");
/// Version 2 adds height-field cell materials. Version 1 files are still read.
const VERSION: u32 = 2;
const HEADER_BYTES: usize = 32;
const CONVEX: u32 = 1;
const TRIANGLES: u32 = 2;
const HEIGHT_FIELD: u32 = 3;

/// Settings used to cook a collider for a particular PhysX scene.
#[derive(Debug, Clone, Copy, PartialEq, Reflect)]
#[reflect(Default, Debug, PartialEq)]
pub struct MeshCookingSettings {
    /// Typical object size, matching [`PhysicsPlugin::length_scale`].
    pub length_scale: f32,
    /// Typical object speed, matching [`PhysicsPlugin::speed_scale`].
    pub speed_scale: f32,
    /// Include the additional mesh data required by CUDA. CPU scenes can also use it.
    pub gpu: bool,
}

impl Default for MeshCookingSettings {
    fn default() -> Self {
        Self {
            length_scale: 1.0,
            speed_scale: 10.0,
            gpu: false,
        }
    }
}

impl From<&PhysicsPlugin> for MeshCookingSettings {
    fn from(plugin: &PhysicsPlugin) -> Self {
        Self {
            length_scale: plugin.length_scale,
            speed_scale: plugin.speed_scale,
            gpu: plugin.gpu_mode != GpuMode::Off,
        }
    }
}

impl MeshCookingSettings {
    pub(crate) fn tolerances(self) -> Tolerances {
        Tolerances {
            length: self.length_scale,
            speed: self.speed_scale,
        }
    }

    pub(crate) fn is_valid(self) -> bool {
        self.length_scale.is_finite()
            && self.length_scale > 0.0
            && self.speed_scale.is_finite()
            && self.speed_scale > 0.0
    }
}

/// An error preparing, decoding or using a cooked collider mesh.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum MeshCookingError {
    /// The length and speed scales must be finite and positive.
    InvalidSettings,
    /// PhysX initialization or cooking failed.
    CookingFailed(String),
    /// The file is damaged or uses an unsupported cache format.
    InvalidFormat,
    /// The file targets another PhysX build or platform.
    IncompatibleBuild,
    /// The scene's length or speed scale differs from the cooked mesh's.
    IncompatibleTolerances,
    /// The scene uses CUDA but the mesh was cooked with CPU data only.
    MissingGpuData,
}

impl fmt::Display for MeshCookingError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidSettings => f.write_str("mesh cooking scales must be finite and positive"),
            Self::CookingFailed(reason) => f.write_str(reason),
            Self::InvalidFormat => f.write_str("invalid or unsupported cooked collider file"),
            Self::IncompatibleBuild => {
                f.write_str("cooked collider targets a different PhysX build or platform")
            }
            Self::IncompatibleTolerances => {
                f.write_str("cooked collider scales differ from the scene's PhysX tolerances")
            }
            Self::MissingGpuData => {
                f.write_str("cooked collider lacks the mesh data required by CUDA")
            }
        }
    }
}

impl std::error::Error for MeshCookingError {}

/// Collision geometry ready to turn into a [`ColliderMesh`](crate::ColliderMesh).
///
/// Obtain it with [`ColliderMesh::cook`](crate::ColliderMesh::cook). Clones share the
/// cooked data. Encoded files are for the same PhysX build, target and cooking scales.
#[derive(Debug, Clone, PartialEq)]
pub struct CookedColliderMesh {
    data: Arc<CookedMesh>,
    settings: MeshCookingSettings,
}

impl CookedColliderMesh {
    pub(crate) fn new(data: CookedMesh, settings: MeshCookingSettings) -> Self {
        Self {
            data: Arc::new(data),
            settings,
        }
    }

    /// The collision geometry stored in this mesh.
    pub fn kind(&self) -> ColliderMeshKind {
        match &*self.data {
            CookedMesh::Convex(_) => ColliderMeshKind::ConvexHull,
            CookedMesh::Triangles(_) => ColliderMeshKind::Triangles,
            CookedMesh::HeightField { .. } => ColliderMeshKind::HeightField,
        }
    }

    /// The settings used to cook this mesh.
    pub fn settings(&self) -> MeshCookingSettings {
        self.settings
    }

    pub(crate) fn data_for(
        &self,
        tolerances: Tolerances,
        gpu: bool,
    ) -> Result<&CookedMesh, MeshCookingError> {
        if self.settings.tolerances() != tolerances {
            return Err(MeshCookingError::IncompatibleTolerances);
        }
        if gpu && !self.settings.gpu && self.kind() != ColliderMeshKind::HeightField {
            return Err(MeshCookingError::MissingGpuData);
        }
        Ok(&self.data)
    }

    /// Encodes the cooked mesh and its compatibility metadata for storage.
    pub fn to_bytes(&self) -> Vec<u8> {
        let kind = match self.kind() {
            ColliderMeshKind::ConvexHull => CONVEX,
            ColliderMeshKind::Triangles => TRIANGLES,
            ColliderMeshKind::HeightField => HEIGHT_FIELD,
        };
        let fingerprint = build_fingerprint();
        let mut bytes = Vec::new();
        write_words(
            &mut bytes,
            [
                MAGIC,
                VERSION,
                fingerprint as u32,
                (fingerprint >> 32) as u32,
                self.settings.length_scale.to_bits(),
                self.settings.speed_scale.to_bits(),
                u32::from(self.settings.gpu),
                kind,
            ],
        );
        match &*self.data {
            CookedMesh::Convex(data) | CookedMesh::Triangles(data) => bytes.extend_from_slice(data),
            CookedMesh::HeightField {
                rows,
                columns,
                heights,
                materials,
                info,
            } => {
                write_words(
                    &mut bytes,
                    [
                        *rows,
                        *columns,
                        info.scale.x.to_bits(),
                        info.scale.y.to_bits(),
                        info.scale.z.to_bits(),
                        info.offset.x.to_bits(),
                        info.offset.y.to_bits(),
                        info.offset.z.to_bits(),
                    ],
                );
                bytes.extend(heights.iter().flat_map(|height| height.to_le_bytes()));
                let count = u32::try_from(materials.len())
                    .expect("a height field has fewer cells than samples, and samples fit u32");
                bytes.extend_from_slice(&count.to_le_bytes());
                bytes.extend_from_slice(materials);
            }
        }
        bytes.extend_from_slice(&checksum(&bytes).to_le_bytes());
        bytes
    }

    /// Decodes bytes written by [`Self::to_bytes`] and checks compatibility and
    /// integrity. The resulting mesh can be inserted as a Bevy asset.
    ///
    /// # Safety
    ///
    /// The bytes must come from a trusted build pipeline that wrote them with
    /// `to_bytes`. The checksum detects accidental corruption. PhysX may trust
    /// counts, offsets and indices inside the native payload, so these checks do
    /// not make arbitrary or adversarial data safe to load.
    pub unsafe fn from_bytes(bytes: &[u8]) -> Result<Self, MeshCookingError> {
        let (body, stored_checksum) = bytes
            .split_last_chunk::<8>()
            .ok_or(MeshCookingError::InvalidFormat)?;
        let (header, payload) = body
            .split_first_chunk::<HEADER_BYTES>()
            .ok_or(MeshCookingError::InvalidFormat)?;
        let [
            magic,
            version,
            fingerprint_low,
            fingerprint_high,
            length,
            speed,
            flags,
            kind,
        ] = read_words(header).ok_or(MeshCookingError::InvalidFormat)?;
        if magic != MAGIC
            || !(1..=VERSION).contains(&version)
            || u64::from_le_bytes(*stored_checksum) != checksum(body)
        {
            return Err(MeshCookingError::InvalidFormat);
        }
        let fingerprint = (u64::from(fingerprint_high) << 32) | u64::from(fingerprint_low);
        if fingerprint != build_fingerprint() {
            return Err(MeshCookingError::IncompatibleBuild);
        }
        let settings = MeshCookingSettings {
            length_scale: f32::from_bits(length),
            speed_scale: f32::from_bits(speed),
            gpu: flags == 1,
        };
        if flags > 1 || !settings.is_valid() {
            return Err(MeshCookingError::InvalidFormat);
        }
        let data = match kind {
            CONVEX if !payload.is_empty() && u32::try_from(payload.len()).is_ok() => {
                CookedMesh::Convex(payload.to_vec())
            }
            TRIANGLES if !payload.is_empty() && u32::try_from(payload.len()).is_ok() => {
                CookedMesh::Triangles(payload.to_vec())
            }
            HEIGHT_FIELD => {
                decode_height_field(payload, version).ok_or(MeshCookingError::InvalidFormat)?
            }
            _ => return Err(MeshCookingError::InvalidFormat),
        };
        Ok(Self::new(data, settings))
    }
}

fn decode_height_field(payload: &[u8], version: u32) -> Option<CookedMesh> {
    let (header, rest) = payload.split_first_chunk::<HEADER_BYTES>()?;
    let [rows, columns, sx, sy, sz, ox, oy, oz] = read_words(header)?;
    if rows < 2 || columns < 2 {
        return None;
    }
    let sample_bytes = (rows.checked_mul(columns)? as usize).checked_mul(2)?;
    if rest.len() < sample_bytes {
        return None;
    }
    let (samples, rest) = rest.split_at(sample_bytes);
    let (samples, _) = samples.as_chunks::<2>();
    let materials = if version >= 2 {
        let (count, materials) = rest.split_first_chunk::<4>()?;
        let count = u32::from_le_bytes(*count) as usize;
        let cells = (rows as usize - 1) * (columns as usize - 1);
        if !(count == 0 || count == cells)
            || materials.len() != count
            || materials
                .iter()
                .any(|&m| u32::from(m) > bevy_physx5_sys::BPX_HEIGHT_FIELD_HOLE)
        {
            return None;
        }
        materials.to_vec()
    } else if rest.is_empty() {
        Vec::new()
    } else {
        return None;
    };
    let vector = |bits: [u32; 3]| Vec3::from_array(bits.map(f32::from_bits));
    let scale = vector([sx, sy, sz]);
    let offset = vector([ox, oy, oz]);
    if !scale.is_finite() || scale.min_element() <= 0.0 || !offset.is_finite() {
        return None;
    }
    Some(CookedMesh::HeightField {
        rows,
        columns,
        heights: samples
            .iter()
            .map(|&sample| i16::from_le_bytes(sample))
            .collect(),
        materials,
        info: MeshInfo {
            kind: MeshKind::HeightField,
            scale,
            offset,
        },
    })
}

fn write_words(bytes: &mut Vec<u8>, words: [u32; 8]) {
    bytes.extend(words.into_iter().flat_map(u32::to_le_bytes));
}

fn read_words(bytes: &[u8; HEADER_BYTES]) -> Option<[u32; 8]> {
    let chunks: &[[u8; 4]; 8] = bytes.as_chunks::<4>().0.try_into().ok()?;
    Some(chunks.map(u32::from_le_bytes))
}

fn checksum(bytes: &[u8]) -> u64 {
    // FNV-1a is stable across Rust versions and detects accidental file corruption.
    bytes.iter().fold(0xcbf29ce484222325, |hash, &byte| {
        (hash ^ u64::from(byte)).wrapping_mul(0x100000001b3)
    })
}

fn build_fingerprint() -> u64 {
    let endian = if cfg!(target_endian = "little") {
        "le"
    } else {
        "be"
    };
    checksum(
        format!(
            "{}:{}:{}:{endian}",
            bevy_physx5_sys::PHYSX_SDK_BUILD_ID.trim(),
            std::env::consts::OS,
            std::env::consts::ARCH,
        )
        .as_bytes(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ColliderMesh;

    #[test]
    fn rejects_truncated_corrupted_and_incompatible_files() {
        let bytes = ColliderMesh::height_field(2, 2, [0.0; 4], bevy::math::Vec2::ONE)
            .cook(MeshCookingSettings::default())
            .unwrap()
            .to_bytes();
        for end in 0..bytes.len() {
            // SAFETY: This is a truncated prefix of a file produced locally by the encoder.
            let result = unsafe { CookedColliderMesh::from_bytes(&bytes[..end]) };
            assert_eq!(result, Err(MeshCookingError::InvalidFormat));
        }
        let mut corrupted = bytes.clone();
        corrupted[HEADER_BYTES] ^= 1;
        // SAFETY: This is a locally encoded file with simulated storage corruption.
        let result = unsafe { CookedColliderMesh::from_bytes(&corrupted) };
        assert_eq!(result, Err(MeshCookingError::InvalidFormat));

        let mut wrong_build = bytes;
        wrong_build[8] ^= 1;
        let (body, digest) = wrong_build.split_last_chunk_mut::<8>().unwrap();
        *digest = checksum(body).to_le_bytes();
        // SAFETY: The local payload is untouched. Only the stated SDK build differs.
        let result = unsafe { CookedColliderMesh::from_bytes(&wrong_build) };
        assert_eq!(result, Err(MeshCookingError::IncompatibleBuild));
    }

    #[test]
    fn height_field_materials_round_trip_and_version_1_files_load() {
        let field = |materials: &[u16]| {
            ColliderMesh::height_field(3, 3, [0.0; 9], bevy::math::Vec2::ONE)
                .with_material_indices(materials)
                .cook(MeshCookingSettings::default())
                .unwrap()
        };
        let holey = field(&[1, ColliderMesh::HOLE, 0, 2]);
        // SAFETY: These bytes were just written by the encoder.
        let decoded = unsafe { CookedColliderMesh::from_bytes(&holey.to_bytes()) };
        assert_eq!(decoded, Ok(holey));

        // A version 1 file has no material section: drop its count and re-sign it.
        let plain = field(&[]);
        let mut bytes = plain.to_bytes();
        bytes.truncate(bytes.len() - 8 - 4);
        bytes[4..8].copy_from_slice(&1u32.to_le_bytes());
        bytes.extend_from_slice(&checksum(&bytes).to_le_bytes());
        // SAFETY: A locally encoded file, rewritten in the previous format.
        let decoded = unsafe { CookedColliderMesh::from_bytes(&bytes) };
        assert_eq!(decoded, Ok(plain));
    }

    #[test]
    fn gpu_scene_requires_gpu_mesh_data() {
        let settings = MeshCookingSettings::default();
        let source = ColliderMesh::convex_hull([Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z]);
        let cpu_mesh: ColliderMesh = source.cook(settings).unwrap().into();
        let gpu = MeshCookingSettings {
            gpu: true,
            ..settings
        };
        assert_eq!(cpu_mesh.cook(gpu), Err(MeshCookingError::MissingGpuData));
        let gpu_mesh: ColliderMesh = source.cook(gpu).unwrap().into();
        assert!(gpu_mesh.cook(settings).unwrap().settings().gpu);
    }
}
