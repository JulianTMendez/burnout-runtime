//! Burnout model resources: Model (0x2a), Renderable (0x0c), VertexDescriptor (0x0a).
//! Layout evidence and confidence labels: research/formats/model.md.
//!
//! The parsers take already-decompressed blocks and the resource's import list
//! (id + patch offset), so this crate does not depend on the bundle reader.

#[derive(Debug, thiserror::Error)]
pub enum ModelError {
    #[error("{what}: need {need} bytes at {at:#x}, block has {have}")]
    Short { what: &'static str, at: usize, need: usize, have: usize },
    #[error("unsupported renderable version {0}")]
    Version(u16),
    #[error("unsupported primitive type {0} (only 4 = triangle list is understood)")]
    Primitive(u32),
    #[error("mesh references index range outside the index buffer")]
    IndexRange,
}

/// (resource id, offset in the main block where the reference is patched)
pub type ImportRef = (u64, u32);

struct Rd<'a>(&'a [u8], &'static str);

impl Rd<'_> {
    fn u32(&self, at: usize) -> Result<u32, ModelError> {
        self.0
            .get(at..at + 4)
            .map(|b| u32::from_le_bytes(b.try_into().unwrap()))
            .ok_or(ModelError::Short { what: self.1, at, need: 4, have: self.0.len() })
    }
    fn u16(&self, at: usize) -> Result<u16, ModelError> {
        self.0
            .get(at..at + 2)
            .map(|b| u16::from_le_bytes(b.try_into().unwrap()))
            .ok_or(ModelError::Short { what: self.1, at, need: 2, have: self.0.len() })
    }
    fn f32(&self, at: usize) -> Result<f32, ModelError> {
        self.u32(at).map(f32::from_bits)
    }
}

fn import_at(imports: &[ImportRef], offset: usize) -> Option<u64> {
    imports.iter().find(|(_, o)| *o as usize == offset).map(|(id, _)| *id)
}

// ---------------------------------------------------------------- vertex descriptor

/// Semantic codes seen in retail data. Names for 1/3/6 are STRONG (positions,
/// unit-length normals and in-range UVs decode with them); the rest UNKNOWN.
pub mod semantic {
    pub const POSITION: u32 = 1;
    pub const NORMAL: u32 = 3;
    pub const UV0: u32 = 6;
}

/// Element format codes. 2 = float3 and 1 = float2 are STRONG; 5 and 8 unknown.
pub mod format {
    pub const FLOAT2: u32 = 1;
    pub const FLOAT3: u32 = 2;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VertexElement {
    pub offset: u32,
    /// Stride declared by this descriptor (see `Renderable::resolve_stride`).
    pub stride: u32,
    pub format: u32,
    pub semantic: u32,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VertexDescriptor {
    pub elements: Vec<VertexElement>,
}

impl VertexDescriptor {
    /// Main block: 4 header words (element count in word 3) then 16-byte elements
    /// { u16 stride<<8 .. packed: offset = w0>>16, stride = (w0>>8)&0xFF; format = w1; semantic = w2>>24 }.
    pub fn parse(main: &[u8]) -> Result<Self, ModelError> {
        let r = Rd(main, "vertex descriptor");
        let n = r.u32(12)? as usize;
        let mut elements = Vec::with_capacity(n.min(64));
        for i in 0..n {
            let b = 16 + i * 16;
            let w0 = r.u32(b)?;
            elements.push(VertexElement {
                offset: w0 >> 16,
                stride: (w0 >> 8) & 0xFF,
                format: r.u32(b + 4)?,
                semantic: r.u32(b + 8)? >> 24,
            });
        }
        Ok(VertexDescriptor { elements })
    }

    pub fn find(&self, semantic: u32) -> Option<&VertexElement> {
        self.elements.iter().find(|e| e.semantic == semantic)
    }

    pub fn declared_stride(&self) -> Option<u32> {
        self.elements.first().map(|e| e.stride)
    }
}

// ---------------------------------------------------------------- renderable

#[derive(Debug, Clone)]
pub struct Mesh {
    pub start_index: u32,
    pub num_vertices: u32,
    pub base_vertex: u32,
    pub triangle_count: u32,
    /// Resource id of the material (type 0x01), if imported.
    pub material: Option<u64>,
    /// Up to four vertex-descriptor ids (type 0x0a).
    pub descriptors: [Option<u64>; 4],
}

#[derive(Debug, Clone)]
pub struct Renderable {
    /// x, y, z, radius
    pub bounding_sphere: [f32; 4],
    pub meshes: Vec<Mesh>,
    pub indices: Vec<u16>,
    /// Raw vertex-buffer bytes (including trailing padding).
    pub vertex_bytes: Vec<u8>,
    /// max(base_vertex + num_vertices) over all meshes.
    pub vertex_count: u32,
}

impl Renderable {
    pub fn parse(main: &[u8], gfx: &[u8], imports: &[ImportRef]) -> Result<Self, ModelError> {
        let r = Rd(main, "renderable");
        let version = r.u16(0x10)?;
        if version != 11 {
            return Err(ModelError::Version(version));
        }
        let mesh_count = r.u16(0x12)? as usize;
        let table = r.u32(0x14)? as usize;
        let ptr_b = r.u32(0x24)? as usize;
        let ib_bytes = r.u32(ptr_b)? as usize;
        let vb_bytes = r.u32(ptr_b + 8)? as usize;
        let mut meshes = Vec::with_capacity(mesh_count);
        let mut vertex_count = 0;
        for i in 0..mesh_count {
            let m = r.u32(table + i * 4)? as usize;
            let prim = r.u32(m + 0x40)?;
            if prim != 4 {
                return Err(ModelError::Primitive(prim));
            }
            let mesh = Mesh {
                start_index: r.u32(m + 0x48)?,
                num_vertices: r.u32(m + 0x4C)?,
                base_vertex: r.u32(m + 0x50)?,
                triangle_count: r.u32(m + 0x54)?,
                material: import_at(imports, m + 0x58),
                descriptors: [0, 4, 8, 12].map(|d| import_at(imports, m + 0x68 + d)),
            };
            vertex_count = vertex_count.max(mesh.base_vertex + mesh.num_vertices);
            meshes.push(mesh);
        }
        let ib = gfx.get(..ib_bytes).ok_or(ModelError::Short {
            what: "index buffer",
            at: 0,
            need: ib_bytes,
            have: gfx.len(),
        })?;
        let vb = gfx.get(ib_bytes..ib_bytes + vb_bytes).ok_or(ModelError::Short {
            what: "vertex buffer",
            at: ib_bytes,
            need: vb_bytes,
            have: gfx.len(),
        })?;
        let indices: Vec<u16> = ib.chunks_exact(2).map(|c| u16::from_le_bytes([c[0], c[1]])).collect();
        for m in &meshes {
            let end = (m.start_index + m.triangle_count * 3) as usize;
            if end > indices.len() {
                return Err(ModelError::IndexRange);
            }
        }
        Ok(Renderable {
            bounding_sphere: [r.f32(0)?, r.f32(4)?, r.f32(8)?, r.f32(12)?],
            meshes,
            indices,
            vertex_bytes: vb.to_vec(),
            vertex_count,
        })
    }

    /// Vertex stride: the one declared stride `s` for which the buffer is
    /// `vertex_count * s` bytes plus < 128 bytes of padding. Holds for ~95 % of
    /// the retail renderables checked; the rest return None (UNKNOWN layout).
    pub fn resolve_stride(&self, declared: &[u32]) -> Option<u32> {
        let vb = self.vertex_bytes.len();
        let mut hits = declared
            .iter()
            .copied()
            .filter(|s| vb >= (self.vertex_count * s) as usize && vb - ((self.vertex_count * s) as usize) < 128);
        let first = hits.next()?;
        hits.all(|s| s == first).then_some(first)
    }

    pub fn read_f32s<const N: usize>(&self, stride: u32, vertex: u32, offset: u32) -> Option<[f32; N]> {
        let at = vertex as usize * stride as usize + offset as usize;
        let b = self.vertex_bytes.get(at..at + N * 4)?;
        let mut out = [0f32; N];
        for (o, c) in out.iter_mut().zip(b.chunks_exact(4)) {
            *o = f32::from_le_bytes(c.try_into().unwrap());
        }
        Some(out)
    }
}

// ---------------------------------------------------------------- model

/// A model is a list of renderables, one per level of detail.
#[derive(Debug, Clone)]
pub struct Model {
    /// Renderable ids in LOD order (0 = most detailed).
    pub lods: Vec<u64>,
    /// Switch distances read from the model, when present (metres, LIKELY).
    pub lod_distances: Vec<f32>,
}

impl Model {
    /// Layout (LIKELY): word0 = offset of renderable pointer array (imports patch here),
    /// word1 = offset of LOD distance floats, byte 0x10 = renderable count.
    pub fn parse(main: &[u8], imports: &[ImportRef]) -> Result<Self, ModelError> {
        let r = Rd(main, "model");
        let array = r.u32(0)? as usize;
        let dist = r.u32(4)? as usize;
        let count = *main.get(0x10).ok_or(ModelError::Short { what: "model", at: 0x10, need: 1, have: main.len() })? as usize;
        let lods = (0..count).filter_map(|i| import_at(imports, array + i * 4)).collect::<Vec<_>>();
        // Retail models with 4+ LODs put non-float words before the distances, so only
        // plausible values (finite, >= 1 m) are kept. Exact layout UNKNOWN.
        let lod_distances = (0..count.saturating_sub(1)).filter_map(|i| r.f32(dist + i * 4).ok()).filter(|d| d.is_finite() && *d >= 1.0).collect();
        Ok(Model { lods, lod_distances })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn descriptor_parses_elements() {
        let mut b = vec![];
        for w in [1u32, 0, 0, 2] {
            b.extend_from_slice(&w.to_le_bytes());
        }
        // pos @0 float3, uv @12 float2, stride 0x20
        for w in [0x0000_2000u32, 2, 0x0100_0000 | 0xFFFF00, 1] {
            b.extend_from_slice(&w.to_le_bytes());
        }
        for w in [0x000C_2000u32, 1, 0x0600_0000 | 0xFFFF00, 1] {
            b.extend_from_slice(&w.to_le_bytes());
        }
        let d = VertexDescriptor::parse(&b).unwrap();
        assert_eq!(d.declared_stride(), Some(32));
        assert_eq!(d.find(semantic::UV0).unwrap().offset, 12);
        assert_eq!(d.find(semantic::POSITION).unwrap().format, format::FLOAT3);
    }

    #[test]
    fn stride_resolution() {
        let r = Renderable {
            bounding_sphere: [0.0; 4],
            meshes: vec![],
            indices: vec![],
            vertex_bytes: vec![0; 19 * 48 + 16],
            vertex_count: 19,
        };
        assert_eq!(r.resolve_stride(&[40, 48, 52, 60]), Some(48));
        assert_eq!(r.resolve_stride(&[52]), None);
    }

    #[test]
    fn rejects_short_and_bad_version() {
        assert!(Renderable::parse(&[0; 8], &[], &[]).is_err());
        let mut m = vec![0u8; 0x40];
        m[0x10] = 9;
        assert!(matches!(Renderable::parse(&m, &[], &[]), Err(ModelError::Version(9))));
    }
}
