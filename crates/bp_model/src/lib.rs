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
    /// Second texture coordinate set (float2; the lightmap UVs of lightmapped world meshes).
    pub const UV1: u32 = 7;
    /// Surface tangent (float3) on normal-mapped meshes: after the normal and before the first UV set.
    pub const TANGENT: u32 = 21;
    /// 4-byte element (format 5); LIKELY a baked vertex colour, byte order UNKNOWN.
    pub const COLOR: u32 = 0x0e;
    /// Skin weights (format 8, 4 bytes) on deformable vehicle parts; always paired with a 0x0e
    /// element that then holds the three skin point indices instead of a colour.
    pub const SKIN_WEIGHTS: u32 = 0x0f;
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
    /// Authored pane exclusion bits (RenderableMesh::mu8Flags).
    pub flags: u8,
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
                flags: *main.get(m + 0x5f).ok_or(ModelError::Short { what: "mesh flags", at: m + 0x5f, need: 1, have: main.len() })?,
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

    pub fn read_bytes4(&self, stride: u32, vertex: u32, offset: u32) -> Option<[u8; 4]> {
        let at = vertex as usize * stride as usize + offset as usize;
        self.vertex_bytes.get(at..at + 4).map(|b| b.try_into().unwrap())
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

// ---------------------------------------------------------------- vehicle graphics spec

/// One placed part of a vehicle: a model plus a row-major 4x4 transform
/// (row-vector convention: translation in the last row).
#[derive(Debug, Clone)]
pub struct Part {
    pub model: u64,
    pub matrix: [f32; 16],
}

/// Vehicle graphics spec (type 0x10006). LIKELY layout, checked on one vehicle:
///   word0 = 3 (version?)  word1 = part count  word2 = offset of part array
///   word3 = extra-part count  word4 = offset of extra-part array (12-byte entries)
///   word5 = offset of 4x4 matrices (0x40 bytes each).
/// Each slot of the part array is an import (model); its pre-patch value is the
/// matrix index. Extra entries are source ShatteredGlassPart records: { model import, body-part index,
/// glass part type (16..23) }. They replace intact windows when cracked and disappear when smashed.
#[derive(Debug, Clone)]
pub struct FracturedGlassPart {
    pub model: u64,
    pub body_part: usize,
    pub part_type: u32,
    pub matrix: [f32; 16],
}

#[derive(Debug, Clone)]
pub struct GraphicsSpec {
    pub parts: Vec<Part>,
    pub fractured_glass: Vec<FracturedGlassPart>,
}

impl GraphicsSpec {
    pub fn parse(main: &[u8], imports: &[ImportRef]) -> Result<Self, ModelError> {
        let r = Rd(main, "graphics spec");
        let count = r.u32(4)? as usize;
        let arr = r.u32(8)? as usize;
        let extra_count = r.u32(12)? as usize;
        let extra = r.u32(16)? as usize;
        let mats = r.u32(20)? as usize;
        let matrix = |idx: usize| -> Result<[f32; 16], ModelError> {
            let mut m = [0f32; 16];
            for (k, v) in m.iter_mut().enumerate() {
                *v = r.f32(mats + idx * 64 + k * 4)?;
            }
            Ok(m)
        };
        let mut parts = Vec::new();
        for i in 0..count {
            if let Some(model) = import_at(imports, arr + i * 4) {
                parts.push(Part { model, matrix: matrix(i)? });
            }
        }
        // The extra table is ShatteredGlassPart, not additional intact body geometry.
        // ARTIST RenderRaceCar draws these only for cracked (not smashed) panes, at LOD 0.
        let mut fractured_glass = Vec::new();
        for k in 0..extra_count {
            if let Some(model) = import_at(imports, extra + k * 12) {
                let idx = r.u32(extra + k * 12 + 4)? as usize;
                let part_type = r.u32(extra + k * 12 + 8)?;
                if idx < count && (16..24).contains(&part_type) {
                    fractured_glass.push(FracturedGlassPart { model, body_part: idx, part_type, matrix: matrix(idx)? });
                }
            }
        }
        Ok(GraphicsSpec { parts, fractured_glass })
    }
}

// ---------------------------------------------------------------- mesh decoding

/// One mesh decoded to plain arrays, indices rebased to start at 0.
#[derive(Debug, Clone, Default)]
pub struct DecodedMesh {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub uvs: Vec<[f32; 2]>,
    /// Second UV set per vertex ([0, 0] when the mesh has none).
    pub uvs1: Vec<[f32; 2]>,
    /// Tangent per vertex ([0, 0, 0] when the mesh has none).
    pub tangents: Vec<[f32; 3]>,
    /// Raw 4 bytes of the colour element (255,255,255,255 when the mesh has none).
    pub colors: Vec<[u8; 4]>,
    pub indices: Vec<u32>,
    /// Per-vertex skin binding of deformable vehicle parts (empty otherwise).
    pub skin: Vec<SkinVertex>,
}

/// Three skin point indices (rows of the car's skin-offset array) and the first two weights as
/// bytes; the third weight is what remains of 255. STRONG for the indices (every value is below
/// 128 and clusters per part), LIKELY for the weight encoding.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SkinVertex {
    pub index: [u8; 3],
    pub weight: [u8; 2],
}

impl SkinVertex {
    /// Normalised weights for the three indices.
    pub fn weights(&self) -> [f32; 3] {
        let w0 = self.weight[0] as f32 / 255.0;
        let w1 = self.weight[1] as f32 / 255.0;
        [w0, w1, (1.0 - w0 - w1).max(0.0)]
    }
}

fn mesh_score(r: &Renderable, m: &Mesh, stride: u32, d: &VertexDescriptor) -> f32 {
    let Some(po) = d.find(semantic::POSITION).map(|e| e.offset) else { return 0.0 };
    let no = d.find(semantic::NORMAL).map(|e| e.offset);
    let [cx, cy, cz, rad] = r.bounding_sphere;
    let mut good = 0;
    for v in m.base_vertex..m.base_vertex + m.num_vertices {
        let Some(p) = r.read_f32s::<3>(stride, v, po) else { return 0.0 };
        let inside = ((p[0] - cx).powi(2) + (p[1] - cy).powi(2) + (p[2] - cz).powi(2)).sqrt() <= rad * 1.2 + 0.01;
        let unit = no.is_none_or(|o| {
            r.read_f32s::<3>(stride, v, o).is_some_and(|n| ((n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt() - 1.0).abs() < 0.05)
        });
        good += (inside && unit) as u32;
    }
    good as f32 / m.num_vertices.max(1) as f32
}

/// Decode a mesh, choosing its vertex layout among its declared descriptors.
/// HEURISTIC: the declared strides of a mesh's four descriptor slots do not
/// always match the physical layout, so the candidate whose vertices look sane
/// (inside the bounding sphere, unit normals) with score >= 0.95 wins.
pub fn decode_mesh(
    r: &Renderable,
    m: &Mesh,
    descriptor_of: impl Fn(u64) -> Option<VertexDescriptor>,
) -> Option<DecodedMesh> {
    let (stride, d) = choose_layout(r, m, descriptor_of)?;
    decode_with_layout(r, m, stride, &d)
}

/// The stride and descriptor chosen for a mesh (see `decode_mesh`).
pub fn choose_layout(
    r: &Renderable,
    m: &Mesh,
    descriptor_of: impl Fn(u64) -> Option<VertexDescriptor>,
) -> Option<(u32, VertexDescriptor)> {
    let mut best: Option<(f32, u32, VertexDescriptor)> = None;
    for id in m.descriptors.iter().flatten() {
        let Some(d) = descriptor_of(*id) else { continue };
        let Some(stride) = d.declared_stride() else { continue };
        let sc = mesh_score(r, m, stride, &d);
        if best.as_ref().is_none_or(|(b, _, _)| sc > *b) {
            best = Some((sc, stride, d));
        }
    }
    let (sc, stride, d) = best?;
    (sc >= 0.95).then_some((stride, d))
}

fn decode_with_layout(r: &Renderable, m: &Mesh, stride: u32, d: &VertexDescriptor) -> Option<DecodedMesh> {
    let po = d.find(semantic::POSITION)?.offset;
    let no = d.find(semantic::NORMAL).map(|e| e.offset);
    let uo = d.find(semantic::UV0).map(|e| e.offset);
    let u1 = d.find(semantic::UV1).filter(|e| e.format == format::FLOAT2).map(|e| e.offset);
    let to = d.find(semantic::TANGENT).filter(|e| e.format == format::FLOAT3).map(|e| e.offset);
    let co = d.find(semantic::COLOR).filter(|e| e.format == 5).map(|e| e.offset);
    let skin_off = d.find(semantic::SKIN_WEIGHTS).filter(|e| e.format == 8).map(|e| e.offset).zip(co);
    let mut out = DecodedMesh::default();
    for v in m.base_vertex..m.base_vertex + m.num_vertices {
        out.positions.push(r.read_f32s::<3>(stride, v, po)?);
        out.normals.push(no.and_then(|o| r.read_f32s::<3>(stride, v, o)).unwrap_or([0.0, 1.0, 0.0]));
        out.uvs.push(uo.and_then(|o| r.read_f32s::<2>(stride, v, o)).unwrap_or([0.0, 0.0]));
        out.uvs1.push(u1.and_then(|o| r.read_f32s::<2>(stride, v, o)).unwrap_or([0.0, 0.0]));
        out.tangents.push(to.and_then(|o| r.read_f32s::<3>(stride, v, o)).unwrap_or([0.0, 0.0, 0.0]));
        if let Some((wo, io)) = skin_off {
            let (w, i) = (r.read_bytes4(stride, v, wo)?, r.read_bytes4(stride, v, io)?);
            out.skin.push(SkinVertex { index: [i[0], i[1], i[2]], weight: [w[0], w[1]] });
        }
        out.colors.push(co.and_then(|o| r.read_bytes4(stride, v, o)).unwrap_or([255; 4]));
    }
    for t in 0..m.triangle_count {
        let i = (m.start_index + t * 3) as usize;
        for k in 0..3 {
            let x = *r.indices.get(i + k)? as u32;
            if x < m.base_vertex || x >= m.base_vertex + m.num_vertices {
                return None;
            }
            out.indices.push(x - m.base_vertex);
        }
    }
    Some(out)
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
    fn renderable_retains_authored_pane_exclusion_flags() {
        let mut main = vec![0u8; 0x120];
        main[0x10..0x12].copy_from_slice(&11u16.to_le_bytes());
        main[0x12..0x14].copy_from_slice(&2u16.to_le_bytes());
        for (at, value) in [(0x14, 0x30u32), (0x24, 0x38), (0x30, 0x40), (0x34, 0xb0), (0x80, 4), (0xf0, 4)] {
            main[at..at+4].copy_from_slice(&value.to_le_bytes());
        }
        main[0x40+0x5f] = 0x10;
        main[0xb0+0x5f] = 0x20;
        let renderable = Renderable::parse(&main, &[], &[]).unwrap();
        assert_eq!(renderable.meshes.iter().map(|m| m.flags).collect::<Vec<_>>(), [0x10, 0x20]);
        // A smashed pane removes every flagged layer; other panes remain drawable.
        assert_eq!(renderable.meshes.iter().filter(|m| m.flags & 0x10 == 0).count(), 1);
    }

    #[test]
    fn rejects_short_and_bad_version() {
        assert!(Renderable::parse(&[0; 8], &[], &[]).is_err());
        let mut m = vec![0u8; 0x40];
        m[0x10] = 9;
        assert!(matches!(Renderable::parse(&m, &[], &[]), Err(ModelError::Version(9))));
    }
}

#[cfg(test)]
mod fractured_glass_tests {
    use super::*;
    #[test]
    fn replacement_glass_is_not_an_always_visible_body_part() {
        let mut main = vec![0u8;112];
        for (offset,value) in [(0,3u32),(4,1),(8,32),(12,1),(16,36),(20,48),(40,0),(44,17)] {
            main[offset..offset+4].copy_from_slice(&value.to_le_bytes());
        }
        for k in [0usize,5,10,15] { main[48+k*4..52+k*4].copy_from_slice(&1.0f32.to_le_bytes()); }
        let spec = GraphicsSpec::parse(&main, &[(100,32),(200,36)]).unwrap();
        assert_eq!(spec.parts.len(),1);
        assert_eq!(spec.parts[0].model,100);
        assert_eq!(spec.fractured_glass.len(),1);
        assert_eq!(spec.fractured_glass[0].model,200);
        assert_eq!(spec.fractured_glass[0].body_part,0);
        assert_eq!(spec.fractured_glass[0].part_type,17);
        assert_eq!(spec.fractured_glass[0].matrix,spec.parts[0].matrix);
    }
}
