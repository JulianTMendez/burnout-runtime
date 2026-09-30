//! bp-skin: probe the 4-byte vertex elements of a vehicle's parts (skin index hunt).
use anyhow::{Context, Result};
use bp_model::{Model, Renderable, VertexDescriptor};
use bundle::Bundle;
use std::collections::{BTreeSet, HashMap};

fn main() -> Result<()> {
    let path = std::env::args().nth(1).context("usage: bp-skin <VEH_x_GR.BIN>")?;
    let data = std::fs::read(&path)?;
    let b = Bundle::parse(&data)?;
    let by_id: HashMap<u64, _> = b.entries.iter().map(|e| (e.id, e)).collect();
    let imports = |e: &bundle::ResourceEntry| -> Result<Vec<(u64, u32)>> { Ok(b.imports(e)?.into_iter().map(|i| (i.id, i.offset)).collect()) };
    let se = b.entries.iter().find(|e| e.type_id == 0x10006).context("no spec")?;
    let spec = bp_model::GraphicsSpec::parse(&b.block(se, 0)?, &imports(se)?)?;
    for (pi, part) in spec.parts.iter().enumerate() {
        let Some(me) = by_id.get(&part.model) else { continue };
        let model = Model::parse(&b.block(me, 0)?, &imports(me)?)?;
        let Some(re) = model.lods.first().and_then(|id| by_id.get(id)) else { continue };
        let r = Renderable::parse(&b.block(re, 0)?, &b.block(re, 1)?, &imports(re)?)?;
        for (mi, m) in r.meshes.iter().enumerate() {
            let desc = |id: u64| by_id.get(&id).filter(|e| e.type_id == 0x0a).and_then(|e| VertexDescriptor::parse(&b.block(e, 0).ok()?).ok());
            let Some((stride, d)) = bp_model::choose_layout(&r, m, desc) else { continue };
            print!("part {pi} mesh {mi} stride {stride} verts {}:", m.num_vertices);
            for e in &d.elements {
                print!(" [sem {:#x} fmt {} off {}]", e.semantic, e.format, e.offset);
            }
            println!();
            if let Some(dm) = bp_model::decode_mesh(&r, m, |id| by_id.get(&id).filter(|e| e.type_id == 0x0a).and_then(|e| VertexDescriptor::parse(&b.block(e, 0).ok()?).ok())) {
                let over = dm.skin.iter().filter(|s| s.weight[0] as u32 + s.weight[1] as u32 > 255).count();
                let max_idx = dm.skin.iter().flat_map(|s| s.index).max().unwrap_or(0);
                println!("    skin verts {} over-255 {} max index {}", dm.skin.len(), over, max_idx);
            }
            for e in d.elements.iter().filter(|e| e.format != 2 && e.format != 1 && false) {
                let mut sets: [BTreeSet<u8>; 4] = Default::default();
                for v in m.base_vertex..m.base_vertex + m.num_vertices {
                    if let Some(x) = r.read_bytes4(stride, v, e.offset) {
                        for k in 0..4 {
                            sets[k].insert(x[k]);
                        }
                    }
                }
                let show = |s: &BTreeSet<u8>| {
                    let v: Vec<_> = s.iter().take(12).collect();
                    format!("{}d {:?}", s.len(), v)
                };
                println!("    sem {:#x} fmt {}: b0 {} | b1 {} | b2 {} | b3 {}", e.semantic, e.format, show(&sets[0]), show(&sets[1]), show(&sets[2]), show(&sets[3]));
            }
        }
    }
    Ok(())
}
