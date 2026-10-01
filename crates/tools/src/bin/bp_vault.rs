//! bp-vault: list the collections of every attribute vault (type 0x1c) in a bundle, and optionally
//! dump the packed layout bytes of one collection as floats.

use anyhow::{Context, Result};
use bundle::Bundle;

fn main() -> Result<()> {
    let mut args = std::env::args().skip(1);
    let path = args.next().context("usage: bp-vault <bundle> [collection key hex] [bytes]")?;
    let key = args.next().map(|k| u64::from_str_radix(k.trim_start_matches("0x"), 16)).transpose()?;
    let bytes: usize = args.next().map(|b| b.parse()).transpose()?.unwrap_or(256);
    let data = std::fs::read(&path)?;
    let b = Bundle::parse(&data)?;
    for e in b.entries.iter().filter(|e| e.type_id == 0x1c) {
        let main = b.block(e, 0)?;
        let v = attrib_sys::Vault::parse(&main)?;
        println!("vault {:#x}: {} collections", e.id, v.collections.len());
        for c in &v.collections {
            if key.is_some_and(|k| k != c.key) {
                if key.is_none() {
                    continue;
                }
                continue;
            }
            println!("  key {:#018x} class {:#018x} parent {:#018x} layout {:?} entries {}", c.key, c.class, c.parent, c.layout, c.entries.len());
            if key.is_some() {
                for e in &c.entries {
                    println!("    entry key {:#018x} value {:#x} type {} flags {:#x} bin {:?}", e.key, e.value, e.type_index, e.flags, e.bin);
                }
                if let Some(d) = v.layout(c, bytes) {
                    for (i, w) in d.chunks_exact(4).enumerate() {
                        let f = f32::from_le_bytes(w.try_into().unwrap());
                        let u = u32::from_le_bytes(w.try_into().unwrap());
                        println!("    +{:#05x}: {:>12.5} {:#010x}", i * 4, f, u);
                    }
                }
            }
        }
    }
    Ok(())
}
