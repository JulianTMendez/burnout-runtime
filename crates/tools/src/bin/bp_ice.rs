//! bp-ice: check CAMERAS.BUNDLE (ICE camera takes) and dump a take.
//! Usage: bp-ice <CAMERAS.BUNDLE> [take guid | shake <type> | group <name>]

use anyhow::{Context, Result};
use bp_ice::{el, CameraData};
use bundle::Bundle;

fn main() -> Result<()> {
    let mut args = std::env::args().skip(1);
    let path = args.next().context("usage: bp-ice <CAMERAS.BUNDLE> [guid | shake N | group NAME]")?;
    let data = std::fs::read(&path)?;
    let b = Bundle::parse(&data)?;
    let takes = b.entries.iter().find(|e| e.type_id == 0x41).context("no take resource")?;
    let vault = b.entries.iter().find(|e| e.type_id == 0x1c).context("no vault")?;
    let cam = CameraData::new(&b.block(takes, 0)?, b.block(vault, 0)?.to_vec())?;
    println!("{} takes", cam.takes.len());
    match (args.next().as_deref(), args.next()) {
        (Some("shake"), Some(n)) => {
            let t = bp_ice::shake_take(&cam, n.parse()?).context("no such shake")?;
            dump(t, true);
        }
        (Some("group"), Some(name)) => {
            for (i, s) in cam.group(&name).iter().enumerate() {
                let t = cam.take_of(*s);
                println!("  [{i}] class {:#x} key {:#x} take {:?}", s.class, s.key, t.map(|t| (t.guid, t.name.clone(), t.length)));
            }
        }
        (Some(g), None) => dump(cam.takes.get(g.parse()?).context("no such take")?, true),
        _ => {
            let mut keys = 0;
            for t in cam.takes.iter() {
                keys += t.num_keys(0);
            }
            println!("total main-channel keys {keys}");
            for t in cam.takes.iter().take(12) {
                println!("  {} {:<28} {:>6.2}s counts {:?}", t.guid, t.name, t.length, &t.counts[..4]);
            }
        }
    }
    Ok(())
}

fn dump(t: &bp_ice::Take, values: bool) {
    println!("take {} {:?} length {:.3}s counts (intervals, keys) {:?}", t.guid, t.name, t.length, t.counts);
    if !values {
        return;
    }
    for ch in 0..bp_ice::NUM_CHANNELS {
        let keys = t.num_keys(ch);
        if keys == 0 {
            continue;
        }
        println!(" channel {ch}: {keys} keys, interval params {:?}", &t.parameters(ch)[..t.parameters(ch).len().min(8)]);
    }
    for k in 0..t.num_keys(0).min(6) {
        println!(
            " main key {k}: eye ({:.2},{:.2},{:.2}) look ({:.2},{:.2},{:.2}) dutch {:.3} lens {:.1} spaces eye {} look {}",
            t.float(el::EYE_X, k), t.float(el::EYE_Y, k), t.float(el::EYE_Z, k),
            t.float(el::LOOK_X, k), t.float(el::LOOK_Y, k), t.float(el::LOOK_Z, k),
            t.float(el::DUTCH, k), t.float(el::LENS_LENGTH, k), t.int(el::SPACE_EYE, k), t.int(el::SPACE_LOOK, k)
        );
    }
    for k in 0..t.num_keys(11).min(8) {
        println!(
            " shake key {k}: quat ({:.4},{:.4},{:.4}) pos ({:.4},{:.4},{:.4})",
            t.float(el::SHAKE_QUAT_X, k), t.float(el::SHAKE_QUAT_Y, k), t.float(el::SHAKE_QUAT_Z, k),
            t.float(el::SHAKE_POS_X, k), t.float(el::SHAKE_POS_Y, k), t.float(el::SHAKE_POS_Z, k)
        );
    }
}
