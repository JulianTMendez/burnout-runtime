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
        (Some("play"), Some(g)) => {
            let t = cam.takes.get(g.parse()?).context("no such take")?;
            println!("{} len {:.2}s", t.name, t.length);
            for i in 0..=20 {
                let p = i as f32 / 20.0;
                let s = cam.takes.sample(t, p);
                println!(
                    "  p {:.2} eye ({:7.2},{:7.2},{:7.2}) sp{} look ({:7.2},{:7.2},{:7.2}) sp{} dutch {:6.3} lens {:5.1} timescale {:5.1} shake {} amp {:.2} blend {:3.0} lag {:3.0}",
                    p, s.f(el::EYE_X), s.f(el::EYE_Y), s.f(el::EYE_Z), s.i(el::SPACE_EYE), s.f(el::LOOK_X), s.f(el::LOOK_Y), s.f(el::LOOK_Z), s.i(el::SPACE_LOOK),
                    s.f(el::DUTCH), s.f(el::LENS_LENGTH), s.f(el::TIME_SCALE), s.i(el::SHAKE_TYPE), s.f(el::SHAKE_AMPLITUDE), s.f(el::CAMERA_BLEND_AMOUNT), s.f(el::CAMERA_LAG_AMOUNT)
                );
            }
        }
        (Some("props"), Some(name)) => {
            for (i, s) in cam.group(&name).iter().enumerate() {
                let l = cam.layout_of(s.key, 16);
                let name = cam.take_of(*s).map(|t| t.name.clone()).unwrap_or_default();
                if let Some(l) = l {
                    let w = |k: usize| u32::from_le_bytes(l[k * 4..k * 4 + 4].try_into().unwrap());
                    println!("  [{i:2}] {name:<24} suitable {:#06x} props {:#06x}", w(0), w(1));
                }
            }
        }
        (Some("spaces"), Some(name)) => {
            for s in cam.group(&name) {
                if let Some(t) = cam.take_of(s) {
                    let mut eye = std::collections::BTreeSet::new();
                    let mut look = std::collections::BTreeSet::new();
                    for k in 0..t.num_intervals(0) {
                        eye.insert(t.int(el::SPACE_EYE, k));
                        look.insert(t.int(el::SPACE_LOOK, k));
                    }
                    let sub = (0..t.num_intervals(10)).any(|k| t.int(el::CONTAINS_SUBTAKE, k) != 0);
                    let blend_max = (0..t.num_keys(1)).map(|k| t.float(el::CAMERA_BLEND_AMOUNT, k)).fold(0.0f32, f32::max);
                    let lag_max = (0..t.num_keys(1)).map(|k| t.float(el::CAMERA_LAG_AMOUNT, k)).fold(0.0f32, f32::max);
                    println!("  blend max {blend_max} lag max {lag_max}");
                    println!("  {:<22} len {:>5.2} keys {:>3} eye spaces {:?} look spaces {:?} subtake {} shake {:?}", t.name, t.length, t.num_keys(0), eye, look, sub, (0..t.num_intervals(3)).map(|k| t.int(el::SHAKE_TYPE, k)).collect::<Vec<_>>());
                }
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
