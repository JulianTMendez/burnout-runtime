//! Offline proof using the exact live engine and partial Source implementations.
use super::{
    catalog::Catalog,
    codec::{write_wav, Decoder, Pcm},
    engine_mix, EngineSource, Frame, MixState, PartialSource,
};
use anyhow::Result;
use std::{path::Path, sync::Arc};

pub fn render(root: &Path, vehicle: &str, cache: &Path, output: &Path) -> Result<()> {
    let c = Catalog::load_engine(root, vehicle)?;
    let decoder = Decoder::new(cache.to_owned());
    let mut pcm = Vec::new();
    for p in &c.partials {
        pcm.push(decoder.decode(&p.bytes, "snr", 0, None)?);
    }
    std::fs::create_dir_all(output)?;
    let mut report =
        String::from("phase,rpm,throttle,accel_gain,decel_gain,loop_gain,rms,dbfs,peak\n");
    for (name, rpm, throttle, delta) in [
        ("idle", 1000., 0., 0.),
        ("low_load", 2000., 0.2, 10.),
        ("full_throttle", 6000., 1., 40.),
        ("decelerating", 4000., 0., -20.),
        ("high_coast", 6500., 0., -10.),
    ] {
        let mut mix = engine_mix(
            &c.engine,
            Frame {
                rpm,
                throttle,
                gear: 1,
                ..Default::default()
            },
            delta,
        );
        mix.accel *= 0.7;
        mix.decel *= 0.7;
        mix.loop_gain *= 0.7;
        let shared = Arc::new(MixState::new(mix));
        let mut engine = EngineSource {
            accel: super::ginsu::Player::new(c.engine.accel.clone()),
            decel: super::ginsu::Player::new(c.engine.decel.clone()),
            shared: shared.clone(),
            mix,
            count: 0,
        };
        let mut loops = c
            .partials
            .iter()
            .zip(&pcm)
            .map(|(partial, p)| PartialSource {
                pcm: p.clone(),
                partial: partial.clone(),
                shared: shared.clone(),
                pos: 0.,
                gain: 0.,
                pitch: 1.,
                target_gain: 0.,
                target_pitch: 1.,
                count: 0,
            })
            .collect::<Vec<_>>();
        let samples = (0..44100 * 3)
            .map(|_| {
                engine.next().unwrap() + loops.iter_mut().map(|p| p.next().unwrap()).sum::<f32>()
            })
            .collect::<Vec<_>>();
        let stable = &samples[44100..];
        let rms =
            (stable.iter().map(|&s| (s as f64).powi(2)).sum::<f64>() / stable.len() as f64).sqrt();
        let peak = stable.iter().map(|s| s.abs()).fold(0f32, f32::max);
        anyhow::ensure!(
            rms.is_finite() && rms > 0.00001,
            "{name} engine is silent or nonfinite"
        );
        report.push_str(&format!(
            "{name},{rpm},{throttle},{},{},{},{rms:.7},{:.2},{peak:.6}\n",
            mix.accel,
            mix.decel,
            mix.loop_gain,
            20. * rms.log10()
        ));
        write_wav(
            &output.join(format!("{name}.wav")),
            &Pcm {
                rate: 44100,
                channels: 1,
                samples: Arc::new(samples),
            },
        )?;
    }
    // Exercise a launch, upshift RPM drop, reload, lift and downshift using the
    // same Source objects continuously; no layer is recreated at a gear edge.
    let shared = Arc::new(MixState::new(super::Mix::default()));
    let mut engine = EngineSource {
        accel: super::ginsu::Player::new(c.engine.accel.clone()),
        decel: super::ginsu::Player::new(c.engine.decel.clone()),
        shared: shared.clone(),
        mix: super::Mix::default(),
        count: 0,
    };
    let mut loops = c
        .partials
        .iter()
        .zip(&pcm)
        .map(|(partial, p)| PartialSource {
            pcm: p.clone(),
            partial: partial.clone(),
            shared: shared.clone(),
            pos: 0.,
            gain: 0.,
            pitch: 1.,
            target_gain: 0.,
            target_pitch: 1.,
            count: 0,
        })
        .collect::<Vec<_>>();
    let mut previous = 1000.;
    let mut sequence = Vec::with_capacity(44100 * 8);
    for i in 0..44100 * 8 {
        if i % 735 == 0 {
            let t = i as f32 / 44100.;
            let (rpm, throttle, gear) = if t < 1. {
                (1000., 0., 1)
            } else if t < 3. {
                (1000. + (t - 1.) * 2700., 1., 1)
            } else if t < 3.25 {
                (3900., 0.05, 2)
            } else if t < 5. {
                (3900. + (t - 3.25) * 1300., 1., 2)
            } else if t < 6.5 {
                (6000. - (t - 5.) * 2400., 0., 2)
            } else {
                (4200. - (t - 6.5) * 2000., 0., 1)
            };
            let f = Frame {
                rpm,
                throttle,
                gear,
                ..Default::default()
            };
            let unity = ((rpm - 1000.) / 6000.).clamp(0., 1.);
            let normalized = 1000. + 9000. * super::cubic(c.engine.rpm_map, unity).clamp(0., 1.);
            let mut mix = engine_mix(&c.engine, f, normalized - previous);
            previous = normalized;
            mix.accel *= 0.7;
            mix.decel *= 0.7;
            mix.loop_gain *= 0.7;
            shared.store(mix);
        }
        sequence.push(super::limit_sample(
            engine.next().unwrap() + loops.iter_mut().map(|p| p.next().unwrap()).sum::<f32>(),
        ));
    }
    anyhow::ensure!(
        sequence.iter().all(|v| v.is_finite() && v.abs() <= 1.),
        "launch/shift sequence invalid"
    );
    write_wav(
        &output.join("launch-shifts-decel.wav"),
        &Pcm {
            rate: 44100,
            channels: 1,
            samples: Arc::new(sequence),
        },
    )?;
    std::fs::write(output.join("engine-levels.csv"), report)?;
    // Callback hot-path benchmark: eight independent vehicle engines and all
    // their authored loop partials, without disk/decoder work in the timed span.
    let mix = engine_mix(
        &c.engine,
        Frame {
            rpm: 5000.,
            throttle: 0.8,
            gear: 3,
            ..Default::default()
        },
        30.,
    );
    let mut vehicles = Vec::new();
    for _ in 0..8 {
        let shared = Arc::new(MixState::new(mix));
        let engine = EngineSource {
            accel: super::ginsu::Player::new(c.engine.accel.clone()),
            decel: super::ginsu::Player::new(c.engine.decel.clone()),
            shared: shared.clone(),
            mix,
            count: 0,
        };
        let loops = c
            .partials
            .iter()
            .zip(&pcm)
            .map(|(partial, p)| PartialSource {
                pcm: p.clone(),
                partial: partial.clone(),
                shared: shared.clone(),
                pos: 0.,
                gain: 0.,
                pitch: 1.,
                target_gain: 0.,
                target_pitch: 1.,
                count: 0,
            })
            .collect::<Vec<_>>();
        vehicles.push((engine, loops));
    }
    let begin = std::time::Instant::now();
    let mut checksum = 0f64;
    for _ in 0..44100 * 2 {
        for (engine, loops) in &mut vehicles {
            checksum += engine.next().unwrap() as f64;
            for p in loops {
                checksum += p.next().unwrap() as f64;
            }
        }
    }
    let seconds = begin.elapsed().as_secs_f64();
    std::hint::black_box(checksum);
    std::fs::write(output.join("engine-benchmark.txt"),format!("vehicles=8\npartials_per_vehicle={}\naudio_seconds=2\nrender_seconds={seconds:.6}\nrealtime_cpu_percent={:.3}\n",pcm.len(),seconds/2.*100.))?;
    Ok(())
}

/// Decode real secondary/collision assets and run the actual control/selection
/// methods. Independent from the engine proof, so failures identify the subsystem.
pub fn verify_secondary(root: &Path, vehicle: &str, cache: &Path, output: &Path) -> Result<()> {
    let c = Catalog::load(root, vehicle)?;
    let decoder = Decoder::new(cache.to_owned());
    let effects = super::vehicle_effects::LoadedVehicleEffects::load(&c, &decoder)?;
    anyhow::ensure!(
        c.engine.boost_bank.is_empty() || effects.boost_loop.is_some(),
        "authored boost loop failed to decode"
    );
    let mut report = String::from("SECONDARY PCM\n");
    for (name, p) in [
        ("boost-loop", effects.boost_loop),
        ("boost-stream", effects.boost_stream),
        ("speed-stream", effects.speed_stream),
        ("gear-whine", effects.gear_whine),
    ] {
        if let Some(p) = p {
            let rms = (p.samples.iter().map(|&v| (v as f64).powi(2)).sum::<f64>()
                / p.samples.len() as f64)
                .sqrt();
            anyhow::ensure!(rms > 0.00001, "{name} authored PCM silent");
            report.push_str(&format!(
                "{name}: samples={} rate={} channels={} rms={rms:.6}\n",
                p.samples.len(),
                p.rate,
                p.channels
            ));
        }
    }
    let mut controller = super::vehicle_effects::VehicleEffectsController::default();
    let mut timeline = String::from("frame,boost,stream,speed_stream,edge\n");
    for frame in 0..240 {
        let state = controller.update(1. / 60., (30..150).contains(&frame), frame >= 180, 45.);
        timeline.push_str(&format!(
            "{frame},{},{},{},{:?}\n",
            state.boost_active, state.boost_stream, state.speed_stream, state.boost_edge
        ));
    }
    std::fs::write(output.join("boost-timeline.csv"), timeline)?;
    let road = super::road::Road::load(root, &decoder)?;
    report.push_str(&format!(
        "ROAD surfaces={} loops={}\n",
        road.surfaces.len(),
        road.loops.len()
    ));
    let bank = super::collision::CollisionBank::prepare(root, &decoder)?;
    report.push_str("COLLISION SELECTION\n");
    let mut count = 0;
    for impulse in [100., 600., 2500., 5000., 12000.] {
        let input = super::collision::CollisionInput {
            impulse_ns: impulse,
            ..Default::default()
        };
        if let Some(cue) = bank.cue(&input, 0) {
            report.push_str(&format!(
                "impulse={impulse} size={:?} splice={} gain={}\n",
                cue.size, cue.splice_id, cue.gain
            ));
            let samples = cue.source().collect::<Vec<_>>();
            anyhow::ensure!(
                samples.iter().all(|s| s.is_finite()) && samples.iter().any(|s| s.abs() > 0.00001),
                "collision cue silent"
            );
            write_wav(
                &output.join(format!("impact-{impulse:.0}.wav")),
                &Pcm {
                    rate: 48000,
                    channels: 2,
                    samples: Arc::new(samples),
                },
            )?;
            count += 1;
        }
    }
    anyhow::ensure!(count > 0, "authored collision selector produced no cues");
    std::fs::write(output.join("secondary-collision-proof.txt"), report)?;
    Ok(())
}
