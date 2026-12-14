use clap::Parser;
use std::path::PathBuf;
#[derive(Parser)]
#[command(about = "Verify and render retail audio without opening the viewer")]
struct Args {
    #[arg(long)]
    game_dir: PathBuf,
    #[arg(long, default_value = "VEH_CARBB1GT_GR.BIN")]
    vehicle: String,
    #[arg(long, default_value = "build/audio-check")]
    output: PathBuf,
    /// Exact retail stream name from catalog.txt, e.g. ADAM_ANT or AFB_12_GEN.
    #[arg(long)]
    stream: Option<String>,
    /// Exercise the same live player and output device for this many seconds.
    #[arg(long, default_value_t = 0)]
    play_seconds: u32,
    /// Prepare every registered music, voice and ambience stream for Android.
    #[arg(long)]
    prepare_mobile_cache: bool,
    #[arg(long)]
    verify_vehicles: bool,
    /// Decode only the police siren loop into --output (to add it to an existing Android cache).
    #[arg(long)]
    prepare_siren: bool,
    /// Decode every NFS Most Wanted police radio line into --output; the value is the folder with your own
    /// COPSPEECH_EN.EVT/.IDX/.BIG.
    #[arg(long)]
    prepare_police_radio: Option<PathBuf>,
}
fn main() -> anyhow::Result<()> {
    let args = Args::parse();
    tracing_subscriber::fmt()
        .with_max_level(tracing::Level::INFO)
        .init();
    if args.verify_vehicles {
        viewer::audio::engine_diagnostics::render(
            &args.game_dir,
            &args.vehicle,
            &args.output.join("cache"),
            &args.output,
        )?;
        return viewer::audio::engine_diagnostics::verify_secondary(
            &args.game_dir,
            &args.vehicle,
            &args.output.join("cache"),
            &args.output,
        );
    }
    if let Some(speech) = &args.prepare_police_radio {
        let n = viewer::audio::prepare_police_radio(speech, &args.output)?;
        println!("{n} police radio lines in {}", args.output.display());
        return Ok(());
    }
    if args.prepare_siren {
        return viewer::audio::prepare_siren(&args.game_dir, &args.output);
    }
    if args.prepare_mobile_cache {
        return viewer::audio::prepare_mobile_cache(&args.game_dir, &args.vehicle, &args.output);
    }
    viewer::audio::audit(
        &args.game_dir,
        &args.vehicle,
        &args.output,
        args.stream.as_deref(),
    )?;
    if args.play_seconds > 0 {
        let mut audio = viewer::audio::Audio::new(
            &args.game_dir,
            &args.vehicle,
            viewer::audio::Options {
                cache: args.output.join("cache"),
                voice: args.stream,
                music: true,
                ..Default::default()
            },
        );
        for i in 0..args.play_seconds * 60 {
            let x = (i % 720) as f32 / 720.;
            audio.tick(
                1. / 60.,
                viewer::audio::Frame {
                    rpm: 1000. + x * 6000.,
                    throttle: if x < 0.5 { 0.8 } else { 0. },
                    skid: if x > 0.6 { 0.5 } else { 0. },
                    speed: 20.,
                    position: [2040., 0., -1060.],
                    ..Default::default()
                },
            );
            std::thread::sleep(std::time::Duration::from_millis(16));
        }
    }
    Ok(())
}
