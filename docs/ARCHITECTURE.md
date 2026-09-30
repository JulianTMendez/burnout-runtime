# Architecture

Clean-room runtime: the original executable is a behavioural oracle only; game files are user-supplied data; all code here is newly written. No proprietary assets or decompiler output are committed.

## Current crates
| crate | role |
|---|---|
| `platform` | config, logging, install discovery/scan, fixed-step clock. No Windows-only APIs. |
| `bundle` | read-only BundleV2 parser (header, entries, decompression, imports, endianness). |
| `renderer` | wgpu backend (currently surface + clear). |
| `app` | desktop launcher `burnout_runtime` (winit loop, deterministic fixed step). |
| `tools` | `bp-info`, `bp-bundle`; later `bp-inspect`, viewers. |

## Planned crates (created when first needed, not before)
`math`, `assets`, `bp_formats`, `bp_world`, `bp_model`, `bp_material`, `bp_texture`, `bp_vehicle`, `renderer_world`, `renderer_vehicle`, `physics`, `vehicle_sim`, `collision_bp`, `traffic`, `gameplay`, `camera`, `audio`, `ui`, `replay`. Names and responsibilities follow the project brief.

## Frame model
Variable-rate render + fixed-rate simulation (`FixedClock`). Sim rate is a placeholder (60 Hz) until measured from the original. `--fixed-dt` makes runs deterministic for replay/regression.

## Rules
- Behaviour is derived from evidence (`research/`, with CONFIRMED/STRONG/LIKELY/UNKNOWN labels), never pasted from pseudocode.
- Unexplained constants get named `const`s with provenance; exact f32 bits preserved where it matters.
- Core crates avoid x86/Windows assumptions, use explicit endian handling, and keep memory budgets in mind for Android.
- Debug visualization ships with each hard subsystem.

## Clean-room boundary
`D:\recomp` (decomp workflow) is a separate repository. Facts about formats may be recorded in `research/` after independent verification against data; its source is not copied here.
