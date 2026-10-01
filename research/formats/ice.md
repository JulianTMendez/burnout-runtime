# ICE camera takes (`CAMERAS.BUNDLE`)

`bp-ice <CAMERAS.BUNDLE> [guid | play GUID | group NAME | shake N | spaces NAME | props NAME]` dumps them; implemented in `crates/bp_ice`.

## Container
Two resources: type 0x41 (all takes) and an attribute vault (0x1C) with 662 collections: 565 `iceanim` (16-byte layout: suitable-for mask, shot properties, ?, take guid), 83 `shotgroup` (an array attribute of 24-byte reference specs), 7 `proceduralshot`, 5 `proceduralshake`(?) and the `cameradefaults` record. Collection keys are `lookup8(name)` with the AttribSys seed; shot groups are named by decimal strings ("428114" = shake group).

## Take resource
`{count, size, 16}` then 16-byte entries `{hash, 0, offset | 0x80000000, ...}`. A take (all little endian here): +8 guid, +12 name[32], +0x2C length (s), +0x34 twelve `{intervals u16, keys u16}` channel counts, +100 variable data = per channel `intervals-2` u16 key indices, then `intervals-1` u16 interval boundaries (/65535), then 48 element arrays, each `((bits * count + 31) >> 3) & ~3` bytes, big-endian bit order. Elements 0-27 have one value per key, 28-47 one per interval. Channels: 0 main (eye, look, dutch, tangents, lens, spaces ...), 1 blend, 2 focus, 3 shake, 4 time, 5 tag, 6 overlay, 7 letterbox, 8 fade, 9 postfx, 10 assembly, 11 shake data. Value encodings: float, unsigned, hash, or fixed point (slots below / above a default scaled over min..max).
All 565 retail takes parse with plausible counts; sampled eye paths, time-scale ramps and sub-take assemblies behave (see `bp_ice::eval`).

## Evaluation
Cubic Hermite per key element across the current interval with slopes from the neighbouring intervals weighted by interval size and scaled by the tangent elements; linear elements and hard cuts use the plain difference. Interval elements are step values. Assembly takes (channel 10) play a sub-take for a segment.
