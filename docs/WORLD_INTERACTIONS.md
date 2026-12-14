# Dynamic world interactions

Implemented from the local C++ decomp into reusable Rust systems; this is a gameplay port with explicit host adaptations, not a claim of retail parity.

## Ownership and complete pipeline

| Stage | Rust owner | Behavior |
|---|---|---|
| Authored world data | bp_world/src/props.rs | Bounds-checked original PC32 physics, placement, respawn-cell, model and fragment records; no inferred dynamic promotion of ordinary static meshes. |
| Entity lifecycle / physics | bp_runtime/src/props.rs | Authored activation, scene IDs, states, impact thresholds, impulses, movable bodies, smash fragments, budgets, streaming cleanup and saved respawn policy. |
| Trigger gameplay / progression | bp_runtime/src/interactions.rs | Oriented regions, entry gates, impact-based collectibles, jump completion, service cooldown/discovery and typed persistent identities. |
| Shared events | bp_runtime/src/lib.rs and gameplay.rs | Prop and interaction events, collision evidence, source action IDs and boost dispatch. |
| Stunt scoring | bp_events/src/modes/stunt_run.rs | Actual collectible completion enters existing Stunt Run scorer. |
| Host integration | viewer/src/world_interactions.rs, lib.rs, events.rs, android.rs | Fixed simulation tick, wheel contacts, in-place repair, refill, authored palette repaint, persistent image, dynamic draws and HUD. |
| Collision / boost | vehicle_sim/src/collision_result.rs, boost_meter.rs | Prop collision category, existing contact/damage consumers and source-backed stunt boost policy. |

The viewer uses the authored prop catalogue to suppress matching static render instances and draws the live whole/fragment transforms. Only authored prop placements become interactive; other static objects remain in the existing collision system. Simulation depends on player proximity, never camera/draw distance. Up to 5400 loaded scene IDs remain unique even with more than 16384 catalogue entries. Fifteen whole dynamic bodies and thirty fragment bodies use the source age-based recycling rules.

## Functional interactions

Movable props transfer momentum. Authored thresholds select static/leaning/physical states; breakable props remove the whole drawing/contact geometry and create authored fragment offsets/model instances. Collision, state change, first-move, break and removal emit typed events; first-move is once per activation. Ordinary props reload, Never props remain absent after saved progression, and Changed props restore their alternate physics and graphics.

Smashes and billboards require actual eligible player prop impacts; merely crossing their regions cannot collect them. Authored group IDs deduplicate progression, with source repeat-reward policy. Super jumps require the speed/direction gate, airborne wheels, then sustained landing; crashes cancel them. Completion enters shared gameplay/HUD and Stunt Run scoring. B5 source initialization zeros stunt-element boost amounts: the port preserves this instead of inventing boost from unused raw asset rates.

Gas refills boost. Repair resets existing damage/deformation in place, preserving pose and momentum and retaining road debris. Paint selects the next authored palette-2 colour, updates current and streamed meshes, and persists that selection. Services enforce entry, gear, crash/mode and paint gates and cooldowns. Junkyard eligibility/discovery emits its car-selection request; carpark discovery is recorded. The host has no junkyard car-selection menu yet.

Profile defaults to LOCALAPPDATA/BurnoutRuntime/world-profile.json on Windows; override with --world-profile or BP_WORLD_PROFILE. Android uses app-internal storage. JSON stores typed collected/discovered sets, (zone,index-within-zone) prop identities and per-vehicle paint selection; transient timers reset independently. This local image is not the original retail save binary.

## Diagnostics

RUST_LOG=viewer::world_interactions=debug logs authored type IDs, mass and MPH thresholds, oriented trigger volumes, prop lifecycle/collision events and interaction action IDs. Activation and persistence failures are logged. It does not provide a new visual collision overlay.

## Remaining limits

Collision now retains individual authored primitives and uses those for final contacts; conservative combined bounds only filter candidates. Boxes preserve local orientation and capsules use segment-to-OBB conservative advancement. The host rigid-body solver still replaces RenderWare. Ground support uses corner rays. Leaning uses a constrained joint pivot approximation; freeze is one second at rest. Stream radius is 500 m, a host policy. Full exact joint solving, authored animated rotation, special extra-COM shift, anti-herding and all fragment/race-car contact reactivation remain unsupported. Only the player currently drives prop interaction; traffic does not yet strike these props.

Junkyard car selection, custom jump cameras, county achievements, online friend challenges and retail AI service presentation are absent because the corresponding host consumers are absent. Paint eligibility uses available palettes/current deformation rather than the retail saved base-deformation/vehicle-selection profile. Broken/first-move events are available, but dedicated authored prop sounds, prop VFX and overhead-sign consumers are not yet connected; existing collision feedback receives physical hit evidence. The C++ first-move VFX/overhead-sign producer bodies are themselves explicitly incomplete.

All installed volume kinds decoded (355 boxes,34 capsules); this does not prove unobserved shapes/platforms. Decoder rejects unsupported/widened physics layouts rather than silently guessing. No Android deployment or device behavior verified in this task.

## Validation

- MSVC cargo check --workspace --all-targets --locked --offline passed (two existing unused-item warnings).
- Runtime:41 unit tests passed, including9 prop and5 interaction tests. Includes strict thresholds,100 m/s sweep, no stale whole collision after smash, physical momentum, first-move once, saved Never vs Ordinary/Changed, newborn pool refusal, oldest eviction, disabled physics,5400 scene budget and IDs above16383.
- Installed retail parser/profile checks passed:219 types,23794 distinct placements, all whole/fragment/alternate graphics bound;28 smashable types,35 joint types,184 unconditional-move types. No unsupported installed volume kinds. Saving twice and reloading preserves collectible and physical prop state.
- All8 non-Showtime bp_events integration targets passed (64 tests), including physical collectible-to-Stunt Run scoring.
- Synthetic11897-placement1000-tick debug bookkeeping benchmark:3.12s (~3.12ms/tick), stationary car/empty ground. This is not whole-renderer performance evidence.
- Full workspace suite is not green: seven Showtime failures were reproduced unchanged on the original checkout. The race HUD prompt test also fails identically on the untouched original checkout (baseline reproduction completed). Viewer suite:96 passed,1 baseline failure,1 existing ignored asset-dependent test.
- A600-tick actual installed-world headless drive completed successfully with shared runtime/physics tick and state assertions; final position and velocities were finite. This run did not hit a prop.
- A rendered installed-world smoke check after120 simulation ticks completed at250m draw distance; screenshot inspected, city/car/HUD visible. The shader cache was absent, so existing built-in lighting was used. This checks basic rendering only, not visual parity or frame-time regression.
- Rendering performance, dedicated prop sound/VFX, exact retail physics and Android device behavior remain unverified. No claims of pixel/retail parity.

## C++ source evidence
# Prop port evidence and limits

Source root: `D:/recomp/b5-decomp/src`.

* `GameSource/World/EntityModules/PropEntityModule/BrnPropEntityModule.cpp:1130-1197`: desired state from authored lean/move MPH thresholds, strict comparisons, joint requirement, special extra-COM types.
* Same file `:4903-5074`: smash from absolute normal-component car speed times 2.2369363 MPH; strict smash threshold or parts present and smash<move+0.1; 32-item unique break set; typed broken and VFX events.
* Same file `:4755-4895`: player-only progression when not moved/not crashing and enabled; ordinary respawns do not record; saved key is zone and index within zone.
* Same file `:1826-1976` and `:3376-3560`: remove whole geometry/contact generation, fragment transforms inherit prop orientation and authored part offset; retire whole rigid body and create independent parts.
* Same file `:3189-3271`: 15 whole slots, 30 part slots; first-free allocation; oldest residence >=0.01s; ties choose later slot; refuse newborn recycling.
* `BrnPropZoneManager.cpp:1695-1794`: first movement any absolute linear velocity component>0.5m/s; once flag; sound location is previous pose. First-move VFX and overhead-sign event producers are explicitly missing in this C++ body.
* `GameSource/Physics/PropManager/BrnPropManager.cpp:7881-8050`: mass/inertia from authored type; inertia scale3; drag linear0.004/angular0.005; actual linear clamp27 and angular clamp30; COM offset and separate model pose.
* `SharedClasses/Physics/Props/BrnPhysicsPropZoneData.cpp:20-39`: each cell ranges [changed,never,ordinary]. Changed uses placement alternate type; Never stays absent after saved hit; Ordinary reload restores authored placement.

Rust `props.rs` ports thresholds, state order, budgets, progression gates, one-shot movement notification, authored mass/inertia/COM/fragment offset and reload policy. `Hit` always contains collision evidence, while `progression`/`hit_before` explicitly separate persistent collectible handling.

Host adaptations are NOT exact retail physics: authored collision volumes are enclosed by decoded bounds and swept OBB contact uses the existing `vehicle_sim::dynamic_contact`; corner rays support props/fragments on triangle ground. Lean/Tilt use a clamped authored-joint pivot rotation rather than the complete RenderWare solvers. Source frozen notifications are replaced by one second at rest; stream radius defaults500m. Fragment host physics ignores prop-versus-prop contacts, matching the source's disabled prop culling pair, but does not yet handle all race-car/part contact reactivation. Animated authored rotation and specialized anti-herding are not ported. Extra-COM state identifiers are declared, but this adapter does not implement the console's special graphics-ID COM shift. These remaining differences must not be called retail parity.

Meaningful unit checks: strict threshold/equality and normal-speed gates; 100m/s swept collision and break removing whole collision/draw; Never saved absence vs Ordinary reload; newborn pool refusal and oldest eviction; dynamic mass response and exactly-once movement; authored disable-physics suppressing collision.

Installed Ultimate Box PC data verified:219 prop types,23794 distinct (zone,index,instance) placements,all23794 whole models bound,fragment and Changed alternate graphics bound,28 smashable types,35 joint types,184 unconditional-move types. Raw volume table contains355 boxes and34 capsules; no unsupported volume kinds. Original pointer to first type is0x2ca0, and decoded mass/threshold/part counts agree with original PC32 records. Catalogue count is the whole world, not loaded scene capacity: runtime assigns independent5400-entry scene slots, preventing14-bit collision identity aliasing for catalogue indices above16383. Slots release on streamout/session reset/restored persistent state.

Conservative broadphase rejects far props before descriptor cloning and OBB tests; streaming uses raw translation without normalizing transforms. Synthetic11897-placement1000-tick debug benchmark completed in3.12seconds (~3.12ms/tick), empty-ground stationary car; this measures host bookkeeping rather than real-render gameplay cost. Nine runtime prop checks passed including large-universe unique scene slots and5400 loaded budget.

# World interaction port evidence

The gameplay owner is GameState/Offences, rather than StreetData (which owns roads,
navigation and road rules). All paths below are under `D:/recomp/b5-decomp/src`.

- `SharedClasses/Trigger/BrnTriggerData.h`: X360 trigger version34, generic table
  pointer/count at0x44/0x48. Generic stride56, base id0x24, group0x2C, camera cuts
  0x30/0x32, camera types0x34/0x35, category0x36, one-way0x37.
- `SharedClasses/Trigger/BrnRegion.h` / `.cpp`: stored rotation radians, full box
  orientation RotZ*(RotY*RotX); loader retains its authored box orientation.
- `GameSource/GameState/TriggerQueryManager/BrnTriggerQueryManager.cpp:463`:
  first-frame generic-region entry dispatches services0..4 and jump7.
- `GameSource/GameState/Offences/BrnStuntManager.cpp:714` (`OnPropHit`): smash8,
  billboard12, actual prop position, strict spherical broadphase then oriented
  point containment, last hit latch. Only actual player prop-hit callbacks feed
  this port; crossing a collectible volume does not collect it.
- `Offences/StuntManager_gUI_00.cpp:132`: key = group ID else own ID; typed profile
  dedup; world stunt127, boost61; first completion58. Billboard repeats boost,
  smash/jump repeats do not. Totals count distinct authored group keys.
- `Offences/BrnStuntManager.cpp:877` (`UpdateJumps`): current speed>=40mph;
  one-way direction gate; crash cancels; all four wheels airborne at least once,
  then any grounded wheel for strictly>0.5s completes. Camera start56/name57.
- `Offences/BrnDriveThruManager.cpp:449/626/781`: shops require not showtime,
  not crashing, nonzero gear; junkyard additionally freeburn/no invite and
  (!paused||!online). Paint requires eligible car and no base deformation.
  Gas100, repair97, paint98; discovery104, cannot-paint263, must-repair264.
  Non-junkyard service countdown3s; presentation ends crossing2.1s; reentry
  below1s raises countdown to1s. Online proximity discovery<75m XZ,<5m Y.
- `Progression/BrnProfile.cpp:935/1301`: separate service-category discovered sets
  and collectible-type done sets, stable authored IDs. `BrnProfile_SaveImage.cpp`
  stores/restores those sets. Rust serializes analogous typed sets; transient
  timers/latches reset independently.

## Retail PC category attestation

The main agent read retail TRIGGERS.DAT version39. Raw categories/counts:
junkyard0/5, gas2/14, body3/11, paint4/5, carpark5/11, jump8/68,
smash9/400, billboard13/120, road-limit12/130. Category1 is inserted compared
with X360. The viewer adapter normalizes an interaction-only copy (raw>=2
subtract1, raw1 unsupported). Catalog keeps raw values for existing consumers.

## Integration boundary

Interactions emits typed service intents. The viewer owns boost refill, repair
of physics/deformation state, palette2 cyclic paint, junkyard handling and HUD.
Its prop-impact callback supplies zone+instance+position; wheel contacts supply
the jump landing state. Json profile stores collected/discovered authored IDs
and physical prop identities; caller persists paint alongside this profile.

This port does not implement county map achievements, online friend challenges,
custom jump cameras or the retail AI service presentation driver. Action IDs
identify the source consumer; no action is synthesized for junkyard/carpark.




## Placement correction after phone feedback

The initial port incorrectly subtracted the authored COM offset when drawing whole props and when locating collision bounds, hit events and fragments. Original meshes/volumes use the entity COM frame. BrnPropEntityInstance::InitialiseFromData computes placement*COM; GenerateDispatchLists passes GetWorldTransform directly to RenderPropAndCoronas/RenderModel. BreakProp transforms part offsets through that same entity matrix. Corrected all these consumers together; no guessed map offsets added. Joint pivot follows that frame too.

Regression coverage now uses a rotated nonzero COM fixture and verifies both whole/fragment draws; the installed-data profile test also checks untouched loaded prop draw positions against authored placement*COM, with nonzero offsets required. Initial static-map matching yielded zero shared prop models, so the suppression list was not the placement cause.


## Prop contact and sound correction

False side contacts came from treating the union collision envelope as the final shape. The decoder now preserves each enabled original rwcollision volume transform/shape/group/surface; final contact tests select individual oriented boxes or capsules (sphere supported; cylinder not in installed data and explicitly unsupported). All355 installed boxes have0fatness;34capsules use their authored Z axis. Empty gaps and off-corner passes do not emit prop hits.

The previous port also copied a full rigid-body collision response from the surrogate car into the real car. BrnPropManager::ProcessPotentialContact routes nonstatic/jointed contacts through dummy owner11; ApplyPropRaceCarCollisionImpulse and RaceCarPhysics::ApplyPropCollisionImpulseSum apply the separate recovered car policy:0.05 accumulated factor, no upward impulse,20percent momentum component cap,30to85MPH fade and wheel traction gate. Lean/Tilt use their separate source halfmomentum/halfpenetration response. Static nonjoint props continue blocking. Pool refusal drops the contact instead of inventing an immovable wall. TOI local contact offsets and angular contact velocities feed existing damage consumers.

Sources: GameSource/Physics/PropManager/BrnPropManager.cpp:1043,1188,2214,2930,3181; GameSource/Physics/VehicleManager/VehiclePhysics/RaceCarPhysics.cpp:1114; SharedClasses/Physics/Props and rwcollision Volume union sources. These references are local reconstructed/asm-annotated decomp bodies; fresh IDA exports were not available.

Prop sound now follows BrnCollisionStateManager E_PROP, propscrashbinlist and proptomaterialmappings from SOUND/BURNOUTGLOBALDATA.BIN. Hit resourceID chooses authored prop material; prop solver stress drives authored size thresholds, pitch and gain; it never falls back to the regular vehicle/metal crash bank. Realcar filtered impulse is separately used for physical damage. Source empty material0bins and unmapped resources stay silent. One prop hit cannot also emit generic vehicle-crash audio. Dedicated type53pole cue, mappingjoin and shared splice IDs validated against installed data. Existing phone PCM cache already contains the shared CollisionSpliceBank samples.

The car still uses the existing host OBB, not a newly recovered retail convex car hull; fragment ground support and complete joint solving retain their documented limits. No arbitrary mass reduction, EQ filter or bass/gain override was introduced.


Contact correction validation:49runtime,7world and148vehicle-simulation tests passed (2existing ignored);100viewer tests passed (1existing ignored,1previously reproduced baseline race-HUD failure explicitly filtered). Workspace/all-target compile check passed. Includes17prop tests and dedicated audio mapping/size/duplicate-routing tests. Phone deployment checked separately below.

Live validation: installed-map type53pole struck at50m/s in a60tick trace. Hit used original resource3124350848, emitted first-move, preserved prop-side sound stress6556.073Ns separately from filteredcar impulse0Ns; no crash or wreck. Overall end speed35.69m/s includes road simulation/contact effects, so it is not attributed entirely to the prop. Phone APK installed and NativeActivity rendered; live cached audio bank loaded68ordered bins,359splices,368sharedsamples without decode error. This verifies routing and sample availability, not subjective listening or exact audio mix parity.
