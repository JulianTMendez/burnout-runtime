# Boost bar and boost force

Source: decomp `World/EntityModules/RaceCarEntityModule/Boost/` (`BoostStrategy`, `BoostBurnout5`), `VehiclePhysics::UpdateBoost`.

## The bar (`vehicle_sim::boost_meter`)
`BoostManager::Prepare` selects the Burnout 5 strategy; its blue mode is never entered in the shipped code, so only the red rules exist.
- **Size.** `max = segments * 10` (a segment count of 0 gives 1); `SetCarStatBoostLevel` starts the bar half full and sets the floor for a new boost to 15 % of the maximum. The car's segment count comes from the player's progression, which the viewer does not have: it uses 10 (a bar of 100, the base class default).
- **Earning**, per second while the state holds: airborne, drifting, spinning in the air (> 45 degrees), oncoming traffic, tailgating. Each add is worth 1 to 2 times its amount: 1 below `SpeedForMinEarning` mph, 2 at `SpeedForMaxEarning`. Nothing is earned while crashing. The rates come from the `boostparamsasset` collection keyed by the hash of "576013" in `WORLDVAULT.BIN` (CARBB1GT build: air 25, drift 3.8, spin 2.2, burn 5 per second; speed bonus 25 to 100 mph). Takedowns, traffic checks, near misses, slams, stunts and tailgating have no source in this build (`BoostMeter::add` takes them).
- **Spending.** While boosting the bar burns `BurnRateBoost` per second (or the car's boost-loss stat when it is non-zero). A run that began less than 1.25 s ago continues after the button is released. A new boost needs the bar above the one-chunk floor; one under way runs to empty. A crash ends it.
- Not ported: the HUD bar (the window title shows `boost [####......] 40 %`), chunk-loss events, chains.

## The boost force (`Car::step`, `vehicle_sim::boost`)
`F = mass * acceleration` along the body forward axis, applied at `(0, height offset, -half extent z)` **in the body's frame** (`AddLocalForce(force, WORLD_SPACE, position, BODY_SPACE)`): behind the centre of mass, so it pitches the car by `height offset * force`. The port passed that offset as a world point, which made the lever arm as long as the car's distance from the world origin (about 2000 m in the city) and spun the car at hundreds of rad/s: boost flung it into the air. Fixed; `boosting_far_from_the_origin_accelerates_the_car_without_spinning_it` places the car far from the origin.
