fn main() {
    let t = bp_police::tuning::PursuitTuning::load_attributes(std::path::Path::new(r"D:\mw-gc\extracted\ATTRIBUTES.BIN")).unwrap();
    for h in &t.heats {
        println!("heat {} heavy {:?} min_support_delay {} destroy_bonus {} hide {} {} hwy {} city {}", h.heat, h.heavy_support, h.minimum_support_delay, h.destroy_cop_bonus_time, h.time_to_hide_in_zone, h.hidden_zone_time_multiplier, h.search_mode_hwy_mph, h.search_mode_city_mph);
    }
}
