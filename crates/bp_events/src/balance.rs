//! `BrnAI::RaceBalancingManager` / `RaceBalancingRoute` / `RaceBalancingGraph`: the retail race
//! rubber band. Source: b5-decomp `GameSource/World/AI/RaceBalancing/` (X360 addresses in the
//! item docs). Per rival it keeps a speed-ratio curve (8 points over race progress, one row for
//! "ahead of the player" and one for "behind") and a par-time table over the rival's route nodes;
//! the target speed is the section speed at the curve's ratio, scaled by how far the race clock
//! is from the par time at the next node.
//!
//! The retail inputs this port takes from the host instead of recovering them:
//! - the rival's route nodes ([`RouteNode`]): retail builds them with the AI A* over the AI
//!   sections; the host derives them from its own lane route;
//! - `AICar` state: in range of the player, ahead of the player, distance ahead, the player's top
//!   speed ([`CarInput`]).
use glam::Vec2;
use std::sync::Arc;

/// `RaceBalancingGraph::KI_GRAPH_POINT_COUNT`.
pub const GRAPH_POINTS: usize = 8;
/// `E_SECTION_SPEED_COUNT`.
pub const SECTION_SPEED_CLASSES: usize = 5;
/// `RaceBalancingRoute::KI_MAX_TIMES`.
pub const MAX_TIMES: usize = 320;
/// `KI_MAX_RIVALS_IN_MODE`.
pub const MAX_RIVALS: usize = 7;

/// `KF_DEFAULT_SPEED`: 60 mph in m/s (flt_8300D7F8).
pub const DEFAULT_SPEED: f32 = 60.0 * 0.44704;
pub const SPEED_DIFFERENCE_MULTIPLIER: f32 = 0.1;
pub const MAX_SPEED_MULTIPLIER_IN_RANGE: f32 = 1.1;
pub const MIN_SPEED_MULTIPLIER_IN_RANGE: f32 = 0.9;
pub const MAX_SPEED_MULTIPLIER_OUT_OF_RANGE: f32 = 1.2;
pub const MIN_SPEED_MULTIPLIER_OUT_OF_RANGE: f32 = 0.8;
/// `KF_PLAYER_CRASHING_TIME_FACTOR`: the race clock runs at half rate while the player crashes.
pub const PLAYER_CRASHING_TIME_FACTOR: f32 = 0.5;
/// The ahead graph is used when the rival is more than this many metres ahead (flt_82004A18).
pub const AHEAD_GRAPH_DISTANCE: f32 = 80.0;
/// `AICar::UpdateRaceDistance` synthetic gaps when the rival and player are on different checkpoints.
pub const RACE_DISTANCE_AHEAD_GAP: f32 = 30.0;
pub const RACE_DISTANCE_BEHIND_GAP: f32 = -30.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GraphType {
    Ahead = 0,
    Behind = 1,
}

/// One rival's curves (`OpponentBalanceData`'s two 8-point graphs; the cut-off ratio is not used).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct BalanceGraph {
    pub ahead: [f32; GRAPH_POINTS],
    pub behind: [f32; GRAPH_POINTS],
}

impl BalanceGraph {
    /// `ProgressionData::GetInterpolatedAIBalanceGraph @0x82676820`: `A + (B - A) * blend`.
    /// `SetupOpponentData` passes SLOW as A and FAST as B, so blend 0 is the slow graph.
    pub fn interpolate(a: &BalanceGraph, b: &BalanceGraph, blend: f32) -> BalanceGraph {
        let mut r = BalanceGraph::default();
        for i in 0..GRAPH_POINTS {
            r.ahead[i] = a.ahead[i] + (b.ahead[i] - a.ahead[i]) * blend;
            r.behind[i] = a.behind[i] + (b.behind[i] - a.behind[i]) * blend;
        }
        r
    }

    /// `RaceBalancingGraph::ComputeSpeedRatio @0x8277B748`: linear interpolation over 8 points
    /// evenly spaced on [0, 1]; a NaN fraction takes point 0 / segment 1 like the console.
    pub fn speed_ratio(&self, graph: GraphType, fraction: f32) -> f32 {
        let row = match graph {
            GraphType::Ahead => &self.ahead,
            GraphType::Behind => &self.behind,
        };
        let segment = (fraction * 7.0) as i32; // saturating cast: NaN -> 0
        let prev = segment.clamp(0, 7) as usize;
        let next = (segment + 1).clamp(0, 7) as usize;
        let mut t = -(prev as f32).mul_add(1.0 / 7.0, -fraction) * 7.0;
        t = if t.is_nan() || t > 1.0 { 1.0 } else { t.max(0.0) };
        (row[next] - row[prev]).mul_add(t, row[prev])
    }
}

/// `AISectionsData::mafSectionMinSpeeds / mafSectionMaxSpeeds` (m/s), indexed by `AISection::muSpeed`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SectionSpeeds {
    pub min: [f32; SECTION_SPEED_CLASSES],
    pub max: [f32; SECTION_SPEED_CLASSES],
}

impl SectionSpeeds {
    /// `RaceBalancingRoute::GetAISectionSpeed @0x827697A0`: `lerp(min, max, ratio)` of the class.
    pub fn speed(&self, class: u8, ratio: f32) -> f32 {
        let c = (class as usize).min(SECTION_SPEED_CLASSES - 1);
        (self.max[c] - self.min[c]).mul_add(ratio, self.min[c])
    }
}

/// A rival route node (`BrnAI::RouteNode`): world X/Z (retail `mfX/mfY`), the speed class of the AI
/// section it sits in and the distance from it to the next checkpoint.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RouteNode {
    pub position: Vec2,
    pub speed_class: u8,
    pub distance_to_checkpoint: f32,
}

/// `RaceBalancingRoute`: the per-rival par-time model.
#[derive(Debug, Clone)]
pub struct BalanceRoute {
    times: [Vec<f32>; 2],
    pub taken_down_count: i32,
    pub current_checkpoint: i32,
    /// Distance of the route leg being timed (`mfDistance`); 0 until prepared.
    pub distance: f32,
    pub taken_down_penalty: f32,
    pub valid: bool,
}

impl BalanceRoute {
    fn new(high_penalty: bool) -> Self {
        Self { times: [Vec::new(), Vec::new()], taken_down_count: 0, current_checkpoint: 0, distance: 0.0, taken_down_penalty: if high_penalty { 20.0 } else { 5.0 }, valid: false }
    }
    pub fn time_count(&self) -> usize {
        self.times[0].len()
    }

    /// `ComputeRaceCompletionRatio @0x8277AD98`.
    pub fn completion_ratio(&self, distance_to_next_checkpoint: f32, checkpoint_count: i32) -> f32 {
        if self.distance == 0.0 {
            return 0.0;
        }
        let clamp01 = |v: f32| if v.is_nan() || v > 1.0 { 1.0 } else { v.max(0.0) };
        let leg = clamp01((self.distance - distance_to_next_checkpoint) / self.distance);
        let start = self.current_checkpoint as f32 / checkpoint_count as f32;
        let end = (self.current_checkpoint + 1) as f32 / checkpoint_count as f32;
        clamp01((end - start).mul_add(leg, start))
    }

    /// `GetTime @0x827658F0`: the par time at a node plus the take-down bias.
    pub fn time(&self, graph: GraphType, index: usize) -> Option<f32> {
        if !self.valid {
            return None;
        }
        Some(self.times[graph as usize].get(index)? + self.taken_down_count as f32 * self.taken_down_penalty)
    }

    /// `Prepare @0x82789368`: forward pass over the rival's route nodes from `position`.
    /// `route_distance` is `Route::GetDistance` (the leg's length); `None` when the route is empty.
    pub fn prepare(&mut self, position: Vec2, nodes: &[RouteNode], route_distance: f32, graph: &BalanceGraph, speeds: &SectionSpeeds, checkpoint_count: i32) {
        if nodes.is_empty() || route_distance == 0.0 {
            return;
        }
        let (mut ahead_time, mut behind_time) = match self.times[0].len() {
            0 => (0.0, 0.0),
            n => (self.times[0][n - 1], self.times[1][n - 1]),
        };
        self.distance = route_distance;
        let nodes = &nodes[..nodes.len().min(MAX_TIMES)];
        self.times = [Vec::with_capacity(nodes.len()), Vec::with_capacity(nodes.len())];
        let mut previous = position;
        for node in nodes {
            let segment = previous.distance(node.position);
            let fraction = self.completion_ratio(node.distance_to_checkpoint, checkpoint_count);
            ahead_time += segment / speeds.speed(node.speed_class, graph.speed_ratio(GraphType::Ahead, fraction));
            behind_time += segment / speeds.speed(node.speed_class, graph.speed_ratio(GraphType::Behind, fraction));
            self.times[0].push(ahead_time);
            self.times[1].push(behind_time);
            previous = node.position;
        }
        self.valid = true;
    }

    /// `Recalculate @0x82789708`: reverse pass; times become "remaining" from each node.
    pub fn recalculate(&mut self, nodes: &[RouteNode], graph: &BalanceGraph, speeds: &SectionSpeeds, checkpoint_count: i32) {
        if self.distance == 0.0 || nodes.is_empty() {
            return;
        }
        let nodes = &nodes[..nodes.len().min(MAX_TIMES)];
        let n = self.time_count();
        let mut end = [0.0f32; 2];
        for (g, e) in end.iter_mut().enumerate() {
            let graph_type = if g == 0 { GraphType::Ahead } else { GraphType::Behind };
            *e = if n > 0 { self.time(graph_type, n - 1).unwrap_or(0.0) } else { 0.0 };
        }
        self.times = [vec![0.0; nodes.len()], vec![0.0; nodes.len()]];
        let last = nodes.len() - 1;
        self.times[0][last] = end[0];
        self.times[1][last] = end[1];
        let (mut ahead_time, mut behind_time) = (end[0], end[1]);
        for i in (0..last).rev() {
            let (node, previous) = (&nodes[i + 1], &nodes[i]);
            let segment = previous.position.distance(node.position);
            let fraction = self.completion_ratio(node.distance_to_checkpoint, checkpoint_count);
            ahead_time -= segment / speeds.speed(node.speed_class, graph.speed_ratio(GraphType::Ahead, fraction));
            behind_time -= segment / speeds.speed(node.speed_class, graph.speed_ratio(GraphType::Behind, fraction));
            self.times[0][i] = ahead_time;
            self.times[1][i] = behind_time;
        }
        self.valid = true;
    }
}

/// The module-event view of the balancer (`bp_ai::module::BalanceEvents`). `on_race_start` is the
/// host's job (it builds the graphs from the catalog and calls the inherent `on_race_start`), so the
/// trait method is a no-op here.
impl bp_ai::module::BalanceEvents for RaceBalancer {
    fn on_race_start_playing(&mut self) {
        RaceBalancer::on_race_start_playing(self);
    }
    fn on_race_end(&mut self) {
        RaceBalancer::on_race_end(self);
    }
    fn is_in_race(&self) -> bool {
        self.in_race()
    }
    fn on_opponent_taken_down(&mut self, opponent: usize) {
        RaceBalancer::on_opponent_taken_down(self, opponent);
    }
    fn on_opponent_reached_checkpoint(&mut self, opponent: usize, checkpoint: i32) {
        RaceBalancer::on_opponent_reached_checkpoint(self, opponent, checkpoint);
    }
    fn on_race_start(&mut self, _params: &bp_ai::module::ModeParams) {}
}

/// What the balancer needs to know about a rival this tick (`AICar` accessors).
#[derive(Debug, Clone, Copy)]
pub struct CarInput {
    pub opponent_index: usize,
    /// `GetNextRouteNodeIndex`.
    pub next_node: usize,
    /// The route node the rival is heading for.
    pub next_node_data: Option<RouteNode>,
    /// `meCarState == E_AI_CAR_STATE_IN_RANGE`.
    pub in_range: bool,
    /// `mbIsAheadOfPlayer` / `mfDistanceAheadOfPlayer`.
    pub ahead_of_player: bool,
    pub distance_ahead_of_player: f32,
    /// `mfMaxPlayerSpeed` (boost top speed x 1.1).
    pub max_player_speed: f32,
}

/// `RaceBalancingManager`.
#[derive(Debug, Clone, Default)]
pub struct RaceBalancer {
    graphs: Vec<BalanceGraph>,
    routes: Vec<BalanceRoute>,
    race_time: f32,
    checkpoint_count: i32,
    in_race: bool,
    on_start_line: bool,
    speeds: SectionSpeeds,
}

impl RaceBalancer {
    /// `OnRaceStart @0x82789AF8`.
    pub fn on_race_start(&mut self, graphs: &[BalanceGraph], speeds: SectionSpeeds, checkpoint_count: i32, high_taken_down_penalty: bool) {
        self.graphs = graphs.iter().copied().take(MAX_RIVALS).collect();
        self.routes = self.graphs.iter().map(|_| BalanceRoute::new(high_taken_down_penalty)).collect();
        self.speeds = speeds;
        self.race_time = 0.0;
        self.checkpoint_count = checkpoint_count;
        self.in_race = true;
        self.on_start_line = true;
    }
    /// `OnRaceStartPlaying`: the grid released.
    pub fn on_race_start_playing(&mut self) {
        self.on_start_line = false;
    }
    /// `OnRaceEnd`.
    pub fn on_race_end(&mut self) {
        self.in_race = false;
        self.graphs.clear();
        self.routes.clear();
        self.checkpoint_count = 0;
    }
    pub fn in_race(&self) -> bool {
        self.in_race
    }
    pub fn race_time(&self) -> f32 {
        self.race_time
    }
    /// `Update`: the race clock (half rate while the player is crashing).
    pub fn update(&mut self, player_crashing: bool, dt: f32) {
        if self.in_race && !self.on_start_line {
            self.race_time += if player_crashing { dt * PLAYER_CRASHING_TIME_FACTOR } else { dt };
        }
    }
    pub fn route(&self, opponent: usize) -> Option<&BalanceRoute> {
        self.routes.get(opponent)
    }
    /// `UpdateOpponentRoute @0x82789C48`: (re)build the par times from the rival's route.
    pub fn update_opponent_route(&mut self, opponent: usize, position: Vec2, nodes: &[RouteNode], route_distance: f32) {
        if !self.in_race || nodes.len() <= 1 {
            return;
        }
        let (Some(route), Some(graph)) = (self.routes.get_mut(opponent), self.graphs.get(opponent)) else { return };
        if route.valid {
            route.recalculate(nodes, graph, &self.speeds, self.checkpoint_count);
        } else {
            route.prepare(position, nodes, route_distance, graph, &self.speeds, self.checkpoint_count);
        }
    }
    /// `OnOpponentReachedCheckpoint @0x82789D88`.
    pub fn on_opponent_reached_checkpoint(&mut self, opponent: usize, checkpoint: i32) {
        if let (true, Some(r)) = (self.in_race, self.routes.get_mut(opponent)) {
            r.valid = false;
            r.current_checkpoint = checkpoint + 1;
        }
    }
    /// `AIModule::OnPlayerTakedown`: the victim's par times get easier.
    pub fn on_opponent_taken_down(&mut self, opponent: usize) {
        if let (true, Some(r)) = (self.in_race, self.routes.get_mut(opponent)) {
            r.taken_down_count += 1;
        }
    }

    /// `CalculateScheduleOffset @0x82789E00`: `[ahead, behind]` seconds of par time left.
    pub fn schedule_offset(&self, car: &CarInput) -> [f32; 2] {
        let mut out = [0.0; 2];
        if let Some(route) = self.in_race.then(|| self.routes.get(car.opponent_index)).flatten() {
            for (g, o) in [GraphType::Ahead, GraphType::Behind].into_iter().zip(out.iter_mut()) {
                *o = route.time(g, car.next_node).map_or(0.0, |t| t - self.race_time);
            }
        }
        out
    }

    /// The public `ComputeTargetSpeed @sub_82794AA0` (m/s): the default when not balanced, else the
    /// graph choice (ahead when more than [`AHEAD_GRAPH_DISTANCE`] in front) and the private overload.
    pub fn target_speed(&self, car: &CarInput) -> f32 {
        let Some(route) = self.routes.get(car.opponent_index).filter(|_| self.in_race) else { return DEFAULT_SPEED };
        if car.next_node >= route.time_count() {
            return DEFAULT_SPEED;
        }
        let graph = if car.distance_ahead_of_player > AHEAD_GRAPH_DISTANCE { GraphType::Ahead } else { GraphType::Behind };
        self.target_speed_for(graph, car)
    }

    /// `ComputeParSpeed @0x82789EC0`.
    fn par_speed(&self, graph: GraphType, car: &CarInput) -> f32 {
        let (Some(g), Some(route), Some(node)) = (self.graphs.get(car.opponent_index), self.routes.get(car.opponent_index), car.next_node_data) else { return DEFAULT_SPEED };
        let fraction = route.completion_ratio(node.distance_to_checkpoint, self.checkpoint_count);
        self.speeds.speed(node.speed_class, g.speed_ratio(graph, fraction))
    }

    /// `ComputeTargetSpeed @0x827916E0` (private overload).
    pub fn target_speed_for(&self, graph: GraphType, car: &CarInput) -> f32 {
        let Some(route) = self.routes.get(car.opponent_index).filter(|_| self.in_race) else { return DEFAULT_SPEED };
        let par = self.par_speed(graph, car);
        let mut speed = par;
        if let Some(target_time) = route.time(graph, car.next_node) {
            let (lo, hi) = if car.in_range { (MIN_SPEED_MULTIPLIER_IN_RANGE, MAX_SPEED_MULTIPLIER_IN_RANGE) } else { (MIN_SPEED_MULTIPLIER_OUT_OF_RANGE, MAX_SPEED_MULTIPLIER_OUT_OF_RANGE) };
            let m = (self.race_time - target_time).mul_add(SPEED_DIFFERENCE_MULTIPLIER, 1.0);
            // fsel ladder: a NaN multiplier ends up at the maximum
            let m = if lo - m >= 0.0 { lo } else { m };
            let m = if hi - m >= 0.0 { m } else { hi };
            speed = par * m;
        }
        // an out-of-range car that is not ahead of the player runs uncapped to catch up
        if !(!car.in_range && !car.ahead_of_player) {
            speed = speed.min(car.max_player_speed);
        }
        speed
    }
}

/// Everything the host needs to run the balancer for one race (`SetupRaceBalancingManager`).
#[derive(Debug, Clone, Default)]
pub struct RaceBalanceSetup {
    /// One interpolated graph per rival, in grid order.
    pub graphs: Vec<BalanceGraph>,
    pub speeds: SectionSpeeds,
    /// `GameModeParams::GetCheckpointCount`.
    pub checkpoint_count: i32,
    /// `AIModule::mbHighTakenDownPenalty`.
    pub high_taken_down_penalty: bool,
    /// AI.DAT sections (route nodes' `AISection::muSpeed`, portals) and the nearest-section lookup.
    pub sections: Arc<Vec<bp_ai::AiSection>>,
    pub lookup: Arc<bp_ai::SectionLookup>,
}
impl PartialEq for RaceBalanceSetup {
    fn eq(&self, o: &Self) -> bool {
        self.graphs == o.graphs && self.speeds == o.speeds && self.checkpoint_count == o.checkpoint_count && self.high_taken_down_penalty == o.high_taken_down_penalty && Arc::ptr_eq(&self.sections, &o.sections)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn graph(ratio: f32) -> BalanceGraph {
        BalanceGraph { ahead: [ratio; 8], behind: [ratio; 8] }
    }
    fn speeds() -> SectionSpeeds {
        SectionSpeeds { min: [10.0; 5], max: [30.0; 5] }
    }
    fn nodes() -> Vec<RouteNode> {
        (1..=4).map(|i| RouteNode { position: Vec2::new(0.0, i as f32 * 100.0), speed_class: 0, distance_to_checkpoint: 400.0 - i as f32 * 100.0 }).collect()
    }
    fn input(next: usize) -> CarInput {
        CarInput { opponent_index: 0, next_node: next, next_node_data: nodes().get(next).copied(), in_range: true, ahead_of_player: false, distance_ahead_of_player: 0.0, max_player_speed: 100.0 }
    }
    fn balancer(ratio: f32) -> RaceBalancer {
        let mut b = RaceBalancer::default();
        b.on_race_start(&[graph(ratio)], speeds(), 1, false);
        b.on_race_start_playing();
        b.update_opponent_route(0, Vec2::ZERO, &nodes(), 400.0);
        b
    }

    #[test]
    fn graph_interpolates_between_points() {
        let g = BalanceGraph { ahead: [0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0], behind: [0.0; 8] };
        assert!((g.speed_ratio(GraphType::Ahead, 0.0) - 0.0).abs() < 1e-5);
        assert!((g.speed_ratio(GraphType::Ahead, 0.5) - 3.5).abs() < 1e-4);
        assert!((g.speed_ratio(GraphType::Ahead, 1.0) - 7.0).abs() < 1e-5);
        assert_eq!(g.speed_ratio(GraphType::Behind, 0.3), 0.0);
        assert!(g.speed_ratio(GraphType::Ahead, f32::NAN).is_finite());
    }

    #[test]
    fn interpolate_blend_zero_is_slow_one_is_fast() {
        let (slow, fast) = (graph(0.2), graph(0.8));
        assert_eq!(BalanceGraph::interpolate(&slow, &fast, 0.0), slow);
        assert!((BalanceGraph::interpolate(&slow, &fast, 1.0).ahead[3] - 0.8).abs() < 1e-6);
    }

    #[test]
    fn par_time_is_cumulative_length_over_section_speed() {
        // ratio 0.5 -> 20 m/s; 400 m -> 20 s at the last node
        let b = balancer(0.5);
        let r = b.route(0).unwrap();
        assert!(r.valid);
        assert!((r.time(GraphType::Ahead, 3).unwrap() - 20.0).abs() < 1e-3);
        assert!((r.time(GraphType::Ahead, 0).unwrap() - 5.0).abs() < 1e-3);
    }

    #[test]
    fn behind_schedule_speeds_up_ahead_slows_down_within_the_band() {
        let mut b = balancer(0.5);
        // par at node 1 is 10 s; the clock says 10 s late -> multiplier 1 + 1.0 clamped to 1.1
        b.race_time = 20.0;
        let late = b.target_speed_for(GraphType::Behind, &input(1));
        assert!((late - 20.0 * 1.1).abs() < 1e-3, "{late}");
        b.race_time = 0.0;
        let early = b.target_speed_for(GraphType::Behind, &input(1));
        assert!((early - 20.0 * 0.9).abs() < 1e-3, "{early}");
        b.race_time = 10.0;
        assert!((b.target_speed_for(GraphType::Behind, &input(1)) - 20.0).abs() < 1e-3);
    }

    #[test]
    fn out_of_range_band_is_wider_and_uncapped_when_behind() {
        let mut b = balancer(1.0);
        b.race_time = 100.0;
        let mut car = input(1);
        car.in_range = false;
        car.max_player_speed = 10.0;
        // out of range and not ahead: uncapped, 30 m/s * 1.2
        assert!((b.target_speed_for(GraphType::Behind, &car) - 36.0).abs() < 1e-3);
        // out of range but ahead of the player: capped at the player's top speed
        car.ahead_of_player = true;
        assert_eq!(b.target_speed_for(GraphType::Behind, &car), 10.0);
    }

    #[test]
    fn unbalanced_or_unprepared_rivals_get_the_default_speed() {
        let b = RaceBalancer::default();
        assert_eq!(b.target_speed(&input(0)), DEFAULT_SPEED);
        let mut b = RaceBalancer::default();
        b.on_race_start(&[graph(0.5)], speeds(), 1, false);
        assert_eq!(b.target_speed(&input(0)), DEFAULT_SPEED); // route not prepared
    }

    #[test]
    fn takedowns_and_checkpoints_adjust_the_schedule() {
        let mut b = balancer(0.5);
        b.on_opponent_taken_down(0);
        assert!((b.route(0).unwrap().time(GraphType::Ahead, 3).unwrap() - 25.0).abs() < 1e-3);
        b.on_opponent_reached_checkpoint(0, 0);
        assert!(!b.route(0).unwrap().valid);
        assert_eq!(b.route(0).unwrap().current_checkpoint, 1);
    }

    #[test]
    fn the_race_clock_halves_while_the_player_crashes_and_waits_for_the_start() {
        let mut b = RaceBalancer::default();
        b.on_race_start(&[graph(0.5)], speeds(), 1, false);
        b.update(false, 1.0);
        assert_eq!(b.race_time(), 0.0);
        b.on_race_start_playing();
        b.update(false, 1.0);
        b.update(true, 1.0);
        assert_eq!(b.race_time(), 1.5);
    }

    #[test]
    fn the_module_drives_the_balancer_through_the_events_trait() {
        use bp_ai::module::{AiModule, BalanceEvents, ManagementEvent};
        let mut b = RaceBalancer::default();
        b.on_race_start(&[graph(0.5)], speeds(), 1, false);
        assert!(!BalanceEvents::is_in_race(&b) || b.in_race());
        let mut m = AiModule::new();
        m.cars[2].opponent_index = 0;
        BalanceEvents::on_race_start_playing(&mut b);
        assert!(b.in_race());
        m.on_player_takedown(2, &mut b);
        m.on_race_car_reached_checkpoint(2, 0, 9, &mut b);
        let _ = ManagementEvent::DetachAiControl { car: 2 };
        m.on_mode_end(true, &mut b);
        assert!(!b.in_race());
    }
}
