//! The sat-nav of Burnout Paradise: the minimap and the compass, as pure geometry plus flat HUD quads.
//! Ports `BrnGui::SatNavComponent` (the zoomed car window), `BrnGui::MapTransform` (world to map), `BrnGui::SatNavRenderer`
//! (icon zoom, cull, closest off-screen marker) and `BrnGui::CompassComponent` (bearings, on and off course).
//!
//! Retail sources (`D:/recomp/b5-decomp/src/`):
//! - `GameSource/Gui/SatNav/BrnSatNavComponent.cpp`: the view distance band (:42-:48, `GetViewDistance` :180),
//!   the zoomed car window (`GetZoomedCarWorldRect` :465-:550), `SetViewParamsFromPlayerCar` (:556).
//! - `SharedClasses/Gui/SatNav/BrnMapUtils.cpp`: the map texture's world rect (:84), `SetZoomedWorldRect` (:211),
//!   `WorldToDevice` with its clamp (:238-:287), `Flatten` (:312): the map plane is world x and z.
//! - `GameSource/Gui/CustomRenderer/Renderers/BrnSatNavRenderer.cpp`: icon half extents (:84-:87), the icon zoom (:1244),
//!   the cull and the closest off-screen marker (:960-:1095), the per-frame draw (:1197).
//! - `GameSource/Gui/Flow/HUD/Components/BrnCompassComponent.cpp`: the bearings and route state (:150-:300),
//!   `SetMarkerPos` (:201), `Update` (:436).
//! - `GameSource/Gui/SatNav/BrnGuiTracker.h:61` (`KI_ROUTE_MIN_POINTS`) and `BrnGuiTracker.cpp:127` (route availability).
//!
//! Host values, not retail: the minimap's place and size (top left, clear of the touch buttons), its grid resolution and
//! colours, the next-turn rule (the 30 degree and 600 m of `bp_traffic::route::next_turn`), and the trim of route
//! points behind the car. The console draws the map from GUI texture 199 and its mask from 201; those are not loaded
//! here, so the map is a dark disc with the route and the markers drawn on it.

use bp_traffic::route::Turn;
use glam::{Vec2, Vec3};
use renderer::hud::{HudQuad, HudShape};

// ---- retail constants -----------------------------------------------------------------------------------------

/// `KF_CAR_MAX_MPH` (BrnSatNavComponent.cpp:42): the speed at which the view reaches its far end.
const CAR_MAX_MPH: f32 = 120.0;
/// `KF_MIN_VIEW_DIST` and `KF_MAX_VIEW_DIST` (BrnSatNavComponent.cpp:43-:44), world units.
const MIN_VIEW_DIST: f32 = 375.0;
const MAX_VIEW_DIST: f32 = 630.0;
/// `KAF_ZOOM_VIEW_SCALE` (BrnSatNavComponent.cpp:48), indexed by `miSatNavZoomLevel`: 0 near, 1 far.
const ZOOM_VIEW_SCALE: [f32; 2] = [1.0, 2.5];
/// `flt_82056EDC` == 1/120 (BrnSatNavComponent.cpp:478, BrnSatNavRenderer.cpp:1240).
const INV_CAR_MAX_MPH: f32 = 0.0083333338;
/// `KF_PI` as the console's literal (BrnSatNavComponent.cpp:515).
const KF_PI: f32 = 3.1415927;
/// The map texture's world rect `{minX, minZ, maxX, maxZ}` (BrnMapUtils.cpp:84, `smv4WorldRect`).
#[allow(dead_code)] // read by map_texture_uv
pub const WORLD_RECT: [f32; 4] = [
    -4375.419921875,
    -5842.419921875,
    5363.14990234375,
    3904.739990234375,
];
/// The icon zoom: `mfZoomLevel = (clamp01(mph / 120) + 1) * 700` (BrnSatNavRenderer.cpp:1244).
const ICON_ZOOM_BASE: f32 = 700.0;
/// The profile (offline event) icon half extents, the world-size pair (BrnSatNavRenderer.cpp:84 and :87). They are
/// divided by the icon zoom, which makes them minimap-local (0..1) extents.
const ICON_HALF_WIDTH: f32 = 37.5;
const ICON_HALF_HEIGHT: f32 = 55.555557;
/// `KF_ICON_CLAMP_MIN` and `KF_ICON_CLAMP_MAX` (BrnSatNavRenderer.cpp: flt_82054E68 and flt_82057F5C): the band the
/// closest off-screen marker is clamped into.
const ICON_CLAMP_MIN: f32 = 0.025;
const ICON_CLAMP_MAX: f32 = 0.97500002;
/// Route states (BrnCompassComponent.cpp:159-:160): within 22.5 degrees is on course, past 157.5 is off course.
const ON_COURSE_LIMIT: f32 = 22.5;
const OFF_COURSE_LIMIT: f32 = 157.5;
/// The destination marker's bearing is clamped to +/-120 degrees (BrnCompassComponent.cpp:164-:165).
const MARKER_BEARING_LIMIT: f32 = 120.0;
/// `KI_ROUTE_MIN_POINTS` (BrnGuiTracker.h:61): a route needs two points before it is drawn.
pub const ROUTE_MIN_POINTS: usize = 2;
/// `57.29578` (BrnCompassComponent.cpp:154, flt_82054BD8) and 2*pi (BrnCompassComponent.cpp:153).
const RADIANS_TO_DEGREES: f32 = 57.29578;
const TWO_PI: f32 = 6.2831855;

// ---- host values ----------------------------------------------------------------------------------------------

/// The next-turn rule of `bp_traffic::route::next_turn`: a vertex turns when the heading changes by more than 30
/// degrees across it, and the scan stops once it is 600 m along.
const TURN_DEGREES: f32 = 30.0;
const TURN_SCAN_METRES: f32 = 600.0;
/// The minimap: a square 0.2 screen heights high, 0.02 in from the top left. touch.rs keeps the signal and steering
/// buttons below y = 0.26 on the left and the boost button on the right, so this corner is clear of them.
const MINIMAP_SIDE: f32 = 0.2;
const MINIMAP_MARGIN: f32 = 0.02;
/// The compass strip: 0.5 screen heights wide, 0.035 high, centred along the top.
const COMPASS_WIDTH: f32 = 0.5;
const COMPASS_HEIGHT: f32 = 0.035;
const COMPASS_MARGIN: f32 = 0.02;
/// The minimap's resolution in cells along each side.
const GRID: usize = 48;

// The minimap palette: a cell holds one of these, 0 is empty.
const EMPTY: u8 = 0;
const BACKDROP: u8 = 1;
const ROUTE: u8 = 2;
const RIVAL: u8 = 3;
const CHECKPOINT: u8 = 4;
const FINISH: u8 = 5;
const PLAYER: u8 = 6;
const PALETTE: [[f32; 4]; 7] = [
    [0.0, 0.0, 0.0, 0.0],
    [0.03, 0.04, 0.06, 0.72],
    [0.25, 0.75, 1.0, 0.95],
    [0.95, 0.2, 0.2, 1.0],
    [0.9, 0.9, 0.95, 1.0],
    [1.0, 0.8, 0.1, 1.0],
    [1.0, 0.92, 0.25, 1.0],
];

// ---- small helpers -------------------------------------------------------------------------------------------

/// A clamp with the console's ordered compares: a NaN value passes through (as its `fcmpu`/`fsel` branches do).
fn clamp_ordered(v: f32, lo: f32, hi: f32) -> f32 {
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}

fn clamp01(v: f32) -> f32 {
    clamp_ordered(v, 0.0, 1.0)
}

/// The map plane of a world point: x and z (`MapTransform::Flatten`, BrnMapUtils.cpp:312).
fn flatten(p: Vec3) -> Vec2 {
    Vec2::new(p.x, p.z)
}

/// Wrap an angle in degrees into [-180, 180] (BrnCompassComponent.cpp:275-:278).
fn wrap_signed_180(mut r: f32) -> f32 {
    if !r.is_finite() {
        return r;
    }
    while r < -180.0 {
        r += 360.0;
    }
    while r > 180.0 {
        r -= 360.0;
    }
    r
}

/// Wrap an angle in degrees into [0, 360] (BrnCompassComponent.cpp:269-:272).
fn wrap_360(mut b: f32) -> f32 {
    if !b.is_finite() {
        return b;
    }
    while b < 0.0 {
        b += 360.0;
    }
    while b > 360.0 {
        b -= 360.0;
    }
    b
}

/// The forward direction on the map plane for a yaw: `RotationY(yaw) . (0, 0, 1) == (sin, cos)` in (x, z).
/// A NaN yaw is the identity, as the console's self-compare guard makes it (BrnSatNavComponent.cpp:490).
fn forward_xz(orientation: f32) -> Vec2 {
    if orientation.is_nan() {
        Vec2::new(0.0, 1.0)
    } else {
        Vec2::new(orientation.sin(), orientation.cos())
    }
}

/// The yaw of a car's forward vector, in the convention `GuiPlayerInfo::mfOrientation` uses (`forward = (sin, cos)`).
pub fn orientation_of(forward: Vec3) -> f32 {
    forward.x.atan2(forward.z)
}

/// Signed angle in degrees from `a` to `b` on the map plane: positive is a left turn, the sign of
/// `bp_traffic::route::heading_change` (its `cross(a, b).y` is `a.z * b.x - a.x * b.z`, here `a.y * b.x - a.x * b.y`).
fn signed_angle_degrees(a: Vec2, b: Vec2) -> f32 {
    (a.y * b.x - a.x * b.y).atan2(a.dot(b)).to_degrees()
}

// ---- view distance and the zoomed window ---------------------------------------------------------------------

/// The camera view distance for a speed and zoom: lerp the 375..630 band by speed / 120 and scale it by the zoom
/// (`SatNavComponent::GetViewDistance` @0x82447C00, BrnSatNavComponent.cpp:180-:198).
pub fn view_distance(speed_mph: f32, zoom_level: u8) -> f32 {
    let ratio = clamp01(speed_mph / CAR_MAX_MPH);
    let d = clamp_ordered(
        MIN_VIEW_DIST + (MAX_VIEW_DIST - MIN_VIEW_DIST) * ratio,
        MIN_VIEW_DIST,
        MAX_VIEW_DIST,
    );
    ZOOM_VIEW_SCALE[zoom_level.min(1) as usize] * d
}

/// The icon zoom divisor: `(clamp01(mph / 120) + 1) * 700` (BrnSatNavRenderer.cpp:1244). Icons are divided by it, so
/// they shrink as the car speeds up.
pub fn icon_zoom(speed_mph: f32) -> f32 {
    (clamp01(speed_mph * INV_CAR_MAX_MPH) + 1.0) * ICON_ZOOM_BASE
}

/// The zoomed map window of the car: the unit square's origin `a` and its axes `x` and `y`, all on the map plane.
/// `SetZoomedWorldRect` takes the corners of `GetZoomedCarWorldRect` in the order (corner 0, corner 2, corner 1) and
/// builds exactly this coordinate space (BrnMapUtils.cpp:211-:216).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Window {
    pub a: Vec2,
    pub x: Vec2,
    pub y: Vec2,
}

impl Window {
    /// `SatNavComponent::GetZoomedCarWorldRect` @0x8244EEC8 (BrnSatNavComponent.cpp:465-:550), then the corner order of
    /// `SetViewParamsFromPlayerCar` (:575-:578). The rotated map turns the window with the car, the north-up map sets it
    /// at the car and, with the trajectory on, leads it forward.
    pub fn for_car(
        car: Vec3,
        speed_mph: f32,
        orientation: f32,
        rotate_map: bool,
        use_trajectory: bool,
        zoom_level: u8,
    ) -> Self {
        let d = view_distance(speed_mph, zoom_level);

        // The speed band of the trajectory arm (:478-:484): t = clamp(0.5 + 0.25 * speed / 120, 0.5, 0.75).
        let ratio = clamp01(speed_mph * INV_CAR_MAX_MPH);
        let t = clamp_ordered(0.5 + 0.25 * ratio, 0.5, 0.75);
        let back = (1.0 - t) * (d * 2.0);

        // The orientation matrix M1; the identity when the yaw is NaN (:489-:494).
        let (cos1, sin1) = if orientation.is_nan() {
            (1.0, 0.0)
        } else {
            (orientation.cos(), orientation.sin())
        };

        let mut centre = Vec2::new(car.x, car.z);
        let (tz, tx) = if rotate_map {
            // Rotate-map: the axes are M1's rows (:505-:508).
            (
                Vec2::new(d * sin1, d * cos1),
                Vec2::new(d * cos1, -d * sin1),
            )
        } else {
            // North-up: RotationY(pi) (:515-:533). With the trajectory the centre moves forward by the shift the
            // arm computes, folded as -2 * T2(S) (:522-:536).
            let cos2 = KF_PI.cos();
            let sin2 = KF_PI.sin();
            if use_trajectory {
                let half = (d - back) * 0.5;
                let shift_x = half * sin1;
                let shift_z = half * cos1;
                centre.x += -2.0 * (shift_x * cos2 + shift_z * sin2);
                centre.y += -2.0 * (shift_z * cos2 - shift_x * sin2);
            }
            (
                Vec2::new(d * sin2, d * cos2),
                Vec2::new(d * cos2, -d * sin2),
            )
        };

        // The four corners (:541-:549): corner 0 = centre + tz + tx, corner 1 = centre - tz + tx,
        // corner 2 = centre + tz - tx. The window is A = corner 0, B = corner 2, C = corner 1.
        let a = centre + tz + tx;
        let b = centre + tz - tx;
        let c = centre - tz + tx;
        Window {
            a,
            x: b - a,
            y: c - a,
        }
    }

    /// The unit-square coordinates of a map-plane vector measured from the origin: the affine inverse of the window's
    /// linear part (`Invert33`, BrnMapUtils.cpp:58-:76), by Cramer's rule. A degenerate window maps to 0.
    pub fn unit_delta(&self, d: Vec2) -> Vec2 {
        let det = self.x.x * self.y.y - self.y.x * self.x.y;
        let inv = if det != 0.0 { 1.0 / det } else { 0.0 };
        Vec2::new(
            (d.x * self.y.y - self.y.x * d.y) * inv,
            (self.x.x * d.y - d.x * self.x.y) * inv,
        )
    }

    /// A map-plane point in the zoomed unit square: the world-to-zoomed-unit step of `WorldToDevice`
    /// (BrnMapUtils.cpp:247). The window centre is (0.5, 0.5); screen up is the unit square's y = 0 edge.
    pub fn to_unit(&self, p: Vec2) -> Vec2 {
        self.unit_delta(p - self.a)
    }

    /// The map-plane point of a unit-square point (the inverse of [`Window::to_unit`]).
    #[allow(dead_code)] // the inverse, for picking on the map; used by the tests
    pub fn to_world(&self, u: Vec2) -> Vec2 {
        self.a + self.x * u.x + self.y * u.y
    }
}

/// The direction-preserving clamp `WorldToDevice` applies with `lbClamp` (BrnMapUtils.cpp:249-:281): a point outside
/// the unit square is pulled back along the line from the centre (0.5, 0.5) to it, then clamped to [0, 1].
pub fn clamp_toward_centre(u: Vec2) -> Vec2 {
    let (mut x, mut y) = (u.x, u.y);
    if x != 0.5 {
        let slope = (y - 0.5) / (x - 0.5);
        let intercept = y - slope * x;
        let over_x = if x < 0.0 { 1.0 - x } else { x };
        let over_y = if y < 0.0 { 1.0 - y } else { y };
        if over_x > 1.0 && over_x > over_y {
            x = clamp01(x);
            y = slope * x + intercept;
        } else if over_y > 1.0 && over_y > over_x {
            y = clamp01(y);
            x = (y - intercept) * (1.0 / slope);
        }
    }
    Vec2::new(clamp01(x), clamp01(y))
}

/// A world point in the map texture's unit square: the world rect's coordinate space (BrnMapUtils.cpp:84-:89). This is
/// the lookup a texture-mapped minimap would use, with the window's corners from [`Window::to_world`].
#[allow(dead_code)] // for a texture-mapped minimap; the disc uses only the window
pub fn map_texture_uv(world: Vec2) -> Vec2 {
    let min = Vec2::new(WORLD_RECT[0], WORLD_RECT[1]);
    let max = Vec2::new(WORLD_RECT[2], WORLD_RECT[3]);
    (world - min) / (max - min)
}

// ---- compass ------------------------------------------------------------------------------------------------

/// The on- and off-course state of the car against its destination (`E_PLAYER_ROUTE_*`, BrnCompassComponent.h).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RouteState {
    OnCourse,
    WithinBounds,
    OffCourse,
}

/// The destination as the compass shows it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DestinationReadout {
    /// The destination's bearing relative to the heading, in [-180, 180] (`lfRelativeBearing`).
    pub relative: f32,
    /// `relative` clamped to +/-120 degrees: where the marker is drawn (`SetMarkerPos`).
    pub marker: f32,
    pub state: RouteState,
}

/// The compass for one frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CompassReadout {
    /// The heading as a bearing in [0, 360] (`CompassComponent::Update`, BrnCompassComponent.cpp:440-:445).
    pub bearing: f32,
    pub destination: Option<DestinationReadout>,
}

/// The bearing of a world direction (`CompassComponent::ShowPositionOnCompass`, BrnCompassComponent.cpp:247-:272).
/// The angle from north (+z) is the arc cosine of the normalised dot, negated past the plane (the sign of
/// `cross(north, dir) . up`, which is `dir.x`), and then half a turn is added and the result wrapped into [0, 360].
pub fn bearing_of(dir: Vec3) -> f32 {
    let n = dir.normalize_or_zero();
    let dot = clamp_ordered(n.z, -1.0, 1.0);
    let mut angle = dot.acos();
    if n.x < 0.0 {
        angle = TWO_PI - angle;
    }
    wrap_360(angle * RADIANS_TO_DEGREES + 180.0)
}

/// The heading as a bearing: `orientation * 180 / pi + 180`, wrapped into [0, 360] (BrnCompassComponent.cpp:440-:445).
pub fn heading_bearing(orientation: f32) -> f32 {
    wrap_360(orientation * RADIANS_TO_DEGREES + 180.0)
}

/// The route state for a relative bearing (BrnCompassComponent.cpp:285-:290): `|r| < 22.5` is on course, `|r| > 157.5`
/// off course, and anything else (including NaN) is the middle state.
pub fn route_state(relative: f32) -> RouteState {
    if relative.abs() < ON_COURSE_LIMIT {
        RouteState::OnCourse
    } else if relative.abs() > OFF_COURSE_LIMIT {
        RouteState::OffCourse
    } else {
        RouteState::WithinBounds
    }
}

/// The compass for a car and an optional destination (`ShowPositionOnCompass`, BrnCompassComponent.cpp:247-:300). The
/// destination direction is taken from the car, in three dimensions as the console normalises it.
pub fn compass_readout(car: Vec3, orientation: f32, destination: Option<Vec3>) -> CompassReadout {
    let bearing = heading_bearing(orientation);
    let destination = destination.map(|d| {
        let relative = wrap_signed_180(bearing - bearing_of(d - car));
        DestinationReadout {
            relative,
            marker: clamp_ordered(relative, -MARKER_BEARING_LIMIT, MARKER_BEARING_LIMIT),
            state: route_state(relative),
        }
    });
    CompassReadout {
        bearing,
        destination,
    }
}

// ---- route: the destination's road path -----------------------------------------------------------------------

/// The route points still ahead of the car: a point is behind it when its offset from the car points against the
/// heading. With no heading there is nothing to trim.
fn ahead_of(route: &[Vec2], here: Vec2, heading: Vec2) -> Vec<Vec2> {
    let dir = heading.normalize_or_zero();
    route
        .iter()
        .copied()
        .filter(|&p| dir == Vec2::ZERO || (p - here).dot(dir) >= 0.0)
        .collect()
}

/// The next turn along the route from the car, and the distance to it in metres (host next-turn rule, see
/// [`TURN_DEGREES`]). The route is walked from the car through its points ahead of it, and the first point whose
/// heading change exceeds 30 degrees is the turn. Left is positive, as `bp_traffic::route::next_turn` takes it.
/// `None` when the route runs straight for 600 m or ends first.
#[allow(dead_code)] // the minimap does not draw it yet; the turn signal in events.rs uses bp_traffic's version
pub fn next_turn(route: &[Vec2], here: Vec2, heading: Vec2) -> Option<(Turn, f32)> {
    let ahead = ahead_of(route, here, heading);
    let mut at = here;
    let mut travelled = 0.0;
    for i in 0..ahead.len().saturating_sub(1) {
        let v = ahead[i];
        travelled += at.distance(v);
        let incoming = (v - at).normalize_or_zero();
        let outgoing = (ahead[i + 1] - v).normalize_or_zero();
        let change = signed_angle_degrees(incoming, outgoing);
        if change.abs() > TURN_DEGREES {
            return Some((
                if change > 0.0 {
                    Turn::Left
                } else {
                    Turn::Right
                },
                travelled,
            ));
        }
        if travelled > TURN_SCAN_METRES {
            break;
        }
        at = v;
    }
    None
}

/// Whether a route is drawable (`GuiTracker::IsRouteInfoAvailable`, BrnGuiTracker.cpp:127-:147): at least two points.
pub fn route_available(route: &[Vec2]) -> bool {
    route.len() >= ROUTE_MIN_POINTS
}

// ---- minimap --------------------------------------------------------------------------------------------------

/// What a minimap marker stands for: a rival, a checkpoint (`SatNav_TrackedLandmark`) or the finish
/// (`SatNav_FinSmallLandmark`), the icon states of BrnSatNavIcon.cpp `gaSatNavStateLabels`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(dead_code)] // Checkpoint and Finish are for a destination marker the minimap does not place yet
pub enum MarkerKind {
    Rival,
    Police,
    Checkpoint,
    Finish,
}

/// A marker on the minimap, at a world position.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Marker {
    pub position: Vec3,
    pub kind: MarkerKind,
}

/// One frame of input for the minimap. Route points and markers are in world space; only x and z are used.
#[derive(Debug, Clone, Copy)]
pub struct View<'a> {
    /// The car's position.
    pub car: Vec3,
    /// The car's yaw in radians (`GuiPlayerInfo::mfOrientation`): forward is `(sin, cos)` on the map plane.
    pub orientation: f32,
    pub speed_mph: f32,
    /// `miSatNavZoomLevel`: 0 near, 1 far.
    pub zoom_level: u8,
    /// `mbRotateMap`: the map turns with the car. Off, it stays north-up.
    pub rotate_map: bool,
    /// `mbUseTrajectory`: with a north-up map, the view leads the car.
    pub use_trajectory: bool,
    /// The route to the destination (`GuiTracker::mRoutePoints`), in order.
    pub route: &'a [Vec2],
    /// Event and rival markers.
    pub markers: &'a [Marker],
}

/// The minimap's rectangle in screen proportions (x0, y0, x1, y1), top left.
pub fn minimap_rect(aspect: f32) -> [f32; 4] {
    let w = MINIMAP_SIDE / aspect;
    [
        MINIMAP_MARGIN / aspect,
        MINIMAP_MARGIN,
        MINIMAP_MARGIN / aspect + w,
        MINIMAP_MARGIN + MINIMAP_SIDE,
    ]
}

/// The compass strip's rectangle in screen proportions, centred along the top.
pub fn compass_rect(aspect: f32) -> [f32; 4] {
    let w = COMPASS_WIDTH / aspect;
    let x0 = 0.5 - w * 0.5;
    [x0, COMPASS_MARGIN, x0 + w, COMPASS_MARGIN + COMPASS_HEIGHT]
}

/// The minimap's cell grid. Each cell holds a palette index, and the grid is turned into quads row by row.
struct Grid {
    cells: Vec<u8>,
}

fn cell_centre(i: usize) -> f32 {
    (i as f32 + 0.5) / GRID as f32
}

/// The mask: the minimap is a disc of radius 0.5 about (0.5, 0.5), as the console's circular mask makes it.
fn in_disc(u: Vec2) -> bool {
    (u - Vec2::splat(0.5)).length_squared() <= 0.25
}

impl Grid {
    fn new() -> Self {
        Grid {
            cells: vec![EMPTY; GRID * GRID],
        }
    }

    /// Paint every cell inside the disc whose centre satisfies `inside`.
    fn paint(&mut self, index: u8, inside: impl Fn(Vec2) -> bool) {
        for j in 0..GRID {
            for i in 0..GRID {
                let c = Vec2::new(cell_centre(i), cell_centre(j));
                if in_disc(c) && inside(c) {
                    self.cells[j * GRID + i] = index;
                }
            }
        }
    }

    /// Paint the cell that holds a unit-square point, if it is inside the disc.
    fn dot(&mut self, index: u8, u: Vec2) {
        if !u.is_finite() || !in_disc(u) {
            return;
        }
        let i = ((u.x * GRID as f32).floor() as usize).min(GRID - 1);
        let j = ((u.y * GRID as f32).floor() as usize).min(GRID - 1);
        self.cells[j * GRID + i] = index;
    }

    /// The grid as quads in `rect`: each row is merged into runs of one palette index.
    fn quads(&self, rect: [f32; 4]) -> Vec<HudQuad> {
        let [x0, y0, x1, y1] = rect;
        let (w, h) = (x1 - x0, y1 - y0);
        let n = GRID as f32;
        let mut quads = Vec::new();
        for j in 0..GRID {
            let mut i = 0;
            while i < GRID {
                let index = self.cells[j * GRID + i];
                if index == EMPTY {
                    i += 1;
                    continue;
                }
                let start = i;
                while i < GRID && self.cells[j * GRID + i] == index {
                    i += 1;
                }
                quads.push(HudQuad::flat(
                    x0 + start as f32 / n * w,
                    y0 + j as f32 / n * h,
                    x0 + i as f32 / n * w,
                    y0 + (j + 1) as f32 / n * h,
                    PALETTE[index as usize],
                ));
            }
        }
        quads
    }
}

fn marker_palette(kind: MarkerKind) -> u8 {
    match kind {
        MarkerKind::Rival | MarkerKind::Police => RIVAL,
        MarkerKind::Checkpoint => CHECKPOINT,
        MarkerKind::Finish => FINISH,
    }
}

/// Whether a unit-square point is outside the icon clamp band (`BrnSatNavRenderer.cpp`, the closest-marker test).
fn outside_clamp_band(u: Vec2) -> bool {
    u.x <= ICON_CLAMP_MIN || u.x >= ICON_CLAMP_MAX || u.y <= ICON_CLAMP_MIN || u.y >= ICON_CLAMP_MAX
}

fn cross2(a: Vec2, b: Vec2) -> f32 {
    a.x * b.y - a.y * b.x
}

fn in_triangle(p: Vec2, a: Vec2, b: Vec2, c: Vec2) -> bool {
    let d1 = cross2(b - a, p - a);
    let d2 = cross2(c - b, p - b);
    let d3 = cross2(a - c, p - c);
    let neg = d1 < 0.0 || d2 < 0.0 || d3 < 0.0;
    let pos = d1 > 0.0 || d2 > 0.0 || d3 > 0.0;
    !(neg && pos)
}

/// The minimap for one frame, as quads in [`minimap_rect`]. Layers are the backdrop disc, the route, the markers and
/// then the car's arrow.
///
/// Markers: a marker inside the view is drawn at its place with the icon's half extents (`RenderIconsForSatNav`).
/// When no marker is in view, the closest of those outside the clamp band is drawn at the edge, clamped toward the
/// centre first (`RenderSatNavIcon` path with the clamped `WorldToDevice`, BrnSatNavRenderer.cpp:1046-:1095).
pub fn minimap_quads(view: &View, aspect: f32) -> Vec<HudQuad> {
    let window = Window::for_car(
        view.car,
        view.speed_mph,
        view.orientation,
        view.rotate_map,
        view.use_trajectory,
        view.zoom_level,
    );
    let mut grid = Grid::new();
    grid.paint(BACKDROP, |_| true);

    // The route: a one-cell line, sampled finer than a cell so no step is skipped.
    if route_available(view.route) {
        for pair in view.route.windows(2) {
            let (a, b) = (window.to_unit(pair[0]), window.to_unit(pair[1]));
            let steps = ((b - a).length() * GRID as f32 * 2.0)
                .ceil()
                .clamp(1.0, 4096.0) as usize;
            for k in 0..=steps {
                grid.dot(ROUTE, a.lerp(b, k as f32 / steps as f32));
            }
        }
    }

    // The markers (BrnSatNavRenderer.cpp:905-:1040). Half extents are the profile pair over the icon zoom.
    let zoom = icon_zoom(view.speed_mph);
    let (hw, hh) = (ICON_HALF_WIDTH / zoom, ICON_HALF_HEIGHT / zoom);
    let car_xz = flatten(view.car);
    let mut in_view = 0;
    let mut closest: Option<(f32, Vec2, u8)> = None;
    for m in view.markers {
        let u = window.to_unit(flatten(m.position));
        let colour = marker_palette(m.kind);
        if (0.0..=1.0).contains(&u.x) && (0.0..=1.0).contains(&u.y) {
            in_view += 1;
            grid.paint(colour, |c| {
                (c.x - u.x).abs() <= hw && (c.y - u.y).abs() <= hh
            });
        }
        if outside_clamp_band(u) {
            let d2 = (m.position - view.car).length_squared();
            if closest.is_none_or(|(best, _, _)| d2 < best) {
                closest = Some((d2, u, colour));
            }
        }
    }
    if in_view == 0 {
        if let Some((_, u, colour)) = closest {
            let c = clamp_toward_centre(u);
            let c = Vec2::new(
                clamp_ordered(c.x, ICON_CLAMP_MIN, ICON_CLAMP_MAX),
                clamp_ordered(c.y, ICON_CLAMP_MIN, ICON_CLAMP_MAX),
            );
            grid.paint(colour, |p| {
                (p.x - c.x).abs() <= hw && (p.y - c.y).abs() <= hh
            });
        }
    }

    // The car: an arrow at the car's place, pointing along its forward direction on the map.
    let car_u = window.to_unit(car_xz);
    let dir = window
        .unit_delta(forward_xz(view.orientation))
        .normalize_or_zero();
    if dir != Vec2::ZERO {
        let perp = Vec2::new(-dir.y, dir.x);
        let tip = car_u + dir * 0.09;
        let base = car_u - dir * 0.035;
        let (a, b) = (base + perp * 0.05, base - perp * 0.05);
        grid.paint(PLAYER, |p| in_triangle(p, tip, a, b));
    }

    grid.quads(minimap_rect(aspect))
}

// ---- compass quads ------------------------------------------------------------------------------------------

/// The compass strip for one frame, in [`compass_rect`]: a tick every 45 degrees, a centre notch on the heading, and the
/// destination marker coloured by its route state. The strip spans +/-120 degrees, the marker's clamp.
///
/// The sign convention matches the console's marker: a point at relative bearing `r` sits at `r / 120` of the
/// half-width from the centre (`SetMarkerPos`, BrnCompassComponent.cpp:201-:217).
pub fn compass_quads(readout: &CompassReadout, aspect: f32) -> Vec<HudQuad> {
    let [x0, y0, x1, y1] = compass_rect(aspect);
    let cx = (x0 + x1) * 0.5;
    let half_w = (x1 - x0) * 0.5;
    let h = y1 - y0;
    let tick = 0.0015 / aspect;
    let mut q = vec![HudQuad::flat(x0, y0, x1, y1, [0.0, 0.0, 0.0, 0.55])];

    for k in 0..8 {
        let rel = wrap_signed_180(readout.bearing - 45.0 * k as f32);
        if rel.abs() <= MARKER_BEARING_LIMIT {
            let x = cx + rel / MARKER_BEARING_LIMIT * half_w;
            q.push(HudQuad::flat(
                x - tick,
                y0 + h * 0.25,
                x + tick,
                y1 - h * 0.25,
                [0.85, 0.85, 0.9, 0.8],
            ));
        }
    }

    q.push(HudQuad::flat(
        cx - tick,
        y0,
        cx + tick,
        y1,
        [1.0, 0.9, 0.2, 0.9],
    ));

    if let Some(d) = readout.destination {
        let x = cx + d.marker / MARKER_BEARING_LIMIT * half_w;
        let colour = match d.state {
            RouteState::OnCourse => [0.3, 1.0, 0.4, 1.0],
            RouteState::WithinBounds => [1.0, 0.85, 0.2, 1.0],
            RouteState::OffCourse => [1.0, 0.3, 0.25, 1.0],
        };
        let s = h * 0.5;
        q.push(HudQuad::flat(
            x - s * 0.5,
            y0 + h * 0.25,
            x + s * 0.5,
            y0 + h * 0.25 + s,
            colour,
        ));
    }
    q
}

// ---- sleek anti-aliased vector minimap & compass -------------------------------------------------------------

/// Clip a 2D line segment `(p0, p1)` in centred disc coordinates (`|p| <= r`) to the disc of radius `r`.
fn clip_segment_to_disc(p0: Vec2, p1: Vec2, r: f32) -> Option<(Vec2, Vec2)> {
    let d = p1 - p0;
    let a = d.length_squared();
    if a < 1e-8 {
        return (p0.length_squared() <= r * r).then_some((p0, p1));
    }
    let b = 2.0 * p0.dot(d);
    let c = p0.length_squared() - r * r;
    let disc = b * b - 4.0 * a * c;
    if disc < 0.0 {
        return None;
    }
    let s = disc.sqrt();
    let t0 = ((-b - s) / (2.0 * a)).max(0.0);
    let t1 = ((-b + s) / (2.0 * a)).min(1.0);
    if t0 > t1 {
        return None;
    }
    Some((p0 + d * t0, p0 + d * t1))
}

/// Crisp anti-aliased circular glass minimap positioned cleanly inside the top-left safe zone.
/// `pursuit_time`: `Some(t)` pulses the outer bezel with subtle police red/blue lighting during a pursuit.
pub fn minimap_shapes(view: &View, aspect: f32, pursuit_time: Option<f32>) -> Vec<HudShape> {
    let a = aspect.max(0.5);
    let radius = 0.106;
    let cx = (0.055 + radius) / a;
    let cy = 0.032 + radius;
    let inner_clip = 0.445; // unit-disc radius inside the bezel for route/markers

    let window = Window::for_car(
        view.car,
        view.speed_mph,
        view.orientation,
        view.rotate_map,
        view.use_trajectory,
        view.zoom_level,
    );

    let to_screen = |u: Vec2| -> [f32; 2] {
        let d = u - Vec2::splat(0.5);
        [cx + (d.x * 2.0 * radius) / a, cy + d.y * 2.0 * radius]
    };

    let mut out = Vec::with_capacity(48);

    // Outer drop shadow
    out.push(HudShape::Circle {
        cx,
        cy: cy + 0.005,
        r: radius + 0.007,
        inner_r: 0.0,
        aspect: a,
        top: [0.0, 0.0, 0.0, 0.30],
        bottom: [0.0, 0.0, 0.0, 0.44],
    });
    // Smoked dark glass radar disc
    out.push(HudShape::Circle {
        cx,
        cy,
        r: radius,
        inner_r: 0.0,
        aspect: a,
        top: [0.04, 0.068, 0.11, 0.74],
        bottom: [0.015, 0.028, 0.052, 0.86],
    });
    // Subtle inner range ring
    out.push(HudShape::Circle {
        cx,
        cy,
        r: radius * 0.56,
        inner_r: radius * 0.56 - 0.0022,
        aspect: a,
        top: [0.60, 0.80, 0.96, 0.12],
        bottom: [0.60, 0.80, 0.96, 0.10],
    });
    // Faint cardinal cross ticks inside the rim
    for k in 0..4 {
        let ang = k as f32 * std::f32::consts::FRAC_PI_2;
        let dir = Vec2::new(ang.cos(), ang.sin());
        let p0 = [
            cx + (dir.x * radius * 0.84) / a,
            cy + dir.y * radius * 0.84,
        ];
        let p1 = [
            cx + (dir.x * radius * 0.93) / a,
            cy + dir.y * radius * 0.93,
        ];
        out.push(HudShape::Capsule {
            a: p0,
            b: p1,
            thickness: 0.0024,
            aspect: a,
            colour: [0.72, 0.86, 0.98, 0.22],
        });
    }

    // Smooth anti-aliased vector route polyline clipped cleanly to the circular disc
    if route_available(view.route) {
        for pair in view.route.windows(2) {
            let p0 = window.to_unit(pair[0]) - Vec2::splat(0.5);
            let p1 = window.to_unit(pair[1]) - Vec2::splat(0.5);
            if let Some((c0, c1)) = clip_segment_to_disc(p0, p1, inner_clip) {
                let s0 = to_screen(c0 + Vec2::splat(0.5));
                let s1 = to_screen(c1 + Vec2::splat(0.5));
                out.push(HudShape::Capsule {
                    a: s0,
                    b: s1,
                    thickness: 0.0075,
                    aspect: a,
                    colour: [0.22, 0.82, 1.0, 0.92],
                });
            }
        }
    }

    // Markers (rivals, police cruisers, checkpoints, finish)
    let mut in_view = 0usize;
    let mut closest: Option<(f32, Vec2, MarkerKind)> = None;
    let marker_col = |kind: MarkerKind| -> [f32; 4] {
        match kind {
            MarkerKind::Rival => [1.0, 0.30, 0.24, 1.0],
            MarkerKind::Police => {
                let flash = pursuit_time.is_some_and(|t| ((t * 6.0) as i32) % 2 == 0);
                if flash {
                    [1.0, 0.24, 0.26, 1.0]
                } else {
                    [0.24, 0.62, 1.0, 1.0]
                }
            }
            MarkerKind::Checkpoint => [0.95, 0.97, 1.0, 1.0],
            MarkerKind::Finish => [1.0, 0.82, 0.18, 1.0],
        }
    };
    for m in view.markers {
        let u = window.to_unit(flatten(m.position));
        let d = u - Vec2::splat(0.5);
        if d.length() <= inner_clip {
            in_view += 1;
            let [mx, my] = to_screen(u);
            let col = marker_col(m.kind);
            // Subtle dark halo + crisp coloured marker dot
            out.push(HudShape::Circle {
                cx: mx,
                cy: my,
                r: 0.0095,
                inner_r: 0.0,
                aspect: a,
                top: [0.0, 0.0, 0.0, 0.65],
                bottom: [0.0, 0.0, 0.0, 0.65],
            });
            out.push(HudShape::Circle {
                cx: mx,
                cy: my,
                r: 0.0068,
                inner_r: 0.0,
                aspect: a,
                top: col,
                bottom: col,
            });
        } else {
            let dist2 = (m.position - view.car).length_squared();
            if closest.is_none_or(|(best, _, _)| dist2 < best) {
                closest = Some((dist2, d, m.kind));
            }
        }
    }
    if in_view == 0 {
        if let Some((_, d, kind)) = closest {
            let clamped = d.normalize_or_zero() * inner_clip;
            let [mx, my] = to_screen(clamped + Vec2::splat(0.5));
            let col = marker_col(kind);
            out.push(HudShape::Circle {
                cx: mx,
                cy: my,
                r: 0.0075,
                inner_r: 0.0,
                aspect: a,
                top: col,
                bottom: col,
            });
        }
    }

    // Crisp vector player arrowhead (shadow + bright white-gold chevron triangle)
    let car_u = window.to_unit(flatten(view.car));
    let dir = window
        .unit_delta(forward_xz(view.orientation))
        .normalize_or_zero();
    let dir = if dir == Vec2::ZERO {
        Vec2::new(0.0, -1.0)
    } else {
        dir
    };
    let perp = Vec2::new(-dir.y, dir.x);
    let [px, py] = to_screen(car_u);
    let vec_pt = |off: Vec2| -> [f32; 2] { [px + off.x / a, py + off.y] };
    let tip = vec_pt(dir * 0.020);
    let left_wing = vec_pt(-dir * 0.013 + perp * 0.013);
    let right_wing = vec_pt(-dir * 0.013 - perp * 0.013);
    let notch = vec_pt(-dir * 0.006);
    let shadow_off = [0.0018 / a, 0.0022];
    let shift = |p: [f32; 2]| [p[0] + shadow_off[0], p[1] + shadow_off[1]];
    out.push(HudShape::Triangle {
        pts: [shift(tip), shift(left_wing), shift(notch)],
        colour: [0.0, 0.0, 0.0, 0.65],
    });
    out.push(HudShape::Triangle {
        pts: [shift(tip), shift(notch), shift(right_wing)],
        colour: [0.0, 0.0, 0.0, 0.65],
    });
    out.push(HudShape::Triangle {
        pts: [tip, left_wing, notch],
        colour: [1.0, 0.94, 0.42, 1.0],
    });
    out.push(HudShape::Triangle {
        pts: [tip, notch, right_wing],
        colour: [1.0, 0.80, 0.20, 1.0],
    });

    // Outer metallic bezel ring (flashes subtle police red/blue during an active pursuit)
    let (bezel_top, bezel_bot) = if let Some(t) = pursuit_time {
        let s = (t * 6.0).sin();
        if s >= 0.0 {
            ([1.0, 0.28, 0.24, 0.88], [0.24, 0.56, 1.0, 0.72])
        } else {
            ([0.24, 0.62, 1.0, 0.88], [1.0, 0.26, 0.22, 0.72])
        }
    } else {
        ([0.72, 0.88, 1.0, 0.52], [0.35, 0.52, 0.68, 0.34])
    };
    out.push(HudShape::Circle {
        cx,
        cy,
        r: radius,
        inner_r: radius - 0.0055,
        aspect: a,
        top: bezel_top,
        bottom: bezel_bot,
    });

    // Crisp "N" north pip badge at the top of the north-up minimap ring
    if !view.rotate_map {
        let ny = cy - radius + 0.002;
        out.push(HudShape::Circle {
            cx,
            cy: ny,
            r: 0.015,
            inner_r: 0.0,
            aspect: a,
            top: [0.06, 0.10, 0.16, 0.92],
            bottom: [0.03, 0.05, 0.09, 0.95],
        });
        out.push(HudShape::Circle {
            cx,
            cy: ny,
            r: 0.015,
            inner_r: 0.0125,
            aspect: a,
            top: [0.80, 0.90, 1.0, 0.55],
            bottom: [0.60, 0.75, 0.90, 0.40],
        });
        crate::hud::append_shapes_text(
            &mut out,
            "N",
            cx,
            ny - 0.0075,
            0.015,
            a,
            [0.95, 0.98, 1.0, 0.96],
            crate::hud::Align::Centre,
            false,
        );
    }

    out
}

/// Sleek rounded-glass compass strip along the top center (shown during checkpointed events).
pub fn compass_shapes(readout: &CompassReadout, aspect: f32) -> Vec<HudShape> {
    let a = aspect.max(0.5);
    let [x0, y0, x1, y1] = compass_rect(a);
    let cx = (x0 + x1) * 0.5;
    let half_w = (x1 - x0) * 0.5;
    let h = y1 - y0;
    let mut out = Vec::with_capacity(16);

    out.push(HudShape::RoundedRect {
        x0,
        y0,
        x1,
        y1,
        radius: h * 0.45,
        aspect: a,
        top: [0.05, 0.08, 0.12, 0.68],
        bottom: [0.02, 0.03, 0.06, 0.80],
    });
    out.push(HudShape::RoundedStroke {
        x0,
        y0,
        x1,
        y1,
        radius: h * 0.45,
        thickness: 0.0028,
        aspect: a,
        top: [0.72, 0.86, 0.98, 0.32],
        bottom: [0.50, 0.68, 0.84, 0.18],
    });

    for k in 0..8 {
        let rel = wrap_signed_180(readout.bearing - 45.0 * k as f32);
        if rel.abs() <= MARKER_BEARING_LIMIT {
            let x = cx + rel / MARKER_BEARING_LIMIT * (half_w - 0.012 / a);
            let major = k % 2 == 0;
            let inset = if major { h * 0.20 } else { h * 0.30 };
            out.push(HudShape::Capsule {
                a: [x, y0 + inset],
                b: [x, y1 - inset],
                thickness: if major { 0.0032 } else { 0.0022 },
                aspect: a,
                colour: if major {
                    [0.92, 0.96, 1.0, 0.82]
                } else {
                    [0.72, 0.80, 0.88, 0.50]
                },
            });
        }
    }

    // Center heading notch
    out.push(HudShape::Capsule {
        a: [cx, y0 + 0.003],
        b: [cx, y1 - 0.003],
        thickness: 0.0038,
        aspect: a,
        colour: [1.0, 0.88, 0.25, 0.95],
    });

    if let Some(d) = readout.destination {
        let x = cx + d.marker / MARKER_BEARING_LIMIT * (half_w - 0.012 / a);
        let colour = match d.state {
            RouteState::OnCourse => [0.30, 0.98, 0.52, 1.0],
            RouteState::WithinBounds => [1.0, 0.84, 0.20, 1.0],
            RouteState::OffCourse => [1.0, 0.28, 0.24, 1.0],
        };
        out.push(HudShape::Circle {
            cx: x,
            cy: (y0 + y1) * 0.5,
            r: h * 0.26,
            inner_r: 0.0,
            aspect: a,
            top: colour,
            bottom: colour,
        });
    }
    out
}

// ---- tests ---------------------------------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: f32, b: f32) -> bool {
        (a - b).abs() < 1e-2
    }

    fn near2(a: Vec2, b: Vec2) -> bool {
        near(a.x, b.x) && near(a.y, b.y)
    }

    #[test]
    fn view_distance_follows_the_speed_band_and_the_zoom() {
        assert!(near(view_distance(0.0, 0), 375.0));
        assert!(near(view_distance(60.0, 0), 502.5));
        assert!(near(view_distance(120.0, 0), 630.0));
        assert!(
            near(view_distance(500.0, 0), 630.0),
            "clamped above 120 mph"
        );
        assert!(
            near(view_distance(120.0, 1), 630.0 * 2.5),
            "far zoom is 2.5x"
        );
    }

    #[test]
    fn icons_shrink_with_speed_from_the_base_700() {
        assert!(near(icon_zoom(0.0), 700.0));
        assert!(near(icon_zoom(120.0), 1400.0));
        assert!(near(icon_zoom(400.0), 1400.0));
    }

    #[test]
    fn the_window_centre_is_the_car_and_its_unit_square_is_the_window() {
        let car = Vec3::new(100.0, 0.0, -50.0);
        for rotate in [false, true] {
            let w = Window::for_car(car, 80.0, 0.7, rotate, false, 0);
            assert!(
                near2(w.to_unit(flatten(car)), Vec2::splat(0.5)),
                "rotate {rotate}"
            );
            assert!(
                near2(w.to_world(Vec2::splat(0.5)), flatten(car)),
                "rotate {rotate}"
            );
        }
    }

    #[test]
    fn a_rotated_map_puts_the_way_ahead_at_the_top() {
        // The window is d = 375 each way at rest. A point s ahead of the car lies at u.y = 0.5 - s / (2d): the view's
        // top edge is d ahead and the car sits at the centre.
        let d = 375.0;
        let car = Vec3::ZERO;
        let w = Window::for_car(car, 0.0, 0.0, true, false, 0);
        let ahead = w.to_unit(Vec2::new(0.0, 200.0));
        assert!(
            near2(ahead, Vec2::new(0.5, 0.5 - 200.0 / (2.0 * d))),
            "{ahead:?}"
        );
        let edge = w.to_unit(Vec2::new(0.0, d));
        assert!(
            near2(edge, Vec2::new(0.5, 0.0)),
            "the view edge is d ahead: {edge:?}"
        );
        // a heading of 90 degrees (facing +x) puts +x at the top
        let w = Window::for_car(car, 0.0, std::f32::consts::FRAC_PI_2, true, false, 0);
        let ahead = w.to_unit(Vec2::new(200.0, 0.0));
        assert!(
            near2(ahead, Vec2::new(0.5, 0.5 - 200.0 / (2.0 * d))),
            "{ahead:?}"
        );
    }

    #[test]
    fn a_north_up_map_has_north_on_top_and_east_on_the_right() {
        // The console's fixed map: screen right is world +x, screen down is world +z (BrnMapUtils.cpp:211-:216 banner).
        let d = 375.0;
        let w = Window::for_car(Vec3::ZERO, 0.0, 1.3, false, false, 0);
        assert!(
            near2(w.to_unit(Vec2::new(0.0, -d)), Vec2::new(0.5, 0.0)),
            "north is up, d away"
        );
        assert!(
            near2(
                w.to_unit(Vec2::new(200.0, 0.0)),
                Vec2::new(0.5 + 200.0 / (2.0 * d), 0.5)
            ),
            "east is right"
        );
    }

    #[test]
    fn the_trajectory_leads_a_north_up_view_forward_by_its_shift() {
        // At 120 mph the trajectory arm moves the centre 2 * (d - back) / 2 = d / 2 forward (heading 0 is +z).
        let car = Vec3::ZERO;
        let w = Window::for_car(car, 120.0, 0.0, false, true, 0);
        let centre = w.to_world(Vec2::splat(0.5));
        assert!(near2(centre, Vec2::new(0.0, 630.0 * 0.5)), "{centre:?}");
        // at rest the arm is zero and the centre is the car
        let w = Window::for_car(car, 0.0, 0.0, false, true, 0);
        assert!(near2(w.to_world(Vec2::splat(0.5)), Vec2::ZERO));
    }

    #[test]
    fn world_points_map_into_the_texture_rect() {
        assert!(near2(
            map_texture_uv(Vec2::new(WORLD_RECT[0], WORLD_RECT[1])),
            Vec2::ZERO
        ));
        assert!(near2(
            map_texture_uv(Vec2::new(WORLD_RECT[2], WORLD_RECT[3])),
            Vec2::ONE
        ));
        let mid = Vec2::new(
            (WORLD_RECT[0] + WORLD_RECT[2]) * 0.5,
            (WORLD_RECT[1] + WORLD_RECT[3]) * 0.5,
        );
        assert!(near2(map_texture_uv(mid), Vec2::splat(0.5)));
    }

    #[test]
    fn the_clamp_keeps_points_on_the_line_from_the_centre() {
        assert_eq!(
            clamp_toward_centre(Vec2::new(0.3, 0.8)),
            Vec2::new(0.3, 0.8),
            "inside is unchanged"
        );
        assert!(
            near2(
                clamp_toward_centre(Vec2::new(1.5, 1.0)),
                Vec2::new(1.0, 0.75)
            ),
            "pulled onto the centre line"
        );
        assert!(
            near2(
                clamp_toward_centre(Vec2::new(0.5, 3.0)),
                Vec2::new(0.5, 1.0)
            ),
            "x on the centre is a plain clamp"
        );
    }

    #[test]
    fn the_bearing_of_the_destination_follows_the_console_convention() {
        // north (+z) from a car facing north: the destination is dead ahead
        let car = Vec3::ZERO;
        let r = compass_readout(car, 0.0, Some(Vec3::new(0.0, 0.0, 100.0)));
        assert!(near(r.bearing, 180.0));
        let d = r.destination.unwrap();
        assert!(near(d.relative, 0.0));
        assert_eq!(d.state, RouteState::OnCourse);

        // +x is a quarter turn of the bearing away, and the -x side is its mirror
        let east = compass_readout(car, 0.0, Some(Vec3::new(100.0, 0.0, 0.0)))
            .destination
            .unwrap();
        let west = compass_readout(car, 0.0, Some(Vec3::new(-100.0, 0.0, 0.0)))
            .destination
            .unwrap();
        assert!(near(east.relative, -90.0), "{east:?}");
        assert!(near(west.relative, 90.0), "{west:?}");
        assert_eq!(east.state, RouteState::WithinBounds);

        // behind the car is off course, and its marker is clamped to 120 degrees
        let behind = compass_readout(car, 0.0, Some(Vec3::new(0.0, 0.0, -100.0)))
            .destination
            .unwrap();
        assert_eq!(behind.state, RouteState::OffCourse);
        assert!(near(behind.marker.abs(), 120.0), "{behind:?}");
    }

    #[test]
    fn route_states_switch_at_22_5_and_157_5_degrees() {
        assert_eq!(route_state(22.0), RouteState::OnCourse);
        assert_eq!(
            route_state(22.5),
            RouteState::WithinBounds,
            "the on-course limit is strict"
        );
        assert_eq!(
            route_state(157.5),
            RouteState::WithinBounds,
            "the off-course limit is strict"
        );
        assert_eq!(route_state(-158.0), RouteState::OffCourse);
        assert_eq!(
            route_state(f32::NAN),
            RouteState::WithinBounds,
            "a NaN bearing is the middle state"
        );
    }

    #[test]
    fn a_straight_route_has_no_turn_and_a_right_angle_has_one() {
        let here = Vec2::new(0.0, 50.0);
        let heading = Vec2::new(0.0, 1.0);
        let straight = [
            Vec2::new(0.0, 0.0),
            Vec2::new(0.0, 100.0),
            Vec2::new(0.0, 300.0),
        ];
        assert_eq!(next_turn(&straight, here, heading), None);

        // the car goes north, then the road turns to +x (the car's left): a left turn 50 m ahead.
        let left = [
            Vec2::new(0.0, 0.0),
            Vec2::new(0.0, 100.0),
            Vec2::new(100.0, 100.0),
        ];
        let (turn, dist) = next_turn(&left, here, heading).unwrap();
        assert_eq!(turn, Turn::Left);
        assert!(near(dist, 50.0), "{dist}");

        // the mirror road turns to -x: a right turn
        let right = [
            Vec2::new(0.0, 0.0),
            Vec2::new(0.0, 100.0),
            Vec2::new(-100.0, 100.0),
        ];
        assert_eq!(next_turn(&right, here, heading).unwrap().0, Turn::Right);
    }

    #[test]
    fn a_turn_beyond_the_scan_is_not_reported() {
        let here = Vec2::ZERO;
        let heading = Vec2::new(0.0, 1.0);
        // a straight point at 700 m ends the scan before the turn after it
        let far = [
            Vec2::new(0.0, 0.0),
            Vec2::new(0.0, 700.0),
            Vec2::new(0.0, 800.0),
            Vec2::new(100.0, 800.0),
        ];
        assert_eq!(
            next_turn(&far, here, heading),
            None,
            "the first point past 600 m ends the scan"
        );
        // a turn at a point is still reported when it is the point that passes 600 m, as bp_traffic does
        let at_scan_end = [
            Vec2::new(0.0, 0.0),
            Vec2::new(0.0, 700.0),
            Vec2::new(100.0, 700.0),
        ];
        assert_eq!(
            next_turn(&at_scan_end, here, heading).map(|(t, _)| t),
            Some(Turn::Left)
        );
    }

    #[test]
    fn route_points_behind_the_car_do_not_make_a_false_turn() {
        // the car is 50 m past the first point: a point behind it must not read as a 180 degree turn
        let here = Vec2::new(0.0, 50.0);
        let heading = Vec2::new(0.0, 1.0);
        let route = [
            Vec2::new(0.0, 0.0),
            Vec2::new(0.0, 100.0),
            Vec2::new(0.0, 200.0),
        ];
        assert_eq!(next_turn(&route, here, heading), None);
    }

    #[test]
    fn the_route_needs_two_points() {
        assert!(!route_available(&[Vec2::ZERO]));
        assert!(route_available(&[Vec2::ZERO, Vec2::X]));
    }

    #[test]
    fn the_minimap_sits_top_left_clear_of_the_touch_buttons_at_any_aspect() {
        for aspect in [16.0 / 9.0, 4.0 / 3.0, 2800.0 / 1272.0, 0.46] {
            let [x0, y0, x1, y1] = minimap_rect(aspect);
            assert!(
                x0 >= 0.0 && y0 >= 0.0 && x1 <= 1.0 + 1e-6 && y1 < 0.26,
                "{aspect}: {:?}",
                [x0, y0, x1, y1]
            );
            assert!(near(x1 - x0, MINIMAP_SIDE / aspect) && near(y1 - y0, MINIMAP_SIDE));
        }
    }

    #[test]
    fn the_minimap_is_a_bounded_set_of_quads_inside_its_rect() {
        let route: Vec<Vec2> = (0..40).map(|i| Vec2::new(0.0, i as f32 * 25.0)).collect();
        let markers: Vec<Marker> = (0..8)
            .map(|i| Marker {
                position: Vec3::new(30.0 * i as f32 - 100.0, 0.0, 60.0 * i as f32),
                kind: MarkerKind::Rival,
            })
            .collect();
        let view = View {
            car: Vec3::new(0.0, 0.0, 0.0),
            orientation: 0.0,
            speed_mph: 90.0,
            zoom_level: 0,
            rotate_map: true,
            use_trajectory: true,
            route: &route,
            markers: &markers,
        };
        let aspect = 16.0 / 9.0;
        let quads = minimap_quads(&view, aspect);
        assert!(!quads.is_empty());
        assert!(
            quads.len() < 400,
            "{} quads would crowd the 1024 HUD quads",
            quads.len()
        );
        let [x0, y0, x1, y1] = minimap_rect(aspect);
        for q in &quads {
            assert!(
                q.x0 >= x0 - 1e-5 && q.x1 <= x1 + 1e-5 && q.y0 >= y0 - 1e-5 && q.y1 <= y1 + 1e-5,
                "{q:?}"
            );
        }
    }

    #[test]
    fn the_car_is_drawn_at_the_centre_when_the_map_is_centred_on_it() {
        let view = View {
            car: Vec3::ZERO,
            orientation: 0.0,
            speed_mph: 0.0,
            zoom_level: 0,
            rotate_map: false,
            use_trajectory: false,
            route: &[],
            markers: &[],
        };
        let quads = minimap_quads(&view, 1.0);
        let [x0, y0, x1, y1] = minimap_rect(1.0);
        let (cx, cy) = ((x0 + x1) * 0.5, (y0 + y1) * 0.5);
        let player = PALETTE[PLAYER as usize];
        assert!(
            quads.iter().any(|q| q.top == player
                && q.x0 <= cx
                && cx <= q.x1
                && q.y0 <= cy + 0.02
                && cy - 0.02 <= q.y1),
            "no player colour near the centre"
        );
    }

    #[test]
    fn the_closest_off_screen_marker_is_drawn_at_the_edge_when_nothing_is_in_view() {
        let far = Marker {
            position: Vec3::new(5000.0, 0.0, 0.0),
            kind: MarkerKind::Finish,
        };
        let view = View {
            car: Vec3::ZERO,
            orientation: 0.0,
            speed_mph: 0.0,
            zoom_level: 0,
            rotate_map: false,
            use_trajectory: false,
            route: &[],
            markers: std::slice::from_ref(&far),
        };
        let quads = minimap_quads(&view, 1.0);
        let finish = PALETTE[FINISH as usize];
        assert!(
            quads.iter().any(|q| q.top == finish),
            "the clamped finish marker is drawn"
        );
    }

    #[test]
    fn the_compass_marks_the_destination_at_its_clamped_bearing() {
        let readout = compass_readout(Vec3::ZERO, 0.0, Some(Vec3::new(-3000.0, 0.0, 0.0)));
        let quads = compass_quads(&readout, 16.0 / 9.0);
        assert!(!quads.is_empty());
        let [x0, _, x1, _] = compass_rect(16.0 / 9.0);
        assert!(quads.iter().all(|q| q.x0 >= x0 - 1e-5 && q.x1 <= x1 + 1e-5));
    }
}
