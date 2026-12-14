struct ConnectorBlend {
    centre: Vec3,
    core: f32,
    fade: f32,
    band: f32,
    guide: Option<usize>,
}
struct ConnectorBlends {
    items: Vec<ConnectorBlend>,
    bins: HashMap<(i32, i32), Vec<usize>>,
}
fn guide_height(guide: &Guide, x: f32, z: f32) -> f32 {
    let mut best = (f32::INFINITY, guide.points[0].y);
    for i in 1..guide.points.len() {
        let a = guide.points[i - 1];
        let b = guide.points[i];
        let v = Vec2::new(b.x - a.x, b.z - a.z);
        let t = (Vec2::new(x - a.x, z - a.z).dot(v) / v.length_squared().max(0.001)).clamp(0., 1.);
        let centre = a.lerp(b, t);
        let side = guide.sides[i - 1].lerp(guide.sides[i], t);
        let offset = Vec2::new(x - centre.x, z - centre.z);
        let horizontal = Vec2::new(side.x, side.z);
        let distance = offset.length_squared();
        if distance < best.0 {
            best = (
                distance,
                centre.y + side.y * offset.dot(horizontal) / horizontal.length_squared().max(0.001),
            );
        }
    }
    best.1
}
impl ConnectorBlends {
    fn new(descriptor: &serde_json::Value) -> Self {
        let mut out = Self {
            items: Vec::new(),
            bins: HashMap::new(),
        };
        for r in descriptor["connector_surface_blends"]
            .as_array()
            .into_iter()
            .flatten()
        {
            let centre = Vec3::new(
                r["position_m"][0].as_f64().unwrap() as f32,
                r["position_m"][1].as_f64().unwrap() as f32,
                r["position_m"][2].as_f64().unwrap() as f32,
            );
            let core = r["core_radius_m"].as_f64().unwrap() as f32;
            let fade = r["fade_m"].as_f64().unwrap() as f32;
            let reach = core + fade;
            let id = out.items.len();
            out.items.push(ConnectorBlend {
                centre,
                core,
                fade,
                band: r["height_band_m"].as_f64().unwrap_or(0.8) as f32,
                guide: r["guide_edge"].as_u64().map(|i| i as usize),
            });
            for x in ((centre.x - reach) / 64.).floor() as i32
                ..=((centre.x + reach) / 64.).floor() as i32
            {
                for z in ((centre.z - reach) / 64.).floor() as i32
                    ..=((centre.z + reach) / 64.).floor() as i32
                {
                    out.bins.entry((x, z)).or_default().push(id);
                }
            }
        }
        out
    }
    fn apply(&self, mut v: Vertex, collidable: bool, guides: &[Guide]) -> Vertex {
        let Some(ids) = self.bins.get(&(
            (v.pos[0] / 64.).floor() as i32,
            (v.pos[2] / 64.).floor() as i32,
        )) else {
            return v;
        };
        for &id in ids {
            let b = &self.items[id];
            let p = Vec3::from(v.pos);
            let d = Vec2::new(p.x - b.centre.x, p.z - b.centre.z);
            let distance = d.length();
            if distance >= b.core + b.fade {
                continue;
            }
            let plane = |x, z| {
                b.guide
                    .map_or(b.centre.y, |i| guide_height(&guides[i], x, z))
            };
            let target = plane(p.x, p.z) + if collidable { 0. } else { 0.025 };
            if (p.y - target).abs() > b.band {
                continue;
            }
            let t = ((distance - b.core) / b.fade).clamp(0., 1.);
            let w = 1. - t * t * (3. - 2. * t);
            let gradient = if distance > b.core {
                -6. * t * (1. - t) / b.fade * d / distance.max(0.001)
            } else {
                Vec2::ZERO
            };
            let slope = if b.guide.is_some() {
                Vec2::new(
                    (plane(p.x + 0.1, p.z) - plane(p.x - 0.1, p.z)) / 0.2,
                    (plane(p.x, p.z + 0.1) - plane(p.x, p.z - 0.1)) / 0.2,
                )
            } else {
                Vec2::ZERO
            };
            let dy = (target - p.y) * gradient + w * slope;
            let frame = glam::Mat3::from_cols(
                Vec3::new(1., dy.x, 0.),
                Vec3::Y * (1. - w),
                Vec3::new(0., dy.y, 1.),
            );
            v.nrm = surface_normal(frame, Vec3::from(v.nrm)).to_array();
            v.pos[1] = p.y + (target - p.y) * w;
        }
        v
    }
}
