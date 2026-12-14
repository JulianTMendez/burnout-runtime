// Trim roadside detail only where it occupies another road's usable carriageway.
// Both render and collision use these same convex footprints; separate decks remain intact.
fn lane_mask_area(boundary: &[Vec2]) -> f32 {
    // Translate before cross products: tiny segments at city coordinates must
    // retain their carriageway mask instead of cancelling to zero area.
    let origin=boundary[0];
    (0..boundary.len()).map(|i|(boundary[i]-origin)
        .perp_dot(boundary[(i+1)%boundary.len()]-origin)).sum()
}
struct LaneMask {
    edge: usize,
    boundary: Vec<Vec2>,
    lo: Vec3,
    hi: Vec3,
}
struct LaneMasks {
    masks: Vec<LaneMask>,
    bins: HashMap<(i32, i32), Vec<usize>>,
}
impl LaneMasks {
    fn new(network: &bp_world::authored::RoadNetwork, guides: &[Guide]) -> Self {
        let mut result = Self {
            masks: Vec::new(),
            bins: HashMap::new(),
        };
        for (edge, e) in network.edges.iter().enumerate() {
            let g = &guides[edge];
            for i in 1..g.points.len() {
                let (a, sa) = g.sample(g.stations[i - 1]);
                let (b, sb) = g.sample(g.stations[i]);
                let half = (e.width_m * 0.5 - 0.25).max(e.width_m * 0.45);
                let corners = [a - sa * half, a + sa * half, b + sb * half, b - sb * half];
                // Match the actual road strip triangles. On a very short bend
                // the cross-sections can form a concave or crossed quad, which
                // cannot be subtracted as one convex footprint.
                for triangle in [[corners[0],corners[3],corners[1]],
                    [corners[1],corners[3],corners[2]]] {
                    let lo=triangle.iter().copied().fold(Vec3::splat(f32::INFINITY),Vec3::min);
                    let hi=triangle.iter().copied().fold(Vec3::splat(f32::NEG_INFINITY),Vec3::max);
                    let mut boundary:Vec<_>=triangle.iter().map(|p|Vec2::new(p.x,p.z)).collect();
                    let area=lane_mask_area(&boundary);
                    if area.abs()<0.001 {continue;}
                    if area<0. {boundary.reverse();}
                    let id=result.masks.len();
                    result.masks.push(LaneMask {edge,boundary,lo,hi});
                    for x in (lo.x/64.).floor() as i32..=(hi.x/64.).floor() as i32 {
                        for z in (lo.z/64.).floor() as i32..=(hi.z/64.).floor() as i32 {
                            result.bins.entry((x,z)).or_default().push(id);
                        }
                    }
                }
            }
        }
        result
    }
    // Reject a whole native tile when its paired source geometry intrudes
    // on another carriageway. The authored road remains in that footprint.
    fn obstructs(&self, triangle: [Vec3;3], owner: usize) -> bool {
        let lo=triangle.iter().copied().fold(Vec3::splat(f32::INFINITY),Vec3::min);
        let hi=triangle.iter().copied().fold(Vec3::splat(f32::NEG_INFINITY),Vec3::max);
        let mut ids=Vec::new();
        for x in (lo.x/64.).floor() as i32..=(hi.x/64.).floor() as i32 {
            for z in (lo.z/64.).floor() as i32..=(hi.z/64.).floor() as i32 {
                if let Some(v)=self.bins.get(&(x,z)){ids.extend(v.iter().copied());}
            }
        }
        ids.sort_unstable();ids.dedup();
        for id in ids {
            let m=&self.masks[id];
            if m.edge==owner || lo.x>m.hi.x || hi.x<m.lo.x || lo.z>m.hi.z || hi.z<m.lo.z
                || lo.y>m.hi.y+3. || hi.y<m.lo.y+0.025 {continue;}
            let mut polygon=triangle.map(|v|bare(v.to_array())).to_vec();
            for i in 0..m.boundary.len() {
                let a=m.boundary[i];let b=m.boundary[(i+1)%m.boundary.len()];
                polygon=clip(&polygon,|p|(b-a).perp_dot(Vec2::new(p.x,p.z)-a) as f64,true);
                if polygon.len()<3 {break;}
            }
            if polygon.len()<3 {continue;}
            let low=polygon.iter().map(|v|v.pos[1]).fold(f32::INFINITY,f32::min);
            let high=polygon.iter().map(|v|v.pos[1]).fold(f32::NEG_INFINITY,f32::max);
            if high>m.lo.y+0.025 && low<m.hi.y+3. {return true;}
        }
        false
    }
    fn trim(&self, poly: Vec<Vertex>, owner: Option<usize>) -> Vec<Vec<Vertex>> {
        let lo = poly
            .iter()
            .map(|v| Vec3::from(v.pos))
            .fold(Vec3::splat(f32::INFINITY), Vec3::min);
        let hi = poly
            .iter()
            .map(|v| Vec3::from(v.pos))
            .fold(Vec3::splat(f32::NEG_INFINITY), Vec3::max);
        let mut ids = Vec::<usize>::new();
        for x in (lo.x / 64.).floor() as i32..=(hi.x / 64.).floor() as i32 {
            for z in (lo.z / 64.).floor() as i32..=(hi.z / 64.).floor() as i32 {
                if let Some(v) = self.bins.get(&(x, z)) {
                    ids.extend(v.iter().copied());
                }
            }
        }
        ids.sort_unstable();
        ids.dedup();
        // Horizontal curb/deck faces belong to their own road level. A broad
        // vehicle-height band would punch holes into a separate upper shoulder.
        // Vertical roadside walls still use the existing contact-height band.
        let face = (Vec3::from(poly[1].pos)-Vec3::from(poly[0].pos))
            .cross(Vec3::from(poly[2].pos)-Vec3::from(poly[0].pos)).normalize_or_zero();
        let level_band = if face.y.abs() > 0.8 { 0.8 } else { 2.5 };
        let mut polys = vec![poly];
        for id in ids {
            let m = &self.masks[id];
            if owner == Some(m.edge)
                || lo.x > m.hi.x
                || hi.x < m.lo.x
                || lo.z > m.hi.z
                || hi.z < m.lo.z
                || lo.y > m.hi.y + level_band
                || hi.y < m.lo.y - level_band
            {
                continue;
            }
            polys = polys
                .into_iter()
                .flat_map(|p| outside(p, &m.boundary))
                .collect();
            if polys.is_empty() {
                break;
            }
        }
        polys
    }
}
