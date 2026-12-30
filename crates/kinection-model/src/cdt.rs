//! Deterministic Pure-Rust Constrained Delaunay Triangulation (CDT) and Funnel Shortest-Path.
//!
//! Uses `0.1 µm` (`1e-4 mm`, matching [`crate::geom::round4`]) 64-bit integer coordinates
//! and exact `i128` geometric predicates (`orient2d`, `incircle`) so collinear pad rows,
//! cocircular grids, and tight PCB clearances never suffer floating-point degeneracy.

use crate::geom::{round4, Point2D};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

/// Fixed-point coordinate scale (`10,000 units = 1.0 mm`, i.e. `0.1 µm` resolution).
pub const FIXED_SCALE: f64 = 10_000.0;

/// Exact `0.1 µm` integer coordinate in Board Frame `(u, v)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct FixedPt {
    pub x: i64,
    pub y: i64,
}

impl FixedPt {
    #[inline]
    pub const fn new(x: i64, y: i64) -> Self {
        Self { x, y }
    }

    #[inline]
    pub fn from_point(pt: Point2D) -> Self {
        Self {
            x: (pt.u * FIXED_SCALE).round() as i64,
            y: (pt.v * FIXED_SCALE).round() as i64,
        }
    }

    #[inline]
    pub fn to_point(self) -> Point2D {
        Point2D::new(
            round4((self.x as f64) / FIXED_SCALE),
            round4((self.y as f64) / FIXED_SCALE),
        )
    }

    #[inline]
    pub fn dist_sq_i128(self, other: Self) -> i128 {
        let dx = (self.x as i128) - (other.x as i128);
        let dy = (self.y as i128) - (other.y as i128);
        dx * dx + dy * dy
    }
}

/// Exact 2D orientation determinant:
/// - `> 0`: `(a, b, c)` is strictly counter-clockwise (`CCW`)
/// - `< 0`: `(a, b, c)` is strictly clockwise (`CW`)
/// - `== 0`: `(a, b, c)` are strictly collinear
#[inline]
pub fn orient2d_fixed(a: FixedPt, b: FixedPt, c: FixedPt) -> i128 {
    let abx = (b.x as i128) - (a.x as i128);
    let aby = (b.y as i128) - (a.y as i128);
    let acx = (c.x as i128) - (a.x as i128);
    let acy = (c.y as i128) - (a.y as i128);
    abx * acy - aby * acx
}

/// Exact 2D incircle determinant for a CCW triangle `(a, b, c)` (`orient2d_fixed(a, b, c) > 0`):
/// - `> 0`: `d` lies strictly inside the circumcircle of `(a, b, c)`
/// - `== 0`: `d` is cocircular with `(a, b, c)`
/// - `< 0`: `d` lies strictly outside the circumcircle of `(a, b, c)`
#[inline]
pub fn incircle_fixed(a: FixedPt, b: FixedPt, c: FixedPt, d: FixedPt) -> i128 {
    let adx = (a.x as i128) - (d.x as i128);
    let ady = (a.y as i128) - (d.y as i128);
    let bdx = (b.x as i128) - (d.x as i128);
    let bdy = (b.y as i128) - (d.y as i128);
    let cdx = (c.x as i128) - (d.x as i128);
    let cdy = (c.y as i128) - (d.y as i128);

    let ab_det = adx * bdy - bdx * ady;
    let bc_det = bdx * cdy - cdx * bdy;
    let ca_det = cdx * ady - adx * cdy;

    let a_lift = adx * adx + ady * ady;
    let b_lift = bdx * bdx + bdy * bdy;
    let c_lift = cdx * cdx + cdy * cdy;

    a_lift * bc_det + b_lift * ca_det + c_lift * ab_det
}

#[inline]
pub fn point_strictly_on_segment_fixed(p: FixedPt, a: FixedPt, b: FixedPt) -> bool {
    if p == a || p == b {
        return false;
    }
    if p.x < a.x.min(b.x) || p.x > a.x.max(b.x) || p.y < a.y.min(b.y) || p.y > a.y.max(b.y) {
        return false;
    }
    orient2d_fixed(a, b, p) == 0
}

#[inline]
pub fn segments_properly_cross_fixed(a0: FixedPt, a1: FixedPt, b0: FixedPt, b1: FixedPt) -> bool {
    if a0.x.max(a1.x) < b0.x.min(b1.x)
        || b0.x.max(b1.x) < a0.x.min(a1.x)
        || a0.y.max(a1.y) < b0.y.min(b1.y)
        || b0.y.max(b1.y) < a0.y.min(a1.y)
    {
        return false;
    }
    let d1 = orient2d_fixed(b0, b1, a0);
    let d2 = orient2d_fixed(b0, b1, a1);
    if (d1 >= 0 && d2 >= 0) || (d1 <= 0 && d2 <= 0) || d1 == 0 || d2 == 0 {
        return false;
    }
    let d3 = orient2d_fixed(a0, a1, b0);
    let d4 = orient2d_fixed(a0, a1, b1);
    (d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0)
}

fn proper_intersection_point_fixed(
    a0: FixedPt,
    a1: FixedPt,
    b0: FixedPt,
    b1: FixedPt,
) -> Option<FixedPt> {
    if !segments_properly_cross_fixed(a0, a1, b0, b1) {
        return None;
    }
    let rx = (a1.x - a0.x) as f64;
    let ry = (a1.y - a0.y) as f64;
    let sx = (b1.x - b0.x) as f64;
    let sy = (b1.y - b0.y) as f64;
    let denom = rx * sy - ry * sx;
    if denom.abs() <= 1e-9 {
        return None;
    }
    let qpx = (b0.x - a0.x) as f64;
    let qpy = (b0.y - a0.y) as f64;
    let t = ((qpx * sy - qpy * sx) / denom).clamp(0.0, 1.0);
    Some(FixedPt::new(
        (a0.x as f64 + t * rx).round() as i64,
        (a0.y as f64 + t * ry).round() as i64,
    ))
}

#[derive(Debug, Clone, PartialEq)]
pub struct CdtVertex {
    pub pt: Point2D,
    pub fixed: FixedPt,
    /// Sorted, deduplicated obstacle / site owner tags attached to this vertex.
    pub tags: Vec<u32>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct CdtTriangle {
    /// Vertex indices in counter-clockwise (`CCW`) order.
    /// Edge `e` (`0..3`) runs from `v[e]` to `v[(e + 1) % 3]`.
    pub v: [usize; 3],
    /// Adjacent triangle across edge `e` (`v[e] -> v[(e + 1) % 3]`), if any.
    pub neighbors: [Option<usize>; 3],
    /// Portal index corresponding to edge `e`.
    pub portals: [usize; 3],
    /// True if edge `e` is a constrained obstacle/region segment.
    pub constrained: [bool; 3],
    pub centroid: Point2D,
}

#[derive(Debug, Clone, PartialEq)]
pub struct CdtPortal {
    pub v0: usize,
    pub v1: usize,
    /// Left triangle (for which the edge runs `v0 -> v1` or `v1 -> v0`).
    pub tri_a: usize,
    /// Opposite triangle across this portal (`None` on hull boundary).
    pub tri_b: Option<usize>,
    pub constrained: bool,
    pub constraint_tags: Vec<u32>,
    pub length_mm: f64,
    pub midpoint: Point2D,
}

#[derive(Debug, Clone, Default)]
pub struct CdtMesh {
    pub vertices: Vec<CdtVertex>,
    pub triangles: Vec<CdtTriangle>,
    pub portals: Vec<CdtPortal>,
}

impl CdtMesh {
    /// Locate a triangle containing `pt` (`None` if outside the convex hull), preferring
    /// strictly interior containment before shared-edge/vertex boundary hits.
    pub fn locate_triangle(&self, pt: Point2D) -> Option<usize> {
        self.locate_triangle_matching(pt, |_| true)
    }

    /// Locate a triangle containing `pt` that satisfies `pred(tri_idx)`, preferring strictly
    /// interior containment before shared-edge/vertex hits.
    pub fn locate_triangle_matching<F: Fn(usize) -> bool>(
        &self,
        pt: Point2D,
        pred: F,
    ) -> Option<usize> {
        let fp = FixedPt::from_point(pt);
        let mut boundary_hit = None;
        for (ti, tri) in self.triangles.iter().enumerate() {
            if !pred(ti) {
                continue;
            }
            let a = self.vertices[tri.v[0]].fixed;
            let b = self.vertices[tri.v[1]].fixed;
            let c = self.vertices[tri.v[2]].fixed;
            let o0 = orient2d_fixed(a, b, fp);
            let o1 = orient2d_fixed(b, c, fp);
            let o2 = orient2d_fixed(c, a, fp);
            if o0 > 0 && o1 > 0 && o2 > 0 {
                return Some(ti);
            }
            if o0 >= 0 && o1 >= 0 && o2 >= 0 && boundary_hit.is_none() {
                boundary_hit = Some(ti);
            }
        }
        boundary_hit
    }

    /// Return all triangles containing `pt` (including every triangle incident to a shared edge or vertex).
    pub fn triangles_at_point(&self, pt: Point2D) -> Vec<usize> {
        let fp = FixedPt::from_point(pt);
        let mut out = Vec::new();
        for (ti, tri) in self.triangles.iter().enumerate() {
            let a = self.vertices[tri.v[0]].fixed;
            let b = self.vertices[tri.v[1]].fixed;
            let c = self.vertices[tri.v[2]].fixed;
            if orient2d_fixed(a, b, fp) >= 0
                && orient2d_fixed(b, c, fp) >= 0
                && orient2d_fixed(c, a, fp) >= 0
            {
                out.push(ti);
            }
        }
        out
    }

    /// Return the portal segment endpoints `(left, right)` oriented as seen when crossing
    /// `portal_idx` from `from_tri` into `to_tri`.
    pub fn oriented_portal_endpoints(
        &self,
        portal_idx: usize,
        from_tri: usize,
    ) -> Option<(Point2D, Point2D)> {
        let tri = self.triangles.get(from_tri)?;
        for e in 0..3 {
            if tri.portals[e] == portal_idx {
                // In CCW triangle `(v[0], v[1], v[2])`, when stepping OUT across edge
                // `v[e] -> v[(e+1)%3]`, `v[e]` is on our RIGHT and `v[(e+1)%3]` is on our LEFT!
                let right = self.vertices[tri.v[e]].pt;
                let left = self.vertices[tri.v[(e + 1) % 3]].pt;
                return Some((left, right));
            }
        }
        None
    }
}

/// Builder for constructing a Planar Straight-Line Graph (PSLG) and triangulating it deterministically.
#[derive(Debug, Clone, Default)]
pub struct CdtBuilder {
    raw_points: Vec<(FixedPt, u32)>,
    raw_segments: Vec<(FixedPt, FixedPt, u32)>,
}

impl CdtBuilder {
    pub fn new() -> Self {
        Self::default()
    }

    /// Insert a point site with an optional owner/obstacle tag (`0` = untagged).
    pub fn add_point(&mut self, pt: Point2D, tag: u32) {
        self.raw_points.push((FixedPt::from_point(pt), tag));
    }

    /// Insert a constrained segment `(a, b)` with a vertex tag and segment constraint tag.
    pub fn add_constraint_segment(&mut self, a: Point2D, b: Point2D, vert_tag: u32, seg_tag: u32) {
        let fa = FixedPt::from_point(a);
        let fb = FixedPt::from_point(b);
        self.raw_points.push((fa, vert_tag));
        self.raw_points.push((fb, vert_tag));
        if fa != fb {
            self.raw_segments.push((fa, fb, seg_tag));
        }
    }

    /// Insert a closed polygon ring of constrained edges.
    pub fn add_constraint_polygon(&mut self, poly: &[Point2D], vert_tag: u32, seg_tag: u32) {
        if poly.is_empty() {
            return;
        }
        if poly.len() == 1 {
            self.add_point(poly[0], vert_tag);
            return;
        }
        let n = poly.len();
        let edge_count = if n == 2 { 1 } else { n };
        for i in 0..edge_count {
            self.add_constraint_segment(poly[i], poly[(i + 1) % n], vert_tag, seg_tag);
        }
    }

    /// Condition the PSLG (resolving intersecting/collinear constraint segments) and build the [`CdtMesh`].
    pub fn build(self) -> CdtMesh {
        let (vertices, constraints) = condition_pslg(self.raw_points, self.raw_segments);
        if vertices.len() < 3 {
            return CdtMesh {
                vertices,
                triangles: Vec::new(),
                portals: Vec::new(),
            };
        }
        triangulate_pslg(vertices, &constraints)
    }
}

type ConstraintMap = BTreeMap<(usize, usize), Vec<u32>>;

fn condition_pslg(
    raw_points: Vec<(FixedPt, u32)>,
    raw_segments: Vec<(FixedPt, FixedPt, u32)>,
) -> (Vec<CdtVertex>, ConstraintMap) {
    let mut point_tags: BTreeMap<FixedPt, BTreeSet<u32>> = BTreeMap::new();
    for (fp, tag) in raw_points {
        let entry = point_tags.entry(fp).or_default();
        if tag != 0 {
            entry.insert(tag);
        }
    }

    let mut segs: Vec<(FixedPt, FixedPt, u32)> = raw_segments
        .into_iter()
        .filter(|(a, b, _)| a != b)
        .collect();

    // Pass 1: Resolve proper interior crossings between constraint segments (bounded iterations).
    for _round in 0..12 {
        let mut splits: Vec<Vec<FixedPt>> = vec![Vec::new(); segs.len()];
        let mut any_cross = false;
        for i in 0..segs.len() {
            let (a0, a1, _) = segs[i];
            let ax0 = a0.x.min(a1.x);
            let ax1 = a0.x.max(a1.x);
            let ay0 = a0.y.min(a1.y);
            let ay1 = a0.y.max(a1.y);
            for j in (i + 1)..segs.len() {
                let (b0, b1, _) = segs[j];
                if ax1 < b0.x.min(b1.x)
                    || b0.x.max(b1.x) < ax0
                    || ay1 < b0.y.min(b1.y)
                    || b0.y.max(b1.y) < ay0
                {
                    continue;
                }
                if let Some(ip) = proper_intersection_point_fixed(a0, a1, b0, b1) {
                    // Propagate obstacle tags from both intersecting parent segments onto the split vertex.
                    let mut inherited: Vec<u32> = Vec::new();
                    for parent_pt in [a0, a1, b0, b1] {
                        if let Some(ts) = point_tags.get(&parent_pt) {
                            for &t in ts {
                                if !inherited.contains(&t) {
                                    inherited.push(t);
                                }
                            }
                        }
                    }
                    let dst_tags = point_tags.entry(ip).or_default();
                    for t in inherited {
                        dst_tags.insert(t);
                    }
                    if ip != a0 && ip != a1 {
                        splits[i].push(ip);
                        any_cross = true;
                    }
                    if ip != b0 && ip != b1 {
                        splits[j].push(ip);
                        any_cross = true;
                    }
                }
            }
        }
        if !any_cross {
            break;
        }
        let mut next_segs = Vec::with_capacity(segs.len() + 16);
        for (idx, (a0, a1, tag)) in segs.into_iter().enumerate() {
            if splits[idx].is_empty() {
                next_segs.push((a0, a1, tag));
            } else {
                let mut chain = splits[idx].clone();
                chain.push(a0);
                chain.push(a1);
                chain.sort_by_key(|p| p.dist_sq_i128(a0));
                chain.dedup();
                for w in chain.windows(2) {
                    if w[0] != w[1] {
                        next_segs.push((w[0], w[1], tag));
                    }
                }
            }
        }
        segs = next_segs;
    }

    // Build deterministic vertex array sorted by `(x, y)`.
    let mut pt_to_idx: BTreeMap<FixedPt, usize> = BTreeMap::new();
    let mut vertices = Vec::with_capacity(point_tags.len());
    for (fp, tags) in point_tags {
        let idx = vertices.len();
        pt_to_idx.insert(fp, idx);
        vertices.push(CdtVertex {
            pt: fp.to_point(),
            fixed: fp,
            tags: tags.into_iter().collect(),
        });
    }

    // Pass 2: Split any constraint segment containing collinear interior vertices.
    let mut constraint_map: BTreeMap<(usize, usize), BTreeSet<u32>> = BTreeMap::new();
    for (a, b, seg_tag) in segs {
        let min_x = a.x.min(b.x);
        let max_x = a.x.max(b.x);
        let min_y = a.y.min(b.y);
        let max_y = a.y.max(b.y);

        // Binary-search range in `vertices` since `vertices` is sorted by `(x, y)`!
        let lo = vertices.partition_point(|v| v.fixed.x < min_x);
        let hi = vertices.partition_point(|v| v.fixed.x <= max_x);

        let mut chain_pts: Vec<FixedPt> = Vec::new();
        chain_pts.push(a);
        chain_pts.push(b);
        for v in &vertices[lo..hi] {
            let p = v.fixed;
            if p.y >= min_y && p.y <= max_y && point_strictly_on_segment_fixed(p, a, b) {
                chain_pts.push(p);
            }
        }
        chain_pts.sort_by_key(|p| p.dist_sq_i128(a));
        chain_pts.dedup();

        for pair in chain_pts.windows(2) {
            if let (Some(&u), Some(&v)) = (pt_to_idx.get(&pair[0]), pt_to_idx.get(&pair[1])) {
                if u != v {
                    let key = if u < v { (u, v) } else { (v, u) };
                    let entry = constraint_map.entry(key).or_default();
                    if seg_tag != 0 {
                        entry.insert(seg_tag);
                    }
                }
            }
        }
    }

    let constraints = constraint_map
        .into_iter()
        .map(|(k, s)| (k, s.into_iter().collect()))
        .collect();
    (vertices, constraints)
}

#[derive(Debug, Clone)]
struct WorkTri {
    v: [usize; 3],
    nbr: [Option<(usize, u8)>; 3],
    constrained: [bool; 3],
    alive: bool,
}

#[inline]
fn set_neighbor_link(
    tris: &mut [WorkTri],
    target: Option<(usize, u8)>,
    new_link: Option<(usize, u8)>,
) {
    if let Some((ti, ei)) = target {
        tris[ti].nbr[ei as usize] = new_link;
    }
}

/// Flip shared edge `(t1, e1)` iff the incident quad is strictly convex; returns `Some((a, d))`
/// (the newly created diagonal vertex pair) when flipped.
fn flip_shared_edge(
    tris: &mut [WorkTri],
    all_pts: &[FixedPt],
    t1: usize,
    e1: u8,
) -> Option<(usize, usize)> {
    let e1u = e1 as usize;
    let (t2, e2) = tris[t1].nbr[e1u]?;
    let e2u = e2 as usize;

    let e1_next = (e1u + 1) % 3;
    let e1_prev = (e1u + 2) % 3;
    let e2_next = (e2u + 1) % 3;
    let e2_prev = (e2u + 2) % 3;

    let b = tris[t1].v[e1u];
    let c = tris[t1].v[e1_next];
    let a = tris[t1].v[e1_prev];
    let d = tris[t2].v[e2_prev];

    // Quad `(a, b, d, c)` is strictly convex iff both `[a, b, d]` and `[d, c, a]` are strictly CCW!
    if orient2d_fixed(all_pts[a], all_pts[b], all_pts[d]) <= 0
        || orient2d_fixed(all_pts[d], all_pts[c], all_pts[a]) <= 0
    {
        return None;
    }

    let n_ab = tris[t1].nbr[e1_prev];
    let c_ab = tris[t1].constrained[e1_prev];
    let n_ca = tris[t1].nbr[e1_next];
    let c_ca = tris[t1].constrained[e1_next];

    let n_bd = tris[t2].nbr[e2_next];
    let c_bd = tris[t2].constrained[e2_next];
    let n_dc = tris[t2].nbr[e2_prev];
    let c_dc = tris[t2].constrained[e2_prev];

    tris[t1].v = [a, b, d];
    tris[t1].nbr = [n_ab, n_bd, Some((t2, 2))];
    tris[t1].constrained = [c_ab, c_bd, false];

    tris[t2].v = [d, c, a];
    tris[t2].nbr = [n_dc, n_ca, Some((t1, 2))];
    tris[t2].constrained = [c_dc, c_ca, false];

    set_neighbor_link(tris, n_ab, Some((t1, 0)));
    set_neighbor_link(tris, n_bd, Some((t1, 1)));
    set_neighbor_link(tris, n_dc, Some((t2, 0)));
    set_neighbor_link(tris, n_ca, Some((t2, 1)));

    Some((a, d))
}

fn legalize_delaunay(
    tris: &mut [WorkTri],
    all_pts: &[FixedPt],
    real_vert_count: usize,
    stack: &mut Vec<(usize, u8)>,
) {
    while let Some((t1, e1)) = stack.pop() {
        let e1u = e1 as usize;
        if !tris[t1].alive || tris[t1].constrained[e1u] {
            continue;
        }
        let Some((t2, e2)) = tris[t1].nbr[e1u] else {
            continue;
        };
        let e2u = e2 as usize;
        let b = tris[t1].v[e1u];
        let c = tris[t1].v[(e1u + 1) % 3];
        let a = tris[t1].v[(e1u + 2) % 3];
        let d = tris[t2].v[(e2u + 2) % 3];

        // Exact symbolic-infinity Delaunay rule for super-triangle vertices (`>= real_vert_count`):
        // - Never replace a real edge `(b, c)` with a super-triangle diagonal `(a, d)`.
        // - Always replace a super-triangle edge `(b, c)` with a real convex-hull diagonal `(a, d)`.
        let bc_real = b < real_vert_count && c < real_vert_count;
        let ad_real = a < real_vert_count && d < real_vert_count;
        if bc_real && !ad_real {
            continue;
        }

        if orient2d_fixed(all_pts[a], all_pts[b], all_pts[d]) <= 0
            || orient2d_fixed(all_pts[d], all_pts[c], all_pts[a]) <= 0
        {
            continue;
        }

        let should_flip = if !bc_real && ad_real {
            true
        } else {
            incircle_fixed(all_pts[a], all_pts[b], all_pts[c], all_pts[d]) > 0
        };

        if should_flip && flip_shared_edge(tris, all_pts, t1, e1).is_some() {
            // After flip: `t1 = [a, b, d]` (edge 1 is `b -> d`) and `t2 = [d, c, a]` (edge 0 is `d -> c`).
            stack.push((t1, 1));
            stack.push((t2, 0));
        }
    }
}

fn locate_containing_tri(
    tris: &[WorkTri],
    all_pts: &[FixedPt],
    start_tri: usize,
    p: FixedPt,
) -> Option<(usize, [i128; 3])> {
    let mut cur = if start_tri < tris.len() && tris[start_tri].alive {
        start_tri
    } else {
        tris.iter().position(|t| t.alive)?
    };

    let max_steps = tris.len().min(2048) + 16;
    for _ in 0..max_steps {
        let v = tris[cur].v;
        let o0 = orient2d_fixed(all_pts[v[0]], all_pts[v[1]], p);
        let o1 = orient2d_fixed(all_pts[v[1]], all_pts[v[2]], p);
        let o2 = orient2d_fixed(all_pts[v[2]], all_pts[v[0]], p);
        let orients = [o0, o1, o2];

        if o0 >= 0 && o1 >= 0 && o2 >= 0 {
            return Some((cur, orients));
        }
        // Step across the most negative edge to move monotonically toward `p`.
        let mut best_e = None;
        let mut min_o = 0i128;
        for (e, &ov) in orients.iter().enumerate() {
            if ov < min_o {
                if let Some((nt, _)) = tris[cur].nbr[e] {
                    min_o = ov;
                    best_e = Some(nt);
                }
            }
        }
        if let Some(nt) = best_e {
            cur = nt;
        } else {
            break;
        }
    }

    // Fallback exhaustive scan over alive triangles
    for (ti, tri) in tris.iter().enumerate() {
        if !tri.alive {
            continue;
        }
        let v = tri.v;
        let o0 = orient2d_fixed(all_pts[v[0]], all_pts[v[1]], p);
        let o1 = orient2d_fixed(all_pts[v[1]], all_pts[v[2]], p);
        let o2 = orient2d_fixed(all_pts[v[2]], all_pts[v[0]], p);
        if o0 >= 0 && o1 >= 0 && o2 >= 0 {
            return Some((ti, [o0, o1, o2]));
        }
    }
    None
}

fn triangulate_pslg(
    vertices: Vec<CdtVertex>,
    constraints: &BTreeMap<(usize, usize), Vec<u32>>,
) -> CdtMesh {
    let n = vertices.len();
    let mut min_x = vertices[0].fixed.x;
    let mut max_x = min_x;
    let mut min_y = vertices[0].fixed.y;
    let mut max_y = min_y;
    let mut all_pts = Vec::with_capacity(n + 3);
    for v in &vertices {
        min_x = min_x.min(v.fixed.x);
        max_x = max_x.max(v.fixed.x);
        min_y = min_y.min(v.fixed.y);
        max_y = max_y.max(v.fixed.y);
        all_pts.push(v.fixed);
    }

    let span = (max_x - min_x).max(max_y - min_y).max(500_000); // >= 50 mm
    let mid_x = min_x + (max_x - min_x) / 2;
    let mid_y = min_y + (max_y - min_y) / 2;
    // Super-triangle vertices `n, n+1, n+2` in strict CCW order
    all_pts.push(FixedPt::new(mid_x - 6 * span, mid_y - 4 * span));
    all_pts.push(FixedPt::new(mid_x + 6 * span, mid_y - 4 * span));
    all_pts.push(FixedPt::new(mid_x, mid_y + 7 * span));

    let mut tris = Vec::with_capacity(2 * n + 8);
    tris.push(WorkTri {
        v: [n, n + 1, n + 2],
        nbr: [None, None, None],
        constrained: [false; 3],
        alive: true,
    });

    let mut last_tri = 0usize;
    let mut legalize_stack: Vec<(usize, u8)> = Vec::with_capacity(64);

    // 1. Incremental Delaunay point insertion
    for vi in 0..n {
        let p = all_pts[vi];
        let Some((ti, orients)) = locate_containing_tri(&tris, &all_pts, last_tri, p) else {
            continue;
        };

        let zero_edge = orients.iter().position(|&o| o == 0);
        if let Some(e1u) = zero_edge {
            let v0 = tris[ti].v[e1u];
            let v1 = tris[ti].v[(e1u + 1) % 3];
            if p == all_pts[v0] || p == all_pts[v1] {
                continue;
            }
            let e1_next = (e1u + 1) % 3;
            let e1_prev = (e1u + 2) % 3;
            let a = tris[ti].v[e1_prev];
            let n_v1_a = tris[ti].nbr[e1_next];
            let c_v1_a = tris[ti].constrained[e1_next];
            let n_a_v0 = tris[ti].nbr[e1_prev];
            let c_a_v0 = tris[ti].constrained[e1_prev];
            let c_shared = tris[ti].constrained[e1u];

            if let Some((t2, e2)) = tris[ti].nbr[e1u] {
                let e2u = e2 as usize;
                let e2_next = (e2u + 1) % 3;
                let e2_prev = (e2u + 2) % 3;
                let d = tris[t2].v[e2_prev];
                let n_v0_d = tris[t2].nbr[e2_next];
                let c_v0_d = tris[t2].constrained[e2_next];
                let n_d_v1 = tris[t2].nbr[e2_prev];
                let c_d_v1 = tris[t2].constrained[e2_prev];

                // Split quad `(ti, t2)` into 4 CCW triangles: `ti, t2, t3, t4` around `vi`:
                // `ti = [a, v0, vi]`, `t3 = [a, vi, v1]`, `t2 = [d, vi, v0]`, `t4 = [d, v1, vi]`.
                let t3 = tris.len();
                let t4 = t3 + 1;

                tris[ti] = WorkTri {
                    v: [a, v0, vi],
                    nbr: [n_a_v0, Some((t2, 1)), Some((t3, 0))],
                    constrained: [c_a_v0, c_shared, false],
                    alive: true,
                };
                tris[t2] = WorkTri {
                    v: [d, vi, v0],
                    nbr: [Some((t4, 2)), Some((ti, 1)), n_v0_d],
                    constrained: [false, c_shared, c_v0_d],
                    alive: true,
                };
                tris.push(WorkTri {
                    v: [a, vi, v1],
                    nbr: [Some((ti, 2)), Some((t4, 1)), n_v1_a],
                    constrained: [false, c_shared, c_v1_a],
                    alive: true,
                });
                tris.push(WorkTri {
                    v: [d, v1, vi],
                    nbr: [n_d_v1, Some((t3, 1)), Some((t2, 0))],
                    constrained: [c_d_v1, c_shared, false],
                    alive: true,
                });

                set_neighbor_link(&mut tris, n_a_v0, Some((ti, 0)));
                set_neighbor_link(&mut tris, n_v0_d, Some((t2, 2)));
                set_neighbor_link(&mut tris, n_v1_a, Some((t3, 2)));
                set_neighbor_link(&mut tris, n_d_v1, Some((t4, 0)));

                last_tri = ti;
                legalize_stack.push((ti, 0));
                legalize_stack.push((t2, 2));
                legalize_stack.push((t3, 2));
                legalize_stack.push((t4, 0));
                legalize_delaunay(&mut tris, &all_pts, n, &mut legalize_stack);
            } else {
                // Hull boundary edge split into 2 triangles: `ti = [a, v0, vi]`, `t3 = [a, vi, v1]`
                let t3 = tris.len();
                tris[ti] = WorkTri {
                    v: [a, v0, vi],
                    nbr: [n_a_v0, None, Some((t3, 0))],
                    constrained: [c_a_v0, c_shared, false],
                    alive: true,
                };
                tris.push(WorkTri {
                    v: [a, vi, v1],
                    nbr: [Some((ti, 2)), None, n_v1_a],
                    constrained: [false, c_shared, c_v1_a],
                    alive: true,
                });
                set_neighbor_link(&mut tris, n_a_v0, Some((ti, 0)));
                set_neighbor_link(&mut tris, n_v1_a, Some((t3, 2)));
                last_tri = ti;
                legalize_stack.push((ti, 0));
                legalize_stack.push((t3, 2));
                legalize_delaunay(&mut tris, &all_pts, n, &mut legalize_stack);
            }
        } else {
            // Strictly inside triangle `ti = [v0, v1, v2]` -> split into 3 CCW triangles
            let [v0, v1, v2] = tris[ti].v;
            let [n0, n1, n2] = tris[ti].nbr;
            let [c0, c1, c2] = tris[ti].constrained;

            let t_b = tris.len();
            let t_c = t_b + 1;

            tris[ti] = WorkTri {
                v: [v0, v1, vi],
                nbr: [n0, Some((t_b, 2)), Some((t_c, 1))],
                constrained: [c0, false, false],
                alive: true,
            };
            tris.push(WorkTri {
                v: [v1, v2, vi],
                nbr: [n1, Some((t_c, 2)), Some((ti, 1))],
                constrained: [c1, false, false],
                alive: true,
            });
            tris.push(WorkTri {
                v: [v2, v0, vi],
                nbr: [n2, Some((ti, 2)), Some((t_b, 1))],
                constrained: [c2, false, false],
                alive: true,
            });

            set_neighbor_link(&mut tris, n0, Some((ti, 0)));
            set_neighbor_link(&mut tris, n1, Some((t_b, 0)));
            set_neighbor_link(&mut tris, n2, Some((t_c, 0)));

            last_tri = ti;
            legalize_stack.push((ti, 0));
            legalize_stack.push((t_b, 0));
            legalize_stack.push((t_c, 0));
            legalize_delaunay(&mut tris, &all_pts, n, &mut legalize_stack);
        }
    }

    // 2. Enforce PSLG constrained segments via Sloan's edge-flip recovery
    if !constraints.is_empty() {
        let mut vert_tris: Vec<Vec<usize>> = vec![Vec::new(); n + 3];
        for (ti, tri) in tris.iter().enumerate() {
            if tri.alive {
                for &v in &tri.v {
                    vert_tris[v].push(ti);
                }
            }
        }

        for &(u, v) in constraints.keys() {
            enforce_constraint_edge(
                &mut tris,
                &mut vert_tris,
                &all_pts,
                n,
                u,
                v,
                &mut legalize_stack,
            );
        }
    }

    // 3. Remove super-triangle triangles and build compact CdtMesh
    let mut old_to_new: Vec<Option<usize>> = vec![None; tris.len()];
    let mut new_count = 0usize;
    for (ti, tri) in tris.iter().enumerate() {
        if tri.alive && tri.v.iter().all(|&vi| vi < n) {
            old_to_new[ti] = Some(new_count);
            new_count += 1;
        }
    }

    let mut out_tris: Vec<CdtTriangle> = Vec::with_capacity(new_count);
    let mut edge_to_portal: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    let mut portals: Vec<CdtPortal> = Vec::new();

    for (old_ti, tri) in tris.iter().enumerate() {
        let Some(new_ti) = old_to_new[old_ti] else {
            continue;
        };
        let mut mapped_nbrs = [None; 3];
        let mut tri_portals = [0usize; 3];
        let mut tri_constrained = [false; 3];

        for e in 0..3 {
            let va = tri.v[e];
            let vb = tri.v[(e + 1) % 3];
            let key = if va < vb { (va, vb) } else { (vb, va) };
            let ctags = constraints.get(&key).cloned();
            let is_c = tri.constrained[e] || ctags.is_some();
            tri_constrained[e] = is_c;

            mapped_nbrs[e] = tri.nbr[e].and_then(|(ot, _)| old_to_new[ot]);

            let p_idx = if let Some(&existing) = edge_to_portal.get(&key) {
                if portals[existing].tri_a != new_ti {
                    portals[existing].tri_b = Some(new_ti);
                }
                if is_c {
                    portals[existing].constrained = true;
                }
                existing
            } else {
                let idx = portals.len();
                let pa = vertices[key.0].pt;
                let pb = vertices[key.1].pt;
                portals.push(CdtPortal {
                    v0: key.0,
                    v1: key.1,
                    tri_a: new_ti,
                    tri_b: None,
                    constrained: is_c,
                    constraint_tags: ctags.unwrap_or_default(),
                    length_mm: pa.dist(pb),
                    midpoint: pa.lerp(pb, 0.5),
                });
                edge_to_portal.insert(key, idx);
                idx
            };
            tri_portals[e] = p_idx;
        }

        let p0 = vertices[tri.v[0]].pt;
        let p1 = vertices[tri.v[1]].pt;
        let p2 = vertices[tri.v[2]].pt;
        // Keep exact f64 barycenter so sliver triangles along boundaries do not snap onto Edge.Cuts.
        let centroid = Point2D::new((p0.u + p1.u + p2.u) / 3.0, (p0.v + p1.v + p2.v) / 3.0);

        out_tris.push(CdtTriangle {
            v: tri.v,
            neighbors: mapped_nbrs,
            portals: tri_portals,
            constrained: tri_constrained,
            centroid,
        });
    }

    CdtMesh {
        vertices,
        triangles: out_tris,
        portals,
    }
}

fn find_tri_edge(
    tris: &[WorkTri],
    vert_tris: &[Vec<usize>],
    x: usize,
    y: usize,
) -> Option<(usize, u8)> {
    for &ti in &vert_tris[x] {
        if !tris[ti].alive {
            continue;
        }
        for e in 0..3 {
            let a = tris[ti].v[e];
            let b = tris[ti].v[(e + 1) % 3];
            if (a == x && b == y) || (a == y && b == x) {
                return Some((ti, e as u8));
            }
        }
    }
    None
}

fn mark_edge_constrained(tris: &mut [WorkTri], t1: usize, e1: u8) {
    let e1u = e1 as usize;
    tris[t1].constrained[e1u] = true;
    if let Some((t2, e2)) = tris[t1].nbr[e1u] {
        tris[t2].constrained[e2 as usize] = true;
    }
}

fn update_vert_tris_on_flip(
    vert_tris: &mut [Vec<usize>],
    t1: usize,
    t2: usize,
    old_b: usize,
    old_c: usize,
    new_a: usize,
    new_d: usize,
) {
    // After flip: `t1 = [a, b, d]` (lost `c`, gained `d`), `t2 = [d, c, a]` (lost `b`, gained `a`).
    vert_tris[old_c].retain(|&t| t != t1);
    if !vert_tris[new_d].contains(&t1) {
        vert_tris[new_d].push(t1);
    }
    vert_tris[old_b].retain(|&t| t != t2);
    if !vert_tris[new_a].contains(&t2) {
        vert_tris[new_a].push(t2);
    }
}

fn enforce_constraint_edge(
    tris: &mut [WorkTri],
    vert_tris: &mut [Vec<usize>],
    all_pts: &[FixedPt],
    real_vert_count: usize,
    u: usize,
    v: usize,
    _stack: &mut Vec<(usize, u8)>,
) {
    if let Some((ti, ei)) = find_tri_edge(tris, vert_tris, u, v) {
        mark_edge_constrained(tris, ti, ei);
        return;
    }

    let pu = all_pts[u];
    let pv = all_pts[v];

    // Locate the triangle incident to `u` whose opposite edge `(p -> q)` crosses segment `u -> v`.
    // In CCW triangle `(u, p, q)`, ray `u -> v` lies strictly between `u -> p` and `u -> q` iff
    // `orient2d(u, p, v) > 0 && orient2d(u, v, q) > 0` (i.e. `orient2d(u, v, p) < 0 && orient2d(u, v, q) > 0`).
    let mut start_cross: Option<(usize, u8)> = None;
    for &ti in &vert_tris[u] {
        if !tris[ti].alive {
            continue;
        }
        let Some(pos_u) = tris[ti].v.iter().position(|&x| x == u) else {
            continue;
        };
        let p = tris[ti].v[(pos_u + 1) % 3];
        let q = tris[ti].v[(pos_u + 2) % 3];
        if orient2d_fixed(pu, pv, all_pts[p]) < 0 && orient2d_fixed(pu, pv, all_pts[q]) > 0 {
            start_cross = Some((ti, ((pos_u + 1) % 3) as u8));
            break;
        }
    }

    let Some((mut cur_t, mut cur_e)) = start_cross else {
        return;
    };

    // Collect every interior edge crossed along `u -> v`.
    let mut queue: VecDeque<(usize, usize)> = VecDeque::new();
    let max_walk = tris.len() + 4;
    for _ in 0..max_walk {
        let va = tris[cur_t].v[cur_e as usize];
        let vb = tris[cur_t].v[(cur_e as usize + 1) % 3];
        let key = if va < vb { (va, vb) } else { (vb, va) };
        queue.push_back(key);

        let Some((next_t, enter_e)) = tris[cur_t].nbr[cur_e as usize] else {
            break;
        };
        let opp_v = tris[next_t].v[(enter_e as usize + 2) % 3];
        if opp_v == v {
            break;
        }
        // Determine which of the other two edges of `next_t` is crossed by `u -> v`
        let o_opp = orient2d_fixed(pu, pv, all_pts[opp_v]);
        // In `next_t`, `enter_e` goes `vb -> va` (`orient(u, v, vb) > 0` and `orient(u, v, va) < 0` since `cur_t` had `va = p (<0), vb = q (>0)`!).
        if o_opp < 0 {
            // Crossing exits across `opp_v -> vb`, which is `(enter_e + 2) % 3`
            cur_t = next_t;
            cur_e = ((enter_e as usize + 2) % 3) as u8;
        } else {
            // Crossing exits across `va -> opp_v`, which is `(enter_e + 1) % 3`
            cur_t = next_t;
            cur_e = ((enter_e as usize + 1) % 3) as u8;
        }
    }

    let mut new_edges: Vec<(usize, usize)> = Vec::new();
    let mut stall_count = 0usize;

    while let Some((x, y)) = queue.pop_front() {
        let Some((t1, e1)) = find_tri_edge(tris, vert_tris, x, y) else {
            stall_count = 0;
            continue;
        };
        if tris[t1].constrained[e1 as usize] {
            stall_count = 0;
            continue;
        }
        let Some((t2, e2)) = tris[t1].nbr[e1 as usize] else {
            stall_count = 0;
            continue;
        };
        let old_b = tris[t1].v[e1 as usize];
        let old_c = tris[t1].v[(e1 as usize + 1) % 3];
        let new_a = tris[t1].v[(e1 as usize + 2) % 3];
        let new_d = tris[t2].v[(e2 as usize + 2) % 3];

        if let Some((a, d)) = flip_shared_edge(tris, all_pts, t1, e1) {
            update_vert_tris_on_flip(vert_tris, t1, t2, old_b, old_c, new_a, new_d);
            stall_count = 0;
            let key_ad = if a < d { (a, d) } else { (d, a) };
            let target = if u < v { (u, v) } else { (v, u) };
            if key_ad == target {
                mark_edge_constrained(tris, t1, 2);
            } else if segments_properly_cross_fixed(all_pts[a], all_pts[d], pu, pv) {
                queue.push_back(key_ad);
            } else {
                new_edges.push(key_ad);
            }
        } else {
            queue.push_back((x, y));
            stall_count += 1;
            if stall_count > queue.len() + 2 {
                break;
            }
        }
    }

    if let Some((ti, ei)) = find_tri_edge(tris, vert_tris, u, v) {
        mark_edge_constrained(tris, ti, ei);
    }

    // Restore Delaunay condition on newly flipped non-constrained edges (updating flipped edge keys in-place)
    let mut changed = true;
    let mut guard = 0usize;
    while changed && guard < 16 {
        changed = false;
        guard += 1;
        for edge_slot in &mut new_edges {
            let (x, y) = *edge_slot;
            let Some((t1, e1)) = find_tri_edge(tris, vert_tris, x, y) else {
                continue;
            };
            if tris[t1].constrained[e1 as usize] {
                continue;
            }
            let Some((t2, e2)) = tris[t1].nbr[e1 as usize] else {
                continue;
            };
            let b = tris[t1].v[e1 as usize];
            let c = tris[t1].v[(e1 as usize + 1) % 3];
            let a = tris[t1].v[(e1 as usize + 2) % 3];
            let d = tris[t2].v[(e2 as usize + 2) % 3];
            if d >= real_vert_count
                && a < real_vert_count
                && b < real_vert_count
                && c < real_vert_count
            {
                continue;
            }
            if incircle_fixed(all_pts[a], all_pts[b], all_pts[c], all_pts[d]) > 0 {
                if let Some((fa, fd)) = flip_shared_edge(tris, all_pts, t1, e1) {
                    update_vert_tris_on_flip(vert_tris, t1, t2, b, c, a, d);
                    *edge_slot = if fa < fd { (fa, fd) } else { (fd, fa) };
                    changed = true;
                }
            }
        }
    }
}

#[inline]
fn cross_2d_f64(o: Point2D, a: Point2D, b: Point2D) -> f64 {
    (a.u - o.u) * (b.v - o.v) - (a.v - o.v) * (b.u - o.u)
}

/// Compute the exact taut Euclidean rubber-band shortest path from `start` to `goal` through
/// an ordered sequence of oriented portal segments `portals` (`(left, right)` as seen walking
/// from `start` to `goal`) using the $O(k)$ Funnel Algorithm.
pub fn funnel_shortest_path(
    start: Point2D,
    goal: Point2D,
    portals: &[(Point2D, Point2D)],
) -> Vec<Point2D> {
    if portals.is_empty() {
        return if start.dist(goal) <= 1e-7 {
            vec![start]
        } else {
            vec![start, goal]
        };
    }

    let mut all_portals: Vec<(Point2D, Point2D)> = Vec::with_capacity(portals.len() + 1);
    all_portals.extend_from_slice(portals);
    all_portals.push((goal, goal));

    let mut path = vec![start];
    let mut apex = start;
    let mut left_idx = 0usize;
    let mut right_idx = 0usize;
    let mut portal_left = all_portals[0].0;
    let mut portal_right = all_portals[0].1;

    let mut i = 1usize;
    while i < all_portals.len() {
        let (new_left, new_right) = all_portals[i];

        // 1. Update right funnel leg
        if cross_2d_f64(apex, portal_right, new_right) >= -1e-12 {
            if apex.dist(portal_left) <= 1e-9 || cross_2d_f64(apex, portal_left, new_right) <= 1e-12
            {
                portal_right = new_right;
                right_idx = i;
            } else {
                // `new_right` crossed over `portal_left` -> emit `portal_left` as new apex
                if path.last().is_none_or(|p| p.dist(portal_left) > 1e-7) {
                    path.push(portal_left);
                }
                apex = portal_left;
                let restart = left_idx;
                portal_left = apex;
                portal_right = apex;
                left_idx = restart;
                right_idx = restart;
                i = restart + 1;
                continue;
            }
        }

        // 2. Update left funnel leg
        if cross_2d_f64(apex, portal_left, new_left) <= 1e-12 {
            if apex.dist(portal_right) <= 1e-9
                || cross_2d_f64(apex, portal_right, new_left) >= -1e-12
            {
                portal_left = new_left;
                left_idx = i;
            } else {
                // `new_left` crossed over `portal_right` -> emit `portal_right` as new apex
                if path.last().is_none_or(|p| p.dist(portal_right) > 1e-7) {
                    path.push(portal_right);
                }
                apex = portal_right;
                let restart = right_idx;
                portal_left = apex;
                portal_right = apex;
                left_idx = restart;
                right_idx = restart;
                i = restart + 1;
                continue;
            }
        }

        i += 1;
    }

    if path.last().is_none_or(|p| p.dist(goal) > 1e-7) {
        path.push(goal);
    }
    path
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_exact_predicates_orient_and_incircle() {
        let a = FixedPt::from_point(Point2D::new(1.0, 0.0));
        let b = FixedPt::from_point(Point2D::new(0.0, 1.0));
        let c = FixedPt::from_point(Point2D::new(-1.0, 0.0));
        assert!(orient2d_fixed(a, b, c) > 0);
        assert!(orient2d_fixed(c, b, a) < 0);

        let inside = FixedPt::from_point(Point2D::new(0.0, 0.0));
        let cocircular = FixedPt::from_point(Point2D::new(0.0, -1.0));
        let outside = FixedPt::from_point(Point2D::new(0.0, -2.0));
        assert!(incircle_fixed(a, b, c, inside) > 0);
        assert_eq!(incircle_fixed(a, b, c, cocircular), 0);
        assert!(incircle_fixed(a, b, c, outside) < 0);
    }

    #[test]
    fn test_cdt_collinear_qfn_rows_and_constrained_obstacles() {
        let mut builder = CdtBuilder::new();
        // Board outline
        builder.add_constraint_polygon(
            &[
                Point2D::new(0.0, 0.0),
                Point2D::new(30.0, 0.0),
                Point2D::new(30.0, 20.0),
                Point2D::new(0.0, 20.0),
            ],
            1,
            100,
        );
        // Strictly collinear 0.40 mm QFN pad row (20 pins!)
        for k in 0..20 {
            let u = 6.0 + (k as f64) * 0.40;
            builder.add_point(Point2D::new(u, 10.0), 10 + k as u32);
        }
        // Diagonal obstacle constraint cutting across interior
        builder.add_constraint_segment(Point2D::new(5.0, 4.0), Point2D::new(24.0, 16.0), 2, 200);
        // Crossing constraint segment to verify PSLG auto-splitting
        builder.add_constraint_segment(Point2D::new(5.0, 16.0), Point2D::new(24.0, 4.0), 3, 300);

        let mesh = builder.build();
        assert!(mesh.triangles.len() > 30);

        // Every triangle must have strictly positive CCW area!
        for tri in &mesh.triangles {
            let a = mesh.vertices[tri.v[0]].fixed;
            let b = mesh.vertices[tri.v[1]].fixed;
            let c = mesh.vertices[tri.v[2]].fixed;
            assert!(
                orient2d_fixed(a, b, c) > 0,
                "Degenerate or inverted triangle"
            );
        }

        // Constrained segments from both crossing diagonals must exist in `mesh.portals`
        let c200 = mesh
            .portals
            .iter()
            .filter(|p| p.constrained && p.constraint_tags.contains(&200))
            .count();
        let c300 = mesh
            .portals
            .iter()
            .filter(|p| p.constrained && p.constraint_tags.contains(&300))
            .count();
        assert!(
            c200 >= 2,
            "Expected split constrained diagonal 200, got {c200}"
        );
        assert!(
            c300 >= 2,
            "Expected split constrained diagonal 300, got {c300}"
        );
    }

    #[test]
    fn test_funnel_shortest_path_wraps_obstacle_corner() {
        let start = Point2D::new(0.0, 0.0);
        let goal = Point2D::new(10.0, 0.0);

        // 1. Single dominant obstacle peak at (5, 5) with wider side portals at v = 2..8:
        //    chord (0,0)->(5,5) passes through u=3 at v=3 >= 2, so side portals pull taut!
        let portals_single_peak = vec![
            (Point2D::new(3.0, 8.0), Point2D::new(3.0, 2.0)),
            (Point2D::new(5.0, 8.0), Point2D::new(5.0, 5.0)),
            (Point2D::new(7.0, 8.0), Point2D::new(7.0, 2.0)),
        ];
        assert_eq!(
            funnel_shortest_path(start, goal, &portals_single_peak),
            vec![
                Point2D::new(0.0, 0.0),
                Point2D::new(5.0, 5.0),
                Point2D::new(10.0, 0.0),
            ]
        );

        // 2. Convex obstacle hull [(3, 4), (5, 5), (7, 4)]: taut rubber-band wraps all 3 corners!
        let portals_convex_dome = vec![
            (Point2D::new(3.0, 8.0), Point2D::new(3.0, 4.0)),
            (Point2D::new(5.0, 8.0), Point2D::new(5.0, 5.0)),
            (Point2D::new(7.0, 8.0), Point2D::new(7.0, 4.0)),
        ];
        assert_eq!(
            funnel_shortest_path(start, goal, &portals_convex_dome),
            vec![
                Point2D::new(0.0, 0.0),
                Point2D::new(3.0, 4.0),
                Point2D::new(5.0, 5.0),
                Point2D::new(7.0, 4.0),
                Point2D::new(10.0, 0.0),
            ]
        );

        // 3. Degenerate initial right leg at apex must NOT invert funnel cone:
        //    (7, 11) is strictly left of (5, 5)->(8, 10), so the taut path must wrap (8, 10) then (7, 11).
        assert_eq!(
            funnel_shortest_path(
                Point2D::new(5.0, 5.0),
                Point2D::new(8.5, 11.0),
                &[
                    (Point2D::new(8.0, 10.0), Point2D::new(5.0, 5.0)),
                    (Point2D::new(6.0, 12.0), Point2D::new(7.0, 11.0)),
                ],
            ),
            vec![
                Point2D::new(5.0, 5.0),
                Point2D::new(8.0, 10.0),
                Point2D::new(7.0, 11.0),
                Point2D::new(8.5, 11.0),
            ]
        );
    }

    #[test]
    fn test_cdt_preserves_skinny_convex_hull_and_crossing_tags() {
        // Skinny hull triangle near top edge must not be dented by finite super-triangle
        let mut b = CdtBuilder::new();
        for pt in [
            Point2D::new(0.0, 0.0),
            Point2D::new(50.0, 0.0),
            Point2D::new(50.0, 50.0),
            Point2D::new(0.0, 50.0),
            Point2D::new(25.0, 49.0),
        ] {
            b.add_point(pt, 1);
        }
        let mesh = b.build();
        assert!(
            mesh.locate_triangle(Point2D::new(25.0, 49.5)).is_some(),
            "Convex hull near top chord must not be dented by super-triangle"
        );

        // Intersecting constraint segments must propagate parent obstacle tags onto the split vertex
        let mut b2 = CdtBuilder::new();
        b2.add_constraint_segment(Point2D::new(0.0, 0.0), Point2D::new(10.0, 10.0), 77, 10);
        b2.add_constraint_segment(Point2D::new(0.0, 10.0), Point2D::new(10.0, 0.0), 88, 20);
        let mesh2 = b2.build();
        let center_v = mesh2
            .vertices
            .iter()
            .find(|v| v.pt.dist(Point2D::new(5.0, 5.0)) < 1e-3)
            .expect("intersection vertex at (5, 5)");
        assert!(
            center_v.tags.contains(&77) && center_v.tags.contains(&88),
            "Intersection split vertex must inherit both parent vertex tags, got {:?}",
            center_v.tags
        );
    }
}
