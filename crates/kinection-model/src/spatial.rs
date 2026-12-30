//! Spatial indexing (`FlatBvh`, `SpatialGrid2D`) and exact outward polygon / octilinear
//! Minkowski envelope construction shared by `kinection-place` and `kinection-route`.

use crate::geom::{polygon_signed_area, round4, Point2D, Rect2D};

#[derive(Debug, Clone)]
struct BvhNode {
    bbox: Rect2D,
    /// If `count > 0`, leaf spanning `items[start..start + count]`; otherwise internal node
    /// with children `left = start` and `right = start + 1` (or `right_child`).
    left_or_start: usize,
    right_child: usize,
    count: usize,
}

/// Contiguous, zero-pointer-chasing AABB Bounding Volume Hierarchy for $O(\log N)$ spatial queries.
#[derive(Debug, Clone, Default)]
pub struct FlatBvh {
    nodes: Vec<BvhNode>,
    items: Vec<(Rect2D, usize)>,
}

impl FlatBvh {
    pub fn build(mut entries: Vec<(Rect2D, usize)>) -> Self {
        if entries.is_empty() {
            return Self::default();
        }
        for (r, _) in &mut entries {
            *r = r.normalized();
        }
        let len = entries.len();
        let mut nodes = Vec::with_capacity(len * 2);
        Self::build_recursive(&mut nodes, &mut entries, 0, len);
        Self {
            nodes,
            items: entries,
        }
    }

    fn build_recursive(
        nodes: &mut Vec<BvhNode>,
        items: &mut [(Rect2D, usize)],
        start: usize,
        end: usize,
    ) -> usize {
        let mut bbox = items[start].0;
        for (r, _) in &items[(start + 1)..end] {
            bbox = bbox.union(*r);
        }
        let node_idx = nodes.len();
        let count = end - start;
        if count <= 4 {
            nodes.push(BvhNode {
                bbox,
                left_or_start: start,
                right_child: 0,
                count,
            });
            return node_idx;
        }

        nodes.push(BvhNode {
            bbox,
            left_or_start: 0,
            right_child: 0,
            count: 0,
        });

        let split_u = bbox.width() >= bbox.height();
        items[start..end].sort_by(|a, b| {
            let ca = if split_u {
                a.0.u0 + a.0.u1
            } else {
                a.0.v0 + a.0.v1
            };
            let cb = if split_u {
                b.0.u0 + b.0.u1
            } else {
                b.0.v0 + b.0.v1
            };
            ca.total_cmp(&cb).then_with(|| a.1.cmp(&b.1))
        });

        let mid = start + count / 2;
        let left = Self::build_recursive(nodes, items, start, mid);
        let right = Self::build_recursive(nodes, items, mid, end);
        nodes[node_idx].left_or_start = left;
        nodes[node_idx].right_child = right;
        node_idx
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    /// Append all item payload IDs whose bounding box intersects `query` (sorted & deduplicated
    /// is NOT automatic; caller may sort or deduplicate if items have duplicate IDs).
    pub fn query_rect(&self, query: Rect2D, out: &mut Vec<usize>) {
        out.clear();
        if self.nodes.is_empty() {
            return;
        }
        let q = query.normalized();
        let mut stack = [0usize; 64];
        let mut sp = 1usize;
        stack[0] = 0;

        while sp > 0 {
            sp -= 1;
            let node = &self.nodes[stack[sp]];
            if !node.bbox.intersects(q) {
                continue;
            }
            if node.count > 0 {
                for &(ib, payload) in
                    &self.items[node.left_or_start..(node.left_or_start + node.count)]
                {
                    if ib.intersects(q) {
                        out.push(payload);
                    }
                }
            } else if sp + 2 <= stack.len() {
                stack[sp] = node.right_child;
                stack[sp + 1] = node.left_or_start;
                sp += 2;
            }
        }
    }

    /// Query all items intersecting the bounding box of segment `a..b` expanded by `margin`.
    pub fn query_segment_bbox(&self, a: Point2D, b: Point2D, margin: f64, out: &mut Vec<usize>) {
        let query = Rect2D::new(a.u, a.v, b.u, b.v).expand(margin);
        self.query_rect(query, out);
    }
}

/// Dynamic 2D uniform bin spatial index for fast incremental updates during placement SA
/// and continuous geometric Push-and-Shove.
#[derive(Debug, Clone)]
pub struct SpatialGrid2D {
    u0: f64,
    v0: f64,
    inv_cell: f64,
    cols: usize,
    rows: usize,
    bins: Vec<Vec<usize>>,
    item_spans: Vec<Option<(usize, usize, usize, usize)>>,
}

impl SpatialGrid2D {
    pub fn new(bounds: Rect2D, cell_size_mm: f64, item_capacity: usize) -> Self {
        let b = bounds.normalized().expand(2.0);
        let cell = cell_size_mm
            .max(0.5)
            .max(b.width() / 256.0)
            .max(b.height() / 256.0);
        let cols = ((b.width() / cell).ceil() as usize).clamp(1, 256);
        let rows = ((b.height() / cell).ceil() as usize).clamp(1, 256);
        Self {
            u0: b.u0,
            v0: b.v0,
            inv_cell: 1.0 / cell,
            cols,
            rows,
            bins: vec![Vec::new(); cols * rows],
            item_spans: vec![None; item_capacity],
        }
    }

    #[inline]
    fn span_for(&self, rect: Rect2D) -> (usize, usize, usize, usize) {
        let r = rect.normalized();
        let x0 = (((r.u0 - self.u0) * self.inv_cell).floor() as isize)
            .clamp(0, self.cols as isize - 1) as usize;
        let x1 = (((r.u1 - self.u0) * self.inv_cell).floor() as isize)
            .clamp(0, self.cols as isize - 1) as usize;
        let y0 = (((r.v0 - self.v0) * self.inv_cell).floor() as isize)
            .clamp(0, self.rows as isize - 1) as usize;
        let y1 = (((r.v1 - self.v0) * self.inv_cell).floor() as isize)
            .clamp(0, self.rows as isize - 1) as usize;
        (x0, y0, x1.max(x0), y1.max(y0))
    }

    pub fn remove(&mut self, id: usize) {
        let Some(Some((x0, y0, x1, y1))) = self.item_spans.get_mut(id).map(Option::take) else {
            return;
        };
        for iy in y0..=y1 {
            let row_off = iy * self.cols;
            for ix in x0..=x1 {
                let bin = &mut self.bins[row_off + ix];
                if let Some(pos) = bin.iter().position(|&x| x == id) {
                    bin.swap_remove(pos);
                }
            }
        }
    }

    pub fn insert_or_update(&mut self, id: usize, bbox: Rect2D) {
        if id >= self.item_spans.len() {
            self.item_spans.resize(id + 1, None);
        }
        let new_span = self.span_for(bbox);
        if self.item_spans[id] == Some(new_span) {
            return;
        }
        self.remove(id);
        let (x0, y0, x1, y1) = new_span;
        for iy in y0..=y1 {
            let row_off = iy * self.cols;
            for ix in x0..=x1 {
                self.bins[row_off + ix].push(id);
            }
        }
        self.item_spans[id] = Some(new_span);
    }

    /// Collect unique candidate IDs overlapping the grid bins of `query` in deterministic ascending order.
    pub fn query_candidates(&self, query: Rect2D, out: &mut Vec<usize>) {
        out.clear();
        let (x0, y0, x1, y1) = self.span_for(query);
        if x0 == x1 && y0 == y1 {
            out.extend_from_slice(&self.bins[y0 * self.cols + x0]);
            out.sort_unstable();
            return;
        }
        for iy in y0..=y1 {
            let row_off = iy * self.cols;
            for ix in x0..=x1 {
                out.extend_from_slice(&self.bins[row_off + ix]);
            }
        }
        out.sort_unstable();
        out.dedup();
    }
}

/// Outward normal polygon offset with miter-limit beveling so sharp corners never explode
/// and non-square / L-shaped courtyards expand uniformly along every edge normal.
pub fn offset_polygon_outward(poly: &[Point2D], margin: f64) -> Vec<Point2D> {
    if poly.len() < 3 || margin.abs() <= 1e-9 {
        return poly.to_vec();
    }
    // Clean consecutive duplicate vertices and normalize orientation to CCW.
    let mut ring: Vec<Point2D> = Vec::with_capacity(poly.len());
    for &p in poly {
        if ring.last().is_none_or(|prev| prev.dist(p) > 1e-6) {
            ring.push(p);
        }
    }
    if ring.len() >= 2 && ring.first().unwrap().dist(*ring.last().unwrap()) <= 1e-6 {
        ring.pop();
    }
    if ring.len() < 3 {
        return poly.to_vec();
    }
    if polygon_signed_area(&ring) < 0.0 {
        ring.reverse();
    }

    let n = ring.len();
    // Outward unit normal of CCW edge `a -> b` is `(+(b.v - a.v), -(b.u - a.u)) / len`.
    let mut normals = Vec::with_capacity(n);
    for i in 0..n {
        let a = ring[i];
        let b = ring[(i + 1) % n];
        let du = b.u - a.u;
        let dv = b.v - a.v;
        let len = du.hypot(dv).max(1e-12);
        normals.push((dv / len, -du / len));
    }

    let miter_limit = margin.abs() * 1.45;
    let mut out = Vec::with_capacity(n * 2);

    for (i, &v) in ring.iter().enumerate() {
        let prev_e = (i + n - 1) % n;
        let cur_e = i;
        let n0 = normals[prev_e];
        let n1 = normals[cur_e];

        let p0 = Point2D::new(v.u + n0.0 * margin, v.v + n0.1 * margin);
        let p1 = Point2D::new(v.u + n1.0 * margin, v.v + n1.1 * margin);

        // Direction vectors of previous edge (`t0`) and current edge (`t1`)
        let t0 = (-n0.1, n0.0);
        let t1 = (-n1.1, n1.0);
        let denom = t0.0 * t1.1 - t0.1 * t1.0;

        if denom.abs() <= 1e-6 {
            let dot = t0.0 * t1.0 + t0.1 * t1.1;
            if dot < 0.0 {
                // 180-degree collinear hairpin reversal: emit both shifted endpoints instead of collapsing to `v`.
                out.push(p0);
                out.push(p1);
            } else {
                out.push(p0.lerp(p1, 0.5));
            }
            continue;
        }

        // Intersect adjacent shifted edge lines
        let dp = (p1.u - p0.u, p1.v - p0.v);
        let s = (dp.0 * t1.1 - dp.1 * t1.0) / denom;
        let miter = Point2D::new(p0.u + t0.0 * s, p0.v + t0.1 * s);

        let is_outer_corner = (margin > 0.0 && denom > 0.0) || (margin < 0.0 && denom < 0.0);
        let dist_v = miter.dist(v);
        if is_outer_corner && dist_v > miter_limit {
            // Bevel sharp convex (or inward-reflex) corner so clearance stays tight and clean
            out.push(p0);
            out.push(p1);
        } else if !is_outer_corner && dist_v > miter_limit {
            // Clamp acute reflex-corner miter so it never shoots an unbounded spike across the polygon
            let scale = miter_limit / dist_v.max(1e-9);
            out.push(Point2D::new(
                v.u + (miter.u - v.u) * scale,
                v.v + (miter.v - v.v) * scale,
            ));
        } else {
            out.push(miter);
        }
    }

    // Clip local self-intersecting reflex notch loops (e.g., narrow U-notches narrower than `2 * margin`)
    // so even-odd `point_in_polygon` never creates interior phantom holes.
    clip_local_self_intersections(&mut out);
    out
}

fn non_adjacent_seg_intersection(
    a0: Point2D,
    a1: Point2D,
    b0: Point2D,
    b1: Point2D,
) -> Option<Point2D> {
    let rx = a1.u - a0.u;
    let ry = a1.v - a0.v;
    let sx = b1.u - b0.u;
    let sy = b1.v - b0.v;
    let denom = rx * sy - ry * sx;
    if denom.abs() <= 1e-10 {
        return None;
    }
    let qpx = b0.u - a0.u;
    let qpy = b0.v - a0.v;
    let t = (qpx * sy - qpy * sx) / denom;
    let u = (qpx * ry - qpy * rx) / denom;
    if (-1e-6..=1.0 + 1e-6).contains(&t) && (-1e-6..=1.0 + 1e-6).contains(&u) {
        Some(Point2D::new(
            a0.u + t.clamp(0.0, 1.0) * rx,
            a0.v + t.clamp(0.0, 1.0) * ry,
        ))
    } else {
        None
    }
}

fn clip_local_self_intersections(ring: &mut Vec<Point2D>) {
    for _pass in 0..16 {
        let n = ring.len();
        if n < 4 {
            break;
        }
        let mut found: Option<(usize, usize, Point2D)> = None;
        'outer: for i in 0..n {
            let a0 = ring[i];
            let a1 = ring[(i + 1) % n];
            for j in (i + 2)..n {
                if i == 0 && j == n - 1 {
                    continue;
                }
                let b0 = ring[j];
                let b1 = ring[(j + 1) % n];
                if let Some(ip) = non_adjacent_seg_intersection(a0, a1, b0, b1) {
                    found = Some((i, j, ip));
                    break 'outer;
                }
            }
        }
        let Some((i, j, ip)) = found else {
            break;
        };
        let push_dedup = |dst: &mut Vec<Point2D>, pt: Point2D| {
            if dst.last().is_none_or(|p| p.dist(pt) > 1e-6) {
                dst.push(pt);
            }
        };
        // Build the two candidate closed loops split at `ip` and keep the larger positive-area loop.
        let mut loop_a = Vec::with_capacity(n);
        for &pt in &ring[..=i] {
            push_dedup(&mut loop_a, pt);
        }
        push_dedup(&mut loop_a, ip);
        for &pt in &ring[(j + 1)..] {
            push_dedup(&mut loop_a, pt);
        }
        if loop_a.len() >= 2 && loop_a[0].dist(*loop_a.last().unwrap()) <= 1e-6 {
            loop_a.pop();
        }

        let mut loop_b = Vec::with_capacity(n);
        push_dedup(&mut loop_b, ip);
        for &pt in &ring[(i + 1)..=j] {
            push_dedup(&mut loop_b, pt);
        }
        if loop_b.len() >= 2 && loop_b[0].dist(*loop_b.last().unwrap()) <= 1e-6 {
            loop_b.pop();
        }

        let area_a = polygon_signed_area(&loop_a);
        let area_b = polygon_signed_area(&loop_b);
        let next = if area_a >= area_b { loop_a } else { loop_b };
        if next.len() >= n {
            break;
        }
        *ring = next;
    }
}

/// Exact circumscribed regular octilinear octagon around `center` with apothem `radius`
/// (every edge is $0^\circ, 45^\circ, 90^\circ$ and has distance `>= radius` from `center`).
pub fn circumscribed_octagon(center: Point2D, radius: f64) -> [Point2D; 8] {
    let r = radius.max(0.0);
    // tan(22.5 deg) = sqrt(2) - 1
    let a = r * (std::f64::consts::SQRT_2 - 1.0);
    [
        Point2D::new(round4(center.u + r), round4(center.v - a)),
        Point2D::new(round4(center.u + r), round4(center.v + a)),
        Point2D::new(round4(center.u + a), round4(center.v + r)),
        Point2D::new(round4(center.u - a), round4(center.v + r)),
        Point2D::new(round4(center.u - r), round4(center.v + a)),
        Point2D::new(round4(center.u - r), round4(center.v - a)),
        Point2D::new(round4(center.u - a), round4(center.v - r)),
        Point2D::new(round4(center.u + a), round4(center.v - r)),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::point_to_polygon_boundary_distance;

    #[test]
    fn test_flat_bvh_and_spatial_grid_queries() {
        let rects: Vec<(Rect2D, usize)> = (0..50)
            .map(|i| {
                let u = (i % 10) as f64 * 5.0;
                let v = (i / 10) as f64 * 5.0;
                (Rect2D::new(u, v, u + 3.0, v + 3.0), i)
            })
            .collect();

        let bvh = FlatBvh::build(rects.clone());
        let mut hits = Vec::new();
        bvh.query_rect(Rect2D::new(4.0, 4.0, 11.0, 11.0), &mut hits);
        hits.sort_unstable();
        let expected: Vec<usize> = rects
            .iter()
            .filter(|(r, _)| r.intersects(Rect2D::new(4.0, 4.0, 11.0, 11.0)))
            .map(|(_, id)| *id)
            .collect();
        assert_eq!(hits, expected);

        let mut grid = SpatialGrid2D::new(Rect2D::new(0.0, 0.0, 60.0, 30.0), 4.0, 50);
        for &(r, id) in &rects {
            grid.insert_or_update(id, r);
        }
        let mut cands = Vec::new();
        grid.query_candidates(Rect2D::new(4.0, 4.0, 11.0, 11.0), &mut cands);
        for id in &expected {
            assert!(cands.contains(id));
        }
    }

    #[test]
    fn test_offset_polygon_outward_l_shape_and_octagon() {
        // Non-convex L-shaped courtyard where centroid radial scaling would distort badly
        let l_poly = vec![
            Point2D::new(0.0, 0.0),
            Point2D::new(10.0, 0.0),
            Point2D::new(10.0, 3.0),
            Point2D::new(3.0, 3.0),
            Point2D::new(3.0, 10.0),
            Point2D::new(0.0, 10.0),
        ];
        let off = offset_polygon_outward(&l_poly, 0.5);
        assert!(polygon_signed_area(&off) > polygon_signed_area(&l_poly));

        let oct = circumscribed_octagon(Point2D::new(10.0, 20.0), 1.0);
        let d = point_to_polygon_boundary_distance(Point2D::new(10.0, 20.0), &oct);
        assert!(
            (d - 1.0).abs() < 1e-3,
            "Octagon apothem expected 1.0, got {d}"
        );

        // Narrow U-notch (width 0.6 mm < 2 * margin 0.5 mm) must not self-intersect into an interior hole
        let u_notch = vec![
            Point2D::new(0.0, 0.0),
            Point2D::new(10.0, 0.0),
            Point2D::new(10.0, 10.0),
            Point2D::new(5.3, 10.0),
            Point2D::new(5.3, 4.0),
            Point2D::new(4.7, 4.0),
            Point2D::new(4.7, 10.0),
            Point2D::new(0.0, 10.0),
        ];
        let u_off = offset_polygon_outward(&u_notch, 0.5);
        assert!(
            crate::geom::point_in_polygon(Point2D::new(5.0, 7.0), &u_off),
            "Narrow U-notch offset must enclose notch interior without figure-8 inversion: {u_off:?}"
        );

        // Single-bin SpatialGrid2D queries must remain sorted deterministically after swap_remove mutations
        let mut g = SpatialGrid2D::new(Rect2D::new(0.0, 0.0, 400.0, 400.0), 1.0, 10);
        for id in [5, 2, 8, 1] {
            g.insert_or_update(id, Rect2D::new(1.0, 1.0, 1.2, 1.2));
        }
        g.remove(2);
        g.insert_or_update(2, Rect2D::new(1.0, 1.0, 1.2, 1.2));
        let mut q = Vec::new();
        g.query_candidates(Rect2D::new(1.0, 1.0, 1.2, 1.2), &mut q);
        assert_eq!(q, vec![1, 2, 5, 8]);
    }
}
