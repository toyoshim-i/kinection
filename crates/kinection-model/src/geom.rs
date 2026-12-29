use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

#[inline]
pub fn round4(val: f64) -> f64 {
    let r = (val * 10_000.0).round() / 10_000.0;
    if r == 0.0 {
        0.0
    } else {
        r
    }
}

#[inline]
pub fn normalize_angle_deg(deg: f64) -> f64 {
    let r = deg.rem_euclid(360.0);
    let rounded = round4(r);
    if (rounded - 360.0).abs() < 1e-6 {
        0.0
    } else {
        rounded
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Point2D {
    pub u: f64,
    pub v: f64,
}

impl Point2D {
    #[inline]
    pub const fn new(u: f64, v: f64) -> Self {
        Self { u, v }
    }

    #[inline]
    pub fn round4(self) -> Self {
        Self {
            u: round4(self.u),
            v: round4(self.v),
        }
    }

    #[inline]
    pub fn dist_sq(self, other: Self) -> f64 {
        let du = self.u - other.u;
        let dv = self.v - other.v;
        du * du + dv * dv
    }

    #[inline]
    pub fn dist(self, other: Self) -> f64 {
        (self.u - other.u).hypot(self.v - other.v)
    }

    #[inline]
    pub fn lerp(self, other: Self, t: f64) -> Self {
        Self {
            u: self.u + (other.u - self.u) * t,
            v: self.v + (other.v - self.v) * t,
        }
    }

    /// Rotate point counter-clockwise in `(u, v)` space around `anchor` by `angle_ccw_deg`.
    pub fn rotate_around(self, anchor: Self, angle_ccw_deg: f64) -> Self {
        let rad = angle_ccw_deg.to_radians();
        let (s, c) = rad.sin_cos();
        let du = self.u - anchor.u;
        let dv = self.v - anchor.v;
        Self {
            u: anchor.u + du * c - dv * s,
            v: anchor.v + du * s + dv * c,
        }
    }

    /// Project point onto segment `a..b`, returning `(closest_point, clamped_t_in_0_1)`.
    pub fn project_onto_segment(self, a: Self, b: Self) -> (Self, f64) {
        let ab_u = b.u - a.u;
        let ab_v = b.v - a.v;
        let len_sq = ab_u * ab_u + ab_v * ab_v;
        if len_sq <= 1e-18 {
            return (a, 0.0);
        }
        let t = (((self.u - a.u) * ab_u + (self.v - a.v) * ab_v) / len_sq).clamp(0.0, 1.0);
        (a.lerp(b, t), t)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Rect2D {
    pub u0: f64,
    pub v0: f64,
    pub u1: f64,
    pub v1: f64,
}

impl Rect2D {
    pub fn new(u0: f64, v0: f64, u1: f64, v1: f64) -> Self {
        Self {
            u0: u0.min(u1),
            v0: v0.min(v1),
            u1: u0.max(u1),
            v1: v0.max(v1),
        }
    }

    pub fn from_points(pts: &[Point2D]) -> Option<Self> {
        let first = pts.first()?;
        let mut u0 = first.u;
        let mut v0 = first.v;
        let mut u1 = first.u;
        let mut v1 = first.v;
        for p in &pts[1..] {
            u0 = u0.min(p.u);
            v0 = v0.min(p.v);
            u1 = u1.max(p.u);
            v1 = v1.max(p.v);
        }
        Some(Self { u0, v0, u1, v1 })
    }

    #[inline]
    pub fn normalized(self) -> Self {
        Self::new(self.u0, self.v0, self.u1, self.v1)
    }

    #[inline]
    pub fn round4(self) -> Self {
        let n = self.normalized();
        Self {
            u0: round4(n.u0),
            v0: round4(n.v0),
            u1: round4(n.u1),
            v1: round4(n.v1),
        }
    }

    #[inline]
    pub fn width(self) -> f64 {
        (self.u1 - self.u0).max(0.0)
    }

    #[inline]
    pub fn height(self) -> f64 {
        (self.v1 - self.v0).max(0.0)
    }

    #[inline]
    pub fn area(self) -> f64 {
        self.width() * self.height()
    }

    #[inline]
    pub fn center(self) -> Point2D {
        Point2D::new((self.u0 + self.u1) * 0.5, (self.v0 + self.v1) * 0.5)
    }

    #[inline]
    pub fn expand(self, margin: f64) -> Self {
        Self::new(
            self.u0 - margin,
            self.v0 - margin,
            self.u1 + margin,
            self.v1 + margin,
        )
    }

    #[inline]
    pub fn union(self, other: Self) -> Self {
        Self::new(
            self.u0.min(other.u0),
            self.v0.min(other.v0),
            self.u1.max(other.u1),
            self.v1.max(other.v1),
        )
    }

    #[inline]
    pub fn contains(self, pt: Point2D) -> bool {
        pt.u >= self.u0 - 1e-9
            && pt.u <= self.u1 + 1e-9
            && pt.v >= self.v0 - 1e-9
            && pt.v <= self.v1 + 1e-9
    }

    #[inline]
    pub fn contains_rect(self, inner: Self) -> bool {
        inner.u0 >= self.u0 - 1e-9
            && inner.v0 >= self.v0 - 1e-9
            && inner.u1 <= self.u1 + 1e-9
            && inner.v1 <= self.v1 + 1e-9
    }

    #[inline]
    pub fn intersects(self, other: Self) -> bool {
        self.u0 <= other.u1 && self.u1 >= other.u0 && self.v0 <= other.v1 && self.v1 >= other.v0
    }

    pub fn overlap_rect(self, other: Self) -> Option<Self> {
        let u0 = self.u0.max(other.u0);
        let v0 = self.v0.max(other.v0);
        let u1 = self.u1.min(other.u1);
        let v1 = self.v1.min(other.v1);
        if u0 < u1 && v0 < v1 {
            Some(Self { u0, v0, u1, v1 })
        } else {
            None
        }
    }

    pub fn overlap_area(self, other: Self) -> f64 {
        self.overlap_rect(other).map_or(0.0, Rect2D::area)
    }

    pub fn dist_to_point(self, pt: Point2D) -> f64 {
        let du = (self.u0 - pt.u).max(0.0).max(pt.u - self.u1);
        let dv = (self.v0 - pt.v).max(0.0).max(pt.v - self.v1);
        du.hypot(dv)
    }

    pub fn dist_to_rect(self, other: Self) -> f64 {
        let du = (self.u0 - other.u1).max(0.0).max(other.u0 - self.u1);
        let dv = (self.v0 - other.v1).max(0.0).max(other.v0 - self.v1);
        du.hypot(dv)
    }

    pub fn to_polygon(self) -> Vec<Point2D> {
        vec![
            Point2D::new(self.u0, self.v0),
            Point2D::new(self.u1, self.v0),
            Point2D::new(self.u1, self.v1),
            Point2D::new(self.u0, self.v1),
        ]
    }

    pub fn intersects_segment(self, a: Point2D, b: Point2D) -> bool {
        if self.contains(a) || self.contains(b) {
            return true;
        }
        let corners = self.to_polygon();
        for i in 0..4 {
            if segments_intersect(a, b, corners[i], corners[(i + 1) % 4]) {
                return true;
            }
        }
        false
    }
}

/// Board coordinate frame `(u, v)` mapped to KiCad sheet coordinates `(x, y)`.
///
/// `x_kicad = origin_x + u`, `y_kicad = origin_y - v`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BoardFrame {
    pub origin_x: f64,
    pub origin_y: f64,
}

impl Default for BoardFrame {
    fn default() -> Self {
        Self {
            origin_x: 100.0,
            origin_y: 170.0,
        }
    }
}

impl BoardFrame {
    #[inline]
    pub fn to_kicad(self, pt: Point2D) -> (f64, f64) {
        (round4(self.origin_x + pt.u), round4(self.origin_y - pt.v))
    }

    #[inline]
    pub fn from_kicad(self, x: f64, y: f64) -> Point2D {
        Point2D::new(round4(x - self.origin_x), round4(self.origin_y - y))
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ContourPrimitive {
    Line {
        start: Point2D,
        end: Point2D,
    },
    Arc {
        start: Point2D,
        mid: Point2D,
        end: Point2D,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum CornerStyle {
    Sharp,
    Fillet { radius_mm: f64 },
    Chamfer { size_mm: f64 },
}

impl CornerStyle {
    fn setback(self) -> f64 {
        match self {
            Self::Sharp => 0.0,
            Self::Fillet { radius_mm } => radius_mm.max(0.0),
            Self::Chamfer { size_mm } => size_mm.max(0.0),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct Contour {
    pub primitives: Vec<ContourPrimitive>,
}

impl Contour {
    pub fn is_empty(&self) -> bool {
        self.primitives.is_empty()
    }

    pub fn rect(u0: f64, v0: f64, u1: f64, v1: f64) -> Self {
        let r = Rect2D::new(u0, v0, u1, v1).round4();
        Self::from_polygon(&r.to_polygon())
    }

    pub fn rounded_rect(u0: f64, v0: f64, u1: f64, v1: f64, radius: f64) -> Self {
        let style = if radius > 1e-6 {
            CornerStyle::Fillet { radius_mm: radius }
        } else {
            CornerStyle::Sharp
        };
        Self::rect_with_corners(u0, v0, u1, v1, [style; 4])
    }

    /// Rectangular contour with independent per-corner chamfer/fillet styles in CCW order:
    /// `[bottom_left (u0, v0), bottom_right (u1, v0), top_right (u1, v1), top_left (u0, v1)]`.
    pub fn rect_with_corners(
        u0: f64,
        v0: f64,
        u1: f64,
        v1: f64,
        mut corners: [CornerStyle; 4],
    ) -> Self {
        let r_box = Rect2D::new(u0, v0, u1, v1);
        let w = r_box.width();
        let h = r_box.height();
        if w <= 1e-6 || h <= 1e-6 {
            return Self::rect(u0, v0, u1, v1);
        }

        // Clamp adjacent corner setbacks so corners never overlap along any edge.
        let mut s = corners.map(CornerStyle::setback);
        let edge_pairs = [(0, 1, w), (1, 2, h), (2, 3, w), (3, 0, h)];
        for (a, b, len) in edge_pairs {
            let sum = s[a] + s[b];
            if sum > len && sum > 1e-9 {
                let scale = len / sum;
                s[a] *= scale;
                s[b] *= scale;
            }
        }
        for i in 0..4 {
            corners[i] = match corners[i] {
                CornerStyle::Sharp => CornerStyle::Sharp,
                CornerStyle::Fillet { .. } if s[i] > 1e-6 => {
                    CornerStyle::Fillet { radius_mm: s[i] }
                }
                CornerStyle::Chamfer { .. } if s[i] > 1e-6 => {
                    CornerStyle::Chamfer { size_mm: s[i] }
                }
                _ => CornerStyle::Sharp,
            };
        }

        let (x0, y0, x1, y1) = (r_box.u0, r_box.v0, r_box.u1, r_box.v1);
        let k = 1.0 - std::f64::consts::FRAC_1_SQRT_2;
        let [s0, s1, s2, s3] = corners.map(CornerStyle::setback);

        // Edge segments (entering corner 1, 2, 3, 0) and corner primitives at corners 1, 2, 3, 0.
        let mut primitives = Vec::with_capacity(8);
        fn push_line(primitives: &mut Vec<ContourPrimitive>, a: Point2D, b: Point2D) {
            let a = a.round4();
            let b = b.round4();
            if a.dist(b) > 1e-6 {
                primitives.push(ContourPrimitive::Line { start: a, end: b });
            }
        }

        // Bottom edge: BL -> BR
        push_line(
            &mut primitives,
            Point2D::new(x0 + s0, y0),
            Point2D::new(x1 - s1, y0),
        );
        // BR corner (1)
        match corners[1] {
            CornerStyle::Fillet { radius_mm: r } => primitives.push(ContourPrimitive::Arc {
                start: Point2D::new(x1 - r, y0).round4(),
                mid: Point2D::new(x1 - r * k, y0 + r * k).round4(),
                end: Point2D::new(x1, y0 + r).round4(),
            }),
            CornerStyle::Chamfer { size_mm: d } => {
                push_line(
                    &mut primitives,
                    Point2D::new(x1 - d, y0),
                    Point2D::new(x1, y0 + d),
                );
            }
            CornerStyle::Sharp => {}
        }

        // Right edge: BR -> TR
        push_line(
            &mut primitives,
            Point2D::new(x1, y0 + s1),
            Point2D::new(x1, y1 - s2),
        );
        // TR corner (2)
        match corners[2] {
            CornerStyle::Fillet { radius_mm: r } => primitives.push(ContourPrimitive::Arc {
                start: Point2D::new(x1, y1 - r).round4(),
                mid: Point2D::new(x1 - r * k, y1 - r * k).round4(),
                end: Point2D::new(x1 - r, y1).round4(),
            }),
            CornerStyle::Chamfer { size_mm: d } => {
                push_line(
                    &mut primitives,
                    Point2D::new(x1, y1 - d),
                    Point2D::new(x1 - d, y1),
                );
            }
            CornerStyle::Sharp => {}
        }

        // Top edge: TR -> TL
        push_line(
            &mut primitives,
            Point2D::new(x1 - s2, y1),
            Point2D::new(x0 + s3, y1),
        );
        // TL corner (3)
        match corners[3] {
            CornerStyle::Fillet { radius_mm: r } => primitives.push(ContourPrimitive::Arc {
                start: Point2D::new(x0 + r, y1).round4(),
                mid: Point2D::new(x0 + r * k, y1 - r * k).round4(),
                end: Point2D::new(x0, y1 - r).round4(),
            }),
            CornerStyle::Chamfer { size_mm: d } => {
                push_line(
                    &mut primitives,
                    Point2D::new(x0 + d, y1),
                    Point2D::new(x0, y1 - d),
                );
            }
            CornerStyle::Sharp => {}
        }

        // Left edge: TL -> BL
        push_line(
            &mut primitives,
            Point2D::new(x0, y1 - s3),
            Point2D::new(x0, y0 + s0),
        );
        // BL corner (0)
        match corners[0] {
            CornerStyle::Fillet { radius_mm: r } => primitives.push(ContourPrimitive::Arc {
                start: Point2D::new(x0, y0 + r).round4(),
                mid: Point2D::new(x0 + r * k, y0 + r * k).round4(),
                end: Point2D::new(x0 + r, y0).round4(),
            }),
            CornerStyle::Chamfer { size_mm: d } => {
                push_line(
                    &mut primitives,
                    Point2D::new(x0, y0 + d),
                    Point2D::new(x0 + d, y0),
                );
            }
            CornerStyle::Sharp => {}
        }

        Self { primitives }
    }

    /// Closed circular contour built from two 180-degree arcs.
    pub fn circle(center: Point2D, radius: f64) -> Self {
        let r = radius.max(0.0);
        if r <= 1e-6 {
            return Self::default();
        }
        let e = Point2D::new(center.u + r, center.v).round4();
        let n = Point2D::new(center.u, center.v + r).round4();
        let w = Point2D::new(center.u - r, center.v).round4();
        let s = Point2D::new(center.u, center.v - r).round4();
        Self {
            primitives: vec![
                ContourPrimitive::Arc {
                    start: e,
                    mid: n,
                    end: w,
                },
                ContourPrimitive::Arc {
                    start: w,
                    mid: s,
                    end: e,
                },
            ],
        }
    }

    /// Closed rounded stadium/obround slot contour from `a` to `b` with total slot `width`.
    pub fn slot(a: Point2D, b: Point2D, width: f64) -> Self {
        let r = width * 0.5;
        if r <= 1e-6 {
            return Self::default();
        }
        let len = a.dist(b);
        if len <= 1e-6 {
            return Self::circle(a, r);
        }
        let tu = (b.u - a.u) / len;
        let tv = (b.v - a.v) / len;
        let nu = -tv;
        let nv = tu;

        let a_right = Point2D::new(a.u - r * nu, a.v - r * nv).round4();
        let b_right = Point2D::new(b.u - r * nu, b.v - r * nv).round4();
        let b_tip = Point2D::new(b.u + r * tu, b.v + r * tv).round4();
        let b_left = Point2D::new(b.u + r * nu, b.v + r * nv).round4();
        let a_left = Point2D::new(a.u + r * nu, a.v + r * nv).round4();
        let a_tip = Point2D::new(a.u - r * tu, a.v - r * tv).round4();

        Self {
            primitives: vec![
                ContourPrimitive::Line {
                    start: a_right,
                    end: b_right,
                },
                ContourPrimitive::Arc {
                    start: b_right,
                    mid: b_tip,
                    end: b_left,
                },
                ContourPrimitive::Line {
                    start: b_left,
                    end: a_left,
                },
                ContourPrimitive::Arc {
                    start: a_left,
                    mid: a_tip,
                    end: a_right,
                },
            ],
        }
    }

    pub fn from_polygon(pts: &[Point2D]) -> Self {
        let mut clean: Vec<Point2D> = pts.iter().map(|p| p.round4()).collect();
        if clean.len() >= 2 && clean.first().unwrap().dist(*clean.last().unwrap()) < 1e-6 {
            clean.pop();
        }
        let mut primitives = Vec::with_capacity(clean.len());
        if clean.len() >= 2 {
            for i in 0..clean.len() {
                let a = clean[i];
                let b = clean[(i + 1) % clean.len()];
                if a.dist(b) > 1e-6 {
                    primitives.push(ContourPrimitive::Line { start: a, end: b });
                }
            }
        }
        Self { primitives }
    }

    /// Discretize contour into an open vertex ring (first != last) for polygon geometry queries.
    pub fn discretize(&self, max_chord_err: f64) -> Vec<Point2D> {
        let mut out: Vec<Point2D> = Vec::new();
        let err = max_chord_err.max(0.01);
        for prim in &self.primitives {
            match *prim {
                ContourPrimitive::Line { start, end } => {
                    push_unique_pt(&mut out, start);
                    push_unique_pt(&mut out, end);
                }
                ContourPrimitive::Arc { start, mid, end } => {
                    for p in discretize_arc(start, mid, end, err) {
                        push_unique_pt(&mut out, p);
                    }
                }
            }
        }
        if out.len() >= 2 && out.first().unwrap().dist(*out.last().unwrap()) < 1e-5 {
            out.pop();
        }
        out
    }

    pub fn bbox(&self) -> Option<Rect2D> {
        Rect2D::from_points(&self.discretize(0.05))
    }
}

fn push_unique_pt(pts: &mut Vec<Point2D>, p: Point2D) {
    if pts.last().is_none_or(|last| last.dist(p) >= 1e-5) {
        pts.push(p);
    }
}

pub fn discretize_arc(
    start: Point2D,
    mid: Point2D,
    end: Point2D,
    max_chord_err: f64,
) -> Vec<Point2D> {
    let ax = start.u;
    let ay = start.v;
    let bx = mid.u;
    let by = mid.v;
    let cx = end.u;
    let cy = end.v;

    let d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
    if d.abs() < 1e-9 {
        return vec![start, mid, end];
    }

    let a2 = ax * ax + ay * ay;
    let b2 = bx * bx + by * by;
    let c2 = cx * cx + cy * cy;
    let ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d;
    let uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d;
    let r = (ax - ux).hypot(ay - uy);
    if !r.is_finite() || r < 1e-6 {
        return vec![start, end];
    }

    let a_ang = (ay - uy).atan2(ax - ux);
    let m_ang = (by - uy).atan2(bx - ux);
    let c_ang = (cy - uy).atan2(cx - ux);

    let ccw_total = (c_ang - a_ang).rem_euclid(2.0 * PI);
    let ccw_mid = (m_ang - a_ang).rem_euclid(2.0 * PI);
    let sweep = if ccw_mid <= ccw_total {
        ccw_total
    } else {
        ccw_total - 2.0 * PI
    };

    let cos_arg = (1.0 - max_chord_err / r).clamp(-1.0, 1.0);
    let step_ang = (2.0 * cos_arg.acos()).max(0.08);
    let steps = ((sweep.abs() / step_ang).ceil() as usize).clamp(4, 128);

    let mut pts = Vec::with_capacity(steps + 1);
    pts.push(start);
    for i in 1..steps {
        let ang = a_ang + sweep * (i as f64 / steps as f64);
        pts.push(Point2D::new(ux + r * ang.cos(), uy + r * ang.sin()));
    }
    pts.push(end);
    pts
}

#[inline]
pub fn point_to_segment_distance(p: Point2D, a: Point2D, b: Point2D) -> f64 {
    let (proj, _) = p.project_onto_segment(a, b);
    p.dist(proj)
}

fn cross_2d(o: Point2D, a: Point2D, b: Point2D) -> f64 {
    (a.u - o.u) * (b.v - o.v) - (a.v - o.v) * (b.u - o.u)
}

fn on_segment_collinear(p: Point2D, a: Point2D, b: Point2D) -> bool {
    p.u >= a.u.min(b.u) - 1e-9
        && p.u <= a.u.max(b.u) + 1e-9
        && p.v >= a.v.min(b.v) - 1e-9
        && p.v <= a.v.max(b.v) + 1e-9
}

pub fn segments_intersect(a0: Point2D, a1: Point2D, b0: Point2D, b1: Point2D) -> bool {
    let d1 = cross_2d(b0, b1, a0);
    let d2 = cross_2d(b0, b1, a1);
    let d3 = cross_2d(a0, a1, b0);
    let d4 = cross_2d(a0, a1, b1);

    if ((d1 > 1e-9 && d2 < -1e-9) || (d1 < -1e-9 && d2 > 1e-9))
        && ((d3 > 1e-9 && d4 < -1e-9) || (d3 < -1e-9 && d4 > 1e-9))
    {
        return true;
    }

    (d1.abs() <= 1e-9 && on_segment_collinear(a0, b0, b1))
        || (d2.abs() <= 1e-9 && on_segment_collinear(a1, b0, b1))
        || (d3.abs() <= 1e-9 && on_segment_collinear(b0, a0, a1))
        || (d4.abs() <= 1e-9 && on_segment_collinear(b1, a0, a1))
}

pub fn segments_properly_cross(
    a0: Point2D,
    a1: Point2D,
    b0: Point2D,
    b1: Point2D,
    eps: f64,
) -> bool {
    let d1 = cross_2d(b0, b1, a0);
    let d2 = cross_2d(b0, b1, a1);
    let d3 = cross_2d(a0, a1, b0);
    let d4 = cross_2d(a0, a1, b1);

    ((d1 > eps && d2 < -eps) || (d1 < -eps && d2 > eps))
        && ((d3 > eps && d4 < -eps) || (d3 < -eps && d4 > eps))
}

pub fn segment_to_segment_distance(a0: Point2D, a1: Point2D, b0: Point2D, b1: Point2D) -> f64 {
    if segments_intersect(a0, a1, b0, b1) {
        return 0.0;
    }
    point_to_segment_distance(a0, b0, b1)
        .min(point_to_segment_distance(a1, b0, b1))
        .min(point_to_segment_distance(b0, a0, a1))
        .min(point_to_segment_distance(b1, a0, a1))
}

pub fn polygon_signed_area(poly: &[Point2D]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        sum += a.u * b.v - b.u * a.v;
    }
    0.5 * sum
}

pub fn point_to_polygon_boundary_distance(pt: Point2D, poly: &[Point2D]) -> f64 {
    if poly.is_empty() {
        return f64::INFINITY;
    }
    if poly.len() == 1 {
        return pt.dist(poly[0]);
    }
    let mut best = f64::INFINITY;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        best = best.min(point_to_segment_distance(pt, a, b));
    }
    best
}

pub fn point_in_polygon(pt: Point2D, poly: &[Point2D]) -> bool {
    if poly.len() < 3 {
        return false;
    }
    if point_to_polygon_boundary_distance(pt, poly) <= 1e-6 {
        return true;
    }
    let mut inside = false;
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let pi = poly[i];
        let pj = poly[j];
        if (pi.v > pt.v) != (pj.v > pt.v) {
            let u_int = (pj.u - pi.u) * (pt.v - pi.v) / (pj.v - pi.v) + pi.u;
            if pt.u < u_int {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

pub fn point_strictly_in_polygon(pt: Point2D, poly: &[Point2D], margin: f64) -> bool {
    point_in_polygon(pt, poly) && point_to_polygon_boundary_distance(pt, poly) > margin
}

/// Returns true if two closed polygons overlap in interior area beyond `tol` (e.g. `1e-3` mm).
pub fn polygons_overlap(poly_a: &[Point2D], poly_b: &[Point2D], tol: f64) -> bool {
    if poly_a.len() < 3 || poly_b.len() < 3 {
        return false;
    }
    let (Some(ba), Some(bb)) = (Rect2D::from_points(poly_a), Rect2D::from_points(poly_b)) else {
        return false;
    };
    if ba.dist_to_rect(bb) > 0.0 {
        return false;
    }

    for &pa in poly_a {
        if point_strictly_in_polygon(pa, poly_b, tol) {
            return true;
        }
    }
    for &pb in poly_b {
        if point_strictly_in_polygon(pb, poly_a, tol) {
            return true;
        }
    }

    // Check centroid of each polygon (handles congruent aligned rectangles!)
    let ca = polygon_centroid(poly_a);
    if point_strictly_in_polygon(ca, poly_b, tol) {
        return true;
    }
    let cb = polygon_centroid(poly_b);
    if point_strictly_in_polygon(cb, poly_a, tol) {
        return true;
    }

    for i in 0..poly_a.len() {
        let a0 = poly_a[i];
        let a1 = poly_a[(i + 1) % poly_a.len()];
        let ma = a0.lerp(a1, 0.5);
        if point_strictly_in_polygon(ma, poly_b, tol) {
            return true;
        }
        for j in 0..poly_b.len() {
            let b0 = poly_b[j];
            let b1 = poly_b[(j + 1) % poly_b.len()];
            if segments_properly_cross(a0, a1, b0, b1, tol * 1e-2) {
                return true;
            }
        }
    }
    false
}

pub fn polygon_centroid(poly: &[Point2D]) -> Point2D {
    if poly.is_empty() {
        return Point2D::default();
    }
    let mut su = 0.0;
    let mut sv = 0.0;
    for p in poly {
        su += p.u;
        sv += p.v;
    }
    let n = poly.len() as f64;
    Point2D::new(su / n, sv / n)
}

pub fn polygon_to_polygon_distance(poly_a: &[Point2D], poly_b: &[Point2D]) -> f64 {
    if polygons_overlap(poly_a, poly_b, 1e-5) {
        return 0.0;
    }
    let mut best = f64::INFINITY;
    for i in 0..poly_a.len() {
        let a0 = poly_a[i];
        let a1 = poly_a[(i + 1) % poly_a.len()];
        for j in 0..poly_b.len() {
            let b0 = poly_b[j];
            let b1 = poly_b[(j + 1) % poly_b.len()];
            best = best.min(segment_to_segment_distance(a0, a1, b0, b1));
        }
    }
    best
}

pub fn polygon_contained_in(inner: &[Point2D], outer: &[Point2D], min_clearance: f64) -> bool {
    if inner.is_empty() || outer.len() < 3 {
        return false;
    }
    for &p in inner {
        if !point_in_polygon(p, outer) {
            return false;
        }
        if min_clearance > 0.0
            && point_to_polygon_boundary_distance(p, outer) < min_clearance - 1e-4
        {
            return false;
        }
    }
    for i in 0..inner.len() {
        let a0 = inner[i];
        let a1 = inner[(i + 1) % inner.len()];
        let mid = a0.lerp(a1, 0.5);
        if !point_in_polygon(mid, outer) {
            return false;
        }
        for j in 0..outer.len() {
            let b0 = outer[j];
            let b1 = outer[(j + 1) % outer.len()];
            if segments_properly_cross(a0, a1, b0, b1, 1e-6) {
                return false;
            }
            if min_clearance > 0.0
                && segment_to_segment_distance(a0, a1, b0, b1) < min_clearance - 1e-4
            {
                return false;
            }
        }
    }
    true
}

pub fn oriented_rect_polygon(
    center: Point2D,
    width: f64,
    height: f64,
    angle_ccw_deg: f64,
) -> Vec<Point2D> {
    let hw = width * 0.5;
    let hh = height * 0.5;
    let corners = [
        Point2D::new(center.u - hw, center.v - hh),
        Point2D::new(center.u + hw, center.v - hh),
        Point2D::new(center.u + hw, center.v + hh),
        Point2D::new(center.u - hw, center.v + hh),
    ];
    corners
        .into_iter()
        .map(|p| p.rotate_around(center, angle_ccw_deg))
        .collect()
}

pub fn is_octilinear(a: Point2D, b: Point2D, tol: f64) -> bool {
    let du = (b.u - a.u).abs();
    let dv = (b.v - a.v).abs();
    du <= tol || dv <= tol || (du - dv).abs() <= tol
}

/// Compute Minimum Spanning Tree edges `(idx_a, idx_b, dist)` over `points` using Prim's algorithm.
pub fn mst_edges(points: &[Point2D]) -> Vec<(usize, usize, f64)> {
    let n = points.len();
    if n < 2 {
        return Vec::new();
    }
    let mut in_tree = vec![false; n];
    let mut min_dist = vec![f64::INFINITY; n];
    let mut parent = vec![0usize; n];
    in_tree[0] = true;
    for v in 1..n {
        min_dist[v] = points[0].dist(points[v]);
        parent[v] = 0;
    }

    let mut edges = Vec::with_capacity(n - 1);
    for _ in 1..n {
        let mut best_v = None;
        let mut best_d = f64::INFINITY;
        for v in 0..n {
            if !in_tree[v] && min_dist[v] < best_d {
                best_d = min_dist[v];
                best_v = Some(v);
            }
        }
        let Some(u) = best_v else { break };
        in_tree[u] = true;
        edges.push((parent[u], u, best_d));
        for v in 0..n {
            if !in_tree[v] {
                let d = points[u].dist(points[v]);
                if d < min_dist[v] {
                    min_dist[v] = d;
                    parent[v] = u;
                }
            }
        }
    }
    edges
}
