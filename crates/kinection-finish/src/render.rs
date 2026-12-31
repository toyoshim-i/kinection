use crate::FinishError;
use base64::engine::general_purpose::STANDARD as BASE64_STANDARD;
use base64::Engine as _;
use kinection_model::geom::{mst_edges, Point2D, Rect2D};
use kinection_model::{BoardState, ComponentSide, PadKind, PadShape, Provenance, WorldPad};
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;
use std::fmt::Write as _;

const DEFAULT_MARGIN_MM: f64 = 4.0;
const MAX_RENDER_DIM_PX: u32 = 16_384;

/// A diagnostic or focus region overlay drawn onto the rendered board view.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HighlightBox {
    pub rect: Rect2D,
    pub label: String,
    pub color_hex: String,
}

/// Configuration controlling board viewport, layer/net filtering, and visual overlays.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RenderOptions {
    pub width_px: u32,
    pub height_px: u32,
    pub zoom: Option<Rect2D>,
    pub layers: Vec<String>,
    pub only_nets: Vec<String>,
    pub hide_ratsnest_nets: Vec<String>,
    pub show_ratsnest: bool,
    pub show_grid: bool,
    pub show_courtyards: bool,
    pub show_labels: bool,
    /// Mirror horizontally (as seen when holding the PCB bottom-side up).
    #[serde(default)]
    pub mirror_back: bool,
    pub highlights: Vec<HighlightBox>,
}

impl Default for RenderOptions {
    fn default() -> Self {
        Self {
            width_px: 1200,
            height_px: 850,
            zoom: None,
            layers: Vec::new(),
            only_nets: Vec::new(),
            hide_ratsnest_nets: vec!["GND".into(), "AGND".into()],
            show_ratsnest: true,
            show_grid: true,
            show_courtyards: true,
            show_labels: true,
            mirror_back: false,
            highlights: Vec::new(),
        }
    }
}

/// Dual vector SVG + anti-aliased RGBA PNG board rendering output.
#[derive(Debug, Clone)]
pub struct RenderedBoard {
    pub width_px: u32,
    pub height_px: u32,
    pub view_rect: Rect2D,
    pub svg: String,
    pub png_bytes: Vec<u8>,
}

impl RenderedBoard {
    /// Encodes `self.png_bytes` as standard RFC 4648 base64 for MCP `image/png` content blocks.
    pub fn png_base64(&self) -> String {
        BASE64_STANDARD.encode(&self.png_bytes)
    }
}

#[derive(Clone, Copy)]
struct Rgba(u8, u8, u8, u8);

impl Rgba {
    const BG: Self = Self(250, 251, 252, 255); // #fafbfc
    const GRID_MINOR: Self = Self(238, 241, 245, 255); // #eef1f5
    const GRID_MAJOR: Self = Self(220, 226, 234, 255); // #dce2ea
    const GRID_AXIS: Self = Self(196, 206, 218, 255); // #c4ceda
    const RULER_TEXT: Self = Self(71, 85, 105, 255); // #475569

    const F_CU: Self = Self(209, 44, 44, 232); // #d12c2c
    const B_CU: Self = Self(36, 88, 201, 224); // #2458c9
    const IN1_CU: Self = Self(30, 142, 90, 224); // #1e8e5a
    const IN2_CU: Self = Self(217, 119, 6, 224); // #d97706
    const THT_PAD: Self = Self(180, 83, 9, 245); // #b45309
    const MUTED_PAD: Self = Self(203, 213, 225, 180); // #cbd5e1

    const VIA_RING: Self = Self(51, 65, 85, 250); // #334155
    const STITCH_VIA_RING: Self = Self(15, 118, 110, 245); // #0f766e
    const DRILL_HOLE: Self = Self(250, 251, 252, 255); // #fafbfc

    const EDGE_CUTS: Self = Self(17, 24, 39, 255); // #111827
    const KEEPOUT_FILL: Self = Self(239, 68, 68, 34); // #ef4444 @ ~13%
    const KEEPOUT_STROKE: Self = Self(220, 38, 38, 210); // #dc2626
    const CRTYD_FRONT: Self = Self(100, 116, 139, 210); // #64748b
    const CRTYD_BACK: Self = Self(59, 130, 246, 185); // #3b82f6
    const RATSNEST: Self = Self(249, 115, 22, 235); // #f97316
    const PIN1_FILL: Self = Self(250, 204, 21, 255); // #facc15
    const PIN1_RING: Self = Self(17, 24, 39, 255); // #111827
    const LABEL_BG: Self = Self(250, 251, 252, 215);
    const LABEL_TEXT: Self = Self(15, 23, 42, 255); // #0f172a

    fn with_alpha(self, a: u8) -> Self {
        Self(self.0, self.1, self.2, a)
    }

    fn hex_rgb(self) -> String {
        format!("#{:02x}{:02x}{:02x}", self.0, self.1, self.2)
    }

    fn opacity_f32(self) -> f32 {
        (self.3 as f32) / 255.0
    }
}

fn layer_color(layer: &str) -> Rgba {
    match layer {
        "F.Cu" => Rgba::F_CU,
        "B.Cu" => Rgba::B_CU,
        "In1.Cu" => Rgba::IN1_CU,
        "In2.Cu" => Rgba::IN2_CU,
        _ => Rgba(124, 58, 237, 224),
    }
}

fn parse_hex_color(s: &str) -> Option<Rgba> {
    let trimmed = s.trim();
    let hex = trimmed.strip_prefix('#').unwrap_or(trimmed);
    match hex.len() {
        6 => {
            let r = u8::from_str_radix(&hex[0..2], 16).ok()?;
            let g = u8::from_str_radix(&hex[2..4], 16).ok()?;
            let b = u8::from_str_radix(&hex[4..6], 16).ok()?;
            Some(Rgba(r, g, b, 255))
        }
        3 => {
            let r = u8::from_str_radix(&hex[0..1], 16).ok()? * 17;
            let g = u8::from_str_radix(&hex[1..2], 16).ok()? * 17;
            let b = u8::from_str_radix(&hex[2..3], 16).ok()? * 17;
            Some(Rgba(r, g, b, 255))
        }
        _ => None,
    }
}

struct ViewTransform {
    view_rect: Rect2D,
    scale: f64,
    mirror_x: bool,
}

impl ViewTransform {
    fn new(target: Rect2D, width_px: u32, height_px: u32, mirror_x: bool) -> Self {
        let w_mm = target.width().max(1.0);
        let h_mm = target.height().max(1.0);
        let target_aspect = (width_px as f64) / (height_px as f64);
        let cur_aspect = w_mm / h_mm;
        let center = target.center();

        let (final_w, final_h) = if cur_aspect < target_aspect {
            (h_mm * target_aspect, h_mm)
        } else {
            (w_mm, w_mm / target_aspect)
        };

        let view_rect = Rect2D::new(
            center.u - final_w * 0.5,
            center.v - final_h * 0.5,
            center.u + final_w * 0.5,
            center.v + final_h * 0.5,
        );
        let scale = (width_px as f64) / view_rect.width();
        Self {
            view_rect,
            scale,
            mirror_x,
        }
    }

    #[inline]
    fn to_px(&self, pt: Point2D) -> (f64, f64) {
        let x_mm = if self.mirror_x {
            self.view_rect.u1 - pt.u
        } else {
            pt.u - self.view_rect.u0
        };
        (x_mm * self.scale, (self.view_rect.v1 - pt.v) * self.scale)
    }

    #[inline]
    fn mm_to_px(&self, mm: f64) -> f64 {
        mm * self.scale
    }
}

/// Renders `BoardState` simultaneously into clean vector SVG markup and an anti-aliased RGBA PNG.
pub fn render_board(
    board: &BoardState,
    opts: &RenderOptions,
) -> Result<RenderedBoard, FinishError> {
    if opts.width_px < 16 || opts.height_px < 16 {
        return Err(FinishError::InvalidRender(format!(
            "Render dimensions {}x{} must be at least 16x16 px",
            opts.width_px, opts.height_px
        )));
    }
    if opts.width_px > MAX_RENDER_DIM_PX || opts.height_px > MAX_RENDER_DIM_PX {
        return Err(FinishError::InvalidRender(format!(
            "Render dimensions {}x{} exceed maximum {} px",
            opts.width_px, opts.height_px, MAX_RENDER_DIM_PX
        )));
    }

    let raw_target = compute_target_rect(board, opts);
    let tf = ViewTransform::new(raw_target, opts.width_px, opts.height_px, opts.mirror_back);

    let filter_nets = !opts.only_nets.is_empty();
    let mut selected_nets: BTreeSet<String> =
        board.select_nets(&opts.only_nets).into_iter().collect();
    for pat in &opts.only_nets {
        selected_nets.insert(pat.clone());
    }

    let mut hidden_ratsnest: BTreeSet<String> = board
        .select_nets(&opts.hide_ratsnest_nets)
        .into_iter()
        .collect();
    for pat in &opts.hide_ratsnest_nets {
        hidden_ratsnest.insert(pat.clone());
    }

    let layer_visible = |layer: &str| -> bool {
        opts.layers.is_empty()
            || opts
                .layers
                .iter()
                .any(|l| l.eq_ignore_ascii_case(layer) || (l == "*.Cu" && layer.ends_with(".Cu")))
    };
    let net_visible = |net: Option<&str>| -> bool {
        if !filter_nets {
            return true;
        }
        net.is_some_and(|n| selected_nets.contains(n))
    };

    let mut canvas = PixelCanvas::new(opts.width_px, opts.height_px, Rgba::BG);
    let mut svg = String::with_capacity(32 * 1024);
    let _ = writeln!(
        svg,
        r#"<svg xmlns="http://www.w3.org/2000/svg" width="{}" height="{}" viewBox="0 0 {} {}">"#,
        opts.width_px, opts.height_px, opts.width_px, opts.height_px
    );
    let _ = writeln!(
        svg,
        r#"  <rect width="100%" height="100%" fill="{}"/>"#,
        Rgba::BG.hex_rgb()
    );

    // 1. Coordinate Grid & Ruler Numbers.
    if opts.show_grid {
        draw_grid(&mut canvas, &mut svg, &tf, opts.width_px, opts.height_px);
    }

    // 2. Copper Pour Zones (translucent fill + dashed boundary).
    let draw_layer_order = ordered_copper_layers(&board.stackup.copper_layers);
    for layer in &draw_layer_order {
        if !layer_visible(layer) {
            continue;
        }
        for zone in &board.zones {
            if &zone.layer != layer || !net_visible(Some(&zone.net)) || zone.polygon.len() < 3 {
                continue;
            }
            let base = layer_color(layer);
            let fill = base.with_alpha(24);
            let stroke = base.with_alpha(150);
            let pts_px: Vec<(f64, f64)> = zone.polygon.iter().map(|&p| tf.to_px(p)).collect();
            canvas.fill_polygon(&pts_px, fill);
            canvas.stroke_dashed_polygon(&pts_px, 0.85, 6.0, 4.0, stroke);
            svg_polygon(
                &mut svg,
                &pts_px,
                Some(fill),
                Some((stroke, 1.4, Some("6,4"))),
            );
        }
    }

    // 3. Keepout Zones (translucent red fill + diagonal 45° hatch + dashed stroke).
    for ko in &board.keepouts {
        if ko.polygon.len() < 3 {
            continue;
        }
        if !opts.layers.is_empty()
            && !ko.layers.iter().any(|l| layer_visible(l))
            && !ko.layers.is_empty()
        {
            continue;
        }
        let pts_px: Vec<(f64, f64)> = ko.polygon.iter().map(|&p| tf.to_px(p)).collect();
        canvas.fill_polygon(&pts_px, Rgba::KEEPOUT_FILL);
        canvas.hatch_polygon(&pts_px, 9.0, 0.7, Rgba::KEEPOUT_STROKE.with_alpha(110));
        canvas.stroke_dashed_polygon(&pts_px, 0.9, 5.0, 3.5, Rgba::KEEPOUT_STROKE);
        svg_polygon(
            &mut svg,
            &pts_px,
            Some(Rgba::KEEPOUT_FILL),
            Some((Rgba::KEEPOUT_STROKE, 1.5, Some("5,3.5"))),
        );
    }

    // 4. Copper TrackSegments (back-to-front layer order so F.Cu renders cleanly on top).
    let _ = writeln!(svg, r#"  <g id="tracks" stroke-linecap="round">"#);
    for layer in &draw_layer_order {
        if !layer_visible(layer) {
            continue;
        }
        let col = layer_color(layer);
        for seg in &board.tracks {
            if &seg.layer != layer || !net_visible(Some(&seg.net)) {
                continue;
            }
            let p0 = tf.to_px(seg.start);
            let p1 = tf.to_px(seg.end);
            let w_px = tf.mm_to_px(seg.width_mm).max(1.3);
            canvas.draw_aa_segment(p0, p1, w_px * 0.5, col);
            let _ = writeln!(
                svg,
                r#"    <line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}" stroke="{}" stroke-opacity="{:.3}" stroke-width="{:.2}"/>"#,
                p0.0,
                p0.1,
                p1.0,
                p1.1,
                col.hex_rgb(),
                col.opacity_f32(),
                w_px
            );
        }
    }
    let _ = writeln!(svg, "  </g>");

    // 5. Component Courtyards, Pads, Drill Holes, and Pin-1 Markers.
    let _ = writeln!(svg, r#"  <g id="components">"#);
    // Draw Back components first, then Front components.
    for side_pass in [ComponentSide::Back, ComponentSide::Front] {
        for comp in &board.components {
            let Some(pl) = comp.placement else {
                continue;
            };
            if pl.side != side_pass {
                continue;
            }

            let comp_side_vis = opts.layers.is_empty()
                || layer_visible(pl.side.primary_copper_layer())
                || layer_visible(&pl.map_layer("F.CrtYd"));
            if opts.show_courtyards && comp_side_vis {
                if let Some(cy) = board.component_world_courtyard(comp) {
                    if cy.len() >= 3 {
                        let pts_px: Vec<(f64, f64)> = cy.iter().map(|&p| tf.to_px(p)).collect();
                        let col = match pl.side {
                            ComponentSide::Front => Rgba::CRTYD_FRONT,
                            ComponentSide::Back => Rgba::CRTYD_BACK,
                        };
                        if pl.side == ComponentSide::Back {
                            canvas.stroke_dashed_polygon(&pts_px, 0.7, 4.0, 3.0, col);
                            svg_polygon(&mut svg, &pts_px, None, Some((col, 1.2, Some("4,3"))));
                        } else {
                            canvas.stroke_polygon(&pts_px, 0.7, col);
                            svg_polygon(&mut svg, &pts_px, None, Some((col, 1.2, None)));
                        }
                    }
                }
            }

            let pads = board.component_world_pads(comp);
            let mut pin1_pad: Option<&WorldPad> = None;
            for pad in &pads {
                let any_layer_vis = pad.kind == PadKind::NpThruHole
                    || pad.copper_layers.iter().any(|l| layer_visible(l));
                if !any_layer_vis {
                    continue;
                }
                if pad.pad_number == "1" || pad.pad_number == "A1" || pin1_pad.is_none() {
                    pin1_pad = Some(pad);
                }

                let pad_col = if pad.kind == PadKind::NpThruHole {
                    Rgba::VIA_RING
                } else if !net_visible(pad.net.as_deref()) {
                    Rgba::MUTED_PAD
                } else if pad.copper_layers.len() >= 2 {
                    Rgba::THT_PAD
                } else if let Some(first) = pad.copper_layers.first() {
                    layer_color(first).with_alpha(242)
                } else {
                    Rgba::MUTED_PAD
                };

                draw_world_pad(&mut canvas, &mut svg, &tf, pad, pad_col);
            }

            // Pin-1 indicator dot on multi-pad footprints.
            if pads.len() >= 2 {
                if let Some(p1) = pin1_pad {
                    let c = tf.to_px(p1.center);
                    let r_dot = (tf.mm_to_px(p1.size_w.min(p1.size_h)) * 0.24).clamp(1.8, 4.5);
                    canvas.draw_aa_circle(c, r_dot + 0.9, Rgba::PIN1_RING);
                    canvas.draw_aa_circle(c, r_dot, Rgba::PIN1_FILL);
                    let _ = writeln!(
                        svg,
                        r#"    <circle cx="{:.2}" cy="{:.2}" r="{:.2}" fill="{}" stroke="{}" stroke-width="1.0"/>"#,
                        c.0,
                        c.1,
                        r_dot,
                        Rgba::PIN1_FILL.hex_rgb(),
                        Rgba::PIN1_RING.hex_rgb()
                    );
                }
            }
        }
    }
    let _ = writeln!(svg, "  </g>");

    // 6. Vias (annular ring + white drill hole).
    let _ = writeln!(svg, r#"  <g id="vias">"#);
    for via in &board.vias {
        if !net_visible(Some(&via.net)) {
            continue;
        }
        if !opts.layers.is_empty()
            && !board
                .stackup
                .copper_layers
                .iter()
                .any(|l| layer_visible(l) && board.via_spans_layer(via, l))
        {
            continue;
        }
        let c = tf.to_px(via.at);
        let r_outer = (tf.mm_to_px(via.diameter_mm) * 0.5).max(2.4);
        let r_inner = (tf.mm_to_px(via.drill_mm) * 0.5)
            .max(1.0)
            .min(r_outer - 0.9);
        let ring_col = if via.provenance == Provenance::Stitch {
            Rgba::STITCH_VIA_RING
        } else {
            Rgba::VIA_RING
        };
        canvas.draw_aa_circle(c, r_outer, ring_col);
        canvas.draw_aa_circle(c, r_inner, Rgba::DRILL_HOLE);
        let _ = writeln!(
            svg,
            r#"    <circle cx="{:.2}" cy="{:.2}" r="{:.2}" fill="{}"/><circle cx="{:.2}" cy="{:.2}" r="{:.2}" fill="{}"/>"#,
            c.0,
            c.1,
            r_outer,
            ring_col.hex_rgb(),
            c.0,
            c.1,
            r_inner,
            Rgba::DRILL_HOLE.hex_rgb()
        );
    }
    let _ = writeln!(svg, "  </g>");

    // 7. Board Outline & Cutouts (Edge.Cuts).
    let _ = writeln!(svg, r#"  <g id="edge-cuts">"#);
    if !board.outline.outer.is_empty() {
        let outer_pts: Vec<(f64, f64)> = board
            .outline
            .outer
            .discretize(0.05)
            .into_iter()
            .map(|p| tf.to_px(p))
            .collect();
        canvas.stroke_polygon(&outer_pts, 1.15, Rgba::EDGE_CUTS);
        svg_polygon(
            &mut svg,
            &outer_pts,
            None,
            Some((Rgba::EDGE_CUTS, 2.2, None)),
        );
    }
    for cut in &board.outline.cutouts {
        let cut_pts: Vec<(f64, f64)> = cut
            .discretize(0.05)
            .into_iter()
            .map(|p| tf.to_px(p))
            .collect();
        if cut_pts.len() >= 2 {
            canvas.stroke_polygon(&cut_pts, 1.0, Rgba::EDGE_CUTS);
            svg_polygon(&mut svg, &cut_pts, None, Some((Rgba::EDGE_CUTS, 1.9, None)));
        }
    }
    let _ = writeln!(svg, "  </g>");

    // 8. Unrouted MST Ratsnest.
    if opts.show_ratsnest {
        let _ = writeln!(
            svg,
            r#"  <g id="ratsnest" stroke="{}" stroke-width="1.4" stroke-dasharray="4,3">"#,
            Rgba::RATSNEST.hex_rgb()
        );
        for net in &board.nets {
            if hidden_ratsnest.contains(&net.name) || !net_visible(Some(&net.name)) {
                continue;
            }
            for (a, b) in unrouted_cluster_mst_segments(board, &net.name) {
                let p0 = tf.to_px(a);
                let p1 = tf.to_px(b);
                canvas.draw_dashed_segment(p0, p1, 0.75, 4.5, 3.5, Rgba::RATSNEST);
                let _ = writeln!(
                    svg,
                    r#"    <line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}"/>"#,
                    p0.0, p0.1, p1.0, p1.1
                );
            }
        }
        let _ = writeln!(svg, "  </g>");
    }

    // 9. Component RefDes Labels (built-in 5x7 font + SVG <text>).
    if opts.show_labels {
        let _ = writeln!(
            svg,
            r#"  <g id="labels" font-family="monospace" font-weight="bold" fill="{}">"#,
            Rgba::LABEL_TEXT.hex_rgb()
        );
        for comp in &board.components {
            let Some(pl) = comp.placement else {
                continue;
            };
            if comp.refdes.trim().is_empty() {
                continue;
            }
            if comp.silk.is_some_and(|s| s.hidden) {
                continue;
            }
            let (world_pos, rot_deg, size_scale) = match comp.silk {
                Some(s) => (
                    Point2D::new(pl.u + s.du, pl.v + s.dv),
                    s.rot_deg,
                    s.size_mm.map_or(1.0, |sz| (sz / 1.0).clamp(0.6, 1.8)),
                ),
                None => (pl.position(), 0.0, 1.0),
            };
            let c_px = tf.to_px(world_pos);
            let font_scale = (tf.mm_to_px(0.16) * size_scale).clamp(0.8, 2.4);
            let vertical = (rot_deg - 90.0).abs() < 45.0 || (rot_deg - 270.0).abs() < 45.0;
            canvas.draw_text_centered(
                &comp.refdes,
                c_px,
                font_scale,
                vertical,
                Rgba::LABEL_TEXT,
                Some(Rgba::LABEL_BG),
            );
            let svg_font_px = (7.0 * font_scale + 2.0).clamp(9.0, 18.0);
            if vertical {
                let _ = writeln!(
                    svg,
                    r#"    <text x="{:.2}" y="{:.2}" font-size="{:.1}" text-anchor="middle" dominant-baseline="central" transform="rotate(-90 {:.2} {:.2})">{}</text>"#,
                    c_px.0,
                    c_px.1,
                    svg_font_px,
                    c_px.0,
                    c_px.1,
                    xml_escape(&comp.refdes)
                );
            } else {
                let _ = writeln!(
                    svg,
                    r#"    <text x="{:.2}" y="{:.2}" font-size="{:.1}" text-anchor="middle" dominant-baseline="central">{}</text>"#,
                    c_px.0,
                    c_px.1,
                    svg_font_px,
                    xml_escape(&comp.refdes)
                );
            }
        }
        let _ = writeln!(svg, "  </g>");
    }

    // 10. Diagnostic HighlightBox Overlays.
    if !opts.highlights.is_empty() {
        let _ = writeln!(svg, r#"  <g id="highlights">"#);
        for hl in &opts.highlights {
            let col = parse_hex_color(&hl.color_hex).unwrap_or(Rgba(225, 29, 72, 255));
            let r = hl.rect.normalized();
            let (x0, y0) = tf.to_px(Point2D::new(r.u0, r.v1));
            let (x1, y1) = tf.to_px(Point2D::new(r.u1, r.v0));
            let pts_px = vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)];

            canvas.fill_polygon(&pts_px, col.with_alpha(38));
            canvas.stroke_polygon(&pts_px, 1.35, col);
            svg_polygon(
                &mut svg,
                &pts_px,
                Some(col.with_alpha(38)),
                Some((col, 2.5, None)),
            );

            if !hl.label.trim().is_empty() {
                let scale = 1.45;
                let (tw, th) = measure_text_5x7(&hl.label, scale);
                let bx0 = x0.max(2.0);
                let by0 = (y0 - th - 6.0).max(2.0);
                let badge = vec![
                    (bx0, by0),
                    (bx0 + tw + 8.0, by0),
                    (bx0 + tw + 8.0, by0 + th + 6.0),
                    (bx0, by0 + th + 6.0),
                ];
                canvas.fill_polygon(&badge, col.with_alpha(238));
                canvas.draw_text_top_left(
                    &hl.label,
                    (bx0 + 4.0, by0 + 3.0),
                    scale,
                    Rgba(255, 255, 255, 255),
                );
                let _ = writeln!(
                    svg,
                    r#"    <rect x="{:.2}" y="{:.2}" width="{:.2}" height="{:.2}" rx="2" fill="{}"/>"#,
                    bx0,
                    by0,
                    tw + 8.0,
                    th + 6.0,
                    col.hex_rgb()
                );
                let _ = writeln!(
                    svg,
                    r##"    <text x="{:.2}" y="{:.2}" font-family="monospace" font-size="12" font-weight="bold" fill="#ffffff">{}</text>"##,
                    bx0 + 4.0,
                    by0 + th + 2.0,
                    xml_escape(&hl.label)
                );
            }
        }
        let _ = writeln!(svg, "  </g>");
    }

    let _ = writeln!(svg, "</svg>");

    let png_bytes = canvas.encode_png()?;

    Ok(RenderedBoard {
        width_px: opts.width_px,
        height_px: opts.height_px,
        view_rect: tf.view_rect.round4(),
        svg,
        png_bytes,
    })
}

// ---------------------------------------------------------------------------
// Viewport, Grid, Pads, and Ratsnest Helpers
// ---------------------------------------------------------------------------

fn compute_target_rect(board: &BoardState, opts: &RenderOptions) -> Rect2D {
    if let Some(zoom) = opts.zoom {
        let z = zoom.normalized();
        let pad = (z.width().max(z.height()) * 0.06).max(0.5);
        return z.expand(pad);
    }

    let mut acc: Option<Rect2D> = None;
    let mut include_rect = |r: Rect2D| {
        acc = Some(acc.map_or(r, |cur| cur.union(r)));
    };

    if let Some(ob) = board.outline.bbox() {
        include_rect(ob);
    }
    for cut in &board.outline.cutouts {
        if let Some(cb) = cut.bbox() {
            include_rect(cb);
        }
    }
    for ko in &board.keepouts {
        if let Some(kb) = Rect2D::from_points(&ko.polygon) {
            include_rect(kb);
        }
    }
    for z in &board.zones {
        if let Some(zb) = Rect2D::from_points(&z.polygon) {
            include_rect(zb);
        }
    }
    for comp in &board.components {
        if let Some(pl) = comp.placement {
            let p = pl.position();
            include_rect(Rect2D::new(p.u - 0.5, p.v - 0.5, p.u + 0.5, p.v + 0.5));
            if let Some(cy) = board.component_world_courtyard(comp) {
                if let Some(cb) = Rect2D::from_points(&cy) {
                    include_rect(cb);
                }
            }
            for pad in board.component_world_pads(comp) {
                include_rect(pad.bbox());
            }
        }
    }
    for seg in &board.tracks {
        include_rect(
            Rect2D::new(seg.start.u, seg.start.v, seg.end.u, seg.end.v).expand(seg.width_mm * 0.5),
        );
    }
    for via in &board.vias {
        include_rect(
            Rect2D::new(via.at.u, via.at.v, via.at.u, via.at.v).expand(via.diameter_mm * 0.5),
        );
    }
    for hl in &opts.highlights {
        include_rect(hl.rect.normalized());
    }

    acc.unwrap_or_else(|| Rect2D::new(0.0, 0.0, 50.0, 40.0))
        .expand(DEFAULT_MARGIN_MM)
}

fn ordered_copper_layers(stackup_layers: &[String]) -> Vec<String> {
    // Paint B.Cu -> inner layers -> F.Cu so F.Cu is on top.
    let mut out = Vec::with_capacity(stackup_layers.len());
    for l in stackup_layers.iter().rev() {
        if l != "F.Cu" {
            out.push(l.clone());
        }
    }
    if stackup_layers.iter().any(|l| l == "F.Cu") {
        out.push("F.Cu".into());
    }
    out
}

fn choose_grid_steps(span_mm: f64) -> (f64, f64) {
    if span_mm <= 12.0 {
        (1.0, 0.5)
    } else if span_mm <= 30.0 {
        (2.0, 1.0)
    } else if span_mm <= 95.0 {
        (5.0, 1.0)
    } else if span_mm <= 220.0 {
        (10.0, 5.0)
    } else {
        (20.0, 10.0)
    }
}

fn draw_grid(
    canvas: &mut PixelCanvas,
    svg: &mut String,
    tf: &ViewTransform,
    width_px: u32,
    height_px: u32,
) {
    let vr = tf.view_rect;
    let span = vr.width().max(vr.height());
    let (major, minor) = choose_grid_steps(span);

    let _ = writeln!(svg, r#"  <g id="grid">"#);

    // Minor vertical & horizontal lines.
    if tf.mm_to_px(minor) >= 7.0 {
        let mut u = (vr.u0 / minor).ceil() * minor;
        while u <= vr.u1 {
            let (x, _) = tf.to_px(Point2D::new(u, vr.v0));
            canvas.draw_aa_segment((x, 0.0), (x, height_px as f64), 0.45, Rgba::GRID_MINOR);
            let _ = writeln!(
                svg,
                r#"    <line x1="{:.1}" y1="0" x2="{:.1}" y2="{}" stroke="{}" stroke-width="0.7"/>"#,
                x,
                x,
                height_px,
                Rgba::GRID_MINOR.hex_rgb()
            );
            u += minor;
        }
        let mut v = (vr.v0 / minor).ceil() * minor;
        while v <= vr.v1 {
            let (_, y) = tf.to_px(Point2D::new(vr.u0, v));
            canvas.draw_aa_segment((0.0, y), (width_px as f64, y), 0.45, Rgba::GRID_MINOR);
            let _ = writeln!(
                svg,
                r#"    <line x1="0" y1="{:.1}" x2="{}" y2="{:.1}" stroke="{}" stroke-width="0.7"/>"#,
                y,
                width_px,
                y,
                Rgba::GRID_MINOR.hex_rgb()
            );
            v += minor;
        }
    }

    // Major lines + coordinate ruler labels.
    let mut u = (vr.u0 / major).ceil() * major;
    while u <= vr.u1 {
        let (x, _) = tf.to_px(Point2D::new(u, vr.v0));
        let col = if u.abs() < 1e-6 {
            Rgba::GRID_AXIS
        } else {
            Rgba::GRID_MAJOR
        };
        canvas.draw_aa_segment((x, 0.0), (x, height_px as f64), 0.55, col);
        let _ = writeln!(
            svg,
            r#"    <line x1="{:.1}" y1="0" x2="{:.1}" y2="{}" stroke="{}" stroke-width="1.0"/>"#,
            x,
            x,
            height_px,
            col.hex_rgb()
        );
        if x >= 18.0 && x <= (width_px as f64) - 18.0 {
            let lbl = format_grid_tick(u);
            let y_lbl = (height_px as f64 - 11.0).max(8.0);
            canvas.draw_text_centered(
                &lbl,
                (x, y_lbl),
                1.15,
                false,
                Rgba::RULER_TEXT,
                Some(Rgba::LABEL_BG),
            );
            let _ = writeln!(
                svg,
                r#"    <text x="{:.1}" y="{:.1}" font-family="monospace" font-size="10" text-anchor="middle" fill="{}">{}</text>"#,
                x,
                height_px as f64 - 5.0,
                Rgba::RULER_TEXT.hex_rgb(),
                lbl
            );
        }
        u += major;
    }

    let mut v = (vr.v0 / major).ceil() * major;
    while v <= vr.v1 {
        let (_, y) = tf.to_px(Point2D::new(vr.u0, v));
        let col = if v.abs() < 1e-6 {
            Rgba::GRID_AXIS
        } else {
            Rgba::GRID_MAJOR
        };
        canvas.draw_aa_segment((0.0, y), (width_px as f64, y), 0.55, col);
        let _ = writeln!(
            svg,
            r#"    <line x1="0" y1="{:.1}" x2="{}" y2="{:.1}" stroke="{}" stroke-width="1.0"/>"#,
            y,
            width_px,
            y,
            col.hex_rgb()
        );
        if y >= 14.0 && y <= (height_px as f64) - 22.0 {
            let lbl = format_grid_tick(v);
            canvas.draw_text_top_left(&lbl, (5.0, y - 4.0), 1.15, Rgba::RULER_TEXT);
            let _ = writeln!(
                svg,
                r#"    <text x="5" y="{:.1}" font-family="monospace" font-size="10" dominant-baseline="central" fill="{}">{}</text>"#,
                y,
                Rgba::RULER_TEXT.hex_rgb(),
                lbl
            );
        }
        v += major;
    }

    let _ = writeln!(svg, "  </g>");
}

fn format_grid_tick(val: f64) -> String {
    let v = if val.abs() < 1e-6 { 0.0 } else { val };
    if (v - v.round()).abs() < 1e-4 {
        format!("{:.0}", v.round())
    } else {
        format!("{v:.1}")
    }
}

fn draw_world_pad(
    canvas: &mut PixelCanvas,
    svg: &mut String,
    tf: &ViewTransform,
    pad: &WorldPad,
    col: Rgba,
) {
    let c = tf.to_px(pad.center);
    let w_px = tf.mm_to_px(pad.size_w).max(1.8);
    let h_px = tf.mm_to_px(pad.size_h).max(1.8);

    match pad.shape {
        PadShape::Circle => {
            let r = w_px.min(h_px) * 0.5;
            canvas.draw_aa_circle(c, r, col);
            let _ = writeln!(
                svg,
                r#"    <circle cx="{:.2}" cy="{:.2}" r="{:.2}" fill="{}" fill-opacity="{:.3}"/>"#,
                c.0,
                c.1,
                r,
                col.hex_rgb(),
                col.opacity_f32()
            );
        }
        shape => {
            let corner_r = match shape {
                PadShape::Oval => w_px.min(h_px) * 0.5,
                PadShape::RoundRect => w_px.min(h_px) * 0.25,
                _ => 0.0,
            };
            canvas.draw_aa_oriented_rect(c, w_px, h_px, pad.angle_deg, corner_r, col);
            let x0 = -w_px * 0.5;
            let y0 = -h_px * 0.5;
            if pad.angle_deg.abs() < 1e-3 {
                let _ = writeln!(
                    svg,
                    r#"    <rect x="{:.2}" y="{:.2}" width="{:.2}" height="{:.2}" rx="{:.2}" fill="{}" fill-opacity="{:.3}"/>"#,
                    c.0 + x0,
                    c.1 + y0,
                    w_px,
                    h_px,
                    corner_r,
                    col.hex_rgb(),
                    col.opacity_f32()
                );
            } else {
                // SVG screen coordinates have +Y downward, so CCW board rotation `angle_deg` is `rotate(-angle_deg)`.
                let _ = writeln!(
                    svg,
                    r#"    <g transform="translate({:.2},{:.2}) rotate({:.2})"><rect x="{:.2}" y="{:.2}" width="{:.2}" height="{:.2}" rx="{:.2}" fill="{}" fill-opacity="{:.3}"/></g>"#,
                    c.0,
                    c.1,
                    -pad.angle_deg,
                    x0,
                    y0,
                    w_px,
                    h_px,
                    corner_r,
                    col.hex_rgb(),
                    col.opacity_f32()
                );
            }
        }
    }

    if let Some(drill) = pad.drill_mm {
        if drill > 0.0 {
            let r_drill = (tf.mm_to_px(drill) * 0.5).max(0.9);
            canvas.draw_aa_circle(c, r_drill, Rgba::DRILL_HOLE);
            let _ = writeln!(
                svg,
                r#"    <circle cx="{:.2}" cy="{:.2}" r="{:.2}" fill="{}"/>"#,
                c.0,
                c.1,
                r_drill,
                Rgba::DRILL_HOLE.hex_rgb()
            );
        }
    }
}

fn unrouted_cluster_mst_segments(board: &BoardState, net_name: &str) -> Vec<(Point2D, Point2D)> {
    let conn = board.net_connectivity(net_name);
    let k = conn.pad_clusters.len();
    if k < 2 {
        return Vec::new();
    }
    if conn.pad_clusters.iter().all(|c| c.len() == 1) {
        let pts: Vec<Point2D> = conn.pad_clusters.iter().map(|c| c[0].center).collect();
        return mst_edges(&pts)
            .into_iter()
            .map(|(a, b, _)| (pts[a], pts[b]))
            .collect();
    }

    // Prim's MST across the `k` disconnected clusters using closest inter-cluster pad pairs.
    let mut in_tree = vec![false; k];
    let mut best_dist = vec![f64::INFINITY; k];
    let mut best_pair = vec![(Point2D::default(), Point2D::default()); k];

    in_tree[0] = true;
    for j in 1..k {
        let (pa, pb, d) = closest_cluster_pads(&conn.pad_clusters[0], &conn.pad_clusters[j]);
        best_dist[j] = d;
        best_pair[j] = (pa, pb);
    }

    let mut out = Vec::with_capacity(k - 1);
    for _ in 1..k {
        let mut next = None;
        let mut next_d = f64::INFINITY;
        for j in 0..k {
            if !in_tree[j] && best_dist[j] < next_d {
                next_d = best_dist[j];
                next = Some(j);
            }
        }
        let Some(u) = next else { break };
        in_tree[u] = true;
        out.push(best_pair[u]);
        for j in 0..k {
            if !in_tree[j] {
                let (pa, pb, d) =
                    closest_cluster_pads(&conn.pad_clusters[u], &conn.pad_clusters[j]);
                if d < best_dist[j] {
                    best_dist[j] = d;
                    best_pair[j] = (pa, pb);
                }
            }
        }
    }
    out
}

fn closest_cluster_pads(c1: &[WorldPad], c2: &[WorldPad]) -> (Point2D, Point2D, f64) {
    let mut best_a = c1[0].center;
    let mut best_b = c2[0].center;
    let mut best_d2 = best_a.dist_sq(best_b);
    for p1 in c1 {
        for p2 in c2 {
            let d2 = p1.center.dist_sq(p2.center);
            if d2 < best_d2 {
                best_d2 = d2;
                best_a = p1.center;
                best_b = p2.center;
            }
        }
    }
    (best_a, best_b, best_d2.sqrt())
}

fn svg_polygon(
    svg: &mut String,
    pts: &[(f64, f64)],
    fill: Option<Rgba>,
    stroke: Option<(Rgba, f64, Option<&str>)>,
) {
    if pts.len() < 2 {
        return;
    }
    let mut points_attr = String::with_capacity(pts.len() * 14);
    for (i, &(x, y)) in pts.iter().enumerate() {
        if i > 0 {
            points_attr.push(' ');
        }
        let _ = write!(points_attr, "{x:.2},{y:.2}");
    }
    let _ = write!(svg, r#"    <polygon points="{points_attr}""#);
    match fill {
        Some(f) => {
            let _ = write!(
                svg,
                r#" fill="{}" fill-opacity="{:.3}""#,
                f.hex_rgb(),
                f.opacity_f32()
            );
        }
        None => {
            let _ = write!(svg, r#" fill="none""#);
        }
    }
    if let Some((sc, sw, dash)) = stroke {
        let _ = write!(
            svg,
            r#" stroke="{}" stroke-opacity="{:.3}" stroke-width="{:.2}""#,
            sc.hex_rgb(),
            sc.opacity_f32(),
            sw
        );
        if let Some(d) = dash {
            let _ = write!(svg, r#" stroke-dasharray="{d}""#);
        }
    }
    let _ = writeln!(svg, "/>");
}

fn xml_escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            other => out.push(other),
        }
    }
    out
}

// ---------------------------------------------------------------------------
// Pure-Rust Anti-Aliased RGBA Pixel Canvas + PNG Encoder
// ---------------------------------------------------------------------------

struct PixelCanvas {
    width: u32,
    height: u32,
    pixels: Vec<u8>,
}

impl PixelCanvas {
    fn new(width: u32, height: u32, bg: Rgba) -> Self {
        let total = (width as usize) * (height as usize);
        let mut pixels = Vec::with_capacity(total * 4);
        for _ in 0..total {
            pixels.extend_from_slice(&[bg.0, bg.1, bg.2, bg.3]);
        }
        Self {
            width,
            height,
            pixels,
        }
    }

    #[inline]
    fn blend_pixel(&mut self, px: i32, py: i32, col: Rgba, coverage: f64) {
        if px < 0 || py < 0 || px >= self.width as i32 || py >= self.height as i32 {
            return;
        }
        let alpha = ((col.3 as f64) / 255.0 * coverage).clamp(0.0, 1.0);
        if alpha <= 1e-4 {
            return;
        }
        let idx = ((py as usize) * (self.width as usize) + (px as usize)) * 4;
        let inv = 1.0 - alpha;
        self.pixels[idx] = ((col.0 as f64) * alpha + (self.pixels[idx] as f64) * inv).round() as u8;
        self.pixels[idx + 1] =
            ((col.1 as f64) * alpha + (self.pixels[idx + 1] as f64) * inv).round() as u8;
        self.pixels[idx + 2] =
            ((col.2 as f64) * alpha + (self.pixels[idx + 2] as f64) * inv).round() as u8;
        self.pixels[idx + 3] = 255;
    }

    fn draw_aa_segment(&mut self, p0: (f64, f64), p1: (f64, f64), half_w: f64, col: Rgba) {
        let r = half_w.max(0.5);
        let min_x = (p0.0.min(p1.0) - r - 1.5).floor() as i32;
        let max_x = (p0.0.max(p1.0) + r + 1.5).ceil() as i32;
        let min_y = (p0.1.min(p1.1) - r - 1.5).floor() as i32;
        let max_y = (p0.1.max(p1.1) + r + 1.5).ceil() as i32;

        let x0 = min_x.max(0);
        let x1 = max_x.min(self.width as i32 - 1);
        let y0 = min_y.max(0);
        let y1 = max_y.min(self.height as i32 - 1);
        if x0 > x1 || y0 > y1 {
            return;
        }

        let dx = p1.0 - p0.0;
        let dy = p1.1 - p0.1;
        let len_sq = dx * dx + dy * dy;

        for py in y0..=y1 {
            let cy = (py as f64) + 0.5;
            for px in x0..=x1 {
                let cx = (px as f64) + 0.5;
                let d = if len_sq <= 1e-12 {
                    (cx - p0.0).hypot(cy - p0.1)
                } else {
                    let t = (((cx - p0.0) * dx + (cy - p0.1) * dy) / len_sq).clamp(0.0, 1.0);
                    (cx - (p0.0 + t * dx)).hypot(cy - (p0.1 + t * dy))
                };
                let cov = (r + 0.5 - d).clamp(0.0, 1.0);
                if cov > 0.0 {
                    self.blend_pixel(px, py, col, cov);
                }
            }
        }
    }

    fn draw_dashed_segment(
        &mut self,
        p0: (f64, f64),
        p1: (f64, f64),
        half_w: f64,
        dash_px: f64,
        gap_px: f64,
        col: Rgba,
    ) {
        let dx = p1.0 - p0.0;
        let dy = p1.1 - p0.1;
        let total = dx.hypot(dy);
        if total <= 1e-6 {
            return;
        }
        let ux = dx / total;
        let uy = dy / total;
        let mut s = 0.0;
        let period = (dash_px + gap_px).max(2.0);
        while s < total {
            let e = (s + dash_px).min(total);
            self.draw_aa_segment(
                (p0.0 + ux * s, p0.1 + uy * s),
                (p0.0 + ux * e, p0.1 + uy * e),
                half_w,
                col,
            );
            s += period;
        }
    }

    fn draw_aa_circle(&mut self, center: (f64, f64), radius: f64, col: Rgba) {
        let r = radius.max(0.4);
        let x0 = ((center.0 - r - 1.5).floor() as i32).max(0);
        let x1 = ((center.0 + r + 1.5).ceil() as i32).min(self.width as i32 - 1);
        let y0 = ((center.1 - r - 1.5).floor() as i32).max(0);
        let y1 = ((center.1 + r + 1.5).ceil() as i32).min(self.height as i32 - 1);
        for py in y0..=y1 {
            let dy = (py as f64) + 0.5 - center.1;
            for px in x0..=x1 {
                let dx = (px as f64) + 0.5 - center.0;
                let d = dx.hypot(dy);
                let cov = (r + 0.5 - d).clamp(0.0, 1.0);
                if cov > 0.0 {
                    self.blend_pixel(px, py, col, cov);
                }
            }
        }
    }

    fn draw_aa_oriented_rect(
        &mut self,
        center: (f64, f64),
        w_px: f64,
        h_px: f64,
        angle_ccw_deg: f64,
        corner_r_px: f64,
        col: Rgba,
    ) {
        let hw = w_px * 0.5;
        let hh = h_px * 0.5;
        let cr = corner_r_px.clamp(0.0, hw.min(hh));
        let bound = hw.hypot(hh) + 2.0;

        let x0 = ((center.0 - bound).floor() as i32).max(0);
        let x1 = ((center.0 + bound).ceil() as i32).min(self.width as i32 - 1);
        let y0 = ((center.1 - bound).floor() as i32).max(0);
        let y1 = ((center.1 + bound).ceil() as i32).min(self.height as i32 - 1);

        // Screen Y points downward while `angle_ccw_deg` is CCW on screen.
        let rad = angle_ccw_deg.to_radians();
        let (s, c) = rad.sin_cos();

        for py in y0..=y1 {
            let dy = (py as f64) + 0.5 - center.1;
            for px in x0..=x1 {
                let dx = (px as f64) + 0.5 - center.0;
                let lx = dx * c - dy * s;
                let ly = dx * s + dy * c;
                let qx = lx.abs() - (hw - cr);
                let qy = ly.abs() - (hh - cr);
                let sdf = qx.max(0.0).hypot(qy.max(0.0)) + qx.max(qy).min(0.0) - cr;
                let cov = (0.5 - sdf).clamp(0.0, 1.0);
                if cov > 0.0 {
                    self.blend_pixel(px, py, col, cov);
                }
            }
        }
    }

    fn stroke_polygon(&mut self, pts: &[(f64, f64)], half_w: f64, col: Rgba) {
        if pts.len() < 2 {
            return;
        }
        for i in 0..pts.len() {
            self.draw_aa_segment(pts[i], pts[(i + 1) % pts.len()], half_w, col);
        }
    }

    fn stroke_dashed_polygon(
        &mut self,
        pts: &[(f64, f64)],
        half_w: f64,
        dash_px: f64,
        gap_px: f64,
        col: Rgba,
    ) {
        if pts.len() < 2 {
            return;
        }
        for i in 0..pts.len() {
            self.draw_dashed_segment(
                pts[i],
                pts[(i + 1) % pts.len()],
                half_w,
                dash_px,
                gap_px,
                col,
            );
        }
    }

    fn fill_polygon(&mut self, pts: &[(f64, f64)], col: Rgba) {
        if pts.len() < 3 {
            return;
        }
        let mut min_y = f64::INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for &(_, y) in pts {
            min_y = min_y.min(y);
            max_y = max_y.max(y);
        }
        let y0 = (min_y.floor() as i32).max(0);
        let y1 = (max_y.ceil() as i32).min(self.height as i32 - 1);
        let mut xs: Vec<f64> = Vec::with_capacity(pts.len());
        let n = pts.len();

        for py in y0..=y1 {
            let sy = (py as f64) + 0.5;
            xs.clear();
            let mut j = n - 1;
            for i in 0..n {
                let (xi, yi) = pts[i];
                let (xj, yj) = pts[j];
                if (yi > sy) != (yj > sy) {
                    xs.push((xj - xi) * (sy - yi) / (yj - yi) + xi);
                }
                j = i;
            }
            xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            for pair in xs.chunks_exact(2) {
                let x_start = (pair[0].floor() as i32).max(0);
                let x_end = (pair[1].ceil() as i32).min(self.width as i32 - 1);
                for px in x_start..=x_end {
                    let cx = (px as f64) + 0.5;
                    let left_cov = (cx - pair[0] + 0.5).clamp(0.0, 1.0);
                    let right_cov = (pair[1] - cx + 0.5).clamp(0.0, 1.0);
                    let cov = left_cov.min(right_cov);
                    if cov > 0.0 {
                        self.blend_pixel(px, py, col, cov);
                    }
                }
            }
        }
    }

    fn hatch_polygon(&mut self, pts: &[(f64, f64)], step_px: f64, half_w: f64, col: Rgba) {
        if pts.len() < 3 {
            return;
        }
        // Intersect polygon with diagonal lines `x + y = c`.
        let mut min_c = f64::INFINITY;
        let mut max_c = f64::NEG_INFINITY;
        for &(x, y) in pts {
            let c = x + y;
            min_c = min_c.min(c);
            max_c = max_c.max(c);
        }
        let mut c = (min_c / step_px).ceil() * step_px;
        let n = pts.len();
        let mut hits: Vec<f64> = Vec::with_capacity(n);
        while c <= max_c {
            hits.clear();
            let mut j = n - 1;
            for i in 0..n {
                let (xi, yi) = pts[i];
                let (xj, yj) = pts[j];
                let ci = xi + yi;
                let cj = xj + yj;
                if (ci > c) != (cj > c) {
                    let t = (c - ci) / (cj - ci);
                    let x_hit = xi + t * (xj - xi);
                    hits.push(x_hit);
                }
                j = i;
            }
            hits.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            for pair in hits.chunks_exact(2) {
                let xa = pair[0];
                let xb = pair[1];
                self.draw_aa_segment((xa, c - xa), (xb, c - xb), half_w, col);
            }
            c += step_px;
        }
    }

    fn draw_text_top_left(&mut self, text: &str, top_left: (f64, f64), scale: f64, col: Rgba) {
        let mut cur_x = top_left.0;
        let adv = 6.0 * scale;
        for ch in text.chars() {
            let glyph = glyph_5x7(ch);
            for (row, &bits) in glyph.iter().enumerate() {
                for col_bit in 0..5 {
                    if (bits >> (4 - col_bit)) & 1 == 1 {
                        let gx0 = cur_x + (col_bit as f64) * scale;
                        let gy0 = top_left.1 + (row as f64) * scale;
                        self.fill_axis_rect(gx0, gy0, gx0 + scale, gy0 + scale, col);
                    }
                }
            }
            cur_x += adv;
        }
    }

    fn draw_text_centered(
        &mut self,
        text: &str,
        center: (f64, f64),
        scale: f64,
        vertical: bool,
        col: Rgba,
        bg_pill: Option<Rgba>,
    ) {
        let (tw, th) = measure_text_5x7(text, scale);
        if !vertical {
            let x0 = center.0 - tw * 0.5;
            let y0 = center.1 - th * 0.5;
            if let Some(bg) = bg_pill {
                self.fill_axis_rect(x0 - 2.0, y0 - 1.5, x0 + tw + 2.0, y0 + th + 1.5, bg);
            }
            self.draw_text_top_left(text, (x0, y0), scale, col);
        } else {
            // Vertical CCW (-90 deg on screen): width becomes `th`, height becomes `tw`.
            let box_x0 = center.0 - th * 0.5;
            let box_y0 = center.1 - tw * 0.5;
            if let Some(bg) = bg_pill {
                self.fill_axis_rect(
                    box_x0 - 1.5,
                    box_y0 - 2.0,
                    box_x0 + th + 1.5,
                    box_y0 + tw + 2.0,
                    bg,
                );
            }
            let adv = 6.0 * scale;
            let mut char_off = 0.0;
            for ch in text.chars() {
                let glyph = glyph_5x7(ch);
                for (row, &bits) in glyph.iter().enumerate() {
                    for col_bit in 0..5 {
                        if (bits >> (4 - col_bit)) & 1 == 1 {
                            let lx = char_off + (col_bit as f64) * scale;
                            let ly = (row as f64) * scale;
                            // Rotate 90 deg CCW around top-bottom text baseline:
                            let rx = box_x0 + ly;
                            let ry = box_y0 + tw - lx - scale;
                            self.fill_axis_rect(rx, ry, rx + scale, ry + scale, col);
                        }
                    }
                }
                char_off += adv;
            }
        }
    }

    fn fill_axis_rect(&mut self, x0: f64, y0: f64, x1: f64, y1: f64, col: Rgba) {
        let px0 = (x0.floor() as i32).max(0);
        let px1 = (x1.ceil() as i32).min(self.width as i32 - 1);
        let py0 = (y0.floor() as i32).max(0);
        let py1 = (y1.ceil() as i32).min(self.height as i32 - 1);
        for py in py0..=py1 {
            let vy0 = (py as f64).max(y0);
            let vy1 = ((py + 1) as f64).min(y1);
            let cy = (vy1 - vy0).clamp(0.0, 1.0);
            if cy <= 0.0 {
                continue;
            }
            for px in px0..=px1 {
                let vx0 = (px as f64).max(x0);
                let vx1 = ((px + 1) as f64).min(x1);
                let cx = (vx1 - vx0).clamp(0.0, 1.0);
                if cx > 0.0 {
                    self.blend_pixel(px, py, col, cx * cy);
                }
            }
        }
    }

    fn encode_png(&self) -> Result<Vec<u8>, FinishError> {
        let mut out = Vec::with_capacity((self.width as usize) * (self.height as usize) / 2);
        {
            let mut encoder = png::Encoder::new(&mut out, self.width, self.height);
            encoder.set_color(png::ColorType::Rgba);
            encoder.set_depth(png::BitDepth::Eight);
            let mut writer = encoder.write_header()?;
            writer.write_image_data(&self.pixels)?;
            writer.finish()?;
        }
        Ok(out)
    }
}

fn measure_text_5x7(text: &str, scale: f64) -> (f64, f64) {
    let n = text.chars().count();
    if n == 0 {
        return (0.0, 7.0 * scale);
    }
    (((n * 6 - 1) as f64) * scale, 7.0 * scale)
}

/// Built-in 5x7 ASCII bitmap font covering printable ASCII (`0x20..=0x7E`).
fn glyph_5x7(ch: char) -> [u8; 7] {
    let c = if ch.is_ascii() {
        ch.to_ascii_uppercase()
    } else {
        '?'
    };
    match c {
        ' ' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        '!' => [0x04, 0x04, 0x04, 0x04, 0x04, 0x00, 0x04],
        '"' => [0x0A, 0x0A, 0x0A, 0x00, 0x00, 0x00, 0x00],
        '#' => [0x0A, 0x1F, 0x0A, 0x0A, 0x1F, 0x0A, 0x00],
        '$' => [0x04, 0x0F, 0x14, 0x0E, 0x05, 0x1E, 0x04],
        '%' => [0x18, 0x19, 0x02, 0x04, 0x08, 0x13, 0x03],
        '&' => [0x0C, 0x12, 0x14, 0x08, 0x15, 0x12, 0x0D],
        '\'' => [0x04, 0x04, 0x08, 0x00, 0x00, 0x00, 0x00],
        '(' => [0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02],
        ')' => [0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08],
        '*' => [0x00, 0x04, 0x15, 0x0E, 0x15, 0x04, 0x00],
        '+' => [0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00],
        ',' => [0x00, 0x00, 0x00, 0x00, 0x04, 0x04, 0x08],
        '-' => [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
        '.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        '/' => [0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10],
        '0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        '1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        '2' => [0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F],
        '3' => [0x1F, 0x02, 0x04, 0x06, 0x01, 0x11, 0x0E],
        '4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        '5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        '6' => [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E],
        '7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        '8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        '9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
        ':' => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00],
        ';' => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x04, 0x08],
        '<' => [0x02, 0x04, 0x08, 0x10, 0x08, 0x04, 0x02],
        '=' => [0x00, 0x00, 0x1F, 0x00, 0x1F, 0x00, 0x00],
        '>' => [0x08, 0x04, 0x02, 0x01, 0x02, 0x04, 0x08],
        '?' => [0x0E, 0x11, 0x01, 0x02, 0x04, 0x00, 0x04],
        '@' => [0x0E, 0x11, 0x17, 0x15, 0x17, 0x10, 0x0E],
        'A' => [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'B' => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
        'C' => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
        'D' => [0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E],
        'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'G' => [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F],
        'H' => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'I' => [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
        'J' => [0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C],
        'K' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        'L' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
        'M' => [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
        'N' => [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
        'O' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'Q' => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
        'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'U' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'V' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
        'W' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11],
        'X' => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
        'Y' => [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04],
        'Z' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
        '[' => [0x0E, 0x08, 0x08, 0x08, 0x08, 0x08, 0x0E],
        '\\' => [0x10, 0x08, 0x08, 0x04, 0x02, 0x02, 0x01],
        ']' => [0x0E, 0x02, 0x02, 0x02, 0x02, 0x02, 0x0E],
        '^' => [0x04, 0x0A, 0x11, 0x00, 0x00, 0x00, 0x00],
        '_' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F],
        '~' => [0x00, 0x00, 0x08, 0x15, 0x02, 0x00, 0x00],
        _ => [0x0E, 0x11, 0x01, 0x02, 0x04, 0x00, 0x04],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_view_transform_mirror_back_flips_x() {
        let rect = Rect2D::new(0.0, 0.0, 40.0, 20.0);
        let front = ViewTransform::new(rect, 400, 200, false);
        let back = ViewTransform::new(rect, 400, 200, true);
        let pt = Point2D::new(10.0, 5.0);
        let (fx, fy) = front.to_px(pt);
        let (bx, by) = back.to_px(pt);
        assert!((fy - by).abs() < 1e-6);
        assert!((fx + bx - 400.0).abs() < 1e-6);
    }
}
