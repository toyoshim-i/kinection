//! Deterministic KiCad 9/10 `.kicad_pcb`, `.kicad_pro`, and `.kicad_dru` exporter.

use crate::sexpr::{fmt_f64, format_sexpr, parse_sexpr, Sexpr};
use crate::KicadError;
use kinection_model::geom::{normalize_angle_deg, round4, Contour, ContourPrimitive, Point2D};
use kinection_model::{
    deterministic_uuid, BoardState, ComponentInstance, ComponentSide, CopperZone, FootprintDef,
    KeepoutZone, NetclassRule, PadDef, PadKind, PadShape, Placement, PlacementConstraint,
};
use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::Path;
use uuid::Uuid;

/// Convert a board item identifier into a valid RFC-4122 UUID string for KiCad 9/10.
/// If `raw_id` is already a valid UUID string, it is returned verbatim; otherwise a
/// deterministic UUID v5 is derived under `domain`.
pub(crate) fn kicad_uuid_for(domain: &str, raw_id: &str) -> String {
    if Uuid::parse_str(raw_id).is_ok() {
        raw_id.to_string()
    } else {
        deterministic_uuid(&["kicad-uuid", domain, raw_id])
    }
}

pub(crate) fn pad_instance_uuid(comp_uuid: &str, pad_number: &str, pad_idx: usize) -> String {
    deterministic_uuid(&["pad", comp_uuid, pad_number, &pad_idx.to_string()])
}

/// Write a deterministic KiCad 9/10 `.kicad_pcb` file to `path`.
pub fn write_kicad_pcb(board: &BoardState, path: &Path) -> Result<(), KicadError> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| KicadError::io(parent.display().to_string(), e))?;
        }
    }
    let pcb_text = export_kicad_pcb(board)?;
    fs::write(path, pcb_text).map_err(|e| KicadError::io(path.display().to_string(), e))
}

/// Export `board` deterministically to a KiCad 9/10 `.kicad_pcb` S-expression string.
pub fn export_kicad_pcb(board: &BoardState) -> Result<String, KicadError> {
    let mut root_items: Vec<Sexpr> = vec![
        Sexpr::sym("kicad_pcb"),
        Sexpr::list(vec![Sexpr::sym("version"), Sexpr::int(20241229)]),
        Sexpr::list(vec![Sexpr::sym("generator"), Sexpr::str("kinection")]),
        Sexpr::list(vec![Sexpr::sym("generator_version"), Sexpr::str("0.1")]),
        Sexpr::list(vec![
            Sexpr::sym("general"),
            Sexpr::list(vec![
                Sexpr::sym("thickness"),
                Sexpr::num(board.stackup.thickness_mm),
            ]),
            Sexpr::list(vec![Sexpr::sym("legacy_teardrops"), Sexpr::sym("no")]),
        ]),
        Sexpr::list(vec![Sexpr::sym("paper"), Sexpr::str("A4")]),
        build_layers_node(board),
        build_setup_node(board),
    ];

    // Deterministic sorted net table: 0 = "", 1..=N = sorted unique net names
    let mut net_names_set: BTreeSet<String> = board.nets.iter().map(|n| n.name.clone()).collect();
    for comp in &board.components {
        for p in &comp.pads {
            if let Some(net) = &p.net {
                if !net.is_empty() {
                    net_names_set.insert(net.clone());
                }
            }
        }
    }
    for seg in &board.tracks {
        if !seg.net.is_empty() {
            net_names_set.insert(seg.net.clone());
        }
    }
    for via in &board.vias {
        if !via.net.is_empty() {
            net_names_set.insert(via.net.clone());
        }
    }
    for zone in &board.zones {
        if !zone.net.is_empty() {
            net_names_set.insert(zone.net.clone());
        }
    }

    root_items.push(Sexpr::list(vec![
        Sexpr::sym("net"),
        Sexpr::int(0),
        Sexpr::str(""),
    ]));
    let mut net_codes: BTreeMap<String, usize> = BTreeMap::new();
    for (idx, name) in net_names_set.into_iter().enumerate() {
        let code = idx + 1;
        root_items.push(Sexpr::list(vec![
            Sexpr::sym("net"),
            Sexpr::int(code as i64),
            Sexpr::str(&name),
        ]));
        net_codes.insert(name, code);
    }

    // Footprints (sorted by component path for determinism; unplaced staged to the right of outline)
    let outline_bbox = board.outline.bbox();
    let outline_max_u = outline_bbox.map_or(50.0, |b| b.u1);
    let outline_min_v = outline_bbox.map_or(0.0, |b| b.v0);

    let mut sorted_comps: Vec<&ComponentInstance> = board.components.iter().collect();
    sorted_comps.sort_by(|a, b| a.path.cmp(&b.path).then_with(|| a.uuid.cmp(&b.uuid)));

    let mut unplaced_idx = 0usize;
    for comp in sorted_comps {
        let placement = match comp.placement {
            Some(pl) => pl,
            None => {
                let col = unplaced_idx % 8;
                let row = unplaced_idx / 8;
                unplaced_idx += 1;
                Placement::new(
                    outline_max_u + 10.0 + (col as f64) * 8.0,
                    outline_min_v + (row as f64) * 8.0,
                    0.0,
                    ComponentSide::Front,
                )
            }
        };

        let fp_def = board.footprints.get(&comp.footprint_id);
        let fp_sexpr = build_footprint_node(board, comp, fp_def, placement, &net_codes)?;
        root_items.push(fp_sexpr);
    }

    // Board outline & cutouts on `Edge.Cuts`
    emit_contour_edge_cuts(board, "outer", &board.outline.outer, &mut root_items);
    for (c_idx, cutout) in board.outline.cutouts.iter().enumerate() {
        emit_contour_edge_cuts(board, &format!("cutout:{c_idx}"), cutout, &mut root_items);
    }

    // Tracks
    let mut sorted_tracks = board.tracks.clone();
    sorted_tracks.sort_by(|a, b| {
        a.net
            .cmp(&b.net)
            .then_with(|| a.layer.cmp(&b.layer))
            .then_with(|| a.id.cmp(&b.id))
    });
    for seg in &sorted_tracks {
        let (x0, y0) = board.frame.to_kicad(seg.start);
        let (x1, y1) = board.frame.to_kicad(seg.end);
        let net_code = net_codes.get(&seg.net).copied().unwrap_or(0) as i64;
        let seg_uuid = kicad_uuid_for("track", &seg.id);
        let mut items = vec![Sexpr::sym("segment")];
        if seg.locked {
            items.push(Sexpr::list(vec![Sexpr::sym("locked"), Sexpr::sym("yes")]));
        }
        items.extend([
            Sexpr::list(vec![Sexpr::sym("start"), Sexpr::num(x0), Sexpr::num(y0)]),
            Sexpr::list(vec![Sexpr::sym("end"), Sexpr::num(x1), Sexpr::num(y1)]),
            Sexpr::list(vec![Sexpr::sym("width"), Sexpr::num(seg.width_mm)]),
            Sexpr::list(vec![Sexpr::sym("layer"), Sexpr::str(&seg.layer)]),
            Sexpr::list(vec![Sexpr::sym("net"), Sexpr::int(net_code)]),
            Sexpr::list(vec![Sexpr::sym("uuid"), Sexpr::str(seg_uuid)]),
        ]);
        root_items.push(Sexpr::list(items));
    }

    // Vias
    let mut sorted_vias = board.vias.clone();
    sorted_vias.sort_by(|a, b| a.net.cmp(&b.net).then_with(|| a.id.cmp(&b.id)));
    for via in &sorted_vias {
        let (vx, vy) = board.frame.to_kicad(via.at);
        let net_code = net_codes.get(&via.net).copied().unwrap_or(0) as i64;
        let via_uuid = kicad_uuid_for("via", &via.id);
        let mut items = vec![Sexpr::sym("via")];
        if via.locked {
            items.push(Sexpr::list(vec![Sexpr::sym("locked"), Sexpr::sym("yes")]));
        }
        items.extend([
            Sexpr::list(vec![Sexpr::sym("at"), Sexpr::num(vx), Sexpr::num(vy)]),
            Sexpr::list(vec![Sexpr::sym("size"), Sexpr::num(via.diameter_mm)]),
            Sexpr::list(vec![Sexpr::sym("drill"), Sexpr::num(via.drill_mm)]),
            Sexpr::list(vec![
                Sexpr::sym("layers"),
                Sexpr::str(&via.layers.0),
                Sexpr::str(&via.layers.1),
            ]),
            Sexpr::list(vec![Sexpr::sym("net"), Sexpr::int(net_code)]),
            Sexpr::list(vec![Sexpr::sym("uuid"), Sexpr::str(via_uuid)]),
        ]);
        root_items.push(Sexpr::list(items));
    }

    // Keepout zones (omit router-only and net-allowlist keepouts that KiCad cannot scope)
    for (k_idx, keepout) in board.keepouts.iter().enumerate() {
        if keepout.polygon.len() >= 3 && !keepout.omits_kicad_export() {
            root_items.push(build_keepout_zone_node(board, k_idx, keepout));
        }
    }

    // Copper pour zones
    let mut sorted_zones: Vec<&CopperZone> = board.zones.iter().collect();
    sorted_zones.sort_by(|a, b| {
        a.priority
            .cmp(&b.priority)
            .then_with(|| a.layer.cmp(&b.layer))
            .then_with(|| a.id.cmp(&b.id))
    });
    for zone in sorted_zones {
        if zone.polygon.len() >= 3 {
            root_items.push(build_copper_zone_node(board, zone, &net_codes));
        }
    }

    root_items.push(Sexpr::list(vec![
        Sexpr::sym("embedded_fonts"),
        Sexpr::sym("no"),
    ]));

    let mut formatted = format_sexpr(&Sexpr::List(root_items));
    formatted.push('\n');
    Ok(formatted)
}

fn build_layers_node(board: &BoardState) -> Sexpr {
    let mut items = vec![Sexpr::sym("layers")];
    items.push(Sexpr::list(vec![
        Sexpr::int(0),
        Sexpr::str("F.Cu"),
        Sexpr::sym("signal"),
    ]));
    if board.stackup.copper_layers.len() == 4 {
        items.push(Sexpr::list(vec![
            Sexpr::int(4),
            Sexpr::str("In1.Cu"),
            Sexpr::sym("signal"),
        ]));
        items.push(Sexpr::list(vec![
            Sexpr::int(6),
            Sexpr::str("In2.Cu"),
            Sexpr::sym("signal"),
        ]));
    }
    items.extend([
        Sexpr::list(vec![
            Sexpr::int(2),
            Sexpr::str("B.Cu"),
            Sexpr::sym("signal"),
        ]),
        Sexpr::list(vec![
            Sexpr::int(9),
            Sexpr::str("F.Adhes"),
            Sexpr::sym("user"),
            Sexpr::str("F.Adhesive"),
        ]),
        Sexpr::list(vec![
            Sexpr::int(11),
            Sexpr::str("B.Adhes"),
            Sexpr::sym("user"),
            Sexpr::str("B.Adhesive"),
        ]),
        Sexpr::list(vec![
            Sexpr::int(13),
            Sexpr::str("F.Paste"),
            Sexpr::sym("user"),
        ]),
        Sexpr::list(vec![
            Sexpr::int(15),
            Sexpr::str("B.Paste"),
            Sexpr::sym("user"),
        ]),
        Sexpr::list(vec![
            Sexpr::int(5),
            Sexpr::str("F.SilkS"),
            Sexpr::sym("user"),
            Sexpr::str("F.Silkscreen"),
        ]),
        Sexpr::list(vec![
            Sexpr::int(7),
            Sexpr::str("B.SilkS"),
            Sexpr::sym("user"),
            Sexpr::str("B.Silkscreen"),
        ]),
        Sexpr::list(vec![
            Sexpr::int(1),
            Sexpr::str("F.Mask"),
            Sexpr::sym("user"),
        ]),
        Sexpr::list(vec![
            Sexpr::int(3),
            Sexpr::str("B.Mask"),
            Sexpr::sym("user"),
        ]),
        Sexpr::list(vec![
            Sexpr::int(17),
            Sexpr::str("Dwgs.User"),
            Sexpr::sym("user"),
            Sexpr::str("User.Drawings"),
        ]),
        Sexpr::list(vec![
            Sexpr::int(19),
            Sexpr::str("Cmts.User"),
            Sexpr::sym("user"),
            Sexpr::str("User.Comments"),
        ]),
        Sexpr::list(vec![
            Sexpr::int(21),
            Sexpr::str("Eco1.User"),
            Sexpr::sym("user"),
            Sexpr::str("User.Eco1"),
        ]),
        Sexpr::list(vec![
            Sexpr::int(23),
            Sexpr::str("Eco2.User"),
            Sexpr::sym("user"),
            Sexpr::str("User.Eco2"),
        ]),
        Sexpr::list(vec![
            Sexpr::int(25),
            Sexpr::str("Edge.Cuts"),
            Sexpr::sym("user"),
        ]),
        Sexpr::list(vec![
            Sexpr::int(27),
            Sexpr::str("Margin"),
            Sexpr::sym("user"),
        ]),
        Sexpr::list(vec![
            Sexpr::int(31),
            Sexpr::str("F.CrtYd"),
            Sexpr::sym("user"),
            Sexpr::str("F.Courtyard"),
        ]),
        Sexpr::list(vec![
            Sexpr::int(29),
            Sexpr::str("B.CrtYd"),
            Sexpr::sym("user"),
            Sexpr::str("B.Courtyard"),
        ]),
        Sexpr::list(vec![
            Sexpr::int(35),
            Sexpr::str("F.Fab"),
            Sexpr::sym("user"),
        ]),
        Sexpr::list(vec![
            Sexpr::int(33),
            Sexpr::str("B.Fab"),
            Sexpr::sym("user"),
        ]),
    ]);
    Sexpr::list(items)
}

fn build_setup_node(board: &BoardState) -> Sexpr {
    let total_t = board.stackup.thickness_mm.max(0.4);
    let mut stackup = vec![
        Sexpr::sym("stackup"),
        Sexpr::list(vec![
            Sexpr::sym("layer"),
            Sexpr::str("F.SilkS"),
            Sexpr::list(vec![Sexpr::sym("type"), Sexpr::str("Top Silk Screen")]),
        ]),
        Sexpr::list(vec![
            Sexpr::sym("layer"),
            Sexpr::str("F.Paste"),
            Sexpr::list(vec![Sexpr::sym("type"), Sexpr::str("Top Solder Paste")]),
        ]),
        Sexpr::list(vec![
            Sexpr::sym("layer"),
            Sexpr::str("F.Mask"),
            Sexpr::list(vec![Sexpr::sym("type"), Sexpr::str("Top Solder Mask")]),
            Sexpr::list(vec![Sexpr::sym("thickness"), Sexpr::num(0.01)]),
        ]),
        Sexpr::list(vec![
            Sexpr::sym("layer"),
            Sexpr::str("F.Cu"),
            Sexpr::list(vec![Sexpr::sym("type"), Sexpr::str("copper")]),
            Sexpr::list(vec![Sexpr::sym("thickness"), Sexpr::num(0.035)]),
        ]),
    ];

    if board.stackup.copper_layers.len() == 4 {
        let core_t = round4((total_t - 0.09 - 0.035 - 0.42).max(0.15));
        stackup.extend([
            Sexpr::list(vec![
                Sexpr::sym("layer"),
                Sexpr::str("dielectric 1"),
                Sexpr::list(vec![Sexpr::sym("type"), Sexpr::str("prepreg")]),
                Sexpr::list(vec![Sexpr::sym("thickness"), Sexpr::num(0.21)]),
                Sexpr::list(vec![Sexpr::sym("material"), Sexpr::str("FR4")]),
            ]),
            Sexpr::list(vec![
                Sexpr::sym("layer"),
                Sexpr::str("In1.Cu"),
                Sexpr::list(vec![Sexpr::sym("type"), Sexpr::str("copper")]),
                Sexpr::list(vec![Sexpr::sym("thickness"), Sexpr::num(0.0175)]),
            ]),
            Sexpr::list(vec![
                Sexpr::sym("layer"),
                Sexpr::str("dielectric 2"),
                Sexpr::list(vec![Sexpr::sym("type"), Sexpr::str("core")]),
                Sexpr::list(vec![Sexpr::sym("thickness"), Sexpr::num(core_t)]),
                Sexpr::list(vec![Sexpr::sym("material"), Sexpr::str("FR4")]),
            ]),
            Sexpr::list(vec![
                Sexpr::sym("layer"),
                Sexpr::str("In2.Cu"),
                Sexpr::list(vec![Sexpr::sym("type"), Sexpr::str("copper")]),
                Sexpr::list(vec![Sexpr::sym("thickness"), Sexpr::num(0.0175)]),
            ]),
            Sexpr::list(vec![
                Sexpr::sym("layer"),
                Sexpr::str("dielectric 3"),
                Sexpr::list(vec![Sexpr::sym("type"), Sexpr::str("prepreg")]),
                Sexpr::list(vec![Sexpr::sym("thickness"), Sexpr::num(0.21)]),
                Sexpr::list(vec![Sexpr::sym("material"), Sexpr::str("FR4")]),
            ]),
        ]);
    } else {
        let core_t = round4((total_t - 0.09).max(0.1));
        stackup.push(Sexpr::list(vec![
            Sexpr::sym("layer"),
            Sexpr::str("dielectric 1"),
            Sexpr::list(vec![Sexpr::sym("type"), Sexpr::str("core")]),
            Sexpr::list(vec![Sexpr::sym("thickness"), Sexpr::num(core_t)]),
            Sexpr::list(vec![Sexpr::sym("material"), Sexpr::str("FR4")]),
        ]));
    }

    stackup.extend([
        Sexpr::list(vec![
            Sexpr::sym("layer"),
            Sexpr::str("B.Cu"),
            Sexpr::list(vec![Sexpr::sym("type"), Sexpr::str("copper")]),
            Sexpr::list(vec![Sexpr::sym("thickness"), Sexpr::num(0.035)]),
        ]),
        Sexpr::list(vec![
            Sexpr::sym("layer"),
            Sexpr::str("B.Mask"),
            Sexpr::list(vec![Sexpr::sym("type"), Sexpr::str("Bottom Solder Mask")]),
            Sexpr::list(vec![Sexpr::sym("thickness"), Sexpr::num(0.01)]),
        ]),
        Sexpr::list(vec![
            Sexpr::sym("layer"),
            Sexpr::str("B.Paste"),
            Sexpr::list(vec![Sexpr::sym("type"), Sexpr::str("Bottom Solder Paste")]),
        ]),
        Sexpr::list(vec![
            Sexpr::sym("layer"),
            Sexpr::str("B.SilkS"),
            Sexpr::list(vec![Sexpr::sym("type"), Sexpr::str("Bottom Silk Screen")]),
        ]),
        Sexpr::list(vec![Sexpr::sym("copper_finish"), Sexpr::str("None")]),
        Sexpr::list(vec![Sexpr::sym("dielectric_constraints"), Sexpr::sym("no")]),
    ]);

    Sexpr::list(vec![
        Sexpr::sym("setup"),
        Sexpr::list(stackup),
        Sexpr::list(vec![Sexpr::sym("pad_to_mask_clearance"), Sexpr::int(0)]),
        Sexpr::list(vec![
            Sexpr::sym("allow_soldermask_bridges_in_footprints"),
            Sexpr::sym("no"),
        ]),
        Sexpr::list(vec![
            Sexpr::sym("aux_axis_origin"),
            Sexpr::num(board.frame.origin_x),
            Sexpr::num(board.frame.origin_y),
        ]),
        Sexpr::list(vec![
            Sexpr::sym("grid_origin"),
            Sexpr::num(board.frame.origin_x),
            Sexpr::num(board.frame.origin_y),
        ]),
    ])
}

fn emit_contour_edge_cuts(
    board: &BoardState,
    tag_prefix: &str,
    contour: &Contour,
    out: &mut Vec<Sexpr>,
) {
    for (idx, prim) in contour.primitives.iter().enumerate() {
        let uuid = deterministic_uuid(&["edge-cut", tag_prefix, &idx.to_string()]);
        match *prim {
            ContourPrimitive::Line { start, end } => {
                let (x0, y0) = board.frame.to_kicad(start);
                let (x1, y1) = board.frame.to_kicad(end);
                out.push(Sexpr::list(vec![
                    Sexpr::sym("gr_line"),
                    Sexpr::list(vec![Sexpr::sym("start"), Sexpr::num(x0), Sexpr::num(y0)]),
                    Sexpr::list(vec![Sexpr::sym("end"), Sexpr::num(x1), Sexpr::num(y1)]),
                    Sexpr::list(vec![
                        Sexpr::sym("stroke"),
                        Sexpr::list(vec![Sexpr::sym("width"), Sexpr::num(0.05)]),
                        Sexpr::list(vec![Sexpr::sym("type"), Sexpr::sym("solid")]),
                    ]),
                    Sexpr::list(vec![Sexpr::sym("layer"), Sexpr::str("Edge.Cuts")]),
                    Sexpr::list(vec![Sexpr::sym("uuid"), Sexpr::str(uuid)]),
                ]));
            }
            ContourPrimitive::Arc { start, mid, end } => {
                let (xs, ys) = board.frame.to_kicad(start);
                let (xm, ym) = board.frame.to_kicad(mid);
                let (xe, ye) = board.frame.to_kicad(end);
                out.push(Sexpr::list(vec![
                    Sexpr::sym("gr_arc"),
                    Sexpr::list(vec![Sexpr::sym("start"), Sexpr::num(xs), Sexpr::num(ys)]),
                    Sexpr::list(vec![Sexpr::sym("mid"), Sexpr::num(xm), Sexpr::num(ym)]),
                    Sexpr::list(vec![Sexpr::sym("end"), Sexpr::num(xe), Sexpr::num(ye)]),
                    Sexpr::list(vec![
                        Sexpr::sym("stroke"),
                        Sexpr::list(vec![Sexpr::sym("width"), Sexpr::num(0.05)]),
                        Sexpr::list(vec![Sexpr::sym("type"), Sexpr::sym("solid")]),
                    ]),
                    Sexpr::list(vec![Sexpr::sym("layer"), Sexpr::str("Edge.Cuts")]),
                    Sexpr::list(vec![Sexpr::sym("uuid"), Sexpr::str(uuid)]),
                ]));
            }
        }
    }
}

fn build_polygon_node(board: &BoardState, polygon: &[Point2D]) -> Sexpr {
    let mut pts_items = vec![Sexpr::sym("pts")];
    for &pt in polygon {
        let (x, y) = board.frame.to_kicad(pt);
        pts_items.push(Sexpr::list(vec![
            Sexpr::sym("xy"),
            Sexpr::num(x),
            Sexpr::num(y),
        ]));
    }
    Sexpr::list(vec![Sexpr::sym("polygon"), Sexpr::list(pts_items)])
}

fn build_keepout_zone_node(board: &BoardState, idx: usize, keepout: &KeepoutZone) -> Sexpr {
    let uuid = deterministic_uuid(&["keepout", &keepout.name, &idx.to_string()]);
    let expanded_layers: Vec<String> =
        if keepout.layers.is_empty() || keepout.layers.iter().any(|l| l == "*.Cu") {
            board.stackup.copper_layers.clone()
        } else {
            keepout.layers.clone()
        };

    let layer_spec = if expanded_layers.len() == 1 {
        Sexpr::list(vec![Sexpr::sym("layer"), Sexpr::str(&expanded_layers[0])])
    } else {
        let mut l = vec![Sexpr::sym("layers")];
        for name in &expanded_layers {
            l.push(Sexpr::str(name));
        }
        Sexpr::list(l)
    };

    let allow_flag = |forbid: bool| if forbid { "not_allowed" } else { "allowed" };

    Sexpr::list(vec![
        Sexpr::sym("zone"),
        Sexpr::list(vec![Sexpr::sym("net"), Sexpr::int(0)]),
        Sexpr::list(vec![Sexpr::sym("net_name"), Sexpr::str("")]),
        layer_spec,
        Sexpr::list(vec![Sexpr::sym("uuid"), Sexpr::str(uuid)]),
        Sexpr::list(vec![Sexpr::sym("name"), Sexpr::str(&keepout.name)]),
        Sexpr::list(vec![
            Sexpr::sym("hatch"),
            Sexpr::sym("edge"),
            Sexpr::num(0.5),
        ]),
        Sexpr::list(vec![
            Sexpr::sym("connect_pads"),
            Sexpr::list(vec![Sexpr::sym("clearance"), Sexpr::int(0)]),
        ]),
        Sexpr::list(vec![Sexpr::sym("min_thickness"), Sexpr::num(0.25)]),
        Sexpr::list(vec![Sexpr::sym("filled_areas_thickness"), Sexpr::sym("no")]),
        Sexpr::list(vec![
            Sexpr::sym("keepout"),
            Sexpr::list(vec![
                Sexpr::sym("tracks"),
                Sexpr::sym(allow_flag(keepout.forbid_tracks)),
            ]),
            Sexpr::list(vec![
                Sexpr::sym("vias"),
                Sexpr::sym(allow_flag(keepout.forbid_vias)),
            ]),
            Sexpr::list(vec![Sexpr::sym("pads"), Sexpr::sym("allowed")]),
            Sexpr::list(vec![
                Sexpr::sym("copperpour"),
                Sexpr::sym(allow_flag(keepout.forbid_copperpour)),
            ]),
            Sexpr::list(vec![
                Sexpr::sym("footprints"),
                Sexpr::sym(allow_flag(keepout.forbid_footprints)),
            ]),
        ]),
        Sexpr::list(vec![
            Sexpr::sym("fill"),
            Sexpr::list(vec![Sexpr::sym("thermal_gap"), Sexpr::num(0.5)]),
            Sexpr::list(vec![Sexpr::sym("thermal_bridge_width"), Sexpr::num(0.5)]),
        ]),
        build_polygon_node(board, &keepout.polygon),
    ])
}

fn build_copper_zone_node(
    board: &BoardState,
    zone: &CopperZone,
    net_codes: &BTreeMap<String, usize>,
) -> Sexpr {
    let net_code = net_codes.get(&zone.net).copied().unwrap_or(0) as i64;
    let uuid = kicad_uuid_for("zone", &zone.id);
    let mut items = vec![
        Sexpr::sym("zone"),
        Sexpr::list(vec![Sexpr::sym("net"), Sexpr::int(net_code)]),
        Sexpr::list(vec![Sexpr::sym("net_name"), Sexpr::str(&zone.net)]),
        Sexpr::list(vec![Sexpr::sym("layer"), Sexpr::str(&zone.layer)]),
        Sexpr::list(vec![Sexpr::sym("uuid"), Sexpr::str(uuid)]),
    ];
    if !zone.name.is_empty() {
        items.push(Sexpr::list(vec![
            Sexpr::sym("name"),
            Sexpr::str(&zone.name),
        ]));
    }
    items.extend([
        Sexpr::list(vec![
            Sexpr::sym("hatch"),
            Sexpr::sym("edge"),
            Sexpr::num(0.5),
        ]),
        Sexpr::list(vec![
            Sexpr::sym("priority"),
            Sexpr::int(zone.priority as i64),
        ]),
        Sexpr::list(vec![
            Sexpr::sym("connect_pads"),
            Sexpr::list(vec![Sexpr::sym("clearance"), Sexpr::num(zone.clearance_mm)]),
        ]),
        Sexpr::list(vec![
            Sexpr::sym("min_thickness"),
            Sexpr::num(zone.min_thickness_mm),
        ]),
        Sexpr::list(vec![Sexpr::sym("filled_areas_thickness"), Sexpr::sym("no")]),
        Sexpr::list(vec![
            Sexpr::sym("fill"),
            Sexpr::sym("yes"),
            Sexpr::list(vec![
                Sexpr::sym("thermal_gap"),
                Sexpr::num(zone.thermal_gap_mm),
            ]),
            Sexpr::list(vec![
                Sexpr::sym("thermal_bridge_width"),
                Sexpr::num(zone.thermal_bridge_width_mm),
            ]),
        ]),
        build_polygon_node(board, &zone.polygon),
    ]);
    Sexpr::list(items)
}

fn build_footprint_node(
    board: &BoardState,
    comp: &ComponentInstance,
    fp_def: Option<&FootprintDef>,
    pl: Placement,
    net_codes: &BTreeMap<String, usize>,
) -> Result<Sexpr, KicadError> {
    if let Some(fp) = fp_def {
        if let Some(raw) = &fp.raw_kicad_mod {
            return transform_raw_kicad_mod(board, comp, raw, pl, net_codes);
        }
    }
    Ok(synthesize_footprint_node(
        board, comp, fp_def, pl, net_codes,
    ))
}

fn build_footprint_at_node(board: &BoardState, pl: Placement) -> Sexpr {
    let (kx, ky) = board.frame.to_kicad(pl.position());
    let rot = normalize_angle_deg(pl.rot_deg);
    if rot.abs() < 1e-6 {
        Sexpr::list(vec![Sexpr::sym("at"), Sexpr::num(kx), Sexpr::num(ky)])
    } else {
        Sexpr::list(vec![
            Sexpr::sym("at"),
            Sexpr::num(kx),
            Sexpr::num(ky),
            Sexpr::num(rot),
        ])
    }
}

/// Convert `comp.silk` (`du, dv` in Board Frame) to `.kicad_pcb` footprint-child local `(cx, cy, abs_angle)`.
fn silk_override_in_pcb_local(
    pl: Placement,
    du: f64,
    dv: f64,
    silk_rot_deg: f64,
) -> (f64, f64, f64) {
    let target_board = Point2D::new(pl.u + du, pl.v + dv);
    let (lx, ly_raw) = pl.board_to_local(target_board);
    let cy = match pl.side {
        ComponentSide::Front => ly_raw,
        ComponentSide::Back => -ly_raw,
    };
    (round4(lx), round4(cy), normalize_angle_deg(silk_rot_deg))
}

fn transform_raw_kicad_mod(
    board: &BoardState,
    comp: &ComponentInstance,
    raw_kicad_mod: &str,
    pl: Placement,
    net_codes: &BTreeMap<String, usize>,
) -> Result<Sexpr, KicadError> {
    let ast = parse_sexpr(raw_kicad_mod)?;
    let Some(orig_items) = ast.as_list() else {
        return Err(KicadError::Sexpr("invalid .kicad_mod root".to_string()));
    };

    let is_back = pl.side == ComponentSide::Back;
    let comp_kicad_uuid = kicad_uuid_for("comp", &comp.uuid);
    let fab_layer = pl.map_layer("F.Fab");

    let mut out_items: Vec<Sexpr> = vec![Sexpr::sym("footprint"), Sexpr::str(&comp.footprint_id)];
    if comp.constraint == PlacementConstraint::Locked {
        out_items.push(Sexpr::list(vec![Sexpr::sym("locked"), Sexpr::sym("yes")]));
    }
    out_items.push(Sexpr::list(vec![
        Sexpr::sym("layer"),
        Sexpr::str(pl.side.primary_copper_layer()),
    ]));
    out_items.push(Sexpr::list(vec![
        Sexpr::sym("uuid"),
        Sexpr::str(&comp_kicad_uuid),
    ]));
    out_items.push(build_footprint_at_node(board, pl));
    out_items.push(Sexpr::list(vec![
        Sexpr::sym("path"),
        Sexpr::str(format!("/{comp_kicad_uuid}")),
    ]));

    let mut seen_reference = false;
    let mut seen_value = false;
    let mut seen_footprint_prop = false;
    let mut seen_mpn = false;
    let mut seen_custom_props: BTreeSet<String> = BTreeSet::new();
    let mut seen_attr = false;
    let mut pad_idx = 0usize;
    let mut child_idx = 0usize;

    let raw_has_ref_prop = orig_items.iter().skip(2).any(|it| {
        it.head() == Some("property")
            && it.as_list().and_then(|l| l.get(1)).and_then(Sexpr::as_atom) == Some("Reference")
    });
    let raw_has_val_prop = orig_items.iter().skip(2).any(|it| {
        it.head() == Some("property")
            && it.as_list().and_then(|l| l.get(1)).and_then(Sexpr::as_atom) == Some("Value")
    });

    let mut body_children: Vec<Sexpr> = Vec::new();
    let mut extra_props: Vec<Sexpr> = Vec::new();

    for item in orig_items.iter().skip(2) {
        let Some(tag) = item.head() else {
            body_children.push(item.clone());
            continue;
        };

        // Strip library-only or header tags that we set above
        if matches!(
            tag,
            "version"
                | "generator"
                | "generator_version"
                | "layer"
                | "uuid"
                | "tstamp"
                | "at"
                | "path"
                | "locked"
        ) {
            continue;
        }

        let mut node = item.clone();
        child_idx += 1;

        match tag {
            "property" => {
                let key = node
                    .as_list()
                    .and_then(|l| l.get(1))
                    .and_then(Sexpr::as_atom)
                    .unwrap_or("")
                    .to_string();

                transform_text_like_node(&mut node, pl, is_back);
                set_or_replace_child_uuid(
                    &mut node,
                    &deterministic_uuid(&["fp-prop", &comp.uuid, &key, &child_idx.to_string()]),
                );

                match key.as_str() {
                    "Reference" => {
                        seen_reference = true;
                        set_second_arg_str(&mut node, &comp.refdes);
                        if let Some(silk) = comp.silk {
                            let (cx, cy, ang) =
                                silk_override_in_pcb_local(pl, silk.du, silk.dv, silk.rot_deg);
                            set_at_child(&mut node, cx, cy, Some(ang));
                            set_hide_flag(&mut node, silk.hidden);
                            if let Some(sz) = silk.size_mm {
                                set_property_font_size(&mut node, sz);
                            }
                        }
                    }
                    "Value" => {
                        seen_value = true;
                        set_second_arg_str(&mut node, &comp.value);
                    }
                    "Footprint" => {
                        seen_footprint_prop = true;
                        set_second_arg_str(&mut node, &comp.footprint_id);
                    }
                    k if k.eq_ignore_ascii_case("MPN") => {
                        seen_mpn = true;
                        set_first_arg_str(&mut node, "mpn");
                        if let Some(mpn) = &comp.mpn {
                            set_second_arg_str(&mut node, mpn);
                        }
                    }
                    other => {
                        if let Some(val) = comp.properties.get(other) {
                            seen_custom_props.insert(other.to_string());
                            set_second_arg_str(&mut node, val);
                        }
                    }
                }
                body_children.push(node);
            }
            "fp_text" => {
                let kind = node
                    .as_list()
                    .and_then(|l| l.get(1))
                    .and_then(Sexpr::as_atom)
                    .unwrap_or("")
                    .to_string();
                let orig_hidden = node.find_child("hide").is_some()
                    || node
                        .as_list()
                        .is_some_and(|l| l.iter().any(|x| x.as_atom() == Some("hide")));

                transform_text_like_node(&mut node, pl, is_back);

                if kind == "reference" {
                    if raw_has_ref_prop {
                        // Avoid duplicate Reference label when KiCad 8+ `(property "Reference" ...)` already exists.
                        continue;
                    }
                    seen_reference = true;
                    let layer = node
                        .child_str("layer")
                        .map(str::to_string)
                        .unwrap_or_else(|| pl.map_layer("F.SilkS"));
                    let (cx, cy, ang, hidden) = if let Some(silk) = comp.silk {
                        let (sx, sy, sa) =
                            silk_override_in_pcb_local(pl, silk.du, silk.dv, silk.rot_deg);
                        (sx, sy, sa, silk.hidden)
                    } else {
                        let (cx, cy, ang) = extract_at_xya(&node);
                        (cx, cy, ang, orig_hidden)
                    };
                    let mut prop = make_property_node(
                        "Reference",
                        &comp.refdes,
                        cx,
                        cy,
                        ang,
                        &layer,
                        hidden,
                        is_back,
                        &deterministic_uuid(&["fp-prop", &comp.uuid, "Reference"]),
                    );
                    if let Some(sz) = comp.silk.and_then(|s| s.size_mm) {
                        set_property_font_size(&mut prop, sz);
                    }
                    extra_props.push(prop);
                    continue;
                } else if kind == "value" {
                    if raw_has_val_prop {
                        continue;
                    }
                    seen_value = true;
                    let layer = node
                        .child_str("layer")
                        .map(str::to_string)
                        .unwrap_or_else(|| fab_layer.clone());
                    let (cx, cy, ang) = extract_at_xya(&node);
                    extra_props.push(make_property_node(
                        "Value",
                        &comp.value,
                        cx,
                        cy,
                        ang,
                        &layer,
                        orig_hidden,
                        is_back,
                        &deterministic_uuid(&["fp-prop", &comp.uuid, "Value"]),
                    ));
                    continue;
                }

                set_or_replace_child_uuid(
                    &mut node,
                    &deterministic_uuid(&["fp-text", &comp.uuid, &child_idx.to_string()]),
                );
                body_children.push(node);
            }
            "attr" => {
                seen_attr = true;
                update_attr_dnp(&mut node, comp.dnp);
                body_children.push(node);
            }
            "pad" => {
                let pad_num = node
                    .as_list()
                    .and_then(|l| l.get(1))
                    .and_then(Sexpr::as_atom)
                    .unwrap_or("")
                    .to_string();
                let zc = board.effective_pad_zone_connect(comp, &pad_num);
                let keep_pad = transform_pad_node(
                    &mut node, comp, &pad_num, pad_idx, pl, is_back, net_codes, zc,
                );
                pad_idx += 1;
                if keep_pad {
                    body_children.push(node);
                }
            }
            "fp_line" | "fp_rect" | "fp_circle" | "fp_arc" | "fp_poly" | "fp_curve" => {
                transform_graphic_node(&mut node, pl, is_back);
                if comp.dnp && node.child_str("layer").is_some_and(is_paste_layer) {
                    continue;
                }
                set_or_replace_child_uuid(
                    &mut node,
                    &deterministic_uuid(&["fp-gfx", &comp.uuid, &child_idx.to_string()]),
                );
                body_children.push(node);
            }
            _ => {
                body_children.push(node);
            }
        }
    }

    // Insert any missing standard/custom properties right after header
    if !seen_reference {
        let silk_layer = pl.map_layer("F.SilkS");
        let (cx, cy, ang, hidden) = match comp.silk {
            Some(s) => {
                let (x, y, a) = silk_override_in_pcb_local(pl, s.du, s.dv, s.rot_deg);
                (x, y, a, s.hidden)
            }
            None => (
                0.0,
                if is_back { 1.5 } else { -1.5 },
                normalize_angle_deg(pl.rot_deg),
                false,
            ),
        };
        let mut prop = make_property_node(
            "Reference",
            &comp.refdes,
            cx,
            cy,
            ang,
            &silk_layer,
            hidden,
            is_back,
            &deterministic_uuid(&["fp-prop", &comp.uuid, "Reference"]),
        );
        if let Some(sz) = comp.silk.and_then(|s| s.size_mm) {
            set_property_font_size(&mut prop, sz);
        }
        extra_props.push(prop);
    }
    if !seen_value {
        extra_props.push(make_property_node(
            "Value",
            &comp.value,
            0.0,
            if is_back { -1.5 } else { 1.5 },
            normalize_angle_deg(pl.rot_deg),
            &fab_layer,
            false,
            is_back,
            &deterministic_uuid(&["fp-prop", &comp.uuid, "Value"]),
        ));
    }
    if !seen_footprint_prop {
        extra_props.push(make_property_node(
            "Footprint",
            &comp.footprint_id,
            0.0,
            0.0,
            normalize_angle_deg(pl.rot_deg),
            &fab_layer,
            true,
            is_back,
            &deterministic_uuid(&["fp-prop", &comp.uuid, "Footprint"]),
        ));
    }
    let mut emitted_mpn = seen_mpn;
    if !seen_mpn {
        if let Some(mpn) = &comp.mpn {
            if !mpn.is_empty() {
                emitted_mpn = true;
                extra_props.push(make_property_node(
                    "mpn",
                    mpn,
                    0.0,
                    0.0,
                    normalize_angle_deg(pl.rot_deg),
                    &fab_layer,
                    true,
                    is_back,
                    &deterministic_uuid(&["fp-prop", &comp.uuid, "mpn"]),
                ));
            }
        }
    }
    for (k, v) in &comp.properties {
        let is_mpn_key = k.eq_ignore_ascii_case("mpn");
        let skip = matches!(k.as_str(), "Reference" | "Value" | "Footprint")
            || seen_custom_props.contains(k)
            || (is_mpn_key && emitted_mpn);
        if !skip {
            let prop_key = if is_mpn_key {
                emitted_mpn = true;
                "mpn"
            } else {
                k.as_str()
            };
            extra_props.push(make_property_node(
                prop_key,
                v,
                0.0,
                0.0,
                normalize_angle_deg(pl.rot_deg),
                &fab_layer,
                true,
                is_back,
                &deterministic_uuid(&["fp-prop", &comp.uuid, "custom", prop_key]),
            ));
        }
    }
    if !seen_attr && comp.dnp {
        extra_props.push(Sexpr::list(vec![Sexpr::sym("attr"), Sexpr::sym("dnp")]));
    }

    out_items.extend(extra_props);
    out_items.extend(body_children);

    Ok(Sexpr::List(out_items))
}

fn synthesize_footprint_node(
    board: &BoardState,
    comp: &ComponentInstance,
    fp_def: Option<&FootprintDef>,
    pl: Placement,
    net_codes: &BTreeMap<String, usize>,
) -> Sexpr {
    let is_back = pl.side == ComponentSide::Back;
    let comp_kicad_uuid = kicad_uuid_for("comp", &comp.uuid);
    let silk_layer = pl.map_layer("F.SilkS");
    let fab_layer = pl.map_layer("F.Fab");
    let crtyd_layer = pl.map_layer("F.CrtYd");

    let mut items: Vec<Sexpr> = vec![Sexpr::sym("footprint"), Sexpr::str(&comp.footprint_id)];
    if comp.constraint == PlacementConstraint::Locked {
        items.push(Sexpr::list(vec![Sexpr::sym("locked"), Sexpr::sym("yes")]));
    }
    items.extend([
        Sexpr::list(vec![
            Sexpr::sym("layer"),
            Sexpr::str(pl.side.primary_copper_layer()),
        ]),
        Sexpr::list(vec![Sexpr::sym("uuid"), Sexpr::str(&comp_kicad_uuid)]),
        build_footprint_at_node(board, pl),
        Sexpr::list(vec![
            Sexpr::sym("path"),
            Sexpr::str(format!("/{comp_kicad_uuid}")),
        ]),
    ]);

    // Compute safe default text offset outside courtyard / pads so silk never overlaps pads
    let courtyard_rings: Vec<Vec<(f64, f64)>> = match fp_def {
        Some(fp) if !fp.courtyards.is_empty() => fp.courtyards.clone(),
        Some(fp) => vec![fp.local_courtyard_polygon()],
        None => vec![vec![(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)]],
    };
    let min_local_y = courtyard_rings
        .iter()
        .flatten()
        .map(|p| p.1)
        .fold(-0.5_f64, f64::min);
    let max_local_y = courtyard_rings
        .iter()
        .flatten()
        .map(|p| p.1)
        .fold(0.5_f64, f64::max);

    let (ref_cx, ref_cy, ref_ang, ref_hidden) = match comp.silk {
        Some(s) => {
            let (x, y, a) = silk_override_in_pcb_local(pl, s.du, s.dv, s.rot_deg);
            (x, y, a, s.hidden)
        }
        None => {
            let raw_y = min_local_y - 0.9;
            let cy = if is_back { -raw_y } else { raw_y };
            (0.0, round4(cy), normalize_angle_deg(pl.rot_deg), false)
        }
    };
    let val_cy = {
        let raw_y = max_local_y + 0.9;
        round4(if is_back { -raw_y } else { raw_y })
    };

    let mut ref_prop = make_property_node(
        "Reference",
        &comp.refdes,
        ref_cx,
        ref_cy,
        ref_ang,
        &silk_layer,
        ref_hidden,
        is_back,
        &deterministic_uuid(&["synth-prop", &comp.uuid, "Reference"]),
    );
    if let Some(sz) = comp.silk.and_then(|s| s.size_mm) {
        set_property_font_size(&mut ref_prop, sz);
    }
    items.push(ref_prop);
    items.push(make_property_node(
        "Value",
        &comp.value,
        0.0,
        val_cy,
        normalize_angle_deg(pl.rot_deg),
        &fab_layer,
        false,
        is_back,
        &deterministic_uuid(&["synth-prop", &comp.uuid, "Value"]),
    ));
    items.push(make_property_node(
        "Footprint",
        &comp.footprint_id,
        0.0,
        0.0,
        normalize_angle_deg(pl.rot_deg),
        &fab_layer,
        true,
        is_back,
        &deterministic_uuid(&["synth-prop", &comp.uuid, "Footprint"]),
    ));

    let mut emitted_mpn = false;
    if let Some(mpn) = &comp.mpn {
        if !mpn.is_empty() {
            emitted_mpn = true;
            items.push(make_property_node(
                "mpn",
                mpn,
                0.0,
                0.0,
                normalize_angle_deg(pl.rot_deg),
                &fab_layer,
                true,
                is_back,
                &deterministic_uuid(&["synth-prop", &comp.uuid, "mpn"]),
            ));
        }
    }
    for (k, v) in &comp.properties {
        let is_mpn_key = k.eq_ignore_ascii_case("mpn");
        let skip = matches!(k.as_str(), "Reference" | "Value" | "Footprint")
            || (is_mpn_key && emitted_mpn);
        if !skip {
            let prop_key = if is_mpn_key {
                emitted_mpn = true;
                "mpn"
            } else {
                k.as_str()
            };
            items.push(make_property_node(
                prop_key,
                v,
                0.0,
                0.0,
                normalize_angle_deg(pl.rot_deg),
                &fab_layer,
                true,
                is_back,
                &deterministic_uuid(&["synth-prop", &comp.uuid, "custom", prop_key]),
            ));
        }
    }

    // `(attr smd|through_hole [dnp])`
    let has_th = fp_def.is_some_and(|fp| fp.pads.iter().any(|p| p.kind == PadKind::ThruHole));
    let mut attr_items = vec![
        Sexpr::sym("attr"),
        Sexpr::sym(if has_th { "through_hole" } else { "smd" }),
    ];
    if comp.dnp {
        attr_items.push(Sexpr::sym("dnp"));
    }
    items.push(Sexpr::list(attr_items));

    // Courtyards
    for (r_idx, ring) in courtyard_rings.iter().enumerate() {
        if ring.len() >= 3 {
            for i in 0..ring.len() {
                let (x0, y0) = ring[i];
                let (x1, y1) = ring[(i + 1) % ring.len()];
                let my0 = if is_back { -y0 } else { y0 };
                let my1 = if is_back { -y1 } else { y1 };
                items.push(make_fp_line_node(
                    x0,
                    my0,
                    x1,
                    my1,
                    0.05,
                    &crtyd_layer,
                    &deterministic_uuid(&[
                        "synth-crtyd",
                        &comp.uuid,
                        &r_idx.to_string(),
                        &i.to_string(),
                    ]),
                ));
            }
        }
    }

    if let Some(fp) = fp_def {
        for (idx, line) in fp.silk_lines.iter().enumerate() {
            let my0 = if is_back { -line.start_y } else { line.start_y };
            let my1 = if is_back { -line.end_y } else { line.end_y };
            items.push(make_fp_line_node(
                line.start_x,
                my0,
                line.end_x,
                my1,
                line.width,
                &pl.map_layer(&line.layer),
                &deterministic_uuid(&["synth-silk", &comp.uuid, &idx.to_string()]),
            ));
        }
        for (idx, line) in fp.fab_lines.iter().enumerate() {
            let my0 = if is_back { -line.start_y } else { line.start_y };
            let my1 = if is_back { -line.end_y } else { line.end_y };
            items.push(make_fp_line_node(
                line.start_x,
                my0,
                line.end_x,
                my1,
                line.width,
                &pl.map_layer(&line.layer),
                &deterministic_uuid(&["synth-fab", &comp.uuid, &idx.to_string()]),
            ));
        }
        for (pad_idx, pad) in fp.pads.iter().enumerate() {
            let zc = board.effective_pad_zone_connect(comp, &pad.number);
            if let Some(pad_node) = synthesize_pad_node(comp, pad, pad_idx, pl, net_codes, zc) {
                items.push(pad_node);
            }
        }
    }

    items.push(Sexpr::list(vec![
        Sexpr::sym("embedded_fonts"),
        Sexpr::sym("no"),
    ]));

    Sexpr::List(items)
}

fn is_paste_layer(layer: &str) -> bool {
    matches!(layer, "F.Paste" | "B.Paste" | "*.Paste") || layer.ends_with(".Paste")
}

fn synthesize_pad_node(
    comp: &ComponentInstance,
    pad: &PadDef,
    pad_idx: usize,
    pl: Placement,
    net_codes: &BTreeMap<String, usize>,
    zone_connect: Option<kinection_model::ZoneConnect>,
) -> Option<Sexpr> {
    let is_back = pl.side == ComponentSide::Back;
    let kind_sym = match pad.kind {
        PadKind::Smd => "smd",
        PadKind::ThruHole => "thru_hole",
        PadKind::NpThruHole => "np_thru_hole",
    };
    let shape_sym = match pad.shape {
        PadShape::Circle => "circle",
        PadShape::Rect | PadShape::Custom => "rect",
        PadShape::RoundRect => "roundrect",
        PadShape::Oval => "oval",
    };

    let ly = if is_back { -pad.local_y } else { pad.local_y };
    let abs_angle = pl.world_pad_angle_deg(pad.local_angle_deg);
    let at_node = if abs_angle.abs() < 1e-6 {
        Sexpr::list(vec![
            Sexpr::sym("at"),
            Sexpr::num(pad.local_x),
            Sexpr::num(ly),
        ])
    } else {
        Sexpr::list(vec![
            Sexpr::sym("at"),
            Sexpr::num(pad.local_x),
            Sexpr::num(ly),
            Sexpr::num(abs_angle),
        ])
    };

    let mut pad_items = vec![
        Sexpr::sym("pad"),
        Sexpr::str(&pad.number),
        Sexpr::sym(kind_sym),
        Sexpr::sym(shape_sym),
        at_node,
        Sexpr::list(vec![
            Sexpr::sym("size"),
            Sexpr::num(pad.size_w),
            Sexpr::num(pad.size_h),
        ]),
    ];

    if matches!(pad.kind, PadKind::ThruHole | PadKind::NpThruHole) || pad.drill_mm.is_some() {
        let d = pad
            .drill_mm
            .unwrap_or_else(|| round4((pad.size_w.min(pad.size_h) * 0.5).max(0.2)));
        pad_items.push(Sexpr::list(vec![Sexpr::sym("drill"), Sexpr::num(d)]));
    }

    // Build mapped layers, ensuring proper solder mask openings for synthetic pads
    let had_explicit_layers = !pad.layers.is_empty();
    let mut mapped_layers: Vec<String> = pad.layers.iter().map(|l| pl.map_layer(l)).collect();
    if comp.dnp {
        mapped_layers.retain(|l| !is_paste_layer(l));
        if had_explicit_layers && mapped_layers.is_empty() {
            // Paste-only aperture pad on a DNP component: omit completely.
            return None;
        }
    }
    if mapped_layers.is_empty() {
        match pad.kind {
            PadKind::Smd => {
                mapped_layers.push(pl.side.primary_copper_layer().to_string());
            }
            PadKind::ThruHole => {
                mapped_layers.push("*.Cu".to_string());
            }
            PadKind::NpThruHole => {
                mapped_layers.push("*.Mask".to_string());
            }
        }
    }
    let has_mask = mapped_layers.iter().any(|l| l.ends_with(".Mask"));
    if !has_mask {
        if mapped_layers.iter().any(|l| l == "*.Cu") {
            mapped_layers.push("*.Mask".to_string());
        } else {
            if mapped_layers.iter().any(|l| l == "F.Cu") {
                mapped_layers.push("F.Mask".to_string());
                if pad.kind == PadKind::Smd && !comp.dnp {
                    mapped_layers.push("F.Paste".to_string());
                }
            }
            if mapped_layers.iter().any(|l| l == "B.Cu") {
                mapped_layers.push("B.Mask".to_string());
                if pad.kind == PadKind::Smd && !comp.dnp {
                    mapped_layers.push("B.Paste".to_string());
                }
            }
        }
    }

    let mut layers_node = vec![Sexpr::sym("layers")];
    for l in &mapped_layers {
        layers_node.push(Sexpr::str(l));
    }
    pad_items.push(Sexpr::list(layers_node));

    if pad.shape == PadShape::RoundRect {
        pad_items.push(Sexpr::list(vec![
            Sexpr::sym("roundrect_rratio"),
            Sexpr::num(0.25),
        ]));
    }

    let has_copper = mapped_layers
        .iter()
        .any(|l| l == "*.Cu" || l.ends_with(".Cu"));
    if has_copper && !pad.number.is_empty() {
        if let Some(net_name) = comp.net_for_pad(&pad.number) {
            if let Some(&code) = net_codes.get(net_name) {
                pad_items.push(Sexpr::list(vec![
                    Sexpr::sym("net"),
                    Sexpr::int(code as i64),
                    Sexpr::str(net_name),
                ]));
            }
        }
    }

    if let Some(zc) = zone_connect {
        pad_items.push(Sexpr::list(vec![
            Sexpr::sym("zone_connect"),
            Sexpr::int(i64::from(zc.kicad_code())),
        ]));
    }

    pad_items.push(Sexpr::list(vec![
        Sexpr::sym("uuid"),
        Sexpr::str(pad_instance_uuid(&comp.uuid, &pad.number, pad_idx)),
    ]));

    Some(Sexpr::list(pad_items))
}

#[allow(clippy::too_many_arguments)]
fn make_property_node(
    key: &str,
    val: &str,
    cx: f64,
    cy: f64,
    angle_deg: f64,
    layer: &str,
    hidden: bool,
    mirrored: bool,
    uuid: &str,
) -> Sexpr {
    let mut effects = vec![
        Sexpr::sym("effects"),
        Sexpr::list(vec![
            Sexpr::sym("font"),
            Sexpr::list(vec![Sexpr::sym("size"), Sexpr::num(1.0), Sexpr::num(1.0)]),
            Sexpr::list(vec![Sexpr::sym("thickness"), Sexpr::num(0.15)]),
        ]),
    ];
    if mirrored {
        effects.push(Sexpr::list(vec![
            Sexpr::sym("justify"),
            Sexpr::sym("mirror"),
        ]));
    }

    let mut items = vec![
        Sexpr::sym("property"),
        Sexpr::str(key),
        Sexpr::str(val),
        Sexpr::list(vec![
            Sexpr::sym("at"),
            Sexpr::num(cx),
            Sexpr::num(cy),
            Sexpr::num(angle_deg),
        ]),
        Sexpr::list(vec![Sexpr::sym("layer"), Sexpr::str(layer)]),
    ];
    if hidden {
        items.push(Sexpr::list(vec![Sexpr::sym("hide"), Sexpr::sym("yes")]));
    }
    items.push(Sexpr::list(vec![Sexpr::sym("uuid"), Sexpr::str(uuid)]));
    items.push(Sexpr::list(effects));
    Sexpr::list(items)
}

fn make_fp_line_node(
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    width: f64,
    layer: &str,
    uuid: &str,
) -> Sexpr {
    Sexpr::list(vec![
        Sexpr::sym("fp_line"),
        Sexpr::list(vec![Sexpr::sym("start"), Sexpr::num(x0), Sexpr::num(y0)]),
        Sexpr::list(vec![Sexpr::sym("end"), Sexpr::num(x1), Sexpr::num(y1)]),
        Sexpr::list(vec![
            Sexpr::sym("stroke"),
            Sexpr::list(vec![Sexpr::sym("width"), Sexpr::num(width)]),
            Sexpr::list(vec![Sexpr::sym("type"), Sexpr::sym("solid")]),
        ]),
        Sexpr::list(vec![Sexpr::sym("layer"), Sexpr::str(layer)]),
        Sexpr::list(vec![Sexpr::sym("uuid"), Sexpr::str(uuid)]),
    ])
}

fn transform_text_like_node(node: &mut Sexpr, pl: Placement, is_back: bool) {
    remap_child_layer(node, pl);
    let mut local_x = 0.0;
    let mut local_y = 0.0;
    let mut local_ang = 0.0;
    if let Some(at_node) = node.find_child("at") {
        if let Some(items) = at_node.as_list() {
            local_x = items.get(1).and_then(Sexpr::as_f64).unwrap_or(0.0);
            local_y = items.get(2).and_then(Sexpr::as_f64).unwrap_or(0.0);
            local_ang = items.get(3).and_then(Sexpr::as_f64).unwrap_or(0.0);
        }
    }
    let eff_y = if is_back { -local_y } else { local_y };
    let abs_ang = pl.world_pad_angle_deg(local_ang);
    set_at_child(node, local_x, eff_y, Some(abs_ang));

    if is_back {
        ensure_text_mirror_justify(node);
    }
}

fn ensure_text_mirror_justify(node: &mut Sexpr) {
    if let Some(effects) = node.find_child_mut("effects") {
        if let Some(justify) = effects.find_child_mut("justify") {
            if let Some(j_items) = justify.as_list_mut() {
                let has_mirror = j_items.iter().any(|x| x.as_atom() == Some("mirror"));
                if !has_mirror {
                    j_items.push(Sexpr::sym("mirror"));
                }
            }
        } else if let Some(e_items) = effects.as_list_mut() {
            e_items.push(Sexpr::list(vec![
                Sexpr::sym("justify"),
                Sexpr::sym("mirror"),
            ]));
        }
    }
}

/// Update `(effects (font (size s s) (thickness t)))` on a footprint property node (#42).
fn set_property_font_size(node: &mut Sexpr, size_mm: f64) {
    let sz = round4(size_mm.clamp(0.4, 5.0));
    let thick = round4((sz * 0.15).clamp(0.10, 0.25));
    let Some(items) = node.as_list_mut() else {
        return;
    };
    if let Some(effects) = items.iter_mut().find(|c| c.is_tagged("effects")) {
        if let Some(eff_items) = effects.as_list_mut() {
            if let Some(font) = eff_items.iter_mut().find(|c| c.is_tagged("font")) {
                if let Some(font_items) = font.as_list_mut() {
                    font_items.retain(|c| !c.is_tagged("size") && !c.is_tagged("thickness"));
                    font_items.push(Sexpr::list(vec![
                        Sexpr::sym("size"),
                        Sexpr::num(sz),
                        Sexpr::num(sz),
                    ]));
                    font_items.push(Sexpr::list(vec![
                        Sexpr::sym("thickness"),
                        Sexpr::num(thick),
                    ]));
                    return;
                }
            }
            eff_items.push(Sexpr::list(vec![
                Sexpr::sym("font"),
                Sexpr::list(vec![Sexpr::sym("size"), Sexpr::num(sz), Sexpr::num(sz)]),
                Sexpr::list(vec![Sexpr::sym("thickness"), Sexpr::num(thick)]),
            ]));
            return;
        }
    }
    items.push(Sexpr::list(vec![
        Sexpr::sym("effects"),
        Sexpr::list(vec![
            Sexpr::sym("font"),
            Sexpr::list(vec![Sexpr::sym("size"), Sexpr::num(sz), Sexpr::num(sz)]),
            Sexpr::list(vec![Sexpr::sym("thickness"), Sexpr::num(thick)]),
        ]),
    ]));
}

#[allow(clippy::too_many_arguments)]
fn transform_pad_node(
    node: &mut Sexpr,
    comp: &ComponentInstance,
    pad_num: &str,
    pad_idx: usize,
    pl: Placement,
    is_back: bool,
    net_codes: &BTreeMap<String, usize>,
    zone_connect: Option<kinection_model::ZoneConnect>,
) -> bool {
    // Update `(layers ...)` (stripping `*.Paste` on DNP components) and check whether this pad carries copper
    let mut has_copper = false;
    let mut had_layers_node = false;
    let mut layers_became_empty = false;
    if let Some(layers_node) = node.find_child_mut("layers") {
        had_layers_node = true;
        if let Some(l_items) = layers_node.as_list_mut() {
            for tok in l_items.iter_mut().skip(1) {
                if let Sexpr::Atom { value, .. } = tok {
                    *value = pl.map_layer(value);
                }
            }
            if comp.dnp {
                let orig_len = l_items.len();
                let mut i = 1;
                while i < l_items.len() {
                    if l_items[i].as_atom().is_some_and(is_paste_layer) {
                        l_items.remove(i);
                    } else {
                        i += 1;
                    }
                }
                if orig_len > 1 && l_items.len() == 1 {
                    layers_became_empty = true;
                }
            }
            for tok in l_items.iter().skip(1) {
                if let Some(value) = tok.as_atom() {
                    if value == "*.Cu" || value.ends_with(".Cu") {
                        has_copper = true;
                    }
                }
            }
        }
    }
    if layers_became_empty {
        return false;
    }
    if !had_layers_node {
        let pad_kind = node
            .as_list()
            .and_then(|l| l.get(2))
            .and_then(Sexpr::as_atom)
            .unwrap_or("");
        has_copper = pad_kind != "np_thru_hole";
    }

    // Transform `(at lx ly [angle])` -> mirrored `ly` + absolute world angle
    let mut local_x = 0.0;
    let mut local_y = 0.0;
    let mut local_ang = 0.0;
    if let Some(at_node) = node.find_child("at") {
        if let Some(items) = at_node.as_list() {
            local_x = items.get(1).and_then(Sexpr::as_f64).unwrap_or(0.0);
            local_y = items.get(2).and_then(Sexpr::as_f64).unwrap_or(0.0);
            local_ang = items.get(3).and_then(Sexpr::as_f64).unwrap_or(0.0);
        }
    }
    let eff_y = if is_back { -local_y } else { local_y };
    let abs_ang = pl.world_pad_angle_deg(local_ang);
    set_at_child(
        node,
        local_x,
        eff_y,
        if abs_ang.abs() < 1e-6 {
            None
        } else {
            Some(abs_ang)
        },
    );

    if is_back {
        if let Some(drill) = node.find_child_mut("drill") {
            mirror_xy_tag_in_place(drill, "offset");
        }
        if let Some(prims) = node.find_child_mut("primitives") {
            mirror_y_recursive(prims);
        }
    }

    // Remove any existing `(net ...)` and attach connected net only to copper-bearing pads
    if let Some(items) = node.as_list_mut() {
        items.retain(|c| !c.is_tagged("net"));
        if has_copper && !pad_num.is_empty() {
            if let Some(net_name) = comp.net_for_pad(pad_num) {
                if let Some(&code) = net_codes.get(net_name) {
                    items.push(Sexpr::list(vec![
                        Sexpr::sym("net"),
                        Sexpr::int(code as i64),
                        Sexpr::str(net_name),
                    ]));
                }
            }
        }
        if let Some(zc) = zone_connect {
            items.retain(|c| !c.is_tagged("zone_connect"));
            items.push(Sexpr::list(vec![
                Sexpr::sym("zone_connect"),
                Sexpr::int(i64::from(zc.kicad_code())),
            ]));
        }
    }

    set_or_replace_child_uuid(node, &pad_instance_uuid(&comp.uuid, pad_num, pad_idx));
    true
}

fn transform_graphic_node(node: &mut Sexpr, pl: Placement, is_back: bool) {
    remap_child_layer(node, pl);
    if is_back {
        mirror_y_recursive(node);
    }
}

fn mirror_y_recursive(node: &mut Sexpr) {
    for tag in ["start", "end", "mid", "center", "xy"] {
        if node.is_tagged(tag) {
            if let Some(items) = node.as_list_mut() {
                if let Some(y_val) = items.get(2).and_then(Sexpr::as_f64) {
                    items[2] = Sexpr::num(-y_val);
                }
            }
            return;
        }
    }
    if let Some(items) = node.as_list_mut() {
        for child in items.iter_mut().skip(1) {
            mirror_y_recursive(child);
        }
    }
}

fn mirror_xy_tag_in_place(parent: &mut Sexpr, tag: &str) {
    if let Some(child) = parent.find_child_mut(tag) {
        if let Some(items) = child.as_list_mut() {
            if let Some(y_val) = items.get(2).and_then(Sexpr::as_f64) {
                items[2] = Sexpr::num(-y_val);
            }
        }
    }
}

fn remap_child_layer(node: &mut Sexpr, pl: Placement) {
    if let Some(layer_node) = node.find_child_mut("layer") {
        if let Some(items) = layer_node.as_list_mut() {
            if let Some(Sexpr::Atom { value, .. }) = items.get_mut(1) {
                *value = pl.map_layer(value);
            }
        }
    }
}

fn extract_at_xya(node: &Sexpr) -> (f64, f64, f64) {
    if let Some(at_node) = node.find_child("at") {
        if let Some(items) = at_node.as_list() {
            let x = items.get(1).and_then(Sexpr::as_f64).unwrap_or(0.0);
            let y = items.get(2).and_then(Sexpr::as_f64).unwrap_or(0.0);
            let a = items.get(3).and_then(Sexpr::as_f64).unwrap_or(0.0);
            return (round4(x), round4(y), normalize_angle_deg(a));
        }
    }
    (0.0, 0.0, 0.0)
}

fn set_first_arg_str(node: &mut Sexpr, val: &str) {
    if let Some(items) = node.as_list_mut() {
        if items.len() > 1 {
            items[1] = Sexpr::str(val);
        }
    }
}

fn set_second_arg_str(node: &mut Sexpr, val: &str) {
    if let Some(items) = node.as_list_mut() {
        if items.len() > 2 {
            items[2] = Sexpr::str(val);
        }
    }
}

fn set_at_child(node: &mut Sexpr, x: f64, y: f64, angle: Option<f64>) {
    let new_at = match angle {
        Some(a) => Sexpr::list(vec![
            Sexpr::sym("at"),
            Sexpr::num(x),
            Sexpr::num(y),
            Sexpr::num(a),
        ]),
        None => Sexpr::list(vec![Sexpr::sym("at"), Sexpr::num(x), Sexpr::num(y)]),
    };
    if let Some(existing) = node.find_child_mut("at") {
        *existing = new_at;
    } else if let Some(items) = node.as_list_mut() {
        let pos = items.len().min(3);
        items.insert(pos, new_at);
    }
}

fn set_hide_flag(node: &mut Sexpr, hidden: bool) {
    let Some(items) = node.as_list_mut() else {
        return;
    };
    items.retain(|c| !c.is_tagged("hide") && c.as_atom() != Some("hide"));
    if hidden {
        items.push(Sexpr::list(vec![Sexpr::sym("hide"), Sexpr::sym("yes")]));
    }
}

fn set_or_replace_child_uuid(node: &mut Sexpr, uuid: &str) {
    let uuid_node = Sexpr::list(vec![Sexpr::sym("uuid"), Sexpr::str(uuid)]);
    if let Some(existing) = node.find_child_mut("uuid") {
        *existing = uuid_node;
    } else if let Some(items) = node.as_list_mut() {
        items.push(uuid_node);
    }
}

fn update_attr_dnp(attr_node: &mut Sexpr, dnp: bool) {
    let Some(items) = attr_node.as_list_mut() else {
        return;
    };
    let has_dnp = items.iter().skip(1).any(|a| a.as_atom() == Some("dnp"));
    if dnp && !has_dnp {
        items.push(Sexpr::sym("dnp"));
    } else if !dnp && has_dnp {
        items.retain(|a| a.as_atom() != Some("dnp"));
    }
}

/// Generate KiCad `.kicad_pro` JSON (netclasses + design rules) and `.kicad_dru` custom rules
/// (for `max_lengths`, `skew_groups`, and `diffpairs`).
pub fn export_kicad_pro_and_dru(board: &BoardState) -> Result<(String, String), KicadError> {
    let pro_json = build_kicad_pro_json(board)?;
    let dru_text = build_kicad_dru(board);
    Ok((pro_json, dru_text))
}

fn netclass_to_kicad_json(name: &str, rule: &NetclassRule, priority: i64) -> serde_json::Value {
    let dp_w = rule.diff_pair_width_mm.unwrap_or(rule.track_width_mm);
    let dp_g = rule.diff_pair_gap_mm.unwrap_or(rule.clearance_mm);
    serde_json::json!({
        "bus_width": 12,
        "clearance": round4(rule.clearance_mm),
        "diff_pair_gap": round4(dp_g),
        "diff_pair_via_gap": round4(dp_g),
        "diff_pair_width": round4(dp_w),
        "line_style": 0,
        "microvia_diameter": 0.3,
        "microvia_drill": 0.1,
        "name": name,
        "pcb_color": "rgba(0, 0, 0, 0.000)",
        "priority": priority,
        "schematic_color": "rgba(0, 0, 0, 0.000)",
        "track_width": round4(rule.track_width_mm),
        "via_diameter": round4(rule.via_diameter_mm),
        "via_drill": round4(rule.via_drill_mm),
        "wire_width": 6
    })
}

fn build_kicad_pro_json(board: &BoardState) -> Result<String, KicadError> {
    let mut classes = vec![netclass_to_kicad_json(
        "Default",
        &board.rules.default_netclass,
        2_147_483_647,
    )];
    for (idx, (nc_name, nc_rule)) in board.rules.netclasses.iter().enumerate() {
        classes.push(netclass_to_kicad_json(nc_name, nc_rule, idx as i64));
    }

    let mut assignments = serde_json::Map::new();
    let mut netclass_patterns = Vec::new();
    for net in &board.nets {
        if let Some(nc) = &net.netclass {
            if !nc.is_empty() && !nc.eq_ignore_ascii_case("default") {
                assignments.insert(net.name.clone(), serde_json::json!([nc]));
                netclass_patterns.push(serde_json::json!({
                    "netclass": nc,
                    "pattern": net.name,
                }));
            }
        }
    }

    let annular =
        ((board.rules.min_via_diameter_mm - board.rules.min_via_drill_mm) * 0.5).max(0.05);

    let pro = serde_json::json!({
        "board": {
            "design_settings": {
                "defaults": {
                    "board_outline_line_width": 0.05,
                    "copper_line_width": round4(board.rules.default_netclass.track_width_mm),
                    "courtyard_line_width": 0.05,
                    "fab_line_width": 0.1,
                    "silk_line_width": 0.12
                },
                "diff_pair_dimensions": [],
                "drc_exclusions": [],
                "meta": { "version": 2 },
                "rules": {
                    "allow_blind_buried_vias": false,
                    "allow_microvias": false,
                    "max_error": 0.005,
                    "min_clearance": round4(board.rules.min_clearance_mm),
                    "min_connection": 0.0,
                    "min_copper_edge_clearance": round4(board.rules.edge_clearance_mm),
                    "min_groove_width": 0.0,
                    "min_hole_clearance": round4(board.rules.min_clearance_mm),
                    "min_hole_to_hole": round4(board.rules.min_hole_to_hole_mm),
                    "min_microvia_diameter": 0.2,
                    "min_microvia_drill": 0.1,
                    "min_resolved_spokes": 2,
                    "min_silk_clearance": 0.0,
                    "min_text_height": 0.8,
                    "min_text_thickness": 0.08,
                    "min_through_hole_diameter": round4(board.rules.min_via_drill_mm),
                    "min_track_width": round4(board.rules.min_track_width_mm),
                    "min_via_annular_width": round4(annular),
                    "min_via_diameter": round4(board.rules.min_via_diameter_mm),
                    "solder_mask_to_copper_clearance": 0.0,
                    "use_height_for_length_calcs": true
                },
                "track_widths": [],
                "via_dimensions": []
            }
        },
        "boards": [],
        "libraries": {
            "pinned_footprint_libs": [],
            "pinned_symbol_libs": []
        },
        "meta": {
            "filename": format!("{}.kicad_pro", board.project_name),
            "version": 3
        },
        "net_settings": {
            "classes": classes,
            "meta": { "version": 4 },
            "net_colors": serde_json::Value::Null,
            "netclass_assignments": if assignments.is_empty() {
                serde_json::Value::Null
            } else {
                serde_json::Value::Object(assignments)
            },
            "netclass_patterns": netclass_patterns
        }
    });

    let mut s = serde_json::to_string_pretty(&pro)?;
    s.push('\n');
    Ok(s)
}

fn escape_dru_single_quoted(s: &str) -> String {
    s.replace('\\', "\\\\").replace('\'', "\\'")
}

fn build_net_list_condition(nets: &[String]) -> String {
    nets.iter()
        .map(|n| format!("A.NetName == '{}'", escape_dru_single_quoted(n)))
        .collect::<Vec<_>>()
        .join(" || ")
}

fn build_kicad_dru(board: &BoardState) -> String {
    let mut lines: Vec<String> = vec!["(version 1)".to_string()];

    for dp in &board.rules.diffpairs {
        let cond = build_net_list_condition(&[dp.pos_net.clone(), dp.neg_net.clone()]);
        let pad_escape = dp.pad_escape_mm.unwrap_or(2.0);
        let max_uncoupled = dp.max_uncoupled_mm.unwrap_or(0.0);
        let min_gap = fmt_f64(dp.min_gap_mm.unwrap_or(dp.gap_mm));
        let skew = fmt_f64(dp.max_skew_mm);

        // Follow Kinema `rules_gen.rs`: omit uniform `track_width` and `diff_pair_gap (max ...)`
        // from `.kicad_dru` when `pad_escape > 0` or `max_uncoupled > 0`, because KiCad DRC does
        // not exempt pad-escape fanouts (enforced accurately by `kinema check --strict` instead).
        lines.push(String::new());
        lines.push(format!("(rule \"diffpair_{}\"", dp.name));
        lines.push(format!("\t(condition \"{cond}\")"));
        if pad_escape <= 0.0 {
            let min_w = fmt_f64(dp.min_width_mm.unwrap_or(dp.width_mm));
            let opt_w = fmt_f64(dp.width_mm);
            if let Some(max_w_val) = dp.max_width_mm {
                let max_w = fmt_f64(max_w_val);
                lines.push(format!(
                    "\t(constraint track_width (min {min_w}mm) (opt {opt_w}mm) (max {max_w}mm))"
                ));
            } else {
                lines.push(format!(
                    "\t(constraint track_width (min {min_w}mm) (opt {opt_w}mm))"
                ));
            }
        }
        if pad_escape <= 0.0 && max_uncoupled <= 0.0 {
            let max_gap = fmt_f64(dp.max_gap_mm.unwrap_or(dp.gap_mm));
            lines.push(format!(
                "\t(constraint diff_pair_gap (min {min_gap}mm) (max {max_gap}mm))"
            ));
        } else {
            lines.push(format!("\t(constraint diff_pair_gap (min {min_gap}mm))"));
        }
        lines.push(format!("\t(constraint skew (max {skew}mm)))"));
    }

    for ml in &board.rules.max_lengths {
        let selected = board.select_nets(&ml.nets);
        let targets = if selected.is_empty() {
            &ml.nets
        } else {
            &selected
        };
        if targets.is_empty() {
            continue;
        }
        let cond = build_net_list_condition(targets);
        let mut bounds = Vec::new();
        if let Some(lo) = ml.min_length_mm {
            bounds.push(format!("(min {}mm)", fmt_f64(lo)));
        }
        if ml.max_length_mm.is_finite() && ml.max_length_mm > 0.0 && ml.max_length_mm < 100_000.0 {
            bounds.push(format!("(max {}mm)", fmt_f64(ml.max_length_mm)));
        }
        if bounds.is_empty() {
            continue;
        }
        lines.push(String::new());
        lines.push(format!("(rule \"max_length_{}\"", ml.name));
        lines.push(format!("\t(condition \"{cond}\")"));
        lines.push(format!("\t(constraint length {}))", bounds.join(" ")));
    }

    for sg in &board.rules.skew_groups {
        let selected = board.select_nets(&sg.nets);
        let targets = if selected.is_empty() {
            &sg.nets
        } else {
            &selected
        };
        if targets.is_empty() {
            continue;
        }
        let cond = build_net_list_condition(targets);
        let max_s = fmt_f64(sg.max_skew_mm);
        lines.push(String::new());
        lines.push(format!("(rule \"skew_group_{}\"", sg.name));
        lines.push(format!("\t(condition \"{cond}\")"));
        lines.push(format!("\t(constraint skew (max {max_s}mm)))"));
    }

    lines.push(String::new());
    lines.join("\n")
}

#[cfg(test)]
mod tests {
    use super::*;
    use kinection_model::{Contour, DesignRules, LayerStackup, Rect2D};

    #[test]
    fn test_export_omits_router_only_and_allow_nets_keepouts() {
        let mut board = BoardState::new(
            "ko_export",
            LayerStackup::two_layer(1.6),
            DesignRules::jlcpcb_2layer(),
        );
        board.outline.outer = Contour::rect(0.0, 0.0, 20.0, 20.0);
        let poly = Rect2D::new(5.0, 5.0, 10.0, 10.0).to_polygon();
        board.keepouts.push(KeepoutZone {
            name: "ko_real".into(),
            layers: vec!["*.Cu".into()],
            polygon: poly.clone(),
            forbid_footprints: false,
            forbid_tracks: true,
            forbid_vias: true,
            forbid_copperpour: false,
            router_only: false,
            allow_nets: Vec::new(),
        });
        board.keepouts.push(KeepoutZone {
            name: "ko_router".into(),
            layers: vec!["B.Cu".into()],
            polygon: poly.clone(),
            forbid_footprints: false,
            forbid_tracks: true,
            forbid_vias: true,
            forbid_copperpour: false,
            router_only: true,
            allow_nets: Vec::new(),
        });
        board.keepouts.push(KeepoutZone {
            name: "ko_scoped".into(),
            layers: vec!["B.Cu".into()],
            polygon: poly,
            forbid_footprints: false,
            forbid_tracks: true,
            forbid_vias: true,
            forbid_copperpour: false,
            router_only: false,
            allow_nets: vec!["MCU.XIN".into(), "GND".into()],
        });

        let pcb = export_kicad_pcb(&board).expect("export");
        assert!(pcb.contains("ko_real"), "global keepout must be exported");
        assert!(
            !pcb.contains("ko_router"),
            "router_only keepout must be omitted"
        );
        assert!(
            !pcb.contains("ko_scoped"),
            "allow_nets keepout must be omitted"
        );
    }
}
