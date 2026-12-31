use base64::engine::general_purpose::STANDARD as BASE64_STANDARD;
use base64::Engine as _;
use kinection_finish::silk::estimate_refdes_box_size;
use kinection_finish::{
    apply_copper_pour, auto_place_silkscreen, cleanup_copper, render_board, set_silkscreen,
    FinishError, HighlightBox, PourConfig, RenderOptions,
};
use kinection_model::geom::{
    oriented_rect_polygon, point_in_polygon, point_to_segment_distance, polygon_contained_in,
    polygons_overlap, Contour, Point2D, Rect2D,
};
use kinection_model::{
    codes, BoardState, ComponentInstance, ComponentPadBinding, ComponentSide, DesignRules,
    FootprintDef, KeepoutZone, LayerStackup, NetDef, NetRole, PadDef, PadKind, PadRef, PadShape,
    Placement, PlacementConstraint, Provenance, TrackSegment, Via,
};
use std::collections::BTreeMap;
use std::io::Cursor;

fn add_test_r0402_footprint(board: &mut BoardState) {
    board.footprints.insert(
        "Passives:R_0402".into(),
        FootprintDef {
            footprint_id: "Passives:R_0402".into(),
            pads: vec![
                PadDef {
                    number: "1".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::RoundRect,
                    local_x: -0.5,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.55,
                    size_h: 0.60,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
                PadDef {
                    number: "2".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::RoundRect,
                    local_x: 0.5,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.55,
                    size_h: 0.60,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
            ],
            courtyards: vec![vec![(-1.0, -0.55), (1.0, -0.55), (1.0, 0.55), (-1.0, 0.55)]],
            silk_lines: Vec::new(),
            fab_lines: Vec::new(),
            raw_kicad_mod: None,
            ..Default::default()
        },
    );
}

fn add_test_tht_header_footprint(board: &mut BoardState) {
    board.footprints.insert(
        "Conn:PinHeader_1x02".into(),
        FootprintDef {
            footprint_id: "Conn:PinHeader_1x02".into(),
            pads: vec![
                PadDef {
                    number: "1".into(),
                    kind: PadKind::ThruHole,
                    shape: PadShape::Rect,
                    local_x: 0.0,
                    local_y: -1.27,
                    local_angle_deg: 0.0,
                    size_w: 1.7,
                    size_h: 1.7,
                    drill_mm: Some(1.0),
                    layers: vec!["*.Cu".into()],
                },
                PadDef {
                    number: "2".into(),
                    kind: PadKind::ThruHole,
                    shape: PadShape::Circle,
                    local_x: 0.0,
                    local_y: 1.27,
                    local_angle_deg: 0.0,
                    size_w: 1.7,
                    size_h: 1.7,
                    drill_mm: Some(1.0),
                    layers: vec!["*.Cu".into()],
                },
            ],
            courtyards: vec![vec![
                (-1.25, -2.54),
                (1.25, -2.54),
                (1.25, 2.54),
                (-1.25, 2.54),
            ]],
            silk_lines: Vec::new(),
            fab_lines: Vec::new(),
            raw_kicad_mod: None,
            ..Default::default()
        },
    );
}

fn make_net(name: &str, pads: Vec<(&str, &str)>) -> NetDef {
    NetDef {
        name: name.into(),
        width_mm: None,
        clearance_mm: None,
        current: None,
        netclass: None,
        diffpair: None,
        role: NetRole::Signal,
        zone_connect: None,
        pads: pads
            .into_iter()
            .map(|(comp, pin)| PadRef {
                component_path: comp.into(),
                component_ref: comp.into(),
                pad_number: pin.into(),
                port_name: pin.into(),
                etype: "passive".into(),
            })
            .collect(),
    }
}

#[allow(clippy::too_many_arguments)]
fn place_r0402(
    board: &mut BoardState,
    refdes: &str,
    u: f64,
    v: f64,
    rot_deg: f64,
    side: ComponentSide,
    pad1_net: Option<&str>,
    pad2_net: Option<&str>,
) {
    board.components.push(ComponentInstance {
        uuid: format!("uuid-{refdes}"),
        path: refdes.into(),
        module_name: "R".into(),
        refdes: refdes.into(),
        value: "10k".into(),
        footprint_id: "Passives:R_0402".into(),
        mpn: None,
        dnp: false,
        properties: BTreeMap::new(),
        pads: vec![
            ComponentPadBinding {
                pad_number: "1".into(),
                port_name: "1".into(),
                etype: "passive".into(),
                net: pad1_net.map(str::to_string),
                zone_connect: None,
            },
            ComponentPadBinding {
                pad_number: "2".into(),
                port_name: "2".into(),
                etype: "passive".into(),
                net: pad2_net.map(str::to_string),
                zone_connect: None,
            },
        ],
        placement: Some(Placement::new(u, v, rot_deg, side)),
        constraint: PlacementConstraint::Free,
        block_id: None,
        silk: None,
    });
}

#[test]
fn test_pour_detects_isolated_island_and_bridges_via_stitching() {
    let mut board = BoardState::new(
        "pour_test",
        LayerStackup::two_layer(1.6),
        DesignRules::default(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 24.0, 18.0);
    add_test_r0402_footprint(&mut board);

    // Place C1 on left half (u=4, v=9) and C2 on smaller right half (u=20, v=9), both with pad 1 on GND.
    place_r0402(
        &mut board,
        "C1",
        4.0,
        9.0,
        0.0,
        ComponentSide::Front,
        Some("GND"),
        Some("SIG"),
    );
    place_r0402(
        &mut board,
        "C2",
        20.0,
        9.0,
        0.0,
        ComponentSide::Front,
        Some("GND"),
        Some("SIG"),
    );
    board
        .nets
        .push(make_net("GND", vec![("C1", "1"), ("C2", "1")]));
    board
        .nets
        .push(make_net("SIG", vec![("C1", "2"), ("C2", "2")]));

    // Dense F.Cu track slicing completely from South edge (v=0) to North edge (v=18) at u=15.0.
    board.tracks.push(TrackSegment {
        id: "slice_fcu".into(),
        net: "SIG".into(),
        layer: "F.Cu".into(),
        width_mm: 0.35,
        start: Point2D::new(15.0, 0.0),
        end: Point2D::new(15.0, 18.0),
        provenance: Provenance::Manual,
        locked: true,
    });

    // Add a forbid_vias keepout box on the left to verify stitch vias never intrude into it.
    let via_ko_poly = Rect2D::new(7.0, 6.0, 11.0, 12.0).to_polygon();
    board.keepouts.push(KeepoutZone {
        name: "no_vias_box".into(),
        layers: vec!["*.Cu".into()],
        polygon: via_ko_poly.clone(),
        forbid_footprints: false,
        forbid_tracks: false,
        forbid_vias: true,
        forbid_copperpour: false,
        router_only: false,
        allow_nets: Vec::new(),
    });

    // 1) Single-layer F.Cu GND pour: right side is completely severed from left main plane.
    let single_cfg = PourConfig {
        net: "GND".into(),
        layers: vec!["F.Cu".into()],
        polygon: None,
        outline_inset_mm: 0.40,
        stitch_pitch_mm: Some(4.0),
        ..PourConfig::default()
    };
    let single_rep =
        apply_copper_pour(&mut board, &single_cfg).expect("single-layer pour succeeds");

    assert_eq!(board.find_net("GND").unwrap().role, NetRole::Pour);
    assert_eq!(single_rep.zones_updated, 1);
    assert_eq!(single_rep.stitch_vias_added, 0);
    assert!(
        single_rep.isolated_island_count >= 1,
        "Expected >= 1 isolated island, got {:?}",
        single_rep
    );
    assert!(
        single_rep
            .unreached_pads
            .iter()
            .any(|(comp, pin, _)| comp == "C2" && pin == "1"),
        "C2.1 on severed right half should be reported in unreached_pads: {:?}",
        single_rep.unreached_pads
    );
    assert!(
        single_rep
            .diagnostics
            .iter()
            .all(|d| d.code == codes::POUR_ISLAND_ISOLATED),
        "Diagnostics should use POUR_ISLAND_ISOLATED: {:?}",
        single_rep.diagnostics
    );
    assert!(single_rep.diagnostics.len() >= 2);

    // Verify zone polygon is inset inside outer outline by at least 0.40 mm.
    let outer_poly = board.outline.outer.discretize(0.05);
    assert!(polygon_contained_in(
        &board.zones[0].polygon,
        &outer_poly,
        0.40
    ));

    // 2) Dual-layer F.Cu + B.Cu GND pour with stitch_pitch_mm = Some(4.0):
    //    B.Cu is unbroken underneath u=15.0, so stitching vias bridge both halves!
    let stitched_cfg = PourConfig {
        net: "GND".into(),
        layers: vec!["F.Cu".into(), "B.Cu".into()],
        polygon: None,
        outline_inset_mm: 0.40,
        stitch_pitch_mm: Some(4.0),
        ..PourConfig::default()
    };
    let stitched_rep =
        apply_copper_pour(&mut board, &stitched_cfg).expect("stitched dual-layer pour succeeds");

    assert_eq!(stitched_rep.zones_updated, 2);
    assert!(
        stitched_rep.stitch_vias_added > 0,
        "Expected stitch vias to be added"
    );
    assert_eq!(
        stitched_rep.isolated_island_count, 0,
        "Expected 0 isolated islands after B.Cu + stitching, got {:?}",
        stitched_rep
    );
    assert!(
        stitched_rep.unreached_pads.is_empty(),
        "Expected all GND pads to reach main plane after stitching, got {:?}",
        stitched_rep.unreached_pads
    );
    assert!(
        stitched_rep.diagnostics.is_empty(),
        "Expected zero diagnostics after stitching, got {:?}",
        stitched_rep.diagnostics
    );

    // Verify every stitch via obeys: no via-in-pad (>= via_r + 0.20), no forbid_vias intrusion,
    // clear of SIG track, and spaced >= 4.0 mm apart from every other GND via.
    let stitch_vias: Vec<&Via> = board
        .vias
        .iter()
        .filter(|v| v.provenance == Provenance::Stitch)
        .collect();
    assert_eq!(stitch_vias.len(), stitched_rep.stitch_vias_added);
    let all_pads = board.world_pads();
    for (i, sv) in stitch_vias.iter().enumerate() {
        let via_r = sv.diameter_mm * 0.5;
        assert!(!point_in_polygon(sv.at, &via_ko_poly));
        let d_track =
            point_to_segment_distance(sv.at, Point2D::new(15.0, 0.0), Point2D::new(15.0, 18.0));
        assert!(d_track >= via_r + 0.15 + 0.35 * 0.5 - 1e-3);
        for pad in &all_pads {
            let pad_half = pad.size_w.max(pad.size_h) * 0.5;
            assert!(
                sv.at.dist(pad.center) >= via_r + 0.20 + pad.size_w.min(pad.size_h) * 0.5 - 1e-3,
                "Stitch via {:?} placed too close to pad {:?} (pad_half={pad_half})",
                sv.at,
                pad
            );
        }
        for other in &stitch_vias[(i + 1)..] {
            assert!(
                sv.at.dist(other.at) >= 4.0 - 1e-3,
                "Stitch vias {:?} and {:?} closer than pitch 4.0 mm",
                sv.at,
                other.at
            );
        }
    }

    // Re-running pour replaces unlocked stitch vias cleanly rather than duplicating them.
    let count_first = board.vias.len();
    let rerun = apply_copper_pour(&mut board, &stitched_cfg).unwrap();
    assert_eq!(rerun.stitch_vias_added, stitched_rep.stitch_vias_added);
    assert_eq!(board.vias.len(), count_first);
}

#[test]
fn test_pour_concave_and_rounded_outline_inset_and_error_codes() {
    let mut board = BoardState::new(
        "concave",
        LayerStackup::two_layer(1.6),
        DesignRules::default(),
    );
    // Concave notched cartridge-like L/T contour
    let notched = vec![
        Point2D::new(0.0, 4.0),
        Point2D::new(5.0, 4.0),
        Point2D::new(5.0, 0.0),
        Point2D::new(25.0, 0.0),
        Point2D::new(25.0, 4.0),
        Point2D::new(30.0, 4.0),
        Point2D::new(30.0, 22.0),
        Point2D::new(0.0, 22.0),
    ];
    board.outline.outer = Contour::from_polygon(&notched);
    board.nets.push(make_net("GND", Vec::new()));

    // Missing net returns NET_NOT_FOUND
    let err = apply_copper_pour(
        &mut board,
        &PourConfig {
            net: "MISSING_VCC".into(),
            ..PourConfig::default()
        },
    )
    .unwrap_err();
    assert_eq!(err.code(), Some(codes::NET_NOT_FOUND));
    assert_eq!(err.to_diagnostic().unwrap().code, codes::NET_NOT_FOUND);

    // Invalid layer returns InvalidLayer
    assert!(matches!(
        apply_copper_pour(
            &mut board,
            &PourConfig {
                layers: vec!["In99.Cu".into()],
                ..PourConfig::default()
            }
        ),
        Err(FinishError::InvalidLayer { .. })
    ));

    // Concave outline insets cleanly with all vertices >= 0.50 mm inside outer contour
    let cfg = PourConfig {
        outline_inset_mm: 0.50,
        stitch_pitch_mm: None,
        ..PourConfig::default()
    };
    apply_copper_pour(&mut board, &cfg).expect("concave inset succeeds");
    assert!(polygon_contained_in(
        &board.zones[0].polygon,
        &notched,
        0.50
    ));

    // Rounded rectangle outline with corner radius smaller than inset also insets cleanly
    board.outline.outer = Contour::rounded_rect(0.0, 0.0, 20.0, 15.0, 0.20);
    let outer_rr = board.outline.outer.discretize(0.05);
    apply_copper_pour(&mut board, &cfg).expect("small-fillet rounded_rect inset succeeds");
    assert!(polygon_contained_in(
        &board.zones[0].polygon,
        &outer_rr,
        0.50
    ));
}

#[test]
fn test_cleanup_copper_prunes_dangling_stubs_and_orphan_vias_preserving_locked() {
    let mut board = BoardState::new(
        "cleanup",
        LayerStackup::two_layer(1.6),
        DesignRules::default(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 30.0, 20.0);
    add_test_r0402_footprint(&mut board);
    place_r0402(
        &mut board,
        "R1",
        6.0,
        10.0,
        0.0,
        ComponentSide::Front,
        Some("SIG"),
        None,
    );
    place_r0402(
        &mut board,
        "R2",
        16.0,
        10.0,
        0.0,
        ComponentSide::Front,
        Some("SIG"),
        None,
    );
    board
        .nets
        .push(make_net("SIG", vec![("R1", "1"), ("R2", "1")]));

    // Valid routed segment connecting R1.1 (5.5, 10.0) to R2.1 (15.5, 10.0).
    board.tracks.push(TrackSegment {
        id: "main_route".into(),
        net: "SIG".into(),
        layer: "F.Cu".into(),
        width_mm: 0.2,
        start: Point2D::new(5.5, 10.0),
        end: Point2D::new(15.5, 10.0),
        provenance: Provenance::Auto {
            group: "all".into(),
            phase: 1,
        },
        locked: false,
    });

    // Zero-length unlocked segment.
    board.tracks.push(TrackSegment {
        id: "zero_seg".into(),
        net: "SIG".into(),
        layer: "F.Cu".into(),
        width_mm: 0.2,
        start: Point2D::new(5.5, 10.0),
        end: Point2D::new(5.5, 10.00001),
        provenance: Provenance::Auto {
            group: "all".into(),
            phase: 1,
        },
        locked: false,
    });

    // Two-segment unlocked dangling chain branching off the midpoint (10.5, 10.0) -> (10.5, 13.0) -> (13.0, 13.0).
    board.tracks.push(TrackSegment {
        id: "stub_a".into(),
        net: "SIG".into(),
        layer: "F.Cu".into(),
        width_mm: 0.2,
        start: Point2D::new(10.5, 10.0),
        end: Point2D::new(10.5, 13.0),
        provenance: Provenance::Auto {
            group: "all".into(),
            phase: 1,
        },
        locked: false,
    });
    board.tracks.push(TrackSegment {
        id: "stub_b".into(),
        net: "SIG".into(),
        layer: "F.Cu".into(),
        width_mm: 0.2,
        start: Point2D::new(10.5, 13.0),
        end: Point2D::new(13.0, 13.0),
        provenance: Provenance::Auto {
            group: "all".into(),
            phase: 1,
        },
        locked: false,
    });

    // Locked manual dangling stub from R1.1 downward — MUST be preserved!
    board.tracks.push(TrackSegment {
        id: "locked_manual_stub".into(),
        net: "SIG".into(),
        layer: "F.Cu".into(),
        width_mm: 0.25,
        start: Point2D::new(5.5, 10.0),
        end: Point2D::new(5.5, 6.0),
        provenance: Provenance::Manual,
        locked: true,
    });

    // Unlocked orphan via floating at (24.0, 15.0) — MUST be pruned!
    board.vias.push(Via {
        id: "orphan_via".into(),
        net: "SIG".into(),
        at: Point2D::new(24.0, 15.0),
        diameter_mm: 0.6,
        drill_mm: 0.3,
        layers: ("F.Cu".into(), "B.Cu".into()),
        provenance: Provenance::Auto {
            group: "all".into(),
            phase: 1,
        },
        locked: false,
    });

    // Locked orphan via at (26.0, 15.0) — MUST be preserved!
    board.vias.push(Via {
        id: "locked_via".into(),
        net: "SIG".into(),
        at: Point2D::new(26.0, 15.0),
        diameter_mm: 0.6,
        drill_mm: 0.3,
        layers: ("F.Cu".into(), "B.Cu".into()),
        provenance: Provenance::Manual,
        locked: true,
    });

    let rep = cleanup_copper(&mut board);
    assert_eq!(rep.zero_length_removed, 1);
    assert_eq!(rep.dangling_segments_removed, 2);
    assert_eq!(rep.orphan_vias_removed, 1);

    let remaining_track_ids: Vec<&str> = board.tracks.iter().map(|t| t.id.as_str()).collect();
    assert_eq!(
        remaining_track_ids,
        vec!["main_route", "locked_manual_stub"]
    );

    let remaining_via_ids: Vec<&str> = board.vias.iter().map(|v| v.id.as_str()).collect();
    assert_eq!(remaining_via_ids, vec!["locked_via"]);
    assert!(board.net_connectivity("SIG").is_fully_routed());
}

#[test]
fn test_auto_place_silkscreen_avoids_pads_vias_edges_and_label_overlaps() {
    let mut board = BoardState::new(
        "silk_test",
        LayerStackup::two_layer(1.6),
        DesignRules::default(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 20.0, 15.0);
    add_test_r0402_footprint(&mut board);

    // Place a tight cluster of components near top edge and near each other + a blocking via.
    place_r0402(
        &mut board,
        "R1",
        3.0,
        13.8, // North side is blocked by board top edge (v=15.0)!
        0.0,
        ComponentSide::Front,
        Some("N1"),
        Some("N2"),
    );
    place_r0402(
        &mut board,
        "R2",
        3.0,
        11.2,
        90.0,
        ComponentSide::Front,
        Some("N1"),
        Some("N2"),
    );
    place_r0402(
        &mut board,
        "R3",
        6.0,
        11.2,
        0.0,
        ComponentSide::Front,
        Some("N1"),
        Some("N2"),
    );
    // Block South of R1 with a via at (3.0, 12.6) so R1 must pick West or East.
    board.vias.push(Via {
        id: "v_block".into(),
        net: "N1".into(),
        at: Point2D::new(3.0, 12.6),
        diameter_mm: 0.6,
        drill_mm: 0.3,
        layers: ("F.Cu".into(), "B.Cu".into()),
        provenance: Provenance::Manual,
        locked: true,
    });

    let rep = auto_place_silkscreen(&mut board, false);
    assert_eq!(rep.placed_count, 3);
    assert_eq!(rep.collision_free_count, 3);
    assert_eq!(rep.unresolved_count, 0);

    let outer_poly = board.outline.outer.discretize(0.05);
    let world_pads = board.world_pads();
    let mut label_polys: Vec<Vec<Point2D>> = Vec::new();

    for comp in &board.components {
        let pl = comp.placement.unwrap();
        let silk = comp.silk.expect("silk must be assigned");
        assert!(!silk.hidden);
        let (w, h) = estimate_refdes_box_size(&comp.refdes);
        let center = Point2D::new(pl.u + silk.du, pl.v + silk.dv);
        let poly = oriented_rect_polygon(center, w, h, silk.rot_deg);

        // Must stay inside board outline.
        assert!(
            polygon_contained_in(&poly, &outer_poly, 0.10),
            "RefDes {} box {:?} protrudes outside board outline",
            comp.refdes,
            poly
        );
        // Must not overlap any pad.
        for pad in &world_pads {
            assert!(
                !polygons_overlap(&poly, &pad.polygon(), 1e-4),
                "RefDes {} overlaps pad {}.{}",
                comp.refdes,
                pad.component_ref,
                pad.pad_number
            );
        }
        // Must not overlap blocking via.
        assert!(
            !point_in_polygon(Point2D::new(3.0, 12.6), &poly),
            "RefDes {} overlaps via",
            comp.refdes
        );
        // Must not overlap previously checked RefDes boxes.
        for prev in &label_polys {
            assert!(
                !polygons_overlap(&poly, prev, 1e-4),
                "RefDes {} overlaps another RefDes box",
                comp.refdes
            );
        }
        label_polys.push(poly);
    }

    // Manual override and INSTANCE_NOT_FOUND check.
    set_silkscreen(&mut board, "R1", 1.25, -1.0, 90.0, false).expect("set_silkscreen R1");
    let r1_silk = board.find_component("R1").unwrap().silk.unwrap();
    assert_eq!(r1_silk.du, 1.25);
    assert_eq!(r1_silk.rot_deg, 90.0);

    // Calling auto_place_silkscreen with overwrite_existing=false keeps manual R1 silk untouched.
    let rep_no_overwrite = auto_place_silkscreen(&mut board, false);
    assert_eq!(rep_no_overwrite.placed_count, 0);
    assert_eq!(board.find_component("R1").unwrap().silk.unwrap().du, 1.25);

    let missing_err = set_silkscreen(&mut board, "NO_SUCH_REF", 0.0, 1.0, 0.0, false).unwrap_err();
    assert_eq!(missing_err.code(), Some(codes::INSTANCE_NOT_FOUND));
}

#[test]
fn test_render_board_full_and_zoom_svg_and_png_decoding() {
    let mut board = BoardState::new(
        "render_demo",
        LayerStackup::four_layer(1.6),
        DesignRules::jlcpcb_4layer(),
    );
    board.outline.outer = Contour::rounded_rect(0.0, 0.0, 32.0, 22.0, 1.5);
    board
        .outline
        .cutouts
        .push(Contour::rect(14.0, 16.0, 18.0, 19.0));

    board.keepouts.push(KeepoutZone {
        name: "antenna_ko".into(),
        layers: vec!["*.Cu".into()],
        polygon: Rect2D::new(26.0, 15.0, 31.0, 21.0).to_polygon(),
        forbid_footprints: true,
        forbid_tracks: true,
        forbid_vias: true,
        forbid_copperpour: true,
        router_only: false,
        allow_nets: Vec::new(),
    });

    add_test_r0402_footprint(&mut board);
    add_test_tht_header_footprint(&mut board);

    place_r0402(
        &mut board,
        "R1",
        8.0,
        12.0,
        45.0,
        ComponentSide::Front,
        Some("SIG_A"),
        Some("UNROUTED_B"),
    );
    place_r0402(
        &mut board,
        "R2",
        20.0,
        8.0,
        30.0,
        ComponentSide::Back,
        Some("SIG_A"),
        Some("UNROUTED_B"),
    );
    board.components.push(ComponentInstance {
        uuid: "uuid-J1".into(),
        path: "J1".into(),
        module_name: "Header".into(),
        refdes: "J1".into(),
        value: "CONN_02".into(),
        footprint_id: "Conn:PinHeader_1x02".into(),
        mpn: None,
        dnp: false,
        properties: BTreeMap::new(),
        pads: vec![
            ComponentPadBinding {
                pad_number: "1".into(),
                port_name: "1".into(),
                etype: "passive".into(),
                net: Some("GND".into()),
                zone_connect: None,
            },
            ComponentPadBinding {
                pad_number: "2".into(),
                port_name: "2".into(),
                etype: "passive".into(),
                net: Some("UNROUTED_B".into()),
                zone_connect: None,
            },
        ],
        placement: Some(Placement::new(4.0, 7.0, 0.0, ComponentSide::Front)),
        constraint: PlacementConstraint::Locked,
        block_id: None,
        silk: None,
    });

    board.nets.push(make_net("GND", vec![("J1", "1")]));
    board
        .nets
        .push(make_net("SIG_A", vec![("R1", "1"), ("R2", "1")]));
    board.nets.push(make_net(
        "UNROUTED_B",
        vec![("R1", "2"), ("R2", "2"), ("J1", "2")],
    ));

    // Routed tracks on F.Cu and B.Cu linked by a signal via.
    board.tracks.push(TrackSegment {
        id: "t1".into(),
        net: "SIG_A".into(),
        layer: "F.Cu".into(),
        width_mm: 0.25,
        start: Point2D::new(7.65, 11.65),
        end: Point2D::new(13.0, 10.0),
        provenance: Provenance::Manual,
        locked: true,
    });
    board.vias.push(Via {
        id: "v1".into(),
        net: "SIG_A".into(),
        at: Point2D::new(13.0, 10.0),
        diameter_mm: 0.6,
        drill_mm: 0.3,
        layers: ("F.Cu".into(), "B.Cu".into()),
        provenance: Provenance::Manual,
        locked: true,
    });
    board.tracks.push(TrackSegment {
        id: "t2".into(),
        net: "SIG_A".into(),
        layer: "B.Cu".into(),
        width_mm: 0.25,
        start: Point2D::new(13.0, 10.0),
        end: Point2D::new(19.57, 7.75),
        provenance: Provenance::Manual,
        locked: true,
    });

    apply_copper_pour(
        &mut board,
        &PourConfig {
            net: "GND".into(),
            layers: vec!["F.Cu".into(), "B.Cu".into()],
            stitch_pitch_mm: Some(6.0),
            ..PourConfig::default()
        },
    )
    .unwrap();
    auto_place_silkscreen(&mut board, true);

    // 1) Full-board render with HighlightBox
    let full_opts = RenderOptions {
        width_px: 800,
        height_px: 600,
        highlights: vec![HighlightBox {
            rect: Rect2D::new(11.0, 8.0, 16.0, 12.0),
            label: "BOTTLENECK_CH1".into(),
            color_hex: "#e11d48".into(),
        }],
        ..RenderOptions::default()
    };
    let rendered = render_board(&board, &full_opts).expect("full render succeeds");
    assert_eq!(rendered.width_px, 800);
    assert_eq!(rendered.height_px, 600);
    assert!(rendered.view_rect.width() >= 32.0 + 7.5);
    assert!(rendered.view_rect.height() >= 22.0 + 7.5);

    // Check SVG structure & content
    assert!(rendered.svg.starts_with("<svg "));
    assert!(rendered.svg.trim_end().ends_with("</svg>"));
    assert!(rendered.svg.contains(r#"id="grid""#));
    assert!(rendered.svg.contains(r#"id="tracks""#));
    assert!(rendered.svg.contains(r#"id="components""#));
    assert!(rendered.svg.contains(r#"id="vias""#));
    assert!(rendered.svg.contains(r#"id="edge-cuts""#));
    assert!(rendered.svg.contains(r#"id="ratsnest""#));
    assert!(rendered.svg.contains(r#"id="labels""#));
    assert!(rendered.svg.contains(r#"id="highlights""#));
    assert!(rendered.svg.contains("BOTTLENECK_CH1"));
    assert!(rendered.svg.contains("R1"));
    assert!(rendered.svg.contains("J1"));

    // Verify base64 round-trip and decode PNG via `png::Decoder`.
    let b64_decoded = BASE64_STANDARD.decode(rendered.png_base64()).unwrap();
    assert_eq!(b64_decoded, rendered.png_bytes);

    let decoder = png::Decoder::new(Cursor::new(&rendered.png_bytes));
    let mut reader = decoder.read_info().expect("valid PNG header");
    let mut buf = vec![0u8; reader.output_buffer_size()];
    let info = reader.next_frame(&mut buf).expect("valid PNG frame");
    assert_eq!(info.width, 800);
    assert_eq!(info.height, 600);
    assert_eq!(info.color_type, png::ColorType::Rgba);
    assert_eq!(info.bit_depth, png::BitDepth::Eight);

    let pixels = &buf[..info.buffer_size()];
    let bg = [250u8, 251, 252, 255];
    let mut non_bg_pixels = 0usize;
    let mut red_dominant = 0usize;
    let mut blue_dominant = 0usize;
    for px in pixels.chunks_exact(4) {
        if px != bg {
            non_bg_pixels += 1;
            if px[0] > 180 && px[0] > px[2].saturating_add(60) {
                red_dominant += 1;
            }
            if px[2] > 160 && px[2] > px[0].saturating_add(60) {
                blue_dominant += 1;
            }
        }
    }
    assert!(
        non_bg_pixels > 15_000,
        "Expected rich non-background content, got {non_bg_pixels}"
    );
    assert!(red_dominant > 100, "Expected F.Cu/highlight red pixels");
    assert!(blue_dominant > 100, "Expected B.Cu blue pixels");

    // 2) Zoomed render mode (`--zoom` around R1 and via v1)
    let zoom_rect = Rect2D::new(6.0, 9.0, 15.0, 14.0);
    let zoom_opts = RenderOptions {
        width_px: 480,
        height_px: 320,
        zoom: Some(zoom_rect),
        ..RenderOptions::default()
    };
    let zoomed = render_board(&board, &zoom_opts).expect("zoomed render succeeds");
    assert_eq!(zoomed.width_px, 480);
    assert_eq!(zoomed.height_px, 320);
    assert!(zoomed.view_rect.width() < rendered.view_rect.width() * 0.45);
    assert!(zoomed.view_rect.contains_rect(zoom_rect));

    let z_decoder = png::Decoder::new(Cursor::new(&zoomed.png_bytes));
    let mut z_reader = z_decoder.read_info().expect("valid zoomed PNG");
    let mut z_buf = vec![0u8; z_reader.output_buffer_size()];
    let z_info = z_reader.next_frame(&mut z_buf).unwrap();
    assert_eq!(z_info.width, 480);
    assert_eq!(z_info.height, 320);
    let z_non_bg = z_buf[..z_info.buffer_size()]
        .chunks_exact(4)
        .filter(|px| *px != bg)
        .count();
    assert!(z_non_bg > 3_000);
}

#[test]
fn test_pour_fanout_via_connects_pinched_smd_pad_and_cutout_splits_island() {
    let mut board = BoardState::new(
        "fanout_pour",
        LayerStackup::two_layer(1.6),
        DesignRules::default(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 20.0, 20.0);
    // Cutout + forbid_copperpour keepout splitting F.Cu vertically if combined, or here test SMD pad fenced in on F.Cu.
    add_test_r0402_footprint(&mut board);

    // Place U_REG with pad 1 = GND at (9.5, 10.0) and fence it completely on F.Cu with a closed SIG ring!
    place_r0402(
        &mut board,
        "C_DEC",
        10.0,
        10.0,
        0.0,
        ComponentSide::Front,
        Some("GND"),
        Some("VCC"),
    );
    board.nets.push(make_net("GND", vec![("C_DEC", "1")]));
    board.nets.push(make_net("VCC", vec![("C_DEC", "2")]));

    // Closed rectangular track ring on F.Cu around C_DEC ([7.5..12.5] x [8.0..12.0]) isolating it from outer F.Cu pour.
    for (id, a, b) in [
        ("f1", Point2D::new(7.5, 8.0), Point2D::new(12.5, 8.0)),
        ("f2", Point2D::new(12.5, 8.0), Point2D::new(12.5, 12.0)),
        ("f3", Point2D::new(12.5, 12.0), Point2D::new(7.5, 12.0)),
        ("f4", Point2D::new(7.5, 12.0), Point2D::new(7.5, 8.0)),
    ] {
        board.tracks.push(TrackSegment {
            id: id.into(),
            net: "VCC".into(),
            layer: "F.Cu".into(),
            width_mm: 0.3,
            start: a,
            end: b,
            provenance: Provenance::Manual,
            locked: true,
        });
    }

    // Ground the outer F.Cu and B.Cu planes together at (2.0, 2.0) so they form the unified main plane
    // while stitch_pitch_mm is None, leaving only the fenced [7.5..12.5]x[8.0..12.0] F.Cu pocket isolated.
    board.vias.push(Via {
        id: "outer_gnd_tie".into(),
        net: "GND".into(),
        at: Point2D::new(2.0, 2.0),
        diameter_mm: 0.6,
        drill_mm: 0.3,
        layers: ("F.Cu".into(), "B.Cu".into()),
        provenance: Provenance::Manual,
        locked: true,
    });

    // Without fanout and without stitch vias (`stitch_pitch_mm: None`), C_DEC.1 on F.Cu cannot reach main pour!
    let no_stitch_cfg = PourConfig {
        net: "GND".into(),
        layers: vec!["F.Cu".into(), "B.Cu".into()],
        stitch_pitch_mm: None,
        ..PourConfig::default()
    };
    let rep_isolated = apply_copper_pour(&mut board, &no_stitch_cfg).unwrap();
    assert_eq!(rep_isolated.isolated_island_count, 1);
    assert_eq!(rep_isolated.unreached_pads.len(), 1);
    assert_eq!(rep_isolated.unreached_pads[0].0, "C_DEC");
    assert_eq!(rep_isolated.unreached_pads[0].1, "1");

    // Add a Fanout escape stub + Fanout via from C_DEC.1 (9.5, 10.0) -> (8.6, 10.0) -> B.Cu!
    board.tracks.push(TrackSegment {
        id: "fanout_seg".into(),
        net: "GND".into(),
        layer: "F.Cu".into(),
        width_mm: 0.3,
        start: Point2D::new(9.5, 10.0),
        end: Point2D::new(8.6, 10.0),
        provenance: Provenance::Fanout,
        locked: false,
    });
    board.vias.push(Via {
        id: "fanout_via".into(),
        net: "GND".into(),
        at: Point2D::new(8.6, 10.0),
        diameter_mm: 0.6,
        drill_mm: 0.3,
        layers: ("F.Cu".into(), "B.Cu".into()),
        provenance: Provenance::Fanout,
        locked: false,
    });

    // Even with `stitch_pitch_mm: None`, the 3D connectivity analyzer links C_DEC.1 + fenced inner F.Cu island
    // through the fanout stub & via down into the main B.Cu pour! And `cleanup_copper` preserves the fanout!
    let cleanup_rep = cleanup_copper(&mut board);
    assert_eq!(cleanup_rep.dangling_segments_removed, 0);
    assert_eq!(cleanup_rep.orphan_vias_removed, 0);

    let rep_connected = apply_copper_pour(&mut board, &no_stitch_cfg).unwrap();
    assert!(
        rep_connected.unreached_pads.is_empty(),
        "Fanout via should connect C_DEC.1 to B.Cu pour: {:?}",
        rep_connected
    );
    assert_eq!(rep_connected.isolated_island_count, 0);
}

#[test]
fn test_render_board_plus_v_up_orientation_and_layer_net_filters() {
    let mut board = BoardState::new(
        "orient_test",
        LayerStackup::two_layer(1.6),
        DesignRules::default(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 20.0, 20.0);
    add_test_r0402_footprint(&mut board);

    // Front component near North (v = 17.5 -> TOP of PNG, y < height / 2)
    place_r0402(
        &mut board,
        "R_NORTH",
        10.0,
        17.5,
        0.0,
        ComponentSide::Front,
        Some("NET_F"),
        Some("NET_F"),
    );
    // Back component near South (v = 2.5 -> BOTTOM of PNG, y > height / 2)
    place_r0402(
        &mut board,
        "R_SOUTH",
        10.0,
        2.5,
        0.0,
        ComponentSide::Back,
        Some("NET_B"),
        Some("NET_B"),
    );
    board
        .nets
        .push(make_net("NET_F", vec![("R_NORTH", "1"), ("R_NORTH", "2")]));
    board
        .nets
        .push(make_net("NET_B", vec![("R_SOUTH", "1"), ("R_SOUTH", "2")]));

    let opts = RenderOptions {
        width_px: 400,
        height_px: 400,
        show_grid: false,
        show_courtyards: false,
        show_labels: false,
        show_ratsnest: false,
        ..RenderOptions::default()
    };
    let rendered = render_board(&board, &opts).unwrap();
    let decoder = png::Decoder::new(Cursor::new(&rendered.png_bytes));
    let mut reader = decoder.read_info().unwrap();
    let mut buf = vec![0u8; reader.output_buffer_size()];
    let info = reader.next_frame(&mut buf).unwrap();
    let pixels = &buf[..info.buffer_size()];

    let mut red_top = 0usize;
    let mut red_bottom = 0usize;
    let mut blue_top = 0usize;
    let mut blue_bottom = 0usize;
    for y in 0..(info.height as usize) {
        for x in 0..(info.width as usize) {
            let idx = (y * (info.width as usize) + x) * 4;
            let (r, g, b) = (pixels[idx], pixels[idx + 1], pixels[idx + 2]);
            if r > 180 && g < 110 && b < 110 {
                if y < (info.height as usize) / 2 {
                    red_top += 1;
                } else {
                    red_bottom += 1;
                }
            }
            if b > 170 && r < 110 {
                if y < (info.height as usize) / 2 {
                    blue_top += 1;
                } else {
                    blue_bottom += 1;
                }
            }
        }
    }
    assert!(
        red_top > 20 && red_bottom == 0,
        "+v North F.Cu pad must appear in top half of PNG"
    );
    assert!(
        blue_bottom > 20 && blue_top == 0,
        "Low-v South B.Cu pad must appear in bottom half of PNG"
    );

    // Filter to B.Cu only: zero F.Cu red pixels should appear.
    let b_only = render_board(
        &board,
        &RenderOptions {
            layers: vec!["B.Cu".into()],
            ..opts
        },
    )
    .unwrap();
    let mut b_reader = png::Decoder::new(Cursor::new(&b_only.png_bytes))
        .read_info()
        .unwrap();
    let mut b_buf = vec![0u8; b_reader.output_buffer_size()];
    let b_info = b_reader.next_frame(&mut b_buf).unwrap();
    let any_red = b_buf[..b_info.buffer_size()]
        .chunks_exact(4)
        .any(|px| px[0] > 180 && px[1] < 110 && px[2] < 110);
    assert!(
        !any_red,
        "Filtering layers=['B.Cu'] must suppress F.Cu pads/tracks"
    );
}

#[test]
fn test_stitch_vias_never_land_where_only_one_layer_fills() {
    // Issue #9: GND on F.Cu+B.Cu, then a higher-priority AGND island on F.Cu and a B.Cu-only
    // copper-pour keepout. Every remaining stitch via must be fillable on both layers.
    let mut board = BoardState::new(
        "stitch_test",
        LayerStackup::two_layer(1.6),
        DesignRules::default(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 40.0, 30.0);
    add_test_r0402_footprint(&mut board);
    place_r0402(
        &mut board,
        "C1",
        5.0,
        5.0,
        0.0,
        ComponentSide::Front,
        Some("GND"),
        Some("AGND"),
    );
    board.nets.push(make_net("GND", vec![("C1", "1")]));
    board.nets.push(make_net("AGND", vec![("C1", "2")]));

    let agnd_rect = Rect2D::new(20.0, 2.0, 38.0, 28.0);
    let ko_rect = Rect2D::new(2.0, 15.0, 18.0, 28.0);
    board.keepouts.push(KeepoutZone {
        name: "no_pour_bcu".into(),
        layers: vec!["B.Cu".into()],
        polygon: ko_rect.to_polygon(),
        forbid_footprints: false,
        forbid_tracks: false,
        forbid_vias: false,
        forbid_copperpour: true,
        router_only: false,
        allow_nets: Vec::new(),
    });

    // GND first (as in the reported workflow), then AGND overrides part of F.Cu.
    let gnd_cfg = PourConfig {
        net: "GND".into(),
        layers: vec!["F.Cu".into(), "B.Cu".into()],
        stitch_pitch_mm: Some(4.0),
        ..PourConfig::default()
    };
    let gnd_rep = apply_copper_pour(&mut board, &gnd_cfg).expect("GND pour");
    assert!(gnd_rep.stitch_vias_added > 0);
    for v in board.vias.iter().filter(|v| v.net == "GND") {
        let in_ko = point_in_polygon(v.at, &ko_rect.expand(0.3).to_polygon());
        assert!(!in_ko, "stitch via {:?} inside B.Cu pour keepout", v.at);
    }

    let agnd_cfg = PourConfig {
        net: "AGND".into(),
        layers: vec!["F.Cu".into()],
        polygon: Some(agnd_rect.to_polygon()),
        priority: 1,
        stitch_pitch_mm: None,
        ..PourConfig::default()
    };
    let agnd_rep = apply_copper_pour(&mut board, &agnd_cfg).expect("AGND pour");
    assert!(
        agnd_rep.stitch_vias_pruned > 0,
        "GND stitch vias under the AGND island must be pruned: {agnd_rep:?}"
    );
    for v in board.vias.iter().filter(|v| v.net == "GND") {
        assert!(
            !point_in_polygon(v.at, &agnd_rect.expand(0.3).to_polygon()),
            "GND stitch via {:?} would only fill on B.Cu under AGND",
            v.at
        );
    }

    // Re-pouring GND after AGND must avoid the AGND island up front.
    let regnd = apply_copper_pour(&mut board, &gnd_cfg).expect("GND re-pour");
    assert!(regnd.stitch_vias_added > 0);
    assert_eq!(regnd.stitch_vias_pruned, 0);
    for v in board.vias.iter().filter(|v| v.net == "GND") {
        assert!(!point_in_polygon(v.at, &agnd_rect.to_polygon()));
    }
    assert_eq!(cleanup_copper(&mut board).dangling_stitch_vias_removed, 0);
}
