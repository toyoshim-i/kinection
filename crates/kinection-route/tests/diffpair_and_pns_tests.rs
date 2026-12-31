use kinection_kicad::{run_kicad_drc, write_kicad_pcb};
use kinection_model::{
    codes, BoardOutline, BoardState, ComponentInstance, ComponentPadBinding, ComponentSide,
    Contour, DesignRules, DiffPairConstraint, FootprintDef, KeepoutZone, LayerStackup, NetDef,
    NetRole, PadDef, PadKind, PadRef, PadShape, Placement, PlacementConstraint, Rect2D,
};
use kinection_route::{auto_route, AutoRouteConfig, RouteStatus};
use std::collections::BTreeMap;

fn make_horizontal_2pin_fp(id: &str, pitch: f64) -> FootprintDef {
    let half = pitch * 0.5;
    FootprintDef {
        footprint_id: id.into(),
        pads: vec![
            PadDef {
                number: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect,
                local_x: -half,
                local_y: 0.0,
                local_angle_deg: 0.0,
                size_w: 0.40,
                size_h: 0.70,
                drill_mm: None,
                layers: vec!["F.Cu".into()],
            },
            PadDef {
                number: "2".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect,
                local_x: half,
                local_y: 0.0,
                local_angle_deg: 0.0,
                size_w: 0.40,
                size_h: 0.70,
                drill_mm: None,
                layers: vec!["F.Cu".into()],
            },
        ],
        courtyards: vec![vec![
            (-half - 0.5, -0.7),
            (half + 0.5, -0.7),
            (half + 0.5, 0.7),
            (-half - 0.5, 0.7),
        ]],
        silk_lines: Vec::new(),
        fab_lines: Vec::new(),
        raw_kicad_mod: None,
        ..Default::default()
    }
}

fn make_fine_pitch_row_fp(id: &str, count: usize, pitch: f64) -> FootprintDef {
    let mut pads = Vec::with_capacity(count);
    let half = ((count as f64) - 1.0) * pitch * 0.5;
    for i in 0..count {
        pads.push(PadDef {
            number: (i + 1).to_string(),
            kind: PadKind::Smd,
            shape: PadShape::Rect,
            local_x: 0.0,
            local_y: (i as f64) * pitch - half,
            local_angle_deg: 0.0,
            size_w: 0.80,
            size_h: 0.28,
            drill_mm: None,
            layers: vec!["F.Cu".into()],
        });
    }
    let span = half + 0.6;
    FootprintDef {
        footprint_id: id.into(),
        pads,
        courtyards: vec![vec![(-0.9, -span), (0.9, -span), (0.9, span), (-0.9, span)]],
        silk_lines: Vec::new(),
        fab_lines: Vec::new(),
        raw_kicad_mod: None,
        ..Default::default()
    }
}

#[allow(clippy::too_many_arguments)]
fn add_comp(
    board: &mut BoardState,
    path: &str,
    refdes: &str,
    fp_id: &str,
    u: f64,
    v: f64,
    rot: f64,
    bindings: &[(&str, &str)],
) {
    let pads = bindings
        .iter()
        .map(|(num, net)| ComponentPadBinding {
            pad_number: (*num).into(),
            port_name: (*num).into(),
            etype: "bidirectional".into(),
            net: Some((*net).into()),
            zone_connect: None,
        })
        .collect();
    board.components.push(ComponentInstance {
        uuid: format!("u-{path}"),
        path: path.into(),
        module_name: "M".into(),
        refdes: refdes.into(),
        value: "V".into(),
        footprint_id: fp_id.into(),
        mpn: None,
        dnp: false,
        properties: BTreeMap::new(),
        pads,
        placement: Some(Placement::new(u, v, rot, ComponentSide::Front)),
        constraint: PlacementConstraint::Locked,
        block_id: None,
        silk: None,
    });
}

fn add_net(
    board: &mut BoardState,
    name: &str,
    role: NetRole,
    width_mm: Option<f64>,
    pads: &[(&str, &str, &str)],
) {
    board.nets.push(NetDef {
        name: name.into(),
        width_mm,
        clearance_mm: None,
        current: None,
        netclass: None,
        diffpair: None,
        role,
        pads: pads
            .iter()
            .map(|(cp, cr, pn)| PadRef {
                component_path: (*cp).into(),
                component_ref: (*cr).into(),
                pad_number: (*pn).into(),
                port_name: (*pn).into(),
                etype: "bidirectional".into(),
            })
            .collect(),
        zone_connect: None,
    });
}

fn assert_kicad_drc_clean(board: &BoardState, tag: &str) {
    let dir = std::env::temp_dir().join(format!("kinection_audit_{tag}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let pcb_path = dir.join("board.kicad_pcb");
    write_kicad_pcb(board, &pcb_path).expect("export kicad");
    let drc = run_kicad_drc(board, &pcb_path, false).expect("run kicad drc");
    let _ = std::fs::remove_dir_all(&dir);
    assert_eq!(
        drc.violation_count, 0,
        "[{tag}] KiCad DRC reported {} violation(s): {:#?}",
        drc.violation_count, drc.diagnostics
    );
    assert_eq!(
        drc.unconnected_count, 0,
        "[{tag}] KiCad DRC reported {} unconnected items",
        drc.unconnected_count
    );
}

#[test]
fn test_horizontal_cooriented_diffpair_chirality_and_phase_bump_drc() {
    let mut board = BoardState::new(
        "dp_chirality",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline = BoardOutline {
        outer: Contour::rect(0.0, 0.0, 44.0, 24.0),
        cutouts: Vec::new(),
    };
    board
        .footprints
        .insert("Test:DP2".into(), make_horizontal_2pin_fp("Test:DP2", 0.8));

    // Identically oriented (rot=0) left-to-right 2-pin footprints:
    // Both have Pad 1 (DP_P) on Left and Pad 2 (DP_N) on Right -> North-to-North causes X-crossing,
    // so opposite-chirality launch (North -> South) is required for coupled routing!
    add_comp(
        &mut board,
        "J_SRC",
        "J1",
        "Test:DP2",
        10.0,
        12.0,
        0.0,
        &[("1", "DP_P"), ("2", "DP_N")],
    );
    add_comp(
        &mut board,
        "J_DST",
        "J2",
        "Test:DP2",
        34.0,
        12.0,
        0.0,
        &[("1", "DP_P"), ("2", "DP_N")],
    );
    add_net(
        &mut board,
        "DP_P",
        NetRole::Signal,
        Some(0.20),
        &[("J_SRC", "J1", "1"), ("J_DST", "J2", "1")],
    );
    add_net(
        &mut board,
        "DP_N",
        NetRole::Signal,
        Some(0.20),
        &[("J_SRC", "J1", "2"), ("J_DST", "J2", "2")],
    );
    board.rules.diffpairs.push(DiffPairConstraint {
        name: "USB_DP".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_mm: 0.20,
        gap_mm: 0.20,
        max_skew_mm: 0.50,
        min_width_mm: Some(0.18),
        max_width_mm: Some(0.25),
        min_gap_mm: Some(0.16),
        max_gap_mm: Some(0.50),
        pad_escape_mm: Some(2.0),
        max_uncoupled_mm: Some(0.0),
    });

    let rep = auto_route(&mut board, &AutoRouteConfig::default()).expect("auto_route chirality");
    assert_eq!(rep.status, RouteStatus::Complete, "rep: {rep:#?}");
    assert!(
        board
            .tracks
            .iter()
            .any(|t| t.net == "DP_P" && t.provenance.tag_string().contains(":diffpair")),
        "Expected coupled :diffpair tracks on DP_P"
    );
    let len_p = board.net_connectivity("DP_P").total_routed_length_mm;
    let len_n = board.net_connectivity("DP_N").total_routed_length_mm;
    assert!(
        (len_p - len_n).abs() <= 0.52,
        "Expected phase-matched skew <= 0.52 mm, got P={len_p:.3} N={len_n:.3} (skew={:.3})",
        (len_p - len_n).abs()
    );
    assert_kicad_drc_clean(&board, "dp_chirality");
}

#[test]
fn test_strict_diffpair_max_uncoupled_zero_never_falls_back() {
    let mut board = BoardState::new(
        "dp_strict_fail",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline = BoardOutline {
        outer: Contour::rect(0.0, 0.0, 40.0, 20.0),
        cutouts: Vec::new(),
    };
    board
        .footprints
        .insert("Test:DP2".into(), make_horizontal_2pin_fp("Test:DP2", 0.8));
    add_comp(
        &mut board,
        "J_SRC",
        "J1",
        "Test:DP2",
        8.0,
        10.0,
        0.0,
        &[("1", "DP_P"), ("2", "DP_N")],
    );
    add_comp(
        &mut board,
        "J_DST",
        "J2",
        "Test:DP2",
        32.0,
        10.0,
        180.0,
        &[("1", "DP_P"), ("2", "DP_N")],
    );
    add_net(
        &mut board,
        "DP_P",
        NetRole::Signal,
        Some(0.20),
        &[("J_SRC", "J1", "1"), ("J_DST", "J2", "1")],
    );
    add_net(
        &mut board,
        "DP_N",
        NetRole::Signal,
        Some(0.20),
        &[("J_SRC", "J1", "2"), ("J_DST", "J2", "2")],
    );
    // Split wall on ALL layers leaving only a 0.35 mm slit (fits 1 single 0.20 mm wire, NOT a 0.60 mm coupled pair!)
    board.keepouts.push(KeepoutZone {
        name: "WALL_BOTTOM".into(),
        layers: vec!["*.Cu".into()],
        polygon: Rect2D::new(18.0, 0.0, 22.0, 9.82).to_polygon(),
        forbid_footprints: false,
        forbid_tracks: true,
        forbid_vias: true,
        forbid_copperpour: false,
        router_only: true,
        allow_nets: Vec::new(),
    });
    board.keepouts.push(KeepoutZone {
        name: "WALL_TOP".into(),
        layers: vec!["*.Cu".into()],
        polygon: Rect2D::new(18.0, 10.18, 22.0, 20.0).to_polygon(),
        forbid_footprints: false,
        forbid_tracks: true,
        forbid_vias: true,
        forbid_copperpour: false,
        router_only: true,
        allow_nets: Vec::new(),
    });

    board.rules.diffpairs.push(DiffPairConstraint {
        name: "STRICT_DP".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_mm: 0.20,
        gap_mm: 0.20,
        max_skew_mm: 0.50,
        min_width_mm: Some(0.18),
        max_width_mm: Some(0.25),
        min_gap_mm: Some(0.16),
        max_gap_mm: Some(0.50),
        pad_escape_mm: Some(2.0),
        max_uncoupled_mm: Some(0.0),
    });

    let rep = auto_route(&mut board, &AutoRouteConfig::default()).expect("auto_route strict fail");
    assert_ne!(
        rep.status,
        RouteStatus::Complete,
        "Strict max_uncoupled_mm=0 diffpair must NOT silently fall back to Complete"
    );
    assert!(rep.infeasible.contains(&"DP_P".to_string()));
    assert!(rep.infeasible.contains(&"DP_N".to_string()));
    assert!(rep
        .diagnostics
        .iter()
        .any(|d| d.code == codes::ROUTE_INFEASIBLE));
}

#[test]
fn test_wide_power_net_between_fine_pitch_pads_keeps_wide_trunk_and_drc_clean() {
    let mut board = BoardState::new(
        "wide_pwr_fp",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline = BoardOutline {
        outer: Contour::rect(0.0, 0.0, 42.0, 22.0),
        cutouts: Vec::new(),
    };
    board.footprints.insert(
        "Test:FP3".into(),
        make_fine_pitch_row_fp("Test:FP3", 3, 0.50),
    );

    add_comp(
        &mut board,
        "U_A",
        "U1",
        "Test:FP3",
        10.0,
        11.0,
        0.0,
        &[("1", "SIG_L"), ("2", "PWR_5V"), ("3", "SIG_R")],
    );
    add_comp(
        &mut board,
        "U_B",
        "U2",
        "Test:FP3",
        32.0,
        11.0,
        180.0,
        &[("1", "SIG_R"), ("2", "PWR_5V"), ("3", "SIG_L")],
    );
    add_net(
        &mut board,
        "PWR_5V",
        NetRole::Power,
        Some(0.60),
        &[("U_A", "U1", "2"), ("U_B", "U2", "2")],
    );
    add_net(
        &mut board,
        "SIG_L",
        NetRole::Signal,
        Some(0.20),
        &[("U_A", "U1", "1"), ("U_B", "U2", "3")],
    );
    add_net(
        &mut board,
        "SIG_R",
        NetRole::Signal,
        Some(0.20),
        &[("U_A", "U1", "3"), ("U_B", "U2", "1")],
    );

    let rep = auto_route(&mut board, &AutoRouteConfig::default()).expect("auto_route wide pwr");
    assert_eq!(rep.status, RouteStatus::Complete, "rep: {rep:#?}");
    let max_pwr_w = board
        .tracks
        .iter()
        .filter(|t| t.net == "PWR_5V")
        .map(|t| t.width_mm)
        .fold(0.0_f64, f64::max);
    assert!(
        max_pwr_w >= 0.55,
        "Expected wide power trunk >= 0.55 mm between fine-pitch pads, got max width {max_pwr_w:.3} mm"
    );
    assert_kicad_drc_clean(&board, "wide_pwr_fp");
}

#[test]
fn test_ripup_unlocked_preserves_earlier_phase_coupled_diffpair() {
    let mut board = BoardState::new(
        "dp_ripup_protect",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline = BoardOutline {
        outer: Contour::rect(0.0, 0.0, 44.0, 26.0),
        cutouts: Vec::new(),
    };
    board
        .footprints
        .insert("Test:DP2".into(), make_horizontal_2pin_fp("Test:DP2", 0.8));

    add_comp(
        &mut board,
        "J_SRC",
        "J1",
        "Test:DP2",
        10.0,
        13.0,
        0.0,
        &[("1", "DP_P"), ("2", "DP_N")],
    );
    add_comp(
        &mut board,
        "J_DST",
        "J2",
        "Test:DP2",
        34.0,
        13.0,
        180.0,
        &[("1", "DP_P"), ("2", "DP_N")],
    );
    add_comp(
        &mut board,
        "J_BOT",
        "J3",
        "Test:DP2",
        22.0,
        5.0,
        0.0,
        &[("1", "CROSS_SIG"), ("2", "AUX")],
    );
    add_comp(
        &mut board,
        "J_TOP",
        "J4",
        "Test:DP2",
        22.0,
        21.0,
        0.0,
        &[("1", "CROSS_SIG"), ("2", "AUX")],
    );

    add_net(
        &mut board,
        "DP_P",
        NetRole::Signal,
        Some(0.20),
        &[("J_SRC", "J1", "1"), ("J_DST", "J2", "1")],
    );
    add_net(
        &mut board,
        "DP_N",
        NetRole::Signal,
        Some(0.20),
        &[("J_SRC", "J1", "2"), ("J_DST", "J2", "2")],
    );
    add_net(
        &mut board,
        "CROSS_SIG",
        NetRole::Signal,
        Some(0.20),
        &[("J_BOT", "J3", "1"), ("J_TOP", "J4", "1")],
    );
    add_net(
        &mut board,
        "AUX",
        NetRole::Signal,
        Some(0.20),
        &[("J_BOT", "J3", "2"), ("J_TOP", "J4", "2")],
    );
    board.rules.diffpairs.push(DiffPairConstraint {
        name: "LINK_DP".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_mm: 0.20,
        gap_mm: 0.20,
        max_skew_mm: 1.0,
        min_width_mm: Some(0.18),
        max_width_mm: Some(0.25),
        min_gap_mm: Some(0.16),
        max_gap_mm: Some(0.50),
        pad_escape_mm: Some(2.0),
        max_uncoupled_mm: Some(0.0),
    });

    // Phase 1: route diffpair UNLOCKED
    let rep1 = auto_route(
        &mut board,
        &AutoRouteConfig {
            net_patterns: vec!["DP_*".into()],
            phase: 1,
            lock_routed: false,
            ..AutoRouteConfig::default()
        },
    )
    .expect("phase 1 dp");
    assert_eq!(rep1.status, RouteStatus::Complete);
    let dp_tracks_before: Vec<_> = board
        .tracks
        .iter()
        .filter(|t| t.net == "DP_P" || t.net == "DP_N")
        .cloned()
        .collect();

    // Phase 2: route crossing nets with ripup_unlocked=true -> must NOT tear up the coupled diffpair!
    let rep2 = auto_route(
        &mut board,
        &AutoRouteConfig {
            net_patterns: vec!["CROSS_SIG".into(), "AUX".into()],
            phase: 2,
            ripup_unlocked: true,
            ..AutoRouteConfig::default()
        },
    )
    .expect("phase 2 cross");
    assert_eq!(rep2.status, RouteStatus::Complete);
    let dp_tracks_after: Vec<_> = board
        .tracks
        .iter()
        .filter(|t| t.net == "DP_P" || t.net == "DP_N")
        .cloned()
        .collect();
    assert_eq!(
        dp_tracks_before, dp_tracks_after,
        "ripup_unlocked must never rip up an earlier-phase coupled diffpair!"
    );
    assert_kicad_drc_clean(&board, "dp_ripup_protect");
}

#[test]
fn test_issue_26_qfn_04mm_to_stacked_resistors_and_usbc_interleaved_diffpairs_drc() {
    // Reproduces BOTH Case 1 (RP_USB_D: 0.40 mm QFN -> 1.5 mm stacked 0603 resistors)
    // and Case 2 (USB_D: 1.5 mm stacked resistors -> interleaved 4-pad USB-C receptacle) from Issue #26!
    let mut board = BoardState::new(
        "issue26_usb_dp",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline = BoardOutline {
        outer: Contour::rect(0.0, 0.0, 86.0, 62.0),
        cutouts: Vec::new(),
    };

    // 1. 0.40 mm pitch QFN West edge pad row (6 pads at u=32.10, v=40.60..42.60; body to the East!)
    let mut qfn_pads = Vec::new();
    for i in 0..6 {
        qfn_pads.push(PadDef {
            number: (i + 1).to_string(),
            kind: PadKind::Smd,
            shape: PadShape::Rect,
            local_x: -4.0,
            local_y: (i as f64 - 2.5) * 0.40,
            local_angle_deg: 0.0,
            size_w: 0.85,
            size_h: 0.22,
            drill_mm: None,
            layers: vec!["F.Cu".into()],
        });
    }
    board.footprints.insert(
        "Test:QFN_W".into(),
        FootprintDef {
            footprint_id: "Test:QFN_W".into(),
            pads: qfn_pads,
            ..Default::default()
        },
    );

    // 2. 0603 resistor (horizontal pads at lx = -0.80, +0.80)
    board.footprints.insert(
        "Test:R0603".into(),
        FootprintDef {
            footprint_id: "Test:R0603".into(),
            pads: vec![
                PadDef {
                    number: "1".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: -0.80,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.85,
                    size_h: 0.90,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
                PadDef {
                    number: "2".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: 0.80,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.85,
                    size_h: 0.90,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
            ],
            ..Default::default()
        },
    );

    // 3. Interleaved USB-C receptacle column at u = 76.80:
    //    D+ 50.75, D- 50.25, D+ 49.75, D- 49.25 (pitch 0.50 mm!)
    board.footprints.insert(
        "Test:USBC_DP".into(),
        FootprintDef {
            footprint_id: "Test:USBC_DP".into(),
            pads: vec![
                PadDef {
                    number: "A6".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: 0.0,
                    local_y: -0.75, // world v = 50.0 - (-0.75) = 50.75
                    local_angle_deg: 0.0,
                    size_w: 1.00,
                    size_h: 0.28,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
                PadDef {
                    number: "A7".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: 0.0,
                    local_y: -0.25, // world v = 50.25
                    local_angle_deg: 0.0,
                    size_w: 1.00,
                    size_h: 0.28,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
                PadDef {
                    number: "B6".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: 0.0,
                    local_y: 0.25, // world v = 49.75
                    local_angle_deg: 0.0,
                    size_w: 1.00,
                    size_h: 0.28,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
                PadDef {
                    number: "B7".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: 0.0,
                    local_y: 0.75, // world v = 49.25
                    local_angle_deg: 0.0,
                    size_w: 1.00,
                    size_h: 0.28,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
            ],
            ..Default::default()
        },
    );

    // Place MCU at (36.10, 41.60) so West row sits at u = 32.10, pads 3 & 4 at v = 41.80 & 41.40!
    add_comp(
        &mut board,
        "U_MCU",
        "U1",
        "Test:QFN_W",
        36.10,
        41.60,
        0.0,
        &[
            ("1", "AUX1"),
            ("2", "AUX2"),
            ("3", "RP_DM"),
            ("4", "RP_DP"),
            ("5", "AUX3"),
            ("6", "AUX4"),
        ],
    );
    // R8 & R9 stacked 1.50 mm apart: pad 1 at (26.43, 51.30)/(26.43, 49.80), pad 2 at (28.03, 51.30)/(28.03, 49.80)
    add_comp(
        &mut board,
        "R8",
        "R8",
        "Test:R0603",
        27.23,
        51.30,
        0.0,
        &[("1", "RP_DP"), ("2", "USB_DP")],
    );
    add_comp(
        &mut board,
        "R9",
        "R9",
        "Test:R0603",
        27.23,
        49.80,
        0.0,
        &[("1", "RP_DM"), ("2", "USB_DM")],
    );
    add_comp(
        &mut board,
        "J_USB",
        "J1",
        "Test:USBC_DP",
        76.80,
        50.00,
        0.0,
        &[
            ("A6", "USB_DP"),
            ("A7", "USB_DM"),
            ("B6", "USB_DP"),
            ("B7", "USB_DM"),
        ],
    );

    add_net(
        &mut board,
        "RP_DP",
        NetRole::Signal,
        Some(0.20),
        &[("U_MCU", "U1", "4"), ("R8", "R8", "1")],
    );
    add_net(
        &mut board,
        "RP_DM",
        NetRole::Signal,
        Some(0.20),
        &[("U_MCU", "U1", "3"), ("R9", "R9", "1")],
    );
    add_net(
        &mut board,
        "USB_DP",
        NetRole::Signal,
        Some(0.20),
        &[
            ("R8", "R8", "2"),
            ("J_USB", "J1", "A6"),
            ("J_USB", "J1", "B6"),
        ],
    );
    add_net(
        &mut board,
        "USB_DM",
        NetRole::Signal,
        Some(0.20),
        &[
            ("R9", "R9", "2"),
            ("J_USB", "J1", "A7"),
            ("J_USB", "J1", "B7"),
        ],
    );

    for (name, pos, neg) in [
        ("RP_USB_D", "RP_DP", "RP_DM"),
        ("USB_D", "USB_DP", "USB_DM"),
    ] {
        board.rules.diffpairs.push(DiffPairConstraint {
            name: name.into(),
            pos_net: pos.into(),
            neg_net: neg.into(),
            width_mm: 0.20,
            gap_mm: 0.20,
            max_skew_mm: 1.0,
            min_width_mm: Some(0.18),
            max_width_mm: Some(0.25),
            min_gap_mm: Some(0.15),
            max_gap_mm: Some(0.55),
            pad_escape_mm: Some(2.0),
            max_uncoupled_mm: Some(0.0),
        });
    }

    let rep =
        auto_route(&mut board, &AutoRouteConfig::default()).expect("route issue 26 diffpairs");
    assert_eq!(rep.status, RouteStatus::Complete, "rep: {rep:#?}");
    assert_eq!(
        board.vias.len(),
        0,
        "Expected 0-via F.Cu solutions for both RP_USB_D and USB_D, got {} vias",
        board.vias.len()
    );
    for net in ["RP_DP", "RP_DM", "USB_DP", "USB_DM"] {
        assert!(
            board.net_connectivity(net).is_fully_routed(),
            "Net {net} must have ALL pads (including both USB-C sibling pads) connected!"
        );
    }
    assert_kicad_drc_clean(&board, "issue26_usb_dp");
}

#[test]
fn test_issue_31_permuted_fine_pitch_qfn_to_buffer_bus_global_channel_and_drc() {
    // Reproduces Issue #31: 10-net heavily permuted bus from a 0.40 mm fine-pitch QFN edge
    // to a 0.80 mm pitch buffer IC on a 2-layer jlcpcb-2layer board (0.60/0.30 mm vias).
    // Global 2-layer channel assignment (45° F.Cu fanout + VCG/Left-Edge B.Cu rows) must
    // route all 10 nets cleanly in <= 2 iterations and pass real KiCad DRC!
    let mut board = BoardState::new(
        "issue31_permuted_bus",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline = BoardOutline {
        outer: Contour::rect(0.0, 0.0, 44.0, 32.0),
        cutouts: Vec::new(),
    };
    board.footprints.insert(
        "FP:QFN10".into(),
        make_fine_pitch_row_fp("FP:QFN10", 10, 0.40),
    );
    board.footprints.insert(
        "FP:BUF10".into(),
        make_fine_pitch_row_fp("FP:BUF10", 10, 0.80),
    );

    for p in &mut board.footprints.get_mut("FP:QFN10").unwrap().pads {
        p.local_x = 1.5;
        p.size_w = 0.70;
        p.size_h = 0.22;
    }
    for p in &mut board.footprints.get_mut("FP:BUF10").unwrap().pads {
        p.local_x = -1.5;
        p.size_w = 0.70;
        p.size_h = 0.40;
    }

    let perm = [7usize, 2, 9, 0, 5, 1, 8, 3, 6, 4];
    let qfn_nets: Vec<String> = (0..10).map(|i| format!("BUS[{i}]")).collect();
    let mut buf_nets = vec![String::new(); 10];
    for (src_i, &dst_i) in perm.iter().enumerate() {
        buf_nets[dst_i] = format!("BUS[{src_i}]");
    }

    let qfn_nums: Vec<String> = (1..=10).map(|i| i.to_string()).collect();
    let qfn_refs: Vec<(&str, &str)> = qfn_nums
        .iter()
        .zip(qfn_nets.iter())
        .map(|(p, n)| (p.as_str(), n.as_str()))
        .collect();
    let buf_refs: Vec<(&str, &str)> = qfn_nums
        .iter()
        .zip(buf_nets.iter())
        .map(|(p, n)| (p.as_str(), n.as_str()))
        .collect();
    add_comp(
        &mut board, "U_QFN", "U1", "FP:QFN10", 9.0, 16.0, 0.0, &qfn_refs,
    );
    add_comp(
        &mut board, "U_BUF", "U2", "FP:BUF10", 33.0, 16.0, 0.0, &buf_refs,
    );

    for (i, &dst_idx) in perm.iter().enumerate() {
        let name = format!("BUS[{i}]");
        let dst_pad = dst_idx + 1;
        board.nets.push(NetDef {
            name,
            width_mm: Some(0.20),
            clearance_mm: Some(0.15),
            current: None,
            netclass: None,
            diffpair: None,
            role: NetRole::Signal,
            pads: vec![
                PadRef {
                    component_path: "U_QFN".into(),
                    component_ref: "U1".into(),
                    pad_number: (i + 1).to_string(),
                    port_name: format!("P{}", i + 1),
                    etype: "bidirectional".into(),
                },
                PadRef {
                    component_path: "U_BUF".into(),
                    component_ref: "U2".into(),
                    pad_number: dst_pad.to_string(),
                    port_name: format!("P{dst_pad}"),
                    etype: "bidirectional".into(),
                },
            ],
            zone_connect: None,
        });
    }

    let rep = auto_route(
        &mut board,
        &AutoRouteConfig {
            max_iters: 20,
            ..AutoRouteConfig::default()
        },
    )
    .expect("route issue 31 permuted bus");

    assert_eq!(
        rep.status,
        RouteStatus::Complete,
        "10-net permuted 0.40 mm QFN-to-buffer bus must route completely via global bus channel stage: {rep:#?}"
    );
    assert_eq!(rep.routed.len(), 10);
    assert!(
        rep.iterations_used <= 2,
        "Global bus channel stage should resolve the permuted bus in <= 2 iterations (used {})",
        rep.iterations_used
    );
    for i in 0..10 {
        assert!(
            board
                .net_connectivity(&format!("BUS[{i}]"))
                .is_fully_routed(),
            "BUS[{i}] must be fully connected"
        );
    }
    assert_kicad_drc_clean(&board, "issue31_permuted_bus");
}

#[test]
fn test_issue_31_stagnation_early_stop_reports_crossing_pairs() {
    // Two crossing nets forced onto F.Cu only (B.Cu completely blocked by keepout) with walls
    // leaving only a single-track slit -> topologically uncrossable on 1 layer!
    // Must detect stagnation well before `max_iters = 40` and report `crossing_pairs` + `hint`.
    let mut board = BoardState::new(
        "issue31_stagnation",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline = BoardOutline {
        outer: Contour::rect(0.0, 0.0, 30.0, 20.0),
        cutouts: Vec::new(),
    };
    board
        .footprints
        .insert("FP:P2".into(), make_fine_pitch_row_fp("FP:P2", 2, 3.0));
    add_comp(
        &mut board,
        "U_L",
        "U1",
        "FP:P2",
        6.0,
        10.0,
        0.0,
        &[("1", "X0"), ("2", "X1")],
    );
    add_comp(
        &mut board,
        "U_R",
        "U2",
        "FP:P2",
        24.0,
        10.0,
        0.0,
        &[("1", "X1"), ("2", "X0")],
    );
    for (name, lp, rp) in [("X0", "1", "2"), ("X1", "2", "1")] {
        board.nets.push(NetDef {
            name: name.into(),
            width_mm: Some(0.20),
            clearance_mm: Some(0.15),
            current: None,
            netclass: None,
            diffpair: None,
            role: NetRole::Signal,
            pads: vec![
                PadRef {
                    component_path: "U_L".into(),
                    component_ref: "U1".into(),
                    pad_number: lp.into(),
                    port_name: lp.into(),
                    etype: "passive".into(),
                },
                PadRef {
                    component_path: "U_R".into(),
                    component_ref: "U2".into(),
                    pad_number: rp.into(),
                    port_name: rp.into(),
                    etype: "passive".into(),
                },
            ],
            zone_connect: None,
        });
    }
    // Block B.Cu completely so planar crossing cannot hop layers, and pinch F.Cu to 0.50 mm slit (1 track!)
    board.keepouts.push(KeepoutZone {
        name: "no_bcu".into(),
        layers: vec!["B.Cu".into()],
        polygon: Rect2D::new(0.0, 0.0, 30.0, 20.0).to_polygon(),
        forbid_footprints: false,
        forbid_tracks: true,
        forbid_vias: true,
        forbid_copperpour: false,
        router_only: true,
        allow_nets: Vec::new(),
    });
    board.keepouts.push(KeepoutZone {
        name: "slit_bot".into(),
        layers: vec!["F.Cu".into()],
        polygon: Rect2D::new(14.0, 0.0, 16.0, 9.75).to_polygon(),
        forbid_footprints: false,
        forbid_tracks: true,
        forbid_vias: true,
        forbid_copperpour: false,
        router_only: true,
        allow_nets: Vec::new(),
    });
    board.keepouts.push(KeepoutZone {
        name: "slit_top".into(),
        layers: vec!["F.Cu".into()],
        polygon: Rect2D::new(14.0, 10.25, 16.0, 20.0).to_polygon(),
        forbid_footprints: false,
        forbid_tracks: true,
        forbid_vias: true,
        forbid_copperpour: false,
        router_only: true,
        allow_nets: Vec::new(),
    });

    let rep = auto_route(
        &mut board,
        &AutoRouteConfig {
            max_iters: 40,
            ..AutoRouteConfig::default()
        },
    )
    .expect("route stagnation");

    assert_eq!(rep.status, RouteStatus::Partial);
    assert!(
        rep.iterations_used <= 15,
        "Stagnation detector should early-stop well before 40 iterations (used {})",
        rep.iterations_used
    );
    let bn = rep.bottleneck.expect("expected bottleneck info");
    assert!(
        bn.crossing_pairs
            .contains(&("X0".to_string(), "X1".to_string())),
        "Bottleneck must report crossing pair (X0, X1): {bn:#?}"
    );
    assert!(
        bn.hint
            .as_deref()
            .is_some_and(|h| h.contains("crossing") || h.contains("ordering")),
        "Bottleneck must include ordering/crossing hint: {bn:#?}"
    );
}

#[test]
fn test_issue_35_real_usbc_receptacle_diffpair_strict_zero_uncoupled() {
    // Reproduces Issue #35 verbatim: HRO TYPE-C-31-M-12 at (74.45, 50, 90) with 1.45 x 0.30 mm
    // interleaved pads B6(D+ 50.75), A7(D- 50.25), A6(D+ 49.75), B7(D- 49.25) at u = 71.805,
    // routed from stacked 0603 resistors R8(D+) at (27.2, 51.3) and R9(D-) at (27.2, 49.8),
    // under strict max_uncoupled_mm = 0.0.
    let mut board = BoardState::new(
        "issue35_usbc_dp",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline = BoardOutline {
        outer: Contour::rect(0.0, 0.0, 86.0, 62.0),
        cutouts: Vec::new(),
    };

    board.footprints.insert(
        "Test:R0603".into(),
        FootprintDef {
            footprint_id: "Test:R0603".into(),
            pads: vec![
                PadDef {
                    number: "1".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: -0.80,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.85,
                    size_h: 0.90,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
                PadDef {
                    number: "2".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: 0.80,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.85,
                    size_h: 0.90,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
            ],
            ..Default::default()
        },
    );

    // At placement (74.45, 50.0, rot=90), Board Frame world transform for local (lx, ly):
    // u = 74.45 + ly, v = 50.0 + lx  (verify: ly = -2.645 -> u = 71.805)
    board.footprints.insert(
        "Test:TYPE_C_31_M_12".into(),
        FootprintDef {
            footprint_id: "Test:TYPE_C_31_M_12".into(),
            pads: vec![
                PadDef {
                    number: "B6".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::RoundRect,
                    local_x: 0.75,
                    local_y: -2.645,
                    local_angle_deg: 0.0,
                    size_w: 0.30,
                    size_h: 1.45,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
                PadDef {
                    number: "A7".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::RoundRect,
                    local_x: 0.25,
                    local_y: -2.645,
                    local_angle_deg: 0.0,
                    size_w: 0.30,
                    size_h: 1.45,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
                PadDef {
                    number: "A6".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::RoundRect,
                    local_x: -0.25,
                    local_y: -2.645,
                    local_angle_deg: 0.0,
                    size_w: 0.30,
                    size_h: 1.45,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
                PadDef {
                    number: "B7".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::RoundRect,
                    local_x: -0.75,
                    local_y: -2.645,
                    local_angle_deg: 0.0,
                    size_w: 0.30,
                    size_h: 1.45,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
            ],
            ..Default::default()
        },
    );

    add_comp(
        &mut board,
        "R8",
        "R8",
        "Test:R0603",
        27.2,
        51.3,
        0.0,
        &[("2", "USB_DP")],
    );
    add_comp(
        &mut board,
        "R9",
        "R9",
        "Test:R0603",
        27.2,
        49.8,
        0.0,
        &[("2", "USB_DM")],
    );
    add_comp(
        &mut board,
        "J2",
        "J2",
        "Test:TYPE_C_31_M_12",
        74.45,
        50.0,
        90.0,
        &[
            ("B6", "USB_DP"),
            ("A7", "USB_DM"),
            ("A6", "USB_DP"),
            ("B7", "USB_DM"),
        ],
    );

    add_net(
        &mut board,
        "USB_DP",
        NetRole::Signal,
        Some(0.20),
        &[("R8", "R8", "2"), ("J2", "J2", "B6"), ("J2", "J2", "A6")],
    );
    add_net(
        &mut board,
        "USB_DM",
        NetRole::Signal,
        Some(0.20),
        &[("R9", "R9", "2"), ("J2", "J2", "A7"), ("J2", "J2", "B7")],
    );

    board.rules.diffpairs.push(DiffPairConstraint {
        name: "USB_D".into(),
        pos_net: "USB_DP".into(),
        neg_net: "USB_DM".into(),
        width_mm: 0.20,
        gap_mm: 0.20,
        max_skew_mm: 1.5,
        min_width_mm: Some(0.18),
        max_width_mm: Some(0.25),
        min_gap_mm: Some(0.15),
        max_gap_mm: Some(0.55),
        pad_escape_mm: Some(2.0),
        max_uncoupled_mm: Some(0.0),
    });

    let rep = auto_route(&mut board, &AutoRouteConfig::default()).expect("route issue35");
    assert_eq!(
        rep.status,
        RouteStatus::Complete,
        "Issue #35 USB-C diffpair must route coupled with zero uncoupled fallback: {rep:#?}"
    );
    assert!(board.net_connectivity("USB_DP").is_fully_routed());
    assert!(board.net_connectivity("USB_DM").is_fully_routed());
}
