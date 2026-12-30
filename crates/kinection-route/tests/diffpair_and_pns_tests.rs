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
