use kinection_model::{
    codes, BoardOutline, BoardState, ComponentInstance, ComponentPadBinding, ComponentSide,
    Contour, DesignRules, FootprintDef, KeepoutZone, LayerRegionCost, LayerStackup, NetDef,
    NetRole, PadDef, PadKind, PadRef, PadShape, Placement, PlacementConstraint, Point2D,
    Provenance, Rect2D, RoutingCorridor, SkewGroupConstraint,
};
use kinection_route::{
    add_manual_diffpair, add_manual_route, auto_route, clear_routes, generate_fanout, tune_lengths,
    AutoRouteConfig, DiffPairManualSpec, FanoutConfig, ManualRouteSpec, RouteStatus, TuneConfig,
};
use std::collections::BTreeMap;

fn make_row_footprint(id: &str, count: usize, pitch: f64, vertical: bool) -> FootprintDef {
    let mut pads = Vec::with_capacity(count);
    let offset = (count as f64 - 1.0) * pitch * 0.5;
    for i in 0..count {
        let pos = (i as f64) * pitch - offset;
        let (lx, ly, w, h) = if vertical {
            (0.0, pos, 0.8, 0.35)
        } else {
            (pos, 0.0, 0.35, 0.8)
        };
        pads.push(PadDef {
            number: (i + 1).to_string(),
            kind: PadKind::Smd,
            shape: PadShape::Rect,
            local_x: lx,
            local_y: ly,
            local_angle_deg: 0.0,
            size_w: w,
            size_h: h,
            drill_mm: None,
            layers: vec!["F.Cu".into()],
        });
    }
    let span = (count as f64) * pitch * 0.5 + 0.6;
    let crt = if vertical {
        vec![(-1.2, -span), (1.2, -span), (1.2, span), (-1.2, span)]
    } else {
        vec![(-span, -1.2), (span, -1.2), (span, 1.2), (-span, 1.2)]
    };
    FootprintDef {
        footprint_id: id.into(),
        pads,
        courtyards: vec![crt],
        silk_lines: Vec::new(),
        fab_lines: Vec::new(),
        raw_kicad_mod: None,
        ..Default::default()
    }
}

fn build_bus_board(net_count: usize, layers: usize) -> BoardState {
    let stackup = LayerStackup::from_layer_count(layers, 1.6).unwrap();
    let mut board = BoardState::new("bus_test", stackup, DesignRules::jlcpcb_2layer());
    board.outline = BoardOutline {
        outer: Contour::rect(0.0, 0.0, 40.0, 30.0),
        cutouts: Vec::new(),
    };
    board.footprints.insert(
        "Test:BUS".into(),
        make_row_footprint("Test:BUS", net_count, 0.8, true),
    );

    let mut left_pads = Vec::new();
    let mut right_pads = Vec::new();
    for i in 0..net_count {
        let net_name = format!("CHR[{i}]");
        left_pads.push(ComponentPadBinding {
            pad_number: (i + 1).to_string(),
            port_name: format!("P{i}"),
            etype: "bidirectional".into(),
            net: Some(net_name.clone()),
            zone_connect: None,
        });
        right_pads.push(ComponentPadBinding {
            pad_number: (i + 1).to_string(),
            port_name: format!("P{i}"),
            etype: "bidirectional".into(),
            net: Some(net_name.clone()),
            zone_connect: None,
        });
        board.nets.push(NetDef {
            name: net_name,
            width_mm: Some(0.20),
            clearance_mm: Some(0.15),
            current: None,
            netclass: None,
            diffpair: None,
            role: NetRole::Signal,
            pads: vec![
                PadRef {
                    component_path: "U_SRC".into(),
                    component_ref: "U1".into(),
                    pad_number: (i + 1).to_string(),
                    port_name: format!("P{i}"),
                    etype: "bidirectional".into(),
                },
                PadRef {
                    component_path: "U_DST".into(),
                    component_ref: "U2".into(),
                    pad_number: (i + 1).to_string(),
                    port_name: format!("P{i}"),
                    etype: "bidirectional".into(),
                },
            ],
            zone_connect: None,
        });
    }

    board.components.push(ComponentInstance {
        uuid: "u-src".into(),
        path: "U_SRC".into(),
        module_name: "Buf".into(),
        refdes: "U1".into(),
        value: "Buf".into(),
        footprint_id: "Test:BUS".into(),
        mpn: None,
        dnp: false,
        properties: BTreeMap::new(),
        pads: left_pads,
        placement: Some(Placement::new(8.0, 15.0, 0.0, ComponentSide::Front)),
        constraint: PlacementConstraint::Locked,
        block_id: None,
        silk: None,
    });
    board.components.push(ComponentInstance {
        uuid: "u-dst".into(),
        path: "U_DST".into(),
        module_name: "Buf".into(),
        refdes: "U2".into(),
        value: "Buf".into(),
        footprint_id: "Test:BUS".into(),
        mpn: None,
        dnp: false,
        properties: BTreeMap::new(),
        pads: right_pads,
        placement: Some(Placement::new(32.0, 15.0, 0.0, ComponentSide::Front)),
        constraint: PlacementConstraint::Locked,
        block_id: None,
        silk: None,
    });

    board
}

#[test]
fn test_narrow_channel_bottleneck_then_slide_connector_succeeds() {
    let mut board = build_bus_board(5, 2);

    // Add two blockers (U_MCU below and J_USB above) leaving only ~1.05 mm channel on F.Cu
    // and restrict B.Cu so all 5 nets must squeeze through the single F.Cu gap (fits at most 2-3 tracks).
    board.footprints.insert(
        "Test:BLOCK".into(),
        FootprintDef {
            footprint_id: "Test:BLOCK".into(),
            pads: vec![PadDef {
                number: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect,
                local_x: 0.0,
                local_y: 0.0,
                local_angle_deg: 0.0,
                size_w: 4.0,
                size_h: 12.0,
                drill_mm: None,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
            }],
            courtyards: vec![vec![(-2.0, -6.0), (2.0, -6.0), (2.0, 6.0), (-2.0, 6.0)]],
            silk_lines: Vec::new(),
            fab_lines: Vec::new(),
            raw_kicad_mod: None,
            ..Default::default()
        },
    );
    board.nets.push(NetDef {
        name: "SHIELD".into(),
        width_mm: None,
        clearance_mm: None,
        current: None,
        netclass: None,
        diffpair: None,
        role: NetRole::Pour,
        pads: Vec::new(),
        zone_connect: None,
    });
    for (path, refdes, v_pos) in [("U_MCU", "U3", 7.8), ("J_USB", "J1", 21.0)] {
        board.components.push(ComponentInstance {
            uuid: format!("id-{path}"),
            path: path.into(),
            module_name: "Blk".into(),
            refdes: refdes.into(),
            value: path.into(),
            footprint_id: "Test:BLOCK".into(),
            mpn: None,
            dnp: false,
            properties: BTreeMap::new(),
            pads: vec![ComponentPadBinding {
                pad_number: "1".into(),
                port_name: "S".into(),
                etype: "passive".into(),
                net: Some("SHIELD".into()),
                zone_connect: None,
            }],
            placement: Some(Placement::new(20.0, v_pos, 0.0, ComponentSide::Front)),
            constraint: PlacementConstraint::Free,
            block_id: None,
            silk: None,
        });
    }
    // Keepout blocking detours outside the gap so all nets compete for the gap between U_MCU and J_USB
    board.keepouts.push(KeepoutZone {
        name: "bot_edge".into(),
        layers: vec!["*.Cu".into()],
        polygon: Rect2D::new(17.5, 0.0, 22.5, 2.5).to_polygon(),
        forbid_footprints: false,
        forbid_tracks: true,
        forbid_vias: true,
        forbid_copperpour: false,
        router_only: false,
        allow_nets: Vec::new(),
    });
    board.keepouts.push(KeepoutZone {
        name: "top_edge".into(),
        layers: vec!["*.Cu".into()],
        polygon: Rect2D::new(17.5, 26.0, 22.5, 30.0).to_polygon(),
        forbid_footprints: false,
        forbid_tracks: true,
        forbid_vias: true,
        forbid_copperpour: false,
        router_only: false,
        allow_nets: Vec::new(),
    });
    let mut layer_costs = BTreeMap::new();
    layer_costs.insert("F.Cu".into(), 1.0);
    layer_costs.insert("B.Cu".into(), -1.0);
    board.corridors.insert(
        "chr_f_only".into(),
        RoutingCorridor {
            name: "chr_f_only".into(),
            net_patterns: vec!["CHR[*]".into()],
            layer_costs,
            via_cost: 20.0,
            regions: Vec::new(),
            via_regions: Vec::new(),
        },
    );

    let cfg = AutoRouteConfig {
        net_patterns: vec!["CHR[*]".into()],
        max_iters: 18,
        ..Default::default()
    };
    let rep1 = auto_route(&mut board, &cfg).expect("partial route succeeds without error");
    assert_eq!(rep1.status, RouteStatus::Partial);
    assert!(
        !rep1.timeout.is_empty(),
        "expected timeout nets, got {rep1:?}"
    );
    assert!(rep1.infeasible.is_empty(), "individual nets are reachable");
    assert!(
        rep1.diagnostics
            .iter()
            .any(|d| d.code == codes::ROUTE_TIMEOUT),
        "expected route-timeout diagnostic"
    );
    let bn = rep1.bottleneck.expect("bottleneck info must be populated");
    assert_eq!(bn.layer, "F.Cu");
    assert!(bn.estimated_capacity < bn.requested_tracks);

    // Slide J_USB upward (and clear top keepout) to open the channel -> all 5 nets route cleanly!
    board.keepouts.retain(|k| k.name != "top_edge");
    board.find_component_mut("J_USB").unwrap().placement =
        Some(Placement::new(20.0, 23.6, 0.0, ComponentSide::Front));

    let rep2 = auto_route(&mut board, &cfg).expect("widened channel routes completely");
    assert_eq!(rep2.status, RouteStatus::Complete, "rep2={rep2:?}");
    assert!(rep2.unrouted.is_empty());
    for i in 0..5 {
        assert!(board
            .net_connectivity(&format!("CHR[{i}]"))
            .is_fully_routed());
    }
}

#[test]
fn test_hard_keepout_wall_reports_infeasible() {
    let mut board = build_bus_board(2, 2);
    board.keepouts.push(KeepoutZone {
        name: "full_wall".into(),
        layers: vec!["*.Cu".into()],
        polygon: Rect2D::new(19.0, 0.0, 21.0, 30.0).to_polygon(),
        forbid_footprints: true,
        forbid_tracks: true,
        forbid_vias: true,
        forbid_copperpour: true,
        router_only: false,
        allow_nets: Vec::new(),
    });
    let rep = auto_route(&mut board, &AutoRouteConfig::default()).unwrap();
    assert_eq!(rep.status, RouteStatus::Infeasible);
    assert_eq!(rep.infeasible.len(), 2);
    assert!(rep.timeout.is_empty());
    assert!(rep
        .diagnostics
        .iter()
        .any(|d| d.code == codes::ROUTE_INFEASIBLE));
}

#[test]
fn test_corridor_steers_bus_to_back_layer_and_four_layer_routing() {
    let mut board = build_bus_board(4, 4);
    let mut lc = BTreeMap::new();
    lc.insert("F.Cu".into(), 4.0);
    lc.insert("In1.Cu".into(), 0.8);
    lc.insert("In2.Cu".into(), 2.0);
    lc.insert("B.Cu".into(), 3.0);
    board.corridors.insert(
        "inner_lane".into(),
        RoutingCorridor {
            name: "inner_lane".into(),
            net_patterns: vec!["CHR[*]".into()],
            layer_costs: lc,
            via_cost: 4.0,
            regions: vec![LayerRegionCost {
                layer: "In1.Cu".into(),
                rect: Rect2D::new(9.0, 5.0, 31.0, 25.0),
                cost: 0.5,
            }],
            via_regions: Vec::new(),
        },
    );

    let rep = auto_route(&mut board, &AutoRouteConfig::default()).unwrap();
    assert_eq!(rep.status, RouteStatus::Complete);
    assert!(
        board.tracks.iter().any(|t| t.layer == "In1.Cu"),
        "expected corridor to steer tracks onto In1.Cu"
    );
    for i in 0..4 {
        assert!(board
            .net_connectivity(&format!("CHR[{i}]"))
            .is_fully_routed());
    }
}

#[test]
fn test_fanout_manual_diffpair_and_serpentine_length_tuning() {
    let mut board = build_bus_board(2, 2);
    board.nets.push(NetDef {
        name: "GND".into(),
        width_mm: Some(0.30),
        clearance_mm: Some(0.15),
        current: None,
        netclass: None,
        diffpair: None,
        role: NetRole::Pour,
        pads: Vec::new(),
        zone_connect: None,
    });
    board.footprints.insert(
        "Test:CAP".into(),
        make_row_footprint("Test:CAP", 2, 1.0, false),
    );
    board.components.push(ComponentInstance {
        uuid: "c1".into(),
        path: "C1".into(),
        module_name: "C".into(),
        refdes: "C1".into(),
        value: "100n".into(),
        footprint_id: "Test:CAP".into(),
        mpn: None,
        dnp: false,
        properties: BTreeMap::new(),
        pads: vec![ComponentPadBinding {
            pad_number: "1".into(),
            port_name: "G".into(),
            etype: "passive".into(),
            net: Some("GND".into()),
            zone_connect: None,
        }],
        placement: Some(Placement::new(20.0, 24.0, 0.0, ComponentSide::Front)),
        constraint: PlacementConstraint::Free,
        block_id: None,
        silk: None,
    });

    let fan_rep = generate_fanout(&mut board, &FanoutConfig::default()).unwrap();
    assert_eq!(fan_rep.vias_created, 1);

    // Manual diffpair on CHR[0] / CHR[1]
    let dp_ids = add_manual_diffpair(
        &mut board,
        &DiffPairManualSpec {
            pos_net: "CHR[0]".into(),
            neg_net: "CHR[1]".into(),
            layer: "B.Cu".into(),
            centerline: vec![
                Point2D::new(10.0, 5.0),
                Point2D::new(18.0, 5.0),
                Point2D::new(22.0, 9.0),
                Point2D::new(30.0, 9.0),
            ],
            width_mm: Some(0.20),
            gap_mm: Some(0.20),
            provenance: Provenance::Manual,
            locked: false,
        },
    )
    .unwrap();
    assert!(dp_ids.len() >= 6);

    let removed = clear_routes(&mut board, &["CHR[*]".into()], Some("manual"), None, false);
    assert!(removed.0 >= 6);

    // Route two unequal paths on their true pad v-levels (pad 1 CHR[0] = 15.4, pad 2 CHR[1] = 14.6)
    // and length-match them within 0.30 mm skew!
    add_manual_route(
        &mut board,
        &ManualRouteSpec {
            net: "CHR[0]".into(),
            layer: "F.Cu".into(),
            width_mm: Some(0.20),
            via_diameter_mm: None,
            via_drill_mm: None,
            waypoints: vec![Point2D::new(8.0, 15.4), Point2D::new(32.0, 15.4)],
            vias: Vec::new(),
            provenance: Provenance::Manual,
            locked: false,
        },
    )
    .unwrap();
    add_manual_route(
        &mut board,
        &ManualRouteSpec {
            net: "CHR[1]".into(),
            layer: "F.Cu".into(),
            width_mm: Some(0.20),
            via_diameter_mm: None,
            via_drill_mm: None,
            waypoints: vec![
                Point2D::new(8.0, 14.6),
                Point2D::new(12.0, 10.6),
                Point2D::new(28.0, 10.6),
                Point2D::new(32.0, 14.6),
            ],
            vias: Vec::new(),
            provenance: Provenance::Manual,
            locked: false,
        },
    )
    .unwrap();

    board.rules.skew_groups.push(SkewGroupConstraint {
        name: "chr_pair".into(),
        nets: vec!["CHR[0]".into(), "CHR[1]".into()],
        max_skew_mm: 0.30,
    });

    let tune_rep = tune_lengths(
        &mut board,
        &TuneConfig {
            net_patterns: Vec::new(),
            skew_group: Some("chr_pair".into()),
            target_length_mm: None,
            max_amplitude_mm: 3.5,
            pitch_mm: 0.8,
            ..TuneConfig::default()
        },
    )
    .unwrap();
    assert!(
        tune_rep.max_skew_after_mm <= 0.30,
        "expected skew <= 0.30 mm, got {}",
        tune_rep.max_skew_after_mm
    );
}

#[test]
fn test_offgrid_04mm_qfn_wide_power_neckdown_and_coupled_diffpair_autoroute() {
    use kinection_model::geom::point_to_segment_distance;
    use kinection_model::{DiffPairConstraint, PadDef, PadKind, PadShape, TrackSegment};

    let mut board = BoardState::new(
        "rp2350b_qfn80_mock",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 42.0, 30.0);

    // 5 vertical right-facing QFN-80 pads: 0.78 x 0.22 mm at exact 0.40 mm pitch!
    let mut qfn_pads = Vec::new();
    for i in 0..5 {
        qfn_pads.push(PadDef {
            number: (i + 1).to_string(),
            kind: PadKind::Smd,
            shape: PadShape::Rect,
            local_x: 4.80,
            local_y: ((i as f64) - 2.0) * 0.40,
            local_angle_deg: 0.0,
            size_w: 0.78,
            size_h: 0.22,
            drill_mm: None,
            layers: vec!["F.Cu".into()],
        });
    }
    board.footprints.insert(
        "FP:QFN80_SIDE".into(),
        FootprintDef {
            footprint_id: "FP:QFN80_SIDE".into(),
            pads: qfn_pads,
            courtyards: vec![vec![(-5.5, -5.5), (5.5, -5.5), (5.5, 5.5), (-5.5, 5.5)]],
            silk_lines: Vec::new(),
            fab_lines: Vec::new(),
            raw_kicad_mod: None,
            ..Default::default()
        },
    );

    // Target 5-pin 1.27 mm pitch connector on the right
    board.footprints.insert(
        "FP:HDR5".into(),
        make_row_footprint("FP:HDR5", 5, 1.27, true),
    );

    let net_specs = [
        ("1", "SIG_A", NetRole::Signal, None),
        ("2", "PWR_3V3", NetRole::Power, Some(0.80)),
        ("3", "SIG_B", NetRole::Signal, None),
        ("4", "USB_DP", NetRole::Signal, None),
        ("5", "USB_DM", NetRole::Signal, None),
    ];

    let mut u1_bindings = Vec::new();
    let mut j1_bindings = Vec::new();
    for &(pin, net_name, role, width_opt) in &net_specs {
        u1_bindings.push(ComponentPadBinding {
            pad_number: pin.into(),
            port_name: pin.into(),
            etype: "passive".into(),
            net: Some(net_name.into()),
            zone_connect: None,
        });
        j1_bindings.push(ComponentPadBinding {
            pad_number: pin.into(),
            port_name: pin.into(),
            etype: "passive".into(),
            net: Some(net_name.into()),
            zone_connect: None,
        });
        board.nets.push(NetDef {
            name: net_name.into(),
            width_mm: width_opt,
            clearance_mm: None,
            current: None,
            netclass: None,
            diffpair: None,
            role,
            pads: vec![
                PadRef {
                    component_path: "MCU.U1".into(),
                    component_ref: "U1".into(),
                    pad_number: pin.into(),
                    port_name: pin.into(),
                    etype: "passive".into(),
                },
                PadRef {
                    component_path: "CONN.J1".into(),
                    component_ref: "J1".into(),
                    pad_number: pin.into(),
                    port_name: pin.into(),
                    etype: "passive".into(),
                },
            ],
            zone_connect: None,
        });
    }

    // Place U1 intentionally OFF the 0.10 mm grid (`u = 10.03, v = 15.05`)!
    board.components.push(ComponentInstance {
        uuid: "u_mcu".into(),
        path: "MCU.U1".into(),
        module_name: "RP2350B".into(),
        refdes: "U1".into(),
        value: "RP2350B".into(),
        footprint_id: "FP:QFN80_SIDE".into(),
        mpn: None,
        dnp: false,
        properties: Default::default(),
        pads: u1_bindings,
        placement: Some(Placement::new(10.03, 15.05, 0.0, ComponentSide::Front)),
        constraint: PlacementConstraint::Locked,
        block_id: None,
        silk: None,
    });
    board.components.push(ComponentInstance {
        uuid: "u_conn".into(),
        path: "CONN.J1".into(),
        module_name: "Conn".into(),
        refdes: "J1".into(),
        value: "CONN".into(),
        footprint_id: "FP:HDR5".into(),
        mpn: None,
        dnp: false,
        properties: Default::default(),
        pads: j1_bindings,
        placement: Some(Placement::new(33.0, 15.0, 0.0, ComponentSide::Front)),
        constraint: PlacementConstraint::Locked,
        block_id: None,
        silk: None,
    });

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

    let rep = auto_route(&mut board, &AutoRouteConfig::default()).expect("auto_route offgrid QFN");
    assert_eq!(
        rep.status,
        RouteStatus::Complete,
        "expected all 5 nets routed on off-grid 0.40 mm QFN, got: {rep:#?}"
    );
    assert!(rep.unrouted.is_empty());

    // 1. Wide 0.80 mm PWR_3V3 net must neck down near the 0.40 mm QFN pad AND widen on its open trunk!
    let pwr_widths: Vec<f64> = board
        .tracks
        .iter()
        .filter(|t| t.net == "PWR_3V3")
        .map(|t| t.width_mm)
        .collect();
    assert!(
        pwr_widths.iter().any(|&w| w <= 0.21),
        "expected <= 0.20 mm neckdown segment on PWR_3V3, got widths {pwr_widths:?}"
    );
    assert!(
        pwr_widths.iter().any(|&w| w >= 0.60),
        "expected widened >= 0.60 mm trunk segment on PWR_3V3, got widths {pwr_widths:?}"
    );

    // 2. Coupled USB_DP / USB_DM must have 0.00 mm uncoupled length outside 2.0 mm pad_escape!
    let dp_pads: Vec<Point2D> = board
        .world_pads()
        .into_iter()
        .filter(|p| p.net.as_deref() == Some("USB_DP"))
        .map(|p| p.center)
        .collect();
    let dp_segs: Vec<&TrackSegment> = board.tracks.iter().filter(|t| t.net == "USB_DP").collect();
    let dm_segs: Vec<&TrackSegment> = board.tracks.iter().filter(|t| t.net == "USB_DM").collect();
    assert!(!dp_segs.is_empty() && !dm_segs.is_empty());

    for seg in &dp_segs {
        for t in [0.25, 0.50, 0.75] {
            let pt = seg.start.lerp(seg.end, t);
            if dp_pads.iter().any(|p| p.dist(pt) <= 2.0) {
                continue;
            }
            let min_edge_gap = dm_segs
                .iter()
                .filter(|s| s.layer == seg.layer)
                .map(|s| {
                    point_to_segment_distance(pt, s.start, s.end)
                        - 0.5 * (seg.width_mm + s.width_mm)
                })
                .fold(f64::INFINITY, f64::min);
            assert!(
                (0.149..=0.551).contains(&min_edge_gap),
                "coupled USB_DP sample at {pt:?} had out-of-range edge gap {min_edge_gap} mm"
            );
        }
    }
}

/// Minimum copper edge gap between a routed track and a (rectangular) world pad.
fn track_to_pad_gap(t: &kinection_model::TrackSegment, pad: &kinection_model::WorldPad) -> f64 {
    use kinection_model::geom::{point_in_polygon, segment_to_segment_distance};
    let poly = pad.polygon();
    let mut d = f64::INFINITY;
    for i in 0..poly.len() {
        d = d.min(segment_to_segment_distance(
            t.start,
            t.end,
            poly[i],
            poly[(i + 1) % poly.len()],
        ));
    }
    if point_in_polygon(t.start, &poly) || point_in_polygon(t.end, &poly) {
        d = 0.0;
    }
    d - t.width_mm * 0.5
}

fn sot23_5_footprint() -> FootprintDef {
    // KiCad SOT-23-5: pads 1..3 on +ly row at 0.95 mm pitch, 4..5 on -ly row; 0.60 x 1.10 mm.
    let mut pads = Vec::new();
    for (num, lx, ly) in [
        ("1", -0.95, 1.10),
        ("2", 0.0, 1.10),
        ("3", 0.95, 1.10),
        ("4", 0.95, -1.10),
        ("5", -0.95, -1.10),
    ] {
        pads.push(PadDef {
            number: num.into(),
            kind: PadKind::Smd,
            shape: PadShape::RoundRect,
            local_x: lx,
            local_y: ly,
            local_angle_deg: 0.0,
            size_w: 0.60,
            size_h: 1.10,
            drill_mm: None,
            layers: vec!["F.Cu".into()],
        });
    }
    FootprintDef {
        footprint_id: "Package_TO_SOT_SMD:SOT-23-5".into(),
        pads,
        courtyards: vec![vec![(-2.05, -1.9), (2.05, -1.9), (2.05, 1.9), (-2.05, 1.9)]],
        silk_lines: Vec::new(),
        fab_lines: Vec::new(),
        raw_kicad_mod: None,
        ..Default::default()
    }
}

#[test]
fn test_wide_power_net_necks_down_into_sot23_pads_without_clearance_violation() {
    // Issue #4: 1.0 mm / 0.20 mm-clearance Power5V entering SOT-23-5 pads 1 and 3 next to GND pad 2.
    let mut board = BoardState::new(
        "sot23_power",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 30.0, 20.0);
    board
        .footprints
        .insert("Package_TO_SOT_SMD:SOT-23-5".into(), sot23_5_footprint());
    board.footprints.insert(
        "FP:HDR2".into(),
        make_row_footprint("FP:HDR2", 2, 2.54, false),
    );

    let u1_nets = [
        ("1", "V5_IN"),
        ("2", "GND"),
        ("3", "V5_IN"),
        ("4", "NC4"),
        ("5", "VOUT"),
    ];
    board.components.push(ComponentInstance {
        uuid: "u1".into(),
        path: "PWR.U1".into(),
        module_name: "LDO".into(),
        refdes: "U1".into(),
        value: "LDO".into(),
        footprint_id: "Package_TO_SOT_SMD:SOT-23-5".into(),
        mpn: None,
        dnp: false,
        properties: BTreeMap::new(),
        pads: u1_nets
            .iter()
            .map(|(p, n)| ComponentPadBinding {
                pad_number: (*p).into(),
                port_name: (*p).into(),
                etype: "passive".into(),
                net: Some((*n).into()),
                zone_connect: None,
            })
            .collect(),
        placement: Some(Placement::new(15.0, 12.0, 0.0, ComponentSide::Front)),
        constraint: PlacementConstraint::Locked,
        block_id: None,
        silk: None,
    });
    board.components.push(ComponentInstance {
        uuid: "j1".into(),
        path: "PWR.J1".into(),
        module_name: "Conn".into(),
        refdes: "J1".into(),
        value: "CONN".into(),
        footprint_id: "FP:HDR2".into(),
        mpn: None,
        dnp: false,
        properties: BTreeMap::new(),
        pads: vec![
            ComponentPadBinding {
                pad_number: "1".into(),
                port_name: "1".into(),
                etype: "passive".into(),
                net: Some("V5_IN".into()),
                zone_connect: None,
            },
            ComponentPadBinding {
                pad_number: "2".into(),
                port_name: "2".into(),
                etype: "passive".into(),
                net: Some("GND".into()),
                zone_connect: None,
            },
        ],
        placement: Some(Placement::new(15.0, 3.0, 0.0, ComponentSide::Front)),
        constraint: PlacementConstraint::Locked,
        block_id: None,
        silk: None,
    });
    let pref = |c: &str, r: &str, p: &str| PadRef {
        component_path: c.into(),
        component_ref: r.into(),
        pad_number: p.into(),
        port_name: p.into(),
        etype: "passive".into(),
    };
    board.nets.push(NetDef {
        name: "V5_IN".into(),
        width_mm: Some(1.0),
        clearance_mm: Some(0.20),
        current: None,
        netclass: None,
        diffpair: None,
        role: NetRole::Power,
        pads: vec![
            pref("PWR.U1", "U1", "1"),
            pref("PWR.U1", "U1", "3"),
            pref("PWR.J1", "J1", "1"),
        ],
        zone_connect: None,
    });
    for (name, pads) in [
        (
            "GND",
            vec![pref("PWR.U1", "U1", "2"), pref("PWR.J1", "J1", "2")],
        ),
        ("NC4", vec![pref("PWR.U1", "U1", "4")]),
        ("VOUT", vec![pref("PWR.U1", "U1", "5")]),
    ] {
        board.nets.push(NetDef {
            name: name.into(),
            width_mm: None,
            clearance_mm: None,
            current: None,
            netclass: None,
            diffpair: None,
            role: if name == "GND" {
                NetRole::Pour
            } else {
                NetRole::Signal
            },
            pads,
            zone_connect: None,
        });
    }

    let cfg = AutoRouteConfig {
        net_patterns: vec!["V5_IN".into()],
        ..AutoRouteConfig::default()
    };
    let rep = auto_route(&mut board, &cfg).expect("route V5_IN");
    assert!(
        rep.routed.iter().any(|n| n == "V5_IN"),
        "V5_IN must route: {rep:#?}"
    );

    let pads = board.world_pads();
    let mut min_gap = f64::INFINITY;
    for t in board.tracks.iter().filter(|t| t.net == "V5_IN") {
        for p in pads.iter().filter(|p| p.net.as_deref() != Some("V5_IN")) {
            min_gap = min_gap.min(track_to_pad_gap(t, p));
        }
    }
    assert!(
        min_gap >= 0.20 - 1e-3,
        "V5_IN copper must keep its 0.20 mm netclass clearance to other-net pads, got {min_gap:.4} mm"
    );
    // Trunk should still be wide away from the SOT-23.
    assert!(board
        .tracks
        .iter()
        .any(|t| t.net == "V5_IN" && t.width_mm >= 0.95));
}

#[test]
fn test_high_fanout_net_routes_reachable_pads_and_names_sealed_pad() {
    // Issue #3: one sealed-off pad must not make a multi-pad power net all-or-nothing, and the
    // diagnostic must name that exact pad and its immediate blockers.
    let mut board = BoardState::new(
        "partial_power",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 40.0, 24.0);
    board.footprints.insert(
        "FP:HDR1".into(),
        make_row_footprint("FP:HDR1", 1, 2.54, false),
    );
    let positions = [
        ("P.J1", 5.0, 12.0),
        ("P.J2", 15.0, 12.0),
        ("P.J3", 25.0, 12.0),
        ("P.J4", 35.0, 12.0),
    ];
    let mut pads = Vec::new();
    for (path, u, v) in positions {
        board.components.push(ComponentInstance {
            uuid: path.into(),
            path: path.into(),
            module_name: "Conn".into(),
            refdes: path.trim_start_matches("P.").into(),
            value: "TP".into(),
            footprint_id: "FP:HDR1".into(),
            mpn: None,
            dnp: false,
            properties: BTreeMap::new(),
            pads: vec![ComponentPadBinding {
                pad_number: "1".into(),
                port_name: "1".into(),
                etype: "passive".into(),
                net: Some("V3_D".into()),
                zone_connect: None,
            }],
            placement: Some(Placement::new(u, v, 0.0, ComponentSide::Front)),
            constraint: PlacementConstraint::Locked,
            block_id: None,
            silk: None,
        });
        pads.push(PadRef {
            component_path: path.into(),
            component_ref: path.trim_start_matches("P.").into(),
            pad_number: "1".into(),
            port_name: "1".into(),
            etype: "passive".into(),
        });
    }
    board.nets.push(NetDef {
        name: "V3_D".into(),
        width_mm: None,
        clearance_mm: None,
        current: None,
        netclass: None,
        diffpair: None,
        role: NetRole::Power,
        pads,
        zone_connect: None,
    });
    // Seal P.J4 inside a box of four track/via keepouts.
    for (i, r) in [
        Rect2D::new(32.0, 9.0, 38.0, 9.6),
        Rect2D::new(32.0, 14.4, 38.0, 15.0),
        Rect2D::new(32.0, 9.0, 32.6, 15.0),
        Rect2D::new(37.4, 9.0, 38.0, 15.0),
    ]
    .into_iter()
    .enumerate()
    {
        board.keepouts.push(KeepoutZone {
            name: format!("cage{i}"),
            layers: vec!["*.Cu".into()],
            polygon: r.to_polygon(),
            forbid_footprints: false,
            forbid_tracks: true,
            forbid_vias: true,
            forbid_copperpour: false,
            router_only: false,
            allow_nets: Vec::new(),
        });
    }

    let rep = auto_route(
        &mut board,
        &AutoRouteConfig {
            net_patterns: vec!["V3_D".into()],
            ..AutoRouteConfig::default()
        },
    )
    .expect("auto_route");
    assert_eq!(rep.status, RouteStatus::Partial, "{rep:#?}");
    assert_eq!(rep.partial.len(), 1);
    let info = &rep.partial[0];
    assert_eq!(info.routed_clusters, 3);
    assert_eq!(info.total_clusters, 4);
    assert_eq!(info.unreachable_pads.len(), 1);
    assert_eq!(info.unreachable_pads[0].pad, "P.J4.1");
    assert!(info.unreachable_pads[0]
        .blocked_by
        .iter()
        .any(|b| b.starts_with("keepout cage")));

    // The three reachable pads are now connected with copper.
    let conn = board.net_connectivity("V3_D");
    assert_eq!(conn.pad_clusters.len(), 2, "J1..J3 merged, J4 isolated");
    let diag = rep
        .diagnostics
        .iter()
        .find(|d| d.code == codes::ROUTE_INFEASIBLE)
        .expect("route-infeasible diagnostic");
    assert!(diag.message.contains("P.J4.1"), "{}", diag.message);
    assert!(!diag.message.contains("P.J1.1"), "{}", diag.message);
    assert!(diag.location.is_some());
}

fn build_converging_bus_board() -> BoardState {
    let mut board = build_bus_board(8, 2);
    // Source: horizontal fine-pitch row (pins exit south); destination: vertical row far away,
    // so every net's shortest path converges onto the same diagonal.
    board.footprints.insert(
        "Test:SRC".into(),
        make_row_footprint("Test:SRC", 8, 0.65, false),
    );
    {
        let src = board.find_component_mut("U_SRC").unwrap();
        src.footprint_id = "Test:SRC".into();
        src.placement = Some(Placement::new(10.0, 24.0, 0.0, ComponentSide::Front));
    }
    board.find_component_mut("U_DST").unwrap().placement =
        Some(Placement::new(33.0, 7.0, 0.0, ComponentSide::Front));
    // Corridor: B.Cu transit band, F.Cu only near the two connectors (fanout boxes).
    let mut lc = BTreeMap::new();
    lc.insert("F.Cu".into(), -1.0);
    lc.insert("B.Cu".into(), 1.0);
    board.corridors.insert(
        "bus".into(),
        RoutingCorridor {
            name: "bus".into(),
            net_patterns: vec!["CHR[*]".into()],
            layer_costs: lc,
            via_cost: 12.0,
            regions: vec![
                LayerRegionCost {
                    layer: "F.Cu".into(),
                    rect: Rect2D::new(6.0, 19.0, 14.0, 26.0),
                    cost: 1.0,
                },
                LayerRegionCost {
                    layer: "F.Cu".into(),
                    rect: Rect2D::new(29.0, 2.0, 36.0, 12.0),
                    cost: 1.0,
                },
            ],
            via_regions: Vec::new(),
        },
    );

    board
}

#[test]
fn test_multi_net_bus_converges_without_detours_or_via_hopscotch() {
    // Issue #1: routing an 8-net planar bus at once must pack parallel lanes like sequential
    // routing does, instead of diverging into perimeter detours with stacked vias.
    let mut board = build_converging_bus_board();
    let t0 = std::time::Instant::now();
    let rep = auto_route(
        &mut board,
        &AutoRouteConfig {
            net_patterns: vec!["CHR[*]".into()],
            max_iters: 30,
            ..AutoRouteConfig::default()
        },
    )
    .expect("auto_route bus");
    let pads = board.world_pads();
    let mut stats = Vec::new();
    for i in 0..8 {
        let net = format!("CHR[{i}]");
        let conn = board.net_connectivity(&net);
        let ends: Vec<Point2D> = pads
            .iter()
            .filter(|p| p.net.as_deref() == Some(net.as_str()))
            .map(|p| p.center)
            .collect();
        let direct = ends[0].dist(ends[1]);
        stats.push((
            net,
            conn.is_fully_routed(),
            conn.track_length_mm,
            conn.via_count,
            direct,
        ));
    }
    eprintln!(
        "bus stats: {stats:?}\nreport: {:?} elapsed {:?}",
        rep.status,
        t0.elapsed()
    );
    // Before #1/#2 this bus routed 3/8 nets with up to 6 vias; sequential one-by-one routing
    // reached 6/8. With pad-mouth lanes and seeded negotiation all 8 must route cleanly.
    let routed_count = stats.iter().filter(|s| s.1).count();
    assert_eq!(routed_count, 8, "only {routed_count}/8 routed: {rep:#?}");
    for (net, routed, len, vias, direct) in &stats {
        if !*routed {
            assert!(
                rep.timeout.contains(net) || rep.infeasible.contains(net),
                "{net} unrouted without classification"
            );
            continue;
        }
        assert!(*vias <= 2, "{net} used {vias} vias (via hopscotch)");
        assert!(
            *len <= direct * 2.0,
            "{net} detoured: {len:.1} mm vs direct {direct:.1} mm"
        );
    }
}

#[test]
fn test_fine_pitch_adjacent_pins_stay_routable_one_after_another() {
    // Issue #2: on a 0.40 mm QFN edge, routing one pin (with a bend / via near its mouth) used to
    // seal the adjacent pin, giving an alternating routed/blocked pattern.
    let mut board = BoardState::new(
        "qfn_edge",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 40.0, 30.0);
    let n = 7usize;
    let mut qfn_pads = Vec::new();
    for i in 0..n {
        qfn_pads.push(PadDef {
            number: (i + 1).to_string(),
            kind: PadKind::Smd,
            shape: PadShape::Rect,
            local_x: 4.8,
            local_y: (i as f64 - (n as f64 - 1.0) / 2.0) * 0.40,
            local_angle_deg: 0.0,
            size_w: 0.78,
            size_h: 0.22,
            drill_mm: None,
            layers: vec!["F.Cu".into()],
        });
    }
    board.footprints.insert(
        "FP:QFN_EDGE".into(),
        FootprintDef {
            footprint_id: "FP:QFN_EDGE".into(),
            pads: qfn_pads,
            courtyards: vec![vec![(-5.5, -5.5), (5.5, -5.5), (5.5, 5.5), (-5.5, 5.5)]],
            silk_lines: Vec::new(),
            fab_lines: Vec::new(),
            raw_kicad_mod: None,
            ..Default::default()
        },
    );
    board
        .footprints
        .insert("FP:HDR".into(), make_row_footprint("FP:HDR", n, 1.27, true));
    let mut u_pads = Vec::new();
    let mut j_pads = Vec::new();
    for i in 0..n {
        let net = format!("G[{i}]");
        for v in [&mut u_pads, &mut j_pads] {
            v.push(ComponentPadBinding {
                pad_number: (i + 1).to_string(),
                port_name: format!("P{i}"),
                etype: "bidirectional".into(),
                net: Some(net.clone()),
                zone_connect: None,
            });
        }
        board.nets.push(NetDef {
            name: net,
            width_mm: None,
            clearance_mm: None,
            current: None,
            netclass: None,
            diffpair: None,
            role: NetRole::Signal,
            pads: ["MCU.U1", "J1"]
                .iter()
                .map(|c| PadRef {
                    component_path: (*c).into(),
                    component_ref: (*c).into(),
                    pad_number: (i + 1).to_string(),
                    port_name: format!("P{i}"),
                    etype: "bidirectional".into(),
                })
                .collect(),
            zone_connect: None,
        });
    }
    // Place U1 slightly off the 0.10 mm grid with a tight F.Cu fanout box (3.0 mm past the QFN
    // pads) forcing vias near the QFN edge.
    for (path, fp, u, v, pads) in [
        ("MCU.U1", "FP:QFN_EDGE", 10.03, 15.05, u_pads),
        ("J1", "FP:HDR", 30.0, 22.0, j_pads),
    ] {
        board.components.push(ComponentInstance {
            uuid: path.into(),
            path: path.into(),
            module_name: "X".into(),
            refdes: path.into(),
            value: "X".into(),
            footprint_id: fp.into(),
            mpn: None,
            dnp: false,
            properties: BTreeMap::new(),
            pads,
            placement: Some(Placement::new(u, v, 0.0, ComponentSide::Front)),
            constraint: PlacementConstraint::Locked,
            block_id: None,
            silk: None,
        });
    }

    // Force a B.Cu transit corridor beyond a tight QFN fanout box AND route bottom-to-top toward
    // a North-East target so early nets would otherwise bend 45° or drop a via right across the
    // mouths of unrouted adjacent 0.40 mm pins (the exact alternating-blockage pattern in #2).
    let mut lc = BTreeMap::new();
    lc.insert("F.Cu".into(), -1.0);
    lc.insert("B.Cu".into(), 1.0);
    board.corridors.insert(
        "qfn_bus".into(),
        RoutingCorridor {
            name: "qfn_bus".into(),
            net_patterns: vec!["G[*]".into()],
            layer_costs: lc,
            via_cost: 8.0,
            regions: vec![
                LayerRegionCost {
                    layer: "F.Cu".into(),
                    rect: Rect2D::new(14.0, 10.0, 18.2, 20.0),
                    cost: 1.0,
                },
                LayerRegionCost {
                    layer: "F.Cu".into(),
                    rect: Rect2D::new(26.0, 15.0, 34.0, 29.0),
                    cost: 1.0,
                },
            ],
            via_regions: Vec::new(),
        },
    );

    // Route pin by pin in reverse (bottom-to-top toward a North-East header), the worst case
    // for adjacent-pin blockage!
    let mut failed = Vec::new();
    for i in (0..n).rev() {
        let net = format!("G[{i}]");
        auto_route(
            &mut board,
            &AutoRouteConfig {
                net_patterns: vec![net.clone()],
                max_iters: 8,
                ..AutoRouteConfig::default()
            },
        )
        .expect("auto_route");
        if !board.net_connectivity(&net).is_fully_routed() {
            failed.push(net);
        }
    }
    assert!(
        failed.is_empty(),
        "adjacent fine-pitch pins sealed off: {failed:?}"
    );

    // No via may sit inside the fine-pitch pad-mouth collar.
    let pads = board.world_pads();
    for via in &board.vias {
        for p in pads.iter().filter(|p| p.component_path == "MCU.U1") {
            let du = via.at.u - p.center.u;
            let dv = (via.at.v - p.center.v).abs();
            assert!(
                !(du > 0.39 && du < 0.39 + 1.2 && dv < 0.2),
                "via {:?} in the pad mouth of pin {}",
                via.at,
                p.pad_number
            );
        }
    }
}

#[test]
fn test_route_tune_meander_signal_integrity_skew_band_and_lock_warning() {
    // Issue #6: verify 45-degree-only chamfers (zero 90° corners), >= 3W opposing-leg gap,
    // skew_group tolerance band (untouched in-band net + --exact mode), multi-tooth low-aspect
    // spreading, and explicit warning when all candidate tracks are locked.
    use kinection_model::geom::segment_to_segment_distance;
    use kinection_model::Severity;

    let mut board = BoardState::new(
        "qspi_tune",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 44.0, 32.0);
    board
        .footprints
        .insert("FP:P1".into(), make_row_footprint("FP:P1", 1, 1.0, false));

    let specs = [
        ("QSPI_SD2", 26.0, 26.0, false),  // longest (~24.0 mm)
        ("QSPI_SD3", 20.0, 25.3, false),  // within 1.0 mm band (~23.3 mm) -> must NOT be meandered
        ("QSPI_SD1", 12.0, 22.0, false),  // short (~20.0 mm) -> tune into band with gentle waves
        ("QSPI_LOCKED", 4.0, 22.0, true), // locked -> must emit locked warning
    ];

    for (net, v, end_u, locked) in specs {
        let a_path = format!("{net}_A");
        let b_path = format!("{net}_B");
        for (path, u) in [(&a_path, 2.0), (&b_path, end_u)] {
            board.components.push(ComponentInstance {
                uuid: path.clone(),
                path: path.clone(),
                module_name: "TP".into(),
                refdes: path.clone(),
                value: "TP".into(),
                footprint_id: "FP:P1".into(),
                mpn: None,
                dnp: false,
                properties: BTreeMap::new(),
                pads: vec![ComponentPadBinding {
                    pad_number: "1".into(),
                    port_name: "1".into(),
                    etype: "passive".into(),
                    net: Some(net.into()),
                    zone_connect: None,
                }],
                placement: Some(Placement::new(u, v, 0.0, ComponentSide::Front)),
                constraint: PlacementConstraint::Locked,
                block_id: None,
                silk: None,
            });
        }
        board.nets.push(NetDef {
            name: net.into(),
            width_mm: Some(0.20),
            clearance_mm: Some(0.15),
            current: None,
            netclass: None,
            diffpair: None,
            role: NetRole::Signal,
            pads: vec![
                PadRef {
                    component_path: a_path.clone(),
                    component_ref: a_path,
                    pad_number: "1".into(),
                    port_name: "1".into(),
                    etype: "passive".into(),
                },
                PadRef {
                    component_path: b_path.clone(),
                    component_ref: b_path,
                    pad_number: "1".into(),
                    port_name: "1".into(),
                    etype: "passive".into(),
                },
            ],
            zone_connect: None,
        });
        add_manual_route(
            &mut board,
            &ManualRouteSpec {
                net: net.into(),
                layer: "F.Cu".into(),
                width_mm: Some(0.20),
                via_diameter_mm: None,
                via_drill_mm: None,
                waypoints: vec![Point2D::new(2.0, v), Point2D::new(end_u, v)],
                vias: Vec::new(),
                provenance: Provenance::Manual,
                locked,
            },
        )
        .unwrap();
    }

    board.rules.skew_groups.push(SkewGroupConstraint {
        name: "qspi_data".into(),
        nets: vec!["QSPI_SD2".into(), "QSPI_SD3".into(), "QSPI_SD1".into()],
        max_skew_mm: 1.0,
    });

    // 1. Default skew-band tune on qspi_data
    let rep = tune_lengths(
        &mut board,
        &TuneConfig {
            skew_group: Some("qspi_data".into()),
            max_amplitude_mm: 3.0,
            pitch_mm: 0.8,
            ..TuneConfig::default()
        },
    )
    .expect("tune qspi_data");

    assert!(
        rep.max_skew_after_mm <= 1.0,
        "skew exceeded 1.0 mm: {rep:#?}"
    );
    let sd3 = rep.entries.iter().find(|e| e.net == "QSPI_SD3").unwrap();
    assert!(
        (sd3.after_mm - sd3.before_mm).abs() < 1e-4,
        "in-band QSPI_SD3 should remain untouched: {sd3:?}"
    );
    let sd1 = rep.entries.iter().find(|e| e.net == "QSPI_SD1").unwrap();
    assert!(
        sd1.after_mm >= 23.0 && sd1.after_mm <= 23.7,
        "QSPI_SD1 should tune to mid-band (~23.5 mm), got {sd1:?}"
    );

    // Check geometry of tuned QSPI_SD1 tracks:
    let sd1_segs: Vec<&kinection_model::TrackSegment> = board
        .tracks
        .iter()
        .filter(|t| t.net == "QSPI_SD1")
        .collect();
    assert!(
        sd1_segs.len() >= 10,
        "expected multi-tooth low-aspect meander, got {} segments",
        sd1_segs.len()
    );
    // Max lateral protrusion must stay modest (not a single tall 3.0 mm hairpin)
    let max_dev = sd1_segs
        .iter()
        .flat_map(|s| [(s.start.v - 12.0).abs(), (s.end.v - 12.0).abs()])
        .fold(0.0_f64, f64::max);
    assert!(
        max_dev <= 1.6,
        "expected low-amplitude multi-tooth spread (<= 1.6 mm), got {max_dev:.3} mm"
    );

    // Zero 90-degree corners between any two touching segments
    for i in 0..sd1_segs.len() {
        for j in (i + 1)..sd1_segs.len() {
            let a = sd1_segs[i];
            let b = sd1_segs[j];
            let (va, vb) = if a.end.dist(b.start) < 1e-3 {
                (
                    (a.end.u - a.start.u, a.end.v - a.start.v),
                    (b.end.u - b.start.u, b.end.v - b.start.v),
                )
            } else if a.end.dist(b.end) < 1e-3 {
                (
                    (a.end.u - a.start.u, a.end.v - a.start.v),
                    (b.start.u - b.end.u, b.start.v - b.end.v),
                )
            } else if a.start.dist(b.start) < 1e-3 {
                (
                    (a.start.u - a.end.u, a.start.v - a.end.v),
                    (b.end.u - b.start.u, b.end.v - b.start.v),
                )
            } else if a.start.dist(b.end) < 1e-3 {
                (
                    (a.start.u - a.end.u, a.start.v - a.end.v),
                    (b.start.u - b.end.u, b.start.v - b.end.v),
                )
            } else {
                continue;
            };
            let la = va.0.hypot(va.1);
            let lb = vb.0.hypot(vb.1);
            if la > 1e-4 && lb > 1e-4 {
                let cos_turn = (va.0 * vb.0 + va.1 * vb.1) / (la * lb);
                assert!(
                    cos_turn >= 0.5,
                    "90-degree (or sharper) bend detected between {:?} and {:?} (cos={cos_turn:.3})",
                    a,
                    b
                );
            }
        }
    }

    // Opposing vertical legs must have >= 3W (0.60 mm) copper edge-to-edge gap
    for i in 0..sd1_segs.len() {
        for j in (i + 1)..sd1_segs.len() {
            let a = sd1_segs[i];
            let b = sd1_segs[j];
            let da = (a.end.u - a.start.u, a.end.v - a.start.v);
            let db = (b.end.u - b.start.u, b.end.v - b.start.v);
            let la = da.0.hypot(da.1);
            let lb = db.0.hypot(db.1);
            if la < 0.05 || lb < 0.05 {
                continue;
            }
            // Two vertical legs perpendicular to the horizontal trunk
            if da.0.abs() < 1e-3 && db.0.abs() < 1e-3 {
                let gap = segment_to_segment_distance(a.start, a.end, b.start, b.end) - 0.20;
                assert!(
                    gap >= 0.60 - 0.01,
                    "opposing meander legs violate 3W gap (0.60 mm): got {gap:.3} mm"
                );
            }
        }
    }

    // 2. --exact mode matches all nets tightly to longest net (~24.0 mm)
    let exact_rep = tune_lengths(
        &mut board,
        &TuneConfig {
            skew_group: Some("qspi_data".into()),
            max_amplitude_mm: 3.0,
            pitch_mm: 0.8,
            exact: true,
            ..TuneConfig::default()
        },
    )
    .expect("exact tune");
    assert!(
        exact_rep.max_skew_after_mm <= 0.02,
        "expected <= 0.02 mm skew in --exact mode, got {}",
        exact_rep.max_skew_after_mm
    );

    // 3. All-locked net emits explicit warning diagnostic
    let lock_rep = tune_lengths(
        &mut board,
        &TuneConfig {
            net_patterns: vec!["QSPI_LOCKED".into()],
            target_length_mm: Some(24.0),
            ..TuneConfig::default()
        },
    )
    .expect("locked tune");
    assert!(
        lock_rep
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Warning && d.message.contains("locked")),
        "expected warning explaining locked tracks, got {:?}",
        lock_rep.diagnostics
    );
}

#[test]
fn test_route_tune_falls_back_to_min_skew_floor_delta() {
    // Issue #13: when a constrained segment cannot fit the mid-band target bump
    // (longest - 0.5 * max_skew), retry with just the minimum delta needed to meet
    // max_skew_mm so a small 45-degree V-jog closes the residual skew deficit.
    let mut board = BoardState::new(
        "skew_fallback",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 30.0, 20.0);
    board
        .footprints
        .insert("FP:P1".into(), make_row_footprint("FP:P1", 1, 1.0, false));

    for (net, v, end_u) in [("SD2", 14.0, 15.15), ("SD0", 8.0, 14.12)] {
        let a_path = format!("{net}_A");
        let b_path = format!("{net}_B");
        for (path, u) in [(&a_path, 2.0), (&b_path, end_u)] {
            board.components.push(ComponentInstance {
                uuid: path.clone(),
                path: path.clone(),
                module_name: "TP".into(),
                refdes: path.clone(),
                value: "TP".into(),
                footprint_id: "FP:P1".into(),
                mpn: None,
                dnp: false,
                properties: BTreeMap::new(),
                pads: vec![ComponentPadBinding {
                    pad_number: "1".into(),
                    port_name: "1".into(),
                    etype: "passive".into(),
                    net: Some(net.into()),
                    zone_connect: None,
                }],
                placement: Some(Placement::new(u, v, 0.0, ComponentSide::Front)),
                constraint: PlacementConstraint::Locked,
                block_id: None,
                silk: None,
            });
        }
        board.nets.push(NetDef {
            name: net.into(),
            width_mm: Some(0.20),
            clearance_mm: Some(0.15),
            current: None,
            netclass: None,
            diffpair: None,
            role: NetRole::Signal,
            pads: vec![
                PadRef {
                    component_path: a_path.clone(),
                    component_ref: a_path,
                    pad_number: "1".into(),
                    port_name: "1".into(),
                    etype: "passive".into(),
                },
                PadRef {
                    component_path: b_path.clone(),
                    component_ref: b_path,
                    pad_number: "1".into(),
                    port_name: "1".into(),
                    etype: "passive".into(),
                },
            ],
            zone_connect: None,
        });
    }
    // SD2 = 13.15 mm; SD0 = 12.12 mm (1.03 mm shorter, 0.03 mm past max_skew_mm = 1.00 mm).
    // Leave only a 2.30 mm unlocked straight segment on SD0 with parallel blockers at ±0.55 mm
    // (0.20 mm wide + 0.15 mm clearance = 0.35 mm center-to-center, leaving 0.20 mm lateral room):
    // mid-band delta (0.53 mm, h ≈ 0.64 mm) cannot fit, while min-skew delta (~0.035 mm, h ≈ 0.042 mm) fits cleanly.
    add_manual_route(
        &mut board,
        &ManualRouteSpec {
            net: "SD2".into(),
            layer: "F.Cu".into(),
            width_mm: Some(0.20),
            via_diameter_mm: None,
            via_drill_mm: None,
            waypoints: vec![Point2D::new(2.0, 14.0), Point2D::new(15.15, 14.0)],
            vias: Vec::new(),
            provenance: Provenance::Manual,
            locked: false,
        },
    )
    .unwrap();
    add_manual_route(
        &mut board,
        &ManualRouteSpec {
            net: "SD0".into(),
            layer: "F.Cu".into(),
            width_mm: Some(0.20),
            via_diameter_mm: None,
            via_drill_mm: None,
            waypoints: vec![Point2D::new(2.0, 8.0), Point2D::new(11.82, 8.0)],
            vias: Vec::new(),
            provenance: Provenance::Manual,
            locked: true,
        },
    )
    .unwrap();
    add_manual_route(
        &mut board,
        &ManualRouteSpec {
            net: "SD0".into(),
            layer: "F.Cu".into(),
            width_mm: Some(0.20),
            via_diameter_mm: None,
            via_drill_mm: None,
            waypoints: vec![Point2D::new(11.82, 8.0), Point2D::new(14.12, 8.0)],
            vias: Vec::new(),
            provenance: Provenance::Manual,
            locked: false,
        },
    )
    .unwrap();
    for (idx, v) in [7.45, 8.55].into_iter().enumerate() {
        board.tracks.push(kinection_model::TrackSegment {
            id: format!("guard_{idx}"),
            net: format!("GUARD_{idx}"),
            layer: "F.Cu".into(),
            width_mm: 0.20,
            start: Point2D::new(11.0, v),
            end: Point2D::new(15.0, v),
            provenance: Provenance::Manual,
            locked: true,
        });
    }

    board.rules.skew_groups.push(SkewGroupConstraint {
        name: "qspi_data".into(),
        nets: vec!["SD2".into(), "SD0".into()],
        max_skew_mm: 1.0,
    });

    let rep = tune_lengths(
        &mut board,
        &TuneConfig {
            skew_group: Some("qspi_data".into()),
            max_amplitude_mm: 3.0,
            pitch_mm: 0.8,
            ..TuneConfig::default()
        },
    )
    .expect("tune fallback");
    assert!(
        rep.max_skew_after_mm <= 1.0,
        "expected fallback V-jog to close skew <= 1.0 mm, got {rep:#?}"
    );
    assert!(
        rep.diagnostics.is_empty(),
        "expected zero diagnostics after fallback tune, got {:?}",
        rep.diagnostics
    );
}

#[test]
fn test_autoroute_taps_into_existing_locked_manual_trunks() {
    // Issue #17: autorouting must treat locked manual trunks/spines on the routed net as
    // valid Steiner attachment targets, both when attached to a pad and when pre-laid as a
    // floating bus highway.
    let mut board = BoardState::new(
        "locked_trunk",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 40.0, 30.0);
    board
        .footprints
        .insert("FP:P1".into(), make_row_footprint("FP:P1", 1, 1.0, false));

    let add_pad = |board: &mut BoardState, path: &str, u: f64, v: f64, net: &str| {
        board.components.push(ComponentInstance {
            uuid: path.into(),
            path: path.into(),
            module_name: "TP".into(),
            refdes: path.into(),
            value: "TP".into(),
            footprint_id: "FP:P1".into(),
            mpn: None,
            dnp: false,
            properties: BTreeMap::new(),
            pads: vec![ComponentPadBinding {
                pad_number: "1".into(),
                port_name: "1".into(),
                etype: "passive".into(),
                net: Some(net.into()),
                zone_connect: None,
            }],
            placement: Some(Placement::new(u, v, 0.0, ComponentSide::Front)),
            constraint: PlacementConstraint::Locked,
            block_id: None,
            silk: None,
        });
    };

    // Net 1 ("V3_D"): pad A at (4, 15) has a locked 20 mm trunk reaching (24, 15).
    // Pad C at (24, 18) is only 3 mm from the trunk tip (vs ~20.2 mm from pad A!).
    add_pad(&mut board, "U_A", 4.0, 15.0, "V3_D");
    add_pad(&mut board, "U_C", 24.0, 18.0, "V3_D");
    board.nets.push(NetDef {
        name: "V3_D".into(),
        width_mm: Some(0.25),
        clearance_mm: Some(0.15),
        current: None,
        netclass: None,
        diffpair: None,
        role: NetRole::Power,
        pads: ["U_A", "U_C"]
            .into_iter()
            .map(|c| PadRef {
                component_path: c.into(),
                component_ref: c.into(),
                pad_number: "1".into(),
                port_name: "1".into(),
                etype: "passive".into(),
            })
            .collect(),
        zone_connect: None,
    });
    add_manual_route(
        &mut board,
        &ManualRouteSpec {
            net: "V3_D".into(),
            layer: "F.Cu".into(),
            width_mm: Some(0.25),
            via_diameter_mm: None,
            via_drill_mm: None,
            waypoints: vec![Point2D::new(4.0, 15.0), Point2D::new(24.0, 15.0)],
            vias: Vec::new(),
            provenance: Provenance::Manual,
            locked: true,
        },
    )
    .unwrap();

    // Net 2 ("BUS_A0"): floating locked B.Cu highway at v=6 from u=6..34; pads sit 2 mm above.
    add_pad(&mut board, "B_A", 6.0, 8.0, "BUS_A0");
    add_pad(&mut board, "B_B", 34.0, 8.0, "BUS_A0");
    board.nets.push(NetDef {
        name: "BUS_A0".into(),
        width_mm: Some(0.20),
        clearance_mm: Some(0.15),
        current: None,
        netclass: None,
        diffpair: None,
        role: NetRole::Signal,
        pads: ["B_A", "B_B"]
            .into_iter()
            .map(|c| PadRef {
                component_path: c.into(),
                component_ref: c.into(),
                pad_number: "1".into(),
                port_name: "1".into(),
                etype: "passive".into(),
            })
            .collect(),
        zone_connect: None,
    });
    board.tracks.push(kinection_model::TrackSegment {
        id: "bus_spine".into(),
        net: "BUS_A0".into(),
        layer: "B.Cu".into(),
        width_mm: 0.20,
        start: Point2D::new(6.0, 6.0),
        end: Point2D::new(34.0, 6.0),
        provenance: Provenance::Manual,
        locked: true,
    });

    let rep = auto_route(
        &mut board,
        &AutoRouteConfig {
            net_patterns: vec!["V3_D".into(), "BUS_A0".into()],
            ..AutoRouteConfig::default()
        },
    )
    .expect("auto_route locked trunks");
    assert_eq!(rep.status, RouteStatus::Complete, "report: {rep:#?}");
    assert!(board.net_connectivity("V3_D").is_fully_routed());
    assert!(board.net_connectivity("BUS_A0").is_fully_routed());

    let v3_auto_len: f64 = board
        .tracks
        .iter()
        .filter(|t| t.net == "V3_D" && t.provenance.is_auto())
        .map(kinection_model::TrackSegment::length_mm)
        .sum();
    assert!(
        v3_auto_len < 5.0,
        "expected V3_D to tap the locked trunk (~3 mm), not re-route from pad A; got {v3_auto_len:.2} mm"
    );

    let bus_auto_len: f64 = board
        .tracks
        .iter()
        .filter(|t| t.net == "BUS_A0" && t.provenance.is_auto())
        .map(kinection_model::TrackSegment::length_mm)
        .sum();
    assert!(
        bus_auto_len < 8.0,
        "expected BUS_A0 pads to tap the floating B.Cu spine (~4 mm total), got {bus_auto_len:.2} mm"
    );
}

#[test]
fn test_staggered_fanout_escapes_04mm_qfn_row_without_via_collisions() {
    // Issue #11: staggered fanout should escape every pin of a dense 0.40 mm QFN edge row
    // into staggered outward via rows respecting `via_pitch_mm` and clearance rules.
    let mut board = BoardState::new(
        "qfn_stagger",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 32.0, 30.0);

    let n = 8usize;
    let mut qfn_pads = Vec::new();
    let mut comp_pads = Vec::new();
    for i in 0..n {
        let net = format!("G[{i}]");
        qfn_pads.push(PadDef {
            number: (i + 1).to_string(),
            kind: PadKind::Smd,
            shape: PadShape::Rect,
            local_x: 4.8,
            local_y: (i as f64 - (n as f64 - 1.0) / 2.0) * 0.40,
            local_angle_deg: 0.0,
            size_w: 0.78,
            size_h: 0.22,
            drill_mm: None,
            layers: vec!["F.Cu".into()],
        });
        comp_pads.push(ComponentPadBinding {
            pad_number: (i + 1).to_string(),
            port_name: format!("P{i}"),
            etype: "bidirectional".into(),
            net: Some(net.clone()),
            zone_connect: None,
        });
        board.nets.push(NetDef {
            name: net,
            width_mm: None,
            clearance_mm: None,
            current: None,
            netclass: None,
            diffpair: None,
            role: NetRole::Signal,
            pads: vec![PadRef {
                component_path: "MCU.U_MCU".into(),
                component_ref: "U3".into(),
                pad_number: (i + 1).to_string(),
                port_name: format!("P{i}"),
                etype: "bidirectional".into(),
            }],
            zone_connect: None,
        });
    }
    board.footprints.insert(
        "FP:QFN_EDGE".into(),
        FootprintDef {
            footprint_id: "FP:QFN_EDGE".into(),
            pads: qfn_pads,
            courtyards: vec![vec![(-5.5, -5.5), (5.5, -5.5), (5.5, 5.5), (-5.5, 5.5)]],
            silk_lines: Vec::new(),
            fab_lines: Vec::new(),
            raw_kicad_mod: None,
            ..Default::default()
        },
    );
    board.components.push(ComponentInstance {
        uuid: "mcu".into(),
        path: "MCU.U_MCU".into(),
        module_name: "MCU".into(),
        refdes: "U3".into(),
        value: "RP2350B".into(),
        footprint_id: "FP:QFN_EDGE".into(),
        mpn: None,
        dnp: false,
        properties: BTreeMap::new(),
        pads: comp_pads,
        placement: Some(Placement::new(10.0, 15.0, 0.0, ComponentSide::Front)),
        constraint: PlacementConstraint::Locked,
        block_id: None,
        silk: None,
    });

    let rep = generate_fanout(
        &mut board,
        &FanoutConfig {
            component_patterns: vec!["MCU.U_MCU".into()],
            stagger: true,
            stub_width_mm: 0.20,
            via_pitch_mm: 0.85,
            ..FanoutConfig::default()
        },
    )
    .expect("staggered fanout");
    assert_eq!(rep.vias_created, n, "report: {rep:#?}");
    assert!(rep.unescaped_pads.is_empty(), "unescaped: {rep:#?}");

    // Every via pair must honor via_pitch_mm, and vias must span multiple staggered u rows.
    for i in 0..board.vias.len() {
        for j in (i + 1)..board.vias.len() {
            let d = board.vias[i].at.dist(board.vias[j].at);
            assert!(
                d >= 0.85 - 1e-4,
                "vias {:?} and {:?} too close ({d:.3} mm)",
                board.vias[i].at,
                board.vias[j].at
            );
        }
    }
    let mut u_vals: Vec<i32> = board
        .vias
        .iter()
        .map(|v| (v.at.u * 10.0).round() as i32)
        .collect();
    u_vals.sort_unstable();
    u_vals.dedup();
    assert!(
        u_vals.len() >= 2,
        "expected vias staggered across multiple outward rows, got u={u_vals:?}"
    );
}

#[test]
fn test_keepout_allow_nets_exempts_protected_net_and_blocks_others() {
    // Issue #16: a keepout with `allow_nets` must block unrelated nets while allowing the
    // protected circuit's own nets to route cleanly through the guarded area.
    let mut board = BoardState::new(
        "ko_allow",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 24.0, 20.0);
    board
        .footprints
        .insert("FP:P1".into(), make_row_footprint("FP:P1", 1, 1.0, false));

    for (net, v) in [("MCU.XIN", 10.0), ("OTHER", 10.0)] {
        let u0 = if net == "MCU.XIN" { 3.0 } else { 4.0 };
        let u1 = if net == "MCU.XIN" { 21.0 } else { 20.0 };
        let v0 = if net == "MCU.XIN" { v } else { 12.0 };
        for (suffix, u) in [("A", u0), ("B", u1)] {
            let path = format!("{net}_{suffix}");
            board.components.push(ComponentInstance {
                uuid: path.clone(),
                path: path.clone(),
                module_name: "TP".into(),
                refdes: path.clone(),
                value: "TP".into(),
                footprint_id: "FP:P1".into(),
                mpn: None,
                dnp: false,
                properties: BTreeMap::new(),
                pads: vec![ComponentPadBinding {
                    pad_number: "1".into(),
                    port_name: "1".into(),
                    etype: "passive".into(),
                    net: Some(net.into()),
                    zone_connect: None,
                }],
                placement: Some(Placement::new(u, v0, 0.0, ComponentSide::Front)),
                constraint: PlacementConstraint::Locked,
                block_id: None,
                silk: None,
            });
        }
        board.nets.push(NetDef {
            name: net.into(),
            width_mm: Some(0.20),
            clearance_mm: Some(0.15),
            current: None,
            netclass: None,
            diffpair: None,
            role: NetRole::Signal,
            pads: ["A", "B"]
                .into_iter()
                .map(|s| PadRef {
                    component_path: format!("{net}_{s}"),
                    component_ref: format!("{net}_{s}"),
                    pad_number: "1".into(),
                    port_name: "1".into(),
                    etype: "passive".into(),
                })
                .collect(),
            zone_connect: None,
        });
    }

    // Wall spanning full board height forcing any net crossing u=11..13 through the keepout.
    board.keepouts.push(KeepoutZone {
        name: "xo_guard".into(),
        layers: vec!["*.Cu".into()],
        polygon: Rect2D::new(11.0, 0.0, 13.0, 20.0).to_polygon(),
        forbid_footprints: false,
        forbid_tracks: true,
        forbid_vias: true,
        forbid_copperpour: false,
        router_only: false,
        allow_nets: vec!["MCU.*".into()],
    });
    assert!(board.keepouts[0].omits_kicad_export());

    let rep = auto_route(
        &mut board,
        &AutoRouteConfig {
            net_patterns: vec!["MCU.XIN".into(), "OTHER".into()],
            ..AutoRouteConfig::default()
        },
    )
    .expect("auto_route allow_nets");
    assert!(rep.routed.contains(&"MCU.XIN".to_string()), "rep: {rep:#?}");
    assert!(
        rep.infeasible.contains(&"OTHER".to_string()),
        "rep: {rep:#?}"
    );
}

#[test]
fn test_multilayer_twin_via_diffpair_and_zero_90deg_bends() {
    use kinection_model::geom::point_to_segment_distance;
    use kinection_model::DiffPairConstraint;

    let mut board = BoardState::new(
        "twin_via_dp_and_chamfer",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 42.0, 30.0);
    board.footprints.insert(
        "FP:PAIR2".into(),
        make_row_footprint("FP:PAIR2", 2, 0.80, true),
    );
    board.footprints.insert(
        "FP:SIG2".into(),
        make_row_footprint("FP:SIG2", 2, 1.00, true),
    );

    let add_comp = |board: &mut BoardState, path: &str, fp: &str, u: f64, v: f64, nets: &[&str]| {
        let pads = nets
            .iter()
            .enumerate()
            .map(|(i, n)| ComponentPadBinding {
                pad_number: (i + 1).to_string(),
                port_name: format!("P{}", i + 1),
                etype: "bidirectional".into(),
                net: Some((*n).into()),
                zone_connect: None,
            })
            .collect();
        board.components.push(ComponentInstance {
            uuid: path.into(),
            path: path.into(),
            module_name: "IO".into(),
            refdes: path.into(),
            value: "IO".into(),
            footprint_id: fp.into(),
            mpn: None,
            dnp: false,
            properties: BTreeMap::new(),
            pads,
            placement: Some(Placement::new(u, v, 0.0, ComponentSide::Front)),
            constraint: PlacementConstraint::Locked,
            block_id: None,
            silk: None,
        });
    };

    add_comp(&mut board, "U_TX", "FP:PAIR2", 8.0, 11.0, &["DP_P", "DP_N"]);
    add_comp(
        &mut board,
        "U_RX",
        "FP:PAIR2",
        34.0,
        18.0,
        &["DP_P", "DP_N"],
    );
    add_comp(
        &mut board,
        "U_SA",
        "FP:SIG2",
        8.0,
        22.0,
        &["CLK_0", "CLK_1"],
    );
    add_comp(
        &mut board,
        "U_SB",
        "FP:SIG2",
        34.0,
        7.0,
        &["CLK_0", "CLK_1"],
    );

    for (idx, (net, ca, cb)) in [
        ("DP_P", "U_TX", "U_RX"),
        ("DP_N", "U_TX", "U_RX"),
        ("CLK_0", "U_SA", "U_SB"),
        ("CLK_1", "U_SA", "U_SB"),
    ]
    .into_iter()
    .enumerate()
    {
        let pin = ((idx % 2) + 1).to_string();
        board.nets.push(NetDef {
            name: net.into(),
            width_mm: Some(0.20),
            clearance_mm: Some(0.15),
            current: None,
            netclass: None,
            diffpair: None,
            role: NetRole::Signal,
            pads: [ca, cb]
                .into_iter()
                .map(|c| PadRef {
                    component_path: c.into(),
                    component_ref: c.into(),
                    pad_number: pin.clone(),
                    port_name: pin.clone(),
                    etype: "bidirectional".into(),
                })
                .collect(),
            zone_connect: None,
        });
    }

    // Full-height F.Cu keepout barrier at u=19..23 forcing the coupled differential pair (and
    // CLK_0/CLK_1) to transition across B.Cu via symmetric twin vias!
    board.keepouts.push(KeepoutZone {
        name: "fcu_wall".into(),
        layers: vec!["F.Cu".into()],
        polygon: Rect2D::new(19.0, 0.0, 23.0, 30.0).to_polygon(),
        forbid_footprints: false,
        forbid_tracks: true,
        forbid_vias: false,
        forbid_copperpour: false,
        router_only: true,
        allow_nets: Vec::new(),
    });

    board.rules.diffpairs.push(DiffPairConstraint {
        name: "LINK_DP".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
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

    let rep = auto_route(&mut board, &AutoRouteConfig::default()).expect("auto_route twin via dp");
    assert_eq!(rep.status, RouteStatus::Complete, "rep: {rep:#?}");

    // 1. Verify symmetric twin-via multi-layer differential pair transition!
    let dp_p_vias: Vec<Point2D> = board
        .vias
        .iter()
        .filter(|v| v.net == "DP_P")
        .map(|v| v.at)
        .collect();
    let dp_n_vias: Vec<Point2D> = board
        .vias
        .iter()
        .filter(|v| v.net == "DP_N")
        .map(|v| v.at)
        .collect();
    assert!(
        dp_p_vias.len() >= 2 && dp_p_vias.len() == dp_n_vias.len(),
        "expected symmetric twin vias on DP_P/DP_N, got P={dp_p_vias:?}, N={dp_n_vias:?}"
    );
    for pv in &dp_p_vias {
        let min_twin_dist = dp_n_vias
            .iter()
            .map(|nv| pv.dist(*nv))
            .fold(f64::INFINITY, f64::min);
        assert!(
            min_twin_dist <= 1.25,
            "DP_P via at {pv:?} lacked nearby twin DP_N via (closest {min_twin_dist:.3} mm)"
        );
    }

    // Verify B.Cu coupled segments stay coupled across the F.Cu barrier!
    let bcu_p: Vec<_> = board
        .tracks
        .iter()
        .filter(|t| t.net == "DP_P" && t.layer == "B.Cu")
        .collect();
    let bcu_n: Vec<_> = board
        .tracks
        .iter()
        .filter(|t| t.net == "DP_N" && t.layer == "B.Cu")
        .collect();
    assert!(!bcu_p.is_empty() && !bcu_n.is_empty());
    for seg in &bcu_p {
        let mid = seg.start.lerp(seg.end, 0.5);
        if dp_p_vias.iter().any(|v| v.dist(mid) <= 1.2) {
            continue;
        }
        let gap = bcu_n
            .iter()
            .map(|s| {
                point_to_segment_distance(mid, s.start, s.end) - 0.5 * (seg.width_mm + s.width_mm)
            })
            .fold(f64::INFINITY, f64::min);
        assert!(
            (0.149..=0.551).contains(&gap),
            "B.Cu DP_P sample at {mid:?} had out-of-range gap {gap:.3} mm"
        );
    }

    // 2. Verify zero 90-degree corners on auto-routed signal tracks (`CLK_0`, `CLK_1`)!
    for net in ["CLK_0", "CLK_1"] {
        let segs: Vec<_> = board.tracks.iter().filter(|t| t.net == net).collect();
        for i in 0..segs.len() {
            for j in (i + 1)..segs.len() {
                if segs[i].layer != segs[j].layer {
                    continue;
                }
                let shared = if segs[i].end.dist(segs[j].start) < 1e-3 {
                    Some((segs[i].start, segs[i].end, segs[j].end))
                } else if segs[j].end.dist(segs[i].start) < 1e-3 {
                    Some((segs[j].start, segs[j].end, segs[i].end))
                } else if segs[i].start.dist(segs[j].start) < 1e-3 {
                    Some((segs[i].end, segs[i].start, segs[j].end))
                } else if segs[i].end.dist(segs[j].end) < 1e-3 {
                    Some((segs[i].start, segs[i].end, segs[j].start))
                } else {
                    None
                };
                if let Some((a, b, c)) = shared {
                    let l1 = a.dist(b);
                    let l2 = b.dist(c);
                    if l1 > 0.25 && l2 > 0.25 {
                        let d1 = ((b.u - a.u) / l1, (b.v - a.v) / l1);
                        let d2 = ((c.u - b.u) / l2, (c.v - b.v) / l2);
                        let dot = d1.0 * d2.0 + d1.1 * d2.1;
                        assert!(
                            dot.abs() > 0.15,
                            "found unchamfered 90-degree bend on {net} at {b:?} ({a:?} -> {b:?} -> {c:?}, dot={dot:.3})"
                        );
                    }
                }
            }
        }
    }
}
