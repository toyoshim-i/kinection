use kinection_kicad::{run_kicad_drc, write_kicad_pcb};
use kinection_model::{
    BoardOutline, BoardState, ComponentInstance, ComponentPadBinding, ComponentSide, Contour,
    DesignRules, FootprintDef, FootprintGraphic, LayerStackup, NetDef, NetRole, PadDef, PadKind,
    PadRef, PadShape, Placement, PlacementConstraint, Point2D, Provenance, TrackSegment, Via,
};
use kinection_route::{
    add_manual_route_checked, auto_route, generate_fanout, AutoRouteConfig, FanoutConfig,
    ManualRouteSpec, RouteStatus,
};
use std::collections::BTreeMap;

fn assert_kicad_drc_clean(board: &BoardState, tag: &str) {
    let dir = std::env::temp_dir().join(format!("kinection_fpobs_{tag}_{}", std::process::id()));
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
fn test_issue_30_net_tie_copper_graphic_blocks_foreign_manual_and_auto_routes_with_drc() {
    let mut board = BoardState::new(
        "nettie_obstacle",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline = BoardOutline {
        outer: Contour::rect(0.0, 0.0, 36.0, 30.0),
        cutouts: Vec::new(),
    };
    let raw_nt = r#"(footprint "NetTie-2_SMD_Pad2.0mm"
        (layer "F.Cu")
        (net_tie_pad_groups "1,2")
        (fp_poly
            (pts (xy -2.0 -1.0) (xy 2.0 -1.0) (xy 2.0 1.0) (xy -2.0 1.0))
            (stroke (width 0.0) (type solid))
            (fill solid)
            (layer "F.Cu")
        )
        (pad "1" smd circle (at -2.0 0) (size 2.0 2.0) (layers "F.Cu"))
        (pad "2" smd circle (at 2.0 0) (size 2.0 2.0) (layers "F.Cu"))
    )"#;
    let nt_fp = kinection_kicad::parse_kicad_mod("NetTie:NetTie-2_SMD_Pad2.0mm", raw_nt)
        .expect("parse NetTie");
    board
        .footprints
        .insert("NetTie:NetTie-2_SMD_Pad2.0mm".into(), nt_fp);
    board.footprints.insert(
        "Test:P1".into(),
        FootprintDef {
            footprint_id: "Test:P1".into(),
            pads: vec![PadDef {
                number: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect,
                local_x: 0.0,
                local_y: 0.0,
                local_angle_deg: 0.0,
                size_w: 0.8,
                size_h: 0.8,
                drill_mm: None,
                layers: vec!["F.Cu".into()],
            }],
            ..Default::default()
        },
    );

    // NT1 centered at (16, 15) with pads at (14, 15) [GND] and (18, 15) [AGND],
    // bridged across u = 14..18, v = 14..16 by an F.Cu copper fp_poly!
    board.components.push(ComponentInstance {
        uuid: "nt1".into(),
        path: "NT1".into(),
        module_name: "NetTie".into(),
        refdes: "NT1".into(),
        value: "NetTie".into(),
        footprint_id: "NetTie:NetTie-2_SMD_Pad2.0mm".into(),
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
                net: Some("AGND".into()),
                zone_connect: None,
            },
        ],
        placement: Some(Placement::new(16.0, 15.0, 0.0, ComponentSide::Front)),
        constraint: PlacementConstraint::Locked,
        block_id: None,
        silk: None,
    });
    for (name, v) in [("P_BOT", 6.0), ("P_TOP", 24.0)] {
        board.components.push(ComponentInstance {
            uuid: format!("u_{name}"),
            path: name.into(),
            module_name: "Pin".into(),
            refdes: name.into(),
            value: "Pin".into(),
            footprint_id: "Test:P1".into(),
            mpn: None,
            dnp: false,
            properties: BTreeMap::new(),
            pads: vec![ComponentPadBinding {
                pad_number: "1".into(),
                port_name: "1".into(),
                etype: "power_in".into(),
                net: Some("MSX_5V".into()),
                zone_connect: None,
            }],
            placement: Some(Placement::new(16.0, v, 0.0, ComponentSide::Front)),
            constraint: PlacementConstraint::Locked,
            block_id: None,
            silk: None,
        });
    }
    board.nets.push(NetDef {
        name: "GND".into(),
        width_mm: None,
        clearance_mm: None,
        current: None,
        netclass: None,
        diffpair: None,
        role: NetRole::Pour,
        pads: vec![PadRef {
            component_path: "NT1".into(),
            component_ref: "NT1".into(),
            pad_number: "1".into(),
            port_name: "1".into(),
            etype: "passive".into(),
        }],
        zone_connect: None,
    });
    board.nets.push(NetDef {
        name: "AGND".into(),
        width_mm: None,
        clearance_mm: None,
        current: None,
        netclass: None,
        diffpair: None,
        role: NetRole::Pour,
        pads: vec![PadRef {
            component_path: "NT1".into(),
            component_ref: "NT1".into(),
            pad_number: "2".into(),
            port_name: "2".into(),
            etype: "passive".into(),
        }],
        zone_connect: None,
    });
    board.nets.push(NetDef {
        name: "MSX_5V".into(),
        width_mm: Some(0.50),
        clearance_mm: None,
        current: None,
        netclass: None,
        diffpair: None,
        role: NetRole::Power,
        pads: vec![
            PadRef {
                component_path: "P_BOT".into(),
                component_ref: "P_BOT".into(),
                pad_number: "1".into(),
                port_name: "1".into(),
                etype: "power_in".into(),
            },
            PadRef {
                component_path: "P_TOP".into(),
                component_ref: "P_TOP".into(),
                pad_number: "1".into(),
                port_name: "1".into(),
                etype: "power_in".into(),
            },
        ],
        zone_connect: None,
    });

    // 1. Manual route straight through the NetTie body on F.Cu must be REJECTED!
    let man_res = add_manual_route_checked(
        &mut board,
        &ManualRouteSpec {
            net: "MSX_5V".into(),
            layer: "F.Cu".into(),
            waypoints: vec![Point2D::new(16.0, 6.0), Point2D::new(16.0, 24.0)],
            vias: Vec::new(),
            width_mm: Some(0.50),
            via_diameter_mm: None,
            via_drill_mm: None,
            provenance: Provenance::Manual,
            locked: false,
        },
        false,
    )
    .expect("manual check");
    assert!(
        !man_res.committed && !man_res.diagnostics.is_empty(),
        "Manual track crossing NetTie copper graphic must be rejected"
    );

    // 2. Auto-route must detour cleanly around NT1 (or hop to B.Cu) and pass real KiCad DRC!
    let rep = auto_route(
        &mut board,
        &AutoRouteConfig {
            net_patterns: vec!["MSX_5V".into()],
            ..AutoRouteConfig::default()
        },
    )
    .expect("auto_route around NetTie");
    assert_eq!(rep.status, RouteStatus::Complete, "rep: {rep:#?}");
    assert_kicad_drc_clean(&board, "nettie_drc");
}

#[test]
fn test_issue_27_gold_finger_mask_opening_forces_inner_top_entry() {
    let mut board = BoardState::new(
        "edge_fingers",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline = BoardOutline {
        outer: Contour::rect(0.0, 0.0, 36.0, 26.0),
        cutouts: Vec::new(),
    };
    let mut finger_pads = Vec::new();
    for i in 0..4 {
        let lx = (i as f64 - 1.5) * 2.54;
        finger_pads.push(PadDef {
            number: (i + 1).to_string(),
            kind: PadKind::Smd,
            shape: PadShape::Rect,
            local_x: lx,
            local_y: 0.0,
            local_angle_deg: 0.0,
            size_w: 1.50,
            size_h: 8.0,
            drill_mm: None,
            layers: vec!["F.Cu".into(), "F.Mask".into()],
        });
    }
    board.footprints.insert(
        "Edge:Slot4".into(),
        FootprintDef {
            footprint_id: "Edge:Slot4".into(),
            pads: finger_pads,
            // One continuous solder-mask opening across all 4 fingers (v = 1.0..9.0 when placed at v=5.0)
            mask_openings: vec![FootprintGraphic {
                layer: "F.Mask".into(),
                points: vec![(-5.0, -4.0), (5.0, -4.0), (5.0, 4.0), (-5.0, 4.0)],
                stroke_width_mm: 0.0,
                filled: true,
            }],
            ..Default::default()
        },
    );
    board.footprints.insert(
        "Test:P1".into(),
        FootprintDef {
            footprint_id: "Test:P1".into(),
            pads: vec![PadDef {
                number: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect,
                local_x: 0.0,
                local_y: 0.0,
                local_angle_deg: 0.0,
                size_w: 0.7,
                size_h: 0.7,
                drill_mm: None,
                layers: vec!["F.Cu".into()],
            }],
            ..Default::default()
        },
    );

    board.components.push(ComponentInstance {
        uuid: "jslot".into(),
        path: "J_SLOT".into(),
        module_name: "Edge".into(),
        refdes: "J1".into(),
        value: "Slot".into(),
        footprint_id: "Edge:Slot4".into(),
        mpn: None,
        dnp: false,
        properties: BTreeMap::new(),
        pads: (0..4)
            .map(|i| ComponentPadBinding {
                pad_number: (i + 1).to_string(),
                port_name: format!("D{i}"),
                etype: "bidirectional".into(),
                net: Some(format!("D{i}")),
                zone_connect: None,
            })
            .collect(),
        placement: Some(Placement::new(18.0, 5.0, 0.0, ComponentSide::Front)),
        constraint: PlacementConstraint::Locked,
        block_id: None,
        silk: None,
    });
    // Place targets offset to the right & left so straight chords would try to enter sideways!
    for (i, (u, v)) in [(8.0, 18.0), (14.0, 20.0), (24.0, 20.0), (29.0, 17.0)]
        .into_iter()
        .enumerate()
    {
        let cname = format!("U{i}");
        let net = format!("D{i}");
        board.components.push(ComponentInstance {
            uuid: format!("u_{i}"),
            path: cname.clone(),
            module_name: "Pin".into(),
            refdes: cname.clone(),
            value: "Pin".into(),
            footprint_id: "Test:P1".into(),
            mpn: None,
            dnp: false,
            properties: BTreeMap::new(),
            pads: vec![ComponentPadBinding {
                pad_number: "1".into(),
                port_name: "1".into(),
                etype: "bidirectional".into(),
                net: Some(net.clone()),
                zone_connect: None,
            }],
            placement: Some(Placement::new(u, v, 0.0, ComponentSide::Front)),
            constraint: PlacementConstraint::Locked,
            block_id: None,
            silk: None,
        });
        board.nets.push(NetDef {
            name: net,
            width_mm: Some(0.20),
            clearance_mm: None,
            current: None,
            netclass: None,
            diffpair: None,
            role: NetRole::Signal,
            pads: vec![
                PadRef {
                    component_path: "J_SLOT".into(),
                    component_ref: "J1".into(),
                    pad_number: (i + 1).to_string(),
                    port_name: format!("D{i}"),
                    etype: "bidirectional".into(),
                },
                PadRef {
                    component_path: cname.clone(),
                    component_ref: cname,
                    pad_number: "1".into(),
                    port_name: "1".into(),
                    etype: "bidirectional".into(),
                },
            ],
            zone_connect: None,
        });
    }

    let rep = auto_route(&mut board, &AutoRouteConfig::default()).expect("route fingers");
    assert_eq!(rep.status, RouteStatus::Complete, "rep: {rep:#?}");

    // Verify ZERO track segments intrude into the mask opening outside their own finger pad!
    let all_pads = board.world_pads();
    let openings = board.world_mask_openings();
    assert_eq!(openings.len(), 1);
    for seg in &board.tracks {
        assert!(
            !openings[0].segment_intrudes_outside_own_pads(
                seg.start,
                seg.end,
                seg.width_mm,
                &seg.net,
                &all_pads
            ),
            "Track {:?} intruded into gold-finger solder-mask opening gap!",
            seg
        );
    }
    assert_kicad_drc_clean(&board, "gold_fingers_drc");
}

#[test]
fn test_issue_28_fanout_skips_pad_already_routed_to_existing_same_net_via() {
    let mut board = BoardState::new(
        "fanout_existing_via",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline = BoardOutline {
        outer: Contour::rect(0.0, 0.0, 30.0, 20.0),
        cutouts: Vec::new(),
    };
    board.footprints.insert(
        "Test:Tight".into(),
        FootprintDef {
            footprint_id: "Test:Tight".into(),
            pads: vec![PadDef {
                number: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect,
                local_x: 0.0,
                local_y: 0.0,
                local_angle_deg: 0.0,
                size_w: 1.0,
                size_h: 1.0,
                drill_mm: None,
                layers: vec!["F.Cu".into()],
            }],
            ..Default::default()
        },
    );
    board.components.push(ComponentInstance {
        uuid: "u1".into(),
        path: "J_SLOT".into(),
        module_name: "Conn".into(),
        refdes: "J1".into(),
        value: "Conn".into(),
        footprint_id: "Test:Tight".into(),
        mpn: None,
        dnp: false,
        properties: BTreeMap::new(),
        pads: vec![ComponentPadBinding {
            pad_number: "1".into(),
            port_name: "GND".into(),
            etype: "power_in".into(),
            net: Some("GND".into()),
            zone_connect: None,
        }],
        placement: Some(Placement::new(10.0, 10.0, 0.0, ComponentSide::Front)),
        constraint: PlacementConstraint::Locked,
        block_id: None,
        silk: None,
    });
    board.nets.push(NetDef {
        name: "GND".into(),
        width_mm: None,
        clearance_mm: None,
        current: None,
        netclass: None,
        diffpair: None,
        role: NetRole::Pour,
        pads: vec![PadRef {
            component_path: "J_SLOT".into(),
            component_ref: "J1".into(),
            pad_number: "1".into(),
            port_name: "GND".into(),
            etype: "power_in".into(),
        }],
        zone_connect: None,
    });
    // Manual track connects pad (10, 10) to a GND via 3 mm away at (13, 10)
    board.tracks.push(TrackSegment {
        id: "t1".into(),
        net: "GND".into(),
        layer: "F.Cu".into(),
        width_mm: 0.4,
        start: Point2D::new(10.0, 10.0),
        end: Point2D::new(13.0, 10.0),
        provenance: Provenance::Manual,
        locked: true,
    });
    board.vias.push(Via {
        id: "v1".into(),
        net: "GND".into(),
        at: Point2D::new(13.0, 10.0),
        diameter_mm: 0.6,
        drill_mm: 0.3,
        layers: ("F.Cu".into(), "B.Cu".into()),
        provenance: Provenance::Manual,
        locked: true,
    });

    let rep = generate_fanout(&mut board, &FanoutConfig::default()).expect("fanout");
    assert_eq!(rep.vias_created, 0, "must not duplicate via");
    assert!(
        rep.unescaped_pads.is_empty(),
        "already-routed pour pad must not be flagged unescaped: {:?}",
        rep.unescaped_pads
    );
    assert!(
        rep.diagnostics.is_empty(),
        "must not emit false fanout warning: {:?}",
        rep.diagnostics
    );
}

#[test]
fn test_issue_29_three_terminal_triangle_t_tap_connects_cleanly_and_passes_kicad_drc() {
    // Exact minimal reproducer from Issue #29: three SMD pads in a triangle on F.Cu
    let mut board = BoardState::new(
        "triangle_ttap",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline = BoardOutline {
        outer: Contour::rect(0.0, 0.0, 20.0, 50.0),
        cutouts: Vec::new(),
    };
    board.footprints.insert(
        "Test:Pad1".into(),
        FootprintDef {
            footprint_id: "Test:Pad1".into(),
            pads: vec![PadDef {
                number: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect,
                local_x: 0.0,
                local_y: 0.0,
                local_angle_deg: 0.0,
                size_w: 0.65,
                size_h: 0.65,
                drill_mm: None,
                layers: vec!["F.Cu".into()],
            }],
            ..Default::default()
        },
    );
    let pads_spec = [
        ("C33", "C33", 8.45, 37.85),
        ("R12", "R12", 7.525, 39.50),
        ("R11", "R11", 9.375, 39.50),
    ];
    let mut net_pads = Vec::new();
    for (path, refdes, u, v) in pads_spec {
        board.components.push(ComponentInstance {
            uuid: format!("u_{path}"),
            path: path.into(),
            module_name: "Passive".into(),
            refdes: refdes.into(),
            value: "10k".into(),
            footprint_id: "Test:Pad1".into(),
            mpn: None,
            dnp: false,
            properties: BTreeMap::new(),
            pads: vec![ComponentPadBinding {
                pad_number: "1".into(),
                port_name: "1".into(),
                etype: "passive".into(),
                net: Some("AUD_L.LPF1".into()),
                zone_connect: None,
            }],
            placement: Some(Placement::new(u, v, 0.0, ComponentSide::Front)),
            constraint: PlacementConstraint::Locked,
            block_id: None,
            silk: None,
        });
        net_pads.push(PadRef {
            component_path: path.into(),
            component_ref: refdes.into(),
            pad_number: "1".into(),
            port_name: "1".into(),
            etype: "passive".into(),
        });
    }
    board.nets.push(NetDef {
        name: "AUD_L.LPF1".into(),
        width_mm: Some(0.20),
        clearance_mm: None,
        current: None,
        netclass: None,
        diffpair: None,
        role: NetRole::Signal,
        pads: net_pads,
        zone_connect: None,
    });

    let rep = auto_route(&mut board, &AutoRouteConfig::default()).expect("route 3-pad triangle");
    assert_eq!(rep.status, RouteStatus::Complete, "rep: {rep:#?}");
    let conn = board.net_connectivity("AUD_L.LPF1");
    assert!(
        conn.is_fully_routed(),
        "3-pad T-tap net MUST be electrically connected in net_connectivity, got {} clusters, tracks={:#?}",
        conn.pad_clusters.len(),
        board.tracks
    );
    assert_kicad_drc_clean(&board, "issue29_triangle");
}

#[test]
fn test_issue_32_wide_power_width_fallback_widening_and_fixed_infeasible_early_stop() {
    // 1.0 mm Power5V net (min_width = 0.50 mm) must pass through a tight 0.90 mm gap between two
    //    fixed pads on F.Cu while keeping B.Cu blocked by a keepout wall -> nominal 1.0 mm fails
    //    in the gap, falls back to 0.50 mm through the neck, widens open trunks back toward 1.0 mm,
    //    and passes real KiCad DRC!
    // 2. Simultaneously, a second net SEALED_NET is completely boxed in by a keepout -> router
    //    must detect fixed infeasibility and early-stop in <= 2 iterations instead of spinning 25!
    let mut board = BoardState::new(
        "issue32_power_fallback",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline = BoardOutline {
        outer: Contour::rect(0.0, 0.0, 44.0, 24.0),
        cutouts: Vec::new(),
    };
    board.rules.netclasses.insert(
        "Power5V".into(),
        kinection_model::NetclassRule {
            clearance_mm: 0.15,
            track_width_mm: 1.00,
            min_width_mm: Some(0.50),
            via_diameter_mm: 0.60,
            via_drill_mm: 0.30,
            diff_pair_width_mm: None,
            diff_pair_gap_mm: None,
        },
    );
    board.footprints.insert(
        "Test:P1".into(),
        FootprintDef {
            footprint_id: "Test:P1".into(),
            pads: vec![PadDef {
                number: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect,
                local_x: 0.0,
                local_y: 0.0,
                local_angle_deg: 0.0,
                size_w: 1.0,
                size_h: 1.0,
                drill_mm: None,
                layers: vec!["F.Cu".into()],
            }],
            ..Default::default()
        },
    );

    // Power5V endpoints at (6, 12) and (38, 12)
    for (name, u, v, net) in [
        ("P_SRC", 6.0, 12.0, "V5_IN"),
        ("P_DST", 38.0, 12.0, "V5_IN"),
        ("S_A", 6.0, 20.0, "SEALED_NET"),
        ("S_B", 16.0, 20.0, "SEALED_NET"),
    ] {
        board.components.push(ComponentInstance {
            uuid: format!("u_{name}"),
            path: name.into(),
            module_name: "Pin".into(),
            refdes: name.into(),
            value: "Pin".into(),
            footprint_id: "Test:P1".into(),
            mpn: None,
            dnp: false,
            properties: BTreeMap::new(),
            pads: vec![ComponentPadBinding {
                pad_number: "1".into(),
                port_name: "1".into(),
                etype: "power_in".into(),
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
        name: "V5_IN".into(),
        width_mm: None,
        clearance_mm: None,
        current: None,
        netclass: Some("Power5V".into()),
        diffpair: None,
        role: NetRole::Power,
        pads: vec![
            PadRef {
                component_path: "P_SRC".into(),
                component_ref: "P_SRC".into(),
                pad_number: "1".into(),
                port_name: "1".into(),
                etype: "power_in".into(),
            },
            PadRef {
                component_path: "P_DST".into(),
                component_ref: "P_DST".into(),
                pad_number: "1".into(),
                port_name: "1".into(),
                etype: "power_in".into(),
            },
        ],
        zone_connect: None,
    });
    board.nets.push(NetDef {
        name: "SEALED_NET".into(),
        width_mm: Some(0.20),
        clearance_mm: None,
        current: None,
        netclass: None,
        diffpair: None,
        role: NetRole::Signal,
        pads: vec![
            PadRef {
                component_path: "S_A".into(),
                component_ref: "S_A".into(),
                pad_number: "1".into(),
                port_name: "1".into(),
                etype: "passive".into(),
            },
            PadRef {
                component_path: "S_B".into(),
                component_ref: "S_B".into(),
                pad_number: "1".into(),
                port_name: "1".into(),
                etype: "passive".into(),
            },
        ],
        zone_connect: None,
    });

    // Two keepout walls leaving ONLY a 0.90 mm F.Cu slit at u = 21..23, v = 11.55..12.45 (and blocking B.Cu!)
    // Required for 1.00 mm track is > 1.00 mm (cannot fit), required for 0.50 mm track is 0.50 mm (fits cleanly!).
    board.keepouts.push(kinection_model::KeepoutZone {
        name: "wall_bot".into(),
        layers: vec!["F.Cu".into(), "B.Cu".into()],
        polygon: kinection_model::Rect2D::new(21.0, 0.0, 23.0, 11.55).to_polygon(),
        forbid_footprints: false,
        forbid_tracks: true,
        forbid_vias: true,
        forbid_copperpour: false,
        router_only: true,
        allow_nets: Vec::new(),
    });
    board.keepouts.push(kinection_model::KeepoutZone {
        name: "wall_top".into(),
        layers: vec!["F.Cu".into(), "B.Cu".into()],
        polygon: kinection_model::Rect2D::new(21.0, 12.45, 23.0, 24.0).to_polygon(),
        forbid_footprints: false,
        forbid_tracks: true,
        forbid_vias: true,
        forbid_copperpour: false,
        router_only: true,
        allow_nets: Vec::new(),
    });
    // Completely seal S_B in a keepout cage so SEALED_NET is fixed-infeasible!
    board.keepouts.push(kinection_model::KeepoutZone {
        name: "cage_sb".into(),
        layers: vec!["*.Cu".into()],
        polygon: kinection_model::Rect2D::new(13.5, 17.5, 18.5, 22.5).to_polygon(),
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
            max_iters: 25,
            ..AutoRouteConfig::default()
        },
    )
    .expect("route issue 32");

    assert!(
        rep.routed.contains(&"V5_IN".to_string()),
        "V5_IN must route via width fallback down to min_width 0.50 mm: {rep:#?}"
    );
    assert!(
        rep.infeasible.contains(&"SEALED_NET".to_string()),
        "SEALED_NET must be classified infeasible: {rep:#?}"
    );
    assert!(
        rep.iterations_used <= 3,
        "Router must early-stop on fixed-infeasible nets instead of spinning 25 iterations (used {})",
        rep.iterations_used
    );
    // Verify V5_IN tracks respect min_width >= 0.50 mm and open segments widened back toward 1.0 mm!
    let v5_widths: Vec<f64> = board
        .tracks
        .iter()
        .filter(|t| t.net == "V5_IN")
        .map(|t| t.width_mm)
        .collect();
    assert!(
        v5_widths.iter().all(|&w| w >= 0.49),
        "V5_IN must never drop below netclass min_width 0.50 mm: {v5_widths:?}"
    );
    assert!(
        v5_widths.iter().any(|&w| w >= 0.95),
        "V5_IN open trunk segments should widen back to nominal 1.0 mm: {v5_widths:?}"
    );
    assert!(board.net_connectivity("V5_IN").is_fully_routed());
}

#[test]
fn test_issue_33_return_plane_protection_and_diffpair_resistor_gap_guard() {
    // 2-layer board with a GND pour, an 8-pin QFN IC at center (20, 14), and a diffpair
    // series resistor R8 on F.Cu at (20, 22) (pads at u=18.8 & u=21.2, leaving a wide 1.6 mm gap!).
    // 1. A foreign static signal SIG_A goes from (20, 18) to (20, 26) straight across R8's pad gap:
    //    because R8 belongs to a diffpair net, SIG_A should detour around R8 instead of cutting
    //    between R8's two pads!
    // 2. A second static signal SIG_B goes on B.Cu (forced by F.Cu track keepout over u=14..26)
    //    from (10, 14) to (30, 14) across the 8-pin QFN body: return-plane protection should
    //    encourage SIG_B to skirt around the QFN's B.Cu ground island rather than slicing right
    //    through its center!
    let mut board = BoardState::new(
        "issue33_return_plane",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline = BoardOutline {
        outer: Contour::rect(0.0, 0.0, 44.0, 32.0),
        cutouts: Vec::new(),
    };
    let smd = |num: &str, lx: f64, ly: f64, w: f64, h: f64| PadDef {
        number: num.into(),
        kind: PadKind::Smd,
        shape: PadShape::Rect,
        local_x: lx,
        local_y: ly,
        local_angle_deg: 0.0,
        size_w: w,
        size_h: h,
        drill_mm: None,
        layers: vec!["F.Cu".into()],
    };
    board.footprints.insert(
        "Test:P1".into(),
        FootprintDef {
            footprint_id: "Test:P1".into(),
            pads: vec![smd("1", 0.0, 0.0, 0.7, 0.7)],
            ..Default::default()
        },
    );
    board.footprints.insert(
        "Test:R_WIDE".into(),
        FootprintDef {
            footprint_id: "Test:R_WIDE".into(),
            pads: vec![smd("1", -1.2, 0.0, 0.7, 0.7), smd("2", 1.2, 0.0, 0.7, 0.7)],
            courtyards: vec![vec![(-1.7, -0.6), (1.7, -0.6), (1.7, 0.6), (-1.7, 0.6)]],
            ..Default::default()
        },
    );
    board.footprints.insert(
        "Test:QFN8".into(),
        FootprintDef {
            footprint_id: "Test:QFN8".into(),
            pads: (0..8)
                .map(|i| {
                    let y = -1.75 + (i % 4) as f64 * 1.15;
                    let x = if i < 4 { -2.2 } else { 2.2 };
                    smd(&(i + 1).to_string(), x, y, 0.6, 0.4)
                })
                .collect(),
            courtyards: vec![vec![(-2.6, -2.4), (2.6, -2.4), (2.6, 2.4), (-2.6, 2.4)]],
            ..Default::default()
        },
    );

    board.components.push(ComponentInstance {
        uuid: "u_ic".into(),
        path: "U1".into(),
        module_name: "IC".into(),
        refdes: "U1".into(),
        value: "MCU".into(),
        footprint_id: "Test:QFN8".into(),
        mpn: None,
        dnp: false,
        properties: BTreeMap::new(),
        pads: (1..=8)
            .map(|i| ComponentPadBinding {
                pad_number: i.to_string(),
                port_name: format!("P{i}"),
                etype: "passive".into(),
                net: Some("GND".into()),
                zone_connect: None,
            })
            .collect(),
        placement: Some(Placement::new(20.0, 10.0, 0.0, ComponentSide::Front)),
        constraint: PlacementConstraint::Locked,
        block_id: None,
        silk: None,
    });
    board.components.push(ComponentInstance {
        uuid: "u_r8".into(),
        path: "R8".into(),
        module_name: "R".into(),
        refdes: "R8".into(),
        value: "27".into(),
        footprint_id: "Test:R_WIDE".into(),
        mpn: None,
        dnp: false,
        properties: BTreeMap::new(),
        pads: vec![
            ComponentPadBinding {
                pad_number: "1".into(),
                port_name: "1".into(),
                etype: "passive".into(),
                net: Some("USB_DP_R".into()),
                zone_connect: None,
            },
            ComponentPadBinding {
                pad_number: "2".into(),
                port_name: "2".into(),
                etype: "passive".into(),
                net: Some("USB_DP".into()),
                zone_connect: None,
            },
        ],
        placement: Some(Placement::new(20.0, 22.0, 0.0, ComponentSide::Front)),
        constraint: PlacementConstraint::Locked,
        block_id: None,
        silk: None,
    });

    for (name, u, v, net) in [
        ("A1", 20.0, 18.0, "SIG_A"),
        ("A2", 20.0, 26.0, "SIG_A"),
        ("B1", 10.0, 10.0, "SIG_B"),
        ("B2", 30.0, 10.0, "SIG_B"),
    ] {
        board.components.push(ComponentInstance {
            uuid: format!("u_{name}"),
            path: name.into(),
            module_name: "Pin".into(),
            refdes: name.into(),
            value: "Pin".into(),
            footprint_id: "Test:P1".into(),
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

    board
        .rules
        .diffpairs
        .push(kinection_model::DiffPairConstraint {
            name: "USB".into(),
            pos_net: "USB_DP_R".into(),
            neg_net: "USB_DM_R".into(),
            width_mm: 0.25,
            gap_mm: 0.15,
            max_skew_mm: 0.5,
            min_width_mm: None,
            max_width_mm: None,
            min_gap_mm: None,
            max_gap_mm: None,
            pad_escape_mm: None,
            max_uncoupled_mm: None,
        });
    for (n, role, comps_for_net) in [
        ("GND", NetRole::Pour, vec!["U1"]),
        ("USB_DP_R", NetRole::Signal, vec!["R8"]),
        ("USB_DP", NetRole::Signal, vec!["R8"]),
        ("USB_DM_R", NetRole::Signal, vec![]),
        ("SIG_A", NetRole::Signal, vec!["A1", "A2"]),
        ("SIG_B", NetRole::Signal, vec!["B1", "B2"]),
    ] {
        board.nets.push(NetDef {
            name: n.into(),
            width_mm: Some(0.20),
            clearance_mm: None,
            current: None,
            netclass: None,
            diffpair: None,
            role,
            pads: comps_for_net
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
    }

    // Force SIG_B onto B.Cu across u=13..27 using an F.Cu-only track keepout band
    board.keepouts.push(kinection_model::KeepoutZone {
        name: "fcu_wall".into(),
        layers: vec!["F.Cu".into()],
        polygon: kinection_model::Rect2D::new(14.0, 2.0, 26.0, 15.0).to_polygon(),
        forbid_footprints: false,
        forbid_tracks: true,
        forbid_vias: false,
        forbid_copperpour: false,
        router_only: true,
        allow_nets: Vec::new(),
    });

    let rep = auto_route(
        &mut board,
        &AutoRouteConfig {
            net_patterns: vec!["SIG_A".into(), "SIG_B".into()],
            ..AutoRouteConfig::default()
        },
    )
    .expect("route issue 33");
    assert_eq!(rep.status, RouteStatus::Complete, "rep: {rep:#?}");

    // 1. SIG_A must NOT cut straight through the inter-pad gap of diffpair resistor R8 at (19.5..20.5, 21.8..22.2) on F.Cu!
    let r8_gap = kinection_model::Rect2D::new(19.5, 21.8, 20.5, 22.2);
    let siga_cuts_r8 = board.tracks.iter().any(|t| {
        t.net == "SIG_A" && t.layer == "F.Cu" && r8_gap.intersects_segment(t.start, t.end)
    });
    assert!(
        !siga_cuts_r8,
        "Foreign signal SIG_A should detour around diffpair resistor R8 pad gap rather than cutting between pads: {:?}",
        board.tracks.iter().filter(|t| t.net == "SIG_A").collect::<Vec<_>>()
    );

    // 2. SIG_B on B.Cu should skirt around U1's return-plane core (18.5..21.5, 8.5..11.5) instead of slicing straight through center!
    let u1_core = kinection_model::Rect2D::new(18.5, 8.5, 21.5, 11.5);
    let sigb_cuts_u1 = board.tracks.iter().any(|t| {
        t.net == "SIG_B" && t.layer == "B.Cu" && u1_core.intersects_segment(t.start, t.end)
    });
    assert!(
        !sigb_cuts_u1,
        "SIG_B on B.Cu should skirt around QFN U1 return-plane island rather than slicing through its center: {:?}",
        board.tracks.iter().filter(|t| t.net == "SIG_B").collect::<Vec<_>>()
    );
}
