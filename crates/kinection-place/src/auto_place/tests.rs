use super::cost::build_solver_ctx;
use super::*;
use crate::blocks::define_block;
use crate::ops::set_placement;
use kinection_model::{
    ComponentInstance, ComponentPadBinding, ComponentSide, Contour, DesignRules, DeterministicRng,
    FootprintDef, LayerStackup, NearbyConstraint, NetDef, NetRole, PadDef, PadKind, PadRef,
    PadShape, Placement, PlacementConstraint, Provenance, TrackSegment,
};
use std::collections::{BTreeMap, BTreeSet};

fn make_bus_ic_fp(id: &str, pins: usize, pitch: f64) -> FootprintDef {
    let mut pads = Vec::with_capacity(pins);
    let half = ((pins as f64) - 1.0) * pitch * 0.5;
    for i in 0..pins {
        pads.push(PadDef {
            number: (i + 1).to_string(),
            kind: PadKind::Smd,
            shape: PadShape::Rect,
            local_x: 1.8,
            local_y: (i as f64) * pitch - half,
            local_angle_deg: 0.0,
            size_w: 0.7,
            size_h: 0.3,
            drill_mm: None,
            layers: vec!["F.Cu".into()],
        });
    }
    let h = half + 0.8;
    FootprintDef {
        footprint_id: id.into(),
        pads,
        courtyards: vec![vec![(-2.4, -h), (2.4, -h), (2.4, h), (-2.4, h)]],
        silk_lines: Vec::new(),
        fab_lines: Vec::new(),
        raw_kicad_mod: None,
        ..Default::default()
    }
}

#[test]
fn test_local_cost_delta_matches_total_cost_delta() {
    let mut board = BoardState::new(
        "delta",
        LayerStackup::two_layer(1.6),
        DesignRules::default(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 30.0, 20.0);
    let pad = |n: &str, x: f64| PadDef {
        number: n.into(),
        kind: PadKind::Smd,
        shape: PadShape::Rect,
        local_x: x,
        local_y: 0.0,
        local_angle_deg: 0.0,
        size_w: 0.5,
        size_h: 0.6,
        drill_mm: None,
        layers: vec!["F.Cu".into()],
    };
    board.footprints.insert(
        "R".into(),
        FootprintDef {
            footprint_id: "R".into(),
            pads: vec![pad("1", -0.5), pad("2", 0.5)],
            courtyards: vec![vec![(-1.0, -0.6), (1.0, -0.6), (1.0, 0.6), (-1.0, 0.6)]],
            silk_lines: Vec::new(),
            fab_lines: Vec::new(),
            raw_kicad_mod: None,
            ..Default::default()
        },
    );
    for i in 0..12 {
        let path = format!("G{}.R{i}", i % 3);
        board.components.push(ComponentInstance {
            uuid: path.clone(),
            path: path.clone(),
            module_name: "R".into(),
            refdes: format!("R{i}"),
            value: "1k".into(),
            footprint_id: "R".into(),
            mpn: None,
            dnp: false,
            properties: BTreeMap::new(),
            pads: vec![
                ComponentPadBinding {
                    pad_number: "1".into(),
                    port_name: "A".into(),
                    etype: "passive".into(),
                    net: Some(format!("N{}", i / 2)),
                },
                ComponentPadBinding {
                    pad_number: "2".into(),
                    port_name: "B".into(),
                    etype: "passive".into(),
                    net: Some(format!("N{}", (i + 1) / 2 + 10)),
                },
            ],
            placement: Some(Placement::new(
                2.0 + i as f64 * 2.1,
                10.0,
                0.0,
                ComponentSide::Front,
            )),
            constraint: PlacementConstraint::Free,
            block_id: None,
            silk: None,
        });
    }
    let mut names: BTreeSet<String> = BTreeSet::new();
    for c in &board.components {
        for p in &c.pads {
            names.insert(p.net.clone().unwrap());
        }
    }
    for n in names {
        let pads = board
            .components
            .iter()
            .flat_map(|c| {
                c.pads
                    .iter()
                    .filter(|p| p.net.as_deref() == Some(n.as_str()))
                    .map(|p| PadRef {
                        component_path: c.path.clone(),
                        component_ref: c.refdes.clone(),
                        pad_number: p.pad_number.clone(),
                        port_name: p.port_name.clone(),
                        etype: p.etype.clone(),
                    })
            })
            .collect();
        board.nets.push(NetDef {
            name: n,
            width_mm: None,
            clearance_mm: None,
            current: None,
            netclass: None,
            diffpair: None,
            role: NetRole::Signal,
            pads,
        });
    }

    let (ctx, mut poses) = build_solver_ctx(&board, &AutoPlaceConfig::default()).unwrap();
    let index = ctx.build_comp_index();
    let mut geoms: Vec<_> = (0..ctx.comps.len())
        .map(|i| ctx.compute_geom(i, poses[i]))
        .collect();
    let mut spatial = ctx.build_spatial_grid(&poses, &geoms);
    let mut rng = DeterministicRng::new(3);
    for _ in 0..200 {
        let a = rng.range_usize(poses.len());
        let b = rng.range_usize(poses.len());
        let set: Vec<usize> = if a == b { vec![a] } else { vec![a, b] };
        let before_total = ctx.total_cost(&poses, &geoms);
        let before_local = ctx.local_cost(&index, Some(&spatial), &set, &poses, &geoms);
        for &i in &set {
            poses[i].u = rng.range_f64(1.0, 29.0);
            poses[i].v = rng.range_f64(1.0, 19.0);
            poses[i].rot_deg = 90.0 * rng.range_usize(4) as f64;
            geoms[i] = ctx.compute_geom(i, poses[i]);
            spatial.insert_or_update(i, geoms[i].query_bbox);
        }
        let after_total = ctx.total_cost(&poses, &geoms);
        let after_local = ctx.local_cost(&index, Some(&spatial), &set, &poses, &geoms);
        let d_total = after_total - before_total;
        let d_local = after_local - before_local;
        assert!(
            (d_total - d_local).abs() <= 1e-6 * (1.0 + d_total.abs()),
            "delta mismatch: total {d_total} vs local {d_local}"
        );
    }
}

#[test]
fn test_analytical_torque_untwists_bus_and_passives_back_and_unlocked_block() {
    let mut board = BoardState::new(
        "bus_untwist",
        LayerStackup::two_layer(1.6),
        DesignRules::default(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 60.0, 40.0);
    board
        .footprints
        .insert("BUS12".into(), make_bus_ic_fp("BUS12", 12, 0.65));
    board.footprints.insert(
        "C0402".into(),
        FootprintDef {
            footprint_id: "C0402".into(),
            pads: vec![
                PadDef {
                    number: "1".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: -0.45,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.5,
                    size_h: 0.5,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
                PadDef {
                    number: "2".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: 0.45,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.5,
                    size_h: 0.5,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
            ],
            courtyards: vec![vec![(-0.8, -0.45), (0.8, -0.45), (0.8, 0.45), (-0.8, 0.45)]],
            silk_lines: Vec::new(),
            fab_lines: Vec::new(),
            raw_kicad_mod: None,
            ..Default::default()
        },
    );

    // Anchor U_LEFT at (12, 20) rot 0 (pins 1..12 run top-to-bottom on its East side).
    // Connect pin i of U_LEFT to pin (12 - i + 1) of U_RIGHT so U_RIGHT MUST rotate 180 deg
    // (putting its pins on its West side in matching top-to-bottom order -> 0 crossings!).
    let mut left_pads = Vec::new();
    let mut right_pads = Vec::new();
    for i in 0..12 {
        let net = format!("D[{i}]");
        let lp = (i + 1).to_string();
        let rp = (12 - i).to_string();
        left_pads.push(ComponentPadBinding {
            pad_number: lp.clone(),
            port_name: lp.clone(),
            etype: "bidirectional".into(),
            net: Some(net.clone()),
        });
        right_pads.push(ComponentPadBinding {
            pad_number: rp.clone(),
            port_name: rp.clone(),
            etype: "bidirectional".into(),
            net: Some(net.clone()),
        });
        board.nets.push(NetDef {
            name: net,
            width_mm: None,
            clearance_mm: None,
            current: None,
            netclass: None,
            diffpair: None,
            role: NetRole::Signal,
            pads: vec![
                PadRef {
                    component_path: "U_LEFT".into(),
                    component_ref: "U1".into(),
                    pad_number: lp,
                    port_name: String::new(),
                    etype: String::new(),
                },
                PadRef {
                    component_path: "U_RIGHT".into(),
                    component_ref: "U2".into(),
                    pad_number: rp,
                    port_name: String::new(),
                    etype: String::new(),
                },
            ],
        });
    }

    board.components.push(ComponentInstance {
        uuid: "u1".into(),
        path: "U_LEFT".into(),
        module_name: "IC".into(),
        refdes: "U1".into(),
        value: "IC".into(),
        footprint_id: "BUS12".into(),
        mpn: None,
        dnp: false,
        properties: BTreeMap::new(),
        pads: left_pads,
        placement: Some(Placement::new(12.0, 20.0, 0.0, ComponentSide::Front)),
        constraint: PlacementConstraint::Locked,
        block_id: None,
        silk: None,
    });
    board.components.push(ComponentInstance {
        uuid: "u2".into(),
        path: "U_RIGHT".into(),
        module_name: "IC".into(),
        refdes: "U2".into(),
        value: "IC".into(),
        footprint_id: "BUS12".into(),
        mpn: None,
        dnp: false,
        properties: BTreeMap::new(),
        pads: right_pads,
        placement: None,
        constraint: PlacementConstraint::Free,
        block_id: None,
        silk: None,
    });

    // Add 4 decoupling capacitors on U_RIGHT
    for k in 0..4 {
        let cname = format!("C_DEC{k}");
        board.components.push(ComponentInstance {
            uuid: cname.clone(),
            path: cname.clone(),
            module_name: "C".into(),
            refdes: format!("C{k}"),
            value: "100n".into(),
            footprint_id: "C0402".into(),
            mpn: None,
            dnp: false,
            properties: BTreeMap::new(),
            pads: vec![
                ComponentPadBinding {
                    pad_number: "1".into(),
                    port_name: "1".into(),
                    etype: "passive".into(),
                    net: Some("D[0]".into()),
                },
                ComponentPadBinding {
                    pad_number: "2".into(),
                    port_name: "2".into(),
                    etype: "passive".into(),
                    net: Some("GND".into()),
                },
            ],
            placement: None,
            constraint: PlacementConstraint::Free,
            block_id: None,
            silk: None,
        });
    }
    board.nearby_groups.push(NearbyConstraint {
        hub_wire: "D[0]".into(),
        hub_path: "U_RIGHT".into(),
        members: (0..4).map(|k| format!("C_DEC{k}")).collect(),
        pads: Vec::new(),
        max_distance_mm: Some(3.5),
    });

    // Also add an unlocked 2-part RelocatableBlock with internal copper far away at (52, 34)
    for (idx, p, u) in [(1, "BLK.C1", 50.0), (2, "BLK.C2", 53.0)] {
        board.components.push(ComponentInstance {
            uuid: p.into(),
            path: p.into(),
            module_name: "C".into(),
            refdes: format!("CB{idx}"),
            value: "100n".into(),
            footprint_id: "C0402".into(),
            mpn: None,
            dnp: false,
            properties: BTreeMap::new(),
            pads: vec![
                ComponentPadBinding {
                    pad_number: "1".into(),
                    port_name: "1".into(),
                    etype: "passive".into(),
                    net: Some("BLK.INT".into()),
                },
                ComponentPadBinding {
                    pad_number: "2".into(),
                    port_name: "2".into(),
                    etype: "passive".into(),
                    net: Some(if idx == 1 { "D[11]" } else { "GND" }.into()),
                },
            ],
            placement: None,
            constraint: PlacementConstraint::Free,
            block_id: None,
            silk: None,
        });
        set_placement(
            &mut board,
            p,
            Placement::new(u, 34.0, 0.0, ComponentSide::Front),
            None,
        )
        .unwrap();
    }
    board.nets.push(NetDef {
        name: "BLK.INT".into(),
        width_mm: None,
        clearance_mm: None,
        current: None,
        netclass: None,
        diffpair: None,
        role: NetRole::Signal,
        pads: vec![
            PadRef {
                component_path: "BLK.C1".into(),
                component_ref: "CB1".into(),
                pad_number: "1".into(),
                port_name: String::new(),
                etype: String::new(),
            },
            PadRef {
                component_path: "BLK.C2".into(),
                component_ref: "CB2".into(),
                pad_number: "1".into(),
                port_name: String::new(),
                etype: String::new(),
            },
        ],
    });
    board.nets[11].pads.push(PadRef {
        component_path: "BLK.C1".into(),
        component_ref: "CB1".into(),
        pad_number: "2".into(),
        port_name: String::new(),
        etype: String::new(),
    });
    let p_c1 = board.component_world_pads(&board.components[6])[0].center;
    let p_c2 = board.component_world_pads(&board.components[7])[0].center;
    board.tracks.push(TrackSegment {
        id: "t_blk".into(),
        net: "BLK.INT".into(),
        layer: "F.Cu".into(),
        width_mm: 0.2,
        start: p_c1,
        end: p_c2,
        provenance: Provenance::Manual,
        locked: false,
    });
    define_block(&mut board, "sub_blk", &["BLK.*".into()], None, true).unwrap();
    assert!(board.net_connectivity("BLK.INT").is_fully_routed());

    let rep = auto_place(
        &mut board,
        &AutoPlaceConfig {
            sides: SidePolicy::PassivesBack,
            iterations: 1800,
            seed: 42,
            ..AutoPlaceConfig::default()
        },
    )
    .expect("auto_place");

    assert!(rep.validation.overlaps.is_empty());
    assert!(rep.validation.decouple_violations.is_empty());
    assert_eq!(
        rep.ratsnest_crossings, 0,
        "Expected 12-bit bus to untwist to 0 crossings, got {}",
        rep.ratsnest_crossings
    );
    // Internal copper inside the unlocked RelocatableBlock must remain 100% connected after auto_place!
    assert!(board.net_connectivity("BLK.INT").is_fully_routed());
    // At least one decoupling capacitor should exploit Back-side placement under PassivesBack!
    let any_back = (0..4).any(|k| {
        board
            .find_component(&format!("C_DEC{k}"))
            .and_then(|c| c.placement)
            .is_some_and(|p| p.side == ComponentSide::Back)
    });
    assert!(
        any_back,
        "Expected PassivesBack to place decoupling cap(s) on B.Cu"
    );
}

#[test]
fn test_audit_passives_back_filter_and_front_reset() {
    let mut board = BoardState::new(
        "passives_filter",
        LayerStackup::two_layer(1.6),
        DesignRules::default(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 30.0, 20.0);
    board.footprints.insert(
        "SMD2".into(),
        FootprintDef {
            footprint_id: "SMD2".into(),
            pads: vec![
                PadDef {
                    number: "1".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: -0.5,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.5,
                    size_h: 0.5,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
                PadDef {
                    number: "2".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: 0.5,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.5,
                    size_h: 0.5,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
            ],
            courtyards: vec![vec![(-0.9, -0.5), (0.9, -0.5), (0.9, 0.5), (-0.9, 0.5)]],
            silk_lines: Vec::new(),
            fab_lines: Vec::new(),
            raw_kicad_mod: None,
            ..Default::default()
        },
    );

    for (path, refdes, side) in [
        ("J_PWR", "J1", ComponentSide::Front),
        ("SW_BTN", "SW1", ComponentSide::Front),
        ("D_LED", "D1", ComponentSide::Front),
        ("TP_1", "TP1", ComponentSide::Front),
        ("R_BACK", "R1", ComponentSide::Back),
        ("C_OK", "C1", ComponentSide::Front),
    ] {
        board.components.push(ComponentInstance {
            uuid: path.into(),
            path: path.into(),
            module_name: "M".into(),
            refdes: refdes.into(),
            value: "V".into(),
            footprint_id: "SMD2".into(),
            mpn: None,
            dnp: false,
            properties: BTreeMap::new(),
            pads: vec![
                ComponentPadBinding {
                    pad_number: "1".into(),
                    port_name: "1".into(),
                    etype: "passive".into(),
                    net: Some("SIG".into()),
                },
                ComponentPadBinding {
                    pad_number: "2".into(),
                    port_name: "2".into(),
                    etype: "passive".into(),
                    net: Some("GND".into()),
                },
            ],
            placement: Some(Placement::new(10.0, 10.0, 0.0, side)),
            constraint: PlacementConstraint::Free,
            block_id: None,
            silk: None,
        });
    }

    let (ctx_pb, _) = build_solver_ctx(
        &board,
        &AutoPlaceConfig {
            sides: SidePolicy::PassivesBack,
            ..AutoPlaceConfig::default()
        },
    )
    .unwrap();
    let flip_of = |p: &str| {
        ctx_pb
            .comps
            .iter()
            .find(|c| c.path == p)
            .unwrap()
            .can_flip_side
    };
    assert!(!flip_of("J_PWR"), "2-pin connector must NOT flip to B.Cu");
    assert!(!flip_of("SW_BTN"), "2-pin switch must NOT flip to B.Cu");
    assert!(!flip_of("D_LED"), "2-pin LED/diode must NOT flip to B.Cu");
    assert!(!flip_of("TP_1"), "Testpoint must NOT flip to B.Cu");
    assert!(flip_of("R_BACK"), "2-pin SMD resistor may flip to B.Cu");
    assert!(flip_of("C_OK"), "2-pin SMD capacitor may flip to B.Cu");

    // Running SidePolicy::Front must reset previously Back-side movable R_BACK back to F.Cu!
    let rep = auto_place(
        &mut board,
        &AutoPlaceConfig {
            sides: SidePolicy::Front,
            iterations: 300,
            seed: 7,
            ..AutoPlaceConfig::default()
        },
    )
    .unwrap();
    assert!(rep.validation.overlaps.is_empty());
    for comp in &board.components {
        assert_eq!(
            comp.placement.unwrap().side,
            ComponentSide::Front,
            "{} should be on F.Cu under SidePolicy::Front",
            comp.path
        );
    }
}

#[test]
fn test_audit_block_locks_copper_capture_and_estimate_edge_cases() {
    use crate::blocks::move_block;
    use crate::ops::{move_component, set_lock};
    use kinection_model::codes;

    let mut board = BoardState::new(
        "audit_blk_est",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 50.0, 30.0);
    board
        .footprints
        .insert("BUS6".into(), make_bus_ic_fp("BUS6", 6, 0.8));
    board.footprints.insert(
        "R0402".into(),
        FootprintDef {
            footprint_id: "R0402".into(),
            pads: vec![
                PadDef {
                    number: "1".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: -0.5,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.5,
                    size_h: 0.5,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
                PadDef {
                    number: "2".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: 0.5,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.5,
                    size_h: 0.5,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
            ],
            courtyards: vec![vec![(-0.9, -0.5), (0.9, -0.5), (0.9, 0.5), (-0.9, 0.5)]],
            silk_lines: Vec::new(),
            fab_lines: Vec::new(),
            raw_kicad_mod: None,
            ..Default::default()
        },
    );

    // 1. Passing GND trunk through a block envelope must NOT be hijacked by define_block!
    for (path, refdes, u) in [("B.R1", "R1", 10.0), ("B.R2", "R2", 13.0)] {
        board.components.push(ComponentInstance {
            uuid: path.into(),
            path: path.into(),
            module_name: "R".into(),
            refdes: refdes.into(),
            value: "1k".into(),
            footprint_id: "R0402".into(),
            mpn: None,
            dnp: false,
            properties: BTreeMap::new(),
            pads: vec![
                ComponentPadBinding {
                    pad_number: "1".into(),
                    port_name: "1".into(),
                    etype: "passive".into(),
                    net: Some("INT_SIG".into()),
                },
                ComponentPadBinding {
                    pad_number: "2".into(),
                    port_name: "2".into(),
                    etype: "passive".into(),
                    net: Some("GND".into()),
                },
            ],
            placement: Some(Placement::new(u, 15.0, 0.0, ComponentSide::Front)),
            constraint: PlacementConstraint::Free,
            block_id: None,
            silk: None,
        });
    }
    board.nets.push(NetDef {
        name: "INT_SIG".into(),
        width_mm: None,
        clearance_mm: None,
        current: None,
        netclass: None,
        diffpair: None,
        role: NetRole::Signal,
        pads: Vec::new(),
    });
    board.nets.push(NetDef {
        name: "GND".into(),
        width_mm: None,
        clearance_mm: None,
        current: None,
        netclass: None,
        diffpair: None,
        role: NetRole::Pour,
        pads: Vec::new(),
    });
    let p1 = board.component_world_pads(&board.components[0])[0].center;
    let p2 = board.component_world_pads(&board.components[1])[0].center;
    board.tracks.push(TrackSegment {
        id: "t_int".into(),
        net: "INT_SIG".into(),
        layer: "F.Cu".into(),
        width_mm: 0.2,
        start: p1,
        end: p2,
        provenance: Provenance::Manual,
        locked: false,
    });
    // Unrelated passing GND segment inside bbox that does NOT touch B.R1/B.R2 pads
    board.tracks.push(TrackSegment {
        id: "t_gnd_pass".into(),
        net: "GND".into(),
        layer: "B.Cu".into(),
        width_mm: 0.4,
        start: Point2D::new(9.5, 14.0),
        end: Point2D::new(13.5, 14.0),
        provenance: Provenance::Manual,
        locked: false,
    });

    define_block(&mut board, "blk_a", &["B.*".into()], None, true).unwrap();
    assert_eq!(
        board.tracks[0].provenance,
        Provenance::Block { id: "blk_a".into() }
    );
    assert_eq!(
        board.tracks[1].provenance,
        Provenance::Manual,
        "Unrelated passing GND trunk must NOT be hijacked into block"
    );

    // Individual member move on block with captured copper must be rejected without force_unlock
    let tear_err = move_component(
        &mut board,
        "B.R1",
        Point2D::new(20.0, 20.0),
        None,
        false,
        false,
    )
    .unwrap_err();
    assert_eq!(tear_err.code(), Some(codes::ANCHOR_LOCKED));

    // Locking the block must reject move_block
    set_lock(&mut board, &["block:blk_a".into()], true).unwrap();
    let lock_err = move_block(&mut board, "blk_a", Point2D::new(25.0, 15.0), 0.0).unwrap_err();
    assert_eq!(lock_err.code(), Some(codes::ANCHOR_LOCKED));
    set_lock(&mut board, &["block:blk_a".into()], false).unwrap();

    // 2. Verify pin_swap_hints excludes connectors & power/clock nets while catching true GPIO twists!
    let mut est_board = BoardState::new(
        "pin_swap_safety",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    est_board.outline.outer = Contour::rect(0.0, 0.0, 40.0, 30.0);
    est_board
        .footprints
        .insert("BUS6".into(), make_bus_ic_fp("BUS6", 6, 0.8));

    let make_ic = |path: &str, refdes: &str, u: f64, rot: f64, nets: [&str; 6]| ComponentInstance {
        uuid: path.into(),
        path: path.into(),
        module_name: "IC".into(),
        refdes: refdes.into(),
        value: "IC".into(),
        footprint_id: "BUS6".into(),
        mpn: None,
        dnp: false,
        properties: BTreeMap::new(),
        pads: (0..6)
            .map(|i| ComponentPadBinding {
                pad_number: (i + 1).to_string(),
                port_name: nets[i].into(),
                etype: "bidirectional".into(),
                net: Some(nets[i].into()),
            })
            .collect(),
        placement: Some(Placement::new(u, 15.0, rot, ComponentSide::Front)),
        constraint: PlacementConstraint::Locked,
        block_id: None,
        silk: None,
    };

    // Connector J1 (must NOT get swap hints) paired with MCU U1 (twisted GPIO0/GPIO1 + twisted SCLK/VDD!)
    est_board.components.push(make_ic(
        "J_BUS",
        "J1",
        10.0,
        0.0,
        ["GPIO0", "GPIO1", "SCLK", "VDD_IO", "GPIO2", "GPIO3"],
    ));
    est_board.components.push(make_ic(
        "U_MCU",
        "U1",
        24.0,
        180.0,
        ["GPIO3", "GPIO2", "SCLK", "VDD_IO", "GPIO0", "GPIO1"],
    ));
    for n in ["GPIO0", "GPIO1", "SCLK", "VDD_IO", "GPIO2", "GPIO3"] {
        est_board.nets.push(NetDef {
            name: n.into(),
            width_mm: None,
            clearance_mm: None,
            current: None,
            netclass: None,
            diffpair: None,
            role: NetRole::Signal,
            pads: Vec::new(),
        });
    }

    let est = estimate_routing_capacity(&est_board);
    assert!(
        est.pin_swap_hints.iter().all(|h| h.component != "J_BUS"),
        "Must NOT suggest pin swaps on connector J_BUS: {:?}",
        est.pin_swap_hints
    );
    assert!(
        est.pin_swap_hints.iter().all(|h| h.net_a != "SCLK"
            && h.net_b != "SCLK"
            && h.net_a != "VDD_IO"
            && h.net_b != "VDD_IO"),
        "Must NOT suggest swapping clock or power nets: {:?}",
        est.pin_swap_hints
    );
    assert!(
        est.pin_swap_hints
            .iter()
            .any(|h| h.component == "U_MCU" && h.net_a.starts_with("GPIO")),
        "Expected GPIO pin swap hint on U_MCU, got {:?}",
        est.pin_swap_hints
    );
}
