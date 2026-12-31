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
                    zone_connect: None,
                },
                ComponentPadBinding {
                    pad_number: "2".into(),
                    port_name: "B".into(),
                    etype: "passive".into(),
                    net: Some(format!("N{}", (i + 1) / 2 + 10)),
                    zone_connect: None,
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
            zone_connect: None,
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
            zone_connect: None,
        });
        right_pads.push(ComponentPadBinding {
            pad_number: rp.clone(),
            port_name: rp.clone(),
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
            zone_connect: None,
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
                    zone_connect: None,
                },
                ComponentPadBinding {
                    pad_number: "2".into(),
                    port_name: "2".into(),
                    etype: "passive".into(),
                    net: Some(if idx == 1 { "D[11]" } else { "GND" }.into()),
                    zone_connect: None,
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
        zone_connect: None,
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
        zone_connect: None,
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
        zone_connect: None,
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
                zone_connect: None,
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
            zone_connect: None,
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

#[test]
fn test_issue_25_circuit_function_aware_placement() {
    // Mixed-signal board exercising all #25 circuit-function heuristics simultaneously:
    // - Locked MCU U1 + locked USB connector J_USB with diffpair series resistors R_DP/R_DM
    // - 12 MHz crystal Y1 + load caps C_L1/C_L2 attached to U1 oscillator pins
    // - 2-pin series RC audio chain U1 -> R_LPF1 -> R_LPF2 -> J_AUD
    // - Split analog ground domain AGND (A_R1, A_R2, A_R3) + bridging NetTie NT1 (GND <-> AGND)
    let mut board = BoardState::new(
        "issue25_circuit_aware",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 60.0, 45.0);

    let pad_smd = |num: &str, lx: f64, ly: f64, w: f64, h: f64| PadDef {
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
        "FP:MCU".into(),
        FootprintDef {
            footprint_id: "FP:MCU".into(),
            pads: vec![
                pad_smd("1", 3.5, -1.5, 0.5, 0.35), // USB_DP_R
                pad_smd("2", 3.5, -0.5, 0.5, 0.35), // USB_DM_R
                pad_smd("3", -3.5, 1.5, 0.5, 0.35), // XIN
                pad_smd("4", -3.5, 0.5, 0.5, 0.35), // XOUT
                pad_smd("5", 0.0, -3.5, 0.5, 0.35), // AUD_0
                pad_smd("6", 0.0, 3.5, 0.5, 0.35),  // GND
            ],
            courtyards: vec![vec![(-4.0, -4.0), (4.0, -4.0), (4.0, 4.0), (-4.0, 4.0)]],
            ..Default::default()
        },
    );
    board.footprints.insert(
        "FP:P2".into(),
        FootprintDef {
            footprint_id: "FP:P2".into(),
            pads: vec![
                pad_smd("1", -0.55, 0.0, 0.6, 0.6),
                pad_smd("2", 0.55, 0.0, 0.6, 0.6),
            ],
            courtyards: vec![vec![
                (-1.05, -0.55),
                (1.05, -0.55),
                (1.05, 0.55),
                (-1.05, 0.55),
            ]],
            ..Default::default()
        },
    );
    board.footprints.insert(
        "FP:XTAL".into(),
        FootprintDef {
            footprint_id: "FP:XTAL".into(),
            pads: vec![
                pad_smd("1", -1.1, 0.0, 0.8, 0.8),
                pad_smd("2", 1.1, 0.0, 0.8, 0.8),
            ],
            courtyards: vec![vec![(-1.8, -1.2), (1.8, -1.2), (1.8, 1.2), (-1.8, 1.2)]],
            ..Default::default()
        },
    );

    let mk_comp = |path: &str,
                   refdes: &str,
                   fp: &str,
                   nets: &[(&str, &str)],
                   pl: Option<(f64, f64)>,
                   locked: bool| ComponentInstance {
        uuid: path.into(),
        path: path.into(),
        module_name: fp.into(),
        refdes: refdes.into(),
        value: "val".into(),
        footprint_id: fp.into(),
        mpn: None,
        dnp: false,
        properties: BTreeMap::new(),
        pads: nets
            .iter()
            .map(|(pnum, n)| ComponentPadBinding {
                pad_number: (*pnum).into(),
                port_name: (*pnum).into(),
                etype: "passive".into(),
                net: Some((*n).into()),
                zone_connect: None,
            })
            .collect(),
        placement: pl.map(|(u, v)| Placement::new(u, v, 0.0, ComponentSide::Front)),
        constraint: if locked {
            PlacementConstraint::Locked
        } else {
            PlacementConstraint::Free
        },
        block_id: None,
        silk: None,
    };

    // Anchors: MCU at center-left (20, 24), USB conn at right edge (48, 24), Audio jack at bottom (20, 6)
    board.components.push(mk_comp(
        "U_MCU",
        "U1",
        "FP:MCU",
        &[
            ("1", "USB_DP_R"),
            ("2", "USB_DM_R"),
            ("3", "XIN"),
            ("4", "XOUT"),
            ("5", "AUD_0"),
            ("6", "GND"),
        ],
        Some((20.0, 24.0)),
        true,
    ));
    board.components.push(mk_comp(
        "J_USB",
        "J1",
        "FP:P2",
        &[("1", "USB_DP"), ("2", "USB_DM")],
        Some((48.0, 24.0)),
        true,
    ));
    board.components.push(mk_comp(
        "J_AUD",
        "J2",
        "FP:P2",
        &[("1", "AUD_OUT"), ("2", "AGND")],
        Some((20.0, 6.0)),
        true,
    ));
    // Digital GND anchor so GND centroid sits near upper-right / center
    board.components.push(mk_comp(
        "D_GND1",
        "R90",
        "FP:P2",
        &[("1", "GND"), ("2", "GND")],
        Some((44.0, 38.0)),
        true,
    ));
    board.components.push(mk_comp(
        "D_GND2",
        "R91",
        "FP:P2",
        &[("1", "GND"), ("2", "GND")],
        Some((36.0, 38.0)),
        true,
    ));

    // Movable diffpair series resistors R_DP & R_DM
    board.components.push(mk_comp(
        "R_DP",
        "R8",
        "FP:P2",
        &[("1", "USB_DP_R"), ("2", "USB_DP")],
        None,
        false,
    ));
    board.components.push(mk_comp(
        "R_DM",
        "R9",
        "FP:P2",
        &[("1", "USB_DM_R"), ("2", "USB_DM")],
        None,
        false,
    ));

    // Movable crystal + 2 load caps
    board.components.push(mk_comp(
        "Y_CLK",
        "Y1",
        "FP:XTAL",
        &[("1", "XIN"), ("2", "XOUT")],
        None,
        false,
    ));
    board.components.push(mk_comp(
        "C_L1",
        "C1",
        "FP:P2",
        &[("1", "XIN"), ("2", "GND")],
        None,
        false,
    ));
    board.components.push(mk_comp(
        "C_L2",
        "C2",
        "FP:P2",
        &[("1", "XOUT"), ("2", "GND")],
        None,
        false,
    ));

    // Movable 2-pin series RC audio chain (U_MCU -> R_LPF1 -> R_LPF2 -> J_AUD)
    board.components.push(mk_comp(
        "R_LPF1",
        "R10",
        "FP:P2",
        &[("1", "AUD_0"), ("2", "AUD_MID")],
        None,
        false,
    ));
    board.components.push(mk_comp(
        "R_LPF2",
        "R11",
        "FP:P2",
        &[("1", "AUD_MID"), ("2", "AUD_OUT")],
        None,
        false,
    ));
    // Split AGND components + NetTie NT1 bridging GND <-> AGND
    board.components.push(mk_comp(
        "C_AUD1",
        "C10",
        "FP:P2",
        &[("1", "AUD_MID"), ("2", "AGND")],
        None,
        false,
    ));
    board.components.push(mk_comp(
        "C_AUD2",
        "C11",
        "FP:P2",
        &[("1", "AUD_OUT"), ("2", "AGND")],
        None,
        false,
    ));
    board.components.push(mk_comp(
        "NT_AGND",
        "NT1",
        "FP:P2",
        &[("1", "GND"), ("2", "AGND")],
        None,
        false,
    ));

    board
        .rules
        .diffpairs
        .push(kinection_model::DiffPairConstraint {
            name: "USB_MCU".into(),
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
    board
        .rules
        .diffpairs
        .push(kinection_model::DiffPairConstraint {
            name: "USB_CONN".into(),
            pos_net: "USB_DP".into(),
            neg_net: "USB_DM".into(),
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

    for (name, role) in [
        ("USB_DP_R", NetRole::Signal),
        ("USB_DM_R", NetRole::Signal),
        ("USB_DP", NetRole::Signal),
        ("USB_DM", NetRole::Signal),
        ("XIN", NetRole::Signal),
        ("XOUT", NetRole::Signal),
        ("AUD_0", NetRole::Signal),
        ("AUD_MID", NetRole::Signal),
        ("AUD_OUT", NetRole::Signal),
        ("GND", NetRole::Pour),
        ("AGND", NetRole::Pour),
    ] {
        board.nets.push(NetDef {
            name: name.into(),
            width_mm: None,
            clearance_mm: None,
            current: None,
            netclass: None,
            diffpair: None,
            role,
            pads: Vec::new(),
            zone_connect: None,
        });
    }

    // 1. Verify exact `total_cost` vs `local_cost` delta parity with all #25 terms active!
    let (ctx, mut test_poses) = build_solver_ctx(&board, &AutoPlaceConfig::default()).unwrap();
    assert!(!ctx.sym_pairs.is_empty(), "must detect R_DP/R_DM sym pair");
    assert!(
        !ctx.soft_proximities.is_empty(),
        "must detect crystal + load cap cluster"
    );
    assert!(!ctx.signal_chains.is_empty(), "must detect RC audio chain");
    assert!(
        !ctx.pour_domains.is_empty(),
        "must detect AGND split pour domain"
    );
    assert!(!ctx.pour_bridges.is_empty(), "must detect NT1 pour bridge");

    let index = ctx.build_comp_index();
    let mut rng = DeterministicRng::new(77);
    for (ci, p) in test_poses.iter_mut().enumerate() {
        if !p.placed {
            p.placed = true;
            p.u = 10.0 + ((ci % 5) as f64) * 7.0;
            p.v = 10.0 + ((ci / 5) as f64) * 7.0;
        }
    }
    let mut test_geoms: Vec<_> = (0..ctx.comps.len())
        .map(|i| ctx.compute_geom(i, test_poses[i]))
        .collect();
    let mut spatial = ctx.build_spatial_grid(&test_poses, &test_geoms);
    for _ in 0..80 {
        let a = ctx.movable_indices[rng.range_usize(ctx.movable_indices.len())];
        let b = ctx.movable_indices[rng.range_usize(ctx.movable_indices.len())];
        let set: Vec<usize> = if a == b { vec![a] } else { vec![a, b] };
        let bt = ctx.total_cost(&test_poses, &test_geoms);
        let bl = ctx.local_cost(&index, Some(&spatial), &set, &test_poses, &test_geoms);
        for &i in &set {
            test_poses[i].u = rng.range_f64(5.0, 55.0);
            test_poses[i].v = rng.range_f64(5.0, 40.0);
            test_poses[i].rot_deg = 90.0 * rng.range_usize(4) as f64;
            test_geoms[i] = ctx.compute_geom(i, test_poses[i]);
            spatial.insert_or_update(i, test_geoms[i].query_bbox);
        }
        let at = ctx.total_cost(&test_poses, &test_geoms);
        let al = ctx.local_cost(&index, Some(&spatial), &set, &test_poses, &test_geoms);
        let dt = at - bt;
        let dl = al - bl;
        assert!(
            (dt - dl).abs() <= 1e-6 * (1.0 + dt.abs()),
            "delta mismatch with #25 terms: total {dt} vs local {dl}"
        );
    }

    // 2. Run real auto_place and verify physical circuit-function layout quality!
    let rep = auto_place(
        &mut board,
        &AutoPlaceConfig {
            seed: 42,
            iterations: 3000,
            ..AutoPlaceConfig::default()
        },
    )
    .expect("auto_place issue 25");
    assert!(
        rep.validation.overlaps.is_empty() && rep.validation.out_of_outline.is_empty(),
        "issue 25 auto_place must be collision-free: {:?}",
        rep.validation.diagnostics
    );

    let pos = |p: &str| {
        board
            .find_component(p)
            .unwrap()
            .placement
            .unwrap()
            .position()
    };
    let r_dp = pos("R_DP");
    let r_dm = pos("R_DM");
    assert!(
        r_dp.dist(r_dm) <= 3.5,
        "Diffpair series resistors R_DP ({r_dp:?}) and R_DM ({r_dm:?}) should stay side-by-side <= 3.5 mm (got {:.2} mm)",
        r_dp.dist(r_dm)
    );

    let y_clk = pos("Y_CLK");
    let u_mcu = pos("U_MCU");
    assert!(
        y_clk.dist(u_mcu) <= 10.5,
        "Crystal Y_CLK ({y_clk:?}) should stay near MCU ({u_mcu:?}), got {:.2} mm",
        y_clk.dist(u_mcu)
    );
    let c_l1 = pos("C_L1");
    let c_l2 = pos("C_L2");
    assert!(
        c_l1.dist(y_clk) <= 6.0 && c_l2.dist(y_clk) <= 6.0,
        "Crystal load caps should stay near crystal Y_CLK: d1={:.2}, d2={:.2}",
        c_l1.dist(y_clk),
        c_l2.dist(y_clk)
    );

    // RC chain monotonic flow from U_MCU (v=24) -> R_LPF1 -> R_LPF2 -> J_AUD (v=6): R_LPF1 should sit >= R_LPF2 in v (no fold-back!)
    let r1 = pos("R_LPF1");
    let r2 = pos("R_LPF2");
    assert!(
        r1.v >= r2.v - 1.5,
        "RC chain should progress monotonically from U_MCU (v=24) toward J_AUD (v=6): R_LPF1={r1:?}, R_LPF2={r2:?}"
    );
}
