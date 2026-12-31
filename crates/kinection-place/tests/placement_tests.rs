use kinection_model::{
    codes, BoardState, ComponentInstance, ComponentPadBinding, ComponentSide, Contour, DesignRules,
    FootprintDef, KeepoutZone, LayerStackup, NearbyConstraint, NetDef, NetRole, PadDef, PadKind,
    PadRef, PadShape, Placement, PlacementConstraint, Point2D, Provenance, Rect2D, TrackSegment,
    Via,
};
use kinection_place::{
    align_components, auto_place, define_block, dissolve_block, estimate_routing_capacity,
    move_block, move_component, nudge_component, set_lock, set_placement, validate_placement,
    AutoPlaceConfig,
};
use std::collections::BTreeMap;

fn make_two_pad_smd_footprint(id: &str, pitch: f64, crtyd_w: f64, crtyd_h: f64) -> FootprintDef {
    let hw = crtyd_w * 0.5;
    let hh = crtyd_h * 0.5;
    FootprintDef {
        footprint_id: id.into(),
        pads: vec![
            PadDef {
                number: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect,
                local_x: -pitch * 0.5,
                local_y: 0.0,
                local_angle_deg: 0.0,
                size_w: 0.5,
                size_h: 0.6,
                drill_mm: None,
                layers: vec!["F.Cu".into()],
            },
            PadDef {
                number: "2".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect,
                local_x: pitch * 0.5,
                local_y: 0.0,
                local_angle_deg: 0.0,
                size_w: 0.5,
                size_h: 0.6,
                drill_mm: None,
                layers: vec!["F.Cu".into()],
            },
        ],
        courtyards: vec![vec![(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]],
        silk_lines: Vec::new(),
        fab_lines: Vec::new(),
        raw_kicad_mod: None,
        ..Default::default()
    }
}

fn make_qfn_footprint(id: &str, pins_per_side: usize, pitch: f64, body_mm: f64) -> FootprintDef {
    let mut pads = Vec::new();
    let half_span = ((pins_per_side - 1) as f64) * pitch * 0.5;
    let pad_offset = body_mm * 0.5;
    let mut num = 1usize;

    // West side (top to bottom: +ly)
    for i in 0..pins_per_side {
        pads.push(PadDef {
            number: num.to_string(),
            kind: PadKind::Smd,
            shape: PadShape::Rect,
            local_x: -pad_offset,
            local_y: -half_span + (i as f64) * pitch,
            local_angle_deg: 0.0,
            size_w: 0.7,
            size_h: 0.25,
            drill_mm: None,
            layers: vec!["F.Cu".into()],
        });
        num += 1;
    }
    // South side (left to right: +lx)
    for i in 0..pins_per_side {
        pads.push(PadDef {
            number: num.to_string(),
            kind: PadKind::Smd,
            shape: PadShape::Rect,
            local_x: -half_span + (i as f64) * pitch,
            local_y: pad_offset,
            local_angle_deg: 0.0,
            size_w: 0.25,
            size_h: 0.7,
            drill_mm: None,
            layers: vec!["F.Cu".into()],
        });
        num += 1;
    }
    // East side (bottom to top: -ly)
    for i in 0..pins_per_side {
        pads.push(PadDef {
            number: num.to_string(),
            kind: PadKind::Smd,
            shape: PadShape::Rect,
            local_x: pad_offset,
            local_y: half_span - (i as f64) * pitch,
            local_angle_deg: 0.0,
            size_w: 0.7,
            size_h: 0.25,
            drill_mm: None,
            layers: vec!["F.Cu".into()],
        });
        num += 1;
    }
    // North side (right to left: -lx)
    for i in 0..pins_per_side {
        pads.push(PadDef {
            number: num.to_string(),
            kind: PadKind::Smd,
            shape: PadShape::Rect,
            local_x: half_span - (i as f64) * pitch,
            local_y: -pad_offset,
            local_angle_deg: 0.0,
            size_w: 0.25,
            size_h: 0.7,
            drill_mm: None,
            layers: vec!["F.Cu".into()],
        });
        num += 1;
    }

    let c = body_mm * 0.5 + 0.6;
    FootprintDef {
        footprint_id: id.into(),
        pads,
        courtyards: vec![vec![(-c, -c), (c, -c), (c, c), (-c, c)]],
        silk_lines: Vec::new(),
        fab_lines: Vec::new(),
        raw_kicad_mod: None,
        ..Default::default()
    }
}

fn make_dual_row_footprint(
    id: &str,
    pins_per_row: usize,
    pitch: f64,
    row_span: f64,
    crtyd_w: f64,
    crtyd_h: f64,
) -> FootprintDef {
    let mut pads = Vec::new();
    let half_len = ((pins_per_row - 1) as f64) * pitch * 0.5;
    let mut num = 1usize;
    for i in 0..pins_per_row {
        pads.push(PadDef {
            number: num.to_string(),
            kind: PadKind::Smd,
            shape: PadShape::Rect,
            local_x: -row_span * 0.5,
            local_y: -half_span(half_len) + (i as f64) * pitch,
            local_angle_deg: 0.0,
            size_w: 1.0,
            size_h: 0.45,
            drill_mm: None,
            layers: vec!["F.Cu".into()],
        });
        num += 1;
    }
    for i in 0..pins_per_row {
        pads.push(PadDef {
            number: num.to_string(),
            kind: PadKind::Smd,
            shape: PadShape::Rect,
            local_x: row_span * 0.5,
            local_y: half_len - (i as f64) * pitch,
            local_angle_deg: 0.0,
            size_w: 1.0,
            size_h: 0.45,
            drill_mm: None,
            layers: vec!["F.Cu".into()],
        });
        num += 1;
    }
    let hw = crtyd_w * 0.5;
    let hh = crtyd_h * 0.5;
    FootprintDef {
        footprint_id: id.into(),
        pads,
        courtyards: vec![vec![(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]],
        silk_lines: Vec::new(),
        fab_lines: Vec::new(),
        raw_kicad_mod: None,
        ..Default::default()
    }
}

fn half_span(v: f64) -> f64 {
    v
}

fn make_connector_footprint(
    id: &str,
    pin_count: usize,
    pitch: f64,
    crtyd_w: f64,
    crtyd_h: f64,
) -> FootprintDef {
    let half_w = ((pin_count - 1) as f64) * pitch * 0.5;
    let mut pads = Vec::new();
    for i in 0..pin_count {
        pads.push(PadDef {
            number: (i + 1).to_string(),
            kind: PadKind::Smd,
            shape: PadShape::Rect,
            local_x: -half_w + (i as f64) * pitch,
            local_y: 0.0,
            local_angle_deg: 0.0,
            size_w: 0.4,
            size_h: 1.4,
            drill_mm: None,
            layers: vec!["F.Cu".into()],
        });
    }
    let hw = crtyd_w * 0.5;
    let hh = crtyd_h * 0.5;
    FootprintDef {
        footprint_id: id.into(),
        pads,
        courtyards: vec![vec![(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]],
        silk_lines: Vec::new(),
        fab_lines: Vec::new(),
        raw_kicad_mod: None,
        ..Default::default()
    }
}

fn connect_pad(
    board: &mut BoardState,
    comp_path: &str,
    pad_num: &str,
    net_name: &str,
    role: NetRole,
) {
    let refdes = {
        let comp = board.find_component_mut(comp_path).unwrap();
        if let Some(existing) = comp.pads.iter_mut().find(|p| p.pad_number == pad_num) {
            existing.net = Some(net_name.into());
        } else {
            comp.pads.push(ComponentPadBinding {
                pad_number: pad_num.into(),
                port_name: format!("P{pad_num}"),
                etype: "bidirectional".into(),
                net: Some(net_name.into()),
                zone_connect: None,
            });
        }
        comp.refdes.clone()
    };

    if board.find_net(net_name).is_none() {
        board.nets.push(NetDef {
            name: net_name.into(),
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
    let net = board.find_net_mut(net_name).unwrap();
    net.role = role;
    net.pads.push(PadRef {
        component_path: comp_path.into(),
        component_ref: refdes,
        pad_number: pad_num.into(),
        port_name: format!("P{pad_num}"),
        etype: "bidirectional".into(),
    });
}

fn new_comp(path: &str, refdes: &str, fp_id: &str) -> ComponentInstance {
    ComponentInstance {
        uuid: format!("uuid-{path}"),
        path: path.into(),
        module_name: "TestMod".into(),
        refdes: refdes.into(),
        value: "VAL".into(),
        footprint_id: fp_id.into(),
        mpn: None,
        dnp: false,
        properties: BTreeMap::new(),
        pads: Vec::new(),
        placement: None,
        constraint: PlacementConstraint::Free,
        block_id: None,
        silk: None,
    }
}

#[test]
fn test_constraints_locked_slide_region_and_ops() {
    let mut board = BoardState::new(
        "ops_test",
        LayerStackup::two_layer(1.6),
        DesignRules::default(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 60.0, 40.0);
    board.footprints.insert(
        "FP:R0402".into(),
        make_two_pad_smd_footprint("FP:R0402", 1.0, 1.8, 1.1),
    );
    board.footprints.insert(
        "FP:USBC".into(),
        make_connector_footprint("FP:USBC", 6, 0.8, 9.0, 6.0),
    );

    board.components.push(new_comp("J_EDGE", "J1", "FP:USBC"));
    board.components.push(new_comp("J_USB", "J2", "FP:USBC"));
    board
        .components
        .push(new_comp("PWR.R_SENSE", "R1", "FP:R0402"));
    for idx in 2..=5 {
        board.components.push(new_comp(
            &format!("LED.R{idx}"),
            &format!("R{idx}"),
            "FP:R0402",
        ));
    }

    // Missing component -> INSTANCE_NOT_FOUND
    let err = set_placement(
        &mut board,
        "NO_SUCH_PART",
        Placement::new(10.0, 10.0, 0.0, ComponentSide::Front),
        None,
    )
    .unwrap_err();
    assert_eq!(err.code(), Some(codes::INSTANCE_NOT_FOUND));

    // 1. Locked anchor enforcement
    set_placement(
        &mut board,
        "J_EDGE",
        Placement::new(30.0, 1.0, 0.0, ComponentSide::Front),
        Some(PlacementConstraint::Locked),
    )
    .unwrap();

    let lock_err = move_component(
        &mut board,
        "J_EDGE",
        Point2D::new(32.0, 1.0),
        None,
        false,
        false,
    )
    .unwrap_err();
    assert_eq!(lock_err.code(), Some(codes::ANCHOR_LOCKED));

    let nudge_err = nudge_component(&mut board, "J_EDGE", 1.0, 0.0, 0.0, false).unwrap_err();
    assert_eq!(nudge_err.code(), Some(codes::ANCHOR_LOCKED));

    // force_unlock bypasses lock for this move
    move_component(
        &mut board,
        "J_EDGE",
        Point2D::new(31.0, 1.0),
        None,
        false,
        true,
    )
    .unwrap();
    assert_eq!(
        board.find_component("J_EDGE").unwrap().placement.unwrap().u,
        31.0
    );

    // Unlock via set_lock -> normal move now succeeds
    let unlocked = set_lock(&mut board, &["J_EDGE".into()], false).unwrap();
    assert_eq!(unlocked, vec!["J_EDGE".to_string()]);
    nudge_component(&mut board, "J_EDGE", -1.0, 0.0, 0.0, false).unwrap();
    set_lock(&mut board, &["J_EDGE".into()], true).unwrap();

    // 2. SlideSegment enforcement (0.02 mm snap tolerance + locked rotation)
    let slide = PlacementConstraint::SlideSegment {
        a: Point2D::new(10.0, 36.0),
        b: Point2D::new(50.0, 36.0),
        rot_deg: Some(180.0),
    };
    set_placement(
        &mut board,
        "J_USB",
        Placement::new(30.0, 36.0, 180.0, ComponentSide::Front),
        Some(slide),
    )
    .unwrap();

    // Within 0.015 mm -> snaps onto segment and enforces 180.0 deg
    move_component(
        &mut board,
        "J_USB",
        Point2D::new(22.5, 36.015),
        None,
        false,
        false,
    )
    .unwrap();
    let usb_pl = board.find_component("J_USB").unwrap().placement.unwrap();
    assert!((usb_pl.u - 22.5).abs() < 1e-6);
    assert!((usb_pl.v - 36.0).abs() < 1e-6);
    assert!((usb_pl.rot_deg - 180.0).abs() < 1e-6);

    // > 0.02 mm off segment -> EDGE_SLIDE_VIOLATION
    let slide_err = move_component(
        &mut board,
        "J_USB",
        Point2D::new(22.5, 36.05),
        None,
        false,
        false,
    )
    .unwrap_err();
    assert_eq!(slide_err.code(), Some(codes::EDGE_SLIDE_VIOLATION));

    // Forbidden rotation on rotation-locked SlideSegment -> EDGE_SLIDE_VIOLATION
    let rot_err = move_component(
        &mut board,
        "J_USB",
        Point2D::new(25.0, 36.0),
        Some(90.0),
        false,
        false,
    )
    .unwrap_err();
    assert_eq!(rot_err.code(), Some(codes::EDGE_SLIDE_VIOLATION));

    // 3. RegionBox enforcement
    let region = PlacementConstraint::RegionBox {
        rect: Rect2D::new(5.0, 5.0, 15.0, 15.0),
    };
    set_placement(
        &mut board,
        "PWR.R_SENSE",
        Placement::new(10.0, 10.0, 0.0, ComponentSide::Front),
        Some(region),
    )
    .unwrap();

    move_component(
        &mut board,
        "PWR.R_SENSE",
        Point2D::new(14.5, 12.0),
        Some(90.0),
        false,
        false,
    )
    .unwrap();

    let box_err = move_component(
        &mut board,
        "PWR.R_SENSE",
        Point2D::new(16.0, 12.0),
        None,
        false,
        false,
    )
    .unwrap_err();
    assert_eq!(box_err.code(), Some(codes::EDGE_SLIDE_VIOLATION));

    // 4. align_components places components evenly and rolls back atomically on constraint failure
    align_components(
        &mut board,
        &["LED.R*".into()],
        Point2D::new(20.0, 15.0),
        Point2D::new(3.0, 0.0),
        Some(90.0),
    )
    .unwrap();
    for (i, idx) in (2..=5).enumerate() {
        let pl = board
            .find_component(&format!("LED.R{idx}"))
            .unwrap()
            .placement
            .unwrap();
        assert!((pl.u - (20.0 + 3.0 * (i as f64))).abs() < 1e-6);
        assert!((pl.v - 15.0).abs() < 1e-6);
        assert!((pl.rot_deg - 90.0).abs() < 1e-6);
    }

    // Attempt align including locked J_EDGE -> atomic error, LED.R2 stays at u=20.0
    let align_err = align_components(
        &mut board,
        &["LED.R2".into(), "J_EDGE".into()],
        Point2D::new(10.0, 20.0),
        Point2D::new(5.0, 0.0),
        None,
    )
    .unwrap_err();
    assert_eq!(align_err.code(), Some(codes::ANCHOR_LOCKED));
    assert_eq!(
        board.find_component("LED.R2").unwrap().placement.unwrap().u,
        20.0
    );
}

#[test]
fn test_validation_overlaps_outline_keepout_and_decoupling() {
    let mut board = BoardState::new(
        "validate_test",
        LayerStackup::two_layer(1.6),
        DesignRules::default(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 50.0, 40.0);
    board
        .outline
        .cutouts
        .push(Contour::rect(20.0, 18.0, 25.0, 22.0));
    board.keepouts.push(KeepoutZone {
        name: "ANTENNA_KO".into(),
        layers: vec!["F.Cu".into()],
        polygon: Rect2D::new(40.0, 30.0, 49.0, 39.0).to_polygon(),
        forbid_footprints: true,
        forbid_tracks: true,
        forbid_vias: true,
        forbid_copperpour: true,
        router_only: false,
        allow_nets: Vec::new(),
    });

    board.footprints.insert(
        "FP:C0402".into(),
        make_two_pad_smd_footprint("FP:C0402", 1.0, 1.8, 1.1),
    );
    board.footprints.insert(
        "FP:QFN16".into(),
        make_qfn_footprint("FP:QFN16", 4, 0.65, 4.0),
    );
    board.footprints.insert(
        "FP:USBC".into(),
        make_connector_footprint("FP:USBC", 6, 0.8, 9.0, 6.0),
    );

    board.components.push(new_comp("MCU.U1", "U1", "FP:QFN16"));
    board.components.push(new_comp("MCU.C1", "C1", "FP:C0402"));
    board.components.push(new_comp("MCU.C2", "C2", "FP:C0402"));
    board.components.push(new_comp("J_USB", "J1", "FP:USBC"));

    connect_pad(&mut board, "MCU.U1", "1", "V3_3", NetRole::Power);
    connect_pad(&mut board, "MCU.U1", "2", "GND", NetRole::Pour);
    connect_pad(&mut board, "MCU.C1", "1", "V3_3", NetRole::Power);
    connect_pad(&mut board, "MCU.C1", "2", "GND", NetRole::Pour);

    // Nearby group where hub_wire is "VDD" locally while flattened net name is "V3_3"
    board.nearby_groups.push(NearbyConstraint {
        hub_wire: "VDD".into(),
        hub_path: "MCU.U1".into(),
        members: vec!["MCU.C1".into()],
        pads: Vec::new(),
        max_distance_mm: Some(3.0),
    });

    // Edge-hanging Locked USB connector: courtyard hangs above v=40, but anchor & pads are at v=39 inside outer!
    set_placement(
        &mut board,
        "J_USB",
        Placement::new(15.0, 39.0, 0.0, ComponentSide::Front),
        Some(PlacementConstraint::Locked),
    )
    .unwrap();

    // Place U1 cleanly at (15, 20)
    set_placement(
        &mut board,
        "MCU.U1",
        Placement::new(15.0, 20.0, 0.0, ComponentSide::Front),
        None,
    )
    .unwrap();

    // Place C1 inside Front keepout at (44, 35) -> triggers both KEEPOUT_VIOLATION and DECOUPLE_DISTANCE_EXCEEDED
    let diags = set_placement(
        &mut board,
        "MCU.C1",
        Placement::new(44.0, 35.0, 0.0, ComponentSide::Front),
        None,
    )
    .unwrap();
    assert!(diags.iter().any(|d| d.code == codes::KEEPOUT_VIOLATION));
    assert!(diags
        .iter()
        .any(|d| d.code == codes::DECOUPLE_DISTANCE_EXCEEDED));

    // Place C2 overlapping U1 on Front -> COURTYARD_OVERLAP
    let ov_diags = set_placement(
        &mut board,
        "MCU.C2",
        Placement::new(15.5, 20.0, 0.0, ComponentSide::Front),
        None,
    )
    .unwrap();
    assert!(ov_diags.iter().any(|d| d.code == codes::COURTYARD_OVERLAP));

    // Flip C2 to Back side at same coordinates -> overlap disappears!
    let back_diags = move_component(
        &mut board,
        "MCU.C2",
        Point2D::new(15.5, 20.0),
        None,
        true,
        false,
    )
    .unwrap();
    assert!(!back_diags
        .iter()
        .any(|d| d.code == codes::COURTYARD_OVERLAP));

    // Move C2 onto internal cutout at (22, 20) -> OUT_OF_OUTLINE
    let cut_diags = move_component(
        &mut board,
        "MCU.C2",
        Point2D::new(22.0, 20.0),
        None,
        false,
        false,
    )
    .unwrap();
    assert!(cut_diags.iter().any(|d| d.code == codes::OUT_OF_OUTLINE));

    // Move C1 right next to U1 pad 1 (which is at local (-2.0, -0.975) -> board (13.0, 20.975))
    // rotated 180 deg so C1 pad 1 faces U1 (at board (11.8, 20.975), distance = 1.2 mm < 1.5 mm)
    // and move C2 cleanly inside outline -> entire board becomes clean!
    move_component(
        &mut board,
        "MCU.C1",
        Point2D::new(11.3, 20.975),
        Some(180.0),
        false,
        false,
    )
    .unwrap();
    move_component(
        &mut board,
        "MCU.C2",
        Point2D::new(15.0, 10.0),
        None,
        false,
        false,
    )
    .unwrap();

    let val = validate_placement(&board);
    assert!(
        val.is_clean(),
        "Expected clean placement validation, got: {:?}",
        val.diagnostics
    );
    assert!(!val.out_of_outline.contains(&"J_USB".to_string()));
    assert_eq!(val.decouple_measurements.len(), 1);
    assert_eq!(val.decouple_measurements[0].net, "V3_3");
    assert!(val.decouple_measurements[0].measured_mm < 1.5);
}

#[test]
fn test_relocatable_block_move_rotate_copper_alignment_and_boundary_nets() {
    let mut board = BoardState::new(
        "block_test",
        LayerStackup::two_layer(1.6),
        DesignRules::default(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 80.0, 60.0);

    board.footprints.insert(
        "FP:QFN16".into(),
        make_qfn_footprint("FP:QFN16", 4, 0.8, 4.0),
    );
    board.footprints.insert(
        "FP:SOIC8".into(),
        make_dual_row_footprint("FP:SOIC8", 4, 1.27, 4.8, 6.2, 5.2),
    );
    board.footprints.insert(
        "FP:C0402".into(),
        make_two_pad_smd_footprint("FP:C0402", 1.0, 1.8, 1.1),
    );
    board.footprints.insert(
        "FP:CONN".into(),
        make_connector_footprint("FP:CONN", 4, 2.0, 10.0, 4.0),
    );

    board
        .components
        .push(new_comp("MCU.U_MCU", "U1", "FP:QFN16"));
    board
        .components
        .push(new_comp("MCU.U_FLASH", "U2", "FP:SOIC8"));
    board
        .components
        .push(new_comp("MCU.C_BYP", "C1", "FP:C0402"));
    board.components.push(new_comp("J_EXT", "J1", "FP:CONN"));

    // Place MCU block components around (20, 25) and external connector at (65, 10)
    set_placement(
        &mut board,
        "MCU.U_MCU",
        Placement::new(20.0, 25.0, 0.0, ComponentSide::Front),
        None,
    )
    .unwrap();
    set_placement(
        &mut board,
        "MCU.U_FLASH",
        Placement::new(30.0, 25.0, 0.0, ComponentSide::Front),
        None,
    )
    .unwrap();
    set_placement(
        &mut board,
        "MCU.C_BYP",
        Placement::new(20.0, 30.0, 0.0, ComponentSide::Front),
        None,
    )
    .unwrap();
    set_placement(
        &mut board,
        "J_EXT",
        Placement::new(65.0, 10.0, 0.0, ComponentSide::Front),
        Some(PlacementConstraint::Locked),
    )
    .unwrap();

    // Internal nets: MCU.QSPI_SCLK (U_MCU.9 <-> U_FLASH.1 via F.Cu -> Via -> B.Cu -> Via -> F.Cu),
    // and MCU.VDD_LOCAL (U_MCU.13 <-> C_BYP.1 on F.Cu).
    connect_pad(
        &mut board,
        "MCU.U_MCU",
        "9",
        "MCU.QSPI_SCLK",
        NetRole::Signal,
    );
    connect_pad(
        &mut board,
        "MCU.U_FLASH",
        "1",
        "MCU.QSPI_SCLK",
        NetRole::Signal,
    );

    connect_pad(
        &mut board,
        "MCU.U_MCU",
        "13",
        "MCU.VDD_LOCAL",
        NetRole::Power,
    );
    connect_pad(
        &mut board,
        "MCU.C_BYP",
        "1",
        "MCU.VDD_LOCAL",
        NetRole::Power,
    );

    // Boundary signal/power nets crossing out to J_EXT + Pour GND net (excluded from boundary_nets!)
    connect_pad(&mut board, "MCU.U_MCU", "1", "BUS_TX", NetRole::Signal);
    connect_pad(&mut board, "J_EXT", "1", "BUS_TX", NetRole::Signal);

    connect_pad(&mut board, "MCU.U_FLASH", "5", "V3_3_MAIN", NetRole::Power);
    connect_pad(&mut board, "J_EXT", "2", "V3_3_MAIN", NetRole::Power);

    connect_pad(&mut board, "MCU.C_BYP", "2", "GND", NetRole::Pour);
    connect_pad(&mut board, "J_EXT", "3", "GND", NetRole::Pour);

    // Route internal copper accurately between exact world pad centers
    let pad_pos = |b: &BoardState, comp_path: &str, pad_num: &str| -> Point2D {
        let comp = b.find_component(comp_path).unwrap();
        b.component_world_pads(comp)
            .into_iter()
            .find(|p| p.pad_number == pad_num)
            .unwrap()
            .center
    };

    let mcu_sclk = pad_pos(&board, "MCU.U_MCU", "9");
    let flash_sclk = pad_pos(&board, "MCU.U_FLASH", "1");
    let via1 = Point2D::new(24.0, mcu_sclk.v);
    let via2 = Point2D::new(26.0, flash_sclk.v);

    board.tracks.push(TrackSegment {
        id: "t_sclk_1".into(),
        net: "MCU.QSPI_SCLK".into(),
        layer: "F.Cu".into(),
        width_mm: 0.2,
        start: mcu_sclk,
        end: via1,
        provenance: Provenance::Manual,
        locked: false,
    });
    board.vias.push(Via {
        id: "v_sclk_1".into(),
        net: "MCU.QSPI_SCLK".into(),
        at: via1,
        diameter_mm: 0.6,
        drill_mm: 0.3,
        layers: ("F.Cu".into(), "B.Cu".into()),
        provenance: Provenance::Manual,
        locked: false,
    });
    board.tracks.push(TrackSegment {
        id: "t_sclk_2".into(),
        net: "MCU.QSPI_SCLK".into(),
        layer: "B.Cu".into(),
        width_mm: 0.2,
        start: via1,
        end: via2,
        provenance: Provenance::Manual,
        locked: false,
    });
    board.vias.push(Via {
        id: "v_sclk_2".into(),
        net: "MCU.QSPI_SCLK".into(),
        at: via2,
        diameter_mm: 0.6,
        drill_mm: 0.3,
        layers: ("F.Cu".into(), "B.Cu".into()),
        provenance: Provenance::Manual,
        locked: false,
    });
    board.tracks.push(TrackSegment {
        id: "t_sclk_3".into(),
        net: "MCU.QSPI_SCLK".into(),
        layer: "F.Cu".into(),
        width_mm: 0.2,
        start: via2,
        end: flash_sclk,
        provenance: Provenance::Manual,
        locked: false,
    });

    let mcu_vdd = pad_pos(&board, "MCU.U_MCU", "13");
    let cap_vdd = pad_pos(&board, "MCU.C_BYP", "1");
    board.tracks.push(TrackSegment {
        id: "t_vdd".into(),
        net: "MCU.VDD_LOCAL".into(),
        layer: "F.Cu".into(),
        width_mm: 0.3,
        start: mcu_vdd,
        end: cap_vdd,
        provenance: Provenance::Manual,
        locked: false,
    });

    // External track leaving the block to J_EXT (must NOT be captured by define_block!)
    let mcu_tx = pad_pos(&board, "MCU.U_MCU", "1");
    let ext_tx = pad_pos(&board, "J_EXT", "1");
    board.tracks.push(TrackSegment {
        id: "t_ext_tx".into(),
        net: "BUS_TX".into(),
        layer: "F.Cu".into(),
        width_mm: 0.2,
        start: mcu_tx,
        end: ext_tx,
        provenance: Provenance::Auto {
            group: "bus".into(),
            phase: 1,
        },
        locked: false,
    });

    assert!(board.net_connectivity("MCU.QSPI_SCLK").is_fully_routed());
    assert!(board.net_connectivity("MCU.VDD_LOCAL").is_fully_routed());

    // Define block with internal copper capture
    let block = define_block(&mut board, "mcu_subsys", &["MCU.*".into()], None, true).unwrap();
    assert_eq!(
        block.members,
        vec![
            "MCU.C_BYP".to_string(),
            "MCU.U_FLASH".to_string(),
            "MCU.U_MCU".to_string()
        ]
    );
    assert_eq!(
        board
            .tracks
            .iter()
            .filter(|t| t.provenance
                == Provenance::Block {
                    id: "mcu_subsys".into()
                })
            .count(),
        4
    );
    assert_eq!(
        board
            .vias
            .iter()
            .filter(|v| v.provenance
                == Provenance::Block {
                    id: "mcu_subsys".into()
                })
            .count(),
        2
    );

    // Move AND rotate the block by 90 degrees CCW to (45.0, 35.0)
    let report = move_block(&mut board, "mcu_subsys", Point2D::new(45.0, 35.0), 90.0).unwrap();
    assert_eq!(report.moved_members.len(), 3);
    assert_eq!(report.transformed_tracks, 4);
    assert_eq!(report.transformed_vias, 2);
    assert_eq!(
        report.boundary_nets,
        vec!["BUS_TX".to_string(), "V3_3_MAIN".to_string()]
    );
    assert!(
        report.diagnostics.is_empty(),
        "Unexpected block diagnostics after move: {:?}",
        report.diagnostics
    );

    // Verify exact pad-to-track alignment and full electrical connectivity after 90-deg rotation!
    let new_mcu_sclk = pad_pos(&board, "MCU.U_MCU", "9");
    let new_flash_sclk = pad_pos(&board, "MCU.U_FLASH", "1");
    let new_mcu_vdd = pad_pos(&board, "MCU.U_MCU", "13");
    let new_cap_vdd = pad_pos(&board, "MCU.C_BYP", "1");

    let seg_sclk_1 = board.tracks.iter().find(|t| t.id == "t_sclk_1").unwrap();
    let seg_sclk_3 = board.tracks.iter().find(|t| t.id == "t_sclk_3").unwrap();
    let seg_vdd = board.tracks.iter().find(|t| t.id == "t_vdd").unwrap();

    assert!(
        seg_sclk_1.start.dist(new_mcu_sclk) < 1e-3,
        "Pad {} vs track start {}",
        new_mcu_sclk.u,
        seg_sclk_1.start.u
    );
    assert!(seg_sclk_3.end.dist(new_flash_sclk) < 1e-3);
    assert!(seg_vdd.start.dist(new_mcu_vdd) < 1e-3);
    assert!(seg_vdd.end.dist(new_cap_vdd) < 1e-3);
    assert!(board.net_connectivity("MCU.QSPI_SCLK").is_fully_routed());
    assert!(board.net_connectivity("MCU.VDD_LOCAL").is_fully_routed());

    // Dissolve block and verify cleanup
    dissolve_block(&mut board, "mcu_subsys").unwrap();
    assert!(board.blocks.is_empty());
    assert!(board.components.iter().all(|c| c.block_id.is_none()));
    assert!(board
        .tracks
        .iter()
        .all(|t| !matches!(t.provenance, Provenance::Block { .. })));
}

#[test]
fn test_deterministic_auto_place_18_components() {
    let build_test_board = || -> BoardState {
        let mut board = BoardState::new(
            "cartridge_auto",
            LayerStackup::two_layer(1.2),
            DesignRules::default(),
        );
        board.outline.outer = Contour::rounded_rect(0.0, 0.0, 64.0, 45.0, 2.0);
        // Internal mounting slot cutout & RF keepout
        board
            .outline
            .cutouts
            .push(Contour::rect(6.0, 6.0, 9.0, 9.0));
        board.keepouts.push(KeepoutZone {
            name: "MECH_POST".into(),
            layers: vec!["*.Cu".into()],
            polygon: Rect2D::new(55.0, 6.0, 59.0, 10.0).to_polygon(),
            forbid_footprints: true,
            forbid_tracks: true,
            forbid_vias: true,
            forbid_copperpour: true,
            router_only: false,
            allow_nets: Vec::new(),
        });

        board.footprints.insert(
            "FP:EDGE20".into(),
            make_connector_footprint("FP:EDGE20", 16, 1.5, 26.0, 4.0),
        );
        board.footprints.insert(
            "FP:USBC".into(),
            make_connector_footprint("FP:USBC", 8, 0.8, 9.0, 5.5),
        );
        board.footprints.insert(
            "FP:QFN32".into(),
            make_qfn_footprint("FP:QFN32", 8, 0.5, 5.0),
        );
        board.footprints.insert(
            "FP:SOIC8".into(),
            make_dual_row_footprint("FP:SOIC8", 4, 1.27, 4.8, 6.2, 5.2),
        );
        board.footprints.insert(
            "FP:TSSOP16".into(),
            make_dual_row_footprint("FP:TSSOP16", 8, 0.65, 5.6, 7.2, 5.6),
        );
        board.footprints.insert(
            "FP:0402".into(),
            make_two_pad_smd_footprint("FP:0402", 1.0, 1.8, 1.1),
        );
        board.footprints.insert(
            "FP:0805".into(),
            make_two_pad_smd_footprint("FP:0805", 1.9, 3.2, 1.8),
        );

        // 1. Locked bottom cartridge connector anchor
        let mut j_edge = new_comp("CART.J_EDGE", "J1", "FP:EDGE20");
        j_edge.placement = Some(Placement::new(32.0, 2.5, 0.0, ComponentSide::Front));
        j_edge.constraint = PlacementConstraint::Locked;
        board.components.push(j_edge);

        // 2. Sliding top-edge USB connector
        let mut j_usb = new_comp("USB.J_USB", "J2", "FP:USBC");
        j_usb.constraint = PlacementConstraint::SlideSegment {
            a: Point2D::new(10.0, 41.5),
            b: Point2D::new(54.0, 41.5),
            rot_deg: Some(180.0),
        };
        board.components.push(j_usb);

        // 3..5. QFN32 MCU + SOIC8 Flash + TSSOP16 Bus Buffer
        board
            .components
            .push(new_comp("MCU.U_MCU", "U1", "FP:QFN32"));
        board
            .components
            .push(new_comp("MCU.U_FLASH", "U2", "FP:SOIC8"));
        board
            .components
            .push(new_comp("BUS.U_BUF", "U3", "FP:TSSOP16"));

        // 6..9. 4 Decoupling capacitors in nearby_groups
        for idx in 1..=3 {
            board.components.push(new_comp(
                &format!("MCU.C_DEC{idx}"),
                &format!("C{idx}"),
                "FP:0402",
            ));
        }
        board
            .components
            .push(new_comp("BUS.C_DEC4", "C4", "FP:0402"));

        // 10..18. 9 Passives (including 1 RegionBox-constrained bulk cap and 1 DNP test resistor)
        let mut c_bulk = new_comp("PWR.C_BULK1", "C5", "FP:0805");
        c_bulk.constraint = PlacementConstraint::RegionBox {
            rect: Rect2D::new(10.0, 30.0, 25.0, 38.0),
        };
        board.components.push(c_bulk);
        board
            .components
            .push(new_comp("PWR.C_BULK2", "C6", "FP:0805"));

        for idx in 1..=6 {
            let mut r = new_comp(&format!("IO.R{idx}"), &format!("R{idx}"), "FP:0402");
            if idx == 6 {
                r.dnp = true;
            }
            board.components.push(r);
        }
        board.components.push(new_comp("MCU.Y1", "Y1", "FP:0805"));

        assert_eq!(board.components.len(), 18);

        // Wire up realistic cartridge connectivity
        // Edge <-> Bus Buffer <-> MCU
        for b in 0..8 {
            let edge_pin = (b + 1).to_string();
            let buf_a = (b + 1).to_string();
            let buf_b = (b + 9).to_string();
            let mcu_pin = (b + 9).to_string(); // South side of MCU
            connect_pad(
                &mut board,
                "CART.J_EDGE",
                &edge_pin,
                &format!("CART_D[{b}]"),
                NetRole::Signal,
            );
            connect_pad(
                &mut board,
                "BUS.U_BUF",
                &buf_a,
                &format!("CART_D[{b}]"),
                NetRole::Signal,
            );
            connect_pad(
                &mut board,
                "BUS.U_BUF",
                &buf_b,
                &format!("MCU_D[{b}]"),
                NetRole::Signal,
            );
            connect_pad(
                &mut board,
                "MCU.U_MCU",
                &mcu_pin,
                &format!("MCU_D[{b}]"),
                NetRole::Signal,
            );
        }

        // USB <-> R1/R2 <-> MCU north side
        connect_pad(&mut board, "USB.J_USB", "3", "USB_DP_RAW", NetRole::Signal);
        connect_pad(&mut board, "IO.R1", "1", "USB_DP_RAW", NetRole::Signal);
        connect_pad(&mut board, "IO.R1", "2", "USB_DP", NetRole::Signal);
        connect_pad(&mut board, "MCU.U_MCU", "27", "USB_DP", NetRole::Signal);

        connect_pad(&mut board, "USB.J_USB", "4", "USB_DM_RAW", NetRole::Signal);
        connect_pad(&mut board, "IO.R2", "1", "USB_DM_RAW", NetRole::Signal);
        connect_pad(&mut board, "IO.R2", "2", "USB_DM", NetRole::Signal);
        connect_pad(&mut board, "MCU.U_MCU", "28", "USB_DM", NetRole::Signal);

        // QSPI Flash <-> MCU east side
        for q in 0..4 {
            connect_pad(
                &mut board,
                "MCU.U_MCU",
                &(17 + q).to_string(),
                &format!("MCU.QSPI[{q}]"),
                NetRole::Signal,
            );
            connect_pad(
                &mut board,
                "MCU.U_FLASH",
                &(1 + q).to_string(),
                &format!("MCU.QSPI[{q}]"),
                NetRole::Signal,
            );
        }

        // Crystal & pull-ups
        connect_pad(&mut board, "MCU.Y1", "1", "MCU.XIN", NetRole::Signal);
        connect_pad(&mut board, "MCU.U_MCU", "2", "MCU.XIN", NetRole::Signal);
        connect_pad(&mut board, "MCU.Y1", "2", "MCU.XOUT", NetRole::Signal);
        connect_pad(&mut board, "MCU.U_MCU", "3", "MCU.XOUT", NetRole::Signal);

        for r_idx in 3..=6 {
            let mcu_p = (3 + r_idx).to_string();
            connect_pad(
                &mut board,
                &format!("IO.R{r_idx}"),
                "1",
                &format!("GPIO_SIG_{r_idx}"),
                NetRole::Signal,
            );
            connect_pad(
                &mut board,
                "MCU.U_MCU",
                &mcu_p,
                &format!("GPIO_SIG_{r_idx}"),
                NetRole::Signal,
            );
            connect_pad(
                &mut board,
                &format!("IO.R{r_idx}"),
                "2",
                "V3_3",
                NetRole::Power,
            );
        }

        // Power & decoupling supplies
        connect_pad(&mut board, "USB.J_USB", "1", "VBUS", NetRole::Power);
        connect_pad(&mut board, "PWR.C_BULK1", "1", "VBUS", NetRole::Power);
        connect_pad(&mut board, "PWR.C_BULK1", "2", "GND", NetRole::Pour);
        connect_pad(&mut board, "PWR.C_BULK2", "1", "V3_3", NetRole::Power);
        connect_pad(&mut board, "PWR.C_BULK2", "2", "GND", NetRole::Pour);

        connect_pad(&mut board, "MCU.U_MCU", "1", "V3_3_IO_W", NetRole::Power);
        connect_pad(&mut board, "MCU.C_DEC1", "1", "V3_3_IO_W", NetRole::Power);
        connect_pad(&mut board, "MCU.C_DEC1", "2", "GND", NetRole::Pour);

        connect_pad(&mut board, "MCU.U_MCU", "24", "V3_3_IO_E", NetRole::Power);
        connect_pad(&mut board, "MCU.C_DEC2", "1", "V3_3_IO_E", NetRole::Power);
        connect_pad(&mut board, "MCU.C_DEC2", "2", "GND", NetRole::Pour);

        connect_pad(&mut board, "MCU.U_MCU", "32", "V1_1_CORE", NetRole::Power);
        connect_pad(&mut board, "MCU.C_DEC3", "1", "V1_1_CORE", NetRole::Power);
        connect_pad(&mut board, "MCU.C_DEC3", "2", "GND", NetRole::Pour);

        connect_pad(&mut board, "BUS.U_BUF", "16", "V3_3", NetRole::Power);
        connect_pad(&mut board, "BUS.C_DEC4", "1", "V3_3", NetRole::Power);
        connect_pad(&mut board, "BUS.C_DEC4", "2", "GND", NetRole::Pour);

        board.nearby_groups.push(NearbyConstraint {
            hub_wire: "V3_3_IO_W".into(),
            hub_path: "MCU.U_MCU".into(),
            members: vec!["MCU.C_DEC1".into()],
            pads: Vec::new(),
            max_distance_mm: Some(4.0),
        });
        board.nearby_groups.push(NearbyConstraint {
            hub_wire: "V3_3_IO_E".into(),
            hub_path: "MCU.U_MCU".into(),
            members: vec!["MCU.C_DEC2".into()],
            pads: Vec::new(),
            max_distance_mm: Some(4.0),
        });
        board.nearby_groups.push(NearbyConstraint {
            hub_wire: "V1_1_CORE".into(),
            hub_path: "MCU.U_MCU".into(),
            members: vec!["MCU.C_DEC3".into()],
            pads: Vec::new(),
            max_distance_mm: Some(4.0),
        });
        board.nearby_groups.push(NearbyConstraint {
            hub_wire: "V3_3".into(),
            hub_path: "BUS.U_BUF".into(),
            members: vec!["BUS.C_DEC4".into()],
            pads: Vec::new(),
            max_distance_mm: Some(4.0),
        });

        board
    };

    let cfg = AutoPlaceConfig {
        seed: 20261229,
        only_unplaced: false,
        component_patterns: vec!["*".into()],
        iterations: 2500,
        channel_margin_mm: 0.8,
        ..AutoPlaceConfig::default()
    };

    let mut board_a = build_test_board();
    let mut board_b = build_test_board();

    let report_a = auto_place(&mut board_a, &cfg).unwrap();
    let report_b = auto_place(&mut board_b, &cfg).unwrap();

    assert_eq!(report_a.movable_components, 17);
    assert!(report_a.final_cost <= report_a.initial_cost);
    assert!(
        report_a.validation.unplaced_components.is_empty(),
        "Unplaced components remained: {:?}",
        report_a.validation.unplaced_components
    );
    assert!(
        report_a.validation.overlaps.is_empty(),
        "Courtyard overlaps remained: {:?}",
        report_a.validation.overlaps
    );
    assert!(
        report_a.validation.out_of_outline.is_empty(),
        "Out of outline violations: {:?}",
        report_a.validation.out_of_outline
    );
    assert!(
        report_a.validation.keepout_violations.is_empty(),
        "Keepout violations: {:?}",
        report_a.validation.keepout_violations
    );
    assert!(
        report_a.validation.decouple_violations.is_empty(),
        "Decoupling distance violations: {:?}",
        report_a.validation.decouple_violations
    );
    assert_eq!(report_a.validation.decouple_measurements.len(), 4);
    for dm in &report_a.validation.decouple_measurements {
        assert!(
            dm.measured_mm <= dm.limit_mm,
            "Bypass cap {} measured {} > {}",
            dm.cap_path,
            dm.measured_mm,
            dm.limit_mm
        );
    }

    // Verify constraints were strictly respected
    let edge_pl = board_a
        .find_component("CART.J_EDGE")
        .unwrap()
        .placement
        .unwrap();
    assert_eq!(
        edge_pl,
        Placement::new(32.0, 2.5, 0.0, ComponentSide::Front)
    );

    let usb_pl = board_a
        .find_component("USB.J_USB")
        .unwrap()
        .placement
        .unwrap();
    assert!((usb_pl.v - 41.5).abs() < 1e-4);
    assert!(usb_pl.u >= 10.0 && usb_pl.u <= 54.0);
    assert!((usb_pl.rot_deg - 180.0).abs() < 1e-4);

    let bulk_pl = board_a
        .find_component("PWR.C_BULK1")
        .unwrap()
        .placement
        .unwrap();
    assert!(Rect2D::new(10.0, 30.0, 25.0, 38.0).contains(bulk_pl.position()));

    // Verify DNP resistor was also placed cleanly
    assert!(board_a.find_component("IO.R6").unwrap().placement.is_some());

    // Determinism across repeated runs with identical seed
    assert_eq!(report_a, report_b);
    for (ca, cb) in board_a.components.iter().zip(board_b.components.iter()) {
        assert_eq!(ca.placement, cb.placement, "Mismatch on {}", ca.path);
    }
}

#[test]
fn test_estimate_routing_capacity_narrow_gap_and_usb_slide_relief() {
    let mut board = BoardState::new(
        "kinema_issue_23",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 64.0, 45.0);

    // QFN MCU courtyard is (6.0/2 + 0.6)*2 = 7.2 x 7.2 mm -> [26.4..33.6, 28.4..35.6] at (30, 32)
    board.footprints.insert(
        "FP:QFN56".into(),
        make_qfn_footprint("FP:QFN56", 14, 0.4, 6.0),
    );
    // USB-C courtyard is 10.0 x 5.0 mm -> [25.0..35.0, 37.1..42.1] at (30, 39.6)
    // Gap between U_MCU top (35.6) and J_USB bottom (37.1) is 1.50 mm!
    // At default pitch (0.20 + 0.15 = 0.35 mm), 2-layer capacity = floor(1.50/0.35)*2 = 4*2 = 8 tracks < 13!
    board.footprints.insert(
        "FP:USBC".into(),
        make_connector_footprint("FP:USBC", 6, 0.8, 10.0, 5.0),
    );
    board.footprints.insert(
        "FP:BANK".into(),
        make_dual_row_footprint("FP:BANK", 14, 0.45, 4.0, 6.0, 7.5),
    );

    board
        .components
        .push(new_comp("MCU.U_MCU", "U1", "FP:QFN56"));
    board.components.push(new_comp("J_USB", "J1", "FP:USBC"));
    board
        .components
        .push(new_comp("CART.U_LEFT", "U2", "FP:BANK"));
    board
        .components
        .push(new_comp("CART.U_RIGHT", "U3", "FP:BANK"));

    set_placement(
        &mut board,
        "MCU.U_MCU",
        Placement::new(30.0, 32.0, 0.0, ComponentSide::Front),
        Some(PlacementConstraint::Locked),
    )
    .unwrap();
    set_placement(
        &mut board,
        "J_USB",
        Placement::new(30.0, 39.6, 180.0, ComponentSide::Front),
        Some(PlacementConstraint::SlideSegment {
            a: Point2D::new(10.0, 39.6),
            b: Point2D::new(54.0, 39.6),
            rot_deg: Some(180.0),
        }),
    )
    .unwrap();
    set_placement(
        &mut board,
        "CART.U_LEFT",
        Placement::new(12.0, 36.4, 0.0, ComponentSide::Front),
        Some(PlacementConstraint::Locked),
    )
    .unwrap();
    set_placement(
        &mut board,
        "CART.U_RIGHT",
        Placement::new(50.0, 36.4, 0.0, ComponentSide::Front),
        Some(PlacementConstraint::Locked),
    )
    .unwrap();

    // 13 CHR nets crossing horizontally through the 1.5 mm gap between MCU.U_MCU and J_USB
    for idx in 0..13 {
        let net_name = format!("CHR[{idx}]");
        let pin = (idx + 1).to_string();
        connect_pad(&mut board, "CART.U_LEFT", &pin, &net_name, NetRole::Signal);
        connect_pad(&mut board, "CART.U_RIGHT", &pin, &net_name, NetRole::Signal);
    }

    let before = estimate_routing_capacity(&board);
    assert!(
        before.deficit_cuts >= 1,
        "Expected channel capacity deficit before sliding USB connector, got: {before:#?}"
    );
    let top_cut = &before.bottleneck_cuts[0];
    assert_eq!(
        top_cut.between,
        ("J_USB".to_string(), "MCU.U_MCU".to_string())
    );
    assert_eq!(top_cut.requested_tracks, 13);
    assert_eq!(top_cut.total_estimated_capacity, 8);
    assert!(top_cut.requested_tracks > top_cut.total_estimated_capacity);
    assert_eq!(top_cut.crossing_nets.len(), 13);
    assert!(before
        .diagnostics
        .iter()
        .any(|d| d.code == codes::CHANNEL_CAPACITY_DEFICIT));

    // Slide J_USB away along the top edge into the open bay at u = 41.0!
    move_component(
        &mut board,
        "J_USB",
        Point2D::new(41.0, 39.6),
        None,
        false,
        false,
    )
    .unwrap();

    let after = estimate_routing_capacity(&board);
    assert_eq!(
        after.deficit_cuts, 0,
        "Expected deficit to disappear after sliding J_USB, got: {after:#?}"
    );
    assert!(!after
        .diagnostics
        .iter()
        .any(|d| d.code == codes::CHANNEL_CAPACITY_DEFICIT));
    assert!(after.placement_score < before.placement_score);
}

#[test]
fn test_estimate_mcu_north_pads_bus_and_locked_track_keepout_capacity_reduction() {
    let mut board = BoardState::new(
        "mcu_escape_bus",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 64.0, 45.0);
    board.footprints.insert(
        "FP:QFN56".into(),
        make_qfn_footprint("FP:QFN56", 14, 0.4, 6.0),
    );
    board.footprints.insert(
        "FP:USBC".into(),
        make_connector_footprint("FP:USBC", 6, 0.8, 10.0, 5.0),
    );
    board.footprints.insert(
        "FP:BANK".into(),
        make_dual_row_footprint("FP:BANK", 14, 0.45, 4.0, 6.0, 7.5),
    );

    board
        .components
        .push(new_comp("MCU.U_MCU", "U1", "FP:QFN56"));
    board.components.push(new_comp("J_USB", "J1", "FP:USBC"));
    board
        .components
        .push(new_comp("CART.U_RIGHT", "U2", "FP:BANK"));

    set_placement(
        &mut board,
        "MCU.U_MCU",
        Placement::new(30.0, 32.0, 0.0, ComponentSide::Front),
        Some(PlacementConstraint::Locked),
    )
    .unwrap();
    set_placement(
        &mut board,
        "J_USB",
        Placement::new(30.0, 39.6, 180.0, ComponentSide::Front),
        Some(PlacementConstraint::SlideSegment {
            a: Point2D::new(10.0, 39.6),
            b: Point2D::new(54.0, 39.6),
            rot_deg: Some(180.0),
        }),
    )
    .unwrap();
    set_placement(
        &mut board,
        "CART.U_RIGHT",
        Placement::new(52.0, 37.0, 0.0, ComponentSide::Front),
        Some(PlacementConstraint::Locked),
    )
    .unwrap();

    // Connect 13 CHR nets directly from MCU North-edge pads (43..55) to CART.U_RIGHT (1..13)
    for idx in 0..13 {
        let net_name = format!("CHR[{idx}]");
        let mcu_north_pad = (43 + idx).to_string();
        let right_pad = (1 + idx).to_string();
        connect_pad(
            &mut board,
            "MCU.U_MCU",
            &mcu_north_pad,
            &net_name,
            NetRole::Signal,
        );
        connect_pad(
            &mut board,
            "CART.U_RIGHT",
            &right_pad,
            &net_name,
            NetRole::Signal,
        );
    }

    // Add a locked power trace running horizontally through the gap on F.Cu
    board.tracks.push(TrackSegment {
        id: "pwr_lock".into(),
        net: "VBUS_LOCKED".into(),
        layer: "F.Cu".into(),
        width_mm: 0.55,
        start: Point2D::new(20.0, 36.35),
        end: Point2D::new(40.0, 36.35),
        provenance: Provenance::Manual,
        locked: true,
    });

    let est = estimate_routing_capacity(&board);
    assert!(est.deficit_cuts >= 1);
    let cut = est
        .bottleneck_cuts
        .iter()
        .find(|c| c.between == ("J_USB".into(), "MCU.U_MCU".into()))
        .expect("Expected cut between J_USB and MCU.U_MCU");
    assert_eq!(cut.requested_tracks, 13);
    // Locked 0.55 mm + 0.15 mm clearance = 0.70 mm subtracted from 1.50 mm on F.Cu -> 0.80 / 0.35 = 2 lanes on F.Cu, 4 on B.Cu!
    assert_eq!(cut.per_layer_capacity.get("F.Cu"), Some(&2));
    assert_eq!(cut.per_layer_capacity.get("B.Cu"), Some(&4));
    assert_eq!(cut.total_estimated_capacity, 6);

    // Slide J_USB away along top edge -> deficit disappears!
    move_component(
        &mut board,
        "J_USB",
        Point2D::new(10.0, 39.6),
        None,
        false,
        false,
    )
    .unwrap();
    let est_after = estimate_routing_capacity(&board);
    assert_eq!(est_after.deficit_cuts, 0);
}

#[test]
fn test_double_sided_edge_connector_back_collision_and_slide_overhang() {
    let mut board = BoardState::new(
        "edge_and_slide",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 40.0, 30.0);

    // 1. Double-sided edge connector (`F.CrtYd` + `B.CrtYd` in `raw_kicad_mod`)
    let mut edge_fp = make_two_pad_smd_footprint("FP:EDGE_2SIDE", 2.54, 10.0, 6.0);
    edge_fp.raw_kicad_mod =
        Some("(footprint \"EDGE\" (fp_line (start -5 -3) (end 5 3) (layer \"B.CrtYd\")))".into());
    board.footprints.insert("FP:EDGE_2SIDE".into(), edge_fp);

    // 2. Overhanging USB-C connector: pads at y = +1.0 (inside board), courtyard overhangs to y = -2.5 (outside board!)
    board.footprints.insert(
        "FP:USBC_OVERHANG".into(),
        FootprintDef {
            footprint_id: "FP:USBC_OVERHANG".into(),
            pads: vec![
                PadDef {
                    number: "1".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: -1.0,
                    local_y: -1.0,
                    local_angle_deg: 0.0,
                    size_w: 0.5,
                    size_h: 0.8,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
                PadDef {
                    number: "2".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: 1.0,
                    local_y: -1.0,
                    local_angle_deg: 0.0,
                    size_w: 0.5,
                    size_h: 0.8,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
            ],
            courtyards: vec![vec![(-4.0, -1.8), (4.0, -1.8), (4.0, 2.5), (-4.0, 2.5)]],
            silk_lines: Vec::new(),
            fab_lines: Vec::new(),
            raw_kicad_mod: None,
            ..Default::default()
        },
    );
    board.footprints.insert(
        "FP:C0402".into(),
        make_two_pad_smd_footprint("FP:C0402", 1.0, 1.8, 1.1),
    );

    board.components.push(ComponentInstance {
        uuid: "u_edge".into(),
        path: "CART.J_EDGE".into(),
        module_name: "Edge".into(),
        refdes: "J1".into(),
        value: "EDGE".into(),
        footprint_id: "FP:EDGE_2SIDE".into(),
        mpn: None,
        dnp: false,
        properties: Default::default(),
        pads: Vec::new(),
        placement: Some(Placement::new(20.0, 4.0, 0.0, ComponentSide::Front)),
        constraint: PlacementConstraint::Locked,
        block_id: None,
        silk: None,
    });

    // USB-C placed on SlideSegment along bottom edge v = 1.0 -> courtyard overhangs down to v = -1.5,
    // while anchor (20.0, 1.0) and pads (v = 2.0) lie strictly inside [0..40, 0..30]!
    board.components.push(ComponentInstance {
        uuid: "u_usb".into(),
        path: "USB.J_USB".into(),
        module_name: "USBC".into(),
        refdes: "J2".into(),
        value: "USBC".into(),
        footprint_id: "FP:USBC_OVERHANG".into(),
        mpn: None,
        dnp: false,
        properties: Default::default(),
        pads: Vec::new(),
        placement: Some(Placement::new(32.0, 1.0, 0.0, ComponentSide::Front)),
        constraint: PlacementConstraint::SlideSegment {
            a: Point2D::new(30.0, 1.0),
            b: Point2D::new(35.0, 1.0),
            rot_deg: Some(0.0),
        },
        block_id: None,
        silk: None,
    });

    // Back-side capacitor overlapping J_EDGE's B.CrtYd at (20.0, 4.0)
    board.components.push(ComponentInstance {
        uuid: "u_cap".into(),
        path: "DEC.C_BACK".into(),
        module_name: "Cap".into(),
        refdes: "C1".into(),
        value: "100nF".into(),
        footprint_id: "FP:C0402".into(),
        mpn: None,
        dnp: false,
        properties: Default::default(),
        pads: Vec::new(),
        placement: Some(Placement::new(20.0, 4.0, 0.0, ComponentSide::Back)),
        constraint: PlacementConstraint::Free,
        block_id: None,
        silk: None,
    });

    let val = validate_placement(&board);
    assert!(
        val.out_of_outline.is_empty(),
        "SlideSegment overhanging connector with in-board pads must not trigger OUT_OF_OUTLINE: {:?}",
        val.out_of_outline
    );
    assert_eq!(
        val.overlaps.len(),
        1,
        "Back component over double-sided B.CrtYd edge connector must trigger overlap"
    );

    // Move C_BACK off the edge connector tongue -> completely clean!
    move_component(
        &mut board,
        "DEC.C_BACK",
        Point2D::new(20.0, 15.0),
        None,
        false,
        false,
    )
    .unwrap();
    let val_clean = validate_placement(&board);
    assert!(
        val_clean.is_clean(),
        "expected clean validation, got: {val_clean:?}"
    );
}

#[test]
fn test_auto_place_with_locked_violation_stays_fast_and_clean() {
    // Issue #5: a hard violation between two *locked* parts used to force exhaustive O(N^2)
    // polish passes over every movable part. The incremental cost model must keep this fast
    // and leave the movable parts violation-free.
    let mut board = BoardState::new(
        "locked_overlap",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 70.0, 50.0);
    board.footprints.insert(
        "FP:QFN32".into(),
        make_qfn_footprint("FP:QFN32", 8, 0.5, 5.0),
    );
    board.footprints.insert(
        "FP:C0402".into(),
        make_two_pad_smd_footprint("FP:C0402", 1.0, 1.6, 0.9),
    );
    board.footprints.insert(
        "FP:CONN".into(),
        make_connector_footprint("FP:CONN", 6, 2.0, 13.0, 3.0),
    );

    // Two locked connectors overlapping each other (an unfixable, unrelated violation).
    for (path, u) in [("J1", 20.0), ("J2", 24.0)] {
        let mut c = new_comp(path, path, "FP:CONN");
        c.placement = Some(Placement::new(u, 45.0, 0.0, ComponentSide::Front));
        c.constraint = PlacementConstraint::Locked;
        board.components.push(c);
    }
    for m in 0..4 {
        let u = format!("M{m}.U1");
        board
            .components
            .push(new_comp(&u, &format!("U{m}"), "FP:QFN32"));
        for k in 0..8 {
            let cpath = format!("M{m}.C{k}");
            board
                .components
                .push(new_comp(&cpath, &format!("C{}", m * 10 + k), "FP:C0402"));
            connect_pad(
                &mut board,
                &u,
                &(k * 4 + 1).to_string(),
                &format!("M{m}.V{k}"),
                NetRole::Power,
            );
            connect_pad(
                &mut board,
                &cpath,
                "1",
                &format!("M{m}.V{k}"),
                NetRole::Power,
            );
            connect_pad(&mut board, &cpath, "2", "GND", NetRole::Pour);
            connect_pad(
                &mut board,
                &u,
                &(k * 4 + 2).to_string(),
                &format!("SIG{m}_{k}"),
                NetRole::Signal,
            );
            connect_pad(
                &mut board,
                "J1",
                &((k % 6) + 1).to_string(),
                &format!("SIG{m}_{k}"),
                NetRole::Signal,
            );
        }
        board.nearby_groups.push(NearbyConstraint {
            hub_wire: format!("M{m}.V"),
            hub_path: u.clone(),
            members: (0..8).map(|k| format!("M{m}.C{k}")).collect(),
            pads: Vec::new(),
            max_distance_mm: Some(4.0),
        });
    }

    let started = std::time::Instant::now();
    let rep = auto_place(
        &mut board,
        &AutoPlaceConfig {
            iterations: 1500,
            ..AutoPlaceConfig::default()
        },
    )
    .expect("auto_place");
    let elapsed = started.elapsed().as_secs_f64();
    assert_eq!(rep.movable_components, 36);

    // Only the unfixable locked pair may remain overlapping.
    for ov in &rep.validation.overlaps {
        let pair = [ov.instance_a.as_str(), ov.instance_b.as_str()];
        assert!(
            pair.contains(&"J1") && pair.contains(&"J2"),
            "unexpected movable overlap {ov:?}"
        );
    }
    assert!(elapsed < 60.0, "place-auto took {elapsed:.1}s");

    // Wall-clock budget is honoured.
    let started = std::time::Instant::now();
    auto_place(
        &mut board,
        &AutoPlaceConfig {
            iterations: 2_000_000,
            max_seconds: Some(1.0),
            seed: 7,
            ..AutoPlaceConfig::default()
        },
    )
    .expect("budgeted auto_place");
    assert!(started.elapsed().as_secs_f64() < 8.0);
}

#[test]
fn test_channel_margin_applies_to_decoupling_caps_and_avoids_overlaps() {
    // Issue #14: exempting (hub, cap) pairs from channel_margin_mm let decoupling caps pack
    // closer to a dense QFN as --channel-margin grew (leaving a moat vacated by other parts),
    // and dense channel margins could strand overlapping pairs in greedy zero-temp polish.
    let build_board = || -> BoardState {
        let mut board = BoardState::new(
            "dense_qfn80",
            LayerStackup::two_layer(1.6),
            DesignRules::jlcpcb_2layer(),
        );
        board.outline.outer = Contour::rounded_rect(0.0, 0.0, 66.0, 63.0, 1.5);
        board.footprints.insert(
            "FP:QFN80".into(),
            make_qfn_footprint("FP:QFN80", 20, 0.4, 10.0),
        );
        board.footprints.insert(
            "FP:SOIC8".into(),
            make_dual_row_footprint("FP:SOIC8", 4, 1.27, 4.8, 6.2, 5.2),
        );
        board.footprints.insert(
            "FP:C0402".into(),
            make_two_pad_smd_footprint("FP:C0402", 1.0, 1.6, 0.9),
        );
        board.footprints.insert(
            "FP:R0402".into(),
            make_two_pad_smd_footprint("FP:R0402", 1.0, 1.6, 0.9),
        );
        board.footprints.insert(
            "FP:CONN16".into(),
            make_connector_footprint("FP:CONN16", 16, 2.0, 34.0, 5.0),
        );
        board.footprints.insert(
            "FP:USBC".into(),
            make_connector_footprint("FP:USBC", 8, 0.8, 9.0, 5.5),
        );

        let mut j1 = new_comp("EDGE.J1", "J1", "FP:CONN16");
        j1.placement = Some(Placement::new(33.0, 4.0, 0.0, ComponentSide::Front));
        j1.constraint = PlacementConstraint::Locked;
        board.components.push(j1);

        let mut j2 = new_comp("USB.J2", "J2", "FP:USBC");
        j2.placement = Some(Placement::new(33.0, 58.0, 180.0, ComponentSide::Front));
        j2.constraint = PlacementConstraint::Locked;
        board.components.push(j2);

        board
            .components
            .push(new_comp("MCU.U_MCU", "U3", "FP:QFN80"));
        board
            .components
            .push(new_comp("MCU.U_FLASH", "U4", "FP:SOIC8"));

        for k in 0..25 {
            let cap = format!("MCU.C_DEC{k}");
            board
                .components
                .push(new_comp(&cap, &format!("C{k}"), "FP:C0402"));
            let mcu_pin = ((k * 3) % 80 + 1).to_string();
            let net = if k % 3 == 0 { "MCU.V1_1" } else { "V3_D" };
            connect_pad(&mut board, "MCU.U_MCU", &mcu_pin, net, NetRole::Power);
            connect_pad(&mut board, &cap, "1", net, NetRole::Power);
            connect_pad(&mut board, &cap, "2", "GND", NetRole::Pour);
        }
        board.nearby_groups.push(NearbyConstraint {
            hub_wire: "V3_D".into(),
            hub_path: "MCU.U_MCU".into(),
            members: (0..25)
                .filter(|k| k % 3 != 0)
                .map(|k| format!("MCU.C_DEC{k}"))
                .collect(),
            pads: Vec::new(),
            max_distance_mm: Some(4.5),
        });
        board.nearby_groups.push(NearbyConstraint {
            hub_wire: "MCU.V1_1".into(),
            hub_path: "MCU.U_MCU".into(),
            members: (0..25)
                .filter(|k| k % 3 == 0)
                .map(|k| format!("MCU.C_DEC{k}"))
                .collect(),
            pads: Vec::new(),
            max_distance_mm: Some(4.5),
        });

        for k in 0..40 {
            let r = format!("BUS.R{k}");
            let mut comp = new_comp(&r, &format!("R{k}"), "FP:R0402");
            if k >= 30 {
                comp.constraint = PlacementConstraint::RegionBox {
                    rect: Rect2D::new(45.0, 20.0, 62.0, 48.0),
                };
            }
            board.components.push(comp);
            let mcu_pin = ((k * 2) % 80 + 1).to_string();
            let sig = format!("G[{k}]");
            connect_pad(&mut board, "MCU.U_MCU", &mcu_pin, &sig, NetRole::Signal);
            connect_pad(&mut board, &r, "1", &sig, NetRole::Signal);
            connect_pad(
                &mut board,
                "EDGE.J1",
                &((k % 16) + 1).to_string(),
                &format!("EXT[{k}]"),
                NetRole::Signal,
            );
            connect_pad(&mut board, &r, "2", &format!("EXT[{k}]"), NetRole::Signal);
        }
        for q in 0..4 {
            let net = format!("QSPI[{q}]");
            connect_pad(
                &mut board,
                "MCU.U_MCU",
                &(10 + q).to_string(),
                &net,
                NetRole::Signal,
            );
            connect_pad(
                &mut board,
                "MCU.U_FLASH",
                &(1 + q).to_string(),
                &net,
                NetRole::Signal,
            );
        }
        board
    };

    let median_decouple = |rep: &kinection_place::AutoPlaceReport| -> f64 {
        let mut ds: Vec<f64> = rep
            .validation
            .decouple_measurements
            .iter()
            .map(|m| m.measured_mm)
            .collect();
        ds.sort_by(|a, b| a.partial_cmp(b).unwrap());
        ds[ds.len() / 2]
    };

    let mut b_small = build_board();
    let rep_small = auto_place(
        &mut b_small,
        &AutoPlaceConfig {
            channel_margin_mm: 0.8,
            iterations: 2500,
            seed: 42,
            ..AutoPlaceConfig::default()
        },
    )
    .expect("auto_place 0.8");
    assert!(
        rep_small.validation.overlaps.is_empty(),
        "0.8 overlaps: {:?}",
        rep_small.validation.overlaps
    );
    assert!(
        rep_small.validation.out_of_outline.is_empty(),
        "0.8 out_of_outline: {:?}",
        rep_small.validation.out_of_outline
    );
    assert!(
        rep_small.validation.decouple_violations.is_empty(),
        "0.8 decouple_violations: {:?}",
        rep_small.validation.decouple_violations
    );

    let mut b_large = build_board();
    let rep_large = auto_place(
        &mut b_large,
        &AutoPlaceConfig {
            channel_margin_mm: 2.5,
            iterations: 2500,
            seed: 42,
            ..AutoPlaceConfig::default()
        },
    )
    .expect("auto_place 2.5");
    assert!(
        rep_large.validation.overlaps.is_empty(),
        "2.5 overlaps: {:?}",
        rep_large.validation.overlaps
    );
    assert!(
        rep_large.validation.out_of_outline.is_empty(),
        "2.5 out_of_outline: {:?}",
        rep_large.validation.out_of_outline
    );
    assert!(
        rep_large.validation.decouple_violations.is_empty(),
        "2.5 decouple_violations: {:?}",
        rep_large.validation.decouple_violations
    );

    let med_small = median_decouple(&rep_small);
    let med_large = median_decouple(&rep_large);
    assert!(
        med_large > med_small,
        "expected channel_margin 2.5 median ({med_large:.3} mm) > 0.8 median ({med_small:.3} mm)"
    );
}
