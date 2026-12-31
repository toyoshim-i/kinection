use kinection_kicad::{
    export_gerbers_and_fab, export_kicad_pcb, export_kicad_pro_and_dru, format_sexpr, parse_sexpr,
    resolve_footprint, run_kicad_drc, sync_board_from_ir, sync_board_from_netlist, write_kicad_pcb,
    FootprintSearchConfig, KicadError, Sexpr,
};
use kinection_model::codes;
use kinection_model::geom::{Contour, Point2D, Rect2D};
use kinection_model::{
    BoardOutline, BoardState, ComponentInstance, ComponentPadBinding, ComponentSide, CopperZone,
    DesignRules, FootprintDef, KeepoutZone, LayerStackup, MaxLengthConstraint, NetDef, NetRole,
    PadDef, PadKind, PadRef, PadShape, Placement, PlacementConstraint, Provenance,
    RelocatableBlock, SilkOverride, SkewGroupConstraint, TrackSegment, Via,
};
use std::collections::BTreeMap;
use std::fs;
use tempfile::TempDir;

#[test]
fn test_real_kicad_mod_roundtrip_and_search_paths() {
    let cfg = FootprintSearchConfig::default();
    let fp = resolve_footprint("Resistor_SMD:R_0402_1005Metric", &cfg)
        .expect("resolve R_0402 from system library");
    let raw = fp.raw_kicad_mod.as_deref().unwrap();
    let ast = parse_sexpr(raw).expect("parse real .kicad_mod");
    let formatted = format_sexpr(&ast);
    let reparsed = parse_sexpr(&formatted).expect("reparse formatted .kicad_mod");
    assert_eq!(ast, reparsed);
    assert_eq!(formatted, format_sexpr(&reparsed));

    // Also test direct `<Library>.pretty` directory in `search_paths`
    let tmp = TempDir::new().unwrap();
    let pretty_dir = tmp.path().join("DirectLib.pretty");
    fs::create_dir_all(&pretty_dir).unwrap();
    fs::write(pretty_dir.join("PartA.kicad_mod"), raw).unwrap();

    let cfg_direct = FootprintSearchConfig {
        search_paths: vec![pretty_dir],
        ..Default::default()
    };
    let resolved_direct =
        resolve_footprint("DirectLib:PartA", &cfg_direct).expect("resolve from direct .pretty dir");
    assert_eq!(resolved_direct.pads.len(), 2);

    // Custom string escaping roundtrip
    let tricky = Sexpr::list(vec![
        Sexpr::sym("test"),
        Sexpr::str("quote:\" slash:\\ newline:\n tab:\t end"),
    ]);
    let s = format_sexpr(&tricky);
    assert_eq!(parse_sexpr(&s).unwrap(), tricky);
}

#[test]
fn test_incremental_sync_preserves_state_and_fails_atomically() {
    let tmp = TempDir::new().unwrap();
    let custom_pretty = tmp.path().join("libs").join("Custom.pretty");
    fs::create_dir_all(&custom_pretty).unwrap();

    // Copy R_0402 into Custom.pretty as Custom:R0402 so we can test kinema.toml `[kicad]` search_paths
    let sys_r0402 = resolve_footprint(
        "Resistor_SMD:R_0402_1005Metric",
        &FootprintSearchConfig::default(),
    )
    .unwrap();
    fs::write(
        custom_pretty.join("R0402.kicad_mod"),
        sys_r0402.raw_kicad_mod.as_deref().unwrap(),
    )
    .unwrap();

    let kinema_toml = r#"
[project]
name = "cartridge_demo"

[kicad]
search_paths = ["libs"]

[rules]
preset = "jlcpcb-2layer"
min_clearance = "150um"
min_track_width = "6mil"
edge_clearance = "0.35mm"
default_decouple_max = "3.5mm"

[netclass.Power]
clearance = "0.2mm"
track_width = "0.4mm"
via_diameter = "0.7mm"
via_drill = "0.35mm"
"#;

    let ir_v1 = serde_json::json!({
        "top_module": "CartridgeTop",
        "components": [
            {
                "path": "MCU.R1",
                "module_name": "Resistor",
                "identity_key": "MCU.R1",
                "uuid": "11111111-1111-4111-8111-111111111111",
                "refdes": "R1",
                "prefix": "R",
                "footprint": "Custom:R0402",
                "mpn": "RC0402-10K",
                "value": "10k",
                "dnp": false,
                "properties": { "Tolerance": "1%" },
                "pads": [
                    { "pad_number": "1", "port_name": "A", "etype": "passive", "net": "VCC_3V3" },
                    { "pad_number": "2", "port_name": "B", "etype": "passive", "net": "SIG_A" }
                ]
            },
            {
                "path": "MCU.R2",
                "module_name": "Resistor",
                "identity_key": "MCU.R2",
                "uuid": "22222222-2222-4222-8222-222222222222",
                "refdes": "R2",
                "prefix": "R",
                "footprint": "Resistor_SMD:R_0402_1005Metric",
                "mpn": null,
                "value": "10k",
                "dnp": false,
                "properties": {},
                "pads": [
                    { "pad_number": "1", "port_name": "A", "etype": "passive", "net": "SIG_A" },
                    { "pad_number": "2", "port_name": "B", "etype": "passive", "net": "GND" }
                ]
            },
            {
                "path": "MCU.R_DEL",
                "module_name": "Resistor",
                "identity_key": "MCU.R_DEL",
                "uuid": "33333333-3333-4333-8333-333333333333",
                "refdes": "R3",
                "prefix": "R",
                "footprint": "Resistor_SMD:R_0402_1005Metric",
                "mpn": null,
                "value": "1k",
                "dnp": false,
                "properties": {},
                "pads": [
                    { "pad_number": "1", "port_name": "A", "etype": "passive", "net": "OLD_NET" },
                    { "pad_number": "2", "port_name": "B", "etype": "passive", "net": "GND" }
                ]
            }
        ],
        "nets": [
            {
                "name": "GND",
                "pads": [
                    { "component_path": "MCU.R2", "component_ref": "R2", "pad_number": "2", "port_name": "B", "etype": "passive" },
                    { "component_path": "MCU.R_DEL", "component_ref": "R3", "pad_number": "2", "port_name": "B", "etype": "passive" }
                ],
                "width": null,
                "current": null,
                "netclass": null,
                "diffpair": null
            },
            {
                "name": "VCC_3V3",
                "pads": [
                    { "component_path": "MCU.R1", "component_ref": "R1", "pad_number": "1", "port_name": "A", "etype": "power_in" }
                ],
                "width": "0.35mm",
                "current": "200mA",
                "netclass": "Power",
                "diffpair": null
            },
            {
                "name": "SIG_A",
                "pads": [
                    { "component_path": "MCU.R1", "component_ref": "R1", "pad_number": "2", "port_name": "B", "etype": "passive" },
                    { "component_path": "MCU.R2", "component_ref": "R2", "pad_number": "1", "port_name": "A", "etype": "passive" }
                ],
                "width": null,
                "current": null,
                "netclass": null,
                "diffpair": null
            },
            {
                "name": "OLD_NET",
                "pads": [
                    { "component_path": "MCU.R_DEL", "component_ref": "R3", "pad_number": "1", "port_name": "A", "etype": "passive" }
                ],
                "width": null,
                "current": null,
                "netclass": null,
                "diffpair": null
            },
            {
                "name": "USB_DP",
                "pads": [],
                "width": null,
                "current": null,
                "netclass": null,
                "diffpair": "USB"
            },
            {
                "name": "USB_DM",
                "pads": [],
                "width": null,
                "current": null,
                "netclass": null,
                "diffpair": "USB"
            }
        ],
        "nearby_groups": [
            {
                "hub_wire": "VCC_3V3",
                "hub_path": "MCU",
                "members": ["MCU.R1"],
                "pads": [
                    { "component_path": "MCU.R1", "component_ref": "R1", "pad_number": "1", "port_name": "A", "etype": "passive" }
                ]
            }
        ],
        "join_nodes": []
    });

    let search = FootprintSearchConfig {
        project_dir: Some(tmp.path().to_path_buf()),
        ..Default::default()
    };

    let mut board = BoardState::new(
        "default",
        LayerStackup::two_layer(1.6),
        DesignRules::default(),
    );
    let rep1 = sync_board_from_ir(&mut board, &ir_v1.to_string(), Some(kinema_toml), &search)
        .expect("initial sync");

    assert_eq!(board.project_name, "cartridge_demo");
    assert_eq!(rep1.added_components.len(), 3);
    assert!(rep1.updated_components.is_empty());
    assert!(rep1.removed_components.is_empty());
    assert_eq!(board.rules.min_clearance_mm, 0.15);
    assert_eq!(board.rules.min_track_width_mm, 0.1524);
    assert_eq!(board.rules.edge_clearance_mm, 0.35);
    assert!(board.rules.netclasses.contains_key("Power"));
    assert_eq!(board.find_net("GND").unwrap().role, NetRole::Pour);
    assert_eq!(board.find_net("VCC_3V3").unwrap().role, NetRole::Power);
    assert_eq!(board.find_net("SIG_A").unwrap().role, NetRole::Signal);
    assert_eq!(board.rules.diffpairs.len(), 1);
    assert_eq!(board.rules.diffpairs[0].name, "USB");
    assert_eq!(board.rules.diffpairs[0].pos_net, "USB_DP");
    assert_eq!(board.rules.diffpairs[0].neg_net, "USB_DM");
    assert_eq!(board.nearby_groups[0].max_distance_mm, Some(3.5));

    // Customize physical layout state on `board` before incremental re-sync
    {
        let r1 = board.find_component_mut("MCU.R1").unwrap();
        r1.placement = Some(Placement::new(10.0, 10.0, 0.0, ComponentSide::Front));
        r1.constraint = PlacementConstraint::Locked;
        r1.block_id = Some("mcu_blk".into());
        r1.silk = Some(SilkOverride {
            du: 0.0,
            dv: 1.5,
            rot_deg: 0.0,
            hidden: false,
            size_mm: None,
        });

        let r2 = board.find_component_mut("MCU.R2").unwrap();
        r2.placement = Some(Placement::new(15.0, 10.0, 0.0, ComponentSide::Front));
    }
    board.blocks.insert(
        "mcu_blk".into(),
        RelocatableBlock {
            id: "mcu_blk".into(),
            anchor: Point2D::new(10.0, 10.0),
            rot_deg: 0.0,
            members: vec!["MCU.R1".into(), "MCU.R_DEL".into()],
            copper_tag: "block:mcu_blk".into(),
            locked: false,
        },
    );
    board.nearby_groups[0].max_distance_mm = Some(2.25);

    // Add an unlocked track touching R1 pad 2 (at u = 10.0 + 0.51 = 10.51, v = 10.0) on SIG_A,
    // and an unlocked track on OLD_NET (which should be pruned when OLD_NET is deleted).
    board.tracks.push(TrackSegment {
        id: "trk_sig_a".into(),
        net: "SIG_A".into(),
        layer: "F.Cu".into(),
        width_mm: 0.2,
        start: Point2D::new(10.51, 10.0),
        end: Point2D::new(14.49, 10.0),
        provenance: Provenance::Auto {
            group: "all".into(),
            phase: 1,
        },
        locked: false,
    });
    board.tracks.push(TrackSegment {
        id: "trk_old_net".into(),
        net: "OLD_NET".into(),
        layer: "F.Cu".into(),
        width_mm: 0.2,
        start: Point2D::new(20.0, 20.0),
        end: Point2D::new(25.0, 20.0),
        provenance: Provenance::Auto {
            group: "all".into(),
            phase: 1,
        },
        locked: false,
    });

    // Test ATOMIC failure when an IR references a missing footprint: `board` MUST NOT mutate!
    let board_snapshot = board.clone();
    let bad_ir = serde_json::json!({
        "top_module": "CartridgeTop",
        "components": [
            {
                "path": "MCU.U_BAD",
                "module_name": "BadIC",
                "uuid": "99999999-9999-4999-8999-999999999999",
                "refdes": "U99",
                "footprint": "NonExistentLib:ImaginaryQFN_999",
                "value": "BAD",
                "pads": []
            }
        ],
        "nets": []
    });
    let err = sync_board_from_ir(&mut board, &bad_ir.to_string(), None, &search)
        .expect_err("missing footprint must fail atomically");
    match err {
        KicadError::FootprintResolution { diagnostics } => {
            assert_eq!(diagnostics.len(), 1);
            assert_eq!(diagnostics[0].code, codes::FOOTPRINT_NOT_FOUND);
            assert_eq!(diagnostics[0].instances, vec!["MCU.U_BAD"]);
        }
        other => panic!("expected FootprintResolution error, got {other:?}"),
    }
    assert_eq!(board, board_snapshot, "board mutated after failed sync!");

    // Now test v2 sync:
    // - Delete `Custom.pretty` from disk to ALSO verify cached `board.footprints` fallback for `Custom:R0402`!
    // - R1 keeps UUID, changes pad 2 net from SIG_A -> SIG_B (triggering `stale_copper_nets`!)
    // - R_DEL is removed (pruning `OLD_NET` unlocked track and removing `MCU.R_DEL` from `mcu_blk`!)
    // - R_NEW is added (`placement: None`)
    fs::remove_dir_all(&custom_pretty).unwrap();

    let ir_v2 = serde_json::json!({
        "top_module": "CartridgeTop",
        "components": [
            {
                "path": "MCU.R1",
                "module_name": "Resistor",
                "uuid": "11111111-1111-4111-8111-111111111111",
                "refdes": "R1",
                "footprint": "Custom:R0402",
                "mpn": "RC0402-10K",
                "value": "22k",
                "dnp": false,
                "properties": { "Tolerance": "1%" },
                "pads": [
                    { "pad_number": "1", "port_name": "A", "etype": "passive", "net": "VCC_3V3" },
                    { "pad_number": "2", "port_name": "B", "etype": "passive", "net": "SIG_B" }
                ]
            },
            {
                "path": "MCU.R2",
                "module_name": "Resistor",
                "uuid": "22222222-2222-4222-8222-222222222222",
                "refdes": "R2",
                "footprint": "Resistor_SMD:R_0402_1005Metric",
                "value": "10k",
                "pads": [
                    { "pad_number": "1", "port_name": "A", "etype": "passive", "net": "SIG_B" },
                    { "pad_number": "2", "port_name": "B", "etype": "passive", "net": "GND" }
                ]
            },
            {
                "path": "MCU.R_NEW",
                "module_name": "Resistor",
                "uuid": "44444444-4444-4444-8444-444444444444",
                "refdes": "R4",
                "footprint": "Resistor_SMD:R_0402_1005Metric",
                "value": "4.7k",
                "pads": [
                    { "pad_number": "1", "port_name": "A", "etype": "passive", "net": "VCC_3V3" },
                    { "pad_number": "2", "port_name": "B", "etype": "passive", "net": "GND" }
                ]
            }
        ],
        "nets": [
            {
                "name": "GND",
                "pads": [
                    { "component_path": "MCU.R2", "component_ref": "R2", "pad_number": "2", "port_name": "B", "etype": "passive" },
                    { "component_path": "MCU.R_NEW", "component_ref": "R4", "pad_number": "2", "port_name": "B", "etype": "passive" }
                ]
            },
            {
                "name": "VCC_3V3",
                "pads": [
                    { "component_path": "MCU.R1", "component_ref": "R1", "pad_number": "1", "port_name": "A", "etype": "power_in" },
                    { "component_path": "MCU.R_NEW", "component_ref": "R4", "pad_number": "1", "port_name": "A", "etype": "passive" }
                ],
                "width": "0.35mm",
                "netclass": "Power"
            },
            {
                "name": "SIG_B",
                "pads": [
                    { "component_path": "MCU.R1", "component_ref": "R1", "pad_number": "2", "port_name": "B", "etype": "passive" },
                    { "component_path": "MCU.R2", "component_ref": "R2", "pad_number": "1", "port_name": "A", "etype": "passive" }
                ]
            }
        ],
        "nearby_groups": [
            {
                "hub_wire": "VCC_3V3",
                "hub_path": "MCU",
                "members": ["MCU.R1"],
                "pads": []
            }
        ]
    });

    let rep2 = sync_board_from_ir(&mut board, &ir_v2.to_string(), None, &search)
        .expect("incremental sync v2 using cached Custom:R0402");

    assert_eq!(rep2.added_components, vec!["MCU.R_NEW"]);
    assert_eq!(rep2.removed_components, vec!["MCU.R_DEL"]);
    assert_eq!(rep2.updated_components, vec!["MCU.R1", "MCU.R2"]);
    assert!(rep2.stale_copper_nets.contains(&"SIG_A".to_string()));
    assert!(rep2.stale_copper_nets.contains(&"SIG_B".to_string()));

    let r1 = board.find_component("MCU.R1").unwrap();
    assert_eq!(
        r1.placement,
        Some(Placement::new(10.0, 10.0, 0.0, ComponentSide::Front))
    );
    assert_eq!(r1.constraint, PlacementConstraint::Locked);
    assert_eq!(r1.block_id.as_deref(), Some("mcu_blk"));
    assert!(r1.silk.is_some());
    assert_eq!(r1.value, "22k");

    let r_new = board.find_component("MCU.R_NEW").unwrap();
    assert_eq!(r_new.placement, None);
    assert_eq!(r_new.constraint, PlacementConstraint::Free);

    assert_eq!(
        board.blocks.get("mcu_blk").unwrap().members,
        vec!["MCU.R1".to_string()]
    );
    assert!(
        board.tracks.is_empty(),
        "unlocked tracks on deleted nets SIG_A and OLD_NET must be pruned"
    );
    assert_eq!(
        board.nearby_groups[0].max_distance_mm,
        Some(2.25),
        "existing nearby max_distance_mm override must be preserved"
    );
}

#[test]
fn test_export_routed_board_passes_real_kicad_cli_drc_and_exports_fab() {
    let tmp = TempDir::new().unwrap();
    let search = FootprintSearchConfig::default();

    // Build a 2-resistor board via `sync_board_from_ir` using real `Resistor_SMD:R_0402_1005Metric`:
    // R1 on Front at (10, 10) rotated 90 deg CCW;
    // R2 on Back at (20, 10) rotated 270 deg CCW!
    // Testing front + back mirroring, non-zero rotations, tracks, vias, copper pour zone, and rounded outline!
    let ir = serde_json::json!({
        "top_module": "TwoResistorBoard",
        "components": [
            {
                "path": "DIV.R1",
                "module_name": "R",
                "uuid": "a1111111-1111-4111-8111-111111111111",
                "refdes": "R1",
                "footprint": "Resistor_SMD:R_0402_1005Metric",
                "mpn": "RC0402FR-0710KL",
                "value": "10k",
                "dnp": false,
                "properties": { "Vendor": "Yageo" },
                "pads": [
                    { "pad_number": "1", "port_name": "1", "etype": "passive", "net": "SIG" },
                    { "pad_number": "2", "port_name": "2", "etype": "passive", "net": "GND" }
                ]
            },
            {
                "path": "DIV.R2",
                "module_name": "R",
                "uuid": "b2222222-2222-4222-8222-222222222222",
                "refdes": "R2",
                "footprint": "Resistor_SMD:R_0402_1005Metric",
                "mpn": "RC0402FR-0720KL",
                "value": "20k",
                "dnp": true,
                "properties": {},
                "pads": [
                    { "pad_number": "1", "port_name": "1", "etype": "passive", "net": "SIG" },
                    { "pad_number": "2", "port_name": "2", "etype": "passive", "net": "GND" }
                ]
            }
        ],
        "nets": [
            {
                "name": "SIG",
                "pads": [
                    { "component_path": "DIV.R1", "component_ref": "R1", "pad_number": "1", "port_name": "1", "etype": "passive" },
                    { "component_path": "DIV.R2", "component_ref": "R2", "pad_number": "1", "port_name": "1", "etype": "passive" }
                ]
            },
            {
                "name": "GND",
                "pads": [
                    { "component_path": "DIV.R1", "component_ref": "R1", "pad_number": "2", "port_name": "2", "etype": "passive" },
                    { "component_path": "DIV.R2", "component_ref": "R2", "pad_number": "2", "port_name": "2", "etype": "passive" }
                ]
            }
        ]
    });

    let mut board = BoardState::new(
        "two_resistor_test",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline = BoardOutline {
        outer: Contour::rounded_rect(0.0, 0.0, 30.0, 20.0, 1.5),
        cutouts: Vec::new(),
    };
    board.keepouts.push(KeepoutZone {
        name: "corner_keepout".into(),
        layers: vec!["F.Cu".into(), "B.Cu".into()],
        polygon: Rect2D::new(1.0, 16.0, 4.0, 19.0).to_polygon(),
        forbid_footprints: true,
        forbid_tracks: true,
        forbid_vias: true,
        forbid_copperpour: false,
        router_only: false,
        allow_nets: Vec::new(),
    });

    sync_board_from_ir(&mut board, &ir.to_string(), None, &search).unwrap();

    // Place R1 on Front at (10, 10, rot = 90) and R2 on Back at (20, 10, rot = 270)
    {
        let r1 = board.find_component_mut("DIV.R1").unwrap();
        r1.placement = Some(Placement::new(10.0, 10.0, 90.0, ComponentSide::Front));
        r1.silk = Some(SilkOverride {
            du: -2.0,
            dv: 0.0,
            rot_deg: 90.0,
            hidden: false,
            size_mm: None,
        });
    }
    {
        let r2 = board.find_component_mut("DIV.R2").unwrap();
        r2.placement = Some(Placement::new(20.0, 10.0, 270.0, ComponentSide::Back));
    }

    // Query exact pad world centers from `kinection-model` so we also verify 100% geometric
    // agreement between `kinection-model`'s world pad math and KiCad 10's `.kicad_pcb` engine!
    let r1_pads = board.component_world_pads(board.find_component("DIV.R1").unwrap());
    let r2_pads = board.component_world_pads(board.find_component("DIV.R2").unwrap());
    let r1_p1 = r1_pads.iter().find(|p| p.pad_number == "1").unwrap().center;
    let r1_p2 = r1_pads.iter().find(|p| p.pad_number == "2").unwrap().center;
    let r2_p1 = r2_pads.iter().find(|p| p.pad_number == "1").unwrap().center;
    let r2_p2 = r2_pads.iter().find(|p| p.pad_number == "2").unwrap().center;

    // Route SIG from R1.1 (F.Cu) -> via at (15.0, r1_p1.v) -> (15.0, r2_p1.v) -> R2.1 (B.Cu)
    // (stepping in v at u=15.0 avoids crossing R2 pad 2 at (20.0, 9.49)!)
    let via_sig = Point2D::new(15.0, r1_p1.v);
    let bend_b = Point2D::new(15.0, r2_p1.v);
    board.tracks.push(TrackSegment {
        id: "sig_f".into(),
        net: "SIG".into(),
        layer: "F.Cu".into(),
        width_mm: 0.2,
        start: r1_p1,
        end: via_sig,
        provenance: Provenance::Manual,
        locked: true,
    });
    board.vias.push(Via {
        id: "sig_via".into(),
        net: "SIG".into(),
        at: via_sig,
        diameter_mm: 0.6,
        drill_mm: 0.3,
        layers: ("F.Cu".into(), "B.Cu".into()),
        provenance: Provenance::Manual,
        locked: true,
    });
    if (via_sig.v - bend_b.v).abs() > 1e-4 {
        board.tracks.push(TrackSegment {
            id: "sig_b1".into(),
            net: "SIG".into(),
            layer: "B.Cu".into(),
            width_mm: 0.2,
            start: via_sig,
            end: bend_b,
            provenance: Provenance::Manual,
            locked: true,
        });
    }
    board.tracks.push(TrackSegment {
        id: "sig_b2".into(),
        net: "SIG".into(),
        layer: "B.Cu".into(),
        width_mm: 0.2,
        start: bend_b,
        end: r2_p1,
        provenance: Provenance::Manual,
        locked: true,
    });

    // Connect GND via copper pour zones on F.Cu & B.Cu + a stitching via so R1.2 (F.Cu) and R2.2 (B.Cu) connect through the refilled pour!
    let pour_poly = Rect2D::new(1.0, 1.0, 29.0, 15.0).to_polygon();
    assert!(r1_p2.v < 14.5 && r2_p2.v < 14.5);
    for (zid, layer) in [("z_gnd_f", "F.Cu"), ("z_gnd_b", "B.Cu")] {
        board.zones.push(CopperZone {
            id: zid.into(),
            name: "GND_POUR".into(),
            net: "GND".into(),
            layer: layer.into(),
            priority: 0,
            clearance_mm: 0.25,
            min_thickness_mm: 0.2,
            thermal_gap_mm: 0.3,
            thermal_bridge_width_mm: 0.3,
            polygon: pour_poly.clone(),
        });
    }
    board.vias.push(Via {
        id: "gnd_stitch".into(),
        net: "GND".into(),
        at: Point2D::new(15.0, 6.0),
        diameter_mm: 0.6,
        drill_mm: 0.3,
        layers: ("F.Cu".into(), "B.Cu".into()),
        provenance: Provenance::Stitch,
        locked: false,
    });

    // Verify deterministic `.kicad_pcb` output + `.kicad_pro` & `.kicad_dru`
    board.rules.max_lengths.push(MaxLengthConstraint {
        name: "sig_max".into(),
        nets: vec!["SIG".into()],
        min_length_mm: None,
        max_length_mm: 50.0,
    });
    board.rules.skew_groups.push(SkewGroupConstraint {
        name: "grp".into(),
        nets: vec!["SIG".into()],
        max_skew_mm: 2.0,
    });

    let pcb_a = export_kicad_pcb(&board).expect("export_kicad_pcb 1");
    let pcb_b = export_kicad_pcb(&board).expect("export_kicad_pcb 2");
    assert_eq!(
        pcb_a, pcb_b,
        "PCB export must be byte-for-byte deterministic"
    );

    let (pro_json, dru_text) = export_kicad_pro_and_dru(&board).expect("export pro & dru");
    let pro_val: serde_json::Value =
        serde_json::from_str(&pro_json).expect("valid .kicad_pro JSON");
    assert_eq!(pro_val["meta"]["version"], 3);
    assert!(dru_text.contains("(version 1)"));
    assert!(dru_text.contains("max_length_sig_max"));

    let pcb_path = tmp.path().join("two_resistor_test.kicad_pcb");
    fs::write(tmp.path().join("two_resistor_test.kicad_pro"), &pro_json).unwrap();
    fs::write(tmp.path().join("two_resistor_test.kicad_dru"), &dru_text).unwrap();
    write_kicad_pcb(&board, &pcb_path).unwrap();

    let drc = run_kicad_drc(&board, &pcb_path, true).expect("run real kicad-cli pcb drc");
    assert!(
        drc.passed,
        "expected 0 DRC violations, got: {:#?}",
        drc.diagnostics
    );
    assert_eq!(drc.violation_count, 0);
    assert_eq!(drc.unconnected_count, 0);
    assert!(drc.diagnostics.is_empty());

    // Also test Gerber + Drill + CPL CSV fabrication export
    let fab_dir = tmp.path().join("fab");
    let fab_files = export_gerbers_and_fab(&pcb_path, &fab_dir).expect("export gerbers & fab");
    assert!(
        fab_files
            .iter()
            .any(|p| p.extension().is_some_and(|e| e == "drl")),
        "missing .drl drill file in {fab_files:?}"
    );
    assert!(
        fab_files.iter().any(|p| p
            .file_name()
            .is_some_and(|n| n.to_string_lossy().ends_with("-pos.csv"))),
        "missing -pos.csv file in {fab_files:?}"
    );
    assert!(fab_files.len() >= 5);
}

#[test]
fn test_synthetic_four_layer_board_and_drc_violation_mapping() {
    let tmp = TempDir::new().unwrap();

    // 4-layer board with synthetic FootprintDef (`raw_kicad_mod: None`)
    let mut board = BoardState::new(
        "synth_4layer",
        LayerStackup::four_layer(1.6),
        DesignRules::jlcpcb_4layer(),
    );
    board.outline = BoardOutline {
        outer: Contour::rect(0.0, 0.0, 30.0, 20.0),
        cutouts: Vec::new(),
    };
    board.footprints.insert(
        "Synth:Pad2".into(),
        FootprintDef {
            footprint_id: "Synth:Pad2".into(),
            pads: vec![
                PadDef {
                    number: "1".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: -0.6,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.6,
                    size_h: 0.6,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
                PadDef {
                    number: "2".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: 0.6,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.6,
                    size_h: 0.6,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
            ],
            courtyards: Vec::new(),
            silk_lines: Vec::new(),
            fab_lines: Vec::new(),
            raw_kicad_mod: None,
            ..Default::default()
        },
    );

    for (idx, u) in [(1, 10.0), (2, 20.0)] {
        board.components.push(ComponentInstance {
            uuid: format!("u{idx}"),
            path: format!("TOP.R{idx}"),
            module_name: "R".into(),
            refdes: format!("R{idx}"),
            value: "1k".into(),
            footprint_id: "Synth:Pad2".into(),
            mpn: None,
            dnp: false,
            properties: BTreeMap::new(),
            pads: vec![
                ComponentPadBinding {
                    pad_number: "1".into(),
                    port_name: "1".into(),
                    etype: "passive".into(),
                    net: Some("NET_A".into()),
                    zone_connect: None,
                },
                ComponentPadBinding {
                    pad_number: "2".into(),
                    port_name: "2".into(),
                    etype: "passive".into(),
                    net: Some("NET_B".into()),
                    zone_connect: None,
                },
            ],
            placement: Some(Placement::new(u, 10.0, 0.0, ComponentSide::Front)),
            constraint: PlacementConstraint::Free,
            block_id: None,
            silk: None,
        });
    }

    for (net_name, pad_num) in [("NET_A", "1"), ("NET_B", "2")] {
        board.nets.push(NetDef {
            name: net_name.into(),
            width_mm: Some(0.2),
            clearance_mm: None,
            current: None,
            netclass: None,
            diffpair: None,
            role: NetRole::Signal,
            pads: vec![
                PadRef {
                    component_path: "TOP.R1".into(),
                    component_ref: "R1".into(),
                    pad_number: pad_num.into(),
                    port_name: pad_num.into(),
                    etype: "passive".into(),
                },
                PadRef {
                    component_path: "TOP.R2".into(),
                    component_ref: "R2".into(),
                    pad_number: pad_num.into(),
                    port_name: pad_num.into(),
                    etype: "passive".into(),
                },
            ],
            zone_connect: None,
        });
    }

    // 1) First export UNROUTED board -> DRC must fail with 2 unconnected items at accurate (u, v)!
    let unrouted_pcb = tmp.path().join("unrouted.kicad_pcb");
    write_kicad_pcb(&board, &unrouted_pcb).unwrap();
    let drc_unrouted = run_kicad_drc(&board, &unrouted_pcb, false).unwrap();
    assert!(!drc_unrouted.passed);
    assert_eq!(drc_unrouted.unconnected_count, 2);
    assert!(drc_unrouted
        .diagnostics
        .iter()
        .all(|d| d.code == codes::KICAD_DRC_VIOLATION));
    let diag_net_a = drc_unrouted
        .diagnostics
        .iter()
        .find(|d| d.nets.contains(&"NET_A".to_string()))
        .expect("diagnostic mapped to NET_A");
    assert!(diag_net_a.instances.contains(&"TOP.R1".to_string()));
    assert!(diag_net_a.instances.contains(&"TOP.R2".to_string()));
    // R1.1 is at (9.4, 10.0) and R2.1 is at (19.4, 10.0) -> far-apart unconnected items emit
    // both concrete endpoint positions in `locations` rather than an empty-space midpoint (#40).
    assert!(
        diag_net_a.location.is_none(),
        "far unconnected items should omit empty-space midpoint"
    );
    assert_eq!(diag_net_a.locations.len(), 2);
    let mut us: Vec<f64> = diag_net_a.locations.iter().map(|p| p.u).collect();
    us.sort_by(f64::total_cmp);
    assert!((us[0] - 9.4).abs() < 0.05, "unexpected u[0]: {}", us[0]);
    assert!((us[1] - 19.4).abs() < 0.05, "unexpected u[1]: {}", us[1]);
    assert!(
        diag_net_a
            .locations
            .iter()
            .all(|p| (p.v - 10.0).abs() < 0.05),
        "unexpected v: {:?}",
        diag_net_a.locations
    );

    // 2) Route NET_A on F.Cu and NET_B through In1.Cu via 2 vias -> DRC must PASS on 4-layer synthetic board!
    board.tracks.push(TrackSegment {
        id: "a_top".into(),
        net: "NET_A".into(),
        layer: "F.Cu".into(),
        width_mm: 0.2,
        start: Point2D::new(9.4, 10.0),
        end: Point2D::new(9.4, 12.0),
        provenance: Provenance::Manual,
        locked: false,
    });
    board.tracks.push(TrackSegment {
        id: "a_mid".into(),
        net: "NET_A".into(),
        layer: "F.Cu".into(),
        width_mm: 0.2,
        start: Point2D::new(9.4, 12.0),
        end: Point2D::new(19.4, 12.0),
        provenance: Provenance::Manual,
        locked: false,
    });
    board.tracks.push(TrackSegment {
        id: "a_end".into(),
        net: "NET_A".into(),
        layer: "F.Cu".into(),
        width_mm: 0.2,
        start: Point2D::new(19.4, 12.0),
        end: Point2D::new(19.4, 10.0),
        provenance: Provenance::Manual,
        locked: false,
    });

    // NET_B: R1.2 (10.6, 10.0) -> via (12.0, 8.0) -> In1.Cu -> via (20.6, 8.0) -> R2.2 (20.6, 10.0)
    board.tracks.push(TrackSegment {
        id: "b_s1".into(),
        net: "NET_B".into(),
        layer: "F.Cu".into(),
        width_mm: 0.2,
        start: Point2D::new(10.6, 10.0),
        end: Point2D::new(10.6, 8.0),
        provenance: Provenance::Manual,
        locked: false,
    });
    board.vias.push(Via {
        id: "b_v1".into(),
        net: "NET_B".into(),
        at: Point2D::new(10.6, 8.0),
        diameter_mm: 0.6,
        drill_mm: 0.3,
        layers: ("F.Cu".into(), "B.Cu".into()),
        provenance: Provenance::Manual,
        locked: false,
    });
    board.tracks.push(TrackSegment {
        id: "b_in1".into(),
        net: "NET_B".into(),
        layer: "In1.Cu".into(),
        width_mm: 0.2,
        start: Point2D::new(10.6, 8.0),
        end: Point2D::new(20.6, 8.0),
        provenance: Provenance::Manual,
        locked: false,
    });
    board.vias.push(Via {
        id: "b_v2".into(),
        net: "NET_B".into(),
        at: Point2D::new(20.6, 8.0),
        diameter_mm: 0.6,
        drill_mm: 0.3,
        layers: ("F.Cu".into(), "B.Cu".into()),
        provenance: Provenance::Manual,
        locked: false,
    });
    board.tracks.push(TrackSegment {
        id: "b_s2".into(),
        net: "NET_B".into(),
        layer: "F.Cu".into(),
        width_mm: 0.2,
        start: Point2D::new(20.6, 8.0),
        end: Point2D::new(20.6, 10.0),
        provenance: Provenance::Manual,
        locked: false,
    });

    let routed_pcb = tmp.path().join("routed_4layer.kicad_pcb");
    write_kicad_pcb(&board, &routed_pcb).unwrap();
    let drc_clean = run_kicad_drc(&board, &routed_pcb, false).unwrap();
    assert!(
        drc_clean.passed,
        "expected synthetic 4-layer board to pass DRC, got: {:#?}",
        drc_clean.diagnostics
    );

    // 3) Add a shorting track from R1.2 [NET_B] (10.6, 10.0) directly onto NET_A (10.6, 12.0) on F.Cu!
    board.tracks.push(TrackSegment {
        id: "short_seg".into(),
        net: "NET_B".into(),
        layer: "F.Cu".into(),
        width_mm: 0.2,
        start: Point2D::new(10.6, 10.0),
        end: Point2D::new(10.6, 12.0),
        provenance: Provenance::Manual,
        locked: false,
    });
    let shorted_pcb = tmp.path().join("shorted.kicad_pcb");
    write_kicad_pcb(&board, &shorted_pcb).unwrap();
    let drc_shorted = run_kicad_drc(&board, &shorted_pcb, false).unwrap();
    assert!(!drc_shorted.passed);
    assert!(drc_shorted.violation_count >= 1);
    let short_diag = drc_shorted
        .diagnostics
        .iter()
        .find(|d| d.nets.contains(&"NET_A".to_string()) && d.nets.contains(&"NET_B".to_string()))
        .expect("shorting diagnostic identifying NET_A and NET_B");
    assert_eq!(short_diag.code, codes::KICAD_DRC_VIOLATION);
    assert_eq!(short_diag.layer.as_deref(), Some("F.Cu"));
    let sloc = short_diag.location.expect("short location");
    assert!(
        sloc.u >= 9.0 && sloc.u <= 20.0 && sloc.v >= 10.0 && sloc.v <= 14.0,
        "unexpected shorting location: {sloc:?}"
    );
}

#[test]
fn test_sync_from_kicad_netlist_end_to_end() {
    let net_sexpr = r#"(export (version "E")
        (design (source "/tmp/blinky.kicad_sch"))
        (components
            (comp (ref "R1")
                (value "330R")
                (footprint "Resistor_SMD:R_0402_1005Metric")
                (tstamps "aaaaaaaa-1111-4111-8111-111111111111")
            )
            (comp (ref "R2")
                (value "330R")
                (footprint "Resistor_SMD:R_0402_1005Metric")
                (tstamps "bbbbbbbb-2222-4222-8222-222222222222")
            )
        )
        (nets
            (net (code "1") (name "GND")
                (node (ref "R1") (pin "2") (pinfunction "2") (pintype "passive"))
                (node (ref "R2") (pin "2") (pinfunction "2") (pintype "passive"))
            )
            (net (code "2") (name "VDD")
                (node (ref "R1") (pin "1") (pinfunction "1") (pintype "power_in"))
                (node (ref "R2") (pin "1") (pinfunction "1") (pintype "passive"))
            )
        )
    )"#;

    let mut board = BoardState::new(
        "default",
        LayerStackup::two_layer(1.6),
        DesignRules::default(),
    );
    let rep = sync_board_from_netlist(
        &mut board,
        net_sexpr,
        None,
        &FootprintSearchConfig::default(),
    )
    .expect("sync from kicad .net");
    assert_eq!(rep.top_module, "blinky");
    assert_eq!(rep.total_components, 2);
    assert_eq!(rep.total_nets, 2);
    assert_eq!(board.find_net("GND").unwrap().role, NetRole::Pour);
    assert_eq!(board.find_net("VDD").unwrap().role, NetRole::Power);
}

#[test]
fn test_rp2350b_multipad_paste_usb_c_null_value_and_lowercase_mpn() {
    let tmp = TempDir::new().unwrap();
    let pretty_dir = tmp.path().join("Custom.pretty");
    fs::create_dir_all(&pretty_dir).unwrap();

    // 1. RP2350B-like QFN with uppercase `(property "MPN" "")`, 1 signal pad "1",
    //    1 exposed copper pad "81", 2 `F.Paste`-only split pads "81", and 2 embedded `*.Cu` thermal via pads "81".
    let qfn_mod = r#"(footprint "RP2350B_QFN_Mock"
        (version 20241229)
        (generator "pcbnew")
        (layer "F.Cu")
        (property "Reference" "REF**" (at 0 -4 0) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))
        (property "Value" "RP2350B_QFN_Mock" (at 0 4 0) (layer "F.Fab") (effects (font (size 1 1) (thickness 0.15))))
        (property "MPN" "OLD_MPN" (at 0 0 0) (layer "F.Fab") (hide yes) (effects (font (size 1 1) (thickness 0.15))))
        (attr smd)
        (fp_rect (start -3 -3) (end 3 3) (stroke (width 0.05) (type solid)) (layer "F.CrtYd"))
        (pad "1" smd rect (at -2.5 0) (size 0.8 0.3) (layers "F.Cu" "F.Paste" "F.Mask"))
        (pad "81" smd rect (at 0 0) (size 3.4 3.4) (layers "F.Cu" "F.Mask"))
        (pad "81" smd rect (at -0.8 -0.8) (size 1.1 1.1) (layers "F.Paste"))
        (pad "81" smd rect (at 0.8 0.8) (size 1.1 1.1) (layers "F.Paste"))
        (pad "81" thru_hole circle (at -0.8 0.8) (size 0.5 0.5) (drill 0.2) (layers "*.Cu" "*.Mask"))
        (pad "81" thru_hole circle (at 0.8 -0.8) (size 0.5 0.5) (drill 0.2) (layers "*.Cu" "*.Mask"))
    )"#;
    fs::write(pretty_dir.join("RP2350B_QFN_Mock.kicad_mod"), qfn_mod).unwrap();

    // 2. USB-C-like connector with two separated `F.Cu` pads sharing number "A4",
    //    two separated `*.Cu` shield pads sharing number "S1", and an unplated `np_thru_hole` alignment pin.
    let usbc_mod = r#"(footprint "USBC_Mock"
        (version 20241229)
        (generator "pcbnew")
        (layer "F.Cu")
        (property "Reference" "REF**" (at 0 -4 0) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))
        (property "Value" "USBC_Mock" (at 0 4 0) (layer "F.Fab") (effects (font (size 1 1) (thickness 0.15))))
        (attr smd)
        (fp_rect (start -4 -3) (end 4 3) (stroke (width 0.05) (type solid)) (layer "F.CrtYd"))
        (pad "" np_thru_hole circle (at 0 -1.5) (size 0.65 0.65) (drill 0.65) (layers "*.Mask"))
        (pad "A4" smd rect (at -1.5 1.0) (size 0.6 1.0) (layers "F.Cu" "F.Paste" "F.Mask"))
        (pad "A4" smd rect (at 1.5 1.0) (size 0.6 1.0) (layers "F.Cu" "F.Paste" "F.Mask"))
        (pad "S1" thru_hole circle (at -3.0 0.0) (size 1.0 1.0) (drill 0.5) (layers "*.Cu" "*.Mask"))
        (pad "S1" thru_hole circle (at 3.0 0.0) (size 1.0 1.0) (drill 0.5) (layers "*.Cu" "*.Mask"))
    )"#;
    fs::write(pretty_dir.join("USBC_Mock.kicad_mod"), usbc_mod).unwrap();

    fs::write(
        tmp.path().join("fp-lib-table"),
        "(fp_lib_table\n  (lib (name \"Custom\")(type \"KiCad\")(uri \"${KIPRJMOD}/Custom.pretty\")(options \"\")(descr \"\"))\n)\n",
    )
    .unwrap();

    let search = FootprintSearchConfig {
        project_dir: Some(tmp.path().to_path_buf()),
        fp_lib_table: Some(tmp.path().join("fp-lib-table")),
        ..Default::default()
    };

    // IR uses `"value": null` (exact `kinema ir --json` output when `value` is omitted)
    let ir = serde_json::json!({
        "top_module": "TscCompat",
        "components": [
            {
                "path": "MCU.U1",
                "module_name": "RP2350B",
                "uuid": "11111111-1111-4111-8111-111111111111",
                "refdes": "U1",
                "footprint": "Custom:RP2350B_QFN_Mock",
                "mpn": "RP2350B",
                "value": null
            },
            {
                "path": "USB.J1",
                "module_name": "USB_C_Receptacle",
                "uuid": "22222222-2222-4222-8222-222222222222",
                "refdes": "J1",
                "footprint": "Custom:USBC_Mock",
                "mpn": "TYPE-C-31-M-12",
                "value": null
            }
        ],
        "nets": [
            {
                "name": "VBUS_SIG",
                "pads": [
                    { "component_path": "MCU.U1", "component_ref": "U1", "pad_number": "1" },
                    { "component_path": "USB.J1", "component_ref": "J1", "pad_number": "A4" }
                ]
            },
            {
                "name": "GND",
                "pads": [
                    { "component_path": "MCU.U1", "component_ref": "U1", "pad_number": "81" },
                    { "component_path": "USB.J1", "component_ref": "J1", "pad_number": "S1" }
                ]
            }
        ]
    });

    let mut board = BoardState::new(
        "tsc_compat",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline = BoardOutline {
        outer: Contour::rect(0.0, 0.0, 40.0, 25.0),
        cutouts: Vec::new(),
    };

    sync_board_from_ir(&mut board, &ir.to_string(), None, &search).expect("sync null-value IR");
    assert_eq!(board.find_component("MCU.U1").unwrap().value, "RP2350B");
    assert_eq!(
        board.find_component("USB.J1").unwrap().value,
        "TYPE-C-31-M-12"
    );

    // Before placement: GND has 3 copper pads on U1.81 + 2 copper pads on J1.S1 = 5 total copper pads
    let gnd_unplaced = board.net_connectivity("GND");
    assert_eq!(gnd_unplaced.total_pads, 5);
    assert_eq!(gnd_unplaced.placed_pads, 0);
    assert!(!gnd_unplaced.is_fully_routed());

    // Place U1 at (12, 12) and J1 at (28, 12)
    board.find_component_mut("MCU.U1").unwrap().placement =
        Some(Placement::new(12.0, 12.0, 0.0, ComponentSide::Front));
    board.find_component_mut("USB.J1").unwrap().placement =
        Some(Placement::new(28.0, 12.0, 0.0, ComponentSide::Front));

    // Verify F.Paste-only pads are excluded from WorldPads, while overlapping EP + thermal vias coalesce into 1 cluster!
    let u1_wps = board.component_world_pads(board.find_component("MCU.U1").unwrap());
    assert_eq!(
        u1_wps.len(),
        4,
        "expected 1 sig + 1 EP + 2 thermal vias (excluding 2 F.Paste pads)"
    );
    let gnd_placed = board.net_connectivity("GND");
    assert_eq!(gnd_placed.total_pads, 5);
    assert_eq!(gnd_placed.placed_pads, 5);
    // U1.81's 3 overlapping pads form 1 cluster, plus J1.S1's 2 separated pads = 3 clusters!
    assert_eq!(gnd_placed.pad_clusters.len(), 3);
    assert!(!gnd_placed.is_fully_routed());

    // VBUS_SIG has U1.1 (9.5, 12.0) and J1.A4 x 2 at (26.5, 11.0) and (29.5, 11.0)
    let vbus_placed = board.net_connectivity("VBUS_SIG");
    assert_eq!(vbus_placed.total_pads, 3);
    assert_eq!(vbus_placed.placed_pads, 3);
    assert_eq!(vbus_placed.pad_clusters.len(), 3);
    assert!(!vbus_placed.is_fully_routed());

    // Route VBUS_SIG across U1.1 -> J1.A4(left) -> J1.A4(right) on F.Cu
    for (id, a, b) in [
        ("v1", Point2D::new(9.5, 12.0), Point2D::new(9.5, 16.0)),
        ("v2", Point2D::new(9.5, 16.0), Point2D::new(26.5, 16.0)),
        ("v3", Point2D::new(26.5, 16.0), Point2D::new(26.5, 11.0)),
        ("v4", Point2D::new(26.5, 11.0), Point2D::new(29.5, 11.0)),
    ] {
        board.tracks.push(TrackSegment {
            id: id.into(),
            net: "VBUS_SIG".into(),
            layer: "F.Cu".into(),
            width_mm: 0.25,
            start: a,
            end: b,
            provenance: Provenance::Manual,
            locked: false,
        });
    }

    // Pour GND on B.Cu so U1.81's thru-hole thermal vias and both J1.S1 thru-hole shield pads connect cleanly!
    board.zones.push(CopperZone {
        id: "gnd_b".into(),
        name: "GND_B".into(),
        net: "GND".into(),
        layer: "B.Cu".into(),
        priority: 0,
        clearance_mm: 0.25,
        min_thickness_mm: 0.2,
        thermal_gap_mm: 0.3,
        thermal_bridge_width_mm: 0.3,
        polygon: Rect2D::new(1.0, 1.0, 39.0, 24.0).to_polygon(),
    });

    assert!(board.net_connectivity("VBUS_SIG").is_fully_routed());
    assert!(board.net_connectivity("GND").is_fully_routed());

    let pcb_text = export_kicad_pcb(&board).expect("export pcb");
    // Must export lowercase `(property "mpn" "RP2350B"` and `(property "mpn" "TYPE-C-31-M-12"`
    assert!(
        pcb_text.contains("(property \"mpn\" \"RP2350B\""),
        "missing lowercase mpn for RP2350B in:\n{pcb_text}"
    );
    assert!(
        pcb_text.contains("(property \"mpn\" \"TYPE-C-31-M-12\""),
        "missing lowercase mpn for USB-C in:\n{pcb_text}"
    );
    assert!(
        !pcb_text.contains("(property \"MPN\""),
        "uppercase MPN property leaked into PCB export"
    );

    // Run real `kicad-cli pcb drc --refill-zones`: if F.Paste split pads had `(net ...)` attached,
    // or if multi-pads weren't connected, KiCad DRC would fail with unconnected items!
    let pcb_path = tmp.path().join("tsc_compat.kicad_pcb");
    let (pro_json, dru_text) = export_kicad_pro_and_dru(&board).unwrap();
    fs::write(tmp.path().join("tsc_compat.kicad_pro"), pro_json).unwrap();
    fs::write(tmp.path().join("tsc_compat.kicad_dru"), dru_text).unwrap();
    write_kicad_pcb(&board, &pcb_path).unwrap();

    let drc = run_kicad_drc(&board, &pcb_path, true).expect("run real kicad-cli pcb drc");
    assert!(
        drc.passed,
        "expected 0 KiCad DRC violations on multi-pad + F.Paste board, got: {:#?}",
        drc.diagnostics
    );
    assert_eq!(drc.violation_count, 0);
    assert_eq!(drc.unconnected_count, 0);
}

#[test]
fn test_kinema_toml_physical_rules_wire_hub_nearby_and_legacy_fp_text_dedup() {
    let tmp = TempDir::new().unwrap();
    let pretty_dir = tmp.path().join("TscMock.pretty");
    fs::create_dir_all(&pretty_dir).unwrap();

    // Edge connector with `(attr allow_soldermask_bridges)`, `F.Cu` + `B.Cu` pads, `B.CrtYd`,
    // and legacy KiCad 6/7 `(fp_text reference "REF**" ... (hide yes))`.
    let edge_mod = r#"(footprint "Edge_2x2"
        (version 20241229)
        (generator "tsc_gen_footprints")
        (layer "F.Cu")
        (attr allow_soldermask_bridges)
        (pad "1" smd rect (at -1.27 2.0) (size 1.5 3.0) (layers "B.Cu" "B.Mask"))
        (pad "2" smd rect (at 1.27 2.0) (size 1.5 3.0) (layers "B.Cu" "B.Mask"))
        (pad "3" smd rect (at -1.27 2.0) (size 1.5 3.0) (layers "F.Cu" "F.Mask"))
        (pad "4" smd rect (at 1.27 2.0) (size 1.5 3.0) (layers "F.Cu" "F.Mask"))
        (fp_line (start -3 0.2) (end 3 0.2) (stroke (width 0.05) (type solid)) (layer "F.CrtYd"))
        (fp_line (start 3 0.2) (end 3 4.0) (stroke (width 0.05) (type solid)) (layer "F.CrtYd"))
        (fp_line (start 3 4.0) (end -3 4.0) (stroke (width 0.05) (type solid)) (layer "F.CrtYd"))
        (fp_line (start -3 4.0) (end -3 0.2) (stroke (width 0.05) (type solid)) (layer "F.CrtYd"))
        (fp_line (start -3 0.2) (end 3 0.2) (stroke (width 0.05) (type solid)) (layer "B.CrtYd"))
        (fp_line (start 3 0.2) (end 3 4.0) (stroke (width 0.05) (type solid)) (layer "B.CrtYd"))
        (fp_line (start 3 4.0) (end -3 4.0) (stroke (width 0.05) (type solid)) (layer "B.CrtYd"))
        (fp_line (start -3 4.0) (end -3 0.2) (stroke (width 0.05) (type solid)) (layer "B.CrtYd"))
        (fp_text reference "REF**" (at 0 -1) (layer "F.SilkS") (hide yes)
            (effects (font (size 1 1) (thickness 0.15))))
        (fp_text value "EDGE" (at 0 1.5) (layer "F.Fab")
            (effects (font (size 1 1) (thickness 0.15))))
    )"#;
    fs::write(pretty_dir.join("Edge_2x2.kicad_mod"), edge_mod).unwrap();

    fs::write(
        tmp.path().join("fp-lib-table"),
        "(fp_lib_table\n  (lib (name \"TscMock\")(type \"KiCad\")(uri \"${KIPRJMOD}/TscMock.pretty\")(options \"\")(descr \"\"))\n)\n",
    )
    .unwrap();

    let kinema_toml = r#"
[project]
name = "tsc_msx_mock"

[rules]
preset = "jlcpcb-2layer"
default = { track_width = "0.2mm", clearance = "0.15mm" }
min_copper_edge_clearance = "0.35mm"

[rules.length.qspi_length]
netclass = "QSPI"
exclude = ["MCU.QSPI_SS"]
max = "17mm"

[rules.skew.qspi_data_skew]
nets = ["MCU.QSPI_SD0", "MCU.QSPI_SD1"]
max = "1mm"

[rules.diffpair.rp_usb_d]
pair = "MCU.RP_USB_D"
min_width = "0.18mm"
max_width = "0.25mm"
min_gap = "0.15mm"
max_gap = "0.55mm"
max_skew = "4mm"
pad_escape = "2mm"
max_uncoupled = "0mm"

[netclass.QSPI]
track_width = "0.2mm"
clearance = "0.15mm"

[netclass.Power3V3]
track_width = "0.8mm"
clearance = "0.15mm"
"#;

    let ir = serde_json::json!({
        "top_module": "TscMsxMock",
        "components": [
            {
                "path": "CART.J1",
                "module_name": "EdgeConn",
                "uuid": "aaaaaaaa-1111-4111-8111-111111111111",
                "refdes": "J1",
                "footprint": "TscMock:Edge_2x2",
                "mpn": null,
                "value": "SLOT"
            },
            {
                "path": "MCU.C1",
                "module_name": "Cap",
                "uuid": "bbbbbbbb-2222-4222-8222-222222222222",
                "refdes": "C1",
                "footprint": "Capacitor_SMD:C_0402_1005Metric",
                "mpn": "CL05A104",
                "value": "100nF"
            }
        ],
        "nets": [
            {
                "name": "MCU.QSPI_SD0",
                "netclass": "QSPI",
                "pads": [
                    { "component_path": "CART.J1", "component_ref": "J1", "pad_number": "1" },
                    { "component_path": "MCU.C1", "component_ref": "C1", "pad_number": "2" }
                ]
            },
            {
                "name": "MCU.QSPI_SD1",
                "netclass": "QSPI",
                "pads": [
                    { "component_path": "CART.J1", "component_ref": "J1", "pad_number": "2" }
                ]
            },
            {
                "name": "MCU.QSPI_SS",
                "netclass": "QSPI",
                "pads": []
            },
            {
                "name": "MCU.RP_USB_DP",
                "pads": [
                    { "component_path": "CART.J1", "component_ref": "J1", "pad_number": "3" }
                ]
            },
            {
                "name": "MCU.RP_USB_DM",
                "pads": [
                    { "component_path": "CART.J1", "component_ref": "J1", "pad_number": "4" }
                ]
            },
            {
                "name": "V3V3",
                "netclass": "Power3V3",
                "pads": [
                    { "component_path": "CART.J1", "component_ref": "J1", "pad_number": "3", "etype": "power_in", "decouple_required": true },
                    { "component_path": "MCU.C1", "component_ref": "C1", "pad_number": "1", "etype": "passive" }
                ]
            }
        ],
        "diffpairs": [
            {
                "name": "MCU.RP_USB_D",
                "positive_net": "MCU.RP_USB_DP",
                "negative_net": "MCU.RP_USB_DM"
            }
        ],
        "nearby_groups": [
            {
                "hub_wire": "MCU.IOVDD_HUB",
                "hub_path": "TscMsxMock",
                "max_distance": "3.5mm",
                "members": ["MCU.IOVDD_A", "MCU.C1_VDD"],
                "pads": [
                    { "component_path": "CART.J1", "component_ref": "J1", "pad_number": "3", "etype": "power_in", "decouple_required": true },
                    { "component_path": "MCU.C1", "component_ref": "C1", "pad_number": "1", "etype": "passive", "decouple_required": false }
                ]
            }
        ]
    });

    let search = FootprintSearchConfig {
        project_dir: Some(tmp.path().to_path_buf()),
        fp_lib_table: Some(tmp.path().join("fp-lib-table")),
        ..Default::default()
    };
    let mut board = BoardState::new(
        "default",
        LayerStackup::two_layer(1.6),
        DesignRules::default(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 30.0, 20.0);

    sync_board_from_ir(&mut board, &ir.to_string(), Some(kinema_toml), &search)
        .expect("sync tsc-style kinema.toml + IR");

    assert_eq!(board.project_name, "tsc_msx_mock");
    assert!((board.rules.edge_clearance_mm - 0.35).abs() < 1e-6);
    assert!((board.rules.default_netclass.track_width_mm - 0.20).abs() < 1e-6);
    assert!((board.rules.netclasses["Power3V3"].track_width_mm - 0.80).abs() < 1e-6);

    // `[rules.length.qspi_length]` selected QSPI nets excluding MCU.QSPI_SS
    assert_eq!(board.rules.max_lengths.len(), 1);
    assert_eq!(board.rules.max_lengths[0].name, "qspi_length");
    assert_eq!(
        board.rules.max_lengths[0].nets,
        vec!["MCU.QSPI_SD0".to_string(), "MCU.QSPI_SD1".to_string()]
    );
    assert!((board.rules.max_lengths[0].max_length_mm - 17.0).abs() < 1e-6);

    // `[rules.skew.qspi_data_skew]`
    assert_eq!(board.rules.skew_groups.len(), 1);
    assert!((board.rules.skew_groups[0].max_skew_mm - 1.0).abs() < 1e-6);

    // `[rules.diffpair.rp_usb_d]` + `ir.diffpairs`
    assert_eq!(board.rules.diffpairs.len(), 1);
    let dp = &board.rules.diffpairs[0];
    assert_eq!(dp.name, "MCU.RP_USB_D");
    assert_eq!(dp.pos_net, "MCU.RP_USB_DP");
    assert_eq!(dp.neg_net, "MCU.RP_USB_DM");
    assert_eq!(dp.min_width_mm, Some(0.18));
    assert_eq!(dp.max_gap_mm, Some(0.55));
    assert!((dp.max_skew_mm - 4.0).abs() < 1e-6);
    assert_eq!(dp.pad_escape_mm, Some(2.0));
    assert_eq!(dp.max_uncoupled_mm, Some(0.0));

    // Wire-hub `nearby_groups` normalized to component-anchored `CART.J1` -> `["MCU.C1"]` with 3.5 mm limit
    assert_eq!(board.nearby_groups.len(), 1);
    assert_eq!(board.nearby_groups[0].hub_path, "CART.J1");
    assert_eq!(board.nearby_groups[0].members, vec!["MCU.C1".to_string()]);
    assert_eq!(board.nearby_groups[0].max_distance_mm, Some(3.5));

    board.find_component_mut("CART.J1").unwrap().placement =
        Some(Placement::new(15.0, 10.0, 0.0, ComponentSide::Front));
    board.find_component_mut("MCU.C1").unwrap().placement =
        Some(Placement::new(15.0, 16.0, 0.0, ComponentSide::Front));

    let pcb_text = export_kicad_pcb(&board).unwrap();
    assert!(pcb_text.contains("allow_soldermask_bridges"));
    assert!(
        !pcb_text.contains("(fp_text reference"),
        "legacy fp_text reference must be converted without duplication:\n{pcb_text}"
    );
    assert!(
        pcb_text.contains("(property \"Reference\" \"J1\"") && pcb_text.contains("(hide yes)"),
        "hidden Reference flag from legacy fp_text must be preserved"
    );

    let (pro_json, dru_text) = export_kicad_pro_and_dru(&board).unwrap();
    assert!(pro_json.contains("\"netclass\": \"Power3V3\""));
    assert!(dru_text.contains("(constraint diff_pair_gap (min 0.15mm))"));
    assert!(
        !dru_text.contains("(max 0.55mm)"),
        "diff_pair_gap max must be omitted from .kicad_dru when pad_escape > 0"
    );
}

#[test]
fn test_dnp_export_strips_paste_layers_graphics_and_excludes_pos() {
    let tmp = tempfile::tempdir().unwrap();
    let pcb_path = tmp.path().join("dnp_board.kicad_pcb");
    let fab_dir = tmp.path().join("fab");

    let mut board = BoardState::new(
        "dnp_paste_check",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 30.0, 20.0);

    let raw_r_pop = r#"(footprint "Test:R_0402_POP"
  (version 20240108)
  (layer "F.Cu")
  (attr smd)
  (property "Reference" "REF**" (at 0 -1.0 0) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.15))))
  (property "Value" "R_0402" (at 0 1.0 0) (layer "F.Fab") (effects (font (size 0.8 0.8) (thickness 0.15))))
  (fp_rect (start -0.9 -0.5) (end 0.9 0.5) (stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd"))
  (pad "1" smd rect (at -0.5 0) (size 0.6 0.6) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "2" smd rect (at 0.5 0) (size 0.6 0.6) (layers "F.Cu" "F.Paste" "F.Mask"))
)"#;

    let raw_r = r#"(footprint "Test:R_0402"
  (version 20240108)
  (layer "F.Cu")
  (attr smd)
  (property "Reference" "REF**" (at 0 -1.0 0) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.15))))
  (property "Value" "R_0402" (at 0 1.0 0) (layer "F.Fab") (effects (font (size 0.8 0.8) (thickness 0.15))))
  (fp_rect (start -0.9 -0.5) (end 0.9 0.5) (stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd"))
  (pad "1" smd rect (at -0.5 0) (size 0.6 0.6) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "2" smd rect (at 0.5 0) (size 0.6 0.6) (layers "F.Cu" "*.Paste" "F.Mask"))
)"#;

    let raw_qfn = r#"(footprint "Test:QFN_PASTE"
  (version 20240108)
  (layer "F.Cu")
  (attr smd)
  (property "Reference" "REF**" (at 0 -2.5 0) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.15))))
  (property "Value" "QFN" (at 0 2.5 0) (layer "F.Fab") (effects (font (size 0.8 0.8) (thickness 0.15))))
  (fp_rect (start -2.0 -2.0) (end 2.0 2.0) (stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd"))
  (fp_poly (pts (xy -0.4 -0.4) (xy 0.4 -0.4) (xy 0.4 0.4) (xy -0.4 0.4)) (stroke (width 0) (type solid)) (fill yes) (layer "F.Paste"))
  (pad "1" smd rect (at -1.2 0) (size 0.6 0.4) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "" smd rect (at 0 0) (size 0.8 0.8) (layers "F.Paste"))
)"#;

    board.footprints.insert(
        "Test:R_0402_POP".into(),
        FootprintDef {
            footprint_id: "Test:R_0402_POP".into(),
            pads: vec![
                PadDef {
                    number: "1".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: -0.5,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.6,
                    size_h: 0.6,
                    drill_mm: None,
                    layers: vec!["F.Cu".into(), "F.Paste".into(), "F.Mask".into()],
                },
                PadDef {
                    number: "2".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: 0.5,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.6,
                    size_h: 0.6,
                    drill_mm: None,
                    layers: vec!["F.Cu".into(), "F.Paste".into(), "F.Mask".into()],
                },
            ],
            courtyards: vec![vec![(-0.9, -0.5), (0.9, -0.5), (0.9, 0.5), (-0.9, 0.5)]],
            silk_lines: Vec::new(),
            fab_lines: Vec::new(),
            raw_kicad_mod: Some(raw_r_pop.into()),
            ..Default::default()
        },
    );
    board.footprints.insert(
        "Test:R_0402".into(),
        FootprintDef {
            footprint_id: "Test:R_0402".into(),
            pads: vec![
                PadDef {
                    number: "1".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: -0.5,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.6,
                    size_h: 0.6,
                    drill_mm: None,
                    layers: vec!["F.Cu".into(), "F.Paste".into(), "F.Mask".into()],
                },
                PadDef {
                    number: "2".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: 0.5,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.6,
                    size_h: 0.6,
                    drill_mm: None,
                    layers: vec!["F.Cu".into(), "*.Paste".into(), "F.Mask".into()],
                },
            ],
            courtyards: vec![vec![(-0.9, -0.5), (0.9, -0.5), (0.9, 0.5), (-0.9, 0.5)]],
            silk_lines: Vec::new(),
            fab_lines: Vec::new(),
            raw_kicad_mod: Some(raw_r.into()),
            ..Default::default()
        },
    );
    board.footprints.insert(
        "Test:QFN_PASTE".into(),
        FootprintDef {
            footprint_id: "Test:QFN_PASTE".into(),
            pads: vec![PadDef {
                number: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect,
                local_x: -1.2,
                local_y: 0.0,
                local_angle_deg: 0.0,
                size_w: 0.6,
                size_h: 0.4,
                drill_mm: None,
                layers: vec!["F.Cu".into(), "F.Paste".into(), "F.Mask".into()],
            }],
            courtyards: vec![vec![(-2.0, -2.0), (2.0, -2.0), (2.0, 2.0), (-2.0, 2.0)]],
            silk_lines: Vec::new(),
            fab_lines: Vec::new(),
            raw_kicad_mod: Some(raw_qfn.into()),
            ..Default::default()
        },
    );
    board.footprints.insert(
        "Test:SYNTH_R".into(),
        FootprintDef {
            footprint_id: "Test:SYNTH_R".into(),
            pads: vec![
                PadDef {
                    number: "1".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: -0.5,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.6,
                    size_h: 0.6,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
                PadDef {
                    number: "".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: 0.0,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.4,
                    size_h: 0.4,
                    drill_mm: None,
                    layers: vec!["F.Paste".into()],
                },
            ],
            courtyards: vec![vec![(-0.9, -0.5), (0.9, -0.5), (0.9, 0.5), (-0.9, 0.5)]],
            silk_lines: Vec::new(),
            fab_lines: Vec::new(),
            raw_kicad_mod: None,
            ..Default::default()
        },
    );

    let mk_comp = |refdes: &str, fp: &str, u: f64, v: f64, side: ComponentSide, dnp: bool| {
        ComponentInstance {
            uuid: format!("uuid-{refdes}"),
            path: refdes.into(),
            module_name: "R".into(),
            refdes: refdes.into(),
            value: if dnp { "DNP".into() } else { "10k".into() },
            footprint_id: fp.into(),
            mpn: None,
            dnp,
            properties: BTreeMap::new(),
            pads: Vec::new(),
            placement: Some(Placement::new(u, v, 0.0, side)),
            constraint: PlacementConstraint::Locked,
            block_id: None,
            silk: None,
        }
    };

    board.components.push(mk_comp(
        "R1",
        "Test:R_0402_POP",
        6.0,
        10.0,
        ComponentSide::Front,
        false,
    ));
    board.components.push(mk_comp(
        "R5",
        "Test:R_0402",
        12.0,
        10.0,
        ComponentSide::Front,
        true,
    ));
    board.components.push(mk_comp(
        "R6",
        "Test:R_0402",
        18.0,
        10.0,
        ComponentSide::Back,
        true,
    ));
    board.components.push(mk_comp(
        "U_DNP",
        "Test:QFN_PASTE",
        24.0,
        10.0,
        ComponentSide::Front,
        true,
    ));
    board.components.push(mk_comp(
        "R7",
        "Test:SYNTH_R",
        12.0,
        15.0,
        ComponentSide::Front,
        true,
    ));

    let pcb_text = export_kicad_pcb(&board).expect("export DNP board");
    std::fs::write(&pcb_path, &pcb_text).unwrap();

    // Verify S-expression: no empty `(layers)` and only R1 has paste layers in footprint nodes
    let ast = parse_sexpr(&pcb_text).expect("valid exported S-expr");
    let root = ast.as_list().unwrap();
    for node in root.iter().filter(|n| n.head() == Some("footprint")) {
        let is_dnp = node
            .find_child("attr")
            .and_then(Sexpr::as_list)
            .is_some_and(|l| l.iter().any(|t| t.as_atom() == Some("dnp")));
        let rendered = node.to_string();
        if is_dnp {
            assert!(
                !rendered.contains(".Paste"),
                "DNP footprint must not contain any *.Paste layers or graphics:\n{rendered}"
            );
            assert!(
                !rendered.contains("(layers)"),
                "DNP footprint must not contain empty (layers) node:\n{rendered}"
            );
        } else {
            assert!(
                rendered.contains("F.Paste"),
                "Populated footprint R1 must keep F.Paste:\n{rendered}"
            );
        }
    }

    // Real kicad-cli verification: DRC clean, F_Paste has only R1's 2 flashes, B_Paste has 0 flashes, POS excludes DNP!
    let drc = run_kicad_drc(&board, &pcb_path, false).expect("kicad-cli drc on DNP board");
    assert!(drc.passed, "expected clean DRC on DNP board: {drc:#?}");

    let fab_files = export_gerbers_and_fab(&pcb_path, &fab_dir).expect("export gerbers & pos");
    let f_paste = fab_files
        .iter()
        .find(|p| p.file_name().unwrap().to_string_lossy().contains("F_Paste"))
        .expect("F_Paste gerber");
    let b_paste = fab_files
        .iter()
        .find(|p| p.file_name().unwrap().to_string_lossy().contains("B_Paste"))
        .expect("B_Paste gerber");
    let pos_csv = fab_files
        .iter()
        .find(|p| {
            p.file_name()
                .unwrap()
                .to_string_lossy()
                .ends_with("-pos.csv")
        })
        .expect("POS csv");

    let f_paste_txt = std::fs::read_to_string(f_paste).unwrap();
    let f_flashes = f_paste_txt.lines().filter(|l| l.ends_with("D03*")).count();
    assert_eq!(
        f_flashes, 2,
        "Expected exactly 2 F.Paste flashes (from populated R1 only), got {f_flashes}:\n{f_paste_txt}"
    );
    assert!(
        !f_paste_txt.contains("G36*"),
        "DNP fp_poly on F.Paste must not emit Gerber polygon region (G36*):\n{f_paste_txt}"
    );

    let b_paste_txt = std::fs::read_to_string(b_paste).unwrap();
    let b_flashes = b_paste_txt.lines().filter(|l| l.ends_with("D03*")).count();
    assert_eq!(
        b_flashes, 0,
        "Expected 0 B.Paste flashes for DNP B.Cu resistor R6, got {b_flashes}:\n{b_paste_txt}"
    );

    let pos_txt = std::fs::read_to_string(pos_csv).unwrap();
    assert!(
        pos_txt.contains("\"R1\"") || pos_txt.contains("R1,"),
        "R1 missing in POS:\n{pos_txt}"
    );
    for dnp_ref in ["R5", "R6", "R7", "U_DNP"] {
        assert!(
            !pos_txt.contains(dnp_ref),
            "DNP component {dnp_ref} must be excluded from POS CSV:\n{pos_txt}"
        );
    }
}
