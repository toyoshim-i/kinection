use kinection_model::{
    BoardState, ComponentInstance, ComponentPadBinding, ComponentSide, ContourPrimitive,
    DesignRules, FootprintDef, LayerStackup, NetDef, NetRole, PadDef, PadKind, PadRef, PadShape,
    Placement, PlacementConstraint, Point2D,
};
use std::collections::BTreeMap;
use std::path::Path;
use std::process::Command;
use tempfile::TempDir;

fn run_cli(args: &[&str]) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_kinection"))
        .args(args)
        .output()
        .expect("spawn kinection binary")
}

fn seed_demo_board(board_path: &Path) {
    let mut board = BoardState::new(
        "ergonomics_demo",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.footprints.insert(
        "FP:R0603".into(),
        FootprintDef {
            footprint_id: "FP:R0603".into(),
            pads: vec![
                PadDef {
                    number: "1".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: -0.8,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.9,
                    size_h: 0.9,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
                PadDef {
                    number: "2".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: 0.8,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.9,
                    size_h: 0.9,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                },
            ],
            courtyards: vec![vec![(-1.6, -0.8), (1.6, -0.8), (1.6, 0.8), (-1.6, 0.8)]],
            silk_lines: Vec::new(),
            fab_lines: Vec::new(),
            raw_kicad_mod: None,
            ..Default::default()
        },
    );

    for (path, refdes, net1, net2, pl) in [
        ("AUD_R1", "R1", "SIG_A", "GND", Some((10.0, 10.0))),
        ("AUD_R2", "R2", "SIG_A", "GND", Some((20.0, 10.0))),
        ("AUD_R3", "R3", "SIG_B", "GND", None),
        ("DIG_R4", "R4", "SIG_B", "GND", Some((30.0, 10.0))),
    ] {
        board.components.push(ComponentInstance {
            uuid: path.into(),
            path: path.into(),
            module_name: "R".into(),
            refdes: refdes.into(),
            value: "10k".into(),
            footprint_id: "FP:R0603".into(),
            mpn: None,
            dnp: false,
            properties: BTreeMap::new(),
            pads: vec![
                ComponentPadBinding {
                    pad_number: "1".into(),
                    port_name: "A".into(),
                    etype: "passive".into(),
                    net: Some(net1.into()),
                },
                ComponentPadBinding {
                    pad_number: "2".into(),
                    port_name: "B".into(),
                    etype: "passive".into(),
                    net: Some(net2.into()),
                },
            ],
            placement: pl.map(|(u, v)| Placement::new(u, v, 0.0, ComponentSide::Front)),
            constraint: PlacementConstraint::Free,
            block_id: None,
            silk: None,
        });
    }

    let pref = |c: &str, r: &str, p: &str| PadRef {
        component_path: c.into(),
        component_ref: r.into(),
        pad_number: p.into(),
        port_name: p.into(),
        etype: "passive".into(),
    };
    board.nets.push(NetDef {
        name: "SIG_A".into(),
        width_mm: Some(0.20),
        clearance_mm: Some(0.15),
        current: None,
        netclass: None,
        diffpair: None,
        role: NetRole::Signal,
        pads: vec![pref("AUD_R1", "R1", "1"), pref("AUD_R2", "R2", "1")],
    });
    board.nets.push(NetDef {
        name: "SIG_B".into(),
        width_mm: Some(0.20),
        clearance_mm: Some(0.15),
        current: None,
        netclass: None,
        diffpair: None,
        role: NetRole::Signal,
        pads: vec![pref("AUD_R3", "R3", "1"), pref("DIG_R4", "R4", "1")],
    });
    board.nets.push(NetDef {
        name: "GND".into(),
        width_mm: None,
        clearance_mm: None,
        current: None,
        netclass: None,
        diffpair: None,
        role: NetRole::Pour,
        pads: vec![
            pref("AUD_R1", "R1", "2"),
            pref("AUD_R2", "R2", "2"),
            pref("AUD_R3", "R3", "2"),
            pref("DIG_R4", "R4", "2"),
        ],
    });
    board.save_to_path(board_path).unwrap();
}

#[test]
fn test_issue_10_cli_ergonomics_end_to_end() {
    let tmp = TempDir::new().unwrap();
    let board_path = tmp.path().join("board.kinection.json");
    let b = board_path.to_str().unwrap();
    seed_demo_board(&board_path);

    // 1. outline: per-corner chamfer/fillet + circular and slotted cutouts
    let out = run_cli(&[
        "outline",
        "--board",
        b,
        "--rect",
        "50,40",
        "--radius",
        "2.0",
        "--corner",
        "tr:chamfer=4.0",
        "--corner",
        "bl:sharp",
        "--cutout-circle",
        "15,25,2.5",
        "--cutout-slot",
        "28,25,36,25,3.0",
    ]);
    assert!(
        out.status.success(),
        "outline failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let board = BoardState::load_from_path(&board_path).unwrap();
    // BL sharp, BR fillet (Arc), TR chamfer (Line), TL fillet (Arc) => exactly 2 Arcs in outer contour
    let outer_arcs = board
        .outline
        .outer
        .primitives
        .iter()
        .filter(|p| matches!(p, ContourPrimitive::Arc { .. }))
        .count();
    assert_eq!(outer_arcs, 2);
    assert_eq!(board.outline.cutouts.len(), 2);
    // Point inside circle cutout (15, 25) and inside slot (32, 25) are excluded
    assert!(!board.outline.contains_point(Point2D::new(15.0, 25.0)));
    assert!(!board.outline.contains_point(Point2D::new(32.0, 25.0)));
    assert!(board.outline.contains_point(Point2D::new(5.0, 5.0)));

    // 2a. place-set batch swap: swapping AUD_R1 and AUD_R2 in one invocation emits ZERO transient overlaps
    let out = run_cli(&[
        "place-set",
        "--board",
        b,
        "AUD_R1=20,10,0",
        "AUD_R2=10,10,0",
        "--json",
    ]);
    assert!(
        out.status.success(),
        "place-set swap failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let swap_json: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(
        swap_json["diagnostics"].as_array().unwrap().len(),
        0,
        "batch swap must not emit transient courtyard-overlap: {swap_json}"
    );

    // 2b. place-set wildcard + coordinate-free --region (preserves AUD_R1/R2 coords, leaves AUD_R3 unplaced)
    let out = run_cli(&["place-set", "--board", b, "AUD_*", "--region", "4,4,25,20"]);
    assert!(
        out.status.success(),
        "wildcard --region failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let board = BoardState::load_from_path(&board_path).unwrap();
    for path in ["AUD_R1", "AUD_R2", "AUD_R3"] {
        let comp = board.find_component(path).unwrap();
        assert!(
            matches!(comp.constraint, PlacementConstraint::RegionBox { .. }),
            "{path} should have RegionBox constraint"
        );
    }
    assert!(board.find_component("AUD_R3").unwrap().placement.is_none());
    assert_eq!(
        board.find_component("AUD_R1").unwrap().placement.unwrap().u,
        20.0
    );
    assert!(matches!(
        board.find_component("DIG_R4").unwrap().constraint,
        PlacementConstraint::Free
    ));

    // 3. route-manual immediate clearance checking (rejects short/violation unless --force)
    let out = run_cli(&[
        "route-manual",
        "--board",
        b,
        "--net",
        "SIG_A",
        "--layer",
        "F.Cu",
        "--points",
        "9.2,10;9.2,15;19.2,15;19.2,10",
    ]);
    assert!(
        out.status.success(),
        "clean manual route failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );

    // Crossing right on top of SIG_A at v=15 on F.Cu must be REJECTED without --force!
    let out_bad = run_cli(&[
        "route-manual",
        "--board",
        b,
        "--net",
        "SIG_B",
        "--layer",
        "F.Cu",
        "--points",
        "14,12;14,18",
    ]);
    assert!(
        !out_bad.status.success(),
        "shorting manual route should fail without --force"
    );
    let err_txt = String::from_utf8_lossy(&out_bad.stderr);
    assert!(
        err_txt.contains("clearance violation") && err_txt.contains("--force"),
        "expected clearance violation diagnostic, got: {err_txt}"
    );
    let board_after_reject = BoardState::load_from_path(&board_path).unwrap();
    assert!(
        board_after_reject.tracks.iter().all(|t| t.net != "SIG_B"),
        "rejected manual route must not mutate board"
    );

    // With --force it commits while still reporting the diagnostic.
    let out_force = run_cli(&[
        "route-manual",
        "--board",
        b,
        "--net",
        "SIG_B",
        "--layer",
        "F.Cu",
        "--points",
        "14,12;14,18",
        "--force",
    ]);
    assert!(
        out_force.status.success(),
        "--force manual route failed: {}",
        String::from_utf8_lossy(&out_force.stderr)
    );

    // 4. route-lock and route-unlock subcommands
    let out_lock = run_cli(&["route-lock", "--board", b, "--nets", "SIG_A"]);
    assert!(
        out_lock.status.success(),
        "route-lock failed: {}",
        String::from_utf8_lossy(&out_lock.stderr)
    );
    let board_locked = BoardState::load_from_path(&board_path).unwrap();
    assert!(board_locked
        .tracks
        .iter()
        .filter(|t| t.net == "SIG_A")
        .all(|t| t.locked));
    assert!(board_locked
        .tracks
        .iter()
        .filter(|t| t.net == "SIG_B")
        .all(|t| !t.locked));

    let out_unlock = run_cli(&["route-unlock", "--board", b, "--nets", "SIG_A"]);
    assert!(out_unlock.status.success());
    let board_unlocked = BoardState::load_from_path(&board_path).unwrap();
    assert!(board_unlocked
        .tracks
        .iter()
        .filter(|t| t.net == "SIG_A")
        .all(|t| !t.locked));
}

#[test]
fn test_issue_24_sync_bare_kinema_toml_resolves_project_fp_lib_table() {
    let tmp = TempDir::new().unwrap();
    let lib_dir = tmp.path().join("local_fp.pretty");
    std::fs::create_dir_all(&lib_dir).unwrap();
    let kicad_mod = r#"(footprint "BarePart"
        (layer "F.Cu")
        (pad "1" smd rect (at -0.5 0) (size 0.5 0.5) (layers "F.Cu" "F.Paste" "F.Mask"))
        (pad "2" smd rect (at 0.5 0) (size 0.5 0.5) (layers "F.Cu" "F.Paste" "F.Mask"))
    )"#;
    std::fs::write(lib_dir.join("BarePart.kicad_mod"), kicad_mod).unwrap();
    std::fs::write(
        tmp.path().join("fp-lib-table"),
        "(fp_lib_table\n  (version 7)\n  (lib (name \"ProjLib\") (type \"KiCad\") (uri \"${KIPRJMOD}/local_fp.pretty\") (options \"\") (descr \"\"))\n)\n",
    )
    .unwrap();
    std::fs::write(
        tmp.path().join("kinema.toml"),
        "[project]\nname = \"bare_sync\"\n[netclass.Power5V]\ntrack_width = \"1.0mm\"\nmin_width = \"0.5mm\"\n",
    )
    .unwrap();
    let ir_json = r#"{
        "top": "bare_sync",
        "components": [
            {
                "path": "R1",
                "module": "Resistor",
                "refdes": "R1",
                "value": "10k",
                "footprint": "ProjLib:BarePart",
                "pads": [
                    {"number": "1", "port": "A", "etype": "passive", "net": "V5"},
                    {"number": "2", "port": "B", "etype": "passive", "net": "GND"}
                ]
            }
        ],
        "nets": [
            {"name": "V5", "netclass": "Power5V", "pads": [{"component": "R1", "ref": "R1", "pad": "1", "port": "A", "etype": "passive"}]},
            {"name": "GND", "pads": [{"component": "R1", "ref": "R1", "pad": "2", "port": "B", "etype": "passive"}]}
        ]
    }"#;
    std::fs::write(tmp.path().join("ir.json"), ir_json).unwrap();

    // 1. Bare `--kinema-toml kinema.toml` from project cwd must find `./fp-lib-table`
    let out = Command::new(env!("CARGO_BIN_EXE_kinection"))
        .current_dir(tmp.path())
        .args([
            "sync",
            "--board",
            "board.kinection.json",
            "--ir",
            "ir.json",
            "--kinema-toml",
            "kinema.toml",
        ])
        .output()
        .expect("run bare sync");
    assert!(
        out.status.success(),
        "bare --kinema-toml failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let board = BoardState::load_from_path(&tmp.path().join("board.kinection.json")).unwrap();
    assert!(board.footprints.contains_key("ProjLib:BarePart"));
    assert_eq!(
        board
            .rules
            .netclasses
            .get("Power5V")
            .and_then(|nc| nc.min_width_mm),
        Some(0.5)
    );

    // 2. Omitting `--kinema-toml` when `./kinema.toml` exists must also find `./fp-lib-table`
    let out2 = Command::new(env!("CARGO_BIN_EXE_kinection"))
        .current_dir(tmp.path())
        .args([
            "sync",
            "--board",
            "board2.kinection.json",
            "--ir",
            "ir.json",
        ])
        .output()
        .expect("run implicit kinema.toml sync");
    assert!(
        out2.status.success(),
        "implicit kinema.toml sync failed: {}",
        String::from_utf8_lossy(&out2.stderr)
    );
}

