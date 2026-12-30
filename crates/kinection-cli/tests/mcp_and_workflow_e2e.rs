use std::io::{BufRead, BufReader, Write};
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};

struct McpClient {
    child: Child,
    stdin: ChildStdin,
    stdout: BufReader<ChildStdout>,
    next_id: u64,
}

impl McpClient {
    fn spawn() -> Self {
        let bin = env!("CARGO_BIN_EXE_kinection");
        let mut child = Command::new(bin)
            .arg("mcp")
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn kinection mcp");
        let stdin = child.stdin.take().unwrap();
        let stdout = BufReader::new(child.stdout.take().unwrap());
        let mut client = Self {
            child,
            stdin,
            stdout,
            next_id: 1,
        };
        let init_resp = client.request(
            "initialize",
            serde_json::json!({
                "protocolVersion": "2024-11-05",
                "capabilities": {},
                "clientInfo": { "name": "kinection-e2e", "version": "0.1.0" }
            }),
        );
        assert!(init_resp["result"]["serverInfo"]["name"] == "kinection");
        client
    }

    fn request(&mut self, method: &str, params: serde_json::Value) -> serde_json::Value {
        let id = self.next_id;
        self.next_id += 1;
        let req = serde_json::json!({
            "jsonrpc": "2.0",
            "id": id,
            "method": method,
            "params": params,
        });
        let mut line = serde_json::to_string(&req).unwrap();
        line.push('\n');
        self.stdin.write_all(line.as_bytes()).unwrap();
        self.stdin.flush().unwrap();

        let mut resp_line = String::new();
        self.stdout.read_line(&mut resp_line).unwrap();
        let resp: serde_json::Value =
            serde_json::from_str(&resp_line).expect("valid JSON-RPC response");
        assert_eq!(resp["id"], id);
        resp
    }

    fn call_tool(&mut self, name: &str, arguments: serde_json::Value) -> serde_json::Value {
        let resp = self.request(
            "tools/call",
            serde_json::json!({
                "name": name,
                "arguments": arguments,
            }),
        );
        resp["result"].clone()
    }
}

impl Drop for McpClient {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

#[test]
fn test_guide_discoverability_for_placement_partial_routing_and_autorouter() {
    let bin = env!("CARGO_BIN_EXE_kinection");
    for query in ["placement", "partial-routing", "autorouter", "workflow"] {
        let out = Command::new(bin)
            .args(["guide", query, "--plain"])
            .output()
            .expect("run kinection guide");
        assert!(
            out.status.success(),
            "guide '{query}' failed: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        let text = String::from_utf8_lossy(&out.stdout);
        assert!(
            text.len() > 100,
            "expected rich guide content for '{query}'"
        );
    }

    let explain = Command::new(bin)
        .args(["explain", "route-timeout", "--plain"])
        .output()
        .expect("run kinection explain");
    assert!(explain.status.success());
    assert!(String::from_utf8_lossy(&explain.stdout).contains("route-timeout"));
}

#[test]
fn test_mcp_end_to_end_kinema_issue_23_workflow_and_kicad_drc() {
    let tmp = tempfile::tempdir().unwrap();
    let board_path = tmp.path().join("board.kinection.json");
    let ir_path = tmp.path().join("ir.json");
    let pcb_path = tmp.path().join("board.kicad_pcb");
    let fab_dir = tmp.path().join("fab");
    let png_path = tmp.path().join("preview.png");
    let svg_path = tmp.path().join("preview.svg");

    // Build a custom project footprint library so this E2E test runs deterministically
    // and also resolves a real system footprint (`Capacitor_SMD:C_0402_1005Metric`)!
    let pretty_dir = tmp.path().join("footprints").join("CartTest.pretty");
    std::fs::create_dir_all(&pretty_dir).unwrap();
    let fp_table_path = tmp.path().join("fp-lib-table");
    std::fs::write(
        &fp_table_path,
        r#"(fp_lib_table
  (version 7)
  (lib (name "CartTest")(type "KiCad")(uri "${KIPRJMOD}/footprints/CartTest.pretty")(options "")(descr ""))
)
"#,
    )
    .unwrap();

    // 6-pad compact header/IC row footprint (pins 1..4 = CHR[0..3], pin 5 = V3_3, pin 6 = GND)
    let row6_mod = r#"(footprint "BUS_6"
  (version 20240108)
  (generator "kinection-test")
  (layer "F.Cu")
  (property "Reference" "REF**" (at 0 -3.2 0) (layer "F.SilkS")
    (effects (font (size 1 1) (thickness 0.15))))
  (property "Value" "BUS_6" (at 0 3.2 0) (layer "F.Fab")
    (effects (font (size 1 1) (thickness 0.15))))
  (fp_rect (start -1.1 -2.7) (end 1.1 2.7) (stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd"))
  (fp_rect (start -0.8 -2.4) (end 0.8 2.4) (stroke (width 0.1) (type solid)) (fill none) (layer "F.Fab"))
  (pad "1" smd rect (at 0 -2.0) (size 0.9 0.4) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "2" smd rect (at 0 -1.2) (size 0.9 0.4) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "3" smd rect (at 0 -0.4) (size 0.9 0.4) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "4" smd rect (at 0 0.4) (size 0.9 0.4) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "5" smd rect (at 0 1.2) (size 0.9 0.4) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "6" smd rect (at 0 2.0) (size 0.9 0.4) (layers "F.Cu" "F.Paste" "F.Mask"))
)
"#;
    std::fs::write(pretty_dir.join("BUS_6.kicad_mod"), row6_mod).unwrap();

    // Sliding top-edge connector footprint with large shield pad blocking F.Cu/B.Cu in its body
    let usb_mod = r#"(footprint "USB_BLOCK"
  (version 20240108)
  (generator "kinection-test")
  (layer "F.Cu")
  (property "Reference" "REF**" (at 0 -4.2 0) (layer "F.SilkS")
    (effects (font (size 1 1) (thickness 0.15))))
  (property "Value" "USB_BLOCK" (at 0 4.2 0) (layer "F.Fab")
    (effects (font (size 1 1) (thickness 0.15))))
  (fp_rect (start -2.5 -3.6) (end 2.5 3.6) (stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd"))
  (pad "1" smd rect (at -0.8 -2.8) (size 0.7 0.7) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "2" smd rect (at 0.8 -2.8) (size 0.7 0.7) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "S1" smd rect (at 0 0.5) (size 4.2 5.4) (layers "F.Cu" "F.Mask"))
)
"#;
    std::fs::write(pretty_dir.join("USB_BLOCK.kicad_mod"), usb_mod).unwrap();

    let cap_mod = r#"(footprint "C_0402"
  (version 20240108)
  (generator "kinection-test")
  (layer "F.Cu")
  (property "Reference" "REF**" (at 0 -1.2 0) (layer "F.SilkS")
    (effects (font (size 0.8 0.8) (thickness 0.15))))
  (property "Value" "C_0402" (at 0 1.2 0) (layer "F.Fab")
    (effects (font (size 0.8 0.8) (thickness 0.15))))
  (fp_rect (start -0.95 -0.55) (end 0.95 0.55) (stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd"))
  (pad "1" smd rect (at -0.48 0) (size 0.56 0.62) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "2" smd rect (at 0.48 0) (size 0.56 0.62) (layers "F.Cu" "F.Paste" "F.Mask"))
)
"#;
    std::fs::write(pretty_dir.join("C_0402.kicad_mod"), cap_mod).unwrap();

    // Kinema FlatNetlistIR JSON with 4 components: MCU.U1, U_CHR, USB.J_USB, and MCU.C_BYP (in nearby_groups)
    let ir_json = serde_json::json!({
        "top_module": "cartridge_top",
        "components": [
            {
                "path": "MCU.U1",
                "module_name": "MCU_Core",
                "identity_key": "MCU.U1",
                "uuid": "11111111-1111-5111-8111-111111111111",
                "refdes": "U1",
                "prefix": "U",
                "footprint": "CartTest:BUS_6",
                "mpn": "RP2350B",
                "value": "RP2350B",
                "dnp": false,
                "properties": {},
                "pads": [
                    {"component_path": "MCU.U1", "component_ref": "U1", "pad_number": "1", "port_name": "CHR0", "etype": "bidirectional"},
                    {"component_path": "MCU.U1", "component_ref": "U1", "pad_number": "2", "port_name": "CHR1", "etype": "bidirectional"},
                    {"component_path": "MCU.U1", "component_ref": "U1", "pad_number": "3", "port_name": "CHR2", "etype": "bidirectional"},
                    {"component_path": "MCU.U1", "component_ref": "U1", "pad_number": "4", "port_name": "CHR3", "etype": "bidirectional"},
                    {"component_path": "MCU.U1", "component_ref": "U1", "pad_number": "5", "port_name": "VDD", "etype": "power_in"},
                    {"component_path": "MCU.U1", "component_ref": "U1", "pad_number": "6", "port_name": "GND", "etype": "power_in"}
                ]
            },
            {
                "path": "CHR.U_CHR",
                "module_name": "SRAM",
                "identity_key": "CHR.U_CHR",
                "uuid": "22222222-2222-5222-8222-222222222222",
                "refdes": "U2",
                "prefix": "U",
                "footprint": "CartTest:BUS_6",
                "mpn": "CY62148",
                "value": "512K_SRAM",
                "dnp": false,
                "properties": {},
                "pads": [
                    {"component_path": "CHR.U_CHR", "component_ref": "U2", "pad_number": "1", "port_name": "A0", "etype": "input"},
                    {"component_path": "CHR.U_CHR", "component_ref": "U2", "pad_number": "2", "port_name": "A1", "etype": "input"},
                    {"component_path": "CHR.U_CHR", "component_ref": "U2", "pad_number": "3", "port_name": "A2", "etype": "input"},
                    {"component_path": "CHR.U_CHR", "component_ref": "U2", "pad_number": "4", "port_name": "A3", "etype": "input"},
                    {"component_path": "CHR.U_CHR", "component_ref": "U2", "pad_number": "5", "port_name": "VCC", "etype": "power_in"},
                    {"component_path": "CHR.U_CHR", "component_ref": "U2", "pad_number": "6", "port_name": "GND", "etype": "power_in"}
                ]
            },
            {
                "path": "USB.J_USB",
                "module_name": "USBC",
                "identity_key": "USB.J_USB",
                "uuid": "33333333-3333-5333-8333-333333333333",
                "refdes": "J1",
                "prefix": "J",
                "footprint": "CartTest:USB_BLOCK",
                "mpn": null,
                "value": "USB-C",
                "dnp": false,
                "properties": {},
                "pads": [
                    {"component_path": "USB.J_USB", "component_ref": "J1", "pad_number": "1", "port_name": "VBUS", "etype": "power_out"},
                    {"component_path": "USB.J_USB", "component_ref": "J1", "pad_number": "2", "port_name": "GND", "etype": "power_in"},
                    {"component_path": "USB.J_USB", "component_ref": "J1", "pad_number": "S1", "port_name": "SHIELD", "etype": "passive"}
                ]
            },
            {
                "path": "MCU.C_BYP",
                "module_name": "C",
                "identity_key": "MCU.C_BYP",
                "uuid": "44444444-4444-5444-8444-444444444444",
                "refdes": "C1",
                "prefix": "C",
                "footprint": "CartTest:C_0402",
                "mpn": null,
                "value": "100nF",
                "dnp": false,
                "properties": {},
                "pads": [
                    {"component_path": "MCU.C_BYP", "component_ref": "C1", "pad_number": "1", "port_name": "P1", "etype": "passive"},
                    {"component_path": "MCU.C_BYP", "component_ref": "C1", "pad_number": "2", "port_name": "P2", "etype": "passive"}
                ]
            }
        ],
        "nets": [
            {
                "name": "CHR[0]", "width": "0.28mm", "current": null, "netclass": null, "diffpair": null,
                "pads": [
                    {"component_path": "MCU.U1", "component_ref": "U1", "pad_number": "1", "port_name": "CHR0", "etype": "bidirectional"},
                    {"component_path": "CHR.U_CHR", "component_ref": "U2", "pad_number": "1", "port_name": "A0", "etype": "input"}
                ]
            },
            {
                "name": "CHR[1]", "width": "0.28mm", "current": null, "netclass": null, "diffpair": null,
                "pads": [
                    {"component_path": "MCU.U1", "component_ref": "U1", "pad_number": "2", "port_name": "CHR1", "etype": "bidirectional"},
                    {"component_path": "CHR.U_CHR", "component_ref": "U2", "pad_number": "2", "port_name": "A1", "etype": "input"}
                ]
            },
            {
                "name": "CHR[2]", "width": "0.28mm", "current": null, "netclass": null, "diffpair": null,
                "pads": [
                    {"component_path": "MCU.U1", "component_ref": "U1", "pad_number": "3", "port_name": "CHR2", "etype": "bidirectional"},
                    {"component_path": "CHR.U_CHR", "component_ref": "U2", "pad_number": "3", "port_name": "A2", "etype": "input"}
                ]
            },
            {
                "name": "CHR[3]", "width": "0.28mm", "current": null, "netclass": null, "diffpair": null,
                "pads": [
                    {"component_path": "MCU.U1", "component_ref": "U1", "pad_number": "4", "port_name": "CHR3", "etype": "bidirectional"},
                    {"component_path": "CHR.U_CHR", "component_ref": "U2", "pad_number": "4", "port_name": "A3", "etype": "input"}
                ]
            },
            {
                "name": "V3_3", "width": "0.25mm", "current": null, "netclass": null, "diffpair": null,
                "pads": [
                    {"component_path": "MCU.U1", "component_ref": "U1", "pad_number": "5", "port_name": "VDD", "etype": "power_in"},
                    {"component_path": "CHR.U_CHR", "component_ref": "U2", "pad_number": "5", "port_name": "VCC", "etype": "power_in"},
                    {"component_path": "MCU.C_BYP", "component_ref": "C1", "pad_number": "1", "port_name": "P1", "etype": "passive"}
                ]
            },
            {
                "name": "GND", "width": null, "current": null, "netclass": null, "diffpair": null,
                "pads": [
                    {"component_path": "MCU.U1", "component_ref": "U1", "pad_number": "6", "port_name": "GND", "etype": "power_in"},
                    {"component_path": "CHR.U_CHR", "component_ref": "U2", "pad_number": "6", "port_name": "GND", "etype": "power_in"},
                    {"component_path": "USB.J_USB", "component_ref": "J1", "pad_number": "2", "port_name": "GND", "etype": "power_in"},
                    {"component_path": "USB.J_USB", "component_ref": "J1", "pad_number": "S1", "port_name": "SHIELD", "etype": "passive"},
                    {"component_path": "MCU.C_BYP", "component_ref": "C1", "pad_number": "2", "port_name": "P2", "etype": "passive"}
                ]
            }
        ],
        "nearby_groups": [
            {
                "hub_wire": "V3_3",
                "hub_path": "MCU.U1",
                "members": ["MCU.C_BYP"],
                "pads": []
            }
        ],
        "join_nodes": []
    });
    std::fs::write(&ir_path, serde_json::to_string_pretty(&ir_json).unwrap()).unwrap();

    let mut mcp = McpClient::spawn();
    let tools_list = mcp.request("tools/list", serde_json::json!({}));
    let tool_names: Vec<&str> = tools_list["result"]["tools"]
        .as_array()
        .unwrap()
        .iter()
        .filter_map(|t| t["name"].as_str())
        .collect();
    for expected in [
        "doc_list",
        "doc_read",
        "init",
        "outline",
        "sync",
        "place-set",
        "place-move",
        "place-auto",
        "estimate",
        "corridor",
        "route-manual",
        "route-auto",
        "pour",
        "silk",
        "render",
        "snapshot",
        "export-kicad",
        "drc",
    ] {
        assert!(
            tool_names.contains(&expected),
            "missing MCP tool '{expected}' in {tool_names:?}"
        );
    }

    let b = board_path.to_str().unwrap();

    // 1. init + outline + keepout (leaving a narrow channel when USB.J_USB sits in the middle!)
    let r = mcp.call_tool(
        "init",
        serde_json::json!({ "board": b, "name": "fc_demo", "layers": "2", "thickness": "1.2" }),
    );
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");

    let r = mcp.call_tool(
        "outline",
        serde_json::json!({ "board": b, "rect": "0,0,46,20.8" }),
    );
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");

    // Lower keepout slot from v=0..12.3 at u=20.5..25.5 so when USB.J_USB sits at u=23.0 on the top edge
    // (shield pad bottom at v=13.5), only a ~1.2 mm F.Cu channel remains (fitting at most 2 below + 1 above < 4 of 0.28 mm CHR[0..3])!
    let r = mcp.call_tool(
        "keepout",
        serde_json::json!({
            "board": b,
            "add": "lower_slot",
            "rect": "20.5,0.0,25.5,12.3",
            "forbid": ["footprints", "tracks", "vias"]
        }),
    );
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");

    // 2. Direct sync from Kinema IR (no KiCad GUI!)
    let r = mcp.call_tool(
        "sync",
        serde_json::json!({
            "board": b,
            "ir": ir_path.to_str().unwrap(),
            "fp-lib-table": fp_table_path.to_str().unwrap()
        }),
    );
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");
    assert_eq!(r["structuredContent"]["total_components"], 4);

    // 3. Place anchors MCU.U1 (right) & CHR.U_CHR (left), and place USB.J_USB on a top-edge slide
    // right at u=23.0, v=16.6 so the F.Cu gap between lower_slot (v=12.2) and J_USB pad (v~13.4) is tiny!
    let r = mcp.call_tool(
        "place-set",
        serde_json::json!({
            "board": b,
            "specs": ["CHR.U_CHR=8.0,14.0,0", "MCU.U1=38.0,14.0,0"],
            "lock": true
        }),
    );
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");

    let r = mcp.call_tool(
        "place-set",
        serde_json::json!({
            "board": b,
            "specs": ["USB.J_USB=23.0,16.7,0"],
            "slide": "14.0,16.7,34.0,16.7,0"
        }),
    );
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");

    // Auto-place remaining unplaced MCU.C_BYP decoupling capacitor!
    let r = mcp.call_tool(
        "place-auto",
        serde_json::json!({
            "board": b,
            "only-unplaced": true,
            "seed": "42",
            "render": true
        }),
    );
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");
    // Verify multimodal PNG image was returned inline!
    assert_eq!(r["content"][1]["type"], "image");
    assert_eq!(r["content"][1]["mimeType"], "image/png");

    // Lock a critical route on V3_3 connecting U2.5 (8.0, 12.8) and U1.5 (38.0, 12.8) via B.Cu!
    let r = mcp.call_tool(
        "route-manual",
        serde_json::json!({
            "board": b,
            "net": "V3_3",
            "layer": "F.Cu",
            "points": "8.0,12.8;9.2,12.8",
            "vias": "9.2,12.8",
            "lock": true
        }),
    );
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");
    let r = mcp.call_tool(
        "route-manual",
        serde_json::json!({
            "board": b,
            "net": "V3_3",
            "layer": "B.Cu",
            "points": "9.2,12.8;36.8,12.8",
            "lock": true
        }),
    );
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");
    let r = mcp.call_tool(
        "route-manual",
        serde_json::json!({
            "board": b,
            "net": "V3_3",
            "layer": "F.Cu",
            "points": "36.8,12.8;38.0,12.8",
            "vias": "36.8,12.8",
            "lock": true
        }),
    );
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");

    let r = mcp.call_tool(
        "corridor",
        serde_json::json!({
            "board": b,
            "name": "chr_front",
            "nets": ["CHR[*]"],
            "layer-cost": "F.Cu=1.0,B.Cu=-1.0"
        }),
    );
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");

    // Save baseline snapshot before attempting blocked CHR[*] bus route
    let r = mcp.call_tool(
        "snapshot",
        serde_json::json!({ "board": b, "save": "usb_blocking" }),
    );
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");

    // 4. Attempt routing CHR[*] through the narrow F.Cu channel -> blocked/partial with bottleneck JSON + image!
    let cand_blocked = tmp.path().join("cand_blocked.kinection.json");
    let r = mcp.call_tool(
        "route-auto",
        serde_json::json!({
            "board": b,
            "nets": ["CHR[*]"],
            "iters": "15",
            "out": cand_blocked.to_str().unwrap(),
            "render": true
        }),
    );
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");
    assert_eq!(r["structuredContent"]["status"], "partial");
    assert!(!r["structuredContent"]["unrouted"]
        .as_array()
        .unwrap()
        .is_empty());
    assert!(r["structuredContent"]["bottleneck"].is_object());
    assert_eq!(r["content"][1]["type"], "image");

    // 5. Slide USB.J_USB along its permitted slide segment to u=14.0 (opening the gap at u=20.5..25.5)
    // and remove the F.Cu-only restriction so all signals & V3_3 complete cleanly!
    let r = mcp.call_tool(
        "place-move",
        serde_json::json!({
            "board": b,
            "target": "USB.J_USB",
            "to": "14.0,16.7"
        }),
    );
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");

    let r = mcp.call_tool(
        "corridor",
        serde_json::json!({
            "board": b,
            "name": "chr_front",
            "remove": true
        }),
    );
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");

    // Fanout GND pads, route CHR[*] and remaining V3_3 branch to C_BYP, pour GND, silk, and run real KiCad DRC!
    let r = mcp.call_tool("fanout", serde_json::json!({ "board": b, "nets": ["GND"] }));
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");

    let r = mcp.call_tool(
        "route-auto",
        serde_json::json!({ "board": b, "nets": ["CHR[*]", "V3_3"], "iters": "40" }),
    );
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");
    assert_eq!(r["structuredContent"]["status"], "complete", "{r:?}");

    // Verify locked V3_3 manual copper and unrelated anchors remained intact!
    let cmp = mcp.call_tool(
        "snapshot",
        serde_json::json!({ "board": b, "compare": "usb_blocking" }),
    );
    assert!(!cmp["isError"].as_bool().unwrap_or(false), "{cmp:?}");
    let moved = cmp["structuredContent"]["moved_components"]
        .as_array()
        .unwrap();
    assert_eq!(moved.len(), 1);
    assert_eq!(moved[0]["path"], "USB.J_USB");

    let r = mcp.call_tool(
        "pour",
        serde_json::json!({
            "board": b,
            "net": "GND",
            "layers": ["F.Cu", "B.Cu"],
            "stitch-pitch": "5.0"
        }),
    );
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");

    let r = mcp.call_tool("cleanup", serde_json::json!({ "board": b }));
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");

    let r = mcp.call_tool("silk", serde_json::json!({ "board": b, "auto": true }));
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");

    // Render full board to PNG + SVG and verify multimodal image content block
    let r = mcp.call_tool(
        "render",
        serde_json::json!({
            "board": b,
            "output": png_path.to_str().unwrap(),
            "svg-output": svg_path.to_str().unwrap()
        }),
    );
    assert!(!r["isError"].as_bool().unwrap_or(false), "{r:?}");
    assert_eq!(r["content"][1]["type"], "image");
    assert!(png_path.is_file() && svg_path.is_file());

    // Export and verify with real kicad-cli 10 DRC + Gerber/drill/POS export!
    let r = mcp.call_tool(
        "drc",
        serde_json::json!({
            "board": b,
            "kicad-pcb": pcb_path.to_str().unwrap(),
            "export-fab": fab_dir.to_str().unwrap()
        }),
    );
    assert!(
        !r["isError"].as_bool().unwrap_or(false),
        "KiCad DRC failed:\n{}",
        r["content"][0]["text"].as_str().unwrap_or("")
    );
    assert_eq!(r["structuredContent"]["passed"], true);
    assert_eq!(r["structuredContent"]["violation_count"], 0);
    assert_eq!(r["structuredContent"]["unconnected_count"], 0);
    assert!(!r["structuredContent"]["fab_files"]
        .as_array()
        .unwrap()
        .is_empty());
}
