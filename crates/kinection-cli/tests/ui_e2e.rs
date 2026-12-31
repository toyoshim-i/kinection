use kinection_model::{
    BoardState, ComponentInstance, ComponentPadBinding, ComponentSide, Contour, DesignRules,
    FootprintDef, LayerStackup, NetDef, NetRole, PadDef, PadKind, PadRef, PadShape, Placement,
    PlacementConstraint,
};
use kinection_ui::{start_ui_server, UiServerConfig};
use std::collections::BTreeMap;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;
use tempfile::TempDir;

fn http_request(addr: SocketAddr, method: &str, target: &str, body: Option<&str>) -> (u16, String) {
    let mut stream = TcpStream::connect(addr).expect("connect to UI server");
    stream
        .set_read_timeout(Some(Duration::from_secs(10)))
        .unwrap();
    let payload = body.unwrap_or("");
    let req = if body.is_some() {
        format!(
            "{method} {target} HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{payload}",
            payload.len()
        )
    } else {
        format!("{method} {target} HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n")
    };
    stream.write_all(req.as_bytes()).unwrap();
    stream.flush().unwrap();

    let mut raw = Vec::new();
    stream.read_to_end(&mut raw).unwrap();
    let text = String::from_utf8_lossy(&raw);
    let (hdr, resp_body) = text
        .split_once("\r\n\r\n")
        .expect("valid HTTP response headers");
    let status_line = hdr.lines().next().unwrap_or("");
    let code = status_line
        .split_whitespace()
        .nth(1)
        .and_then(|s| s.parse::<u16>().ok())
        .unwrap_or(0);
    (code, resp_body.to_string())
}

fn populate_two_resistor_board(board_path: &std::path::Path) {
    let mut board = BoardState::new(
        "ui_watch_demo",
        LayerStackup::two_layer(1.6),
        DesignRules::jlcpcb_2layer(),
    );
    board.outline.outer = Contour::rect(0.0, 0.0, 40.0, 30.0);
    board.footprints.insert(
        "Test:R0603".into(),
        FootprintDef {
            footprint_id: "Test:R0603".into(),
            pads: vec![
                PadDef {
                    number: "1".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: -0.8,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.9,
                    size_h: 0.95,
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
                    size_h: 0.95,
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

    for (idx, u) in [(1, 10.0), (2, 26.0)] {
        board.components.push(ComponentInstance {
            uuid: format!("uuid-r{idx}"),
            path: format!("R{idx}"),
            module_name: "Resistor".into(),
            refdes: format!("R{idx}"),
            value: "10k".into(),
            footprint_id: "Test:R0603".into(),
            mpn: None,
            dnp: false,
            properties: BTreeMap::new(),
            pads: vec![
                ComponentPadBinding {
                    pad_number: "1".into(),
                    port_name: "A".into(),
                    etype: "passive".into(),
                    net: Some("SIG_A".into()),
                    zone_connect: None,
                },
                ComponentPadBinding {
                    pad_number: "2".into(),
                    port_name: "B".into(),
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
        name: "SIG_A".into(),
        width_mm: Some(0.25),
        clearance_mm: None,
        current: None,
        netclass: None,
        diffpair: None,
        role: NetRole::Signal,
        pads: vec![
            PadRef {
                component_path: "R1".into(),
                component_ref: "R1".into(),
                pad_number: "1".into(),
                port_name: "A".into(),
                etype: "passive".into(),
            },
            PadRef {
                component_path: "R2".into(),
                component_ref: "R2".into(),
                pad_number: "1".into(),
                port_name: "A".into(),
                etype: "passive".into(),
            },
        ],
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
        pads: vec![
            PadRef {
                component_path: "R1".into(),
                component_ref: "R1".into(),
                pad_number: "2".into(),
                port_name: "B".into(),
                etype: "passive".into(),
            },
            PadRef {
                component_path: "R2".into(),
                component_ref: "R2".into(),
                pad_number: "2".into(),
                port_name: "B".into(),
                etype: "passive".into(),
            },
        ],
        zone_connect: None,
    });

    board.save_to_path(board_path).expect("save demo board");
}

#[test]
fn test_ui_server_live_sse_watch_and_cli_workflow_execution() {
    let tmp = TempDir::new().unwrap();
    let board_path = tmp.path().join("board.kinection.json");
    let kinection_bin = PathBuf::from(env!("CARGO_BIN_EXE_kinection"));

    let mut cfg = UiServerConfig::new(board_path.clone());
    cfg.port = 0;
    cfg.poll_interval = Duration::from_millis(60);
    cfg.kinection_bin = Some(kinection_bin);
    cfg.explain_fn = Some(Arc::new(|code: &str| {
        Ok(format!("Remediation guide for {code}"))
    }));

    let mut server = start_ui_server(cfg).expect("start UI server");
    let addr = server.local_addr();

    // 1. Static frontend assets serve cleanly
    let (code_html, html) = http_request(addr, "GET", "/", None);
    assert_eq!(code_html, 200);
    assert!(html.contains("id=\"pcb-canvas\""));
    assert!(html.contains("CLI Command Log"));

    let (code_js, js) = http_request(addr, "GET", "/app.js", None);
    assert_eq!(code_js, 200);
    assert!(js.contains("EventSource(\"/api/events\")"));

    // 2. Initial state before board file exists
    let (code_st0, body_st0) = http_request(addr, "GET", "/api/state", None);
    assert_eq!(code_st0, 200);
    let st0: serde_json::Value = serde_json::from_str(&body_st0).unwrap();
    assert_eq!(st0["exists"], false);

    // 3. Connect SSE client and verify initial `hello` event
    let mut sse_stream = TcpStream::connect(addr).expect("connect SSE");
    sse_stream
        .set_read_timeout(Some(Duration::from_secs(5)))
        .unwrap();
    sse_stream
        .write_all(b"GET /api/events HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n")
        .unwrap();
    let mut sse_reader = BufReader::new(sse_stream);
    let mut line = String::new();
    let mut saw_hello = false;
    for _ in 0..20 {
        line.clear();
        let n = sse_reader.read_line(&mut line).unwrap();
        if n == 0 {
            break;
        }
        if line.trim() == "event: hello" {
            saw_hello = true;
            break;
        }
    }
    assert!(saw_hello, "Expected initial SSE hello event");

    // 4. Simulate an external AI agent writing board.kinection.json on disk -> SSE pushes board_changed!
    populate_two_resistor_board(&board_path);

    let mut saw_board_changed = false;
    for _ in 0..40 {
        line.clear();
        let n = sse_reader.read_line(&mut line).unwrap();
        if n == 0 {
            break;
        }
        if line.trim() == "event: board_changed" {
            saw_board_changed = true;
            break;
        }
    }
    assert!(
        saw_board_changed,
        "Expected live file watcher to broadcast board_changed SSE event"
    );

    // 5. Trigger auto-routing + copper pour pipeline via POST /api/run and verify CLI execution & command log
    let pipeline_req = serde_json::json!({
        "pipeline": [
            {
                "action": "route_auto",
                "nets": "SIG_A",
                "iters": 20,
                "ripup_unlocked": true
            },
            {
                "action": "pour",
                "net": "GND",
                "layers": "F.Cu,B.Cu",
                "inset": 0.35
            }
        ]
    });
    let (run_code, run_body) =
        http_request(addr, "POST", "/api/run", Some(&pipeline_req.to_string()));
    assert_eq!(run_code, 200, "POST /api/run body: {run_body}");

    // Wait for job_finished events or poll /api/state until active_job is null and job_history has 2 entries
    let mut final_state = serde_json::Value::Null;
    for _ in 0..60 {
        std::thread::sleep(Duration::from_millis(80));
        let (_, st_body) = http_request(addr, "GET", "/api/state", None);
        let st: serde_json::Value = serde_json::from_str(&st_body).unwrap();
        if st["active_job"].is_null()
            && st["job_history"]
                .as_array()
                .is_some_and(|arr| arr.len() >= 2)
        {
            final_state = st;
            break;
        }
    }
    assert!(
        !final_state.is_null(),
        "Pipeline jobs should finish within timeout"
    );

    let hist = final_state["job_history"].as_array().unwrap();
    assert_eq!(hist.len(), 2);
    assert_eq!(hist[0]["status"], "succeeded");
    assert_eq!(hist[1]["status"], "succeeded");
    assert!(
        hist[1]["command_display"]
            .as_str()
            .unwrap()
            .contains("kinection route-auto"),
        "Expected exact reproducible CLI command in job history, got: {:?}",
        hist[1]["command_display"]
    );
    assert_eq!(final_state["board"]["metrics"]["fully_routed_nets"], 1);
    assert_eq!(final_state["board"]["metrics"]["zone_count"], 2);
    assert!(
        final_state["board"]["estimate"]["ratsnest_crossings"].is_number(),
        "Expected ratsnest_crossings in UI estimate summary"
    );
    assert!(
        final_state["board"]["estimate"]["pin_swap_hints"].is_array(),
        "Expected pin_swap_hints in UI estimate summary"
    );

    // 6. Verify /api/render.svg and /api/explain endpoints
    let (svg_code, svg_body) = http_request(addr, "GET", "/api/render.svg", None);
    assert_eq!(svg_code, 200);
    assert!(svg_body.contains("<svg"));

    let (exp_code, exp_body) = http_request(addr, "GET", "/api/explain?code=route-timeout", None);
    assert_eq!(exp_code, 200);
    assert!(exp_body.contains("Remediation guide for route-timeout"));

    drop(sse_reader);
    server.shutdown();
}
