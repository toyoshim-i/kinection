use crate::jobs::{JobManager, RunActionRequest, SseBroker};
use crate::state::{refresh_board_from_disk, CachedBoardSnapshot, UiStateResponse};
use crate::ExplainCallback;
use kinection_finish::{render_board, RenderOptions};
use std::collections::HashMap;
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::RecvTimeoutError;
use std::sync::{Arc, RwLock};
use std::thread;
use std::time::Duration;

const INDEX_HTML: &str = include_str!("../assets/index.html");
const APP_CSS: &str = include_str!("../assets/app.css");
const APP_JS: &str = include_str!("../assets/app.js");
const FAVICON_SVG: &str = r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 32 32"><rect width="32" height="32" rx="6" fill="#0f172a"/><path d="M7 22 L13 16 L19 16 L25 10" stroke="#38bdf8" stroke-width="2.6" stroke-linecap="round" fill="none"/><circle cx="7" cy="22" r="3" fill="#f43f5e"/><circle cx="25" cy="10" r="3" fill="#10b981"/><circle cx="16" cy="16" r="2.2" fill="#facc15"/></svg>"##;

const MAX_HEADER_BYTES: usize = 64 * 1024;
const MAX_BODY_BYTES: usize = 2 * 1024 * 1024;

pub struct AppContext {
    pub board_path: PathBuf,
    pub cache: Arc<RwLock<CachedBoardSnapshot>>,
    pub jobs: Arc<JobManager>,
    pub broker: Arc<SseBroker>,
    pub explain_fn: Option<ExplainCallback>,
    pub shutdown: Arc<AtomicBool>,
}

struct ParsedRequest {
    method: String,
    path: String,
    query: HashMap<String, String>,
    body: Vec<u8>,
}

pub fn serve_accept_loop(listener: TcpListener, ctx: Arc<AppContext>) {
    for incoming in listener.incoming() {
        if ctx.shutdown.load(Ordering::Relaxed) {
            break;
        }
        let Ok(stream) = incoming else {
            continue;
        };
        if ctx.shutdown.load(Ordering::Relaxed) {
            break;
        }
        let ctx_clone = Arc::clone(&ctx);
        thread::spawn(move || {
            let _ = handle_connection(stream, &ctx_clone);
        });
    }
}

fn handle_connection(mut stream: TcpStream, ctx: &AppContext) -> std::io::Result<()> {
    let _ = stream.set_nodelay(true);
    let _ = stream.set_read_timeout(Some(Duration::from_secs(10)));
    let _ = stream.set_write_timeout(Some(Duration::from_secs(10)));

    let Some(req) = read_http_request(&mut stream)? else {
        return Ok(());
    };

    match (req.method.as_str(), req.path.as_str()) {
        ("GET", "/") | ("GET", "/index.html") => write_response(
            &mut stream,
            200,
            "OK",
            "text/html; charset=utf-8",
            INDEX_HTML.as_bytes(),
        ),
        ("GET", "/app.css") => write_response(
            &mut stream,
            200,
            "OK",
            "text/css; charset=utf-8",
            APP_CSS.as_bytes(),
        ),
        ("GET", "/app.js") => write_response(
            &mut stream,
            200,
            "OK",
            "application/javascript; charset=utf-8",
            APP_JS.as_bytes(),
        ),
        ("GET", "/favicon.svg") | ("GET", "/favicon.ico") => write_response(
            &mut stream,
            200,
            "OK",
            "image/svg+xml",
            FAVICON_SVG.as_bytes(),
        ),
        ("GET", "/api/state") => handle_get_state(&mut stream, ctx),
        ("GET", "/api/events") => handle_sse_stream(stream, ctx),
        ("POST", "/api/run") => handle_post_run(&mut stream, ctx, &req.body),
        ("POST", "/api/stop") => handle_post_stop(&mut stream, ctx),
        ("GET", "/api/render.svg") => handle_get_render_svg(&mut stream, ctx),
        ("GET", "/api/explain") => handle_get_explain(&mut stream, ctx, &req.query),
        _ => write_json(
            &mut stream,
            404,
            "Not Found",
            &serde_json::json!({ "ok": false, "error": format!("Route not found: {} {}", req.method, req.path) }),
        ),
    }
}

fn handle_get_state(stream: &mut TcpStream, ctx: &AppContext) -> std::io::Result<()> {
    if let Some(rev) = refresh_board_from_disk(&ctx.board_path, &ctx.cache, false) {
        ctx.broker.broadcast(
            "board_changed",
            &serde_json::json!({
                "revision": rev,
                "source": "disk",
            }),
        );
    }

    let (active_job, job_history) = ctx.jobs.active_and_history();
    let payload = if let Ok(guard) = ctx.cache.read() {
        UiStateResponse {
            board_path: ctx.board_path.display().to_string(),
            exists: guard.exists,
            load_error: guard.load_error.clone(),
            revision: guard.revision,
            updated_at_ms: guard.updated_at_ms,
            board: guard.ui_board.clone(),
            active_job,
            job_history,
        }
    } else {
        return write_json(
            stream,
            500,
            "Internal Server Error",
            &serde_json::json!({ "ok": false, "error": "Board cache lock poisoned" }),
        );
    };

    let bytes = serde_json::to_vec(&payload).unwrap_or_else(|_| b"{}".to_vec());
    write_response(stream, 200, "OK", "application/json; charset=utf-8", &bytes)
}

fn handle_post_run(stream: &mut TcpStream, ctx: &AppContext, body: &[u8]) -> std::io::Result<()> {
    let parsed: RunActionRequest = match serde_json::from_slice(body) {
        Ok(r) => r,
        Err(e) => {
            return write_json(
                stream,
                400,
                "Bad Request",
                &serde_json::json!({
                    "ok": false,
                    "error": format!("Invalid action request payload: {e}"),
                }),
            );
        }
    };

    match ctx
        .jobs
        .enqueue(parsed, Arc::clone(&ctx.cache), Arc::clone(&ctx.broker))
    {
        Ok(ids) => write_json(
            stream,
            200,
            "OK",
            &serde_json::json!({
                "ok": true,
                "job_ids": ids,
            }),
        ),
        Err(msg) => {
            let status = if msg.contains("currently running") {
                (409, "Conflict")
            } else {
                (400, "Bad Request")
            };
            write_json(
                stream,
                status.0,
                status.1,
                &serde_json::json!({
                    "ok": false,
                    "error": msg,
                }),
            )
        }
    }
}

fn handle_post_stop(stream: &mut TcpStream, ctx: &AppContext) -> std::io::Result<()> {
    let stopped = ctx.jobs.stop_active();
    write_json(
        stream,
        200,
        "OK",
        &serde_json::json!({
            "ok": true,
            "stopped": stopped,
        }),
    )
}

fn handle_get_render_svg(stream: &mut TcpStream, ctx: &AppContext) -> std::io::Result<()> {
    let raw_board = ctx.cache.read().ok().and_then(|g| g.raw_board.clone());
    let Some(board) = raw_board else {
        return write_json(
            stream,
            404,
            "Not Found",
            &serde_json::json!({ "ok": false, "error": "No board loaded to render" }),
        );
    };
    let opts = RenderOptions {
        width_px: 1600,
        height_px: 1100,
        ..Default::default()
    };
    match render_board(&board, &opts) {
        Ok(rendered) => write_response_with_extra_headers(
            stream,
            200,
            "OK",
            "image/svg+xml; charset=utf-8",
            &[(
                "Content-Disposition",
                &format!("inline; filename=\"{}.svg\"", board.project_name),
            )],
            rendered.svg.as_bytes(),
        ),
        Err(e) => write_json(
            stream,
            500,
            "Internal Server Error",
            &serde_json::json!({ "ok": false, "error": e.to_string() }),
        ),
    }
}

fn handle_get_explain(
    stream: &mut TcpStream,
    ctx: &AppContext,
    query: &HashMap<String, String>,
) -> std::io::Result<()> {
    let Some(code) = query
        .get("code")
        .map(|s| s.trim())
        .filter(|s| !s.is_empty())
    else {
        return write_json(
            stream,
            400,
            "Bad Request",
            &serde_json::json!({ "ok": false, "error": "Missing ?code=<DIAGNOSTIC_CODE>" }),
        );
    };

    if let Some(cb) = &ctx.explain_fn {
        match cb(code) {
            Ok(doc_text) => write_json(
                stream,
                200,
                "OK",
                &serde_json::json!({
                    "ok": true,
                    "code": code,
                    "explanation": doc_text,
                }),
            ),
            Err(err) => write_json(
                stream,
                404,
                "Not Found",
                &serde_json::json!({
                    "ok": false,
                    "code": code,
                    "error": err,
                }),
            ),
        }
    } else {
        write_json(
            stream,
            200,
            "OK",
            &serde_json::json!({
                "ok": true,
                "code": code,
                "explanation": format!("Run `kinection explain {code}` in your terminal for remediation details."),
            }),
        )
    }
}

fn handle_sse_stream(mut stream: TcpStream, ctx: &AppContext) -> std::io::Result<()> {
    let _ = stream.set_read_timeout(None);
    let _ = stream.set_write_timeout(Some(Duration::from_secs(5)));

    let headers = concat!(
        "HTTP/1.1 200 OK\r\n",
        "Content-Type: text/event-stream; charset=utf-8\r\n",
        "Cache-Control: no-cache\r\n",
        "Connection: keep-alive\r\n",
        "X-Accel-Buffering: no\r\n",
        "\r\n"
    );
    stream.write_all(headers.as_bytes())?;

    let rx = ctx.broker.subscribe();
    let rev = ctx.cache.read().map(|g| g.revision).unwrap_or(0);
    let hello = serde_json::json!({
        "revision": rev,
        "board_path": ctx.board_path.display().to_string(),
    });
    write_sse_frame(&mut stream, "hello", &hello.to_string())?;

    while !ctx.shutdown.load(Ordering::Relaxed) {
        match rx.recv_timeout(Duration::from_millis(600)) {
            Ok(msg) => {
                if write_sse_frame(&mut stream, &msg.event, &msg.data_json).is_err() {
                    break;
                }
            }
            Err(RecvTimeoutError::Timeout) => {
                if stream.write_all(b": keepalive\n\n").is_err() || stream.flush().is_err() {
                    break;
                }
            }
            Err(RecvTimeoutError::Disconnected) => break,
        }
    }
    Ok(())
}

fn write_sse_frame(stream: &mut TcpStream, event: &str, data: &str) -> std::io::Result<()> {
    stream.write_all(b"event: ")?;
    stream.write_all(event.as_bytes())?;
    stream.write_all(b"\n")?;
    for line in data.lines() {
        stream.write_all(b"data: ")?;
        stream.write_all(line.as_bytes())?;
        stream.write_all(b"\n")?;
    }
    stream.write_all(b"\n")?;
    stream.flush()
}

fn read_http_request(stream: &mut TcpStream) -> std::io::Result<Option<ParsedRequest>> {
    let mut buf = Vec::with_capacity(2048);
    let mut chunk = [0u8; 2048];
    let header_end;
    loop {
        let n = match stream.read(&mut chunk) {
            Ok(0) => return Ok(None),
            Ok(n) => n,
            Err(e)
                if e.kind() == std::io::ErrorKind::WouldBlock
                    || e.kind() == std::io::ErrorKind::TimedOut =>
            {
                return Ok(None);
            }
            Err(e) => return Err(e),
        };
        buf.extend_from_slice(&chunk[..n]);
        if let Some(pos) = find_double_crlf(&buf) {
            header_end = pos;
            break;
        }
        if buf.len() > MAX_HEADER_BYTES {
            return Ok(None);
        }
    }

    let header_str = String::from_utf8_lossy(&buf[..header_end]);
    let mut lines = header_str.split("\r\n");
    let req_line = lines.next().unwrap_or("");
    let mut parts = req_line.split_whitespace();
    let method = parts.next().unwrap_or("").to_uppercase();
    let raw_target = parts.next().unwrap_or("/");
    if method.is_empty() {
        return Ok(None);
    }

    let mut content_length: usize = 0;
    for line in lines {
        if let Some((k, v)) = line.split_once(':') {
            if k.trim().eq_ignore_ascii_case("content-length") {
                content_length = v.trim().parse::<usize>().unwrap_or(0).min(MAX_BODY_BYTES);
            }
        }
    }

    let body_start = header_end + 4;
    let mut body = Vec::with_capacity(content_length);
    if buf.len() > body_start {
        let avail = (buf.len() - body_start).min(content_length);
        body.extend_from_slice(&buf[body_start..body_start + avail]);
    }
    while body.len() < content_length {
        let need = (content_length - body.len()).min(chunk.len());
        let n = stream.read(&mut chunk[..need])?;
        if n == 0 {
            break;
        }
        body.extend_from_slice(&chunk[..n]);
    }

    let (path_raw, query_raw) = match raw_target.split_once('?') {
        Some((p, q)) => (p, Some(q)),
        None => (raw_target, None),
    };
    let mut query = HashMap::new();
    if let Some(q) = query_raw {
        for pair in q.split('&') {
            if pair.is_empty() {
                continue;
            }
            let (k, v) = pair.split_once('=').unwrap_or((pair, ""));
            query.insert(percent_decode(k), percent_decode(v));
        }
    }

    Ok(Some(ParsedRequest {
        method,
        path: percent_decode(path_raw),
        query,
        body,
    }))
}

fn find_double_crlf(buf: &[u8]) -> Option<usize> {
    buf.windows(4).position(|w| w == b"\r\n\r\n")
}

fn percent_decode(s: &str) -> String {
    let bytes = s.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        match bytes[i] {
            b'+' => {
                out.push(b' ');
                i += 1;
            }
            b'%' if i + 2 < bytes.len() => {
                let hi = (bytes[i + 1] as char).to_digit(16);
                let lo = (bytes[i + 2] as char).to_digit(16);
                if let (Some(h), Some(l)) = (hi, lo) {
                    out.push(((h << 4) | l) as u8);
                    i += 3;
                } else {
                    out.push(bytes[i]);
                    i += 1;
                }
            }
            b => {
                out.push(b);
                i += 1;
            }
        }
    }
    String::from_utf8_lossy(&out).into_owned()
}

fn write_json(
    stream: &mut TcpStream,
    code: u16,
    reason: &str,
    val: &serde_json::Value,
) -> std::io::Result<()> {
    let bytes = serde_json::to_vec(val).unwrap_or_else(|_| b"{}".to_vec());
    write_response(
        stream,
        code,
        reason,
        "application/json; charset=utf-8",
        &bytes,
    )
}

fn write_response(
    stream: &mut TcpStream,
    code: u16,
    reason: &str,
    content_type: &str,
    body: &[u8],
) -> std::io::Result<()> {
    write_response_with_extra_headers(stream, code, reason, content_type, &[], body)
}

fn write_response_with_extra_headers(
    stream: &mut TcpStream,
    code: u16,
    reason: &str,
    content_type: &str,
    extra: &[(&str, &str)],
    body: &[u8],
) -> std::io::Result<()> {
    let mut hdr = format!(
        "HTTP/1.1 {code} {reason}\r\nContent-Type: {content_type}\r\nContent-Length: {}\r\nCache-Control: no-cache\r\nConnection: close\r\n",
        body.len()
    );
    for (k, v) in extra {
        hdr.push_str(k);
        hdr.push_str(": ");
        hdr.push_str(v);
        hdr.push_str("\r\n");
    }
    hdr.push_str("\r\n");
    stream.write_all(hdr.as_bytes())?;
    stream.write_all(body)?;
    stream.flush()
}
