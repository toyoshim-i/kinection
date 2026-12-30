//! Local web frontend for interactive PCB observation, hover inspection, live file-watch
//! tracking of external AI agent / CLI updates, and triggering reproducible `kinection` workflows.

pub mod http;
pub mod jobs;
pub mod state;

use http::{serve_accept_loop, AppContext};
use jobs::{JobManager, SseBroker};
use state::{refresh_board_from_disk, spawn_board_watcher, CachedBoardSnapshot};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::path::PathBuf;
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, RwLock};
use std::thread::{self, JoinHandle};
use std::time::Duration;
use thiserror::Error;

pub type ExplainCallback = Arc<dyn Fn(&str) -> Result<String, String> + Send + Sync>;

#[derive(Debug, Error)]
pub enum UiError {
    #[error("Failed to bind UI HTTP server on {addr}: {source}")]
    Bind {
        addr: String,
        source: std::io::Error,
    },
    #[error("Failed to resolve current kinection executable path: {0}")]
    ResolveExecutable(std::io::Error),
}

pub struct UiServerConfig {
    pub board_path: PathBuf,
    pub host: String,
    pub port: u16,
    pub open_browser: bool,
    pub poll_interval: Duration,
    pub kinection_bin: Option<PathBuf>,
    pub explain_fn: Option<ExplainCallback>,
}

impl UiServerConfig {
    pub fn new(board_path: PathBuf) -> Self {
        Self {
            board_path,
            host: "127.0.0.1".into(),
            port: 3210,
            open_browser: false,
            poll_interval: Duration::from_millis(180),
            kinection_bin: None,
            explain_fn: None,
        }
    }
}

pub struct UiServerHandle {
    local_addr: SocketAddr,
    shutdown: Arc<AtomicBool>,
    accept_thread: Option<JoinHandle<()>>,
    watcher_thread: Option<JoinHandle<()>>,
}

impl UiServerHandle {
    pub fn local_addr(&self) -> SocketAddr {
        self.local_addr
    }

    pub fn url(&self) -> String {
        let host = if self.local_addr.ip().is_unspecified() {
            "127.0.0.1".to_string()
        } else if self.local_addr.is_ipv6() {
            format!("[{}]", self.local_addr.ip())
        } else {
            self.local_addr.ip().to_string()
        };
        format!("http://{host}:{}", self.local_addr.port())
    }

    pub fn shutdown(&mut self) {
        if !self.shutdown.swap(true, Ordering::SeqCst) {
            let _ = TcpStream::connect_timeout(&self.local_addr, Duration::from_millis(100));
        }
        if let Some(h) = self.watcher_thread.take() {
            let _ = h.join();
        }
        if let Some(h) = self.accept_thread.take() {
            let _ = h.join();
        }
    }
}

impl Drop for UiServerHandle {
    fn drop(&mut self) {
        self.shutdown();
    }
}

pub fn start_ui_server(config: UiServerConfig) -> Result<UiServerHandle, UiError> {
    let kinection_bin = match config.kinection_bin {
        Some(p) => p,
        None => std::env::current_exe().map_err(UiError::ResolveExecutable)?,
    };

    let bind_target = format!("{}:{}", config.host, config.port);
    let listener =
        TcpListener::bind((config.host.as_str(), config.port)).map_err(|source| UiError::Bind {
            addr: bind_target,
            source,
        })?;
    let local_addr = listener.local_addr().map_err(|source| UiError::Bind {
        addr: format!("{}:{}", config.host, config.port),
        source,
    })?;

    let cache = Arc::new(RwLock::new(CachedBoardSnapshot::default()));
    let _ = refresh_board_from_disk(&config.board_path, &cache, true);

    let broker = Arc::new(SseBroker::new());
    let jobs = Arc::new(JobManager::new(kinection_bin, config.board_path.clone()));
    let shutdown = Arc::new(AtomicBool::new(false));

    let broker_for_watcher = Arc::clone(&broker);
    let watcher_thread = spawn_board_watcher(
        config.board_path.clone(),
        Arc::clone(&cache),
        config.poll_interval,
        Arc::clone(&shutdown),
        move |rev| {
            broker_for_watcher.broadcast(
                "board_changed",
                &serde_json::json!({
                    "revision": rev,
                    "source": "disk",
                }),
            );
        },
    );

    let ctx = Arc::new(AppContext {
        board_path: config.board_path,
        cache,
        jobs,
        broker,
        explain_fn: config.explain_fn,
        shutdown: Arc::clone(&shutdown),
    });

    let accept_thread = thread::spawn(move || {
        serve_accept_loop(listener, ctx);
    });

    let handle = UiServerHandle {
        local_addr,
        shutdown,
        accept_thread: Some(accept_thread),
        watcher_thread: Some(watcher_thread),
    };

    if config.open_browser {
        open_in_browser(&handle.url());
    }

    Ok(handle)
}

pub fn run_ui_blocking(config: UiServerConfig) -> Result<(), UiError> {
    let board_display = config.board_path.display().to_string();
    let mut handle = start_ui_server(config)?;
    println!("Kinection Web UI running at {}", handle.url());
    println!("Watching board state: {board_display}");
    println!("Press Ctrl+C to stop.");

    if let Some(accept) = handle.accept_thread.take() {
        let _ = accept.join();
    }
    Ok(())
}

pub fn open_in_browser(url: &str) {
    #[cfg(target_os = "macos")]
    let _ = Command::new("open")
        .arg(url)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn();

    #[cfg(target_os = "linux")]
    let _ = Command::new("xdg-open")
        .arg(url)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn();

    #[cfg(target_os = "windows")]
    let _ = Command::new("cmd")
        .args(["/C", "start", "", url])
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn();
}

#[cfg(test)]
mod tests {
    use crate::jobs::{format_cli_command, SingleAction};
    use crate::state::parse_diagnostics_from_cli_output;
    use kinection_model::Severity;
    use std::path::Path;

    #[test]
    fn test_cli_diagnostic_output_parser_extracts_locations_and_regions() {
        let log = "\
Route status: Partial (12 routed, 2 unrouted [2 timeout, 0 infeasible], 40 iter) -> board.kinection.json
error[route-timeout]: Net 'MCU.QSPI_SD0' failed to converge after 40 iterations in [12.50, 18.00 .. 28.40, 31.25] on F.Cu (Help: run 'kinection explain route-timeout')
warning[decouple-distance-exceeded]: Decoupling capacitor C4 is 6.20 mm from U1 pad 14 at (33.10, 22.80) (Help: run 'kinection explain decouple-distance-exceeded')
";
        let diags = parse_diagnostics_from_cli_output(log);
        assert_eq!(diags.len(), 2);

        assert_eq!(diags[0].severity, Severity::Error);
        assert_eq!(diags[0].code, "route-timeout");
        assert_eq!(diags[0].layer.as_deref(), Some("F.Cu"));
        let reg = diags[0].region.expect("parsed region");
        assert!((reg.u0 - 12.50).abs() < 1e-4 && (reg.v1 - 31.25).abs() < 1e-4);

        assert_eq!(diags[1].severity, Severity::Warning);
        assert_eq!(diags[1].code, "decouple-distance-exceeded");
        let loc = diags[1].location.expect("parsed location");
        assert!((loc.u - 33.10).abs() < 1e-4 && (loc.v - 22.80).abs() < 1e-4);
    }

    #[test]
    fn test_action_cli_arg_generation_and_shell_quoting() {
        let act = SingleAction::RouteAuto {
            nets: Some("CHR[*]".into()),
            group: "auto".into(),
            phase: 1,
            iters: 40,
            via_cost: 12.0,
            shove_depth: 6,
            max_seconds: None,
            ripup_unlocked: true,
            lock: false,
        };
        let args = act
            .build_cli_args(Path::new("board.kinection.json"))
            .unwrap();
        let display = format_cli_command(&args);
        assert_eq!(
            display,
            "kinection route-auto --board board.kinection.json --nets \"CHR[*]\" --iters 40 --via-cost 12 --ripup-unlocked"
        );

        let act_shove0 = SingleAction::RouteAuto {
            nets: Some("*".into()),
            group: "auto".into(),
            phase: 1,
            iters: 20,
            via_cost: 10.0,
            shove_depth: 0,
            max_seconds: Some(15.0),
            ripup_unlocked: false,
            lock: true,
        };
        let args0 = act_shove0
            .build_cli_args(Path::new("board.kinection.json"))
            .unwrap();
        assert_eq!(
            format_cli_command(&args0),
            "kinection route-auto --board board.kinection.json --nets \"*\" --iters 20 --via-cost 10 --shove-depth 0 --max-seconds 15 --lock"
        );

        let place_act = SingleAction::PlaceAuto {
            seed: 7,
            iters: 1000,
            channel_margin: 0.8,
            sides: "passives-back".into(),
            max_seconds: Some(8.5),
            only_unplaced: false,
            patterns: Some("*".into()),
        };
        let pargs = place_act
            .build_cli_args(Path::new("board.kinection.json"))
            .unwrap();
        assert_eq!(
            format_cli_command(&pargs),
            "kinection place-auto --board board.kinection.json --seed 7 --iters 1000 --channel-margin 0.8 --sides passives-back --max-seconds 8.5"
        );
    }
}
