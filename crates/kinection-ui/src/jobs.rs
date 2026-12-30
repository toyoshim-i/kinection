use crate::state::{
    now_epoch_ms, parse_diagnostics_from_cli_output, refresh_board_from_disk,
    update_recent_job_diagnostics, CachedBoardSnapshot,
};
use kinection_model::Diagnostic;
use serde::{Deserialize, Serialize};
use std::io::{BufRead, BufReader};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{self, SyncSender, TrySendError};
use std::sync::{Arc, Mutex, RwLock};
use std::thread;
use std::time::Instant;

const MAX_JOB_HISTORY: usize = 50;

#[derive(Debug, Clone)]
pub struct SseMessage {
    pub event: String,
    pub data_json: String,
}

#[derive(Default)]
pub struct SseBroker {
    subscribers: Mutex<Vec<SyncSender<SseMessage>>>,
}

impl SseBroker {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn subscribe(&self) -> mpsc::Receiver<SseMessage> {
        let (tx, rx) = mpsc::sync_channel(96);
        if let Ok(mut subs) = self.subscribers.lock() {
            subs.push(tx);
        }
        rx
    }

    pub fn broadcast(&self, event: impl Into<String>, payload: &serde_json::Value) {
        let msg = SseMessage {
            event: event.into(),
            data_json: serde_json::to_string(payload).unwrap_or_else(|_| "{}".into()),
        };
        if let Ok(mut subs) = self.subscribers.lock() {
            subs.retain(|tx| match tx.try_send(msg.clone()) {
                Ok(()) => true,
                Err(TrySendError::Full(_)) => true,
                Err(TrySendError::Disconnected(_)) => false,
            });
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JobStatus {
    Running,
    Succeeded,
    Failed,
    Cancelled,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JobRecord {
    pub id: u64,
    pub label: String,
    pub command_display: String,
    pub status: JobStatus,
    pub started_at_ms: u64,
    pub duration_ms: Option<u64>,
    pub exit_code: Option<i32>,
    pub output: String,
    pub diagnostics: Vec<Diagnostic>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "action", rename_all = "snake_case")]
pub enum SingleAction {
    Init {
        #[serde(default = "default_project_name")]
        name: String,
        #[serde(default = "default_layers")]
        layers: usize,
        #[serde(default)]
        preset: Option<String>,
        #[serde(default)]
        overwrite: bool,
    },
    Outline {
        rect: String,
        #[serde(default)]
        radius: Option<f64>,
    },
    Sync {
        #[serde(default)]
        ir: Option<String>,
        #[serde(default)]
        netlist: Option<String>,
        #[serde(default)]
        kinema_toml: Option<String>,
        #[serde(default)]
        search_paths: Vec<String>,
    },
    PlaceAuto {
        #[serde(default = "default_seed")]
        seed: u64,
        #[serde(default = "default_place_iters")]
        iters: usize,
        #[serde(default = "default_channel_margin")]
        channel_margin: f64,
        #[serde(default = "default_sides")]
        sides: String,
        #[serde(default)]
        max_seconds: Option<f64>,
        #[serde(default)]
        only_unplaced: bool,
        #[serde(default)]
        patterns: Option<String>,
    },
    Estimate,
    Fanout {
        #[serde(default)]
        nets: Option<String>,
        #[serde(default = "default_stub_width")]
        stub_width: f64,
        #[serde(default = "default_via_pitch")]
        via_pitch: f64,
        #[serde(default)]
        no_under_body: bool,
    },
    RouteAuto {
        #[serde(default)]
        nets: Option<String>,
        #[serde(default = "default_group")]
        group: String,
        #[serde(default = "default_phase")]
        phase: u32,
        #[serde(default = "default_route_iters")]
        iters: usize,
        #[serde(default = "default_via_cost")]
        via_cost: f64,
        #[serde(default = "default_shove_depth")]
        shove_depth: usize,
        #[serde(default)]
        max_seconds: Option<f64>,
        #[serde(default)]
        ripup_unlocked: bool,
        #[serde(default)]
        lock: bool,
    },
    RouteTune {
        #[serde(default)]
        nets: Option<String>,
        #[serde(default)]
        skew_group: Option<String>,
        #[serde(default)]
        target_length: Option<f64>,
        #[serde(default = "default_max_amp")]
        max_amplitude: f64,
        #[serde(default = "default_tune_pitch")]
        pitch: f64,
    },
    RouteClear {
        #[serde(default)]
        nets: Option<String>,
        #[serde(default)]
        provenance: Option<String>,
        #[serde(default)]
        region: Option<String>,
        #[serde(default)]
        include_locked: bool,
    },
    Pour {
        #[serde(default = "default_pour_net")]
        net: String,
        #[serde(default)]
        layers: Option<String>,
        #[serde(default = "default_pour_inset")]
        inset: f64,
        #[serde(default)]
        stitch_pitch: Option<f64>,
        #[serde(default)]
        no_stitch: bool,
    },
    Cleanup,
    Silk {
        #[serde(default = "default_true")]
        auto: bool,
        #[serde(default)]
        overwrite: bool,
    },
    Inspect,
    Drc {
        #[serde(default)]
        kicad_pcb: Option<String>,
        #[serde(default)]
        no_refill: bool,
        #[serde(default)]
        export_fab: Option<String>,
    },
    ExportKicad {
        #[serde(default = "default_kicad_out")]
        output: String,
        #[serde(default = "default_true")]
        write_rules: bool,
    },
    SnapshotSave {
        name: String,
    },
    SnapshotRestore {
        name: String,
    },
}

fn default_project_name() -> String {
    "kinection_board".into()
}
fn default_layers() -> usize {
    2
}
fn default_seed() -> u64 {
    42
}
fn default_place_iters() -> usize {
    2500
}
fn default_channel_margin() -> f64 {
    0.8
}
fn default_sides() -> String {
    "front".into()
}
fn default_stub_width() -> f64 {
    0.30
}
fn default_via_pitch() -> f64 {
    0.85
}
fn default_group() -> String {
    "auto".into()
}
fn default_phase() -> u32 {
    1
}
fn default_route_iters() -> usize {
    40
}
fn default_via_cost() -> f64 {
    12.0
}
fn default_shove_depth() -> usize {
    6
}
fn default_max_amp() -> f64 {
    3.0
}
fn default_tune_pitch() -> f64 {
    0.8
}
fn default_pour_net() -> String {
    "GND".into()
}
fn default_pour_inset() -> f64 {
    0.35
}
fn default_kicad_out() -> String {
    "board.kicad_pcb".into()
}
fn default_true() -> bool {
    true
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(untagged)]
pub enum RunActionRequest {
    Pipeline { pipeline: Vec<SingleAction> },
    Single(SingleAction),
}

impl SingleAction {
    pub fn label(&self) -> &'static str {
        match self {
            Self::Init { .. } => "Init Board",
            Self::Outline { .. } => "Set Outline",
            Self::Sync { .. } => "Sync Netlist/IR",
            Self::PlaceAuto { .. } => "Auto-Place",
            Self::Estimate => "Estimate Capacity",
            Self::Fanout { .. } => "Generate Fanout",
            Self::RouteAuto { .. } => "Auto-Route",
            Self::RouteTune { .. } => "Tune Length/Skew",
            Self::RouteClear { .. } => "Clear Routes",
            Self::Pour { .. } => "Copper Pour",
            Self::Cleanup => "Cleanup Copper",
            Self::Silk { .. } => "Auto Silkscreen",
            Self::Inspect => "Inspect Board",
            Self::Drc { .. } => "KiCad DRC",
            Self::ExportKicad { .. } => "Export KiCad PCB",
            Self::SnapshotSave { .. } => "Save Snapshot",
            Self::SnapshotRestore { .. } => "Restore Snapshot",
        }
    }

    pub fn build_cli_args(&self, board_path: &Path) -> Result<Vec<String>, String> {
        let b = board_path.display().to_string();
        let mut args = Vec::new();
        match self {
            Self::Init {
                name,
                layers,
                preset,
                overwrite,
            } => {
                args.extend(["init".into(), "--board".into(), b]);
                if !name.trim().is_empty() {
                    args.extend(["--name".into(), name.trim().to_string()]);
                }
                args.extend(["--layers".into(), layers.to_string()]);
                if let Some(p) = non_empty(preset.as_deref()) {
                    args.extend(["--preset".into(), p.to_string()]);
                }
                if *overwrite {
                    args.push("--overwrite".into());
                }
            }
            Self::Outline { rect, radius } => {
                let r = non_empty(Some(rect.as_str()))
                    .ok_or_else(|| "Outline requires --rect 'w,h' or 'u0,v0,u1,v1'".to_string())?;
                args.extend([
                    "outline".into(),
                    "--board".into(),
                    b,
                    "--rect".into(),
                    r.into(),
                ]);
                if let Some(rad) = radius {
                    if *rad > 0.0 {
                        args.extend(["--radius".into(), format!("{rad}")]);
                    }
                }
            }
            Self::Sync {
                ir,
                netlist,
                kinema_toml,
                search_paths,
            } => {
                if non_empty(ir.as_deref()).is_none() && non_empty(netlist.as_deref()).is_none() {
                    return Err(
                        "Sync requires an IR JSON path (--ir) or .net path (--netlist)".into(),
                    );
                }
                args.extend(["sync".into(), "--board".into(), b]);
                if let Some(ir_p) = non_empty(ir.as_deref()) {
                    args.extend(["--ir".into(), ir_p.into()]);
                }
                if let Some(nl_p) = non_empty(netlist.as_deref()) {
                    args.extend(["--netlist".into(), nl_p.into()]);
                }
                if let Some(kt_p) = non_empty(kinema_toml.as_deref()) {
                    args.extend(["--kinema-toml".into(), kt_p.into()]);
                }
                for sp in search_paths {
                    if let Some(clean) = non_empty(Some(sp.as_str())) {
                        args.extend(["-I".into(), clean.into()]);
                    }
                }
            }
            Self::PlaceAuto {
                seed,
                iters,
                channel_margin,
                sides,
                max_seconds,
                only_unplaced,
                patterns,
            } => {
                args.extend([
                    "place-auto".into(),
                    "--board".into(),
                    b,
                    "--seed".into(),
                    seed.to_string(),
                    "--iters".into(),
                    iters.to_string(),
                    "--channel-margin".into(),
                    format!("{channel_margin}"),
                ]);
                if let Some(s) = non_empty(Some(sides.as_str())) {
                    if s != "front" {
                        args.extend(["--sides".into(), s.into()]);
                    }
                }
                if let Some(sec) = max_seconds {
                    if *sec > 0.0 {
                        args.extend(["--max-seconds".into(), format!("{sec}")]);
                    }
                }
                if *only_unplaced {
                    args.push("--only-unplaced".into());
                }
                if let Some(pats) = non_empty(patterns.as_deref()) {
                    if pats != "*" {
                        args.extend(["--patterns".into(), pats.into()]);
                    }
                }
            }
            Self::Estimate => {
                args.extend(["estimate".into(), "--board".into(), b]);
            }
            Self::Fanout {
                nets,
                stub_width,
                via_pitch,
                no_under_body,
            } => {
                args.extend([
                    "fanout".into(),
                    "--board".into(),
                    b,
                    "--stub-width".into(),
                    format!("{stub_width}"),
                    "--via-pitch".into(),
                    format!("{via_pitch}"),
                ]);
                if let Some(n) = non_empty(nets.as_deref()) {
                    args.extend(["--nets".into(), n.into()]);
                }
                if *no_under_body {
                    args.push("--no-under-body".into());
                }
            }
            Self::RouteAuto {
                nets,
                group,
                phase,
                iters,
                via_cost,
                shove_depth,
                max_seconds,
                ripup_unlocked,
                lock,
            } => {
                args.extend(["route-auto".into(), "--board".into(), b]);
                if let Some(n) = non_empty(nets.as_deref()) {
                    args.extend(["--nets".into(), n.into()]);
                }
                if !group.trim().is_empty() && group.trim() != "auto" {
                    args.extend(["--group".into(), group.trim().into()]);
                }
                if *phase != 1 {
                    args.extend(["--phase".into(), phase.to_string()]);
                }
                args.extend([
                    "--iters".into(),
                    iters.to_string(),
                    "--via-cost".into(),
                    format!("{via_cost}"),
                ]);
                if *shove_depth != 6 {
                    args.extend(["--shove-depth".into(), shove_depth.to_string()]);
                }
                if let Some(sec) = max_seconds {
                    if *sec > 0.0 {
                        args.extend(["--max-seconds".into(), format!("{sec}")]);
                    }
                }
                if *ripup_unlocked {
                    args.push("--ripup-unlocked".into());
                }
                if *lock {
                    args.push("--lock".into());
                }
            }
            Self::RouteTune {
                nets,
                skew_group,
                target_length,
                max_amplitude,
                pitch,
            } => {
                if non_empty(nets.as_deref()).is_none()
                    && non_empty(skew_group.as_deref()).is_none()
                {
                    return Err("RouteTune requires target net pattern(s) or a skew group".into());
                }
                args.extend(["route-tune".into(), "--board".into(), b]);
                if let Some(n) = non_empty(nets.as_deref()) {
                    args.extend(["--nets".into(), n.into()]);
                }
                if let Some(sg) = non_empty(skew_group.as_deref()) {
                    args.extend(["--skew-group".into(), sg.into()]);
                }
                if let Some(tl) = target_length {
                    args.extend(["--target-length".into(), format!("{tl}")]);
                }
                args.extend([
                    "--max-amplitude".into(),
                    format!("{max_amplitude}"),
                    "--pitch".into(),
                    format!("{pitch}"),
                ]);
            }
            Self::RouteClear {
                nets,
                provenance,
                region,
                include_locked,
            } => {
                args.extend(["route-clear".into(), "--board".into(), b]);
                if let Some(n) = non_empty(nets.as_deref()) {
                    args.extend(["--nets".into(), n.into()]);
                }
                if let Some(p) = non_empty(provenance.as_deref()) {
                    args.extend(["--provenance".into(), p.into()]);
                }
                if let Some(r) = non_empty(region.as_deref()) {
                    args.extend(["--region".into(), r.into()]);
                }
                if *include_locked {
                    args.push("--include-locked".into());
                }
            }
            Self::Pour {
                net,
                layers,
                inset,
                stitch_pitch,
                no_stitch,
            } => {
                let net_s = non_empty(Some(net.as_str())).unwrap_or("GND");
                args.extend([
                    "pour".into(),
                    "--board".into(),
                    b,
                    "--net".into(),
                    net_s.into(),
                    "--inset".into(),
                    format!("{inset}"),
                ]);
                if let Some(l) = non_empty(layers.as_deref()) {
                    args.extend(["--layers".into(), l.into()]);
                }
                if let Some(sp) = stitch_pitch {
                    if *sp > 0.0 {
                        args.extend(["--stitch-pitch".into(), format!("{sp}")]);
                    }
                }
                if *no_stitch {
                    args.push("--no-stitch".into());
                }
            }
            Self::Cleanup => {
                args.extend(["cleanup".into(), "--board".into(), b]);
            }
            Self::Silk { auto, overwrite } => {
                args.extend(["silk".into(), "--board".into(), b]);
                if *auto {
                    args.push("--auto".into());
                }
                if *overwrite {
                    args.push("--overwrite".into());
                }
            }
            Self::Inspect => {
                args.extend(["inspect".into(), "--board".into(), b]);
            }
            Self::Drc {
                kicad_pcb,
                no_refill,
                export_fab,
            } => {
                args.extend(["drc".into(), "--board".into(), b]);
                if let Some(pcb) = non_empty(kicad_pcb.as_deref()) {
                    args.extend(["--kicad-pcb".into(), pcb.into()]);
                }
                if *no_refill {
                    args.push("--no-refill".into());
                }
                if let Some(fab) = non_empty(export_fab.as_deref()) {
                    args.extend(["--export-fab".into(), fab.into()]);
                }
            }
            Self::ExportKicad {
                output,
                write_rules,
            } => {
                let out_s = non_empty(Some(output.as_str())).unwrap_or("board.kicad_pcb");
                args.extend([
                    "export-kicad".into(),
                    "--board".into(),
                    b,
                    "--output".into(),
                    out_s.into(),
                ]);
                if *write_rules {
                    args.push("--write-rules".into());
                }
            }
            Self::SnapshotSave { name } => {
                let n = non_empty(Some(name.as_str()))
                    .ok_or_else(|| "Snapshot name cannot be empty".to_string())?;
                args.extend([
                    "snapshot".into(),
                    "--board".into(),
                    b,
                    "--save".into(),
                    n.into(),
                ]);
            }
            Self::SnapshotRestore { name } => {
                let n = non_empty(Some(name.as_str()))
                    .ok_or_else(|| "Snapshot name cannot be empty".to_string())?;
                args.extend([
                    "snapshot".into(),
                    "--board".into(),
                    b,
                    "--restore".into(),
                    n.into(),
                ]);
            }
        }
        Ok(args)
    }
}

fn non_empty(s: Option<&str>) -> Option<&str> {
    s.map(str::trim).filter(|v| !v.is_empty())
}

pub fn format_cli_command(args: &[String]) -> String {
    let mut out = String::from("kinection");
    for arg in args {
        out.push(' ');
        if arg.is_empty()
            || arg.chars().any(|c| {
                c.is_whitespace()
                    || matches!(c, '*' | '[' | ']' | '"' | '\'' | '$' | ';' | '&' | '|')
            })
        {
            out.push('"');
            for ch in arg.chars() {
                if ch == '"' || ch == '\\' {
                    out.push('\\');
                }
                out.push(ch);
            }
            out.push('"');
        } else {
            out.push_str(arg);
        }
    }
    out
}

pub struct JobManager {
    kinection_bin: PathBuf,
    board_path: PathBuf,
    next_id: AtomicU64,
    active_job: Mutex<Option<JobRecord>>,
    active_child_pid: Mutex<Option<u32>>,
    cancel_requested: AtomicBool,
    history: Mutex<Vec<JobRecord>>,
}

impl JobManager {
    pub fn new(kinection_bin: PathBuf, board_path: PathBuf) -> Self {
        Self {
            kinection_bin,
            board_path,
            next_id: AtomicU64::new(1),
            active_job: Mutex::new(None),
            active_child_pid: Mutex::new(None),
            cancel_requested: AtomicBool::new(false),
            history: Mutex::new(Vec::new()),
        }
    }

    pub fn active_and_history(&self) -> (Option<JobRecord>, Vec<JobRecord>) {
        let active = self.active_job.lock().ok().and_then(|g| g.clone());
        let hist = self.history.lock().map(|g| g.clone()).unwrap_or_default();
        (active, hist)
    }

    pub fn stop_active(&self) -> bool {
        self.cancel_requested.store(true, Ordering::SeqCst);
        if let Ok(guard) = self.active_child_pid.lock() {
            if let Some(pid) = *guard {
                terminate_pid(pid);
                return true;
            }
        }
        false
    }

    pub fn enqueue(
        self: &Arc<Self>,
        req: RunActionRequest,
        board_cache: Arc<RwLock<CachedBoardSnapshot>>,
        broker: Arc<SseBroker>,
    ) -> Result<Vec<u64>, String> {
        let actions = match req {
            RunActionRequest::Single(a) => vec![a],
            RunActionRequest::Pipeline { pipeline } => {
                if pipeline.is_empty() {
                    return Err("Pipeline contains no actions".into());
                }
                pipeline
            }
        };

        // Pre-validate all CLI arguments before starting background execution.
        let mut prepared: Vec<(String, Vec<String>, String)> = Vec::with_capacity(actions.len());
        for act in &actions {
            let args = act.build_cli_args(&self.board_path)?;
            let cmd_display = format_cli_command(&args);
            prepared.push((act.label().to_string(), args, cmd_display));
        }

        let mut active_guard = self
            .active_job
            .lock()
            .map_err(|_| "Internal job lock poisoned".to_string())?;
        if active_guard.is_some() {
            return Err(
                "Another CLI job is currently running. Wait for it to finish or stop it first."
                    .into(),
            );
        }

        self.cancel_requested.store(false, Ordering::SeqCst);

        let ids: Vec<u64> = prepared
            .iter()
            .map(|_| self.next_id.fetch_add(1, Ordering::SeqCst))
            .collect();

        let first = &prepared[0];
        let initial_record = JobRecord {
            id: ids[0],
            label: first.0.clone(),
            command_display: first.2.clone(),
            status: JobStatus::Running,
            started_at_ms: now_epoch_ms(),
            duration_ms: None,
            exit_code: None,
            output: String::new(),
            diagnostics: Vec::new(),
        };
        *active_guard = Some(initial_record);
        drop(active_guard);

        let mgr = Arc::clone(self);
        let ids_clone = ids.clone();
        thread::spawn(move || {
            mgr.run_sequence(ids_clone, prepared, board_cache, broker);
        });

        Ok(ids)
    }

    fn run_sequence(
        &self,
        ids: Vec<u64>,
        steps: Vec<(String, Vec<String>, String)>,
        board_cache: Arc<RwLock<CachedBoardSnapshot>>,
        broker: Arc<SseBroker>,
    ) {
        for (idx, ((label, args, cmd_display), job_id)) in steps.into_iter().zip(ids).enumerate() {
            if self.cancel_requested.load(Ordering::SeqCst) {
                break;
            }

            let started_ms = now_epoch_ms();
            let start_instant = Instant::now();
            let record = JobRecord {
                id: job_id,
                label: label.clone(),
                command_display: cmd_display.clone(),
                status: JobStatus::Running,
                started_at_ms: started_ms,
                duration_ms: None,
                exit_code: None,
                output: String::new(),
                diagnostics: Vec::new(),
            };
            if idx > 0 {
                if let Ok(mut guard) = self.active_job.lock() {
                    *guard = Some(record.clone());
                }
            }

            broker.broadcast(
                "job_started",
                &serde_json::json!({
                    "job": record,
                }),
            );

            let (status, exit_code, output) = self.execute_single_cli(job_id, &args, &broker);
            let duration_ms = start_instant.elapsed().as_millis() as u64;
            let diagnostics = parse_diagnostics_from_cli_output(&output);

            let finished = JobRecord {
                id: job_id,
                label,
                command_display: cmd_display,
                status,
                started_at_ms: started_ms,
                duration_ms: Some(duration_ms),
                exit_code,
                output,
                diagnostics: diagnostics.clone(),
            };

            if let Ok(mut hist) = self.history.lock() {
                hist.insert(0, finished.clone());
                if hist.len() > MAX_JOB_HISTORY {
                    hist.truncate(MAX_JOB_HISTORY);
                }
            }

            // Refresh board immediately so the browser gets the updated state synchronously with job completion.
            let _ = refresh_board_from_disk(&self.board_path, &board_cache, false);
            if let Some(rev) = update_recent_job_diagnostics(&board_cache, diagnostics) {
                broker.broadcast(
                    "board_changed",
                    &serde_json::json!({
                        "revision": rev,
                        "source": "cli_job",
                        "job_id": job_id,
                    }),
                );
            }

            broker.broadcast(
                "job_finished",
                &serde_json::json!({
                    "job": finished,
                }),
            );

            if status != JobStatus::Succeeded {
                break;
            }
        }

        if let Ok(mut guard) = self.active_job.lock() {
            *guard = None;
        }
    }

    fn execute_single_cli(
        &self,
        job_id: u64,
        args: &[String],
        broker: &Arc<SseBroker>,
    ) -> (JobStatus, Option<i32>, String) {
        let mut cmd = Command::new(&self.kinection_bin);
        cmd.args(args)
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());

        let mut child = match cmd.spawn() {
            Ok(c) => c,
            Err(e) => {
                return (
                    JobStatus::Failed,
                    None,
                    format!("Failed to spawn '{}': {e}", self.kinection_bin.display()),
                );
            }
        };

        let pid = child.id();
        if let Ok(mut guard) = self.active_child_pid.lock() {
            *guard = Some(pid);
        }

        let stdout = child.stdout.take();
        let stderr = child.stderr.take();
        let (line_tx, line_rx) = mpsc::channel::<String>();

        if let Some(out) = stdout {
            let tx = line_tx.clone();
            thread::spawn(move || {
                let reader = BufReader::new(out);
                for l in reader.lines().map_while(Result::ok) {
                    let _ = tx.send(l);
                }
            });
        }
        if let Some(err) = stderr {
            let tx = line_tx.clone();
            thread::spawn(move || {
                let reader = BufReader::new(err);
                for l in reader.lines().map_while(Result::ok) {
                    let _ = tx.send(l);
                }
            });
        }
        drop(line_tx);

        let mut full_output = String::new();
        for line in line_rx {
            if !full_output.is_empty() {
                full_output.push('\n');
            }
            full_output.push_str(&line);
            if let Ok(mut guard) = self.active_job.lock() {
                if let Some(active) = guard.as_mut() {
                    if active.id == job_id {
                        active.output = full_output.clone();
                    }
                }
            }
            broker.broadcast(
                "job_output",
                &serde_json::json!({
                    "job_id": job_id,
                    "line": line,
                }),
            );
        }

        let wait_res = child.wait();
        if let Ok(mut guard) = self.active_child_pid.lock() {
            *guard = None;
        }

        if self.cancel_requested.load(Ordering::SeqCst) {
            let code = wait_res.ok().and_then(|s| s.code());
            return (JobStatus::Cancelled, code, full_output);
        }

        match wait_res {
            Ok(status) => {
                let code = status.code();
                if status.success() {
                    (JobStatus::Succeeded, code, full_output)
                } else {
                    (JobStatus::Failed, code, full_output)
                }
            }
            Err(e) => (
                JobStatus::Failed,
                None,
                format!("{full_output}\nProcess wait error: {e}"),
            ),
        }
    }
}

fn terminate_pid(pid: u32) {
    #[cfg(unix)]
    {
        let _ = Command::new("kill")
            .args(["-TERM", &pid.to_string()])
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status();
    }
    #[cfg(windows)]
    {
        let _ = Command::new("taskkill")
            .args(["/PID", &pid.to_string(), "/T", "/F"])
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status();
    }
}
