//! Parameter protocol: full download (PARAM_REQUEST_LIST with gap detection and PARAM_REQUEST_READ retries, or
//! MAVLink FTP `@PARAM/param.pck` with fallback), read/set with acknowledgement, typed values, metadata, files.

pub mod ext;
pub mod file;
pub mod metadata;
pub mod pck;
pub mod value;

use std::collections::BTreeMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{
    MavCmd, MavMessage, PARAM_REQUEST_LIST_DATA, PARAM_REQUEST_READ_DATA, PARAM_SET_DATA,
    PARAM_VALUE_DATA,
};
use mp_mavlink::Frame;
use parking_lot::RwLock;

use crate::commands::{CommandConfig, CommandOutcome, send_command_long};
use crate::conn::{Conn, Target, wait_for};
use crate::error::{CoreError, Result};
use crate::ftp::{FtpClient, FtpConfig};
use crate::task::{Task, TaskCtx};
use crate::util::{chars_to_string, string_to_chars};

pub use ext::{ParamExtManager, ParamExtValue};
pub use file::{ParamDiff, ParamFileFormat, ParamSet};
pub use metadata::{ParamMeta, ParamMetadata};
pub use value::{ParamEncoding, ParamValue};

/// One parameter as held by the vehicle.
#[derive(Debug, Clone, PartialEq)]
pub struct Param {
    pub name: String,
    pub value: ParamValue,
    /// Index on the vehicle (65535 if unknown).
    pub index: u16,
    /// Firmware default (only known after an FTP download with defaults).
    pub default: Option<ParamValue>,
}

/// The vehicle's parameter table.
#[derive(Debug, Clone, Default)]
pub struct ParamTable {
    pub params: BTreeMap<String, Param>,
    /// `param_count` reported by the vehicle.
    pub total: u16,
    /// True once a full download finished.
    pub complete: bool,
}

impl ParamTable {
    /// Values as a plain name → f64 set (for files / diffs).
    pub fn to_set(&self) -> ParamSet {
        self.params
            .iter()
            .map(|(k, p)| (k.clone(), p.value.as_f64()))
            .collect()
    }
    /// Name → typed value.
    pub fn values(&self) -> BTreeMap<String, ParamValue> {
        self.params
            .iter()
            .map(|(k, p)| (k.clone(), p.value))
            .collect()
    }
}

/// Timeouts / retries / encoding.
#[derive(Debug, Clone)]
pub struct ParamConfig {
    pub encoding: ParamEncoding,
    /// Silence after which missing indices are re-requested.
    pub gap_timeout: Duration,
    /// Rounds of gap re-requests (or list re-requests while nothing arrived) before giving up.
    pub max_rounds: u32,
    /// Max PARAM_REQUEST_READ sent per round.
    pub read_batch: usize,
    /// Per-attempt timeout for single read/set.
    pub ack_timeout: Duration,
    pub retries: u32,
    /// Try MAVLink FTP `@PARAM/param.pck` first in [`ParamManager::fetch_all`].
    pub use_ftp: bool,
    pub ftp: FtpConfig,
}

impl Default for ParamConfig {
    fn default() -> Self {
        ParamConfig {
            encoding: ParamEncoding::Cast,
            gap_timeout: Duration::from_millis(1000),
            max_rounds: 10,
            read_batch: 20,
            ack_timeout: Duration::from_millis(1000),
            retries: 3,
            use_ftp: true,
            ftp: FtpConfig::default(),
        }
    }
}

/// Result of [`ParamManager::set_many`].
#[derive(Debug, Default)]
pub struct SetManyReport {
    pub ok: Vec<(String, ParamValue)>,
    pub failed: Vec<(String, String)>,
}

/// Parameter manager for one vehicle. Cheap to clone; the table is shared.
#[derive(Clone)]
pub struct ParamManager {
    conn: Conn,
    table: Arc<RwLock<ParamTable>>,
    cfg: Arc<RwLock<ParamConfig>>,
}

impl ParamManager {
    pub fn new(conn: Conn) -> Self {
        Self::with_config(conn, ParamConfig::default())
    }

    pub fn with_config(conn: Conn, cfg: ParamConfig) -> Self {
        ParamManager {
            conn,
            table: Arc::default(),
            cfg: Arc::new(RwLock::new(cfg)),
        }
    }

    /// The connection this manager uses.
    pub fn conn(&self) -> &Conn {
        &self.conn
    }

    /// Current configuration.
    pub fn config(&self) -> ParamConfig {
        self.cfg.read().clone()
    }

    /// Replace the configuration (affects operations started afterwards).
    pub fn set_config(&self, cfg: ParamConfig) {
        *self.cfg.write() = cfg;
    }

    /// Snapshot of the table.
    pub fn table(&self) -> ParamTable {
        self.table.read().clone()
    }

    /// Value of one parameter, if known.
    pub fn get(&self, name: &str) -> Option<ParamValue> {
        self.table.read().params.get(name).map(|p| p.value)
    }

    /// Number of parameters held.
    pub fn len(&self) -> usize {
        self.table.read().params.len()
    }

    /// Is the table empty?
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Has a full download completed?
    pub fn is_complete(&self) -> bool {
        self.table.read().complete
    }

    /// Passive update from any received frame (the vehicle thread calls this for every frame).
    pub fn observe(&self, f: &Frame) {
        let Some(t) = self.conn.target() else { return };
        if let MavMessage::PARAM_VALUE(p) = &f.msg {
            if f.header.system_id == t.sysid as u32 && f.header.component_id == t.compid {
                let enc = self.cfg.read().encoding;
                if let Ok(v) = ParamValue::from_wire(p.param_value, p.param_type, enc) {
                    let name = chars_to_string(&p.param_id);
                    let mut tab = self.table.write();
                    store(&mut tab, name, v, p.param_index, p.param_count);
                }
            }
        }
    }

    /// Download all parameters: FTP first (if enabled), falling back to PARAM_REQUEST_LIST. Result = count.
    pub fn fetch_all(&self) -> Task<usize> {
        let me = self.clone();
        Task::spawn("param-fetch", move |ctx| {
            if me.cfg.read().use_ftp {
                match me.fetch_ftp_inner(ctx) {
                    Ok(n) => return Ok(n),
                    Err(CoreError::Cancelled) => return Err(CoreError::Cancelled),
                    Err(e) => {
                        log::info!(
                            "param FTP download failed ({e}); falling back to PARAM_REQUEST_LIST"
                        );
                        ctx.progress(0, 0, format!("FTP unavailable ({e}), using MAVLink"));
                    }
                }
            }
            me.fetch_list_inner(ctx)
        })
    }

    /// Download all parameters via PARAM_REQUEST_LIST only.
    pub fn fetch_all_mavlink(&self) -> Task<usize> {
        let me = self.clone();
        Task::spawn("param-list", move |ctx| me.fetch_list_inner(ctx))
    }

    /// Download all parameters via MAVLink FTP `@PARAM/param.pck?withdefaults=1` only.
    pub fn fetch_all_ftp(&self) -> Task<usize> {
        let me = self.clone();
        Task::spawn("param-ftp", move |ctx| me.fetch_ftp_inner(ctx))
    }

    fn fetch_ftp_inner(&self, ctx: &TaskCtx) -> Result<usize> {
        let cfg = self.cfg.read().clone();
        let ftp = FtpClient::with_config(self.conn.clone(), cfg.ftp.clone());
        ctx.progress(0, 0, "Downloading param.pck");
        let data = ftp.read_file_blocking(ctx, "@PARAM/param.pck?withdefaults=1")?;
        let (list, total) = pck::parse_param_pck(&data)?;
        let mut tab = ParamTable {
            total,
            complete: true,
            ..Default::default()
        };
        for (i, p) in list.into_iter().enumerate() {
            tab.params.insert(
                p.name.clone(),
                Param {
                    name: p.name,
                    value: p.value,
                    index: i as u16,
                    default: p.default,
                },
            );
        }
        let n = tab.params.len();
        *self.table.write() = tab;
        ctx.progress(n as u64, n as u64, "Parameters downloaded (FTP)");
        Ok(n)
    }

    fn fetch_list_inner(&self, ctx: &TaskCtx) -> Result<usize> {
        let t = self.conn.require_target()?;
        let cfg = self.cfg.read().clone();
        let rx = self.conn.subscribe();
        {
            let mut tab = self.table.write();
            tab.complete = false;
        }
        let list = MavMessage::PARAM_REQUEST_LIST(PARAM_REQUEST_LIST_DATA {
            target_system: t.sysid,
            target_component: t.compid,
        });
        self.conn.send(&list)?;
        let mut total: Option<u16> = None;
        let mut got: Vec<bool> = Vec::new();
        let mut received = 0usize;
        let mut last_rx = Instant::now();
        let mut rounds = 0u32;
        loop {
            ctx.check()?;
            let f = match rx.recv_timeout(Duration::from_millis(20)) {
                Ok(f) => Some(f),
                Err(crossbeam_channel::RecvTimeoutError::Timeout) => None,
                Err(crossbeam_channel::RecvTimeoutError::Disconnected) => {
                    return Err(CoreError::Link(mp_mavlink::LinkError::Closed));
                }
            };
            if let Some(f) = f {
                if let Some(p) = param_value_from(&f, t) {
                    let Ok(v) = ParamValue::from_wire(p.param_value, p.param_type, cfg.encoding)
                    else {
                        continue;
                    };
                    let name = chars_to_string(&p.param_id);
                    if total.is_none() && p.param_count > 0 && p.param_index != u16::MAX {
                        total = Some(p.param_count);
                        got = vec![false; p.param_count as usize];
                        self.table.write().total = p.param_count;
                    }
                    let idx = p.param_index as usize;
                    if let Some(slot) = got.get_mut(idx) {
                        if !*slot {
                            *slot = true;
                            received += 1;
                            last_rx = Instant::now();
                            rounds = 0;
                            ctx.progress(
                                received as u64,
                                got.len() as u64,
                                format!("Got param {name}"),
                            );
                        }
                    }
                    store(
                        &mut self.table.write(),
                        name,
                        v,
                        p.param_index,
                        p.param_count,
                    );
                }
            }
            if total.is_some() && received == got.len() {
                let mut tab = self.table.write();
                tab.complete = true;
                // drop stale entries from a previous vehicle/session that are beyond the index range
                let n = got.len();
                tab.params
                    .retain(|_, p| (p.index as usize) < n || p.index == u16::MAX);
                return Ok(tab.params.len());
            }
            if last_rx.elapsed() >= cfg.gap_timeout {
                rounds += 1;
                if rounds > cfg.max_rounds {
                    let missing = got.iter().filter(|g| !**g).count();
                    return Err(CoreError::Timeout(match total {
                        None => "no PARAM_VALUE received".to_string(),
                        Some(_) => format!("{missing} parameters missing after retries"),
                    }));
                }
                match total {
                    None => self.conn.send(&list)?,
                    Some(_) => {
                        let missing: Vec<usize> = got
                            .iter()
                            .enumerate()
                            .filter(|(_, g)| !**g)
                            .map(|(i, _)| i)
                            .take(cfg.read_batch)
                            .collect();
                        ctx.progress(
                            received as u64,
                            got.len() as u64,
                            format!("Re-requesting {} missing", missing.len()),
                        );
                        for i in missing {
                            self.conn.send(&MavMessage::PARAM_REQUEST_READ(
                                PARAM_REQUEST_READ_DATA {
                                    param_index: i as i16,
                                    target_system: t.sysid,
                                    target_component: t.compid,
                                    param_id: string_to_chars(""),
                                },
                            ))?;
                        }
                    }
                }
                last_rx = Instant::now();
            }
        }
    }

    /// Read one parameter by name (PARAM_REQUEST_READ with retries).
    pub fn read(&self, name: &str) -> Task<ParamValue> {
        let me = self.clone();
        let name = name.to_string();
        Task::spawn("param-read", move |ctx| me.read_blocking(ctx, &name))
    }

    /// Synchronous read (for use inside other tasks).
    pub fn read_blocking(&self, ctx: &TaskCtx, name: &str) -> Result<ParamValue> {
        let t = self.conn.require_target()?;
        let cfg = self.cfg.read().clone();
        let rx = self.conn.subscribe();
        for _ in 0..=cfg.retries {
            self.conn
                .send(&MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
                    param_index: -1,
                    target_system: t.sysid,
                    target_component: t.compid,
                    param_id: string_to_chars(name),
                }))?;
            let r = wait_for(&rx, ctx, cfg.ack_timeout, |f| {
                let p = param_value_from(f, t)?;
                (chars_to_string(&p.param_id) == name).then(|| p.clone())
            })?;
            if let Some(p) = r {
                let v = ParamValue::from_wire(p.param_value, p.param_type, cfg.encoding)?;
                store(
                    &mut self.table.write(),
                    name.to_string(),
                    v,
                    p.param_index,
                    p.param_count,
                );
                return Ok(v);
            }
        }
        Err(CoreError::Timeout(format!("reading {name}")))
    }

    /// Set a parameter (type taken from the table; must be known). Result is the value the vehicle reports.
    pub fn set(&self, name: &str, value: f64) -> Task<ParamValue> {
        let Some(cur) = self.get(name) else {
            return Task::ready(Err(CoreError::UnknownParam(name.to_string())));
        };
        self.set_typed(name, cur.with_value(value))
    }

    /// Set a parameter with an explicit type (works for parameters not yet in the table).
    pub fn set_typed(&self, name: &str, value: ParamValue) -> Task<ParamValue> {
        let me = self.clone();
        let name = name.to_string();
        Task::spawn("param-set", move |ctx| me.set_blocking(ctx, &name, value))
    }

    /// Synchronous set with PARAM_VALUE acknowledgement and retries.
    pub fn set_blocking(&self, ctx: &TaskCtx, name: &str, value: ParamValue) -> Result<ParamValue> {
        if name.is_empty() || name.len() > 16 {
            return Err(CoreError::InvalidArgument(format!(
                "bad parameter name {name:?}"
            )));
        }
        let t = self.conn.require_target()?;
        let cfg = self.cfg.read().clone();
        let rx = self.conn.subscribe();
        let (wire, ty) = value.to_wire(cfg.encoding);
        for _ in 0..=cfg.retries {
            self.conn.send(&MavMessage::PARAM_SET(PARAM_SET_DATA {
                param_value: wire,
                target_system: t.sysid,
                target_component: t.compid,
                param_id: string_to_chars(name),
                param_type: ty,
            }))?;
            let r = wait_for(&rx, ctx, cfg.ack_timeout, |f| {
                let p = param_value_from(f, t)?;
                (chars_to_string(&p.param_id) == name).then(|| p.clone())
            })?;
            if let Some(p) = r {
                let got = ParamValue::from_wire(p.param_value, p.param_type, cfg.encoding)?;
                store(
                    &mut self.table.write(),
                    name.to_string(),
                    got,
                    p.param_index,
                    p.param_count,
                );
                if got.approx_eq(&value) {
                    return Ok(got);
                }
                return Err(CoreError::ParamRejected {
                    name: name.to_string(),
                    requested: value.as_f64(),
                    actual: got.as_f64(),
                });
            }
        }
        Err(CoreError::Timeout(format!("setting {name}")))
    }

    /// Set many parameters sequentially (e.g. loading a file). Unknown names are reported as failures.
    pub fn set_many(&self, values: Vec<(String, f64)>) -> Task<SetManyReport> {
        let me = self.clone();
        Task::spawn("param-set-many", move |ctx| {
            let mut rep = SetManyReport::default();
            let n = values.len() as u64;
            for (i, (name, v)) in values.into_iter().enumerate() {
                ctx.check()?;
                ctx.progress(i as u64, n, format!("Setting {name}"));
                let Some(cur) = me.get(&name) else {
                    rep.failed.push((name.clone(), "unknown parameter".into()));
                    continue;
                };
                match me.set_blocking(ctx, &name, cur.with_value(v)) {
                    Ok(got) => rep.ok.push((name, got)),
                    Err(CoreError::Cancelled) => return Err(CoreError::Cancelled),
                    Err(e) => rep.failed.push((name, e.to_string())),
                }
            }
            ctx.progress(n, n, "Done");
            Ok(rep)
        })
    }

    /// Write only the values from `file` that differ from the vehicle (MP "Load from file" + "Write").
    pub fn write_changed(&self, file: &ParamSet) -> Task<SetManyReport> {
        let cur = self.table().to_set();
        let changes: Vec<(String, f64)> = file::diff(&cur, file)
            .into_iter()
            .filter_map(|d| match d {
                ParamDiff::Changed(n, _, v) => Some((n, v)),
                _ => None,
            })
            .collect();
        self.set_many(changes)
    }

    /// Reset all parameters to firmware defaults on the vehicle (MAV_CMD_PREFLIGHT_STORAGE param1=2).
    /// A reboot is required afterwards.
    pub fn reset_to_defaults(&self) -> Task<CommandOutcome> {
        let conn = self.conn.clone();
        Task::spawn("param-reset", move |ctx| {
            send_command_long(
                &conn,
                ctx,
                &CommandConfig::default(),
                MavCmd::MAV_CMD_PREFLIGHT_STORAGE,
                [2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            )
        })
    }

    /// Write the known firmware defaults (from an FTP download with defaults) for every parameter that differs.
    pub fn write_defaults(&self) -> Task<SetManyReport> {
        let changes: Vec<(String, f64)> = self
            .table
            .read()
            .params
            .values()
            .filter_map(|p| {
                p.default
                    .filter(|d| !d.approx_eq(&p.value))
                    .map(|d| (p.name.clone(), d.as_f64()))
            })
            .collect();
        self.set_many(changes)
    }

    /// Compare the vehicle's parameters with a file.
    pub fn compare(&self, file: &ParamSet) -> Vec<ParamDiff> {
        file::diff(&self.table().to_set(), file)
    }

    /// Save the current table to a file.
    pub fn save(&self, path: &std::path::Path, format: ParamFileFormat) -> Result<()> {
        let tab = self.table();
        let (s, c) = self
            .conn
            .target()
            .map(|t| (t.sysid, t.compid))
            .unwrap_or((1, 1));
        let text = match format {
            ParamFileFormat::MissionPlanner => file::write_mp(&tab.to_set()),
            ParamFileFormat::Qgc => file::write_qgc(&tab.to_set(), s, c, &tab.values()),
        };
        std::fs::write(path, text)?;
        Ok(())
    }
}

fn param_value_from(f: &Frame, t: Target) -> Option<&PARAM_VALUE_DATA> {
    if f.header.system_id != t.sysid as u32 || f.header.component_id != t.compid {
        return None;
    }
    match &f.msg {
        MavMessage::PARAM_VALUE(p) => Some(p),
        _ => None,
    }
}

fn store(tab: &mut ParamTable, name: String, value: ParamValue, index: u16, count: u16) {
    if name.is_empty() {
        return;
    }
    if count > 0 && index != u16::MAX {
        tab.total = count;
    }
    match tab.params.get_mut(&name) {
        Some(p) => {
            p.value = value;
            if index != u16::MAX {
                p.index = index;
            }
        }
        None => {
            tab.params.insert(
                name.clone(),
                Param {
                    name,
                    value,
                    index,
                    default: None,
                },
            );
        }
    }
}

#[cfg(test)]
mod tests;
