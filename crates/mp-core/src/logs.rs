//! On-board DataFlash log list and download over MAVLink (LOG_REQUEST_LIST / LOG_ENTRY / LOG_REQUEST_DATA /
//! LOG_DATA). Downloads write a `.bin` file, re-request lost blocks, and can resume a partial file.

use std::collections::BTreeMap;
use std::io::{Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{
    LOG_ERASE_DATA, LOG_REQUEST_DATA_DATA, LOG_REQUEST_END_DATA, LOG_REQUEST_LIST_DATA, MavMessage,
};
use serde::{Deserialize, Serialize};

use crate::conn::{Conn, wait_for};
use crate::error::{CoreError, Result};
use crate::task::{Task, TaskCtx};

/// Bytes per LOG_DATA packet.
pub const LOG_BLOCK: u32 = 90;

/// One on-board log.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct LogEntry {
    pub id: u16,
    /// bytes
    pub size: u32,
    /// UTC seconds since epoch (0 if unknown)
    pub time_utc: u32,
}

impl LogEntry {
    /// File name Mission Planner-style: `<id>.bin`, or `YYYY-MM-DD hh-mm-ss_<id>.bin` style when time is known
    /// (computed without timezone, UTC).
    pub fn default_file_name(&self) -> String {
        if self.time_utc == 0 {
            return format!("log_{}.bin", self.id);
        }
        let (y, mo, d, h, mi, s) = civil_from_unix(self.time_utc as i64);
        format!(
            "{y:04}-{mo:02}-{d:02} {h:02}-{mi:02}-{s:02}_{}.bin",
            self.id
        )
    }
}

/// UNIX seconds → (year, month, day, hour, minute, second) in UTC (Howard Hinnant's algorithm).
fn civil_from_unix(t: i64) -> (i64, u32, u32, u32, u32, u32) {
    let days = t.div_euclid(86400);
    let secs = t.rem_euclid(86400);
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (
        if m <= 2 { y + 1 } else { y },
        m,
        d,
        (secs / 3600) as u32,
        ((secs % 3600) / 60) as u32,
        (secs % 60) as u32,
    )
}

/// Timeouts / retries.
#[derive(Debug, Clone)]
pub struct LogConfig {
    pub timeout: Duration,
    pub retries: u32,
    /// Max blocks requested per gap re-request.
    pub gap_blocks: u32,
}

impl Default for LogConfig {
    fn default() -> Self {
        LogConfig {
            timeout: Duration::from_millis(1000),
            retries: 5,
            gap_blocks: 1024,
        }
    }
}

/// Log list / download manager for one vehicle.
#[derive(Clone)]
pub struct LogManager {
    conn: Conn,
    cfg: LogConfig,
}

impl LogManager {
    pub fn new(conn: Conn) -> Self {
        Self::with_config(conn, LogConfig::default())
    }

    pub fn with_config(conn: Conn, cfg: LogConfig) -> Self {
        LogManager { conn, cfg }
    }

    /// List all logs.
    pub fn list(&self) -> Task<Vec<LogEntry>> {
        let me = self.clone();
        Task::spawn("log-list", move |ctx| me.list_blocking(ctx))
    }

    /// List (blocking; for worker threads).
    pub fn list_blocking(&self, ctx: &TaskCtx) -> Result<Vec<LogEntry>> {
        let t = self.conn.require_target()?;
        let rx = self.conn.subscribe();
        let req = |start: u16, end: u16| {
            self.conn
                .send(&MavMessage::LOG_REQUEST_LIST(LOG_REQUEST_LIST_DATA {
                    start,
                    end,
                    target_system: t.sysid,
                    target_component: t.compid,
                }))
        };
        req(0, u16::MAX)?;
        let mut got: BTreeMap<u16, LogEntry> = BTreeMap::new();
        let mut num: Option<(u16, u16)> = None; // (num_logs, last_log_num)
        let mut tries = 0;
        loop {
            let r = wait_for(&rx, ctx, self.cfg.timeout, |f| match &f.msg {
                MavMessage::LOG_ENTRY(e) if f.header.system_id == t.sysid as u32 => Some(e.clone()),
                _ => None,
            })?;
            match r {
                Some(e) => {
                    tries = 0;
                    num = Some((e.num_logs, e.last_log_num));
                    if e.num_logs == 0 {
                        return Ok(Vec::new());
                    }
                    if e.id != 0 {
                        got.insert(
                            e.id,
                            LogEntry {
                                id: e.id,
                                size: e.size,
                                time_utc: e.time_utc,
                            },
                        );
                    }
                    ctx.progress(got.len() as u64, e.num_logs as u64, "Listing logs");
                    if got.len() >= e.num_logs as usize {
                        return Ok(got.into_values().collect());
                    }
                }
                None => {
                    tries += 1;
                    if tries > self.cfg.retries {
                        return match num {
                            Some(_) if !got.is_empty() => Ok(got.into_values().collect()),
                            _ => Err(CoreError::Timeout("no LOG_ENTRY".into())),
                        };
                    }
                    match num {
                        None => req(0, u16::MAX)?,
                        Some((n, last)) => {
                            let first = last.saturating_sub(n.saturating_sub(1)).max(1);
                            for id in first..=last {
                                if !got.contains_key(&id) {
                                    req(id, id)?;
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    /// Download a log to `path`. With `resume`, an existing partial file's bytes are kept and only the rest
    /// is fetched. On error/cancel the file is truncated to the contiguous prefix received so it can be resumed.
    pub fn download(&self, entry: LogEntry, path: PathBuf, resume: bool) -> Task<u64> {
        let me = self.clone();
        Task::spawn("log-download", move |ctx| {
            me.download_blocking(ctx, entry, &path, resume)
        })
    }

    /// Download (blocking; for worker threads).
    pub fn download_blocking(
        &self,
        ctx: &TaskCtx,
        entry: LogEntry,
        path: &Path,
        resume: bool,
    ) -> Result<u64> {
        let t = self.conn.require_target()?;
        let mut file = std::fs::OpenOptions::new()
            .create(true)
            .truncate(false)
            .read(true)
            .write(true)
            .open(path)?;
        let existing = if resume {
            file.metadata()?.len().min(entry.size as u64) as u32
        } else {
            0
        };
        // only whole blocks count as already received
        let start = existing - existing % LOG_BLOCK;
        if !resume {
            file.set_len(0)?;
        }
        let nblocks = entry.size.div_ceil(LOG_BLOCK);
        let mut have = vec![false; nblocks as usize];
        for b in have.iter_mut().take((start / LOG_BLOCK) as usize) {
            *b = true;
        }
        let rx = self.conn.subscribe();
        let request = |ofs: u32, count: u32| {
            self.conn
                .send(&MavMessage::LOG_REQUEST_DATA(LOG_REQUEST_DATA_DATA {
                    ofs,
                    count,
                    id: entry.id,
                    target_system: t.sysid,
                    target_component: t.compid,
                }))
        };
        let result = (|| -> Result<u64> {
            if entry.size == 0 || start >= entry.size {
                return Ok(entry.size as u64);
            }
            request(start, entry.size - start)?;
            let mut received = have.iter().filter(|b| **b).count();
            let mut last_rx = Instant::now();
            let mut tries = 0;
            while received < have.len() {
                ctx.check()?;
                let r = wait_for(&rx, ctx, Duration::from_millis(50), |f| match &f.msg {
                    MavMessage::LOG_DATA(d)
                        if f.header.system_id == t.sysid as u32 && d.id == entry.id =>
                    {
                        Some(d.clone())
                    }
                    _ => None,
                })?;
                if let Some(d) = r {
                    if d.ofs % LOG_BLOCK != 0 || d.count == 0 {
                        continue;
                    }
                    let blk = (d.ofs / LOG_BLOCK) as usize;
                    let n = (d.count as usize).min(d.data.len());
                    if let Some(slot) = have.get_mut(blk) {
                        if !*slot {
                            file.seek(SeekFrom::Start(d.ofs as u64))?;
                            file.write_all(d.data.get(..n).unwrap_or(&[]))?;
                            *slot = true;
                            received += 1;
                            tries = 0;
                            last_rx = Instant::now();
                            ctx.progress(
                                (received as u64 * LOG_BLOCK as u64).min(entry.size as u64),
                                entry.size as u64,
                                format!("Log {}", entry.id),
                            );
                        }
                    }
                } else if last_rx.elapsed() >= self.cfg.timeout {
                    tries += 1;
                    if tries > self.cfg.retries {
                        return Err(CoreError::Timeout(format!("log {} stalled", entry.id)));
                    }
                    last_rx = Instant::now();
                    // re-request the first missing run
                    if let Some(first) = have.iter().position(|b| !*b) {
                        let run = have
                            .iter()
                            .skip(first)
                            .take(self.cfg.gap_blocks as usize)
                            .take_while(|b| !**b)
                            .count() as u32;
                        let ofs = first as u32 * LOG_BLOCK;
                        request(ofs, (run * LOG_BLOCK).min(entry.size - ofs))?;
                    }
                }
            }
            Ok(entry.size as u64)
        })();
        let _ = self
            .conn
            .send(&MavMessage::LOG_REQUEST_END(LOG_REQUEST_END_DATA {
                target_system: t.sysid,
                target_component: t.compid,
            }));
        match result {
            Ok(n) => {
                file.set_len(n)?;
                file.flush()?;
                Ok(n)
            }
            Err(e) => {
                let prefix = have.iter().take_while(|b| **b).count() as u64 * LOG_BLOCK as u64;
                let _ = file.set_len(prefix.min(entry.size as u64));
                Err(e)
            }
        }
    }

    /// Erase all logs (LOG_ERASE has no acknowledgement).
    pub fn erase_all(&self) -> Result<()> {
        let t = self.conn.require_target()?;
        self.conn.send(&MavMessage::LOG_ERASE(LOG_ERASE_DATA {
            target_system: t.sysid,
            target_component: t.compid,
        }))
    }

    /// Tell the vehicle we are done with log transfers (resumes normal logging).
    pub fn request_end(&self) -> Result<()> {
        let t = self.conn.require_target()?;
        self.conn
            .send(&MavMessage::LOG_REQUEST_END(LOG_REQUEST_END_DATA {
                target_system: t.sysid,
                target_component: t.compid,
            }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{FakeConfig, Faults, conn_pair};

    const T: Duration = Duration::from_secs(30);

    fn logs() -> Vec<Vec<u8>> {
        vec![
            (0..1000u32).map(|i| i as u8).collect(),
            (0..20_005u32).map(|i| (i * 7) as u8).collect(),
            Vec::new(),
        ]
    }

    fn fast(conn: Conn) -> LogManager {
        LogManager::with_config(
            conn,
            LogConfig {
                timeout: Duration::from_millis(150),
                retries: 10,
                gap_blocks: 64,
            },
        )
    }

    fn tmp(name: &str) -> PathBuf {
        std::env::temp_dir().join(format!("mpcore-log-{}-{name}", std::process::id()))
    }

    #[test]
    fn list_and_download() {
        let (conn, _fake) = conn_pair(FakeConfig {
            logs: logs(),
            ..Default::default()
        });
        let lm = fast(conn);
        let l = lm.list().wait_timeout(T).unwrap().unwrap();
        assert_eq!(l.len(), 3);
        assert_eq!(l[1].size, 20_005);
        let p = tmp("a.bin");
        let n = lm
            .download(l[1], p.clone(), false)
            .wait_timeout(T)
            .unwrap()
            .unwrap();
        assert_eq!(n, 20_005);
        assert_eq!(std::fs::read(&p).unwrap(), logs()[1]);
        // empty log
        assert_eq!(
            lm.download(l[2], p.clone(), false)
                .wait_timeout(T)
                .unwrap()
                .unwrap(),
            0
        );
        assert!(std::fs::read(&p).unwrap().is_empty());
        lm.request_end().unwrap();
        lm.erase_all().unwrap();
        let _ = std::fs::remove_file(p);
    }

    #[test]
    fn lossy_download_and_list() {
        let cfg = FakeConfig {
            logs: logs(),
            faults: Faults {
                drop: 0.2,
                duplicate: 0.1,
                reorder: 0.2,
                seed: 77,
                ..Default::default()
            },
            ..Default::default()
        };
        let (conn, _fake) = conn_pair(cfg);
        let lm = fast(conn);
        let l = lm.list().wait_timeout(T).unwrap().unwrap();
        assert_eq!(l.len(), 3);
        let p = tmp("b.bin");
        lm.download(l[1], p.clone(), false)
            .wait_timeout(T)
            .unwrap()
            .unwrap();
        assert_eq!(std::fs::read(&p).unwrap(), logs()[1]);
        let _ = std::fs::remove_file(p);
    }

    #[test]
    fn resume_partial_file() {
        let (conn, fake) = conn_pair(FakeConfig {
            logs: logs(),
            ..Default::default()
        });
        let lm = fast(conn);
        let p = tmp("c.bin");
        // a partial file with the first 1000 bytes (not a block multiple -> 990 kept)
        std::fs::write(&p, &logs()[1][..1000]).unwrap();
        let e = LogEntry {
            id: 2,
            size: 20_005,
            time_utc: 0,
        };
        lm.download(e, p.clone(), true)
            .wait_timeout(T)
            .unwrap()
            .unwrap();
        assert_eq!(std::fs::read(&p).unwrap(), logs()[1]);
        let _ = fake.state();
        // silent vehicle -> error, file truncated to the contiguous prefix (here: what was resumed)
        std::fs::write(&p, &logs()[1][..900]).unwrap();
        fake.set_silent(true);
        let lm2 = LogManager::with_config(
            lm.conn.clone(),
            LogConfig {
                timeout: Duration::from_millis(30),
                retries: 1,
                gap_blocks: 8,
            },
        );
        assert!(
            lm2.download(e, p.clone(), true)
                .wait_timeout(T)
                .unwrap()
                .is_err()
        );
        assert_eq!(std::fs::metadata(&p).unwrap().len(), 900);
        assert!(matches!(
            lm2.list().wait_timeout(T).unwrap(),
            Err(CoreError::Timeout(_))
        ));
        let _ = std::fs::remove_file(p);
    }

    #[test]
    fn no_logs_and_no_target() {
        let (conn, _fake) = conn_pair(FakeConfig::default());
        assert!(
            fast(conn)
                .list()
                .wait_timeout(T)
                .unwrap()
                .unwrap()
                .is_empty()
        );
        let (a, _b) = mp_mavlink::memory_pair();
        let lm = LogManager::new(Conn::new(std::sync::Arc::new(a), 255, 190, None));
        assert!(lm.erase_all().is_err());
        assert!(lm.request_end().is_err());
        assert!(matches!(
            lm.list().wait_timeout(T).unwrap(),
            Err(CoreError::NoTarget)
        ));
    }

    #[test]
    fn file_names() {
        assert_eq!(
            LogEntry {
                id: 3,
                size: 0,
                time_utc: 0
            }
            .default_file_name(),
            "log_3.bin"
        );
        // 2024-01-02 03:04:05 UTC
        assert_eq!(
            LogEntry {
                id: 7,
                size: 0,
                time_utc: 1_704_164_645
            }
            .default_file_name(),
            "2024-01-02 03-04-05_7.bin"
        );
        assert_eq!(civil_from_unix(0), (1970, 1, 1, 0, 0, 0));
        assert_eq!(civil_from_unix(951_782_400), (2000, 2, 29, 0, 0, 0));
    }
}
