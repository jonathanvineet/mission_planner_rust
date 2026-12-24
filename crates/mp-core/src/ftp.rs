//! MAVLink FTP client (FILE_TRANSFER_PROTOCOL): list, read (burst with gap filling, or plain), write, remove,
//! mkdir/rmdir, rename, CRC32. Payload layout (12-byte header + 239 data bytes):
//! `seq u16 | session u8 | opcode u8 | size u8 | req_opcode u8 | burst_complete u8 | pad u8 | offset u32 | data`.

use std::collections::BTreeMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicU16, Ordering};
use std::time::{Duration, Instant};

use crossbeam_channel::Receiver;
use mavlink::dialects::ardupilotmega::{FILE_TRANSFER_PROTOCOL_DATA, MavMessage};
use mp_mavlink::Frame;
use serde::{Deserialize, Serialize};

use crate::conn::{Conn, Target};
use crate::error::{CoreError, Result};
use crate::task::{Task, TaskCtx};

/// Max data bytes per FTP packet.
pub const FTP_DATA_LEN: usize = 239;
const HDR: usize = 12;

/// FTP opcodes.
#[allow(missing_docs)]
pub mod op {
    pub const NONE: u8 = 0;
    pub const TERMINATE_SESSION: u8 = 1;
    pub const RESET_SESSIONS: u8 = 2;
    pub const LIST_DIRECTORY: u8 = 3;
    pub const OPEN_FILE_RO: u8 = 4;
    pub const READ_FILE: u8 = 5;
    pub const CREATE_FILE: u8 = 6;
    pub const WRITE_FILE: u8 = 7;
    pub const REMOVE_FILE: u8 = 8;
    pub const CREATE_DIRECTORY: u8 = 9;
    pub const REMOVE_DIRECTORY: u8 = 10;
    pub const OPEN_FILE_WO: u8 = 11;
    pub const TRUNCATE_FILE: u8 = 12;
    pub const RENAME: u8 = 13;
    pub const CALC_FILE_CRC32: u8 = 14;
    pub const BURST_READ_FILE: u8 = 15;
    pub const ACK: u8 = 128;
    pub const NAK: u8 = 129;
}

/// FTP NAK error codes.
#[allow(missing_docs)]
pub mod err {
    pub const NONE: u8 = 0;
    pub const FAIL: u8 = 1;
    pub const FAIL_ERRNO: u8 = 2;
    pub const INVALID_DATA_SIZE: u8 = 3;
    pub const INVALID_SESSION: u8 = 4;
    pub const NO_SESSIONS_AVAILABLE: u8 = 5;
    pub const EOF: u8 = 6;
    pub const UNKNOWN_COMMAND: u8 = 7;
    pub const FILE_EXISTS: u8 = 8;
    pub const FILE_PROTECTED: u8 = 9;
    pub const FILE_NOT_FOUND: u8 = 10;
}

/// Human name for a NAK code.
pub fn nak_name(code: u8) -> &'static str {
    match code {
        err::NONE => "none",
        err::FAIL => "fail",
        err::FAIL_ERRNO => "fail (errno)",
        err::INVALID_DATA_SIZE => "invalid data size",
        err::INVALID_SESSION => "invalid session",
        err::NO_SESSIONS_AVAILABLE => "no sessions available",
        err::EOF => "end of file",
        err::UNKNOWN_COMMAND => "unknown command",
        err::FILE_EXISTS => "file exists",
        err::FILE_PROTECTED => "file protected",
        err::FILE_NOT_FOUND => "file not found",
        _ => "unknown error",
    }
}

/// Decoded FTP payload.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct FtpPayload {
    pub seq: u16,
    pub session: u8,
    pub opcode: u8,
    pub req_opcode: u8,
    pub burst_complete: bool,
    pub offset: u32,
    pub data: Vec<u8>,
}

impl FtpPayload {
    /// Encode to the 251-byte message payload (data truncated to 239 bytes).
    pub fn encode(&self) -> [u8; 251] {
        let mut b = [0u8; 251];
        let n = self.data.len().min(FTP_DATA_LEN);
        b[0..2].copy_from_slice(&self.seq.to_le_bytes());
        b[2] = self.session;
        b[3] = self.opcode;
        b[4] = n as u8;
        b[5] = self.req_opcode;
        b[6] = self.burst_complete as u8;
        b[8..12].copy_from_slice(&self.offset.to_le_bytes());
        if let (Some(dst), Some(src)) = (b.get_mut(HDR..HDR + n), self.data.get(..n)) {
            dst.copy_from_slice(src);
        }
        b
    }

    /// Decode; `None` if the declared size is impossible.
    pub fn decode(b: &[u8]) -> Option<FtpPayload> {
        let h = b.get(..HDR)?;
        let size = h[4] as usize;
        if size > FTP_DATA_LEN {
            return None;
        }
        Some(FtpPayload {
            seq: u16::from_le_bytes([h[0], h[1]]),
            session: h[2],
            opcode: h[3],
            req_opcode: h[5],
            burst_complete: h[6] != 0,
            offset: u32::from_le_bytes([h[8], h[9], h[10], h[11]]),
            data: b.get(HDR..HDR + size)?.to_vec(),
        })
    }

    /// NAK error code (first data byte), if this is a NAK.
    pub fn nak_code(&self) -> Option<u8> {
        if self.opcode == op::NAK {
            Some(self.data.first().copied().unwrap_or(err::FAIL))
        } else {
            None
        }
    }

    fn to_error(&self) -> CoreError {
        let code = self.nak_code().unwrap_or(err::FAIL);
        CoreError::Ftp(nak_name(code).to_string())
    }
}

/// Kind of directory entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum EntryKind {
    File,
    Directory,
}

/// One directory entry.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DirEntry {
    pub name: String,
    pub kind: EntryKind,
    pub size: u64,
}

/// Parse a ListDirectory ACK's data. Returns entries and the number of raw entries consumed (incl. skips).
pub fn parse_dir_listing(data: &[u8]) -> (Vec<DirEntry>, u32) {
    let mut out = Vec::new();
    let mut n = 0u32;
    for raw in data.split(|&b| b == 0) {
        if raw.is_empty() {
            continue;
        }
        n += 1;
        let s = String::from_utf8_lossy(raw);
        let mut chars = s.chars();
        match chars.next() {
            Some('F') => {
                let rest: String = chars.collect();
                let (name, size) = match rest.split_once('\t') {
                    Some((a, b)) => (a.to_string(), b.trim().parse().unwrap_or(0)),
                    None => (rest, 0),
                };
                out.push(DirEntry {
                    name,
                    kind: EntryKind::File,
                    size,
                });
            }
            Some('D') => {
                let name: String = chars.collect();
                if name != "." && name != ".." {
                    out.push(DirEntry {
                        name,
                        kind: EntryKind::Directory,
                        size: 0,
                    });
                }
            }
            _ => {}
        }
    }
    (out, n)
}

/// Timeouts/retries.
#[derive(Debug, Clone)]
pub struct FtpConfig {
    pub timeout: Duration,
    pub retries: u32,
    /// Use BurstReadFile for reads (falls back to ReadFile for gaps).
    pub burst: bool,
    /// Burst write: number of WriteFile requests kept in flight (1 = stop-and-wait).
    pub write_window: usize,
}

impl Default for FtpConfig {
    fn default() -> Self {
        FtpConfig {
            timeout: Duration::from_millis(1000),
            retries: 5,
            burst: true,
            write_window: 8,
        }
    }
}

/// MAVLink FTP client for one vehicle.
#[derive(Clone)]
pub struct FtpClient {
    conn: Conn,
    cfg: FtpConfig,
    seq: Arc<AtomicU16>,
}

struct Session<'a> {
    c: &'a FtpClient,
    rx: Receiver<Frame>,
    t: Target,
    ctx: &'a TaskCtx,
}

impl Session<'_> {
    fn send(&self, p: &FtpPayload) -> Result<()> {
        self.c.conn.send(&MavMessage::FILE_TRANSFER_PROTOCOL(
            FILE_TRANSFER_PROTOCOL_DATA {
                target_network: 0,
                target_system: self.t.sysid,
                target_component: self.t.compid,
                payload: p.encode(),
            },
        ))
    }

    fn recv(&self, timeout: Duration) -> Result<Option<FtpPayload>> {
        let gcs = self.c.conn.gcs_sysid();
        let sysid = self.t.sysid;
        crate::conn::wait_for(&self.rx, self.ctx, timeout, |f| {
            if f.header.system_id != sysid as u32 {
                return None;
            }
            match &f.msg {
                MavMessage::FILE_TRANSFER_PROTOCOL(d)
                    if d.target_system == gcs || d.target_system == 0 =>
                {
                    FtpPayload::decode(&d.payload)
                }
                _ => None,
            }
        })
    }

    /// Send one request and wait for its ACK/NAK (retries resend with the same sequence number so the
    /// vehicle can detect the duplicate and replay its reply).
    fn request(&self, opcode: u8, session: u8, offset: u32, data: Vec<u8>) -> Result<FtpPayload> {
        let seq = self.c.seq.fetch_add(1, Ordering::SeqCst);
        let req = FtpPayload {
            seq,
            session,
            opcode,
            offset,
            data,
            ..Default::default()
        };
        for _ in 0..=self.c.cfg.retries {
            self.send(&req)?;
            let deadline = Instant::now() + self.c.cfg.timeout;
            while Instant::now() < deadline {
                let left = deadline.saturating_duration_since(Instant::now());
                let Some(r) = self.recv(left)? else { break };
                if r.req_opcode == opcode
                    && r.seq == seq.wrapping_add(1)
                    && (r.opcode == op::ACK || r.opcode == op::NAK)
                {
                    return Ok(r);
                }
            }
        }
        Err(CoreError::Timeout(format!("FTP opcode {opcode} no reply")))
    }

    fn request_ack(
        &self,
        opcode: u8,
        session: u8,
        offset: u32,
        data: Vec<u8>,
    ) -> Result<FtpPayload> {
        let r = self.request(opcode, session, offset, data)?;
        if r.opcode == op::NAK {
            Err(r.to_error())
        } else {
            Ok(r)
        }
    }

    fn terminate(&self, session: u8) {
        let _ = self.request(op::TERMINATE_SESSION, session, 0, Vec::new());
    }
}

fn path_bytes(p: &str) -> Result<Vec<u8>> {
    if p.is_empty() || p.len() > FTP_DATA_LEN {
        return Err(CoreError::InvalidArgument(format!("bad FTP path {p:?}")));
    }
    Ok(p.as_bytes().to_vec())
}

impl FtpClient {
    pub fn new(conn: Conn) -> Self {
        Self::with_config(conn, FtpConfig::default())
    }

    pub fn with_config(conn: Conn, cfg: FtpConfig) -> Self {
        FtpClient {
            conn,
            cfg,
            seq: Arc::new(AtomicU16::new(0)),
        }
    }

    fn session<'a>(&'a self, ctx: &'a TaskCtx) -> Result<Session<'a>> {
        let t = self.conn.require_target()?;
        Ok(Session {
            c: self,
            rx: self.conn.subscribe(),
            t,
            ctx,
        })
    }

    /// List a directory (blocking; for worker threads).
    pub fn list_blocking(&self, ctx: &TaskCtx, path: &str) -> Result<Vec<DirEntry>> {
        let s = self.session(ctx)?;
        let pb = path_bytes(path)?;
        let mut out = Vec::new();
        let mut offset = 0u32;
        loop {
            let r = s.request(op::LIST_DIRECTORY, 0, offset, pb.clone())?;
            if r.opcode == op::NAK {
                if r.nak_code() == Some(err::EOF) {
                    return Ok(out);
                }
                return Err(r.to_error());
            }
            let (entries, n) = parse_dir_listing(&r.data);
            if n == 0 {
                return Ok(out);
            }
            out.extend(entries);
            offset += n;
            ctx.progress(out.len() as u64, 0, format!("Listing {path}"));
        }
    }

    /// Read a whole file (blocking; for worker threads). Uses burst reads with gap filling if enabled.
    pub fn read_file_blocking(&self, ctx: &TaskCtx, path: &str) -> Result<Vec<u8>> {
        let s = self.session(ctx)?;
        let open = s.request_ack(op::OPEN_FILE_RO, 0, 0, path_bytes(path)?)?;
        let session = open.session;
        let size_hint = open
            .data
            .get(..4)
            .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
            .unwrap_or(0);
        let r = if self.cfg.burst {
            self.burst_read(&s, session, size_hint)
        } else {
            self.plain_read(&s, session, 0, None, size_hint)
        };
        s.terminate(session);
        r
    }

    fn plain_read(
        &self,
        s: &Session<'_>,
        session: u8,
        start: u32,
        end: Option<u32>,
        total: u32,
    ) -> Result<Vec<u8>> {
        let mut out = Vec::new();
        let mut offset = start;
        loop {
            if end.is_some_and(|e| offset >= e) {
                return Ok(out);
            }
            let want = end
                .map(|e| (e - offset).min(FTP_DATA_LEN as u32))
                .unwrap_or(FTP_DATA_LEN as u32);
            let r = s.request(op::READ_FILE, session, offset, vec![want as u8])?;
            if r.opcode == op::NAK {
                if r.nak_code() == Some(err::EOF) {
                    return Ok(out);
                }
                return Err(r.to_error());
            }
            if r.data.is_empty() {
                return Ok(out);
            }
            offset += r.data.len() as u32;
            out.extend_from_slice(&r.data);
            s.ctx.progress(offset as u64, total as u64, "Reading");
        }
    }

    fn burst_read(&self, s: &Session<'_>, session: u8, size_hint: u32) -> Result<Vec<u8>> {
        let mut chunks: BTreeMap<u32, Vec<u8>> = BTreeMap::new();
        let mut next = 0u32; // highest contiguous-or-not end seen
        let mut eof: Option<u32> = None;
        let mut retries = 0;
        let start_burst = |from: u32| -> Result<()> {
            let seq = self.seq.fetch_add(1, Ordering::SeqCst);
            s.send(&FtpPayload {
                seq,
                session,
                opcode: op::BURST_READ_FILE,
                offset: from,
                data: vec![FTP_DATA_LEN as u8],
                ..Default::default()
            })
        };
        start_burst(0)?;
        while eof.is_none() {
            let r = s.recv(self.cfg.timeout)?;
            let Some(r) = r else {
                retries += 1;
                if retries > self.cfg.retries {
                    return Err(CoreError::Timeout("FTP burst read".into()));
                }
                start_burst(next)?;
                continue;
            };
            if r.req_opcode != op::BURST_READ_FILE || r.session != session {
                continue;
            }
            retries = 0;
            if r.opcode == op::NAK {
                match r.nak_code() {
                    Some(err::EOF) => {
                        eof = Some(if size_hint > 0 {
                            size_hint
                        } else {
                            r.offset.max(next)
                        })
                    }
                    _ => return Err(r.to_error()),
                }
                continue;
            }
            if r.opcode != op::ACK {
                continue;
            }
            let end = r.offset.saturating_add(r.data.len() as u32);
            if !r.data.is_empty() {
                chunks.entry(r.offset).or_insert(r.data);
            }
            next = next.max(end);
            s.ctx
                .progress(next as u64, size_hint as u64, "Burst reading");
            if size_hint > 0 && next >= size_hint {
                eof = Some(size_hint);
            } else if r.burst_complete {
                start_burst(next)?;
            }
        }
        let len = eof.unwrap_or(next).max(
            chunks
                .iter()
                .map(|(o, d)| o + d.len() as u32)
                .max()
                .unwrap_or(0),
        );
        // assemble and fill gaps with plain reads
        let mut out = vec![0u8; len as usize];
        let mut covered = vec![false; len as usize];
        for (o, d) in &chunks {
            for (i, b) in d.iter().enumerate() {
                let idx = *o as usize + i;
                if let (Some(dst), Some(c)) = (out.get_mut(idx), covered.get_mut(idx)) {
                    *dst = *b;
                    *c = true;
                }
            }
        }
        let mut i = 0usize;
        while i < len as usize {
            if covered.get(i) == Some(&true) {
                i += 1;
                continue;
            }
            let gap_start = i;
            while i < len as usize && covered.get(i) != Some(&true) {
                i += 1;
            }
            let data = self.plain_read(s, session, gap_start as u32, Some(i as u32), len)?;
            for (k, b) in data.iter().enumerate() {
                if let Some(dst) = out.get_mut(gap_start + k) {
                    *dst = *b;
                }
            }
            if data.len() < i - gap_start {
                // file shorter than thought
                out.truncate(gap_start + data.len());
                break;
            }
        }
        Ok(out)
    }

    /// Write (create/overwrite) a file (blocking). Uses pipelined ("burst") WriteFile when
    /// `write_window > 1`.
    pub fn write_file_blocking(&self, ctx: &TaskCtx, path: &str, data: &[u8]) -> Result<()> {
        let s = self.session(ctx)?;
        let open = s.request_ack(op::CREATE_FILE, 0, 0, path_bytes(path)?)?;
        let session = open.session;
        let r = self.write_chunks(&s, session, 0, data);
        s.terminate(session);
        r
    }

    /// Open an existing file write-only (OpenFileWO) and write `data` at `offset` (blocking).
    /// Bytes outside the written range are kept.
    pub fn write_at_blocking(
        &self,
        ctx: &TaskCtx,
        path: &str,
        offset: u32,
        data: &[u8],
    ) -> Result<()> {
        let s = self.session(ctx)?;
        let open = s.request_ack(op::OPEN_FILE_WO, 0, 0, path_bytes(path)?)?;
        let session = open.session;
        let r = self.write_chunks(&s, session, offset, data);
        s.terminate(session);
        r
    }

    /// Truncate a remote file to `len` bytes (TruncateFile) (blocking).
    pub fn truncate_blocking(&self, ctx: &TaskCtx, path: &str, len: u32) -> Result<()> {
        let s = self.session(ctx)?;
        s.request_ack(op::TRUNCATE_FILE, 0, len, path_bytes(path)?)
            .map(|_| ())
    }

    /// Write `data` at `base` in an open session: stop-and-wait or a sliding window of WriteFile
    /// requests (each with its own sequence number; timed-out ones are resent with the same seq).
    fn write_chunks(&self, s: &Session<'_>, session: u8, base: u32, data: &[u8]) -> Result<()> {
        let total = data.len() as u64;
        let chunks: Vec<(u32, &[u8])> = data
            .chunks(FTP_DATA_LEN)
            .enumerate()
            .map(|(i, c)| (base.saturating_add((i * FTP_DATA_LEN) as u32), c))
            .collect();
        let window = self.cfg.write_window.max(1);
        if window == 1 {
            let mut written = 0u64;
            for (off, chunk) in chunks {
                s.request_ack(op::WRITE_FILE, session, off, chunk.to_vec())?;
                written += chunk.len() as u64;
                s.ctx.progress(written, total, "Writing");
            }
            return Ok(());
        }
        struct Pending {
            req: FtpPayload,
            sent: Instant,
            tries: u32,
        }
        let mut next = 0usize;
        let mut written = 0u64;
        let mut pending: Vec<Pending> = Vec::new();
        loop {
            while pending.len() < window && next < chunks.len() {
                let (off, chunk) = chunks[next];
                let seq = self.seq.fetch_add(1, Ordering::SeqCst);
                let req = FtpPayload {
                    seq,
                    session,
                    opcode: op::WRITE_FILE,
                    offset: off,
                    data: chunk.to_vec(),
                    ..Default::default()
                };
                s.send(&req)?;
                pending.push(Pending {
                    req,
                    sent: Instant::now(),
                    tries: 0,
                });
                next += 1;
            }
            if pending.is_empty() {
                return Ok(());
            }
            let now = Instant::now();
            let earliest = pending
                .iter()
                .map(|p| p.sent + self.cfg.timeout)
                .min()
                .unwrap_or(now);
            if let Some(r) = s.recv(earliest.saturating_duration_since(now))? {
                if r.req_opcode == op::WRITE_FILE && (r.opcode == op::ACK || r.opcode == op::NAK) {
                    if let Some(i) = pending
                        .iter()
                        .position(|p| p.req.seq.wrapping_add(1) == r.seq)
                    {
                        if r.opcode == op::NAK {
                            return Err(r.to_error());
                        }
                        let p = pending.swap_remove(i);
                        written += p.req.data.len() as u64;
                        s.ctx.progress(written, total, "Writing");
                    }
                }
            }
            let now = Instant::now();
            for p in pending
                .iter_mut()
                .filter(|p| now >= p.sent + self.cfg.timeout)
            {
                if p.tries >= self.cfg.retries {
                    return Err(CoreError::Timeout(format!(
                        "FTP write at offset {} no reply",
                        p.req.offset
                    )));
                }
                p.tries += 1;
                p.sent = now;
                s.send(&p.req)?;
            }
        }
    }

    fn simple(&self, ctx: &TaskCtx, opcode: u8, data: Vec<u8>) -> Result<FtpPayload> {
        let s = self.session(ctx)?;
        s.request_ack(opcode, 0, 0, data)
    }

    /// Remove a file (blocking).
    pub fn remove_blocking(&self, ctx: &TaskCtx, path: &str) -> Result<()> {
        self.simple(ctx, op::REMOVE_FILE, path_bytes(path)?)
            .map(|_| ())
    }

    /// Create a directory (blocking).
    pub fn mkdir_blocking(&self, ctx: &TaskCtx, path: &str) -> Result<()> {
        self.simple(ctx, op::CREATE_DIRECTORY, path_bytes(path)?)
            .map(|_| ())
    }

    /// Remove an (empty) directory (blocking).
    pub fn rmdir_blocking(&self, ctx: &TaskCtx, path: &str) -> Result<()> {
        self.simple(ctx, op::REMOVE_DIRECTORY, path_bytes(path)?)
            .map(|_| ())
    }

    /// Rename (blocking).
    pub fn rename_blocking(&self, ctx: &TaskCtx, from: &str, to: &str) -> Result<()> {
        let mut d = path_bytes(from)?;
        d.push(0);
        d.extend_from_slice(to.as_bytes());
        if d.len() > FTP_DATA_LEN {
            return Err(CoreError::InvalidArgument("paths too long".into()));
        }
        self.simple(ctx, op::RENAME, d).map(|_| ())
    }

    /// CRC32 of a remote file (ArduPilot's crc32 variant, see `crc32_of`) (blocking).
    pub fn crc32_blocking(&self, ctx: &TaskCtx, path: &str) -> Result<u32> {
        let r = self.simple(ctx, op::CALC_FILE_CRC32, path_bytes(path)?)?;
        let b = r
            .data
            .get(..4)
            .ok_or_else(|| CoreError::Protocol("short CRC reply".into()))?;
        Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }

    /// Reset all sessions on the vehicle (blocking).
    pub fn reset_sessions_blocking(&self, ctx: &TaskCtx) -> Result<()> {
        self.simple(ctx, op::RESET_SESSIONS, Vec::new()).map(|_| ())
    }

    /// List a directory.
    pub fn list(&self, path: &str) -> Task<Vec<DirEntry>> {
        let (me, p) = (self.clone(), path.to_string());
        Task::spawn("ftp-list", move |ctx| me.list_blocking(ctx, &p))
    }

    /// Read a file into memory.
    pub fn read_file(&self, path: &str) -> Task<Vec<u8>> {
        let (me, p) = (self.clone(), path.to_string());
        Task::spawn("ftp-read", move |ctx| me.read_file_blocking(ctx, &p))
    }

    /// Download a file to disk.
    pub fn download(&self, path: &str, dest: std::path::PathBuf) -> Task<u64> {
        let (me, p) = (self.clone(), path.to_string());
        Task::spawn("ftp-download", move |ctx| {
            let d = me.read_file_blocking(ctx, &p)?;
            std::fs::write(&dest, &d)?;
            Ok(d.len() as u64)
        })
    }

    /// Write a file.
    pub fn write_file(&self, path: &str, data: Vec<u8>) -> Task<()> {
        let (me, p) = (self.clone(), path.to_string());
        Task::spawn("ftp-write", move |ctx| {
            me.write_file_blocking(ctx, &p, &data)
        })
    }

    /// Write `data` at `offset` into an existing file (OpenFileWO).
    pub fn write_at(&self, path: &str, offset: u32, data: Vec<u8>) -> Task<()> {
        let me = self.clone();
        let path = path.to_string();
        Task::spawn("ftp-write-at", move |ctx| {
            me.write_at_blocking(ctx, &path, offset, &data)
        })
    }

    /// Truncate a file to `len` bytes.
    pub fn truncate(&self, path: &str, len: u32) -> Task<()> {
        let me = self.clone();
        let path = path.to_string();
        Task::spawn("ftp-truncate", move |ctx| {
            me.truncate_blocking(ctx, &path, len)
        })
    }

    /// Remove a file.
    pub fn remove(&self, path: &str) -> Task<()> {
        let (me, p) = (self.clone(), path.to_string());
        Task::spawn("ftp-rm", move |ctx| me.remove_blocking(ctx, &p))
    }

    /// Create a directory.
    pub fn mkdir(&self, path: &str) -> Task<()> {
        let (me, p) = (self.clone(), path.to_string());
        Task::spawn("ftp-mkdir", move |ctx| me.mkdir_blocking(ctx, &p))
    }

    /// Remove a directory.
    pub fn rmdir(&self, path: &str) -> Task<()> {
        let (me, p) = (self.clone(), path.to_string());
        Task::spawn("ftp-rmdir", move |ctx| me.rmdir_blocking(ctx, &p))
    }

    /// Rename a file or directory.
    pub fn rename(&self, from: &str, to: &str) -> Task<()> {
        let (me, a, b) = (self.clone(), from.to_string(), to.to_string());
        Task::spawn("ftp-rename", move |ctx| me.rename_blocking(ctx, &a, &b))
    }

    /// CRC32 of a remote file.
    pub fn crc32(&self, path: &str) -> Task<u32> {
        let (me, p) = (self.clone(), path.to_string());
        Task::spawn("ftp-crc", move |ctx| me.crc32_blocking(ctx, &p))
    }

    /// Reset all FTP sessions.
    pub fn reset_sessions(&self) -> Task<()> {
        let me = self.clone();
        Task::spawn("ftp-reset", move |ctx| me.reset_sessions_blocking(ctx))
    }
}

/// CRC32 of local data, computed the same way as the vehicle's CalcFileCRC32 (for verifying transfers).
pub fn crc32_of(data: &[u8]) -> u32 {
    crate::util::crc32_ap(0, data)
}

#[cfg(test)]
mod tests;
