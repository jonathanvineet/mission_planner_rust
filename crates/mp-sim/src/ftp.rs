//! Vehicle-side MAVLink FTP (FILE_TRANSFER_PROTOCOL) server over a small virtual file system, as
//! ArduPilot exposes it: `@PARAM/param.pck` (packed parameter download), `@SYS/`, `@ROMFS/`,
//! `APM/LOGS/*.BIN` (DataFlash logs of the simulated flights) and writable directories such as
//! `APM/scripts/`.
//!
//! Payload layout (12-byte header + 239 data bytes):
//! `seq u16 | session u8 | opcode u8 | size u8 | req_opcode u8 | burst_complete u8 | pad u8 | offset u32 | data`.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::sync::Arc;

/// Max data bytes per FTP packet.
pub const FTP_DATA_LEN: usize = 239;
const HDR: usize = 12;
/// Packets sent per BurstReadFile request.
pub const BURST_PACKETS: usize = 64;
/// Concurrent sessions.
pub const MAX_SESSIONS: usize = 8;

/// FTP opcodes.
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

/// NAK error codes (first data byte of a NAK).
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

/// Decoded FTP payload.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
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
    /// Encode to the 251-byte FILE_TRANSFER_PROTOCOL payload (data truncated to 239 bytes).
    pub fn encode(&self) -> [u8; 251] {
        let mut b = [0u8; 251];
        let n = self.data.len().min(FTP_DATA_LEN);
        b[0..2].copy_from_slice(&self.seq.to_le_bytes());
        b[2] = self.session;
        b[3] = self.opcode;
        b[4] = n as u8;
        b[5] = self.req_opcode;
        b[6] = u8::from(self.burst_complete);
        b[8..12].copy_from_slice(&self.offset.to_le_bytes());
        if let (Some(dst), Some(src)) = (b.get_mut(HDR..HDR + n), self.data.get(..n)) {
            dst.copy_from_slice(src);
        }
        b
    }

    /// Decode; `None` if the buffer is short or the declared size impossible.
    pub fn decode(b: &[u8]) -> Option<FtpPayload> {
        let h = b.get(..HDR)?;
        let size = usize::from(h[4]);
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

    /// Path carried in the data field (NUL-terminated or not).
    pub fn path(&self) -> String {
        let end = self
            .data
            .iter()
            .position(|b| *b == 0)
            .unwrap_or(self.data.len());
        String::from_utf8_lossy(self.data.get(..end).unwrap_or_default()).into_owned()
    }
}

/// CRC-32 as ArduPilot's FTP computes it (`crc_crc32`: poly 0xEDB88320, initial 0, no final xor).
pub fn crc32_ap(mut crc: u32, data: &[u8]) -> u32 {
    for &b in data {
        crc ^= u32::from(b);
        for _ in 0..8 {
            let mask = (!(crc & 1)).wrapping_add(1);
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    crc
}

/// Normalise a path: strip leading/trailing '/', collapse "//", drop "?query".
pub fn normalize(path: &str) -> String {
    let p = path.split('?').next().unwrap_or("");
    p.split('/')
        .filter(|s| !s.is_empty() && *s != ".")
        .collect::<Vec<_>>()
        .join("/")
}

fn parent(path: &str) -> &str {
    path.rfind('/').map(|i| &path[..i]).unwrap_or("")
}

fn file_name(path: &str) -> &str {
    path.rfind('/').map(|i| &path[i + 1..]).unwrap_or(path)
}

/// In-memory file tree.
#[derive(Debug, Clone, Default)]
pub struct VirtualFs {
    files: BTreeMap<String, Arc<Vec<u8>>>,
    dirs: BTreeSet<String>,
}

impl VirtualFs {
    /// ArduPilot-like layout: `@PARAM`, `@SYS`, `@ROMFS`, `APM`, `APM/LOGS`, `APM/scripts`.
    pub fn ardupilot() -> Self {
        let mut fs = VirtualFs::default();
        for d in [
            "@PARAM",
            "@SYS",
            "@ROMFS",
            "@ROMFS/scripts",
            "APM",
            "APM/LOGS",
            "APM/scripts",
            "APM/TERRAIN",
        ] {
            fs.dirs.insert(d.to_string());
        }
        fs.put(
            "@SYS/uarts.txt",
            b"SERIAL0 OTG1  TX*  RX*  57600\nSERIAL1 UART2 TX   RX   57600\n".to_vec(),
        );
        fs.put(
            "@SYS/threads.txt",
            b"ThreadsV2\nmain   PRI=180 sp=0x0 STACK=4096/8192\n".to_vec(),
        );
        fs.put("@ROMFS/scripts/hello.lua", b"function update() gcs:send_text(6, 'hello from mp-sim') return update, 10000 end\nreturn update()\n".to_vec());
        fs
    }

    /// `@` trees are read-only, as on a real vehicle.
    pub fn is_protected(path: &str) -> bool {
        normalize(path).starts_with('@')
    }

    pub fn is_dir(&self, path: &str) -> bool {
        let p = normalize(path);
        p.is_empty() || self.dirs.contains(&p)
    }

    pub fn exists(&self, path: &str) -> bool {
        let p = normalize(path);
        self.files.contains_key(&p) || self.is_dir(&p)
    }

    /// Create or replace a file (parent directories are created).
    pub fn put(&mut self, path: &str, data: Vec<u8>) {
        let p = normalize(path);
        self.mkdirs(parent(&p));
        self.files.insert(p, Arc::new(data));
    }

    pub fn get(&self, path: &str) -> Option<Arc<Vec<u8>>> {
        self.files.get(&normalize(path)).cloned()
    }

    pub fn remove(&mut self, path: &str) -> bool {
        self.files.remove(&normalize(path)).is_some()
    }

    fn mkdirs(&mut self, path: &str) {
        let mut cur = String::new();
        for part in path.split('/').filter(|s| !s.is_empty()) {
            if !cur.is_empty() {
                cur.push('/');
            }
            cur.push_str(part);
            self.dirs.insert(cur.clone());
        }
    }

    /// Replace every file under `dir` with `files` (used to publish the current log list).
    pub fn sync_dir(&mut self, dir: &str, files: Vec<(String, Arc<Vec<u8>>)>) {
        let d = normalize(dir);
        self.mkdirs(&d);
        self.files.retain(|k, _| parent(k) != d);
        for (name, data) in files {
            self.files.insert(format!("{d}/{name}"), data);
        }
    }

    /// Directory entries: (name, Some(size) for files / None for directories), sorted.
    pub fn list(&self, dir: &str) -> Option<Vec<(String, Option<usize>)>> {
        let d = normalize(dir);
        if !self.is_dir(&d) {
            return None;
        }
        let mut out: Vec<(String, Option<usize>)> = self
            .dirs
            .iter()
            .filter(|x| parent(x) == d && !x.is_empty())
            .map(|x| (file_name(x).to_string(), None))
            .collect();
        out.extend(
            self.files
                .iter()
                .filter(|(k, _)| parent(k) == d)
                .map(|(k, v)| (file_name(k).to_string(), Some(v.len()))),
        );
        Some(out)
    }
}

#[derive(Debug, Clone)]
struct Session {
    path: String,
    data: Arc<Vec<u8>>,
    writable: bool,
}

/// The FTP state machine. Dynamic content (`@PARAM/param.pck`) is produced by a callback at open time.
#[derive(Debug, Default)]
pub struct FtpServer {
    pub fs: VirtualFs,
    sessions: HashMap<u8, Session>,
    last: Option<(u16, Vec<FtpPayload>)>,
}

impl FtpServer {
    pub fn new(fs: VirtualFs) -> Self {
        Self {
            fs,
            sessions: HashMap::new(),
            last: None,
        }
    }

    /// Open sessions.
    pub fn session_count(&self) -> usize {
        self.sessions.len()
    }

    fn reply(req: &FtpPayload, data: Vec<u8>) -> FtpPayload {
        FtpPayload {
            seq: req.seq.wrapping_add(1),
            session: req.session,
            opcode: op::ACK,
            req_opcode: req.opcode,
            burst_complete: false,
            offset: req.offset,
            data,
        }
    }

    fn nak(req: &FtpPayload, code: u8) -> FtpPayload {
        FtpPayload {
            seq: req.seq.wrapping_add(1),
            session: req.session,
            opcode: op::NAK,
            req_opcode: req.opcode,
            burst_complete: false,
            offset: req.offset,
            data: vec![code],
        }
    }

    fn open(
        &mut self,
        req: &FtpPayload,
        data: Arc<Vec<u8>>,
        path: String,
        writable: bool,
    ) -> FtpPayload {
        if self.sessions.len() >= MAX_SESSIONS {
            return Self::nak(req, err::NO_SESSIONS_AVAILABLE);
        }
        let id = (0..=u8::MAX)
            .find(|i| !self.sessions.contains_key(i))
            .unwrap_or(0);
        let size = u32::try_from(data.len()).unwrap_or(u32::MAX);
        self.sessions.insert(
            id,
            Session {
                path,
                data,
                writable,
            },
        );
        let mut r = Self::reply(req, size.to_le_bytes().to_vec());
        r.session = id;
        r
    }

    fn read_chunk(req: &FtpPayload, s: &Session, offset: u32, last_in_burst: bool) -> FtpPayload {
        let start = offset as usize;
        if start >= s.data.len() {
            let mut n = Self::nak(req, err::EOF);
            n.offset = offset;
            n.burst_complete = true;
            return n;
        }
        let end = (start + FTP_DATA_LEN).min(s.data.len());
        let mut r = Self::reply(req, s.data.get(start..end).unwrap_or_default().to_vec());
        r.offset = offset;
        r.burst_complete = last_in_burst || end >= s.data.len();
        r
    }

    /// Handle one request; returns the responses (several for a burst read). `param_pck(with_defaults)`
    /// builds `@PARAM/param.pck`.
    pub fn handle(
        &mut self,
        req: &FtpPayload,
        param_pck: &dyn Fn(bool) -> Vec<u8>,
    ) -> Vec<FtpPayload> {
        // retransmitted request: resend the previous reply
        if let Some((seq, resp)) = &self.last {
            if *seq == req.seq && req.opcode != op::BURST_READ_FILE && req.opcode != op::READ_FILE {
                return resp.clone();
            }
        }
        let out = self.process(req, param_pck);
        self.last = Some((req.seq, out.clone()));
        out
    }

    fn process(
        &mut self,
        req: &FtpPayload,
        param_pck: &dyn Fn(bool) -> Vec<u8>,
    ) -> Vec<FtpPayload> {
        let raw_path = req.path();
        let path = normalize(&raw_path);
        match req.opcode {
            op::NONE => vec![Self::reply(req, vec![])],
            op::TERMINATE_SESSION => {
                if self.sessions.remove(&req.session).is_some() {
                    vec![Self::reply(req, vec![])]
                } else {
                    vec![Self::nak(req, err::INVALID_SESSION)]
                }
            }
            op::RESET_SESSIONS => {
                self.sessions.clear();
                vec![Self::reply(req, vec![])]
            }
            op::LIST_DIRECTORY => match self.fs.list(&path) {
                None => vec![Self::nak(req, err::FILE_NOT_FOUND)],
                Some(entries) => {
                    let mut data = Vec::new();
                    let mut count = 0;
                    for (name, size) in entries.iter().skip(req.offset as usize) {
                        let e = match size {
                            Some(sz) => format!("F{name}\t{sz}\0"),
                            None => format!("D{name}\0"),
                        };
                        if data.len() + e.len() > FTP_DATA_LEN {
                            break;
                        }
                        data.extend_from_slice(e.as_bytes());
                        count += 1;
                    }
                    if count == 0 {
                        vec![Self::nak(req, err::EOF)]
                    } else {
                        vec![Self::reply(req, data)]
                    }
                }
            },
            op::OPEN_FILE_RO => {
                if path == "@PARAM/param.pck" {
                    let defaults = raw_path.contains("withdefaults=1");
                    let data = Arc::new(param_pck(defaults));
                    return vec![self.open(req, data, path, false)];
                }
                match self.fs.get(&path) {
                    Some(d) => vec![self.open(req, d, path, false)],
                    None => vec![Self::nak(req, err::FILE_NOT_FOUND)],
                }
            }
            op::READ_FILE => match self.sessions.get(&req.session) {
                Some(s) => vec![Self::read_chunk(req, s, req.offset, true)],
                None => vec![Self::nak(req, err::INVALID_SESSION)],
            },
            op::BURST_READ_FILE => match self.sessions.get(&req.session) {
                None => vec![Self::nak(req, err::INVALID_SESSION)],
                Some(s) => {
                    let mut out = Vec::new();
                    let mut off = req.offset;
                    for i in 0..BURST_PACKETS {
                        let mut r = Self::read_chunk(req, s, off, i + 1 == BURST_PACKETS);
                        r.seq = req.seq.wrapping_add(1 + i as u16);
                        let done = r.burst_complete;
                        off = off.saturating_add(r.data.len() as u32);
                        out.push(r);
                        if done {
                            break;
                        }
                    }
                    out
                }
            },
            op::CREATE_FILE | op::OPEN_FILE_WO => {
                if VirtualFs::is_protected(&path) || path.is_empty() {
                    return vec![Self::nak(req, err::FILE_PROTECTED)];
                }
                if !self.fs.is_dir(parent(&path)) {
                    return vec![Self::nak(req, err::FILE_NOT_FOUND)];
                }
                let data = if req.opcode == op::OPEN_FILE_WO {
                    self.fs.get(&path).unwrap_or_default()
                } else {
                    Arc::new(Vec::new())
                };
                self.fs.put(&path, (*data).clone());
                vec![self.open(req, data, path, true)]
            }
            op::WRITE_FILE => {
                let Some(s) = self.sessions.get_mut(&req.session) else {
                    return vec![Self::nak(req, err::INVALID_SESSION)];
                };
                if !s.writable {
                    return vec![Self::nak(req, err::FILE_PROTECTED)];
                }
                let off = req.offset as usize;
                let buf = Arc::make_mut(&mut s.data);
                if buf.len() < off + req.data.len() {
                    buf.resize(off + req.data.len(), 0);
                }
                if let Some(dst) = buf.get_mut(off..off + req.data.len()) {
                    dst.copy_from_slice(&req.data);
                }
                let (p, d) = (s.path.clone(), (*s.data).clone());
                self.fs.put(&p, d);
                vec![Self::reply(req, vec![])]
            }
            op::TRUNCATE_FILE => {
                if VirtualFs::is_protected(&path) {
                    return vec![Self::nak(req, err::FILE_PROTECTED)];
                }
                match self.fs.get(&path) {
                    Some(d) => {
                        let mut v = (*d).clone();
                        v.resize(req.offset as usize, 0);
                        self.fs.put(&path, v);
                        vec![Self::reply(req, vec![])]
                    }
                    None => vec![Self::nak(req, err::FILE_NOT_FOUND)],
                }
            }
            op::REMOVE_FILE => {
                if VirtualFs::is_protected(&path) {
                    vec![Self::nak(req, err::FILE_PROTECTED)]
                } else if self.fs.remove(&path) {
                    vec![Self::reply(req, vec![])]
                } else {
                    vec![Self::nak(req, err::FILE_NOT_FOUND)]
                }
            }
            op::CREATE_DIRECTORY => {
                if VirtualFs::is_protected(&path) || path.is_empty() {
                    vec![Self::nak(req, err::FILE_PROTECTED)]
                } else if self.fs.exists(&path) {
                    vec![Self::nak(req, err::FILE_EXISTS)]
                } else {
                    self.fs.mkdirs(&path);
                    vec![Self::reply(req, vec![])]
                }
            }
            op::REMOVE_DIRECTORY => {
                if VirtualFs::is_protected(&path) || path.is_empty() {
                    return vec![Self::nak(req, err::FILE_PROTECTED)];
                }
                match self.fs.list(&path) {
                    None => vec![Self::nak(req, err::FILE_NOT_FOUND)],
                    Some(e) if !e.is_empty() => vec![Self::nak(req, err::FAIL)],
                    Some(_) => {
                        self.fs.dirs.remove(&path);
                        vec![Self::reply(req, vec![])]
                    }
                }
            }
            op::RENAME => {
                let parts: Vec<String> = req
                    .data
                    .split(|b| *b == 0)
                    .filter(|s| !s.is_empty())
                    .map(|s| normalize(&String::from_utf8_lossy(s)))
                    .collect();
                let (Some(from), Some(to)) = (parts.first(), parts.get(1)) else {
                    return vec![Self::nak(req, err::INVALID_DATA_SIZE)];
                };
                if VirtualFs::is_protected(from) || VirtualFs::is_protected(to) {
                    return vec![Self::nak(req, err::FILE_PROTECTED)];
                }
                match self.fs.files.remove(from) {
                    Some(d) => {
                        self.fs.mkdirs(parent(to));
                        self.fs.files.insert(to.clone(), d);
                        vec![Self::reply(req, vec![])]
                    }
                    None => vec![Self::nak(req, err::FILE_NOT_FOUND)],
                }
            }
            op::CALC_FILE_CRC32 => {
                let data = if path == "@PARAM/param.pck" {
                    Some(Arc::new(param_pck(raw_path.contains("withdefaults=1"))))
                } else {
                    self.fs.get(&path)
                };
                match data {
                    Some(d) => {
                        let mut r = Self::reply(req, crc32_ap(0, &d).to_le_bytes().to_vec());
                        r.offset = 0;
                        vec![r]
                    }
                    None => vec![Self::nak(req, err::FILE_NOT_FOUND)],
                }
            }
            _ => vec![Self::nak(req, err::UNKNOWN_COMMAND)],
        }
    }
}

/// Build an ArduPilot `@PARAM/param.pck` blob. `params`: (name, value, type 1=i8 2=i16 3=i32 4=f32,
/// default). Names sorted by the caller are prefix-compressed as ArduPilot does.
pub fn build_param_pck(params: &[(String, f32, u8, Option<f32>)], with_defaults: bool) -> Vec<u8> {
    let mut out = Vec::new();
    let magic: u16 = if with_defaults { 0x671c } else { 0x671b };
    let n = u16::try_from(params.len()).unwrap_or(u16::MAX);
    out.extend_from_slice(&magic.to_le_bytes());
    out.extend_from_slice(&n.to_le_bytes());
    out.extend_from_slice(&n.to_le_bytes());
    let mut last: &[u8] = &[];
    let enc = |t: u8, v: f32| -> Vec<u8> {
        match t {
            1 => vec![(v.round() as i8) as u8],
            2 => (v.round() as i16).to_le_bytes().to_vec(),
            3 => (v.round() as i32).to_le_bytes().to_vec(),
            _ => v.to_le_bytes().to_vec(),
        }
    };
    for (name, v, t, def) in params {
        let nb = name.as_bytes();
        let nb = nb.get(..nb.len().min(16)).unwrap_or_default();
        let common = nb
            .iter()
            .zip(last.iter())
            .take(15)
            .take_while(|(a, b)| a == b)
            .count()
            .min(nb.len().saturating_sub(1));
        let rest = nb.get(common..).unwrap_or_default();
        let t = if (1..=4).contains(t) { *t } else { 4 };
        let def_bytes = def
            .filter(|d| with_defaults && (d - v).abs() > f32::EPSILON * v.abs().max(1.0))
            .map(|d| enc(t, d));
        out.push(t | if def_bytes.is_some() { 1 << 4 } else { 0 });
        out.push((((rest.len().max(1) - 1) as u8) << 4) | common as u8);
        out.extend_from_slice(rest);
        out.extend_from_slice(&enc(t, *v));
        if let Some(d) = def_bytes {
            out.extend_from_slice(&d);
        }
        last = nb;
    }
    out
}

/// Parse a param.pck blob back to (name, value, default) — used by tests and tools.
pub fn parse_param_pck(b: &[u8]) -> Option<Vec<(String, f32, Option<f32>)>> {
    let magic = u16::from_le_bytes([*b.first()?, *b.get(1)?]);
    if magic != 0x671b && magic != 0x671c {
        return None;
    }
    let count = usize::from(u16::from_le_bytes([*b.get(2)?, *b.get(3)?]));
    let mut i = 6;
    let mut out = Vec::with_capacity(count);
    let mut last = String::new();
    while out.len() < count {
        let tb = *b.get(i)?;
        if tb == 0 {
            i += 1; // padding
            continue;
        }
        let t = tb & 0x0f;
        let has_def = tb & 0x10 != 0;
        let nl = *b.get(i + 1)?;
        let common = usize::from(nl & 0x0f);
        let len = usize::from(nl >> 4) + 1;
        i += 2;
        let rest = std::str::from_utf8(b.get(i..i + len)?).ok()?;
        i += len;
        let name = format!("{}{}", last.get(..common)?, rest);
        let size = match t {
            1 => 1,
            2 => 2,
            3 | 4 => 4,
            _ => return None,
        };
        let dec = |s: &[u8]| -> Option<f32> {
            Some(match t {
                1 => f32::from(*s.first()? as i8),
                2 => f32::from(i16::from_le_bytes([*s.first()?, *s.get(1)?])),
                3 => i32::from_le_bytes([*s.first()?, *s.get(1)?, *s.get(2)?, *s.get(3)?]) as f32,
                _ => f32::from_le_bytes([*s.first()?, *s.get(1)?, *s.get(2)?, *s.get(3)?]),
            })
        };
        let v = dec(b.get(i..i + size)?)?;
        i += size;
        let d = if has_def {
            let d = dec(b.get(i..i + size)?)?;
            i += size;
            Some(d)
        } else {
            None
        };
        last = name.clone();
        out.push((name, v, d));
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn req(seq: u16, opcode: u8, session: u8, offset: u32, data: &[u8]) -> FtpPayload {
        FtpPayload {
            seq,
            session,
            opcode,
            offset,
            data: data.to_vec(),
            ..Default::default()
        }
    }

    fn pck(_d: bool) -> Vec<u8> {
        build_param_pck(
            &[("A".into(), 1.0, 4, None), ("AB".into(), 2.0, 2, Some(3.0))],
            true,
        )
    }

    #[test]
    fn payload_codec_and_helpers() {
        let p = FtpPayload {
            seq: 7,
            session: 2,
            opcode: op::ACK,
            req_opcode: op::READ_FILE,
            burst_complete: true,
            offset: 1234,
            data: vec![1, 2, 3],
        };
        assert_eq!(FtpPayload::decode(&p.encode()), Some(p));
        assert!(FtpPayload::decode(&[0u8; 5]).is_none());
        let mut bad = [0u8; 251];
        bad[4] = 250;
        assert!(FtpPayload::decode(&bad).is_none());
        assert_eq!(normalize("/APM//LOGS/?x=1"), "APM/LOGS");
        assert_eq!(
            normalize("@PARAM/param.pck?withdefaults=1"),
            "@PARAM/param.pck"
        );
        assert_eq!(crc32_ap(0, b""), 0);
        assert_ne!(crc32_ap(0, b"123456789"), crc32_ap(0, b"123456780"));
        assert_eq!(req(0, 0, 0, 0, b"abc\0zz").path(), "abc");
    }

    #[test]
    fn list_open_read_burst_crc() {
        let mut s = FtpServer::new(VirtualFs::ardupilot());
        let big: Vec<u8> = (0..1000u32).map(|i| (i % 251) as u8).collect();
        s.fs.put("APM/LOGS/00000001.BIN", big.clone());
        // root listing
        let r = s.handle(&req(1, op::LIST_DIRECTORY, 0, 0, b"/"), &pck);
        let text = String::from_utf8_lossy(&r[0].data).to_string();
        assert!(text.contains("D@PARAM") && text.contains("DAPM"), "{text}");
        let r = s.handle(&req(2, op::LIST_DIRECTORY, 0, 0, b"APM/LOGS"), &pck);
        assert!(String::from_utf8_lossy(&r[0].data).contains("F00000001.BIN\t1000"));
        let r = s.handle(&req(3, op::LIST_DIRECTORY, 0, 5, b"APM/LOGS"), &pck);
        assert_eq!(r[0].data, vec![err::EOF]);
        assert_eq!(
            s.handle(&req(4, op::LIST_DIRECTORY, 0, 0, b"nope"), &pck)[0].data,
            vec![err::FILE_NOT_FOUND]
        );
        // open + read
        let r = s.handle(
            &req(5, op::OPEN_FILE_RO, 0, 0, b"APM/LOGS/00000001.BIN"),
            &pck,
        );
        assert_eq!(r[0].opcode, op::ACK);
        assert_eq!(u32::from_le_bytes(r[0].data[..4].try_into().unwrap()), 1000);
        let sess = r[0].session;
        let r = s.handle(&req(6, op::READ_FILE, sess, 239, &[]), &pck);
        assert_eq!(r[0].data, big[239..478].to_vec());
        let r = s.handle(&req(7, op::READ_FILE, sess, 5000, &[]), &pck);
        assert_eq!(r[0].opcode, op::NAK);
        assert_eq!(r[0].data, vec![err::EOF]);
        // burst
        let r = s.handle(&req(8, op::BURST_READ_FILE, sess, 0, &[]), &pck);
        let got: Vec<u8> = r
            .iter()
            .filter(|p| p.opcode == op::ACK)
            .flat_map(|p| p.data.clone())
            .collect();
        assert_eq!(got, big);
        assert!(r.last().unwrap().burst_complete);
        assert_eq!(
            s.handle(&req(9, op::READ_FILE, 99, 0, &[]), &pck)[0].data,
            vec![err::INVALID_SESSION]
        );
        // crc
        let r = s.handle(
            &req(10, op::CALC_FILE_CRC32, 0, 0, b"APM/LOGS/00000001.BIN"),
            &pck,
        );
        assert_eq!(
            u32::from_le_bytes(r[0].data[..4].try_into().unwrap()),
            crc32_ap(0, &big)
        );
        // terminate
        assert_eq!(
            s.handle(&req(11, op::TERMINATE_SESSION, sess, 0, &[]), &pck)[0].opcode,
            op::ACK
        );
        assert_eq!(
            s.handle(&req(12, op::TERMINATE_SESSION, sess, 0, &[]), &pck)[0].opcode,
            op::NAK
        );
        assert_eq!(s.session_count(), 0);
        // retransmission gets identical reply
        let a = s.handle(&req(13, op::LIST_DIRECTORY, 0, 0, b"@SYS"), &pck);
        let b = s.handle(&req(13, op::LIST_DIRECTORY, 0, 0, b"@SYS"), &pck);
        assert_eq!(a, b);
        assert_eq!(
            s.handle(&req(14, 77, 0, 0, &[]), &pck)[0].data,
            vec![err::UNKNOWN_COMMAND]
        );
        assert_eq!(
            s.handle(&req(15, op::NONE, 0, 0, &[]), &pck)[0].opcode,
            op::ACK
        );
    }

    #[test]
    fn param_pck_via_ftp_roundtrips() {
        let mut s = FtpServer::new(VirtualFs::ardupilot());
        let r = s.handle(
            &req(
                1,
                op::OPEN_FILE_RO,
                0,
                0,
                b"@PARAM/param.pck?withdefaults=1",
            ),
            &pck,
        );
        let sess = r[0].session;
        let r = s.handle(&req(2, op::BURST_READ_FILE, sess, 0, &[]), &pck);
        let blob: Vec<u8> = r
            .iter()
            .filter(|p| p.opcode == op::ACK)
            .flat_map(|p| p.data.clone())
            .collect();
        let parsed = parse_param_pck(&blob).unwrap();
        assert_eq!(
            parsed,
            vec![("A".into(), 1.0, None), ("AB".into(), 2.0, Some(3.0))]
        );
        let r = s.handle(
            &req(
                3,
                op::CALC_FILE_CRC32,
                0,
                0,
                b"@PARAM/param.pck?withdefaults=1",
            ),
            &pck,
        );
        assert_eq!(r[0].opcode, op::ACK);
        assert!(parse_param_pck(&[1, 2, 3]).is_none());
        let all = build_param_pck(
            &[
                ("X".into(), -3.0, 1, None),
                ("XY".into(), 70000.0, 3, None),
                ("XYZ".into(), 1.5, 9, None),
            ],
            false,
        );
        assert_eq!(parse_param_pck(&all).unwrap()[1].1, 70000.0);
        s.handle(&req(4, op::RESET_SESSIONS, 0, 0, &[]), &pck);
        assert_eq!(s.session_count(), 0);
    }

    #[test]
    fn write_rename_remove_dirs_and_protection() {
        let mut s = FtpServer::new(VirtualFs::ardupilot());
        let r = s.handle(
            &req(1, op::CREATE_FILE, 0, 0, b"APM/scripts/test.lua"),
            &pck,
        );
        let sess = r[0].session;
        assert_eq!(
            s.handle(&req(2, op::WRITE_FILE, sess, 0, b"print(1)"), &pck)[0].opcode,
            op::ACK
        );
        assert_eq!(
            s.handle(&req(3, op::WRITE_FILE, sess, 8, b"\nprint(2)"), &pck)[0].opcode,
            op::ACK
        );
        assert_eq!(
            s.fs.get("APM/scripts/test.lua").unwrap().as_slice(),
            b"print(1)\nprint(2)"
        );
        s.handle(&req(4, op::TERMINATE_SESSION, sess, 0, &[]), &pck);
        // open write-only keeps content; truncate
        let r = s.handle(
            &req(5, op::OPEN_FILE_WO, 0, 0, b"APM/scripts/test.lua"),
            &pck,
        );
        assert_eq!(u32::from_le_bytes(r[0].data[..4].try_into().unwrap()), 17);
        assert_eq!(
            s.handle(
                &req(6, op::TRUNCATE_FILE, 0, 5, b"APM/scripts/test.lua"),
                &pck
            )[0]
            .opcode,
            op::ACK
        );
        assert_eq!(s.fs.get("APM/scripts/test.lua").unwrap().len(), 5);
        assert_eq!(
            s.handle(&req(7, op::TRUNCATE_FILE, 0, 5, b"APM/none"), &pck)[0].data,
            vec![err::FILE_NOT_FOUND]
        );
        // rename
        assert_eq!(
            s.handle(
                &req(
                    8,
                    op::RENAME,
                    0,
                    0,
                    b"APM/scripts/test.lua\0APM/scripts/b.lua"
                ),
                &pck
            )[0]
            .opcode,
            op::ACK
        );
        assert!(s.fs.get("APM/scripts/b.lua").is_some());
        assert_eq!(
            s.handle(&req(9, op::RENAME, 0, 0, b"APM/x\0APM/y"), &pck)[0].data,
            vec![err::FILE_NOT_FOUND]
        );
        assert_eq!(
            s.handle(&req(10, op::RENAME, 0, 0, b"only"), &pck)[0].data,
            vec![err::INVALID_DATA_SIZE]
        );
        // dirs
        assert_eq!(
            s.handle(&req(11, op::CREATE_DIRECTORY, 0, 0, b"APM/new"), &pck)[0].opcode,
            op::ACK
        );
        assert_eq!(
            s.handle(&req(12, op::CREATE_DIRECTORY, 0, 0, b"APM/new"), &pck)[0].data,
            vec![err::FILE_EXISTS]
        );
        assert_eq!(
            s.handle(&req(13, op::REMOVE_DIRECTORY, 0, 0, b"APM/scripts"), &pck)[0].data,
            vec![err::FAIL]
        );
        assert_eq!(
            s.handle(&req(14, op::REMOVE_DIRECTORY, 0, 0, b"APM/new"), &pck)[0].opcode,
            op::ACK
        );
        assert_eq!(
            s.handle(&req(15, op::REMOVE_DIRECTORY, 0, 0, b"APM/new"), &pck)[0].data,
            vec![err::FILE_NOT_FOUND]
        );
        // remove
        assert_eq!(
            s.handle(&req(16, op::REMOVE_FILE, 0, 0, b"APM/scripts/b.lua"), &pck)[0].opcode,
            op::ACK
        );
        assert_eq!(
            s.handle(&req(17, op::REMOVE_FILE, 0, 0, b"APM/scripts/b.lua"), &pck)[0].data,
            vec![err::FILE_NOT_FOUND]
        );
        // protection
        for (i, o) in [
            op::CREATE_FILE,
            op::REMOVE_FILE,
            op::CREATE_DIRECTORY,
            op::REMOVE_DIRECTORY,
            op::TRUNCATE_FILE,
        ]
        .into_iter()
        .enumerate()
        {
            assert_eq!(
                s.handle(&req(20 + i as u16, o, 0, 0, b"@SYS/uarts.txt"), &pck)[0].data,
                vec![err::FILE_PROTECTED],
                "op {o}"
            );
        }
        assert_eq!(
            s.handle(&req(30, op::RENAME, 0, 0, b"@SYS/uarts.txt\0APM/u"), &pck)[0].data,
            vec![err::FILE_PROTECTED]
        );
        assert_eq!(
            s.handle(&req(31, op::CREATE_FILE, 0, 0, b"NODIR/x"), &pck)[0].data,
            vec![err::FILE_NOT_FOUND]
        );
        let r = s.handle(&req(32, op::OPEN_FILE_RO, 0, 0, b"@SYS/uarts.txt"), &pck);
        assert_eq!(
            s.handle(&req(33, op::WRITE_FILE, r[0].session, 0, b"x"), &pck)[0].data,
            vec![err::FILE_PROTECTED]
        );
        assert_eq!(
            s.handle(&req(34, op::WRITE_FILE, 200, 0, b"x"), &pck)[0].data,
            vec![err::INVALID_SESSION]
        );
        // session exhaustion
        for i in 0..MAX_SESSIONS as u16 {
            s.handle(
                &req(40 + i, op::OPEN_FILE_RO, 0, 0, b"@SYS/threads.txt"),
                &pck,
            );
        }
        assert_eq!(
            s.handle(&req(60, op::OPEN_FILE_RO, 0, 0, b"@SYS/threads.txt"), &pck)[0].data,
            vec![err::NO_SESSIONS_AVAILABLE]
        );
        assert_eq!(
            s.handle(&req(61, op::OPEN_FILE_RO, 0, 0, b"missing"), &pck)[0].data,
            vec![err::FILE_NOT_FOUND]
        );
        // sync_dir replaces the listing
        s.fs.sync_dir("APM/LOGS", vec![("1.BIN".into(), Arc::new(vec![1, 2]))]);
        assert_eq!(
            s.fs.list("APM/LOGS").unwrap(),
            vec![("1.BIN".to_string(), Some(2))]
        );
        assert!(VirtualFs::is_protected("/@ROMFS/x"));
        assert!(s.fs.exists("APM") && !s.fs.exists("zzz"));
    }
}
