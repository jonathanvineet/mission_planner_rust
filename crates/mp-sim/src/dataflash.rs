//! ArduPilot DataFlash (`.bin`) log writer and a small reader, plus the flight recorder that turns the
//! simulated flight into logs served over LOG_REQUEST_* and MAVLink FTP (`APM/LOGS`).
//!
//! Format: every message is `0xA3 0x95 <type> <payload>`; type 128 (`FMT`) messages describe the others
//! (`Type B, Length B, Name n, Format N, Columns Z`). Payloads are little-endian packed per the format
//! characters below.

use std::collections::HashMap;

/// Message header bytes.
pub const HEAD1: u8 = 0xA3;
pub const HEAD2: u8 = 0x95;
/// FMT message type id.
pub const FMT_ID: u8 = 128;

/// A field value.
#[derive(Debug, Clone, PartialEq)]
pub enum Value {
    Int(i64),
    Float(f64),
    Str(String),
}

impl Value {
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Value::Int(i) => Some(*i as f64),
            Value::Float(f) => Some(*f),
            Value::Str(_) => None,
        }
    }
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Value::Str(s) => Some(s),
            _ => None,
        }
    }
}

/// Byte size of one format character (None = unsupported).
pub fn field_size(c: char) -> Option<usize> {
    Some(match c {
        'b' | 'B' | 'M' => 1,
        'h' | 'H' | 'c' | 'C' => 2,
        'i' | 'I' | 'e' | 'E' | 'L' | 'f' | 'n' => 4,
        'q' | 'Q' | 'd' => 8,
        'N' => 16,
        'Z' => 64,
        'a' => 64,
        _ => return None,
    })
}

fn encode_field(out: &mut Vec<u8>, c: char, v: &Value) {
    let i = match v {
        Value::Int(i) => *i,
        Value::Float(f) => f.round() as i64,
        Value::Str(_) => 0,
    };
    let f = v.as_f64().unwrap_or(0.0);
    let text = |out: &mut Vec<u8>, n: usize| {
        let s = v.as_str().unwrap_or("");
        let mut b: Vec<u8> = s.bytes().take(n).collect();
        b.resize(n, 0);
        out.extend_from_slice(&b);
    };
    match c {
        'b' => out.push(i.clamp(-128, 127) as i8 as u8),
        'B' | 'M' => out.push(i.clamp(0, 255) as u8),
        'h' => {
            out.extend_from_slice(&(i.clamp(i16::MIN.into(), i16::MAX.into()) as i16).to_le_bytes())
        }
        'H' => out.extend_from_slice(&(i.clamp(0, u16::MAX.into()) as u16).to_le_bytes()),
        'c' => out.extend_from_slice(
            &((f * 100.0).round().clamp(-32768.0, 32767.0) as i16).to_le_bytes(),
        ),
        'C' => {
            out.extend_from_slice(&((f * 100.0).round().clamp(0.0, 65535.0) as u16).to_le_bytes())
        }
        'i' | 'L' => {
            out.extend_from_slice(&(i.clamp(i32::MIN.into(), i32::MAX.into()) as i32).to_le_bytes())
        }
        'I' => out.extend_from_slice(&(i.clamp(0, u32::MAX.into()) as u32).to_le_bytes()),
        'e' => out.extend_from_slice(&((f * 100.0).round() as i32).to_le_bytes()),
        'E' => out.extend_from_slice(&((f * 100.0).round().max(0.0) as u32).to_le_bytes()),
        'f' => out.extend_from_slice(&(f as f32).to_le_bytes()),
        'd' => out.extend_from_slice(&f.to_le_bytes()),
        'q' => out.extend_from_slice(&i.to_le_bytes()),
        'Q' => out.extend_from_slice(&(i.max(0) as u64).to_le_bytes()),
        'n' => text(out, 4),
        'N' => text(out, 16),
        'Z' => text(out, 64),
        _ => text(out, field_size(c).unwrap_or(0)),
    }
}

fn decode_field(b: &[u8], c: char) -> Option<Value> {
    let a2 = || -> Option<[u8; 2]> { b.get(..2)?.try_into().ok() };
    let a4 = || -> Option<[u8; 4]> { b.get(..4)?.try_into().ok() };
    let a8 = || -> Option<[u8; 8]> { b.get(..8)?.try_into().ok() };
    let text = |n: usize| -> Option<Value> {
        let s = b.get(..n)?;
        let end = s.iter().position(|x| *x == 0).unwrap_or(n);
        Some(Value::Str(
            String::from_utf8_lossy(s.get(..end)?).into_owned(),
        ))
    };
    Some(match c {
        'b' => Value::Int(i64::from(*b.first()? as i8)),
        'B' | 'M' => Value::Int(i64::from(*b.first()?)),
        'h' => Value::Int(i64::from(i16::from_le_bytes(a2()?))),
        'H' => Value::Int(i64::from(u16::from_le_bytes(a2()?))),
        'c' => Value::Float(f64::from(i16::from_le_bytes(a2()?)) / 100.0),
        'C' => Value::Float(f64::from(u16::from_le_bytes(a2()?)) / 100.0),
        'i' | 'L' => Value::Int(i64::from(i32::from_le_bytes(a4()?))),
        'I' => Value::Int(i64::from(u32::from_le_bytes(a4()?))),
        'e' => Value::Float(f64::from(i32::from_le_bytes(a4()?)) / 100.0),
        'E' => Value::Float(f64::from(u32::from_le_bytes(a4()?)) / 100.0),
        'f' => Value::Float(f64::from(f32::from_le_bytes(a4()?))),
        'd' => Value::Float(f64::from_le_bytes(a8()?)),
        'q' => Value::Int(i64::from_le_bytes(a8()?)),
        'Q' => Value::Int(u64::from_le_bytes(a8()?) as i64),
        'n' => text(4)?,
        'N' => text(16)?,
        'Z' => text(64)?,
        _ => return None,
    })
}

/// A message format.
#[derive(Debug, Clone, PartialEq)]
pub struct Format {
    pub id: u8,
    pub name: String,
    pub format: String,
    pub columns: Vec<String>,
}

impl Format {
    /// Total message length including the 3-byte header.
    pub fn length(&self) -> usize {
        3 + self
            .format
            .chars()
            .map(|c| field_size(c).unwrap_or(0))
            .sum::<usize>()
    }
}

/// Streaming DataFlash writer.
#[derive(Debug, Clone, Default)]
pub struct Writer {
    buf: Vec<u8>,
    formats: HashMap<String, Format>,
    next_id: u8,
}

impl Writer {
    pub fn new() -> Self {
        let mut w = Writer {
            buf: Vec::new(),
            formats: HashMap::new(),
            next_id: 129,
        };
        let fmt = Format {
            id: FMT_ID,
            name: "FMT".into(),
            format: "BBnNZ".into(),
            columns: ["Type", "Length", "Name", "Format", "Columns"]
                .map(String::from)
                .to_vec(),
        };
        w.emit_fmt(&fmt);
        w.formats.insert("FMT".into(), fmt);
        w
    }

    fn emit_fmt(&mut self, f: &Format) {
        let vals = [
            Value::Int(i64::from(f.id)),
            Value::Int(f.length() as i64),
            Value::Str(f.name.clone()),
            Value::Str(f.format.clone()),
            Value::Str(f.columns.join(",")),
        ];
        self.buf.extend_from_slice(&[HEAD1, HEAD2, FMT_ID]);
        for (c, v) in "BBnNZ".chars().zip(vals.iter()) {
            encode_field(&mut self.buf, c, v);
        }
    }

    /// Declare a message type. Returns false if the format string has unsupported characters or more
    /// than 16 fields, the name exceeds 4 characters, the column count does not match, or ids are
    /// exhausted.
    pub fn define(&mut self, name: &str, format: &str, columns: &[&str]) -> bool {
        if self.formats.contains_key(name) {
            return true;
        }
        let n = format.chars().count();
        if n > 16
            || columns.join(",").len() > 64
            || name.len() > 4
            || format.chars().any(|c| field_size(c).is_none())
            || n != columns.len()
            || self.next_id == u8::MAX
        {
            return false;
        }
        let f = Format {
            id: self.next_id,
            name: name.into(),
            format: format.into(),
            columns: columns.iter().map(|s| s.to_string()).collect(),
        };
        self.next_id += 1;
        self.emit_fmt(&f);
        self.formats.insert(name.into(), f);
        true
    }

    /// Write one message; ignored (false) if the type is undefined or the value count is wrong.
    pub fn write(&mut self, name: &str, values: &[Value]) -> bool {
        let Some(f) = self.formats.get(name) else {
            return false;
        };
        if f.format.chars().count() != values.len() {
            return false;
        }
        self.buf.extend_from_slice(&[HEAD1, HEAD2, f.id]);
        for (c, v) in f.format.chars().zip(values) {
            encode_field(&mut self.buf, c, v);
        }
        true
    }

    pub fn len(&self) -> usize {
        self.buf.len()
    }

    pub fn is_empty(&self) -> bool {
        self.buf.is_empty()
    }

    pub fn bytes(&self) -> &[u8] {
        &self.buf
    }

    pub fn finish(self) -> Vec<u8> {
        self.buf
    }
}

/// A decoded message.
#[derive(Debug, Clone, PartialEq)]
pub struct Message {
    pub name: String,
    pub fields: Vec<(String, Value)>,
}

impl Message {
    pub fn get(&self, col: &str) -> Option<&Value> {
        self.fields.iter().find(|(c, _)| c == col).map(|(_, v)| v)
    }
}

/// Parse a DataFlash log, resynchronising on garbage. Unknown types are skipped.
pub fn parse(data: &[u8]) -> Vec<Message> {
    let mut formats: HashMap<u8, Format> = HashMap::new();
    formats.insert(
        FMT_ID,
        Format {
            id: FMT_ID,
            name: "FMT".into(),
            format: "BBnNZ".into(),
            columns: ["Type", "Length", "Name", "Format", "Columns"]
                .map(String::from)
                .to_vec(),
        },
    );
    let mut out = Vec::new();
    let mut i = 0;
    while i + 3 <= data.len() {
        if data[i] != HEAD1 || data[i + 1] != HEAD2 {
            i += 1;
            continue;
        }
        let Some(f) = formats.get(&data[i + 2]).cloned() else {
            i += 1;
            continue;
        };
        let len = f.length();
        let Some(body) = data.get(i + 3..i + len) else {
            break;
        };
        let mut off = 0;
        let mut fields = Vec::new();
        for (c, col) in f.format.chars().zip(&f.columns) {
            let sz = field_size(c).unwrap_or(0);
            if let Some(v) = body.get(off..).and_then(|b| decode_field(b, c)) {
                fields.push((col.clone(), v));
            }
            off += sz;
        }
        if f.id == FMT_ID {
            let gi = |k: usize| fields.get(k).and_then(|(_, v)| v.as_f64()).unwrap_or(0.0) as u8;
            let gs = |k: usize| {
                fields
                    .get(k)
                    .and_then(|(_, v)| v.as_str())
                    .unwrap_or("")
                    .to_string()
            };
            let cols = gs(4);
            formats.insert(
                gi(0),
                Format {
                    id: gi(0),
                    name: gs(2),
                    format: gs(3),
                    columns: cols
                        .split(',')
                        .filter(|s| !s.is_empty())
                        .map(String::from)
                        .collect(),
                },
            );
        }
        out.push(Message {
            name: f.name.clone(),
            fields,
        });
        i += len;
    }
    out
}

/// Records the simulated flight while armed (like `LOG_DISARMED = 0`) and keeps finished logs.
#[derive(Debug, Clone, Default)]
pub struct FlightRecorder {
    current: Option<Writer>,
    logs: Vec<std::sync::Arc<Vec<u8>>>,
    /// Log start times (s, sim clock) for LOG_ENTRY.time_utc.
    starts: Vec<f64>,
    next_sample: f64,
    last_mode: Option<u8>,
    /// Sample rate (Hz).
    pub rate_hz: f64,
    /// Maximum logs kept (oldest dropped).
    pub max_logs: usize,
}

/// One recorder sample.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Sample {
    pub t: f64,
    pub roll: f64,
    pub pitch: f64,
    pub yaw: f64,
    pub des_roll: f64,
    pub des_pitch: f64,
    pub des_yaw: f64,
    pub lat: f64,
    pub lon: f64,
    pub alt: f64,
    pub rel_alt: f64,
    pub gps_fix: u8,
    pub gps_sats: u8,
    pub gps_hdop: f64,
    pub gps_lat: f64,
    pub gps_lon: f64,
    pub gps_alt: f64,
    pub gps_spd: f64,
    pub volt: f64,
    pub curr: f64,
    pub curr_tot: f64,
    pub ekf_vel_var: f64,
    pub ekf_pos_var: f64,
    pub ekf_hgt_var: f64,
    pub ekf_mag_var: f64,
    pub source_set: u8,
    pub throttle: f64,
    pub vio: Option<([f64; 3], i8)>,
    pub rcou: [u16; 8],
    pub mode: u8,
    pub mode_name: String,
}

impl FlightRecorder {
    pub fn new() -> Self {
        Self {
            rate_hz: 10.0,
            max_logs: 20,
            ..Default::default()
        }
    }

    pub fn recording(&self) -> bool {
        self.current.is_some()
    }

    /// Finished logs, oldest first (LOG id = index + 1).
    pub fn logs(&self) -> &[std::sync::Arc<Vec<u8>>] {
        &self.logs
    }

    /// Start time (s) of log `id` (1-based).
    pub fn start_time(&self, id: usize) -> Option<f64> {
        self.starts.get(id.checked_sub(1)?).copied()
    }

    /// Begin a log with a parameter snapshot.
    pub fn start(&mut self, t: f64, params: &[(String, f32)], vehicle: &str) {
        let mut w = Writer::new();
        w.define("PARM", "QNf", &["TimeUS", "Name", "Value"]);
        w.define("MSG", "QZ", &["TimeUS", "Message"]);
        w.define("MODE", "QMBB", &["TimeUS", "Mode", "ModeNum", "Rsn"]);
        w.define(
            "ATT",
            "Qffffff",
            &[
                "TimeUS", "DesRoll", "Roll", "DesPitch", "Pitch", "DesYaw", "Yaw",
            ],
        );
        w.define(
            "GPS",
            "QBBfLLff",
            &[
                "TimeUS", "Status", "NSats", "HDop", "Lat", "Lng", "Alt", "Spd",
            ],
        );
        w.define(
            "POS",
            "QLLff",
            &["TimeUS", "Lat", "Lng", "Alt", "RelHomeAlt"],
        );
        w.define("BAT", "Qfff", &["TimeUS", "Volt", "Curr", "CurrTot"]);
        w.define("XKF4", "QffffB", &["TimeUS", "SV", "SP", "SH", "SM", "SS"]);
        w.define("CTUN", "Qff", &["TimeUS", "ThO", "Alt"]);
        w.define("VISO", "QfffB", &["TimeUS", "PX", "PY", "PZ", "Qual"]);
        w.define(
            "RCOU",
            "QHHHHHHHH",
            &["TimeUS", "C1", "C2", "C3", "C4", "C5", "C6", "C7", "C8"],
        );
        let us = |t: f64| Value::Int((t * 1e6) as i64);
        w.write("MSG", &[us(t), Value::Str(format!("mp-sim {vehicle}"))]);
        for (n, v) in params {
            w.write(
                "PARM",
                &[us(t), Value::Str(n.clone()), Value::Float(f64::from(*v))],
            );
        }
        self.current = Some(w);
        self.starts.push(t);
        self.next_sample = t;
        self.last_mode = None;
    }

    /// Record a status text.
    pub fn message(&mut self, t: f64, text: &str) {
        if let Some(w) = self.current.as_mut() {
            w.write(
                "MSG",
                &[Value::Int((t * 1e6) as i64), Value::Str(text.into())],
            );
        }
    }

    /// Record a sample if one is due.
    pub fn sample(&mut self, s: &Sample) {
        let Some(w) = self.current.as_mut() else {
            return;
        };
        if s.t + 1e-9 < self.next_sample {
            return;
        }
        self.next_sample = s.t + 1.0 / self.rate_hz.max(0.1);
        let us = Value::Int((s.t * 1e6) as i64);
        let f = Value::Float;
        if self.last_mode != Some(s.mode) {
            self.last_mode = Some(s.mode);
            w.write(
                "MODE",
                &[
                    us.clone(),
                    Value::Int(i64::from(s.mode)),
                    Value::Int(i64::from(s.mode)),
                    Value::Int(0),
                ],
            );
            w.write(
                "MSG",
                &[us.clone(), Value::Str(format!("Mode {}", s.mode_name))],
            );
        }
        w.write(
            "ATT",
            &[
                us.clone(),
                f(s.des_roll),
                f(s.roll),
                f(s.des_pitch),
                f(s.pitch),
                f(s.des_yaw),
                f(s.yaw),
            ],
        );
        w.write(
            "GPS",
            &[
                us.clone(),
                Value::Int(i64::from(s.gps_fix)),
                Value::Int(i64::from(s.gps_sats)),
                f(s.gps_hdop),
                Value::Int(crate::geo::deg_to_e7(s.gps_lat).into()),
                Value::Int(crate::geo::deg_to_e7(s.gps_lon).into()),
                f(s.gps_alt),
                f(s.gps_spd),
            ],
        );
        w.write(
            "POS",
            &[
                us.clone(),
                Value::Int(crate::geo::deg_to_e7(s.lat).into()),
                Value::Int(crate::geo::deg_to_e7(s.lon).into()),
                f(s.alt),
                f(s.rel_alt),
            ],
        );
        w.write("BAT", &[us.clone(), f(s.volt), f(s.curr), f(s.curr_tot)]);
        w.write(
            "XKF4",
            &[
                us.clone(),
                f(s.ekf_vel_var),
                f(s.ekf_pos_var),
                f(s.ekf_hgt_var),
                f(s.ekf_mag_var),
                Value::Int(i64::from(s.source_set)),
            ],
        );
        w.write("CTUN", &[us.clone(), f(s.throttle), f(s.rel_alt)]);
        if let Some((p, q)) = s.vio {
            w.write(
                "VISO",
                &[
                    us.clone(),
                    f(p[0]),
                    f(p[1]),
                    f(p[2]),
                    Value::Int(i64::from(q.max(0))),
                ],
            );
        }
        let mut rc = vec![us];
        rc.extend(s.rcou.iter().map(|c| Value::Int(i64::from(*c))));
        w.write("RCOU", &rc);
    }

    /// Close the current log (on disarm).
    pub fn stop(&mut self) {
        if let Some(w) = self.current.take() {
            self.logs.push(std::sync::Arc::new(w.finish()));
            if self.logs.len() > self.max_logs.max(1) {
                self.logs.remove(0);
                self.starts.remove(0);
            }
        }
    }

    /// LOG_ERASE.
    pub fn erase(&mut self) {
        self.logs.clear();
        let active = self.current.is_some();
        let last = self.starts.last().copied();
        self.starts.clear();
        if active {
            self.starts.extend(last);
        }
    }

    /// The log being written (bytes so far).
    pub fn current_bytes(&self) -> Option<&[u8]> {
        self.current.as_ref().map(Writer::bytes)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn writer_roundtrip_all_types() {
        let mut w = Writer::new();
        assert!(w.define(
            "TST",
            "bBhHiIqQfdnNZcCe",
            &[
                "b", "B", "h", "H", "i", "I", "q", "Q", "f", "d", "n", "N", "Z", "c", "C", "e"
            ]
        ));
        assert!(w.define("TS2", "ELM", &["E", "L", "M"]));
        assert!(!w.define("LONG", "BBBBBBBBBBBBBBBBB", &["a"; 17]));
        assert!(!w.define("TOOLONG", "B", &["a"]));
        assert!(w.define("TST", "B", &["x"])); // already defined
        assert!(!w.define("BAD", "X", &["x"]));
        assert!(!w.define("BAD", "BB", &["x"]));
        let vals = vec![
            Value::Int(-5),
            Value::Int(200),
            Value::Int(-30000),
            Value::Int(60000),
            Value::Int(-7),
            Value::Int(4_000_000_000),
            Value::Int(-1),
            Value::Int(123_456_789_012),
            Value::Float(1.5),
            Value::Float(2.25),
            Value::Str("ABCD".into()),
            Value::Str("sixteen".into()),
            Value::Str("a long message".into()),
            Value::Float(12.34),
            Value::Float(56.78),
            Value::Float(-1234.5),
        ];
        let vals2 = vec![Value::Float(99.5), Value::Int(-353632610), Value::Int(5)];
        assert!(w.write("TST", &vals));
        assert!(w.write("TS2", &vals2));
        assert!(!w.write("TST", &vals[..3]));
        assert!(!w.write("NOPE", &vals));
        assert!(!w.is_empty() && w.len() == w.bytes().len());
        let mut data = vec![0u8, 1, 2]; // leading garbage
        data.extend(w.finish());
        let msgs = parse(&data);
        let t = msgs.iter().find(|m| m.name == "TST").unwrap();
        assert_eq!(t.fields.len(), 16);
        let t2 = msgs.iter().find(|m| m.name == "TS2").unwrap();
        for ((col, got), want) in t
            .fields
            .iter()
            .zip(&vals)
            .chain(t2.fields.iter().zip(&vals2))
        {
            match (got, want) {
                (Value::Float(a), w) => assert!(
                    (a - w.as_f64().unwrap()).abs() < 0.01,
                    "{col}: {a} vs {w:?}"
                ),
                (a, b) => assert_eq!(a, b, "{col}"),
            }
        }
        assert_eq!(t.get("N").unwrap().as_str(), Some("sixteen"));
        assert!(t.get("zz").is_none());
        assert!(msgs.iter().filter(|m| m.name == "FMT").count() >= 2);
        assert_eq!(field_size('?'), None);
        // truncated log does not panic
        let _ = parse(&data[..data.len() - 5]);
    }

    #[test]
    fn recorder_produces_logs() {
        let mut r = FlightRecorder::new();
        assert!(!r.recording());
        r.sample(&Sample::default()); // ignored: not recording
        r.start(1.0, &[("SYSID_THISMAV".into(), 1.0)], "Copter");
        assert!(r.recording() && r.current_bytes().is_some());
        for i in 0..50 {
            let s = Sample {
                t: 1.0 + f64::from(i) * 0.05,
                mode: if i < 25 { 4 } else { 9 },
                mode_name: "GUIDED".into(),
                vio: Some(([1.0, 2.0, 3.0], 90)),
                lat: -35.0,
                lon: 149.0,
                ..Default::default()
            };
            r.sample(&s);
        }
        r.message(3.0, "hello");
        r.stop();
        assert_eq!(r.logs().len(), 1);
        assert_eq!(r.start_time(1), Some(1.0));
        assert_eq!(r.start_time(0), None);
        let msgs = parse(&r.logs()[0]);
        let att = msgs.iter().filter(|m| m.name == "ATT").count();
        assert!((24..=26).contains(&att), "{att}");
        assert_eq!(msgs.iter().filter(|m| m.name == "MODE").count(), 2);
        assert!(
            msgs.iter().any(|m| m.name == "PARM"
                && m.get("Name").and_then(Value::as_str) == Some("SYSID_THISMAV"))
        );
        assert!(
            msgs.iter()
                .any(|m| m.name == "MSG"
                    && m.get("Message").and_then(Value::as_str) == Some("hello"))
        );
        let pos = msgs.iter().find(|m| m.name == "POS").unwrap();
        assert_eq!(pos.get("Lat").unwrap().as_f64(), Some(-350000000.0));
        assert!(msgs.iter().any(|m| m.name == "VISO"));
        // rotation of old logs and erase
        r.max_logs = 2;
        for k in 0..3 {
            r.start(10.0 + f64::from(k), &[], "Copter");
            r.stop();
        }
        assert_eq!(r.logs().len(), 2);
        r.start(20.0, &[], "Copter");
        r.erase();
        assert!(r.logs().is_empty());
        assert_eq!(r.start_time(1), Some(20.0));
    }
}
