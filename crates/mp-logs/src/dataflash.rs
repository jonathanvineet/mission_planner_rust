//! ArduPilot DataFlash logs: binary `.bin` and text `.log`.
//!
//! Binary records are `0xA3 0x95 <type>` followed by the payload described by the matching `FMT` record.
//! `FMTU` (units/multipliers per column), `UNIT` and `MULT` are applied to the formats after parsing.
//! Parsing never panics: unknown types and corrupt regions are skipped byte by byte until the next header.

use std::collections::HashMap;
use std::rc::Rc;

use crate::data::{LogData, LogFormat, LogKind, Value};

pub const HEAD1: u8 = 0xA3;
pub const HEAD2: u8 = 0x95;
pub const FMT_TYPE: u8 = 128;
const FMT_LEN: usize = 89;

/// Size in bytes of a DataFlash format character, None if unknown.
pub fn field_size(c: char) -> Option<usize> {
    Some(match c {
        'a' => 64,
        'b' | 'B' | 'M' => 1,
        'h' | 'H' | 'c' | 'C' => 2,
        'i' | 'I' | 'e' | 'E' | 'L' | 'f' | 'n' => 4,
        'd' | 'q' | 'Q' => 8,
        'N' => 16,
        'Z' => 64,
        _ => return None,
    })
}

/// Payload size of a whole format string, None if it contains unknown characters.
pub fn format_size(format: &str) -> Option<usize> {
    format.chars().map(field_size).sum()
}

fn cstr(b: &[u8]) -> String {
    let end = b.iter().position(|x| *x == 0).unwrap_or(b.len());
    String::from_utf8_lossy(b.get(..end).unwrap_or(&[]))
        .trim_end()
        .to_string()
}

fn arr<const N: usize>(b: &[u8]) -> Option<[u8; N]> {
    b.get(..N)?.try_into().ok()
}

/// Decode one field; `b` must start at the field. Returns None if `b` is too short or `c` unknown.
pub fn decode_field(c: char, b: &[u8]) -> Option<Value> {
    Some(match c {
        'b' => Value::Num(f64::from(i8::from_le_bytes(arr(b)?))),
        'B' | 'M' => Value::Num(f64::from(*b.first()?)),
        'h' => Value::Num(f64::from(i16::from_le_bytes(arr(b)?))),
        'H' => Value::Num(f64::from(u16::from_le_bytes(arr(b)?))),
        'c' => Value::Num(f64::from(i16::from_le_bytes(arr(b)?)) / 100.0),
        'C' => Value::Num(f64::from(u16::from_le_bytes(arr(b)?)) / 100.0),
        'i' => Value::Num(f64::from(i32::from_le_bytes(arr(b)?))),
        'I' => Value::Num(f64::from(u32::from_le_bytes(arr(b)?))),
        'e' => Value::Num(f64::from(i32::from_le_bytes(arr(b)?)) / 100.0),
        'E' => Value::Num(f64::from(u32::from_le_bytes(arr(b)?)) / 100.0),
        'L' => Value::Num(f64::from(i32::from_le_bytes(arr(b)?)) * 1e-7),
        'f' => Value::Num(f64::from(f32::from_le_bytes(arr(b)?))),
        'd' => Value::Num(f64::from_le_bytes(arr(b)?)),
        'q' => Value::Num(i64::from_le_bytes(arr(b)?) as f64),
        'Q' => Value::Num(u64::from_le_bytes(arr(b)?) as f64),
        'n' => Value::Text(cstr(b.get(..4)?)),
        'N' => Value::Text(cstr(b.get(..16)?)),
        'Z' => Value::Text(cstr(b.get(..64)?)),
        'a' => {
            let s = b.get(..64)?;
            Value::Array(
                s.chunks_exact(2)
                    .map(|c| f64::from(i16::from_le_bytes([c[0], c[1]])))
                    .collect(),
            )
        }
        _ => return None,
    })
}

/// Encode one field (inverse of [`decode_field`]); used by [`DfWriter`].
pub fn encode_field(c: char, v: &Value, out: &mut Vec<u8>) {
    let n = v.as_f64().unwrap_or(0.0);
    let text = |len: usize, out: &mut Vec<u8>| {
        let s = match v {
            Value::Text(s) => s.as_bytes(),
            _ => &[],
        };
        for i in 0..len {
            out.push(s.get(i).copied().unwrap_or(0));
        }
    };
    match c {
        'b' => out.extend_from_slice(&(n as i8).to_le_bytes()),
        'B' | 'M' => out.push(n as u8),
        'h' => out.extend_from_slice(&(n as i16).to_le_bytes()),
        'H' => out.extend_from_slice(&(n as u16).to_le_bytes()),
        'c' => out.extend_from_slice(&((n * 100.0).round() as i16).to_le_bytes()),
        'C' => out.extend_from_slice(&((n * 100.0).round() as u16).to_le_bytes()),
        'i' => out.extend_from_slice(&(n as i32).to_le_bytes()),
        'I' => out.extend_from_slice(&(n as u32).to_le_bytes()),
        'e' => out.extend_from_slice(&((n * 100.0).round() as i32).to_le_bytes()),
        'E' => out.extend_from_slice(&((n * 100.0).round() as u32).to_le_bytes()),
        'L' => out.extend_from_slice(&((n * 1e7).round() as i32).to_le_bytes()),
        'f' => out.extend_from_slice(&(n as f32).to_le_bytes()),
        'd' => out.extend_from_slice(&n.to_le_bytes()),
        'q' => out.extend_from_slice(&(n as i64).to_le_bytes()),
        'Q' => out.extend_from_slice(&(n as u64).to_le_bytes()),
        'n' => text(4, out),
        'N' => text(16, out),
        'Z' => text(64, out),
        'a' => {
            let a = match v {
                Value::Array(a) => a.as_slice(),
                _ => &[],
            };
            for i in 0..32 {
                out.extend_from_slice(&(a.get(i).copied().unwrap_or(0.0) as i16).to_le_bytes());
            }
        }
        _ => {}
    }
}

fn fmt_fmt() -> LogFormat {
    LogFormat {
        type_id: FMT_TYPE,
        name: "FMT".into(),
        format: "BBnNZ".into(),
        columns: ["Type", "Length", "Name", "Format", "Columns"]
            .iter()
            .map(|s| s.to_string())
            .collect(),
        length: FMT_LEN,
        ..Default::default()
    }
}

/// Time of a record in µs from its `TimeUS` / `TimeMS` / `TimeMs` column.
fn record_time(format: &LogFormat, values: &[Value]) -> Option<u64> {
    for (i, c) in format.columns.iter().enumerate() {
        let scale = match c.as_str() {
            "TimeUS" => 1.0,
            "TimeMS" | "TimeMs" => 1000.0,
            _ => continue,
        };
        let v = values.get(i)?.as_f64()?;
        if v.is_finite() && v >= 0.0 {
            return Some((v * scale) as u64);
        }
        return None;
    }
    None
}

/// FMTU / UNIT / MULT gathered during parsing, applied at the end.
#[derive(Default)]
struct UnitInfo {
    units: HashMap<char, String>,
    mults: HashMap<char, f64>,
    fmtu: HashMap<u8, (String, String)>,
}

impl UnitInfo {
    fn observe(&mut self, name: &str, f: &LogFormat, values: &[Value]) {
        let get = |col: &str| f.column_index(col).and_then(|i| values.get(i));
        let id_char = |v: Option<&Value>| -> Option<char> {
            match v? {
                Value::Num(n) => char::from_u32(*n as i64 as u8 as u32),
                Value::Text(s) => s.chars().next(),
                Value::Array(_) => None,
            }
        };
        match name {
            "UNIT" => {
                if let (Some(id), Some(Value::Text(l))) = (id_char(get("Id")), get("Label")) {
                    self.units.insert(id, l.clone());
                }
            }
            "MULT" => {
                if let (Some(id), Some(Value::Num(m))) = (id_char(get("Id")), get("Mult")) {
                    self.mults.insert(id, *m);
                }
            }
            "FMTU" => {
                if let (Some(Value::Num(t)), Some(Value::Text(u)), Some(Value::Text(m))) =
                    (get("FmtType"), get("UnitIds"), get("MultIds"))
                {
                    self.fmtu.insert(*t as u8, (u.clone(), m.clone()));
                }
            }
            _ => {}
        }
    }

    fn apply(&self, data: &mut LogData) {
        for t in &mut data.tables {
            let Some((u, m)) = self.fmtu.get(&t.format.type_id) else {
                continue;
            };
            if t.format.format.is_empty() {
                continue;
            }
            let uc: Vec<char> = u.chars().collect();
            let mc: Vec<char> = m.chars().collect();
            let n = t.format.columns.len();
            t.format.units = (0..n)
                .map(|i| uc.get(i).and_then(|c| self.units.get(c).cloned()))
                .collect();
            t.format.multipliers = (0..n)
                .map(|i| {
                    mc.get(i).and_then(|c| {
                        if *c == '-' || *c == '?' {
                            None
                        } else {
                            self.mults.get(c).copied()
                        }
                    })
                })
                .collect();
            if let Some(i) = uc.iter().position(|c| *c == '#') {
                if i < n {
                    t.format.instance_column = Some(i);
                }
            }
        }
    }
}

/// Parse a binary DataFlash log.
pub fn parse_bin(bytes: &[u8]) -> LogData {
    let mut data = LogData::new(LogKind::DataFlashBin);
    let mut formats: Vec<Option<Rc<LogFormat>>> = vec![None; 256];
    if let Some(slot) = formats.get_mut(usize::from(FMT_TYPE)) {
        *slot = Some(Rc::new(fmt_fmt()));
    }
    data.add_format(fmt_fmt());
    let mut units = UnitInfo::default();
    let n = bytes.len();
    let mut i = 0usize;
    while i + 3 <= n {
        let (Some(&h1), Some(&h2), Some(&t)) = (bytes.get(i), bytes.get(i + 1), bytes.get(i + 2))
        else {
            break;
        };
        if h1 != HEAD1 || h2 != HEAD2 {
            data.stats.bad_bytes += 1;
            i += 1;
            continue;
        }
        let Some(Some(fmt)) = formats.get(usize::from(t)) else {
            data.stats.bad_bytes += 1;
            i += 1;
            continue;
        };
        let len = fmt.length;
        if len < 3 {
            data.stats.bad_bytes += 1;
            i += 1;
            continue;
        }
        if i + len > n {
            data.stats.truncated = true;
            data.stats.bad_bytes += (n - i) as u64;
            break;
        }
        let payload = bytes.get(i + 3..i + len).unwrap_or(&[]);
        let mut values = Vec::with_capacity(fmt.columns.len());
        let mut off = 0usize;
        for c in fmt.format.chars() {
            let Some(sz) = field_size(c) else { break };
            match payload.get(off..).and_then(|b| decode_field(c, b)) {
                Some(v) => values.push(v),
                None => break,
            }
            off += sz;
        }
        let fmt = Rc::clone(fmt);
        if t == FMT_TYPE {
            register_fmt(&values, &mut formats, &mut data);
        }
        units.observe(&fmt.name, &fmt, &values);
        let time = record_time(&fmt, &values);
        data.push(&fmt.name, time, values);
        i += len;
    }
    units.apply(&mut data);
    data.finalize();
    data
}

fn register_fmt(values: &[Value], formats: &mut [Option<Rc<LogFormat>>], data: &mut LogData) {
    let (
        Some(Value::Num(ty)),
        Some(Value::Num(len)),
        Some(Value::Text(name)),
        Some(Value::Text(format)),
        Some(Value::Text(cols)),
    ) = (
        values.first(),
        values.get(1),
        values.get(2),
        values.get(3),
        values.get(4),
    )
    else {
        return;
    };
    let ty = *ty as u8;
    if name.is_empty() || ty == FMT_TYPE {
        return;
    }
    let columns: Vec<String> = cols
        .split(',')
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .collect();
    let f = LogFormat {
        type_id: ty,
        name: name.clone(),
        format: format.clone(),
        columns,
        length: *len as usize,
        ..Default::default()
    };
    if let Some(slot) = formats.get_mut(usize::from(ty)) {
        *slot = Some(Rc::new(f.clone()));
    }
    data.add_format(f);
}

/// Parse a text DataFlash log (`NAME, v1, v2, ...` lines with `FMT` definitions).
pub fn parse_text(text: &str) -> LogData {
    let mut data = LogData::new(LogKind::DataFlashText);
    let mut formats: HashMap<String, LogFormat> = HashMap::new();
    formats.insert("FMT".into(), fmt_fmt());
    data.add_format(fmt_fmt());
    let mut units = UnitInfo::default();
    let mut type_ids: HashMap<u8, String> = HashMap::new();
    for line in text.lines() {
        let line = line.trim();
        if line.is_empty() {
            continue;
        }
        let parts: Vec<&str> = line.split(',').map(str::trim).collect();
        let Some(&name) = parts.first() else { continue };
        if name == "FMT" {
            // FMT, type, length, name, format, col1,col2,...
            let (Some(ty), Some(len), Some(n), Some(f)) =
                (parts.get(1), parts.get(2), parts.get(3), parts.get(4))
            else {
                data.stats.bad_lines += 1;
                continue;
            };
            let (Ok(ty), Ok(len)) = (ty.parse::<u8>(), len.parse::<usize>()) else {
                data.stats.bad_lines += 1;
                continue;
            };
            let cols: Vec<String> = parts
                .get(5..)
                .unwrap_or(&[])
                .iter()
                .map(|s| s.to_string())
                .filter(|s| !s.is_empty())
                .collect();
            let values = vec![
                Value::Num(f64::from(ty)),
                Value::Num(len as f64),
                Value::Text(n.to_string()),
                Value::Text(f.to_string()),
                Value::Text(cols.join(",")),
            ];
            if *n != "FMT" {
                let lf = LogFormat {
                    type_id: ty,
                    name: n.to_string(),
                    format: f.to_string(),
                    columns: cols,
                    length: len,
                    ..Default::default()
                };
                type_ids.insert(ty, n.to_string());
                formats.insert(n.to_string(), lf.clone());
                data.add_format(lf);
            }
            data.push("FMT", None, values);
            continue;
        }
        let Some(f) = formats.get(name) else {
            data.stats.bad_lines += 1;
            continue;
        };
        let fields = parts.get(1..).unwrap_or(&[]);
        let chars: Vec<char> = f.format.chars().collect();
        let mut values = Vec::with_capacity(fields.len());
        // string fields may contain commas: join the overflow into the last text field
        let extra = fields.len().saturating_sub(chars.len());
        let mut fi = 0usize;
        for (ci, c) in chars.iter().enumerate() {
            let is_text = matches!(c, 'n' | 'N' | 'Z');
            let take = if is_text
                && extra > 0
                && chars
                    .get(ci + 1..)
                    .is_some_and(|r| !r.iter().any(|x| matches!(x, 'n' | 'N' | 'Z')))
            {
                1 + extra
            } else {
                1
            };
            let Some(raw) = fields.get(fi..fi + take) else {
                break;
            };
            fi += take;
            let raw = raw.join(",");
            values.push(match c {
                'n' | 'N' | 'Z' => Value::Text(raw),
                'a' => Value::Array(
                    raw.trim_matches(|c| c == '[' || c == ']')
                        .split_whitespace()
                        .filter_map(|s| s.parse().ok())
                        .collect(),
                ),
                _ => match raw.parse::<f64>() {
                    Ok(v) => Value::Num(v),
                    Err(_) => Value::Text(raw),
                },
            });
        }
        let f = f.clone();
        units.observe(&f.name, &f, &values);
        let time = record_time(&f, &values);
        data.push(name, time, values);
    }
    units.apply(&mut data);
    data.finalize();
    data
}

/// Serialise a log as a text `.log` (what Mission Planner's "convert .bin to .log" produces).
pub fn to_text_log(data: &LogData) -> String {
    let mut out = String::new();
    let mut fmts: Vec<&LogFormat> = data
        .tables
        .iter()
        .map(|t| &t.format)
        .filter(|f| !f.format.is_empty())
        .collect();
    fmts.sort_by_key(|f| f.type_id);
    for f in &fmts {
        out.push_str(&format!(
            "FMT, {}, {}, {}, {}, {}\n",
            f.type_id,
            f.length,
            f.name,
            f.format,
            f.columns.join(",")
        ));
    }
    data.for_each_message(|name, _, vals| {
        if name == "FMT" {
            return;
        }
        let parts: Vec<String> = vals.iter().map(Value::render).collect();
        out.push_str(name);
        for p in parts {
            out.push_str(", ");
            out.push_str(&p);
        }
        out.push('\n');
    });
    out
}

/// Builds binary DataFlash logs (for tests, simulators and exporting).
#[derive(Debug, Default, Clone)]
pub struct DfWriter {
    pub bytes: Vec<u8>,
    formats: HashMap<String, (u8, String)>,
}

impl DfWriter {
    /// Empty log.
    pub fn new() -> Self {
        Self::default()
    }
    /// Emit an FMT record. Returns false if the format string has unknown characters or is too long.
    pub fn add_format(&mut self, type_id: u8, name: &str, format: &str, columns: &[&str]) -> bool {
        let Some(size) = format_size(format) else {
            return false;
        };
        if size + 3 > 255 || format.len() > 16 || name.len() > 4 {
            return false;
        }
        let vals = [
            Value::Num(f64::from(type_id)),
            Value::Num((size + 3) as f64),
            Value::Text(name.into()),
            Value::Text(format.into()),
            Value::Text(columns.join(",")),
        ];
        self.bytes.extend_from_slice(&[HEAD1, HEAD2, FMT_TYPE]);
        for (c, v) in "BBnNZ".chars().zip(vals.iter()) {
            encode_field(c, v, &mut self.bytes);
        }
        self.formats
            .insert(name.to_string(), (type_id, format.to_string()));
        true
    }
    /// Emit a record of a previously added format. Returns false if the format is unknown.
    pub fn write(&mut self, name: &str, values: &[Value]) -> bool {
        let Some((ty, fmt)) = self.formats.get(name) else {
            return false;
        };
        self.bytes.extend_from_slice(&[HEAD1, HEAD2, *ty]);
        for (i, c) in fmt.chars().enumerate() {
            let v = values.get(i).cloned().unwrap_or(Value::Num(0.0));
            encode_field(c, &v, &mut self.bytes);
        }
        true
    }
    /// Convenience for numeric-only records.
    pub fn write_nums(&mut self, name: &str, values: &[f64]) -> bool {
        let v: Vec<Value> = values.iter().map(|x| Value::Num(*x)).collect();
        self.write(name, &v)
    }
}

#[cfg(test)]
pub(crate) mod tests_support {
    use super::*;

    pub fn sample() -> Vec<u8> {
        let mut w = DfWriter::new();
        assert!(w.add_format(129, "PARM", "QNf", &["TimeUS", "Name", "Value"]));
        assert!(w.add_format(130, "ATT", "QccC", &["TimeUS", "Roll", "Pitch", "Yaw"]));
        assert!(w.add_format(
            131,
            "GPS",
            "QBLLeB",
            &["TimeUS", "I", "Lat", "Lng", "Alt", "NSats"]
        ));
        assert!(w.add_format(132, "UNIT", "QbZ", &["TimeUS", "Id", "Label"]));
        assert!(w.add_format(133, "MULT", "Qbd", &["TimeUS", "Id", "Mult"]));
        assert!(w.add_format(
            134,
            "FMTU",
            "QBNN",
            &["TimeUS", "FmtType", "UnitIds", "MultIds"]
        ));
        assert!(w.add_format(
            135,
            "AL1",
            "abBhHiIfdqQ",
            &["a", "b", "B", "h", "H", "i", "I", "f", "d", "q", "Q"]
        ));
        assert!(w.add_format(
            136,
            "AL2",
            "nNZMcCeE",
            &["n", "N", "Z", "M", "c", "C", "e", "E"]
        ));
        w.write(
            "UNIT",
            &[
                Value::Num(0.0),
                Value::Num(f64::from(b'd')),
                Value::Text("deg".into()),
            ],
        );
        w.write(
            "UNIT",
            &[
                Value::Num(0.0),
                Value::Num(f64::from(b'#')),
                Value::Text("instance".into()),
            ],
        );
        w.write(
            "MULT",
            &[
                Value::Num(0.0),
                Value::Num(f64::from(b'2')),
                Value::Num(0.01),
            ],
        );
        w.write(
            "FMTU",
            &[
                Value::Num(0.0),
                Value::Num(130.0),
                Value::Text("sddd".into()),
                Value::Text("F---".into()),
            ],
        );
        w.write(
            "FMTU",
            &[
                Value::Num(0.0),
                Value::Num(131.0),
                Value::Text("s#DUmS".into()),
                Value::Text("F-GG--".into()),
            ],
        );
        w.write(
            "PARM",
            &[
                Value::Num(1.0),
                Value::Text("ARMING_CHECK".into()),
                Value::Num(1.0),
            ],
        );
        for i in 0..10 {
            w.write_nums("ATT", &[i as f64 * 1e5, 1.5, -2.25, 359.99]);
            w.write_nums(
                "GPS",
                &[
                    i as f64 * 1e5,
                    (i % 2) as f64,
                    -35.3632621,
                    149.1652374,
                    584.12,
                    12.0,
                ],
            );
        }
        w.write(
            "AL1",
            &[
                Value::Array((0..32).map(f64::from).collect()),
                Value::Num(-5.0),
                Value::Num(250.0),
                Value::Num(-30000.0),
                Value::Num(60000.0),
                Value::Num(-2e9),
                Value::Num(4e9),
                Value::Num(1.5),
                Value::Num(2.25),
                Value::Num(-1e12),
                Value::Num(1e12),
            ],
        );
        w.write(
            "AL2",
            &[
                Value::Text("abcd".into()),
                Value::Text("sixteen".into()),
                Value::Text("a long message".into()),
                Value::Num(5.0),
                Value::Num(-1.25),
                Value::Num(2.5),
                Value::Num(-12345.67),
                Value::Num(1234567.89),
            ],
        );
        w.bytes
    }
}

#[cfg(test)]
mod tests {
    use super::tests_support::sample;
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn parses_all_format_chars() {
        let d = parse_bin(&sample());
        assert_eq!(d.stats.bad_bytes, 0);
        assert!(!d.stats.truncated);
        let row = d.table("AL1").unwrap().row(0);
        let expect = [
            Value::Array((0..32).map(f64::from).collect()),
            Value::Num(-5.0),
            Value::Num(250.0),
            Value::Num(-30000.0),
            Value::Num(60000.0),
            Value::Num(-2e9),
            Value::Num(4e9),
            Value::Num(1.5),
            Value::Num(2.25),
            Value::Num(-1e12),
            Value::Num(1e12),
        ];
        assert_eq!(row, expect);
        let row = d.table("AL2").unwrap().row(0);
        assert_eq!(
            &row[..6],
            &[
                Value::Text("abcd".into()),
                Value::Text("sixteen".into()),
                Value::Text("a long message".into()),
                Value::Num(5.0),
                Value::Num(-1.25),
                Value::Num(2.5),
            ]
        );
        assert!((row[6].as_f64().unwrap() + 12345.67).abs() < 1e-6);
        assert!((row[7].as_f64().unwrap() - 1234567.89).abs() < 1e-6);
    }

    #[test]
    fn units_mults_instances_params() {
        let d = parse_bin(&sample());
        let att = d.format("ATT").unwrap();
        assert_eq!(att.units[1].as_deref(), Some("deg"));
        let gps = d.format("GPS").unwrap();
        assert_eq!(gps.instance_column, Some(1));
        assert_eq!(d.instances("GPS"), vec![0, 1]);
        assert_eq!(d.series_key("GPS[1].NSats").unwrap().v.len(), 5);
        let lat = d.series("GPS", "Lat").unwrap();
        assert!((lat.v[0] + 35.3632621).abs() < 1e-7);
        assert_eq!(d.params.get("ARMING_CHECK"), Some(&1.0));
        let s = d.series("ATT", "Roll").unwrap();
        assert_eq!(s.t[3], 0.3);
        assert_eq!(s.unit.as_deref(), Some("deg"));
    }

    #[test]
    fn resync_and_truncation() {
        let mut b = vec![0xFF, 0xA3, 0x00, 0xA3, 0x95, 0xEE];
        b.extend(sample());
        let full = parse_bin(&b);
        assert_eq!(full.count("ATT"), 10);
        assert!(full.stats.bad_bytes >= 6);
        let cut = parse_bin(&b[..b.len() - 5]);
        assert!(cut.stats.truncated);
        assert_eq!(cut.count("AL2"), 0);
    }

    #[test]
    fn text_roundtrip() {
        let d = parse_bin(&sample());
        let text = to_text_log(&d);
        assert!(
            text.starts_with("FMT, 128, 89, FMT, BBnNZ, Type,Length,Name,Format,Columns\nFMT, 129")
        );
        let t = parse_text(&text);
        assert_eq!(t.kind, LogKind::DataFlashText);
        assert_eq!(t.count("ATT"), 10);
        assert_eq!(
            t.series("ATT", "Pitch").unwrap().v,
            d.series("ATT", "Pitch").unwrap().v
        );
        assert_eq!(t.params.get("ARMING_CHECK"), Some(&1.0));
        assert_eq!(t.format("ATT").unwrap().units[1].as_deref(), Some("deg"));
        assert_eq!(
            t.table("AL2").unwrap().get(0, "Z"),
            Some(Value::Text("a long message".into()))
        );
        assert_eq!(
            t.table("AL1").unwrap().get(0, "a"),
            d.table("AL1").unwrap().get(0, "a")
        );
    }

    #[test]
    fn text_log_edge_cases() {
        let t = parse_text(
            "FMT, 140, 10, MSG, QZ, TimeUS,Message\nMSG, 100, hello, world\nGARBAGE, 1\nFMT, x\n\nMSG, 200\n",
        );
        assert_eq!(
            t.table("MSG").unwrap().get(0, "Message"),
            Some(Value::Text("hello,world".into()))
        );
        assert_eq!(t.stats.bad_lines, 2);
        assert_eq!(t.count("MSG"), 2);
    }

    #[test]
    fn helpers() {
        assert_eq!(format_size("QBf"), Some(13));
        assert_eq!(format_size("Qx"), None);
        assert_eq!(field_size('?'), None);
        assert!(decode_field('Q', &[1, 2]).is_none());
        assert!(decode_field('?', &[1, 2]).is_none());
        let mut w = DfWriter::new();
        assert!(!w.add_format(1, "TOOLONG", "Q", &["a"]));
        assert!(!w.add_format(1, "X", "Qy", &["a"]));
        assert!(!w.write("NOPE", &[]));
    }

    proptest! {
        #[test]
        fn random_bytes_never_panic(data in proptest::collection::vec(any::<u8>(), 0..4096)) {
            let _ = parse_bin(&data);
        }

        #[test]
        fn random_after_valid_prefix_never_panics(data in proptest::collection::vec(any::<u8>(), 0..2048)) {
            let mut b = sample();
            b.extend_from_slice(&data);
            let mut b2 = sample();
            b2.truncate(b2.len() / 2);
            b2.extend_from_slice(&data);
            let _ = parse_bin(&b);
            let _ = parse_bin(&b2);
        }

        #[test]
        fn random_text_never_panics(s in ".{0,512}") {
            let _ = parse_text(&s);
            let _ = parse_text(&format!("FMT, 130, 20, ATT, QaZnN, a,b,c\nATT, {s}\n"));
        }
    }
}
