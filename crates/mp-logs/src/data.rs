//! Unified, column-oriented log container shared by the DataFlash (.bin), text (.log) and tlog readers.
//!
//! Every message type becomes a [`MessageTable`] whose fields are stored as columns, which keeps memory low
//! for multi-million-message logs and makes graphing (`series`) a slice copy.

use std::collections::{BTreeMap, HashMap};

/// A single field value.
#[derive(Debug, Clone, PartialEq)]
pub enum Value {
    Num(f64),
    Text(String),
    Array(Vec<f64>),
}

impl Value {
    /// Numeric value (None for text / arrays).
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Value::Num(v) => Some(*v),
            _ => None,
        }
    }
    /// Text value (None for numbers / arrays).
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Value::Text(s) => Some(s),
            _ => None,
        }
    }
    /// Render for CSV / text logs.
    pub fn render(&self) -> String {
        match self {
            Value::Num(v) => fmt_num(*v),
            Value::Text(s) => s.clone(),
            Value::Array(a) => {
                let parts: Vec<String> = a.iter().map(|v| fmt_num(*v)).collect();
                format!("[{}]", parts.join(" "))
            }
        }
    }
}

/// Format a number without a trailing `.0` for integers.
pub fn fmt_num(v: f64) -> String {
    if v.is_finite() && v.fract() == 0.0 && v.abs() < 1e15 {
        format!("{}", v as i64)
    } else {
        format!("{v}")
    }
}

/// Where the log came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LogKind {
    #[default]
    DataFlashBin,
    DataFlashText,
    Tlog,
}

/// Vehicle family, used for flight-mode names.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum VehicleKind {
    Copter,
    Plane,
    Rover,
    Sub,
    Tracker,
    #[default]
    Unknown,
}

/// Message format (from FMT / FMTU, or synthesised for tlogs).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct LogFormat {
    pub type_id: u8,
    pub name: String,
    /// DataFlash format characters (empty for tlog tables).
    pub format: String,
    pub columns: Vec<String>,
    /// Total record length including the 3-byte header (DataFlash only).
    pub length: usize,
    /// Unit label per column (from FMTU + UNIT).
    pub units: Vec<Option<String>>,
    /// Multiplier per column (from FMTU + MULT).
    pub multipliers: Vec<Option<f64>>,
    /// Index of the instance column, if any (FMTU unit '#', or a column named `I`/`Instance`).
    pub instance_column: Option<usize>,
}

impl LogFormat {
    /// Index of a column by name.
    pub fn column_index(&self, name: &str) -> Option<usize> {
        self.columns.iter().position(|c| c == name)
    }
}

/// Column storage.
#[derive(Debug, Clone, PartialEq)]
pub enum Column {
    Num(Vec<f64>),
    Text(Vec<String>),
    Array(Vec<Vec<f64>>),
}

impl Column {
    fn for_value(v: &Value) -> Column {
        match v {
            Value::Num(_) => Column::Num(Vec::new()),
            Value::Text(_) => Column::Text(Vec::new()),
            Value::Array(_) => Column::Array(Vec::new()),
        }
    }
    fn len(&self) -> usize {
        match self {
            Column::Num(v) => v.len(),
            Column::Text(v) => v.len(),
            Column::Array(v) => v.len(),
        }
    }
    fn push(&mut self, v: Option<Value>) {
        match self {
            Column::Num(c) => c.push(v.as_ref().and_then(Value::as_f64).unwrap_or(f64::NAN)),
            Column::Text(c) => c.push(match v {
                Some(Value::Text(s)) => s,
                Some(other) => other.render(),
                None => String::new(),
            }),
            Column::Array(c) => c.push(match v {
                Some(Value::Array(a)) => a,
                _ => Vec::new(),
            }),
        }
    }
    fn get(&self, row: usize) -> Option<Value> {
        match self {
            Column::Num(c) => c.get(row).map(|v| Value::Num(*v)),
            Column::Text(c) => c.get(row).map(|v| Value::Text(v.clone())),
            Column::Array(c) => c.get(row).map(|v| Value::Array(v.clone())),
        }
    }
}

/// All rows of one message type.
#[derive(Debug, Clone, PartialEq)]
pub struct MessageTable {
    pub format: LogFormat,
    /// Timestamp of each row in µs (boot time for DataFlash, Unix time for tlogs).
    pub time_us: Vec<u64>,
    pub columns: Vec<Column>,
}

impl MessageTable {
    fn new(format: LogFormat) -> Self {
        Self {
            format,
            time_us: Vec::new(),
            columns: Vec::new(),
        }
    }
    /// Number of rows.
    pub fn len(&self) -> usize {
        self.time_us.len()
    }
    /// True if no rows.
    pub fn is_empty(&self) -> bool {
        self.time_us.is_empty()
    }
    /// One value.
    pub fn get(&self, row: usize, field: &str) -> Option<Value> {
        let i = self.format.column_index(field)?;
        self.columns.get(i)?.get(row)
    }
    /// Numeric column by name.
    pub fn num(&self, field: &str) -> Option<&[f64]> {
        let i = self.format.column_index(field)?;
        match self.columns.get(i)? {
            Column::Num(v) => Some(v),
            _ => None,
        }
    }
    /// Text column by name.
    pub fn text(&self, field: &str) -> Option<&[String]> {
        let i = self.format.column_index(field)?;
        match self.columns.get(i)? {
            Column::Text(v) => Some(v),
            _ => None,
        }
    }
    /// All values of one row in column order.
    pub fn row(&self, row: usize) -> Vec<Value> {
        self.columns.iter().filter_map(|c| c.get(row)).collect()
    }
    fn push(&mut self, time_us: u64, values: Vec<Value>) {
        if self.columns.is_empty() && !values.is_empty() {
            self.columns = values.iter().map(Column::for_value).collect();
            while self.columns.len() < self.format.columns.len() {
                self.columns.push(Column::Num(Vec::new()));
            }
            // back-fill if rows existed with no values
            for c in &mut self.columns {
                for _ in 0..self.time_us.len() {
                    c.push(None);
                }
            }
        }
        let n = self.time_us.len();
        let mut it = values.into_iter();
        for c in &mut self.columns {
            let v = it.next();
            if c.len() == n {
                c.push(v);
            }
        }
        self.time_us.push(time_us);
    }
}

/// Counters from parsing.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ParseStats {
    pub messages: u64,
    /// Bytes / lines that could not be parsed and were skipped.
    pub bad_bytes: u64,
    pub bad_lines: u64,
    /// The file ended part-way through a record.
    pub truncated: bool,
}

/// Graphable series.
#[derive(Debug, Clone, PartialEq)]
pub struct Series {
    /// `MSG.Field` or `MSG[i].Field`.
    pub name: String,
    pub unit: Option<String>,
    /// Seconds (µs/1e6 of the log's own clock).
    pub t: Vec<f64>,
    pub v: Vec<f64>,
}

/// A whole parsed log.
#[derive(Debug, Clone, Default)]
pub struct LogData {
    pub kind: LogKind,
    pub tables: Vec<MessageTable>,
    index: HashMap<String, usize>,
    /// Global message order: (table index, row).
    pub order: Vec<(u32, u32)>,
    /// Parameters (last value wins).
    pub params: BTreeMap<String, f64>,
    pub stats: ParseStats,
    pub vehicle: VehicleKind,
    /// Firmware banner lines (e.g. "ArduCopter V4.5.1 (...)").
    pub firmware: Vec<String>,
    last_time: u64,
}

/// Split `"IMU[1].AccX"` into ("IMU", Some(1), "AccX").
pub fn parse_series_key(key: &str) -> Option<(&str, Option<u32>, &str)> {
    let (msg, field) = key.split_once('.')?;
    if let Some((name, rest)) = msg.split_once('[') {
        let inst = rest.strip_suffix(']')?.parse().ok()?;
        Some((name, Some(inst), field))
    } else {
        Some((msg, None, field))
    }
}

impl LogData {
    /// Empty log of `kind`.
    pub fn new(kind: LogKind) -> Self {
        Self {
            kind,
            ..Default::default()
        }
    }

    /// Register / replace a format (creates its table).
    pub fn add_format(&mut self, format: LogFormat) {
        match self.index.get(&format.name) {
            Some(&i) => {
                if let Some(t) = self.tables.get_mut(i) {
                    if t.is_empty() {
                        t.format = format;
                    } else {
                        // keep existing columns, refresh metadata
                        t.format.units = format.units;
                        t.format.multipliers = format.multipliers;
                        t.format.instance_column =
                            format.instance_column.or(t.format.instance_column);
                    }
                }
            }
            None => {
                self.index.insert(format.name.clone(), self.tables.len());
                self.tables.push(MessageTable::new(format));
            }
        }
    }

    /// Format of a message type.
    pub fn format(&self, name: &str) -> Option<&LogFormat> {
        self.table(name).map(|t| &t.format)
    }

    /// Mutable format (for FMTU updates).
    pub fn format_mut(&mut self, name: &str) -> Option<&mut LogFormat> {
        let i = *self.index.get(name)?;
        self.tables.get_mut(i).map(|t| &mut t.format)
    }

    /// Append a message. Time is taken from `time_us` if given, else carried forward from the previous message.
    pub fn push(&mut self, name: &str, time_us: Option<u64>, values: Vec<Value>) {
        let i = match self.index.get(name) {
            Some(&i) => i,
            None => {
                let f = LogFormat {
                    name: name.to_string(),
                    ..Default::default()
                };
                self.add_format(f);
                self.tables.len() - 1
            }
        };
        let t = time_us.unwrap_or(self.last_time);
        self.last_time = t;
        if let Some(tab) = self.tables.get_mut(i) {
            let row = tab.len() as u32;
            tab.push(t, values);
            self.order.push((i as u32, row));
            self.stats.messages += 1;
        }
    }

    /// Table by message name.
    pub fn table(&self, name: &str) -> Option<&MessageTable> {
        self.tables.get(*self.index.get(name)?)
    }

    /// Message names that have at least one row, sorted.
    pub fn message_names(&self) -> Vec<String> {
        let mut v: Vec<String> = self
            .tables
            .iter()
            .filter(|t| !t.is_empty())
            .map(|t| t.format.name.clone())
            .collect();
        v.sort();
        v
    }

    /// Field names of a message.
    pub fn fields(&self, name: &str) -> Vec<String> {
        self.format(name)
            .map(|f| f.columns.clone())
            .unwrap_or_default()
    }

    /// Number of rows of a message type.
    pub fn count(&self, name: &str) -> usize {
        self.table(name).map(MessageTable::len).unwrap_or(0)
    }

    /// Instances present for a message (values of its instance column).
    pub fn instances(&self, name: &str) -> Vec<u32> {
        let Some(t) = self.table(name) else {
            return Vec::new();
        };
        let Some(ic) = t.format.instance_column else {
            return Vec::new();
        };
        let mut v: Vec<u32> = match t.columns.get(ic) {
            Some(Column::Num(c)) => c
                .iter()
                .filter(|x| x.is_finite() && **x >= 0.0)
                .map(|x| *x as u32)
                .collect(),
            _ => Vec::new(),
        };
        v.sort_unstable();
        v.dedup();
        v
    }

    /// Numeric series for graphing: `series("ATT", "Roll")`, or with an instance via [`LogData::series_key`].
    pub fn series(&self, msg: &str, field: &str) -> Option<Series> {
        self.series_instance(msg, None, field)
    }

    /// `series_key("IMU[1].AccX")`.
    pub fn series_key(&self, key: &str) -> Option<Series> {
        let (m, i, f) = parse_series_key(key)?;
        self.series_instance(m, i, f)
    }

    /// Series filtered to one instance (if `instance` is Some and the message has an instance column).
    pub fn series_instance(&self, msg: &str, instance: Option<u32>, field: &str) -> Option<Series> {
        let t = self.table(msg)?;
        let col = t.format.column_index(field)?;
        let vals = match t.columns.get(col)? {
            Column::Num(v) => v,
            _ => return None,
        };
        let inst_col = match (instance, t.format.instance_column) {
            (Some(_), Some(ic)) => match t.columns.get(ic) {
                Some(Column::Num(c)) => Some(c),
                _ => None,
            },
            _ => None,
        };
        let mut s = Series {
            name: match instance {
                Some(i) => format!("{msg}[{i}].{field}"),
                None => format!("{msg}.{field}"),
            },
            unit: t.format.units.get(col).cloned().flatten(),
            t: Vec::with_capacity(vals.len()),
            v: Vec::with_capacity(vals.len()),
        };
        for (row, (&ts, &v)) in t.time_us.iter().zip(vals.iter()).enumerate() {
            if let (Some(ic), Some(want)) = (inst_col, instance) {
                if ic.get(row).is_none_or(|x| (*x as i64) != i64::from(want)) {
                    continue;
                }
            }
            s.t.push(ts as f64 / 1e6);
            s.v.push(v);
        }
        Some(s)
    }

    /// Visit messages in file order as (name, time µs, values).
    pub fn for_each_message(&self, mut f: impl FnMut(&str, u64, Vec<Value>)) {
        for &(ti, row) in &self.order {
            if let Some(t) = self.tables.get(ti as usize) {
                let row = row as usize;
                if let Some(&ts) = t.time_us.get(row) {
                    f(&t.format.name, ts, t.row(row));
                }
            }
        }
    }

    /// (first, last) timestamps in µs across all messages with non-zero time.
    pub fn time_range_us(&self) -> Option<(u64, u64)> {
        let mut lo = u64::MAX;
        let mut hi = 0;
        for t in &self.tables {
            for &x in &t.time_us {
                if x > 0 {
                    lo = lo.min(x);
                    hi = hi.max(x);
                }
            }
        }
        (lo <= hi).then_some((lo, hi))
    }

    /// Set the instance column of formats lacking FMTU info (columns `I` / `Instance`).
    pub fn finalize(&mut self) {
        for t in &mut self.tables {
            if t.format.instance_column.is_none() {
                t.format.instance_column = t
                    .format
                    .columns
                    .iter()
                    .position(|c| c == "I" || c == "Instance");
            }
        }
        // params
        if let Some(t) = self.table("PARM") {
            if let (Some(n), Some(v)) = (t.text("Name"), t.num("Value")) {
                let pairs: Vec<(String, f64)> = n.iter().cloned().zip(v.iter().copied()).collect();
                for (k, v) in pairs {
                    self.params.insert(k, v);
                }
            }
        }
        if let Some(t) = self.table("MSG") {
            if let Some(m) = t.text("Message") {
                let fw: Vec<String> = m
                    .iter()
                    .filter(|s| {
                        let l = s.to_ascii_lowercase();
                        l.starts_with("ardu")
                            || l.starts_with("rover")
                            || l.starts_with("antennatracker")
                            || l.starts_with("blimp")
                    })
                    .cloned()
                    .collect();
                self.firmware = fw;
            }
        }
        if self.vehicle == VehicleKind::Unknown {
            self.vehicle = detect_vehicle(&self.firmware, &self.params);
        }
    }
}

/// Guess the vehicle type from firmware banners or parameter names.
pub fn detect_vehicle(firmware: &[String], params: &BTreeMap<String, f64>) -> VehicleKind {
    for f in firmware {
        let l = f.to_ascii_lowercase();
        if l.contains("copter") || l.contains("heli") {
            return VehicleKind::Copter;
        }
        if l.contains("plane") {
            return VehicleKind::Plane;
        }
        if l.contains("rover") {
            return VehicleKind::Rover;
        }
        if l.contains("sub") {
            return VehicleKind::Sub;
        }
        if l.contains("tracker") {
            return VehicleKind::Tracker;
        }
    }
    if params.contains_key("SURFACE_DEPTH") {
        VehicleKind::Sub
    } else if params.contains_key("WPNAV_SPEED") || params.contains_key("PILOT_SPEED_UP") {
        VehicleKind::Copter
    } else if params.contains_key("TRIM_ARSPD_CM")
        || params.contains_key("AIRSPEED_CRUISE")
        || params.contains_key("Q_ENABLE")
    {
        VehicleKind::Plane
    } else if params.contains_key("CRUISE_SPEED") || params.contains_key("WP_SPEED") {
        VehicleKind::Rover
    } else {
        VehicleKind::Unknown
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fmt(name: &str, cols: &[&str]) -> LogFormat {
        LogFormat {
            name: name.into(),
            columns: cols.iter().map(|s| s.to_string()).collect(),
            ..Default::default()
        }
    }

    #[test]
    fn push_and_query() {
        let mut d = LogData::new(LogKind::DataFlashBin);
        d.add_format(fmt("ATT", &["TimeUS", "Roll", "Note"]));
        d.push(
            "ATT",
            Some(1_000_000),
            vec![Value::Num(1e6), Value::Num(1.5), Value::Text("a".into())],
        );
        d.push("ATT", None, vec![Value::Num(1e6), Value::Num(2.5)]);
        d.push("NEW", Some(3_000_000), vec![Value::Array(vec![1.0, 2.0])]);
        assert_eq!(d.count("ATT"), 2);
        assert_eq!(d.message_names(), vec!["ATT", "NEW"]);
        assert_eq!(d.fields("ATT").len(), 3);
        let s = d.series("ATT", "Roll").unwrap();
        assert_eq!(s.v, vec![1.5, 2.5]);
        assert_eq!(s.t, vec![1.0, 1.0]);
        assert!(d.series("ATT", "Note").is_none());
        assert!(d.series("ATT", "Nope").is_none());
        let t = d.table("ATT").unwrap();
        assert_eq!(t.get(1, "Note"), Some(Value::Text(String::new())));
        assert_eq!(t.text("Note").unwrap().len(), 2);
        assert_eq!(t.row(0).len(), 3);
        assert_eq!(d.time_range_us(), Some((1_000_000, 3_000_000)));
        let mut n = 0;
        d.for_each_message(|_, _, _| n += 1);
        assert_eq!(n, 3);
        assert_eq!(Value::Array(vec![1.0, 2.5]).render(), "[1 2.5]");
        assert_eq!(Value::Num(3.0).as_f64(), Some(3.0));
        assert_eq!(Value::Text("x".into()).as_str(), Some("x"));
        assert!(Value::Text("x".into()).as_f64().is_none());
        assert_eq!(fmt_num(0.25), "0.25");
    }

    #[test]
    fn instances_and_keys() {
        let mut d = LogData::new(LogKind::DataFlashBin);
        d.add_format(fmt("IMU", &["TimeUS", "I", "AccX"]));
        for i in 0..4u64 {
            d.push(
                "IMU",
                Some(i),
                vec![
                    Value::Num(i as f64),
                    Value::Num((i % 2) as f64),
                    Value::Num(i as f64 * 10.0),
                ],
            );
        }
        d.finalize();
        assert_eq!(d.instances("IMU"), vec![0, 1]);
        let s = d.series_key("IMU[1].AccX").unwrap();
        assert_eq!(s.v, vec![10.0, 30.0]);
        assert_eq!(s.name, "IMU[1].AccX");
        assert_eq!(parse_series_key("A.B"), Some(("A", None, "B")));
        assert_eq!(parse_series_key("A[x].B"), None);
        assert_eq!(parse_series_key("nodot"), None);
        assert!(d.format_mut("IMU").is_some());
    }

    #[test]
    fn vehicle_detection() {
        let p = BTreeMap::new();
        assert_eq!(
            detect_vehicle(&["ArduCopter V4.5.1".into()], &p),
            VehicleKind::Copter
        );
        assert_eq!(
            detect_vehicle(&["ArduPlane V4.5.1".into()], &p),
            VehicleKind::Plane
        );
        assert_eq!(
            detect_vehicle(&["ArduRover V4.5".into()], &p),
            VehicleKind::Rover
        );
        assert_eq!(detect_vehicle(&["ArduSub V4".into()], &p), VehicleKind::Sub);
        let mut p = BTreeMap::new();
        p.insert("WPNAV_SPEED".to_string(), 1.0);
        assert_eq!(detect_vehicle(&[], &p), VehicleKind::Copter);
        assert_eq!(detect_vehicle(&[], &BTreeMap::new()), VehicleKind::Unknown);
    }
}
