//! MAVLink Inspector model (MP "MAVLink Inspector"): per (sysid, compid, msgid) message count, receive rate
//! (Hz over a sliding window) and the last message's fields as name/value pairs (from the serde_json form
//! of the message; nested values flattened with `.`).

use std::collections::{BTreeMap, VecDeque};
use std::time::{Duration, Instant};

use mp_mavlink::{Frame, MavMsg};
use serde::{Deserialize, Serialize};

/// Row key.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct InspectorKey {
    pub sysid: u8,
    pub compid: u8,
    pub msgid: u32,
}

/// One message type's statistics.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct InspectorRow {
    pub key: InspectorKey,
    pub name: String,
    pub count: u64,
    /// Hz over the window (0 when the message stopped arriving).
    pub rate_hz: f64,
    /// Seconds since the last one.
    pub age_s: f64,
    /// Last message's fields (name, value).
    pub fields: Vec<(String, String)>,
}

struct Entry {
    name: &'static str,
    count: u64,
    times: VecDeque<Instant>,
    last: serde_json::Value,
}

/// Inspector model; feed every received frame.
pub struct Inspector {
    window: Duration,
    entries: BTreeMap<InspectorKey, Entry>,
}

impl Default for Inspector {
    fn default() -> Self {
        Self::new(Duration::from_secs(2))
    }
}

/// Message → JSON (the variant's fields, without the `type` tag).
pub fn message_json(msg: &MavMsg) -> serde_json::Value {
    let mut v = serde_json::to_value(msg).unwrap_or(serde_json::Value::Null);
    if let serde_json::Value::Object(m) = &mut v {
        m.remove("type");
        // some serde layouts nest the payload under the variant name
        if m.len() == 1 {
            if let Some((_, inner @ serde_json::Value::Object(_))) = m.iter().next() {
                let inner = inner.clone();
                return inner;
            }
        }
    }
    v
}

/// Flatten JSON into (name, value) pairs; arrays of numbers are shown inline.
pub fn flatten_fields(v: &serde_json::Value) -> Vec<(String, String)> {
    fn walk(prefix: &str, v: &serde_json::Value, out: &mut Vec<(String, String)>) {
        match v {
            serde_json::Value::Object(m) => {
                for (k, x) in m {
                    let name = if prefix.is_empty() {
                        k.clone()
                    } else {
                        format!("{prefix}.{k}")
                    };
                    walk(&name, x, out);
                }
            }
            serde_json::Value::String(s) => out.push((prefix.to_string(), s.clone())),
            other => out.push((prefix.to_string(), other.to_string())),
        }
    }
    let mut out = Vec::new();
    walk("", v, &mut out);
    out
}

impl Inspector {
    /// Inspector with a rate window (MP-like: ~1–2 s).
    pub fn new(window: Duration) -> Self {
        Inspector {
            window: window.max(Duration::from_millis(100)),
            entries: BTreeMap::new(),
        }
    }

    /// Record a received frame.
    pub fn observe(&mut self, f: &Frame) {
        let sysid = u8::try_from(f.header.system_id).unwrap_or(u8::MAX);
        self.observe_at(sysid, f.header.component_id, &f.msg, Instant::now());
    }

    /// Record a message at `now`.
    pub fn observe_at(&mut self, sysid: u8, compid: u8, msg: &MavMsg, now: Instant) {
        let key = InspectorKey {
            sysid,
            compid,
            msgid: mavlink::Message::message_id(msg),
        };
        let e = self.entries.entry(key).or_insert_with(|| Entry {
            name: mavlink::Message::message_name(msg),
            count: 0,
            times: VecDeque::new(),
            last: serde_json::Value::Null,
        });
        e.count += 1;
        e.times.push_back(now);
        while e
            .times
            .front()
            .is_some_and(|t| now.saturating_duration_since(*t) > self.window)
        {
            e.times.pop_front();
        }
        e.last = message_json(msg);
    }

    fn rate(&self, e: &Entry, now: Instant) -> f64 {
        let recent: Vec<&Instant> = e
            .times
            .iter()
            .filter(|t| now.saturating_duration_since(**t) <= self.window)
            .collect();
        match (recent.first(), recent.last()) {
            (Some(a), Some(b)) if recent.len() >= 2 => {
                let span = b.saturating_duration_since(**a).as_secs_f64();
                if span > 0.0 {
                    (recent.len() - 1) as f64 / span
                } else {
                    0.0
                }
            }
            _ => 0.0,
        }
    }

    /// Rows sorted by (sysid, compid, msgid).
    pub fn rows(&self, now: Instant) -> Vec<InspectorRow> {
        self.entries
            .iter()
            .map(|(k, e)| self.row(*k, e, now))
            .collect()
    }

    fn row(&self, key: InspectorKey, e: &Entry, now: Instant) -> InspectorRow {
        InspectorRow {
            key,
            name: e.name.to_string(),
            count: e.count,
            rate_hz: self.rate(e, now),
            age_s: e
                .times
                .back()
                .map(|t| now.saturating_duration_since(*t).as_secs_f64())
                .unwrap_or(f64::INFINITY),
            fields: flatten_fields(&e.last),
        }
    }

    /// One row.
    pub fn get(&self, key: InspectorKey, now: Instant) -> Option<InspectorRow> {
        self.entries.get(&key).map(|e| self.row(key, e, now))
    }

    /// Last message of a key as JSON.
    pub fn last_json(&self, key: InspectorKey) -> Option<serde_json::Value> {
        self.entries.get(&key).map(|e| e.last.clone())
    }

    /// Distinct (sysid, compid) pairs seen.
    pub fn components(&self) -> Vec<(u8, u8)> {
        let mut v: Vec<(u8, u8)> = self.entries.keys().map(|k| (k.sysid, k.compid)).collect();
        v.dedup();
        v
    }

    pub fn clear(&mut self) {
        self.entries.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::dialects::ardupilotmega::*;

    #[test]
    fn counts_rates_and_fields() {
        let mut ins = Inspector::new(Duration::from_secs(2));
        let t0 = Instant::now();
        let att = MavMessage::ATTITUDE(ATTITUDE_DATA {
            roll: 0.5,
            time_boot_ms: 1234,
            ..Default::default()
        });
        for i in 0..11 {
            ins.observe_at(1, 1, &att, t0 + Duration::from_millis(100 * i));
        }
        ins.observe_at(1, 1, &MavMessage::HEARTBEAT(HEARTBEAT_DATA::default()), t0);
        ins.observe_at(2, 1, &MavMessage::HEARTBEAT(HEARTBEAT_DATA::default()), t0);
        let now = t0 + Duration::from_millis(1000);
        let rows = ins.rows(now);
        assert_eq!(rows.len(), 3);
        let a = ins
            .get(
                InspectorKey {
                    sysid: 1,
                    compid: 1,
                    msgid: 30,
                },
                now,
            )
            .unwrap();
        assert_eq!(a.name, "ATTITUDE");
        assert_eq!(a.count, 11);
        assert!((a.rate_hz - 10.0).abs() < 0.01, "{}", a.rate_hz);
        assert!(a.fields.iter().any(|(n, v)| n == "roll" && v == "0.5"));
        assert!(
            a.fields
                .iter()
                .any(|(n, v)| n == "time_boot_ms" && v == "1234")
        );
        assert!(!a.fields.iter().any(|(n, _)| n == "type"));
        // stale -> rate 0
        let later = ins.get(a.key, t0 + Duration::from_secs(10)).unwrap();
        assert_eq!(later.rate_hz, 0.0);
        assert!(later.age_s > 8.0);
        assert_eq!(ins.components(), vec![(1, 1), (2, 1)]);
        assert!(ins.last_json(a.key).unwrap().get("roll").is_some());
        ins.clear();
        assert!(ins.rows(now).is_empty());
    }

    #[test]
    fn flatten_nested() {
        let v = serde_json::json!({"a": {"b": 1, "c": "x"}, "d": [1, 2]});
        let f = flatten_fields(&v);
        assert!(f.contains(&("a.b".into(), "1".into())));
        assert!(f.contains(&("a.c".into(), "x".into())));
        assert!(f.contains(&("d".into(), "[1,2]".into())));
    }

    #[test]
    fn observes_frames_from_fake() {
        let (conn, _fake) = crate::testing::conn_pair(crate::testing::FakeConfig::default());
        let rx = conn.subscribe();
        let mut ins = Inspector::default();
        let end = Instant::now() + Duration::from_millis(600);
        while Instant::now() < end {
            if let Ok(f) = rx.recv_timeout(Duration::from_millis(20)) {
                ins.observe(&f);
            }
        }
        let rows = ins.rows(Instant::now());
        let hb = rows.iter().find(|r| r.name == "HEARTBEAT").unwrap();
        assert!(hb.rate_hz > 5.0 && hb.rate_hz < 15.0, "{}", hb.rate_hz);
    }
}
