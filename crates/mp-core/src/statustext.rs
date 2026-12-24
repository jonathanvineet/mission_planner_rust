//! STATUSTEXT handling including MAVLink 2 chunked messages (`id` != 0, `chunk_seq` 0..N).

use std::collections::HashMap;
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{MavSeverity, STATUSTEXT_DATA};
use serde::{Deserialize, Serialize};

/// One complete status message.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StatusText {
    pub sysid: u8,
    pub compid: u8,
    /// MAV_SEVERITY: 0 emergency … 7 debug.
    pub severity: u8,
    pub text: String,
    /// Seconds since the vehicle session started (monotonic; set by the receiver).
    #[serde(skip)]
    pub received: Option<Instant>,
}

impl StatusText {
    /// Severity as the mavlink enum.
    pub fn severity_enum(&self) -> MavSeverity {
        num_from_u8(self.severity)
    }
    /// Severity ≤ WARNING.
    pub fn is_warning(&self) -> bool {
        self.severity <= MavSeverity::MAV_SEVERITY_WARNING as u8
    }
}

fn num_from_u8(v: u8) -> MavSeverity {
    use MavSeverity::*;
    match v {
        0 => MAV_SEVERITY_EMERGENCY,
        1 => MAV_SEVERITY_ALERT,
        2 => MAV_SEVERITY_CRITICAL,
        3 => MAV_SEVERITY_ERROR,
        4 => MAV_SEVERITY_WARNING,
        5 => MAV_SEVERITY_NOTICE,
        6 => MAV_SEVERITY_INFO,
        _ => MAV_SEVERITY_DEBUG,
    }
}

struct Partial {
    severity: u8,
    chunks: Vec<(u8, String)>,
    started: Instant,
}

/// Reassembles chunked STATUSTEXT. Feed every STATUSTEXT; complete messages come out.
pub struct StatusTextAssembler {
    partial: HashMap<(u8, u8, u16), Partial>,
    timeout: Duration,
}

impl Default for StatusTextAssembler {
    fn default() -> Self {
        Self::new()
    }
}

impl StatusTextAssembler {
    /// New assembler with a 2 s timeout for incomplete chunk sequences.
    pub fn new() -> Self {
        StatusTextAssembler {
            partial: HashMap::new(),
            timeout: Duration::from_secs(2),
        }
    }

    /// Process one STATUSTEXT; returns the completed messages (0, 1 or – when stale partials are flushed – more).
    pub fn push(
        &mut self,
        sysid: u8,
        compid: u8,
        d: &STATUSTEXT_DATA,
        now: Instant,
    ) -> Vec<StatusText> {
        let mut out = self.flush_stale(now);
        let bytes: &[u8] = &d.text[..];
        let full_chunk = !bytes.contains(&0);
        let text = crate::util::chars_to_string(&d.text);
        let severity = d.severity as u8;
        if d.id == 0 {
            out.push(StatusText {
                sysid,
                compid,
                severity,
                text,
                received: Some(now),
            });
            return out;
        }
        let key = (sysid, compid, d.id);
        let p = self.partial.entry(key).or_insert_with(|| Partial {
            severity,
            chunks: Vec::new(),
            started: now,
        });
        if !p.chunks.iter().any(|(s, _)| *s == d.chunk_seq) {
            p.chunks.push((d.chunk_seq, text));
        }
        if !full_chunk {
            if let Some(p) = self.partial.remove(&key) {
                out.push(Self::join(sysid, compid, p, now));
            }
        }
        out
    }

    fn join(sysid: u8, compid: u8, mut p: Partial, now: Instant) -> StatusText {
        p.chunks.sort_by_key(|(s, _)| *s);
        let text: String = p.chunks.into_iter().map(|(_, t)| t).collect();
        StatusText {
            sysid,
            compid,
            severity: p.severity,
            text,
            received: Some(now),
        }
    }

    /// Emit partial messages older than the timeout (what arrived so far).
    pub fn flush_stale(&mut self, now: Instant) -> Vec<StatusText> {
        let stale: Vec<_> = self
            .partial
            .iter()
            .filter(|(_, p)| now.saturating_duration_since(p.started) > self.timeout)
            .map(|(k, _)| *k)
            .collect();
        let mut out = Vec::new();
        for k in stale {
            if let Some(p) = self.partial.remove(&k) {
                out.push(Self::join(k.0, k.1, p, now));
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn st(text: &str, id: u16, seq: u8) -> STATUSTEXT_DATA {
        STATUSTEXT_DATA {
            severity: MavSeverity::MAV_SEVERITY_WARNING,
            text: crate::util::string_to_chars(text),
            id,
            chunk_seq: seq,
        }
    }

    #[test]
    fn single_and_chunked() {
        let mut a = StatusTextAssembler::default();
        let now = Instant::now();
        let r = a.push(1, 1, &st("PreArm: GPS", 0, 0), now);
        assert_eq!(r.len(), 1);
        assert_eq!(r[0].text, "PreArm: GPS");
        assert!(r[0].is_warning());
        assert_eq!(r[0].severity_enum(), MavSeverity::MAV_SEVERITY_WARNING);
        let first = "A".repeat(50);
        let second = "B".repeat(50);
        // out of order chunks + duplicate
        assert!(a.push(1, 1, &st(&second, 7, 1), now).is_empty());
        assert!(a.push(1, 1, &st(&first, 7, 0), now).is_empty());
        assert!(a.push(1, 1, &st(&first, 7, 0), now).is_empty());
        let r = a.push(1, 1, &st("end", 7, 2), now);
        assert_eq!(r.len(), 1);
        assert_eq!(r[0].text, format!("{first}{second}end"));
    }

    #[test]
    fn stale_flush() {
        let mut a = StatusTextAssembler::new();
        let t0 = Instant::now();
        assert!(a.push(1, 1, &st(&"X".repeat(50), 3, 0), t0).is_empty());
        let r = a.flush_stale(t0 + Duration::from_secs(3));
        assert_eq!(r.len(), 1);
        assert_eq!(r[0].text.len(), 50);
        assert_eq!(num_from_u8(9), MavSeverity::MAV_SEVERITY_DEBUG);
    }
}
