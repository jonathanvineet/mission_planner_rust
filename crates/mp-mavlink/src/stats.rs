//! Link statistics: byte/packet rates, per-system packet loss from sequence gaps, heartbeat freshness.

use std::collections::{BTreeMap, HashMap, VecDeque};
use std::time::{Duration, Instant};

/// Sliding-window rate meter (events and bytes per second).
#[derive(Debug, Clone)]
pub struct RateMeter {
    window: Duration,
    samples: VecDeque<(Instant, u64)>,
}

impl Default for RateMeter {
    fn default() -> Self {
        Self::new(Duration::from_secs(2))
    }
}

impl RateMeter {
    /// Meter averaging over `window`.
    pub fn new(window: Duration) -> Self {
        Self {
            window: window.max(Duration::from_millis(10)),
            samples: VecDeque::new(),
        }
    }
    /// Record `amount` at `now`.
    pub fn add(&mut self, now: Instant, amount: u64) {
        self.samples.push_back((now, amount));
        self.prune(now);
    }
    fn prune(&mut self, now: Instant) {
        while let Some(&(t, _)) = self.samples.front() {
            if now.saturating_duration_since(t) > self.window {
                self.samples.pop_front();
            } else {
                break;
            }
        }
    }
    /// (amount per second, events per second) over the window ending at `now`.
    pub fn rate(&mut self, now: Instant) -> (f64, f64) {
        self.prune(now);
        let secs = self.window.as_secs_f64();
        let total: u64 = self.samples.iter().map(|s| s.1).sum();
        (total as f64 / secs, self.samples.len() as f64 / secs)
    }
}

/// Packet loss for one sender (sysid), aggregated over its components.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LossStats {
    pub received: u64,
    pub lost: u64,
    /// 0..=100
    pub percent: f32,
}

/// Tracks sequence numbers per (sysid, compid) and counts gaps.
#[derive(Debug, Clone, Default)]
pub struct SequenceTracker {
    last: HashMap<(u32, u8), u8>,
    per_sys: BTreeMap<u32, (u64, u64)>,
}

impl SequenceTracker {
    /// Empty tracker.
    pub fn new() -> Self {
        Self::default()
    }
    /// Record a received sequence number; returns how many packets were deemed lost before it.
    pub fn record(&mut self, sysid: u32, compid: u8, seq: u8) -> u64 {
        let entry = self.per_sys.entry(sysid).or_insert((0, 0));
        entry.0 += 1;
        let lost = match self.last.insert((sysid, compid), seq) {
            None => 0,
            Some(prev) => {
                let gap = seq.wrapping_sub(prev).wrapping_sub(1);
                // a gap of >= 128 is a duplicate / reorder / sender restart, not loss
                if gap < 128 { u64::from(gap) } else { 0 }
            }
        };
        entry.1 += lost;
        lost
    }
    /// Loss per sysid.
    pub fn loss(&self) -> BTreeMap<u32, LossStats> {
        self.per_sys
            .iter()
            .map(|(&sys, &(rx, lost))| {
                let total = rx + lost;
                let percent = if total == 0 {
                    0.0
                } else {
                    (lost as f64 * 100.0 / total as f64) as f32
                };
                (
                    sys,
                    LossStats {
                        received: rx,
                        lost,
                        percent,
                    },
                )
            })
            .collect()
    }
}

/// Snapshot of a link's statistics.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LinkStats {
    pub rx_bytes: u64,
    pub tx_bytes: u64,
    pub rx_packets: u64,
    pub tx_packets: u64,
    pub rx_bytes_per_sec: f64,
    pub tx_bytes_per_sec: f64,
    pub rx_packets_per_sec: f64,
    pub tx_packets_per_sec: f64,
    pub crc_errors: u64,
    pub garbage_bytes: u64,
    pub unknown_msg_ids: u64,
    pub parse_errors: u64,
    /// Frames dropped by the signing policy (bad signature, replay or unsigned when not allowed).
    pub signature_rejects: u64,
    pub loss: BTreeMap<u32, LossStats>,
    /// Overall loss percentage across all senders.
    pub loss_percent: f32,
    pub last_heartbeat: Option<Instant>,
    pub last_heartbeat_by_sysid: BTreeMap<u32, Instant>,
    pub last_rx: Option<Instant>,
    /// Transport is currently connected (TCP client), bound (UDP/TCP server) or open (serial).
    pub connected: bool,
    pub reconnects: u64,
    /// Known remote peers (UDP server learned endpoints, TCP server clients).
    pub peers: usize,
    /// Serial baud rate in use (after autodetect).
    pub baud: Option<u32>,
}

/// Mutable accumulator behind [`LinkStats`].
#[derive(Debug, Clone, Default)]
pub struct StatsTracker {
    pub(crate) s: LinkStats,
    rx_rate: RateMeter,
    tx_rate: RateMeter,
    rx_pkt_rate: RateMeter,
    seq: SequenceTracker,
}

impl StatsTracker {
    /// Fresh tracker.
    pub fn new() -> Self {
        Self::default()
    }
    /// Bytes arrived from the transport.
    pub fn on_rx_bytes(&mut self, now: Instant, n: usize) {
        self.s.rx_bytes += n as u64;
        self.rx_rate.add(now, n as u64);
        self.s.last_rx = Some(now);
    }
    /// A valid frame was accepted.
    pub fn on_rx_packet(
        &mut self,
        now: Instant,
        sysid: u32,
        compid: u8,
        seq: u8,
        is_heartbeat: bool,
    ) {
        self.s.rx_packets += 1;
        self.rx_pkt_rate.add(now, 1);
        self.seq.record(sysid, compid, seq);
        if is_heartbeat {
            self.s.last_heartbeat = Some(now);
            self.s.last_heartbeat_by_sysid.insert(sysid, now);
        }
    }
    /// Bytes/packet written.
    pub fn on_tx(&mut self, now: Instant, n: usize) {
        self.s.tx_bytes += n as u64;
        self.s.tx_packets += 1;
        self.tx_rate.add(now, n as u64);
    }
    /// Snapshot with rates computed at `now`.
    pub fn snapshot(&mut self, now: Instant) -> LinkStats {
        let mut s = self.s.clone();
        let (rb, _) = self.rx_rate.rate(now);
        let (tb, tp) = self.tx_rate.rate(now);
        s.rx_bytes_per_sec = rb;
        s.tx_bytes_per_sec = tb;
        s.tx_packets_per_sec = tp;
        s.loss = self.seq.loss();
        let (rx, lost) = s
            .loss
            .values()
            .fold((0u64, 0u64), |a, l| (a.0 + l.received, a.1 + l.lost));
        s.loss_percent = if rx + lost == 0 {
            0.0
        } else {
            (lost as f64 * 100.0 / (rx + lost) as f64) as f32
        };
        s.rx_packets_per_sec = self.rx_pkt_rate.rate(now).1;
        s
    }
    /// Mark connection state.
    pub fn set_connected(&mut self, connected: bool) {
        self.s.connected = connected;
    }
    /// Count a reconnect.
    pub fn on_reconnect(&mut self) {
        self.s.reconnects += 1;
    }
    /// Count a frame dropped by signing policy.
    pub fn on_signature_reject(&mut self) {
        self.s.signature_rejects += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rate_meter_windows() {
        let t0 = Instant::now();
        let mut m = RateMeter::new(Duration::from_secs(1));
        m.add(t0, 100);
        m.add(t0, 100);
        let (b, e) = m.rate(t0);
        assert!((b - 200.0).abs() < 1e-9 && (e - 2.0).abs() < 1e-9);
        let (b, _) = m.rate(t0 + Duration::from_secs(3));
        assert_eq!(b, 0.0);
        let _ = RateMeter::default();
    }

    #[test]
    fn sequence_gaps_and_wrap() {
        let mut t = SequenceTracker::new();
        assert_eq!(t.record(1, 1, 250), 0);
        assert_eq!(t.record(1, 1, 251), 0);
        assert_eq!(t.record(1, 1, 254), 2);
        assert_eq!(t.record(1, 1, 1), 2); // wrap 254 -> 1 skips 255, 0
        assert_eq!(t.record(1, 1, 1), 0); // duplicate is not loss
        assert_eq!(t.record(1, 1, 0), 0); // reorder is not loss
        t.record(2, 1, 0);
        let l = t.loss();
        assert_eq!(l[&1].lost, 4);
        assert_eq!(l[&1].received, 6);
        assert!((l[&1].percent - 40.0).abs() < 0.01);
        assert_eq!(l[&2].lost, 0);
    }

    #[test]
    fn tracker_snapshot() {
        let now = Instant::now();
        let mut s = StatsTracker::new();
        s.on_rx_bytes(now, 50);
        s.on_rx_packet(now, 1, 1, 0, true);
        s.on_rx_packet(now, 1, 1, 2, false);
        s.on_tx(now, 20);
        s.set_connected(true);
        s.on_reconnect();
        s.on_signature_reject();
        let snap = s.snapshot(now);
        assert_eq!(snap.rx_bytes, 50);
        assert_eq!(snap.rx_packets, 2);
        assert_eq!(snap.tx_packets, 1);
        assert!(snap.connected);
        assert_eq!(snap.reconnects, 1);
        assert_eq!(snap.signature_rejects, 1);
        assert!(snap.last_heartbeat.is_some());
        assert!((snap.loss_percent - 33.333).abs() < 0.01);
        assert!(
            snap.rx_packets_per_sec > 0.0
                && snap.tx_bytes_per_sec > 0.0
                && snap.rx_bytes_per_sec > 0.0
        );
    }
}
