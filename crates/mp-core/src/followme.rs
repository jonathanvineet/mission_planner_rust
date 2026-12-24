//! Follow-Me (MP `FollowMe`): GCS position from an NMEA source (GGA/RMC) → guided position targets for the
//! vehicle at a fixed rate (MP default 0.5 Hz), at a set altitude above home, optionally offset
//! north/east from the GCS. No fix (GGA quality 0 / RMC 'V') ⇒ nothing is sent.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use crossbeam_channel::Receiver;
use serde::{Deserialize, Serialize};

use crate::commands::Commands;
use crate::error::Result;
use crate::nmea::{NmeaFix, NmeaReader};
use crate::terrain::gps_offset;

/// Follow-Me settings.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct FollowMeConfig {
    /// Targets per second (MP: 0.5 Hz default; choices 0.1 … 10).
    pub rate_hz: f32,
    /// Target altitude above home (m). MP uses the current guided altitude; must be non-zero.
    pub alt_rel_m: f32,
    /// Offset of the target from the GCS (m).
    pub offset_north_m: f64,
    pub offset_east_m: f64,
}

impl Default for FollowMeConfig {
    fn default() -> Self {
        FollowMeConfig {
            rate_hz: 0.5,
            alt_rel_m: 20.0,
            offset_north_m: 0.0,
            offset_east_m: 0.0,
        }
    }
}

/// A guided target derived from the GCS position.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct FollowTarget {
    pub lat: f64,
    pub lon: f64,
    pub alt_rel_m: f32,
}

/// Follow-Me state machine (pure; drive it with bytes and a clock).
#[derive(Debug, Clone)]
pub struct FollowMe {
    pub cfg: FollowMeConfig,
    reader: NmeaReader,
    next_send: Option<Instant>,
    last: Option<FollowTarget>,
}

impl FollowMe {
    pub fn new(cfg: FollowMeConfig) -> Self {
        FollowMe {
            cfg,
            reader: NmeaReader::new(),
            next_send: None,
            last: None,
        }
    }

    /// Target for a GCS fix (offset applied).
    pub fn target_for(&self, fix: &NmeaFix) -> FollowTarget {
        let (lat, lon) = if self.cfg.offset_north_m != 0.0 || self.cfg.offset_east_m != 0.0 {
            gps_offset(
                fix.lat,
                fix.lon,
                self.cfg.offset_east_m,
                self.cfg.offset_north_m,
            )
        } else {
            (fix.lat, fix.lon)
        };
        FollowTarget {
            lat,
            lon,
            alt_rel_m: self.cfg.alt_rel_m,
        }
    }

    /// Latest GCS fix.
    pub fn gcs_fix(&self) -> Option<NmeaFix> {
        self.reader.fix()
    }

    /// Last target produced.
    pub fn last_target(&self) -> Option<FollowTarget> {
        self.last
    }

    /// Feed NMEA bytes; returns a target when one is due (rate-limited) and the GCS has a fix.
    pub fn feed(&mut self, bytes: &[u8], now: Instant) -> Option<FollowTarget> {
        self.reader.push(bytes);
        self.poll(now)
    }

    /// Return a target if one is due now.
    pub fn poll(&mut self, now: Instant) -> Option<FollowTarget> {
        let fix = self.reader.fix()?;
        if fix.lat == 0.0 && fix.lon == 0.0 || self.cfg.alt_rel_m == 0.0 {
            return None;
        }
        if self.next_send.is_some_and(|t| now < t) {
            return None;
        }
        let rate = if self.cfg.rate_hz.is_finite() && self.cfg.rate_hz > 0.0 {
            self.cfg.rate_hz
        } else {
            0.5
        };
        self.next_send = Some(now + Duration::from_secs_f32(1.0 / rate));
        let t = self.target_for(&fix);
        self.last = Some(t);
        Some(t)
    }

    /// Feed bytes and send the due target with `commands.guided_goto`.
    pub fn feed_and_send(
        &mut self,
        bytes: &[u8],
        now: Instant,
        commands: &Commands,
    ) -> Result<Option<FollowTarget>> {
        match self.feed(bytes, now) {
            Some(t) => commands
                .guided_goto(t.lat, t.lon, t.alt_rel_m)
                .map(|_| Some(t)),
            None => Ok(None),
        }
    }
}

/// Running Follow-Me thread.
pub struct FollowMeHandle {
    stop: Arc<AtomicBool>,
    sent: Arc<AtomicU64>,
    thread: Option<JoinHandle<()>>,
}

impl FollowMeHandle {
    /// Targets sent so far.
    pub fn sent(&self) -> u64 {
        self.sent.load(Ordering::SeqCst)
    }

    pub fn stop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(h) = self.thread.take() {
            let _ = h.join();
        }
    }
}

impl Drop for FollowMeHandle {
    fn drop(&mut self) {
        self.stop();
    }
}

/// Run Follow-Me on a background thread fed with raw NMEA bytes (serial/UDP reader pushes into `source`).
pub fn spawn_follow_me(
    commands: Commands,
    source: Receiver<Vec<u8>>,
    cfg: FollowMeConfig,
) -> FollowMeHandle {
    let stop = Arc::new(AtomicBool::new(false));
    let sent = Arc::new(AtomicU64::new(0));
    let (s2, n2) = (stop.clone(), sent.clone());
    let thread = std::thread::Builder::new()
        .name("mp-core:followme".into())
        .spawn(move || {
            let mut fm = FollowMe::new(cfg);
            while !s2.load(Ordering::SeqCst) {
                let bytes = match source.recv_timeout(Duration::from_millis(50)) {
                    Ok(b) => b,
                    Err(crossbeam_channel::RecvTimeoutError::Timeout) => Vec::new(),
                    Err(crossbeam_channel::RecvTimeoutError::Disconnected) => return,
                };
                match fm.feed_and_send(&bytes, Instant::now(), &commands) {
                    Ok(Some(_)) => {
                        n2.fetch_add(1, Ordering::SeqCst);
                    }
                    Ok(None) => {}
                    Err(e) => log::warn!("follow-me: {e}"),
                }
            }
        })
        .map_err(|e| log::error!("follow-me thread: {e}"))
        .ok();
    FollowMeHandle { stop, sent, thread }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nmea::sentence;
    use crate::testing::{FakeConfig, conn_pair};

    fn gga(lat: &str, ns: &str, q: u8) -> Vec<u8> {
        sentence(&format!(
            "GPGGA,120000,{lat},{ns},14909.000,E,{q},10,0.8,600.0,M,0.0,M,,"
        ))
        .into_bytes()
    }

    #[test]
    fn rate_limit_fix_and_offset() {
        let mut fm = FollowMe::new(FollowMeConfig {
            rate_hz: 2.0,
            offset_north_m: 100.0,
            ..Default::default()
        });
        let t0 = Instant::now();
        assert!(fm.feed(&gga("3521.000", "S", 0), t0).is_none());
        let a = fm.feed(&gga("3521.000", "S", 1), t0).unwrap();
        assert!((a.lat - (-35.35 + (100.0f64 / 6_378_100.0).to_degrees())).abs() < 1e-6);
        assert_eq!(a.alt_rel_m, 20.0);
        assert!(
            fm.feed(&gga("3521.000", "S", 1), t0 + Duration::from_millis(100))
                .is_none()
        );
        assert!(fm.feed(&[], t0 + Duration::from_millis(501)).is_some());
        assert_eq!(fm.last_target().map(|t| t.alt_rel_m), Some(20.0));
        assert!(fm.gcs_fix().is_some());
        let mut z = FollowMe::new(FollowMeConfig {
            alt_rel_m: 0.0,
            ..Default::default()
        });
        assert!(z.feed(&gga("3521.000", "S", 1), t0).is_none());
    }

    #[test]
    fn thread_sends_guided_targets() {
        let (conn, fake) = conn_pair(FakeConfig::default());
        let cmds = Commands::new(conn, None);
        let (tx, rx) = crossbeam_channel::unbounded();
        let mut h = spawn_follow_me(
            cmds,
            rx,
            FollowMeConfig {
                rate_hz: 20.0,
                ..Default::default()
            },
        );
        for _ in 0..10 {
            tx.send(gga("3521.000", "S", 1)).unwrap();
            std::thread::sleep(Duration::from_millis(60));
        }
        let mut n = 0;
        while fake.state().position_targets < 3 && n < 100 {
            std::thread::sleep(Duration::from_millis(10));
            n += 1;
        }
        assert!(h.sent() >= 3);
        assert!(fake.state().position_targets >= 3);
        h.stop();
    }
}
