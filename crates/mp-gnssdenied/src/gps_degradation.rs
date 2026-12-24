//! GPS degradation detector: position jumps, velocity inconsistency, satellite / HDOP collapse, fix loss,
//! GPS⇄VO disagreement, spoofing heuristics (consistent drifting offset, accel-vs-GPS mismatch, altitude
//! and clock anomalies) and jamming. Alert levels with hysteresis.

use std::collections::VecDeque;

use serde::{Deserialize, Serialize};

use crate::frames::Ned;

/// GPS fix as seen by the GCS, already converted to the local NED frame.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct GpsSample {
    /// GCS time (s).
    pub t: f64,
    pub pos: Ned,
    pub vel: Ned,
    /// GPS_FIX_TYPE: 0/1 no fix, 2 2D, 3 3D, 4 DGPS, 5 RTK float, 6 RTK fixed.
    pub fix_type: u8,
    pub sats: u8,
    pub hdop: f64,
    /// GPS time of week / epoch time (s) if available, for clock checks.
    pub gps_time_s: Option<f64>,
    /// Receiver jamming indicator 0..255 if available.
    pub jamming_indicator: Option<u8>,
}

/// Barometric height above origin (m, up positive).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct BaroSample {
    pub t: f64,
    pub height_m: f64,
}

/// Earth-frame linear acceleration (gravity removed), m/s².
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct AccelSample {
    pub t: f64,
    pub accel: Ned,
}

/// Visual-odometry position in the local NED frame.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct VoSample {
    pub t: f64,
    pub pos: Ned,
    /// ODOMETRY quality (-1 failed .. 100), if available.
    pub quality: Option<i8>,
}

#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize, Default,
)]
pub enum AlertLevel {
    #[default]
    Normal,
    Caution,
    Warning,
    Critical,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum FindingKind {
    FixLost,
    PositionJump,
    VelocityInconsistent,
    SatelliteCollapse,
    HdopHigh,
    GpsVoDisagreement,
    SpoofConsistentOffset,
    SpoofAccelMismatch,
    SpoofAltitudeAnomaly,
    SpoofClockAnomaly,
    Jamming,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Finding {
    pub kind: FindingKind,
    pub level: AlertLevel,
    pub detail: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DetectorConfig {
    pub jump_m: f64,
    pub vel_inconsistency_m_s: f64,
    pub min_sats: u8,
    pub sat_drop: u8,
    pub hdop_caution: f64,
    pub hdop_warning: f64,
    pub vo_disagree_warning_m: f64,
    pub vo_disagree_critical_m: f64,
    /// Minimum drift slope (m/s) for the slow-spoof heuristic.
    pub spoof_slope_m_s: f64,
    pub spoof_window_s: f64,
    pub accel_mismatch_m_s2: f64,
    pub alt_anomaly_m: f64,
    pub clock_anomaly_s: f64,
    pub jamming_indicator: u8,
    /// Raw level must persist this long before the alert is raised (s).
    pub raise_s: f64,
    /// Raw level must stay lower this long before the alert is lowered (s).
    pub clear_s: f64,
    /// GPS older than this counts as lost (s).
    pub gps_timeout_s: f64,
}

impl Default for DetectorConfig {
    fn default() -> Self {
        Self {
            jump_m: 10.0,
            vel_inconsistency_m_s: 3.0,
            min_sats: 6,
            sat_drop: 5,
            hdop_caution: 2.0,
            hdop_warning: 4.0,
            vo_disagree_warning_m: 5.0,
            vo_disagree_critical_m: 15.0,
            spoof_slope_m_s: 0.15,
            spoof_window_s: 10.0,
            accel_mismatch_m_s2: 3.0,
            alt_anomaly_m: 15.0,
            clock_anomaly_s: 0.5,
            jamming_indicator: 80,
            raise_s: 0.6,
            clear_s: 5.0,
            gps_timeout_s: 1.5,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DegradationStatus {
    /// Alert level after hysteresis.
    pub level: AlertLevel,
    /// Instantaneous level from the latest findings.
    pub raw_level: AlertLevel,
    pub findings: Vec<Finding>,
    /// Time the current level was entered.
    pub since: f64,
}

impl DegradationStatus {
    /// True while GPS should not be trusted for navigation.
    pub fn gps_untrusted(&self) -> bool {
        self.level >= AlertLevel::Warning
    }
}

/// The detector. Feed samples as they arrive, call [`GpsDegradationDetector::evaluate`] at any rate.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GpsDegradationDetector {
    pub config: DetectorConfig,
    last_gps: Option<GpsSample>,
    sats_hist: VecDeque<(f64, u8)>,
    /// (t, gps-vo offset)
    offset_hist: VecDeque<(f64, Ned)>,
    offset_baseline: Option<Ned>,
    last_vo: Option<VoSample>,
    accel_hist: VecDeque<AccelSample>,
    gps_vel_hist: VecDeque<(f64, Ned)>,
    alt_baseline: Option<f64>,
    last_baro: Option<BaroSample>,
    active: Vec<(Finding, f64)>,
    level: AlertLevel,
    since: f64,
    pending: Option<(AlertLevel, f64)>,
}

/// How long a one-shot finding (jump, clock) stays active (s).
const LATCH_S: f64 = 2.0;

impl GpsDegradationDetector {
    pub fn new(config: DetectorConfig) -> Self {
        Self {
            config,
            last_gps: None,
            sats_hist: VecDeque::new(),
            offset_hist: VecDeque::new(),
            offset_baseline: None,
            last_vo: None,
            accel_hist: VecDeque::new(),
            gps_vel_hist: VecDeque::new(),
            alt_baseline: None,
            last_baro: None,
            active: Vec::new(),
            level: AlertLevel::Normal,
            since: 0.0,
            pending: None,
        }
    }

    fn raise(&mut self, kind: FindingKind, level: AlertLevel, detail: String, t: f64) {
        self.active.retain(|(f, _)| f.kind != kind);
        self.active.push((
            Finding {
                kind,
                level,
                detail,
            },
            t,
        ));
    }

    fn clear(&mut self, kind: FindingKind) {
        self.active.retain(|(f, _)| f.kind != kind);
    }

    /// True while the detector considers GPS healthy enough to learn baselines.
    fn healthy(&self) -> bool {
        self.level == AlertLevel::Normal
            && self
                .active
                .iter()
                .all(|(f, _)| f.level < AlertLevel::Warning)
    }

    pub fn push_gps(&mut self, s: GpsSample) {
        let c = self.config.clone();
        let t = s.t;
        // Fix
        if s.fix_type < 3 {
            self.raise(
                FindingKind::FixLost,
                AlertLevel::Critical,
                format!("GPS fix type {} (no 3D fix).", s.fix_type),
                t,
            );
        } else {
            self.clear(FindingKind::FixLost);
        }
        let has_fix = s.fix_type >= 3 && s.pos.is_finite();
        // Jump / velocity consistency vs previous fix
        if let Some(p) = self.last_gps.filter(|p| p.fix_type >= 3 && has_fix) {
            let dt = t - p.t;
            if dt > 0.0 && dt < 2.0 {
                let predicted = p.pos.add(&p.vel.scale(dt));
                let jump = s.pos.distance_xy(&predicted);
                if jump > c.jump_m {
                    self.raise(
                        FindingKind::PositionJump,
                        AlertLevel::Warning,
                        format!("GPS position jumped {jump:.1} m."),
                        t,
                    );
                }
                let implied = s.pos.sub(&p.pos).scale(1.0 / dt);
                let mean_vel = s.vel.add(&p.vel).scale(0.5);
                let err = implied.sub(&mean_vel).norm_xy();
                if err > c.vel_inconsistency_m_s && jump <= c.jump_m {
                    self.raise(
                        FindingKind::VelocityInconsistent,
                        AlertLevel::Caution,
                        format!("GPS velocity disagrees with position change by {err:.1} m/s."),
                        t,
                    );
                } else {
                    self.clear(FindingKind::VelocityInconsistent);
                }
                // Clock: GPS time should advance like the local clock.
                if let (Some(g0), Some(g1)) = (p.gps_time_s, s.gps_time_s) {
                    let skew = (g1 - g0) - dt;
                    if skew.abs() > c.clock_anomaly_s {
                        self.raise(
                            FindingKind::SpoofClockAnomaly,
                            AlertLevel::Warning,
                            format!("GPS clock jumped {skew:+.2} s relative to local time."),
                            t,
                        );
                    }
                }
            }
        }
        // Satellites
        self.sats_hist.push_back((t, s.sats));
        while self.sats_hist.front().is_some_and(|(t0, _)| *t0 < t - 5.0) {
            self.sats_hist.pop_front();
        }
        let max_recent = self
            .sats_hist
            .iter()
            .map(|(_, n)| *n)
            .max()
            .unwrap_or(s.sats);
        if s.sats < c.min_sats {
            self.raise(
                FindingKind::SatelliteCollapse,
                AlertLevel::Warning,
                format!("Only {} satellites.", s.sats),
                t,
            );
        } else if max_recent.saturating_sub(s.sats) >= c.sat_drop {
            self.raise(
                FindingKind::SatelliteCollapse,
                AlertLevel::Caution,
                format!("Satellites dropped from {max_recent} to {}.", s.sats),
                t,
            );
        } else {
            self.clear(FindingKind::SatelliteCollapse);
        }
        // HDOP
        if !s.hdop.is_finite() || s.hdop > c.hdop_warning {
            self.raise(
                FindingKind::HdopHigh,
                AlertLevel::Warning,
                format!("HDOP {:.1}.", s.hdop),
                t,
            );
        } else if s.hdop > c.hdop_caution {
            self.raise(
                FindingKind::HdopHigh,
                AlertLevel::Caution,
                format!("HDOP {:.1}.", s.hdop),
                t,
            );
        } else {
            self.clear(FindingKind::HdopHigh);
        }
        // Jamming: explicit indicator, or simultaneous fix loss + sat collapse + HDOP rise.
        let indicator = s
            .jamming_indicator
            .is_some_and(|j| j >= c.jamming_indicator);
        let pattern = s.fix_type < 3 && max_recent.saturating_sub(s.sats) >= c.sat_drop;
        if indicator || pattern {
            self.raise(
                FindingKind::Jamming,
                AlertLevel::Critical,
                if indicator {
                    "Receiver reports jamming.".into()
                } else {
                    "Satellites and fix lost together: likely jamming.".into()
                },
                t,
            );
        } else if s.fix_type >= 3 && s.sats >= c.min_sats {
            self.clear(FindingKind::Jamming);
        }
        // Velocity history for accel comparison
        if has_fix {
            self.gps_vel_hist.push_back((t, s.vel));
            while self
                .gps_vel_hist
                .front()
                .is_some_and(|(t0, _)| *t0 < t - 1.5)
            {
                self.gps_vel_hist.pop_front();
            }
            self.check_accel(t);
            // Altitude vs baro
            if let Some(b) = self.last_baro.filter(|b| (b.t - t).abs() < 1.0) {
                let diff = -s.pos.d - b.height_m;
                match self.alt_baseline {
                    None => self.alt_baseline = Some(diff),
                    Some(base) => {
                        let dev = diff - base;
                        if dev.abs() > c.alt_anomaly_m {
                            self.raise(
                                FindingKind::SpoofAltitudeAnomaly,
                                AlertLevel::Warning,
                                format!("GPS height differs from baro by {dev:+.1} m."),
                                t,
                            );
                        } else {
                            self.clear(FindingKind::SpoofAltitudeAnomaly);
                            if self.healthy() {
                                self.alt_baseline = Some(base * 0.99 + diff * 0.01);
                            }
                        }
                    }
                }
            }
            self.compare_vo(s, t);
        }
        self.last_gps = Some(s);
    }

    fn check_accel(&mut self, t: f64) {
        let (Some(first), Some(last)) = (
            self.gps_vel_hist.front().copied(),
            self.gps_vel_hist.back().copied(),
        ) else {
            return;
        };
        let dt = last.0 - first.0;
        if dt < 1.0 {
            return;
        }
        let gps_acc = last.1.sub(&first.1).scale(1.0 / dt);
        let imu: Vec<&AccelSample> = self
            .accel_hist
            .iter()
            .filter(|a| a.t >= first.0 && a.t <= last.0)
            .collect();
        if imu.len() < 3 {
            return;
        }
        let n = imu.len() as f64;
        let mean = imu
            .iter()
            .fold(Ned::ZERO, |acc, a| acc.add(&a.accel))
            .scale(1.0 / n);
        let err = gps_acc.sub(&mean).norm_xy();
        if err > self.config.accel_mismatch_m_s2 {
            self.raise(
                FindingKind::SpoofAccelMismatch,
                AlertLevel::Warning,
                format!("GPS-derived acceleration differs from the IMU by {err:.1} m/s²."),
                t,
            );
        } else {
            self.clear(FindingKind::SpoofAccelMismatch);
        }
    }

    fn compare_vo(&mut self, s: GpsSample, t: f64) {
        let c = self.config.clone();
        let Some(vo) = self
            .last_vo
            .filter(|v| (v.t - t).abs() < 0.5 && v.quality.is_none_or(|q| q >= 30))
        else {
            return;
        };
        let offset = s.pos.sub(&vo.pos);
        let Some(base) = self.offset_baseline else {
            self.offset_baseline = Some(offset);
            return;
        };
        let dev = offset.sub(&base);
        let dist = dev.norm_xy();
        self.offset_hist.push_back((t, dev));
        while self
            .offset_hist
            .front()
            .is_some_and(|(t0, _)| *t0 < t - c.spoof_window_s)
        {
            self.offset_hist.pop_front();
        }
        if dist > c.vo_disagree_critical_m {
            self.raise(
                FindingKind::GpsVoDisagreement,
                AlertLevel::Critical,
                format!("GPS and VO disagree by {dist:.1} m."),
                t,
            );
        } else if dist > c.vo_disagree_warning_m {
            self.raise(
                FindingKind::GpsVoDisagreement,
                AlertLevel::Warning,
                format!("GPS and VO disagree by {dist:.1} m."),
                t,
            );
        } else {
            self.clear(FindingKind::GpsVoDisagreement);
        }
        // Slow-spoof: deviation growing steadily (linear, low noise) over the window.
        if let Some((slope, r2)) = linear_fit(&self.offset_hist) {
            let span = self.offset_hist.back().map(|x| x.0).unwrap_or(t)
                - self.offset_hist.front().map(|x| x.0).unwrap_or(t);
            if span > c.spoof_window_s * 0.6 && slope > c.spoof_slope_m_s && r2 > 0.9 && dist > 2.0
            {
                self.raise(
                    FindingKind::SpoofConsistentOffset,
                    AlertLevel::Warning,
                    format!("GPS is drifting smoothly away from VO at {slope:.2} m/s: possible spoofing."),
                    t,
                );
            } else if dist < 1.0 {
                self.clear(FindingKind::SpoofConsistentOffset);
            }
        }
        // Learn slow VO drift while everything is healthy.
        if self.healthy() && dist < 1.0 {
            self.offset_baseline = Some(base.scale(0.98).add(&offset.scale(0.02)));
        }
    }

    pub fn push_vo(&mut self, s: VoSample) {
        if s.pos.is_finite() {
            self.last_vo = Some(s);
        }
    }

    /// Forget the GPS⇄VO baseline (call after a VO reset or a deliberate re-alignment).
    pub fn reset_vo_baseline(&mut self) {
        self.offset_baseline = None;
        self.offset_hist.clear();
        self.clear(FindingKind::GpsVoDisagreement);
        self.clear(FindingKind::SpoofConsistentOffset);
    }

    pub fn push_accel(&mut self, s: AccelSample) {
        if !s.accel.is_finite() {
            return;
        }
        self.accel_hist.push_back(s);
        while self.accel_hist.front().is_some_and(|a| a.t < s.t - 5.0) {
            self.accel_hist.pop_front();
        }
    }

    pub fn push_baro(&mut self, s: BaroSample) {
        if s.height_m.is_finite() {
            self.last_baro = Some(s);
        }
    }

    /// Current status with hysteresis at time `now`.
    pub fn evaluate(&mut self, now: f64) -> DegradationStatus {
        let c = &self.config;
        // Expire latched one-shot findings.
        self.active.retain(|(f, t)| {
            !matches!(
                f.kind,
                FindingKind::PositionJump
                    | FindingKind::SpoofClockAnomaly
                    | FindingKind::SpoofAccelMismatch
            ) || now - t < LATCH_S
        });
        let mut findings: Vec<Finding> = self.active.iter().map(|(f, _)| f.clone()).collect();
        match self.last_gps {
            None => findings.push(Finding {
                kind: FindingKind::FixLost,
                level: AlertLevel::Critical,
                detail: "No GPS data.".into(),
            }),
            Some(g) if now - g.t > c.gps_timeout_s => findings.push(Finding {
                kind: FindingKind::FixLost,
                level: AlertLevel::Critical,
                detail: format!("No GPS data for {:.1} s.", now - g.t),
            }),
            _ => {}
        }
        let raw = findings
            .iter()
            .map(|f| f.level)
            .max()
            .unwrap_or(AlertLevel::Normal);
        if raw == self.level {
            self.pending = None;
        } else {
            let (lvl, t0) = match self.pending {
                Some((l, t0)) if l == raw => (l, t0),
                _ => (raw, now),
            };
            self.pending = Some((lvl, t0));
            let hold = if raw > self.level {
                c.raise_s
            } else {
                c.clear_s
            };
            if now - t0 >= hold {
                self.level = raw;
                self.since = now;
                self.pending = None;
            }
        }
        findings.sort_by_key(|f| std::cmp::Reverse(f.level));
        DegradationStatus {
            level: self.level,
            raw_level: raw,
            findings,
            since: self.since,
        }
    }
}

/// Least-squares slope (m/s) and r² of |offset| over time.
fn linear_fit(h: &VecDeque<(f64, Ned)>) -> Option<(f64, f64)> {
    if h.len() < 5 {
        return None;
    }
    let n = h.len() as f64;
    let xs: Vec<f64> = h.iter().map(|(t, _)| *t).collect();
    let ys: Vec<f64> = h.iter().map(|(_, o)| o.norm_xy()).collect();
    let mx = xs.iter().sum::<f64>() / n;
    let my = ys.iter().sum::<f64>() / n;
    let sxy: f64 = xs.iter().zip(&ys).map(|(x, y)| (x - mx) * (y - my)).sum();
    let sxx: f64 = xs.iter().map(|x| (x - mx).powi(2)).sum();
    let syy: f64 = ys.iter().map(|y| (y - my).powi(2)).sum();
    if sxx <= 0.0 || syy <= 0.0 {
        return None;
    }
    let slope = sxy / sxx;
    Some((slope, (sxy * sxy) / (sxx * syy)))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gps(t: f64, n: f64) -> GpsSample {
        GpsSample {
            t,
            pos: Ned::new(n, 0.0, -10.0),
            vel: Ned::new(1.0, 0.0, 0.0),
            fix_type: 3,
            sats: 14,
            hdop: 0.8,
            gps_time_s: Some(1000.0 + t),
            jamming_indicator: Some(10),
        }
    }

    /// Feed `secs` of healthy flight at 5 Hz moving north at 1 m/s, with VO and IMU.
    fn healthy(d: &mut GpsDegradationDetector, t0: f64, secs: f64) -> f64 {
        let mut t = t0;
        while t < t0 + secs {
            d.push_accel(AccelSample {
                t,
                accel: Ned::ZERO,
            });
            d.push_baro(BaroSample { t, height_m: 10.0 });
            d.push_vo(VoSample {
                t,
                pos: Ned::new(t, 0.0, -10.0),
                quality: Some(90),
            });
            d.push_gps(gps(t, t));
            d.evaluate(t);
            t += 0.2;
        }
        t
    }

    #[test]
    fn healthy_stays_normal() {
        let mut d = GpsDegradationDetector::new(DetectorConfig::default());
        assert_eq!(d.evaluate(0.0).raw_level, AlertLevel::Critical); // no GPS yet
        let t = healthy(&mut d, 0.0, 20.0);
        let s = d.evaluate(t);
        assert_eq!(s.level, AlertLevel::Normal, "{s:?}");
        assert!(!s.gps_untrusted());
    }

    #[test]
    fn jamming_detected_within_bound() {
        let mut d = GpsDegradationDetector::new(DetectorConfig::default());
        let mut t = healthy(&mut d, 0.0, 10.0);
        let jam_start = t;
        let mut alerted = None;
        while t < jam_start + 5.0 {
            d.push_gps(GpsSample {
                t,
                fix_type: 1,
                sats: 2,
                hdop: 99.0,
                jamming_indicator: Some(200),
                ..gps(t, t)
            });
            let s = d.evaluate(t);
            if s.level >= AlertLevel::Critical && alerted.is_none() {
                alerted = Some(t - jam_start);
                assert!(s.findings.iter().any(|f| f.kind == FindingKind::Jamming));
                assert!(s.findings.iter().any(|f| f.kind == FindingKind::FixLost));
            }
            t += 0.2;
        }
        let dt = alerted.unwrap();
        assert!(dt <= 1.0, "alert after {dt}");
        // GPS stops entirely -> still critical via timeout
        assert_eq!(d.evaluate(t + 3.0).level, AlertLevel::Critical);
        // recovery lowers only after clear_s
        let t2 = t + 3.0;
        let mut tt = t2;
        let mut lowered = None;
        while tt < t2 + 10.0 {
            d.push_vo(VoSample {
                t: tt,
                pos: Ned::new(tt, 0.0, -10.0),
                quality: Some(90),
            });
            d.push_gps(gps(tt, tt));
            let s = d.evaluate(tt);
            if s.level == AlertLevel::Normal && lowered.is_none() {
                lowered = Some(tt - t2);
            }
            tt += 0.2;
        }
        let l = lowered.unwrap();
        assert!((5.0..7.0).contains(&l), "lowered after {l}");
    }

    #[test]
    fn jump_and_velocity_inconsistency() {
        let mut d = GpsDegradationDetector::new(DetectorConfig::default());
        let t = healthy(&mut d, 0.0, 5.0);
        d.push_gps(gps(t, t + 50.0));
        let s = d.evaluate(t);
        assert!(
            s.findings
                .iter()
                .any(|f| f.kind == FindingKind::PositionJump),
            "{s:?}"
        );
        // jump latches then expires
        assert!(
            d.evaluate(t + 3.0)
                .findings
                .iter()
                .all(|f| f.kind != FindingKind::PositionJump)
        );
        let mut d = GpsDegradationDetector::new(DetectorConfig::default());
        let t = healthy(&mut d, 0.0, 5.0);
        d.push_gps(GpsSample {
            vel: Ned::new(-10.0, 0.0, 0.0),
            ..gps(t, t)
        });
        assert!(
            d.evaluate(t)
                .findings
                .iter()
                .any(|f| f.kind == FindingKind::VelocityInconsistent)
        );
    }

    #[test]
    fn sats_hdop_findings() {
        let mut d = GpsDegradationDetector::new(DetectorConfig::default());
        let t = healthy(&mut d, 0.0, 5.0);
        d.push_gps(GpsSample {
            sats: 8,
            hdop: 3.0,
            ..gps(t, t)
        });
        let s = d.evaluate(t);
        assert!(s.findings.iter().any(|f| f.kind == FindingKind::SatelliteCollapse && f.level == AlertLevel::Caution));
        assert!(
            s.findings
                .iter()
                .any(|f| f.kind == FindingKind::HdopHigh && f.level == AlertLevel::Caution)
        );
        d.push_gps(GpsSample {
            sats: 4,
            hdop: 6.0,
            ..gps(t + 0.2, t + 0.2)
        });
        let s = d.evaluate(t + 0.2);
        assert_eq!(s.raw_level, AlertLevel::Warning);
        assert_eq!(s.level, AlertLevel::Normal); // not yet: hysteresis
        d.push_gps(GpsSample {
            sats: 4,
            hdop: 6.0,
            ..gps(t + 1.0, t + 1.0)
        });
        assert_eq!(d.evaluate(t + 1.0).level, AlertLevel::Warning);
    }

    #[test]
    fn slow_spoof_drift_detected() {
        let mut d = GpsDegradationDetector::new(DetectorConfig::default());
        let mut t = healthy(&mut d, 0.0, 10.0);
        let start = t;
        let mut detected = None;
        while t < start + 40.0 {
            let drift = 0.5 * (t - start); // 0.5 m/s east
            d.push_accel(AccelSample {
                t,
                accel: Ned::ZERO,
            });
            d.push_vo(VoSample {
                t,
                pos: Ned::new(t, 0.0, -10.0),
                quality: Some(90),
            });
            d.push_gps(GpsSample {
                pos: Ned::new(t, drift, -10.0),
                vel: Ned::new(1.0, 0.5, 0.0),
                ..gps(t, t)
            });
            let s = d.evaluate(t);
            if detected.is_none()
                && s.findings
                    .iter()
                    .any(|f| f.kind == FindingKind::SpoofConsistentOffset)
            {
                detected = Some(t - start);
            }
            t += 0.2;
        }
        let dt = detected.expect("spoof detected");
        assert!(dt < 15.0, "{dt}");
        assert!(d.evaluate(t).level >= AlertLevel::Warning);
        d.reset_vo_baseline();
        assert!(
            d.evaluate(t)
                .findings
                .iter()
                .all(|f| f.kind != FindingKind::GpsVoDisagreement)
        );
    }

    #[test]
    fn accel_alt_clock_anomalies() {
        let mut d = GpsDegradationDetector::new(DetectorConfig::default());
        let mut t = healthy(&mut d, 0.0, 5.0);
        // GPS claims 5 m/s² acceleration while IMU says 0
        let t0 = t;
        let mut found = false;
        while t < t0 + 2.0 {
            let v = 1.0 + 5.0 * (t - t0);
            d.push_accel(AccelSample {
                t,
                accel: Ned::ZERO,
            });
            d.push_gps(GpsSample {
                vel: Ned::new(v, 0.0, 0.0),
                pos: Ned::new(t, 0.0, -10.0),
                ..gps(t, t)
            });
            found |= d
                .evaluate(t)
                .findings
                .iter()
                .any(|f| f.kind == FindingKind::SpoofAccelMismatch);
            t += 0.2;
        }
        assert!(found);
        // altitude anomaly
        d.push_baro(BaroSample { t, height_m: 10.0 });
        d.push_gps(GpsSample {
            pos: Ned::new(t, 0.0, -40.0),
            ..gps(t, t)
        });
        assert!(
            d.evaluate(t)
                .findings
                .iter()
                .any(|f| f.kind == FindingKind::SpoofAltitudeAnomaly)
        );
        // clock anomaly
        t += 0.2;
        d.push_gps(GpsSample {
            gps_time_s: Some(5000.0),
            ..gps(t, t)
        });
        assert!(
            d.evaluate(t)
                .findings
                .iter()
                .any(|f| f.kind == FindingKind::SpoofClockAnomaly)
        );
        // non-finite inputs ignored
        d.push_accel(AccelSample {
            t,
            accel: Ned::new(f64::NAN, 0.0, 0.0),
        });
        d.push_baro(BaroSample {
            t,
            height_m: f64::NAN,
        });
        d.push_vo(VoSample {
            t,
            pos: Ned::new(f64::NAN, 0.0, 0.0),
            quality: None,
        });
    }

    #[test]
    fn linear_fit_edge_cases() {
        let mut h = VecDeque::new();
        assert!(linear_fit(&h).is_none());
        for i in 0..10 {
            h.push_back((f64::from(i), Ned::new(f64::from(i) * 2.0, 0.0, 0.0)));
        }
        let (s, r2) = linear_fit(&h).unwrap();
        assert!((s - 2.0).abs() < 1e-9 && (r2 - 1.0).abs() < 1e-9);
        let flat: VecDeque<(f64, Ned)> = (0..10).map(|i| (f64::from(i), Ned::ZERO)).collect();
        assert!(linear_fit(&flat).is_none());
    }
}
