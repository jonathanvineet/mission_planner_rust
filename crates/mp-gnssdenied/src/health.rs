//! Estimator health: rolling statistics over EKF_STATUS_REPORT variances and flags, innovations, and the
//! external-nav (VIO / SLAM) stream (quality, feature count, update rate, latency, drift vs GPS, resets).
//! Produces a green / amber / red grade with human-readable reasons, and ring buffers for plotting.

use std::collections::VecDeque;

use serde::{Deserialize, Serialize};

use crate::frames::Ned;

/// Fixed-capacity FIFO; pushing when full drops the oldest element.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RingBuffer<T> {
    buf: VecDeque<T>,
    cap: usize,
}

impl<T: Clone> RingBuffer<T> {
    /// Capacity 0 is raised to 1.
    pub fn new(cap: usize) -> Self {
        let cap = cap.max(1);
        Self {
            buf: VecDeque::with_capacity(cap),
            cap,
        }
    }
    pub fn push(&mut self, v: T) {
        if self.buf.len() == self.cap {
            self.buf.pop_front();
        }
        self.buf.push_back(v);
    }
    pub fn len(&self) -> usize {
        self.buf.len()
    }
    pub fn is_empty(&self) -> bool {
        self.buf.is_empty()
    }
    pub fn capacity(&self) -> usize {
        self.cap
    }
    pub fn latest(&self) -> Option<&T> {
        self.buf.back()
    }
    pub fn oldest(&self) -> Option<&T> {
        self.buf.front()
    }
    pub fn iter(&self) -> impl DoubleEndedIterator<Item = &T> {
        self.buf.iter()
    }
    pub fn to_vec(&self) -> Vec<T> {
        self.buf.iter().cloned().collect()
    }
    pub fn clear(&mut self) {
        self.buf.clear();
    }
}

/// Summary statistics of a set of values.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Stats {
    pub count: usize,
    pub mean: f64,
    pub std: f64,
    pub min: f64,
    pub max: f64,
}

/// Compute statistics of finite values (non-finite are skipped).
pub fn stats(values: impl IntoIterator<Item = f64>) -> Stats {
    let v: Vec<f64> = values.into_iter().filter(|x| x.is_finite()).collect();
    if v.is_empty() {
        return Stats::default();
    }
    let n = v.len() as f64;
    let mean = v.iter().sum::<f64>() / n;
    let var = v.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / n;
    Stats {
        count: v.len(),
        mean,
        std: var.sqrt(),
        min: v.iter().copied().fold(f64::INFINITY, f64::min),
        max: v.iter().copied().fold(f64::NEG_INFINITY, f64::max),
    }
}

/// Time series `(t, value)` with a fixed capacity, windowed stats and rate.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Series {
    pub data: RingBuffer<(f64, f64)>,
}

impl Series {
    pub fn new(cap: usize) -> Self {
        Self {
            data: RingBuffer::new(cap),
        }
    }
    pub fn push(&mut self, t: f64, v: f64) {
        self.data.push((t, v));
    }
    /// Stats of samples with `t >= now - window`.
    pub fn window_stats(&self, now: f64, window: f64) -> Stats {
        stats(
            self.data
                .iter()
                .filter(|(t, _)| *t >= now - window)
                .map(|(_, v)| *v),
        )
    }
    /// Samples per second over the window (counts samples in `(now - window, now]`).
    pub fn rate_hz(&self, now: f64, window: f64) -> f64 {
        if window <= 0.0 {
            return 0.0;
        }
        let n = self
            .data
            .iter()
            .filter(|(t, _)| *t > now - window && *t <= now)
            .count();
        n as f64 / window
    }
    pub fn last(&self) -> Option<(f64, f64)> {
        self.data.latest().copied()
    }
    pub fn points(&self) -> Vec<(f64, f64)> {
        self.data.to_vec()
    }
}

/// EKF_STATUS_REPORT flag bits (same values as MAVLink `EKF_STATUS_FLAGS`).
pub mod ekf_flags {
    pub const ATTITUDE: u16 = 1;
    pub const VELOCITY_HORIZ: u16 = 2;
    pub const VELOCITY_VERT: u16 = 4;
    pub const POS_HORIZ_REL: u16 = 8;
    pub const POS_HORIZ_ABS: u16 = 16;
    pub const POS_VERT_ABS: u16 = 32;
    pub const POS_VERT_AGL: u16 = 64;
    pub const CONST_POS_MODE: u16 = 128;
    pub const PRED_POS_HORIZ_REL: u16 = 256;
    pub const PRED_POS_HORIZ_ABS: u16 = 512;
    pub const UNINITIALIZED: u16 = 1024;
    pub const GPS_GLITCHING: u16 = 32768;
}

/// One EKF_STATUS_REPORT. Variances are the normalised test ratios ArduPilot reports (1.0 = at the gate).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct EkfSample {
    pub t: f64,
    pub velocity_variance: f32,
    pub pos_horiz_variance: f32,
    pub pos_vert_variance: f32,
    pub compass_variance: f32,
    pub terrain_alt_variance: f32,
    pub flags: u16,
}

impl EkfSample {
    pub fn has(&self, flag: u16) -> bool {
        self.flags & flag == flag
    }
    /// Largest of velocity / horizontal / vertical / compass variances.
    pub fn max_variance(&self) -> f32 {
        [
            self.velocity_variance,
            self.pos_horiz_variance,
            self.pos_vert_variance,
            self.compass_variance,
        ]
        .into_iter()
        .filter(|v| v.is_finite())
        .fold(0.0, f32::max)
    }
}

/// One external-nav sample (VISION_POSITION_ESTIMATE / ODOMETRY), converted to local NED.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct VisionSample {
    /// Receive time on the GCS clock (s).
    pub t: f64,
    /// Sensor timestamp on the same clock if time-synced (s); latency = t - sample_time.
    pub sample_time: Option<f64>,
    pub pos: Ned,
    /// ODOMETRY.quality: 0..=100, -1 = failed / tracking lost.
    pub quality: Option<i8>,
    /// Tracked feature count if the companion reports it.
    pub features: Option<u32>,
    pub reset_counter: Option<u8>,
}

/// A GPS position in the same local NED frame, used as the drift reference.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct GpsRefSample {
    pub t: f64,
    pub pos: Ned,
    /// True only for a good 3D fix.
    pub good: bool,
}

/// Innovation test ratios (1.0 = at the gate).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct InnovationSample {
    pub t: f64,
    pub pos_ratio: f32,
    pub vel_ratio: f32,
}

/// Traffic-light grade (ordered: Green < Amber < Red).
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize, Default,
)]
pub enum Grade {
    #[default]
    Green,
    Amber,
    Red,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Reason {
    pub grade: Grade,
    pub text: String,
}

/// Thresholds; defaults follow Mission Planner's EKF window colours (0.5 amber, 0.8 red) and common
/// companion-computer guidance (VIO ≥ 15 Hz, latency < 150 ms).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HealthThresholds {
    pub variance_amber: f32,
    pub variance_red: f32,
    pub ekf_stale_s: f64,
    /// If true, missing external nav is itself a problem.
    pub expect_vision: bool,
    pub vision_rate_amber_hz: f64,
    pub vision_rate_red_hz: f64,
    pub vision_stale_s: f64,
    pub quality_amber: f64,
    pub quality_red: f64,
    pub features_amber: f64,
    pub features_red: f64,
    pub latency_amber_ms: f64,
    pub latency_red_ms: f64,
    pub jitter_amber_ms: f64,
    pub drift_amber_m: f64,
    pub drift_red_m: f64,
    pub innovation_amber: f32,
    pub innovation_red: f32,
    /// Window for rates and means (s).
    pub window_s: f64,
}

impl Default for HealthThresholds {
    fn default() -> Self {
        Self {
            variance_amber: 0.5,
            variance_red: 0.8,
            ekf_stale_s: 2.0,
            expect_vision: false,
            vision_rate_amber_hz: 15.0,
            vision_rate_red_hz: 5.0,
            vision_stale_s: 0.5,
            quality_amber: 60.0,
            quality_red: 30.0,
            features_amber: 50.0,
            features_red: 20.0,
            latency_amber_ms: 150.0,
            latency_red_ms: 300.0,
            jitter_amber_ms: 30.0,
            drift_amber_m: 2.0,
            drift_red_m: 5.0,
            innovation_amber: 0.7,
            innovation_red: 1.0,
            window_s: 2.0,
        }
    }
}

/// Numbers shown next to the grade.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct HealthMetrics {
    pub max_variance: f32,
    pub vision_rate_hz: f64,
    pub latency_ms: Option<f64>,
    pub jitter_ms: Option<f64>,
    pub quality: Option<f64>,
    pub features: Option<f64>,
    /// VIO-vs-GPS drift since the last baseline (m).
    pub drift_m: Option<f64>,
    pub drift_rate_m_s: Option<f64>,
    pub resets: u32,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HealthReport {
    pub grade: Grade,
    pub reasons: Vec<Reason>,
    pub metrics: HealthMetrics,
}

/// Plot channels available from [`EstimatorHealth::series`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Channel {
    VelocityVariance,
    PosHorizVariance,
    PosVertVariance,
    CompassVariance,
    VisionQuality,
    VisionFeatures,
    VisionLatencyMs,
    DriftM,
    PosInnovation,
    VelInnovation,
}

/// Rolling estimator-health monitor.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EstimatorHealth {
    pub thresholds: HealthThresholds,
    last_ekf: Option<EkfSample>,
    vel_var: Series,
    posh_var: Series,
    posv_var: Series,
    compass_var: Series,
    vision_t: Series,
    quality: Series,
    features: Series,
    latency: Series,
    drift: Series,
    pos_innov: Series,
    vel_innov: Series,
    last_vision: Option<VisionSample>,
    last_gps: Option<GpsRefSample>,
    drift_baseline: Option<(f64, Ned)>,
    resets: u32,
    reset_times: RingBuffer<f64>,
}

impl EstimatorHealth {
    /// `capacity` = samples kept per channel for plotting.
    pub fn new(thresholds: HealthThresholds, capacity: usize) -> Self {
        Self {
            thresholds,
            last_ekf: None,
            vel_var: Series::new(capacity),
            posh_var: Series::new(capacity),
            posv_var: Series::new(capacity),
            compass_var: Series::new(capacity),
            vision_t: Series::new(capacity),
            quality: Series::new(capacity),
            features: Series::new(capacity),
            latency: Series::new(capacity),
            drift: Series::new(capacity),
            pos_innov: Series::new(capacity),
            vel_innov: Series::new(capacity),
            last_vision: None,
            last_gps: None,
            drift_baseline: None,
            resets: 0,
            reset_times: RingBuffer::new(64),
        }
    }

    pub fn push_ekf(&mut self, s: EkfSample) {
        self.vel_var.push(s.t, f64::from(s.velocity_variance));
        self.posh_var.push(s.t, f64::from(s.pos_horiz_variance));
        self.posv_var.push(s.t, f64::from(s.pos_vert_variance));
        self.compass_var.push(s.t, f64::from(s.compass_variance));
        self.last_ekf = Some(s);
    }

    pub fn push_innovation(&mut self, s: InnovationSample) {
        self.pos_innov.push(s.t, f64::from(s.pos_ratio));
        self.vel_innov.push(s.t, f64::from(s.vel_ratio));
    }

    pub fn push_gps(&mut self, s: GpsRefSample) {
        self.last_gps = Some(s);
    }

    pub fn push_vision(&mut self, s: VisionSample) {
        if let (Some(prev), Some(rc)) = (
            self.last_vision.and_then(|v| v.reset_counter),
            s.reset_counter,
        ) {
            if prev != rc {
                self.resets += 1;
                self.reset_times.push(s.t);
                self.drift_baseline = None;
            }
        }
        self.vision_t.push(s.t, 1.0);
        if let Some(q) = s.quality {
            self.quality.push(s.t, f64::from(q));
        }
        if let Some(f) = s.features {
            self.features.push(s.t, f64::from(f));
        }
        if let Some(st) = s.sample_time {
            self.latency.push(s.t, (s.t - st) * 1000.0);
        }
        if let Some(g) = self.last_gps.filter(|g| g.good && (g.t - s.t).abs() < 0.5) {
            let offset = s.pos.sub(&g.pos);
            match self.drift_baseline {
                None => self.drift_baseline = Some((s.t, offset)),
                Some((_, base)) => self.drift.push(s.t, offset.sub(&base).norm_xy()),
            }
        }
        self.last_vision = Some(s);
    }

    /// Re-baseline drift (e.g. after the operator confirms alignment).
    pub fn reset_drift(&mut self) {
        self.drift_baseline = None;
        self.drift.data.clear();
    }

    /// Points for a plot channel.
    pub fn series(&self, ch: Channel) -> Vec<(f64, f64)> {
        match ch {
            Channel::VelocityVariance => self.vel_var.points(),
            Channel::PosHorizVariance => self.posh_var.points(),
            Channel::PosVertVariance => self.posv_var.points(),
            Channel::CompassVariance => self.compass_var.points(),
            Channel::VisionQuality => self.quality.points(),
            Channel::VisionFeatures => self.features.points(),
            Channel::VisionLatencyMs => self.latency.points(),
            Channel::DriftM => self.drift.points(),
            Channel::PosInnovation => self.pos_innov.points(),
            Channel::VelInnovation => self.vel_innov.points(),
        }
    }

    /// Grade the estimator at time `now`.
    pub fn report(&self, now: f64) -> HealthReport {
        let th = &self.thresholds;
        let w = th.window_s;
        let mut reasons: Vec<Reason> = Vec::new();
        let mut add = |g: Grade, t: String| reasons.push(Reason { grade: g, text: t });
        let mut m = HealthMetrics {
            resets: self.resets,
            ..Default::default()
        };

        match self.last_ekf {
            None => add(Grade::Red, "No EKF status received yet.".into()),
            Some(e) if now - e.t > th.ekf_stale_s => {
                add(Grade::Red, format!("EKF status is {:.1} s old.", now - e.t))
            }
            Some(e) => {
                m.max_variance = e.max_variance();
                let names = [
                    ("velocity", e.velocity_variance),
                    ("horizontal position", e.pos_horiz_variance),
                    ("vertical position", e.pos_vert_variance),
                    ("compass", e.compass_variance),
                ];
                for (n, v) in names {
                    if v >= th.variance_red {
                        add(
                            Grade::Red,
                            format!("EKF {n} variance {v:.2} is above {:.2}.", th.variance_red),
                        );
                    } else if v >= th.variance_amber {
                        add(
                            Grade::Amber,
                            format!("EKF {n} variance {v:.2} is above {:.2}.", th.variance_amber),
                        );
                    }
                }
                if e.has(ekf_flags::UNINITIALIZED) {
                    add(Grade::Red, "EKF has never been healthy.".into());
                }
                if !e.has(ekf_flags::ATTITUDE) {
                    add(Grade::Red, "EKF attitude is not good.".into());
                }
                if e.flags & (ekf_flags::POS_HORIZ_REL | ekf_flags::POS_HORIZ_ABS) == 0 {
                    add(
                        Grade::Red,
                        "EKF has no horizontal position estimate (position modes unavailable)."
                            .into(),
                    );
                }
                if e.has(ekf_flags::CONST_POS_MODE) {
                    add(
                        Grade::Red,
                        "EKF is in constant-position mode (no aiding).".into(),
                    );
                }
                if e.has(ekf_flags::GPS_GLITCHING) {
                    add(Grade::Amber, "EKF reports a GPS glitch.".into());
                }
            }
        }

        let ip = self.pos_innov.window_stats(now, w);
        let iv = self.vel_innov.window_stats(now, w);
        for (name, s) in [("position", ip), ("velocity", iv)] {
            if s.count > 0 {
                let mx = s.max as f32;
                if mx >= th.innovation_red {
                    add(
                        Grade::Red,
                        format!("{name} innovations reached {mx:.2} of the gate."),
                    );
                } else if mx >= th.innovation_amber {
                    add(
                        Grade::Amber,
                        format!("{name} innovations reached {mx:.2} of the gate."),
                    );
                }
            }
        }

        let have_vision = !self.vision_t.data.is_empty();
        if have_vision || th.expect_vision {
            m.vision_rate_hz = self.vision_t.rate_hz(now, w);
            match self.vision_t.last() {
                None => add(Grade::Red, "No external-nav (VIO) data received.".into()),
                Some((t, _)) if now - t > th.vision_stale_s => add(
                    Grade::Red,
                    format!("External-nav data stopped {:.1} s ago.", now - t),
                ),
                _ => {
                    if m.vision_rate_hz < th.vision_rate_red_hz {
                        add(
                            Grade::Red,
                            format!(
                                "External-nav rate {:.1} Hz is below {:.0} Hz.",
                                m.vision_rate_hz, th.vision_rate_red_hz
                            ),
                        );
                    } else if m.vision_rate_hz < th.vision_rate_amber_hz {
                        add(
                            Grade::Amber,
                            format!(
                                "External-nav rate {:.1} Hz is below {:.0} Hz.",
                                m.vision_rate_hz, th.vision_rate_amber_hz
                            ),
                        );
                    }
                }
            }
            let q = self.quality.window_stats(now, w);
            if q.count > 0 {
                m.quality = Some(q.mean);
                if self.quality.last().is_some_and(|(_, v)| v < 0.0) {
                    add(Grade::Red, "VIO reports tracking lost (quality -1).".into());
                } else if q.mean < th.quality_red {
                    add(
                        Grade::Red,
                        format!(
                            "VIO quality {:.0}% is below {:.0}%.",
                            q.mean, th.quality_red
                        ),
                    );
                } else if q.mean < th.quality_amber {
                    add(
                        Grade::Amber,
                        format!(
                            "VIO quality {:.0}% is below {:.0}%.",
                            q.mean, th.quality_amber
                        ),
                    );
                }
            }
            let f = self.features.window_stats(now, w);
            if f.count > 0 {
                m.features = Some(f.mean);
                if f.mean < th.features_red {
                    add(
                        Grade::Red,
                        format!(
                            "Only {:.0} tracked features (need {:.0}).",
                            f.mean, th.features_red
                        ),
                    );
                } else if f.mean < th.features_amber {
                    add(
                        Grade::Amber,
                        format!("Only {:.0} tracked features.", f.mean),
                    );
                }
            }
            let l = self.latency.window_stats(now, w);
            if l.count > 0 {
                m.latency_ms = Some(l.mean);
                m.jitter_ms = Some(l.std);
                if l.mean > th.latency_red_ms {
                    add(
                        Grade::Red,
                        format!(
                            "External-nav latency {:.0} ms is above {:.0} ms.",
                            l.mean, th.latency_red_ms
                        ),
                    );
                } else if l.mean > th.latency_amber_ms {
                    add(
                        Grade::Amber,
                        format!(
                            "External-nav latency {:.0} ms is above {:.0} ms.",
                            l.mean, th.latency_amber_ms
                        ),
                    );
                }
                if l.std > th.jitter_amber_ms {
                    add(
                        Grade::Amber,
                        format!("External-nav latency jitter {:.0} ms.", l.std),
                    );
                }
            }
            if let Some((t, d)) = self.drift.last() {
                m.drift_m = Some(d);
                if let Some((t0, _)) = self.drift_baseline {
                    if t > t0 {
                        m.drift_rate_m_s = Some(d / (t - t0));
                    }
                }
                if d > th.drift_red_m {
                    add(Grade::Red, format!("VIO has drifted {d:.1} m from GPS."));
                } else if d > th.drift_amber_m {
                    add(Grade::Amber, format!("VIO has drifted {d:.1} m from GPS."));
                }
            }
            let recent = self.reset_times.iter().filter(|t| **t > now - 10.0).count();
            if recent > 0 {
                add(
                    Grade::Amber,
                    format!("VIO reset {recent} time(s) in the last 10 s."),
                );
            }
        }

        let grade = reasons
            .iter()
            .map(|r| r.grade)
            .max()
            .unwrap_or(Grade::Green);
        reasons.sort_by_key(|r| std::cmp::Reverse(r.grade));
        HealthReport {
            grade,
            reasons,
            metrics: m,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    fn good_ekf(t: f64) -> EkfSample {
        EkfSample {
            t,
            velocity_variance: 0.1,
            pos_horiz_variance: 0.1,
            pos_vert_variance: 0.1,
            compass_variance: 0.1,
            terrain_alt_variance: 0.0,
            flags: ekf_flags::ATTITUDE
                | ekf_flags::VELOCITY_HORIZ
                | ekf_flags::POS_HORIZ_REL
                | ekf_flags::POS_HORIZ_ABS,
        }
    }

    #[test]
    fn ring_buffer_behaviour() {
        let mut r = RingBuffer::new(0);
        assert_eq!(r.capacity(), 1);
        r.push(1);
        r.push(2);
        assert_eq!(r.to_vec(), vec![2]);
        let mut r = RingBuffer::new(3);
        assert!(r.is_empty());
        for i in 0..5 {
            r.push(i);
        }
        assert_eq!(r.len(), 3);
        assert_eq!(r.latest(), Some(&4));
        assert_eq!(r.oldest(), Some(&2));
        assert_eq!(r.iter().copied().collect::<Vec<_>>(), vec![2, 3, 4]);
        r.clear();
        assert!(r.is_empty());
    }

    #[test]
    fn stats_and_series() {
        let s = stats([1.0, 2.0, 3.0, f64::NAN]);
        assert_eq!(s.count, 3);
        assert_relative_eq!(s.mean, 2.0);
        assert_relative_eq!(s.min, 1.0);
        assert_relative_eq!(s.max, 3.0);
        assert!(s.std > 0.8 && s.std < 0.83);
        assert_eq!(stats([]).count, 0);
        let mut se = Series::new(100);
        for i in 0..20 {
            se.push(f64::from(i) * 0.1, f64::from(i));
        }
        assert_relative_eq!(se.rate_hz(1.9, 1.0), 10.0);
        assert_eq!(se.rate_hz(1.9, 0.0), 0.0);
        assert_eq!(se.window_stats(1.9, 0.25).count, 3);
        assert_eq!(se.last().map(|p| p.1), Some(19.0));
        assert_eq!(se.points().len(), 20);
    }

    #[test]
    fn ekf_sample_helpers() {
        let e = good_ekf(0.0);
        assert!(e.has(ekf_flags::ATTITUDE));
        assert!(!e.has(ekf_flags::CONST_POS_MODE));
        let mut e2 = e;
        e2.compass_variance = 0.9;
        e2.velocity_variance = f32::NAN;
        assert_relative_eq!(e2.max_variance(), 0.9);
    }

    #[test]
    fn green_when_healthy_and_red_when_missing() {
        let mut h = EstimatorHealth::new(HealthThresholds::default(), 500);
        assert_eq!(h.report(0.0).grade, Grade::Red);
        h.push_ekf(good_ekf(1.0));
        let r = h.report(1.1);
        assert_eq!(r.grade, Grade::Green, "{:?}", r.reasons);
        assert_eq!(h.report(5.0).grade, Grade::Red);
        let th = HealthThresholds {
            expect_vision: true,
            ..Default::default()
        };
        let mut h2 = EstimatorHealth::new(th, 10);
        h2.push_ekf(good_ekf(0.0));
        assert!(
            h2.report(0.1)
                .reasons
                .iter()
                .any(|r| r.text.contains("No external-nav"))
        );
    }

    #[test]
    fn variance_and_flag_grading() {
        let mut h = EstimatorHealth::new(HealthThresholds::default(), 100);
        let mut e = good_ekf(0.0);
        e.pos_horiz_variance = 0.6;
        e.flags |= ekf_flags::GPS_GLITCHING;
        h.push_ekf(e);
        let r = h.report(0.0);
        assert_eq!(r.grade, Grade::Amber);
        assert!(
            r.reasons
                .iter()
                .any(|x| x.text.contains("horizontal position variance"))
        );
        e.velocity_variance = 0.95;
        e.flags = ekf_flags::CONST_POS_MODE | ekf_flags::UNINITIALIZED;
        h.push_ekf(e);
        let r = h.report(0.0);
        assert_eq!(r.grade, Grade::Red);
        assert!(
            r.reasons
                .iter()
                .any(|x| x.text.contains("constant-position"))
        );
        assert!(
            r.reasons
                .iter()
                .any(|x| x.text.contains("never been healthy"))
        );
        assert!(r.reasons.iter().any(|x| x.text.contains("attitude")));
        assert!(
            r.reasons
                .iter()
                .any(|x| x.text.contains("no horizontal position"))
        );
        assert_eq!(r.reasons[0].grade, Grade::Red);
        assert_relative_eq!(r.metrics.max_variance, 0.95);
        assert_eq!(h.series(Channel::VelocityVariance).len(), 2);
        assert_eq!(h.series(Channel::PosHorizVariance).len(), 2);
        assert_eq!(h.series(Channel::PosVertVariance).len(), 2);
        assert_eq!(h.series(Channel::CompassVariance).len(), 2);
    }

    #[test]
    fn innovation_grading() {
        let mut h = EstimatorHealth::new(HealthThresholds::default(), 100);
        h.push_ekf(good_ekf(0.0));
        h.push_innovation(InnovationSample {
            t: 0.0,
            pos_ratio: 0.8,
            vel_ratio: 0.1,
        });
        assert_eq!(h.report(0.0).grade, Grade::Amber);
        h.push_innovation(InnovationSample {
            t: 0.1,
            pos_ratio: 0.1,
            vel_ratio: 1.2,
        });
        assert_eq!(h.report(0.1).grade, Grade::Red);
        assert_eq!(h.series(Channel::PosInnovation).len(), 2);
        assert_eq!(h.series(Channel::VelInnovation).len(), 2);
    }

    #[allow(clippy::too_many_arguments)]
    fn feed_vision(
        h: &mut EstimatorHealth,
        t0: f64,
        secs: f64,
        hz: f64,
        q: i8,
        feats: u32,
        lat: f64,
        drift_per_s: f64,
    ) {
        let n = (secs * hz) as usize;
        for i in 0..n {
            let t = t0 + i as f64 / hz;
            h.push_ekf(good_ekf(t));
            let gps = Ned::new(t, 0.0, 0.0);
            h.push_gps(GpsRefSample {
                t,
                pos: gps,
                good: true,
            });
            h.push_vision(VisionSample {
                t,
                sample_time: Some(t - lat),
                pos: Ned::new(t + drift_per_s * (t - t0), 0.0, 0.0),
                quality: Some(q),
                features: Some(feats),
                reset_counter: Some(0),
            });
        }
    }

    #[test]
    fn vision_metrics_green() {
        let mut h = EstimatorHealth::new(HealthThresholds::default(), 1000);
        feed_vision(&mut h, 0.0, 3.0, 30.0, 90, 200, 0.03, 0.0);
        let r = h.report(2.99);
        assert_eq!(r.grade, Grade::Green, "{:?}", r.reasons);
        assert!(r.metrics.vision_rate_hz > 25.0);
        assert!((r.metrics.latency_ms.unwrap() - 30.0).abs() < 1.0);
        assert!(r.metrics.drift_m.unwrap() < 0.01);
        assert_eq!(h.series(Channel::VisionQuality).len(), 90);
        assert_eq!(h.series(Channel::VisionFeatures).len(), 90);
        assert_eq!(h.series(Channel::VisionLatencyMs).len(), 90);
    }

    #[test]
    fn vision_problems_detected() {
        let mut h = EstimatorHealth::new(HealthThresholds::default(), 1000);
        feed_vision(&mut h, 0.0, 10.0, 8.0, 40, 30, 0.2, 0.8);
        let r = h.report(9.9);
        let txt: Vec<&str> = r.reasons.iter().map(|x| x.text.as_str()).collect();
        assert!(txt.iter().any(|t| t.contains("rate")), "{txt:?}");
        assert!(txt.iter().any(|t| t.contains("quality")));
        assert!(txt.iter().any(|t| t.contains("features")));
        assert!(txt.iter().any(|t| t.contains("latency")));
        assert!(txt.iter().any(|t| t.contains("drifted")));
        assert_eq!(r.grade, Grade::Red);
        assert!(r.metrics.drift_rate_m_s.unwrap() > 0.5);
        assert!(!h.series(Channel::DriftM).is_empty());
        h.reset_drift();
        assert!(h.series(Channel::DriftM).is_empty());
        // stale
        assert!(
            h.report(20.0)
                .reasons
                .iter()
                .any(|x| x.text.contains("stopped"))
        );
    }

    #[test]
    fn tracking_lost_and_resets() {
        let mut h = EstimatorHealth::new(HealthThresholds::default(), 100);
        h.push_ekf(good_ekf(0.0));
        h.push_vision(VisionSample {
            t: 0.0,
            quality: Some(80),
            reset_counter: Some(1),
            ..Default::default()
        });
        h.push_vision(VisionSample {
            t: 0.05,
            quality: Some(-1),
            reset_counter: Some(2),
            ..Default::default()
        });
        let r = h.report(0.06);
        assert!(r.reasons.iter().any(|x| x.text.contains("tracking lost")));
        assert!(r.reasons.iter().any(|x| x.text.contains("reset")));
        assert_eq!(r.metrics.resets, 1);
    }
}
