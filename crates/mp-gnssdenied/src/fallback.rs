//! Fallback state machine run by the GCS when GPS degrades: Hold / Land / Retrace (breadcrumb trail →
//! reverse path) / Switch to source set N, with optional automatic recovery. Outputs plain action enums
//! the caller turns into MAVLink (mode changes, `MAV_CMD_SET_EKF_SOURCE_SET`, Guided targets).

use serde::{Deserialize, Serialize};

use crate::frames::Ned;
use crate::gps_degradation::{AlertLevel, DegradationStatus};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum FallbackPolicy {
    /// Stop and hold position (Brake/Loiter) on the non-GPS source.
    Hold,
    /// Land in place.
    Land,
    /// Fly back along the recorded breadcrumb trail.
    Retrace,
    /// Only switch the EKF to this source set and carry on.
    SwitchSource(u8),
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum FallbackAction {
    /// Send MAV_CMD_SET_EKF_SOURCE_SET with this set.
    SwitchSourceSet(u8),
    /// Change to a position-hold mode (Copter: Brake then Loiter; Plane/Rover: Loiter/Hold).
    Hold,
    /// Change to Land.
    Land,
    /// Switch to Guided and fly these local-NED points in order.
    FollowPath(Vec<Ned>),
    /// Message for the operator.
    Notify(String),
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FallbackConfig {
    pub policy: FallbackPolicy,
    /// Level that triggers the fallback.
    pub trigger: AlertLevel,
    /// Non-GPS source set to switch to before Hold / Land / Retrace (None = do not switch).
    pub nav_fallback_set: Option<u8>,
    /// Switch back automatically once GPS has been normal for `recover_after_s`.
    pub auto_recover: bool,
    pub recover_set: u8,
    pub recover_after_s: f64,
    /// Breadcrumb spacing (m) and maximum count.
    pub breadcrumb_spacing_m: f64,
    pub max_breadcrumbs: usize,
}

impl Default for FallbackConfig {
    fn default() -> Self {
        Self {
            policy: FallbackPolicy::SwitchSource(2),
            trigger: AlertLevel::Warning,
            nav_fallback_set: Some(2),
            auto_recover: false,
            recover_set: 1,
            recover_after_s: 10.0,
            breadcrumb_spacing_m: 2.0,
            max_breadcrumbs: 2000,
        }
    }
}

/// Positions recorded while GPS was healthy.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct Breadcrumbs {
    points: Vec<Ned>,
    spacing: f64,
    max: usize,
}

impl Breadcrumbs {
    pub fn new(spacing_m: f64, max: usize) -> Self {
        Self {
            points: Vec::new(),
            spacing: spacing_m.max(0.1),
            max: max.max(2),
        }
    }
    /// Record a position if it is at least `spacing` from the last one. When full, every other point is
    /// dropped (keeps the whole route at lower resolution). Returns true if stored.
    pub fn record(&mut self, p: Ned) -> bool {
        if !p.is_finite() {
            return false;
        }
        if self
            .points
            .last()
            .is_some_and(|l| l.distance(&p) < self.spacing)
        {
            return false;
        }
        if self.points.len() >= self.max {
            let mut keep = Vec::with_capacity(self.max / 2 + 1);
            for (i, q) in self.points.iter().enumerate() {
                if i % 2 == 0 {
                    keep.push(*q);
                }
            }
            self.points = keep;
        }
        self.points.push(p);
        true
    }
    pub fn points(&self) -> &[Ned] {
        &self.points
    }
    pub fn len(&self) -> usize {
        self.points.len()
    }
    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }
    pub fn clear(&mut self) {
        self.points.clear();
    }
    /// Path back to the first breadcrumb from `current`: reverse order, starting with the nearest
    /// crumb behind the vehicle (points ahead of the closest one are skipped).
    pub fn retrace_path(&self, current: Ned) -> Vec<Ned> {
        if self.points.is_empty() {
            return Vec::new();
        }
        let nearest = self
            .points
            .iter()
            .enumerate()
            .min_by(|a, b| {
                a.1.distance(&current)
                    .partial_cmp(&b.1.distance(&current))
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .map(|(i, _)| i)
            .unwrap_or(self.points.len() - 1);
        self.points[..=nearest].iter().rev().copied().collect()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum FallbackState {
    Monitoring,
    Engaged { since: f64 },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FallbackMachine {
    pub config: FallbackConfig,
    pub breadcrumbs: Breadcrumbs,
    state: FallbackState,
    normal_since: Option<f64>,
}

impl FallbackMachine {
    pub fn new(config: FallbackConfig) -> Self {
        let breadcrumbs = Breadcrumbs::new(config.breadcrumb_spacing_m, config.max_breadcrumbs);
        Self {
            config,
            breadcrumbs,
            state: FallbackState::Monitoring,
            normal_since: None,
        }
    }

    pub fn state(&self) -> FallbackState {
        self.state
    }

    /// Feed the detector status and the current local position. Returns actions to execute now.
    pub fn update(
        &mut self,
        now: f64,
        status: &DegradationStatus,
        position: Option<Ned>,
    ) -> Vec<FallbackAction> {
        let mut out = Vec::new();
        match self.state {
            FallbackState::Monitoring => {
                if status.level >= self.config.trigger {
                    self.state = FallbackState::Engaged { since: now };
                    self.normal_since = None;
                    let reason = status
                        .findings
                        .first()
                        .map(|f| f.detail.clone())
                        .unwrap_or_else(|| "GPS degraded".into());
                    out.push(FallbackAction::Notify(format!(
                        "GPS fallback ({:?}): {reason}",
                        self.config.policy
                    )));
                    match self.config.policy {
                        FallbackPolicy::SwitchSource(n) => {
                            out.push(FallbackAction::SwitchSourceSet(n))
                        }
                        FallbackPolicy::Hold => {
                            out.extend(
                                self.config
                                    .nav_fallback_set
                                    .map(FallbackAction::SwitchSourceSet),
                            );
                            out.push(FallbackAction::Hold);
                        }
                        FallbackPolicy::Land => {
                            out.extend(
                                self.config
                                    .nav_fallback_set
                                    .map(FallbackAction::SwitchSourceSet),
                            );
                            out.push(FallbackAction::Land);
                        }
                        FallbackPolicy::Retrace => {
                            out.extend(
                                self.config
                                    .nav_fallback_set
                                    .map(FallbackAction::SwitchSourceSet),
                            );
                            let path = position
                                .map(|p| self.breadcrumbs.retrace_path(p))
                                .unwrap_or_default();
                            if path.is_empty() {
                                out.push(FallbackAction::Notify(
                                    "No breadcrumbs recorded: holding instead of retracing.".into(),
                                ));
                                out.push(FallbackAction::Hold);
                            } else {
                                out.push(FallbackAction::FollowPath(path));
                            }
                        }
                    }
                } else if status.level == AlertLevel::Normal {
                    if let Some(p) = position {
                        self.breadcrumbs.record(p);
                    }
                }
            }
            FallbackState::Engaged { .. } => {
                if status.level == AlertLevel::Normal {
                    let since = *self.normal_since.get_or_insert(now);
                    if self.config.auto_recover && now - since >= self.config.recover_after_s {
                        self.state = FallbackState::Monitoring;
                        self.normal_since = None;
                        out.push(FallbackAction::SwitchSourceSet(self.config.recover_set));
                        out.push(FallbackAction::Notify(format!(
                            "GPS healthy for {:.0} s: back on source set {}.",
                            self.config.recover_after_s, self.config.recover_set
                        )));
                    }
                } else {
                    self.normal_since = None;
                }
            }
        }
        out
    }

    /// Operator acknowledges and re-arms monitoring without switching sources.
    pub fn reset(&mut self) {
        self.state = FallbackState::Monitoring;
        self.normal_since = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gps_degradation::{Finding, FindingKind};

    fn status(level: AlertLevel) -> DegradationStatus {
        DegradationStatus {
            level,
            raw_level: level,
            findings: vec![Finding {
                kind: FindingKind::Jamming,
                level,
                detail: "jam".into(),
            }],
            since: 0.0,
        }
    }

    #[test]
    fn breadcrumbs_spacing_cap_and_retrace() {
        let mut b = Breadcrumbs::new(2.0, 4);
        assert!(b.is_empty());
        assert!(b.record(Ned::ZERO));
        assert!(!b.record(Ned::new(1.0, 0.0, 0.0)));
        assert!(!b.record(Ned::new(f64::NAN, 0.0, 0.0)));
        for i in 1..=4 {
            b.record(Ned::new(f64::from(i) * 2.0, 0.0, 0.0));
        }
        // cap reached once -> decimated
        assert!(b.len() <= 4);
        assert_eq!(b.points()[0], Ned::ZERO);
        let path = b.retrace_path(Ned::new(8.5, 0.0, 0.0));
        assert_eq!(path.last(), Some(&Ned::ZERO));
        assert!(path.first().unwrap().n >= 6.0);
        b.clear();
        assert!(b.retrace_path(Ned::ZERO).is_empty());
    }

    #[test]
    fn switch_policy_and_auto_recover() {
        let mut m = FallbackMachine::new(FallbackConfig {
            auto_recover: true,
            recover_after_s: 5.0,
            ..Default::default()
        });
        assert!(
            m.update(0.0, &status(AlertLevel::Normal), Some(Ned::ZERO))
                .is_empty()
        );
        assert!(m.update(1.0, &status(AlertLevel::Caution), None).is_empty());
        let a = m.update(2.0, &status(AlertLevel::Critical), None);
        assert!(a.contains(&FallbackAction::SwitchSourceSet(2)));
        assert!(matches!(a[0], FallbackAction::Notify(_)));
        assert!(matches!(m.state(), FallbackState::Engaged { .. }));
        assert!(
            m.update(3.0, &status(AlertLevel::Critical), None)
                .is_empty()
        );
        assert!(m.update(4.0, &status(AlertLevel::Normal), None).is_empty());
        assert!(m.update(6.0, &status(AlertLevel::Caution), None).is_empty()); // resets timer
        assert!(m.update(7.0, &status(AlertLevel::Normal), None).is_empty());
        let r = m.update(12.5, &status(AlertLevel::Normal), None);
        assert!(r.contains(&FallbackAction::SwitchSourceSet(1)));
        assert_eq!(m.state(), FallbackState::Monitoring);
    }

    #[test]
    fn hold_land_retrace() {
        let mut h = FallbackMachine::new(FallbackConfig {
            policy: FallbackPolicy::Hold,
            ..Default::default()
        });
        let a = h.update(0.0, &status(AlertLevel::Warning), None);
        assert_eq!(
            &a[1..],
            &[FallbackAction::SwitchSourceSet(2), FallbackAction::Hold]
        );
        let mut l = FallbackMachine::new(FallbackConfig {
            policy: FallbackPolicy::Land,
            nav_fallback_set: None,
            ..Default::default()
        });
        assert_eq!(
            &l.update(0.0, &status(AlertLevel::Warning), None)[1..],
            &[FallbackAction::Land]
        );
        l.reset();
        assert_eq!(l.state(), FallbackState::Monitoring);

        let mut r = FallbackMachine::new(FallbackConfig {
            policy: FallbackPolicy::Retrace,
            ..Default::default()
        });
        for i in 0..20 {
            r.update(
                f64::from(i),
                &status(AlertLevel::Normal),
                Some(Ned::new(f64::from(i), 0.0, -5.0)),
            );
        }
        let a = r.update(
            21.0,
            &status(AlertLevel::Critical),
            Some(Ned::new(20.0, 0.0, -5.0)),
        );
        let path = a
            .iter()
            .find_map(|x| {
                if let FallbackAction::FollowPath(p) = x {
                    Some(p.clone())
                } else {
                    None
                }
            })
            .unwrap();
        assert_eq!(path.last(), Some(&Ned::new(0.0, 0.0, -5.0)));
        assert!(path.first().unwrap().n >= 18.0);
        // retrace with no crumbs -> hold
        let mut r2 = FallbackMachine::new(FallbackConfig {
            policy: FallbackPolicy::Retrace,
            ..Default::default()
        });
        let a = r2.update(0.0, &status(AlertLevel::Critical), Some(Ned::ZERO));
        assert!(a.contains(&FallbackAction::Hold));
    }
}
