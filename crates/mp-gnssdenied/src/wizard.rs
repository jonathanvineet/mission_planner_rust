//! GNSS-denied setup wizard: an ordered list of steps, each checked against parameters and telemetry.
//! Steps: EKF origin → EK3 source params → VISO params → camera extrinsics → LiDAR/rangefinder extrinsics →
//! external-nav rate → time sync → NED/ENU frame sanity.

use serde::{Deserialize, Serialize};

use crate::frame_check::{self, MotionPair};
use crate::params::{self, ParamFix, ParamMap};
use crate::source_set::{self, Severity, SourceSetKind, SourceSets};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum WizardStep {
    EkfOrigin,
    Ek3SourceParams,
    VisoParams,
    CameraExtrinsics,
    LidarExtrinsics,
    VisionRate,
    TimeSync,
    FrameSanity,
}

impl WizardStep {
    pub const ORDER: [WizardStep; 8] = [
        WizardStep::EkfOrigin,
        WizardStep::Ek3SourceParams,
        WizardStep::VisoParams,
        WizardStep::CameraExtrinsics,
        WizardStep::LidarExtrinsics,
        WizardStep::VisionRate,
        WizardStep::TimeSync,
        WizardStep::FrameSanity,
    ];

    pub fn title(self) -> &'static str {
        match self {
            WizardStep::EkfOrigin => "Set the EKF origin",
            WizardStep::Ek3SourceParams => "Configure EKF3 source sets",
            WizardStep::VisoParams => "Configure visual odometry (VISO_*)",
            WizardStep::CameraExtrinsics => "Camera position and orientation",
            WizardStep::LidarExtrinsics => "LiDAR / rangefinder position and orientation",
            WizardStep::VisionRate => "External-nav update rate",
            WizardStep::TimeSync => "Time sync and latency",
            WizardStep::FrameSanity => "Frame check (NED vs ENU)",
        }
    }

    /// What the operator should do in this step.
    pub fn instructions(self) -> &'static str {
        match self {
            WizardStep::EkfOrigin => {
                "Without GPS the EKF needs a global origin. Right-click the map at the takeoff point and choose 'Set EKF origin here' (sends SET_GPS_GLOBAL_ORIGIN)."
            }
            WizardStep::Ek3SourceParams => {
                "Keep set 1 on GPS and make set 2 external navigation so you can switch in flight."
            }
            WizardStep::VisoParams => {
                "Enable VISO_TYPE and set the noise and delay parameters for your camera."
            }
            WizardStep::CameraExtrinsics => {
                "Enter the camera's offset from the autopilot in metres (forward, right, down) and its orientation."
            }
            WizardStep::LidarExtrinsics => {
                "If a downward rangefinder is fitted, set its orientation to Down (25) and its offset."
            }
            WizardStep::VisionRate => {
                "Start the companion; VISION_POSITION_ESTIMATE or ODOMETRY must arrive at 15 Hz or more."
            }
            WizardStep::TimeSync => {
                "VISO_DELAY_MS should match the measured camera-to-autopilot latency."
            }
            WizardStep::FrameSanity => {
                "Carry the vehicle 1 m north, 1 m east and lift it 0.5 m; the reported pose must follow."
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum StepStatus {
    Pass,
    Skipped,
    Pending,
    Warn,
    Fail,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepResult {
    pub step: WizardStep,
    pub status: StepStatus,
    pub messages: Vec<String>,
    pub fixes: Vec<ParamFix>,
}

/// Telemetry-derived inputs. `None` means "not measured yet".
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct WizardTelemetry {
    /// GPS_GLOBAL_ORIGIN has been received (or the EKF has a GPS-derived origin).
    pub origin_set: bool,
    pub vision_rate_hz: Option<f64>,
    pub vision_latency_ms: Option<f64>,
    pub vision_jitter_ms: Option<f64>,
    /// Results of the move-by-hand test, if done.
    pub motion_pairs: Vec<MotionPair>,
}

fn result(step: WizardStep) -> StepResult {
    StepResult {
        step,
        status: StepStatus::Pass,
        messages: Vec::new(),
        fixes: Vec::new(),
    }
}

fn worst(r: &mut StepResult, s: StepStatus, msg: impl Into<String>) {
    if s > r.status {
        r.status = s;
    }
    r.messages.push(msg.into());
}

/// Run one step.
pub fn check_step(step: WizardStep, p: &ParamMap, tel: &WizardTelemetry) -> StepResult {
    let mut r = result(step);
    let geti = |n: &str| params::get_int(p, n);
    let getf = |n: &str| params::get(p, n);
    match step {
        WizardStep::EkfOrigin => {
            if tel.origin_set {
                r.messages.push("EKF origin is set.".into());
            } else {
                worst(
                    &mut r,
                    StepStatus::Fail,
                    "EKF origin is not set; the vehicle cannot report a global position or use the map.",
                );
            }
        }
        WizardStep::Ek3SourceParams => {
            let sets = SourceSets::from_params(p);
            if sets.find_kind(SourceSetKind::ExternalNav).is_none() {
                worst(
                    &mut r,
                    StepStatus::Fail,
                    "No source set uses external navigation.",
                );
                if let Ok(f) = source_set::ext_nav_preset(2, true) {
                    r.fixes.extend(f);
                }
            }
            for i in source_set::validate(p) {
                let s = match i.severity {
                    Severity::Error => StepStatus::Fail,
                    Severity::Warning => StepStatus::Warn,
                    Severity::Info => StepStatus::Pass,
                };
                worst(&mut r, s, i.message);
                r.fixes.extend(i.fixes);
            }
            if r.status == StepStatus::Pass {
                r.messages.extend(sets.describe());
            }
        }
        WizardStep::VisoParams => {
            match geti("VISO_TYPE") {
                None | Some(0) => {
                    worst(
                        &mut r,
                        StepStatus::Fail,
                        "VISO_TYPE is 0 (visual odometry disabled).",
                    );
                    r.fixes
                        .push(ParamFix::new("VISO_TYPE", 1.0, "MAVLink visual odometry"));
                }
                Some(t) => r.messages.push(format!("VISO_TYPE = {t}.")),
            }
            let ranges: [(&str, f32, f32, f32); 3] = [
                ("VISO_VEL_M_NSE", 0.05, 5.0, 0.1),
                ("VISO_POS_M_NSE", 0.1, 10.0, 0.2),
                ("VISO_YAW_M_NSE", 0.05, 1.0, 0.2),
            ];
            for (name, lo, hi, def) in ranges {
                if let Some(v) = getf(name) {
                    if v < lo || v > hi {
                        worst(
                            &mut r,
                            StepStatus::Warn,
                            format!("{name} = {v} is outside the usual {lo}..{hi}."),
                        );
                        r.fixes.push(ParamFix::new(name, def, "ArduPilot default"));
                    }
                }
            }
            if let Some(d) = getf("VISO_DELAY_MS") {
                if !(0.0..=250.0).contains(&d) {
                    worst(
                        &mut r,
                        StepStatus::Warn,
                        format!("VISO_DELAY_MS = {d} is outside 0..250 ms."),
                    );
                }
            }
        }
        WizardStep::CameraExtrinsics => {
            let pos: Vec<f32> = ["VISO_POS_X", "VISO_POS_Y", "VISO_POS_Z"]
                .iter()
                .map(|n| params::get_or(p, n, 0.0))
                .collect();
            if pos.iter().all(|v| *v == 0.0) {
                worst(
                    &mut r,
                    StepStatus::Warn,
                    "Camera offset is (0, 0, 0): fine only if the camera sits on the autopilot.",
                );
            }
            if pos.iter().any(|v| v.abs() > 1.0) {
                worst(
                    &mut r,
                    StepStatus::Fail,
                    format!("Camera offset {pos:?} is over 1 m: values are metres, not cm."),
                );
                for (n, v) in ["VISO_POS_X", "VISO_POS_Y", "VISO_POS_Z"].iter().zip(&pos) {
                    if v.abs() > 1.0 {
                        r.fixes
                            .push(ParamFix::new(*n, v / 100.0, "convert cm to m"));
                    }
                }
            }
            let o = geti("VISO_ORIENT").unwrap_or(0);
            if ![0, 2, 4, 6, 24, 25].contains(&o) {
                worst(
                    &mut r,
                    StepStatus::Fail,
                    format!(
                        "VISO_ORIENT = {o} is not a supported orientation (0, 2, 4, 6, 24, 25)."
                    ),
                );
                r.fixes
                    .push(ParamFix::new("VISO_ORIENT", 0.0, "forward-facing camera"));
            }
        }
        WizardStep::LidarExtrinsics => {
            if geti("RNGFND1_TYPE").unwrap_or(0) == 0 {
                r.status = StepStatus::Skipped;
                r.messages.push("No rangefinder configured.".into());
            } else {
                let orient = geti("RNGFND1_ORIENT").unwrap_or(25);
                let used_for_height = SourceSets::from_params(p)
                    .sets
                    .iter()
                    .any(|s| s.posz == source_set::NavSource::RangeFinder);
                if orient != 25 && used_for_height {
                    worst(
                        &mut r,
                        StepStatus::Fail,
                        format!(
                            "RNGFND1_ORIENT = {orient}, but the rangefinder is a height source and must face down (25)."
                        ),
                    );
                    r.fixes
                        .push(ParamFix::new("RNGFND1_ORIENT", 25.0, "downward-facing"));
                }
                let min = params::get_or(p, "RNGFND1_MIN_CM", 20.0);
                let max = params::get_or(p, "RNGFND1_MAX_CM", 700.0);
                if max <= min {
                    worst(
                        &mut r,
                        StepStatus::Fail,
                        format!("RNGFND1_MAX_CM ({max}) must exceed RNGFND1_MIN_CM ({min})."),
                    );
                }
                for n in ["RNGFND1_POS_X", "RNGFND1_POS_Y", "RNGFND1_POS_Z"] {
                    if params::get_or(p, n, 0.0).abs() > 1.0 {
                        worst(
                            &mut r,
                            StepStatus::Fail,
                            format!("{n} is over 1 m: values are metres."),
                        );
                    }
                }
            }
        }
        WizardStep::VisionRate => match tel.vision_rate_hz {
            None => worst(
                &mut r,
                StepStatus::Pending,
                "No external-nav messages measured yet.",
            ),
            Some(hz) if hz >= 15.0 => r.messages.push(format!("External nav at {hz:.0} Hz.")),
            Some(hz) if hz >= 5.0 => worst(
                &mut r,
                StepStatus::Warn,
                format!("External nav at {hz:.1} Hz; 15 Hz or more is recommended."),
            ),
            Some(hz) => worst(
                &mut r,
                StepStatus::Fail,
                format!("External nav at {hz:.1} Hz is too slow for the EKF."),
            ),
        },
        WizardStep::TimeSync => match tel.vision_latency_ms {
            None => worst(
                &mut r,
                StepStatus::Pending,
                "Latency not measured yet (needs timestamped vision messages / TIMESYNC).",
            ),
            Some(lat) => {
                let delay = params::get_or(p, "VISO_DELAY_MS", 10.0);
                if (f64::from(delay) - lat).abs() > 30.0 {
                    worst(
                        &mut r,
                        StepStatus::Warn,
                        format!("Measured latency {lat:.0} ms but VISO_DELAY_MS = {delay:.0}."),
                    );
                    r.fixes.push(ParamFix::new(
                        "VISO_DELAY_MS",
                        lat.round().clamp(0.0, 250.0) as f32,
                        "match measured latency",
                    ));
                } else {
                    r.messages
                        .push(format!("Latency {lat:.0} ms matches VISO_DELAY_MS."));
                }
                if let Some(j) = tel.vision_jitter_ms {
                    if j > 30.0 {
                        worst(
                            &mut r,
                            StepStatus::Warn,
                            format!(
                                "Latency jitter {j:.0} ms: timestamps are unreliable; enable time sync on the companion."
                            ),
                        );
                    }
                }
            }
        },
        WizardStep::FrameSanity => {
            if tel.motion_pairs.is_empty() {
                worst(&mut r, StepStatus::Pending, "Run the move-by-hand test.");
            } else {
                let d = frame_check::diagnose(&tel.motion_pairs, p);
                if d.ok {
                    r.messages.push(d.explanation);
                } else {
                    worst(&mut r, StepStatus::Fail, d.explanation);
                    r.messages.extend(d.companion_fixes);
                    r.fixes.extend(d.fixes);
                }
            }
        }
    }
    r
}

/// Run every step in order.
pub fn run(p: &ParamMap, tel: &WizardTelemetry) -> Vec<StepResult> {
    WizardStep::ORDER
        .iter()
        .map(|s| check_step(*s, p, tel))
        .collect()
}

/// First step that is not Pass/Skipped (where the wizard should take the operator).
pub fn next_step(results: &[StepResult]) -> Option<WizardStep> {
    results
        .iter()
        .find(|r| !matches!(r.status, StepStatus::Pass | StepStatus::Skipped))
        .map(|r| r.step)
}

/// Worst status across all steps.
pub fn overall(results: &[StepResult]) -> StepStatus {
    results
        .iter()
        .map(|r| r.status)
        .max()
        .unwrap_or(StepStatus::Pending)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frames::Ned;
    use crate::params::from_pairs;

    fn good() -> ParamMap {
        from_pairs(&[
            ("AHRS_EKF_TYPE", 3.0),
            ("EK3_SRC2_POSXY", 6.0),
            ("EK3_SRC2_VELXY", 6.0),
            ("EK3_SRC2_POSZ", 1.0),
            ("EK3_SRC2_VELZ", 6.0),
            ("EK3_SRC2_YAW", 6.0),
            ("VISO_TYPE", 1.0),
            ("VISO_POS_X", 0.1),
            ("VISO_DELAY_MS", 50.0),
            ("RNGFND1_TYPE", 0.0),
        ])
    }

    fn good_tel() -> WizardTelemetry {
        WizardTelemetry {
            origin_set: true,
            vision_rate_hz: Some(30.0),
            vision_latency_ms: Some(45.0),
            vision_jitter_ms: Some(5.0),
            motion_pairs: vec![
                MotionPair {
                    actual: Ned::new(1.0, 0.0, 0.0),
                    reported: Ned::new(1.0, 0.0, 0.0),
                },
                MotionPair {
                    actual: Ned::new(0.0, 1.0, 0.0),
                    reported: Ned::new(0.0, 1.0, 0.0),
                },
            ],
        }
    }

    #[test]
    fn all_good() {
        let r = run(&good(), &good_tel());
        assert_eq!(r.len(), 8);
        assert!(overall(&r) <= StepStatus::Skipped, "{r:#?}");
        assert_eq!(next_step(&r), None);
        for s in WizardStep::ORDER {
            assert!(!s.title().is_empty() && !s.instructions().is_empty());
        }
    }

    #[test]
    fn empty_setup_fails_in_order() {
        let r = run(&ParamMap::new(), &WizardTelemetry::default());
        assert_eq!(next_step(&r), Some(WizardStep::EkfOrigin));
        assert_eq!(overall(&r), StepStatus::Fail);
        let ek3 = &r[1];
        assert_eq!(ek3.status, StepStatus::Fail);
        assert!(ek3.fixes.iter().any(|f| f.name == "EK3_SRC2_POSXY"));
        assert_eq!(r[2].status, StepStatus::Fail);
        assert_eq!(r[5].status, StepStatus::Pending);
        assert_eq!(r[6].status, StepStatus::Pending);
        assert_eq!(r[7].status, StepStatus::Pending);
        assert_eq!(overall(&[]), StepStatus::Pending);
    }

    #[test]
    fn viso_and_extrinsics_problems() {
        let mut p = good();
        p.insert("VISO_POS_M_NSE".into(), 50.0);
        p.insert("VISO_DELAY_MS".into(), 400.0);
        p.insert("VISO_POS_X".into(), 12.0);
        p.insert("VISO_ORIENT".into(), 3.0);
        let t = good_tel();
        let v = check_step(WizardStep::VisoParams, &p, &t);
        assert_eq!(v.status, StepStatus::Warn);
        assert!(v.fixes.iter().any(|f| f.name == "VISO_POS_M_NSE"));
        let c = check_step(WizardStep::CameraExtrinsics, &p, &t);
        assert_eq!(c.status, StepStatus::Fail);
        assert!(
            c.fixes
                .iter()
                .any(|f| f.name == "VISO_POS_X" && (f.value - 0.12).abs() < 1e-6)
        );
        assert!(c.fixes.iter().any(|f| f.name == "VISO_ORIENT"));
        let zero = check_step(WizardStep::CameraExtrinsics, &ParamMap::new(), &t);
        assert_eq!(zero.status, StepStatus::Warn);
    }

    #[test]
    fn lidar_checks() {
        let mut p = good();
        p.insert("RNGFND1_TYPE".into(), 10.0);
        p.insert("RNGFND1_ORIENT".into(), 0.0);
        p.insert("EK3_SRC2_POSZ".into(), 2.0);
        p.insert("RNGFND1_MIN_CM".into(), 500.0);
        p.insert("RNGFND1_MAX_CM".into(), 100.0);
        p.insert("RNGFND1_POS_Z".into(), 5.0);
        let r = check_step(WizardStep::LidarExtrinsics, &p, &good_tel());
        assert_eq!(r.status, StepStatus::Fail);
        assert!(r.fixes.iter().any(|f| f.name == "RNGFND1_ORIENT"));
        assert_eq!(r.messages.len(), 3);
        assert_eq!(
            check_step(WizardStep::LidarExtrinsics, &good(), &good_tel()).status,
            StepStatus::Skipped
        );
    }

    #[test]
    fn rate_timesync_frame() {
        let p = good();
        let mut t = good_tel();
        t.vision_rate_hz = Some(8.0);
        assert_eq!(
            check_step(WizardStep::VisionRate, &p, &t).status,
            StepStatus::Warn
        );
        t.vision_rate_hz = Some(2.0);
        assert_eq!(
            check_step(WizardStep::VisionRate, &p, &t).status,
            StepStatus::Fail
        );
        t.vision_latency_ms = Some(150.0);
        t.vision_jitter_ms = Some(50.0);
        let ts = check_step(WizardStep::TimeSync, &p, &t);
        assert_eq!(ts.status, StepStatus::Warn);
        assert!(
            ts.fixes
                .iter()
                .any(|f| f.name == "VISO_DELAY_MS" && f.value == 150.0)
        );
        assert_eq!(ts.messages.len(), 2);
        t.motion_pairs = vec![
            MotionPair {
                actual: Ned::new(1.0, 0.0, 0.0),
                reported: Ned::new(0.0, 1.0, 0.0),
            },
            MotionPair {
                actual: Ned::new(0.0, 1.0, 0.0),
                reported: Ned::new(1.0, 0.0, 0.0),
            },
        ];
        let f = check_step(WizardStep::FrameSanity, &p, &t);
        assert_eq!(f.status, StepStatus::Fail);
        assert!(f.messages.iter().any(|m| m.contains("ENU")));
    }
}
