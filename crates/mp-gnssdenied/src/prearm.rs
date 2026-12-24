//! GNSS-denied pre-arm checklist and the guided "move by hand" test.

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::frame_check::{self, FrameDiagnosis, MotionPair};
use crate::frames::Ned;
use crate::health::ekf_flags;
use crate::params::ParamMap;
use crate::source_set::{NavSource, SourceSets};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum PreArmCheck {
    OdometryRate,
    MapInitialized,
    EkfUsingExtNav,
    EkfPositionOk,
    OriginSet,
    VisionQuality,
    MoveByHandTest,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CheckState {
    Pass,
    Fail,
    /// Not yet known (no data).
    Unknown,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CheckItem {
    pub check: PreArmCheck,
    pub state: CheckState,
    pub detail: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PreArmConfig {
    pub min_odometry_hz: f64,
    pub min_quality: f64,
    /// Require the move-by-hand test to have passed this session.
    pub require_move_test: bool,
}

impl Default for PreArmConfig {
    fn default() -> Self {
        Self {
            min_odometry_hz: 15.0,
            min_quality: 50.0,
            require_move_test: true,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct PreArmInput {
    pub params: ParamMap,
    pub odometry_rate_hz: Option<f64>,
    /// SLAM map / VIO initialised, as reported by the companion (None if unknown).
    pub map_initialized: Option<bool>,
    /// Latest EKF_STATUS_REPORT flags.
    pub ekf_flags: Option<u16>,
    /// Active source set (from [`crate::source_set::ActiveSourceTracker`]).
    pub active_set: Option<u8>,
    pub origin_set: bool,
    pub vision_quality: Option<f64>,
    /// Outcome of the move-by-hand test, if run.
    pub move_test_passed: Option<bool>,
}

fn item(check: PreArmCheck, state: CheckState, detail: impl Into<String>) -> CheckItem {
    CheckItem {
        check,
        state,
        detail: detail.into(),
    }
}

/// Evaluate the checklist.
pub fn evaluate(input: &PreArmInput, cfg: &PreArmConfig) -> Vec<CheckItem> {
    use CheckState::*;
    let mut v = Vec::new();
    v.push(match input.odometry_rate_hz {
        None => item(PreArmCheck::OdometryRate, Unknown, "No odometry received."),
        Some(hz) if hz >= cfg.min_odometry_hz => item(
            PreArmCheck::OdometryRate,
            Pass,
            format!("Odometry at {hz:.0} Hz."),
        ),
        Some(hz) => item(
            PreArmCheck::OdometryRate,
            Fail,
            format!(
                "Odometry at {hz:.1} Hz (need {:.0} Hz).",
                cfg.min_odometry_hz
            ),
        ),
    });
    v.push(match input.map_initialized {
        None => item(
            PreArmCheck::MapInitialized,
            Unknown,
            "Companion has not reported map state.",
        ),
        Some(true) => item(PreArmCheck::MapInitialized, Pass, "Map / VIO initialised."),
        Some(false) => item(
            PreArmCheck::MapInitialized,
            Fail,
            "Map / VIO not initialised: move the camera slowly to build features.",
        ),
    });
    let sets = SourceSets::from_params(&input.params);
    v.push(match input.active_set.and_then(|i| sets.get(i)) {
        None => item(
            PreArmCheck::EkfUsingExtNav,
            Unknown,
            "Active source set unknown.",
        ),
        Some(s) if s.posxy == NavSource::ExternalNav || s.velxy == NavSource::ExternalNav => item(
            PreArmCheck::EkfUsingExtNav,
            Pass,
            format!("EKF is on set {} (external nav).", s.index),
        ),
        Some(s) => item(
            PreArmCheck::EkfUsingExtNav,
            Fail,
            format!("EKF is on set {} which does not use external nav.", s.index),
        ),
    });
    v.push(match input.ekf_flags {
        None => item(PreArmCheck::EkfPositionOk, Unknown, "No EKF status."),
        Some(f)
            if f & (ekf_flags::POS_HORIZ_REL | ekf_flags::POS_HORIZ_ABS) != 0
                && f & ekf_flags::CONST_POS_MODE == 0 =>
        {
            item(
                PreArmCheck::EkfPositionOk,
                Pass,
                "EKF has a horizontal position.",
            )
        }
        Some(_) => item(
            PreArmCheck::EkfPositionOk,
            Fail,
            "EKF has no horizontal position.",
        ),
    });
    v.push(if input.origin_set {
        item(PreArmCheck::OriginSet, Pass, "EKF origin set.")
    } else {
        item(PreArmCheck::OriginSet, Fail, "EKF origin not set.")
    });
    v.push(match input.vision_quality {
        None => item(PreArmCheck::VisionQuality, Unknown, "No quality reported."),
        Some(q) if q >= cfg.min_quality => item(
            PreArmCheck::VisionQuality,
            Pass,
            format!("Quality {q:.0}%."),
        ),
        Some(q) => item(
            PreArmCheck::VisionQuality,
            Fail,
            format!("Quality {q:.0}% (need {:.0}%).", cfg.min_quality),
        ),
    });
    if cfg.require_move_test {
        v.push(match input.move_test_passed {
            None => item(
                PreArmCheck::MoveByHandTest,
                Unknown,
                "Run the move-by-hand test.",
            ),
            Some(true) => item(
                PreArmCheck::MoveByHandTest,
                Pass,
                "Move-by-hand test passed.",
            ),
            Some(false) => item(
                PreArmCheck::MoveByHandTest,
                Fail,
                "Move-by-hand test failed.",
            ),
        });
    }
    v
}

/// True if every item passed.
pub fn all_passed(items: &[CheckItem]) -> bool {
    items.iter().all(|i| i.state == CheckState::Pass)
}

/// One instruction of the move-by-hand test.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MoveInstruction {
    pub text: String,
    pub expected: Ned,
}

#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum MoveTestError {
    #[error("test not started")]
    NotStarted,
    #[error("test already finished")]
    Finished,
    #[error("pose is not finite")]
    BadPose,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum MoveTestState {
    Idle,
    /// Waiting for the operator to complete instruction `index`.
    Step {
        index: usize,
    },
    Done,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MoveTestResult {
    pub passed: bool,
    /// Per-step error |reported - expected| (m).
    pub step_errors: Vec<f64>,
    pub diagnosis: FrameDiagnosis,
}

/// Guided test: the operator carries the vehicle by the instructed amounts and presses "done" after
/// each; the reported pose change is compared with the instruction.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MoveByHandTest {
    pub instructions: Vec<MoveInstruction>,
    /// Allowed per-step error (m).
    pub tolerance_m: f64,
    state: MoveTestState,
    last_pose: Option<Ned>,
    pairs: Vec<MotionPair>,
}

impl Default for MoveByHandTest {
    fn default() -> Self {
        Self::new(
            vec![
                MoveInstruction {
                    text: "Carry the vehicle 1 m NORTH, keep the heading, then press Done.".into(),
                    expected: Ned::new(1.0, 0.0, 0.0),
                },
                MoveInstruction {
                    text: "Carry the vehicle 1 m EAST, then press Done.".into(),
                    expected: Ned::new(0.0, 1.0, 0.0),
                },
                MoveInstruction {
                    text: "Lift the vehicle 0.5 m UP, then press Done.".into(),
                    expected: Ned::new(0.0, 0.0, -0.5),
                },
            ],
            0.35,
        )
    }
}

impl MoveByHandTest {
    pub fn new(instructions: Vec<MoveInstruction>, tolerance_m: f64) -> Self {
        Self {
            instructions,
            tolerance_m,
            state: MoveTestState::Idle,
            last_pose: None,
            pairs: Vec::new(),
        }
    }
    pub fn state(&self) -> &MoveTestState {
        &self.state
    }
    /// The instruction to show now.
    pub fn current_instruction(&self) -> Option<&MoveInstruction> {
        match self.state {
            MoveTestState::Step { index } => self.instructions.get(index),
            _ => None,
        }
    }
    /// Begin with the current reported pose.
    pub fn start(&mut self, pose: Ned) -> Result<(), MoveTestError> {
        if !pose.is_finite() {
            return Err(MoveTestError::BadPose);
        }
        self.pairs.clear();
        self.last_pose = Some(pose);
        self.state = if self.instructions.is_empty() {
            MoveTestState::Done
        } else {
            MoveTestState::Step { index: 0 }
        };
        Ok(())
    }
    /// Operator pressed "done": record the reported pose. Returns the result after the last step.
    pub fn record(
        &mut self,
        pose: Ned,
        params: &ParamMap,
    ) -> Result<Option<MoveTestResult>, MoveTestError> {
        if !pose.is_finite() {
            return Err(MoveTestError::BadPose);
        }
        let index = match self.state {
            MoveTestState::Idle => return Err(MoveTestError::NotStarted),
            MoveTestState::Done => return Err(MoveTestError::Finished),
            MoveTestState::Step { index } => index,
        };
        let last = self.last_pose.ok_or(MoveTestError::NotStarted)?;
        let expected = self
            .instructions
            .get(index)
            .map(|i| i.expected)
            .ok_or(MoveTestError::Finished)?;
        self.pairs.push(MotionPair {
            actual: expected,
            reported: pose.sub(&last),
        });
        self.last_pose = Some(pose);
        if index + 1 < self.instructions.len() {
            self.state = MoveTestState::Step { index: index + 1 };
            return Ok(None);
        }
        self.state = MoveTestState::Done;
        Ok(Some(self.result(params)))
    }
    /// Evaluate the recorded steps.
    pub fn result(&self, params: &ParamMap) -> MoveTestResult {
        let step_errors: Vec<f64> = self
            .pairs
            .iter()
            .map(|p| p.reported.sub(&p.actual).norm())
            .collect();
        let diagnosis = frame_check::diagnose(&self.pairs, params);
        let passed = !step_errors.is_empty()
            && step_errors.iter().all(|e| *e <= self.tolerance_m)
            && diagnosis.ok;
        MoveTestResult {
            passed,
            step_errors,
            diagnosis,
        }
    }
    /// Recorded pairs (for the wizard's frame step).
    pub fn pairs(&self) -> &[MotionPair] {
        &self.pairs
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::from_pairs;

    fn vio_params() -> ParamMap {
        from_pairs(&[
            ("EK3_SRC2_POSXY", 6.0),
            ("EK3_SRC2_VELXY", 6.0),
            ("VISO_TYPE", 1.0),
        ])
    }

    #[test]
    fn checklist_all_pass() {
        let input = PreArmInput {
            params: vio_params(),
            odometry_rate_hz: Some(30.0),
            map_initialized: Some(true),
            ekf_flags: Some(ekf_flags::ATTITUDE | ekf_flags::POS_HORIZ_REL),
            active_set: Some(2),
            origin_set: true,
            vision_quality: Some(90.0),
            move_test_passed: Some(true),
        };
        let items = evaluate(&input, &PreArmConfig::default());
        assert_eq!(items.len(), 7);
        assert!(all_passed(&items), "{items:#?}");
    }

    #[test]
    fn checklist_failures_and_unknowns() {
        let input = PreArmInput {
            params: vio_params(),
            odometry_rate_hz: Some(3.0),
            map_initialized: Some(false),
            ekf_flags: Some(ekf_flags::CONST_POS_MODE | ekf_flags::POS_HORIZ_REL),
            active_set: Some(1),
            origin_set: false,
            vision_quality: Some(10.0),
            move_test_passed: Some(false),
        };
        let items = evaluate(&input, &PreArmConfig::default());
        assert!(
            items.iter().all(|i| i.state == CheckState::Fail),
            "{items:#?}"
        );
        assert!(!all_passed(&items));
        let unknown = evaluate(
            &PreArmInput::default(),
            &PreArmConfig {
                require_move_test: false,
                ..Default::default()
            },
        );
        assert_eq!(unknown.len(), 6);
        assert!(
            unknown
                .iter()
                .filter(|i| i.check != PreArmCheck::OriginSet)
                .all(|i| i.state == CheckState::Unknown)
        );
    }

    #[test]
    fn move_test_pass() {
        let mut t = MoveByHandTest::default();
        assert_eq!(
            t.record(Ned::ZERO, &ParamMap::new()),
            Err(MoveTestError::NotStarted)
        );
        assert!(t.current_instruction().is_none());
        t.start(Ned::new(5.0, 5.0, -1.0)).unwrap();
        assert!(t.current_instruction().unwrap().text.contains("NORTH"));
        assert_eq!(
            t.record(Ned::new(6.05, 5.0, -1.0), &ParamMap::new()),
            Ok(None)
        );
        assert_eq!(
            t.record(Ned::new(6.05, 6.0, -1.0), &ParamMap::new()),
            Ok(None)
        );
        let r = t
            .record(Ned::new(6.05, 6.0, -1.5), &ParamMap::new())
            .unwrap()
            .unwrap();
        assert!(r.passed, "{r:?}");
        assert_eq!(r.step_errors.len(), 3);
        assert_eq!(t.state(), &MoveTestState::Done);
        assert_eq!(
            t.record(Ned::ZERO, &ParamMap::new()),
            Err(MoveTestError::Finished)
        );
        assert_eq!(t.pairs().len(), 3);
    }

    #[test]
    fn move_test_detects_enu() {
        let mut t = MoveByHandTest::default();
        assert_eq!(
            t.start(Ned::new(f64::NAN, 0.0, 0.0)),
            Err(MoveTestError::BadPose)
        );
        t.start(Ned::ZERO).unwrap();
        assert_eq!(
            t.record(Ned::new(f64::NAN, 0.0, 0.0), &ParamMap::new()),
            Err(MoveTestError::BadPose)
        );
        t.record(Ned::new(0.0, 1.0, 0.0), &ParamMap::new()).unwrap();
        t.record(Ned::new(1.0, 1.0, 0.0), &ParamMap::new()).unwrap();
        let r = t
            .record(Ned::new(1.0, 1.0, 0.5), &ParamMap::new())
            .unwrap()
            .unwrap();
        assert!(!r.passed);
        assert!(r.diagnosis.mirrored);
        assert!(r.diagnosis.z_flipped);
        let mut empty = MoveByHandTest::new(vec![], 0.3);
        empty.start(Ned::ZERO).unwrap();
        assert_eq!(empty.state(), &MoveTestState::Done);
        assert!(!empty.result(&ParamMap::new()).passed);
    }
}
