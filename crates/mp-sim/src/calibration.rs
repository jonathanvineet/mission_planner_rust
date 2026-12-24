//! Sensor calibration state machines as ArduPilot runs them, minus the maths: the vehicle side of the
//! 6-position accelerometer calibration (`MAV_CMD_ACCELCAL_VEHICLE_POS` handshake), the onboard compass
//! calibration (`MAG_CAL_PROGRESS` / `MAG_CAL_REPORT`), level and gyro calibration.

/// Accel-cal positions (`ACCELCAL_VEHICLE_POS`).
pub mod pos {
    pub const LEVEL: u32 = 1;
    pub const LEFT: u32 = 2;
    pub const RIGHT: u32 = 3;
    pub const NOSEDOWN: u32 = 4;
    pub const NOSEUP: u32 = 5;
    pub const BACK: u32 = 6;
    pub const SUCCESS: u32 = 16_777_215;
    pub const FAILED: u32 = 16_777_216;
}

/// Prompt text ArduPilot sends for each position.
pub fn accel_prompt(p: u32) -> &'static str {
    match p {
        pos::LEVEL => "Place vehicle level and press any key.",
        pos::LEFT => "Place vehicle on its LEFT side and press any key.",
        pos::RIGHT => "Place vehicle on its RIGHT side and press any key.",
        pos::NOSEDOWN => "Place vehicle nose DOWN and press any key.",
        pos::NOSEUP => "Place vehicle nose UP and press any key.",
        pos::BACK => "Place vehicle on its BACK and press any key.",
        pos::SUCCESS => "Calibration successful",
        _ => "Calibration FAILED",
    }
}

/// What the accel calibration wants sent next.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AccelCalStep {
    /// Ask the GCS for this position (send COMMAND_LONG ACCELCAL_VEHICLE_POS + STATUSTEXT).
    Request(u32),
    /// Finished successfully: save offsets.
    Success,
    /// Aborted / wrong position.
    Failed,
}

/// 6-position accel calibration (vehicle side).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct AccelCal {
    waiting_for: Option<u32>,
    pub samples: u32,
}

impl AccelCal {
    pub fn active(&self) -> bool {
        self.waiting_for.is_some()
    }

    /// Start (MAV_CMD_PREFLIGHT_CALIBRATION param5 = 1).
    pub fn start(&mut self) -> AccelCalStep {
        self.waiting_for = Some(pos::LEVEL);
        self.samples = 0;
        AccelCalStep::Request(pos::LEVEL)
    }

    /// The GCS confirmed the vehicle is in position `p`.
    pub fn confirm(&mut self, p: u32) -> Option<AccelCalStep> {
        let want = self.waiting_for?;
        if p != want {
            self.waiting_for = None;
            return Some(AccelCalStep::Failed);
        }
        self.samples += 1;
        if want == pos::BACK {
            self.waiting_for = None;
            Some(AccelCalStep::Success)
        } else {
            self.waiting_for = Some(want + 1);
            Some(AccelCalStep::Request(want + 1))
        }
    }

    pub fn cancel(&mut self) -> bool {
        self.waiting_for.take().is_some()
    }
}

/// `MagCalStatus` values.
pub mod mag_status {
    pub const NOT_STARTED: u8 = 0;
    pub const WAITING_TO_START: u8 = 1;
    pub const RUNNING_STEP_ONE: u8 = 2;
    pub const RUNNING_STEP_TWO: u8 = 3;
    pub const SUCCESS: u8 = 4;
    pub const FAILED: u8 = 5;
}

/// Progress or result of the onboard compass calibration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MagCalOutput {
    Progress {
        status: u8,
        pct: u8,
        mask: [u8; 10],
        direction: [f32; 3],
    },
    Report {
        status: u8,
        fitness: f32,
        offsets: [f32; 3],
        diag: [f32; 3],
        offdiag: [f32; 3],
        autosaved: bool,
    },
}

/// Simulated onboard compass calibration: completion grows with time (the "user" is rotating the
/// vehicle), then a report with the simulated hard-iron offsets.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MagCal {
    started: Option<f64>,
    pub autosave: bool,
    /// Seconds to reach 100 %.
    pub duration_s: f64,
    /// True offsets of the simulated compass (mGauss).
    pub true_offsets: [f32; 3],
    finished: Option<(u8, bool)>,
    last_progress: f64,
    reported: bool,
}

impl MagCal {
    pub fn new(true_offsets: [f32; 3]) -> Self {
        Self {
            duration_s: 8.0,
            true_offsets,
            ..Default::default()
        }
    }

    pub fn running(&self) -> bool {
        self.started.is_some() && self.finished.is_none()
    }

    /// Result waiting for accept (status SUCCESS and not autosaved).
    pub fn awaiting_accept(&self) -> bool {
        matches!(self.finished, Some((mag_status::SUCCESS, false)))
    }

    /// MAV_CMD_DO_START_MAG_CAL.
    pub fn start(&mut self, t: f64, autosave: bool) {
        self.started = Some(t);
        self.autosave = autosave;
        self.finished = None;
        self.last_progress = f64::NEG_INFINITY;
        self.reported = false;
    }

    /// MAV_CMD_DO_CANCEL_MAG_CAL.
    pub fn cancel(&mut self) -> bool {
        let was = self.started.is_some();
        self.started = None;
        self.finished = None;
        was
    }

    /// MAV_CMD_DO_ACCEPT_MAG_CAL: returns the offsets to save.
    pub fn accept(&mut self) -> Option<[f32; 3]> {
        if self.awaiting_accept() {
            self.finished = Some((mag_status::SUCCESS, true));
            Some(self.true_offsets)
        } else {
            None
        }
    }

    /// Advance; returns messages due (progress at 4 Hz, the report once).
    pub fn update(&mut self, t: f64) -> Vec<MagCalOutput> {
        let Some(t0) = self.started else {
            return vec![];
        };
        let mut out = Vec::new();
        let frac = ((t - t0) / self.duration_s.max(0.1)).clamp(0.0, 1.0);
        if self.finished.is_none() && t - self.last_progress >= 0.25 {
            self.last_progress = t;
            let pct = (frac * 100.0).round() as u8;
            let filled = (frac * 80.0).round() as u32;
            let mut mask = [0u8; 10];
            for bit in 0..filled.min(80) {
                mask[(bit / 8) as usize] |= 1 << (bit % 8);
            }
            let a = (t - t0) * 1.3;
            out.push(MagCalOutput::Progress {
                status: if frac < 0.5 {
                    mag_status::RUNNING_STEP_ONE
                } else {
                    mag_status::RUNNING_STEP_TWO
                },
                pct,
                mask,
                direction: [a.cos() as f32, a.sin() as f32, (a * 0.5).sin() as f32],
            });
        }
        if frac >= 1.0 && !self.reported {
            self.reported = true;
            self.finished = Some((mag_status::SUCCESS, self.autosave));
            out.push(MagCalOutput::Report {
                status: mag_status::SUCCESS,
                fitness: 4.2,
                offsets: self.true_offsets,
                diag: [1.0, 1.0, 1.0],
                offdiag: [0.0, 0.0, 0.0],
                autosaved: self.autosave,
            });
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accel_six_positions() {
        let mut c = AccelCal::default();
        assert!(!c.active());
        assert_eq!(c.confirm(1), None);
        assert_eq!(c.start(), AccelCalStep::Request(pos::LEVEL));
        for p in 1..6 {
            assert_eq!(c.confirm(p), Some(AccelCalStep::Request(p + 1)));
        }
        assert_eq!(c.confirm(pos::BACK), Some(AccelCalStep::Success));
        assert!(!c.active());
        assert_eq!(c.samples, 6);
        c.start();
        assert_eq!(c.confirm(pos::BACK), Some(AccelCalStep::Failed));
        c.start();
        assert!(c.cancel());
        assert!(!c.cancel());
        for p in [1, 2, 3, 4, 5, 6, pos::SUCCESS, pos::FAILED] {
            assert!(!accel_prompt(p).is_empty());
        }
    }

    #[test]
    fn mag_cal_progress_report_accept() {
        let mut m = MagCal::new([12.0, -30.0, 5.0]);
        assert!(m.update(0.0).is_empty());
        m.start(0.0, false);
        assert!(m.running());
        let mut pcts = Vec::new();
        let mut report = None;
        let mut t = 0.0;
        while t < 10.0 {
            for o in m.update(t) {
                match o {
                    MagCalOutput::Progress { pct, .. } => pcts.push(pct),
                    r @ MagCalOutput::Report { .. } => report = Some(r),
                }
            }
            t += 0.05;
        }
        assert!(pcts.windows(2).all(|w| w[1] >= w[0]));
        assert!(pcts.len() > 20);
        match report {
            Some(MagCalOutput::Report {
                status,
                offsets,
                autosaved,
                ..
            }) => {
                assert_eq!(status, mag_status::SUCCESS);
                assert_eq!(offsets, [12.0, -30.0, 5.0]);
                assert!(!autosaved);
            }
            other => panic!("{other:?}"),
        }
        assert!(!m.running() && m.awaiting_accept());
        assert_eq!(m.accept(), Some([12.0, -30.0, 5.0]));
        assert_eq!(m.accept(), None);
        m.start(20.0, true);
        assert!(m.cancel());
        assert!(!m.running());
    }
}
