//! EKF3 source sets: `EK3_SRC{1,2,3}_{POSXY,VELXY,POSZ,VELZ,YAW}`, `EK3_SRC_OPTIONS`, switching via
//! `MAV_CMD_SET_EKF_SOURCE_SET` (42007, param1 = 1..3) or RC aux function 90 ("EKF Pos Source"), and
//! tracking which set is active from acks, status text and RC input.

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::params::{self, ParamFix, ParamMap};

/// `MAV_CMD_SET_EKF_SOURCE_SET` command id (ArduPilot dialect).
pub const MAV_CMD_SET_EKF_SOURCE_SET: u16 = 42007;
/// RCx_OPTION value for "EKF Pos Source" (low = set 1, middle = set 2, high = set 3).
pub const RC_AUX_EKF_SOURCE_SET: i64 = 90;
/// ArduPilot aux-switch thresholds (RC_Channel AUX_PWM_TRIGGER_LOW / HIGH).
pub const AUX_PWM_LOW: u16 = 1200;
pub const AUX_PWM_HIGH: u16 = 1800;
/// Seconds after which an un-acknowledged switch request is reported as timed out.
pub const SWITCH_TIMEOUT_S: f64 = 3.0;

/// Which estimator axis a source parameter feeds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Axis {
    PosXy,
    VelXy,
    PosZ,
    VelZ,
    Yaw,
}

impl Axis {
    pub const ALL: [Axis; 5] = [Axis::PosXy, Axis::VelXy, Axis::PosZ, Axis::VelZ, Axis::Yaw];

    /// Parameter suffix, e.g. `POSXY`.
    pub fn suffix(self) -> &'static str {
        match self {
            Axis::PosXy => "POSXY",
            Axis::VelXy => "VELXY",
            Axis::PosZ => "POSZ",
            Axis::VelZ => "VELZ",
            Axis::Yaw => "YAW",
        }
    }
    /// Plain-language name of the quantity.
    pub fn words(self) -> &'static str {
        match self {
            Axis::PosXy => "horizontal position",
            Axis::VelXy => "horizontal velocity",
            Axis::PosZ => "height",
            Axis::VelZ => "vertical velocity",
            Axis::Yaw => "heading",
        }
    }
}

/// Full parameter name for a set (1..=3) and axis, e.g. `EK3_SRC2_VELXY`.
pub fn param_name(set: u8, axis: Axis) -> String {
    format!("EK3_SRC{}_{}", set, axis.suffix())
}

/// A navigation source as selected by an `EK3_SRCn_*` parameter.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum NavSource {
    None,
    Baro,
    RangeFinder,
    Gps,
    Beacon,
    OpticalFlow,
    ExternalNav,
    WheelEncoder,
    Compass,
    /// GPS-for-yaw (dual-antenna / moving baseline).
    GpsYaw,
    GpsYawCompassFallback,
    /// Gaussian Sum Filter yaw (no compass).
    Gsf,
    /// A value not valid for this axis.
    Invalid(i64),
}

impl NavSource {
    /// Decode a parameter value for the given axis (values mean different things per axis).
    pub fn from_param(axis: Axis, value: i64) -> NavSource {
        use NavSource::*;
        match (axis, value) {
            (_, 0) => None,
            (Axis::PosZ, 1) => Baro,
            (Axis::PosZ, 2) => RangeFinder,
            (Axis::Yaw, 1) => Compass,
            (Axis::Yaw, 2) => GpsYaw,
            (Axis::Yaw, 3) => GpsYawCompassFallback,
            (Axis::Yaw, 6) => ExternalNav,
            (Axis::Yaw, 8) => Gsf,
            (Axis::Yaw, v) => Invalid(v),
            (_, 3) => Gps,
            (_, 4) => Beacon,
            (Axis::VelXy, 5) => OpticalFlow,
            (_, 6) => ExternalNav,
            (Axis::VelXy, 7) => WheelEncoder,
            (_, v) => Invalid(v),
        }
    }

    /// Encode back to the parameter value for this axis, `None` if not valid on that axis.
    pub fn to_param(self, axis: Axis) -> Option<i64> {
        (0..=8).find(|v| {
            NavSource::from_param(axis, *v) == self && !matches!(self, NavSource::Invalid(_))
        })
    }

    /// Plain-language name.
    pub fn words(self) -> String {
        match self {
            NavSource::None => "nothing".into(),
            NavSource::Baro => "the barometer".into(),
            NavSource::RangeFinder => "the rangefinder".into(),
            NavSource::Gps => "GPS".into(),
            NavSource::Beacon => "beacons".into(),
            NavSource::OpticalFlow => "optical flow".into(),
            NavSource::ExternalNav => "external navigation (VIO / SLAM)".into(),
            NavSource::WheelEncoder => "wheel encoders".into(),
            NavSource::Compass => "the compass".into(),
            NavSource::GpsYaw => "dual-antenna GPS".into(),
            NavSource::GpsYawCompassFallback => "dual-antenna GPS with compass fallback".into(),
            NavSource::Gsf => "the GSF yaw estimator (no compass)".into(),
            NavSource::Invalid(v) => format!("an invalid value ({v})"),
        }
    }

    /// True if this source depends on GNSS.
    pub fn uses_gps(self) -> bool {
        matches!(
            self,
            NavSource::Gps | NavSource::GpsYaw | NavSource::GpsYawCompassFallback
        )
    }
}

/// Coarse classification of a set, for badges in the UI.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum SourceSetKind {
    Unused,
    Gps,
    ExternalNav,
    OpticalFlow,
    Beacon,
    WheelEncoder,
    Mixed,
}

/// One EKF3 source set.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct SourceSet {
    /// 1, 2 or 3.
    pub index: u8,
    pub posxy: NavSource,
    pub velxy: NavSource,
    pub posz: NavSource,
    pub velz: NavSource,
    pub yaw: NavSource,
}

impl SourceSet {
    /// Read set `index` (1..=3) from params; missing parameters use ArduPilot defaults.
    pub fn from_params(params: &ParamMap, index: u8) -> SourceSet {
        let def = |axis: Axis| -> f32 {
            match (index, axis) {
                (1, Axis::PosXy) | (1, Axis::VelXy) | (1, Axis::VelZ) => 3.0,
                (1, Axis::PosZ) | (1, Axis::Yaw) => 1.0,
                (_, Axis::PosZ) => 1.0,
                _ => 0.0,
            }
        };
        let read = |axis: Axis| {
            let v = params::get_or(params, &param_name(index, axis), def(axis)).round() as i64;
            NavSource::from_param(axis, v)
        };
        SourceSet {
            index,
            posxy: read(Axis::PosXy),
            velxy: read(Axis::VelXy),
            posz: read(Axis::PosZ),
            velz: read(Axis::VelZ),
            yaw: read(Axis::Yaw),
        }
    }

    /// Source for an axis.
    pub fn get(&self, axis: Axis) -> NavSource {
        match axis {
            Axis::PosXy => self.posxy,
            Axis::VelXy => self.velxy,
            Axis::PosZ => self.posz,
            Axis::VelZ => self.velz,
            Axis::Yaw => self.yaw,
        }
    }

    /// True if any axis uses `src`.
    pub fn uses(&self, src: NavSource) -> bool {
        Axis::ALL.iter().any(|a| self.get(*a) == src)
    }

    /// True if any axis depends on GNSS.
    pub fn uses_gps(&self) -> bool {
        Axis::ALL.iter().any(|a| self.get(*a).uses_gps())
    }

    /// A set whose horizontal axes are both `None` is treated as unused.
    pub fn is_unused(&self) -> bool {
        self.posxy == NavSource::None && self.velxy == NavSource::None
    }

    pub fn kind(&self) -> SourceSetKind {
        if self.is_unused() {
            return SourceSetKind::Unused;
        }
        let horiz = [self.posxy, self.velxy];
        let all = |s: NavSource| horiz.iter().all(|h| *h == s || *h == NavSource::None);
        if all(NavSource::Gps) {
            SourceSetKind::Gps
        } else if all(NavSource::ExternalNav) {
            SourceSetKind::ExternalNav
        } else if self.velxy == NavSource::OpticalFlow && self.posxy == NavSource::None {
            SourceSetKind::OpticalFlow
        } else if all(NavSource::Beacon) {
            SourceSetKind::Beacon
        } else if self.velxy == NavSource::WheelEncoder && self.posxy == NavSource::None {
            SourceSetKind::WheelEncoder
        } else {
            SourceSetKind::Mixed
        }
    }

    /// Plain-language description, e.g. "Set 1 (GPS): horizontal position from GPS, ...".
    pub fn describe(&self) -> String {
        if self.is_unused() {
            return format!(
                "Set {}: not configured (no horizontal position or velocity source).",
                self.index
            );
        }
        let parts: Vec<String> = Axis::ALL
            .iter()
            .map(|a| format!("{} from {}", a.words(), self.get(*a).words()))
            .collect();
        format!(
            "Set {} ({:?}): {}.",
            self.index,
            self.kind(),
            parts.join(", ")
        )
    }

    /// Parameter writes that make this set's values (used for "apply preset").
    pub fn to_param_fixes(&self, reason: &str) -> Vec<ParamFix> {
        Axis::ALL
            .iter()
            .filter_map(|a| {
                self.get(*a)
                    .to_param(*a)
                    .map(|v| ParamFix::new(param_name(self.index, *a), v as f32, reason))
            })
            .collect()
    }
}

/// All three source sets plus options.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SourceSets {
    pub sets: [SourceSet; 3],
    /// `EK3_SRC_OPTIONS` bitmask (bit 0 FuseAllVelocities, bit 1 AlignExtNavPosWhenUsingOptFlow).
    pub options: u32,
}

impl SourceSets {
    pub fn from_params(params: &ParamMap) -> SourceSets {
        SourceSets {
            sets: [
                SourceSet::from_params(params, 1),
                SourceSet::from_params(params, 2),
                SourceSet::from_params(params, 3),
            ],
            options: params::get_int(params, "EK3_SRC_OPTIONS")
                .unwrap_or(1)
                .clamp(0, u32::MAX as i64) as u32,
        }
    }

    /// Set by index 1..=3.
    pub fn get(&self, index: u8) -> Option<&SourceSet> {
        if (1..=3).contains(&index) {
            self.sets.get(usize::from(index) - 1)
        } else {
            None
        }
    }

    /// First set index whose kind is External Nav, if any.
    pub fn find_kind(&self, kind: SourceSetKind) -> Option<u8> {
        self.sets.iter().find(|s| s.kind() == kind).map(|s| s.index)
    }

    /// True if FuseAllVelocities (bit 0) is set.
    pub fn fuse_all_velocities(&self) -> bool {
        self.options & 1 != 0
    }

    /// Descriptions of all three sets plus options.
    pub fn describe(&self) -> Vec<String> {
        let mut v: Vec<String> = self.sets.iter().map(|s| s.describe()).collect();
        v.push(if self.fuse_all_velocities() {
            "Option FuseAllVelocities is on: every configured velocity source in any set is fused at once.".into()
        } else {
            "Only the active set's velocity sources are fused.".into()
        });
        v
    }
}

/// Severity of a configuration issue.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Severity {
    Info,
    Warning,
    Error,
}

/// A configuration problem with optional suggested fixes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Issue {
    pub severity: Severity,
    /// Set index (1..=3) or 0 for global issues.
    pub set: u8,
    pub message: String,
    pub fixes: Vec<ParamFix>,
}

impl Issue {
    fn new(severity: Severity, set: u8, message: impl Into<String>) -> Self {
        Self {
            severity,
            set,
            message: message.into(),
            fixes: Vec::new(),
        }
    }
    fn fix(mut self, f: ParamFix) -> Self {
        self.fixes.push(f);
        self
    }
}

/// Returns the RC channel numbers (1..=16) whose `RCx_OPTION` is 90.
pub fn rc_source_channels(params: &ParamMap) -> Vec<u8> {
    (1u8..=16)
        .filter(|ch| {
            params::get_int(params, &format!("RC{ch}_OPTION")) == Some(RC_AUX_EKF_SOURCE_SET)
        })
        .collect()
}

/// Validate all source sets against the rest of the parameter map.
pub fn validate(params: &ParamMap) -> Vec<Issue> {
    let sets = SourceSets::from_params(params);
    let mut out = Vec::new();
    let geti = |n: &str| params::get_int(params, n);

    if let Some(t) = geti("AHRS_EKF_TYPE") {
        if t != 3 {
            out.push(
                Issue::new(
                    Severity::Error,
                    0,
                    format!("AHRS_EKF_TYPE is {t}; source sets need EKF3 (3)."),
                )
                .fix(ParamFix::new("AHRS_EKF_TYPE", 3.0, "use EKF3")),
            );
        }
    }
    if geti("EK3_ENABLE") == Some(0) {
        out.push(
            Issue::new(Severity::Error, 0, "EK3_ENABLE is 0; EKF3 is disabled.")
                .fix(ParamFix::new("EK3_ENABLE", 1.0, "enable EKF3")),
        );
    }

    for s in &sets.sets {
        let i = s.index;
        for a in Axis::ALL {
            if let NavSource::Invalid(v) = s.get(a) {
                out.push(Issue::new(
                    Severity::Error,
                    i,
                    format!(
                        "{} = {v} is not a valid {} source.",
                        param_name(i, a),
                        a.words()
                    ),
                ));
            }
        }
        if s.is_unused() {
            continue;
        }
        if s.uses(NavSource::ExternalNav) && geti("VISO_TYPE").unwrap_or(0) == 0 {
            out.push(
                Issue::new(
                    Severity::Error,
                    i,
                    format!(
                        "Set {i} uses external navigation but VISO_TYPE is 0 (no visual odometry)."
                    ),
                )
                .fix(ParamFix::new(
                    "VISO_TYPE",
                    1.0,
                    "enable MAVLink visual odometry",
                )),
            );
        }
        if s.velxy == NavSource::OpticalFlow && geti("FLOW_TYPE").unwrap_or(0) == 0 {
            out.push(Issue::new(
                Severity::Error,
                i,
                format!("Set {i} uses optical flow but FLOW_TYPE is 0."),
            ));
        }
        if s.posz == NavSource::RangeFinder && geti("RNGFND1_TYPE").unwrap_or(0) == 0 {
            out.push(Issue::new(
                Severity::Error,
                i,
                format!("Set {i} uses the rangefinder for height but RNGFND1_TYPE is 0."),
            ));
        }
        if s.uses(NavSource::Beacon) && geti("BCN_TYPE").unwrap_or(0) == 0 {
            out.push(Issue::new(
                Severity::Error,
                i,
                format!("Set {i} uses beacons but BCN_TYPE is 0."),
            ));
        }
        if s.uses_gps() {
            let gps_type = geti("GPS1_TYPE").or_else(|| geti("GPS_TYPE")).unwrap_or(1);
            if gps_type == 0 {
                out.push(Issue::new(
                    Severity::Error,
                    i,
                    format!("Set {i} uses GPS but GPS1_TYPE is 0."),
                ));
            }
        }
        if s.yaw == NavSource::Compass && geti("COMPASS_USE") == Some(0) {
            out.push(
                Issue::new(
                    Severity::Error,
                    i,
                    format!("Set {i} takes heading from the compass but COMPASS_USE is 0."),
                )
                .fix(ParamFix::new(
                    param_name(i, Axis::Yaw),
                    8.0,
                    "use the GSF yaw estimator instead",
                )),
            );
        }
        if s.posxy == NavSource::None && s.velxy != NavSource::None {
            out.push(Issue::new(
                Severity::Info,
                i,
                format!("Set {i} has velocity but no position source: position will drift slowly (normal for optical flow)."),
            ));
        }
        if s.posxy == NavSource::ExternalNav && s.yaw == NavSource::Compass {
            out.push(
                Issue::new(
                    Severity::Warning,
                    i,
                    format!("Set {i} uses external-nav position with compass heading; indoors the compass is often disturbed and VIO yaw is usually better."),
                )
                .fix(ParamFix::new(param_name(i, Axis::Yaw), 6.0, "take heading from external nav")),
            );
        }
        if s.posxy == NavSource::ExternalNav && s.posz == NavSource::Gps {
            out.push(Issue::new(Severity::Warning, i, format!("Set {i} mixes external-nav position with GPS height; GPS height disappears with GPS.")));
        }
    }

    let rc = rc_source_channels(params);
    if rc.len() > 1 {
        out.push(Issue::new(Severity::Warning, 0, format!("More than one RC channel has option 90 (channels {rc:?}); only the last moved one wins.")));
    }
    if !rc.is_empty() {
        for s in &sets.sets[1..] {
            if s.is_unused() {
                out.push(Issue::new(
                    Severity::Warning,
                    s.index,
                    format!(
                        "RC switch (option 90) can select set {} but it is not configured.",
                        s.index
                    ),
                ));
            }
        }
    }
    if sets.sets.iter().all(|s| s.uses_gps() || s.is_unused()) {
        out.push(Issue::new(
            Severity::Warning,
            0,
            "Every configured set depends on GPS: there is no GNSS-denied fallback.",
        ));
    }
    out.sort_by(|a, b| b.severity.cmp(&a.severity).then(a.set.cmp(&b.set)));
    out
}

/// Parameter changes that turn `set` (2 or 3 normally) into an external-nav (VIO) set and enable VISO.
pub fn ext_nav_preset(set: u8, use_baro_height: bool) -> Result<Vec<ParamFix>, SourceSetError> {
    if !(1..=3).contains(&set) {
        return Err(SourceSetError::InvalidSet(set));
    }
    let s = SourceSet {
        index: set,
        posxy: NavSource::ExternalNav,
        velxy: NavSource::ExternalNav,
        posz: if use_baro_height {
            NavSource::Baro
        } else {
            NavSource::ExternalNav
        },
        velz: NavSource::ExternalNav,
        yaw: NavSource::ExternalNav,
    };
    let mut v = s.to_param_fixes("external-nav (VIO) source set");
    v.push(ParamFix::new(
        "VISO_TYPE",
        1.0,
        "accept VISION_POSITION_ESTIMATE / ODOMETRY over MAVLink",
    ));
    v.push(ParamFix::new(
        "EK3_SRC_OPTIONS",
        0.0,
        "do not fuse GPS velocity while on VIO",
    ));
    Ok(v)
}

#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum SourceSetError {
    #[error("source set must be 1, 2 or 3 (got {0})")]
    InvalidSet(u8),
}

/// A MAVLink command to send, as plain data (the caller builds COMMAND_LONG).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CommandSpec {
    pub command: u16,
    pub params: [f32; 7],
}

/// Build `MAV_CMD_SET_EKF_SOURCE_SET` for set 1..=3.
pub fn switch_command(set: u8) -> Result<CommandSpec, SourceSetError> {
    if !(1..=3).contains(&set) {
        return Err(SourceSetError::InvalidSet(set));
    }
    Ok(CommandSpec {
        command: MAV_CMD_SET_EKF_SOURCE_SET,
        params: [f32::from(set), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    })
}

/// Map an aux-switch PWM to the selected set (low = 1, middle = 2, high = 3). 0 PWM = no signal.
pub fn rc_pwm_to_set(pwm: u16) -> Option<u8> {
    match pwm {
        0 => None,
        p if p < AUX_PWM_LOW => Some(1),
        p if p > AUX_PWM_HIGH => Some(3),
        _ => Some(2),
    }
}

/// Parse a status text announcing the active source set, e.g. "EKF3 IMU0 source set 2" or
/// "EKF3 IMU1 using source set 3". Returns the set number.
pub fn parse_source_set_text(text: &str) -> Option<u8> {
    let lower = text.to_ascii_lowercase();
    if !lower.contains("ekf") {
        return None;
    }
    let idx = lower.find("source set")?;
    let rest = lower.get(idx + "source set".len()..)?;
    let digit = rest.trim_start().chars().next()?;
    let n = digit.to_digit(10)?;
    if (1..=3).contains(&n) {
        u8::try_from(n).ok()
    } else {
        None
    }
}

/// Why the tracked active set changed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ChangeOrigin {
    CommandAck,
    StatusText,
    RcSwitch,
}

/// Events emitted by the tracker.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum TrackerEvent {
    Changed {
        from: Option<u8>,
        to: u8,
        origin: ChangeOrigin,
    },
    Rejected {
        requested: u8,
        result: u8,
    },
    TimedOut {
        requested: u8,
    },
}

/// Result of a COMMAND_ACK, decoupled from MAVLink: `0` = accepted (MAV_RESULT_ACCEPTED).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct AckInfo {
    pub command: u16,
    pub result: u8,
}

/// Tracks the active source set. ArduPilot has no message reporting the active set, so the GCS infers
/// it from its own accepted commands, autopilot status text and the RC aux switch.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ActiveSourceTracker {
    active: Option<u8>,
    pending: Option<(u8, f64)>,
    last_rc_set: Option<u8>,
}

impl ActiveSourceTracker {
    /// New tracker; ArduPilot boots on set 1 unless an RC switch says otherwise.
    pub fn new() -> Self {
        Self {
            active: Some(1),
            pending: None,
            last_rc_set: None,
        }
    }
    pub fn active(&self) -> Option<u8> {
        self.active
    }
    pub fn pending(&self) -> Option<u8> {
        self.pending.map(|p| p.0)
    }

    fn change(&mut self, to: u8, origin: ChangeOrigin) -> Option<TrackerEvent> {
        if self.active == Some(to) {
            return None;
        }
        let from = self.active;
        self.active = Some(to);
        Some(TrackerEvent::Changed { from, to, origin })
    }

    /// Record that a switch command was sent at time `t` (seconds).
    pub fn on_command_sent(&mut self, set: u8, t: f64) -> Result<(), SourceSetError> {
        if !(1..=3).contains(&set) {
            return Err(SourceSetError::InvalidSet(set));
        }
        self.pending = Some((set, t));
        Ok(())
    }

    /// Feed a COMMAND_ACK.
    pub fn on_command_ack(&mut self, ack: AckInfo) -> Option<TrackerEvent> {
        if ack.command != MAV_CMD_SET_EKF_SOURCE_SET {
            return None;
        }
        let (req, _) = self.pending.take()?;
        if ack.result == 0 {
            self.change(req, ChangeOrigin::CommandAck)
        } else {
            Some(TrackerEvent::Rejected {
                requested: req,
                result: ack.result,
            })
        }
    }

    /// Feed a STATUSTEXT.
    pub fn on_status_text(&mut self, text: &str) -> Option<TrackerEvent> {
        let n = parse_source_set_text(text)?;
        if self.pending.map(|p| p.0) == Some(n) {
            self.pending = None;
        }
        self.change(n, ChangeOrigin::StatusText)
    }

    /// Feed RC_CHANNELS (index 0 = channel 1). Only a change of switch position switches the set,
    /// exactly like ArduPilot's aux functions.
    pub fn on_rc_channels(&mut self, channels: &[u16], params: &ParamMap) -> Option<TrackerEvent> {
        let ch = *rc_source_channels(params).last()?;
        let pwm = *channels.get(usize::from(ch) - 1)?;
        let set = rc_pwm_to_set(pwm)?;
        let prev = self.last_rc_set.replace(set);
        if prev == Some(set) {
            return None;
        }
        self.change(set, ChangeOrigin::RcSwitch)
    }

    /// Call periodically; reports a timed-out request.
    pub fn poll(&mut self, t: f64) -> Option<TrackerEvent> {
        let (req, sent) = self.pending?;
        if t - sent > SWITCH_TIMEOUT_S {
            self.pending = None;
            return Some(TrackerEvent::TimedOut { requested: req });
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::from_pairs;

    fn vio_params() -> ParamMap {
        from_pairs(&[
            ("AHRS_EKF_TYPE", 3.0),
            ("EK3_ENABLE", 1.0),
            ("EK3_SRC1_POSXY", 3.0),
            ("EK3_SRC1_VELXY", 3.0),
            ("EK3_SRC1_POSZ", 1.0),
            ("EK3_SRC1_VELZ", 3.0),
            ("EK3_SRC1_YAW", 1.0),
            ("EK3_SRC2_POSXY", 6.0),
            ("EK3_SRC2_VELXY", 6.0),
            ("EK3_SRC2_POSZ", 1.0),
            ("EK3_SRC2_VELZ", 6.0),
            ("EK3_SRC2_YAW", 6.0),
            ("EK3_SRC3_POSXY", 0.0),
            ("EK3_SRC3_VELXY", 5.0),
            ("EK3_SRC3_POSZ", 2.0),
            ("EK3_SRC3_VELZ", 0.0),
            ("EK3_SRC3_YAW", 1.0),
            ("EK3_SRC_OPTIONS", 0.0),
            ("VISO_TYPE", 1.0),
            ("FLOW_TYPE", 6.0),
            ("RNGFND1_TYPE", 10.0),
            ("RC7_OPTION", 90.0),
        ])
    }

    #[test]
    fn decode_sources_per_axis() {
        assert_eq!(NavSource::from_param(Axis::PosZ, 1), NavSource::Baro);
        assert_eq!(NavSource::from_param(Axis::Yaw, 1), NavSource::Compass);
        assert_eq!(NavSource::from_param(Axis::Yaw, 2), NavSource::GpsYaw);
        assert_eq!(NavSource::from_param(Axis::PosZ, 2), NavSource::RangeFinder);
        assert_eq!(
            NavSource::from_param(Axis::VelXy, 5),
            NavSource::OpticalFlow
        );
        assert_eq!(NavSource::from_param(Axis::PosXy, 5), NavSource::Invalid(5));
        assert_eq!(NavSource::from_param(Axis::Yaw, 8), NavSource::Gsf);
        assert_eq!(NavSource::ExternalNav.to_param(Axis::Yaw), Some(6));
        assert_eq!(NavSource::Baro.to_param(Axis::PosXy), None);
        assert_eq!(NavSource::Invalid(9).to_param(Axis::PosXy), None);
        assert!(NavSource::GpsYaw.uses_gps());
        assert!(NavSource::Invalid(3).words().contains('3'));
        for a in Axis::ALL {
            assert!(!a.suffix().is_empty());
            assert!(!a.words().is_empty());
        }
        assert_eq!(param_name(2, Axis::VelXy), "EK3_SRC2_VELXY");
    }

    #[test]
    fn parse_and_describe_sets() {
        let sets = SourceSets::from_params(&vio_params());
        assert_eq!(sets.sets[0].kind(), SourceSetKind::Gps);
        assert_eq!(sets.sets[1].kind(), SourceSetKind::ExternalNav);
        assert_eq!(sets.sets[2].kind(), SourceSetKind::OpticalFlow);
        assert_eq!(sets.find_kind(SourceSetKind::ExternalNav), Some(2));
        assert!(!sets.fuse_all_velocities());
        assert!(sets.get(2).is_some_and(|s| s.uses(NavSource::ExternalNav)));
        assert!(sets.get(0).is_none() && sets.get(4).is_none());
        let d = sets.sets[0].describe();
        assert!(d.contains("horizontal position from GPS"), "{d}");
        assert!(d.contains("height from the barometer"));
        assert!(sets.sets[1].describe().contains("external navigation"));
        assert_eq!(sets.describe().len(), 4);
        // Defaults when absent.
        let def = SourceSets::from_params(&ParamMap::new());
        assert_eq!(def.sets[0].kind(), SourceSetKind::Gps);
        assert!(def.sets[1].is_unused());
        assert!(def.sets[1].describe().contains("not configured"));
        assert!(def.fuse_all_velocities());
    }

    #[test]
    fn kinds_mixed_beacon_wheel() {
        let mk = |p, v| SourceSet {
            index: 1,
            posxy: p,
            velxy: v,
            posz: NavSource::Baro,
            velz: NavSource::None,
            yaw: NavSource::Compass,
        };
        assert_eq!(
            mk(NavSource::Beacon, NavSource::Beacon).kind(),
            SourceSetKind::Beacon
        );
        assert_eq!(
            mk(NavSource::None, NavSource::WheelEncoder).kind(),
            SourceSetKind::WheelEncoder
        );
        assert_eq!(
            mk(NavSource::Gps, NavSource::ExternalNav).kind(),
            SourceSetKind::Mixed
        );
        let fixes = mk(NavSource::Gps, NavSource::Gps).to_param_fixes("x");
        assert_eq!(fixes.len(), 5); // VELZ None -> 0 is still a valid value
        assert!(
            fixes
                .iter()
                .any(|f| f.name == "EK3_SRC1_POSZ" && f.value == 1.0)
        );
    }

    #[test]
    fn validation_good_config_has_no_errors() {
        let issues = validate(&vio_params());
        assert!(
            issues.iter().all(|i| i.severity != Severity::Error),
            "{issues:?}"
        );
    }

    #[test]
    fn validation_catches_ext_nav_without_viso() {
        let mut p = vio_params();
        p.insert("VISO_TYPE".into(), 0.0);
        p.insert("FLOW_TYPE".into(), 0.0);
        p.insert("RNGFND1_TYPE".into(), 0.0);
        p.insert("AHRS_EKF_TYPE".into(), 2.0);
        p.insert("EK3_ENABLE".into(), 0.0);
        p.insert("COMPASS_USE".into(), 0.0);
        p.insert("GPS1_TYPE".into(), 0.0);
        p.insert("EK3_SRC1_POSXY".into(), 5.0);
        p.insert("BCN_TYPE".into(), 0.0);
        let issues = validate(&p);
        let msgs: Vec<&str> = issues.iter().map(|i| i.message.as_str()).collect();
        assert!(
            msgs.iter().any(|m| m.contains("VISO_TYPE is 0")),
            "{msgs:?}"
        );
        assert!(msgs.iter().any(|m| m.contains("FLOW_TYPE")));
        assert!(msgs.iter().any(|m| m.contains("RNGFND1_TYPE")));
        assert!(msgs.iter().any(|m| m.contains("AHRS_EKF_TYPE")));
        assert!(msgs.iter().any(|m| m.contains("EK3_ENABLE")));
        assert!(msgs.iter().any(|m| m.contains("COMPASS_USE")));
        assert!(msgs.iter().any(|m| m.contains("GPS1_TYPE")));
        assert!(msgs.iter().any(|m| m.contains("not a valid")));
        assert_eq!(issues[0].severity, Severity::Error);
        let viso = issues
            .iter()
            .find(|i| i.message.contains("VISO_TYPE"))
            .unwrap();
        assert_eq!(viso.fixes[0].name, "VISO_TYPE");
    }

    #[test]
    fn validation_warnings() {
        let mut p = from_pairs(&[("RC6_OPTION", 90.0), ("RC8_OPTION", 90.0)]);
        let issues = validate(&p);
        assert!(
            issues
                .iter()
                .any(|i| i.message.contains("More than one RC"))
        );
        assert!(issues.iter().any(|i| i.message.contains("not configured")));
        assert!(
            issues
                .iter()
                .any(|i| i.message.contains("no GNSS-denied fallback"))
        );
        p.insert("EK3_SRC2_POSXY".into(), 6.0);
        p.insert("EK3_SRC2_YAW".into(), 1.0);
        p.insert("EK3_SRC2_POSZ".into(), 3.0);
        p.insert("VISO_TYPE".into(), 1.0);
        p.insert("EK3_SRC3_VELXY".into(), 5.0);
        p.insert("FLOW_TYPE".into(), 6.0);
        p.insert("BCN_TYPE".into(), 1.0);
        let issues = validate(&p);
        assert!(issues.iter().any(|i| i.message.contains("compass heading")));
        assert!(issues.iter().any(|i| i.message.contains("GPS height")));
        assert!(
            issues
                .iter()
                .any(|i| i.message.contains("velocity but no position"))
        );
    }

    #[test]
    fn preset_and_switch_command() {
        let f = ext_nav_preset(2, true).unwrap();
        assert!(
            f.iter()
                .any(|x| x.name == "EK3_SRC2_POSXY" && x.value == 6.0)
        );
        assert!(
            f.iter()
                .any(|x| x.name == "EK3_SRC2_POSZ" && x.value == 1.0)
        );
        assert!(f.iter().any(|x| x.name == "VISO_TYPE"));
        assert!(
            ext_nav_preset(3, false)
                .unwrap()
                .iter()
                .any(|x| x.name == "EK3_SRC3_POSZ" && x.value == 6.0)
        );
        assert_eq!(ext_nav_preset(0, true), Err(SourceSetError::InvalidSet(0)));
        let c = switch_command(2).unwrap();
        assert_eq!(c.command, 42007);
        assert_eq!(c.params[0], 2.0);
        assert!(switch_command(4).is_err());
        assert!(SourceSetError::InvalidSet(4).to_string().contains('4'));
    }

    #[test]
    fn rc_and_text_parsing() {
        assert_eq!(rc_pwm_to_set(1000), Some(1));
        assert_eq!(rc_pwm_to_set(1500), Some(2));
        assert_eq!(rc_pwm_to_set(1900), Some(3));
        assert_eq!(rc_pwm_to_set(0), None);
        assert_eq!(parse_source_set_text("EKF3 IMU0 source set 2"), Some(2));
        assert_eq!(
            parse_source_set_text("EKF3 IMU1 using source set 3"),
            Some(3)
        );
        assert_eq!(parse_source_set_text("EKF3 IMU0 source set 7"), None);
        assert_eq!(parse_source_set_text("source set 2"), None);
        assert_eq!(parse_source_set_text("EKF3 source set"), None);
        assert_eq!(rc_source_channels(&vio_params()), vec![7]);
    }

    #[test]
    fn tracker_flow() {
        let p = vio_params();
        let mut t = ActiveSourceTracker::new();
        assert_eq!(t.active(), Some(1));
        assert!(t.on_command_sent(5, 0.0).is_err());
        t.on_command_sent(2, 0.0).unwrap();
        assert_eq!(t.pending(), Some(2));
        assert_eq!(
            t.on_command_ack(AckInfo {
                command: 400,
                result: 0
            }),
            None
        );
        assert_eq!(
            t.on_command_ack(AckInfo {
                command: 42007,
                result: 0
            }),
            Some(TrackerEvent::Changed {
                from: Some(1),
                to: 2,
                origin: ChangeOrigin::CommandAck
            })
        );
        // Rejected.
        t.on_command_sent(3, 1.0).unwrap();
        assert_eq!(
            t.on_command_ack(AckInfo {
                command: 42007,
                result: 4
            }),
            Some(TrackerEvent::Rejected {
                requested: 3,
                result: 4
            })
        );
        assert_eq!(t.active(), Some(2));
        // Timeout.
        t.on_command_sent(3, 10.0).unwrap();
        assert_eq!(t.poll(11.0), None);
        assert_eq!(t.poll(14.0), Some(TrackerEvent::TimedOut { requested: 3 }));
        assert_eq!(t.poll(15.0), None);
        // Status text.
        t.on_command_sent(3, 20.0).unwrap();
        assert!(matches!(
            t.on_status_text("EKF3 IMU0 source set 3"),
            Some(TrackerEvent::Changed {
                to: 3,
                origin: ChangeOrigin::StatusText,
                ..
            })
        ));
        assert_eq!(t.pending(), None);
        assert_eq!(t.on_status_text("EKF3 IMU1 source set 3"), None);
        assert_eq!(t.on_status_text("hello"), None);
        // RC switch: first observation sets, unchanged position does nothing.
        let mut ch = [1500u16; 16];
        ch[6] = 1000;
        assert!(matches!(
            t.on_rc_channels(&ch, &p),
            Some(TrackerEvent::Changed {
                to: 1,
                origin: ChangeOrigin::RcSwitch,
                ..
            })
        ));
        t.on_command_sent(2, 30.0).unwrap();
        t.on_command_ack(AckInfo {
            command: 42007,
            result: 0,
        });
        assert_eq!(t.on_rc_channels(&ch, &p), None); // switch not moved: GCS command wins
        assert_eq!(t.active(), Some(2));
        ch[6] = 2000;
        assert!(matches!(
            t.on_rc_channels(&ch, &p),
            Some(TrackerEvent::Changed { to: 3, .. })
        ));
        assert_eq!(t.on_rc_channels(&ch, &ParamMap::new()), None);
        assert_eq!(t.on_rc_channels(&ch[..3], &p), None);
        assert_eq!(ActiveSourceTracker::default().active(), None);
    }
}
