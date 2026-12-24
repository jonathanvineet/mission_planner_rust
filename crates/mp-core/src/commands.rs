//! COMMAND_LONG / COMMAND_INT with COMMAND_ACK tracking (retries, IN_PROGRESS) plus typed helpers for every
//! command the GCS needs. Angles in the API are radians, distances metres, speeds m/s; conversion to the
//! units each MAV_CMD expects happens here.

use std::sync::Arc;
use std::time::Duration;

use mavlink::dialects::ardupilotmega::{
    COMMAND_INT_DATA, COMMAND_LONG_DATA, MavCmd, MavDataStream, MavFrame, MavMessage, MavModeFlag,
    MavResult, PositionTargetTypemask, REQUEST_DATA_STREAM_DATA, SET_GPS_GLOBAL_ORIGIN_DATA,
    SET_MODE_DATA, SET_POSITION_TARGET_GLOBAL_INT_DATA, SET_POSITION_TARGET_LOCAL_NED_DATA,
};
use parking_lot::RwLock;
use serde::{Deserialize, Serialize};

use crate::conn::{Conn, wait_for};
use crate::error::{CoreError, Result};
use crate::modes;
use crate::state::VehicleState;
use crate::task::{Task, TaskCtx};
use crate::util::deg_to_e7;

/// Magic value for forced arm/disarm (`param2` of MAV_CMD_COMPONENT_ARM_DISARM).
pub const FORCE_ARM_MAGIC: f32 = 21196.0;

/// Retry/timeout policy for commands.
#[derive(Debug, Clone)]
pub struct CommandConfig {
    pub ack_timeout: Duration,
    pub retries: u32,
    /// How long to keep waiting after a MAV_RESULT_IN_PROGRESS ack.
    pub in_progress_timeout: Duration,
}

impl Default for CommandConfig {
    fn default() -> Self {
        CommandConfig {
            ack_timeout: Duration::from_millis(1500),
            retries: 3,
            in_progress_timeout: Duration::from_secs(30),
        }
    }
}

/// A successful command acknowledgement.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CommandOutcome {
    pub result: MavResult,
    pub result_param2: i32,
    /// Last progress % reported via IN_PROGRESS acks.
    pub progress: Option<u8>,
}

fn wait_ack(
    conn: &Conn,
    ctx: &TaskCtx,
    rx: &crossbeam_channel::Receiver<mp_mavlink::Frame>,
    cmd: MavCmd,
    cfg: &CommandConfig,
    source: (u8, Option<u8>),
) -> Result<Option<CommandOutcome>> {
    let mut progress = None;
    let mut timeout = cfg.ack_timeout;
    loop {
        let ack = wait_for(rx, ctx, timeout, |f| {
            if f.header.system_id != u32::from(source.0)
                || source.1.is_some_and(|id| f.header.component_id != id)
            {
                return None;
            }
            match &f.msg {
                MavMessage::COMMAND_ACK(a)
                    if a.command == cmd
                        && (a.target_system == 0 || a.target_system == conn.gcs_sysid())
                        && (a.target_component == 0 || a.target_component == conn.gcs_compid()) =>
                {
                    Some(a.clone())
                }
                _ => None,
            }
        })?;
        let Some(a) = ack else { return Ok(None) };
        match a.result {
            MavResult::MAV_RESULT_ACCEPTED => {
                return Ok(Some(CommandOutcome {
                    result: a.result,
                    result_param2: a.result_param2,
                    progress,
                }));
            }
            MavResult::MAV_RESULT_IN_PROGRESS => {
                if a.progress != u8::MAX {
                    progress = Some(a.progress);
                    ctx.progress(a.progress as u64, 100, format!("{cmd:?} in progress"));
                }
                timeout = cfg.in_progress_timeout;
            }
            other => {
                return Err(CoreError::CommandRejected {
                    command: format!("{cmd:?}"),
                    result: other,
                });
            }
        }
    }
}

/// Send COMMAND_LONG and wait for an ACCEPTED ack (retrying with incrementing `confirmation`).
pub fn send_command_long(
    conn: &Conn,
    ctx: &TaskCtx,
    cfg: &CommandConfig,
    cmd: MavCmd,
    p: [f32; 7],
) -> Result<CommandOutcome> {
    long_to(conn, ctx, cfg, cmd, p, None)
}

fn long_to(
    conn: &Conn,
    ctx: &TaskCtx,
    cfg: &CommandConfig,
    cmd: MavCmd,
    p: [f32; 7],
    component: Option<u8>,
) -> Result<CommandOutcome> {
    let t = conn.require_target()?;
    let rx = conn.subscribe();
    for attempt in 0..=cfg.retries {
        ctx.check()?;
        conn.send(&MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            param1: p[0],
            param2: p[1],
            param3: p[2],
            param4: p[3],
            param5: p[4],
            param6: p[5],
            param7: p[6],
            command: cmd,
            target_system: t.sysid,
            target_component: component.unwrap_or(t.compid),
            confirmation: attempt.min(255) as u8,
        }))?;
        if let Some(o) = wait_ack(conn, ctx, &rx, cmd, cfg, (t.sysid, component))? {
            return Ok(o);
        }
    }
    Err(CoreError::Timeout(format!("no COMMAND_ACK for {cmd:?}")))
}

/// Send COMMAND_INT (positions as degrees; converted to 1e7 integers) and wait for the ack.
#[allow(
    clippy::too_many_arguments,
    reason = "COMMAND_INT fields: params, frame and position, as on the wire"
)]
pub fn send_command_int(
    conn: &Conn,
    ctx: &TaskCtx,
    cfg: &CommandConfig,
    cmd: MavCmd,
    frame: MavFrame,
    p: [f32; 4],
    lat: f64,
    lon: f64,
    z: f32,
) -> Result<CommandOutcome> {
    let t = conn.require_target()?;
    let rx = conn.subscribe();
    for _ in 0..=cfg.retries {
        conn.send(&MavMessage::COMMAND_INT(COMMAND_INT_DATA {
            param1: p[0],
            param2: p[1],
            param3: p[2],
            param4: p[3],
            x: deg_to_e7(lat),
            y: deg_to_e7(lon),
            z,
            command: cmd,
            target_system: t.sysid,
            target_component: t.compid,
            frame,
            current: 0,
            autocontinue: 0,
        }))?;
        if let Some(o) = wait_ack(conn, ctx, &rx, cmd, cfg, (t.sysid, None))? {
            return Ok(o);
        }
    }
    Err(CoreError::Timeout(format!("no COMMAND_ACK for {cmd:?}")))
}

/// Speed selector for MAV_CMD_DO_CHANGE_SPEED.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpeedKind {
    Airspeed = 0,
    Groundspeed = 1,
    Climb = 2,
    Descent = 3,
}

/// Motor-test throttle interpretation (MOTOR_TEST_THROTTLE_TYPE).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorTestThrottle {
    Percent = 0,
    Pwm = 1,
    Pilot = 2,
}

/// MAV_CMD_PREFLIGHT_CALIBRATION variants (one sensor at a time, as Mission Planner does).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PreflightCalibration {
    /// param1=1
    Gyro,
    /// param3=1 (ArduPilot also zeroes airspeed sensors here)
    Baro,
    /// param5=2: "level" / board trim
    Level,
    /// param5=4: simple accelerometer calibration
    AccelSimple,
    /// param5=1: start full 6-point accel calibration (see `calibration::AccelCalibration`)
    AccelFull,
    /// param6=2: airspeed calibration
    Airspeed,
    /// param6=1: compass/motor interference (compassmot)
    CompassMot,
    /// param4=1: radio trim (Plane)
    RadioTrim,
}

impl PreflightCalibration {
    /// The 7 COMMAND_LONG params.
    pub fn params(self) -> [f32; 7] {
        let mut p = [0.0; 7];
        match self {
            PreflightCalibration::Gyro => p[0] = 1.0,
            PreflightCalibration::Baro => p[2] = 1.0,
            PreflightCalibration::Level => p[4] = 2.0,
            PreflightCalibration::AccelSimple => p[4] = 4.0,
            PreflightCalibration::AccelFull => p[4] = 1.0,
            PreflightCalibration::Airspeed => p[5] = 2.0,
            PreflightCalibration::CompassMot => p[5] = 1.0,
            PreflightCalibration::RadioTrim => p[3] = 1.0,
        }
        p
    }
}

/// Requested stream rates (Hz) for REQUEST_DATA_STREAM, Mission Planner's defaults.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct StreamRates {
    pub raw_sensors: u16,
    pub extended_status: u16,
    pub rc_channels: u16,
    pub raw_controller: u16,
    pub position: u16,
    pub extra1: u16,
    pub extra2: u16,
    pub extra3: u16,
}

impl Default for StreamRates {
    /// MP: rateattitude=4 (EXTRA1, EXTRA2), rateposition=2, ratestatus=2, ratesensors=2 (RAW_SENSORS, EXTRA3), raterc=2.
    fn default() -> Self {
        StreamRates {
            raw_sensors: 2,
            extended_status: 2,
            rc_channels: 2,
            raw_controller: 0,
            position: 2,
            extra1: 4,
            extra2: 4,
            extra3: 2,
        }
    }
}

impl StreamRates {
    /// `(stream, rate)` pairs to request.
    pub fn streams(&self) -> [(MavDataStream, u16); 8] {
        [
            (MavDataStream::MAV_DATA_STREAM_RAW_SENSORS, self.raw_sensors),
            (
                MavDataStream::MAV_DATA_STREAM_EXTENDED_STATUS,
                self.extended_status,
            ),
            (MavDataStream::MAV_DATA_STREAM_RC_CHANNELS, self.rc_channels),
            (
                MavDataStream::MAV_DATA_STREAM_RAW_CONTROLLER,
                self.raw_controller,
            ),
            (MavDataStream::MAV_DATA_STREAM_POSITION, self.position),
            (MavDataStream::MAV_DATA_STREAM_EXTRA1, self.extra1),
            (MavDataStream::MAV_DATA_STREAM_EXTRA2, self.extra2),
            (MavDataStream::MAV_DATA_STREAM_EXTRA3, self.extra3),
        ]
    }
}

/// Type mask for "position only" setpoints.
pub const TYPEMASK_POSITION_ONLY: u16 = 0x0FF8;
/// Type mask for "velocity only" setpoints.
pub const TYPEMASK_VELOCITY_ONLY: u16 = 0x0FC7;

/// Command helpers for one vehicle. Every acked command returns a [`Task`]; fire-and-forget messages return
/// `Result<()>` immediately (they never block on I/O beyond the transport send).
#[derive(Clone)]
pub struct Commands {
    conn: Conn,
    state: Option<Arc<RwLock<VehicleState>>>,
    cfg: Arc<RwLock<CommandConfig>>,
}

impl Commands {
    /// `state` (optional) supplies the vehicle type for mode-name lookups.
    pub fn new(conn: Conn, state: Option<Arc<RwLock<VehicleState>>>) -> Self {
        Commands {
            conn,
            state,
            cfg: Arc::new(RwLock::new(CommandConfig::default())),
        }
    }

    /// Current retry policy.
    /// Underlying connection.
    pub fn conn(&self) -> &Conn {
        &self.conn
    }

    pub fn config(&self) -> CommandConfig {
        self.cfg.read().clone()
    }

    /// Change retry policy.
    pub fn set_config(&self, cfg: CommandConfig) {
        *self.cfg.write() = cfg;
    }

    /// Send once to a specific component. Only that component may acknowledge
    /// the command. Avoid automatic retries for non-idempotent actions like capture.
    pub fn long_once_to(&self, component: u8, cmd: MavCmd, p: [f32; 7]) -> Task<CommandOutcome> {
        let conn = self.conn.clone();
        let mut cfg = self.config();
        cfg.retries = 0;
        Task::spawn("component-command", move |ctx| {
            long_to(&conn, ctx, &cfg, cmd, p, Some(component))
        })
    }

    /// Generic COMMAND_LONG.
    pub fn long(&self, cmd: MavCmd, p: [f32; 7]) -> Task<CommandOutcome> {
        let conn = self.conn.clone();
        let cfg = self.config();
        Task::spawn("cmd-long", move |ctx| {
            send_command_long(&conn, ctx, &cfg, cmd, p)
        })
    }

    /// Generic COMMAND_INT (lat/lon degrees).
    pub fn int(
        &self,
        cmd: MavCmd,
        frame: MavFrame,
        p: [f32; 4],
        lat: f64,
        lon: f64,
        z: f32,
    ) -> Task<CommandOutcome> {
        let conn = self.conn.clone();
        let cfg = self.config();
        Task::spawn("cmd-int", move |ctx| {
            send_command_int(&conn, ctx, &cfg, cmd, frame, p, lat, lon, z)
        })
    }

    /// Arm (`force` bypasses pre-arm checks).
    pub fn arm(&self, force: bool) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
            [
                1.0,
                if force { FORCE_ARM_MAGIC } else { 0.0 },
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            ],
        )
    }

    /// Disarm (`force` disarms even in flight).
    pub fn disarm(&self, force: bool) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
            [
                0.0,
                if force { FORCE_ARM_MAGIC } else { 0.0 },
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            ],
        )
    }

    /// Change mode by `custom_mode` number. Uses MAV_CMD_DO_SET_MODE; if unsupported, falls back to SET_MODE
    /// and confirms via HEARTBEAT.
    pub fn set_mode_number(&self, custom_mode: u32) -> Task<CommandOutcome> {
        let conn = self.conn.clone();
        let cfg = self.config();
        Task::spawn("set-mode", move |ctx| {
            let base = MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED.bits() as f32;
            match send_command_long(
                &conn,
                ctx,
                &cfg,
                MavCmd::MAV_CMD_DO_SET_MODE,
                [base, custom_mode as f32, 0.0, 0.0, 0.0, 0.0, 0.0],
            ) {
                Ok(o) => Ok(o),
                Err(CoreError::CommandRejected {
                    result: MavResult::MAV_RESULT_UNSUPPORTED,
                    ..
                })
                | Err(CoreError::Timeout(_)) => {
                    let t = conn.require_target()?;
                    let rx = conn.subscribe();
                    for _ in 0..=cfg.retries {
                        conn.send(&MavMessage::SET_MODE(SET_MODE_DATA {
                            custom_mode,
                            target_system: t.sysid,
                            base_mode: MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                        }))?;
                        let seen = wait_for(&rx, ctx, cfg.ack_timeout, |f| match &f.msg {
                            MavMessage::HEARTBEAT(h)
                                if f.header.system_id == t.sysid as u32
                                    && h.custom_mode == custom_mode
                                    && modes::is_vehicle_type(h.mavtype) =>
                            {
                                Some(())
                            }
                            _ => None,
                        })?;
                        if seen.is_some() {
                            return Ok(CommandOutcome {
                                result: MavResult::MAV_RESULT_ACCEPTED,
                                result_param2: 0,
                                progress: None,
                            });
                        }
                    }
                    Err(CoreError::Timeout("mode change not confirmed".into()))
                }
                Err(e) => Err(e),
            }
        })
    }

    /// Change mode by name for the vehicle's type ("Loiter", "ALT_HOLD", "QHover"...).
    pub fn set_mode(&self, name: &str) -> Task<CommandOutcome> {
        let vt = self
            .state
            .as_ref()
            .map(|s| s.read().vehicle_type)
            .unwrap_or_default();
        match modes::mode_number(vt, name) {
            Some(n) => self.set_mode_number(n),
            None => Task::ready(Err(CoreError::InvalidArgument(format!(
                "mode {name:?} not valid for {vt:?}"
            )))),
        }
    }

    /// Take off to `alt_m` above home (Copter/QuadPlane in GUIDED; Plane uses pitch 15°).
    pub fn takeoff(&self, alt_m: f32) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_NAV_TAKEOFF,
            [15.0, 0.0, 0.0, f32::NAN, 0.0, 0.0, alt_m],
        )
    }

    /// Land at the current position.
    pub fn land(&self) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_NAV_LAND,
            [0.0, 0.0, 0.0, f32::NAN, 0.0, 0.0, 0.0],
        )
    }

    /// Return to launch.
    pub fn rtl(&self) -> Task<CommandOutcome> {
        self.long(MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, [0.0; 7])
    }

    /// Guided goto: SET_POSITION_TARGET_GLOBAL_INT, altitude relative to home (m). Fire-and-forget.
    pub fn guided_goto(&self, lat: f64, lon: f64, alt_rel_m: f32) -> Result<()> {
        let t = self.conn.require_target()?;
        if !(-90.0..=90.0).contains(&lat) || !(-180.0..=180.0).contains(&lon) {
            return Err(CoreError::InvalidArgument("lat/lon out of range".into()));
        }
        self.conn.send(&MavMessage::SET_POSITION_TARGET_GLOBAL_INT(
            SET_POSITION_TARGET_GLOBAL_INT_DATA {
                lat_int: deg_to_e7(lat),
                lon_int: deg_to_e7(lon),
                alt: alt_rel_m,
                type_mask: PositionTargetTypemask::from_bits_truncate(TYPEMASK_POSITION_ONLY),
                target_system: t.sysid,
                target_component: t.compid,
                coordinate_frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                ..Default::default()
            },
        ))
    }

    /// Guided goto in the local NED frame (metres from EKF origin; `down` positive = below origin).
    pub fn guided_goto_local_ned(
        &self,
        north: f32,
        east: f32,
        down: f32,
        yaw_rad: Option<f32>,
    ) -> Result<()> {
        let t = self.conn.require_target()?;
        let mut mask = TYPEMASK_POSITION_ONLY;
        if yaw_rad.is_some() {
            mask &= !PositionTargetTypemask::POSITION_TARGET_TYPEMASK_YAW_IGNORE.bits();
        }
        self.conn.send(&MavMessage::SET_POSITION_TARGET_LOCAL_NED(
            SET_POSITION_TARGET_LOCAL_NED_DATA {
                x: north,
                y: east,
                z: down,
                yaw: yaw_rad.unwrap_or(0.0),
                type_mask: PositionTargetTypemask::from_bits_truncate(mask),
                target_system: t.sysid,
                target_component: t.compid,
                coordinate_frame: MavFrame::MAV_FRAME_LOCAL_NED,
                ..Default::default()
            },
        ))
    }

    /// Velocity setpoint in local NED (m/s). Must be re-sent at >1 Hz to keep moving.
    pub fn guided_velocity_ned(&self, vn: f32, ve: f32, vd: f32) -> Result<()> {
        let t = self.conn.require_target()?;
        self.conn.send(&MavMessage::SET_POSITION_TARGET_LOCAL_NED(
            SET_POSITION_TARGET_LOCAL_NED_DATA {
                vx: vn,
                vy: ve,
                vz: vd,
                type_mask: PositionTargetTypemask::from_bits_truncate(TYPEMASK_VELOCITY_ONLY),
                target_system: t.sysid,
                target_component: t.compid,
                coordinate_frame: MavFrame::MAV_FRAME_LOCAL_NED,
                ..Default::default()
            },
        ))
    }

    /// Change target speed (m/s).
    pub fn change_speed(&self, kind: SpeedKind, speed: f32) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_DO_CHANGE_SPEED,
            [kind as u8 as f32, speed, -1.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Change target altitude (m, relative to home).
    pub fn change_altitude(&self, alt_m: f32) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_DO_CHANGE_ALTITUDE,
            [
                alt_m,
                MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT as u8 as f32,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            ],
        )
    }

    /// Set home to the vehicle's current position.
    pub fn set_home_current(&self) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_DO_SET_HOME,
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Set home to a location (alt metres AMSL).
    pub fn set_home(&self, lat: f64, lon: f64, alt_msl_m: f32) -> Task<CommandOutcome> {
        self.int(
            MavCmd::MAV_CMD_DO_SET_HOME,
            MavFrame::MAV_FRAME_GLOBAL,
            [0.0; 4],
            lat,
            lon,
            alt_msl_m,
        )
    }

    /// Set a servo output (1-based channel) to a PWM value.
    pub fn set_servo(&self, channel: u8, pwm: u16) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_DO_SET_SERVO,
            [channel as f32, pwm as f32, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Toggle a servo between its trim and `pwm` `count` times every `period_s` seconds.
    pub fn repeat_servo(
        &self,
        channel: u8,
        pwm: u16,
        count: u16,
        period_s: f32,
    ) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_DO_REPEAT_SERVO,
            [
                channel as f32,
                pwm as f32,
                count as f32,
                period_s,
                0.0,
                0.0,
                0.0,
            ],
        )
    }

    /// Set relay (0-based instance) on/off.
    pub fn set_relay(&self, relay: u8, on: bool) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_DO_SET_RELAY,
            [
                relay as f32,
                if on { 1.0 } else { 0.0 },
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            ],
        )
    }

    /// Toggle a relay `count` times every `period_s` seconds.
    pub fn repeat_relay(&self, relay: u8, count: u16, period_s: f32) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_DO_REPEAT_RELAY,
            [relay as f32, count as f32, period_s, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Point the mount (legacy DO_MOUNT_CONTROL, MAVLink targeting). Angles in radians.
    pub fn mount_control(&self, pitch: f32, roll: f32, yaw: f32) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_DO_MOUNT_CONTROL,
            [
                pitch.to_degrees(),
                roll.to_degrees(),
                yaw.to_degrees(),
                0.0,
                0.0,
                0.0,
                2.0,
            ],
        )
    }

    /// Gimbal manager pitch/yaw (radians; yaw relative to vehicle). `gimbal_id` 0 = all.
    pub fn gimbal_pitch_yaw(&self, pitch: f32, yaw: f32, gimbal_id: u8) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW,
            [
                pitch.to_degrees(),
                yaw.to_degrees(),
                f32::NAN,
                f32::NAN,
                0.0,
                0.0,
                gimbal_id as f32,
            ],
        )
    }

    /// Trigger the camera once (DO_DIGICAM_CONTROL shoot).
    pub fn camera_trigger(&self) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_DO_DIGICAM_CONTROL,
            [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        )
    }

    /// Start image capture: `count` images (0 = until stopped) every `interval_s`.
    pub fn image_start_capture(&self, interval_s: f32, count: u32) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_IMAGE_START_CAPTURE,
            [0.0, interval_s, count as f32, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Stop image capture.
    pub fn image_stop_capture(&self) -> Task<CommandOutcome> {
        self.long(MavCmd::MAV_CMD_IMAGE_STOP_CAPTURE, [0.0; 7])
    }

    /// Distance-based camera triggering (m, 0 disables).
    pub fn camera_trigger_distance(&self, distance_m: f32) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_DO_SET_CAM_TRIGG_DIST,
            [distance_m, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Reboot the autopilot.
    pub fn reboot(&self) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Reboot into the bootloader (for firmware upload).
    pub fn reboot_bootloader(&self) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
            [3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Shut down the autopilot.
    pub fn shutdown(&self) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
            [2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Motor test: `motor` is 1-based (sequence order), `duration_s` seconds, `count` motors in sequence.
    pub fn motor_test(
        &self,
        motor: u8,
        throttle: MotorTestThrottle,
        value: f32,
        duration_s: f32,
        count: u8,
    ) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_DO_MOTOR_TEST,
            [
                motor as f32,
                throttle as u8 as f32,
                value,
                duration_s,
                count as f32,
                0.0,
                0.0,
            ],
        )
    }

    /// Ask for one message to be sent (MAV_CMD_REQUEST_MESSAGE).
    pub fn request_message(&self, msg_id: u32) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_REQUEST_MESSAGE,
            [msg_id as f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Set a message's stream rate: `Some(hz)` with hz > 0 sets the rate, `Some(0.0)` restores the default
    /// rate, `None` stops the message.
    pub fn set_message_interval(&self, msg_id: u32, rate_hz: Option<f32>) -> Task<CommandOutcome> {
        let interval_us = match rate_hz {
            None => -1.0,
            Some(hz) if hz <= 0.0 => 0.0,
            Some(hz) => 1e6 / hz,
        };
        self.long(
            MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
            [msg_id as f32, interval_us, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Legacy REQUEST_DATA_STREAM (no ack).
    pub fn request_data_stream(
        &self,
        stream: MavDataStream,
        rate_hz: u16,
        start: bool,
    ) -> Result<()> {
        let t = self.conn.require_target()?;
        self.conn
            .send(&MavMessage::REQUEST_DATA_STREAM(REQUEST_DATA_STREAM_DATA {
                req_message_rate: rate_hz,
                target_system: t.sysid,
                target_component: t.compid,
                req_stream_id: stream,
                start_stop: start as u8,
            }))
    }

    /// Request all streams at Mission Planner's default rates (or `rates`).
    pub fn request_default_streams(&self, rates: &StreamRates) -> Result<()> {
        for (s, r) in rates.streams() {
            self.request_data_stream(s, r, r > 0)?;
        }
        Ok(())
    }

    /// Set the EKF origin (needed for GNSS-denied flight). Alt metres AMSL. No ack; vehicle replies GPS_GLOBAL_ORIGIN.
    pub fn set_gps_global_origin(&self, lat: f64, lon: f64, alt_msl_m: f64) -> Result<()> {
        let t = self.conn.require_target()?;
        self.conn.send(&MavMessage::SET_GPS_GLOBAL_ORIGIN(
            SET_GPS_GLOBAL_ORIGIN_DATA {
                latitude: deg_to_e7(lat),
                longitude: deg_to_e7(lon),
                altitude: (alt_msl_m * 1000.0)
                    .round()
                    .clamp(i32::MIN as f64, i32::MAX as f64) as i32,
                target_system: t.sysid,
                time_usec: 0,
            },
        ))
    }

    /// Switch EKF3 source set (1..=3) — MAV_CMD_SET_EKF_SOURCE_SET (42007).
    pub fn set_ekf_source_set(&self, set: u8) -> Task<CommandOutcome> {
        if !(1..=3).contains(&set) {
            return Task::ready(Err(CoreError::InvalidArgument(format!(
                "EKF source set {set} not in 1..=3"
            ))));
        }
        self.long(
            MavCmd::MAV_CMD_SET_EKF_SOURCE_SET,
            [set as f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Preflight calibration of one sensor.
    pub fn preflight_calibration(&self, which: PreflightCalibration) -> Task<CommandOutcome> {
        self.long(MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, which.params())
    }

    /// Start onboard compass calibration. `mask` 0 = all compasses.
    pub fn start_mag_cal(
        &self,
        mask: u8,
        retry_on_failure: bool,
        autosave: bool,
        delay_s: f32,
        autoreboot: bool,
    ) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_DO_START_MAG_CAL,
            [
                mask as f32,
                retry_on_failure as u8 as f32,
                autosave as u8 as f32,
                delay_s,
                autoreboot as u8 as f32,
                0.0,
                0.0,
            ],
        )
    }

    /// Accept compass calibration results.
    pub fn accept_mag_cal(&self, mask: u8) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_DO_ACCEPT_MAG_CAL,
            [mask as f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Cancel compass calibration.
    pub fn cancel_mag_cal(&self, mask: u8) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_DO_CANCEL_MAG_CAL,
            [mask as f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Start the mission (AUTO) from `first` to `last` (0,0 = whole mission).
    pub fn mission_start(&self, first: u16, last: u16) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_MISSION_START,
            [first as f32, last as f32, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Pause (`true`) or continue the current mission/guided motion.
    pub fn pause_continue(&self, pause: bool) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_DO_PAUSE_CONTINUE,
            [if pause { 0.0 } else { 1.0 }, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Enable/disable the geofence.
    pub fn fence_enable(&self, enable: bool) -> Task<CommandOutcome> {
        self.long(
            MavCmd::MAV_CMD_DO_FENCE_ENABLE,
            [enable as u8 as f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Request AUTOPILOT_VERSION (falls back to MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES).
    pub fn request_autopilot_version(&self) -> Task<CommandOutcome> {
        let conn = self.conn.clone();
        let cfg = self.config();
        Task::spawn("req-version", move |ctx| {
            match send_command_long(
                &conn,
                ctx,
                &cfg,
                MavCmd::MAV_CMD_REQUEST_MESSAGE,
                [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            ) {
                Ok(o) => Ok(o),
                Err(CoreError::Cancelled) => Err(CoreError::Cancelled),
                Err(_) => send_command_long(
                    &conn,
                    ctx,
                    &cfg,
                    MavCmd::MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES,
                    [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                ),
            }
        })
    }

    /// Request HOME_POSITION.
    pub fn request_home(&self) -> Task<CommandOutcome> {
        self.request_message(242)
    }

    /// Ask ArduPilot to re-send its banner (firmware version, board) as STATUSTEXT.
    pub fn send_banner(&self) -> Task<CommandOutcome> {
        self.long(MavCmd::MAV_CMD_DO_SEND_BANNER, [0.0; 7])
    }

    /// Block (worker threads only) until a vehicle HEARTBEAT arrives or `timeout` passes — e.g. after a reboot.
    pub fn wait_heartbeat(&self, ctx: &TaskCtx, timeout: Duration) -> Result<bool> {
        let t = self.conn.require_target()?;
        let rx = self.conn.subscribe();
        let r = wait_for(&rx, ctx, timeout, |f| match &f.msg {
            MavMessage::HEARTBEAT(h)
                if f.header.system_id == t.sysid as u32 && modes::is_vehicle_type(h.mavtype) =>
            {
                Some(())
            }
            _ => None,
        })?;
        Ok(r.is_some())
    }
}

#[cfg(test)]
mod tests;
