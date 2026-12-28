//! `VehicleState`: telemetry aggregated from every relevant MAVLink message. All values are SI (m, m/s, rad,
//! rad/s, V, A, Pa, °C) except lat/lon (f64 degrees), percentages and raw PWM (µs).

use std::collections::{BTreeMap, VecDeque};
use std::time::Instant;

use mavlink::dialects::ardupilotmega::{self as d, MavMessage, MavModeFlag};
use serde::{Deserialize, Serialize};

use crate::modes::{self, Autopilot, Firmware, FlightMode, VehicleType};
use crate::statustext::StatusText;
use crate::util::e7_to_deg;

/// Maximum number of status texts retained.
pub const STATUS_TEXT_CAPACITY: usize = 200;

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Attitude {
    /// rad
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    /// rad/s
    pub rollspeed: f32,
    pub pitchspeed: f32,
    pub yawspeed: f32,
}

/// Fused global position (GLOBAL_POSITION_INT) or a position like home.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct GlobalPosition {
    /// degrees
    pub lat: f64,
    pub lon: f64,
    /// metres above mean sea level
    pub alt_msl: f32,
    /// metres above home
    pub alt_rel: f32,
    /// NED velocity m/s
    pub vn: f32,
    pub ve: f32,
    pub vd: f32,
    /// rad, None when unknown
    pub heading: Option<f32>,
}

/// Local position, NED frame (LOCAL_POSITION_NED), metres / m/s.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct LocalNed {
    pub north: f32,
    pub east: f32,
    pub down: f32,
    pub vn: f32,
    pub ve: f32,
    pub vd: f32,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct GpsInfo {
    /// GPS_FIX_TYPE (0 no GPS … 6 RTK fixed)
    pub fix_type: u8,
    pub satellites: u8,
    pub lat: f64,
    pub lon: f64,
    /// metres MSL
    pub alt_msl: f32,
    /// unitless, None when unknown
    pub hdop: Option<f32>,
    pub vdop: Option<f32>,
    /// m/s
    pub ground_speed: f32,
    /// rad
    pub course: f32,
    /// metres
    pub h_acc: Option<f32>,
    pub v_acc: Option<f32>,
    /// rad (dual-antenna yaw)
    pub yaw: Option<f32>,
    #[serde(skip)]
    pub last_update: Option<Instant>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct BatteryInfo {
    pub id: u8,
    /// V (sum of cells)
    pub voltage: f32,
    /// per-cell volts (only cells reported)
    pub cells: Vec<f32>,
    /// A
    pub current: Option<f32>,
    /// mAh consumed
    pub consumed_mah: Option<f32>,
    /// J consumed
    pub consumed_energy: Option<f32>,
    /// %
    pub remaining: Option<u8>,
    /// °C
    pub temperature: Option<f32>,
    /// s
    pub time_remaining: Option<u32>,
    pub charge_state: u8,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct EkfStatus {
    /// EKF_STATUS_FLAGS bitmask
    pub flags: u16,
    pub velocity_variance: f32,
    pub pos_horiz_variance: f32,
    pub pos_vert_variance: f32,
    pub compass_variance: f32,
    pub terrain_alt_variance: f32,
    pub airspeed_variance: f32,
}

impl EkfStatus {
    /// Largest of the reported variances (MP's "EKF" bar).
    pub fn max_variance(&self) -> f32 {
        [
            self.velocity_variance,
            self.pos_horiz_variance,
            self.pos_vert_variance,
            self.compass_variance,
            self.terrain_alt_variance,
        ]
        .into_iter()
        .fold(0.0, f32::max)
    }
    /// Attitude, horizontal velocity, and absolute horizontal position good, not in const-pos mode.
    pub fn healthy(&self) -> bool {
        let f = d::EkfStatusFlags::from_bits_truncate(self.flags);
        f.contains(d::EkfStatusFlags::EKF_ATTITUDE)
            && f.contains(d::EkfStatusFlags::EKF_VELOCITY_HORIZ)
            && !f.contains(d::EkfStatusFlags::EKF_CONST_POS_MODE)
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Vibration {
    /// m/s/s
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub clipping: [u32; 3],
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct SysStatus {
    pub sensors_present: u32,
    pub sensors_enabled: u32,
    pub sensors_health: u32,
    /// %
    pub load: f32,
    /// V
    pub voltage: f32,
    /// A
    pub current: Option<f32>,
    /// %
    pub battery_remaining: Option<i8>,
    /// %
    pub drop_rate_comm: f32,
    pub errors_comm: u16,
}

impl SysStatus {
    /// Sensors present+enabled but not healthy (MAV_SYS_STATUS_SENSOR bits).
    pub fn unhealthy_sensors(&self) -> u32 {
        self.sensors_present & self.sensors_enabled & !self.sensors_health
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct VfrHud {
    /// m/s
    pub airspeed: f32,
    pub groundspeed: f32,
    /// m (MSL for ArduPilot)
    pub alt: f32,
    /// m/s up
    pub climb: f32,
    /// rad
    pub heading: f32,
    /// %
    pub throttle: u16,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct NavController {
    /// rad
    pub nav_roll: f32,
    pub nav_pitch: f32,
    pub nav_bearing: f32,
    pub target_bearing: f32,
    /// m
    pub wp_dist: f32,
    pub alt_error: f32,
    /// m/s
    pub aspd_error: f32,
    /// m
    pub xtrack_error: f32,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Wind {
    /// rad, direction the wind is coming FROM
    pub direction: f32,
    /// m/s
    pub speed: f32,
    pub speed_z: f32,
}

/// Where external navigation data was last seen.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum VisionSource {
    #[default]
    VisionPositionEstimate,
    Odometry,
}

/// External navigation (VIO / SLAM / mocap) as echoed by the vehicle.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct VisionInfo {
    pub source: VisionSource,
    /// position in the message frame (NED for ArduPilot), m
    pub x: f32,
    pub y: f32,
    pub z: f32,
    /// rad
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    pub reset_counter: u8,
    /// ODOMETRY quality (0..100, -1 failed)
    pub quality: Option<i8>,
    /// Estimated message rate (Hz)
    pub rate_hz: f32,
    #[serde(skip)]
    pub last_update: Option<Instant>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct OpticalFlowInfo {
    /// compensated flow, m/s
    pub flow_comp_x: f32,
    pub flow_comp_y: f32,
    /// raw flow (dpix)
    pub flow_x: i16,
    pub flow_y: i16,
    pub quality: u8,
    /// m, None if unknown
    pub ground_distance: Option<f32>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct DistanceSensorInfo {
    pub id: u8,
    /// MAV_SENSOR_ORIENTATION (25 = downward)
    pub orientation: u8,
    /// m
    pub current: f32,
    pub min: f32,
    pub max: f32,
    pub signal_quality: u8,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct PowerStatus {
    /// V
    pub vcc: f32,
    pub vservo: f32,
    pub flags: u16,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct RadioStatus {
    pub rssi: u8,
    pub remrssi: u8,
    pub noise: u8,
    pub remnoise: u8,
    pub txbuf: u8,
    pub rxerrors: u16,
    pub fixed: u16,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct TerrainInfo {
    pub lat: f64,
    pub lon: f64,
    /// m AMSL
    pub terrain_height: f32,
    /// m above terrain
    pub current_height: f32,
    pub spacing: u16,
    pub pending: u16,
    pub loaded: u16,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct AutopilotVersionInfo {
    pub capabilities: u64,
    pub flight_sw_version: u32,
    pub version_string: String,
    /// git hash (flight_custom_version, hex)
    pub git_hash: String,
    pub board_version: u32,
    pub vendor_id: u16,
    pub product_id: u16,
    pub uid: u64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct EscInfo {
    /// V
    pub voltage: f32,
    /// A
    pub current: f32,
    /// mAh
    pub consumed_mah: f32,
    pub rpm: u16,
    /// °C
    pub temperature: f32,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct PressureInfo {
    /// Pa
    pub abs: f32,
    pub diff: f32,
    /// °C
    pub temperature: f32,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct RawImu {
    pub acc: [i16; 3],
    pub gyro: [i16; 3],
    pub mag: [i16; 3],
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct MagCalProgressInfo {
    pub compass_id: u8,
    /// MAG_CAL_STATUS
    pub status: u8,
    pub attempt: u8,
    /// %
    pub completion: u8,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct MagCalReportInfo {
    pub compass_id: u8,
    pub status: u8,
    /// RMS milligauss
    pub fitness: f32,
    pub offsets: [f32; 3],
    pub diag: [f32; 3],
    pub offdiag: [f32; 3],
    pub scale_factor: f32,
    pub autosaved: bool,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct MissionProgress {
    pub current_seq: u16,
    pub total: u16,
    /// MISSION_STATE
    pub state: u8,
    pub last_reached: Option<u16>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct FenceStatusInfo {
    pub breached: bool,
    pub breach_count: u16,
    pub breach_type: u8,
}

/// Snapshot of everything known about one vehicle.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct VehicleState {
    pub sysid: u8,
    pub compid: u8,
    pub vehicle_type: VehicleType,
    pub autopilot: Autopilot,
    pub firmware: Firmware,
    pub armed: bool,
    pub mode: FlightMode,
    pub base_mode: u8,
    /// MAV_STATE
    pub system_status: u8,
    pub attitude: Attitude,
    pub position: Option<GlobalPosition>,
    pub local_position: Option<LocalNed>,
    pub gps: [GpsInfo; 2],
    pub gps_origin: Option<GlobalPosition>,
    pub battery: Vec<BatteryInfo>,
    pub ekf: EkfStatus,
    pub vibration: Vibration,
    /// PWM µs, 0 = not reported
    pub rc_in: [u16; 18],
    pub rc_count: u8,
    /// 0..254, None = unknown
    pub rc_rssi: Option<u8>,
    pub servo_out: [u16; 16],
    pub home: Option<GlobalPosition>,
    pub status_text: VecDeque<StatusText>,
    pub sys_status: SysStatus,
    pub vfr: VfrHud,
    pub nav_controller: NavController,
    pub wind: Option<Wind>,
    /// m (RANGEFINDER or downward DISTANCE_SENSOR)
    pub rangefinder: Option<f32>,
    pub distance_sensors: BTreeMap<u8, DistanceSensorInfo>,
    pub vision: Option<VisionInfo>,
    pub optical_flow: Option<OpticalFlowInfo>,
    pub mission: MissionProgress,
    pub power: Option<PowerStatus>,
    /// bytes free
    pub free_memory: Option<u32>,
    pub radio: Option<RadioStatus>,
    pub terrain: Option<TerrainInfo>,
    pub version: Option<AutopilotVersionInfo>,
    /// MAV_LANDED_STATE
    pub landed_state: u8,
    /// MAV_VTOL_STATE
    pub vtol_state: u8,
    pub esc: BTreeMap<u8, EscInfo>,
    pub pressure: Option<PressureInfo>,
    pub raw_imu: Option<RawImu>,
    pub mag_cal_progress: BTreeMap<u8, MagCalProgressInfo>,
    pub mag_cal_report: BTreeMap<u8, MagCalReportInfo>,
    pub fence: Option<FenceStatusInfo>,
    /// µs since UNIX epoch (SYSTEM_TIME)
    pub time_unix_usec: Option<u64>,
    #[serde(skip)]
    pub last_heartbeat: Option<Instant>,
    #[serde(skip)]
    pub last_message: Option<Instant>,
    pub link_lost: bool,
    pub messages_received: u64,
}

fn cdeg_to_rad(v: f32) -> f32 {
    (v / 100.0).to_radians()
}

/// `v / div`, or None for the UINT16_MAX "unknown" marker.
fn opt_u16(v: u16, div: f32) -> Option<f32> {
    if v == u16::MAX {
        None
    } else {
        Some(v as f32 / div)
    }
}

fn quat_to_euler(q: [f32; 4]) -> (f32, f32, f32) {
    let [w, x, y, z] = q;
    let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
    let pitch = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin();
    let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
    (roll, pitch, yaw)
}

/// Great-circle distance in metres (spherical Earth, mean radius).
fn haversine_m(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let r = 6_371_008.8;
    let (p1, p2) = (lat1.to_radians(), lat2.to_radians());
    let dp = p2 - p1;
    let dl = (lon2 - lon1).to_radians();
    let a = (dp / 2.0).sin().powi(2) + p1.cos() * p2.cos() * (dl / 2.0).sin().powi(2);
    2.0 * r * a.sqrt().min(1.0).asin()
}

impl VehicleState {
    /// Empty state for a system id.
    pub fn new(sysid: u8, compid: u8) -> Self {
        VehicleState {
            sysid,
            compid,
            ..Default::default()
        }
    }

    /// Horizontal distance from home to the vehicle (m), if both are known.
    pub fn distance_to_home(&self) -> Option<f64> {
        let (p, h) = (self.position?, self.home?);
        Some(haversine_m(h.lat, h.lon, p.lat, p.lon))
    }

    /// JSON snapshot (instants omitted) — for telemetry export, scripting and debugging.
    pub fn to_json(&self) -> String {
        serde_json::to_string(self).unwrap_or_else(|e| format!("{{\"error\":\"{e}\"}}"))
    }

    /// Does the vehicle have at least a 3D GPS fix on the first receiver?
    pub fn has_3d_fix(&self) -> bool {
        self.gps[0].fix_type >= 3
    }

    /// Append a status text (bounded).
    pub fn push_status_text(&mut self, t: StatusText) {
        if self.status_text.len() >= STATUS_TEXT_CAPACITY {
            self.status_text.pop_front();
        }
        self.status_text.push_back(t);
    }

    /// Update from one message (already filtered to this vehicle). `compid` is the sender component.
    /// Returns true if the message was used. STATUSTEXT is handled by the caller (chunk assembly).
    pub fn apply(&mut self, compid: u8, msg: &MavMessage, now: Instant) -> bool {
        self.last_message = Some(now);
        self.messages_received = self.messages_received.wrapping_add(1);
        match msg {
            MavMessage::HEARTBEAT(h) => {
                if !modes::is_vehicle_type(h.mavtype) {
                    return false;
                }
                self.compid = compid;
                self.vehicle_type = modes::vehicle_type_from_mav(h.mavtype);
                self.autopilot = modes::Autopilot::from_mav(h.autopilot);
                self.firmware = modes::firmware_for(self.autopilot, self.vehicle_type);
                self.armed = h
                    .base_mode
                    .contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED);
                self.base_mode = h.base_mode.bits();
                self.system_status = h.system_status as u8;
                self.mode = match self.autopilot {
                    modes::Autopilot::Px4 => FlightMode::from_px4(h.custom_mode),
                    _ => FlightMode::from_number(self.vehicle_type, h.custom_mode),
                };
                self.last_heartbeat = Some(now);
                self.link_lost = false;
            }
            MavMessage::SYS_STATUS(s) => {
                self.sys_status = SysStatus {
                    sensors_present: s.onboard_control_sensors_present.bits(),
                    sensors_enabled: s.onboard_control_sensors_enabled.bits(),
                    sensors_health: s.onboard_control_sensors_health.bits(),
                    load: s.load as f32 / 10.0,
                    voltage: if s.voltage_battery == u16::MAX {
                        0.0
                    } else {
                        s.voltage_battery as f32 / 1000.0
                    },
                    current: if s.current_battery < 0 {
                        None
                    } else {
                        Some(s.current_battery as f32 / 100.0)
                    },
                    battery_remaining: if s.battery_remaining < 0 {
                        None
                    } else {
                        Some(s.battery_remaining)
                    },
                    drop_rate_comm: s.drop_rate_comm as f32 / 100.0,
                    errors_comm: s.errors_comm,
                };
            }
            MavMessage::ATTITUDE(a) => {
                self.attitude = Attitude {
                    roll: a.roll,
                    pitch: a.pitch,
                    yaw: a.yaw,
                    rollspeed: a.rollspeed,
                    pitchspeed: a.pitchspeed,
                    yawspeed: a.yawspeed,
                };
            }
            MavMessage::GLOBAL_POSITION_INT(g) => {
                self.position = Some(GlobalPosition {
                    lat: e7_to_deg(g.lat),
                    lon: e7_to_deg(g.lon),
                    alt_msl: g.alt as f32 / 1000.0,
                    alt_rel: g.relative_alt as f32 / 1000.0,
                    vn: g.vx as f32 / 100.0,
                    ve: g.vy as f32 / 100.0,
                    vd: g.vz as f32 / 100.0,
                    heading: if g.hdg == u16::MAX {
                        None
                    } else {
                        Some(cdeg_to_rad(g.hdg as f32))
                    },
                });
            }
            MavMessage::LOCAL_POSITION_NED(l) => {
                self.local_position = Some(LocalNed {
                    north: l.x,
                    east: l.y,
                    down: l.z,
                    vn: l.vx,
                    ve: l.vy,
                    vd: l.vz,
                });
            }
            MavMessage::GPS_RAW_INT(g) => {
                self.gps[0] = GpsInfo {
                    fix_type: g.fix_type as u8,
                    satellites: g.satellites_visible,
                    lat: e7_to_deg(g.lat),
                    lon: e7_to_deg(g.lon),
                    alt_msl: g.alt as f32 / 1000.0,
                    hdop: opt_u16(g.eph, 100.0),
                    vdop: opt_u16(g.epv, 100.0),
                    ground_speed: opt_u16(g.vel, 100.0).unwrap_or(0.0),
                    course: opt_u16(g.cog, 100.0).unwrap_or(0.0).to_radians(),
                    h_acc: if g.h_acc == 0 {
                        None
                    } else {
                        Some(g.h_acc as f32 / 1000.0)
                    },
                    v_acc: if g.v_acc == 0 {
                        None
                    } else {
                        Some(g.v_acc as f32 / 1000.0)
                    },
                    yaw: if g.yaw == 0 || g.yaw == u16::MAX {
                        None
                    } else {
                        Some(cdeg_to_rad(g.yaw as f32))
                    },
                    last_update: Some(now),
                };
            }
            MavMessage::GPS2_RAW(g) => {
                self.gps[1] = GpsInfo {
                    fix_type: g.fix_type as u8,
                    satellites: g.satellites_visible,
                    lat: e7_to_deg(g.lat),
                    lon: e7_to_deg(g.lon),
                    alt_msl: g.alt as f32 / 1000.0,
                    hdop: opt_u16(g.eph, 100.0),
                    vdop: opt_u16(g.epv, 100.0),
                    ground_speed: opt_u16(g.vel, 100.0).unwrap_or(0.0),
                    course: opt_u16(g.cog, 100.0).unwrap_or(0.0).to_radians(),
                    h_acc: if g.h_acc == 0 {
                        None
                    } else {
                        Some(g.h_acc as f32 / 1000.0)
                    },
                    v_acc: if g.v_acc == 0 {
                        None
                    } else {
                        Some(g.v_acc as f32 / 1000.0)
                    },
                    yaw: if g.yaw == 0 || g.yaw == u16::MAX {
                        None
                    } else {
                        Some(cdeg_to_rad(g.yaw as f32))
                    },
                    last_update: Some(now),
                };
            }
            MavMessage::GPS_GLOBAL_ORIGIN(o) => {
                self.gps_origin = Some(GlobalPosition {
                    lat: e7_to_deg(o.latitude),
                    lon: e7_to_deg(o.longitude),
                    alt_msl: o.altitude as f32 / 1000.0,
                    ..Default::default()
                });
            }
            MavMessage::VFR_HUD(v) => {
                self.vfr = VfrHud {
                    airspeed: v.airspeed,
                    groundspeed: v.groundspeed,
                    alt: v.alt,
                    climb: v.climb,
                    heading: (v.heading as f32).to_radians(),
                    throttle: v.throttle,
                };
            }
            MavMessage::RC_CHANNELS(r) => {
                self.rc_in = [
                    r.chan1_raw,
                    r.chan2_raw,
                    r.chan3_raw,
                    r.chan4_raw,
                    r.chan5_raw,
                    r.chan6_raw,
                    r.chan7_raw,
                    r.chan8_raw,
                    r.chan9_raw,
                    r.chan10_raw,
                    r.chan11_raw,
                    r.chan12_raw,
                    r.chan13_raw,
                    r.chan14_raw,
                    r.chan15_raw,
                    r.chan16_raw,
                    r.chan17_raw,
                    r.chan18_raw,
                ];
                for v in self.rc_in.iter_mut() {
                    if *v == u16::MAX {
                        *v = 0;
                    }
                }
                self.rc_count = r.chancount;
                self.rc_rssi = if r.rssi == 255 { None } else { Some(r.rssi) };
            }
            MavMessage::SERVO_OUTPUT_RAW(s) => {
                let vals = [
                    s.servo1_raw,
                    s.servo2_raw,
                    s.servo3_raw,
                    s.servo4_raw,
                    s.servo5_raw,
                    s.servo6_raw,
                    s.servo7_raw,
                    s.servo8_raw,
                    s.servo9_raw,
                    s.servo10_raw,
                    s.servo11_raw,
                    s.servo12_raw,
                    s.servo13_raw,
                    s.servo14_raw,
                    s.servo15_raw,
                    s.servo16_raw,
                ];
                // port 1 carries channels 9..16 on boards that only send 8 per message
                if s.port == 0 {
                    self.servo_out = vals;
                } else if s.port == 1 {
                    for (dst, src) in self.servo_out.iter_mut().skip(8).zip(vals.iter().take(8)) {
                        *dst = *src;
                    }
                }
            }
            MavMessage::BATTERY_STATUS(b) => {
                let mut cells: Vec<f32> = b
                    .voltages
                    .iter()
                    .chain(b.voltages_ext.iter())
                    .take_while(|&&v| v != u16::MAX && v != 0)
                    .map(|&v| v as f32 / 1000.0)
                    .collect();
                let voltage = cells.iter().sum();
                if cells.len() == 1 {
                    // ArduPilot puts the pack voltage in cell 0 when cell voltages are unknown
                    cells.clear();
                }
                let info = BatteryInfo {
                    id: b.id,
                    voltage,
                    cells,
                    current: if b.current_battery < 0 {
                        None
                    } else {
                        Some(b.current_battery as f32 / 100.0)
                    },
                    consumed_mah: if b.current_consumed < 0 {
                        None
                    } else {
                        Some(b.current_consumed as f32)
                    },
                    consumed_energy: if b.energy_consumed < 0 {
                        None
                    } else {
                        Some(b.energy_consumed as f32 * 100.0)
                    },
                    remaining: if b.battery_remaining < 0 {
                        None
                    } else {
                        Some(b.battery_remaining as u8)
                    },
                    temperature: if b.temperature == i16::MAX {
                        None
                    } else {
                        Some(b.temperature as f32 / 100.0)
                    },
                    time_remaining: if b.time_remaining <= 0 {
                        None
                    } else {
                        Some(b.time_remaining as u32)
                    },
                    charge_state: b.charge_state as u8,
                };
                match self.battery.iter_mut().find(|x| x.id == b.id) {
                    Some(x) => *x = info,
                    None => {
                        self.battery.push(info);
                        self.battery.sort_by_key(|x| x.id);
                    }
                }
            }
            MavMessage::EKF_STATUS_REPORT(e) => {
                self.ekf = EkfStatus {
                    flags: e.flags.bits(),
                    velocity_variance: e.velocity_variance,
                    pos_horiz_variance: e.pos_horiz_variance,
                    pos_vert_variance: e.pos_vert_variance,
                    compass_variance: e.compass_variance,
                    terrain_alt_variance: e.terrain_alt_variance,
                    airspeed_variance: e.airspeed_variance,
                };
            }
            MavMessage::VIBRATION(v) => {
                self.vibration = Vibration {
                    x: v.vibration_x,
                    y: v.vibration_y,
                    z: v.vibration_z,
                    clipping: [v.clipping_0, v.clipping_1, v.clipping_2],
                };
            }
            MavMessage::HOME_POSITION(h) => {
                self.home = Some(GlobalPosition {
                    lat: e7_to_deg(h.latitude),
                    lon: e7_to_deg(h.longitude),
                    alt_msl: h.altitude as f32 / 1000.0,
                    ..Default::default()
                });
            }
            MavMessage::NAV_CONTROLLER_OUTPUT(n) => {
                self.nav_controller = NavController {
                    nav_roll: n.nav_roll.to_radians(),
                    nav_pitch: n.nav_pitch.to_radians(),
                    nav_bearing: (n.nav_bearing as f32).to_radians(),
                    target_bearing: (n.target_bearing as f32).to_radians(),
                    wp_dist: n.wp_dist as f32,
                    alt_error: n.alt_error,
                    aspd_error: n.aspd_error,
                    xtrack_error: n.xtrack_error,
                };
            }
            MavMessage::WIND(w) => {
                self.wind = Some(Wind {
                    direction: w.direction.to_radians(),
                    speed: w.speed,
                    speed_z: w.speed_z,
                });
            }
            MavMessage::RANGEFINDER(r) => {
                self.rangefinder = Some(r.distance);
            }
            MavMessage::DISTANCE_SENSOR(s) => {
                let info = DistanceSensorInfo {
                    id: s.id,
                    orientation: s.orientation as u8,
                    current: s.current_distance as f32 / 100.0,
                    min: s.min_distance as f32 / 100.0,
                    max: s.max_distance as f32 / 100.0,
                    signal_quality: s.signal_quality,
                };
                if s.orientation == d::MavSensorOrientation::MAV_SENSOR_ROTATION_PITCH_270 {
                    self.rangefinder = Some(info.current);
                }
                self.distance_sensors.insert(s.id, info);
            }
            MavMessage::VISION_POSITION_ESTIMATE(v) => {
                self.update_vision(
                    VisionSource::VisionPositionEstimate,
                    [v.x, v.y, v.z],
                    (v.roll, v.pitch, v.yaw),
                    v.reset_counter,
                    None,
                    now,
                );
            }
            MavMessage::ODOMETRY(o) => {
                let e = quat_to_euler(o.q);
                self.update_vision(
                    VisionSource::Odometry,
                    [o.x, o.y, o.z],
                    e,
                    o.reset_counter,
                    Some(o.quality),
                    now,
                );
            }
            MavMessage::OPTICAL_FLOW(f) => {
                self.optical_flow = Some(OpticalFlowInfo {
                    flow_comp_x: f.flow_comp_m_x,
                    flow_comp_y: f.flow_comp_m_y,
                    flow_x: f.flow_x,
                    flow_y: f.flow_y,
                    quality: f.quality,
                    ground_distance: if f.ground_distance < 0.0 {
                        None
                    } else {
                        Some(f.ground_distance)
                    },
                });
            }
            MavMessage::MISSION_CURRENT(m) => {
                self.mission.current_seq = m.seq;
                self.mission.total = m.total;
                self.mission.state = m.mission_state as u8;
            }
            MavMessage::MISSION_ITEM_REACHED(m) => {
                self.mission.last_reached = Some(m.seq);
            }
            MavMessage::POWER_STATUS(p) => {
                self.power = Some(PowerStatus {
                    vcc: p.Vcc as f32 / 1000.0,
                    vservo: p.Vservo as f32 / 1000.0,
                    flags: p.flags.bits(),
                });
            }
            MavMessage::MEMINFO(m) => {
                self.free_memory = Some(if m.freemem32 != 0 {
                    m.freemem32
                } else {
                    m.freemem as u32
                });
            }
            MavMessage::RADIO_STATUS(r) => {
                self.radio = Some(RadioStatus {
                    rssi: r.rssi,
                    remrssi: r.remrssi,
                    noise: r.noise,
                    remnoise: r.remnoise,
                    txbuf: r.txbuf,
                    rxerrors: r.rxerrors,
                    fixed: r.fixed,
                });
            }
            MavMessage::TERRAIN_REPORT(t) => {
                self.terrain = Some(TerrainInfo {
                    lat: e7_to_deg(t.lat),
                    lon: e7_to_deg(t.lon),
                    terrain_height: t.terrain_height,
                    current_height: t.current_height,
                    spacing: t.spacing,
                    pending: t.pending,
                    loaded: t.loaded,
                });
            }
            MavMessage::AUTOPILOT_VERSION(v) => {
                let git_hash: String = v
                    .flight_custom_version
                    .iter()
                    .take_while(|&&b| b != 0)
                    .map(|&b| if b.is_ascii_graphic() { b as char } else { '?' })
                    .collect();
                self.version = Some(AutopilotVersionInfo {
                    capabilities: v.capabilities.bits(),
                    flight_sw_version: v.flight_sw_version,
                    version_string: modes::sw_version_string(v.flight_sw_version),
                    git_hash,
                    board_version: v.board_version,
                    vendor_id: v.vendor_id,
                    product_id: v.product_id,
                    uid: v.uid,
                });
            }
            MavMessage::EXTENDED_SYS_STATE(e) => {
                self.landed_state = e.landed_state as u8;
                self.vtol_state = e.vtol_state as u8;
            }
            MavMessage::ESC_TELEMETRY_1_TO_4(e) => self.apply_esc(
                0,
                &e.voltage,
                &e.current,
                &e.totalcurrent,
                &e.rpm,
                &e.temperature,
            ),
            MavMessage::ESC_TELEMETRY_5_TO_8(e) => self.apply_esc(
                4,
                &e.voltage,
                &e.current,
                &e.totalcurrent,
                &e.rpm,
                &e.temperature,
            ),
            MavMessage::ESC_TELEMETRY_9_TO_12(e) => self.apply_esc(
                8,
                &e.voltage,
                &e.current,
                &e.totalcurrent,
                &e.rpm,
                &e.temperature,
            ),
            MavMessage::SCALED_PRESSURE(p) => {
                self.pressure = Some(PressureInfo {
                    abs: p.press_abs * 100.0,
                    diff: p.press_diff * 100.0,
                    temperature: p.temperature as f32 / 100.0,
                });
            }
            MavMessage::RAW_IMU(r) => {
                self.raw_imu = Some(RawImu {
                    acc: [r.xacc, r.yacc, r.zacc],
                    gyro: [r.xgyro, r.ygyro, r.zgyro],
                    mag: [r.xmag, r.ymag, r.zmag],
                });
            }
            MavMessage::MAG_CAL_PROGRESS(m) => {
                self.mag_cal_progress.insert(
                    m.compass_id,
                    MagCalProgressInfo {
                        compass_id: m.compass_id,
                        status: m.cal_status as u8,
                        attempt: m.attempt,
                        completion: m.completion_pct,
                    },
                );
            }
            MavMessage::MAG_CAL_REPORT(m) => {
                self.mag_cal_report.insert(
                    m.compass_id,
                    MagCalReportInfo {
                        compass_id: m.compass_id,
                        status: m.cal_status as u8,
                        fitness: m.fitness,
                        offsets: [m.ofs_x, m.ofs_y, m.ofs_z],
                        diag: [m.diag_x, m.diag_y, m.diag_z],
                        offdiag: [m.offdiag_x, m.offdiag_y, m.offdiag_z],
                        scale_factor: m.scale_factor,
                        autosaved: m.autosaved != 0,
                    },
                );
            }
            MavMessage::FENCE_STATUS(f) => {
                self.fence = Some(FenceStatusInfo {
                    breached: f.breach_status != 0,
                    breach_count: f.breach_count,
                    breach_type: f.breach_type as u8,
                });
            }
            MavMessage::SYSTEM_TIME(t) => {
                if t.time_unix_usec != 0 {
                    self.time_unix_usec = Some(t.time_unix_usec);
                }
            }
            _ => return false,
        }
        true
    }

    fn apply_esc(
        &mut self,
        base: u8,
        v: &[u16; 4],
        c: &[u16; 4],
        tot: &[u16; 4],
        rpm: &[u16; 4],
        t: &[u8; 4],
    ) {
        for i in 0..4usize {
            let (Some(&v), Some(&c), Some(&tot), Some(&rpm), Some(&t)) =
                (v.get(i), c.get(i), tot.get(i), rpm.get(i), t.get(i))
            else {
                continue;
            };
            if v == 0 && c == 0 && rpm == 0 && t == 0 {
                continue;
            }
            self.esc.insert(
                base + i as u8,
                EscInfo {
                    voltage: v as f32 / 100.0,
                    current: c as f32 / 100.0,
                    consumed_mah: tot as f32,
                    rpm,
                    temperature: t as f32,
                },
            );
        }
    }

    fn update_vision(
        &mut self,
        source: VisionSource,
        p: [f32; 3],
        e: (f32, f32, f32),
        reset: u8,
        q: Option<i8>,
        now: Instant,
    ) {
        let mut rate = 0.0;
        if let Some(prev) = self.vision.filter(|v| v.source == source) {
            rate = prev.rate_hz;
            if let Some(t) = prev.last_update {
                let dt = now.saturating_duration_since(t).as_secs_f32();
                if dt > 0.0 {
                    let inst = 1.0 / dt;
                    rate = if rate == 0.0 {
                        inst
                    } else {
                        0.8 * rate + 0.2 * inst
                    };
                }
            }
        }
        self.vision = Some(VisionInfo {
            source,
            x: p[0],
            y: p[1],
            z: p[2],
            roll: e.0,
            pitch: e.1,
            yaw: e.2,
            reset_counter: reset,
            quality: q,
            rate_hz: rate,
            last_update: Some(now),
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use d::*;
    use std::time::Duration;

    fn hb(custom_mode: u32, armed: bool) -> MavMessage {
        MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode,
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            base_mode: if armed {
                MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED
                    | MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            } else {
                MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            },
            system_status: MavState::MAV_STATE_STANDBY,
            mavlink_version: 3,
        })
    }

    #[test]
    fn heartbeat_identifies() {
        let mut s = VehicleState::new(1, 1);
        let now = Instant::now();
        assert!(s.apply(1, &hb(5, true), now));
        assert_eq!(s.vehicle_type, VehicleType::Copter);
        assert_eq!(s.firmware, Firmware::ArduCopter);
        assert!(s.armed);
        assert_eq!(s.mode.name, "LOITER");
        assert_eq!(s.last_heartbeat, Some(now));
        // GCS heartbeat ignored
        let gcs = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            mavtype: MavType::MAV_TYPE_GCS,
            ..Default::default()
        });
        assert!(!s.apply(1, &gcs, now));
        assert!(s.armed);
    }

    #[test]
    fn positions_and_units() {
        let mut s = VehicleState::new(1, 1);
        let now = Instant::now();
        s.apply(
            1,
            &MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
                lat: -353632621,
                lon: 1491652374,
                alt: 584_000,
                relative_alt: 10_000,
                vx: 100,
                vy: -50,
                vz: 20,
                hdg: 9000,
                ..Default::default()
            }),
            now,
        );
        let p = s.position.unwrap();
        assert!((p.lat + 35.3632621).abs() < 1e-9);
        assert_eq!(p.alt_rel, 10.0);
        assert_eq!(p.vn, 1.0);
        assert!((p.heading.unwrap() - std::f32::consts::FRAC_PI_2).abs() < 1e-5);
        s.apply(
            1,
            &MavMessage::HOME_POSITION(HOME_POSITION_DATA {
                latitude: -353632621,
                longitude: 1491652374,
                altitude: 574_000,
                ..Default::default()
            }),
            now,
        );
        assert!(s.distance_to_home().unwrap() < 0.01);
        s.apply(
            1,
            &MavMessage::LOCAL_POSITION_NED(LOCAL_POSITION_NED_DATA {
                x: 1.0,
                y: 2.0,
                z: -3.0,
                ..Default::default()
            }),
            now,
        );
        assert_eq!(s.local_position.unwrap().down, -3.0);
        s.apply(
            1,
            &MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA {
                fix_type: GpsFixType::GPS_FIX_TYPE_3D_FIX,
                satellites_visible: 12,
                eph: 80,
                epv: u16::MAX,
                vel: 250,
                cog: 18000,
                ..Default::default()
            }),
            now,
        );
        assert!(s.has_3d_fix());
        assert_eq!(s.gps[0].hdop, Some(0.8));
        assert_eq!(s.gps[0].vdop, None);
        assert_eq!(s.gps[0].ground_speed, 2.5);
        s.apply(
            1,
            &MavMessage::GPS2_RAW(GPS2_RAW_DATA {
                satellites_visible: 7,
                ..Default::default()
            }),
            now,
        );
        assert_eq!(s.gps[1].satellites, 7);
        s.apply(
            1,
            &MavMessage::GPS_GLOBAL_ORIGIN(GPS_GLOBAL_ORIGIN_DATA {
                latitude: 10_000_000,
                ..Default::default()
            }),
            now,
        );
        assert_eq!(s.gps_origin.unwrap().lat, 1.0);
        let j = s.to_json();
        assert!(j.contains("\"satellites\":12"));
        let back: VehicleState = serde_json::from_str(&j).unwrap();
        assert_eq!(back.gps[0].satellites, 12);
    }

    #[test]
    fn many_messages() {
        let mut s = VehicleState::new(1, 1);
        let now = Instant::now();
        let msgs = vec![
            MavMessage::SYS_STATUS(SYS_STATUS_DATA {
                voltage_battery: 12600,
                current_battery: 1500,
                load: 500,
                battery_remaining: -1,
                ..Default::default()
            }),
            MavMessage::ATTITUDE(ATTITUDE_DATA {
                roll: 0.1,
                ..Default::default()
            }),
            MavMessage::VFR_HUD(VFR_HUD_DATA {
                heading: 180,
                airspeed: 12.0,
                ..Default::default()
            }),
            MavMessage::RC_CHANNELS(RC_CHANNELS_DATA {
                chan1_raw: 1500,
                chan18_raw: u16::MAX,
                chancount: 16,
                rssi: 255,
                ..Default::default()
            }),
            MavMessage::SERVO_OUTPUT_RAW(SERVO_OUTPUT_RAW_DATA {
                servo1_raw: 1100,
                ..Default::default()
            }),
            MavMessage::SERVO_OUTPUT_RAW(SERVO_OUTPUT_RAW_DATA {
                servo1_raw: 1900,
                port: 1,
                ..Default::default()
            }),
            MavMessage::BATTERY_STATUS(BATTERY_STATUS_DATA {
                id: 1,
                voltages: [4000, 4100, 4200, u16::MAX, 0, 0, 0, 0, 0, 0],
                current_battery: -1,
                battery_remaining: 50,
                temperature: i16::MAX,
                ..Default::default()
            }),
            MavMessage::BATTERY_STATUS(BATTERY_STATUS_DATA {
                id: 0,
                voltages: [12000, u16::MAX, 0, 0, 0, 0, 0, 0, 0, 0],
                current_battery: 250,
                current_consumed: 100,
                ..Default::default()
            }),
            MavMessage::EKF_STATUS_REPORT(EKF_STATUS_REPORT_DATA {
                flags: EkfStatusFlags::EKF_ATTITUDE | EkfStatusFlags::EKF_VELOCITY_HORIZ,
                compass_variance: 0.3,
                ..Default::default()
            }),
            MavMessage::VIBRATION(VIBRATION_DATA {
                vibration_z: 30.0,
                clipping_2: 4,
                ..Default::default()
            }),
            MavMessage::NAV_CONTROLLER_OUTPUT(NAV_CONTROLLER_OUTPUT_DATA {
                wp_dist: 120,
                nav_bearing: 90,
                ..Default::default()
            }),
            MavMessage::WIND(WIND_DATA {
                direction: 270.0,
                speed: 5.0,
                speed_z: 0.0,
            }),
            MavMessage::RANGEFINDER(RANGEFINDER_DATA {
                distance: 3.5,
                voltage: 0.0,
            }),
            MavMessage::DISTANCE_SENSOR(DISTANCE_SENSOR_DATA {
                current_distance: 250,
                orientation: MavSensorOrientation::MAV_SENSOR_ROTATION_PITCH_270,
                ..Default::default()
            }),
            MavMessage::OPTICAL_FLOW(OPTICAL_FLOW_DATA {
                quality: 200,
                ground_distance: -1.0,
                ..Default::default()
            }),
            MavMessage::MISSION_CURRENT(MISSION_CURRENT_DATA {
                seq: 3,
                total: 10,
                ..Default::default()
            }),
            MavMessage::MISSION_ITEM_REACHED(MISSION_ITEM_REACHED_DATA { seq: 2 }),
            MavMessage::POWER_STATUS(POWER_STATUS_DATA {
                Vcc: 5100,
                Vservo: 0,
                ..Default::default()
            }),
            MavMessage::MEMINFO(MEMINFO_DATA {
                freemem: 1000,
                freemem32: 0,
                ..Default::default()
            }),
            MavMessage::RADIO_STATUS(RADIO_STATUS_DATA {
                rssi: 150,
                ..Default::default()
            }),
            MavMessage::TERRAIN_REPORT(TERRAIN_REPORT_DATA {
                terrain_height: 100.0,
                ..Default::default()
            }),
            MavMessage::AUTOPILOT_VERSION(AUTOPILOT_VERSION_DATA {
                flight_sw_version: (4 << 24) | (5 << 16) | 255,
                flight_custom_version: *b"abcdef12",
                ..Default::default()
            }),
            MavMessage::EXTENDED_SYS_STATE(EXTENDED_SYS_STATE_DATA {
                landed_state: MavLandedState::MAV_LANDED_STATE_IN_AIR,
                ..Default::default()
            }),
            MavMessage::ESC_TELEMETRY_1_TO_4(ESC_TELEMETRY_1_TO_4_DATA {
                voltage: [1600, 0, 0, 0],
                rpm: [9000, 0, 0, 0],
                ..Default::default()
            }),
            MavMessage::SCALED_PRESSURE(SCALED_PRESSURE_DATA {
                press_abs: 1013.25,
                temperature: 2500,
                ..Default::default()
            }),
            MavMessage::RAW_IMU(RAW_IMU_DATA {
                zacc: -1000,
                ..Default::default()
            }),
            MavMessage::MAG_CAL_PROGRESS(MAG_CAL_PROGRESS_DATA {
                compass_id: 0,
                completion_pct: 40,
                ..Default::default()
            }),
            MavMessage::MAG_CAL_REPORT(MAG_CAL_REPORT_DATA {
                compass_id: 0,
                fitness: 5.0,
                cal_status: MagCalStatus::MAG_CAL_SUCCESS,
                ..Default::default()
            }),
            MavMessage::FENCE_STATUS(FENCE_STATUS_DATA {
                breach_status: 1,
                ..Default::default()
            }),
            MavMessage::SYSTEM_TIME(SYSTEM_TIME_DATA {
                time_unix_usec: 1_700_000_000_000_000,
                ..Default::default()
            }),
        ];
        for m in &msgs {
            assert!(s.apply(1, m, now), "{m:?}");
        }
        assert!(!s.apply(1, &MavMessage::PING(PING_DATA::default()), now));
        assert_eq!(s.sys_status.voltage, 12.6);
        assert_eq!(s.sys_status.current, Some(15.0));
        assert_eq!(s.sys_status.load, 50.0);
        assert_eq!(s.sys_status.battery_remaining, None);
        assert_eq!(s.sys_status.unhealthy_sensors(), 0);
        assert_eq!(s.attitude.roll, 0.1);
        assert!((s.vfr.heading - std::f32::consts::PI).abs() < 1e-5);
        assert_eq!(s.rc_in[0], 1500);
        assert_eq!(s.rc_in[17], 0);
        assert_eq!(s.rc_rssi, None);
        assert_eq!(s.servo_out[0], 1100);
        assert_eq!(s.servo_out[8], 1900);
        assert_eq!(s.battery.len(), 2);
        assert_eq!(s.battery[0].id, 0);
        assert_eq!(s.battery[0].voltage, 12.0);
        assert!(s.battery[0].cells.is_empty());
        assert_eq!(s.battery[1].cells.len(), 3);
        assert!((s.battery[1].voltage - 12.3).abs() < 1e-4);
        assert_eq!(s.battery[1].current, None);
        assert_eq!(s.battery[1].remaining, Some(50));
        assert_eq!(s.battery[0].current, Some(2.5));
        assert!(s.ekf.healthy());
        assert_eq!(s.ekf.max_variance(), 0.3);
        assert_eq!(s.vibration.clipping[2], 4);
        assert_eq!(s.nav_controller.wp_dist, 120.0);
        assert!((s.wind.unwrap().direction - 3.0 * std::f32::consts::FRAC_PI_2).abs() < 1e-5);
        assert_eq!(s.rangefinder, Some(2.5));
        assert_eq!(s.distance_sensors.len(), 1);
        assert_eq!(s.optical_flow.unwrap().ground_distance, None);
        assert_eq!(s.mission.current_seq, 3);
        assert_eq!(s.mission.last_reached, Some(2));
        assert_eq!(s.power.unwrap().vcc, 5.1);
        assert_eq!(s.free_memory, Some(1000));
        assert_eq!(s.radio.unwrap().rssi, 150);
        assert_eq!(s.terrain.unwrap().terrain_height, 100.0);
        let v = s.version.clone().unwrap();
        assert_eq!(v.version_string, "4.5.0");
        assert_eq!(v.git_hash, "abcdef12");
        assert_eq!(s.landed_state, 2);
        assert_eq!(s.esc.get(&0).unwrap().rpm, 9000);
        assert_eq!(s.esc.len(), 1);
        assert!((s.pressure.unwrap().abs - 101325.0).abs() < 0.1);
        assert_eq!(s.raw_imu.unwrap().acc[2], -1000);
        assert_eq!(s.mag_cal_progress[&0].completion, 40);
        assert_eq!(
            s.mag_cal_report[&0].status,
            MagCalStatus::MAG_CAL_SUCCESS as u8
        );
        assert!(s.fence.unwrap().breached);
        assert!(s.time_unix_usec.is_some());
        assert!(s.messages_received >= msgs.len() as u64);
    }

    #[test]
    fn vision_rate_and_odometry() {
        let mut s = VehicleState::new(1, 1);
        let t0 = Instant::now();
        for i in 0..5 {
            s.apply(
                1,
                &MavMessage::VISION_POSITION_ESTIMATE(VISION_POSITION_ESTIMATE_DATA {
                    x: i as f32,
                    ..Default::default()
                }),
                t0 + Duration::from_millis(100 * i),
            );
        }
        let v = s.vision.unwrap();
        assert_eq!(v.source, VisionSource::VisionPositionEstimate);
        assert!((v.rate_hz - 10.0).abs() < 0.5, "{}", v.rate_hz);
        s.apply(
            1,
            &MavMessage::ODOMETRY(ODOMETRY_DATA {
                q: [1.0, 0.0, 0.0, 0.0],
                quality: 80,
                ..Default::default()
            }),
            t0,
        );
        let v = s.vision.unwrap();
        assert_eq!(v.source, VisionSource::Odometry);
        assert_eq!(v.quality, Some(80));
        assert_eq!(v.yaw, 0.0);
    }

    #[test]
    fn status_text_bounded() {
        let mut s = VehicleState::new(1, 1);
        for i in 0..(STATUS_TEXT_CAPACITY + 5) {
            s.push_status_text(StatusText {
                sysid: 1,
                compid: 1,
                severity: 6,
                text: i.to_string(),
                received: None,
            });
        }
        assert_eq!(s.status_text.len(), STATUS_TEXT_CAPACITY);
        assert_eq!(s.status_text.front().unwrap().text, "5");
    }
}
