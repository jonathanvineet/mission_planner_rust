//! Pure adapters between mp-core / mp-mavlink / mp-logs types and the GUI's backend types.
//!
//! Everything here is a plain function without I/O so it can be unit tested in isolation;
//! the worker thread calls them to fill [`BackendSnapshot`](mp_app::backend::BackendSnapshot).

use std::collections::BTreeMap;
use std::time::Instant;

use mp_app::backend as app;
use mp_core::mission::{MissionItem, MissionType};
use mp_core::modes::{Firmware, VehicleType as CoreVt};
use mp_core::params::{ParamMetadata, ParamTable};
use mp_core::state::VehicleState;
use mp_core::statustext::StatusText;
use mp_geo::WpRow;
use mp_mavlink::{ConnectionSpec, LinkStats};

/// MAV_SYS_STATUS_PREARM_CHECK sensor bit.
const PREARM_BIT: u32 = 0x1000_0000;

/// Map an mp-core vehicle type to the GUI's (which only knows the ArduPilot families it can draw).
pub fn app_vehicle_type(vt: CoreVt) -> app::VehicleType {
    match vt {
        CoreVt::Plane => app::VehicleType::Plane,
        CoreVt::QuadPlane => app::VehicleType::QuadPlane,
        CoreVt::Heli => app::VehicleType::Heli,
        CoreVt::Rover | CoreVt::Boat => app::VehicleType::Rover,
        CoreVt::Sub => app::VehicleType::Sub,
        CoreVt::Copter | CoreVt::Unknown | CoreVt::Tracker | CoreVt::Blimp => {
            app::VehicleType::Copter
        }
    }
}

/// Mode name as shown in the GUI (must match `VehicleType::modes()` strings).
pub fn mode_name(vt: app::VehicleType, number: u32, fallback: &str) -> String {
    vt.mode_table()
        .iter()
        .find(|(n, _)| *n == number)
        .map(|(_, s)| s.to_string())
        .unwrap_or_else(|| fallback.to_string())
}

/// `custom_mode` number for a GUI mode name (case-insensitive; also accepts `Mode(N)` / a bare number).
pub fn mode_number(vt: app::VehicleType, name: &str) -> Option<u32> {
    let trimmed = name.trim();
    if let Some((n, _)) = vt
        .mode_table()
        .iter()
        .find(|(_, s)| s.eq_ignore_ascii_case(trimmed))
    {
        return Some(*n);
    }
    let inner = trimmed
        .strip_prefix("Mode(")
        .and_then(|s| s.strip_suffix(')'))
        .unwrap_or(trimmed);
    inner.parse().ok()
}

fn firmware_label(st: &VehicleState) -> String {
    let fam = match st.firmware {
        Firmware::ArduCopter => "ArduCopter",
        Firmware::ArduPlane => "ArduPlane",
        Firmware::ArduRover => "ArduRover",
        Firmware::ArduSub => "ArduSub",
        Firmware::AntennaTracker => "AntennaTracker",
        Firmware::Blimp => "Blimp",
        Firmware::Px4 => "PX4",
        Firmware::Other => "Other",
        Firmware::Unknown => "",
    };
    match &st.version {
        Some(v) if !v.version_string.is_empty() => {
            format!("{fam} {}", v.version_string).trim().to_string()
        }
        _ => fam.to_string(),
    }
}

/// Status text → GUI message, time relative to `epoch`.
pub fn status_message(t: &StatusText, epoch: Instant) -> app::StatusMessage {
    let time_s = t
        .received
        .map(|r| r.saturating_duration_since(epoch).as_secs_f64())
        .unwrap_or(0.0);
    app::StatusMessage {
        time_s,
        severity: t.severity,
        text: t.text.clone(),
    }
}

/// Extra per-session values the vehicle state does not hold.
#[derive(Debug, Clone, Copy, Default)]
pub struct SessionExtras {
    pub time_in_air_s: f32,
    pub uptime_s: f64,
    pub mission_count: u16,
}

/// Build the GUI vehicle view from an mp-core state.
pub fn vehicle_snapshot(
    st: &VehicleState,
    extras: SessionExtras,
    epoch: Instant,
) -> app::VehicleSnapshot {
    let vt = app_vehicle_type(st.vehicle_type);
    let mut v = app::VehicleSnapshot {
        connected: !st.link_lost && st.last_heartbeat.is_some(),
        sysid: st.sysid,
        vehicle_type: vt,
        firmware: firmware_label(st),
        armed: st.armed,
        mode: if st.autopilot == mp_core::modes::Autopilot::Px4 {
            st.mode.name.clone()
        } else {
            mode_name(vt, st.mode.number, &st.mode.name)
        },
        roll: st.attitude.roll,
        pitch: st.attitude.pitch,
        yaw: st.attitude.yaw,
        groundspeed: st.vfr.groundspeed,
        airspeed: st.vfr.airspeed,
        climb_rate: st.vfr.climb,
        heading_deg: st.vfr.heading,
        throttle_pct: f32::from(st.vfr.throttle),
        time_in_air_s: extras.time_in_air_s,
        uptime_s: extras.uptime_s,
        mission_count: extras.mission_count,
        rangefinder: st.rangefinder,
        load_pct: st.sys_status.load,
        board_voltage: st.power.map(|p| p.vcc).unwrap_or(0.0),
        imu_temp_c: st.pressure.map(|p| p.temperature).unwrap_or(0.0),
        ..Default::default()
    };
    if let Some(p) = &st.position {
        v.lat = p.lat;
        v.lon = p.lon;
        v.alt_rel = p.alt_rel;
        v.alt_amsl = p.alt_msl;
        if let Some(h) = p.heading {
            v.heading_deg = h;
        }
    } else if st.gps[0].fix_type >= 2 {
        v.lat = st.gps[0].lat;
        v.lon = st.gps[0].lon;
        v.alt_amsl = st.gps[0].alt_msl;
    }
    if let Some(b) = st.battery.first() {
        v.battery = app::BatteryInfo {
            voltage: b.voltage,
            current: b.current.unwrap_or(0.0),
            remaining_pct: b.remaining,
            consumed_mah: b.consumed_mah.unwrap_or(0.0),
        };
    } else {
        let s = &st.sys_status;
        v.battery = app::BatteryInfo {
            voltage: s.voltage,
            current: s.current.unwrap_or(0.0),
            remaining_pct: s.battery_remaining.and_then(|r| u8::try_from(r).ok()),
            consumed_mah: 0.0,
        };
    }
    for (dst, src) in v.gps.iter_mut().zip(st.gps.iter()) {
        *dst = app::GpsInfo {
            fix_type: src.fix_type,
            satellites: src.satellites,
            hdop: src.hdop.unwrap_or(99.99),
            lat: src.lat,
            lon: src.lon,
            alt_amsl: f64::from(src.alt_msl),
        };
    }
    v.ekf = app::EkfInfo {
        velocity_variance: st.ekf.velocity_variance,
        pos_horiz_variance: st.ekf.pos_horiz_variance,
        pos_vert_variance: st.ekf.pos_vert_variance,
        compass_variance: st.ekf.compass_variance,
        terrain_alt_variance: st.ekf.terrain_alt_variance,
        flags: st.ekf.flags,
    };
    v.vibration = app::Vibration {
        x: st.vibration.x,
        y: st.vibration.y,
        z: st.vibration.z,
        clipping: st.vibration.clipping,
    };
    v.home = st.home.as_ref().map(|h| app::GeoPoint {
        lat: h.lat,
        lon: h.lon,
        alt: f64::from(h.alt_msl),
    });
    v.dist_to_home = st.distance_to_home().unwrap_or(0.0) as f32;
    let nc = &st.nav_controller;
    v.wp_index = st.mission.current_seq;
    v.wp_dist = nc.wp_dist;
    v.target_bearing_deg = nc.target_bearing;
    v.nav_bearing_deg = nc.nav_bearing;
    v.xtrack_error = nc.xtrack_error;
    v.alt_error = nc.alt_error;
    if v.mission_count == 0 {
        v.mission_count = st.mission.total;
    }
    for (d, s) in v.rc_in.iter_mut().zip(st.rc_in.iter()) {
        *d = *s;
    }
    v.servo_out = st.servo_out;
    v.rssi = st.radio.map(|r| r.rssi).or(st.rc_rssi).unwrap_or(0);
    v.last_message = st.status_text.back().map(|t| status_message(t, epoch));
    if let Some(w) = &st.wind {
        v.wind_dir_deg = w.direction;
        v.wind_speed = w.speed;
    }
    if let Some(l) = &st.local_position {
        v.local_ned = [l.north, l.east, l.down];
    }
    let s = &st.sys_status;
    v.prearm_ok = s.sensors_present & PREARM_BIT == 0 || s.sensors_health & PREARM_BIT != 0;
    v
}

/// Link statistics → GUI link status (state and description are filled by the caller).
pub fn link_status(stats: &LinkStats, now: Instant) -> app::LinkStatus {
    let lost: u64 = stats.loss.values().map(|l| l.lost).sum();
    app::LinkStatus {
        rx_bytes_per_s: stats.rx_bytes_per_sec,
        tx_bytes_per_s: stats.tx_bytes_per_sec,
        packets_rx: stats.rx_packets,
        packets_lost: lost,
        loss_pct: stats.loss_percent,
        since_heartbeat_s: stats
            .last_heartbeat
            .map(|t| now.saturating_duration_since(t).as_secs_f32()),
        sysids_seen: stats
            .last_heartbeat_by_sysid
            .keys()
            .filter_map(|s| u8::try_from(*s).ok())
            .collect(),
        ..Default::default()
    }
}

/// GUI connection request → mp-mavlink spec. Resolves host names (may block on DNS — call off
/// the UI thread).
pub fn connection_spec(kind: &app::ConnectionKind) -> Result<ConnectionSpec, String> {
    use std::net::{SocketAddr, ToSocketAddrs};
    let resolve = |host: &str, port: u16| -> Result<SocketAddr, String> {
        let host = if host.trim().is_empty() {
            "127.0.0.1"
        } else {
            host.trim()
        };
        (host, port)
            .to_socket_addrs()
            .map_err(|e| format!("cannot resolve {host}: {e}"))?
            .next()
            .ok_or_else(|| format!("no address for {host}"))
    };
    let any = |port: u16| SocketAddr::from(([0, 0, 0, 0], port));
    Ok(match kind {
        app::ConnectionKind::Serial {
            port,
            baud: Some(b),
        } => ConnectionSpec::Serial {
            port: port.clone(),
            baud: *b,
        },
        app::ConnectionKind::Serial { port, baud: None } => {
            ConnectionSpec::SerialAuto { port: port.clone() }
        }
        app::ConnectionKind::Udp { port } => ConnectionSpec::UdpServer { bind: any(*port) },
        app::ConnectionKind::GazeboIris => ConnectionSpec::UdpServer {
            bind: ([127, 0, 0, 1], app::GAZEBO_IRIS_MAVLINK_PORT).into(),
        },
        app::ConnectionKind::UdpClient { host, port } => ConnectionSpec::UdpClient {
            remote: resolve(host, *port)?,
        },
        app::ConnectionKind::Tcp { host, port } => ConnectionSpec::TcpClient {
            remote: resolve(host, *port)?,
        },
        app::ConnectionKind::TcpServer { port } => ConnectionSpec::TcpServer { bind: any(*port) },
    })
}

/// mp-mavlink serial port → GUI port entry.
pub fn serial_port(p: &mp_mavlink::SerialPortInfo) -> app::SerialPortInfo {
    let mut desc = p.description.clone();
    if p.likely_ardupilot && !desc.contains("ArduPilot") {
        desc = if desc.is_empty() {
            "ArduPilot".into()
        } else {
            format!("{desc} (ArduPilot)")
        };
    }
    app::SerialPortInfo {
        name: p.name.clone(),
        description: desc,
    }
}

pub fn mission_type(kind: app::MissionKind) -> MissionType {
    match kind {
        app::MissionKind::Mission => MissionType::Mission,
        app::MissionKind::Fence => MissionType::Fence,
        app::MissionKind::Rally => MissionType::Rally,
    }
}

pub fn row_from_wp(r: &WpRow) -> app::MissionRow {
    app::MissionRow {
        command: r.command,
        frame: r.frame,
        p1: r.p1,
        p2: r.p2,
        p3: r.p3,
        p4: r.p4,
        lat: r.lat,
        lon: r.lon,
        alt: r.alt,
        autocontinue: r.autocontinue,
    }
}

pub fn wp_from_row(seq: u16, r: &app::MissionRow) -> WpRow {
    WpRow {
        seq,
        current: false,
        frame: r.frame,
        command: r.command,
        p1: r.p1,
        p2: r.p2,
        p3: r.p3,
        p4: r.p4,
        lat: r.lat,
        lon: r.lon,
        alt: r.alt,
        autocontinue: r.autocontinue,
    }
}

/// Downloaded items → (rows without home, home). For the main mission item 0 is home.
pub fn rows_from_download(
    kind: app::MissionKind,
    items: &[MissionItem],
) -> (Vec<app::MissionRow>, Option<app::GeoPoint>) {
    let rows: Vec<WpRow> = items.iter().map(MissionItem::to_wp_row).collect();
    match kind {
        app::MissionKind::Mission => {
            let home = rows.first().map(|h| app::GeoPoint {
                lat: h.lat,
                lon: h.lon,
                alt: f64::from(h.alt),
            });
            (rows.iter().skip(1).map(row_from_wp).collect(), home)
        }
        _ => (rows.iter().map(row_from_wp).collect(), None),
    }
}

/// GUI rows → items to upload. For the main mission a home item (seq 0, MAV_CMD_NAV_WAYPOINT in
/// the global frame) is prepended, from `home` or zeros (ArduPilot overwrites it anyway).
pub fn items_for_upload(
    kind: app::MissionKind,
    rows: &[app::MissionRow],
    home: Option<app::GeoPoint>,
) -> Result<Vec<MissionItem>, String> {
    let mt = mission_type(kind);
    let mut wps: Vec<WpRow> = Vec::with_capacity(rows.len() + 1);
    if kind == app::MissionKind::Mission {
        let h = home.unwrap_or_default();
        wps.push(WpRow {
            seq: 0,
            current: false,
            frame: 0,
            command: 16,
            p1: 0.0,
            p2: 0.0,
            p3: 0.0,
            p4: 0.0,
            lat: h.lat,
            lon: h.lon,
            alt: h.alt as f32,
            autocontinue: true,
        });
    }
    let base = wps.len();
    for (i, r) in rows.iter().enumerate() {
        let seq = u16::try_from(base + i).map_err(|_| "too many mission items".to_string())?;
        wps.push(wp_from_row(seq, r));
    }
    mp_core::mission::items_from_rows(&wps, mt).map_err(|e| e.to_string())
}

/// mp-core parameter documentation → GUI metadata.
pub fn param_meta(m: &mp_core::params::ParamMeta) -> app::ParamMeta {
    app::ParamMeta {
        display_name: m.display_name.clone(),
        description: m.description.clone(),
        units: m
            .units
            .clone()
            .or_else(|| m.unit_text.clone())
            .unwrap_or_default(),
        range: m.range,
        increment: m.increment,
        values: m.values.clone(),
        bitmask: m.bitmask.clone(),
        reboot_required: m.reboot_required,
        user_level: m.user.clone(),
        default: None,
    }
}

/// Vehicle parameter table (+ optional metadata) → GUI parameter set. `generation` is left to the
/// caller (it bumps it when the entries change).
pub fn param_entries(
    table: &ParamTable,
    meta: Option<&ParamMetadata>,
    fw: Firmware,
) -> Vec<app::ParamEntry> {
    table
        .params
        .values()
        .map(|p| {
            let mut m = meta
                .and_then(|md| md.get(fw, &p.name))
                .map(param_meta)
                .unwrap_or_default();
            m.default = p.default.map(|d| d.as_f64());
            app::ParamEntry {
                name: p.name.clone(),
                value: p.value.as_f64(),
                meta: m,
            }
        })
        .collect()
}

/// Same entries (name and value)? Metadata changes are ignored.
pub fn same_values(a: &[app::ParamEntry], b: &[app::ParamEntry]) -> bool {
    a.len() == b.len()
        && a.iter().zip(b).all(|(x, y)| {
            x.name == y.name
                && (x.value == y.value || (x.value.is_nan() && y.value.is_nan()))
                && x.meta == y.meta
        })
}

/// On-board log entry → GUI log file row.
pub fn log_file(e: &mp_core::logs::LogEntry) -> app::LogFile {
    let date = if e.time_utc == 0 {
        String::new()
    } else {
        format_utc(u64::from(e.time_utc), true)
    };
    app::LogFile {
        id: e.id,
        size_bytes: u64::from(e.size),
        date,
    }
}

/// Days since 1970-01-01 → (year, month, day) (Howard Hinnant's civil-from-days).
pub fn civil_from_days(z: i64) -> (i64, u32, u32) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (if m <= 2 { y + 1 } else { y }, m, d)
}

/// Unix seconds → `YYYY-MM-DD HH:MM[:SS]` (UTC).
pub fn format_utc(secs: u64, minutes_only: bool) -> String {
    let days = (secs / 86_400) as i64;
    let rem = secs % 86_400;
    let (y, m, d) = civil_from_days(days);
    let (hh, mm, ss) = (rem / 3600, (rem % 3600) / 60, rem % 60);
    if minutes_only {
        format!("{y:04}-{m:02}-{d:02} {hh:02}:{mm:02}")
    } else {
        format!("{y:04}-{m:02}-{d:02} {hh:02}:{mm:02}:{ss:02}")
    }
}

/// File-name-safe timestamp `YYYY-MM-DD HH-MM-SS` for "now" (UTC), as Mission Planner names tlogs.
pub fn file_timestamp_now() -> String {
    let secs = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    format_utc(secs, false).replace(':', "-")
}

/// Maximum points per series handed to the GUI's log viewer (longer series are decimated).
pub const MAX_LOG_POINTS: usize = 20_000;

/// mp-logs data + analysis → GUI log view.
pub fn log_data(path: &str, d: &mp_logs::LogData) -> app::LogData {
    let report = mp_logs::analyze(d);
    let mut messages = Vec::new();
    for name in d.message_names() {
        let mut fields = Vec::new();
        for f in d.fields(&name) {
            if f == "TimeUS" {
                continue;
            }
            let Some(s) = d.series(&name, &f) else {
                continue;
            };
            if s.v.is_empty() {
                continue;
            }
            let stride = s.v.len().div_ceil(MAX_LOG_POINTS).max(1);
            let data: Vec<[f64; 2]> =
                s.t.iter()
                    .zip(s.v.iter())
                    .step_by(stride)
                    .map(|(t, v)| [*t, *v])
                    .collect();
            fields.push(app::LogField {
                name: f.clone(),
                unit: s.unit.clone().unwrap_or_default(),
                data,
            });
        }
        if !fields.is_empty() {
            messages.push(app::LogMessageType { name, fields });
        }
    }
    let analysis = report
        .results
        .iter()
        .map(|r| app::AnalysisResult {
            check: r.name.to_string(),
            state: match r.status {
                mp_logs::analysis::Status::Good => app::CheckState::Pass,
                mp_logs::analysis::Status::Warn => app::CheckState::Warn,
                mp_logs::analysis::Status::Fail => app::CheckState::Fail,
                mp_logs::analysis::Status::NotApplicable => app::CheckState::Pending,
            },
            detail: r.message.clone(),
        })
        .collect();
    app::LogData {
        path: path.to_string(),
        duration_s: report.duration_s,
        messages,
        analysis,
    }
}

/// MAG_CAL status byte → GUI compass status.
pub fn compass_status(s: &mp_core::calibration::CompassCalStatus) -> app::CompassCal {
    let status = if s.succeeded() {
        app::CompassCalStatus::Success
    } else if s.failed() {
        app::CompassCalStatus::Failed
    } else if s.completion > 0 || s.status > 0 {
        app::CompassCalStatus::Running
    } else {
        app::CompassCalStatus::NotStarted
    };
    app::CompassCal {
        id: s.compass_id,
        name: format!("Compass {}", u16::from(s.compass_id) + 1),
        progress_pct: if status == app::CompassCalStatus::Success {
            100.0
        } else {
            f32::from(s.completion)
        },
        status,
        fitness: s.fitness.unwrap_or(0.0),
        offsets: s.offsets,
    }
}

pub fn accel_position(p: mp_core::calibration::AccelPos) -> app::AccelPosition {
    use mp_core::calibration::AccelPos as P;
    match p {
        P::Level => app::AccelPosition::Level,
        P::Left => app::AccelPosition::Left,
        P::Right => app::AccelPosition::Right,
        P::NoseDown => app::AccelPosition::NoseDown,
        P::NoseUp => app::AccelPosition::NoseUp,
        P::Back => app::AccelPosition::Back,
    }
}

/// Radio calibration channels → GUI min/max arrays.
pub fn radio_cal(chans: &[mp_core::calibration::RcChannelCal]) -> app::RadioCal {
    let mut r = app::RadioCal {
        active: true,
        min: [0; 16],
        max: [0; 16],
    };
    for c in chans {
        let i = usize::from(c.channel.saturating_sub(1));
        if let (Some(mn), Some(mx)) = (r.min.get_mut(i), r.max.get_mut(i)) {
            *mn = c.min;
            *mx = c.max;
        }
    }
    r
}

/// Human-readable error for a finished task.
pub fn err_text(e: &mp_core::CoreError) -> String {
    e.to_string()
}

/// Pretty `MAV_RESULT` name without the prefix.
pub fn mav_result_text(r: mp_core::dialect::MavResult) -> String {
    format!("{r:?}")
        .trim_start_matches("MAV_RESULT_")
        .replace('_', " ")
        .to_lowercase()
}

/// Build a `name → value` map (used for param-file diffs and tests).
pub fn entries_to_map(e: &[app::ParamEntry]) -> BTreeMap<String, f64> {
    e.iter().map(|p| (p.name.clone(), p.value)).collect()
}

/// mp-core inspector row → GUI entry.
pub fn inspector_entry(r: mp_core::inspector::InspectorRow) -> app::InspectorEntry {
    app::InspectorEntry {
        sysid: r.key.sysid,
        compid: r.key.compid,
        msgid: r.key.msgid,
        name: r.name,
        count: r.count,
        rate_hz: r.rate_hz as f32,
        fields: r.fields,
    }
}

/// mp-core Quick values → GUI derived values.
pub fn quick_derived(q: &mp_core::quick::QuickValues) -> app::QuickDerived {
    app::QuickDerived {
        dist_to_home_m: q.dist_to_home_m.unwrap_or(0.0) as f32,
        dist_to_wp_m: q.dist_to_wp_m,
        time_in_air_s: q.time_in_air_s as f32,
        distance_travelled_m: q.distance_traveled_m as f32,
        mah_used: q.battery_used_mah as f32,
        mah_per_km: q.efficiency_mah_per_km.map(|v| v as f32),
        range_left_m: q.km_left.map(|k| (k * 1000.0) as f32),
        battery_time_left_s: q.battery_time_remaining_s.map(|v| v as f32),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mp_core::params::{Param, ParamValue};

    #[test]
    fn vehicle_type_and_modes() {
        assert_eq!(app_vehicle_type(CoreVt::Boat), app::VehicleType::Rover);
        assert_eq!(
            app_vehicle_type(CoreVt::QuadPlane),
            app::VehicleType::QuadPlane
        );
        assert_eq!(mode_name(app::VehicleType::Copter, 5, "x"), "Loiter");
        assert_eq!(
            mode_name(app::VehicleType::Copter, 999, "Mode(999)"),
            "Mode(999)"
        );
        assert_eq!(mode_number(app::VehicleType::Copter, "loiter"), Some(5));
        assert_eq!(mode_number(app::VehicleType::Plane, "Auto"), Some(10));
        assert_eq!(mode_number(app::VehicleType::Copter, "Mode(42)"), Some(42));
        assert_eq!(mode_number(app::VehicleType::Copter, "nonsense"), None);
    }

    #[test]
    fn snapshot_from_state() {
        let mut st = VehicleState::new(3, 1);
        st.vehicle_type = CoreVt::Copter;
        st.armed = true;
        st.mode = mp_core::FlightMode::from_number(CoreVt::Copter, 4);
        st.position = Some(mp_core::state::GlobalPosition {
            lat: -35.36,
            lon: 149.16,
            alt_msl: 600.0,
            alt_rel: 10.0,
            ..Default::default()
        });
        st.last_heartbeat = Some(Instant::now());
        st.vfr.throttle = 42;
        st.rc_in[0] = 1500;
        let v = vehicle_snapshot(
            &st,
            SessionExtras {
                mission_count: 7,
                ..Default::default()
            },
            Instant::now(),
        );
        assert!(v.connected && v.armed);
        assert_eq!(v.sysid, 3);
        assert_eq!(v.mode, "Guided");
        assert_eq!(v.lat, -35.36);
        assert_eq!(v.alt_rel, 10.0);
        assert_eq!(v.throttle_pct, 42.0);
        assert_eq!(v.rc_in[0], 1500);
        assert_eq!(v.mission_count, 7);
        assert!(v.prearm_ok);
    }

    #[test]
    fn mission_rows_round_trip_and_home() {
        let rows = vec![
            app::MissionRow {
                command: 22,
                frame: 3,
                p1: 0.0,
                p2: 0.0,
                p3: 0.0,
                p4: 0.0,
                lat: 0.0,
                lon: 0.0,
                alt: 20.0,
                autocontinue: true,
            },
            app::MissionRow {
                command: 16,
                frame: 3,
                p1: 0.0,
                p2: 0.0,
                p3: 0.0,
                p4: 0.0,
                lat: -35.1,
                lon: 149.2,
                alt: 30.0,
                autocontinue: true,
            },
        ];
        let home = app::GeoPoint {
            lat: -35.0,
            lon: 149.0,
            alt: 584.0,
        };
        let items = items_for_upload(app::MissionKind::Mission, &rows, Some(home)).unwrap();
        assert_eq!(items.len(), 3);
        assert_eq!(items[0].seq, 0);
        let (back, h) = rows_from_download(app::MissionKind::Mission, &items);
        assert_eq!(back.len(), 2);
        assert!((back[1].lat - -35.1).abs() < 1e-6);
        assert_eq!(back[0].command, 22);
        assert!((h.unwrap().lat - -35.0).abs() < 1e-6);
        let fence = items_for_upload(app::MissionKind::Fence, &rows[1..], None).unwrap();
        assert_eq!(fence.len(), 1);
        let (fr, fh) = rows_from_download(app::MissionKind::Fence, &fence);
        assert_eq!(fr.len(), 1);
        assert!(fh.is_none());
        let bad = vec![app::MissionRow {
            command: 60_000,
            ..rows[0].clone()
        }];
        assert!(items_for_upload(app::MissionKind::Rally, &bad, None).is_err());
    }

    #[test]
    fn params_with_metadata() {
        let mut t = ParamTable::default();
        t.params.insert(
            "ANGLE_MAX".into(),
            Param {
                name: "ANGLE_MAX".into(),
                value: ParamValue::I16(3000),
                index: 0,
                default: Some(ParamValue::I16(4500)),
            },
        );
        t.params.insert(
            "ZZZ".into(),
            Param {
                name: "ZZZ".into(),
                value: ParamValue::F32(1.5),
                index: 1,
                default: None,
            },
        );
        let xml = r#"<paramfile><vehicles><parameters name="ArduCopter"><param humanName="Angle Max" name="ArduCopter:ANGLE_MAX" documentation="Maximum lean angle" user="Advanced"><field name="Range">1000 8000</field><field name="Units">cdeg</field></param></parameters></vehicles></paramfile>"#;
        let md = ParamMetadata::parse_pdef_xml(xml).ok();
        let e = param_entries(&t, md.as_ref(), Firmware::ArduCopter);
        assert_eq!(e.len(), 2);
        assert_eq!(e[0].name, "ANGLE_MAX");
        assert_eq!(e[0].value, 3000.0);
        assert_eq!(e[0].meta.default, Some(4500.0));
        if md.as_ref().is_some_and(|m| !m.is_empty()) {
            assert_eq!(e[0].meta.display_name, "Angle Max");
        }
        assert!(same_values(&e, &e.clone()));
        let mut e2 = e.clone();
        e2[1].value = 2.0;
        assert!(!same_values(&e, &e2));
        assert_eq!(entries_to_map(&e)["ZZZ"], 1.5);
    }

    #[test]
    fn dates_and_specs() {
        assert_eq!(civil_from_days(0), (1970, 1, 1));
        assert_eq!(format_utc(1_700_000_000, false), "2023-11-14 22:13:20");
        assert_eq!(format_utc(951_782_400, true), "2000-02-29 00:00");
        assert!(!file_timestamp_now().contains(':'));
        let f = log_file(&mp_core::logs::LogEntry {
            id: 3,
            size: 1024,
            time_utc: 0,
        });
        assert_eq!((f.id, f.size_bytes, f.date.as_str()), (3, 1024, ""));
        match connection_spec(&app::ConnectionKind::GazeboIris).unwrap() {
            ConnectionSpec::UdpServer { bind } => {
                assert_eq!(bind, ([127, 0, 0, 1], 14550).into());
            }
            other => panic!("expected Gazebo UDP listener, got {other:?}"),
        }
        match connection_spec(&app::ConnectionKind::Udp { port: 14550 }).unwrap() {
            ConnectionSpec::UdpServer { bind } => assert_eq!(bind.port(), 14550),
            other => panic!("{other:?}"),
        }
        assert!(matches!(
            connection_spec(&app::ConnectionKind::Serial {
                port: "COM3".into(),
                baud: None
            })
            .unwrap(),
            ConnectionSpec::SerialAuto { .. }
        ));
        assert!(matches!(
            connection_spec(&app::ConnectionKind::Tcp {
                host: "127.0.0.1".into(),
                port: 5760
            })
            .unwrap(),
            ConnectionSpec::TcpClient { .. }
        ));
        assert!(matches!(
            connection_spec(&app::ConnectionKind::UdpClient {
                host: String::new(),
                port: 14550
            })
            .unwrap(),
            ConnectionSpec::UdpClient { .. }
        ));
    }

    #[test]
    fn link_stats_conversion() {
        let mut s = LinkStats {
            rx_packets: 100,
            loss_percent: 2.0,
            ..Default::default()
        };
        s.loss.insert(
            1,
            mp_mavlink::LossStats {
                received: 98,
                lost: 2,
                percent: 2.0,
            },
        );
        s.last_heartbeat_by_sysid.insert(1, Instant::now());
        let l = link_status(&s, Instant::now());
        assert_eq!(l.packets_lost, 2);
        assert_eq!(l.sysids_seen, vec![1]);
    }

    #[test]
    fn calibration_conversions() {
        let c = compass_status(&mp_core::calibration::CompassCalStatus {
            compass_id: 0,
            completion: 40,
            status: 2,
            attempt: 1,
            fitness: None,
            offsets: [1.0, 2.0, 3.0],
            autosaved: false,
        });
        assert_eq!(c.status, app::CompassCalStatus::Running);
        assert_eq!(c.name, "Compass 1");
        let r = radio_cal(&[
            mp_core::calibration::RcChannelCal {
                channel: 3,
                min: 1000,
                max: 2000,
                trim: 1500,
            },
            mp_core::calibration::RcChannelCal {
                channel: 0,
                min: 1,
                max: 2,
                trim: 1,
            },
        ]);
        assert_eq!((r.min[2], r.max[2]), (1000, 2000));
        assert_eq!(
            accel_position(mp_core::calibration::AccelPos::Back),
            app::AccelPosition::Back
        );
        assert_eq!(
            mav_result_text(mp_core::dialect::MavResult::MAV_RESULT_TEMPORARILY_REJECTED),
            "temporarily rejected"
        );
    }
}
