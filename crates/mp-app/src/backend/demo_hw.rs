//! Demo peripherals: joystick, SiK radio pair, DroneCAN bus, ADS-B traffic, antenna tracker.

use super::*;
use crate::geo;

pub(super) struct DemoHw {
    pub joystick: JoystickStatus,
    pub sik: SikStatus,
    sik_busy_until: f64,
    sik_upload_t0: Option<f64>,
    pub can: DroneCanStatus,
    can_busy_until: f64,
    can_update_t0: Option<(u8, f64)>,
    pub adsb: Vec<AdsbTarget>,
    pub tracker: TrackerStatus,
    tracker_connect_at: Option<f64>,
    tracker_servo_test: Option<(u16, u16)>,
}

pub(super) fn sik_defaults(remote: bool) -> SikRadio {
    let mk =
        |reg: u8, name: &str, value: i64, options: &[i64], range: Option<(i64, i64)>| SikParam {
            reg,
            name: name.into(),
            value,
            options: options.to_vec(),
            range,
        };
    SikRadio {
        version: "SiK 2.2 on HM-TRP".into(),
        board: if remote {
            "HM-TRP (remote)".into()
        } else {
            "HM-TRP".into()
        },
        frequency: "433 MHz".into(),
        params: vec![
            mk(
                1,
                "SERIAL_SPEED",
                57,
                &[1, 2, 4, 9, 19, 38, 57, 115, 230],
                None,
            ),
            mk(
                2,
                "AIR_SPEED",
                64,
                &[4, 8, 16, 24, 32, 48, 64, 96, 128, 192, 250],
                None,
            ),
            mk(3, "NETID", 25, &[], Some((0, 499))),
            mk(4, "TXPOWER", 20, &[1, 2, 5, 8, 11, 14, 17, 20], None),
            mk(5, "ECC", 0, &[0, 1], None),
            mk(6, "MAVLINK", 1, &[0, 1, 2], None),
            mk(7, "OPPRESEND", 0, &[0, 1], None),
            mk(8, "MIN_FREQ", 433050, &[], Some((414000, 454000))),
            mk(9, "MAX_FREQ", 434790, &[], Some((414000, 454000))),
            mk(10, "NUM_CHANNELS", 10, &[], Some((1, 50))),
            mk(11, "DUTY_CYCLE", 100, &[], Some((10, 100))),
            mk(12, "LBT_RSSI", 0, &[], Some((0, 220))),
            mk(13, "MANCHESTER", 0, &[0, 1], None),
            mk(14, "RTSCTS", 0, &[0, 1], None),
            mk(15, "MAX_WINDOW", 131, &[], Some((20, 131))),
        ],
    }
}

fn joystick_default_mapping() -> JoystickMapping {
    let mut ch = [JoyAxisMap::default(); 8];
    for (i, axis) in [0u8, 1, 2, 3].iter().enumerate() {
        ch[i].axis = Some(*axis);
    }
    ch[1].reverse = true;
    JoystickMapping {
        channels: ch,
        buttons: vec![
            JoyButtonAction::Arm,
            JoyButtonAction::Disarm,
            JoyButtonAction::ChangeMode("Loiter".into()),
            JoyButtonAction::ChangeMode("RTL".into()),
            JoyButtonAction::None,
            JoyButtonAction::None,
            JoyButtonAction::DigicamControl,
            JoyButtonAction::None,
        ],
        manual_control: false,
    }
}

/// Map raw axis (-1..1) through reverse/deadzone/expo to PWM 1100..1900.
pub fn axis_to_pwm(raw: f32, m: &JoyAxisMap) -> u16 {
    let mut x = raw.clamp(-1.0, 1.0);
    if m.reverse {
        x = -x;
    }
    if x.abs() < m.deadzone {
        x = 0.0;
    } else {
        x = x.signum() * (x.abs() - m.deadzone) / (1.0 - m.deadzone).max(1e-3);
    }
    let e = m.expo.clamp(0.0, 1.0);
    x = x * (1.0 - e) + x * x * x * e;
    (1500.0 + x * 400.0).round() as u16
}

impl DemoHw {
    pub fn new() -> Self {
        DemoHw {
            joystick: JoystickStatus {
                devices: vec![
                    JoystickDevice {
                        id: 0,
                        name: "Xbox Wireless Controller".into(),
                        axes: 6,
                        buttons: 15,
                    },
                    JoystickDevice {
                        id: 1,
                        name: "FrSky Taranis Joystick".into(),
                        axes: 8,
                        buttons: 24,
                    },
                ],
                mapping: joystick_default_mapping(),
                output_pwm: [1500; 8],
                ..Default::default()
            },
            sik: SikStatus::default(),
            sik_busy_until: 0.0,
            sik_upload_t0: None,
            can: DroneCanStatus::default(),
            can_busy_until: 0.0,
            can_update_t0: None,
            adsb: Vec::new(),
            tracker: TrackerStatus {
                mode: "Stop".into(),
                yaw_pwm: 1500,
                pitch_pwm: 1500,
                ..Default::default()
            },
            tracker_connect_at: None,
            tracker_servo_test: None,
        }
    }

    /// Handle a peripheral command. Returns None if the command is not a peripheral one.
    pub fn handle(&mut self, cmd: &Command, t: f64, home: GeoPoint) -> Option<Vec<BackendEvent>> {
        let toast = |level, text: &str| {
            vec![BackendEvent::Toast {
                level,
                text: text.into(),
            }]
        };
        Some(match cmd {
            Command::JoystickRefresh => toast(ToastLevel::Info, "Joysticks rescanned"),
            Command::JoystickSelect(id) => {
                self.joystick.selected =
                    id.filter(|i| self.joystick.devices.iter().any(|d| d.id == *i));
                if self.joystick.selected.is_none() {
                    self.joystick.enabled = false;
                }
                vec![]
            }
            Command::JoystickEnable(on) => {
                if *on && self.joystick.selected.is_none() {
                    return Some(toast(ToastLevel::Warning, "Select a joystick first"));
                }
                self.joystick.enabled = *on;
                toast(
                    ToastLevel::Info,
                    if *on {
                        "Joystick enabled — RC override active"
                    } else {
                        "Joystick disabled"
                    },
                )
            }
            Command::JoystickSetMapping(m) => {
                self.joystick.mapping = m.clone();
                toast(ToastLevel::Success, "Joystick mapping saved")
            }
            Command::SikLoad => {
                self.sik.busy = Some("Entering command mode (+++) and reading settings…".into());
                self.sik_busy_until = t + 1.5;
                vec![]
            }
            Command::SikSave { local, remote } => {
                if self.sik.local.is_none() {
                    return Some(toast(ToastLevel::Warning, "Load settings first"));
                }
                self.sik.local = Some(local.clone());
                if let (Some(r), true) = (remote, self.sik.remote.is_some()) {
                    self.sik.remote = Some(r.clone());
                }
                toast(
                    ToastLevel::Success,
                    "Radio settings written (AT&W) and radios rebooted (ATZ)",
                )
            }
            Command::SikResetDefaults => {
                if self.sik.local.is_some() {
                    self.sik.local = Some(sik_defaults(false));
                    self.sik.remote = Some(sik_defaults(true));
                }
                toast(ToastLevel::Info, "Radio defaults restored (AT&F)")
            }
            Command::SikUploadFirmware(path) => {
                self.sik_upload_t0 = Some(t);
                self.sik.busy = Some(format!("Uploading {path}…"));
                vec![]
            }
            Command::CanStartBus(bus) => {
                self.can.session = self.can.session.wrapping_add(1);
                self.can.node_params = None;
                self.can.active_bus = Some(*bus);
                self.can.busy = Some(format!("Starting MAVCAN forwarding on bus {bus}…"));
                self.can_busy_until = t + 1.0;
                vec![]
            }
            Command::CanRefreshNodes => {
                if self.can.active_bus.is_none() {
                    return Some(toast(ToastLevel::Warning, "Start a CAN bus first"));
                }
                self.can.busy = Some("Requesting GetNodeInfo…".into());
                self.can_busy_until = t + 0.8;
                vec![]
            }
            Command::CanRestartNode(id) => {
                if let Some(n) = self.can.nodes.iter_mut().find(|n| n.id == *id) {
                    n.uptime_s = 0;
                    n.mode = CanNodeMode::Initialization;
                }
                toast(
                    ToastLevel::Info,
                    &format!("Restart requested for node {id}"),
                )
            }
            Command::CanReadNodeParams(id) => {
                let name = self
                    .can
                    .nodes
                    .iter()
                    .find(|n| n.id == *id)
                    .map(|n| n.name.clone())
                    .unwrap_or_default();
                let params = if name.contains("gps") {
                    vec![
                        ("GPS_TYPE".into(), 1.0),
                        ("GPS_RATE_MS".into(), 200.0),
                        ("MB_CAN_PORT".into(), 0.0),
                        ("CAN_NODE".into(), *id as f64),
                    ]
                } else if name.contains("esc") {
                    vec![
                        ("ESC_INDEX".into(), (*id as f64) - 20.0),
                        ("POLES".into(), 14.0),
                        ("DIR".into(), 0.0),
                        ("CAN_NODE".into(), *id as f64),
                    ]
                } else {
                    vec![
                        ("CAN_NODE".into(), *id as f64),
                        ("CAN_BAUDRATE".into(), 1_000_000.0),
                    ]
                };
                self.can.node_params = Some((*id, params));
                vec![]
            }
            Command::CanSetNodeParam { node, name, value } => {
                if let Some((id, ps)) = self.can.node_params.as_mut() {
                    if id == node {
                        for p in ps.iter_mut().filter(|p| &p.0 == name) {
                            p.1 = *value;
                        }
                    }
                }
                toast(
                    ToastLevel::Success,
                    &format!("Node {node}: {name} = {value} saved"),
                )
            }
            Command::CanSaveNodeParams(node) | Command::CanEraseNodeParams(node) => {
                let what = if matches!(cmd, Command::CanSaveNodeParams(_)) {
                    "saved"
                } else {
                    "erased"
                };
                toast(
                    ToastLevel::Success,
                    &format!("Node {node} parameters {what}"),
                )
            }
            Command::CanUpdateFirmware { node, .. } => {
                self.can_update_t0 = Some((*node, t));
                if let Some(n) = self.can.nodes.iter_mut().find(|n| n.id == *node) {
                    n.mode = CanNodeMode::SoftwareUpdate;
                }
                vec![]
            }
            Command::TrackerConnect(kind) => {
                self.tracker.link = kind.describe();
                self.tracker_connect_at = Some(t + 1.0);
                vec![]
            }
            Command::TrackerDisconnect => {
                self.tracker.connected = false;
                self.tracker_connect_at = None;
                toast(ToastLevel::Info, "Tracker disconnected")
            }
            Command::TrackerSetMode(m) => {
                if !self.tracker.connected {
                    return Some(toast(ToastLevel::Warning, "Tracker not connected"));
                }
                self.tracker.mode = m.clone();
                if m != "ServoTest" {
                    self.tracker_servo_test = None;
                }
                vec![]
            }
            Command::TrackerSetHomeHere => {
                self.tracker.lat = home.lat;
                self.tracker.lon = home.lon;
                self.tracker.alt_m = home.alt;
                toast(ToastLevel::Info, "Tracker home set to vehicle home")
            }
            Command::TrackerServoTest { yaw_pwm, pitch_pwm } => {
                self.tracker.mode = "ServoTest".into();
                self.tracker_servo_test = Some((*yaw_pwm, *pitch_pwm));
                vec![]
            }
            Command::TrackerSetParam { name, value } => {
                for p in self.tracker.params.iter_mut().filter(|p| &p.0 == name) {
                    p.1 = *value;
                }
                toast(ToastLevel::Success, &format!("Tracker {name} = {value}"))
            }
            _ => return None,
        })
    }

    pub fn tick(
        &mut self,
        t: f64,
        dt: f64,
        vehicle: (f64, f64, f64),
        home: GeoPoint,
        events: &mut Vec<BackendEvent>,
    ) {
        // joystick: animated sticks while a device is selected
        if self.joystick.selected.is_some() {
            let n = self
                .joystick
                .devices
                .iter()
                .find(|d| Some(d.id) == self.joystick.selected)
                .map(|d| (d.axes as usize, d.buttons as usize))
                .unwrap_or((4, 8));
            self.joystick.axes = (0..n.0)
                .map(|i| (0.6 * ((t * (0.3 + 0.1 * i as f64)).sin())) as f32)
                .collect();
            self.joystick.buttons = (0..n.1)
                .map(|i| ((t * 0.7) as usize + i) % 9 == 0)
                .collect();
            for (i, m) in self.joystick.mapping.channels.iter().enumerate() {
                self.joystick.output_pwm[i] =
                    match m.axis.and_then(|a| self.joystick.axes.get(a as usize)) {
                        Some(raw) => axis_to_pwm(*raw, m),
                        None => 1500,
                    };
            }
        } else {
            self.joystick.axes.clear();
            self.joystick.buttons.clear();
        }
        // SiK
        if self.sik.busy.is_some() && self.sik_upload_t0.is_none() && t >= self.sik_busy_until {
            self.sik.busy = None;
            self.sik.local = Some(sik_defaults(false));
            self.sik.remote = Some(sik_defaults(true));
            events.push(BackendEvent::Toast {
                level: ToastLevel::Success,
                text: "Loaded local and remote radio settings".into(),
            });
        }
        if let Some(t0) = self.sik_upload_t0 {
            let f = ((t - t0) / 6.0) as f32;
            if f >= 1.0 {
                self.sik_upload_t0 = None;
                self.sik.upload_progress = None;
                self.sik.busy = None;
                events.push(BackendEvent::Toast {
                    level: ToastLevel::Success,
                    text: "SiK firmware uploaded".into(),
                });
            } else {
                self.sik.upload_progress = Some(f);
            }
        }
        if self.sik.local.is_some() {
            let w = (t * 0.4).sin();
            self.sik.rssi = Some(SikRssi {
                local_rssi: (180.0 + 20.0 * w) as u8,
                remote_rssi: (172.0 - 15.0 * w) as u8,
                local_noise: 40,
                remote_noise: 44,
                rx_errors: (t / 30.0) as u16,
                fixed: (t / 45.0) as u16,
                tx_buffer_pct: 100,
            });
        }
        // DroneCAN
        if self.can.busy.is_some() && t >= self.can_busy_until {
            self.can.busy = None;
            if self.can.nodes.is_empty() {
                self.can.nodes = vec![
                    CanNode {
                        id: 10,
                        name: "org.ardupilot.ap_periph_gps".into(),
                        sw_version: "1.6.0 (a1b2c3)".into(),
                        hw_version: "Here3+ 3.0".into(),
                        ..Default::default()
                    },
                    CanNode {
                        id: 21,
                        name: "com.vertiq.esc".into(),
                        sw_version: "2.4.1".into(),
                        hw_version: "IQ 2306".into(),
                        ..Default::default()
                    },
                    CanNode {
                        id: 22,
                        name: "com.vertiq.esc".into(),
                        sw_version: "2.4.1".into(),
                        hw_version: "IQ 2306".into(),
                        ..Default::default()
                    },
                    CanNode {
                        id: 30,
                        name: "org.ardupilot.ap_periph_rangefinder".into(),
                        sw_version: "1.5.2".into(),
                        hw_version: "Matek L431".into(),
                        health: CanNodeHealth::Warning,
                        vendor_status: 3,
                        ..Default::default()
                    },
                    CanNode {
                        id: 125,
                        name: "org.ardupilot.CubeOrange (flight controller)".into(),
                        sw_version: "4.6.2".into(),
                        hw_version: "CubeOrange".into(),
                        ..Default::default()
                    },
                ];
            }
        }
        for n in self.can.nodes.iter_mut() {
            n.uptime_s =
                n.uptime_s
                    .saturating_add(if dt > 0.0 && (t.fract() < dt) { 1 } else { 0 });
            if n.mode == CanNodeMode::Initialization && n.uptime_s > 2 {
                n.mode = CanNodeMode::Operational;
            }
        }
        if let Some((node, t0)) = self.can_update_t0 {
            let f = ((t - t0) / 5.0) as f32;
            if f >= 1.0 {
                self.can_update_t0 = None;
                self.can.update_progress = None;
                if let Some(n) = self.can.nodes.iter_mut().find(|n| n.id == node) {
                    n.mode = CanNodeMode::Initialization;
                    n.uptime_s = 0;
                    n.sw_version =
                        format!("{} (updated)", n.sw_version.split(' ').next().unwrap_or(""));
                }
                events.push(BackendEvent::Toast {
                    level: ToastLevel::Success,
                    text: format!("Node {node} firmware updated"),
                });
            } else {
                self.can.update_progress = Some((node, f));
            }
        }
        // ADS-B: three aircraft; one crossing close to the vehicle
        let (vlat, vlon, valt) = vehicle;
        let traffic = [
            (0xA1B2C3u32, "QFA401", 1200.0, 1800.0, 0.004, 70.0f64, 3.0),
            (0x7C4D21, "VH-ZXP", 400.0, 600.0, 0.012, 45.0, 0.0),
            (0x7C1234, "RESCUE1", 150.0, 250.0, 0.02, 25.0, 0.0),
        ];
        self.adsb = traffic
            .iter()
            .enumerate()
            .map(|(i, (icao, cs, radius, alt_agl, rate, speed, vs))| {
                let a = t * rate + i as f64 * 2.1;
                let (lat, lon) =
                    geo::from_offset_ne(home.lat, home.lon, radius * a.cos(), radius * a.sin());
                let heading = (a.to_degrees() + 90.0).rem_euclid(360.0);
                let alt = home.alt + alt_agl;
                let d = geo::haversine_m(vlat, vlon, lat, lon);
                let dz = (alt - valt).abs();
                let threat = if d < 600.0 && dz < 150.0 {
                    ThreatLevel::High
                } else if d < 1500.0 && dz < 300.0 {
                    ThreatLevel::Low
                } else {
                    ThreatLevel::None
                };
                AdsbTarget {
                    icao: *icao,
                    callsign: (*cs).into(),
                    lat,
                    lon,
                    alt_m: alt,
                    heading_deg: heading as f32,
                    speed_mps: *speed as f32,
                    vert_speed_mps: *vs as f32,
                    squawk: [1200, 7000, 1277][i],
                    emitter: ["Large", "Light", "Rotorcraft"][i].into(),
                    threat,
                    age_s: ((t * 3.0 + i as f64).fract()) as f32,
                }
            })
            .collect();
        // antenna tracker
        if let Some(at) = self.tracker_connect_at {
            if t >= at {
                self.tracker_connect_at = None;
                self.tracker.connected = true;
                self.tracker.mode = "Auto".into();
                if self.tracker.lat == 0.0 {
                    self.tracker.lat = home.lat;
                    self.tracker.lon = home.lon;
                    self.tracker.alt_m = home.alt;
                }
                self.tracker.params = vec![
                    ("YAW_RANGE".into(), 360.0),
                    ("PITCH_MIN".into(), -10.0),
                    ("PITCH_MAX".into(), 90.0),
                    ("SERVO_YAW_TYPE".into(), 0.0),
                    ("SERVO_PITCH_TYPE".into(), 0.0),
                    ("YAW2SRV_P".into(), 0.2),
                    ("PITCH2SRV_P".into(), 0.2),
                    ("ALT_SOURCE".into(), 0.0),
                    ("DISTANCE_MIN".into(), 5.0),
                ];
                events.push(BackendEvent::Toast {
                    level: ToastLevel::Success,
                    text: format!("Antenna tracker connected ({})", self.tracker.link),
                });
            }
        }
        if self.tracker.connected {
            let tr = &mut self.tracker;
            let bearing = geo::bearing_deg(tr.lat, tr.lon, vlat, vlon) as f32;
            let dist = geo::haversine_m(tr.lat, tr.lon, vlat, vlon).max(1.0);
            let elev = ((valt - tr.alt_m) / dist).atan().to_degrees() as f32;
            let (ty, tp) = match tr.mode.as_str() {
                "Auto" => (bearing, elev),
                "Scan" => (((t * 20.0) % 360.0) as f32, 10.0),
                "Stop" => (tr.yaw_deg, tr.pitch_deg),
                "ServoTest" => match self.tracker_servo_test {
                    Some((y, p)) => (
                        (y as f32 - 1500.0) / 500.0 * 180.0,
                        (p as f32 - 1500.0) / 500.0 * 90.0,
                    ),
                    None => (tr.yaw_deg, tr.pitch_deg),
                },
                _ => (tr.yaw_deg, tr.pitch_deg),
            };
            tr.target_yaw_deg = ty.rem_euclid(360.0);
            tr.target_pitch_deg = tp;
            let k = (dt * 3.0).min(1.0) as f32;
            let dy = crate::units::wrap_180((tr.target_yaw_deg - tr.yaw_deg) as f64) as f32;
            tr.yaw_deg = (tr.yaw_deg + dy * k).rem_euclid(360.0);
            tr.pitch_deg += (tr.target_pitch_deg - tr.pitch_deg) * k;
            tr.yaw_pwm =
                (1500.0 + crate::units::wrap_180(tr.yaw_deg as f64) as f32 / 180.0 * 500.0) as u16;
            tr.pitch_pwm = (1500.0 + tr.pitch_deg / 90.0 * 500.0) as u16;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn axis_mapping() {
        let m = JoyAxisMap {
            axis: Some(0),
            reverse: false,
            expo: 0.0,
            deadzone: 0.1,
        };
        assert_eq!(axis_to_pwm(0.05, &m), 1500);
        assert_eq!(axis_to_pwm(1.0, &m), 1900);
        assert_eq!(axis_to_pwm(-1.0, &m), 1100);
        let r = JoyAxisMap { reverse: true, ..m };
        assert_eq!(axis_to_pwm(1.0, &r), 1100);
        let e = JoyAxisMap {
            expo: 1.0,
            deadzone: 0.0,
            ..m
        };
        assert!(axis_to_pwm(0.5, &e) < axis_to_pwm(0.5, &JoyAxisMap { deadzone: 0.0, ..m }));
    }

    #[test]
    fn peripherals_flow() {
        let home = GeoPoint {
            lat: -35.0,
            lon: 149.0,
            alt: 500.0,
        };
        let mut hw = DemoHw::new();
        let mut ev = Vec::new();
        assert!(hw.handle(&Command::Land, 0.0, home).is_none());
        hw.handle(&Command::JoystickEnable(true), 0.0, home);
        assert!(!hw.joystick.enabled, "needs a device");
        hw.handle(&Command::JoystickSelect(Some(0)), 0.0, home);
        hw.handle(&Command::JoystickEnable(true), 0.0, home);
        hw.handle(&Command::SikLoad, 0.0, home);
        hw.handle(&Command::CanStartBus(1), 0.0, home);
        hw.handle(
            &Command::TrackerConnect(ConnectionKind::Udp { port: 14551 }),
            0.0,
            home,
        );
        let mut t = 0.0;
        while t < 3.0 {
            t += 0.1;
            hw.tick(
                t,
                0.1,
                (home.lat + 0.001, home.lon, home.alt + 50.0),
                home,
                &mut ev,
            );
        }
        assert!(hw.joystick.enabled && !hw.joystick.axes.is_empty());
        assert!(hw.sik.local.is_some() && hw.sik.rssi.is_some());
        assert_eq!(hw.can.nodes.len(), 5);
        assert!(hw.tracker.connected);
        assert_eq!(hw.adsb.len(), 3);
        // tracker points roughly north at the vehicle
        assert!(
            crate::units::wrap_180(hw.tracker.yaw_deg as f64).abs() < 20.0,
            "{}",
            hw.tracker.yaw_deg
        );
        hw.handle(&Command::CanReadNodeParams(10), t, home);
        assert!(hw.can.node_params.is_some());
        hw.handle(
            &Command::CanUpdateFirmware {
                session: hw.can.session,
                node: 21,
                path: "x.bin".into(),
            },
            t,
            home,
        );
        for _ in 0..60 {
            t += 0.1;
            hw.tick(t, 0.1, (home.lat, home.lon, home.alt), home, &mut ev);
        }
        assert!(hw.can.update_progress.is_none());
        assert!(ev.iter().any(
            |e| matches!(e, BackendEvent::Toast { text, .. } if text.contains("firmware updated"))
        ));
    }
}
