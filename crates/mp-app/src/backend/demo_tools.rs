//! Demo tools: MAVLink inspector, Follow-Me, swarm, geotag, Quick derived values, terrain server.

use super::*;
use crate::geo;

/// What the tools need from the demo vehicle each step.
#[derive(Debug, Clone, Default)]
pub(super) struct ToolsCtx {
    pub connected: bool,
    pub sysid: u8,
    pub vtype: VehicleType,
    pub lat: f64,
    pub lon: f64,
    pub alt_rel: f64,
    pub home: GeoPoint,
    pub heading_deg: f64,
    pub roll_deg: f64,
    pub pitch_deg: f64,
    pub groundspeed: f64,
    pub armed: bool,
    pub mode: String,
    pub voltage: f32,
    pub current_a: f32,
    pub mah_used: f32,
    pub capacity_mah: f32,
    pub remaining_pct: f32,
    pub wp_dist: f32,
    pub time_in_air: f32,
}

/// (msgid, name, rate Hz, from compid) streams the demo vehicle sends.
const STREAMS: [(u32, &str, f32, u8); 12] = [
    (0, "HEARTBEAT", 1.0, 1),
    (1, "SYS_STATUS", 2.0, 1),
    (24, "GPS_RAW_INT", 5.0, 1),
    (30, "ATTITUDE", 10.0, 1),
    (33, "GLOBAL_POSITION_INT", 5.0, 1),
    (42, "MISSION_CURRENT", 2.0, 1),
    (62, "NAV_CONTROLLER_OUTPUT", 2.0, 1),
    (65, "RC_CHANNELS", 4.0, 1),
    (74, "VFR_HUD", 4.0, 1),
    (147, "BATTERY_STATUS", 1.0, 1),
    (193, "EKF_STATUS_REPORT", 1.0, 1),
    (0, "HEARTBEAT", 1.0, 154), // gimbal
];

pub(super) struct DemoTools {
    pub inspector: InspectorStatus,
    inspector_t0: Option<f64>,
    inspector_next: f64,
    pub follow_me: FollowMeStatus,
    follow_t0: f64,
    pub swarm: SwarmStatus,
    swarm_armed: bool,
    swarm_mode: String,
    swarm_alt: f32,
    pub geotag: GeotagStatus,
    geotag_ready_at: Option<f64>,
    pub quick: QuickDerived,
    last_pos: Option<(f64, f64)>,
    pub terrain: TerrainServerStatus,
    terrain_next: f64,
    pub camera: CameraStatus,
    pub nmea_out: NmeaOutStatus,
}

impl DemoTools {
    pub fn new() -> Self {
        DemoTools {
            inspector: InspectorStatus::default(),
            inspector_t0: None,
            inspector_next: 0.0,
            follow_me: FollowMeStatus::default(),
            follow_t0: 0.0,
            swarm: SwarmStatus {
                spacing_m: 10.0,
                ..Default::default()
            },
            swarm_armed: false,
            swarm_mode: "Loiter".into(),
            swarm_alt: 0.0,
            geotag: GeotagStatus::default(),
            geotag_ready_at: None,
            quick: QuickDerived::default(),
            last_pos: None,
            terrain: TerrainServerStatus {
                enabled: true,
                source: "SRTM1 (demo cache)".into(),
                ..Default::default()
            },
            terrain_next: 0.0,
            camera: CameraStatus::default(),
            nmea_out: NmeaOutStatus::default(),
        }
    }

    /// Handle a tools command; None = not a tools command.
    pub fn handle(&mut self, cmd: &Command, t: f64, connected: bool) -> Option<Vec<BackendEvent>> {
        let toast = |level, text: String| vec![BackendEvent::Toast { level, text }];
        let result = |what: &str, ok: bool, text: String| {
            vec![BackendEvent::CommandResult {
                what: what.into(),
                ok,
                text,
            }]
        };
        Some(match cmd {
            Command::InspectorPause(p) => {
                self.inspector.paused = *p;
                vec![]
            }
            Command::InspectorClear => {
                self.inspector.entries.clear();
                self.inspector_t0 = Some(t);
                vec![]
            }
            Command::FollowMeStart(cfg) => {
                let bad = match &cfg.source {
                    NmeaSource::Serial { port, baud } => port.trim().is_empty() || *baud == 0,
                    NmeaSource::Udp { port } => *port == 0,
                };
                if bad {
                    self.follow_me.error =
                        Some("Choose an NMEA source (serial port + baud, or UDP port)".into());
                    return Some(result("Follow-Me", false, "no NMEA source".into()));
                }
                if !connected {
                    self.follow_me.error = Some("Not connected to a vehicle".into());
                    return Some(result("Follow-Me", false, "not connected".into()));
                }
                self.follow_me = FollowMeStatus {
                    active: true,
                    config: cfg.clone(),
                    ..Default::default()
                };
                self.follow_t0 = t;
                result(
                    "Follow-Me",
                    true,
                    format!("Following GCS from {}", cfg.source.describe()),
                )
            }
            Command::FollowMeStop => {
                self.follow_me.active = false;
                toast(ToastLevel::Info, "Follow-Me stopped".into())
            }
            Command::SwarmSetLeader(id) => {
                if self.swarm.vehicles.iter().any(|v| v.sysid == *id) {
                    self.swarm.leader = Some(*id);
                    toast(ToastLevel::Info, format!("Swarm leader: sysid {id}"))
                } else {
                    toast(ToastLevel::Warning, format!("No vehicle with sysid {id}"))
                }
            }
            Command::SwarmSetFormation {
                formation,
                spacing_m,
            } => {
                self.swarm.formation = *formation;
                self.swarm.spacing_m = spacing_m.clamp(2.0, 200.0);
                vec![]
            }
            Command::SwarmFollow(on) => {
                if *on && self.swarm.leader.is_none() {
                    return Some(toast(ToastLevel::Warning, "Pick a leader first".into()));
                }
                self.swarm.following = *on;
                toast(
                    ToastLevel::Info,
                    if *on {
                        "Followers holding formation".into()
                    } else {
                        "Formation hold stopped".into()
                    },
                )
            }
            Command::SwarmArmAll(arm) => {
                self.swarm_armed = *arm;
                if !*arm {
                    self.swarm_alt = 0.0;
                }
                result(
                    if *arm { "Arm all" } else { "Disarm all" },
                    true,
                    format!("{} vehicles", self.swarm.vehicles.len()),
                )
            }
            Command::SwarmSetModeAll(m) => {
                self.swarm_mode = m.clone();
                result("Mode all", true, m.clone())
            }
            Command::SwarmTakeoffAll(alt) => {
                if !self.swarm_armed {
                    return Some(result("Takeoff all", false, "arm the swarm first".into()));
                }
                self.swarm_mode = "Guided".into();
                self.swarm_alt = alt.max(1.0);
                result("Takeoff all", true, format!("{:.0} m", alt))
            }
            Command::GeotagLoad { log, folder } => {
                self.geotag = GeotagStatus {
                    log: Some(log.clone()),
                    folder: Some(folder.clone()),
                    busy: true,
                    mode: self.geotag.mode,
                    ..Default::default()
                };
                self.geotag_ready_at = Some(t + 0.5);
                vec![]
            }
            Command::GeotagEstimateOffset => {
                if self.geotag.photos == 0 {
                    return Some(toast(
                        ToastLevel::Warning,
                        "Load a log and photo folder first".into(),
                    ));
                }
                self.geotag.estimated_offset_s = Some(DEMO_CAMERA_OFFSET);
                self.geotag.offset_s = DEMO_CAMERA_OFFSET;
                self.rematch();
                toast(
                    ToastLevel::Info,
                    format!("Estimated camera clock offset {DEMO_CAMERA_OFFSET:+.1} s"),
                )
            }
            Command::GeotagSetOffset(o) => {
                self.geotag.offset_s = *o;
                self.rematch();
                vec![]
            }
            Command::GeotagSetMode(m) => {
                self.geotag.mode = *m;
                self.rematch();
                vec![]
            }
            Command::GeotagExport(path) => {
                let n = self.geotag.rows.iter().filter(|r| r.matched).count();
                if n == 0 {
                    return Some(toast(
                        ToastLevel::Warning,
                        "Nothing matched to export".into(),
                    ));
                }
                match std::fs::write(path, location_txt(&self.geotag.rows)) {
                    Ok(()) => {
                        self.geotag.exported = Some(path.clone());
                        toast(
                            ToastLevel::Success,
                            format!("Wrote {n} locations to {path}"),
                        )
                    }
                    Err(e) => toast(ToastLevel::Error, format!("Could not write {path}: {e}")),
                }
            }
            Command::TerrainServerEnable(on) => {
                self.terrain.enabled = *on;
                vec![]
            }
            Command::CameraSelect(_) => vec![],
            Command::CameraRefresh => {
                if !connected {
                    return Some(result("Camera", false, "not connected".into()));
                }
                self.camera.components = vec![100];
                self.camera.selected = Some(100);
                self.camera.recording_known = true;
                self.camera.cameras = vec![CameraDevice {
                    sysid: 1,
                    compid: 100,
                    vendor: "Demo".into(),
                    model: "Gimbal cam".into(),
                    firmware: "1.0.0".into(),
                    resolution: (1920, 1080),
                    can_capture_image: true,
                    can_capture_video: true,
                }];
                self.camera.streams = vec![CameraStream {
                    sysid: 1,
                    compid: 100,
                    stream_id: 1,
                    name: "Main".into(),
                    uri: "rtsp://192.168.144.25:8554/main.264".into(),
                    playback_url: Some("rtsp://192.168.144.25:8554/main.264".into()),
                    kind: "RTSP".into(),
                    encoding: "H264".into(),
                    resolution: (1920, 1080),
                    framerate: 30.0,
                    bitrate_bps: 4_000_000,
                    hfov_deg: 80,
                    running: true,
                    thermal: false,
                }];
                vec![]
            }
            Command::CameraCapture | Command::CameraTrigger => {
                self.camera.images_captured += 1;
                result(
                    "Camera capture",
                    connected,
                    if connected {
                        "image captured".into()
                    } else {
                        "not connected".into()
                    },
                )
            }
            Command::CameraRecord(on) => {
                self.camera.recording = *on && connected;
                vec![]
            }
            Command::NmeaOutStart(target) => {
                self.nmea_out = NmeaOutStatus {
                    active: true,
                    target: Some(target.clone()),
                    ..Default::default()
                };
                toast(
                    ToastLevel::Info,
                    format!("NMEA output to {}", target.describe()),
                )
            }
            Command::NmeaOutStop => {
                self.nmea_out.active = false;
                vec![]
            }
            _ => return None,
        })
    }

    /// Geotag: build the demo CAM events/photos and match them.
    fn rematch(&mut self) {
        let Some(_) = self.geotag.log else { return };
        let home = DEMO_GEOTAG_ORIGIN;
        let n_photos = 24;
        let cams = 22; // two photos have no CAM event (missed trigger)
        self.geotag.photos = n_photos;
        self.geotag.cam_events = cams;
        let off = self.geotag.offset_s;
        let err = (off - DEMO_CAMERA_OFFSET).abs();
        self.geotag.rows = (0..n_photos)
            .map(|i| {
                let photo_t = 120.0 + i as f64 * 2.0 - DEMO_CAMERA_OFFSET;
                let lane = (i / 8) as f64;
                let along = (i % 8) as f64 * 15.0;
                let along = if (i / 8) % 2 == 1 {
                    105.0 - along
                } else {
                    along
                };
                let (lat, lon) = geo::from_offset_ne(home.0, home.1, along, lane * 30.0);
                let matched = match self.geotag.mode {
                    GeotagMatch::Sequential => i < cams,
                    GeotagMatch::ByTime => err < 1.0 && i != 7 && i != 15,
                    GeotagMatch::ByTrack => err < 5.0,
                };
                GeotagRow {
                    file: format!("DSC{:05}.JPG", 1201 + i),
                    photo_time_s: photo_t,
                    matched,
                    lat: if matched { lat } else { 0.0 },
                    lon: if matched { lon } else { 0.0 },
                    alt_m: if matched { 584.0 + 60.0 } else { 0.0 },
                    yaw_deg: if (i / 8) % 2 == 1 { 180.0 } else { 0.0 },
                    pitch_deg: 0.0,
                    roll_deg: 0.0,
                }
            })
            .collect();
    }

    pub fn tick(&mut self, t: f64, dt: f64, c: &ToolsCtx, events: &mut Vec<BackendEvent>) {
        // geotag load finishes asynchronously
        if let Some(at) = self.geotag_ready_at {
            if t >= at {
                self.geotag_ready_at = None;
                self.geotag.busy = false;
                self.rematch();
                events.push(BackendEvent::Toast {
                    level: ToastLevel::Info,
                    text: format!(
                        "Geotag: {} photos, {} CAM events",
                        self.geotag.photos, self.geotag.cam_events
                    ),
                });
            }
        }

        // quick derived values
        if c.connected {
            if c.armed {
                if let Some((la, lo)) = self.last_pos {
                    let d = geo::haversine_m(la, lo, c.lat, c.lon);
                    if d < 100.0 {
                        self.quick.distance_travelled_m += d as f32;
                    }
                }
            }
            self.last_pos = Some((c.lat, c.lon));
            let (per_km, range, time) = QuickDerived::estimates(
                c.mah_used,
                self.quick.distance_travelled_m,
                c.capacity_mah,
                c.remaining_pct,
                c.current_a,
            );
            self.quick = QuickDerived {
                dist_to_home_m: geo::haversine_m(c.home.lat, c.home.lon, c.lat, c.lon) as f32,
                dist_to_wp_m: c.wp_dist,
                time_in_air_s: c.time_in_air,
                distance_travelled_m: self.quick.distance_travelled_m,
                mah_used: c.mah_used,
                mah_per_km: per_km,
                range_left_m: range,
                battery_time_left_s: time,
            };
        } else {
            self.last_pos = None;
        }

        self.tick_inspector(t, c);
        self.tick_follow(t, c);
        self.tick_swarm(t, dt, c);

        // terrain server: ArduPilot asks for a 4x4 grid block about every 2 s while flying
        if c.connected && self.terrain.enabled && t >= self.terrain_next {
            self.terrain_next = t + 2.0;
            self.terrain.requests_served += 1;
            self.terrain.blocks_sent += 14;
            self.terrain.checks += 1;
            if self.terrain.requests_served % 9 == 0 {
                self.terrain.requests_dropped += 1;
            }
            self.terrain.tiles_cached = 4;
            self.terrain.last_request = Some(GeoPoint {
                lat: c.lat,
                lon: c.lon,
                alt: 0.0,
            });
        }
    }

    fn tick_inspector(&mut self, t: f64, c: &ToolsCtx) {
        if !c.connected {
            self.inspector.entries.clear();
            self.inspector_t0 = None;
            return;
        }
        let t0 = *self.inspector_t0.get_or_insert(t);
        if self.inspector.paused || t < self.inspector_next {
            return;
        }
        self.inspector_next = t + 0.5;
        let up = (t - t0).max(0.0);
        let jitter = |i: usize| (1.0 + 0.04 * ((t * 1.3 + i as f64).sin())) as f32;
        let mut entries: Vec<InspectorEntry> = STREAMS
            .iter()
            .enumerate()
            .map(|(i, (id, name, rate, comp))| {
                let f = |n: &str, v: String| (n.to_owned(), v);
                let fields = match *name {
                    "HEARTBEAT" if *comp == 154 => vec![
                        f("type", "MAV_TYPE_GIMBAL".into()),
                        f("autopilot", "MAV_AUTOPILOT_INVALID".into()),
                        f("system_status", "MAV_STATE_ACTIVE".into()),
                    ],
                    "HEARTBEAT" => vec![
                        f("type", format!("{:?}", c.vtype)),
                        f("autopilot", "MAV_AUTOPILOT_ARDUPILOTMEGA".into()),
                        f("base_mode", if c.armed { "209" } else { "81" }.into()),
                        f("custom_mode", c.mode.clone()),
                        f("system_status", "MAV_STATE_ACTIVE".into()),
                    ],
                    "SYS_STATUS" => vec![
                        f("voltage_battery", format!("{:.0}", c.voltage * 1000.0)),
                        f("current_battery", format!("{:.0}", c.current_a * 100.0)),
                        f("battery_remaining", format!("{:.0}", c.remaining_pct)),
                        f("load", "312".into()),
                    ],
                    "GPS_RAW_INT" => vec![
                        f("fix_type", "6".into()),
                        f("lat", format!("{:.0}", c.lat * 1e7)),
                        f("lon", format!("{:.0}", c.lon * 1e7)),
                        f("satellites_visible", "17".into()),
                    ],
                    "ATTITUDE" => vec![
                        f("roll", format!("{:.4}", c.roll_deg.to_radians())),
                        f("pitch", format!("{:.4}", c.pitch_deg.to_radians())),
                        f("yaw", format!("{:.4}", c.heading_deg.to_radians())),
                    ],
                    "GLOBAL_POSITION_INT" => vec![
                        f("lat", format!("{:.0}", c.lat * 1e7)),
                        f("lon", format!("{:.0}", c.lon * 1e7)),
                        f("relative_alt", format!("{:.0}", c.alt_rel * 1000.0)),
                        f("hdg", format!("{:.0}", c.heading_deg * 100.0)),
                    ],
                    "VFR_HUD" => vec![
                        f("groundspeed", format!("{:.2}", c.groundspeed)),
                        f("alt", format!("{:.2}", c.alt_rel + c.home.alt)),
                        f("heading", format!("{:.0}", c.heading_deg)),
                    ],
                    "BATTERY_STATUS" => vec![
                        f("current_consumed", format!("{:.0}", c.mah_used)),
                        f("battery_remaining", format!("{:.0}", c.remaining_pct)),
                    ],
                    "NAV_CONTROLLER_OUTPUT" => vec![f("wp_dist", format!("{:.0}", c.wp_dist))],
                    _ => vec![f("…", "".into())],
                };
                InspectorEntry {
                    sysid: c.sysid,
                    compid: *comp,
                    msgid: *id,
                    name: (*name).into(),
                    count: (up * *rate as f64) as u64 + 1,
                    rate_hz: rate * jitter(i),
                    fields,
                }
            })
            .collect();
        entries.push(InspectorEntry {
            sysid: 255,
            compid: 190,
            msgid: 0,
            name: "HEARTBEAT".into(),
            count: up as u64 + 1,
            rate_hz: 1.0,
            fields: vec![("type".into(), "MAV_TYPE_GCS".into())],
        });
        self.inspector.entries = entries;
    }

    fn tick_follow(&mut self, t: f64, c: &ToolsCtx) {
        if !self.follow_me.active {
            return;
        }
        if !c.connected {
            self.follow_me.active = false;
            self.follow_me.error = Some("Link lost".into());
            return;
        }
        // the GCS walks a slow 40 m circle near home
        let a = (t - self.follow_t0) * 0.05;
        let (glat, glon) =
            geo::from_offset_ne(c.home.lat, c.home.lon, 40.0 * a.cos(), 40.0 * a.sin());
        self.follow_me.gcs = Some(GeoPoint {
            lat: glat,
            lon: glon,
            alt: c.home.alt,
        });
        let cfg = &self.follow_me.config;
        let (tlat, tlon) =
            geo::from_offset_ne(glat, glon, cfg.offset_n_m as f64, cfg.offset_e_m as f64);
        self.follow_me.target = Some(GeoPoint {
            lat: tlat,
            lon: tlon,
            alt: cfg.alt_m as f64,
        });
        let el = (t - self.follow_t0).max(0.0);
        self.follow_me.sentences = (el * 2.0) as u64; // GGA+RMC at 1 Hz
        self.follow_me.targets_sent = (el * cfg.rate_hz.clamp(0.2, 10.0) as f64) as u64;
        self.follow_me.error = None;
    }

    fn tick_swarm(&mut self, t: f64, dt: f64, c: &ToolsCtx) {
        if !c.connected {
            self.swarm.vehicles.clear();
            self.swarm.leader = None;
            self.swarm.following = false;
            return;
        }
        let ids = [
            c.sysid,
            c.sysid.wrapping_add(1),
            c.sysid.wrapping_add(2),
            c.sysid.wrapping_add(3),
        ];
        if self.swarm.vehicles.len() != ids.len() {
            self.swarm.vehicles = ids
                .iter()
                .enumerate()
                .map(|(i, id)| {
                    let (lat, lon) =
                        geo::from_offset_ne(c.home.lat, c.home.lon, -5.0, 6.0 * i as f64);
                    SwarmVehicle {
                        sysid: *id,
                        vehicle_type: c.vtype,
                        lat,
                        lon,
                        battery_pct: 100.0 - 3.0 * i as f32,
                        gps_ok: true,
                        mode: "Loiter".into(),
                        ..Default::default()
                    }
                })
                .collect();
            self.swarm.leader.get_or_insert(c.sysid);
        }
        let leader = self.swarm.leader.unwrap_or(c.sysid);
        // the demo's main vehicle is sysid c.sysid; it may or may not be the leader
        let lead_pos = if leader == c.sysid {
            (c.lat, c.lon, c.alt_rel as f32, c.heading_deg)
        } else {
            self.swarm
                .vehicles
                .iter()
                .find(|v| v.sysid == leader)
                .map(|v| (v.lat, v.lon, v.alt_m, v.heading_deg as f64))
                .unwrap_or((c.lat, c.lon, c.alt_rel as f32, c.heading_deg))
        };
        let followers: Vec<u8> = ids.iter().copied().filter(|i| *i != leader).collect();
        let offsets = self
            .swarm
            .formation
            .offsets(followers.len(), self.swarm.spacing_m);
        let following = self.swarm.following;
        for v in self.swarm.vehicles.iter_mut() {
            if v.sysid == c.sysid {
                v.lat = c.lat;
                v.lon = c.lon;
                v.alt_m = c.alt_rel as f32;
                v.heading_deg = c.heading_deg as f32;
                v.armed = c.armed;
                v.mode = c.mode.clone();
                v.battery_pct = c.remaining_pct;
            } else {
                v.armed = self.swarm_armed;
                v.mode = self.swarm_mode.clone();
                v.battery_pct =
                    (v.battery_pct - if v.armed { (dt * 0.02) as f32 } else { 0.0 }).max(0.0);
                if !following && v.alt_m < self.swarm_alt {
                    v.alt_m = (v.alt_m + (dt * 2.0) as f32).min(self.swarm_alt);
                } else if !v.armed {
                    v.alt_m = (v.alt_m - (dt * 2.0) as f32).max(0.0);
                }
            }
            v.slot_error_m = None;
            if let Some(k) = followers.iter().position(|f| *f == v.sysid) {
                let o = offsets[k];
                let h = lead_pos.3.to_radians();
                let n = o[0] as f64 * h.cos() - o[1] as f64 * h.sin();
                let e = o[0] as f64 * h.sin() + o[1] as f64 * h.cos();
                let (slat, slon) = geo::from_offset_ne(lead_pos.0, lead_pos.1, n, e);
                if following && v.sysid != c.sysid {
                    // move toward the slot at up to 8 m/s
                    let (dn, de) = geo::offset_ne(v.lat, v.lon, slat, slon);
                    let d = (dn * dn + de * de).sqrt();
                    let step = (8.0 * dt).min(d);
                    if d > 0.01 {
                        let (la, lo) =
                            geo::from_offset_ne(v.lat, v.lon, dn / d * step, de / d * step);
                        v.lat = la;
                        v.lon = lo;
                    }
                    v.alt_m += (lead_pos.2 - o[2] - v.alt_m) * (dt as f32).min(1.0);
                    v.heading_deg = lead_pos.3 as f32;
                }
                v.slot_error_m = Some(
                    geo::haversine_m(v.lat, v.lon, slat, slon) as f32
                        + (v.alt_m - (lead_pos.2 - o[2])).abs(),
                );
            }
        }
        let _ = t;
    }
}

/// Demo camera clock error (s) the offset estimate should find.
const DEMO_CAMERA_OFFSET: f64 = -2.4;
const DEMO_GEOTAG_ORIGIN: (f64, f64) = (-35.3632, 149.1652);

#[cfg(test)]
mod tests {
    use super::*;

    fn ctx() -> ToolsCtx {
        ToolsCtx {
            connected: true,
            sysid: 1,
            lat: -35.3632,
            lon: 149.1652,
            alt_rel: 30.0,
            home: GeoPoint {
                lat: -35.3632,
                lon: 149.1652,
                alt: 584.0,
            },
            armed: true,
            mode: "Auto".into(),
            voltage: 15.9,
            current_a: 18.0,
            mah_used: 900.0,
            capacity_mah: 5200.0,
            remaining_pct: 80.0,
            ..Default::default()
        }
    }

    #[test]
    fn inspector_and_terrain_populate() {
        let mut d = DemoTools::new();
        let mut ev = vec![];
        let c = ctx();
        for i in 0..50 {
            d.tick(i as f64 * 0.1, 0.1, &c, &mut ev);
        }
        assert!(d.inspector.entries.len() >= 12);
        let att = d.inspector.filtered("attitude");
        assert_eq!(att.len(), 1);
        assert!(att[0].rate_hz > 9.0 && att[0].count > 1);
        assert_eq!(d.inspector.filtered("1/154").len(), 1);
        assert!(d.terrain.requests_served >= 2);
        d.handle(&Command::InspectorPause(true), 5.0, true);
        let before = d.inspector.entries.clone();
        d.tick(9.0, 0.1, &c, &mut ev);
        assert_eq!(before, d.inspector.entries);
    }

    #[test]
    fn follow_me_requires_source_and_runs() {
        let mut d = DemoTools::new();
        let ev = d
            .handle(
                &Command::FollowMeStart(FollowMeConfig::default()),
                0.0,
                true,
            )
            .unwrap_or_default();
        assert!(matches!(
            ev.first(),
            Some(BackendEvent::CommandResult { ok: false, .. })
        ));
        assert!(!d.follow_me.active);
        let cfg = FollowMeConfig {
            source: NmeaSource::Udp { port: 10110 },
            offset_n_m: 5.0,
            ..Default::default()
        };
        d.handle(&Command::FollowMeStart(cfg), 0.0, true);
        let mut ev = vec![];
        for i in 0..40 {
            d.tick(i as f64 * 0.25, 0.25, &ctx(), &mut ev);
        }
        assert!(d.follow_me.active && d.follow_me.targets_sent > 10);
        let (g, tg) = (
            d.follow_me.gcs.unwrap_or_default(),
            d.follow_me.target.unwrap_or_default(),
        );
        let (dn, _) = geo::offset_ne(g.lat, g.lon, tg.lat, tg.lon);
        assert!((dn - 5.0).abs() < 0.5);
        d.handle(&Command::FollowMeStop, 10.0, true);
        assert!(!d.follow_me.active);
    }

    #[test]
    fn swarm_formation_converges() {
        let mut d = DemoTools::new();
        let mut ev = vec![];
        let c = ctx();
        d.tick(0.0, 0.1, &c, &mut ev);
        assert_eq!(d.swarm.vehicles.len(), 4);
        d.handle(
            &Command::SwarmSetFormation {
                formation: Formation::Vee,
                spacing_m: 12.0,
            },
            0.0,
            true,
        );
        d.handle(&Command::SwarmArmAll(true), 0.0, true);
        d.handle(&Command::SwarmFollow(true), 0.0, true);
        for i in 1..400 {
            d.tick(i as f64 * 0.1, 0.1, &c, &mut ev);
        }
        for v in d.swarm.vehicles.iter().filter(|v| v.sysid != 1) {
            assert!(v.slot_error_m.unwrap_or(99.0) < 1.0, "{v:?}");
            assert!(v.armed);
        }
        let off = Formation::Ring.offsets(3, 10.0);
        assert!(
            off.iter()
                .all(|o| ((o[0] * o[0] + o[1] * o[1]).sqrt() - 10.0).abs() < 1e-3)
        );
        assert_eq!(Formation::Column.offsets(2, 5.0)[1], [-10.0, 0.0, 0.0]);
    }

    #[test]
    fn geotag_flow_and_export() {
        let mut d = DemoTools::new();
        let mut ev = vec![];
        d.handle(
            &Command::GeotagLoad {
                log: "a.bin".into(),
                folder: "/photos".into(),
            },
            0.0,
            false,
        );
        d.tick(1.0, 0.1, &ToolsCtx::default(), &mut ev);
        assert_eq!(d.geotag.photos, 24);
        assert_eq!(d.geotag.rows.iter().filter(|r| r.matched).count(), 22);
        d.handle(&Command::GeotagSetMode(GeotagMatch::ByTime), 1.0, false);
        assert_eq!(
            d.geotag.rows.iter().filter(|r| r.matched).count(),
            0,
            "offset not estimated yet"
        );
        d.handle(&Command::GeotagEstimateOffset, 1.0, false);
        assert_eq!(d.geotag.estimated_offset_s, Some(DEMO_CAMERA_OFFSET));
        assert_eq!(d.geotag.rows.iter().filter(|r| r.matched).count(), 22);
        let path = std::env::temp_dir().join(format!("mprs-location-{}.txt", std::process::id()));
        d.handle(
            &Command::GeotagExport(path.display().to_string()),
            1.0,
            false,
        );
        let txt = std::fs::read_to_string(&path).unwrap_or_default();
        let _ = std::fs::remove_file(&path);
        assert_eq!(txt.lines().count(), 23);
        assert!(
            txt.lines()
                .nth(1)
                .is_some_and(|l| l.starts_with("DSC01201.JPG -35.36"))
        );
    }

    #[test]
    fn quick_estimates() {
        let (pk, range, time) = QuickDerived::estimates(500.0, 2000.0, 5000.0, 50.0, 10.0);
        assert_eq!(pk, Some(250.0));
        assert_eq!(range, Some(10_000.0));
        assert!((time.unwrap_or(0.0) - 900.0).abs() < 1e-3);
        assert_eq!(
            QuickDerived::estimates(0.0, 10.0, 5000.0, 50.0, 0.0),
            (None, None, None)
        );
    }
}
