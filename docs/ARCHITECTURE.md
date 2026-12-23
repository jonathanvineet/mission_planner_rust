# Mission Planner RS — Architecture & Crate Contracts

A ground control station for ArduPilot (Copter, Plane, Rover, Sub, Heli, QuadPlane) rebuilt in Rust,
with feature parity with ArduPilot Mission Planner (C#) as the target and GNSS-denied navigation as the
speciality. Targets: Windows, macOS, Ubuntu/Linux. License: GPL-3.0-or-later (Mission Planner is GPL-3.0;
this is a derivative re-implementation).

Reference source (read-only, never built or copied into this repo wholesale): `~/elco/mp-reference/MissionPlanner`.

## Non-negotiable engineering rules

1. **No panics in library code.** No `unwrap()`/`expect()`/indexing that can go out of bounds on data that
   came from the wire, a file, or the user. Return `Result`. `#![deny(clippy::unwrap_used, clippy::expect_used)]`
   in every library crate (tests may unwrap). The GUI wraps every frame in `catch_unwind` as a last resort.
2. **Never block the UI thread.** All I/O runs on worker threads; the GUI reads snapshots
   (`Arc<RwLock<..>>` / channels) and sends commands via channels.
3. **Every public function has a unit test.** Protocol state machines are tested against a scripted fake
   vehicle (in-memory link), not hardware. Parsers get fuzz-style property tests (`proptest`) to prove no panics.
4. **Cross-platform:** no OS-specific APIs outside `cfg` blocks; serial via `serialport`; paths via `dirs`-style
   helpers; CI builds for windows-latest, macos-latest, ubuntu-latest.
5. Units: SI internally (m, m/s, rad, s). Degrees only at the UI / file-format edges. Lat/lon as `f64` degrees.
   Frames explicit in type names (`Ned`, `Enu`, `Lla`). NED/ENU confusion is a known failure mode — never pass raw
   tuples across crate boundaries.

## Crates and ownership

| Crate | Owns |
|---|---|
| `mp-mavlink` | Transport + link layer. Serial (with baud autodetect), UDP server/client, TCP client/server, multi-link manager, MAVLink v1/v2 framing via the `mavlink` crate (ardupilotmega dialect), message signing (v2), sysid/compid routing, MAVLink forwarding to other GCS endpoints, heartbeat emitter, link stats (rx/tx rate, loss %, latency), tlog recording/playback. |
| `mp-core` | Vehicle session logic on top of a link: telemetry state aggregation (`VehicleState`), parameter protocol (full fetch with gap retry, set with ack, metadata from ArduPilot `apm.pdef.xml`, param file load/save/compare), mission protocol (upload/download/clear/set-current for Mission, Fence, Rally), command helpers (arm/disarm/force, mode change by vehicle type, takeoff, RTL, land, guided goto, change speed/alt, reboot, preflight calibration, do-set-servo/relay, camera/gimbal), stream rate requests, calibration flows (accel 6-point, level, compass onboard cal, radio cal, ESC cal, airspeed, baro), MAVLink FTP, log list/download, firmware/vehicle identification, flight mode tables. |
| `mp-geo` | Geodesy (WGS84, haversine/vincenty, bearing, destination point), LLA⇄ECEF⇄NED⇄ENU, UTM/MGRS, waypoint file formats (QGC WPL 110 `.waypoints`, QGC `.plan` JSON, KML/KMZ import/export, `.poly`, fence/rally files), survey grid generator (camera footprint, overlap/sidelap, angle, turnarounds), corridor scan, spline, mission distance/time estimate, SRTM terrain tile reader (.hgt), polygon ops (point-in-polygon, offset). |
| `mp-gnssdenied` | GNSS-denied features: EKF3 source-set panel logic (`MAV_CMD_SET_EKF_SOURCE_SET` = 42007, params `EK3_SRC{1,2,3}_*`), estimator health analysis (EKF_STATUS_REPORT variances, innovations, VISION_POSITION_ESTIMATE / ODOMETRY rate, latency, quality, drift), setup wizard checks (EKF origin, VISO_* / EK3 ext-nav params, camera/LiDAR extrinsics, time sync, NED/ENU frame sanity), pre-arm checklist, local-frame planning (goals on SLAM map / floor plan, geofences, no-go volumes → `SET_POSITION_TARGET_LOCAL_NED`), GPS degradation detector (jumps, GPS⇄VO disagreement, satellites/HDOP collapse, spoof heuristics) with fallback state machine (Hold / Land / Retrace / Switch source). Pure logic, no I/O; fed `VehicleState`-like samples. |
| `mp-sim` | Built-in SITL-style simulator speaking ArduPilot MAVLink over UDP/TCP so the GCS (or real Mission Planner/QGC) can connect: multicopter / plane / rover rigid-body models, IMU/baro/mag/GPS sensor models with noise, wind, battery, a simplified EKF-like estimator with source sets, flight modes (Stabilize, AltHold, Loiter, Guided, Auto, RTL, Land, PosHold, Brake), mission execution, params, GNSS-denied scenarios (jamming = loss, spoofing = drift/jump, multipath = noise, urban canyon = sat dropout), simulated VIO/optical flow/rangefinder with drift and tracking-loss, scripted scenario files, deterministic seeds. Also a launcher for real ArduPilot SITL if installed. |
| `mp-logs` | DataFlash `.bin` and text `.log` parser (FMT/FMTU/MULT/UNIT), tlog reader, log → CSV/KML export, message/field browsing, graphing data API, auto-analysis checks (vibration, compass interference, GPS glitches, EKF issues, power). |
| `mp-app` | egui/eframe desktop app. Screens mirroring Mission Planner: **Flight Data** (HUD/artificial horizon, map with vehicle/trail/home/waypoints, quick tab, actions tab, gauges, status, servos, telemetry logs, scripts, messages), **Flight Plan** (waypoint table with all MAV_CMDs, click-to-add, drag, fence/rally editing, survey/grid tool, load/save files, read/write to vehicle, terrain/altitude frames, home), **Initial Setup** (firmware identify, frame type, accel/compass/radio/ESC calibration, flight modes, failsafes, optional hardware: battery monitor, rangefinder, airspeed, optical flow, OSD, CAN, serial ports), **Config/Tuning** (full parameter list with metadata/search/ranges/bitmasks/compare/save/load, basic & extended tuning, geofence, planner settings), **Simulation** (start built-in sim, scenarios, GNSS-denied injection), **GNSS-Denied** (nav source panel, estimator health plots, setup wizard, pre-arm checklist, local-frame planner, degradation alerts), **Log Browse/Review**, **Help/About**. Connection bar: port/baud/protocol picker, connect/disconnect, link stats. Settings persisted to OS config dir. |

Dependency direction: `mp-app → {mp-core, mp-geo, mp-gnssdenied, mp-sim, mp-logs} → mp-mavlink`. `mp-geo`,
`mp-gnssdenied`, `mp-logs` must not depend on `mp-core` (keep them pure, testable). `mp-gnssdenied` defines its
own small input structs; `mp-core` / `mp-app` convert into them.

## Key public contracts (stable names — agents implement these, may add more)

```rust
// mp-mavlink
pub enum ConnectionSpec { Serial { port: String, baud: u32 }, SerialAuto { port: String }, UdpServer { bind: SocketAddr },
    UdpClient { remote: SocketAddr }, TcpClient { remote: SocketAddr }, TcpServer { bind: SocketAddr }, TlogPlayback { path: PathBuf, speed: f32 } }
pub type MavMsg = mavlink::dialects::ardupilotmega::MavMessage;
pub struct Frame { pub header: mavlink::MavHeader, pub msg: MavMsg, pub link_id: u32, pub rx_time: std::time::Instant }
// Implemented: MavTransport trait, Frame, MavMsg, Broadcaster, memory_pair() -> (MemoryLink, MemoryLink) in crates/mp-mavlink/src/lib.rs.
pub struct Link { /* spawn worker; implements MavTransport */ }
impl Link { pub fn open(spec: ConnectionSpec, cfg: LinkConfig) -> Result<Link, LinkError>;
    pub fn send(&self, msg: &MavMsg) -> Result<(), LinkError>; pub fn subscribe(&self) -> crossbeam_channel::Receiver<Frame>;
    pub fn stats(&self) -> LinkStats; pub fn close(self); }
pub fn list_serial_ports() -> Vec<SerialPortInfo>;
/// In-memory duplex link pair for tests and for wiring the GCS directly to mp-sim.
pub fn memory_pair() -> (Link, Link);

// mp-core
pub struct Vehicle { /* owns Link subscription, background thread */ }
impl Vehicle { pub fn new(link: Link, gcs_sysid: u8, gcs_compid: u8) -> Vehicle; pub fn state(&self) -> VehicleState /* clone snapshot */;
    pub fn params(&self) -> &ParamManager; pub fn mission(&self) -> &MissionManager; pub fn commands(&self) -> &Commands; }
pub struct VehicleState { pub sysid: u8, pub vehicle_type: VehicleType, pub autopilot: Autopilot, pub armed: bool, pub mode: FlightMode,
    pub attitude: Attitude, pub position: Option<GlobalPosition>, pub local_position: Option<LocalNed>, pub gps: [GpsInfo; 2],
    pub battery: Vec<BatteryInfo>, pub ekf: EkfStatus, pub vibration: Vibration, pub rc_in: [u16; 18], pub servo_out: [u16; 16],
    pub home: Option<GlobalPosition>, pub status_text: VecDeque<StatusText>, pub sys_status: SysStatus, pub vfr: VfrHud,
    pub nav_controller: NavController, pub wind: Option<Wind>, pub rangefinder: Option<f32>, pub vision: Option<VisionInfo>, pub last_heartbeat: Option<Instant>, /* ... */ }
pub struct MissionItem { pub seq: u16, pub frame: MavFrame, pub command: MavCmd, pub current: bool, pub autocontinue: bool,
    pub param1..param4: f32, pub x: i32 /*lat 1e7*/, pub y: i32, pub z: f32, pub mission_type: MissionType }

// mp-geo
pub struct Lla { pub lat: f64, pub lon: f64, pub alt: f64 }   pub struct Ned { pub n: f64, pub e: f64, pub d: f64 }
pub struct Enu { pub e: f64, pub n: f64, pub u: f64 }
impl From<Ned> for Enu; impl From<Enu> for Ned;
pub fn lla_to_ned(origin: Lla, p: Lla) -> Ned; pub fn ned_to_lla(origin: Lla, n: Ned) -> Lla;
pub mod waypoint_file { pub fn parse_wpl110(&str) -> Result<Vec<WpRow>, _>; pub fn write_wpl110(&[WpRow]) -> String; /* plan json, kml, poly */ }
pub mod survey { pub fn grid(polygon: &[Lla], cfg: &SurveyConfig) -> Result<SurveyPlan, _>; }
```

`mp-geo::waypoint_file::WpRow` is a plain struct (seq, current, frame u8, command u16, p1..p4, lat, lon, alt, autocontinue)
so that `mp-geo` does not depend on the mavlink crate. `mp-core` converts.

## Testing strategy

- `cargo test --workspace` must pass on all three OSes.
- Protocol tests: `mp-core` drives `Vehicle` over `memory_pair()` against `mp-sim`'s vehicle (or a scripted responder),
  covering lossy links (drop/duplicate/reorder injection in `memory_pair` config).
- End-to-end: GCS `Vehicle` ⇄ `mp-sim` over memory link: fetch all params, upload a 50-item mission, arm, takeoff, fly AUTO, RTL.
- GNSS-denied e2e: sim scenario jams GPS mid-mission → detector raises alert → GCS switches EKF source set → sim estimator
  follows VIO → fallback executes.
- Parsers: proptest random bytes → never panic.

## Workflow

Each agent works in its own git worktree/branch, touches only the crates it owns (plus a `docs/<crate>.md`), commits
each meaningful step, and keeps `cargo build --workspace && cargo test -p <crate>` green. Integration happens on `master`.
