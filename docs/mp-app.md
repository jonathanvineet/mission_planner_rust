# mp-app — the desktop GUI

`crates/mp-app` is the egui/eframe UI library plus the `missionplanner-demo` binary (DemoBackend); the real application lives in `crates/missionplanner`. It has **no
dependency on the other workspace crates**: everything that does I/O sits behind one trait,
`mp_app::backend::Backend`. The crate ships `DemoBackend`, an animated in-process fake, so every
screen works with no hardware. The production backend is an adapter over `mp-core`,
`mp-mavlink`, `mp-sim`, `mp-gnssdenied` and `mp-logs` that implements the same trait. That
adapter lives outside this crate (or behind a feature) and is passed to `MpApp::new`.

```text
┌──────────── UI thread (egui) ────────────┐        ┌──────── backend worker(s) ────────┐
│ MpApp::ui()  every frame:                │  send  │                                    │
│   snap   = backend.snapshot()   (Arc)    │ ─────▶ │ Command queue → link / sim / logs  │
│   params = backend.params()     (Arc)    │        │                                    │
│   events = backend.drain_events()        │ ◀───── │ publishes new Arc<BackendSnapshot> │
│   draw screens, push Commands            │  read  │ pushes BackendEvent                │
└──────────────────────────────────────────┘        └────────────────────────────────────┘
```

## The trait

```rust
pub trait Backend: Send {
    fn name(&self) -> &str;                       // "Demo", "MAVLink" — shown in the status bar
    fn send(&self, cmd: Command);                 // enqueue only, never blocks
    fn snapshot(&self) -> Arc<BackendSnapshot>;   // latest periodic state
    fn params(&self) -> Arc<ParamSet>;            // full param table + metadata
    fn drain_events(&self) -> Vec<BackendEvent>;  // one-shot results since last call
    fn terrain_height(&self, lat: f64, lon: f64) -> Option<f64>; // cached SRTM, None if missing
}
```

What an implementor must guarantee:

* **Every method returns in microseconds.** The UI calls them every frame (≥20 Hz). Never do I/O
  and never wait on the vehicle. Return the cached value.
* **`send` only enqueues.** Report the outcome through later snapshots and/or `BackendEvent`s.
  A command the backend cannot carry out (for example a flight action while disconnected) should
  produce a `BackendEvent::Toast`/`CommandResult` with `ok: false`. It must not panic.
* **Snapshots are immutable `Arc`s.** Publish a new `Arc<BackendSnapshot>` about 10–20 times a
  second. `EstimatorSeries` sits behind its own `Arc` so the big plot buffers are not copied on
  every snapshot.
* **`ParamSet::generation`** must change whenever any value or metadata changes. The CONFIG
  screen caches filtered views by it. `entries` must be sorted by name (`get` uses binary search).
  While a fetch runs, set `fetching = true` and `expected` to the vehicle's `param_count`.

All types are plain data in `crates/mp-app/src/backend/types.rs` (`Clone`, `Debug`, most of
them `PartialEq`). None of them refer to MAVLink types, so the adapter does the mapping.

## Snapshot (`BackendSnapshot`)

| field | filled from (production) |
|---|---|
| `time_s` | backend monotonic clock (s since start); the x axis for every time series |
| `link: LinkStatus` | `mp-mavlink` link stats: state, description, rx/tx B/s, packets, loss %, `since_heartbeat_s`, `sysids_seen` |
| `serial_ports` | `mp-mavlink::serial_ports` enumeration (refresh on `Command::RefreshPorts`) |
| `vehicle: VehicleSnapshot` | `mp-core` vehicle state: attitude (rad), position, alt rel/AMSL, speeds, heading, battery, 2× GPS, EKF variances/flags, vibration, home, nav (wp index/dist, bearings, xtrack, alt error), RC in / servo out (16 ch), relays, RSSI, last STATUSTEXT, wind, `local_ned`, firmware/frame, sysid, `vehicle_type`, connected/armed/mode (mode spelled as in `VehicleType::modes()`, e.g. `"Auto"`, `"Guided"`; `SetMode` uses the same names) |
| `gnss: GnssDeniedStatus` | `mp-gnssdenied`: 3 `SourceSet`s (decoded from `EK3_SRCn_*`), `active_set`, GNSS level, estimator grade + human reasons, VIO status, fallback/arm policy, fallback state text, `ekf_origin_set`, hand test, GPS⇄VIO disagreement |
| `estimator: Arc<EstimatorSeries>` | rolling 120 s series (`[t, value]`): variances, GPS/VIO innovations, VIO quality/features/rate/latency, drift, satellites |
| `alerts` | GPS degradation detector log (`Alert{id, level, source, text, acknowledged}`) |
| `checklist` | GNSS-denied pre-arm checks (`CheckState` + detail + fix hint) |
| `wizard` | setup-wizard steps with findings and `SuggestedFix{id, description, params}` |
| `calibration` | accel (6-position), compass (per compass progress/fitness/offsets), radio min/max, ESC/level/motor-test messages |
| `firmware` | board, installed version, available builds, install progress, `port_choices` (non-empty while the installer asks which new serial port is the bootloader; answer with `FirmwareSelectPort`) |
| `sim` | `mp-sim` status: running, vehicle, scenario, speed, sim time, active injections |
| `tlog` | recording/playback status |
| `scripts` | Lua scripts on the vehicle |
| `messages` | STATUSTEXT history (`severity` uses MAV_SEVERITY numbers) |
| `log_list`, `log_download` | onboard DataFlash log list (LOG_ENTRY), download progress |
| `joystick: JoystickStatus` | `mp-hw` joystick: devices, selected, enabled, raw axes/buttons, PWM being sent, `JoystickMapping` (8 channels: axis, reverse, expo, deadzone; button actions; `manual_control` for Sub) |
| `sik: SikStatus` | `mp-hw` SiK AT session: local/remote `SikRadio` (S-registers with options/range), RSSI/noise/errors, busy text, firmware upload progress |
| `dronecan: DroneCanStatus` | MAVCAN/SLCAN node list (`CanNode`: id, name, health, mode, uptime, versions), selected node params, firmware update progress |
| `adsb: Vec<AdsbTarget>` | ADSB_VEHICLE: icao, callsign, position, AMSL alt, track, speed, vertical speed, squawk, emitter, `ThreatLevel`, age |
| `tracker: TrackerStatus` | second MAVLink link to AntennaTracker: connected, mode (`TrackerStatus::MODES`), yaw/pitch and targets, position, servo PWM, params |
| `inspector: InspectorStatus` | `mp-core::inspector::Inspector`: one `InspectorEntry` per (sysid, compid, msgid) with name, count, sliding-window `rate_hz` and last fields as name/value text; `paused`. `filtered(text)` matches name, msgid, `sysid/compid` or field names |
| `follow_me: FollowMeStatus` | `mp-core::followme`: `active`, the running `FollowMeConfig` (`NmeaSource::Serial{port, baud}` / `Udp{port}`, N/E offset, alt above home, rate), last GCS fix, last guided target, NMEA sentence and target counters, `error` |
| `swarm: SwarmStatus` | `mp-core::swarm`: `SwarmVehicle` per sysid (position, alt, mode, armed, battery, GPS, `slot_error_m` for followers), `leader`, `formation` (`Formation::offsets(n, spacing)` = same layout as `swarm::formation_offsets`), `spacing_m`, `following` |
| `geotag: GeotagStatus` | `mp-core::geotag`: picked log/folder, CAM event and photo counts, `offset_s` and the last `estimated_offset_s`, `GeotagMatch` mode (CAM sequence / CAM by time / GPS track), `GeotagRow`s (file, photo time, matched, lat/lon/alt, yaw/pitch/roll), busy, exported path. `location_txt(rows)` gives MP's location.txt |
| `quick: QuickDerived` | `mp-core::quick::QuickTracker`: dist to home/WP, time in air, distance travelled, mAh used, mAh/km, range left, battery time left (Options until there is enough data). `QuickDerived::estimates` is the pure formula |
| `camera: CameraStatus` | `mp-hw::camera::CameraRegistry`: `CameraDevice`s (CAMERA_INFORMATION: vendor, model, firmware, resolution, photo/video capability), `CameraStream`s (VIDEO_STREAM_INFORMATION: name, URI, `playback_url`, type, encoding, resolution, fps, bitrate, HFOV, running, thermal), `recording`, `images_captured` (CAMERA_IMAGE_CAPTURED count) |
| `nmea_out: NmeaOutStatus` | NMEA output writer: `active`, `target` (`NmeaOutput::Serial{port, baud}` / `Udp{host, port}`), sentences sent, `error` |
| `terrain: TerrainServerStatus` | `mp-core::terrain::TerrainServer`: enabled, requests served, grid blocks sent, requests dropped while busy, TERRAIN_CHECKs, last request position, source, tiles cached |

## Commands (`Command`)

Flight and link: `Connect(ConnectionRequest)`, `Disconnect`, `RefreshPorts`, `SelectSysid`,
`SetMode(String)`, `Arm{arm, force}`, `Takeoff{alt}`, `ReturnToLaunch`, `Land`,
`FlyTo{lat, lon, alt}` (Guided), `SetHome{..}`, `SetHomeHere`, `SetCurrentWaypoint`,
`RestartMission`, `ChangeAltitude`, `ChangeSpeed`, `SetServo`, `SetRelay`, `Reboot`.

Missions: `ReadMission(kind)` → `BackendEvent::MissionDownloaded{kind, rows, home}`.
`WriteMission{kind, rows}` → `MissionUploaded`. `rows` **exclude** home (seq 0). The adapter
inserts or strips home as the mission protocol needs. Fence rows use the
`MAV_CMD_NAV_FENCE_*` ids with `p1` = vertex count / radius, as Mission Planner does.

Parameters: `RefreshParams`, `SetParam{name, value}` → `ParamWritten{name, ok}` (send it once
the PARAM_VALUE echo arrives, `ok=false` on timeout or mismatch), `ResetParamsToDefault`.

Setup: `InstallFirmware`, `AccelCalStart/Next/LevelOnly`, `CompassCalStart/Accept/Cancel`,
`RadioCalStart/Finish` (the adapter writes `RCn_MIN/MAX/TRIM` on finish), `EscCalStart`,
`MotorTest{motor, throttle_pct, duration_s, count}` (MAV_CMD_DO_MOTOR_TEST: `motor` is the
1-based **test order** (A = 1), not the output number; `count > 1` = sequence test),
`MotorTestStopAll`.

Simulation: `SimStart(VehicleType)`, `SimStop`, `SimScenario(name)` (names are in
`backend::SCENARIOS`: `gps-jam-mid-mission`, `slow-spoof-drift`, `indoor-vio-only`,
`urban-canyon`), `SimInject(Injection)`, `SimSpeed`.

GNSS-denied: `SetSourceSet(1..=3)` (MAV_CMD_SET_EKF_SOURCE_SET), `ApplyFix(SuggestedFix)`
(write its params), `RerunChecklist`, `HandTestStart/Next`, `GuidedLocalTargets(Vec<[n, e, d]>)`
(switch to GUIDED and stream SET_POSITION_TARGET_LOCAL_NED waypoints in order),
`SetFallbackPolicy`, `SetArmPolicy`, `AcknowledgeAlert(id)`, `ClearAlerts`.

Logs: `ListLogs`, `DownloadLog{id, dest}` → `LogDownloaded`, `OpenLog(path)` →
`LogOpened(Arc<LogData>)` (parse on a worker; `.bin`/`.log` via `mp-logs`, `.tlog` via
`mp-mavlink` playback). Telemetry: `StartTlogRecording`, `StopTlogRecording`,
`PlayTlog{path, speed}`, `PauseTlog`, `StopTlog`. Scripts (`mp-core::scripts::ScriptManager`):
`RefreshScripts`, `RunScript`, `StopScript`, `UploadScript(local path)` (to `/APM/scripts`,
mkdir + CRC verify; → `CommandResult{what: "Upload script"}`), `DeleteScript(name)`,
`RestartScripting` (MAV_CMD_SCRIPTING restart).

Tools: `InspectorPause(bool)`, `InspectorClear`; `FollowMeStart(FollowMeConfig)` (→
`CommandResult{what: "Follow-Me", ok}`; refuse without a source or a link), `FollowMeStop`;
`SwarmSetLeader(sysid)`, `SwarmSetFormation{formation, spacing_m}`, `SwarmFollow(bool)` (hold
formation on the leader), `SwarmArmAll(bool)`, `SwarmSetModeAll(mode)`, `SwarmTakeoffAll(alt)`;
`GeotagLoad{log, folder}`, `GeotagEstimateOffset`, `GeotagSetOffset(s)`,
`GeotagSetMode(GeotagMatch)`, `GeotagExport(path)` (write location.txt);
`TerrainServerEnable(bool)`; `NmeaOutStart(NmeaOutput)` (vehicle position as GGA/RMC/VTG/GLL/HDG at 5 Hz), `NmeaOutStop`.

`CameraRefresh` requests CAMERA_INFORMATION and VIDEO_STREAM_INFORMATION. `CameraSelect(component)` selects a source on the current vehicle. `CameraCapture` and `CameraRecord(bool)` address that camera. `CameraTrigger` addresses the autopilot shutter relay. While a command is pending, the UI disables further camera actions and shows the last confirmed state. Check `recording_known` before displaying the recording state.

Peripherals (mp-hw): `JoystickRefresh`, `JoystickSelect(Option<id>)`, `JoystickEnable(bool)`,
`JoystickSetMapping`; `SikLoad`, `SikSave{local, remote}`, `SikResetDefaults`,
`SikUploadFirmware(path)`; `CanStartBus(bus)`, `CanRefreshNodes`, `CanRestartNode`,
`CanReadNodeParams`, `CanSetNodeParam{node, name, value}`, `CanSaveNodeParams(node)`, `CanEraseNodeParams(node)`, `CanUpdateFirmware{node, path, session}` (use the session captured when opening the file picker), `FirmwareSelectPort(port)`,
`TrackerConnect(ConnectionKind)`, `TrackerDisconnect`, `TrackerSetMode`, `TrackerSetHomeHere`,
`TrackerServoTest{yaw_pwm, pitch_pwm}`, `TrackerSetParam`.

## Vehicle types, modes and frames

* `VehicleSnapshot::vehicle_type` drives the UI. SETUP pages come from
  `SetupPage::pages_for(vt)` (e.g. Heli Setup only for Heli, no ESC calibration on Plane/Rover/Sub,
  Joystick is mandatory on Sub). CONFIG pages come from `ConfigPage::pages_for(vt)`: Copter gets
  Basic/Extended, Plane gets TECS/L1 + Servo Output, Rover gets steering/speed + Servo Output,
  QuadPlane adds VTOL, Heli adds Heli Tuning.
* `VehicleType::mode_table()` gives `(custom_mode, name)` per vehicle. `mode_param_prefix()` gives
  `FLTMODEn`/`FLTMODE_CH` (Copter/Plane) or `MODEn`/`MODE_CH` (Rover). Sub has no slots.
* `frames.rs` holds every motor layout. Copter matrices are parsed from
  `assets/APMotorLayout.json` (the AP_MotorsMatrix export that Mission Planner ships).
  Single/coax/bicopter/heli/heli-dual/heliquad, Plane (single/twin), Rover/Boat/BalanceBot and
  the Sub frames are hand-encoded. `frames::layout_for(vt, params)` picks the layout from
  FRAME_CLASS/FRAME_TYPE, Q_FRAME_*, FRAME_CONFIG or SERVOn_FUNCTION. The frame page and the
  motor test page both draw from it: the number of buttons, letters A..N in test order,
  and spin direction.

## Units and speech

* All backend values are SI (m, m/s, m AMSL). The only conversion layer is `units::Units`:
  distance, altitude and speed units, with `Units::metric()`/`imperial()` presets. Editable
  numbers go through `ui::common::unit_drag`/`unit_drag64`, which keep the stored value in SI.
* `speech::Speech` is a non-blocking TTS hook (`NoSpeech` by default). Install one with
  `MpApp::set_speech`. `speech::Announcer` decides what to say: connect, mode, arm/disarm,
  next waypoint, low battery, GPS lost/degraded/recovered, critical alerts, high-threat
  traffic, and altitude call-outs. It only speaks when `Settings::speech` is on.

## Events (`BackendEvent`)

`Toast{level, text}`, `MissionDownloaded`, `MissionUploaded`, `ParamWritten`, `LogOpened`,
`LogDownloaded`, `CommandResult{what, ok, text}` (COMMAND_ACK etc.). The UI turns these into
toasts and state changes. The order of events is preserved.

## Writing the production adapter

1. Own an `mp-mavlink` link manager and an `mp-core` vehicle model on worker threads. Hold the
   latest `Arc<BackendSnapshot>` in an `RwLock` (or `arc-swap`) and rebuild it at 10–20 Hz.
2. Map `Command` to `mp-core` actions in a single command thread (crossbeam channel), so
   commands from one frame keep their order.
3. Build `ParamSet` from `mp-core`'s param store and the `apm.pdef.xml` metadata. Bump
   `generation` on each change.
4. Feed `mp-gnssdenied` outputs into `GnssDeniedStatus`, `EstimatorSeries`, `alerts`,
   `checklist` and `wizard`.
5. Start the GUI with `MpApp::new(Box::new(adapter), SettingsStore::default_location(), true)`
   in place of the `DemoBackend` used in `src/main.rs`.

`DemoBackend` (`backend/demo.rs`) is the reference for what values the screens expect. In
manual mode (`DemoBackend::manual()` + `pump(dt)`) it is deterministic, which is how the
headless tests drive it.

## Inside the app

* `app.rs`: `MpApp` (tabs, connection picker, status bar, shortcuts, confirmation modal,
  toasts, settings persistence with 1.5 s debounce, per-tab `PanelGuard` that turns a panic into
  an error box with Retry).
* `ui/`: one module per screen (`data`, `plan`, `setup`, `config`, `sim`, `gnss`, `logs`,
  `help`) plus `hud` (painter-drawn HUD), `map` (Walkers vector map with offline grid fallback)
  and `common` (theme, widgets, toasts, non-blocking `rfd` file and folder dialogs).
* `ui/tools.rs`: the TOOLS tab (Ctrl/Cmd+F), with pages MAVLink Inspector (filter, expandable
  fields, pause/clear), Follow Me (serial port/baud or UDP NMEA source, N/E offset, altitude,
  rate, start/stop), Swarm / Formation (vehicle table with leader radio, formation + spacing,
  arm/disarm/mode/takeoff all, hold formation, top-down preview), Geotag Images (log + photo
  folder, match mode, clock offset + estimate, preview table, export location.txt) and Terrain
  Server (enable, counters), Camera / Video (camera and stream tables, copy stream URI, capture, record, shutter trigger) and NMEA Output (UDP host/port or serial port/baud, start/stop, counters). The firmware page shows a port picker when `port_choices` is set, and the DroneCAN node parameter view has Refresh, Save to node and Reset to defaults. The DATA Quick tab picker also offers the `QuickDerived` values,
  and the Scripts tab has Upload…, Restart scripting and Delete.
* Pure logic with unit tests: `frames.rs` (motor layouts), `speech.rs`, `mission.rs` (editor with undo/redo, stats, WPL 110 / .plan /
  KML / .poly, survey grid, fence normalisation), `mavcmd.rs` (the embedded `mavcmd.xml` parameter
  labels per vehicle family), `gnss_logic.rs` (estimator grading, occupancy grid, A*, path
  simplification), `geo.rs`, `units.rs`, `settings.rs`.
* Settings are JSON in `directories::ProjectDirs("io.github", "jonathanvineet", "MissionPlannerRS")`. The
  map tile cache lives in the cache dir.

## Language and maps

Choose **Config → Planner → Language** to switch between English, French, Russian,
Simplified Chinese and German. The setting is saved with the other planner preferences.
The desktop uses installed system fonts for missing glyphs. Install a Simplified Chinese
font if the Chinese option displays empty squares.

The UI reads `crates/mp-app/src/translations.json` at build time. Each English key maps
to four strings in French, Russian, Simplified Chinese and German order. Call `tr` at
the point of display. Keep parameter identifiers, saved keys, file contents and data
received from the vehicle unchanged. Untranslated messages fall back to English.
Translations include machine-assisted drafts and need review by native speakers,
especially before operational use.

The color basemap uses [OpenFreeMap](https://openfreemap.org/) vector tiles with
OpenMapTiles and OpenStreetMap data. Map labels prefer English independently of the
interface language. A Latin-script name can appear if English is unavailable.
Walkers uses Web Mercator for both tile placement and interactive map overlays.
Equal Earth would require a separate reprojection for the basemap, hit testing and
overlays. The current map prioritizes local planning and alignment with the tile grid.

When online, the app requests visible tiles first and warms up to two wider zoom
levels for the current view. A cold cache or slow connection can still leave gaps.
To check the provider and vector styling with network access, run
`cargo test -p mp-app --lib openfreemap_serves_vector_geometry -- --ignored`.

## Keyboard shortcuts

Ctrl/Cmd+1…9 switch tabs · Ctrl/Cmd+F opens TOOLS (MP's Ctrl-F menu) · F1 help · Ctrl/Cmd+D connect/disconnect · F5 refresh params ·
Ctrl/Cmd+R read mission · PLAN: Ctrl/Cmd+S save, Ctrl/Cmd+O load, Ctrl/Cmd+Z / Y undo/redo,
Delete removes the selected item.

## Tests

`cargo test -p mp-app` covers the logic modules and the DemoBackend flows, plus headless egui
frame tests (`ui/tests.rs`). These render every tab and sub-page with `egui::Context::run_ui`
while disconnected, connected and through a GPS-loss event. They drive file loads through
`FileDialogs::inject`, press shortcuts with synthetic key events, and fail if any `PanelGuard`
catches a panic.
