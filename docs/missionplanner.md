# missionplanner: the live application

`crates/missionplanner` is the real Mission Planner RS application. It has two parts:

- A library: `LiveBackend`, which implements `mp_app::backend::Backend` on top of the other crates (mp-mavlink, mp-core, mp-geo, mp-logs, mp-sim, mp-gnssdenied, mp-hw).
- A binary, `missionplanner-rs`, which runs the `mp-app` GUI with that backend.

```
missionplanner-rs           # live backend (real vehicles, the built-in simulator, hardware)
missionplanner-rs --demo    # mp-app's DemoBackend (no I/O)
missionplanner-rs --help
```

The binary has no console window on Windows (`windows_subsystem = "windows"`). It sets the app icon (`mp_app::icon::app_icon`) and turns on platform speech (`mp_app::speech::platform_default`).

## Architecture

```
GUI thread (egui)                       worker thread "mp:live-backend"
  backend.send(Command) ── channel ──▶  Worker
  backend.snapshot()   ◀── Arc swap ──    ├─ LinkManager / Link (mp-mavlink)
  backend.params()     ◀── Arc swap ──    ├─ VehicleManager / Vehicle (mp-core)
  backend.drain_events ◀── Mutex<Vec> ─   ├─ Jobs: polled mp-core Task<T>s
  backend.terrain_height ─ TerrainService ├─ Hooks: sim, gnss, hw, extra (tools)
                                           └─ snapshot publisher (15 Hz)
```

- The GUI never blocks. `send` only pushes onto a channel, and the snapshot, params and events are cheap `Arc` or mutex reads.
- Connecting runs on a helper thread, and so does each slow or blocking flow: downloads, serial devices, log parsing and swarm acks.
- mp-core `Task<T>`s are polled every 10 ms tick. Each finished task becomes a `BackendEvent::CommandResult`, plus a toast where useful.
- Each tick does the following, in order:
  1. drains link frames into ADS-B and the inspector;
  2. loads param metadata in the background;
  3. announces new vehicles (auto param fetch, then the TERRAIN_REQUEST server);
  4. polls jobs and calibration;
  5. ticks the hooks;
  6. refreshes serial ports every 2 s;
  7. rebuilds `ParamSet` every 200 ms while it is changing;
  8. publishes the snapshot.
- Crate-level `deny(clippy::unwrap_used, expect_used, panic)` applies outside tests. Code never panics on data that comes from outside.

## Public API

```rust
// lib.rs re-exports
pub use hooks::{BackendHook, HookContext, HookSet};
pub use live::{LiveBackend, LiveConfig};
pub use terrain::TerrainService;
pub use worker::resolve_log_dest;
pub mod adsb, convert, files, gnss_hook, hooks, hw_hook, net, sim_hook, terrain, tools_hook;
```

### `LiveBackend`

| fn | |
|---|---|
| `LiveBackend::new()` | `spawn(LiveConfig::with_builtin_hooks())` |
| `LiveBackend::spawn(cfg)` | start the worker |
| `attach_transport(Arc<dyn MavTransport>, desc)` | use an open transport as the vehicle link (simulator, tests) |
| `inspector_rows() -> Vec<InspectorRow>` | raw mp-core inspector rows (the snapshot also carries `inspector`) |
| `quick_values() -> QuickValues` | raw mp-core Quick values |
| `terrain() -> &TerrainService` | shared SRTM service |
| `wait_snapshot / wait_params / wait_event` | test helpers with timeouts |
| `Backend` impl | `name() == "Live"`, `send`, `snapshot`, `params`, `drain_events`, `terrain_height` |

When it is dropped, it sends Shutdown, stops the hooks and joins the worker.

### `LiveConfig`

| field | default | meaning |
|---|---|---|
| `gcs_sysid` / `gcs_compid` | 255 / 190 | our MAVLink identity |
| `vehicle`, `link` | mp-core / mp-mavlink defaults | |
| `gcs_heartbeat` | true | 1 Hz GCS HEARTBEAT |
| `auto_fetch_params` | true | download params on the first vehicle |
| `snapshot_hz` | 15 | |
| `list_serial_ports`, `port_refresh` | true, 2 s | |
| `metadata_paths` | `files::metadata_search_paths()` | `apm.pdef.xml` search list (`$MP_PARAM_METADATA`, cache, data, cwd, exe dir) |
| `tlog_dir`, `log_dir`, `script_backup_dir` | OS data dir subfolders | |
| `srtm_dir` | `<OS cache>/srtm` | `None` keeps tiles in memory only |
| `srtm_download` | true | fetch missing tiles from `terrain.ardupilot.org` |
| `hooks` | empty (`with_builtin_hooks()` installs sim, gnss, hw and tools) | |

`LiveConfig::for_tests()` disables port scanning, metadata search and downloads, uses temp dirs and publishes snapshots at 50 Hz.

### Hooks

```rust
pub trait BackendHook: Send {
    fn name(&self) -> &str;
    fn observe(&mut self, cmd: &Command) {}              // sees every command first
    fn handles(&self, cmd: &Command) -> bool;
    fn handle(&mut self, cmd: Command, ctx: &mut HookContext<'_>);
    fn tick(&mut self, ctx: &mut HookContext<'_>) {}
    fn fill_snapshot(&self, snap: &mut BackendSnapshot) {}
    fn on_link_changed(&mut self, connected: bool) {}
    fn shutdown(&mut self) {}
}
```

`HookContext` provides:

- `vehicle`: the selected vehicle.
- `vehicles`: every vehicle on the link.
- `transport`: the link manager.
- `time_s`.
- Methods: `event`, `toast`, `result`, `attach_transport` and `request_disconnect`.

`HookSet { sim, gnss, hw, extra }`. Hooks get first refusal on each command. If a command has no handler, the reply is a "not available in this build" toast plus a failed `CommandResult`, named via `hooks::owner_of`.

## Command coverage

### Core (worker)

- **Link**
  - Connect and Disconnect cover serial, TCP, UDP, UDP-client and tlog playback.
  - Tlog recording: start and stop.
  - Tlog playback: Play, Pause and Stop.
- **Vehicle**
  - Arm and disarm (with force), SetMode (names from `mode_table()`), Takeoff, Land and RTL.
  - FlyTo switches to Guided, then sends a goto.
  - Also: SetServo, SetRelay, MotorTest (1-based `motor`, `count`), MotorTestStopAll, Reboot and calibrations (accel, accel level-only, mag, radio, ESC).
- **Params**
  - Fetch, set and set-many, plus reset to defaults.
  - `ParamSet` comes from the `ParamManager` table, plus `apm.pdef.xml` metadata when that file is found.
- **Missions**
  - Read and Write for mission, fence and rally. Rows exclude home.
  - Load and Save files via mp-geo: `.waypoints`/`.txt` (WPL 110), `.plan`, `.kml` and `.poly`.
- **Logs**
  - Listing and download (with progress) through mp-core.
  - OpenLog parses `.bin`, `.log` and `.tlog` via mp-logs, decimated to 20 000 points, and includes the analysis report.
  - `resolve_log_dest` names downloads.
- **Scripts**
  - Commands: RefreshScripts, RunScript, StopScript, UploadScript, DeleteScript and RestartScripting.
  - StopScript moves the script into the local backup folder; RunScript puts it back from there.
- **Tools (core)**
  - InspectorPause and InspectorClear; the snapshot's `inspector` lists every message type, with its rate and last fields.
  - `quick` holds distance to home and to the waypoint, time in air, distance flown, mAh used, mAh/km, range left and battery time left.
  - TerrainServerEnable controls the TERRAIN_REQUEST/TERRAIN_DATA server. `terrain` status shows requests, blocks, drops, last check, source and tiles cached.
- **ADS-B**
  - ADSB_VEHICLE frames feed `adsb::AdsbTracker`, which acts as a fallback. The hw hook's mp-hw `AdsbTable` replaces that list whenever it holds aircraft.

### Simulator (`sim_hook::SimHook`)

- SimStart creates an mp-sim `SimServer` over `mp_mavlink::memory_pair`, and the GCS end is attached like any real link.
- Other commands: SimStop, SimScenario (`scenario::builtin`), SimInject (GPS jam/spoof, wind, failures) and SimSpeed (0.1–100×).
- Fills `snap.sim`.

### GNSS-denied (`gnss_hook::GnssHook`)

- Source sets come from params (`SourceSets::from_params`). Active-set tracking comes from STATUSTEXT, RC and the MAV_CMD 42007 ack.
- GPS-degradation detector; estimator health (EKF, vision, GPS series); prearm checklist; setup wizard; move-by-hand test.
- The fallback machine only runs while armed. It executes Switch (42007), Hold (guided target or Loiter), Land, FollowPath (SET_POSITION_TARGET_LOCAL_NED) and Notify through mp-core.
- Arm policy: it can refuse Arm while blocked.

### Hardware (`hw_hook::HwHook`, mp-hw)

| page | wiring |
|---|---|
| Firmware | Fetches the manifest in the background with `net::Http` (ureq, rustls, 60 s timeout, 64 MiB cap). Options are filtered by the board id from AUTOPILOT_VERSION. `InstallFirmware` runs these steps on a thread: download (or local `.apj`/`.px4`/`.hex` path) → `request_reboot_to_bootloader` → disconnect → find the bootloader port → `spawn_upload`. `FlashEvent` maps to `install_progress`. Port choice (`pick_bootloader_port`): a port whose USB ids say bootloader (`DeviceHint::Bootloader`), else the port with the same USB serial number or name as the rebooted link, else the only port that appeared since the reboot. When several ports qualify, `firmware.port_choices` asks the user, who answers with `FirmwareSelectPort` (waits up to 120 s). |
| SiK radio | `SikSession` runs on a thread against the serial port last used to Connect; that link is released first. Supports Load (local and remote identity, params with metadata, RSSI), Save (diff-apply, `AT&W`, reboot), ResetDefaults and **firmware upload** (`AT&UPDATE`, then `SikUploader` at 115200 with progress). RADIO_STATUS feeds `rssi` while idle. |
| Joystick | Devices are scanned on a thread with gilrs. `JoystickWorker` sends RC_OVERRIDE or MANUAL_CONTROL plus button actions. The GUI mapping maps to and from `JoystickConfig`, which persists to `<config>/joystick.json`. |
| ADS-B | `AdsbTable` is fed from vehicle frames, plus an optional SBS-1 feed (`HwConfig::sbs_address`). CPA threat levels map Advisory to Low and Warning/Danger to High. |
| Tracker | `TrackerConnect` opens a second link (thread) with its own `Vehicle`. `TrackerForwarder` relays the vehicle's GLOBAL_POSITION_INT. Supports mode, set-home-here, servo test and params. Target pan and tilt come from `TrackerConfig::compute`. |
| DroneCAN | `CanStartBus(n)` starts `DroneCanMonitor` (MAV_CMD_CAN_FORWARD and CAN_FRAME). The node table becomes `DroneCanStatus`. Node services run on a thread through `ServiceClient`: restart (uavcan.protocol.RestartNode), read the param list, set one param (keeping its DroneCAN type), save and erase (ExecuteOpcode). `CanUpdateFirmware` uses `spawn_firmware_update` (BeginFirmwareUpdate plus a file.Read server), with progress in `update_progress`. |
| Camera | `CameraRefresh` requests CAMERA_INFORMATION and VIDEO_STREAM_INFORMATION. `CameraSelect` selects a component on the current vehicle. Streams, recording state and image counts follow that selection. Capture and Record address the selected component, falling back to the autopilot before discovery. The servo/relay Trigger always addresses the autopilot. |

Changing the link, vehicle or monitored bus invalidates the DroneCAN session. Start MAVCAN on the desired bus before using node services. Parameter edits, pending replies and firmware file selections belong to that session. The monitor and service client filter incoming frames by autopilot system, component and bus.

Camera commands run one at a time and wait for an acknowledgement from the addressed component. Rejections and timeouts surface as failures. Commands are sent once to avoid duplicate captures. A capture status report takes precedence over a recording command issued before that report. Changing vehicles or disconnecting clears discovery, counts and pending commands.

### Tools (`tools_hook::ToolsHook`, in `extra`)

- **Follow-Me**: reads an NMEA GPS on a serial port or a UDP socket (thread). The data goes to mp-core `FollowMe`, which applies offsets and a rate limit. Targets go out as `guided_goto`, and starting switches the vehicle to Guided. Status shows the GCS fix, target, counts and error.
- **Swarm**
  - The vehicle table comes from every `Vehicle` on the link.
  - Arm/Disarm all, Set mode all and Takeoff all run on a thread and report each member's result.
  - Leader/follower formation (line abreast, column, vee, ring) sends a `follow_leader_step` every 200 ms. Each follower's slot error is shown.
- **NMEA output**: `NmeaOutStart` opens a serial port or UDP socket on a writer thread. Every 200 ms the hook sends mp-core's `output_burst` (GGA, RMC, VTG, GLL, HDG) for the selected vehicle. Status shows sentences sent and the last write error.
- **Geotag**
  - Loading reads CAM/TRIG events and the GPS track from a dataflash log, and photo times from a folder. Photo time is the JPEG EXIF DateTimeOriginal, read as UTC by a built-in parser; it falls back to the file mtime.
  - Matching modes: sequential, by time (±2 s) or by GPS track with an offset. EstimateOffset uses the median.
  - Export writes `location.txt`.

## HTTP (`net`)

- `Http::new(timeout, max_bytes)` wraps a `ureq::Agent` with a global timeout and a body cap. It implements `mp_hw::firmware::Fetcher`.
- `SrtmFetcher` implements `mp_geo::srtm::TileFetcher` against `https://terrain.ardupilot.org/SRTM3/<tile>.hgt.zip`, with a 30 s timeout. Tiles are cached in the OS cache dir by `SrtmCache`.
- Every call is blocking and runs only on worker threads: the firmware thread, the terrain loader thread and the TERRAIN_REQUEST server.

## Tests

`cargo test -p missionplanner` covers the following workflows.

- Adapter unit tests: convert, files, hooks, sim, gnss, hw, tools, net and terrain.
- `fake_autopilot_end_to_end`:
  - connect, armed/mode/position, param download and write, mission round trip;
  - arm and disarm results, mode, takeoff, servo, status text;
  - inspector, quick and terrain status, inspector pause/clear, terrain enable;
  - unhandled-feature refusals, disconnect.
- `sim_gps_jam_and_source_switch`: built-in sim, arm and takeoff, GPS jam, alert in snapshot, source-set switch with ack.
- `tools_swarm_against_fake_autopilot`: swarm table, arm all, mode all, follow.
- hw: firmware install from a manifest onto `FakeBootloader`; SiK load/save against `FakeSikModem`; SiK firmware upload onto `FakeSikBootloader`.
- tlog record and playback, connect failure, and `headless_gui_frames_with_live_backend` (egui frames over every screen must not panic).

## ArduPilot SITL

ArduCopter SITL interoperability is tested separately from the built-in simulator. The Linux CI job downloads the [ArduCopter 4.6.3 SITL binary](https://firmware.ardupilot.org/Copter/stable-4.6.3/SITL_x86_64_linux_gnu/). For a local run, set `ARDUPILOT_SITL_BIN` to the absolute path of a runnable ArduCopter SITL executable. On Windows, keep the Cygwin DLLs from the [official Windows SITL distribution](https://firmware.ardupilot.org/Tools/MissionPlanner/sitl/Stable/) beside the executable.

```sh
cargo test --locked -p missionplanner --test ardupilot_sitl -- --ignored --nocapture
```

The test launches a quad in an isolated temporary directory, connects the desktop backend over loopback TCP, verifies discovery and GPS position, downloads parameters and the mission, then stops SITL and checks that the backend reports the loss of the vehicle. The process is cleaned up on failure and the simulator log is kept at the printed path.

## Gaps

- **Not checked against real devices.** Real hardware has not been exercised: boards in the bootloader, SiK radios, gamepads, SBS receivers, trackers, DroneCAN buses and cameras were only tested against mp-hw fakes or by building.
- Geotag writes `location.txt` only; it does not write EXIF GPS tags back into the JPEGs. EXIF times are read as UTC, and the offset absorbs any camera timezone.
- The hardware library has simulated DroneCAN service and update tests. The desktop hook has memory-link coverage for target changes, stale requests and camera acknowledgements. Full desktop workflows still need physical device validation.
- The camera page does not play video; it lists stream URIs to copy into a player.
- The firmware manifest (about 1 MB gz) is fetched once per run, 2 s after start-up.
