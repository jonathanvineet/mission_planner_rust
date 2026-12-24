# mp-sim: built-in SITL-style simulator

`mp-sim` simulates a vehicle that behaves like ArduPilot over MAVLink, with no ArduPilot install needed. The GUI can fly against it, tests run it faster than real time, and Mission Planner, QGroundControl or MAVProxy can connect to it over UDP, the same way they connect to SITL. The scenarios focus on GNSS-denied flight: jamming, spoofing, urban canyons and VIO loss.

For a given `SimConfig::seed` a run is fully deterministic. It uses a seeded `StdRng`, a fixed physics step and no wall-clock reads in the loop.

## Layers

| Module | What it does |
|---|---|
| `geo` | `Lla`, flat-earth NED offsets, e7 conversions, angle wrapping, saturating casts |
| `physics` | `CopterModel` built from a motor matrix (`MotorFrame`: quad X/+, hexa, octa, X8, Y6, tri with a yaw servo; pseudo-inverse mixing), motor lag, thrust curve `MOT_THST_EXPO`, drag, yaw torque), `PlaneModel` (point-mass with bank and flight path, stall), `RoverModel` (bicycle), `SubModel` (first-order body velocity between surface and seabed), `RigidState::ground_d` / `height_agl()`, `Turbulence`, `Battery` (SoC, internal resistance, sag) |
| `sensors` | IMU (bias and noise), baro, mag (interference), GPS at 5 Hz (jamming, spoofing drift, urban satellite loss and dropouts, multipath), rangefinder, optical flow, `ExtNavSensor` for VIO and LiDAR-SLAM (rate, latency, drift, scale error, frame mistakes, loss and `reset_counter`) |
| `kf` | 9-state linear Kalman filter (NED position, velocity, accel bias) with sequential scalar updates and EKF3-style innovation test ratios |
| `estimator` | Simplified EKF3. With `SIM_EKF_TYPE=1` (default) every fusion goes through `kf` and the variances include the propagated covariance; `0` uses the old fixed complementary gains. Three source sets from `EK3_SRCn_*`, innovation gating, glitch reset, CONST_POS_MODE after aiding is lost, EKF_STATUS_REPORT variances and flags, ext-nav alignment on source switch, "EKF3 IMU0 source set N" text |
| `controller` | Cascaded copter position, velocity, attitude and rate controller; plane L1-like guidance and loiter; rover guidance |
| `autopilot` | ArduCopter-like logic: modes (Stabilize, AltHold, Auto, Guided, Loiter, RTL, Land, PosHold, Brake, SmartRTL) with per-vehicle names and numbers (`Mode::name_for(kind)`, `from_name`, `table`: Plane FBWB/AUTO 10/..., Rover MANUAL/HOLD/..., Sub SURFACE 9/...), AUTO-without-mission exactly as ArduPilot (Plane enters and RTLs, Rover "No Mission. Can't set AUTO.", Copter/Sub refuse, Copter "Auto: Missing Takeoff Cmd" when armed on the ground), terrain-frame mission items followed with the terrain model, camera DO commands, pre-arm checks, arm/disarm with force 21196, auto-disarm, AUTO mission executor (TAKEOFF, WAYPOINT, LOITER_*, LAND, RTL, DO_JUMP, DO_CHANGE_SPEED, ...), RTL state machine with rally points, SmartRTL breadcrumbs, failsafes (battery, GCS, EKF, fence) |
| `mission` | `MissionItem` (INT and float conversions, frame-aware locations) and `MissionStore` (mission, fence, rally) |
| `params` | `ParamStore`, about 140 named ArduPilot parameters plus the RC1-16 groups with types (EK3_SRC*, VISO_*, FS_*, BATT_*, FENCE_*, WPNAV_*, RCn_*, SRn_*, plus `SIM_*`) |
| `scenario` | JSON or TOML scenario files, built-ins, `ScenarioRunner`, `Environment` (including ADS-B `Traffic`) |
| `terrain` | `TerrainFn` height models: `flat`, `slope`, `hills`, bilinear `from_grid`, `parse("flat:H" / "slope:GN,GE" / "hills:A,W")`; drives ground contact, rangefinder, flow, terrain following and TERRAIN_* |
| `ftp` | MAVLink FTP server (`FtpServer`, `VirtualFs`): all opcodes incl. burst read, CRC32 (ArduPilot `crc_crc32`), `@PARAM/param.pck` (with `?withdefaults=1`), read-only `@SYS` / `@ROMFS`, writable `APM/scripts`, `APM/LOGS/*.BIN`; `build_param_pck` / `parse_param_pck` |
| `dataflash` | DataFlash `.bin` writer and parser (FMT-described, all common format chars) and `FlightRecorder` (one log per arming at 10 Hz: PARM, MODE, MSG, ATT, GPS, POS, BAT, XKF4, CTUN, VISO, RCOU) |
| `calibration` | Vehicle-side 6-position accel calibration (`ACCELCAL_VEHICLE_POS` handshake) and onboard compass calibration (progress + report, accept / cancel / autosave) |
| `services` | Glue in `SimServer` for FTP, LOG_*, calibrations, motor test, camera, ADS-B, terrain requests; `SimFleet` (N vehicles, distinct sysids, one link) |
| `sim` | `Sim`: the fixed-step aggregate (copter 400 Hz, others 100 Hz) |
| `server` | `SimServer`: MAVLink over any `mp_mavlink::MavTransport`, plus a real-time thread (`spawn() -> ServerHandle`) |
| `udp` | `UdpTransport`: std::net UDP with mavlink v1/v2 framing, `udpout` (default 127.0.0.1:14550) or `udpin` |
| `sitl` | Optional launcher for real `arducopter` / `arduplane` / `ardurover` SITL binaries |
| `bin/mp-sim` | Headless CLI |

## MAVLink surface (`SimServer`)

- **Inbound**:
  - HEARTBEAT (GCS failsafe)
  - PARAM_REQUEST_LIST / READ, PARAM_SET
  - MISSION_COUNT, MISSION_ITEM(_INT), MISSION_REQUEST(_INT), MISSION_REQUEST_LIST, MISSION_CLEAR_ALL, MISSION_SET_CURRENT, covering mission, fence and rally. Uploads re-request lost items every 1 s and give up after 5 tries with OPERATION_CANCELLED.
  - COMMAND_LONG / COMMAND_INT:
    - Flight: ARM_DISARM, DO_SET_MODE, NAV_TAKEOFF, NAV_LAND, NAV_RTL, MISSION_START, DO_CHANGE_SPEED, DO_REPOSITION (INT only), DO_SET_HOME, CONDITION_YAW, DO_FENCE_ENABLE
    - Messages: SET_MESSAGE_INTERVAL, REQUEST_MESSAGE, REQUEST_AUTOPILOT_CAPABILITIES, GET_HOME_POSITION
    - Source switching: **SET_EKF_SOURCE_SET (42007)**
    - Calibration: PREFLIGHT_CALIBRATION (param5=1 six-position accel: the vehicle sends COMMAND_LONG ACCELCAL_VEHICLE_POS 1..6 to the GCS and expects them echoed back, then SUCCESS 16777215 / FAILED 16777216 and INS_ACCOFFS_*; param5=2 level → AHRS_TRIM_*; param1=1 gyro; param3=1 baro), DO_START_MAG_CAL / DO_ACCEPT_MAG_CAL / DO_CANCEL_MAG_CAL (MAG_CAL_PROGRESS at 4 Hz, MAG_CAL_REPORT, COMPASS_OFS_* saved on accept or autosave)
    - DO_MOTOR_TEST (percent or PWM, one motor, disarmed only; visible in SERVO_OUTPUT_RAW), DO_DIGICAM_CONTROL, DO_SET_CAM_TRIGG_DIST, IMAGE_START_CAPTURE (→ CAMERA_FEEDBACK)
    - Accepted without side effects: REBOOT, DO_SET_SERVO, DO_SET_RELAY
  - MISSION_ITEM_INT with `current=2` (guided "fly to here"; Plane switches to GUIDED itself, the others must already be in GUIDED) and `current=3` (altitude change), acked with MISSION_ACK like ArduPilot. An item outside an upload is answered with MAV_MISSION_ERROR, as ArduPilot's `GCS_MAVLINK::handle_mission_item_int` does (`if (!prot->receiving) send_mission_ack(..., MAV_MISSION_ERROR)`), so a GCS must not treat a stray ERROR ack as belonging to its next transfer.
  - FILE_TRANSFER_PROTOCOL (see `ftp`), LOG_REQUEST_LIST / LOG_REQUEST_DATA (90-byte LOG_DATA, 64 per tick, a short or empty packet ends the log) / LOG_ERASE / LOG_REQUEST_END, TERRAIN_DATA, TERRAIN_CHECK (→ TERRAIN_REPORT).
  - Other messages: SET_MODE, REQUEST_DATA_STREAM, SET_POSITION_TARGET_LOCAL_NED (LOCAL_NED / LOCAL_OFFSET_NED / BODY_* frames, position or velocity), SET_POSITION_TARGET_GLOBAL_INT, RC_CHANNELS_OVERRIDE (including the `RCx_OPTION=90` EKF source switch), MANUAL_CONTROL, SET_GPS_GLOBAL_ORIGIN, TIMESYNC.
- **Outbound streams**:
  - The list: HEARTBEAT, SYS_STATUS, SYSTEM_TIME, GPS_RAW_INT, ATTITUDE, LOCAL_POSITION_NED, GLOBAL_POSITION_INT, SERVO_OUTPUT_RAW, MISSION_CURRENT, NAV_CONTROLLER_OUTPUT, RC_CHANNELS, VFR_HUD, OPTICAL_FLOW (when `FLOW_TYPE` != 0), DISTANCE_SENSOR, BATTERY_STATUS, EKF_STATUS_REPORT, VIBRATION, HOME_POSITION, VISION_POSITION_ESTIMATE and ODOMETRY (sent from compid 197 as the companion would, when `VISO_TYPE` != 0), GPS_GLOBAL_ORIGIN, AUTOPILOT_VERSION.
  - Rates come from the `SR0_*` groups and can be overridden per message with SET_MESSAGE_INTERVAL.
  - Event messages: STATUSTEXT, COMMAND_ACK, MISSION_ITEM_REACHED, MISSION_ACK, CAMERA_FEEDBACK, ADSB_VEHICLE (2 Hz per scenario aircraft), MAG_CAL_*, COMMAND_LONG ACCELCAL_VEHICLE_POS, TERRAIN_REQUEST (1 Hz once a GCS heartbeat was seen and `TERRAIN_ENABLE`=1, for the 8x7-block grid around the vehicle at `TERRAIN_SPACING`, until all 56 blocks arrived).
  - AUTOPILOT_VERSION capabilities include MISSION_INT, COMMAND_INT, PARAM_FLOAT, FTP, TERRAIN, COMPASS_CALIBRATION, SET_POSITION_TARGET_*, SET_ATTITUDE_TARGET, FLIGHT_TERMINATION, MAVLINK2, MISSION_FENCE/RALLY.
  - HEARTBEAT `type` follows the vehicle and frame (QUADROTOR, HEXAROTOR for hexa and Y6, OCTOROTOR for octa and X8, TRICOPTER, FIXED_WING, GROUND_ROVER, SUBMARINE).

## Using it from the GUI

```rust
let (sim_end, gcs_end) = mp_mavlink::memory_pair();
let server = mp_sim::SimServer::new(mp_sim::Sim::new(mp_sim::SimConfig::default()), Arc::new(sim_end));
let handle = server.spawn();                 // real time; SIM_SPEEDUP or SimControl::SetSpeedup(x)
// hand `gcs_end` to mp-core as if it were a serial/UDP link
handle.control(SimControl::LoadScenario(mp_sim::scenario::builtin("gps-jam-mid-mission")?));
let snap = handle.snapshot();                // ground truth vs estimate, GPS state, active source set...
handle.stop();
```

Other GUI-facing API: `Sim::motor_test`, `take_photo`, `set_terrain`, `terrain_height`, `servo_pwm`, `recorder` (`FlightRecorder::logs()`), `SimServer::ftp_fs()` (pre-load scripts), `terrain_grid()`, `terrain_amsl_at()`, `services::terrain_replies()` (what a GCS answers to TERRAIN_REQUEST), `dataflash::parse`, `SimFleet::new / uniform / tick / by_sysid`.

In tests, use `SimServer::tick(dt)` or `run_for(secs, tick)` without the thread, or drive `Sim` directly (`step`, `run_for`, `run_until`, `arm`, `set_mode`, `takeoff`, `guided_local`, `set_source_set`).

## Scenarios

Built-ins (`scenario::builtin_names()`):

- `gps-jam-mid-mission`: jam at 40 s, cleared at 120 s.
- `slow-spoof-drift`: spoof at 30 s with an east drift of 0.5 m/s, stopped at 150 s.
- `indoor-vio-only`: `SIM_GPS_DISABLE=1`, EK3_SRC1 set to ExtNav, and a 3 s VIO dropout at 60 s.
- `urban-canyon`: from 20 to 90 s, 9 satellites lost, 25 % dropouts and 3 m multipath.
- `adsb-crossing-traffic`: a Cessna crossing 1 km north at 150 m from 10 s and a helicopter head-on from the east at 60 m from 20 s.

File format (JSON or TOML, auto-detected by `Scenario::parse`):

```toml
name = "my-test"
description = "jam then gust"
params = [["SIM_WIND_SPD", 3.0]]
[[events]]
at_s = 30
type = "gps_jam_start"
strength = 1.0
[[events]]
at_s = 45
type = "wind_gust"
speed_m_s = 8
direction_deg = 270
duration_s = 5
```

Event types:

- GPS: `gps_jam_start/stop`, `spoof_start/stop`, `multipath_start/stop`, `urban_canyon_start/stop`
- Vision: `vio_loss_start/stop`
- Wind: `wind_gust`, `set_wind`
- Traffic: `adsb_traffic` (`icao`, `callsign`, `offset_n`, `offset_e`, `alt_m`, `heading_deg`, `speed_m_s`, `climb_m_s`, `duration_s`), `adsb_clear` (`icao`, 0 = all)
- Other: `battery_sag`, `compass_interference`, `set_param`

## CLI

```
mp-sim [--udp-out 127.0.0.1:14550 | --udp-in 0.0.0.0:14550] [--vehicle copter|plane|rover|sub]
       [--frame quad|quad+|hexa|octa|x8|y6|tri] [--terrain flat:H|slope:GN,GE|hills:A,W] [--count N]
       [--home LAT,LON,ALT] [--seed N] [--scenario NAME|FILE] [--speedup X] [--sysid N] [--duration S]
```

`--count N` runs N vehicles on the same link with sysids `--sysid` .. `--sysid`+N-1, homes 5 m apart.

## Closed-loop tests

Defined in `src/closed_loop_tests.rs` and `src/sim.rs`.

- **Hover and takeoff/land**: hover stable within 1.5 m, then guided local moves, Land, and auto-disarm.
- **AUTO mission**: completes with DO_JUMP repeats and RTL, both through the `Sim` API and through the full MAVLink mission protocol (including a dropped item that must be re-requested).
- **Fence and rally**: upload, download and clear.
- **Telemetry**: every stream is present. Parameter list, read and set work. Message interval and REQUEST_DATA_STREAM rates are checked.
- **GPS jam**: the test-as-GCS detects the jam from GPS_RAW_INT within 3 s, sends 42007 with set 2, sees the status text, and holds position within 3 m for 60 s while still in Guided.
- **No switch after a jam**: an EKF failsafe moves the vehicle to Land.
- **SmartRTL (Retrace)** under VIO with GPS jammed lands within 4 m of the start.
- **RC aux switch (option 90)**: switches between sets 1, 2 and 3.
- **Rover and plane** guided and AUTO flight.
- **UDP**: loopback in both directions.
- **Real-time thread**: start and stop.

`tests/gnssdenied_e2e.rs` closes the loop with `mp-gnssdenied`: the sim's jam, slow-spoof and urban-canyon scenarios feed its detector, health grading and fallback machine, and the resulting actions (switch set, hold, land, retrace) are executed back into the sim with timing assertions. It also runs `frame_check` against a sim VIO configured with a yaw offset, ENU-as-NED or a flipped Z and checks the suggested `VISO_ORIENT` fixes.

`tests/services_e2e.rs` covers FTP (param.pck, script upload, log CRC), log list and download with DataFlash parsing, accel / level / gyro / compass calibration, motor test and camera feedback, ADS-B traffic and capability flags, the terrain request/data/check loop, a 3-vehicle fleet, Sub dive and surface, octa / Y6 / tri flights, terrain following over a slope, guided fly-to-here items and AUTO without a mission per vehicle.

## Limitations

- The estimator is a 9-state linear KF with attitude taken from the (perfect) AHRS, not a 24-state EKF. Reported variances combine the KF test ratios, the propagated covariance and a time-since-aiding term, normalised to the ArduPilot 0..1 failsafe scale.
- The plane and rover models are point-mass or kinematic. They have no aerodynamics tables and no takeoff/landing flare tuning.
- Calibrations are protocol-exact state machines; no sensor maths is fitted (the compass report returns the simulated offsets).
- Motor test spins one motor (the `count` sequence is not run). DataFlash logs cover the common message types only, and the log list does not include the log being written.
- Terrain requests cover one grid around the vehicle; there is no on-disk terrain cache.
- Not implemented: signing, gimbal, MAVLink camera protocol beyond CAMERA_FEEDBACK.
