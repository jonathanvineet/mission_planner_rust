# mp-sim: built-in SITL-style simulator

`mp-sim` simulates a vehicle that behaves like ArduPilot over MAVLink, with no ArduPilot install needed. The GUI can fly against it, tests run it faster than real time, and Mission Planner, QGroundControl or MAVProxy can connect to it over UDP, the same way they connect to SITL. The scenarios focus on GNSS-denied flight: jamming, spoofing, urban canyons and VIO loss.

For a given `SimConfig::seed` a run is fully deterministic. It uses a seeded `StdRng`, a fixed physics step and no wall-clock reads in the loop.

## Layers

| Module | What it does |
|---|---|
| `geo` | `Lla`, flat-earth NED offsets, e7 conversions, angle wrapping, saturating casts |
| `physics` | `CopterModel` (quad-X, motor lag, thrust curve `MOT_THST_EXPO`, drag, yaw torque), `PlaneModel` (point-mass with bank and flight path, stall), `RoverModel` (bicycle), `Turbulence`, `Battery` (SoC, internal resistance, sag) |
| `sensors` | IMU (bias and noise), baro, mag (interference), GPS at 5 Hz (jamming, spoofing drift, urban satellite loss and dropouts, multipath), rangefinder, optical flow, `ExtNavSensor` for VIO and LiDAR-SLAM (rate, latency, drift, scale error, frame mistakes, loss and `reset_counter`) |
| `estimator` | Simplified EKF3. Three source sets from `EK3_SRCn_*`, innovation gating, glitch reset, CONST_POS_MODE after aiding is lost, EKF_STATUS_REPORT variances and flags, ext-nav alignment on source switch, "EKF3 IMU0 source set N" text |
| `controller` | Cascaded copter position, velocity, attitude and rate controller; plane L1-like guidance and loiter; rover guidance |
| `autopilot` | ArduCopter-like logic: modes (Stabilize, AltHold, Auto, Guided, Loiter, RTL, Land, PosHold, Brake, SmartRTL, mapped to plane and rover numbers), pre-arm checks, arm/disarm with force 21196, auto-disarm, AUTO mission executor (TAKEOFF, WAYPOINT, LOITER_*, LAND, RTL, DO_JUMP, DO_CHANGE_SPEED, ...), RTL state machine with rally points, SmartRTL breadcrumbs, failsafes (battery, GCS, EKF, fence) |
| `mission` | `MissionItem` (INT and float conversions, frame-aware locations) and `MissionStore` (mission, fence, rally) |
| `params` | `ParamStore`, about 140 named ArduPilot parameters plus the RC1-16 groups with types (EK3_SRC*, VISO_*, FS_*, BATT_*, FENCE_*, WPNAV_*, RCn_*, SRn_*, plus `SIM_*`) |
| `scenario` | JSON or TOML scenario files, built-ins, `ScenarioRunner`, `Environment` |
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
    - Accepted without side effects: PREFLIGHT_CALIBRATION, REBOOT, DO_SET_SERVO, DO_SET_RELAY
  - Other messages: SET_MODE, REQUEST_DATA_STREAM, SET_POSITION_TARGET_LOCAL_NED (LOCAL_NED / LOCAL_OFFSET_NED / BODY_* frames, position or velocity), SET_POSITION_TARGET_GLOBAL_INT, RC_CHANNELS_OVERRIDE (including the `RCx_OPTION=90` EKF source switch), MANUAL_CONTROL, SET_GPS_GLOBAL_ORIGIN, TIMESYNC.
- **Outbound streams**:
  - The list: HEARTBEAT, SYS_STATUS, SYSTEM_TIME, GPS_RAW_INT, ATTITUDE, LOCAL_POSITION_NED, GLOBAL_POSITION_INT, SERVO_OUTPUT_RAW, MISSION_CURRENT, NAV_CONTROLLER_OUTPUT, RC_CHANNELS, VFR_HUD, OPTICAL_FLOW (when `FLOW_TYPE` != 0), DISTANCE_SENSOR, BATTERY_STATUS, EKF_STATUS_REPORT, VIBRATION, HOME_POSITION, VISION_POSITION_ESTIMATE and ODOMETRY (sent from compid 197 as the companion would, when `VISO_TYPE` != 0), GPS_GLOBAL_ORIGIN, AUTOPILOT_VERSION.
  - Rates come from the `SR0_*` groups and can be overridden per message with SET_MESSAGE_INTERVAL.
  - Event messages: STATUSTEXT, COMMAND_ACK, MISSION_ITEM_REACHED, MISSION_ACK.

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

In tests, use `SimServer::tick(dt)` or `run_for(secs, tick)` without the thread, or drive `Sim` directly (`step`, `run_for`, `run_until`, `arm`, `set_mode`, `takeoff`, `guided_local`, `set_source_set`).

## Scenarios

Built-ins (`scenario::builtin_names()`):

- `gps-jam-mid-mission`: jam at 40 s, cleared at 120 s.
- `slow-spoof-drift`: spoof at 30 s with an east drift of 0.5 m/s, stopped at 150 s.
- `indoor-vio-only`: `SIM_GPS_DISABLE=1`, EK3_SRC1 set to ExtNav, and a 3 s VIO dropout at 60 s.
- `urban-canyon`: from 20 to 90 s, 9 satellites lost, 25 % dropouts and 3 m multipath.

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
- Other: `battery_sag`, `compass_interference`, `set_param`

## CLI

```
mp-sim [--udp-out 127.0.0.1:14550 | --udp-in 0.0.0.0:14550] [--vehicle copter|plane|rover]
       [--home LAT,LON,ALT] [--seed N] [--scenario NAME|FILE] [--speedup X] [--sysid N] [--duration S]
```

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

## Limitations

- The estimator is a complementary filter shaped like EKF3, not a 24-state EKF. The reported variances are heuristic, normalised to the ArduPilot 0..1 failsafe scale.
- The plane and rover models are point-mass or kinematic. They have no aerodynamics tables and no takeoff/landing flare tuning.
- Multicopter is quad-X only. There is no terrain model (rangefinder height is height above flat ground).
- Not implemented: MAVLink FTP, log download, signing, gimbal and camera.
