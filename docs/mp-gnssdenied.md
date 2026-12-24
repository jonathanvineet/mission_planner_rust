# mp-gnssdenied: GNSS-denied navigation logic

This crate is pure, deterministic logic: no I/O, no MAVLink, no threads. The GUI or `mp-core` turns telemetry into the crate's own input structs, calls the functions here, and turns the outputs (`ParamFix`, `CommandSpec`, `PositionTargetLocalNed`, `FallbackAction`) back into MAVLink. Every type is serde-serialisable, so the UI can persist it or show it.

## Modules

### `source_set`: the EKF3 source-set model

- **Types**:
  - `Axis` covers POSXY, VELXY, POSZ, VELZ and YAW.
  - `NavSource` holds the `EK3_SRCn_*` values: None, Baro, Rangefinder, GPS, Beacon, OptFlow, ExtNav, WheelEncoder, GSF, and GPS with compass fallback.
  - `SourceSet` and `SourceSets` are built with `from_params`, using ArduPilot defaults for missing parameters.
  - `SourceSetKind` classifies a set as GPS, ExtNav, OpticalFlow, Mixed or Unused.
  - `describe()` returns human-readable text.
- **`validate(params) -> Vec<Issue>`** returns severity-graded problems with one-click `ParamFix`es. It checks:
  - ExtNav selected but `VISO_TYPE=0`
  - optical flow selected without `FLOW_TYPE`
  - rangefinder height without `RNGFND1_TYPE`
  - mixed GPS and ExtNav without `EK3_SRC_OPTIONS` bit 0
  - no RC switch (option 90) and no way to switch
  - YAW=ExtNav without a VISO yaw source, and similar
- **`ext_nav_preset(set, use_baro)`**: the parameter set for a VIO/SLAM source set.
- **Switching**:
  - `switch_command(set)` returns `CommandSpec { command: 42007, params }`.
  - `rc_pwm_to_set(pwm)`: below 1200 → 1, above 1800 → 3, otherwise 2.
  - `parse_source_set_text` reads "EKF3 IMU0 source set N" status text.
- **`ActiveSourceTracker`** infers the active set, because ArduPilot does not report it in any message. It works from:
  - commands sent and their acks, with a 3 s timeout
  - STATUSTEXT
  - RC_CHANNELS on the option-90 channel

  It emits `TrackerEvent::{Changed, Rejected, TimedOut}`.

### `health`: estimator health grading

- **Inputs**: `EstimatorHealth` takes `EkfSample` (EKF_STATUS_REPORT), `InnovationSample`, `VisionSample` (ODOMETRY or VISION_POSITION_ESTIMATE, with quality, features and `reset_counter`) and `GpsRefSample`.
- **Output**: `report(now) -> HealthReport { grade: Green/Amber/Red, reasons, metrics }`.
- **What it grades**: EKF variances against 0.5/0.8, flags, vision rate (15/5 Hz), latency (150/300 ms), jitter, quality, feature count, resets, and drift against GPS while GPS is still good (2/5 m).
- **Plotting**: `series(Channel)` returns ring-buffered time series for the plots.

### `wizard`: GNSS-denied setup wizard

The steps run in this order:

1. `EkfOrigin`
2. `Ek3SourceParams`
3. `VisoParams`
4. `CameraExtrinsics` (`VISO_POS_*`, `VISO_ORIENT`)
5. `LidarExtrinsics`
6. `VisionRate`
7. `TimeSync` (latency, jitter, `VISO_DELAY_MS`)
8. `FrameSanity`

Each step has a title and instructions. `check_step` and `run` take `params` plus `WizardTelemetry` and return a `StepResult`. A result can be Pass, Warn, Fail, Pending or Skipped, and carries fixes. `next_step` and `overall` drive the UI.

### `frame_check`: frame-convention diagnosis

`diagnose(&[MotionPair], params)` fits a 2-D rotation, mirror, scale and Z sign between the motion you actually made and the motion the vehicle reported. It detects:

- ENU sent as NED (mirrored)
- yaw offsets, with a suggested `VISO_ORIENT` or a companion-side fix
- Z flipped
- scale errors
- inconclusive data

### `prearm`: GNSS-denied pre-arm checklist

- `evaluate(PreArmInput, PreArmConfig)` checks (`PreArmCheck`):
  - odometry rate of at least 15 Hz
  - map initialised
  - EKF using ExtNav
  - EKF position OK
  - EKF origin set
  - vision quality of at least 50
  - the move-by-hand test has passed
- `MoveByHandTest` guides the user through the moves "carry 1 m N, 1 m E, raise 0.5 m". It records actual against reported motion and produces a `MoveTestResult` that includes a `FrameDiagnosis`.

### `planning`: local-frame planning without GPS

- **Maps**: `OccupancyGrid` uses rows for north and columns for east, with the origin at the SW corner. Loaders:
  - ROS `map_server` YAML plus PGM (P2/P5, 8- and 16-bit, `negate`, thresholds). Yaw must be 0.
  - Grayscale PNG and other images via the `image` crate.
- **Constraints**:
  - `Geofence` is a polygon or cylinder, inclusion or exclusion.
  - `NoGoVolume` is a box or cylinder with depth limits.
  - Altitude limits.
  - Constraints are saved and loaded as JSON or TOML.
- **`LocalPlanner::plan(start, goal)`**: 8-connected A* on the inflated grid, then line-of-sight smoothing, then validation against fences, volumes and limits.
- **Output**: `to_position_targets` turns the path into `PositionTargetLocalNed` specs. These use `MAV_FRAME_LOCAL_NED` with type mask 3576 (position only) or 2552 (position plus yaw), and the yaw mode can be Ignore, FaceTravel or Fixed.

### `gps_degradation`: GPS jamming/spoofing detector with hysteresis

`GpsDegradationDetector` takes GPS, VO, accelerometer and baro samples. Its findings (`FindingKind`):

- `FixLost`
- `SatelliteCollapse`
- `HdopHigh`
- `Jamming` (receiver indicator)
- `PositionJump`
- `VelocityInconsistent` (GPS velocity against integrated accelerometer)
- `GpsVoDisagreement` (GPS against VO divergence)
- Spoofing signatures: `SpoofConsistentOffset` (slow drift), `SpoofAccelMismatch`, `SpoofAltitudeAnomaly` (against baro) and `SpoofClockAnomaly` (GPS time jumps)

It raises `AlertLevel` (Normal, Caution, Warning, Critical) after `raise_s` (0.6 s) and clears it only after `clear_s` (5 s) of clean data.

### `fallback`: what to do when GPS goes bad

- **`FallbackPolicy`**:
  - `Hold`
  - `Land`
  - `Retrace` (follow `Breadcrumbs` back)
  - `SwitchSource(set)`
- **`FallbackMachine::update(now, &DegradationStatus, pos) -> Vec<FallbackAction>`** engages once the alert reaches `trigger` (Warning). It emits SwitchSourceSet, Hold, Land, FollowPath or Notify. If `auto_recover` is set, it switches back to GPS once the alert has stayed clear.

## Wiring it to a link (done by the GUI/core)

| Input struct | MAVLink source |
|---|---|
| `EkfSample` | EKF_STATUS_REPORT |
| `VisionSample` | ODOMETRY / VISION_POSITION_ESTIMATE (`reset_counter`, `quality`) |
| `GpsSample` | GPS_RAW_INT (+ GPS2_RAW, `jamming_state` from GPS_RAW_INT extensions where available) |
| `AccelSample` | SCALED_IMU / RAW_IMU / HIGHRES_IMU |
| `BaroSample` | SCALED_PRESSURE or VFR_HUD alt |
| `ActiveSourceTracker` | COMMAND_ACK, STATUSTEXT, RC_CHANNELS |

| Output | MAVLink |
|---|---|
| `CommandSpec` | COMMAND_LONG (42007, param1 = set) |
| `ParamFix` | PARAM_SET |
| `PositionTargetLocalNed` | SET_POSITION_TARGET_LOCAL_NED |

`mp-sim` implements every one of these messages on the vehicle side, including 42007, the option-90 RC switch and the "source set N" status text. The two crates are tested end to end in `crates/mp-sim/tests/gnssdenied_e2e.rs`: a test GCS converts GPS_RAW_INT, ODOMETRY, EKF_STATUS_REPORT and VFR_HUD into detector / health inputs, runs the fallback machine, and executes its actions back into the sim (42007 + VIO baseline reset, LOITER for Hold, LAND, GUIDED breadcrumb retrace). Asserted outcomes: jam alert in under 2 s, position held within 3 m on VIO for 60 s, retrace ends within 4 m of the start, slow spoof caught within 20 s by VO disagreement, urban canyon degrades health and triggers Hold, a healthy flight raises no alert, and `frame_check::diagnose` suggests `VISO_ORIENT` 2 / 4 and flags mirrored / Z-flipped frames for a mis-configured sim VIO.

## Does any GCS implement MAV_CMD_SET_EKF_SOURCE_SET (42007)?

Research done in December 2026: **No GCS is known to implement it.**

- ArduPilot's own "EKF Source Selection and Switching" page says that no GCSs are currently known to implement `MAV_CMD_SET_EKF_SOURCE_SET`. It recommends switching with an auxiliary RC switch (`RCx_OPTION = 90`) or a Lua script, both of which run onboard.
- No evidence was found that Mission Planner or QGroundControl exposes it in their UIs. Forum threads asking how to switch GPS to non-GPS over MAVLink are answered with "send the command yourself (pymavlink / MAVProxy) or use RC/Lua".
- 42007 exists only in the ArduPilot dialect (`ardupilotmega.xml`), not in `common.xml`.
- No MAVLink message reports which source set is active. A GCS has to infer it from the command ack, the "EKF3 IMU0 source set N"-style STATUSTEXT, or the position of the RC aux switch. That is why `ActiveSourceTracker` exists.

Sources:

- https://ardupilot.org/copter/docs/common-ekf-sources.html
- https://ardupilot.org/copter/docs/common-non-gps-to-gps.html
- https://discuss.ardupilot.org/t/gps-to-non-gps-with-mavlink/96576
- https://discuss.ardupilot.org/t/ekf-source-switching/142580

This makes source-set switching a differentiator for this GCS. The `source_set` module gives the GUI everything it needs: a validator, presets, a switch command and tracking.

## Limitations

- ROS maps with a non-zero origin yaw are rejected rather than rotated.
- The health thresholds are fixed defaults (configurable in `HealthThresholds`), not learned from the vehicle.
- The detector does not decode GNSS signal-level data (C/N0, AGC). It works from navigation-level telemetry plus the `jamming_indicator` when the receiver reports one.
- The planner is 2-D A* on a grid with altitude constraints, not a full 3-D planner.
