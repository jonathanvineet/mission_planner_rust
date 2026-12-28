# Mission Planner RS implementation audit

Reviewed `1af91f4`, 11 commits after `e982ed9`, against the supplied feasibility study. Local HEAD matched GitHub main. [CI](https://github.com/jonathanvineet/mission_planner_rust/actions/runs/51632125944) passed formatting, lint and workspace tests on Windows, Ubuntu and macOS. Cargo was unavailable locally. Runtime performance, physical devices and upstream compatibility remain unverified. This inventory covers the roadmap, not every feature in an upstream Mission Planner release.

**Present** means the application has a code path for the stated feature. **Partial** means a named part is missing or limited. **Library only** means code exists without the corresponding desktop workflow. **Missing** means no implementation was found in this checkout.

## Changes since the previous review

The desktop gained DroneCAN management, camera controls, serial and UDP NMEA output, and a bootloader port prompt. The simulator gained a [nine-state Kalman filter](../crates/mp-sim/src/kf.rs) and revised AUTO and guided mission behavior. The repository added [backend documentation](missionplanner.md), [contributor guidance](../CONTRIBUTING.md), a [license](../LICENSE), a [changelog](../CHANGELOG.md) and a [Rust 1.101.0 pin](../rust-toolchain.toml).

### Hardware fixes since the review

The [hardware hook](../crates/missionplanner/src/hw_hook.rs) and [DroneCAN service client](../crates/mp-hw/src/dronecan/service.rs) now have memory-link regression coverage. A subsequent Windows run with Rust 1.101.0 passed all 776 workspace tests, including four new regression tests. Physical device validation remains open.

1. **DroneCAN target selection.** Link, vehicle and bus changes invalidate cached parameters, pending responses and firmware selections. Incoming frames must match the monitored autopilot and bus.
2. **Camera command confirmation.** Camera controls wait for the addressed component to acknowledge the request. Rejections and timeouts produce errors. Capture status updates reconcile the displayed state.
3. **Camera isolation.** The selected camera component has its own recording state, streams and image count. Switching vehicle or disconnecting clears those records.

## First milestone

The desktop already handles telemetry and can issue vehicle commands. The study calls for a read-only first release, a headless client and a repeatable demonstration against real ArduPilot SITL. Those are the main gaps. The [desktop entry point](../crates/missionplanner/src/main.rs) switches between live and demo backends. The [simulator CLI](../crates/mp-sim/src/bin/mp-sim.rs) acts as the vehicle.

| P0 capability | State | Evidence and remaining work |
|---|---|---|
| Serial, TCP, UDP and MAVLink 1/2 | Present | [Link workers](../crates/mp-mavlink/src/link.rs) and [framing](../crates/mp-mavlink/src/framing.rs) handle connections and messages. Exercise reconnects on physical serial devices and both target OSes. |
| Discovery and vehicle selection | Present | [VehicleManager](../crates/mp-core/src/vehicle.rs) discovers autopilot heartbeats by system ID per link. Test duplicate system IDs across links and independent component state. |
| Telemetry, instruments and diagnostics | Partial | [Flight Data](../crates/mp-app/src/ui/data.rs) and [HUD](../crates/mp-app/src/ui/hud.rs) consume snapshots. [Conversion](../crates/missionplanner/src/convert.rs) turns missing voltage, temperature, current and RSSI into zero. Carry validity and sample age through to the display. |
| Read-only operating mode | Missing | The [worker](../crates/missionplanner/src/worker.rs) routes commands to hooks and directly handles control and parameter writes. Enforce a monitoring policy across both paths, including automated actions. Test outbound traffic while preserving telemetry and parameter requests. |
| Interactive map | Present | [Walkers map](../crates/mp-app/src/ui/map.rs) has OSM tiles, overlays, disk caching and a grid fallback. Offline basemaps are a separate P1 gap. |
| Telemetry recording and replay | Present | [Tlog support](../crates/mp-mavlink/src/tlog.rs) and [worker](../crates/missionplanner/src/worker.rs) implement record, open, speed, pause and stop. Compare replay against a reference recording with known timestamps. |
| Parameter inspection | Present | [Protocol](../crates/mp-core/src/params/mod.rs), [metadata](../crates/mp-core/src/params/metadata.rs) and [configuration UI](../crates/mp-app/src/ui/config.rs) cover retrieval, search, metadata and visible-row rendering. Test against multiple firmware versions. |
| Headless GCS | Missing | [Core vehicle sessions](../crates/mp-core/src/vehicle.rs) are reusable. [LiveBackend](../crates/missionplanner/src/live.rs) imports UI-owned contracts. Add a CLI using the same telemetry processing and verify it builds without the GUI. |
| ArduPilot SITL | Partial | The [integration test](../crates/missionplanner/tests/ardupilot_sitl.rs) launches ArduCopter and exercises the live desktop backend over TCP. Linux CI targets ArduCopter 4.6.3. The [desktop simulation hook](../crates/missionplanner/src/sim_hook.rs) starts the Rust simulator. Broader SITL coverage remains open. |
| Windows and Linux builds | Present | [CI](../.github/workflows/ci.yml) defines formatting, lint, tests and release builds for both, plus macOS. Verify actual workflow results and smoke-test packaged binaries. |
| Bounded memory and measured performance | Partial | Shared snapshots default to 15 Hz. [Frame subscriptions](../crates/mp-mavlink/src/lib.rs) and the [command channel](../crates/missionplanner/src/live.rs) are unbounded. The worker discards oldest pending events on overflow without checking importance. Test slow consumers and preserve operation results and critical alerts. |

## Planning, configuration and analysis

| P1 capability | State | Evidence and remaining work |
|---|---|---|
| Offline mission editor | Present | [Editor](../crates/mp-app/src/ui/plan.rs) supports waypoint, fence and rally editing, undo/redo, survey tools and terrain views. Add explicit local-versus-vehicle differences and firmware-specific validation. |
| Mission exchange | Partial | [Protocol](../crates/mp-core/src/mission.rs) supports upload and download. The [GUI file code](../crates/mp-app/src/mission.rs) and [geospatial parsers](../crates/mp-geo/src/waypoint_file/mod.rs) are separate. Test the actual desktop import/export path against WPL, QGC plan and KML fixtures, including unsupported items and altitude frames. |
| Configuration and calibration | Partial | [Parameter editor](../crates/mp-app/src/ui/config.rs) supports pending edits and bitmasks. [Setup](../crates/mp-app/src/ui/setup.rs) and [calibration](../crates/mp-core/src/calibration.rs) cover accelerometer, compass and radio workflows. Verify cancellation, disconnects and readback. A durable confirmed-change history was not found. |
| Offline imagery and terrain | Partial | [Terrain service](../crates/missionplanner/src/terrain.rs) supports SRTM. Add licensed offline tile packages, provider selection and configurable cache limits. Verify operation with networking disabled and an empty cache. |
| DataFlash and telemetry analysis | Partial | [Log viewer](../crates/mp-app/src/ui/logs.rs) supports field plots, analysis and downloads. [Loader](../crates/mp-logs/src/lib.rs) reads the entire file. Add indexed, incremental access. [Snapshot conversion](../crates/missionplanner/src/convert.rs) samples every nth point before plot decimation, which can hide brief peaks. |
| Log exports | Library only | [CSV and KML writers](../crates/mp-logs/src/export.rs) exist. No corresponding export action was found in the desktop log viewer. |

## Additional features

| Area | State | Evidence and remaining work |
|---|---|---|
| GNSS-denied navigation | Present | [Live hook](../crates/missionplanner/src/gnss_hook.rs) and [screen](../crates/mp-app/src/ui/gnss.rs) cover EKF sources, health, setup, checklist, local goals, alerts and fallback. [Known limits](mp-gnssdenied.md#limitations) include 2-D planning and rotated ROS maps. Validate stale input handling and source transitions independently. |
| Built-in simulation | Present | [Service tests](../crates/mp-sim/tests/services_e2e.rs) cover FTP, log downloads, calibration, camera feedback, terrain and fleets. [Remaining limits](mp-sim.md#limitations) include signing, gimbal support, full camera emulation and simplified dynamics. |
| Firmware management | Partial | [Hardware integration](../crates/missionplanner/src/hw_hook.rs) includes manifest selection, port discovery and prompting, upload and fake bootloader tests. [Known gaps](mp-hw.md#known-gaps) include OTP certificate verification. Keep installation outside the initial monitoring release. |
| Live video | Partial | The [Camera/Video page](../crates/mp-app/src/ui/tools.rs) lists stream URLs and provides capture, trigger and recording controls. Embedded decoding and playback remain missing. |
| Advanced geography | Partial | [Geospatial library](../crates/mp-geo/src/lib.rs) includes coordinate transforms, survey patterns and terrain. [Gaps](mp-geo.md) include SHP/DXF import, DTED/GeoTIFF, some complex plan items and survey options. |
| Peripherals and traffic | Present | [Hardware hook](../crates/missionplanner/src/hw_hook.rs) integrates joystick, SiK radio, antenna tracker and ADS-B features. Verify each against supported devices. |
| DroneCAN | Present | The [live hook](../crates/missionplanner/src/hw_hook.rs) supports monitoring, restart, parameter list/set/save/erase and firmware update. Extend the existing library fake-node tests to complete desktop workflows. [Device validation remains open](missionplanner.md#gaps). |
| Scripts and extensions | Partial | [Worker](../crates/missionplanner/src/worker.rs) manages onboard scripts. [Backend hooks](../crates/missionplanner/src/hooks.rs) are compiled in. No external plugin host was found. |
| Fleet and tools | Present | [Tools hook](../crates/missionplanner/src/tools_hook.rs) includes formation following, group commands, Follow Me, NMEA output over serial/UDP and geotagging. Export produces `location.txt`. JPEG EXIF GPS writeback is absent. |
| ROS 2 and Gazebo | Partial | The [Iris launch guide](ros2-gazebo.md) covers an external ROS 2/Gazebo session with MAVLink attachment from the Simulation tab and a headless smoke test. ROS topic display and app-managed sessions remain open. |

## Recommended verification order

1. Retain the [CI checks](../.github/workflows/ci.yml) and add the regression cases above. Pin an upstream Mission Planner revision for behavioral comparisons.
2. Exercise a read-only CLI and desktop against the same pinned ArduPilot SITL session. Compare discovery, heartbeat loss, stale measurements, parameter retrieval, reconnection and replay. Capture outgoing messages to verify the monitoring policy.
3. Reuse [lossy-link tests](../crates/mp-core/tests/sim_interop.rs) and [live-backend tests](../crates/missionplanner/src/e2e_tests.rs). Add reference files, slow consumers, cancellation, large logs and long-duration workloads. The built-in simulator is useful for repeatability but cannot establish ArduPilot compatibility by itself.
4. Measure the study targets under documented workloads. Headless memory below 40 MiB, idle desktop below 120 MiB, maps without video below 250 MiB, startup below 3 seconds, p95 telemetry-to-display latency below 100 ms and 60 FPS during interaction where supported. Track memory growth over time. Compare the same workloads with Mission Planner and QGroundControl. No measured baseline was found.
5. Complete the dependency review, verify experimental-build labeling in the packaged UI and record controlled bench results. Treat Raspberry Pi and Jetson as separate hardware validation targets.
