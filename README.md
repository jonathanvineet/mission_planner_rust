<div align="center">

<img src="packaging/icon/out/icon-128.png" width="112" alt="Mission Planner RS icon">

# Mission Planner RS

**A fast, crash-resistant ground control station for ArduPilot, rebuilt from the ground up in Rust,
with first-class support for flying without GPS.**

[![CI](https://github.com/jonathanvineet/mission_planner_rust/actions/workflows/ci.yml/badge.svg)](https://github.com/jonathanvineet/mission_planner_rust/actions/workflows/ci.yml)
[![License: GPL v3](https://img.shields.io/badge/license-GPLv3-blue.svg)](LICENSE)
![Rust](https://img.shields.io/badge/rust-2024%20edition-orange.svg)
![Platforms](https://img.shields.io/badge/platforms-Windows%20%7C%20macOS%20%7C%20Linux-lightgrey.svg)
![Tests](https://img.shields.io/badge/tests-772%20passing-brightgreen.svg)

[Features](#features) · [GNSS-denied](#gnss-denied-navigation) · [Quick start](#quick-start) ·
[Simulator](#built-in-simulator) · [Architecture](#architecture) · [Docs](#documentation) · [Status](#project-status)

</div>

---

## Why this exists

[ArduPilot Mission Planner](https://github.com/ArduPilot/MissionPlanner) is the most complete ground
control station (GCS) for ArduPilot vehicles. It is also a large C#/WinForms application. Mission Planner RS
re-implements that feature set in Rust as a native desktop app for Windows, macOS and Linux:

- **Fast.** Native code with a GPU-rendered immediate-mode UI ([egui](https://github.com/emilk/egui)). All I/O runs
  on worker threads, so the interface never freezes on a slow link.
- **Hard to crash.** Library crates deny `unwrap`, `expect` and `panic!`. Every parser for wire data and files is
  fuzzed with property tests. Each UI panel is isolated, so a fault shows an error box instead of closing the app.
- **Built for GPS-denied flight.** It includes estimator tooling, EKF source switching, frame-mistake detection and
  GPS-degradation fallbacks, which other GCS software does not provide.
- **Testable without hardware.** It ships a deterministic simulator that speaks ArduPilot MAVLink, including
  GPS-jamming, spoofing and visual-odometry failure scenarios.

## Features

### Flight Data
- Artificial-horizon HUD with pitch ladder, roll arc, heading, speed and altitude tapes, vertical speed, mode, armed
  state, battery, GPS and EKF/vibration indicators
- Moving color map (OpenFreeMap / OpenStreetMap) with vehicle, trail, home, mission, fence, rally points and ADS-B traffic. Right-click
  gives **Fly to here** and **Set home**
- Quick tab, Actions (modes, arm/disarm, Auto/Loiter/RTL, set waypoint, change speed/altitude), gauges, full status,
  servo/relay control, telemetry log record/playback, messages and Lua scripts

### Flight Planning
- Click-to-add and drag-to-edit waypoints. Every `MAV_CMD` is available, with parameter labels from Mission Planner's
  command table
- Mission, geofence (inclusion/exclusion polygons and circles) and rally editing. Read/write to the vehicle using the
  modern and legacy protocols
- **Survey grid** ported from Mission Planner: camera database, GSD↔altitude, overlap/sidelap, auto best angle,
  crosshatch and lead-in. Also corridor scan, circle and spiral patterns
- Files: `.waypoints` (QGC WPL 110, byte-identical to Mission Planner), QGC `.plan`, KML/KMZ, `.poly`, `.fen`,
  `.ral` and CSV
- Terrain profile from SRTM, terrain-clearance checks, distance/ETA estimates and undo/redo

### Setup & Configuration
- Firmware install: board detection, the official ArduPilot manifest, and a full PX4/ArduPilot serial bootloader
  implementation with CRC verification
- Frame class/type with diagrams for every ArduCopter motor matrix. Table-driven motor test
- Accelerometer (6-position), compass (onboard calibration), radio, ESC, level, gyro, baro and airspeed calibration
- Flight modes, failsafes and optional hardware: battery monitor, rangefinder, airspeed, optical flow, GPS, serial
  ports, CAN and OSD
- Full parameter editor with ArduPilot metadata (ranges, units, enums, bitmasks), search, compare, load/save and
  reset. Fast parameter download over MAVLink FTP
- Tuning pages per vehicle type: Copter, Heli, Plane (TECS/L1), QuadPlane, Rover and Sub

### Hardware & Integrations
- **Connections:** serial with baud auto-detect, UDP (server/client), TCP (client/server), several simultaneous
  links, MAVLink forwarding/mirroring and MAVLink 2 signing
- **SiK / RFD telemetry radios:** local and remote settings, radio firmware upload and AES keys
- **DroneCAN** over MAVLink: node list, node parameters and node firmware update
- Joystick/gamepad control, ADS-B traffic with collision-threat levels, antenna tracker, cameras and video streams
- MAVLink Inspector, Follow-Me (NMEA GPS input), NMEA output, multi-vehicle swarm/formation control, geotagging
  photos from logs, terrain server for terrain-following missions, and text-to-speech alerts

### Logs
- DataFlash `.bin`/`.log` and telemetry `.tlog` parsing, field browser and plotting, CSV/KML export, log download
  from the vehicle
- Automatic analysis with Mission Planner's LogAnalyzer checks: vibration, compass, GPS, EKF, power/brownout, motors
  and errors

## GNSS-denied navigation

This is the project's main differentiator: tooling for vehicles that navigate with visual odometry, LiDAR SLAM,
optical flow or other external sources when GPS is unavailable or untrusted.

| Capability | What it does |
|---|---|
| **Navigation source panel** | Shows ArduPilot EKF3's three position/velocity source sets in plain language, highlights the active one and switches between them with `MAV_CMD_SET_EKF_SOURCE_SET` (42007). ArduPilot's documentation notes no ground station implementing this command ([research notes](docs/mp-gnssdenied.md)). |
| **Estimator health** | Live plots of EKF variances and innovations, VIO tracking quality, feature count, update rate, latency and drift, graded green/amber/red with reasons. |
| **Setup wizard** | Checks EKF origin, external-navigation parameters, camera/LiDAR extrinsics and time sync. It detects **NED/ENU frame mistakes** (ENU sent as NED, flipped Z, yaw offset) and proposes the exact parameter fix. |
| **Pre-arm checklist** | Odometry streaming rate, map initialized, EKF using external nav, origin set, plus a guided **move-by-hand test** that checks the reported pose follows real motion. |
| **Local-frame planning** | Click goals on a SLAM occupancy map (ROS PGM/YAML) or an imported floor plan. Add geofences and 3-D no-go volumes. A* routing sends targets in Guided mode (`SET_POSITION_TARGET_LOCAL_NED`). |
| **GPS degradation alerts** | Detects jumps, GPS↔VO disagreement, satellite/HDOP collapse, jamming and spoofing patterns, with hysteresis. Runs a configurable fallback: **Hold**, **Land**, **Retrace** (breadcrumb return) or **Switch source set**. |

These features are covered by closed-loop tests against the simulator. In one test, GPS is jammed mid-mission, the
detector raises an alert within its time budget, the GCS switches the EKF to the VIO source set, and the vehicle stays
within 3 m of its track for 60 seconds.

## Quick start

### Prerequisites
- [Rust](https://rustup.rs) (stable, 2024 edition)
- **Linux only:** `sudo apt install libudev-dev pkg-config libxkbcommon-dev libgtk-3-dev libwayland-dev`

### Build and run
```sh
git clone https://github.com/jonathanvineet/mission_planner_rust.git
cd mission_planner_rust

cargo run --release -p missionplanner              # the ground control station
cargo run --release -p missionplanner -- --demo    # explore the UI with animated demo data
```

### Connect to a vehicle
Choose a connection in the top bar and press **Connect**. Connection strings follow Mission Planner and MAVProxy
conventions:

| Link | Example |
|---|---|
| USB / telemetry radio | `COM3:57600`, `/dev/ttyUSB0:115200`, or `COM3` for auto-baud |
| UDP (listen) | `udp:0.0.0.0:14550` |
| UDP (send) | `udpout:192.168.1.10:14550` |
| TCP | `tcp:127.0.0.1:5760`, `tcpin:0.0.0.0:5760` |
| Log replay | `flight.tlog`, `tlog:flight.tlog@4` |

## ROS 2 and Gazebo

For ArduPilot SITL with Gazebo physics and ROS 2 topics, use the [Iris runway launch guide](docs/ros2-gazebo.md).

## Built-in simulator

The GCS can start a simulator from its **Simulation** tab. It also runs headless, and Mission Planner, QGroundControl
or MAVProxy can connect to it:

```sh
cargo run --release -p mp-sim --bin mp-sim -- --vehicle copter --frame hexa --scenario gps-jam-mid-mission
cargo run --release -p mp-sim --bin mp-sim -- --count 3 --terrain hills:20,300 --speedup 4
cargo run --release -p mp-sim --bin mp-sim -- --help
```

- Vehicles: multicopter (quad, hexa, octa, X8, Y6, tri), plane, rover and sub, with ArduPilot mode tables
- Sensors with noise and bias: IMU, baro, compass, GPS, rangefinder, optical flow, VIO and LiDAR-SLAM pose
- 9-state Kalman-filter estimator with three EKF3-style source sets
- Autopilot: arming checks, failsafes, geofence, AUTO missions, RTL/SmartRTL, Guided local/global targets, MAVLink
  FTP, DataFlash logging and log download, calibration handshakes, terrain protocol
- Scenarios (JSON/TOML, timed events): `gps-jam-mid-mission`, `slow-spoof-drift`, `indoor-vio-only`,
  `urban-canyon`, `adsb-crossing-traffic`
- Deterministic for a given seed, and runs faster than real time

## Architecture

```mermaid
flowchart TD
    APP["missionplanner<br/><sub>application + LiveBackend</sub>"] --> UI["mp-app<br/><sub>egui user interface</sub>"]
    APP --> CORE["mp-core<br/><sub>vehicle protocols</sub>"]
    APP --> SIM["mp-sim<br/><sub>simulator</sub>"]
    APP --> GD["mp-gnssdenied<br/><sub>GNSS-denied logic</sub>"]
    APP --> HW["mp-hw<br/><sub>firmware · radios · CAN</sub>"]
    APP --> LOGS["mp-logs<br/><sub>log parsing & analysis</sub>"]
    CORE --> LINK["mp-mavlink<br/><sub>transports & framing</sub>"]
    CORE --> GEO["mp-geo<br/><sub>geodesy · files · survey</sub>"]
    SIM --> LINK
    HW --> LINK
```

| Crate | Responsibility |
|---|---|
| [`mp-mavlink`](docs/mp-mavlink.md) | Serial/UDP/TCP transports, MAVLink v1/v2 framing with resync, signing, link manager and routing, tlogs, fault injection |
| [`mp-core`](docs/mp-core.md) | Vehicle state, parameters, missions/fence/rally, commands, calibration, FTP, log download, terrain server, swarm |
| [`mp-geo`](docs/mp-geo.md) | WGS84 geodesy, UTM/MGRS, waypoint file formats, survey grid, SRTM terrain, geofence math |
| [`mp-gnssdenied`](docs/mp-gnssdenied.md) | Source sets, estimator health, setup wizard, frame checks, pre-arm, local planning, degradation detection and fallbacks |
| [`mp-sim`](docs/mp-sim.md) | Physics, sensors, estimator, autopilot behaviour, MAVLink server, scenario engine |
| [`mp-logs`](docs/mp-logs.md) | DataFlash and tlog parsing, plotting data, export, automatic analysis |
| [`mp-hw`](docs/mp-hw.md) | Firmware flashing, SiK radios, joystick, ADS-B, antenna tracker, DroneCAN, cameras |
| [`mp-app`](docs/mp-app.md) | All screens, behind a `Backend` trait. Includes a demo backend |
| [`missionplanner`](docs/missionplanner.md) | The shipped binary: wires the UI to real links, the simulator and the hardware crates |

Design rules, all enforced in code review and CI: no panics on external data, no blocking on the UI thread, SI units
internally, coordinate frames encoded in types (`Lla`, `Ned`, `Enu`), and every public function tested. See
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Testing

```sh
cargo test --workspace                               # 772 tests
cargo clippy --workspace --all-targets -- -D warnings
cargo fmt --all -- --check
```

The suite includes:
- protocol tests against a scripted autopilot over lossy links (packets dropped, duplicated and reordered)
- cross-crate interop between `mp-core` and the simulator
- end-to-end GNSS-denied closed loops
- headless rendering of every UI screen for every vehicle type
- property-based fuzzing of every parser

## Packaging

Release packaging lives in [`packaging/`](packaging) and is described in [docs/packaging.md](docs/packaging.md):

| Platform | Artifacts |
|---|---|
| macOS | Universal (Apple Silicon + Intel) `.app` and `.dmg` |
| Windows | Inno Setup installer and portable `.zip` |
| Linux | `.deb`, AppImage, tarball, desktop entry, AppStream metadata, udev rules for flight controllers |

Pushing a `v*` tag builds all three in GitHub Actions and publishes a release with checksums.

## Documentation

| Document | Contents |
|---|---|
| [ARCHITECTURE.md](docs/ARCHITECTURE.md) | Crate boundaries, contracts, engineering rules |
| [missionplanner.md](docs/missionplanner.md) | Live backend, command coverage, hooks |
| [mp-gnssdenied.md](docs/mp-gnssdenied.md) | GNSS-denied features, MAVLink mapping, research notes |
| [mp-sim.md](docs/mp-sim.md) | Simulator models, scenarios, CLI |
| [packaging.md](docs/packaging.md) | Building installers and cutting a release |
| Crate guides | [mavlink](docs/mp-mavlink.md) · [core](docs/mp-core.md) · [geo](docs/mp-geo.md) · [logs](docs/mp-logs.md) · [hw](docs/mp-hw.md) · [app](docs/mp-app.md) |

## Project status

Mission Planner RS is under **active development** and has not yet been flight-proven. Treat it as you would any
pre-release GCS: test with the simulator, then with a tethered or bench vehicle, before relying on it in flight.

- ✅ Builds, passes all tests and is clippy-clean on macOS (Apple Silicon)
- ⏳ The Windows and Linux CI and release pipelines are configured but have not run yet
- ⏳ Hardware paths (flight controllers, bootloaders, SiK radios, gamepads, DroneCAN nodes) are tested against
  faithful software fakes. Real-device validation is still to come
- Known gaps for each crate are listed at the end of its guide in [`docs/`](docs)

## Contributing

Contributions are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md) for the development workflow and the engineering
rules every change must follow.

## License

Mission Planner RS is licensed under the [GNU General Public License v3.0 or later](LICENSE), the same license as
ArduPilot Mission Planner, from which its feature set and several algorithms are derived.

## Acknowledgements

- [ArduPilot](https://ardupilot.org) and the Mission Planner authors, whose work this project follows closely
- The [MAVLink](https://mavlink.io) project and the [`mavlink`](https://crates.io/crates/mavlink) Rust crate
- [egui](https://github.com/emilk/egui), [walkers](https://github.com/podusowski/walkers) and the wider Rust ecosystem

Mission Planner RS is an independent project. It is not affiliated with or endorsed by ArduPilot.
