# Changelog

All notable changes to this project are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and the project uses [Semantic Versioning](https://semver.org).

## [Unreleased]

### Added
- Initial Rust re-implementation of the Mission Planner feature set across nine crates.
- Connections: serial (auto-baud), UDP, TCP, multi-link routing, forwarding, MAVLink 2 signing, tlog record/replay.
- Vehicle protocols: parameters with metadata and FTP fast download, mission/fence/rally (modern and legacy),
  commands, calibrations, MAVLink FTP, log download, terrain server, PARAM_EXT.
- Planning: waypoint file formats, survey grid, corridor scan, UTM/MGRS, SRTM terrain, geofence.
- User interface for Flight Data, Flight Plan, Setup, Config/Tuning, Simulation, GNSS-Denied, Logs and Tools, aware of
  vehicle type.
- GNSS-denied tooling: EKF source-set switching, estimator health, setup wizard with NED/ENU detection, pre-arm
  checklist, local-frame planning, GPS degradation detection with fallbacks.
- Built-in simulator with GNSS-denied scenarios, multiple vehicles, FTP, logging and calibration support.
- Hardware: firmware flashing, SiK radios, joystick, ADS-B, antenna tracker, DroneCAN, cameras.
- Packaging for macOS, Windows and Linux, plus a release workflow.
