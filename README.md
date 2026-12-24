# Mission Planner RS

A cross-platform (Windows / macOS / Ubuntu) ground control station for ArduPilot, re-implemented in Rust
from the ArduPilot Mission Planner (C#). Its speciality is **GNSS-denied navigation**: EKF3 source-set
switching, estimator health, external-nav setup wizard, pre-arm checks, local-frame planning and GPS
degradation alerts. It also ships a built-in simulator with GNSS-denied scenarios.

See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Build & run

```sh
cargo run --release -p missionplanner          # GUI
cargo test --workspace                  # all tests
```

Ubuntu needs: `sudo apt install libudev-dev pkg-config libxkbcommon-dev libgtk-3-dev libwayland-dev`.

## License

GPL-3.0-or-later, the same as Mission Planner.
