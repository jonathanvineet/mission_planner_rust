# Contributing to Mission Planner RS

Thank you for helping. This document covers the workflow and the rules every change must follow.

## Development setup

```sh
rustup toolchain install stable
cargo build --workspace
cargo run -p missionplanner -- --demo   # UI with demo data, no vehicle needed
```

Linux also needs: `sudo apt install libudev-dev pkg-config libxkbcommon-dev libgtk-3-dev libwayland-dev`.

## Before you open a pull request

```sh
cargo fmt --all
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
```

CI runs the same three checks on Windows, macOS and Linux.

## Engineering rules

These are enforced in review. See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for the reasoning.

1. **No panics on external data.** Library crates deny `unwrap`, `expect` and `panic!`. Data from the wire, from
   files or from the user goes through `Result`.
2. **Never block the UI thread.** I/O and long operations run on worker threads. The UI reads snapshots and sends
   commands.
3. **Test every public function.** Protocol code is tested against the scripted autopilot or the simulator, including
   lossy links. Parsers get property tests that prove random input cannot cause a panic.
4. **SI units internally.** Degrees appear only at file-format and UI edges.
5. **Coordinate frames live in types** (`Lla`, `Ned`, `Enu`). Never pass raw tuples between crates. NED/ENU mix-ups
   are a known source of flyaways.
6. **Respect crate boundaries.** `mp-geo`, `mp-gnssdenied` and `mp-logs` stay free of I/O and of `mp-core`.

## Commits and pull requests

- Keep commits small and focused, with an imperative subject line ("mp-core: retry PARAM_SET on timeout").
- Describe how you tested the change. For anything that affects flight behaviour, include simulator evidence.
- Update the crate guide in `docs/` when you change a public API.

## Reporting bugs

Please include the vehicle type and firmware version, the connection type, steps to reproduce and, where possible, a
`.tlog` or DataFlash log.

## License

By contributing you agree that your contributions are licensed under the GPL-3.0-or-later license of this project.
