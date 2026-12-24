# Packaging and releases

The shipped binary is `missionplanner-rs` from the crate `crates/missionplanner`. All
packaging lives in `packaging/`. No build scripts or extra crates are involved: icons and
version resources are added to the finished binary.

```
packaging/
  common.sh                     shared names, VERSION, DIST (sourced by the shell scripts)
  icon/make_icons.py            icon generator (Pillow) -> icon/out/{icon.svg, icon-N.png, icon.ico, icon.icns}
  macos/build-macos.sh          .app bundle + .dmg (hdiutil); --universal = lipo aarch64+x86_64
  macos/Info.plist.in           bundle id, version, NSHighResolutionCapable, usage strings
  macos/entitlements.plist      hardened-runtime entitlements (serial, USB, Bluetooth, network)
  windows/build-windows.ps1     rcedit icon + VERSIONINFO, portable zip, Inno Setup installer
  windows/installer.iss         Inno Setup 6 script (per-user or per-machine, .waypoints association)
  windows/README-windows.txt    shipped README with USB driver notes
  linux/build-linux.sh          .deb (dpkg-deb), AppImage (appimagetool), .tar.gz
  linux/io.github.jonathanvineet.MissionPlannerRS.desktop
  linux/io.github.jonathanvineet.MissionPlannerRS.metainfo.xml   AppStream
  linux/x-ardupilot-waypoints.xml                      shared-mime-info type for .waypoints
  linux/99-ardupilot.rules      udev rule for ArduPilot boards, GPS and telemetry radios
  linux/install-udev-rules.sh   for AppImage/tarball users
  linux/AppRun, linux/deb/{control.in,postinst,postrm}
.github/workflows/release.yml   tag v* -> build all three -> GitHub release
```

Every script accepts the following environment variables:

- `VERSION` sets the version. The default is the `[workspace.package]` version, and a leading
  `v` is stripped. Apple and Windows version fields use only the numeric `x.y.z` part.
- `DIST` sets the output directory. The default is `dist/`, which is git-ignored.
- `CARGO_TARGET_DIR` is honoured.
- `BIN_OVERRIDE` packages an existing binary instead of building one. Use it for smoke tests.

## Identifiers

| | |
|---|---|
| Display name | Mission Planner RS |
| Executable | `missionplanner-rs` (`.exe` on Windows) |
| macOS bundle id | `io.github.jonathanvineet.MissionPlannerRS` |
| AppStream / icon / desktop-file id | `io.github.jonathanvineet.MissionPlannerRS` (reverse-DNS of the GitHub repo owner; the project is not published by ArduPilot, so no `org.ardupilot.*` ids) |
| Publisher | Mission Planner RS contributors |
| Settings dir | `ProjectDirs("io.github", "jonathanvineet", "MissionPlannerRS")` |
| Inno Setup AppId | `{6E0B3C2A-5D7F-4F6B-9A8E-3C1D2B4A5F60}`. **Never change it**: upgrades rely on it. |

## Icon

`python3 packaging/icon/make_icons.py` (needs `pip install pillow`) regenerates the icon in
every format. The design is original: a dark tile, a green compass ring, an orange
three-waypoint path and a white vehicle arrow. It contains no third-party logos.

The SVG is written from the same geometry that Pillow rasterises, so no SVG renderer is
needed. The script also copies `icon-256.png` to `crates/mp-app/assets/icon-256.png`. The app
embeds that file:

```rust
let viewport = egui::ViewportBuilder::default()
    .with_icon(std::sync::Arc::new(mp_app::icon::app_icon()));   // egui::IconData
```

`mp_app::icon::ICON_PNG` holds the raw bytes. The generated files are committed, so neither
CI nor normal builds need Python.

## macOS

```sh
packaging/macos/build-macos.sh              # host arch
packaging/macos/build-macos.sh --universal  # needs: rustup target add aarch64-apple-darwin x86_64-apple-darwin
```

This produces `dist/Mission Planner RS.app` and `dist/MissionPlannerRS-<ver>-macos-<arch>.dmg`.
The .dmg is UDZO-compressed and contains an `/Applications` link for drag-install.
`MACOSX_DEPLOYMENT_TARGET=11.0`.

Info.plist sets:

- `NSHighResolutionCapable` and `LSMinimumSystemVersion` 11.0.
- Bluetooth usage strings: `NSBluetoothAlwaysUsageDescription`, for Bluetooth serial radios.
- `NSLocalNetworkUsageDescription`: macOS 15+ asks before UDP 14550 traffic from the LAN.
- `NSLocationWhenInUseUsageDescription`, for Follow-Me.

USB serial (`/dev/cu.usbmodem*`) needs no permission prompt outside the sandbox. The app is
not sandboxed. `entitlements.plist` lists `device.serial` and `device.usb` for a hardened
runtime build.

Signing works as follows:

- By default the bundle is ad-hoc signed (`codesign -s -`), so Apple Silicon will run it.
  Users right-click and choose Open the first time.
- Set `MACOS_SIGN_IDENTITY="Developer ID Application: …"` to sign with the hardened runtime.
  In CI this is the `MACOS_SIGN_IDENTITY` secret; import the certificate into a keychain in an
  extra step first.
- Notarisation (`xcrun notarytool submit … --wait && xcrun stapler staple`) is not automated
  yet.

## Windows

```powershell
packaging/windows/build-windows.ps1 [-Version 0.2.0] [-NoBuild] [-Bin path\to.exe]
```

1. Runs `cargo build --release -p missionplanner`.
2. Copies the exe to `dist/MissionPlannerRS-<ver>-windows-x86_64/`.
3. Stamps the icon and VERSIONINFO with [rcedit](https://github.com/electron/rcedit), which is
   downloaded to `%TEMP%` on first use. This sets FileVersion, ProductVersion, ProductName,
   FileDescription, LegalCopyright and `asInvoker`. No `build.rs`, winres or `.rc` compiler is
   needed.
4. Writes `…-portable.zip`: the exe, README.txt and LICENSE.
5. Writes `…-setup.exe` with Inno Setup 6, if ISCC is installed (`choco install innosetup`).
   The installer:
   - installs per user by default, needing no admin; an elevation dialog offers per-machine;
   - creates a Start menu entry and an optional desktop icon;
   - adds a `.waypoints` file association;
   - offers to launch the app after install.

The release binary should be built with the GUI subsystem
(`#![windows_subsystem = "windows"]` in `crates/missionplanner/src/main.rs`) so no console
window opens. That attribute belongs to the `missionplanner` crate. mp-app's TTS already
starts PowerShell with `CREATE_NO_WINDOW`.

### USB serial drivers (Windows)

- **ArduPilot flight controllers** (ChibiOS) present a USB CDC ACM device. On Windows 10 and 11
  the in-box `usbser.sys` binds automatically, and the board appears as "USB Serial Device
  (COMx)". No driver is needed.
- **Windows 7/8, or boards in their bootloader**, may need the ArduPilot/ChibiOS driver
  package from firmware.ardupilot.org (Tools/MissionPlanner) or the vendor's driver.
- **SiK radios / FTDI cables:** FTDI (0403), Silicon Labs CP210x (10C4) or WCH CH340 (1A86)
  chips. Windows Update usually installs the VCP driver. Otherwise download it from the chip
  vendor.

The installer does not bundle drivers. The notes ship as README.txt.

## Ubuntu / Linux

```sh
packaging/linux/build-linux.sh               # .deb + AppImage + tar.gz
packaging/linux/build-linux.sh --deb         # just one format (--appimage, --tar)
```

- **.deb** (`missionplanner-rs_<ver>_amd64.deb`), built with plain `dpkg-deb --root-owner-group`.
  It installs:
  - the binary to `/usr/bin`;
  - the desktop file, AppStream metainfo, MIME type and hicolor icons (16–512 px plus
    scalable SVG);
  - the udev rule to `/lib/udev/rules.d/99-ardupilot.rules`.

  `postinst` reloads udev and the desktop, MIME and icon caches, then prints the dialout hint.
  `Recommends` lists speech-dispatcher or espeak-ng for spoken announcements.
- **AppImage** (`MissionPlannerRS-<ver>-x86_64.AppImage`) uses the same tree in an AppDir.
  `appimagetool` is downloaded if it is missing and runs with `--appimage-extract-and-run`, so
  no FUSE is needed in CI. The AppImage cannot install udev rules itself; users run
  `install-udev-rules.sh` from the tarball, or copy the rule by hand.
- **tar.gz** contains `bin/`, `share/`, the rule and `install-udev-rules.sh`.

The release job builds on ubuntu-22.04, so the binaries run on glibc 2.35 and newer: Ubuntu
22.04+ and Debian 12+.

### Serial port access

`99-ardupilot.rules` covers these USB vendor IDs:

- 1209:5740/5741 (ArduPilot ChibiOS and bootloader)
- 2dae (CubePilot)
- 26ac (3DR/PX4)
- 3162 (Holybro)
- 3163 (CUAV)
- 2341:0040/41 (mRo)
- 0483:5740/df11 (STM32 VCP/DFU)
- 1546 (u-blox)
- FTDI, CP210x and CH340 bridges

For each matching device the rule:

- sets `MODE=0660 GROUP=dialout`;
- tags it `uaccess`, so the console user gets access immediately;
- sets `ID_MM_DEVICE_IGNORE=1`, so ModemManager does not send AT commands to a freshly plugged
  autopilot. Those probes can hold the port for ~30 s or keep the board in its bootloader. If
  connections still fail, `sudo apt remove modemmanager` is the classic fix.

Add yourself to `dialout` once, then log out and in:

```sh
sudo usermod -aG dialout $USER
```

## Speech (all platforms)

`mp_app::speech::platform_default()` returns a `Speech` that runs the platform TTS program on
a background thread:

| Platform | Command |
|---|---|
| macOS | `say <text>` |
| Windows | `powershell -NoProfile -NonInteractive -WindowStyle Hidden -Command "Add-Type -AssemblyName System.Speech; …Speak($env:MPRS_TTS_TEXT)"` |
| Linux | `spd-say --wait <text>`, else `espeak-ng <text>`, else `espeak <text>` |

Text is sanitised: control characters are removed, leading `-` is stripped so the text cannot
be read as an option, and length is capped at 200 characters. On Windows the text is passed
in an environment variable, so it is never parsed as PowerShell.

Failures are silent. A missing program is remembered and skipped. When more than three phrases
are waiting, the oldest are dropped. `MpApp::set_speech` installs the speaker; announcements
are made only when Settings → speech is enabled. The command construction is unit-tested in
`speech.rs` (`tts_command_construction`, `sanitize_strips_options_and_controls`).

## Release workflow

`.github/workflows/release.yml` runs on a `v*` tag push, or by hand via workflow_dispatch, which
builds the artifacts without publishing.

| Job | Runner | Output |
|---|---|---|
| linux | ubuntu-22.04 | `.deb`, `.AppImage`, `.tar.gz`. Also validates the desktop file and metainfo. |
| macos | macos-14 | universal `.dmg` and a zipped `.app` (lipo of aarch64 + x86_64) |
| windows | windows-latest | `-setup.exe` and `-portable.zip` |
| release | ubuntu-latest | `SHA256SUMS.txt`, then `softprops/action-gh-release@v2` with generated notes. Tags containing `-` (e.g. `v0.2.0-rc1`) are marked prerelease. |

To cut a release:

```sh
# bump [workspace.package] version in Cargo.toml, commit, then
git tag v0.2.0 && git push origin v0.2.0
```

`ci.yml` is unchanged. It still uploads raw per-OS binaries on every push.

## Local smoke test

The macOS script was run locally. It assembled the `.app`, passed `plutil -lint` and the
ad-hoc `codesign --verify`, and produced the `.dmg`:

```sh
DIST=/tmp/mp-dist BIN_OVERRIDE=$CARGO_TARGET_DIR/debug/missionplanner-demo packaging/macos/build-macos.sh --no-build
```

The Windows and Linux scripts were not run here; they need those OSes and are exercised by
release.yml. The desktop file and metainfo pass `xmllint`.
