# mp-hw — hardware: firmware, SiK radios, joystick, ADS-B, DroneCAN, antenna tracker, camera

`mp-hw` holds the device-facing features of Mission Planner's Initial Setup / optional hardware screens.
Every device is reached through a small trait so the flows run against in-memory fakes in tests:

| Device | Abstraction | Fake |
|---|---|---|
| Bootloader, SiK radio | any `Read + Write` port (`serialport::SerialPort` via `port::open_serial`) | `fakes::FakeBootloader`, `fakes::FakeSikModem` |
| Autopilot | `mp_mavlink::MavTransport` | `mp_mavlink::memory_pair()` |
| Gamepad | `joystick::JoystickBackend` (gilrs impl: `GilrsBackend`) | any struct implementing the trait |
| Network | `firmware::Fetcher` (the app supplies an HTTP client) | closures/maps in tests |
| ADS-B feed | `adsb::AdsbFeed` (`SbsFeed` over any `BufRead`) | `Cursor` |

Long-running flows have worker helpers returning a handle with snapshots/channels: `firmware::spawn_upload`,
`joystick::JoystickWorker`, `adsb::FeedWorker`, `dronecan::DroneCanMonitor`, `tracker::TrackerForwarder`.
Library code denies `unwrap/expect/panic`; all parsers are proptested against random input.

## Modules

### `firmware`
- `parse_manifest` / `fetch_manifest(fetcher, MANIFEST_URL)` — firmware.ardupilot.org `manifest.json(.gz)`.
- `select_candidates(&manifest, &BoardQuery { board_id, usb, usb_product }, &FirmwareQuery { vehicle_type, release, frame })`
  — best first (apj > px4 > hex, `latest` first). `vehicle_types_for_board`, `platforms_for_board` feed the GUI.
- `download_firmware(fetcher, entry)`; `load_firmware_file(path, board_id)` / `load_firmware_bytes` for custom
  `.apj` / `.px4` / `.hex` / `.bin`. `FirmwareImage` holds 0xFF-padded internal + external-flash images.
- `ihex::parse_hex` — Intel HEX (types 00–05) → segments → flat binary.
- `crc::firmware_crc(image, flash_size)` — the bootloader's CRC32 (zlib table, init 0, no xor), padded with 0xFF
  words to the flash size.
- `Bootloader<P>` — GET_SYNC, GET_DEVICE (BL rev, board id/rev, flash size, extf size), GET_CHIP/CHIP_DES/SN,
  CHIP_ERASE, PROG_MULTI (252-byte chunks), GET_CRC verify, EXTF_ERASE/PROG/GET_CRC, REBOOT,
  `is_same_firmware`, `check_compatible` (board 33 accepts fmuv2 images), `upload(..)` full flow with `FlashEvent`s.
- `spawn_upload(port, image, cfg, opts) -> FlashJob { events, cancel() }` — last event is always `Finished`.
- Reboot to bootloader: `request_reboot_to_bootloader(transport, gcs, sys, comp)` (COMMAND_LONG
  PREFLIGHT_REBOOT_SHUTDOWN param1=3) or `reboot_to_bootloader_bytes()` (v1+v2 frames to write to a raw port).

### `sik`
- `SikSession<P>`: `enter_command_mode` (guard / `+++` / guard / OK, falls back to an `AT` probe),
  `identify(Side)` (ATI/2/3/4), `read_params(Side)` (ATI5/RTI5), `set_param` (ATSn=v, validated), `apply(side, current, desired)`
  (+ AT&W), `copy_local_to_remote`, `save`, `factory_reset`, `reboot` (ATZ/RTZ), `rssi` (ATI7), `exit_command_mode`.
- `SikParams` with `PARAM_META` (allowed values for NETID, AIR_SPEED, SERIAL_SPEED, TXPOWER, ECC, MAVLINK, OPPRESEND,
  MIN/MAX_FREQ, NUM_CHANNELS, DUTY_CYCLE, LBT_RSSI, MANCHESTER, RTSCTS, MAX_WINDOW, ENCRYPTION_LEVEL, GPIO, multipoint…),
  `changes_to`, `link_mismatches` (settings that must match both ends).
- `RadioStatusTracker` — RADIO_STATUS → rssi/noise/dBm/fade margin + history.

### `joystick`
- `JoystickConfig` (serde JSON `save`/`load`): 18 `ChannelMapping`s (axis/button/step/fixed source, reverse,
  deadzone, expo, trim, PWM range, half-range), `ButtonMapping`s → `ButtonAction` (arm, disarm, mode, servo, relay,
  digicam, any `MavCmd`), rate, `OutputMode::{RcOverride, ManualControl}`.
- `Mapper::channels` / `button_actions` (press edges), `rc_override_msg`, `manual_control_msg`, `ButtonAction::to_message`.
- `GilrsBackend::new()` returns `Err` instead of panicking when the input subsystem is missing.
  Axis/button indices follow `GILRS_AXES` / `GILRS_BUTTONS` (`axis_name`, `button_name`).
- `JoystickWorker::spawn(|| GilrsBackend::new(), cfg, transport, header)`; `status()`, `set_config()`, `stop()`.

### `adsb`
- `AdsbTable`: `handle_frame` (ADSB_VEHICLE, validity flags honoured), `apply(AircraftUpdate, source, now)`,
  `expire(now)`, `list()`, `threats(&Ownship, &ThreatConfig)`.
- `parse_sbs_line` / `SbsFeed` (BaseStation port 30003) and `FeedWorker::spawn(feed, Arc<Mutex<AdsbTable>>)`.
- `threat::assess` — horizontal CPA/TCPA in a local flat frame, vertical separation at CPA, `ThreatLevel`
  None < Advisory < Warning < Danger with configurable volumes.

### `tracker`
- `pan_tilt(tracker, vehicle)`, `ServoAxis::angle_to_pwm` (range, trim, reverse), `TrackerConfig::compute`,
  `maestro_set_target` (Pololu serial servo controller), `position_msg`, and `TrackerForwarder` for MAVLink tracker
  mode (re-sends the vehicle's GLOBAL_POSITION_INT to an ArduPilot AntennaTracker link).

### `dronecan`
- `CanId` (message / anonymous / service id layout), `TailByte`, `frame_from_mavlink` / `frame_to_mavlink`
  (CAN_FRAME / CANFD_FRAME, bit 31 = extended), `can_forward_cmd` (MAV_CMD_CAN_FORWARD).
- `encode_transfer` / `Reassembler` — multi-frame with toggle, transfer id and CRC-16-CCITT seeded with the data type
  signature; timeouts and size caps.
- `NodeStatus`, `GetNodeInfoResponse` codecs; `NodeTable`; `DroneCanMonitor::spawn(transport, header, MonitorConfig)`
  keeps forwarding alive, requests GetNodeInfo from new nodes and exposes `nodes()`.

### `camera`
- `CameraInfo` / `VideoStream` from CAMERA_INFORMATION / VIDEO_STREAM_INFORMATION, `VideoStream::playback_url()`,
  `CameraRegistry::handle_frame`, `request_camera_information`, `request_video_streams`.

## Known gaps
- No HTTP: the app implements `Fetcher`.
- Bootloader rev 2 (READ_MULTI verify) is refused rather than supported; OTP / certificate checks and SET_BAUD are not implemented.
- SiK firmware upload (the radio's own bootloader) and RFD900 multipoint/AES key commands (`AT&E`) are not implemented.
- DroneCAN: only NodeStatus and GetNodeInfo are decoded (no parameter / firmware-update services); CAN FD multi-frame padding
  is included in the reassembled payload.
- Video: models and URLs only; no decoding/playback.
