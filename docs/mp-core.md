# mp-core

Vehicle session logic on top of an `Arc<dyn MavTransport>` (from `mp-mavlink`). Pure protocol and state;
no GUI, no OS specifics. Everything long-running happens on background threads.

## Threading model

* `Task<T>` (`task.rs`): handle to a background operation. `poll()` / `is_finished()` / `latest_progress()`
  are non-blocking (call them from the UI each frame); `wait()` / `wait_timeout()` block (worker threads, tests);
  `cancel()` stops the worker at its next checkpoint with `Err(CoreError::Cancelled)`.
* Every operation subscribes to the transport (Broadcaster fan-out) *before* sending its request, filters
  frames by target system/component, and enforces its own timeouts and retries.
* `Vehicle` runs one worker thread that applies every frame from its target to `Arc<RwLock<VehicleState>>`,
  reassembles chunked STATUSTEXT, feeds the parameter table passively, detects link loss, and publishes
  `VehicleEvent`s on bounded channels (dropped for slow readers, never blocking).

## Public API (for the GUI)

| Type | Purpose |
|---|---|
| `VehicleManager::new(link, gcs_sysid, gcs_compid, VehicleConfig)` | one `Arc<Vehicle>` per sysid that sends an autopilot heartbeat; `vehicles()`, `get(sysid)`, `subscribe()` → `ManagerEvent` |
| `Vehicle::new(link, 255, 190)` / `Vehicle::with_target(..)` | `state()` snapshot, `state_handle()`, `subscribe_events()`, `params()`, `mission()`, `commands()`, `ftp()`, `logs()`, `accel_calibration()`, `mag_calibration(mask)`, `radio_calibration()` |
| `VehicleState` | SI telemetry: attitude, position, local NED, 2×GPS, batteries, EKF, vibration, RC in, servo out, home, status texts, VFR, nav controller, wind, rangefinder/distance sensors, vision/odometry (with rate), optical flow, mission progress, power, radio, terrain, version, landed/VTOL state, ESCs, pressure, raw IMU, mag-cal progress/reports, fence, link_lost |
| `modes` | `VehicleType`, `Firmware`, `FlightMode`, `modes_for(vt)`, `mode_name`, `mode_number` (Copter, Heli, Plane, QuadPlane, Rover/Boat, Sub, Tracker, Blimp) |
| `ParamManager` | `fetch_all()` (FTP `@PARAM/param.pck?withdefaults=1` → fallback PARAM_REQUEST_LIST with gap re-requests), `read`, `set` (ack + retry, detects vehicle clamping), `set_many`, `write_changed(file)`, `compare(file)`, `save(path, format)`, `reset_to_defaults()`, `write_defaults()`; `ParamValue` typed with Cast (ArduPilot) / Bytewise encodings |
| `params::metadata::ParamMetadata::parse_pdef_xml` | apm.pdef.xml: display name, description, range, values, bitmask, units, increment, reboot-required, read-only, user level; vehicle sections + libraries |
| `params::file` | MP `.param` and QGC `.params` parse/write, `diff` |
| `MissionManager` | `download(mt)`, `download_partial`, `upload(mt, items)`, `upload_partial`, `clear(mt)`, `set_current(seq)`; Mission/Fence/Rally; INT protocol with legacy fallback |
| `MissionItem` / `WpRow` | conversions `to_wp_row` / `from_wp_row`, `items_from_rows`, `rows_from_items` |
| `fence` | `FenceShape` ⇄ items, `RallyPoint` ⇄ items, `point_in_polygon`, `is_inside_fence` |
| `Commands` | arm/disarm (force), `set_mode(name)`, takeoff, land, RTL, `guided_goto` (global), `guided_goto_local_ned`, `guided_velocity_ned`, change speed/alt, set home, servo/relay (+repeat), mount/gimbal, camera trigger/capture, reboot/shutdown/bootloader, motor test, `request_message`, `set_message_interval`, `request_default_streams` (MP rates), `set_gps_global_origin`, `set_ekf_source_set` (42007), preflight calibrations, mag-cal start/accept/cancel, mission start, pause/continue, fence enable |
| `calibration` | `AccelCalibration` (ACCELCAL_VEHICLE_POS flow with events), `MagCalibration` (progress + reports, accept/cancel), `RadioCalibration` (capture → RCn_MIN/MAX/TRIM), `start_esc_calibration`, `run_simple_calibration` |
| `FtpClient` | list, read (burst + gap fill), download, write, remove, mkdir, rmdir, rename, crc32, reset sessions |
| `LogManager` | `list()`, `download(entry, path, resume)` with lost-block re-requests, `erase_all`, `request_end` |
| `testing` | `FakeAutopilot` + `FakeConfig` + `Faults` (drop/duplicate/reorder/drop_incoming/silent) for any crate's tests; `conn_pair()` |

## Units / conventions

SI everywhere (m, m/s, rad, V, A, Pa, °C); lat/lon `f64` degrees. Local position is explicitly NED
(`LocalNed { north, east, down }`). Commands take radians and convert to degrees for MAV_CMDs that expect
degrees. For ArduPilot missions item 0 is home.

## Known gaps

* Legacy FENCE_POINT / RALLY_POINT protocols (pre-4.0 ArduPilot) are not implemented; mission-protocol
  fence/rally only.
* PARAM_EXT (component parameters for cameras/gimbals) not implemented.
* MAVLink FTP `OpenFileWO`/`TruncateFile` not exposed (CreateFile overwrites).
* Airspeed calibration uses PREFLIGHT_CALIBRATION param6=2; ArduPilot also zeroes airspeed during the baro
  calibration (param3=1).
