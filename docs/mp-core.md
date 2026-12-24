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
| `MissionItem` / `WpRow` (= `mp_geo::WpRow`, re-exported) | conversions `to_wp_row` / `from_wp_row`, `items_from_rows`, `rows_from_items` |
| `fence` | `FenceShape` ⇄ items, `RallyPoint` ⇄ items, `point_in_polygon`, `is_inside_fence` |
| `Commands` | arm/disarm (force), `set_mode(name)`, takeoff, land, RTL, `guided_goto` (global), `guided_goto_local_ned`, `guided_velocity_ned`, change speed/alt, set home, servo/relay (+repeat), mount/gimbal, camera trigger/capture, reboot/shutdown/bootloader, motor test, `request_message`, `set_message_interval`, `request_default_streams` (MP rates), `set_gps_global_origin`, `set_ekf_source_set` (42007), preflight calibrations, mag-cal start/accept/cancel, mission start, pause/continue, fence enable |
| `calibration` | `AccelCalibration` (ACCELCAL_VEHICLE_POS flow with events), `MagCalibration` (progress + reports, accept/cancel), `RadioCalibration` (capture → RCn_MIN/MAX/TRIM), `start_esc_calibration`, `run_simple_calibration` |
| `FtpClient` | list, read (burst + gap fill), download, write (pipelined burst-write, `FtpConfig.write_window`, 1 = stop-and-wait), `write_at` (OpenFileWO), `truncate` (TruncateFile), remove, mkdir, rmdir, rename, crc32, reset sessions |
| `params::ext::ParamExtManager` | PARAM_EXT for a component (camera 100 / gimbal 154): `fetch_all` (gap re-requests), `read`, `set` (PARAM_EXT_ACK, IN_PROGRESS waits); `ParamExtValue` u8…f64 + Custom bytes |
| `legacy_geo` | `select_geo_protocol(version, kind)` (MISSION_FENCE/RALLY capability, else fw ≥ 4.0 ⇒ mission items, no AUTOPILOT_VERSION ⇒ legacy); `LegacyGeo` FENCE_POINT/FENCE_FETCH_POINT (FENCE_TOTAL, return point + closed polygon, FENCE_ACTION disabled during upload, readback < 5 m) and RALLY_POINT/RALLY_FETCH_POINT (RALLY_TOTAL, readback); `GeoTransfer` dispatches either protocol |
| `terrain::TerrainServer` | answers TERRAIN_REQUEST with TERRAIN_DATA from any `mp_geo::srtm::Terrain` (exact MP `TerrainFollow` layout/pacing: block i at 4·spacing·(i%8) E, 4·spacing·(i/8) N; sample k at spacing·(k%4) E, spacing·(k/4) N; request lat/lon echoed; incomplete blocks skipped; 12 Hz; requests while busy ignored); `check`/`check_blocking` TERRAIN_CHECK → TERRAIN_REPORT; pure `terrain_block(s)`, `gps_offset` |
| `nmea` | GGA/RMC/VTG parser (any talker, checksum required, never panics), `NmeaReader` stream + `fix()`; output `gga`/`rmc`/`vtg`/`gll`/`hdg`/`output_burst` from `NmeaPosition::from_state` |
| `followme` | `FollowMe` (rate-limited, alt above home, N/E offset) + `spawn_follow_me(commands, nmea_bytes_rx, cfg)` → guided targets |
| `inspector::Inspector` | per (sysid, compid, msgid) count, rate (sliding window), last fields as name/value from serde_json |
| `swarm` | `formation_offsets` (line abreast/column/vee/ring), `formation_target` (MP Formation rotation), `Swarm` group `arm_all`/`disarm_all`/`set_mode_all`/`takeoff_all` (parallel), `follow_leader_step` (pos+vel SET_POSITION_TARGET_GLOBAL_INT) |
| `geotag` | `cam_events_from_log` (CAM/TRIG, GPS week/ms or TimeUS), `estimate_offset`, `match_cam` (sequential / by time), `geotag_by_track` (interpolation), `to_location_txt` |
| `scripts::ScriptManager` | Lua in `/APM/scripts`: list/upload (mkdir + CRC verify)/download/delete; `restart_scripting` (MAV_CMD_SCRIPTING restart) |
| `quick::QuickTracker` | Quick-tab values: dist to home/WP, time in air (MP rule), distance travelled, speeds, climb, used mAh, mAh/km, km left, battery time remaining |
| `LogManager` | `list()`, `download(entry, path, resume)` with lost-block re-requests, `erase_all`, `request_end` |
| `testing` | `FakeAutopilot` + `FakeConfig` + `Faults` (drop/duplicate/reorder/drop_incoming/silent) for any crate's tests; `conn_pair()` |

## Interop tests

`crates/mp-core/tests/sim_interop.rs` drives mp-sim's `SimServer` (ticked at 10 ms sim steps, 10× real time) over
`memory_pair()` and over `FaultInjector` (5 % drop/dup/reorder): heartbeat binding, full param download
(FTP fallback), param set/read, 50-item mission round trip, fence/rally, set current, arm with pre-arm
retries, guided takeoff, guided local NED, SET_EKF_SOURCE_SET (+ statustext), RTL, LAND, AUTO mission
(MISSION_ITEM_REACHED / MISSION_CURRENT), copter/plane/rover modes, stream rates (REQUEST_DATA_STREAM and
SET_MESSAGE_INTERVAL), link loss/regain.

## Units / conventions

SI everywhere (m, m/s, rad, V, A, Pa, °C); lat/lon `f64` degrees. Local position is explicitly NED
(`LocalNed { north, east, down }`). Commands take radians and convert to degrees for MAV_CMDs that expect
degrees. For ArduPilot missions item 0 is home.

## Known gaps

* Airspeed calibration uses PREFLIGHT_CALIBRATION param6=2; ArduPilot also zeroes airspeed during the baro
  calibration (param3=1).
* Legacy rally download fetches all RALLY_TOTAL points (MP's loop stops one short). The dialect models
  RALLY_POINT.flags as a single-valued enum, so only flag values 1/2/4/24 can be sent.
* Legacy fence download reports the return point with alt 0 (FENCE_RETALT is a separate parameter).
* Terrain server drops requests that arrive while a batch is being sent (as MP); ArduPilot re-requests.
* Geotag works on already-decoded log messages and photo times; reading EXIF times / writing EXIF tags is
  up to the caller. Leap seconds fixed at 18.
* Swarm follower control is position+velocity only (MP's plane attitude-target controller isn't ported).
