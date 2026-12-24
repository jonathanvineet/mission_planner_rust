# mp-logs

Log parsing and review: DataFlash binary (`.bin`), DataFlash text (`.log`) and telemetry logs (`.tlog`) all
load into one column-oriented model, `LogData`, which the Log Review screen graphs, exports and analyses.
Pure library: no threads, no I/O except `load(path)`. Parsers never panic on arbitrary input (proptests).

## Loading

```rust
let log: mp_logs::LogData = mp_logs::load("00000042.BIN")?;     // auto-detects bin / text / tlog
let log = mp_logs::parse_bin(&bytes);                            // or parse_text(&str) / parse_tlog(&bytes)
```

`log.stats` has `messages`, `bad_bytes`, `bad_lines`, `truncated`. `log.params` (PARM / PARAM_VALUE),
`log.vehicle` (from the firmware banner, params or HEARTBEAT type), `log.firmware` (banner lines).

## DataFlash support

* FMT (128) records define formats; FMT redefinitions are honoured. Unknown types and garbage are skipped
  byte by byte until the next `A3 95` header; a record cut off at end of file sets `stats.truncated`.
* All format characters: `a` (int16[32]), `b B M h H i I f d q Q`, `n N Z` (char[4/16/64]),
  `c C` (int16/uint16 ×100), `e E` (int32/uint32 ×100), `L` (lat/lon ×1e7 → degrees).
* FMTU + UNIT + MULT populate `LogFormat::units` / `multipliers`; unit `#` marks the instance column
  (falls back to columns named `I` / `Instance`).
* Time comes from `TimeUS` (or `TimeMS` × 1000); messages without a time column inherit the previous time.
* `to_text_log(&log)` converts to the text format (MP's "bin → log"); `DfWriter` builds binary logs.

## Graphing API

```rust
log.message_names();                       // ["ATT", "GPS", ...]
log.fields("ATT");                         // ["TimeUS", "Roll", ...]
log.instances("IMU");                      // [0, 1]
let s = log.series("ATT", "Roll");         // Option<Series { name, unit, t: Vec<f64> seconds, v: Vec<f64> }>
let s = log.series_key("IMU[1].AccX");     // instance filtered
let tab = log.table("GPS");                // MessageTable { format, time_us, columns } for custom access
log.for_each_message(|name, time_us, values| { /* file order */ });
```

For tlogs, every MAVLink message type is a table: `_sysid`, `_compid` and the message fields (via the
mavlink crate's serde representation: enums as their names, char arrays as text, arrays as `Value::Array`).
Time is the tlog's Unix µs clock; `_sysid` is the instance column (`HEARTBEAT[1].custom_mode`).

## Events and modes

* `mode_changes(&log) -> Vec<ModeChange { time_us, mode, name, reason }>` from MODE (DataFlash; numeric or
  named) or vehicle HEARTBEAT `custom_mode` changes (tlog; GCS heartbeats ignored). Names per vehicle type
  (Copter / Plane / Rover / Sub / Tracker tables).
* `events(&log) -> Vec<LogEvent { time_us, kind, text, code }>`: EV (with names; ARMED/DISARMED mapped to
  `EventKind::Armed/Disarmed`), ERR (subsystem + code text, e.g. "GPS: glitch"), MSG, STATUSTEXT (with
  severity), arm/disarm transitions from tlog heartbeats.

## Export

* `to_csv(&log, "ATT")` — one message type, header row of field names.
* `to_csv_all(&log)` — every message in order: `TimeUS,NAME,values...`.
* `to_kml(&log, title)` — flight path (POS, else first GPS instance, else GLOBAL_POSITION_INT/GPS_RAW_INT)
  with absolute altitude and a placemark per mode change; `track(&log)` returns the points for the map.

## Auto analysis (`analyze(&log) -> AnalysisReport`)

Mirrors Mission Planner's LogAnalyzer thresholds:

| Test | Data | Warn | Fail |
|---|---|---|---|
| Empty | all | no attitude/GPS/IMU | no messages |
| Vibration | VIBE / VIBRATION | > 30 m/s² or any clipping | > 60 m/s² |
| Compass | COMPASS_OFS_*, MAG Ofs*, Mag* | offsets > 300, field variation > 25 %, field outside 120..550 | offsets > 500, variation > 35 % |
| GPS | GPS / GPS_RAW_INT after first 3D fix, ERR GPS | sats < 6, HDop > 3, never 3D fix | sats < 5, HDop > 10, any glitch |
| EKF | XKF4 / NKF4 / EKF_STATUS_REPORT | variance > 0.5 | > 1.0 or EKFCHECK errors |
| VCC | POWR.Vcc / POWER_STATUS | min..max > 0.3 V | min < 4.6 V |
| Battery | BAT / CURR / SYS_STATUS | below BATT_LOW_VOLT | battery failsafe |
| Brownout | EV + CTUN.BAlt / relative_alt | — | log ends armed above 3 m |
| Motors (copter) | RCOU / SERVO_OUTPUT_RAW | > 5 % at max, imbalance > 75 µs | > 20 %, > 150 µs |
| Parameters | params | ARMING_CHECK=0, FS_THR_ENABLE=0 | NaN, compass disabled, THR_MIN ≥ 200 |
| Events | ERR | any unresolved error | crash check |
| Performance | PM.NLon/NLoop | > 6 % | > 10 % |

`report.overall()`, `report.get("GPS")`, `report.to_text()`.
