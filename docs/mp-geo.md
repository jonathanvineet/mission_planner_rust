# mp-geo

Pure geodesy / mission-file / survey / terrain library. No dependency on mavlink or other
workspace crates. Library code denies `unwrap`/`expect`/`panic`; every parser is proptested to
never panic on arbitrary input.

Units: metres, m/s, seconds internally. Lat/lon/bearings in **degrees** (they are positions /
file-format values); `Lla.alt` in metres (datum given by context or `AltFrame`).

## Modules

| Module | Contents |
|---|---|
| `types` | `Lla`, `Ned`, `Enu`, `Ecef`, `Xy` (planar east/north metres), `From<Ned> for Enu` / `From<Enu> for Ned`, WGS84 constants, `wrap_360`, `wrap_180` |
| `geodesy` | `lla_to_ecef`, `ecef_to_lla`, `ecef_to_ned`, `ned_to_ecef`, exact `lla_to_ned`/`ned_to_lla`/`lla_to_enu`/`enu_to_lla`, flat-earth `lla_to_ned_flat`/`ned_to_lla_flat`/`lla_to_enu_flat`/`enu_to_lla_flat` (ArduPilot constants), `haversine_distance` (R = 6371 km, = MP `GetDistance`), `distance_3d`, `vincenty_inverse` → `VincentyResult`, `vincenty_distance`, `vincenty_direct`, `bearing`, `final_bearing`, `destination`, `midpoint`, `intermediate`, `cross_track_distance` (+ = right), `along_track_distance`, `distance_to_segment`, `path_length`, `mp_newpos` (MP's 6378.1 km sphere) |
| `polygon` | Planar: `signed_area_xy`, `area_xy`, `centroid_xy`, `point_in_polygon_xy`, `segment_intersection_xy`, `line_intersection_xy`, `point_segment_distance_xy`, `offset_polygon_xy` (mitred, + = inflate, collapse → empty), `offset_polyline_xy`, `simplify_xy` (Douglas–Peucker), `bbox_xy`, `open_ring`. Geographic: `polygon_area` (spherical, authalic radius), `polygon_centroid`, `point_in_polygon`, `offset_polygon`, `segment_intersection`, `simplify`. `LocalProjection` (exact ENU tangent plane) |
| `utm` | `Utm`, `Hemisphere`, `utm_zone` (Norway 32V, Svalbard 31/33/35/37X), `utm_band`, `central_meridian`, `lla_to_utm`, `lla_to_utm_zone` (forced zone), `utm_to_lla`, `parse_utm`; `Mgrs` (`format(digits)`, `Display`), `lla_to_mgrs`, `mgrs_to_utm`, `mgrs_to_lla`, `parse_mgrs`. Krüger 6th-order series. |
| `waypoint_file` | `WpRow` (contract struct), `cmd::*` / `frame::*` ids, `renumber`, `FileError`. `wpl::{parse_wpl110, write_wpl110 (CRLF, MP byte format), write_wpl110_with(LineEnding)}`; `plan::{PlanFile, parse_plan, write_plan}` (mission incl. complex items: TransectStyle Items extracted, fw/vtol landing pattern expanded, others warned; geoFence polygons/circles incl/excl + breachReturn; rallyPoints); `kml::{parse_kml, parse_kmz, kmz_to_kml, write_kmz, export_mission_kml, export_track_kml, KmlAltitudeMode, parse_coordinates, xml_escape}`; `poly::{parse_poly, write_poly, parse_fen, write_fen, parse_rally, write_rally, RallyPoint, rally_to_wp_rows, rally_from_wp_rows}`; `csv::{parse_csv, write_csv, parse_csv_points}` |
| `geofence` | `Geofence { zones, max_alt, min_alt, return_point }`, `FenceZone::{Polygon, Circle}`, `breaches` → `Vec<Breach>`, `is_breached`, `distance_to_fence` (signed: + margin / − breach depth, includes alt limits), `to_wp_rows` / `from_wp_rows` (MAV_CMD_NAV_FENCE_* 5000–5004). Must be inside **all** inclusion zones (ArduPilot semantics). |
| `survey` | `Camera` (+`footprint`, `fov`, `gsd`, `altitude_for_gsd`, `spacing`, `min_shutter`), `builtin_cameras` (MP camerasBuiltin.xml), `find_camera`, `parse_camera_xml`. `grid::{create_grid (MP CreateGrid port: lead-in, overshoot, start corner, min lane separation, extended endpoint), create_corridor, create_rotary, angle_of_longest_side, best_angle, pattern_length}`, `GridPoint`/`Tag` (S, SM, M, ME, E). `patterns::{orbit_points, spiral_points, circle_survey}`. Top level: `SurveyConfig`, `grid(polygon, &cfg) -> Result<SurveyPlan, SurveyError>` (Grid / Corridor / Rotary, crosshatch, auto angle), `mission_rows` (DO_SET_CAM_TRIGG_DIST once or stop/start, DO_DIGICAM_CONTROL per photo, takeoff/RTL/LAND, DO_CHANGE_SPEED), `stats` → `SurveyStats` |
| `spline` | `HermiteSegment` (ArduPilot `Spline2` maths), `SegmentEnd`, `PathWaypoint`, `path_preview` |
| `mission` | `AltFrame`, `convert_alt`, `convert_rows_alt_frame`, `flatten` (DO_JUMP aware), `flight_path`, `mission_preview`, `mission_distance`, `EtaConfig`, `mission_eta` → `MissionEstimate` |
| `srtm` | `tile_name`, `tile_name_for`, `tile_origin`, `parse_tile_name`, `HgtTile` (1"/3", bilinear, void handling), `decode_tile` (raw or zipped), `Terrain` trait (impl for closures and `SrtmCache`), `TileFetcher` trait, `SrtmCache` (dir + optional fetcher, saves fetched tiles, negative cache), `elevation_profile`, `terrain_clearance` → `ClearanceReport` |

## Notes / conventions

- Mission rows: `.waypoints` row 0 is home (MP convention). `PlanFile.mission` excludes home
  (`rows_with_home()` adds it). `survey::grid` rows start at seq 1.
- `write_wpl110` reproduces MP exactly: home row lat/lon `0.0000000`, params `0`; other rows
  params/lat/lon `0.00000000`, alt `0.000000`, tab separated, CRLF. f32 values are widened via
  their shortest decimal (584.09 not 584.0900268).
- Survey geometry is computed in the UTM zone of the first polygon vertex (as MP), falling back to
  a local tangent plane outside UTM latitudes. Patterns larger than `MAX_PATTERN_POINTS` return
  empty (→ `SurveyError::Empty`) instead of exhausting memory.
- `SurveyStats.flight_time_s` uses 80 % of planned speed, as MP's grid tool displays.

## Known gaps

- `offset_polygon_xy` does not resolve self-intersections of concave polygons under large
  negative offsets (MP uses Clipper); rotary laps on strongly concave polygons can be wrong.
- `best_angle` is a 1° brute-force search (fewest lanes, then shortest path), not MP's exact
  behaviour (MP only offers "angle of longest side").
- Grid splitting into multiple sorties (MP `NUM_split` with DO_JUMP), heading-hold/CONDITION_YAW,
  spline output and DO_REPEAT_SERVO/DO_SET_SERVO trigger modes are not generated.
- KML import ignores styles, `ExtendedData`, `NetworkLink` and ground overlays; SHP/DXF import is
  not implemented.
- `.plan` complex items other than survey/corridor/structure scan (with stored Items) and
  fixed-wing/VTOL landing patterns are skipped with a warning (QGC recomputes them; we don't).
- Terrain clearance assumes a vertical climb at home and skips the landing descent; DTED/GeoTIFF
  sources (MP supports them) are not implemented — plug them in via the `Terrain` trait.
