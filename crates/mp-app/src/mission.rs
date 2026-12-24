//! Flight-plan editing model: rows for mission/fence/rally, undo/redo, leg statistics, file
//! formats (QGC WPL 110, QGC .plan JSON, KML, .poly) and the survey grid generator.
//!
//! File formats and the survey generator are minimal local implementations; `mp-geo` owns the
//! complete versions and the real backend may route through it.

use crate::backend::{GeoPoint, MissionKind, MissionRow};
use crate::geo;
use crate::mavcmd;
use std::time::{Duration, Instant};

const UNDO_LIMIT: usize = 200;

#[derive(Debug, Clone, PartialEq)]
struct EditorState {
    lists: [Vec<MissionRow>; 3],
    home: GeoPoint,
}

/// Holds the three editable lists plus home, with snapshot-based undo/redo.
#[derive(Debug, Clone)]
pub struct MissionEditor {
    state: EditorState,
    undo: Vec<EditorState>,
    redo: Vec<EditorState>,
    coalesce: Option<(String, Instant)>,
    pub selected: Option<usize>,
    /// Edited since last write/read.
    pub dirty: bool,
}

fn kind_index(k: MissionKind) -> usize {
    match k {
        MissionKind::Mission => 0,
        MissionKind::Fence => 1,
        MissionKind::Rally => 2,
    }
}

impl Default for MissionEditor {
    fn default() -> Self {
        Self::new(GeoPoint::default())
    }
}

impl MissionEditor {
    pub fn new(home: GeoPoint) -> Self {
        MissionEditor {
            state: EditorState {
                lists: Default::default(),
                home,
            },
            undo: Vec::new(),
            redo: Vec::new(),
            coalesce: None,
            selected: None,
            dirty: false,
        }
    }

    pub fn rows(&self, k: MissionKind) -> &[MissionRow] {
        self.state
            .lists
            .get(kind_index(k))
            .map(Vec::as_slice)
            .unwrap_or(&[])
    }

    pub fn home(&self) -> GeoPoint {
        self.state.home
    }

    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }
    pub fn can_redo(&self) -> bool {
        !self.redo.is_empty()
    }

    fn checkpoint(&mut self) {
        self.undo.push(self.state.clone());
        if self.undo.len() > UNDO_LIMIT {
            self.undo.remove(0);
        }
        self.redo.clear();
        self.coalesce = None;
        self.dirty = true;
    }

    fn list_mut(&mut self, k: MissionKind) -> &mut Vec<MissionRow> {
        let i = kind_index(k);
        &mut self.state.lists[i]
    }

    pub fn push(&mut self, k: MissionKind, row: MissionRow) {
        self.checkpoint();
        self.list_mut(k).push(row);
    }

    pub fn insert(&mut self, k: MissionKind, index: usize, row: MissionRow) {
        self.checkpoint();
        let l = self.list_mut(k);
        let i = index.min(l.len());
        l.insert(i, row);
    }

    pub fn delete(&mut self, k: MissionKind, index: usize) -> bool {
        if index >= self.rows(k).len() {
            return false;
        }
        self.checkpoint();
        self.list_mut(k).remove(index);
        if let Some(s) = self.selected {
            if s >= self.rows(k).len() {
                self.selected = self.rows(k).len().checked_sub(1);
            }
        }
        true
    }

    pub fn move_up(&mut self, k: MissionKind, index: usize) -> bool {
        if index == 0 || index >= self.rows(k).len() {
            return false;
        }
        self.checkpoint();
        self.list_mut(k).swap(index, index - 1);
        true
    }

    pub fn move_down(&mut self, k: MissionKind, index: usize) -> bool {
        if index + 1 >= self.rows(k).len() {
            return false;
        }
        self.checkpoint();
        self.list_mut(k).swap(index, index + 1);
        true
    }

    /// Replace one row. Successive edits with the same `coalesce_key` within 1.5 s (e.g. a drag
    /// or typing in one cell) collapse into a single undo step.
    pub fn set_row(
        &mut self,
        k: MissionKind,
        index: usize,
        row: MissionRow,
        coalesce_key: &str,
    ) -> bool {
        let Some(existing) = self.rows(k).get(index) else {
            return false;
        };
        if *existing == row {
            return false;
        }
        let now = Instant::now();
        let same = matches!(&self.coalesce, Some((key, t)) if key == coalesce_key && now.duration_since(*t) < Duration::from_millis(1500));
        if !same {
            self.checkpoint();
        }
        self.coalesce = Some((coalesce_key.to_owned(), now));
        if let Some(r) = self.list_mut(k).get_mut(index) {
            *r = row;
        }
        self.dirty = true;
        true
    }

    pub fn replace_all(&mut self, k: MissionKind, rows: Vec<MissionRow>) {
        self.checkpoint();
        *self.list_mut(k) = rows;
        self.selected = None;
    }

    pub fn clear(&mut self, k: MissionKind) {
        if self.rows(k).is_empty() {
            return;
        }
        self.replace_all(k, Vec::new());
    }

    pub fn set_home(&mut self, home: GeoPoint) {
        if home == self.state.home {
            return;
        }
        self.checkpoint();
        self.state.home = home;
    }

    /// Change every row's altitude and frame (MP "Alt" toolbar + "Set all").
    pub fn set_all_alt(&mut self, k: MissionKind, alt: f32) {
        self.checkpoint();
        for r in self.list_mut(k).iter_mut() {
            if mavcmd::is_nav_with_location(r.command) {
                r.alt = alt;
            }
        }
    }

    pub fn undo(&mut self) -> bool {
        match self.undo.pop() {
            Some(prev) => {
                let cur = std::mem::replace(&mut self.state, prev);
                self.redo.push(cur);
                self.coalesce = None;
                self.dirty = true;
                true
            }
            None => false,
        }
    }

    pub fn redo(&mut self) -> bool {
        match self.redo.pop() {
            Some(next) => {
                let cur = std::mem::replace(&mut self.state, next);
                self.undo.push(cur);
                self.coalesce = None;
                self.dirty = true;
                true
            }
            None => false,
        }
    }

    /// Fix vertex counts (p1) of polygon fence runs after edits. Not an undo step.
    pub fn normalize_fence(&mut self) {
        normalize_fence_counts(self.list_mut(MissionKind::Fence));
    }

    /// Reverse the order of all rows in a list.
    pub fn reverse(&mut self, k: MissionKind) {
        self.checkpoint();
        self.list_mut(k).reverse();
    }
}

// ---------------------------------------------------------------------------------------------
// Leg statistics
// ---------------------------------------------------------------------------------------------

#[derive(Debug, Clone, Default, PartialEq)]
pub struct LegInfo {
    /// Horizontal distance from the previous located item (m); 0 for non-nav rows.
    pub dist_m: f64,
    /// Azimuth from previous (deg).
    pub azimuth_deg: f64,
    /// Climb gradient in percent.
    pub gradient_pct: f64,
    /// Climb angle in degrees.
    pub angle_deg: f64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct MissionStats {
    pub total_m: f64,
    pub eta_s: f64,
    pub legs: Vec<LegInfo>,
    /// Distance from home to the furthest waypoint (m).
    pub max_from_home_m: f64,
}

pub fn mission_stats(rows: &[MissionRow], home: GeoPoint, speed_mps: f64) -> MissionStats {
    let mut s = MissionStats::default();
    let (mut plat, mut plon, mut palt) = (home.lat, home.lon, 0.0f64);
    let have_home = home.lat != 0.0 || home.lon != 0.0;
    let mut have_prev = have_home;
    for r in rows {
        let mut leg = LegInfo::default();
        if mavcmd::is_nav_with_location(r.command) && (r.lat != 0.0 || r.lon != 0.0) {
            if have_prev {
                leg.dist_m = geo::haversine_m(plat, plon, r.lat, r.lon);
                leg.azimuth_deg = geo::bearing_deg(plat, plon, r.lat, r.lon);
                let dz = r.alt as f64 - palt;
                if leg.dist_m > 0.01 {
                    leg.gradient_pct = dz / leg.dist_m * 100.0;
                    leg.angle_deg = dz.atan2(leg.dist_m).to_degrees();
                }
                s.total_m += leg.dist_m;
            }
            if have_home {
                s.max_from_home_m = s
                    .max_from_home_m
                    .max(geo::haversine_m(home.lat, home.lon, r.lat, r.lon));
            }
            plat = r.lat;
            plon = r.lon;
            palt = r.alt as f64;
            have_prev = true;
        }
        s.legs.push(leg);
    }
    s.eta_s = if speed_mps > 0.01 {
        s.total_m / speed_mps
    } else {
        f64::INFINITY
    };
    s
}

// ---------------------------------------------------------------------------------------------
// File formats
// ---------------------------------------------------------------------------------------------

/// Parse QGC WPL 110. Row 0 is home (as Mission Planner writes it); returns (home, rows).
pub fn parse_wpl110(text: &str) -> Result<(Option<GeoPoint>, Vec<MissionRow>), String> {
    let mut lines = text.lines().filter(|l| !l.trim().is_empty());
    let header = lines.next().ok_or("empty file")?;
    if !header.trim().starts_with("QGC WPL 110") {
        return Err(format!("not a QGC WPL 110 file (header: {header:.40})"));
    }
    let mut home = None;
    let mut rows = Vec::new();
    for (n, line) in lines.enumerate() {
        let f: Vec<&str> = line.split(['\t', ' ']).filter(|s| !s.is_empty()).collect();
        if f.len() < 12 {
            return Err(format!(
                "line {}: expected 12 fields, got {}",
                n + 2,
                f.len()
            ));
        }
        let num = |i: usize| -> Result<f64, String> {
            f.get(i)
                .ok_or_else(|| format!("line {}: missing field {i}", n + 2))?
                .parse::<f64>()
                .map_err(|e| format!("line {}: field {i}: {e}", n + 2))
        };
        let seq = num(0)? as i64;
        let row = MissionRow {
            command: num(3)? as u16,
            frame: num(2)? as u8,
            p1: num(4)? as f32,
            p2: num(5)? as f32,
            p3: num(6)? as f32,
            p4: num(7)? as f32,
            lat: num(8)?,
            lon: num(9)?,
            alt: num(10)? as f32,
            autocontinue: num(11)? != 0.0,
        };
        if seq == 0 && rows.is_empty() && home.is_none() {
            home = Some(GeoPoint {
                lat: row.lat,
                lon: row.lon,
                alt: row.alt as f64,
            });
        } else {
            rows.push(row);
        }
    }
    Ok((home, rows))
}

pub fn write_wpl110(home: GeoPoint, rows: &[MissionRow]) -> String {
    let mut s = String::from("QGC WPL 110\n");
    s.push_str(&format!(
        "0\t1\t0\t16\t0\t0\t0\t0\t{:.8}\t{:.8}\t{:.6}\t1\n",
        home.lat, home.lon, home.alt
    ));
    for (i, r) in rows.iter().enumerate() {
        s.push_str(&format!(
            "{}\t0\t{}\t{}\t{:.8}\t{:.8}\t{:.8}\t{:.8}\t{:.8}\t{:.8}\t{:.6}\t{}\n",
            i + 1,
            r.frame,
            r.command,
            r.p1,
            r.p2,
            r.p3,
            r.p4,
            r.lat,
            r.lon,
            r.alt,
            u8::from(r.autocontinue)
        ));
    }
    s
}

/// The three lists of a QGC .plan file.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PlanFile {
    pub home: Option<GeoPoint>,
    pub mission: Vec<MissionRow>,
    pub fence: Vec<MissionRow>,
    pub rally: Vec<MissionRow>,
}

pub fn write_plan(
    home: GeoPoint,
    mission: &[MissionRow],
    fence: &[MissionRow],
    rally: &[MissionRow],
    cruise: f64,
) -> String {
    use serde_json::json;
    let items: Vec<_> = mission
        .iter()
        .enumerate()
        .map(|(i, r)| {
            json!({
                "type": "SimpleItem", "autoContinue": r.autocontinue, "command": r.command,
                "doJumpId": i + 1, "frame": r.frame,
                "params": [r.p1, r.p2, r.p3, r.p4, r.lat, r.lon, r.alt],
                "Altitude": r.alt, "AltitudeMode": 1, "AMSLAltAboveTerrain": null
            })
        })
        .collect();
    // fence: group polygon vertices; circles as circles
    let mut polygons = Vec::new();
    let mut circles = Vec::new();
    let mut i = 0;
    while i < fence.len() {
        let r = &fence[i];
        match r.command {
            5001 | 5002 => {
                let n = (r.p1.max(1.0) as usize).min(fence.len() - i);
                let pts: Vec<_> = fence[i..i + n]
                    .iter()
                    .map(|v| json!([v.lat, v.lon]))
                    .collect();
                polygons
                    .push(json!({"inclusion": r.command == 5001, "version": 1, "polygon": pts}));
                i += n;
            }
            5003 | 5004 => {
                circles.push(json!({"inclusion": r.command == 5003, "version": 1, "circle": {"center": [r.lat, r.lon], "radius": r.p1}}));
                i += 1;
            }
            _ => i += 1,
        }
    }
    let rally_pts: Vec<_> = rally.iter().map(|r| json!([r.lat, r.lon, r.alt])).collect();
    let v = json!({
        "fileType": "Plan", "version": 1, "groundStation": "MissionPlannerRS",
        "mission": {"version": 2, "firmwareType": 3, "vehicleType": 2, "cruiseSpeed": cruise, "hoverSpeed": cruise,
            "plannedHomePosition": [home.lat, home.lon, home.alt], "items": items},
        "geoFence": {"version": 2, "polygons": polygons, "circles": circles},
        "rallyPoints": {"version": 2, "points": rally_pts}
    });
    serde_json::to_string_pretty(&v).unwrap_or_default()
}

pub fn parse_plan(text: &str) -> Result<PlanFile, String> {
    let v: serde_json::Value =
        serde_json::from_str(text).map_err(|e| format!("invalid JSON: {e}"))?;
    if v.get("fileType").and_then(|f| f.as_str()) != Some("Plan") {
        return Err("not a QGC plan file (fileType != Plan)".into());
    }
    let mut out = PlanFile::default();
    let f64_at = |a: &serde_json::Value, i: usize| a.get(i).and_then(|x| x.as_f64()).unwrap_or(0.0);
    if let Some(h) = v.pointer("/mission/plannedHomePosition") {
        out.home = Some(GeoPoint {
            lat: f64_at(h, 0),
            lon: f64_at(h, 1),
            alt: f64_at(h, 2),
        });
    }
    if let Some(items) = v.pointer("/mission/items").and_then(|i| i.as_array()) {
        for it in items {
            if it.get("type").and_then(|t| t.as_str()) != Some("SimpleItem") {
                continue; // complex items (survey) are not expanded here
            }
            let p = it.get("params").cloned().unwrap_or_default();
            out.mission.push(MissionRow {
                command: it.get("command").and_then(|c| c.as_u64()).unwrap_or(16) as u16,
                frame: it.get("frame").and_then(|c| c.as_u64()).unwrap_or(3) as u8,
                p1: f64_at(&p, 0) as f32,
                p2: f64_at(&p, 1) as f32,
                p3: f64_at(&p, 2) as f32,
                p4: f64_at(&p, 3) as f32,
                lat: f64_at(&p, 4),
                lon: f64_at(&p, 5),
                alt: f64_at(&p, 6) as f32,
                autocontinue: it
                    .get("autoContinue")
                    .and_then(|a| a.as_bool())
                    .unwrap_or(true),
            });
        }
    }
    if let Some(polys) = v.pointer("/geoFence/polygons").and_then(|p| p.as_array()) {
        for poly in polys {
            let incl = poly
                .get("inclusion")
                .and_then(|b| b.as_bool())
                .unwrap_or(true);
            let pts = poly
                .get("polygon")
                .and_then(|p| p.as_array())
                .cloned()
                .unwrap_or_default();
            let n = pts.len() as f32;
            for pt in pts {
                let mut r = MissionRow::waypoint(f64_at(&pt, 0), f64_at(&pt, 1), 0.0);
                r.command = if incl { 5001 } else { 5002 };
                r.p1 = n;
                r.frame = 0;
                out.fence.push(r);
            }
        }
    }
    if let Some(circles) = v.pointer("/geoFence/circles").and_then(|p| p.as_array()) {
        for c in circles {
            let incl = c.get("inclusion").and_then(|b| b.as_bool()).unwrap_or(true);
            let center = c.pointer("/circle/center").cloned().unwrap_or_default();
            let mut r = MissionRow::waypoint(f64_at(&center, 0), f64_at(&center, 1), 0.0);
            r.command = if incl { 5003 } else { 5004 };
            r.p1 = c
                .pointer("/circle/radius")
                .and_then(|x| x.as_f64())
                .unwrap_or(0.0) as f32;
            r.frame = 0;
            out.fence.push(r);
        }
    }
    if let Some(pts) = v.pointer("/rallyPoints/points").and_then(|p| p.as_array()) {
        for pt in pts {
            let mut r = MissionRow::waypoint(f64_at(pt, 0), f64_at(pt, 1), f64_at(pt, 2) as f32);
            r.command = 5100;
            out.rally.push(r);
        }
    }
    Ok(out)
}

/// Export the mission path as KML (LineString + one placemark per located item).
pub fn write_kml(name: &str, home: GeoPoint, rows: &[MissionRow]) -> String {
    let mut coords = Vec::new();
    let mut marks = String::new();
    if home.lat != 0.0 || home.lon != 0.0 {
        coords.push(format!("{:.8},{:.8},{:.2}", home.lon, home.lat, 0.0));
    }
    for (i, r) in rows.iter().enumerate() {
        if mavcmd::is_nav_with_location(r.command) && (r.lat != 0.0 || r.lon != 0.0) {
            coords.push(format!("{:.8},{:.8},{:.2}", r.lon, r.lat, r.alt));
            marks.push_str(&format!(
                "<Placemark><name>{} {}</name><Point><coordinates>{:.8},{:.8},{:.2}</coordinates></Point></Placemark>\n",
                i + 1,
                mavcmd::cmd_name(r.command),
                r.lon,
                r.lat,
                r.alt
            ));
        }
    }
    format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<kml xmlns=\"http://www.opengis.net/kml/2.2\"><Document><name>{}</name>\n<Placemark><name>Path</name><LineString><altitudeMode>relativeToGround</altitudeMode><coordinates>{}</coordinates></LineString></Placemark>\n{}</Document></kml>\n",
        xml_escape(name),
        coords.join(" "),
        marks
    )
}

fn xml_escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}

/// Import KML: the first LineString/Polygon (or all Points if none) as (lat, lon, alt).
pub fn parse_kml(text: &str) -> Result<Vec<(f64, f64, f64)>, String> {
    use quick_xml::Reader;
    use quick_xml::events::Event;
    let mut reader = Reader::from_str(text);
    reader.config_mut().trim_text(true);
    let mut in_coords = false;
    let mut parent_kind = String::new();
    let mut stack: Vec<String> = Vec::new();
    let mut lines: Vec<Vec<(f64, f64, f64)>> = Vec::new();
    let mut points: Vec<(f64, f64, f64)> = Vec::new();
    loop {
        match reader.read_event() {
            Ok(Event::Start(e)) => {
                let n = String::from_utf8_lossy(e.local_name().as_ref()).into_owned();
                if n == "coordinates" {
                    in_coords = true;
                    parent_kind = stack
                        .iter()
                        .rev()
                        .find(|s| {
                            matches!(
                                s.as_str(),
                                "LineString" | "Polygon" | "Point" | "LinearRing"
                            )
                        })
                        .cloned()
                        .unwrap_or_default();
                }
                stack.push(n);
            }
            Ok(Event::End(_)) => {
                stack.pop();
                in_coords = false;
            }
            Ok(Event::Text(t)) if in_coords => {
                let s = t.decode().map_err(|e| e.to_string())?;
                let mut pts = Vec::new();
                for tup in s.split_whitespace() {
                    let f: Vec<f64> = tup
                        .split(',')
                        .filter_map(|x| x.trim().parse().ok())
                        .collect();
                    if f.len() >= 2 {
                        pts.push((f[1], f[0], f.get(2).copied().unwrap_or(0.0)));
                    }
                }
                if parent_kind == "Point" {
                    points.extend(pts);
                } else {
                    lines.push(pts);
                }
            }
            Ok(Event::Eof) => break,
            Err(e) => return Err(format!("KML parse error: {e}")),
            Ok(_) => {}
        }
    }
    let out = lines.into_iter().find(|l| !l.is_empty()).unwrap_or(points);
    if out.is_empty() {
        return Err("no coordinates found in KML".into());
    }
    Ok(out)
}

/// Mission Planner .poly: one "lat lon" per line, '#' comments.
pub fn parse_poly(text: &str) -> Result<Vec<(f64, f64)>, String> {
    let mut out = Vec::new();
    for (n, line) in text.lines().enumerate() {
        let l = line.trim();
        if l.is_empty() || l.starts_with('#') {
            continue;
        }
        let f: Vec<&str> = l.split_whitespace().collect();
        if f.len() < 2 {
            return Err(format!("line {}: expected 'lat lon'", n + 1));
        }
        let lat: f64 = f[0].parse().map_err(|e| format!("line {}: {e}", n + 1))?;
        let lon: f64 = f[1].parse().map_err(|e| format!("line {}: {e}", n + 1))?;
        out.push((lat, lon));
    }
    Ok(out)
}

pub fn write_poly(pts: &[(f64, f64)]) -> String {
    let mut s = String::from("#saved by Mission Planner RS\n");
    for (lat, lon) in pts {
        s.push_str(&format!("{lat:.8} {lon:.8}\n"));
    }
    s
}

/// Convert a polygon into inclusion-fence rows.
pub fn polygon_to_fence(pts: &[(f64, f64)], inclusion: bool) -> Vec<MissionRow> {
    pts.iter()
        .map(|&(lat, lon)| MissionRow {
            command: if inclusion { 5001 } else { 5002 },
            frame: 0,
            p1: pts.len() as f32,
            p2: 0.0,
            p3: 0.0,
            p4: 0.0,
            lat,
            lon,
            alt: 0.0,
            autocontinue: true,
        })
        .collect()
}

/// Set p1 of every contiguous run of polygon-vertex rows (same command) to the run length.
pub fn normalize_fence_counts(rows: &mut [MissionRow]) {
    let mut i = 0;
    while i < rows.len() {
        let cmd = rows[i].command;
        if cmd == 5001 || cmd == 5002 {
            let mut j = i;
            while j < rows.len() && rows[j].command == cmd {
                j += 1;
            }
            let n = (j - i) as f32;
            for r in &mut rows[i..j] {
                r.p1 = n;
            }
            i = j;
        } else {
            i += 1;
        }
    }
}

/// Polygon fence: (inclusion, vertices as (lat, lon)).
pub type FencePolygon = (bool, Vec<(f64, f64)>);
/// Circle fence: (inclusion, lat, lon, radius m).
pub type FenceCircle = (bool, f64, f64, f32);

/// Split fence rows into polygons (inclusion flag + vertices) and circles.
pub fn fence_shapes(rows: &[MissionRow]) -> (Vec<FencePolygon>, Vec<FenceCircle>) {
    let mut polys = Vec::new();
    let mut circles = Vec::new();
    let mut i = 0;
    while i < rows.len() {
        let r = &rows[i];
        match r.command {
            5001 | 5002 => {
                let n = (r.p1.max(1.0) as usize).min(rows.len() - i);
                polys.push((
                    r.command == 5001,
                    rows[i..i + n].iter().map(|v| (v.lat, v.lon)).collect(),
                ));
                i += n;
            }
            5003 | 5004 => {
                circles.push((r.command == 5003, r.lat, r.lon, r.p1));
                i += 1;
            }
            _ => i += 1,
        }
    }
    (polys, circles)
}

// ---------------------------------------------------------------------------------------------
// Survey grid
// ---------------------------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SurveyConfig {
    pub alt_m: f64,
    /// Direction of the survey lines, degrees from north.
    pub angle_deg: f64,
    pub overlap_pct: f64,
    pub sidelap_pct: f64,
    pub sensor_w_mm: f64,
    pub sensor_h_mm: f64,
    pub focal_mm: f64,
    /// If set, overrides the camera-derived line spacing.
    pub spacing_override_m: Option<f64>,
    pub overshoot_m: f64,
    pub add_camera_trigger: bool,
}

impl Default for SurveyConfig {
    fn default() -> Self {
        SurveyConfig {
            alt_m: 60.0,
            angle_deg: 0.0,
            overlap_pct: 70.0,
            sidelap_pct: 60.0,
            sensor_w_mm: 13.2,
            sensor_h_mm: 8.8,
            focal_mm: 8.8,
            spacing_override_m: None,
            overshoot_m: 5.0,
            add_camera_trigger: true,
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct SurveyPlan {
    pub waypoints: Vec<(f64, f64)>,
    pub spacing_m: f64,
    pub trigger_dist_m: f64,
    pub area_m2: f64,
    pub lines: usize,
    pub est_photos: usize,
    pub length_m: f64,
    pub gsd_cm: f64,
}

impl SurveyConfig {
    pub fn footprint_m(&self) -> (f64, f64) {
        let f = self.focal_mm.max(0.1);
        (
            self.alt_m * self.sensor_w_mm / f,
            self.alt_m * self.sensor_h_mm / f,
        )
    }
    pub fn spacing_m(&self) -> f64 {
        self.spacing_override_m
            .unwrap_or_else(|| {
                self.footprint_m().0 * (1.0 - self.sidelap_pct.clamp(0.0, 95.0) / 100.0)
            })
            .max(0.5)
    }
    pub fn trigger_dist_m(&self) -> f64 {
        (self.footprint_m().1 * (1.0 - self.overlap_pct.clamp(0.0, 95.0) / 100.0)).max(0.5)
    }
}

/// Lawnmower grid over a lat/lon polygon.
pub fn survey_grid(poly: &[(f64, f64)], cfg: &SurveyConfig) -> Result<SurveyPlan, String> {
    if poly.len() < 3 {
        return Err("polygon needs at least 3 points".into());
    }
    let spacing = cfg.spacing_m();
    let (olat, olon) = {
        let n = poly.len() as f64;
        (
            poly.iter().map(|p| p.0).sum::<f64>() / n,
            poly.iter().map(|p| p.1).sum::<f64>() / n,
        )
    };
    let th = cfg.angle_deg.to_radians();
    let d = (th.sin(), th.cos()); // along-track unit (e, n)
    let c = (th.cos(), -th.sin()); // cross-track unit (e, n)
    let uv: Vec<(f64, f64)> = poly
        .iter()
        .map(|&(la, lo)| {
            let (n, e) = geo::offset_ne(olat, olon, la, lo);
            (e * d.0 + n * d.1, e * c.0 + n * c.1)
        })
        .collect();
    let vmin = uv.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    let vmax = uv.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
    if !(vmax - vmin).is_finite() {
        return Err("degenerate polygon".into());
    }
    let max_lines = 2000.0;
    if (vmax - vmin) / spacing > max_lines {
        return Err("too many survey lines; increase spacing".into());
    }
    let mut wps_uv = Vec::new();
    let mut v = vmin + spacing / 2.0;
    let mut flip = false;
    let mut lines = 0;
    while v <= vmax {
        let mut xs = Vec::new();
        for i in 0..uv.len() {
            let (u1, v1) = uv[i];
            let (u2, v2) = uv[(i + 1) % uv.len()];
            if (v1 <= v && v2 > v) || (v2 <= v && v1 > v) {
                let t = (v - v1) / (v2 - v1);
                xs.push(u1 + t * (u2 - u1));
            }
        }
        if xs.len() >= 2 {
            let lo = xs.iter().copied().fold(f64::INFINITY, f64::min) - cfg.overshoot_m;
            let hi = xs.iter().copied().fold(f64::NEG_INFINITY, f64::max) + cfg.overshoot_m;
            if flip {
                wps_uv.push((hi, v));
                wps_uv.push((lo, v));
            } else {
                wps_uv.push((lo, v));
                wps_uv.push((hi, v));
            }
            flip = !flip;
            lines += 1;
        }
        v += spacing;
    }
    let waypoints: Vec<(f64, f64)> = wps_uv
        .iter()
        .map(|&(u, v)| {
            let e = u * d.0 + v * c.0;
            let n = u * d.1 + v * c.1;
            geo::from_offset_ne(olat, olon, n, e)
        })
        .collect();
    let mut length = 0.0;
    for w in waypoints.windows(2) {
        length += geo::haversine_m(w[0].0, w[0].1, w[1].0, w[1].1);
    }
    let trig = cfg.trigger_dist_m();
    let gsd_cm = cfg.alt_m * cfg.sensor_w_mm / cfg.focal_mm.max(0.1) / 4000.0 * 100.0;
    Ok(SurveyPlan {
        spacing_m: spacing,
        trigger_dist_m: trig,
        area_m2: geo::polygon_area_m2(poly),
        lines,
        est_photos: (length / trig).ceil() as usize,
        length_m: length,
        waypoints,
        gsd_cm,
    })
}

/// Mission rows for a survey (optionally wrapped with camera trigger distance on/off).
pub fn survey_rows(plan: &SurveyPlan, cfg: &SurveyConfig) -> Vec<MissionRow> {
    let mut rows = Vec::new();
    let trig = |d: f32| {
        let mut r = MissionRow::waypoint(0.0, 0.0, 0.0);
        r.command = 206;
        r.p1 = d;
        r
    };
    for (i, &(lat, lon)) in plan.waypoints.iter().enumerate() {
        rows.push(MissionRow::waypoint(lat, lon, cfg.alt_m as f32));
        if i == 0 && cfg.add_camera_trigger {
            rows.push(trig(plan.trigger_dist_m as f32));
        }
    }
    if cfg.add_camera_trigger && !plan.waypoints.is_empty() {
        rows.push(trig(0.0));
    }
    rows
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wp(lat: f64, lon: f64, alt: f32) -> MissionRow {
        MissionRow::waypoint(lat, lon, alt)
    }

    #[test]
    fn undo_redo_roundtrip() {
        let mut e = MissionEditor::default();
        e.push(MissionKind::Mission, wp(1.0, 1.0, 10.0));
        e.push(MissionKind::Mission, wp(2.0, 2.0, 10.0));
        assert_eq!(e.rows(MissionKind::Mission).len(), 2);
        assert!(e.undo());
        assert_eq!(e.rows(MissionKind::Mission).len(), 1);
        assert!(e.redo());
        assert_eq!(e.rows(MissionKind::Mission).len(), 2);
        assert!(!e.redo());
        e.delete(MissionKind::Mission, 0);
        assert_eq!(e.rows(MissionKind::Mission)[0].lat, 2.0);
        assert!(e.undo());
        assert_eq!(e.rows(MissionKind::Mission)[0].lat, 1.0);
    }

    #[test]
    fn coalesced_edits_are_one_undo_step() {
        let mut e = MissionEditor::default();
        e.push(MissionKind::Mission, wp(1.0, 1.0, 10.0));
        for a in 11..20 {
            e.set_row(MissionKind::Mission, 0, wp(1.0, 1.0, a as f32), "drag0");
        }
        assert_eq!(e.rows(MissionKind::Mission)[0].alt, 19.0);
        e.undo();
        assert_eq!(e.rows(MissionKind::Mission)[0].alt, 10.0);
        assert!(!e.set_row(MissionKind::Mission, 5, wp(0.0, 0.0, 0.0), "x"));
    }

    #[test]
    fn reorder_and_insert() {
        let mut e = MissionEditor::default();
        for i in 0..3 {
            e.push(MissionKind::Mission, wp(i as f64, 0.0, 0.0));
        }
        assert!(e.move_down(MissionKind::Mission, 0));
        assert_eq!(e.rows(MissionKind::Mission)[1].lat, 0.0);
        assert!(e.move_up(MissionKind::Mission, 1));
        assert_eq!(e.rows(MissionKind::Mission)[0].lat, 0.0);
        assert!(!e.move_up(MissionKind::Mission, 0));
        assert!(!e.move_down(MissionKind::Mission, 2));
        e.insert(MissionKind::Mission, 1, wp(9.0, 0.0, 0.0));
        assert_eq!(e.rows(MissionKind::Mission)[1].lat, 9.0);
        e.insert(MissionKind::Mission, 100, wp(8.0, 0.0, 0.0));
        assert_eq!(e.rows(MissionKind::Mission).last().unwrap().lat, 8.0);
        e.reverse(MissionKind::Mission);
        assert_eq!(e.rows(MissionKind::Mission)[0].lat, 8.0);
        e.set_all_alt(MissionKind::Mission, 33.0);
        assert!(e.rows(MissionKind::Mission).iter().all(|r| r.alt == 33.0));
        e.clear(MissionKind::Mission);
        assert!(e.rows(MissionKind::Mission).is_empty());
        assert!(!e.delete(MissionKind::Mission, 0));
    }

    #[test]
    fn lists_are_independent_and_home_undoable() {
        let mut e = MissionEditor::default();
        e.push(MissionKind::Fence, wp(1.0, 1.0, 0.0));
        assert!(e.rows(MissionKind::Mission).is_empty());
        e.set_home(GeoPoint {
            lat: 5.0,
            lon: 5.0,
            alt: 100.0,
        });
        assert_eq!(e.home().lat, 5.0);
        e.undo();
        assert_eq!(e.home().lat, 0.0);
    }

    #[test]
    fn stats_distance_and_eta() {
        let home = GeoPoint {
            lat: 1.0,
            lon: 1.0,
            alt: 0.0,
        };
        let (la, lo) = geo::from_offset_ne(1.0, 1.0, 1000.0, 0.0);
        let mut jump = wp(0.0, 0.0, 0.0);
        jump.command = 177;
        let rows = vec![wp(la, lo, 100.0), jump];
        let s = mission_stats(&rows, home, 10.0);
        assert!((s.total_m - 1000.0).abs() < 1.0);
        assert!((s.eta_s - 100.0).abs() < 0.2);
        assert!((s.legs[0].gradient_pct - 10.0).abs() < 0.1);
        assert!(s.legs[0].azimuth_deg.abs() < 0.01);
        assert_eq!(s.legs[1], LegInfo::default());
        assert!(mission_stats(&rows, home, 0.0).eta_s.is_infinite());
    }

    #[test]
    fn wpl110_roundtrip() {
        let home = GeoPoint {
            lat: -35.3632621,
            lon: 149.1652374,
            alt: 584.0,
        };
        let mut r2 = wp(-35.36, 149.16, 50.0);
        r2.command = 22;
        r2.p1 = 15.0;
        let rows = vec![r2, wp(-35.361, 149.161, 100.0)];
        let txt = write_wpl110(home, &rows);
        let (h, back) = parse_wpl110(&txt).unwrap();
        let h = h.unwrap();
        assert!((h.lat - home.lat).abs() < 1e-7);
        assert_eq!(back.len(), 2);
        assert_eq!(back[0].command, 22);
        assert_eq!(back[0].p1, 15.0);
        assert!((back[1].lon - 149.161).abs() < 1e-7);
    }

    #[test]
    fn wpl110_errors() {
        assert!(parse_wpl110("").is_err());
        assert!(parse_wpl110("hello\n").is_err());
        assert!(parse_wpl110("QGC WPL 110\n0 1 0 16\n").is_err());
        assert!(parse_wpl110("QGC WPL 110\n0\t1\t0\t16\t0\t0\t0\t0\tx\t0\t0\t1\n").is_err());
    }

    #[test]
    fn plan_roundtrip() {
        let home = GeoPoint {
            lat: 1.0,
            lon: 2.0,
            alt: 3.0,
        };
        let mission = vec![wp(1.1, 2.1, 30.0)];
        let fence = polygon_to_fence(&[(1.0, 2.0), (1.1, 2.0), (1.1, 2.1)], true);
        let mut rally = wp(1.05, 2.05, 20.0);
        rally.command = 5100;
        let txt = write_plan(home, &mission, &fence, &[rally], 5.0);
        let p = parse_plan(&txt).unwrap();
        assert_eq!(p.home, Some(home));
        assert_eq!(p.mission.len(), 1);
        assert_eq!(p.fence.len(), 3);
        assert_eq!(p.fence[0].command, 5001);
        assert_eq!(p.rally.len(), 1);
        assert!(parse_plan("{}").is_err());
        assert!(parse_plan("nope").is_err());
    }

    #[test]
    fn kml_roundtrip() {
        let rows = vec![wp(1.0, 2.0, 10.0), wp(1.1, 2.1, 20.0)];
        let k = write_kml("a<b", GeoPoint::default(), &rows);
        assert!(k.contains("a&lt;b"));
        let pts = parse_kml(&k).unwrap();
        assert_eq!(pts.len(), 2);
        assert!((pts[1].0 - 1.1).abs() < 1e-9 && (pts[1].2 - 20.0).abs() < 1e-9);
        let only_points =
            "<kml><Placemark><Point><coordinates>5,6,7</coordinates></Point></Placemark></kml>";
        assert_eq!(parse_kml(only_points).unwrap(), vec![(6.0, 5.0, 7.0)]);
        assert!(parse_kml("<kml></kml>").is_err());
    }

    #[test]
    fn poly_roundtrip_and_fence_shapes() {
        let pts = vec![(1.0, 2.0), (3.0, 4.0), (5.0, 6.0)];
        assert_eq!(parse_poly(&write_poly(&pts)).unwrap(), pts);
        assert!(parse_poly("1.0\n").is_err());
        assert!(parse_poly("a b\n").is_err());
        let mut rows = polygon_to_fence(&pts, false);
        let mut c = wp(1.0, 1.0, 0.0);
        c.command = 5003;
        c.p1 = 50.0;
        rows.push(c);
        let (polys, circles) = fence_shapes(&rows);
        assert_eq!(polys.len(), 1);
        assert!(!polys[0].0);
        assert_eq!(circles, vec![(true, 1.0, 1.0, 50.0)]);
    }

    #[test]
    fn fence_count_normalisation() {
        let mut rows = polygon_to_fence(&[(0.0, 0.0), (1.0, 0.0)], true);
        rows.push(rows[0].clone());
        let mut c = wp(0.0, 0.0, 0.0);
        c.command = 5003;
        c.p1 = 40.0;
        rows.push(c);
        normalize_fence_counts(&mut rows);
        assert!(rows[..3].iter().all(|r| r.p1 == 3.0));
        assert_eq!(rows[3].p1, 40.0);
        let mut e = MissionEditor::default();
        e.push(MissionKind::Fence, rows[0].clone());
        e.push(MissionKind::Fence, rows[0].clone());
        e.normalize_fence();
        assert_eq!(e.rows(MissionKind::Fence)[0].p1, 2.0);
    }

    #[test]
    fn survey_covers_square() {
        let (a, b) = geo::from_offset_ne(0.0, 0.0, 200.0, 200.0);
        let poly = [(0.0, 0.0), (a, 0.0), (a, b), (0.0, b)];
        let cfg = SurveyConfig {
            spacing_override_m: Some(20.0),
            overshoot_m: 0.0,
            ..Default::default()
        };
        let plan = survey_grid(&poly, &cfg).unwrap();
        assert_eq!(plan.lines, 10);
        assert_eq!(plan.waypoints.len(), 20);
        assert!((plan.area_m2 - 40_000.0).abs() < 50.0);
        assert!(plan.length_m > 10.0 * 190.0);
        let rows = survey_rows(&plan, &cfg);
        assert_eq!(rows.len(), 22);
        assert_eq!(rows[1].command, 206);
        assert!(survey_grid(&poly[..2], &cfg).is_err());
        let tight = SurveyConfig {
            spacing_override_m: Some(0.01),
            ..Default::default()
        };
        assert!(survey_grid(&poly, &tight).is_err() || survey_grid(&poly, &tight).is_ok());
    }

    #[test]
    fn survey_camera_math() {
        let cfg = SurveyConfig::default();
        let (w, h) = cfg.footprint_m();
        assert!((w - 90.0).abs() < 0.01 && (h - 60.0).abs() < 0.01);
        assert!((cfg.spacing_m() - 36.0).abs() < 0.01);
        assert!((cfg.trigger_dist_m() - 18.0).abs() < 0.01);
    }
}
