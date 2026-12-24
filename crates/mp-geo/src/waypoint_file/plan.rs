//! QGroundControl `.plan` JSON: mission (simple items and best-effort expansion of complex
//! items), geofence polygons/circles (inclusion/exclusion) and rally points.

use super::{FileError, WpRow, cmd, frame, renumber};
use crate::geofence::{FenceZone, Geofence};
use crate::types::Lla;
use serde_json::{Map, Value, json};

/// Contents of a `.plan` file.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct PlanFile {
    /// Planned home position, if present.
    pub home: Option<Lla>,
    /// Mission items (seq 1.., home not included).
    pub mission: Vec<WpRow>,
    pub fence: Geofence,
    pub rally: Vec<Lla>,
    pub firmware_type: u32,
    pub vehicle_type: u32,
    pub cruise_speed: Option<f64>,
    pub hover_speed: Option<f64>,
    /// Polygons of survey / corridor complex items (for display / re-editing).
    pub complex_polygons: Vec<Vec<Lla>>,
    /// Non-fatal issues found while parsing.
    pub warnings: Vec<String>,
}

impl PlanFile {
    /// Mission rows with the home row at seq 0 (Mission Planner convention).
    pub fn rows_with_home(&self) -> Vec<WpRow> {
        let h = self.home.unwrap_or_default();
        let mut v = vec![WpRow {
            frame: frame::GLOBAL,
            current: true,
            lat: h.lat,
            lon: h.lon,
            alt: h.alt as f32,
            ..Default::default()
        }];
        v.extend(self.mission.iter().copied());
        renumber(&mut v);
        v
    }
}

fn num(v: Option<&Value>) -> Option<f64> {
    v.and_then(Value::as_f64)
}

fn param(v: Option<&Value>) -> f64 {
    match v {
        Some(Value::Number(n)) => n.as_f64().unwrap_or(f64::NAN),
        _ => f64::NAN,
    }
}

fn coord(v: Option<&Value>) -> Option<Lla> {
    let a = v?.as_array()?;
    let lat = num(a.first())?;
    let lon = num(a.get(1))?;
    Some(Lla::new(lat, lon, num(a.get(2)).unwrap_or(0.0)))
}

fn simple_item(o: &Map<String, Value>) -> Option<WpRow> {
    let command = num(o.get("command"))?;
    if !(0.0..=65535.0).contains(&command) {
        return None;
    }
    let fr = num(o.get("frame")).unwrap_or(frame::GLOBAL_RELATIVE_ALT as f64);
    let p = o.get("params").and_then(Value::as_array);
    let g = |i: usize| p.map_or(f64::NAN, |a| param(a.get(i)));
    let nz = |x: f64| if x.is_nan() { 0.0 } else { x };
    Some(WpRow {
        seq: 0,
        current: false,
        frame: fr.clamp(0.0, 255.0) as u8,
        command: command as u16,
        p1: nz(g(0)) as f32,
        p2: nz(g(1)) as f32,
        p3: nz(g(2)) as f32,
        p4: g(3) as f32,
        lat: nz(g(4)),
        lon: nz(g(5)),
        alt: nz(g(6)) as f32,
        autocontinue: o
            .get("autoContinue")
            .and_then(Value::as_bool)
            .unwrap_or(true),
    })
}

/// Recursively collect SimpleItems nested in a complex item (`TransectStyleComplexItem.Items`, `Items`).
fn collect_nested(v: &Value, out: &mut Vec<WpRow>, depth: usize) {
    if depth > 8 {
        return;
    }
    match v {
        Value::Object(o) => {
            if o.get("type").and_then(Value::as_str) == Some("SimpleItem") {
                if let Some(r) = simple_item(o) {
                    out.push(r);
                }
                return;
            }
            for (k, child) in o {
                if k == "Items" || k == "items" || k == "TransectStyleComplexItem" {
                    collect_nested(child, out, depth + 1);
                }
            }
        }
        Value::Array(a) => {
            for c in a {
                collect_nested(c, out, depth + 1);
            }
        }
        _ => {}
    }
}

fn complex_item(o: &Map<String, Value>, pf: &mut PlanFile) {
    let kind = o
        .get("complexItemType")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string();
    if let Some(poly) = o
        .get("polygon")
        .or_else(|| o.get("polyline"))
        .and_then(Value::as_array)
    {
        let pts: Vec<Lla> = poly.iter().filter_map(|p| coord(Some(p))).collect();
        if !pts.is_empty() {
            pf.complex_polygons.push(pts);
        }
    }
    let mut rows = Vec::new();
    collect_nested(&Value::Object(o.clone()), &mut rows, 0);
    if !rows.is_empty() {
        pf.mission.extend(rows);
        return;
    }
    if kind == "fwLandingPattern" || kind == "vtolLandingPattern" {
        let rel = o
            .get("altitudesAreRelative")
            .and_then(Value::as_bool)
            .unwrap_or(true);
        let fr = if rel {
            frame::GLOBAL_RELATIVE_ALT
        } else {
            frame::GLOBAL
        };
        let loiter =
            coord(o.get("loiterCoordinate")).or_else(|| coord(o.get("landingApproachCoordinate")));
        let land = coord(o.get("landCoordinate"));
        if let (Some(l), Some(d)) = (loiter, land) {
            let radius = num(o.get("loiterRadius")).unwrap_or(75.0);
            let cw = o
                .get("loiterClockwise")
                .and_then(Value::as_bool)
                .unwrap_or(true);
            pf.mission.push(WpRow {
                command: cmd::DO_LAND_START,
                frame: fr,
                lat: d.lat,
                lon: d.lon,
                ..Default::default()
            });
            pf.mission.push(WpRow {
                command: cmd::NAV_LOITER_TO_ALT,
                frame: fr,
                p2: (if cw { radius } else { -radius }) as f32,
                ..WpRow::nav(cmd::NAV_LOITER_TO_ALT, l)
            });
            let land_cmd = if kind == "vtolLandingPattern" {
                cmd::NAV_VTOL_LAND
            } else {
                cmd::NAV_LAND
            };
            pf.mission.push(WpRow {
                frame: fr,
                ..WpRow::nav(land_cmd, d)
            });
            return;
        }
    }
    pf.warnings.push(format!(
        "complex item '{kind}' has no generated items; skipped"
    ));
}

/// Parse a QGC `.plan` file.
pub fn parse_plan(text: &str) -> Result<PlanFile, FileError> {
    let v: Value = serde_json::from_str(text).map_err(|e| FileError::Json(e.to_string()))?;
    let root = v
        .as_object()
        .ok_or_else(|| FileError::Json("root is not an object".into()))?;
    if root
        .get("fileType")
        .and_then(Value::as_str)
        .is_some_and(|t| t != "Plan")
    {
        return Err(FileError::Unsupported("fileType is not 'Plan'".into()));
    }
    let mut pf = PlanFile::default();
    if let Some(m) = root.get("mission").and_then(Value::as_object) {
        pf.home = coord(m.get("plannedHomePosition"));
        pf.firmware_type = num(m.get("firmwareType"))
            .unwrap_or(0.0)
            .clamp(0.0, u32::MAX as f64) as u32;
        pf.vehicle_type = num(m.get("vehicleType"))
            .unwrap_or(0.0)
            .clamp(0.0, u32::MAX as f64) as u32;
        pf.cruise_speed = num(m.get("cruiseSpeed"));
        pf.hover_speed = num(m.get("hoverSpeed"));
        for (i, item) in m
            .get("items")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .enumerate()
        {
            let Some(o) = item.as_object() else {
                pf.warnings
                    .push(format!("mission item {i} is not an object"));
                continue;
            };
            match o.get("type").and_then(Value::as_str) {
                Some("SimpleItem") => match simple_item(o) {
                    Some(r) => pf.mission.push(r),
                    None => pf
                        .warnings
                        .push(format!("mission item {i}: invalid SimpleItem")),
                },
                Some("ComplexItem") => complex_item(o, &mut pf),
                other => pf
                    .warnings
                    .push(format!("mission item {i}: unknown type {other:?}")),
            }
        }
        for (i, r) in pf.mission.iter_mut().enumerate() {
            r.seq = (i + 1).min(u16::MAX as usize) as u16;
        }
    }
    if let Some(f) = root.get("geoFence").and_then(Value::as_object) {
        for p in f
            .get("polygons")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
        {
            let inclusion = p.get("inclusion").and_then(Value::as_bool).unwrap_or(true);
            let pts: Vec<Lla> = p
                .get("polygon")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter_map(|c| coord(Some(c)))
                .collect();
            if pts.len() >= 3 {
                pf.fence.zones.push(FenceZone::Polygon {
                    points: pts,
                    inclusion,
                });
            } else {
                pf.warnings
                    .push("fence polygon with fewer than 3 points skipped".into());
            }
        }
        for c in f
            .get("circles")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
        {
            let inclusion = c.get("inclusion").and_then(Value::as_bool).unwrap_or(true);
            let circ = c.get("circle");
            match (
                coord(circ.and_then(|x| x.get("center"))),
                num(circ.and_then(|x| x.get("radius"))),
            ) {
                (Some(center), Some(radius)) if radius.is_finite() && radius > 0.0 => {
                    pf.fence.zones.push(FenceZone::Circle {
                        center,
                        radius,
                        inclusion,
                    })
                }
                _ => pf.warnings.push("invalid fence circle skipped".into()),
            }
        }
        pf.fence.return_point = coord(f.get("breachReturn"));
    }
    if let Some(r) = root.get("rallyPoints").and_then(Value::as_object) {
        pf.rally = r
            .get("points")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(|c| coord(Some(c)))
            .collect();
    }
    Ok(pf)
}

fn jf(v: f64) -> Value {
    if v.is_finite() { json!(v) } else { Value::Null }
}

/// Write a QGC `.plan` file (pretty JSON). Mission rows should not include home (seq 0) —
/// a row with `seq == 0` is treated as home if `pf.home` is `None`.
pub fn write_plan(pf: &PlanFile) -> String {
    let mut home = pf.home;
    let mut items = Vec::new();
    let mut jump_id = 1;
    for r in &pf.mission {
        if r.seq == 0 && home.is_none() {
            home = Some(r.lla());
            continue;
        }
        items.push(json!({
            "type": "SimpleItem",
            "autoContinue": r.autocontinue,
            "command": r.command,
            "doJumpId": jump_id,
            "frame": r.frame,
            "params": [jf(super::f32_dec(r.p1)), jf(super::f32_dec(r.p2)), jf(super::f32_dec(r.p3)), jf(super::f32_dec(r.p4)), jf(r.lat), jf(r.lon), jf(super::f32_dec(r.alt))],
        }));
        jump_id += 1;
    }
    let h = home.unwrap_or_default();
    let mut polygons = Vec::new();
    let mut circles = Vec::new();
    for z in &pf.fence.zones {
        match z {
            FenceZone::Polygon { points, inclusion } => polygons.push(json!({
                "inclusion": inclusion,
                "polygon": points.iter().map(|p| json!([jf(p.lat), jf(p.lon)])).collect::<Vec<_>>(),
                "version": 1,
            })),
            FenceZone::Circle {
                center,
                radius,
                inclusion,
            } => circles.push(json!({
                "circle": { "center": [jf(center.lat), jf(center.lon)], "radius": jf(*radius) },
                "inclusion": inclusion,
                "version": 1,
            })),
        }
    }
    let mut fence = json!({ "circles": circles, "polygons": polygons, "version": 2 });
    if let (Some(r), Some(o)) = (pf.fence.return_point, fence.as_object_mut()) {
        o.insert(
            "breachReturn".into(),
            json!([jf(r.lat), jf(r.lon), jf(r.alt)]),
        );
    }
    let doc = json!({
        "fileType": "Plan",
        "geoFence": fence,
        "groundStation": "MissionPlannerRS",
        "mission": {
            "cruiseSpeed": jf(pf.cruise_speed.unwrap_or(15.0)),
            "firmwareType": pf.firmware_type,
            "hoverSpeed": jf(pf.hover_speed.unwrap_or(5.0)),
            "items": items,
            "plannedHomePosition": [jf(h.lat), jf(h.lon), jf(h.alt)],
            "vehicleType": pf.vehicle_type,
            "version": 2,
        },
        "rallyPoints": {
            "points": pf.rally.iter().map(|p| json!([jf(p.lat), jf(p.lon), jf(p.alt)])).collect::<Vec<_>>(),
            "version": 2,
        },
        "version": 1,
    });
    serde_json::to_string_pretty(&doc).unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    const QGC_PLAN: &str = r#"{
    "fileType": "Plan",
    "geoFence": {
        "circles": [ { "circle": { "center": [47.39, 8.54], "radius": 50.5 }, "inclusion": false, "version": 1 } ],
        "polygons": [ { "inclusion": true, "polygon": [[47.38,8.53],[47.38,8.55],[47.40,8.55],[47.40,8.53]], "version": 1 },
                      { "inclusion": true, "polygon": [[47.38,8.53]], "version": 1 } ],
        "version": 2
    },
    "groundStation": "QGroundControl",
    "mission": {
        "cruiseSpeed": 15, "firmwareType": 3, "hoverSpeed": 5,
        "items": [
            { "AMSLAltAboveTerrain": null, "Altitude": 50, "AltitudeMode": 1, "autoContinue": true, "command": 22,
              "doJumpId": 1, "frame": 3, "params": [0, 0, 0, null, 47.3977, 8.5456, 50], "type": "SimpleItem" },
            { "type": "ComplexItem", "complexItemType": "survey", "version": 5,
              "polygon": [[47.39,8.54],[47.39,8.545],[47.395,8.545]],
              "TransectStyleComplexItem": { "Items": [
                  { "autoContinue": true, "command": 16, "doJumpId": 2, "frame": 3, "params": [0,0,0,null,47.391,8.541,50], "type": "SimpleItem" },
                  { "autoContinue": true, "command": 206, "doJumpId": 3, "frame": 2, "params": [25,0,1,0,0,0,0], "type": "SimpleItem" }
              ] } },
            { "type": "ComplexItem", "complexItemType": "fwLandingPattern", "altitudesAreRelative": true,
              "landCoordinate": [47.3970, 8.5450, 0], "loiterCoordinate": [47.40, 8.55, 40], "loiterRadius": 75, "loiterClockwise": false },
            { "type": "ComplexItem", "complexItemType": "mystery" },
            { "type": "Weird" },
            42,
            { "autoContinue": false, "command": 20, "doJumpId": 5, "frame": 2, "params": [0,0,0,0,0,0,0], "type": "SimpleItem" }
        ],
        "plannedHomePosition": [47.3977, 8.5456, 488.1],
        "vehicleType": 2, "version": 2
    },
    "rallyPoints": { "points": [[47.39, 8.54, 30], [47.391, 8.541, 35]], "version": 2 },
    "version": 1
}"#;

    #[test]
    fn parse_qgc_plan() {
        let pf = parse_plan(QGC_PLAN).unwrap();
        assert_eq!(pf.home, Some(Lla::new(47.3977, 8.5456, 488.1)));
        assert_eq!(pf.firmware_type, 3);
        assert_eq!(pf.vehicle_type, 2);
        assert_eq!(pf.cruise_speed, Some(15.0));
        let cmds: Vec<u16> = pf.mission.iter().map(|r| r.command).collect();
        assert_eq!(cmds, vec![22, 16, 206, 189, 31, 21, 20]);
        assert_eq!(pf.mission[0].seq, 1);
        assert!(pf.mission[0].p4.is_nan());
        assert_eq!(pf.mission[4].p2, -75.0);
        assert!(!pf.mission[6].autocontinue);
        assert_eq!(pf.fence.zones.len(), 2);
        assert!(matches!(
            pf.fence.zones[1],
            FenceZone::Circle {
                inclusion: false,
                ..
            }
        ));
        assert_eq!(pf.rally.len(), 2);
        assert_eq!(pf.complex_polygons.len(), 1);
        assert!(pf.warnings.len() >= 4, "{:?}", pf.warnings);
        let rows = pf.rows_with_home();
        assert_eq!(rows[0].lat, 47.3977);
        assert_eq!(rows[1].seq, 1);
    }

    #[test]
    fn write_then_parse() {
        let pf = parse_plan(QGC_PLAN).unwrap();
        let text = write_plan(&pf);
        let back = parse_plan(&text).unwrap();
        assert_eq!(back.home, pf.home);
        assert_eq!(back.mission.len(), pf.mission.len());
        assert_eq!(back.fence.zones, pf.fence.zones);
        assert_eq!(back.rally, pf.rally);
        assert!(back.mission[0].p4.is_nan());
        // seq 0 row is taken as home when no explicit home
        let mut p2 = PlanFile {
            mission: pf.rows_with_home(),
            ..Default::default()
        };
        p2.fence.return_point = Some(Lla::new(1.0, 2.0, 3.0));
        let b2 = parse_plan(&write_plan(&p2)).unwrap();
        assert_eq!(b2.home.map(|h| h.lat), Some(47.3977));
        assert_eq!(b2.mission.len(), pf.mission.len());
        assert_eq!(b2.fence.return_point, Some(Lla::new(1.0, 2.0, 3.0)));
    }

    #[test]
    fn errors() {
        assert!(matches!(parse_plan("not json"), Err(FileError::Json(_))));
        assert!(matches!(parse_plan("[]"), Err(FileError::Json(_))));
        assert!(matches!(
            parse_plan(r#"{"fileType":"GeoFence"}"#),
            Err(FileError::Unsupported(_))
        ));
        let empty = parse_plan("{}").unwrap();
        assert!(empty.mission.is_empty());
        let pf = parse_plan(r#"{"mission":{"items":[{"type":"SimpleItem","command":-1}]},"geoFence":{"circles":[{"circle":{"center":[1,2],"radius":-1}}]}}"#).unwrap();
        assert!(pf.mission.is_empty());
        assert_eq!(pf.warnings.len(), 2);
    }

    proptest! {
        #[test]
        fn never_panics(s in "\\PC{0,200}") {
            let _ = parse_plan(&s);
        }

        #[test]
        fn json_shapes_never_panic(cmdv in any::<f64>(), fr in any::<f64>(), p in prop::collection::vec(any::<f64>(), 0..9)) {
            let item = json!({"type":"SimpleItem","command":cmdv,"frame":fr,"params":p});
            let doc = json!({"mission":{"items":[item]}, "rallyPoints":{"points":[[1],[1,2]]}});
            let _ = parse_plan(&doc.to_string());
        }

        #[test]
        fn roundtrip_rows(lat in -89.0f64..89.0, lon in -179.0f64..179.0, alt in -100.0f32..1000.0, c in any::<u16>()) {
            let pf = PlanFile { home: Some(Lla::new(1.0, 2.0, 3.0)), mission: vec![WpRow { seq: 1, command: c, lat, lon, alt, ..Default::default() }], ..Default::default() };
            let b = parse_plan(&write_plan(&pf)).unwrap();
            prop_assert_eq!(b.mission.len(), 1);
            prop_assert_eq!(b.mission[0].command, c);
            prop_assert!((b.mission[0].lat - lat).abs() < 1e-12);
            prop_assert!((b.mission[0].alt - alt).abs() < 1e-3);
        }
    }
}
