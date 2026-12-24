//! CSV and KML export, and the vehicle track used for the log map.

use crate::data::{LogData, LogKind, Value};
use crate::events::mode_changes;

fn csv_field(s: &str) -> String {
    if s.contains([',', '"', '\n', '\r']) {
        format!("\"{}\"", s.replace('"', "\"\""))
    } else {
        s.to_string()
    }
}

/// One message type as CSV: header `TimeUS,<fields>` then one row per message. None if the type is absent.
pub fn to_csv(data: &LogData, msg: &str) -> Option<String> {
    let t = data.table(msg)?;
    // prefix the log clock only when the message has no time column of its own
    let has_time = t
        .format
        .columns
        .iter()
        .any(|c| c == "TimeUS" || c == "TimeMS");
    let mut header: Vec<String> = if has_time {
        Vec::new()
    } else {
        vec!["TimeUS".into()]
    };
    header.extend(t.format.columns.iter().map(|c| csv_field(c)));
    let mut out = header.join(",");
    out.push('\n');
    for row in 0..t.len() {
        let mut cells: Vec<String> = if has_time {
            Vec::new()
        } else {
            vec![t.time_us.get(row).copied().unwrap_or(0).to_string()]
        };
        cells.extend(t.row(row).iter().map(|v| csv_field(&v.render())));
        out.push_str(&cells.join(","));
        out.push('\n');
    }
    Some(out)
}

/// Every message in file order: `TimeUS,NAME,v1,v2,...` (ragged rows, like Mission Planner's CSV export).
pub fn to_csv_all(data: &LogData) -> String {
    let mut out = String::new();
    data.for_each_message(|name, ts, vals| {
        out.push_str(&ts.to_string());
        out.push(',');
        out.push_str(&csv_field(name));
        for v in vals {
            out.push(',');
            out.push_str(&csv_field(&v.render()));
        }
        out.push('\n');
    });
    out
}

/// A point of the vehicle's track (degrees, metres AMSL).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrackPoint {
    pub time_us: u64,
    pub lat: f64,
    pub lon: f64,
    pub alt: f64,
}

/// Vehicle track from POS (EKF), else GPS (first instance), else tlog GLOBAL_POSITION_INT / GPS_RAW_INT.
pub fn track(data: &LogData) -> Vec<TrackPoint> {
    let grab = |msg: &str,
                lat: &str,
                lon: &str,
                alt: &str,
                scale_ll: f64,
                scale_alt: f64,
                inst: Option<u32>|
     -> Vec<TrackPoint> {
        let (Some(la), Some(lo), Some(al)) = (
            data.series_instance(msg, inst, lat),
            data.series_instance(msg, inst, lon),
            data.series_instance(msg, inst, alt),
        ) else {
            return Vec::new();
        };
        la.t.iter()
            .zip(la.v.iter().zip(lo.v.iter().zip(al.v.iter())))
            .filter_map(|(t, (a, (b, c)))| {
                let (lat, lon, alt) = (a * scale_ll, b * scale_ll, c * scale_alt);
                let ok = lat.is_finite()
                    && lon.is_finite()
                    && (lat != 0.0 || lon != 0.0)
                    && lat.abs() <= 90.0
                    && lon.abs() <= 180.0;
                ok.then_some(TrackPoint {
                    time_us: (t * 1e6) as u64,
                    lat,
                    lon,
                    alt: if alt.is_finite() { alt } else { 0.0 },
                })
            })
            .collect()
    };
    if data.kind == LogKind::Tlog {
        let p = grab("GLOBAL_POSITION_INT", "lat", "lon", "alt", 1e-7, 1e-3, None);
        if !p.is_empty() {
            return p;
        }
        return grab("GPS_RAW_INT", "lat", "lon", "alt", 1e-7, 1e-3, None);
    }
    let p = grab("POS", "Lat", "Lng", "Alt", 1.0, 1.0, None);
    if !p.is_empty() {
        return p;
    }
    let inst = data.instances("GPS").first().copied();
    grab("GPS", "Lat", "Lng", "Alt", 1.0, 1.0, inst)
}

fn xml_escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

/// KML with the flight path (absolute altitude) and a placemark at each flight-mode change.
/// None if the log has no positions.
pub fn to_kml(data: &LogData, name: &str) -> Option<String> {
    let pts = track(data);
    if pts.is_empty() {
        return None;
    }
    let mut out = String::new();
    out.push_str("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<kml xmlns=\"http://www.opengis.net/kml/2.2\">\n<Document>\n");
    out.push_str(&format!("<name>{}</name>\n", xml_escape(name)));
    out.push_str("<Style id=\"track\"><LineStyle><color>ff00ffff</color><width>3</width></LineStyle></Style>\n");
    out.push_str("<Placemark><name>Flight path</name><styleUrl>#track</styleUrl><LineString><extrude>0</extrude><altitudeMode>absolute</altitudeMode><coordinates>\n");
    for p in &pts {
        out.push_str(&format!("{:.7},{:.7},{:.2}\n", p.lon, p.lat, p.alt));
    }
    out.push_str("</coordinates></LineString></Placemark>\n");
    for m in mode_changes(data) {
        // position at (or just after) the mode change
        let idx = pts
            .partition_point(|p| p.time_us < m.time_us)
            .min(pts.len() - 1);
        if let Some(p) = pts.get(idx) {
            out.push_str(&format!(
                "<Placemark><name>{}</name><Point><altitudeMode>absolute</altitudeMode><coordinates>{:.7},{:.7},{:.2}</coordinates></Point></Placemark>\n",
                xml_escape(&m.name),
                p.lon,
                p.lat,
                p.alt
            ));
        }
    }
    out.push_str("</Document>\n</kml>\n");
    Some(out)
}

/// Render a value list as one CSV line (helper for streaming exports).
pub fn csv_line(values: &[Value]) -> String {
    values
        .iter()
        .map(|v| csv_field(&v.render()))
        .collect::<Vec<_>>()
        .join(",")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dataflash::parse_bin;

    #[test]
    fn csv_exports() {
        let d = parse_bin(&crate::dataflash::tests_support::sample());
        let csv = to_csv(&d, "ATT").unwrap();
        let mut lines = csv.lines();
        assert_eq!(lines.next(), Some("TimeUS,Roll,Pitch,Yaw"));
        assert_eq!(lines.next(), Some("0,1.5,-2.25,359.99"));
        let tl = crate::tlog::parse_tlog(&crate::tlog::tests::build_tlog());
        assert!(
            to_csv(&tl, "HEARTBEAT")
                .unwrap()
                .starts_with("TimeUS,_sysid")
        );
        assert!(to_csv(&d, "NOPE").is_none());
        let all = to_csv_all(&d);
        assert!(all.lines().any(|l| l.contains(",PARM,")));
        assert!(all.contains(",[0 1 2 3"));
        assert_eq!(
            csv_line(&[Value::Text("a,b".into()), Value::Num(1.0)]),
            "\"a,b\",1"
        );
    }

    #[test]
    fn kml_and_track() {
        let d = parse_bin(&crate::dataflash::tests_support::sample());
        let t = track(&d);
        assert_eq!(t.len(), 5); // GPS instance 0 only
        assert!((t[0].lat + 35.3632621).abs() < 1e-6);
        let k = to_kml(&d, "a & b").unwrap();
        assert!(k.contains("<name>a &amp; b</name>"));
        assert!(k.contains("149.1652374,-35.3632621,584.12"));
        let empty = crate::data::LogData::new(LogKind::DataFlashBin);
        assert!(to_kml(&empty, "x").is_none());
    }

    #[test]
    fn tlog_track() {
        let d = crate::tlog::parse_tlog(&crate::tlog::tests::build_tlog());
        let t = track(&d);
        assert_eq!(t.len(), 5);
        assert!((t[0].alt - 584.0).abs() < 1e-9);
        let k = to_kml(&d, "t").unwrap();
        assert!(k.contains("Loiter"));
    }
}
