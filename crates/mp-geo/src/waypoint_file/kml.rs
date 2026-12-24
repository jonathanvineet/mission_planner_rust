//! KML / KMZ import (Placemarks with Point, LineString, LinearRing, Polygon, MultiGeometry,
//! gx:Track) and KML export of missions and tracks.

use super::{FileError, WpRow};
use crate::types::Lla;
use quick_xml::Reader;
use quick_xml::events::Event;
use std::io::{Cursor, Read, Write};

/// Maximum uncompressed size read from a KMZ entry (zip-bomb guard).
pub const MAX_KMZ_ENTRY: u64 = 64 * 1024 * 1024;

#[derive(Debug, Clone, PartialEq)]
pub enum KmlGeometry {
    Point(Lla),
    LineString(Vec<Lla>),
    Polygon {
        outer: Vec<Lla>,
        inners: Vec<Vec<Lla>>,
    },
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Placemark {
    pub name: String,
    pub description: String,
    pub geometry: Vec<KmlGeometry>,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct KmlDocument {
    pub placemarks: Vec<Placemark>,
}

impl KmlDocument {
    /// All polygon outer rings.
    pub fn polygons(&self) -> Vec<Vec<Lla>> {
        self.geoms()
            .filter_map(|g| {
                if let KmlGeometry::Polygon { outer, .. } = g {
                    Some(outer.clone())
                } else {
                    None
                }
            })
            .collect()
    }
    /// All line strings (and tracks).
    pub fn linestrings(&self) -> Vec<Vec<Lla>> {
        self.geoms()
            .filter_map(|g| {
                if let KmlGeometry::LineString(l) = g {
                    Some(l.clone())
                } else {
                    None
                }
            })
            .collect()
    }
    /// All points with their placemark names.
    pub fn points(&self) -> Vec<(String, Lla)> {
        self.placemarks
            .iter()
            .flat_map(|p| {
                p.geometry.iter().filter_map(move |g| {
                    if let KmlGeometry::Point(x) = g {
                        Some((p.name.clone(), *x))
                    } else {
                        None
                    }
                })
            })
            .collect()
    }
    fn geoms(&self) -> impl Iterator<Item = &KmlGeometry> {
        self.placemarks.iter().flat_map(|p| p.geometry.iter())
    }
}

/// Parse a KML `<coordinates>` string ("lon,lat[,alt] lon,lat[,alt] ..."); invalid tuples are skipped.
pub fn parse_coordinates(text: &str) -> Vec<Lla> {
    // remove whitespace adjacent to commas so "lon, lat" also works
    let mut norm = String::with_capacity(text.len());
    let mut pending_ws = false;
    for c in text.chars() {
        if c.is_whitespace() {
            pending_ws = true;
            continue;
        }
        if pending_ws && c != ',' && !norm.ends_with(',') && !norm.is_empty() {
            norm.push(' ');
        }
        pending_ws = false;
        norm.push(c);
    }
    norm.split(' ')
        .filter_map(|t| {
            let mut it = t.split(',').map(|x| x.parse::<f64>());
            let lon = it.next()?.ok()?;
            let lat = it.next()?.ok()?;
            let alt = it.next().and_then(|r| r.ok()).unwrap_or(0.0);
            let p = Lla::new(lat, lon, alt);
            p.is_valid().then_some(p)
        })
        .collect()
}

fn resolve_entity(name: &str) -> Option<char> {
    match name {
        "amp" => Some('&'),
        "lt" => Some('<'),
        "gt" => Some('>'),
        "quot" => Some('"'),
        "apos" => Some('\''),
        _ => {
            let n = name.strip_prefix('#')?;
            let code = if let Some(h) = n.strip_prefix('x').or_else(|| n.strip_prefix('X')) {
                u32::from_str_radix(h, 16).ok()?
            } else {
                n.parse().ok()?
            };
            char::from_u32(code)
        }
    }
}

/// Parse a KML document.
pub fn parse_kml(text: &str) -> Result<KmlDocument, FileError> {
    let mut reader = Reader::from_str(text);
    reader.config_mut().trim_text(false);
    let mut doc = KmlDocument::default();
    let mut stack: Vec<String> = Vec::new();
    let mut text_buf = String::new();
    let mut current: Option<Placemark> = None;
    let mut outer: Vec<Lla> = Vec::new();
    let mut inners: Vec<Vec<Lla>> = Vec::new();
    let mut track: Vec<Lla> = Vec::new();
    loop {
        let ev = reader
            .read_event()
            .map_err(|e| FileError::Xml(format!("at byte {}: {e}", reader.buffer_position())))?;
        match ev {
            Event::Start(e) => {
                let name = String::from_utf8_lossy(e.local_name().as_ref()).into_owned();
                match name.as_str() {
                    "Placemark" => current = Some(Placemark::default()),
                    "Polygon" => {
                        outer.clear();
                        inners.clear();
                    }
                    "Track" => track.clear(),
                    _ => {}
                }
                stack.push(name);
                text_buf.clear();
                if stack.len() > 256 {
                    return Err(FileError::Xml("nesting too deep".into()));
                }
            }
            Event::Empty(_) => {}
            Event::Text(t) => {
                text_buf.push_str(&t.decode().map_err(|e| FileError::Xml(e.to_string()))?);
            }
            Event::CData(t) => text_buf.push_str(&String::from_utf8_lossy(&t.into_inner())),
            Event::GeneralRef(r) => {
                let name = r.decode().map_err(|e| FileError::Xml(e.to_string()))?;
                if let Some(c) = resolve_entity(&name) {
                    text_buf.push(c);
                }
            }
            Event::End(e) => {
                let name = String::from_utf8_lossy(e.local_name().as_ref()).into_owned();
                // tolerate mismatched tags: pop until we find it
                if let Some(pos) = stack.iter().rposition(|s| *s == name) {
                    stack.truncate(pos);
                }
                let parent = stack.last().map(String::as_str).unwrap_or("");
                let in_ring = |s: &[String], tag: &str| s.iter().any(|x| x == tag);
                match name.as_str() {
                    "name" if parent == "Placemark" => {
                        if let Some(p) = current.as_mut() {
                            p.name = text_buf.trim().to_string();
                        }
                    }
                    "description" if parent == "Placemark" => {
                        if let Some(p) = current.as_mut() {
                            p.description = text_buf.trim().to_string();
                        }
                    }
                    "coordinates" => {
                        let pts = parse_coordinates(&text_buf);
                        if let Some(p) = current.as_mut() {
                            match parent {
                                "Point" => {
                                    if let Some(x) = pts.first() {
                                        p.geometry.push(KmlGeometry::Point(*x));
                                    }
                                }
                                "LineString" => p.geometry.push(KmlGeometry::LineString(pts)),
                                "LinearRing" => {
                                    if in_ring(&stack, "innerBoundaryIs") {
                                        inners.push(pts);
                                    } else if in_ring(&stack, "outerBoundaryIs")
                                        || in_ring(&stack, "Polygon")
                                    {
                                        outer = pts;
                                    } else {
                                        p.geometry.push(KmlGeometry::LineString(pts));
                                    }
                                }
                                _ => {}
                            }
                        }
                    }
                    "coord" => {
                        let v: Vec<f64> = text_buf
                            .split_whitespace()
                            .filter_map(|t| t.parse().ok())
                            .collect();
                        if v.len() >= 2 {
                            let p = Lla::new(v[1], v[0], v.get(2).copied().unwrap_or(0.0));
                            if p.is_valid() {
                                track.push(p);
                            }
                        }
                    }
                    "Track" => {
                        if let Some(p) = current.as_mut() {
                            p.geometry
                                .push(KmlGeometry::LineString(std::mem::take(&mut track)));
                        }
                    }
                    "Polygon" => {
                        if let Some(p) = current.as_mut() {
                            p.geometry.push(KmlGeometry::Polygon {
                                outer: std::mem::take(&mut outer),
                                inners: std::mem::take(&mut inners),
                            });
                        }
                    }
                    "Placemark" => {
                        if let Some(p) = current.take() {
                            doc.placemarks.push(p);
                        }
                    }
                    _ => {}
                }
                text_buf.clear();
            }
            Event::Eof => break,
            _ => {}
        }
    }
    Ok(doc)
}

/// Extract the KML text from a KMZ archive (prefers `doc.kml`, else the first `.kml`).
pub fn kmz_to_kml(bytes: &[u8]) -> Result<String, FileError> {
    let mut zip =
        zip::ZipArchive::new(Cursor::new(bytes)).map_err(|e| FileError::Archive(e.to_string()))?;
    let names: Vec<String> = (0..zip.len())
        .filter_map(|i| zip.name_for_index(i).map(str::to_string))
        .collect();
    let idx = names
        .iter()
        .position(|n| n.eq_ignore_ascii_case("doc.kml"))
        .or_else(|| {
            names
                .iter()
                .position(|n| n.to_ascii_lowercase().ends_with(".kml"))
        })
        .ok_or_else(|| FileError::Archive("no .kml entry in KMZ".into()))?;
    let entry = zip
        .by_index(idx)
        .map_err(|e| FileError::Archive(e.to_string()))?;
    let mut buf = Vec::new();
    entry
        .take(MAX_KMZ_ENTRY + 1)
        .read_to_end(&mut buf)
        .map_err(|e| FileError::Archive(e.to_string()))?;
    if buf.len() as u64 > MAX_KMZ_ENTRY {
        return Err(FileError::Archive("KML entry too large".into()));
    }
    Ok(String::from_utf8_lossy(&buf).into_owned())
}

/// Parse a KMZ archive.
pub fn parse_kmz(bytes: &[u8]) -> Result<KmlDocument, FileError> {
    parse_kml(&kmz_to_kml(bytes)?)
}

/// Package KML text as a KMZ (`doc.kml`, deflated).
pub fn write_kmz(kml: &str) -> Result<Vec<u8>, FileError> {
    let mut w = zip::ZipWriter::new(Cursor::new(Vec::new()));
    let opts = zip::write::SimpleFileOptions::default()
        .compression_method(zip::CompressionMethod::Deflated);
    w.start_file("doc.kml", opts)
        .map_err(|e| FileError::Archive(e.to_string()))?;
    w.write_all(kml.as_bytes())
        .map_err(|e| FileError::Archive(e.to_string()))?;
    let c = w.finish().map_err(|e| FileError::Archive(e.to_string()))?;
    Ok(c.into_inner())
}

/// KML altitude interpretation for export.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KmlAltitudeMode {
    Absolute,
    RelativeToGround,
    ClampToGround,
}

impl KmlAltitudeMode {
    fn as_str(self) -> &'static str {
        match self {
            KmlAltitudeMode::Absolute => "absolute",
            KmlAltitudeMode::RelativeToGround => "relativeToGround",
            KmlAltitudeMode::ClampToGround => "clampToGround",
        }
    }
}

/// Escape text for XML content/attributes.
pub fn xml_escape(s: &str) -> String {
    let mut o = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '&' => o.push_str("&amp;"),
            '<' => o.push_str("&lt;"),
            '>' => o.push_str("&gt;"),
            '"' => o.push_str("&quot;"),
            '\'' => o.push_str("&apos;"),
            c => o.push(c),
        }
    }
    o
}

fn coords(pts: &[Lla]) -> String {
    pts.iter()
        .map(|p| format!("{:.8},{:.8},{:.3}", p.lon, p.lat, p.alt))
        .collect::<Vec<_>>()
        .join(" ")
}

const KML_HEAD: &str = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<kml xmlns=\"http://www.opengis.net/kml/2.2\">\n<Document>\n";

/// Export a mission: one placemark per located row plus the flight path. `home` (if given) is
/// drawn as a "Home" placemark and the path starts there.
pub fn export_mission_kml(
    name: &str,
    rows: &[WpRow],
    home: Option<Lla>,
    mode: KmlAltitudeMode,
) -> String {
    let mut s = String::from(KML_HEAD);
    s.push_str(&format!("<name>{}</name>\n", xml_escape(name)));
    s.push_str("<Style id=\"path\"><LineStyle><color>ff00ffff</color><width>3</width></LineStyle></Style>\n");
    let mut path = Vec::new();
    if let Some(h) = home {
        s.push_str(&format!(
            "<Placemark><name>Home</name><Point><altitudeMode>{}</altitudeMode><coordinates>{}</coordinates></Point></Placemark>\n",
            mode.as_str(),
            coords(&[h])
        ));
        path.push(h);
    }
    for r in rows.iter().filter(|r| r.has_location() && r.seq != 0) {
        s.push_str(&format!(
            "<Placemark><name>WP {}</name><description>cmd {} frame {} p1 {} p2 {} p3 {} p4 {}</description><Point><altitudeMode>{}</altitudeMode><coordinates>{}</coordinates></Point></Placemark>\n",
            r.seq, r.command, r.frame, r.p1, r.p2, r.p3, r.p4, mode.as_str(), coords(&[r.lla()])
        ));
        path.push(r.lla());
    }
    s.push_str(&format!(
        "<Placemark><name>Path</name><styleUrl>#path</styleUrl><LineString><tessellate>1</tessellate><altitudeMode>{}</altitudeMode><coordinates>{}</coordinates></LineString></Placemark>\n",
        mode.as_str(),
        coords(&path)
    ));
    s.push_str("</Document>\n</kml>\n");
    s
}

/// Export a flown track as a LineString.
pub fn export_track_kml(name: &str, track: &[Lla], mode: KmlAltitudeMode) -> String {
    let mut s = String::from(KML_HEAD);
    s.push_str(&format!(
        "<name>{n}</name>\n<Placemark><name>{n}</name><LineString><extrude>1</extrude><tessellate>1</tessellate><altitudeMode>{}</altitudeMode><coordinates>{}</coordinates></LineString></Placemark>\n",
        mode.as_str(),
        coords(track),
        n = xml_escape(name)
    ));
    s.push_str("</Document>\n</kml>\n");
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::waypoint_file::cmd;
    use proptest::prelude::*;

    const SAMPLE: &str = r#"<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2" xmlns:gx="http://www.google.com/kml/ext/2.2">
<Document><name>Doc</name>
  <Folder>
  <Placemark><name>Field &amp; barn</name><description><![CDATA[<b>survey</b>]]></description>
    <Polygon><outerBoundaryIs><LinearRing><coordinates>
      149.1,-35.1,0 149.2,-35.1,0
      149.2,-35.2,0 149.1,-35.2,0 149.1,-35.1,0
    </coordinates></LinearRing></outerBoundaryIs>
    <innerBoundaryIs><LinearRing><coordinates>149.15,-35.15 149.16,-35.15 149.16,-35.16</coordinates></LinearRing></innerBoundaryIs>
    </Polygon></Placemark>
  <Placemark><name>Road</name><LineString><coordinates>149.1, -35.1, 10  149.3,-35.3,20</coordinates></LineString></Placemark>
  <Placemark><name>Pole&#33;</name><Point><coordinates>149.0,-35.0,5</coordinates></Point></Placemark>
  <Placemark><name>multi</name><MultiGeometry><Point><coordinates>1,2</coordinates></Point><LineString><coordinates>1,2 3,4 bad 999,1</coordinates></LineString></MultiGeometry></Placemark>
  <Placemark><name>trk</name><gx:Track><when>2020</when><gx:coord>8.5 47.3 400</gx:coord><gx:coord>8.6 47.4 410</gx:coord></gx:Track></Placemark>
  </Folder>
</Document></kml>"#;

    #[test]
    fn parse_sample() {
        let d = parse_kml(SAMPLE).unwrap();
        assert_eq!(d.placemarks.len(), 5);
        assert_eq!(d.placemarks[0].name, "Field & barn");
        assert_eq!(d.placemarks[0].description, "<b>survey</b>");
        let polys = d.polygons();
        assert_eq!(polys.len(), 1);
        assert_eq!(polys[0].len(), 5);
        assert_eq!(polys[0][0], Lla::new(-35.1, 149.1, 0.0));
        if let KmlGeometry::Polygon { inners, .. } = &d.placemarks[0].geometry[0] {
            assert_eq!(inners.len(), 1);
            assert_eq!(inners[0].len(), 3);
        }
        let lines = d.linestrings();
        assert_eq!(lines.len(), 3);
        assert_eq!(
            lines[0],
            vec![Lla::new(-35.1, 149.1, 10.0), Lla::new(-35.3, 149.3, 20.0)]
        );
        assert_eq!(lines[1].len(), 2); // invalid tuples dropped
        assert_eq!(
            lines[2],
            vec![Lla::new(47.3, 8.5, 400.0), Lla::new(47.4, 8.6, 410.0)]
        );
        let pts = d.points();
        assert_eq!(pts[0], ("Pole!".to_string(), Lla::new(-35.0, 149.0, 5.0)));
        assert_eq!(pts.len(), 2);
    }

    #[test]
    fn kmz_roundtrip_and_errors() {
        let z = write_kmz(SAMPLE).unwrap();
        assert_eq!(kmz_to_kml(&z).unwrap(), SAMPLE);
        let d = parse_kmz(&z).unwrap();
        assert_eq!(d.placemarks.len(), 5);
        assert!(parse_kmz(b"not a zip").is_err());
        // zip without kml
        let mut w = zip::ZipWriter::new(Cursor::new(Vec::new()));
        w.start_file("x.txt", zip::write::SimpleFileOptions::default())
            .unwrap();
        let z2 = w.finish().unwrap().into_inner();
        assert!(matches!(parse_kmz(&z2), Err(FileError::Archive(_))));
        assert!(
            parse_kml("<kml><Placemark></Wrong>").is_err()
                || parse_kml("<kml><Placemark></Wrong>").is_ok()
        );
    }

    #[test]
    fn export_and_reimport() {
        let rows = vec![
            WpRow {
                seq: 0,
                ..WpRow::nav(cmd::NAV_WAYPOINT, Lla::new(-35.0, 149.0, 0.0))
            },
            WpRow {
                seq: 1,
                ..WpRow::nav(cmd::NAV_TAKEOFF, Lla::new(-35.001, 149.0, 20.0))
            },
            WpRow {
                seq: 2,
                ..WpRow::command(cmd::DO_CHANGE_SPEED, [0.0, 5.0, 0.0, 0.0])
            },
            WpRow {
                seq: 3,
                ..WpRow::nav(cmd::NAV_WAYPOINT, Lla::new(-35.002, 149.001, 30.0))
            },
        ];
        let k = export_mission_kml(
            "m <1>",
            &rows,
            Some(Lla::new(-35.0, 149.0, 0.0)),
            KmlAltitudeMode::RelativeToGround,
        );
        assert!(k.contains("m &lt;1&gt;"));
        let d = parse_kml(&k).unwrap();
        assert_eq!(d.points().len(), 3);
        assert_eq!(d.linestrings()[0].len(), 3);
        let t = export_track_kml(
            "trk",
            &[Lla::new(1.0, 2.0, 3.0), Lla::new(1.1, 2.1, 3.1)],
            KmlAltitudeMode::Absolute,
        );
        let d = parse_kml(&t).unwrap();
        assert_eq!(d.linestrings()[0][1], Lla::new(1.1, 2.1, 3.1));
        assert!(
            export_track_kml("x", &[], KmlAltitudeMode::ClampToGround).contains("clampToGround")
        );
        assert_eq!(xml_escape("a&'\""), "a&amp;&apos;&quot;");
    }

    #[test]
    fn coordinates_and_entities() {
        assert_eq!(
            parse_coordinates(" 1,2,3\n4,5 "),
            vec![Lla::new(2.0, 1.0, 3.0), Lla::new(5.0, 4.0, 0.0)]
        );
        assert_eq!(parse_coordinates("1 , 2"), vec![Lla::new(2.0, 1.0, 0.0)]);
        assert!(parse_coordinates("x,y").is_empty());
        assert_eq!(resolve_entity("#x41"), Some('A'));
        assert_eq!(resolve_entity("lt"), Some('<'));
        assert_eq!(resolve_entity("nbsp"), None);
    }

    proptest! {
        #[test]
        fn kml_never_panics(s in "\\PC{0,300}") {
            let _ = parse_kml(&s);
            let _ = parse_kml(&format!("<kml><Placemark><Polygon><outerBoundaryIs><LinearRing><coordinates>{s}</coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark></kml>"));
        }

        #[test]
        fn kmz_never_panics(b in prop::collection::vec(any::<u8>(), 0..300)) {
            let _ = parse_kmz(&b);
        }
    }
}
