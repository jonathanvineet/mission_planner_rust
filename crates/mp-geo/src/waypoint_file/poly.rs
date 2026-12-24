//! Mission Planner `.poly` polygons, legacy `.fen` fence files and `.ral` rally files.

use super::{FileError, WpRow, cmd, fmt_g, frame, lines, renumber};
use crate::geofence::{FenceZone, Geofence};
use crate::types::Lla;

const HEADER: &str = "#saved by Mission Planner RS";

fn latlon_lines(text: &str) -> Result<Vec<Lla>, FileError> {
    let mut out = Vec::new();
    for (ln, l) in lines(text) {
        if l.trim_start().starts_with('#') {
            continue;
        }
        let f: Vec<&str> = l.split_whitespace().collect();
        if f.len() < 2 {
            continue; // MP skips short lines
        }
        let lat: f64 = f[0].parse().map_err(|_| FileError::Parse {
            line: ln,
            msg: format!("bad latitude '{}'", f[0]),
        })?;
        let lon: f64 = f[1].parse().map_err(|_| FileError::Parse {
            line: ln,
            msg: format!("bad longitude '{}'", f[1]),
        })?;
        let p = Lla::new(lat, lon, 0.0);
        if !p.is_valid() {
            return Err(FileError::Parse {
                line: ln,
                msg: "coordinate out of range".into(),
            });
        }
        out.push(p);
    }
    Ok(out)
}

fn drop_closing(mut v: Vec<Lla>) -> Vec<Lla> {
    if v.len() > 1 && v.first() == v.last() {
        v.pop();
    }
    v
}

/// Parse a `.poly` file ("lat lon" per line, `#` comments). A closing duplicate point is removed.
pub fn parse_poly(text: &str) -> Result<Vec<Lla>, FileError> {
    latlon_lines(text).map(drop_closing)
}

/// Write a `.poly` file in Mission Planner's layout (ring closed by repeating the first point).
pub fn write_poly(points: &[Lla]) -> String {
    let mut s = format!("{HEADER}\n");
    let ring = crate::polygon::open_ring(points);
    for p in ring.iter().chain(ring.first()) {
        s.push_str(&format!("{} {}\n", fmt_g(p.lat), fmt_g(p.lon)));
    }
    s
}

/// Parse a legacy MP `.fen` file: first point = fence return point, remaining = inclusion polygon.
pub fn parse_fen(text: &str) -> Result<Geofence, FileError> {
    let pts = latlon_lines(text)?;
    let mut g = Geofence::default();
    let mut it = pts.into_iter();
    g.return_point = it.next();
    let poly = drop_closing(it.collect());
    if !poly.is_empty() {
        g.zones.push(FenceZone::Polygon {
            points: poly,
            inclusion: true,
        });
    }
    Ok(g)
}

/// Write a legacy `.fen` file: return point then the first inclusion polygon (closed).
pub fn write_fen(fence: &Geofence) -> String {
    let mut s = format!("{HEADER}\n");
    let rp = fence.return_point.unwrap_or_default();
    s.push_str(&format!("{} {}\n", fmt_g(rp.lat), fmt_g(rp.lon)));
    if let Some(FenceZone::Polygon { points, .. }) = fence.zones.iter().find(|z| {
        matches!(
            z,
            FenceZone::Polygon {
                inclusion: true,
                ..
            }
        )
    }) {
        let ring = crate::polygon::open_ring(points);
        for p in ring.iter().chain(ring.first()) {
            s.push_str(&format!("{} {}\n", fmt_g(p.lat), fmt_g(p.lon)));
        }
    }
    s
}

/// A rally point.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct RallyPoint {
    /// Position; altitude = loiter altitude (m, relative to home).
    pub pos: Lla,
    pub break_alt: f64,
    /// Landing direction (degrees).
    pub land_dir: f64,
    pub flags: u8,
}

/// Parse an MP `.ral` file ("RALLY lat lon alt break_alt land_dir flags").
pub fn parse_rally(text: &str) -> Result<Vec<RallyPoint>, FileError> {
    let mut out = Vec::new();
    for (ln, l) in lines(text) {
        if l.trim_start().starts_with('#') {
            continue;
        }
        let f: Vec<&str> = l.split_whitespace().collect();
        if f.len() < 4 {
            return Err(FileError::Parse {
                line: ln,
                msg: format!("expected at least 4 fields, found {}", f.len()),
            });
        }
        let num = |i: usize| -> Result<f64, FileError> {
            match f.get(i) {
                None => Ok(0.0),
                Some(t) => t.parse::<f64>().map_err(|_| FileError::Parse {
                    line: ln,
                    msg: format!("bad number '{t}'"),
                }),
            }
        };
        let pos = Lla::new(num(1)?, num(2)?, num(3)?);
        if !pos.is_valid() {
            return Err(FileError::Parse {
                line: ln,
                msg: "coordinate out of range".into(),
            });
        }
        let flags = num(6)?;
        out.push(RallyPoint {
            pos,
            break_alt: num(4)?,
            land_dir: num(5)?,
            flags: flags.clamp(0.0, 255.0) as u8,
        });
    }
    Ok(out)
}

/// Write an MP `.ral` file.
pub fn write_rally(points: &[RallyPoint]) -> String {
    let mut s = format!("{HEADER}\n");
    for r in points {
        s.push_str(&format!(
            "RALLY\t{}\t{}\t{}\t{}\t{}\t{}\n",
            fmt_g(r.pos.lat),
            fmt_g(r.pos.lon),
            fmt_g(r.pos.alt),
            fmt_g(r.break_alt),
            fmt_g(r.land_dir),
            r.flags
        ));
    }
    s
}

/// Rally points as a MISSION_TYPE_RALLY item list (MAV_CMD_NAV_RALLY_POINT).
pub fn rally_to_wp_rows(points: &[RallyPoint]) -> Vec<WpRow> {
    let mut v: Vec<WpRow> = points
        .iter()
        .map(|r| WpRow {
            frame: frame::GLOBAL_RELATIVE_ALT,
            ..WpRow::nav(cmd::NAV_RALLY_POINT, r.pos)
        })
        .collect();
    renumber(&mut v);
    v
}

/// Rally points from a rally item list (non-rally commands ignored).
pub fn rally_from_wp_rows(rows: &[WpRow]) -> Vec<RallyPoint> {
    rows.iter()
        .filter(|r| r.command == cmd::NAV_RALLY_POINT)
        .map(|r| RallyPoint {
            pos: r.lla(),
            ..Default::default()
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn poly_roundtrip() {
        let t = "#saved by Mission Planner 1.3.80\r\n-35.1 149.1\r\n-35.1\t149.2\r\n-35.2 149.2\r\nshort\r\n-35.1 149.1\r\n";
        let p = parse_poly(t).unwrap();
        assert_eq!(p.len(), 3);
        let w = write_poly(&p);
        assert!(w.starts_with("#saved"));
        assert_eq!(w.lines().count(), 5);
        assert_eq!(parse_poly(&w).unwrap(), p);
        assert!(parse_poly("x y").is_err());
        assert!(parse_poly("1 y").is_err());
        assert!(parse_poly("100 0").is_err());
        assert!(parse_poly("").unwrap().is_empty());
    }

    #[test]
    fn fen_roundtrip() {
        let t = "#saved by APM Planner\n-35.0 149.0\n-35.1 149.1\n-35.1 149.2\n-35.2 149.2\n-35.1 149.1\n";
        let g = parse_fen(t).unwrap();
        assert_eq!(g.return_point, Some(Lla::new(-35.0, 149.0, 0.0)));
        assert_eq!(g.zones.len(), 1);
        let back = parse_fen(&write_fen(&g)).unwrap();
        assert_eq!(back, g);
        let only_rp = parse_fen("1 2").unwrap();
        assert!(only_rp.zones.is_empty());
        assert_eq!(write_fen(&Geofence::default()).lines().count(), 2);
    }

    #[test]
    fn rally_roundtrip() {
        let t = "#saved by Mission Planner 1.3\nRALLY\t-35.36\t149.16\t50\t0\t0\t0\nRALLY -35.37 149.17 60\n";
        let r = parse_rally(t).unwrap();
        assert_eq!(r.len(), 2);
        assert_eq!(r[1].pos, Lla::new(-35.37, 149.17, 60.0));
        assert_eq!(parse_rally(&write_rally(&r)).unwrap(), r);
        assert!(parse_rally("RALLY 1 2").is_err());
        assert!(parse_rally("RALLY a 2 3").is_err());
        assert!(parse_rally("RALLY 99 2 3").is_err());
        let rows = rally_to_wp_rows(&r);
        assert_eq!(rows[1].seq, 1);
        assert_eq!(rows[0].command, cmd::NAV_RALLY_POINT);
        assert_eq!(rally_from_wp_rows(&rows).len(), 2);
    }

    proptest! {
        #[test]
        fn never_panic(s in "\\PC{0,200}") {
            let _ = parse_poly(&s);
            let _ = parse_fen(&s);
            let _ = parse_rally(&s);
        }

        #[test]
        fn poly_write_parse(pts in prop::collection::vec((-89.0f64..89.0, -179.0f64..179.0), 3..20)) {
            let v: Vec<Lla> = pts.iter().map(|(a, b)| Lla::new(*a, *b, 0.0)).collect();
            let back = parse_poly(&write_poly(&v)).unwrap();
            let expect = crate::polygon::open_ring(&v).to_vec();
            prop_assert_eq!(back, expect);
        }
    }
}
