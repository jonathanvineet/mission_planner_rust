//! CSV mission tables and lat/lon point lists.

use super::{FileError, WpRow, lines, parse_int};
use crate::types::Lla;

/// Column header written by [`write_csv`].
pub const CSV_HEADER: &str = "seq,current,frame,command,p1,p2,p3,p4,lat,lon,alt,autocontinue";

fn split(l: &str) -> Vec<&str> {
    l.split([',', ';', '\t']).map(str::trim).collect()
}

fn is_header(l: &str) -> bool {
    split(l).first().is_some_and(|f| f.parse::<f64>().is_err())
}

/// Write rows as CSV with a header line.
pub fn write_csv(rows: &[WpRow]) -> String {
    let mut s = format!("{CSV_HEADER}\n");
    for r in rows {
        s.push_str(&format!(
            "{},{},{},{},{},{},{},{},{},{},{},{}\n",
            r.seq,
            r.current as u8,
            r.frame,
            r.command,
            r.p1,
            r.p2,
            r.p3,
            r.p4,
            r.lat,
            r.lon,
            r.alt,
            r.autocontinue as u8
        ));
    }
    s
}

/// Parse a mission CSV (12 columns as in [`CSV_HEADER`]; `,` `;` or tab separated; optional header).
pub fn parse_csv(text: &str) -> Result<Vec<WpRow>, FileError> {
    let mut out = Vec::new();
    for (idx, (ln, l)) in lines(text).enumerate() {
        if idx == 0 && is_header(l) {
            continue;
        }
        let f = split(l);
        if f.len() < 12 {
            return Err(FileError::Parse {
                line: ln,
                msg: format!("expected 12 columns, found {}", f.len()),
            });
        }
        let pe = |i: usize| FileError::Parse {
            line: ln,
            msg: format!("bad value '{}' in column {}", f[i], i + 1),
        };
        let int = |i: usize, hi: i64| {
            parse_int(f[i])
                .filter(|v| (0..=hi).contains(v))
                .ok_or_else(|| pe(i))
        };
        let flt = |i: usize| f[i].parse::<f64>().map_err(|_| pe(i));
        out.push(WpRow {
            seq: int(0, u16::MAX as i64)? as u16,
            current: int(1, 255)? != 0,
            frame: int(2, 255)? as u8,
            command: int(3, u16::MAX as i64)? as u16,
            p1: flt(4)? as f32,
            p2: flt(5)? as f32,
            p3: flt(6)? as f32,
            p4: flt(7)? as f32,
            lat: flt(8)?,
            lon: flt(9)?,
            alt: flt(10)? as f32,
            autocontinue: int(11, 255)? != 0,
        });
    }
    Ok(out)
}

/// Parse a "lat,lon[,alt]" point list (optional header line).
pub fn parse_csv_points(text: &str) -> Result<Vec<Lla>, FileError> {
    let mut out = Vec::new();
    for (idx, (ln, l)) in lines(text).enumerate() {
        if idx == 0 && is_header(l) {
            continue;
        }
        let f = split(l);
        let g = |i: usize| f.get(i).and_then(|t| t.parse::<f64>().ok());
        let (Some(lat), Some(lon)) = (g(0), g(1)) else {
            return Err(FileError::Parse {
                line: ln,
                msg: "expected lat,lon[,alt]".into(),
            });
        };
        let p = Lla::new(lat, lon, g(2).unwrap_or(0.0));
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

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn roundtrip() {
        let rows = vec![WpRow {
            seq: 1,
            lat: -35.5,
            lon: 149.25,
            alt: 50.5,
            p1: 1.5,
            ..Default::default()
        }];
        let t = write_csv(&rows);
        assert!(t.starts_with(CSV_HEADER));
        assert_eq!(parse_csv(&t).unwrap(), rows);
        assert_eq!(parse_csv("1;0;3;16;0;0;0;0;1;2;3;1").unwrap().len(), 1);
        assert!(parse_csv("1,2,3").is_err());
        assert!(parse_csv("h\n1,0,3,16,0,0,0,0,x,2,3,1").is_err());
    }

    #[test]
    fn points() {
        let p = parse_csv_points("lat,lon,alt\n1,2,3\n4\t5\n").unwrap();
        assert_eq!(p, vec![Lla::new(1.0, 2.0, 3.0), Lla::new(4.0, 5.0, 0.0)]);
        assert!(parse_csv_points("1,2\nx").is_err());
        assert!(parse_csv_points("91,2").is_err());
    }

    proptest! {
        #[test]
        fn never_panics(s in "\\PC{0,200}") {
            let _ = parse_csv(&s);
            let _ = parse_csv_points(&s);
        }
    }
}
