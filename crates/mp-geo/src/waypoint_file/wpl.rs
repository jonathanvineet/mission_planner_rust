//! QGC WPL 110 `.waypoints` files, byte-compatible with Mission Planner's writer.

use super::{FileError, WpRow, lines, parse_int};
use crate::waypoint_file::{f32_dec, fmt_g};

/// Line terminator for writers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LineEnding {
    Lf,
    CrLf,
}

impl LineEnding {
    fn as_str(self) -> &'static str {
        match self {
            LineEnding::Lf => "\n",
            LineEnding::CrLf => "\r\n",
        }
    }
}

/// Parse a QGC WPL 100/110/120 file. Tolerates tabs or spaces, CRLF/LF/CR, a BOM, blank
/// lines and `#` comments. Row 0 is normally home.
pub fn parse_wpl110(text: &str) -> Result<Vec<WpRow>, FileError> {
    let mut it = lines(text).filter(|(_, l)| !l.trim_start().starts_with('#'));
    let header = it.next().ok_or(FileError::Header {
        expected: "QGC WPL 110",
    })?;
    let h: Vec<&str> = header.1.split_whitespace().collect();
    if h.len() < 3 || h[0] != "QGC" || h[1] != "WPL" {
        return Err(FileError::Header {
            expected: "QGC WPL 110",
        });
    }
    let mut out = Vec::new();
    for (ln, line) in it {
        let f: Vec<&str> = line.split_whitespace().collect();
        if f.len() < 12 {
            return Err(FileError::Parse {
                line: ln,
                msg: format!("expected 12 fields, found {}", f.len()),
            });
        }
        let pe = |msg: &str| FileError::Parse {
            line: ln,
            msg: msg.to_string(),
        };
        let int = |i: usize, lo: i64, hi: i64, name: &str| -> Result<i64, FileError> {
            parse_int(f[i])
                .filter(|v| (lo..=hi).contains(v))
                .ok_or_else(|| pe(&format!("bad {name} '{}'", f[i])))
        };
        let flt = |i: usize, name: &str| -> Result<f64, FileError> {
            f[i].parse::<f64>()
                .map_err(|_| pe(&format!("bad {name} '{}'", f[i])))
        };
        out.push(WpRow {
            seq: int(0, 0, u16::MAX as i64, "seq")? as u16,
            current: int(1, 0, 255, "current")? != 0,
            frame: int(2, 0, 255, "frame")? as u8,
            command: int(3, 0, u16::MAX as i64, "command")? as u16,
            p1: flt(4, "param1")? as f32,
            p2: flt(5, "param2")? as f32,
            p3: flt(6, "param3")? as f32,
            p4: flt(7, "param4")? as f32,
            lat: flt(8, "latitude")?,
            lon: flt(9, "longitude")?,
            alt: flt(10, "altitude")? as f32,
            autocontinue: int(11, 0, 255, "autocontinue")? != 0,
        });
    }
    Ok(out)
}

/// Write rows in Mission Planner's exact `.waypoints` layout with CRLF line endings
/// (what MP produces on Windows). Row 0 is written in MP's home-row format.
pub fn write_wpl110(rows: &[WpRow]) -> String {
    write_wpl110_with(rows, LineEnding::CrLf)
}

/// Same as [`write_wpl110`] with a chosen line ending.
pub fn write_wpl110_with(rows: &[WpRow], le: LineEnding) -> String {
    let nl = le.as_str();
    let mut s = String::with_capacity(64 + rows.len() * 96);
    s.push_str("QGC WPL 110");
    s.push_str(nl);
    for r in rows {
        if r.seq == 0 {
            s.push_str(&format!(
                "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{:.7}\t{:.7}\t{:.6}\t{}",
                r.seq,
                r.current as u8,
                r.frame,
                r.command,
                fmt_g(f32_dec(r.p1)),
                fmt_g(f32_dec(r.p2)),
                fmt_g(f32_dec(r.p3)),
                fmt_g(f32_dec(r.p4)),
                r.lat,
                r.lon,
                f32_dec(r.alt),
                r.autocontinue as u8
            ));
        } else {
            s.push_str(&format!(
                "{}\t{}\t{}\t{}\t{:.8}\t{:.8}\t{:.8}\t{:.8}\t{:.8}\t{:.8}\t{:.6}\t{}",
                r.seq,
                r.current as u8,
                r.frame,
                r.command,
                f32_dec(r.p1),
                f32_dec(r.p2),
                f32_dec(r.p3),
                f32_dec(r.p4),
                r.lat,
                r.lon,
                f32_dec(r.alt),
                r.autocontinue as u8
            ));
        }
        s.push_str(nl);
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    const MP_FILE: &str = "QGC WPL 110\r\n\
0\t1\t0\t16\t0\t0\t0\t0\t-35.3632621\t149.1652374\t584.090000\t1\r\n\
1\t0\t3\t22\t0.00000000\t0.00000000\t0.00000000\t0.00000000\t0.00000000\t0.00000000\t20.000000\t1\r\n\
2\t0\t3\t16\t0.00000000\t0.00000000\t0.00000000\t0.00000000\t-35.36259910\t149.16441720\t50.000000\t1\r\n\
3\t0\t3\t20\t0.00000000\t0.00000000\t0.00000000\t0.00000000\t0.00000000\t0.00000000\t0.000000\t1\r\n";

    #[test]
    fn parse_mp_file_and_write_identical() {
        let rows = parse_wpl110(MP_FILE).unwrap();
        assert_eq!(rows.len(), 4);
        assert!(rows[0].current);
        assert_eq!(rows[1].command, 22);
        assert_eq!(rows[1].alt, 20.0);
        assert_eq!(rows[2].lat, -35.3625991);
        assert_eq!(rows[2].frame, 3);
        assert_eq!(write_wpl110(&rows), MP_FILE);
        assert_eq!(
            write_wpl110_with(&rows, LineEnding::Lf),
            MP_FILE.replace("\r\n", "\n")
        );
    }

    #[test]
    fn tolerant_parsing() {
        let t = "\u{feff}QGC WPL 110\n# comment\n\n0 1 0 16 0 0 0 0 1.5 2.5 3 1\n1  0  3  16.0  0 0 0 0  1.6  2.6  30  1\r";
        let rows = parse_wpl110(t).unwrap();
        assert_eq!(rows.len(), 2);
        assert_eq!(rows[1].command, 16);
        assert_eq!(rows[1].lon, 2.6);
        let t = "QGC WPL 110\r0\t1\t0\t16\t0\t0\t0\t0\t1\t2\t3\t1\r";
        assert_eq!(parse_wpl110(t).unwrap().len(), 1);
    }

    #[test]
    fn errors() {
        assert!(matches!(parse_wpl110(""), Err(FileError::Header { .. })));
        assert!(matches!(
            parse_wpl110("hello"),
            Err(FileError::Header { .. })
        ));
        match parse_wpl110("QGC WPL 110\n0 1 0 16 0 0 0 0 1 2 3") {
            Err(FileError::Parse { line, .. }) => assert_eq!(line, 2),
            e => panic!("{e:?}"),
        }
        assert!(parse_wpl110("QGC WPL 110\n0 1 0 99999999 0 0 0 0 1 2 3 1").is_err());
        assert!(parse_wpl110("QGC WPL 110\n0 1 0 16 x 0 0 0 1 2 3 1").is_err());
        assert!(parse_wpl110("QGC WPL 110\n-1 1 0 16 0 0 0 0 1 2 3 1").is_err());
    }

    fn arb_row() -> impl Strategy<Value = WpRow> {
        (
            0u16..1000,
            any::<bool>(),
            0u8..12,
            any::<u16>(),
            prop::array::uniform4(-10000.0f32..10000.0),
            -90.0f64..90.0,
            -180.0f64..180.0,
            -500.0f32..10000.0,
            any::<bool>(),
        )
            .prop_map(
                |(seq, current, frame, command, p, lat, lon, alt, autocontinue)| WpRow {
                    seq,
                    current,
                    frame,
                    command,
                    p1: p[0],
                    p2: p[1],
                    p3: p[2],
                    p4: p[3],
                    lat,
                    lon,
                    alt,
                    autocontinue,
                },
            )
    }

    proptest! {
        #[test]
        fn write_parse_roundtrip(rows in prop::collection::vec(arb_row(), 0..20)) {
            let parsed = parse_wpl110(&write_wpl110(&rows)).unwrap();
            prop_assert_eq!(parsed.len(), rows.len());
            for (a, b) in rows.iter().zip(&parsed) {
                prop_assert_eq!((a.seq, a.current, a.frame, a.command, a.autocontinue), (b.seq, b.current, b.frame, b.command, b.autocontinue));
                for (x, y) in [(a.p1, b.p1), (a.p2, b.p2), (a.p3, b.p3), (a.p4, b.p4)] {
                    prop_assert!((x - y).abs() <= 1e-3, "{} {}", x, y);
                }
                prop_assert!((a.lat - b.lat).abs() < 1e-7 && (a.lon - b.lon).abs() < 1e-7);
                prop_assert!((a.alt - b.alt).abs() < 1e-3);
            }
        }

        #[test]
        fn random_text_never_panics(s in "\\PC{0,200}") {
            let _ = parse_wpl110(&s);
            let _ = parse_wpl110(&format!("QGC WPL 110\n{s}"));
        }

        #[test]
        fn random_fields_never_panic(fields in prop::collection::vec("[-0-9.eE+naif ]{0,12}", 0..15)) {
            let _ = parse_wpl110(&format!("QGC WPL 110\n{}", fields.join("\t")));
        }
    }
}
