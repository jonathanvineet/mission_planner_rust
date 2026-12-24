//! Parameter files: Mission Planner `.param` (`NAME,VALUE`), QGroundControl `.params`
//! (`sysid compid NAME VALUE TYPE`, tab separated) and comparison.

use std::collections::BTreeMap;
use std::path::Path;

use crate::error::{CoreError, Result};
use crate::params::ParamValue;
use crate::params::value::values_match;

/// A parameter file's contents: name → value (as f64; types come from the vehicle).
pub type ParamSet = BTreeMap<String, f64>;

/// Which file format.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParamFileFormat {
    MissionPlanner,
    Qgc,
}

fn valid_name(n: &str) -> bool {
    !n.is_empty() && n.len() <= 16 && n.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')
}

/// Parse a file in either format (auto-detected per line). Comments start with `#`.
/// MP accepts `NAME,VALUE`, `NAME VALUE` or `NAME\tVALUE`; QGC lines have 5 whitespace-separated columns.
pub fn parse_param_file(text: &str) -> Result<ParamSet> {
    let mut out = ParamSet::new();
    for (lineno, raw) in text.lines().enumerate() {
        let line = raw.trim().trim_start_matches('\u{feff}');
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let cols: Vec<&str> = line
            .split(|c: char| c == ',' || c.is_whitespace())
            .filter(|s| !s.is_empty())
            .collect();
        let (name, value) = match cols.as_slice() {
            [_, _, name, value, _ty]
                if cols[0].parse::<u8>().is_ok() && cols[1].parse::<u8>().is_ok() =>
            {
                (*name, *value)
            }
            [name, value, ..] => (*name, *value),
            _ => {
                return Err(CoreError::Parse(format!(
                    "line {}: expected NAME,VALUE",
                    lineno + 1
                )));
            }
        };
        if !valid_name(name) {
            return Err(CoreError::Parse(format!(
                "line {}: invalid parameter name {name:?}",
                lineno + 1
            )));
        }
        let v: f64 = value.parse().map_err(|_| {
            CoreError::Parse(format!("line {}: invalid value {value:?}", lineno + 1))
        })?;
        if !v.is_finite() {
            return Err(CoreError::Parse(format!(
                "line {}: non-finite value",
                lineno + 1
            )));
        }
        out.insert(name.to_string(), v);
    }
    Ok(out)
}

fn fmt_value(v: f64) -> String {
    if v.fract() == 0.0 && v.abs() < 1e15 {
        format!("{}", v as i64)
    } else {
        // shortest representation that round-trips through f32 (the wire type)
        format!("{}", v as f32)
    }
}

/// Write Mission Planner format (`NAME,VALUE` lines, sorted).
pub fn write_mp(params: &ParamSet) -> String {
    let mut s = String::new();
    for (k, v) in params {
        s.push_str(k);
        s.push(',');
        s.push_str(&fmt_value(*v));
        s.push('\n');
    }
    s
}

/// MAVLink type id used in the QGC file's last column.
fn qgc_type(v: Option<&ParamValue>) -> u8 {
    v.map(|p| p.param_type() as u8).unwrap_or(9)
}

/// Write QGroundControl format. `types` supplies MAV_PARAM_TYPE per name (REAL32 when missing).
pub fn write_qgc(
    params: &ParamSet,
    sysid: u8,
    compid: u8,
    types: &BTreeMap<String, ParamValue>,
) -> String {
    let mut s = String::from(
        "# Onboard parameters\n#\n# MAV ID  COMPONENT ID  PARAM NAME  VALUE (FLOAT)  TYPE\n",
    );
    for (k, v) in params {
        let ty = qgc_type(types.get(k));
        let val = if ty == 9 {
            format!("{:.18}", *v as f32)
                .trim_end_matches('0')
                .trim_end_matches('.')
                .to_string()
        } else {
            fmt_value(*v)
        };
        s.push_str(&format!("{sysid}\t{compid}\t{k}\t{val}\t{ty}\n"));
    }
    s
}

/// Load a parameter file from disk.
pub fn load_param_file(path: &Path) -> Result<ParamSet> {
    let text = std::fs::read_to_string(path)?;
    parse_param_file(&text)
}

/// Save a parameter file to disk.
pub fn save_param_file(
    path: &Path,
    params: &ParamSet,
    format: ParamFileFormat,
    sysid: u8,
    compid: u8,
) -> Result<()> {
    let text = match format {
        ParamFileFormat::MissionPlanner => write_mp(params),
        ParamFileFormat::Qgc => write_qgc(params, sysid, compid, &BTreeMap::new()),
    };
    std::fs::write(path, text)?;
    Ok(())
}

/// One row of a comparison.
#[derive(Debug, Clone, PartialEq)]
pub enum ParamDiff {
    /// In both, values differ: (name, current, other)
    Changed(String, f64, f64),
    /// Only in the current set.
    OnlyInCurrent(String, f64),
    /// Only in the other set.
    OnlyInOther(String, f64),
}

/// Compare two sets (e.g. vehicle vs. file). Equal values (within float tolerance) are omitted.
pub fn diff(current: &ParamSet, other: &ParamSet) -> Vec<ParamDiff> {
    let mut out = Vec::new();
    for (k, a) in current {
        match other.get(k) {
            Some(b) if !values_match(*a, *b) => out.push(ParamDiff::Changed(k.clone(), *a, *b)),
            Some(_) => {}
            None => out.push(ParamDiff::OnlyInCurrent(k.clone(), *a)),
        }
    }
    for (k, b) in other {
        if !current.contains_key(k) {
            out.push(ParamDiff::OnlyInOther(k.clone(), *b));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn parse_mp_and_qgc() {
        let mp = "# comment\nRC1_MIN,1100\nWPNAV_SPEED 500.5\nATC_RAT_RLL_P\t0.135\n\n";
        let p = parse_param_file(mp).unwrap();
        assert_eq!(p["RC1_MIN"], 1100.0);
        assert_eq!(p["WPNAV_SPEED"], 500.5);
        assert_eq!(p["ATC_RAT_RLL_P"], 0.135);
        let qgc = "# Onboard parameters\n1\t1\tRC1_MIN\t1100\t4\n1\t1\tANGLE_MAX\t4500.000000000000000000\t9\n";
        let q = parse_param_file(qgc).unwrap();
        assert_eq!(q["ANGLE_MAX"], 4500.0);
        assert_eq!(q.len(), 2);
        assert!(parse_param_file("BAD NAME!,1").is_err());
        assert!(parse_param_file("X,abc").is_err());
        assert!(parse_param_file("X,inf").is_err());
        assert!(parse_param_file("lonely").is_err());
    }

    #[test]
    fn write_roundtrip_and_files() {
        let mut p = ParamSet::new();
        p.insert("A".into(), 1.0);
        p.insert("B".into(), 0.1);
        let s = write_mp(&p);
        assert_eq!(s, "A,1\nB,0.1\n");
        assert_eq!(parse_param_file(&s).unwrap(), p);
        let mut types = BTreeMap::new();
        types.insert("A".to_string(), ParamValue::I8(1));
        let q = write_qgc(&p, 1, 1, &types);
        assert!(q.contains("1\t1\tA\t1\t2"));
        let back = parse_param_file(&q).unwrap();
        assert!((back["B"] - 0.1).abs() < 1e-6);
        let dir = std::env::temp_dir().join(format!("mpcore-param-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let f = dir.join("x.param");
        save_param_file(&f, &p, ParamFileFormat::MissionPlanner, 1, 1).unwrap();
        assert_eq!(load_param_file(&f).unwrap(), p);
        save_param_file(&f, &p, ParamFileFormat::Qgc, 1, 1).unwrap();
        assert!((load_param_file(&f).unwrap()["B"] - 0.1).abs() < 1e-6);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn diffs() {
        let mut a = ParamSet::new();
        a.insert("X".into(), 1.0);
        a.insert("Y".into(), 2.0);
        a.insert("Z".into(), 0.1);
        let mut b = ParamSet::new();
        b.insert("X".into(), 1.5);
        b.insert("W".into(), 3.0);
        b.insert("Z".into(), 0.1f32 as f64);
        let d = diff(&a, &b);
        assert_eq!(d.len(), 3);
        assert!(d.contains(&ParamDiff::Changed("X".into(), 1.0, 1.5)));
        assert!(d.contains(&ParamDiff::OnlyInCurrent("Y".into(), 2.0)));
        assert!(d.contains(&ParamDiff::OnlyInOther("W".into(), 3.0)));
    }

    proptest! {
        #[test]
        fn parse_never_panics(s in ".{0,200}") {
            let _ = parse_param_file(&s);
        }
    }
}
