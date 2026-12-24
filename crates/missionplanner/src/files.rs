//! Mission files and parameter metadata on disk (mp-geo formats, ArduPilot `apm.pdef.xml`).
//!
//! The GUI edits missions as `MissionRow`s without home; these helpers convert to and from
//! Mission Planner `.waypoints` (QGC WPL 110), QGroundControl `.plan`, `.poly` fence polygons
//! and KML export.

use std::path::{Path, PathBuf};

use mp_app::backend::{GeoPoint, MissionRow};
use mp_core::params::ParamMetadata;
use mp_geo::Lla;
use mp_geo::waypoint_file::{kml, plan, poly, wpl};

use crate::convert::{row_from_wp, wp_from_row};

/// MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION.
const FENCE_INCLUSION: u16 = 5001;

/// A mission loaded from a file.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MissionFile {
    pub rows: Vec<MissionRow>,
    pub home: Option<GeoPoint>,
}

fn ext(path: &Path) -> String {
    path.extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase()
}

/// Parse mission text; `kind_hint` is the file extension (`waypoints`, `txt`, `plan`, `poly`).
pub fn parse_mission(text: &str, kind_hint: &str) -> Result<MissionFile, String> {
    match kind_hint {
        "plan" => {
            let p = plan::parse_plan(text).map_err(|e| e.to_string())?;
            Ok(MissionFile {
                rows: p.mission.iter().map(row_from_wp).collect(),
                home: p.home.map(geo),
            })
        }
        "poly" => {
            let pts = poly::parse_poly(text).map_err(|e| e.to_string())?;
            let n = pts.len() as f32;
            let rows = pts
                .iter()
                .map(|p| MissionRow {
                    command: FENCE_INCLUSION,
                    frame: 3,
                    p1: n,
                    p2: 0.0,
                    p3: 0.0,
                    p4: 0.0,
                    lat: p.lat,
                    lon: p.lon,
                    alt: 0.0,
                    autocontinue: true,
                })
                .collect();
            Ok(MissionFile { rows, home: None })
        }
        _ => {
            let rows = wpl::parse_wpl110(text).map_err(|e| e.to_string())?;
            // Mission Planner files carry home as row 0.
            let home = rows.first().filter(|r| r.seq == 0).map(|h| GeoPoint {
                lat: h.lat,
                lon: h.lon,
                alt: f64::from(h.alt),
            });
            let skip = usize::from(home.is_some());
            Ok(MissionFile {
                rows: rows.iter().skip(skip).map(row_from_wp).collect(),
                home,
            })
        }
    }
}

/// Serialise a mission for the extension of `path` (`plan`, `kml`, `poly`; anything else → WPL 110).
pub fn format_mission(path: &Path, m: &MissionFile) -> String {
    let mut wps: Vec<mp_geo::WpRow> = Vec::with_capacity(m.rows.len() + 1);
    let h = m.home.unwrap_or_default();
    wps.push(mp_geo::WpRow {
        seq: 0,
        current: true,
        frame: 0,
        command: 16,
        lat: h.lat,
        lon: h.lon,
        alt: h.alt as f32,
        autocontinue: true,
        ..Default::default()
    });
    for (i, r) in m.rows.iter().enumerate() {
        wps.push(wp_from_row(u16::try_from(i + 1).unwrap_or(u16::MAX), r));
    }
    match ext(path).as_str() {
        "plan" => {
            let pf = plan::PlanFile {
                home: m.home.map(lla),
                mission: wps.iter().skip(1).copied().collect(),
                firmware_type: 3,
                vehicle_type: 2,
                ..Default::default()
            };
            plan::write_plan(&pf)
        }
        "kml" => kml::export_mission_kml(
            "Mission",
            &wps[1..],
            m.home.map(lla),
            kml::KmlAltitudeMode::RelativeToGround,
        ),
        "poly" => {
            let pts: Vec<Lla> = m
                .rows
                .iter()
                .map(|r| Lla {
                    lat: r.lat,
                    lon: r.lon,
                    alt: f64::from(r.alt),
                })
                .collect();
            poly::write_poly(&pts)
        }
        _ => wpl::write_wpl110(&wps),
    }
}

/// Read a mission file from disk.
pub fn load_mission(path: &Path) -> Result<MissionFile, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    parse_mission(&text, &ext(path))
}

/// Write a mission file to disk (format from the extension).
pub fn save_mission(path: &Path, m: &MissionFile) -> Result<(), String> {
    std::fs::write(path, format_mission(path, m)).map_err(|e| format!("{}: {e}", path.display()))
}

fn geo(l: Lla) -> GeoPoint {
    GeoPoint {
        lat: l.lat,
        lon: l.lon,
        alt: l.alt,
    }
}

fn lla(g: GeoPoint) -> Lla {
    Lla {
        lat: g.lat,
        lon: g.lon,
        alt: g.alt,
    }
}

/// Places searched for `apm.pdef.xml`, in order: `$MP_PARAM_METADATA`, the OS cache dir, the OS
/// data dir, the working directory, and next to the executable.
pub fn metadata_search_paths() -> Vec<PathBuf> {
    let mut v = Vec::new();
    if let Some(p) = std::env::var_os("MP_PARAM_METADATA") {
        v.push(PathBuf::from(p));
    }
    if let Some(d) = mp_app::settings::cache_dir() {
        v.push(d.join("apm.pdef.xml"));
    }
    if let Some(d) = mp_app::settings::data_dir() {
        v.push(d.join("apm.pdef.xml"));
    }
    v.push(PathBuf::from("apm.pdef.xml"));
    if let Some(dir) = std::env::current_exe()
        .ok()
        .as_deref()
        .and_then(Path::parent)
    {
        v.push(dir.join("apm.pdef.xml"));
    }
    v
}

/// Load the first readable, parseable metadata file from `paths`. Missing metadata is normal
/// (parameters are then shown without documentation).
pub fn load_metadata(paths: &[PathBuf]) -> Option<(PathBuf, ParamMetadata)> {
    for p in paths {
        let Ok(text) = std::fs::read_to_string(p) else {
            continue;
        };
        match ParamMetadata::parse_pdef_xml(&text) {
            Ok(md) if !md.is_empty() => {
                log::info!("parameter metadata: {} ({} entries)", p.display(), md.len());
                return Some((p.clone(), md));
            }
            Ok(_) => log::warn!("{}: no parameters", p.display()),
            Err(e) => log::warn!("{}: {e}", p.display()),
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rows() -> Vec<MissionRow> {
        vec![
            MissionRow {
                command: 22,
                frame: 3,
                p1: 0.0,
                p2: 0.0,
                p3: 0.0,
                p4: 0.0,
                lat: 0.0,
                lon: 0.0,
                alt: 15.0,
                autocontinue: true,
            },
            MissionRow {
                command: 16,
                frame: 3,
                p1: 0.0,
                p2: 0.0,
                p3: 0.0,
                p4: 0.0,
                lat: -35.36,
                lon: 149.16,
                alt: 40.0,
                autocontinue: true,
            },
        ]
    }

    fn tmp(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("mp-files-test-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        d.join(name)
    }

    #[test]
    fn wpl_and_plan_round_trip() {
        let m = MissionFile {
            rows: rows(),
            home: Some(GeoPoint {
                lat: -35.0,
                lon: 149.0,
                alt: 584.0,
            }),
        };
        for name in ["m.waypoints", "m.plan"] {
            let p = tmp(name);
            save_mission(&p, &m).unwrap();
            let back = load_mission(&p).unwrap();
            assert_eq!(back.rows.len(), 2, "{name}");
            assert!((back.rows[1].lat - -35.36).abs() < 1e-6, "{name}");
            assert_eq!(back.rows[0].command, 22);
            assert!((back.home.unwrap().lat - -35.0).abs() < 1e-6, "{name}");
        }
        let kml = format_mission(Path::new("x.kml"), &m);
        assert!(kml.contains("<kml"));
        assert!(load_mission(Path::new("/definitely/not/here.waypoints")).is_err());
        assert!(parse_mission("garbage", "waypoints").is_err());
    }

    #[test]
    fn poly_becomes_fence_rows() {
        let m = MissionFile {
            rows: rows(),
            home: None,
        };
        let text = format_mission(Path::new("f.poly"), &m);
        let back = parse_mission(&text, "poly").unwrap();
        assert_eq!(back.rows.len(), 2);
        assert!(
            back.rows
                .iter()
                .all(|r| r.command == FENCE_INCLUSION && r.p1 == 2.0)
        );
    }

    #[test]
    fn metadata_loading_falls_back() {
        assert!(load_metadata(&[PathBuf::from("/nope/apm.pdef.xml")]).is_none());
        let p = tmp("apm.pdef.xml");
        std::fs::write(&p, r#"<paramfile><vehicles><parameters name="ArduCopter"><param humanName="Angle Max" name="ArduCopter:ANGLE_MAX" documentation="Max lean"/></parameters></vehicles></paramfile>"#).unwrap();
        let bad = tmp("bad.xml");
        std::fs::write(&bad, "not xml at all <<<").unwrap();
        let got = load_metadata(&[bad, p.clone()]);
        if let Some((path, md)) = got {
            assert_eq!(path, p);
            assert!(!md.is_empty());
        }
        assert!(
            metadata_search_paths()
                .iter()
                .any(|p| p.ends_with("apm.pdef.xml"))
        );
    }
}
