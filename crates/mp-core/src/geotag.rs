//! Geotag-from-log model (MP "Geo ref images"): match camera trigger log messages (CAM / TRIG) to photo
//! timestamps and output lat / lon / alt / attitude per image, or interpolate a position track at
//! photo time + offset. EXIF writing is left to the caller.
//!
//! Times are Unix seconds (UTC). Log GPS time converts with [`gps_to_unix`] (GPS epoch 1980-01-06,
//! minus leap seconds).

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

/// GPS − UTC leap seconds (since 2017-01-01).
pub const GPS_LEAP_SECONDS: f64 = 18.0;
const GPS_EPOCH_UNIX: f64 = 315_964_800.0;

/// GPS week + time of week (ms) → Unix seconds (UTC).
pub fn gps_to_unix(week: u32, tow_ms: f64) -> f64 {
    GPS_EPOCH_UNIX + week as f64 * 604_800.0 + tow_ms / 1000.0 - GPS_LEAP_SECONDS
}

/// One camera trigger from the log.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CamEvent {
    /// Unix seconds.
    pub time: f64,
    pub lat: f64,
    pub lon: f64,
    /// metres MSL
    pub alt_msl: f64,
    /// metres above home (if logged)
    pub alt_rel: Option<f64>,
    /// degrees
    pub roll: f64,
    pub pitch: f64,
    pub yaw: f64,
}

/// A photo with its (camera clock) capture time.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Photo {
    pub name: String,
    /// Unix seconds per the camera clock.
    pub time: f64,
}

/// Position sample of a flight track (GPS/POS + ATT merged).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TrackSample {
    pub time: f64,
    pub lat: f64,
    pub lon: f64,
    pub alt_msl: f64,
    /// degrees
    pub yaw: f64,
}

/// Geotag for one image.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GeoTag {
    pub photo: String,
    pub lat: f64,
    pub lon: f64,
    pub alt_msl: f64,
    pub alt_rel: Option<f64>,
    pub roll: f64,
    pub pitch: f64,
    pub yaw: f64,
    /// CAM index used (CAM matching).
    pub cam_index: Option<usize>,
    /// |photo time + offset − trigger time| (s).
    pub time_error: f64,
}

/// How photos are paired with triggers.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum MatchMode {
    /// i-th photo (sorted by time) ↔ i-th trigger.
    Sequential,
    /// Nearest trigger to photo time + offset within `tolerance` s (each trigger used once).
    ByTime { offset: f64, tolerance: f64 },
}

/// Extract CAM/TRIG events from decoded log messages `(name, fields)`. Fields used: `GPSTime` (ms) +
/// `GPSWeek`, else `TimeUS` with `boot_unix` (Unix time at boot) if given; `Lat`, `Lng`, `Alt`,
/// `RelAlt`, `Roll`, `Pitch`, `Yaw`.
pub fn cam_events_from_log<'a>(
    messages: impl IntoIterator<Item = (&'a str, &'a BTreeMap<String, f64>)>,
    boot_unix: Option<f64>,
) -> Vec<CamEvent> {
    let mut out = Vec::new();
    for (name, f) in messages {
        if name != "CAM" && name != "TRIG" {
            continue;
        }
        let g = |k: &str| f.get(k).copied().filter(|v| v.is_finite());
        let time = match (g("GPSTime"), g("GPSWeek")) {
            (Some(t), Some(w)) if w > 0.0 => gps_to_unix(w as u32, t),
            _ => match (g("TimeUS"), boot_unix) {
                (Some(us), Some(b)) => b + us / 1e6,
                _ => continue,
            },
        };
        let (Some(lat), Some(lon)) = (g("Lat"), g("Lng")) else {
            continue;
        };
        if lat == 0.0 && lon == 0.0 {
            continue;
        }
        out.push(CamEvent {
            time,
            lat,
            lon,
            alt_msl: g("Alt").unwrap_or(0.0),
            alt_rel: g("RelAlt"),
            roll: g("Roll").unwrap_or(0.0),
            pitch: g("Pitch").unwrap_or(0.0),
            yaw: g("Yaw").unwrap_or(0.0),
        });
    }
    out.sort_by(|a, b| a.time.total_cmp(&b.time));
    out
}

/// Camera clock offset estimate (trigger time − photo time) using sequential pairing; the median is used so
/// a few missed shots don't skew it. None when either list is empty.
pub fn estimate_offset(photos: &[Photo], cams: &[CamEvent]) -> Option<f64> {
    let mut p: Vec<f64> = photos.iter().map(|p| p.time).collect();
    p.sort_by(f64::total_cmp);
    let mut d: Vec<f64> = p.iter().zip(cams).map(|(pt, c)| c.time - pt).collect();
    if d.is_empty() {
        return None;
    }
    d.sort_by(f64::total_cmp);
    Some(d[d.len() / 2])
}

fn tag_from_cam(photo: &Photo, i: usize, c: &CamEvent, err: f64) -> GeoTag {
    GeoTag {
        photo: photo.name.clone(),
        lat: c.lat,
        lon: c.lon,
        alt_msl: c.alt_msl,
        alt_rel: c.alt_rel,
        roll: c.roll,
        pitch: c.pitch,
        yaw: c.yaw,
        cam_index: Some(i),
        time_error: err,
    }
}

/// Match photos to trigger events.
pub fn match_cam(photos: &[Photo], cams: &[CamEvent], mode: MatchMode) -> Vec<GeoTag> {
    let mut ps: Vec<&Photo> = photos.iter().collect();
    ps.sort_by(|a, b| a.time.total_cmp(&b.time));
    match mode {
        MatchMode::Sequential => {
            let off = estimate_offset(photos, cams).unwrap_or(0.0);
            ps.iter()
                .zip(cams.iter().enumerate())
                .map(|(p, (i, c))| tag_from_cam(p, i, c, (p.time + off - c.time).abs()))
                .collect()
        }
        MatchMode::ByTime { offset, tolerance } => {
            let mut used = vec![false; cams.len()];
            let mut out = Vec::new();
            for p in ps {
                let t = p.time + offset;
                let best = cams
                    .iter()
                    .enumerate()
                    .filter(|(i, _)| !used.get(*i).copied().unwrap_or(true))
                    .map(|(i, c)| (i, (c.time - t).abs()))
                    .min_by(|a, b| a.1.total_cmp(&b.1));
                if let Some((i, err)) = best.filter(|(_, e)| *e <= tolerance) {
                    if let (Some(u), Some(c)) = (used.get_mut(i), cams.get(i)) {
                        *u = true;
                        out.push(tag_from_cam(p, i, c, err));
                    }
                }
            }
            out
        }
    }
}

fn lerp_angle(a: f64, b: f64, f: f64) -> f64 {
    let d = (b - a + 540.0).rem_euclid(360.0) - 180.0;
    (a + d * f).rem_euclid(360.0)
}

/// Interpolate a track (sorted by time) at each photo time + `offset` (MP "time offset" mode). Photos outside
/// the track are skipped.
pub fn geotag_by_track(photos: &[Photo], track: &[TrackSample], offset: f64) -> Vec<GeoTag> {
    let mut out = Vec::new();
    for p in photos {
        let t = p.time + offset;
        let idx = track.partition_point(|s| s.time < t);
        let (a, b) = match (
            idx.checked_sub(1).and_then(|i| track.get(i)),
            track.get(idx),
        ) {
            (Some(a), Some(b)) => (a, b),
            (None, Some(b)) if (b.time - t).abs() < 1e-9 => (b, b),
            _ => continue,
        };
        let span = b.time - a.time;
        let f = if span > 0.0 {
            ((t - a.time) / span).clamp(0.0, 1.0)
        } else {
            0.0
        };
        out.push(GeoTag {
            photo: p.name.clone(),
            lat: a.lat + (b.lat - a.lat) * f,
            lon: a.lon + (b.lon - a.lon) * f,
            alt_msl: a.alt_msl + (b.alt_msl - a.alt_msl) * f,
            alt_rel: None,
            roll: 0.0,
            pitch: 0.0,
            yaw: lerp_angle(a.yaw, b.yaw, f),
            cam_index: None,
            time_error: (t - if f < 0.5 { a.time } else { b.time }).abs(),
        });
    }
    out
}

/// MP-style "location.txt" export: `name lat lon alt yaw` per line.
pub fn to_location_txt(tags: &[GeoTag]) -> String {
    tags.iter()
        .map(|t| {
            format!(
                "{} {:.8} {:.8} {:.2} {:.1}\n",
                t.photo, t.lat, t.lon, t.alt_msl, t.yaw
            )
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cam_msg(t_ms: f64, lat: f64, yaw: f64) -> BTreeMap<String, f64> {
        [
            ("GPSTime", t_ms),
            ("GPSWeek", 2300.0),
            ("Lat", lat),
            ("Lng", 149.0),
            ("Alt", 600.0),
            ("RelAlt", 50.0),
            ("Roll", 1.0),
            ("Pitch", -2.0),
            ("Yaw", yaw),
        ]
        .into_iter()
        .map(|(k, v)| (k.to_string(), v))
        .collect()
    }

    #[test]
    fn gps_time_conversion() {
        // GPS week 2300, tow 0 = 2024-02-04 00:00:00 GPS = 23:59:42 UTC Feb 3
        assert_eq!(
            gps_to_unix(2300, 0.0),
            315_964_800.0 + 2300.0 * 604_800.0 - 18.0
        );
        assert_eq!(
            crate::nmea::utc_from_unix(gps_to_unix(2300, 18_000.0))
                .1
                .hour,
            0
        );
    }

    #[test]
    fn cam_extraction_and_matching() {
        let msgs: Vec<(String, BTreeMap<String, f64>)> = vec![
            ("CAM".into(), cam_msg(1000.0, -35.1, 10.0)),
            ("GPS".into(), cam_msg(0.0, 0.0, 0.0)),
            ("CAM".into(), cam_msg(3000.0, -35.2, 20.0)),
            ("TRIG".into(), cam_msg(5000.0, -35.3, 30.0)),
            ("CAM".into(), BTreeMap::new()),
        ];
        let cams = cam_events_from_log(msgs.iter().map(|(n, f)| (n.as_str(), f)), None);
        assert_eq!(cams.len(), 3);
        assert_eq!(cams[0].alt_rel, Some(50.0));
        let base = gps_to_unix(2300, 0.0);
        // camera clock 100 s behind
        let photos: Vec<Photo> = [5.0, 1.0, 3.0]
            .iter()
            .enumerate()
            .map(|(i, t)| Photo {
                name: format!("IMG_{i}.JPG"),
                time: base + t - 100.0,
            })
            .collect();
        assert!((estimate_offset(&photos, &cams).unwrap() - 100.0).abs() < 1e-6);
        let seq = match_cam(&photos, &cams, MatchMode::Sequential);
        assert_eq!(seq.len(), 3);
        assert_eq!(seq[0].photo, "IMG_1.JPG");
        assert_eq!(
            (seq[0].lat, seq[0].yaw, seq[0].roll, seq[0].pitch),
            (-35.1, 10.0, 1.0, -2.0)
        );
        assert!(seq.iter().all(|t| t.time_error < 1e-6));
        // by time with one photo missing a trigger
        let mut ph = photos.clone();
        ph.push(Photo {
            name: "late.jpg".into(),
            time: base + 60.0,
        });
        let bt = match_cam(
            &ph,
            &cams,
            MatchMode::ByTime {
                offset: 100.0,
                tolerance: 0.5,
            },
        );
        assert_eq!(bt.len(), 3);
        assert_eq!(
            bt.iter()
                .find(|t| t.photo == "IMG_0.JPG")
                .unwrap()
                .cam_index,
            Some(2)
        );
        assert!(estimate_offset(&[], &cams).is_none());
        let txt = to_location_txt(&seq);
        assert!(txt.starts_with("IMG_1.JPG -35.10000000 149.00000000 600.00 10.0\n"));
        // TimeUS fallback
        let m: BTreeMap<String, f64> = [("TimeUS", 2e6), ("Lat", -35.0), ("Lng", 149.0)]
            .into_iter()
            .map(|(k, v)| (k.to_string(), v))
            .collect();
        assert_eq!(
            cam_events_from_log([("CAM", &m)], Some(1000.0))[0].time,
            1002.0
        );
        assert!(cam_events_from_log([("CAM", &m)], None).is_empty());
    }

    #[test]
    fn track_interpolation() {
        let track = vec![
            TrackSample {
                time: 10.0,
                lat: -35.0,
                lon: 149.0,
                alt_msl: 100.0,
                yaw: 350.0,
            },
            TrackSample {
                time: 12.0,
                lat: -35.002,
                lon: 149.002,
                alt_msl: 110.0,
                yaw: 10.0,
            },
        ];
        let photos = vec![
            Photo {
                name: "a".into(),
                time: 6.0,
            },
            Photo {
                name: "b".into(),
                time: 1.0,
            },
            Photo {
                name: "c".into(),
                time: 5.0,
            },
        ];
        let tags = geotag_by_track(&photos, &track, 5.0);
        assert_eq!(tags.len(), 2); // "b" at t=6 before the track
        let a = &tags[0];
        assert!((a.lat - -35.001).abs() < 1e-9 && (a.alt_msl - 105.0).abs() < 1e-9);
        assert!(a.yaw.abs() < 1e-9 || (a.yaw - 360.0).abs() < 1e-9);
        assert_eq!(tags[1].lat, -35.0);
        assert!(geotag_by_track(&photos, &[], 0.0).is_empty());
    }
}
