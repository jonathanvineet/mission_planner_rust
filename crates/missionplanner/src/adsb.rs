//! ADS-B traffic from `ADSB_VEHICLE` messages (relayed by the autopilot's ADS-B receiver).
//!
//! A receiver attached directly to the PC (SBS-1 / dump1090) is mp-hw's job; its hook may
//! overwrite `BackendSnapshot::adsb`.

use std::collections::BTreeMap;
use std::time::{Duration, Instant};

use mp_app::backend::{AdsbTarget, ThreatLevel};
use mp_core::dialect::{ADSB_VEHICLE_DATA, MavMessage};

/// Targets not heard from for this long are dropped.
pub const STALE: Duration = Duration::from_secs(60);

#[derive(Default)]
pub struct AdsbTracker {
    targets: BTreeMap<u32, (AdsbTarget, Instant)>,
}

/// Convert one message (age and threat are filled later).
pub fn target_from(d: &ADSB_VEHICLE_DATA) -> AdsbTarget {
    AdsbTarget {
        icao: d.ICAO_address,
        callsign: d.callsign.to_str().unwrap_or("").trim().to_string(),
        lat: f64::from(d.lat) / 1e7,
        lon: f64::from(d.lon) / 1e7,
        alt_m: f64::from(d.altitude) / 1000.0,
        heading_deg: f32::from(d.heading) / 100.0,
        speed_mps: f32::from(d.hor_velocity) / 100.0,
        vert_speed_mps: f32::from(d.ver_velocity) / 100.0,
        squawk: d.squawk,
        emitter: format!("{:?}", d.emitter_type)
            .trim_start_matches("ADSB_EMITTER_TYPE_")
            .to_lowercase(),
        threat: ThreatLevel::None,
        age_s: 0.0,
    }
}

/// Simple proximity grading against our vehicle: < 2 km and < 300 m vertical → High, < 5 km → Low.
pub fn threat(t: &AdsbTarget, own: Option<(f64, f64, f64)>) -> ThreatLevel {
    let Some((lat, lon, alt)) = own else {
        return ThreatLevel::None;
    };
    let (n, e) = crate::gnss_hook::flat_ned(lat, lon, t.lat, t.lon);
    let horiz = n.hypot(e);
    let vert = (t.alt_m - alt).abs();
    if horiz < 2000.0 && vert < 300.0 {
        ThreatLevel::High
    } else if horiz < 5000.0 {
        ThreatLevel::Low
    } else {
        ThreatLevel::None
    }
}

impl AdsbTracker {
    pub fn handle(&mut self, msg: &MavMessage, now: Instant) {
        if let MavMessage::ADSB_VEHICLE(d) = msg {
            if d.ICAO_address != 0 {
                self.targets.insert(d.ICAO_address, (target_from(d), now));
            }
        }
    }

    /// Current targets with age and threat; drops stale ones.
    pub fn list(&mut self, now: Instant, own: Option<(f64, f64, f64)>) -> Vec<AdsbTarget> {
        self.targets
            .retain(|_, (_, t)| now.saturating_duration_since(*t) < STALE);
        self.targets
            .values()
            .map(|(t, at)| AdsbTarget {
                age_s: now.saturating_duration_since(*at).as_secs_f32(),
                threat: threat(t, own),
                ..t.clone()
            })
            .collect()
    }

    pub fn clear(&mut self) {
        self.targets.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tracks_and_grades_targets() {
        let d = ADSB_VEHICLE_DATA {
            ICAO_address: 0xABCDEF,
            lat: -353_600_000,
            lon: 1_491_650_000,
            altitude: 700_000,
            heading: 9000,
            hor_velocity: 5000,
            squawk: 7000,
            callsign: (*b"QFA1    \0").into(),
            ..Default::default()
        };
        let mut tr = AdsbTracker::default();
        let now = Instant::now();
        tr.handle(&MavMessage::ADSB_VEHICLE(d.clone()), now);
        tr.handle(
            &MavMessage::ADSB_VEHICLE(ADSB_VEHICLE_DATA {
                ICAO_address: 0,
                ..d
            }),
            now,
        );
        let l = tr.list(now, Some((-35.36, 149.165, 600.0)));
        assert_eq!(l.len(), 1);
        assert_eq!(l[0].callsign, "QFA1");
        assert_eq!(l[0].alt_m, 700.0);
        assert_eq!(l[0].heading_deg, 90.0);
        assert_eq!(l[0].threat, ThreatLevel::High);
        assert_eq!(threat(&l[0], None), ThreatLevel::None);
        assert!(
            tr.list(now + STALE + Duration::from_secs(1), None)
                .is_empty()
        );
        tr.clear();
    }
}
