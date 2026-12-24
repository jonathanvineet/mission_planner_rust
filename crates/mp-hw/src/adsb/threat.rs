//! Collision threat assessment: closest point of approach (CPA) / time to CPA (TCPA) with horizontal and
//! vertical separation volumes. Flat-earth local frame around the ownship (fine for < ~50 km).

use super::Aircraft;
use crate::geo::{GeoPoint, bearing_deg, offset_neu};

/// Our vehicle.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Ownship {
    /// Altitude AMSL.
    pub position: GeoPoint,
    /// North, east, down (m/s).
    pub velocity_ned: [f64; 3],
}

/// Alert levels, ordered by severity.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum ThreatLevel {
    None,
    /// Traffic nearby.
    Advisory,
    /// Predicted to enter the warning volume within the look-ahead time.
    Warning,
    /// Inside the danger volume now, or predicted to be within `danger_time_s`.
    Danger,
}

/// Separation volumes and timing.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ThreatConfig {
    pub lookahead_s: f64,
    pub danger_time_s: f64,
    pub danger_horizontal_m: f64,
    pub danger_vertical_m: f64,
    pub warning_horizontal_m: f64,
    pub warning_vertical_m: f64,
    pub advisory_horizontal_m: f64,
    pub advisory_vertical_m: f64,
}

impl Default for ThreatConfig {
    fn default() -> Self {
        Self {
            lookahead_s: 60.0,
            danger_time_s: 30.0,
            danger_horizontal_m: 300.0,
            danger_vertical_m: 100.0,
            warning_horizontal_m: 1000.0,
            warning_vertical_m: 300.0,
            advisory_horizontal_m: 5000.0,
            advisory_vertical_m: 600.0,
        }
    }
}

/// Result for one aircraft.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Threat {
    pub icao: u32,
    pub level: ThreatLevel,
    /// Current horizontal distance.
    pub distance_m: f64,
    /// Current vertical separation (aircraft minus ownship, + = above).
    pub vertical_sep_m: f64,
    pub bearing_deg: f64,
    /// Time to closest approach (0 if diverging).
    pub tcpa_s: f64,
    /// Horizontal miss distance at CPA.
    pub cpa_horizontal_m: f64,
    /// Vertical separation at CPA.
    pub cpa_vertical_m: f64,
}

/// Closest approach of a relative position `r` moving with relative velocity `v` (2D): (tcpa ≥ 0, miss distance).
pub fn cpa_2d(r: [f64; 2], v: [f64; 2]) -> (f64, f64) {
    let vv = v[0] * v[0] + v[1] * v[1];
    let t = if vv < 1e-9 {
        0.0
    } else {
        (-(r[0] * v[0] + r[1] * v[1]) / vv).max(0.0)
    };
    let d = ((r[0] + v[0] * t).powi(2) + (r[1] + v[1] * t).powi(2)).sqrt();
    (t, d)
}

/// Assess one aircraft; `None` if it has no position or inputs are not finite.
pub fn assess(own: &Ownship, a: &Aircraft, cfg: &ThreatConfig) -> Option<Threat> {
    let pos = a.position?;
    if !own.position.is_valid()
        || !pos.is_valid()
        || own.velocity_ned.iter().any(|x| !x.is_finite())
    {
        return None;
    }
    let (n, e, mut up) = offset_neu(own.position, pos);
    if a.alt_m.is_none() {
        up = 0.0; // unknown altitude: assume co-altitude (conservative)
    }
    let av = a.velocity_ned().unwrap_or([0.0, 0.0, 0.0]);
    let rel_v = [av[0] - own.velocity_ned[0], av[1] - own.velocity_ned[1]];
    let rel_vz_up = -(av[2] - own.velocity_ned[2]);
    let distance = n.hypot(e);
    let (tcpa_raw, miss_raw) = cpa_2d([n, e], rel_v);
    let (tcpa, miss) = if tcpa_raw > cfg.lookahead_s {
        // closest approach beyond the horizon: evaluate at the horizon
        let t = cfg.lookahead_s;
        (
            t,
            ((n + rel_v[0] * t).powi(2) + (e + rel_v[1] * t).powi(2)).sqrt(),
        )
    } else {
        (tcpa_raw, miss_raw)
    };
    let cpa_vertical = up + rel_vz_up * tcpa;
    let inside = |h: f64, v: f64, dh: f64, dv: f64| dh <= h && dv.abs() <= v;
    let level = if inside(cfg.danger_horizontal_m, cfg.danger_vertical_m, distance, up)
        || (tcpa <= cfg.danger_time_s
            && inside(
                cfg.danger_horizontal_m,
                cfg.danger_vertical_m,
                miss,
                cpa_vertical,
            )) {
        ThreatLevel::Danger
    } else if inside(
        cfg.warning_horizontal_m,
        cfg.warning_vertical_m,
        distance,
        up,
    ) || inside(
        cfg.warning_horizontal_m,
        cfg.warning_vertical_m,
        miss,
        cpa_vertical,
    ) {
        ThreatLevel::Warning
    } else if inside(
        cfg.advisory_horizontal_m,
        cfg.advisory_vertical_m,
        distance,
        up,
    ) {
        ThreatLevel::Advisory
    } else {
        ThreatLevel::None
    };
    Some(Threat {
        icao: a.icao,
        level,
        distance_m: distance,
        vertical_sep_m: up,
        bearing_deg: bearing_deg(own.position, pos),
        tcpa_s: tcpa,
        cpa_horizontal_m: miss,
        cpa_vertical_m: cpa_vertical,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::adsb::AdsbSource;
    use std::time::Instant;

    fn aircraft(
        lat: f64,
        lon: f64,
        alt: Option<f64>,
        hdg: Option<f64>,
        spd: Option<f64>,
    ) -> Aircraft {
        Aircraft {
            icao: 1,
            callsign: None,
            position: Some(GeoPoint::new(lat, lon, alt.unwrap_or(0.0))),
            alt_m: alt,
            heading_deg: hdg,
            ground_speed_mps: spd,
            vertical_speed_mps: None,
            squawk: None,
            on_ground: false,
            emitter_type: 0,
            simulated: false,
            source: AdsbSource::Feed,
            last_update: Instant::now(),
        }
    }

    fn own() -> Ownship {
        Ownship {
            position: GeoPoint::new(0.0, 0.0, 100.0),
            velocity_ned: [0.0; 3],
        }
    }

    #[test]
    fn cpa_math() {
        let (t, d) = cpa_2d([1000.0, 0.0], [-10.0, 0.0]);
        assert!((t - 100.0).abs() < 1e-9 && d.abs() < 1e-9);
        let (t, d) = cpa_2d([1000.0, 200.0], [10.0, 0.0]); // diverging
        assert_eq!(t, 0.0);
        assert!((d - 1000.0f64.hypot(200.0)).abs() < 1e-9);
        let (t, _) = cpa_2d([5.0, 5.0], [0.0, 0.0]);
        assert_eq!(t, 0.0);
    }

    #[test]
    fn head_on_conflict_is_danger() {
        // 0.05° north ≈ 5.56 km, flying south at 200 m/s → CPA ≈ 28 s, miss 0
        let a = aircraft(0.05, 0.0, Some(120.0), Some(180.0), Some(200.0));
        let t = assess(&own(), &a, &ThreatConfig::default()).unwrap();
        assert_eq!(t.level, ThreatLevel::Danger);
        assert!((t.tcpa_s - 27.8).abs() < 0.5, "{}", t.tcpa_s);
        assert!(t.cpa_horizontal_m < 1.0);
        assert!((t.vertical_sep_m - 20.0).abs() < 1e-6);
        assert!(t.bearing_deg.abs() < 1e-6);
    }

    #[test]
    fn levels_by_geometry() {
        let cfg = ThreatConfig::default();
        // close but well above: not danger/warning, advisory at most
        let high = aircraft(0.0, 0.001, Some(2000.0), None, None);
        assert_eq!(
            assess(&own(), &high, &cfg).unwrap().level,
            ThreatLevel::None
        );
        // 3 km away stationary at same altitude → advisory
        let adv = aircraft(0.027, 0.0, Some(100.0), None, None);
        assert_eq!(
            assess(&own(), &adv, &cfg).unwrap().level,
            ThreatLevel::Advisory
        );
        // 800 m → warning
        let warn = aircraft(0.0072, 0.0, Some(100.0), None, None);
        assert_eq!(
            assess(&own(), &warn, &cfg).unwrap().level,
            ThreatLevel::Warning
        );
        // approaching, CPA in 50 s inside warning volume but beyond danger time → warning
        let approach = aircraft(0.05, 0.0, Some(100.0), Some(180.0), Some(110.0));
        let t = assess(&own(), &approach, &cfg).unwrap();
        assert_eq!(t.level, ThreatLevel::Warning);
        // far away fast mover with CPA beyond look-ahead → evaluated at horizon
        let far = aircraft(0.5, 0.0, Some(100.0), Some(180.0), Some(100.0));
        let t = assess(&own(), &far, &cfg).unwrap();
        assert_eq!(t.tcpa_s, 60.0);
        assert_eq!(t.level, ThreatLevel::None);
        // unknown altitude assumed co-altitude
        let noalt = aircraft(0.0, 0.001, None, None, None);
        assert_eq!(
            assess(&own(), &noalt, &cfg).unwrap().level,
            ThreatLevel::Danger
        );
    }

    #[test]
    fn invalid_inputs() {
        let mut a = aircraft(0.0, 0.0, None, None, None);
        a.position = None;
        assert!(assess(&own(), &a, &ThreatConfig::default()).is_none());
        let a = aircraft(0.0, 0.0, None, None, None);
        let bad = Ownship {
            velocity_ned: [f64::NAN, 0.0, 0.0],
            ..own()
        };
        assert!(assess(&bad, &a, &ThreatConfig::default()).is_none());
        assert!(
            ThreatLevel::Danger > ThreatLevel::Warning && ThreatLevel::Advisory > ThreatLevel::None
        );
    }
}
