//! Scenario engine: timed environment events loaded from JSON or TOML, plus built-in GNSS-denied
//! scenarios. The [`Environment`] holds the currently active effects that sensors and physics read.

use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

/// One environment event.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ScenarioEvent {
    /// Jamming of strength 0..1 (≥ 0.7 loses the fix).
    GpsJamStart { strength: f64 },
    GpsJamStop,
    /// Spoofing: an initial offset (m, NED) that then drifts at the given rate (m/s, NED).
    SpoofStart {
        #[serde(default)]
        offset_n: f64,
        #[serde(default)]
        offset_e: f64,
        #[serde(default)]
        offset_d: f64,
        #[serde(default)]
        drift_n: f64,
        #[serde(default)]
        drift_e: f64,
    },
    SpoofStop,
    /// Multipath: extra position noise (m, 1-sigma).
    MultipathStart { noise_m: f64 },
    MultipathStop,
    /// Urban canyon: satellites lost and probability per GPS sample of a fix dropout.
    UrbanCanyonStart { sat_loss: u8, dropout_prob: f64 },
    UrbanCanyonStop,
    /// VIO tracking lost (no output, quality -1) for a duration (s); 0 = until VioLossStop.
    VioLossStart {
        #[serde(default)]
        duration_s: f64,
    },
    VioLossStop,
    /// Wind gust added on top of the base wind.
    WindGust { speed_m_s: f64, direction_deg: f64, duration_s: f64 },
    /// Base wind (direction the wind comes FROM, degrees).
    SetWind {
        speed_m_s: f64,
        direction_deg: f64,
        #[serde(default)]
        turbulence: f64,
    },
    /// Battery voltage sag (V) for a duration (s).
    BatterySag { volts: f64, duration_s: f64 },
    /// Compass heading error (deg) for a duration (s); 0 = permanent.
    CompassInterference {
        offset_deg: f64,
        #[serde(default)]
        duration_s: f64,
    },
    /// Set a parameter.
    SetParam { name: String, value: f32 },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TimedEvent {
    /// Seconds after scenario start.
    pub at_s: f64,
    #[serde(flatten)]
    pub event: ScenarioEvent,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct Scenario {
    pub name: String,
    #[serde(default)]
    pub description: String,
    /// Parameters applied at start.
    #[serde(default)]
    pub params: Vec<(String, f32)>,
    #[serde(default)]
    pub events: Vec<TimedEvent>,
}

#[derive(Debug, thiserror::Error)]
pub enum ScenarioError {
    #[error("json: {0}")]
    Json(#[from] serde_json::Error),
    #[error("toml: {0}")]
    Toml(#[from] toml::de::Error),
    #[error("unknown built-in scenario '{0}'")]
    UnknownBuiltin(String),
    #[error("invalid scenario: {0}")]
    Invalid(String),
}

impl Scenario {
    pub fn from_json(s: &str) -> Result<Scenario, ScenarioError> {
        let mut sc: Scenario = serde_json::from_str(s)?;
        sc.validate()?;
        Ok(sc)
    }
    pub fn from_toml(s: &str) -> Result<Scenario, ScenarioError> {
        let mut sc: Scenario = toml::from_str(s)?;
        sc.validate()?;
        Ok(sc)
    }
    /// Parse JSON if it looks like JSON, otherwise TOML.
    pub fn parse(s: &str) -> Result<Scenario, ScenarioError> {
        if s.trim_start().starts_with('{') { Self::from_json(s) } else { Self::from_toml(s) }
    }
    pub fn to_json(&self) -> Result<String, ScenarioError> {
        Ok(serde_json::to_string_pretty(self)?)
    }
    /// Check times and sort events.
    pub fn validate(&mut self) -> Result<(), ScenarioError> {
        if let Some(e) = self.events.iter().find(|e| !e.at_s.is_finite() || e.at_s < 0.0) {
            return Err(ScenarioError::Invalid(format!("event time {} must be >= 0", e.at_s)));
        }
        self.events.sort_by(|a, b| a.at_s.partial_cmp(&b.at_s).unwrap_or(std::cmp::Ordering::Equal));
        Ok(())
    }
}

/// Names of the built-in scenarios.
pub fn builtin_names() -> &'static [&'static str] {
    &["gps-jam-mid-mission", "slow-spoof-drift", "indoor-vio-only", "urban-canyon"]
}

fn ev(at_s: f64, event: ScenarioEvent) -> TimedEvent {
    TimedEvent { at_s, event }
}

/// A built-in scenario by name.
pub fn builtin(name: &str) -> Result<Scenario, ScenarioError> {
    use ScenarioEvent::*;
    let sc = match name {
        "gps-jam-mid-mission" => Scenario {
            name: name.into(),
            description: "GPS is jammed 40 s in (fix and satellites lost) and recovers at 120 s. Set 2 is VIO.".into(),
            params: vec![],
            events: vec![ev(40.0, GpsJamStart { strength: 1.0 }), ev(120.0, GpsJamStop)],
        },
        "slow-spoof-drift" => Scenario {
            name: name.into(),
            description: "From 30 s GPS is spoofed: position drifts east at 0.5 m/s while the fix stays healthy.".into(),
            params: vec![],
            events: vec![ev(30.0, SpoofStart { offset_n: 0.0, offset_e: 0.0, offset_d: 0.0, drift_n: 0.0, drift_e: 0.5 }), ev(150.0, SpoofStop)],
        },
        "indoor-vio-only" => Scenario {
            name: name.into(),
            description: "Indoors: no GPS at all, set 1 is external nav (VIO). VIO tracking drops for 3 s at 60 s.".into(),
            params: vec![
                ("SIM_GPS_DISABLE".into(), 1.0),
                ("EK3_SRC1_POSXY".into(), 6.0),
                ("EK3_SRC1_VELXY".into(), 6.0),
                ("EK3_SRC1_POSZ".into(), 1.0),
                ("EK3_SRC1_VELZ".into(), 6.0),
                ("EK3_SRC1_YAW".into(), 6.0),
                ("VISO_TYPE".into(), 1.0),
            ],
            events: vec![ev(60.0, VioLossStart { duration_s: 3.0 })],
        },
        "urban-canyon" => Scenario {
            name: name.into(),
            description: "Between 20 s and 90 s: 9 satellites blocked, 25% fix dropouts and 3 m multipath noise.".into(),
            params: vec![],
            events: vec![
                ev(20.0, UrbanCanyonStart { sat_loss: 9, dropout_prob: 0.25 }),
                ev(20.0, MultipathStart { noise_m: 3.0 }),
                ev(90.0, UrbanCanyonStop),
                ev(90.0, MultipathStop),
            ],
        },
        other => return Err(ScenarioError::UnknownBuiltin(other.to_string())),
    };
    Ok(sc)
}

/// Steps through a scenario's events in time order.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ScenarioRunner {
    pub scenario: Scenario,
    next: usize,
}

impl ScenarioRunner {
    pub fn new(mut scenario: Scenario) -> Self {
        let _ = scenario.validate();
        Self { scenario, next: 0 }
    }
    /// Events due at or before `t` (seconds since scenario start) not yet returned.
    pub fn due(&mut self, t: f64) -> Vec<ScenarioEvent> {
        let mut out = Vec::new();
        while let Some(e) = self.scenario.events.get(self.next) {
            if e.at_s > t {
                break;
            }
            out.push(e.event.clone());
            self.next += 1;
        }
        out
    }
    pub fn finished(&self) -> bool {
        self.next >= self.scenario.events.len()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Spoof {
    pub offset: [f64; 3],
    pub drift: [f64; 2],
    pub started: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Gust {
    pub vel: [f64; 3],
    pub until: f64,
}

/// Active environment effects.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct Environment {
    pub gps_jam: f64,
    pub spoof: Option<Spoof>,
    pub multipath_noise_m: f64,
    pub urban_sat_loss: u8,
    pub urban_dropout_prob: f64,
    pub vio_lost: bool,
    pub vio_lost_until: Option<f64>,
    pub wind_speed: f64,
    /// Direction the wind comes from (rad).
    pub wind_from: f64,
    pub turbulence: f64,
    pub gusts: Vec<Gust>,
    pub batt_sag_v: f64,
    pub batt_sag_until: Option<f64>,
    pub compass_offset_rad: f64,
    pub compass_until: Option<f64>,
    /// Parameter writes requested by events (drained by the simulator).
    pub pending_params: Vec<(String, f32)>,
}

impl Environment {
    /// Apply an event at sim time `t`.
    pub fn apply(&mut self, e: &ScenarioEvent, t: f64) {
        use ScenarioEvent::*;
        match e {
            GpsJamStart { strength } => self.gps_jam = strength.clamp(0.0, 1.0),
            GpsJamStop => self.gps_jam = 0.0,
            SpoofStart { offset_n, offset_e, offset_d, drift_n, drift_e } => {
                self.spoof = Some(Spoof { offset: [*offset_n, *offset_e, *offset_d], drift: [*drift_n, *drift_e], started: t })
            }
            SpoofStop => self.spoof = None,
            MultipathStart { noise_m } => self.multipath_noise_m = noise_m.max(0.0),
            MultipathStop => self.multipath_noise_m = 0.0,
            UrbanCanyonStart { sat_loss, dropout_prob } => {
                self.urban_sat_loss = *sat_loss;
                self.urban_dropout_prob = dropout_prob.clamp(0.0, 1.0);
            }
            UrbanCanyonStop => {
                self.urban_sat_loss = 0;
                self.urban_dropout_prob = 0.0;
            }
            VioLossStart { duration_s } => {
                self.vio_lost = true;
                self.vio_lost_until = if *duration_s > 0.0 { Some(t + duration_s) } else { None };
            }
            VioLossStop => {
                self.vio_lost = false;
                self.vio_lost_until = None;
            }
            WindGust { speed_m_s, direction_deg, duration_s } => {
                let from = direction_deg.to_radians();
                // wind blowing FROM `from` moves air towards from+pi
                let v = [-speed_m_s * from.cos(), -speed_m_s * from.sin(), 0.0];
                self.gusts.push(Gust { vel: v, until: t + duration_s.max(0.0) });
            }
            SetWind { speed_m_s, direction_deg, turbulence } => {
                self.wind_speed = speed_m_s.max(0.0);
                self.wind_from = direction_deg.to_radians();
                self.turbulence = turbulence.max(0.0);
            }
            BatterySag { volts, duration_s } => {
                self.batt_sag_v = volts.max(0.0);
                self.batt_sag_until = Some(t + duration_s.max(0.0));
            }
            CompassInterference { offset_deg, duration_s } => {
                self.compass_offset_rad = offset_deg.to_radians();
                self.compass_until = if *duration_s > 0.0 { Some(t + duration_s) } else { None };
            }
            SetParam { name, value } => self.pending_params.push((name.clone(), *value)),
        }
    }

    /// Expire timed effects.
    pub fn update(&mut self, t: f64) {
        if self.vio_lost_until.is_some_and(|u| t >= u) {
            self.vio_lost = false;
            self.vio_lost_until = None;
        }
        self.gusts.retain(|g| t < g.until);
        if self.batt_sag_until.is_some_and(|u| t >= u) {
            self.batt_sag_v = 0.0;
            self.batt_sag_until = None;
        }
        if self.compass_until.is_some_and(|u| t >= u) {
            self.compass_offset_rad = 0.0;
            self.compass_until = None;
        }
    }

    /// Current spoof offset (NED, m).
    pub fn spoof_offset(&self, t: f64) -> Vector3<f64> {
        match self.spoof {
            None => Vector3::zeros(),
            Some(s) => {
                let dt = (t - s.started).max(0.0);
                Vector3::new(s.offset[0] + s.drift[0] * dt, s.offset[1] + s.drift[1] * dt, s.offset[2])
            }
        }
    }

    /// Steady wind + gusts (NED velocity of the air, m/s); turbulence is added by the physics.
    pub fn wind(&self) -> Vector3<f64> {
        let base = Vector3::new(-self.wind_speed * self.wind_from.cos(), -self.wind_speed * self.wind_from.sin(), 0.0);
        self.gusts.iter().fold(base, |acc, g| acc + Vector3::new(g.vel[0], g.vel[1], g.vel[2]))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builtins_exist_and_parse() {
        for n in builtin_names() {
            let s = builtin(n).unwrap();
            assert_eq!(&s.name, n);
            let json = s.to_json().unwrap();
            assert_eq!(Scenario::parse(&json).unwrap(), s);
        }
        assert!(matches!(builtin("nope"), Err(ScenarioError::UnknownBuiltin(_))));
    }

    #[test]
    fn toml_and_json_parsing() {
        let t = r#"
name = "t"
params = [["SIM_WIND_SPD", 5.0]]
[[events]]
at_s = 10.0
type = "gps_jam_stop"
[[events]]
at_s = 5.0
type = "gps_jam_start"
strength = 0.8
[[events]]
at_s = 6.0
type = "wind_gust"
speed_m_s = 8.0
direction_deg = 90.0
duration_s = 2.0
"#;
        let s = Scenario::parse(t).unwrap();
        assert_eq!(s.events[0].at_s, 5.0); // sorted
        assert_eq!(s.params[0].0, "SIM_WIND_SPD");
        let j = r#"{"name":"j","events":[{"at_s":1,"type":"spoof_start","drift_e":0.5}]}"#;
        let s = Scenario::parse(j).unwrap();
        assert!(matches!(s.events[0].event, ScenarioEvent::SpoofStart { drift_e, .. } if drift_e == 0.5));
        assert!(Scenario::parse(r#"{"name":"x","events":[{"at_s":-1,"type":"gps_jam_stop"}]}"#).is_err());
        assert!(Scenario::parse("{bad json").is_err());
        assert!(Scenario::parse("not = [toml").is_err());
        assert!(ScenarioError::Invalid("x".into()).to_string().contains('x'));
    }

    #[test]
    fn runner_returns_due_events_once() {
        let mut r = ScenarioRunner::new(builtin("urban-canyon").unwrap());
        assert!(r.due(10.0).is_empty());
        assert_eq!(r.due(20.0).len(), 2);
        assert!(r.due(25.0).is_empty());
        assert!(!r.finished());
        assert_eq!(r.due(1000.0).len(), 2);
        assert!(r.finished());
    }

    #[test]
    fn environment_effects() {
        let mut e = Environment::default();
        e.apply(&ScenarioEvent::GpsJamStart { strength: 3.0 }, 0.0);
        assert_eq!(e.gps_jam, 1.0);
        e.apply(&ScenarioEvent::GpsJamStop, 1.0);
        assert_eq!(e.gps_jam, 0.0);
        e.apply(&ScenarioEvent::SpoofStart { offset_n: 1.0, offset_e: 0.0, offset_d: 0.0, drift_n: 0.0, drift_e: 2.0 }, 10.0);
        let o = e.spoof_offset(15.0);
        assert!((o.x - 1.0).abs() < 1e-9 && (o.y - 10.0).abs() < 1e-9);
        e.apply(&ScenarioEvent::SpoofStop, 16.0);
        assert_eq!(e.spoof_offset(20.0), Vector3::zeros());
        e.apply(&ScenarioEvent::VioLossStart { duration_s: 2.0 }, 0.0);
        assert!(e.vio_lost);
        e.update(2.5);
        assert!(!e.vio_lost);
        e.apply(&ScenarioEvent::VioLossStart { duration_s: 0.0 }, 0.0);
        e.update(100.0);
        assert!(e.vio_lost);
        e.apply(&ScenarioEvent::VioLossStop, 0.0);
        assert!(!e.vio_lost);
        e.apply(&ScenarioEvent::SetWind { speed_m_s: 5.0, direction_deg: 0.0, turbulence: 1.0 }, 0.0);
        assert!((e.wind().x + 5.0).abs() < 1e-9); // wind from north blows south
        e.apply(&ScenarioEvent::WindGust { speed_m_s: 3.0, direction_deg: 0.0, duration_s: 1.0 }, 0.0);
        assert!((e.wind().x + 8.0).abs() < 1e-9);
        e.update(1.5);
        assert!((e.wind().x + 5.0).abs() < 1e-9);
        e.apply(&ScenarioEvent::BatterySag { volts: 1.0, duration_s: 1.0 }, 0.0);
        assert_eq!(e.batt_sag_v, 1.0);
        e.apply(&ScenarioEvent::CompassInterference { offset_deg: 30.0, duration_s: 1.0 }, 0.0);
        assert!(e.compass_offset_rad > 0.5);
        e.update(2.0);
        assert_eq!(e.batt_sag_v, 0.0);
        assert_eq!(e.compass_offset_rad, 0.0);
        e.apply(&ScenarioEvent::MultipathStart { noise_m: 2.0 }, 0.0);
        e.apply(&ScenarioEvent::UrbanCanyonStart { sat_loss: 5, dropout_prob: 2.0 }, 0.0);
        assert_eq!(e.urban_dropout_prob, 1.0);
        e.apply(&ScenarioEvent::MultipathStop, 0.0);
        e.apply(&ScenarioEvent::UrbanCanyonStop, 0.0);
        assert_eq!(e.multipath_noise_m, 0.0);
        assert_eq!(e.urban_sat_loss, 0);
        e.apply(&ScenarioEvent::SetParam { name: "A".into(), value: 1.0 }, 0.0);
        assert_eq!(e.pending_params.len(), 1);
    }
}
