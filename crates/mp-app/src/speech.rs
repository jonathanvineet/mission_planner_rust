//! Spoken announcements. The app decides *what* to say ([`Announcer`]); a [`Speech`]
//! implementation decides *how* (platform TTS in the real app, nothing by default).

use crate::backend::{AlertLevel, BackendSnapshot, Grade, ThreatLevel};
use crate::units::{Quantity, Units};
use std::collections::BTreeSet;

/// Text-to-speech hook. Implementations must not block (queue and return).
pub trait Speech: Send {
    fn say(&self, text: &str);
}

/// Default: speaks nothing.
#[derive(Debug, Default, Clone, Copy)]
pub struct NoSpeech;

impl Speech for NoSpeech {
    fn say(&self, _text: &str) {}
}

/// Turns snapshot changes into short phrases, like Mission Planner's speech options.
#[derive(Debug, Default)]
pub struct Announcer {
    primed: bool,
    mode: String,
    armed: bool,
    wp: u16,
    battery_band: u8,
    gnss: Option<Grade>,
    alerts_seen: BTreeSet<u64>,
    traffic_seen: BTreeSet<u32>,
    last_alt_call: f64,
    alt_band: i64,
}

impl Announcer {
    /// Altitude call-out interval in metres (0 disables).
    pub const ALT_STEP_M: f64 = 50.0;

    /// Phrases to speak for this snapshot (empty most frames).
    pub fn update(&mut self, s: &BackendSnapshot, units: &Units) -> Vec<String> {
        let v = &s.vehicle;
        let mut out = Vec::new();
        if !v.connected {
            self.primed = false;
            return out;
        }
        let band = v.battery.remaining_pct.map(|p| if p <= 10 { 2 } else if p <= 20 { 1 } else { 0 }).unwrap_or(0);
        let alt_band = (v.alt_rel as f64 / Self::ALT_STEP_M).floor() as i64;
        if !self.primed {
            // first connected frame: remember state, announce nothing but the connection
            self.primed = true;
            self.mode = v.mode.clone();
            self.armed = v.armed;
            self.wp = v.wp_index;
            self.battery_band = band;
            self.gnss = Some(s.gnss.gnss_level);
            self.alerts_seen = s.alerts.iter().map(|a| a.id).collect();
            self.traffic_seen = s.adsb.iter().filter(|t| t.threat == ThreatLevel::High).map(|t| t.icao).collect();
            self.alt_band = alt_band;
            out.push(format!("Connected, {} mode", v.mode));
            return out;
        }
        if v.mode != self.mode {
            out.push(format!("Mode {}", v.mode));
            self.mode = v.mode.clone();
        }
        if v.armed != self.armed {
            out.push(if v.armed { "Armed".into() } else { "Disarmed".into() });
            self.armed = v.armed;
        }
        if v.wp_index != self.wp {
            if v.armed && v.wp_index > 0 {
                out.push(format!("Heading to waypoint {}", v.wp_index));
            }
            self.wp = v.wp_index;
        }
        if band > self.battery_band {
            let pct = v.battery.remaining_pct.unwrap_or(0);
            out.push(format!("{}battery {pct} percent, {:.1} volts", if band == 2 { "Critical " } else { "Low " }, v.battery.voltage));
        }
        self.battery_band = band;
        if self.gnss != Some(s.gnss.gnss_level) {
            match s.gnss.gnss_level {
                Grade::Bad => out.push("GPS lost".into()),
                Grade::Poor => out.push("GPS degraded".into()),
                Grade::Good if matches!(self.gnss, Some(Grade::Bad | Grade::Poor)) => out.push("GPS recovered".into()),
                _ => {}
            }
            self.gnss = Some(s.gnss.gnss_level);
        }
        for a in &s.alerts {
            if self.alerts_seen.insert(a.id) && a.level == AlertLevel::Critical {
                out.push(a.text.clone());
            }
        }
        for t in s.adsb.iter().filter(|t| t.threat == ThreatLevel::High) {
            if self.traffic_seen.insert(t.icao) {
                let rel = t.alt_m - v.alt_amsl as f64;
                out.push(format!("Traffic, {}, {} {}", t.callsign.trim(), units.fmt(Quantity::Altitude, rel.abs(), 0), if rel >= 0.0 { "above" } else { "below" }));
            }
        }
        self.traffic_seen.retain(|icao| s.adsb.iter().any(|t| t.icao == *icao && t.threat == ThreatLevel::High));
        if v.armed && alt_band != self.alt_band && s.time_s - self.last_alt_call > 5.0 {
            out.push(format!("Altitude {}", units.fmt(Quantity::Altitude, v.alt_rel as f64, 0)));
            self.last_alt_call = s.time_s;
        }
        self.alt_band = alt_band;
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::backend::{AdsbTarget, Alert};

    fn snap() -> BackendSnapshot {
        let mut s = BackendSnapshot::default();
        s.vehicle.connected = true;
        s.vehicle.mode = "Stabilize".into();
        s.vehicle.battery.remaining_pct = Some(80);
        s
    }

    #[test]
    fn announces_changes_once() {
        let mut a = Announcer::default();
        let u = Units::metric();
        let mut s = snap();
        assert_eq!(a.update(&s, &u), vec!["Connected, Stabilize mode".to_owned()]);
        assert!(a.update(&s, &u).is_empty());
        s.vehicle.mode = "Loiter".into();
        s.vehicle.armed = true;
        assert_eq!(a.update(&s, &u), vec!["Mode Loiter".to_owned(), "Armed".to_owned()]);
        s.vehicle.battery.remaining_pct = Some(18);
        let said = a.update(&s, &u);
        assert!(said[0].starts_with("Low battery 18"));
        assert!(a.update(&s, &u).is_empty());
        s.gnss.gnss_level = Grade::Bad;
        assert_eq!(a.update(&s, &u), vec!["GPS lost".to_owned()]);
        s.gnss.gnss_level = Grade::Good;
        assert_eq!(a.update(&s, &u), vec!["GPS recovered".to_owned()]);
        s.alerts.push(Alert { id: 7, time_s: 0.0, level: AlertLevel::Critical, source: "GPS".into(), text: "GPS jamming detected".into(), acknowledged: false });
        assert_eq!(a.update(&s, &u), vec!["GPS jamming detected".to_owned()]);
        s.adsb.push(AdsbTarget { icao: 1, callsign: "ABC".into(), alt_m: 30.48, threat: ThreatLevel::High, ..Default::default() });
        assert_eq!(a.update(&s, &Units::imperial()), vec!["Traffic, ABC, 100 ft above".to_owned()]);
        assert!(a.update(&s, &u).is_empty());
        s.vehicle.alt_rel = 60.0;
        s.time_s = 100.0;
        assert_eq!(a.update(&s, &u), vec!["Altitude 60 m".to_owned()]);
        s.vehicle.connected = false;
        assert!(a.update(&s, &u).is_empty());
        NoSpeech.say("nothing");
    }
}
