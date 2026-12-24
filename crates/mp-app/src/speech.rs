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

/// One way of speaking on a platform: program, arguments and extra environment.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TtsCommand {
    pub program: String,
    pub args: Vec<String>,
    pub env: Vec<(String, String)>,
}

/// Target platform for TTS command construction (separate from `cfg!` so it is testable).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TtsPlatform {
    MacOs,
    Windows,
    Linux,
    Other,
}

impl TtsPlatform {
    pub fn current() -> Self {
        if cfg!(target_os = "macos") {
            TtsPlatform::MacOs
        } else if cfg!(target_os = "windows") {
            TtsPlatform::Windows
        } else if cfg!(any(
            target_os = "linux",
            target_os = "freebsd",
            target_os = "openbsd"
        )) {
            TtsPlatform::Linux
        } else {
            TtsPlatform::Other
        }
    }
}

/// Make a phrase safe to hand to a TTS program: printable characters only, no leading `-`
/// (so it cannot be parsed as an option), at most 200 characters.
pub fn sanitize(text: &str) -> String {
    let cleaned: String = text
        .chars()
        .map(|c| if c.is_control() { ' ' } else { c })
        .collect();
    let trimmed = cleaned
        .trim()
        .trim_start_matches(|c: char| c == '-' || c.is_whitespace());
    trimmed.chars().take(200).collect()
}

/// PowerShell snippet; the text comes from an environment variable so it is never parsed as
/// script.
pub const POWERSHELL_SPEAK: &str = "Add-Type -AssemblyName System.Speech; $s = New-Object System.Speech.Synthesis.SpeechSynthesizer; $s.Speak($env:MPRS_TTS_TEXT)";

/// Commands to try, in order, to speak `text` on `platform` (empty when nothing to say).
pub fn tts_commands(platform: TtsPlatform, text: &str) -> Vec<TtsCommand> {
    let t = sanitize(text);
    if t.is_empty() {
        return Vec::new();
    }
    let cmd = |program: &str, args: Vec<String>| TtsCommand {
        program: program.into(),
        args,
        env: Vec::new(),
    };
    match platform {
        TtsPlatform::MacOs => vec![cmd("say", vec![t])],
        TtsPlatform::Windows => vec![TtsCommand {
            program: "powershell".into(),
            args: vec![
                "-NoProfile".into(),
                "-NonInteractive".into(),
                "-WindowStyle".into(),
                "Hidden".into(),
                "-Command".into(),
                POWERSHELL_SPEAK.into(),
            ],
            env: vec![("MPRS_TTS_TEXT".into(), t)],
        }],
        TtsPlatform::Linux => vec![
            cmd("spd-say", vec!["--wait".into(), t.clone()]),
            cmd("espeak-ng", vec![t.clone()]),
            cmd("espeak", vec![t]),
        ],
        TtsPlatform::Other => Vec::new(),
    }
}

/// Speaks through the platform's TTS program on a background thread. Phrases are spoken in
/// order; if more than [`SystemSpeech::MAX_QUEUE`] are waiting the oldest are dropped. Every
/// failure (program missing, non-zero exit) is silent; a missing program is not retried.
pub struct SystemSpeech {
    tx: crossbeam_channel::Sender<String>,
}

impl SystemSpeech {
    pub const MAX_QUEUE: usize = 3;

    pub fn new(platform: TtsPlatform) -> Self {
        let (tx, rx) = crossbeam_channel::unbounded::<String>();
        let _ = std::thread::Builder::new()
            .name("tts".into())
            .spawn(move || {
                let mut dead: Vec<String> = Vec::new();
                while let Ok(mut text) = rx.recv() {
                    while rx.len() >= Self::MAX_QUEUE {
                        match rx.try_recv() {
                            Ok(t) => text = t,
                            Err(_) => break,
                        }
                    }
                    for c in tts_commands(platform, &text) {
                        if dead.contains(&c.program) {
                            continue;
                        }
                        let mut cmd = std::process::Command::new(&c.program);
                        cmd.args(&c.args)
                            .stdin(std::process::Stdio::null())
                            .stdout(std::process::Stdio::null())
                            .stderr(std::process::Stdio::null());
                        for (k, v) in &c.env {
                            cmd.env(k, v);
                        }
                        #[cfg(windows)]
                        {
                            use std::os::windows::process::CommandExt;
                            const CREATE_NO_WINDOW: u32 = 0x0800_0000;
                            cmd.creation_flags(CREATE_NO_WINDOW);
                        }
                        match cmd.status() {
                            Ok(st) if st.success() => break,
                            Ok(_) => continue,
                            Err(_) => dead.push(c.program.clone()),
                        }
                    }
                }
            });
        SystemSpeech { tx }
    }
}

impl Speech for SystemSpeech {
    fn say(&self, text: &str) {
        let _ = self.tx.send(text.to_owned());
    }
}

/// TTS for the platform the app runs on (silent where none is known).
pub fn platform_default() -> Box<dyn Speech> {
    match TtsPlatform::current() {
        TtsPlatform::Other => Box::new(NoSpeech),
        p => Box::new(SystemSpeech::new(p)),
    }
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
        let band = v
            .battery
            .remaining_pct
            .map(|p| {
                if p <= 10 {
                    2
                } else if p <= 20 {
                    1
                } else {
                    0
                }
            })
            .unwrap_or(0);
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
            self.traffic_seen = s
                .adsb
                .iter()
                .filter(|t| t.threat == ThreatLevel::High)
                .map(|t| t.icao)
                .collect();
            self.alt_band = alt_band;
            out.push(format!("Connected, {} mode", v.mode));
            return out;
        }
        if v.mode != self.mode {
            out.push(format!("Mode {}", v.mode));
            self.mode = v.mode.clone();
        }
        if v.armed != self.armed {
            out.push(if v.armed {
                "Armed".into()
            } else {
                "Disarmed".into()
            });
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
            out.push(format!(
                "{}battery {pct} percent, {:.1} volts",
                if band == 2 { "Critical " } else { "Low " },
                v.battery.voltage
            ));
        }
        self.battery_band = band;
        if self.gnss != Some(s.gnss.gnss_level) {
            match s.gnss.gnss_level {
                Grade::Bad => out.push("GPS lost".into()),
                Grade::Poor => out.push("GPS degraded".into()),
                Grade::Good if matches!(self.gnss, Some(Grade::Bad | Grade::Poor)) => {
                    out.push("GPS recovered".into())
                }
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
                out.push(format!(
                    "Traffic, {}, {} {}",
                    t.callsign.trim(),
                    units.fmt(Quantity::Altitude, rel.abs(), 0),
                    if rel >= 0.0 { "above" } else { "below" }
                ));
            }
        }
        self.traffic_seen.retain(|icao| {
            s.adsb
                .iter()
                .any(|t| t.icao == *icao && t.threat == ThreatLevel::High)
        });
        if v.armed && alt_band != self.alt_band && s.time_s - self.last_alt_call > 5.0 {
            out.push(format!(
                "Altitude {}",
                units.fmt(Quantity::Altitude, v.alt_rel as f64, 0)
            ));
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
    fn tts_command_construction() {
        let mac = tts_commands(TtsPlatform::MacOs, "Mode Loiter");
        assert_eq!(
            mac,
            vec![TtsCommand {
                program: "say".into(),
                args: vec!["Mode Loiter".into()],
                env: vec![]
            }]
        );
        let win = tts_commands(TtsPlatform::Windows, "Armed; rm -rf $HOME");
        assert_eq!(win.len(), 1);
        assert_eq!(win[0].program, "powershell");
        assert!(win[0].args.contains(&POWERSHELL_SPEAK.to_owned()));
        // the text only travels in the environment, never in the script
        assert_eq!(
            win[0].env,
            vec![("MPRS_TTS_TEXT".into(), "Armed; rm -rf $HOME".into())]
        );
        assert!(!win[0].args.iter().any(|a| a.contains("rm -rf")));
        let lin = tts_commands(TtsPlatform::Linux, "GPS lost");
        let progs: Vec<&str> = lin.iter().map(|c| c.program.as_str()).collect();
        assert_eq!(progs, vec!["spd-say", "espeak-ng", "espeak"]);
        assert_eq!(
            lin[0].args,
            vec!["--wait".to_owned(), "GPS lost".to_owned()]
        );
        assert!(tts_commands(TtsPlatform::Other, "x").is_empty());
        assert!(tts_commands(TtsPlatform::MacOs, "  \n\t ").is_empty());
    }

    #[test]
    fn sanitize_strips_options_and_controls() {
        assert_eq!(sanitize("--help me"), "help me");
        assert_eq!(sanitize("a\nb\u{7}c"), "a b c");
        assert_eq!(sanitize(&"x".repeat(500)).len(), 200);
        assert_eq!(sanitize(" - -v"), "v");
    }

    #[test]
    fn system_speech_is_failure_silent() {
        // Other platform: no commands, never blocks or panics
        let s = SystemSpeech::new(TtsPlatform::Other);
        for _ in 0..10 {
            s.say("hello");
        }
    }

    #[test]
    fn announces_changes_once() {
        let mut a = Announcer::default();
        let u = Units::metric();
        let mut s = snap();
        assert_eq!(
            a.update(&s, &u),
            vec!["Connected, Stabilize mode".to_owned()]
        );
        assert!(a.update(&s, &u).is_empty());
        s.vehicle.mode = "Loiter".into();
        s.vehicle.armed = true;
        assert_eq!(
            a.update(&s, &u),
            vec!["Mode Loiter".to_owned(), "Armed".to_owned()]
        );
        s.vehicle.battery.remaining_pct = Some(18);
        let said = a.update(&s, &u);
        assert!(said[0].starts_with("Low battery 18"));
        assert!(a.update(&s, &u).is_empty());
        s.gnss.gnss_level = Grade::Bad;
        assert_eq!(a.update(&s, &u), vec!["GPS lost".to_owned()]);
        s.gnss.gnss_level = Grade::Good;
        assert_eq!(a.update(&s, &u), vec!["GPS recovered".to_owned()]);
        s.alerts.push(Alert {
            id: 7,
            time_s: 0.0,
            level: AlertLevel::Critical,
            source: "GPS".into(),
            text: "GPS jamming detected".into(),
            acknowledged: false,
        });
        assert_eq!(a.update(&s, &u), vec!["GPS jamming detected".to_owned()]);
        s.adsb.push(AdsbTarget {
            icao: 1,
            callsign: "ABC".into(),
            alt_m: 30.48,
            threat: ThreatLevel::High,
            ..Default::default()
        });
        assert_eq!(
            a.update(&s, &Units::imperial()),
            vec!["Traffic, ABC, 100 ft above".to_owned()]
        );
        assert!(a.update(&s, &u).is_empty());
        s.vehicle.alt_rel = 60.0;
        s.time_s = 100.0;
        assert_eq!(a.update(&s, &u), vec!["Altitude 60 m".to_owned()]);
        s.vehicle.connected = false;
        assert!(a.update(&s, &u).is_empty());
        NoSpeech.say("nothing");
    }
}
