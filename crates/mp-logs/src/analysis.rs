//! Automatic log analysis, mirroring Mission Planner's LogAnalyzer tests (thresholds taken from it where it
//! has them): vibration, compass offsets / interference, GPS quality and glitches, EKF variances, power
//! (VCC, battery, brownout), motor saturation / balance, parameters, errors/failsafes, CPU performance.

use crate::data::{LogData, LogKind, VehicleKind};
use crate::events::{EventKind, err_code_text, err_subsystem_name, events};

/// Result category.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Status {
    /// Not enough data to run the test.
    NotApplicable,
    Good,
    Warn,
    Fail,
}

/// One test's outcome.
#[derive(Debug, Clone, PartialEq)]
pub struct TestResult {
    pub name: &'static str,
    pub status: Status,
    pub message: String,
}

impl TestResult {
    fn new(name: &'static str, status: Status, message: impl Into<String>) -> Self {
        Self {
            name,
            status,
            message: message.into(),
        }
    }
    fn na(name: &'static str, why: &str) -> Self {
        Self::new(name, Status::NotApplicable, why)
    }
}

/// All results.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct AnalysisReport {
    pub results: Vec<TestResult>,
    pub vehicle: VehicleKind,
    pub duration_s: f64,
}

impl AnalysisReport {
    /// Worst status over all tests.
    pub fn overall(&self) -> Status {
        self.results
            .iter()
            .map(|r| r.status)
            .max()
            .unwrap_or(Status::NotApplicable)
    }
    /// Result of a named test.
    pub fn get(&self, name: &str) -> Option<&TestResult> {
        self.results.iter().find(|r| r.name == name)
    }
    /// Plain-text report like LogAnalyzer's console output.
    pub fn to_text(&self) -> String {
        let mut s = format!(
            "Vehicle: {:?}\nDuration: {:.1} s\n",
            self.vehicle, self.duration_s
        );
        for r in &self.results {
            let tag = match r.status {
                Status::NotApplicable => "N/A ",
                Status::Good => "GOOD",
                Status::Warn => "WARN",
                Status::Fail => "FAIL",
            };
            s.push_str(&format!("{:<20} {tag}  {}\n", r.name, r.message));
        }
        s
    }
}

fn finite(v: &[f64]) -> impl Iterator<Item = f64> + '_ {
    v.iter().copied().filter(|x| x.is_finite())
}
fn max_of(v: &[f64]) -> Option<f64> {
    finite(v).reduce(f64::max)
}
fn min_of(v: &[f64]) -> Option<f64> {
    finite(v).reduce(f64::min)
}

/// Run every test.
pub fn analyze(d: &LogData) -> AnalysisReport {
    let duration_s = d
        .time_range_us()
        .map(|(a, b)| (b - a) as f64 / 1e6)
        .unwrap_or(0.0);
    let results = vec![
        check_empty(d),
        check_vibration(d),
        check_compass(d),
        check_gps(d),
        check_ekf(d),
        check_vcc(d),
        check_battery(d),
        check_brownout(d),
        check_motors(d),
        check_params(d),
        check_events(d),
        check_performance(d),
    ];
    AnalysisReport {
        results,
        vehicle: d.vehicle,
        duration_s,
    }
}

/// Log contains flight data.
pub fn check_empty(d: &LogData) -> TestResult {
    let n = d.stats.messages;
    if n == 0 {
        return TestResult::new("Empty", Status::Fail, "log contains no messages");
    }
    let has_flight = [
        "ATT",
        "GPS",
        "IMU",
        "CTUN",
        "ATTITUDE",
        "GLOBAL_POSITION_INT",
    ]
    .iter()
    .any(|m| d.count(m) > 0);
    if has_flight {
        TestResult::new("Empty", Status::Good, format!("{n} messages"))
    } else {
        TestResult::new(
            "Empty",
            Status::Warn,
            format!("{n} messages but no attitude/GPS/IMU data"),
        )
    }
}

/// VIBE levels (m/s²): >30 warn, >60 fail; increasing clip counters warn.
pub fn check_vibration(d: &LogData) -> TestResult {
    const N: &str = "Vibration";
    let Some(t) = d.table("VIBE") else {
        return match d.table("VIBRATION") {
            Some(t) => vib_from(
                t.num("vibration_x"),
                t.num("vibration_y"),
                t.num("vibration_z"),
                [
                    t.num("clipping_0"),
                    t.num("clipping_1"),
                    t.num("clipping_2"),
                ],
            ),
            None => TestResult::na(N, "no VIBE data"),
        };
    };
    vib_from(
        t.num("VibeX"),
        t.num("VibeY"),
        t.num("VibeZ"),
        [t.num("Clip0"), t.num("Clip1"), t.num("Clip2")],
    )
}

fn vib_from(
    x: Option<&[f64]>,
    y: Option<&[f64]>,
    z: Option<&[f64]>,
    clips: [Option<&[f64]>; 3],
) -> TestResult {
    const N: &str = "Vibration";
    let mx = [x, y, z].map(|c| c.and_then(max_of).unwrap_or(0.0));
    let worst = mx.iter().copied().fold(0.0, f64::max);
    let clip: f64 = clips
        .iter()
        .filter_map(|c| c.and_then(|v| Some(max_of(v)? - min_of(v)?)))
        .sum();
    let msg = format!(
        "max X {:.1} Y {:.1} Z {:.1} m/s², clipping events {clip:.0}",
        mx[0], mx[1], mx[2]
    );
    let status = if worst > 60.0 {
        Status::Fail
    } else if worst > 30.0 || clip > 0.0 {
        Status::Warn
    } else {
        Status::Good
    };
    TestResult::new(N, status, msg)
}

/// Compass offsets (>300 warn, >500 fail) and field-length variation (interference: >25% warn, >35% fail).
pub fn check_compass(d: &LogData) -> TestResult {
    const N: &str = "Compass";
    let mut status = Status::NotApplicable;
    let mut msgs = Vec::new();
    let mut bump = |s: Status, m: String, status: &mut Status| {
        *status = (*status).max(s);
        msgs.push(m);
    };
    let p = |k: &str| d.params.get(k).copied();
    if let (Some(x), Some(y), Some(z)) =
        (p("COMPASS_OFS_X"), p("COMPASS_OFS_Y"), p("COMPASS_OFS_Z"))
    {
        let l = (x * x + y * y + z * z).sqrt();
        let s = if l > 500.0 {
            Status::Fail
        } else if l > 300.0 {
            Status::Warn
        } else {
            Status::Good
        };
        bump(s, format!("offset params length {l:.0}"), &mut status);
    }
    if let Some(t) = d.table("MAG") {
        if let (Some(ox), Some(oy), Some(oz)) = (t.num("OfsX"), t.num("OfsY"), t.num("OfsZ")) {
            let l = ox
                .iter()
                .zip(oy)
                .zip(oz)
                .map(|((a, b), c)| (a * a + b * b + c * c).sqrt())
                .filter(|v| v.is_finite())
                .fold(0.0, f64::max);
            let s = if l > 500.0 {
                Status::Fail
            } else if l > 300.0 {
                Status::Warn
            } else {
                Status::Good
            };
            bump(s, format!("logged offsets max {l:.0}"), &mut status);
        }
        if let (Some(x), Some(y), Some(z)) = (t.num("MagX"), t.num("MagY"), t.num("MagZ")) {
            let field: Vec<f64> = x
                .iter()
                .zip(y)
                .zip(z)
                .map(|((a, b), c)| (a * a + b * b + c * c).sqrt())
                .filter(|v| v.is_finite())
                .collect();
            if let (Some(lo), Some(hi)) = (min_of(&field), max_of(&field)) {
                if lo > 0.0 {
                    let pct = (hi - lo) / lo;
                    let s = if pct > 0.35 {
                        Status::Fail
                    } else if pct > 0.25 {
                        Status::Warn
                    } else {
                        Status::Good
                    };
                    bump(
                        s,
                        format!(
                            "field length {lo:.0}..{hi:.0} ({:.0}% variation)",
                            pct * 100.0
                        ),
                        &mut status,
                    );
                    if lo < 120.0 || hi > 550.0 {
                        bump(
                            Status::Warn,
                            "field length outside recommended 120..550".into(),
                            &mut status,
                        );
                    }
                }
            }
        }
    }
    if status == Status::NotApplicable {
        return TestResult::na(N, "no compass data");
    }
    TestResult::new(N, status, msgs.join("; "))
}

/// Satellites (<6 warn, <5 fail), HDOP (>3 warn, >10 fail) after first 3D fix, and GPS glitch errors.
pub fn check_gps(d: &LogData) -> TestResult {
    const N: &str = "GPS";
    let (sats, hdop, status_col) = match d.kind {
        LogKind::Tlog => {
            let Some(t) = d.table("GPS_RAW_INT") else {
                return TestResult::na(N, "no GPS data");
            };
            let eph: Option<Vec<f64>> = t.num("eph").map(|e| e.iter().map(|v| v / 100.0).collect());
            (t.num("satellites_visible").map(<[f64]>::to_vec), eph, None)
        }
        _ => {
            let Some(t) = d.table("GPS") else {
                return TestResult::na(N, "no GPS data");
            };
            let inst = d.instances("GPS").first().copied();
            let pick = |f: &str| d.series_instance("GPS", inst, f).map(|s| s.v);
            let _ = t;
            (pick("NSats"), pick("HDop"), pick("Status"))
        }
    };
    // only judge rows after a 3D fix (Status >= 3) when status is known
    let mask: Vec<bool> = match &status_col {
        Some(st) => {
            let first = st.iter().position(|s| *s >= 3.0);
            (0..st.len())
                .map(|i| first.is_some_and(|f| i >= f))
                .collect()
        }
        None => vec![
            true;
            sats.as_ref()
                .map(Vec::len)
                .unwrap_or(0)
                .max(hdop.as_ref().map(Vec::len).unwrap_or(0))
        ],
    };
    let sel = |v: &Option<Vec<f64>>| -> Vec<f64> {
        v.as_ref()
            .map(|v| {
                v.iter()
                    .zip(mask.iter())
                    .filter(|(_, m)| **m)
                    .map(|(x, _)| *x)
                    .collect()
            })
            .unwrap_or_default()
    };
    let (s, h) = (sel(&sats), sel(&hdop));
    let mut status = Status::Good;
    let mut msgs = Vec::new();
    if let Some(min_s) = min_of(&s) {
        status = status.max(if min_s < 5.0 {
            Status::Fail
        } else if min_s < 6.0 {
            Status::Warn
        } else {
            Status::Good
        });
        msgs.push(format!("min satellites {min_s:.0}"));
    }
    if let Some(max_h) = max_of(&h) {
        status = status.max(if max_h > 10.0 {
            Status::Fail
        } else if max_h > 3.0 {
            Status::Warn
        } else {
            Status::Good
        });
        msgs.push(format!("max HDop {max_h:.2}"));
    }
    if s.is_empty() && h.is_empty() {
        return TestResult::new(N, Status::Warn, "no 3D fix in log");
    }
    let glitches = events(d)
        .iter()
        .filter(|e| e.kind == EventKind::Error && e.code == Some(11) && e.text.ends_with("glitch"))
        .count();
    if glitches > 0 {
        status = Status::Fail;
        msgs.push(format!("{glitches} GPS glitch error(s)"));
    }
    TestResult::new(N, status, msgs.join(", "))
}

/// EKF innovation test ratios (XKF4/NKF4 SV, SP, SH, SM, SVT): >0.5 warn, >1.0 fail.
pub fn check_ekf(d: &LogData) -> TestResult {
    const N: &str = "EKF";
    let (msg, fields): (&str, &[&str]) = if d.count("XKF4") > 0 {
        ("XKF4", &["SV", "SP", "SH", "SM", "SVT"])
    } else if d.count("NKF4") > 0 {
        ("NKF4", &["SV", "SP", "SH", "SMX", "SVT"])
    } else if d.count("EKF_STATUS_REPORT") > 0 {
        (
            "EKF_STATUS_REPORT",
            &[
                "velocity_variance",
                "pos_horiz_variance",
                "pos_vert_variance",
                "compass_variance",
                "terrain_alt_variance",
            ],
        )
    } else {
        return TestResult::na(N, "no EKF variance data");
    };
    let mut worst = (0.0f64, "");
    let Some(t) = d.table(msg) else {
        return TestResult::na(N, "no EKF variance data");
    };
    for f in fields {
        if let Some(m) = t.num(f).and_then(max_of) {
            if m > worst.0 {
                worst = (m, f);
            }
        }
    }
    let errs = events(d)
        .iter()
        .filter(|e| {
            e.kind == EventKind::Error && e.code == Some(16) && !e.text.ends_with("resolved")
        })
        .count();
    let mut status = if worst.0 > 1.0 {
        Status::Fail
    } else if worst.0 > 0.5 {
        Status::Warn
    } else {
        Status::Good
    };
    let mut msg_s = format!("max variance {:.2} ({}.{})", worst.0, msg, worst.1);
    if errs > 0 {
        status = Status::Fail;
        msg_s.push_str(&format!(", {errs} EKF check error(s)"));
    }
    TestResult::new(N, status, msg_s)
}

/// Board voltage: min < 4.6 V fail, max-min > 0.3 V warn.
pub fn check_vcc(d: &LogData) -> TestResult {
    const N: &str = "VCC";
    let vcc: Option<Vec<f64>> = match d.kind {
        LogKind::Tlog => d
            .table("POWER_STATUS")
            .and_then(|t| t.num("Vcc"))
            .map(|v| v.iter().map(|x| x / 1000.0).collect()),
        _ => d.table("POWR").and_then(|t| t.num("Vcc")).map(|v| {
            let mv = max_of(v).is_some_and(|m| m > 100.0);
            v.iter().map(|x| if mv { x / 1000.0 } else { *x }).collect()
        }),
    };
    let Some(v) = vcc else {
        return TestResult::na(N, "no board voltage data");
    };
    let (Some(lo), Some(hi)) = (min_of(&v), max_of(&v)) else {
        return TestResult::na(N, "no board voltage data");
    };
    let status = if lo < 4.6 {
        Status::Fail
    } else if hi - lo > 0.3 {
        Status::Warn
    } else {
        Status::Good
    };
    TestResult::new(N, status, format!("Vcc {lo:.2}..{hi:.2} V"))
}

/// Battery: failsafe errors fail; sag below BATT_LOW_VOLT (if set) warns.
pub fn check_battery(d: &LogData) -> TestResult {
    const N: &str = "Battery";
    let volts = match d.kind {
        LogKind::Tlog => d
            .table("SYS_STATUS")
            .and_then(|t| t.num("voltage_battery"))
            .map(|v| v.iter().map(|x| x / 1000.0).collect::<Vec<_>>()),
        _ => d
            .table("BAT")
            .or_else(|| d.table("CURR"))
            .and_then(|t| t.num("Volt"))
            .map(<[f64]>::to_vec),
    };
    let fs = events(d)
        .iter()
        .filter(|e| {
            e.kind == EventKind::Error && e.code == Some(6) && !e.text.ends_with("resolved")
        })
        .count();
    let Some(v) = volts else {
        return if fs > 0 {
            TestResult::new(N, Status::Fail, format!("{fs} battery failsafe(s)"))
        } else {
            TestResult::na(N, "no battery data")
        };
    };
    let v: Vec<f64> = v.into_iter().filter(|x| *x > 0.5).collect();
    let (Some(lo), Some(hi)) = (min_of(&v), max_of(&v)) else {
        return TestResult::na(N, "no battery voltage");
    };
    let mut status = Status::Good;
    let mut msg = format!("battery {lo:.2}..{hi:.2} V");
    if let Some(low) = d.params.get("BATT_LOW_VOLT").filter(|x| **x > 0.0) {
        if lo < *low {
            status = Status::Warn;
            msg.push_str(&format!(", below BATT_LOW_VOLT {low:.2}"));
        }
    }
    if fs > 0 {
        status = Status::Fail;
        msg.push_str(&format!(", {fs} battery failsafe(s)"));
    }
    TestResult::new(N, status, msg)
}

/// Log ends while armed and more than 3 m up → probable brownout / crash.
pub fn check_brownout(d: &LogData) -> TestResult {
    const N: &str = "Brownout";
    let ev = events(d);
    let armed = ev
        .iter()
        .rfind(|e| matches!(e.kind, EventKind::Armed | EventKind::Disarmed))
        .map(|e| e.kind == EventKind::Armed);
    let Some(armed) = armed else {
        return TestResult::na(N, "no arm/disarm events");
    };
    let alt = d
        .table("CTUN")
        .and_then(|t| t.num("BAlt").or_else(|| t.num("BarAlt")))
        .and_then(|v| v.iter().rev().copied().find(|x| x.is_finite()));
    let alt = alt.or_else(|| {
        d.table("GLOBAL_POSITION_INT")
            .and_then(|t| t.num("relative_alt"))
            .and_then(|v| v.iter().rev().copied().find(|x| x.is_finite()))
            .map(|mm| mm / 1000.0)
    });
    let Some(alt) = alt else {
        return TestResult::na(N, "no altitude data");
    };
    if armed && alt > 3.0 {
        TestResult::new(
            N,
            Status::Fail,
            format!("log ends while armed at {alt:.1} m — truncated log / brownout?"),
        )
    } else {
        TestResult::new(
            N,
            Status::Good,
            format!("final altitude {alt:.1} m, armed: {armed}"),
        )
    }
}

/// Copter motor outputs: time at PWM max (>5% warn, >20% fail) and imbalance while hovering (>75 warn, >150 fail).
pub fn check_motors(d: &LogData) -> TestResult {
    const N: &str = "Motors";
    if !matches!(d.vehicle, VehicleKind::Copter | VehicleKind::Unknown) {
        return TestResult::na(N, "not a multicopter");
    }
    let (msg, pre) = if d.count("RCOU") > 0 {
        ("RCOU", "C")
    } else if d.count("SERVO_OUTPUT_RAW") > 0 {
        ("SERVO_OUTPUT_RAW", "servo")
    } else {
        return TestResult::na(N, "no motor output data");
    };
    let Some(t) = d.table(msg) else {
        return TestResult::na(N, "no motor output data");
    };
    let frame_motors = match d.params.get("FRAME_CLASS").map(|v| *v as i64) {
        Some(1) => 4,
        Some(2) => 6,
        Some(3) | Some(4) => 8,
        Some(7) => 3,
        _ => 4,
    };
    let chans: Vec<&[f64]> = (1..=frame_motors)
        .filter_map(|i| {
            if msg == "RCOU" {
                t.num(&format!("{pre}{i}"))
            } else {
                t.num(&format!("servo{i}_raw"))
            }
        })
        .collect();
    if chans.len() < 2 {
        return TestResult::na(N, "fewer than 2 motor channels");
    }
    let pwm_max = d
        .params
        .get("MOT_PWM_MAX")
        .copied()
        .filter(|v| *v > 1000.0)
        .unwrap_or(2000.0);
    let pwm_min = d
        .params
        .get("MOT_PWM_MIN")
        .copied()
        .filter(|v| *v > 800.0)
        .unwrap_or(1000.0);
    let sat_level = pwm_max - 0.03 * (pwm_max - pwm_min);
    let rows = chans.iter().map(|c| c.len()).min().unwrap_or(0);
    let (mut active, mut saturated) = (0usize, 0usize);
    let mut sums = vec![0.0; chans.len()];
    let mut hover_rows = 0usize;
    for r in 0..rows {
        let vals: Vec<f64> = chans
            .iter()
            .map(|c| c.get(r).copied().unwrap_or(0.0))
            .collect();
        let avg = vals.iter().sum::<f64>() / vals.len() as f64;
        if avg < pwm_min + 0.1 * (pwm_max - pwm_min) {
            continue; // disarmed / idle
        }
        active += 1;
        if vals.iter().any(|v| *v >= sat_level) {
            saturated += 1;
        }
        if avg > pwm_min + 0.3 * (pwm_max - pwm_min) {
            hover_rows += 1;
            for (s, v) in sums.iter_mut().zip(vals.iter()) {
                *s += v;
            }
        }
    }
    if active == 0 {
        return TestResult::na(N, "motors never active");
    }
    let sat_pct = saturated as f64 * 100.0 / active as f64;
    let mut status = if sat_pct > 20.0 {
        Status::Fail
    } else if sat_pct > 5.0 {
        Status::Warn
    } else {
        Status::Good
    };
    let mut msg_s = format!("{sat_pct:.1}% of flight with a motor at max");
    if hover_rows > 0 {
        let avgs: Vec<f64> = sums.iter().map(|s| s / hover_rows as f64).collect();
        let spread = max_of(&avgs).unwrap_or(0.0) - min_of(&avgs).unwrap_or(0.0);
        status = status.max(if spread > 150.0 {
            Status::Fail
        } else if spread > 75.0 {
            Status::Warn
        } else {
            Status::Good
        });
        msg_s.push_str(&format!(", motor imbalance {spread:.0} µs"));
    }
    TestResult::new(N, status, msg_s)
}

/// Obviously bad parameters (NaN, disabled safety features).
pub fn check_params(d: &LogData) -> TestResult {
    const N: &str = "Parameters";
    if d.params.is_empty() {
        return TestResult::na(N, "no parameters in log");
    }
    let mut status = Status::Good;
    let mut msgs = Vec::new();
    for (k, v) in &d.params {
        if !v.is_finite() {
            status = Status::Fail;
            msgs.push(format!("{k} is NaN/inf"));
        }
    }
    let p = |k: &str| d.params.get(k).copied();
    if p("ARMING_CHECK") == Some(0.0) {
        status = status.max(Status::Warn);
        msgs.push("ARMING_CHECK disabled".into());
    }
    if matches!(d.vehicle, VehicleKind::Copter) {
        if p("MAG_ENABLE").or(p("COMPASS_ENABLE")) == Some(0.0) {
            status = Status::Fail;
            msgs.push("compass disabled".into());
        }
        if p("FS_THR_ENABLE") == Some(0.0) {
            status = status.max(Status::Warn);
            msgs.push("radio failsafe disabled (FS_THR_ENABLE=0)".into());
        }
        if let Some(v) = p("THR_MIN").filter(|v| *v >= 200.0) {
            status = Status::Fail;
            msgs.push(format!("THR_MIN {v} should be < 200"));
        }
    }
    if p("BATT_MONITOR") == Some(0.0) {
        msgs.push("no battery monitor configured".into());
    }
    if msgs.is_empty() {
        msgs.push(format!("{} parameters OK", d.params.len()));
    }
    TestResult::new(N, status, msgs.join("; "))
}

/// Errors and failsafes reported by the autopilot (crash → fail).
pub fn check_events(d: &LogData) -> TestResult {
    const N: &str = "Events";
    let errs: Vec<_> = events(d)
        .into_iter()
        .filter(|e| e.kind == EventKind::Error && !e.text.ends_with("resolved"))
        .collect();
    if errs.is_empty() {
        return TestResult::new(N, Status::Good, "no errors");
    }
    let crash = errs.iter().any(|e| e.code == Some(12));
    let mut kinds: Vec<String> = errs.iter().map(|e| e.text.clone()).collect();
    kinds.sort();
    kinds.dedup();
    TestResult::new(
        N,
        if crash { Status::Fail } else { Status::Warn },
        format!("{} error(s): {}", errs.len(), kinds.join(", ")),
    )
}

/// Main loop overruns (PM.NLon / PM.NLoop): >6% warn, >10% fail.
pub fn check_performance(d: &LogData) -> TestResult {
    const N: &str = "Performance";
    let Some(t) = d.table("PM") else {
        return TestResult::na(N, "no PM data");
    };
    let (Some(lon), Some(nl)) = (t.num("NLon"), t.num("NLoop")) else {
        return TestResult::na(N, "no loop counts");
    };
    let worst = lon
        .iter()
        .zip(nl)
        .filter(|(_, n)| **n > 0.0)
        .map(|(a, n)| a * 100.0 / n)
        .filter(|v| v.is_finite())
        .fold(0.0, f64::max);
    let status = if worst > 10.0 {
        Status::Fail
    } else if worst > 6.0 {
        Status::Warn
    } else {
        Status::Good
    };
    TestResult::new(N, status, format!("worst {worst:.1}% slow loops"))
}

/// Human readable text for an ERR (re-exported convenience).
pub fn describe_error(subsys: u32, code: u32) -> String {
    format!(
        "{}: {}",
        err_subsystem_name(subsys),
        err_code_text(subsys, code)
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::data::{LogFormat, LogKind, Value};

    type Table<'a> = (&'a str, &'a [&'a str], Vec<Vec<f64>>);

    fn log(tables: &[Table]) -> LogData {
        let mut d = LogData::new(LogKind::DataFlashBin);
        for (name, cols, rows) in tables {
            d.add_format(LogFormat {
                name: name.to_string(),
                columns: cols.iter().map(|s| s.to_string()).collect(),
                format: "Q".into(),
                ..Default::default()
            });
            for (i, r) in rows.iter().enumerate() {
                d.push(
                    name,
                    Some(i as u64 * 100_000),
                    r.iter().map(|v| Value::Num(*v)).collect(),
                );
            }
        }
        d.finalize();
        d
    }

    #[test]
    fn empty_log() {
        let d = LogData::new(LogKind::DataFlashBin);
        let r = analyze(&d);
        assert_eq!(r.get("Empty").unwrap().status, Status::Fail);
        assert_eq!(r.overall(), Status::Fail);
        assert!(r.to_text().contains("FAIL"));
        assert_eq!(r.results.len(), 12);
    }

    #[test]
    fn vibration_levels() {
        let good = log(&[(
            "VIBE",
            &[
                "TimeUS", "VibeX", "VibeY", "VibeZ", "Clip0", "Clip1", "Clip2",
            ],
            vec![vec![0.0, 5.0, 6.0, 10.0, 0.0, 0.0, 0.0]; 3],
        )]);
        assert_eq!(check_vibration(&good).status, Status::Good);
        let bad = log(&[(
            "VIBE",
            &[
                "TimeUS", "VibeX", "VibeY", "VibeZ", "Clip0", "Clip1", "Clip2",
            ],
            vec![vec![0.0, 5.0, 6.0, 70.0, 0.0, 0.0, 0.0]],
        )]);
        assert_eq!(check_vibration(&bad).status, Status::Fail);
        let clip = log(&[(
            "VIBE",
            &[
                "TimeUS", "VibeX", "VibeY", "VibeZ", "Clip0", "Clip1", "Clip2",
            ],
            vec![
                vec![0.0, 5.0, 6.0, 7.0, 0.0, 0.0, 0.0],
                vec![0.0, 5.0, 6.0, 7.0, 3.0, 0.0, 0.0],
            ],
        )]);
        assert_eq!(check_vibration(&clip).status, Status::Warn);
        assert_eq!(
            check_vibration(&LogData::default()).status,
            Status::NotApplicable
        );
    }

    #[test]
    fn compass_offsets_and_interference() {
        let mut d = log(&[(
            "MAG",
            &["TimeUS", "MagX", "MagY", "MagZ", "OfsX", "OfsY", "OfsZ"],
            vec![
                vec![0.0, 200.0, 0.0, 300.0, 10.0, 10.0, 10.0],
                vec![0.0, 400.0, 0.0, 300.0, 10.0, 10.0, 10.0],
            ],
        )]);
        let r = check_compass(&d);
        assert_eq!(r.status, Status::Fail, "{}", r.message); // 360 -> 500 = 39% variation
        d.params.insert("COMPASS_OFS_X".into(), 400.0);
        d.params.insert("COMPASS_OFS_Y".into(), 0.0);
        d.params.insert("COMPASS_OFS_Z".into(), 0.0);
        assert!(
            check_compass(&d)
                .message
                .contains("offset params length 400")
        );
        assert_eq!(
            check_compass(&LogData::default()).status,
            Status::NotApplicable
        );
    }

    #[test]
    fn gps_quality() {
        let d = log(&[(
            "GPS",
            &["TimeUS", "Status", "NSats", "HDop"],
            vec![
                vec![0.0, 1.0, 3.0, 99.0],
                vec![0.0, 3.0, 12.0, 0.8],
                vec![0.0, 3.0, 11.0, 0.9],
            ],
        )]);
        assert_eq!(check_gps(&d).status, Status::Good, "pre-fix rows ignored");
        let d = log(&[(
            "GPS",
            &["TimeUS", "Status", "NSats", "HDop"],
            vec![vec![0.0, 3.0, 5.0, 4.0]],
        )]);
        assert_eq!(check_gps(&d).status, Status::Warn);
        let d = log(&[
            (
                "GPS",
                &["TimeUS", "Status", "NSats", "HDop"],
                vec![vec![0.0, 3.0, 12.0, 0.8]],
            ),
            (
                "ERR",
                &["TimeUS", "Subsys", "ECode"],
                vec![vec![0.0, 11.0, 2.0]],
            ),
        ]);
        assert_eq!(check_gps(&d).status, Status::Fail);
        let d = log(&[(
            "GPS",
            &["TimeUS", "Status", "NSats", "HDop"],
            vec![vec![0.0, 1.0, 3.0, 9.0]],
        )]);
        assert_eq!(check_gps(&d).status, Status::Warn);
    }

    #[test]
    fn ekf_vcc_battery_perf() {
        let d = log(&[
            (
                "XKF4",
                &["TimeUS", "SV", "SP", "SH", "SM", "SVT"],
                vec![vec![0.0, 0.1, 0.7, 0.1, 0.1, 0.1]],
            ),
            (
                "POWR",
                &["TimeUS", "Vcc"],
                vec![vec![0.0, 5.0], vec![0.0, 5.4]],
            ),
            (
                "BAT",
                &["TimeUS", "Volt"],
                vec![vec![0.0, 12.6], vec![0.0, 10.2]],
            ),
            (
                "PM",
                &["TimeUS", "NLon", "NLoop"],
                vec![vec![0.0, 50.0, 400.0]],
            ),
        ]);
        assert_eq!(check_ekf(&d).status, Status::Warn);
        assert_eq!(check_vcc(&d).status, Status::Warn);
        assert_eq!(check_battery(&d).status, Status::Good);
        assert_eq!(check_performance(&d).status, Status::Fail);
        let mut d2 = d.clone();
        d2.params.insert("BATT_LOW_VOLT".into(), 10.5);
        assert_eq!(check_battery(&d2).status, Status::Warn);
        let mv = log(&[("POWR", &["TimeUS", "Vcc"], vec![vec![0.0, 4500.0]])]);
        assert_eq!(check_vcc(&mv).status, Status::Fail);
        assert_eq!(check_ekf(&LogData::default()).status, Status::NotApplicable);
    }

    #[test]
    fn brownout_motors_params_events() {
        let d = log(&[
            ("EV", &["TimeUS", "Id"], vec![vec![0.0, 10.0]]),
            (
                "CTUN",
                &["TimeUS", "BAlt"],
                vec![vec![0.0, 0.0], vec![0.0, 25.0]],
            ),
            (
                "RCOU",
                &["TimeUS", "C1", "C2", "C3", "C4"],
                vec![
                    vec![0.0, 1500.0, 1500.0, 1700.0, 1300.0],
                    vec![0.0, 1990.0, 1500.0, 1500.0, 1500.0],
                ],
            ),
            (
                "ERR",
                &["TimeUS", "Subsys", "ECode"],
                vec![vec![0.0, 12.0, 1.0]],
            ),
        ]);
        assert_eq!(check_brownout(&d).status, Status::Fail);
        let m = check_motors(&d);
        assert_eq!(m.status, Status::Fail, "{}", m.message);
        assert_eq!(check_events(&d).status, Status::Fail);
        let mut d = d;
        d.params.insert("ARMING_CHECK".into(), 0.0);
        d.params.insert("BAD".into(), f64::NAN);
        assert_eq!(check_params(&d).status, Status::Fail);
        d.params.remove("BAD");
        assert_eq!(check_params(&d).status, Status::Warn);
        assert_eq!(
            check_params(&LogData::default()).status,
            Status::NotApplicable
        );
        assert_eq!(check_events(&LogData::default()).status, Status::Good);
        assert_eq!(describe_error(11, 2), "GPS: glitch");
    }

    #[test]
    fn tlog_analysis_runs() {
        let d = crate::tlog::parse_tlog(&crate::tlog::tests::build_tlog());
        let r = analyze(&d);
        assert_eq!(r.vehicle, VehicleKind::Copter);
        assert_eq!(r.get("Parameters").unwrap().status, Status::Good);
        assert_eq!(r.get("Brownout").unwrap().status, Status::Good);
    }
}
