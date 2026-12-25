//! CONFIG screen (Mission Planner "Config/Tuning"): full parameter list, tuning pages,
//! standard params, geofence, planner settings. Also the shared parameter widgets.

use super::common::{self, BAD, FilePurpose, FileResult, MP_GREEN, MUTED, OK, Toasts, WARN};
use crate::app::MpApp;
use crate::backend::{Command, ParamEntry, ParamSet, VehicleType};
use crate::i18n::tr;
use crate::units::{DistanceUnit, Quantity, SpeedUnit, UnitSystem, Units};
use egui::{Color32, Rect, RichText, Ui, vec2};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConfigPage {
    FullList,
    BasicTuning,
    ExtendedTuning,
    PlaneTuning,
    QuadPlaneTuning,
    RoverTuning,
    HeliTuning,
    ServoOutput,
    Standard,
    Geofence,
    Planner,
}

impl ConfigPage {
    pub const ALL: [ConfigPage; 11] = [
        ConfigPage::FullList,
        ConfigPage::BasicTuning,
        ConfigPage::ExtendedTuning,
        ConfigPage::PlaneTuning,
        ConfigPage::QuadPlaneTuning,
        ConfigPage::RoverTuning,
        ConfigPage::HeliTuning,
        ConfigPage::ServoOutput,
        ConfigPage::Standard,
        ConfigPage::Geofence,
        ConfigPage::Planner,
    ];
    pub fn label(self) -> &'static str {
        match self {
            ConfigPage::FullList => tr("Full Parameter List"),
            ConfigPage::BasicTuning => tr("Basic Tuning"),
            ConfigPage::ExtendedTuning => tr("Extended Tuning"),
            ConfigPage::PlaneTuning => tr("Plane Tuning (TECS / L1)"),
            ConfigPage::QuadPlaneTuning => tr("QuadPlane VTOL Tuning"),
            ConfigPage::RoverTuning => tr("Rover Tuning"),
            ConfigPage::HeliTuning => tr("Heli Tuning"),
            ConfigPage::ServoOutput => tr("Servo Output"),
            ConfigPage::Standard => tr("Standard Params"),
            ConfigPage::Geofence => tr("GeoFence"),
            ConfigPage::Planner => tr("Planner"),
        }
    }
    /// Pages shown for a vehicle type, in order.
    pub fn pages_for(vt: VehicleType) -> Vec<ConfigPage> {
        use ConfigPage::*;
        let mut v = vec![FullList];
        match vt {
            VehicleType::Copter => v.extend([BasicTuning, ExtendedTuning]),
            VehicleType::Heli => v.extend([BasicTuning, HeliTuning, ExtendedTuning]),
            VehicleType::Plane => v.extend([PlaneTuning, ServoOutput]),
            VehicleType::QuadPlane => v.extend([PlaneTuning, QuadPlaneTuning, ServoOutput]),
            VehicleType::Rover => v.extend([RoverTuning, ServoOutput]),
            VehicleType::Sub => v.push(ExtendedTuning),
        }
        v.extend([Standard, Geofence, Planner]);
        v
    }
}

/// Parameter groups (title, names) for the grouped tuning pages.
pub fn tuning_groups(page: ConfigPage) -> Vec<(&'static str, Vec<&'static str>)> {
    match page {
        ConfigPage::ExtendedTuning => vec![
            (
                "Stabilize Roll / Pitch / Yaw (angle P)",
                vec!["ATC_ANG_RLL_P", "ATC_ANG_PIT_P", "ATC_ANG_YAW_P"],
            ),
            (
                "Rate Roll",
                vec![
                    "ATC_RAT_RLL_P",
                    "ATC_RAT_RLL_I",
                    "ATC_RAT_RLL_D",
                    "ATC_RAT_RLL_IMAX",
                    "ATC_RAT_RLL_FF",
                    "ATC_RAT_RLL_FLTD",
                    "ATC_RAT_RLL_FLTT",
                ],
            ),
            (
                "Rate Pitch",
                vec![
                    "ATC_RAT_PIT_P",
                    "ATC_RAT_PIT_I",
                    "ATC_RAT_PIT_D",
                    "ATC_RAT_PIT_IMAX",
                    "ATC_RAT_PIT_FF",
                    "ATC_RAT_PIT_FLTD",
                    "ATC_RAT_PIT_FLTT",
                ],
            ),
            (
                "Rate Yaw",
                vec![
                    "ATC_RAT_YAW_P",
                    "ATC_RAT_YAW_I",
                    "ATC_RAT_YAW_D",
                    "ATC_RAT_YAW_IMAX",
                    "ATC_RAT_YAW_FF",
                    "ATC_RAT_YAW_FLTE",
                ],
            ),
            (
                "Position XY / Velocity XY",
                vec!["PSC_POSXY_P", "PSC_VELXY_P", "PSC_VELXY_I", "PSC_VELXY_D"],
            ),
            (
                "Altitude hold / Throttle rate / accel",
                vec![
                    "PSC_POSZ_P",
                    "PSC_VELZ_P",
                    "PSC_ACCZ_P",
                    "PSC_ACCZ_I",
                    "PSC_ACCZ_D",
                ],
            ),
            (
                "WPNav",
                vec![
                    "WPNAV_SPEED",
                    "WPNAV_RADIUS",
                    "WPNAV_SPEED_UP",
                    "WPNAV_SPEED_DN",
                    "WPNAV_ACCEL",
                ],
            ),
            (
                "Loiter / Acceleration limits",
                vec![
                    "LOIT_SPEED",
                    "LOIT_ACC_MAX",
                    "ATC_ACCEL_R_MAX",
                    "ATC_ACCEL_P_MAX",
                    "ATC_ACCEL_Y_MAX",
                ],
            ),
        ],
        ConfigPage::PlaneTuning => vec![
            (
                "Roll rate",
                vec![
                    "RLL_RATE_P",
                    "RLL_RATE_I",
                    "RLL_RATE_D",
                    "RLL_RATE_FF",
                    "RLL_RATE_IMAX",
                    "RLL2SRV_TCONST",
                ],
            ),
            (
                "Pitch rate",
                vec![
                    "PTCH_RATE_P",
                    "PTCH_RATE_I",
                    "PTCH_RATE_D",
                    "PTCH_RATE_FF",
                    "PTCH_RATE_IMAX",
                    "PTCH2SRV_TCONST",
                ],
            ),
            (
                "Yaw / limits",
                vec![
                    "YAW2SRV_DAMP",
                    "LIM_ROLL_CD",
                    "LIM_PITCH_MAX",
                    "LIM_PITCH_MIN",
                ],
            ),
            (
                "TECS (energy / altitude)",
                vec![
                    "TECS_CLMB_MAX",
                    "TECS_SINK_MIN",
                    "TECS_SINK_MAX",
                    "TECS_TIME_CONST",
                    "TECS_THR_DAMP",
                    "TECS_INTEG_GAIN",
                    "TECS_PTCH_DAMP",
                    "TECS_SPDWEIGHT",
                    "TECS_PITCH_MAX",
                    "TECS_PITCH_MIN",
                ],
            ),
            (
                "L1 navigation",
                vec![
                    "NAVL1_PERIOD",
                    "NAVL1_DAMPING",
                    "NAVL1_XTRACK_I",
                    "WP_RADIUS",
                    "WP_LOITER_RAD",
                ],
            ),
            (
                "Airspeed & throttle",
                vec![
                    "ARSPD_FBW_MIN",
                    "ARSPD_FBW_MAX",
                    "TRIM_ARSPD_CM",
                    "TRIM_THROTTLE",
                    "THR_MIN",
                    "THR_MAX",
                ],
            ),
        ],
        ConfigPage::QuadPlaneTuning => vec![
            (
                "VTOL",
                vec![
                    "Q_ENABLE",
                    "Q_FRAME_CLASS",
                    "Q_FRAME_TYPE",
                    "Q_M_SPIN_MIN",
                    "Q_A_RAT_RLL_P",
                    "Q_A_RAT_PIT_P",
                ],
            ),
            (
                "Transition & assistance",
                vec!["Q_ASSIST_SPEED", "Q_TRANSITION_MS", "Q_RTL_MODE"],
            ),
        ],
        ConfigPage::RoverTuning => vec![
            (
                "Steering rate",
                vec![
                    "ATC_STR_RAT_P",
                    "ATC_STR_RAT_I",
                    "ATC_STR_RAT_D",
                    "ATC_STR_RAT_FF",
                    "ATC_STR_RAT_MAX",
                    "ATC_STR_ACC_MAX",
                ],
            ),
            (
                "Speed / throttle",
                vec![
                    "ATC_SPEED_P",
                    "ATC_SPEED_I",
                    "ATC_SPEED_D",
                    "ATC_ACCEL_MAX",
                    "CRUISE_SPEED",
                    "CRUISE_THROTTLE",
                    "MOT_THR_MIN",
                    "MOT_THR_MAX",
                    "MOT_SLEWRATE",
                ],
            ),
            (
                "Navigation",
                vec![
                    "WP_SPEED",
                    "WP_RADIUS",
                    "TURN_MAX_G",
                    "PIVOT_TURN_ANGLE",
                    "NAVL1_PERIOD",
                ],
            ),
        ],
        ConfigPage::HeliTuning => vec![
            (
                "Collective & swash",
                vec!["H_COL_MIN", "H_COL_MAX", "H_COL_HOVER", "H_CYC_MAX"],
            ),
            (
                "Rotor speed",
                vec![
                    "H_RSC_MODE",
                    "H_RSC_SETPOINT",
                    "H_RSC_RUNUP_TIME",
                    "H_RSC_RAMP_TIME",
                ],
            ),
            (
                "Rate Roll / Pitch",
                vec![
                    "ATC_RAT_RLL_P",
                    "ATC_RAT_RLL_I",
                    "ATC_RAT_RLL_D",
                    "ATC_RAT_RLL_FF",
                    "ATC_RAT_PIT_P",
                    "ATC_RAT_PIT_I",
                    "ATC_RAT_PIT_D",
                    "ATC_RAT_PIT_FF",
                ],
            ),
            (
                "Tail",
                vec![
                    "H_TAIL_TYPE",
                    "H_GYR_GAIN",
                    "ATC_RAT_YAW_P",
                    "ATC_RAT_YAW_I",
                ],
            ),
        ],
        _ => Vec::new(),
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct CompareRow {
    pub name: String,
    pub file: f64,
    pub current: Option<f64>,
    pub apply: bool,
}

pub struct ConfigState {
    pub page: ConfigPage,
    pub search: String,
    pub only_modified: bool,
    pub show_advanced: bool,
    /// Unwritten edits (name → value).
    pub edits: BTreeMap<String, f64>,
    /// Sent, waiting for PARAM_VALUE ack.
    pub writing: BTreeSet<String>,
    pub compare: Option<Vec<CompareRow>>,
    cache_key: Option<(u64, usize, String, bool, bool, usize)>,
    cache: Vec<usize>,
}

impl Default for ConfigState {
    fn default() -> Self {
        ConfigState {
            page: ConfigPage::FullList,
            search: String::new(),
            only_modified: false,
            show_advanced: true,
            edits: BTreeMap::new(),
            writing: BTreeSet::new(),
            compare: None,
            cache_key: None,
            cache: Vec::new(),
        }
    }
}

impl ConfigState {
    pub fn on_param_written(&mut self, name: &str, ok: bool, toasts: &mut Toasts) {
        let was_ours = self.writing.remove(name);
        if ok {
            self.edits.remove(name);
        } else if was_ours {
            toasts.error(format!("Vehicle rejected {name}"));
        } else {
            toasts.error(format!("Unknown parameter {name}"));
        }
    }

    /// Indices of entries to show, cached on (generation, len, search, flags, edit count).
    pub fn filtered(&mut self, params: &ParamSet) -> &[usize] {
        let key = (
            params.generation,
            params.entries.len(),
            self.search.clone(),
            self.only_modified,
            self.show_advanced,
            self.edits.len(),
        );
        if self.cache_key.as_ref() != Some(&key) {
            self.cache = filter_params(
                &params.entries,
                &self.search,
                self.only_modified,
                self.show_advanced,
                &self.edits,
            );
            self.cache_key = Some(key);
        }
        &self.cache
    }

    /// Queue every pending edit for writing; returns the commands.
    pub fn write_all(&mut self) -> Vec<Command> {
        let cmds: Vec<Command> = self
            .edits
            .iter()
            .map(|(n, v)| Command::SetParam {
                name: n.clone(),
                value: *v,
            })
            .collect();
        self.writing.extend(self.edits.keys().cloned());
        cmds
    }
}

/// Search matches name, display name or description (case-insensitive, all words must match).
pub fn filter_params(
    entries: &[ParamEntry],
    search: &str,
    only_modified: bool,
    show_advanced: bool,
    edits: &BTreeMap<String, f64>,
) -> Vec<usize> {
    let words: Vec<String> = search
        .split_whitespace()
        .map(|w| w.to_lowercase())
        .collect();
    entries
        .iter()
        .enumerate()
        .filter(|(_, e)| {
            if only_modified && !edits.contains_key(&e.name) {
                return false;
            }
            if !show_advanced && e.meta.user_level == "Advanced" {
                return false;
            }
            if words.is_empty() {
                return true;
            }
            let hay =
                format!("{} {} {}", e.name, e.meta.display_name, e.meta.description).to_lowercase();
            words.iter().all(|w| hay.contains(w))
        })
        .map(|(i, _)| i)
        .collect()
}

/// Mission Planner / MAVProxy param file: `NAME,VALUE` or `NAME VALUE` or tab separated;
/// `#` comments.
pub fn parse_param_file(text: &str) -> Result<Vec<(String, f64)>, String> {
    let mut out = Vec::new();
    for (n, line) in text.lines().enumerate() {
        let l = line.trim();
        if l.is_empty() || l.starts_with('#') {
            continue;
        }
        let mut it = l.split([',', ' ', '\t']).filter(|s| !s.is_empty());
        let (Some(name), Some(val)) = (it.next(), it.next()) else {
            return Err(format!("line {}: expected NAME,VALUE", n + 1));
        };
        let v: f64 = val
            .parse()
            .map_err(|e| format!("line {}: {name}: {e}", n + 1))?;
        if !name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_') || name.len() > 16 {
            return Err(format!("line {}: invalid parameter name {name}", n + 1));
        }
        out.push((name.to_owned(), v));
    }
    Ok(out)
}

pub fn write_param_file(entries: &[ParamEntry], edits: &BTreeMap<String, f64>) -> String {
    let mut s = String::from("#NOTE: saved by Mission Planner RS\n");
    for e in entries {
        let v = edits.get(&e.name).copied().unwrap_or(e.value);
        s.push_str(&format!("{},{}\n", e.name, fmt_value(v)));
    }
    s
}

pub fn fmt_value(v: f64) -> String {
    if v.fract() == 0.0 && v.abs() < 1e15 {
        format!("{v:.0}")
    } else {
        let s = format!("{v:.6}");
        s.trim_end_matches('0').trim_end_matches('.').to_owned()
    }
}

/// Compare a file against the current table.
pub fn compare(file: &[(String, f64)], params: &ParamSet) -> Vec<CompareRow> {
    file.iter()
        .filter_map(|(n, v)| {
            let cur = params.value(n);
            match cur {
                Some(c) if (c - v).abs() < 1e-6 => None,
                _ => Some(CompareRow {
                    name: n.clone(),
                    file: *v,
                    current: cur,
                    apply: cur.is_some(),
                }),
            }
        })
        .collect()
}

/// Labels of set bits.
pub fn bitmask_labels(value: f64, bits: &[(u32, String)]) -> Vec<String> {
    let v = value.max(0.0) as u64;
    bits.iter()
        .filter(|(b, _)| *b < 64 && v & (1u64 << b) != 0)
        .map(|(_, l)| l.clone())
        .collect()
}

pub fn on_file(app: &mut MpApp, r: FileResult) {
    let FileResult::Opened {
        purpose,
        path,
        bytes,
    } = r
    else {
        return;
    };
    let text = match bytes {
        Ok(b) => String::from_utf8_lossy(&b).into_owned(),
        Err(e) => return app.toasts.error(format!("{}: {e}", path.display())),
    };
    match parse_param_file(&text) {
        Ok(list) => match purpose {
            FilePurpose::LoadParams => {
                let mut n = 0;
                for (name, v) in list {
                    if app
                        .params
                        .get(&name)
                        .is_some_and(|e| (e.value - v).abs() > 1e-9)
                    {
                        app.config.edits.insert(name, v);
                        n += 1;
                    }
                }
                app.config.only_modified = n > 0;
                app.toasts.ok(format!(
                    "Loaded {}: {n} values differ — review and press Write Params",
                    path.display()
                ));
            }
            FilePurpose::CompareParams => {
                app.config.compare = Some(compare(&list, &app.params));
            }
            _ => {}
        },
        Err(e) => app.toasts.error(format!("{}: {e}", path.display())),
    }
}

/// Tooltip text describing a parameter's metadata.
pub fn meta_tooltip(e: &ParamEntry) -> String {
    let m = &e.meta;
    let mut s = format!("{}\n{}\n", e.name, m.display_name);
    if !m.description.is_empty() {
        s.push_str(&format!("\n{}\n", m.description));
    }
    if !m.units.is_empty() {
        s.push_str(&format!("\nUnits: {}", m.units));
    }
    if let Some((lo, hi)) = m.range {
        s.push_str(&format!("\nRange: {} .. {}", fmt_value(lo), fmt_value(hi)));
    }
    if let Some(i) = m.increment {
        s.push_str(&format!("\nIncrement: {}", fmt_value(i)));
    }
    if let Some(d) = m.default {
        s.push_str(&format!("\nDefault: {}", fmt_value(d)));
    }
    if !m.values.is_empty() {
        s.push_str("\nValues: ");
        s.push_str(
            &m.values
                .iter()
                .map(|(v, l)| format!("{}={l}", fmt_value(*v)))
                .collect::<Vec<_>>()
                .join(", "),
        );
    }
    if !m.bitmask.is_empty() {
        s.push_str("\nBitmask: ");
        s.push_str(
            &m.bitmask
                .iter()
                .map(|(b, l)| format!("{b}:{l}"))
                .collect::<Vec<_>>()
                .join(", "),
        );
    }
    if m.reboot_required {
        s.push_str("\n\n⚠ Reboot required after change");
    }
    s
}

/// The value editor for one parameter. `immediate` writes on commit (setup pages); otherwise the
/// change is buffered in `edits` until "Write Params".
pub fn param_widget(ui: &mut Ui, app: &mut MpApp, name: &str, immediate: bool) {
    let params = app.params.clone();
    let Some(e) = params.get(name) else {
        ui.label(RichText::new("n/a").color(MUTED))
            .on_hover_text(format!("{name} is not available on this vehicle"));
        return;
    };
    let cur = app.config.edits.get(name).copied().unwrap_or(e.value);
    let mut v = cur;
    let commit = if !e.meta.bitmask.is_empty() {
        let mut bits = v.max(0.0) as u64;
        let set = bitmask_labels(v, &e.meta.bitmask);
        let summary = if set.is_empty() {
            tr("none").to_owned()
        } else {
            set.join(", ")
        };
        ui.menu_button(format!("{} ▾", fmt_value(v)), |ui| {
            for (b, l) in &e.meta.bitmask {
                if *b >= 64 {
                    continue;
                }
                let mut on = bits & (1u64 << b) != 0;
                if ui.checkbox(&mut on, format!("{b}: {l}")).changed() {
                    if on {
                        bits |= 1u64 << b;
                    } else {
                        bits &= !(1u64 << b);
                    }
                }
            }
        })
        .response
        .on_hover_text(summary);
        v = bits as f64;
        v != cur
    } else if !e.meta.values.is_empty() {
        let label = e
            .meta
            .values
            .iter()
            .find(|(x, _)| (*x - v).abs() < 1e-6)
            .map(|(x, l)| format!("{}: {l}", fmt_value(*x)))
            .unwrap_or_else(|| fmt_value(v));
        egui::ComboBox::from_id_salt(("pv", name))
            .width(170.0)
            .selected_text(label)
            .show_ui(ui, |ui| {
                for (x, l) in &e.meta.values {
                    ui.selectable_value(&mut v, *x, format!("{}: {l}", fmt_value(*x)));
                }
            });
        v != cur
    } else {
        let speed = e
            .meta
            .increment
            .or(e.meta.range.map(|(a, b)| (b - a) / 200.0))
            .unwrap_or(0.01)
            .max(1e-4);
        let range = e.meta.range.map(|(lo, hi)| lo.min(v)..=hi.max(v));
        let mut dv = egui::DragValue::new(&mut v).speed(speed).max_decimals(6);
        if let Some(r) = range {
            dv = dv.range(r);
        }
        if !e.meta.units.is_empty() {
            dv = dv.suffix(format!(" {}", e.meta.units));
        }
        let r = ui.add_sized([170.0, 20.0], dv);
        if r.changed() {
            app.config.edits.insert(name.to_owned(), v);
        }
        (r.drag_stopped() || r.lost_focus()) && app.config.edits.contains_key(name)
    };
    if (v - e.value).abs() < 1e-12 {
        if !immediate || commit {
            app.config.edits.remove(name);
        }
        return;
    }
    if immediate {
        if commit {
            app.config.edits.insert(name.to_owned(), v);
            app.config.writing.insert(name.to_owned());
            app.send(Command::SetParam {
                name: name.to_owned(),
                value: v,
            });
        }
    } else {
        app.config.edits.insert(name.to_owned(), v);
    }
}

/// Label + widget + units row used by setup/config forms.
pub fn param_row(ui: &mut Ui, app: &mut MpApp, name: &str, immediate: bool) {
    let params = app.params.clone();
    let (label, tip) = match params.get(name) {
        Some(e) => (
            if e.meta.display_name.is_empty() {
                name.to_owned()
            } else {
                e.meta.display_name.clone()
            },
            meta_tooltip(e),
        ),
        None => (
            name.to_owned(),
            format!("{name} not reported by the vehicle"),
        ),
    };
    ui.label(tr(&label)).on_hover_text(tip);
    param_widget(ui, app, name, immediate);
    let modified = app.config.edits.contains_key(name);
    ui.label(
        RichText::new(name)
            .monospace()
            .color(if modified { WARN } else { MUTED }),
    );
    ui.end_row();
}

pub fn show(ui: &mut Ui, app: &mut MpApp) {
    let pages = ConfigPage::pages_for(app.snap.vehicle.vehicle_type);
    if !pages.contains(&app.config.page) {
        app.config.page = ConfigPage::FullList;
    }
    egui::Panel::left("config_nav")
        .resizable(false)
        .exact_size(190.0)
        .show(ui, |ui| {
            ui.add_space(6.0);
            for p in pages {
                if ui
                    .add_sized(
                        [180.0, 28.0],
                        egui::Button::selectable(app.config.page == p, p.label()),
                    )
                    .clicked()
                {
                    app.config.page = p;
                }
            }
        });
    egui::CentralPanel::default_margins().show(ui, |ui| match app.config.page {
        ConfigPage::FullList => full_list(ui, app),
        ConfigPage::BasicTuning => basic_tuning(ui, app),
        ConfigPage::ExtendedTuning
        | ConfigPage::PlaneTuning
        | ConfigPage::QuadPlaneTuning
        | ConfigPage::RoverTuning
        | ConfigPage::HeliTuning => grouped_tuning(ui, app),
        ConfigPage::ServoOutput => servo_output(ui, app),
        ConfigPage::Standard => standard(ui, app),
        ConfigPage::Geofence => geofence(ui, app),
        ConfigPage::Planner => planner(ui, app),
    });
    compare_window(ui.ctx(), app);
}

fn write_bar(ui: &mut Ui, app: &mut MpApp) {
    ui.horizontal_wrapped(|ui| {
        let n = app.config.edits.len();
        if ui.add_enabled(n > 0, egui::Button::new(RichText::new(format!("Write Params ({n})")).strong().color(Color32::BLACK)).fill(MP_GREEN)).clicked() {
            for c in app.config.write_all() {
                app.send(c);
            }
        }
        if ui.button(tr("⟳ Refresh Params")).on_hover_text("F5").clicked() {
            app.send(Command::RefreshParams);
        }
        if ui.add_enabled(n > 0, egui::Button::new(tr("Discard changes"))).clicked() {
            app.config.edits.clear();
        }
        if ui.button(tr("Load from file…")).clicked() {
            app.files.open(FilePurpose::LoadParams, common::PARAM_FILTERS);
        }
        if ui.button(tr("Save to file…")).clicked() {
            let txt = write_param_file(&app.params.entries, &app.config.edits);
            app.files.save(FilePurpose::SaveParams, "vehicle.param", common::PARAM_FILTERS, txt);
        }
        if ui.button(tr("Compare…")).clicked() {
            app.files.open(FilePurpose::CompareParams, common::PARAM_FILTERS);
        }
        if ui.button(RichText::new(tr("Reset to default")).color(BAD)).clicked() {
            app.ask(tr("Reset all parameters"), "Reset every parameter to its firmware default? Calibration data will be lost and a reboot is required.", vec![Command::ResetParamsToDefault]);
        }
        if !app.config.writing.is_empty() {
            ui.spinner();
            ui.label(format!("writing {}…", app.config.writing.len()));
        }
    });
}

fn full_list(ui: &mut Ui, app: &mut MpApp) {
    write_bar(ui, app);
    let params = app.params.clone();
    ui.horizontal(|ui| {
        ui.label("🔍");
        ui.add(
            egui::TextEdit::singleline(&mut app.config.search)
                .hint_text(tr("search name / description"))
                .desired_width(260.0),
        );
        ui.checkbox(&mut app.config.only_modified, tr("Modified only"));
        ui.checkbox(&mut app.config.show_advanced, tr("Show advanced"));
        if params.fetching {
            ui.add(
                egui::ProgressBar::new(params.entries.len() as f32 / params.expected.max(1) as f32)
                    .text(format!(
                        "Fetching {}/{}",
                        params.entries.len(),
                        params.expected
                    ))
                    .desired_width(220.0),
            );
        } else {
            ui.label(RichText::new(format!("{} parameters", params.entries.len())).color(MUTED));
        }
    });
    if params.entries.is_empty() {
        ui.add_space(30.0);
        ui.vertical_centered(|ui| {
            ui.label(
                RichText::new(if app.connected() {
                    tr("Waiting for parameters…")
                } else {
                    tr("Connect to a vehicle to load its parameters")
                })
                .size(16.0)
                .color(MUTED),
            )
        });
        return;
    }
    let idx: Vec<usize> = app.config.filtered(&params).to_vec();
    let row_h = 24.0;
    // header
    ui.horizontal(|ui| {
        for (t, w) in [
            (tr("Command"), 200.0),
            (tr("Value"), 180.0),
            (tr("Units"), 70.0),
            (tr("Options"), 230.0),
            (tr("Desc"), 300.0),
        ] {
            ui.add_sized(
                [w, 18.0],
                egui::Label::new(RichText::new(t).strong().color(MP_GREEN)),
            );
        }
    });
    ui.separator();
    egui::ScrollArea::both()
        .id_salt("param_rows")
        .auto_shrink([false, false])
        .show_rows(ui, row_h, idx.len(), |ui, range| {
            for k in range {
                let Some(&i) = idx.get(k) else { continue };
                let Some(e) = params.entries.get(i) else {
                    continue;
                };
                let modified = app.config.edits.contains_key(&e.name);
                let row_rect = Rect::from_min_size(
                    ui.cursor().min,
                    vec2(ui.available_width().max(1000.0), row_h),
                );
                if modified {
                    ui.painter()
                        .rect_filled(row_rect, 0.0, Color32::from_rgb(0x55, 0x48, 0x10));
                } else if k % 2 == 1 {
                    ui.painter()
                        .rect_filled(row_rect, 0.0, Color32::from_white_alpha(6));
                }
                ui.horizontal(|ui| {
                    ui.set_height(row_h);
                    let name_col = if app.config.writing.contains(&e.name) {
                        WARN
                    } else if modified {
                        Color32::YELLOW
                    } else {
                        Color32::WHITE
                    };
                    ui.add_sized(
                        [200.0, row_h],
                        egui::Label::new(RichText::new(&e.name).monospace().color(name_col))
                            .truncate(),
                    )
                    .on_hover_text(meta_tooltip(e));
                    ui.allocate_ui(vec2(180.0, row_h), |ui| {
                        param_widget(ui, app, &e.name, false)
                    });
                    ui.add_sized(
                        [70.0, row_h],
                        egui::Label::new(RichText::new(&e.meta.units).color(MUTED)),
                    );
                    let opts = if let Some((lo, hi)) = e.meta.range {
                        format!("{} .. {}", fmt_value(lo), fmt_value(hi))
                    } else if !e.meta.values.is_empty() {
                        e.meta
                            .values
                            .iter()
                            .take(4)
                            .map(|(v, l)| format!("{}:{l}", fmt_value(*v)))
                            .collect::<Vec<_>>()
                            .join(" ")
                    } else if !e.meta.bitmask.is_empty() {
                        format!("bitmask ({} bits)", e.meta.bitmask.len())
                    } else {
                        String::new()
                    };
                    ui.add_sized(
                        [230.0, row_h],
                        egui::Label::new(RichText::new(opts).color(MUTED)).truncate(),
                    );
                    let mut desc = e.meta.description.clone();
                    if e.meta.reboot_required {
                        desc = format!("⟲ {desc}");
                    }
                    ui.add(
                        egui::Label::new(RichText::new(desc).color(Color32::LIGHT_GRAY)).truncate(),
                    );
                });
            }
        });
}

#[allow(clippy::too_many_arguments)]
fn slider_param(
    ui: &mut Ui,
    app: &mut MpApp,
    label: &str,
    names: &[&str],
    lo: f64,
    hi: f64,
    left: &str,
    right: &str,
) {
    let params = app.params.clone();
    let Some(first) = names.first().and_then(|n| params.get(n)) else {
        ui.label(format!("{label}: n/a"));
        return;
    };
    let mut v = app
        .config
        .edits
        .get(&first.name)
        .copied()
        .unwrap_or(first.value);
    ui.label(RichText::new(label).strong());
    ui.horizontal(|ui| {
        ui.label(RichText::new(left).color(MUTED));
        let r = ui.add(egui::Slider::new(&mut v, lo..=hi).max_decimals(4));
        ui.label(RichText::new(right).color(MUTED));
        if r.changed() {
            for n in names {
                app.config.edits.insert((*n).to_owned(), v);
            }
        }
        if r.drag_stopped() || r.lost_focus() {
            for n in names {
                app.config.writing.insert((*n).to_owned());
                app.send(Command::SetParam {
                    name: (*n).to_owned(),
                    value: v,
                });
            }
        }
    });
    ui.label(
        RichText::new(names.join(", "))
            .monospace()
            .size(10.0)
            .color(MUTED),
    );
    ui.add_space(8.0);
}

fn basic_tuning(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, tr("Basic Tuning (writes on release)"));
    slider_param(
        ui,
        app,
        tr("Roll/Pitch sensitivity"),
        &[
            "ATC_RAT_RLL_P",
            "ATC_RAT_PIT_P",
            "ATC_RAT_RLL_I",
            "ATC_RAT_PIT_I",
        ],
        0.05,
        0.5,
        "less",
        "more",
    );
    slider_param(
        ui,
        app,
        "RC feel (input time constant)",
        &["ATC_INPUT_TC"],
        0.0,
        1.0,
        "crisp",
        "soft",
    );
    slider_param(
        ui,
        app,
        "Throttle hover",
        &["MOT_THST_HOVER"],
        0.125,
        0.6875,
        "low",
        "high",
    );
    slider_param(
        ui,
        app,
        tr("Climb sensitivity"),
        &["PSC_ACCZ_P"],
        0.1,
        1.5,
        "less",
        "more",
    );
    slider_param(
        ui,
        app,
        tr("Yaw rate P"),
        &["ATC_RAT_YAW_P"],
        0.05,
        1.0,
        "less",
        "more",
    );
}

fn grouped_tuning(ui: &mut Ui, app: &mut MpApp) {
    write_bar(ui, app);
    let groups = tuning_groups(app.config.page);
    egui::ScrollArea::vertical().show(ui, |ui| {
        ui.columns(2, |cols| {
            for (gi, (title, names)) in groups.iter().enumerate() {
                let ui = &mut cols[gi % 2];
                common::section(ui, title);
                egui::Grid::new(("ext", gi)).num_columns(3).show(ui, |ui| {
                    for n in names.iter() {
                        param_row(ui, app, n, false);
                    }
                });
            }
        });
    });
}

fn servo_output(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, tr("Servo Output (writes immediately)"));
    let out = app.snap.vehicle.servo_out;
    egui::ScrollArea::vertical().show(ui, |ui| {
        egui::Grid::new("servo_out")
            .num_columns(7)
            .striped(true)
            .spacing(vec2(10.0, 4.0))
            .show(ui, |ui| {
                for h in [
                    "#",
                    tr("Position"),
                    tr("Reverse"),
                    tr("Function"),
                    tr("Min"),
                    tr("Trim"),
                    tr("Max"),
                ] {
                    ui.label(RichText::new(h).strong());
                }
                ui.end_row();
                for n in 1..=16usize {
                    ui.label(n.to_string());
                    let pwm = out.get(n - 1).copied().unwrap_or(0);
                    let (rect, _) = ui.allocate_exact_size(vec2(140.0, 16.0), egui::Sense::hover());
                    let p = ui.painter_at(rect);
                    p.rect_filled(rect, 2.0, common::DARKER);
                    let f = ((pwm as f32 - 800.0) / 1400.0).clamp(0.0, 1.0);
                    p.rect_filled(
                        Rect::from_min_max(
                            rect.min,
                            egui::pos2(rect.left() + rect.width() * f, rect.bottom()),
                        ),
                        2.0,
                        MP_GREEN,
                    );
                    p.text(
                        rect.center(),
                        egui::Align2::CENTER_CENTER,
                        pwm.to_string(),
                        egui::FontId::monospace(10.0),
                        Color32::WHITE,
                    );
                    for f in ["REVERSED", "FUNCTION", "MIN", "TRIM", "MAX"] {
                        param_widget(ui, app, &format!("SERVO{n}_{f}"), true);
                    }
                    ui.end_row();
                }
            });
    });
}

fn standard(ui: &mut Ui, app: &mut MpApp) {
    write_bar(ui, app);
    let params = app.params.clone();
    let names: Vec<String> = params
        .entries
        .iter()
        .filter(|e| e.meta.user_level == "Standard")
        .map(|e| e.name.clone())
        .collect();
    egui::ScrollArea::vertical().show(ui, |ui| {
        for n in names {
            let Some(e) = params.get(&n) else { continue };
            ui.horizontal(|ui| {
                ui.vertical(|ui| {
                    ui.set_width(360.0);
                    ui.label(RichText::new(&e.meta.display_name).strong())
                        .on_hover_text(meta_tooltip(e));
                    ui.label(RichText::new(&e.name).monospace().size(10.0).color(MUTED));
                });
                param_widget(ui, app, &n, false);
            });
            ui.label(RichText::new(&e.meta.description).color(Color32::LIGHT_GRAY));
            ui.separator();
        }
    });
}

fn geofence(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, tr("GeoFence (writes immediately)"));
    egui::Grid::new("fence_params")
        .num_columns(3)
        .spacing(vec2(12.0, 8.0))
        .show(ui, |ui| {
            for n in [
                "FENCE_ENABLE",
                "FENCE_TYPE",
                "FENCE_ACTION",
                "FENCE_ALT_MAX",
                "FENCE_ALT_MIN",
                "FENCE_RADIUS",
                "FENCE_MARGIN",
                "FENCE_AUTOENABLE",
            ] {
                param_row(ui, app, n, true);
            }
        });
    ui.add_space(8.0);
    ui.label(RichText::new(tr("Polygon and circle fences are drawn on the PLAN screen (Fence list) and uploaded with Write.")).color(MUTED));
}

fn planner(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, tr("Planner settings"));
    let s = &mut app.settings;
    egui::Grid::new("planner")
        .num_columns(2)
        .spacing(vec2(12.0, 8.0))
        .show(ui, |ui| {
            ui.label(tr("Language"));
            egui::ComboBox::from_id_salt("ui_language")
                .selected_text(s.language.native_name())
                .show_ui(ui, |ui| {
                    for language in crate::i18n::Language::ALL {
                        ui.selectable_value(&mut s.language, language, language.native_name());
                    }
                });
            ui.end_row();
            ui.label(tr("Unit system"));
            ui.horizontal(|ui| {
                let sys = s.units.system();
                if ui
                    .selectable_label(sys == UnitSystem::Metric, "Metric")
                    .clicked()
                {
                    s.units = Units::metric();
                }
                if ui
                    .selectable_label(sys == UnitSystem::Imperial, "Imperial")
                    .clicked()
                {
                    s.units = Units::imperial();
                }
                if sys == UnitSystem::Custom {
                    ui.label(RichText::new(tr("custom")).color(MUTED));
                }
            });
            ui.end_row();
            ui.label(tr("Distance units"));
            egui::ComboBox::from_id_salt("dist_units")
                .selected_text(s.units.distance.suffix())
                .show_ui(ui, |ui| {
                    for d in DistanceUnit::ALL {
                        ui.selectable_value(&mut s.units.distance, d, d.suffix());
                    }
                });
            ui.end_row();
            ui.label(tr("Altitude units"));
            egui::ComboBox::from_id_salt("alt_units")
                .selected_text(s.units.altitude.suffix())
                .show_ui(ui, |ui| {
                    for d in DistanceUnit::ALL {
                        ui.selectable_value(&mut s.units.altitude, d, d.suffix());
                    }
                });
            ui.end_row();
            ui.label(tr("Speed units"));
            egui::ComboBox::from_id_salt("speed_units")
                .selected_text(s.units.speed.suffix())
                .show_ui(ui, |ui| {
                    for d in SpeedUnit::ALL {
                        ui.selectable_value(&mut s.units.speed, d, d.suffix());
                    }
                });
            ui.end_row();
            ui.label(tr("Default waypoint altitude"));
            let u = s.units;
            common::unit_drag(
                ui,
                &mut s.default_alt,
                &u,
                Quantity::Altitude,
                0.0..=10_000.0,
            );
            ui.end_row();
            ui.label(tr("Show ADS-B traffic on maps"));
            ui.checkbox(&mut s.show_adsb, "");
            ui.end_row();
            ui.label(tr("Online map tiles (OpenFreeMap)"));
            ui.checkbox(&mut s.map_online, "");
            ui.end_row();
            ui.label(tr("Show vehicle trail"));
            ui.checkbox(&mut s.show_trail, "");
            ui.end_row();
            ui.label(tr("Trail length (points)"));
            ui.add(egui::DragValue::new(&mut s.trail_len).range(10..=100_000));
            ui.end_row();
            ui.label(tr("HUD health badges"));
            ui.checkbox(&mut s.hud_show_badges, "");
            ui.end_row();
            ui.label(tr("UI scale"));
            let r = ui.add(egui::Slider::new(&mut s.ui_scale, 0.6..=2.0));
            if r.drag_stopped() {
                ui.ctx().set_zoom_factor(s.ui_scale);
            }
            ui.end_row();
            ui.label(tr("Speech announcements"));
            ui.checkbox(&mut s.speech, "");
            ui.end_row();
            ui.label(tr("Reset Quick tab fields"));
            if ui.button(tr("Reset")).clicked() {
                s.quick_fields = crate::settings::Settings::default().quick_fields;
            }
            ui.end_row();
        });
    ui.add_space(10.0);
    ui.label(
        RichText::new(format!(
            "Settings file: {}",
            crate::settings::config_dir()
                .map(|d| d.join("settings.json").display().to_string())
                .unwrap_or_else(|| "(memory only)".into())
        ))
        .color(MUTED),
    );
    if ui.button(tr("Save settings now")).clicked() {
        app.save_settings_now();
        app.toasts.ok(tr("Settings saved"));
    }
}

fn compare_window(ctx: &egui::Context, app: &mut MpApp) {
    let Some(rows) = app.config.compare.as_mut() else {
        return;
    };
    let mut open = true;
    let mut apply = false;
    egui::Window::new(tr("Compare parameters"))
        .open(&mut open)
        .default_size([520.0, 420.0])
        .show(ctx, |ui| {
            if rows.is_empty() {
                ui.label(RichText::new(tr("No differences")).color(OK));
                return;
            }
            ui.label(format!("{} differences", rows.len()));
            egui::ScrollArea::vertical()
                .max_height(320.0)
                .show(ui, |ui| {
                    egui::Grid::new("cmp")
                        .striped(true)
                        .num_columns(4)
                        .show(ui, |ui| {
                            ui.label("");
                            ui.label(RichText::new(tr("Name")).strong());
                            ui.label(RichText::new(tr("Vehicle")).strong());
                            ui.label(RichText::new(tr("File")).strong());
                            ui.end_row();
                            for r in rows.iter_mut() {
                                ui.add_enabled(
                                    r.current.is_some(),
                                    egui::Checkbox::without_text(&mut r.apply),
                                );
                                ui.label(RichText::new(&r.name).monospace());
                                ui.label(
                                    r.current.map(fmt_value).unwrap_or_else(|| "missing".into()),
                                );
                                ui.label(fmt_value(r.file));
                                ui.end_row();
                            }
                        });
                });
            apply = ui.button(tr("Load selected into edits")).clicked();
        });
    if apply {
        let sel: Vec<(String, f64)> = rows
            .iter()
            .filter(|r| r.apply)
            .map(|r| (r.name.clone(), r.file))
            .collect();
        let n = sel.len();
        for (k, v) in sel {
            app.config.edits.insert(k, v);
        }
        app.toasts
            .info(format!("{n} values staged — press Write Params"));
        app.config.compare = None;
    } else if !open {
        app.config.compare = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::backend::ParamMeta;

    fn entry(name: &str, v: f64, desc: &str, adv: bool) -> ParamEntry {
        ParamEntry {
            name: name.into(),
            value: v,
            meta: ParamMeta {
                description: desc.into(),
                user_level: if adv {
                    "Advanced".into()
                } else {
                    "Standard".into()
                },
                ..Default::default()
            },
        }
    }

    #[test]
    fn filter_by_words_modified_and_level() {
        let e = vec![
            entry("ATC_RAT_RLL_P", 0.1, "roll rate", false),
            entry("BATT_CAPACITY", 5000.0, "battery", false),
            entry("INS_ACCOFFS_X", 0.0, "accel offsets", true),
        ];
        let none = BTreeMap::new();
        assert_eq!(filter_params(&e, "", false, true, &none), vec![0, 1, 2]);
        assert_eq!(filter_params(&e, "roll RATE", false, true, &none), vec![0]);
        assert_eq!(filter_params(&e, "", false, false, &none), vec![0, 1]);
        let mut ed = BTreeMap::new();
        ed.insert("BATT_CAPACITY".to_owned(), 1.0);
        assert_eq!(filter_params(&e, "", true, true, &ed), vec![1]);
    }

    #[test]
    fn param_file_roundtrip() {
        let e = vec![entry("A_B", 1.0, "", false), entry("C", 0.25, "", false)];
        let mut ed = BTreeMap::new();
        ed.insert("C".to_owned(), 0.5);
        let txt = write_param_file(&e, &ed);
        let back = parse_param_file(&txt).unwrap();
        assert_eq!(back, vec![("A_B".to_owned(), 1.0), ("C".to_owned(), 0.5)]);
        assert_eq!(parse_param_file("X 1\nY\t2.5\n#c\n\n").unwrap().len(), 2);
        assert!(parse_param_file("X\n").is_err());
        assert!(parse_param_file("X,abc\n").is_err());
        assert!(parse_param_file("bad-name,1\n").is_err());
    }

    #[test]
    fn value_formatting_and_bits() {
        assert_eq!(fmt_value(5.0), "5");
        assert_eq!(fmt_value(0.135), "0.135");
        assert_eq!(fmt_value(-1.5), "-1.5");
        let bits = vec![
            (0, "A".to_owned()),
            (2, "C".to_owned()),
            (70, "X".to_owned()),
        ];
        assert_eq!(
            bitmask_labels(5.0, &bits),
            vec!["A".to_owned(), "C".to_owned()]
        );
        assert!(bitmask_labels(-3.0, &bits).is_empty());
    }

    #[test]
    fn compare_and_write_all() {
        let ps = ParamSet {
            generation: 1,
            entries: vec![entry("A", 1.0, "", false), entry("B", 2.0, "", false)],
            expected: 2,
            fetching: false,
        };
        let rows = compare(
            &[("A".into(), 1.0), ("B".into(), 3.0), ("Z".into(), 1.0)],
            &ps,
        );
        assert_eq!(rows.len(), 2);
        assert!(rows[0].apply);
        assert!(!rows[1].apply);
        let mut st = ConfigState::default();
        st.edits.insert("A".into(), 9.0);
        let cmds = st.write_all();
        assert_eq!(
            cmds,
            vec![Command::SetParam {
                name: "A".into(),
                value: 9.0
            }]
        );
        assert!(st.writing.contains("A"));
        let mut t = Toasts::default();
        st.on_param_written("A", true, &mut t);
        assert!(st.edits.is_empty() && st.writing.is_empty());
        st.on_param_written("Q", false, &mut t);
        t.update(0.0);
        assert_eq!(t.items.len(), 1);
    }

    #[test]
    fn filter_cache_invalidates() {
        let ps = ParamSet {
            generation: 1,
            entries: vec![entry("A", 1.0, "", false), entry("B", 2.0, "", false)],
            expected: 2,
            fetching: false,
        };
        let mut st = ConfigState::default();
        assert_eq!(st.filtered(&ps).len(), 2);
        st.search = "B".into();
        assert_eq!(st.filtered(&ps), &[1]);
    }

    #[test]
    fn tooltip_contains_metadata() {
        let mut e = entry("X", 1.0, "desc", false);
        e.meta.range = Some((0.0, 10.0));
        e.meta.reboot_required = true;
        e.meta.values = vec![(1.0, "One".into())];
        let t = meta_tooltip(&e);
        assert!(t.contains("Range: 0 .. 10"));
        assert!(t.contains("1=One"));
        assert!(t.contains("Reboot"));
    }
}
