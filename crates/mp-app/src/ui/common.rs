//! Shared UI plumbing: theme, colours, toasts, per-panel panic guard, background file dialogs.

use crate::backend::{AlertLevel, CheckState, Grade, ToastLevel};
use crate::i18n::tr;
use crossbeam_channel::{Receiver, Sender, unbounded};
use egui::{Color32, RichText, Stroke, Ui};
use std::collections::HashMap;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::PathBuf;

// ---------------------------------------------------------------------------------------------
// Theme
// ---------------------------------------------------------------------------------------------

pub const MP_GREEN: Color32 = Color32::from_rgb(0x94, 0xC1, 0x1F);
pub const MP_GREEN_DARK: Color32 = Color32::from_rgb(0x5E, 0x7D, 0x12);
pub const BG: Color32 = Color32::from_rgb(0x26, 0x27, 0x2B);
pub const PANEL: Color32 = Color32::from_rgb(0x2F, 0x31, 0x36);
pub const DARKER: Color32 = Color32::from_rgb(0x1C, 0x1D, 0x20);
pub const OK: Color32 = Color32::from_rgb(0x4C, 0xC3, 0x5A);
pub const WARN: Color32 = Color32::from_rgb(0xF2, 0xB1, 0x34);
pub const BAD: Color32 = Color32::from_rgb(0xE5, 0x4B, 0x4B);
pub const INFO: Color32 = Color32::from_rgb(0x5A, 0xA9, 0xE6);
pub const MUTED: Color32 = Color32::from_rgb(0x9A, 0x9D, 0xA6);

/// Mission Planner-like dark theme.
pub fn apply_theme(ctx: &egui::Context, scale: f32) {
    let mut v = egui::Visuals::dark();
    v.panel_fill = PANEL;
    v.window_fill = BG;
    v.extreme_bg_color = DARKER;
    v.faint_bg_color = Color32::from_rgb(0x34, 0x37, 0x3D);
    v.selection.bg_fill = MP_GREEN_DARK;
    v.selection.stroke = Stroke::new(1.0, MP_GREEN);
    v.hyperlink_color = MP_GREEN;
    v.warn_fg_color = WARN;
    v.error_fg_color = BAD;
    v.widgets.inactive.weak_bg_fill = Color32::from_rgb(0x3B, 0x3E, 0x45);
    v.widgets.inactive.bg_fill = Color32::from_rgb(0x3B, 0x3E, 0x45);
    v.widgets.hovered.weak_bg_fill = Color32::from_rgb(0x4A, 0x5A, 0x2A);
    v.widgets.hovered.bg_fill = Color32::from_rgb(0x4A, 0x5A, 0x2A);
    v.widgets.hovered.bg_stroke = Stroke::new(1.0, MP_GREEN);
    v.widgets.active.weak_bg_fill = MP_GREEN_DARK;
    v.widgets.active.bg_fill = MP_GREEN_DARK;
    ctx.set_visuals(v);
    ctx.all_styles_mut(|s| {
        s.spacing.item_spacing = egui::vec2(6.0, 4.0);
        s.spacing.button_padding = egui::vec2(8.0, 3.0);
    });
    if (scale - 1.0).abs() > 0.01 && scale.is_finite() {
        ctx.set_zoom_factor(scale.clamp(0.5, 3.0));
    }
}

pub fn grade_color(g: Grade) -> Color32 {
    match g {
        Grade::Good => OK,
        Grade::Fair => WARN,
        Grade::Poor => Color32::from_rgb(0xF2, 0x7B, 0x34),
        Grade::Bad => BAD,
    }
}

pub fn check_color(s: CheckState) -> Color32 {
    match s {
        CheckState::Pass => OK,
        CheckState::Warn => WARN,
        CheckState::Fail => BAD,
        CheckState::Running => INFO,
        CheckState::Pending => MUTED,
    }
}

pub fn check_icon(s: CheckState) -> &'static str {
    match s {
        CheckState::Pass => "✔",
        CheckState::Warn => "⚠",
        CheckState::Fail => "✖",
        CheckState::Running => "⟳",
        CheckState::Pending => "○",
    }
}

pub fn alert_color(l: AlertLevel) -> Color32 {
    match l {
        AlertLevel::Info => INFO,
        AlertLevel::Warning => WARN,
        AlertLevel::Critical => BAD,
    }
}

/// MAV_SEVERITY colour.
pub fn severity_color(sev: u8) -> Color32 {
    match sev {
        0..=3 => BAD,
        4 => WARN,
        5 => INFO,
        _ => Color32::LIGHT_GRAY,
    }
}

/// Small rounded status badge.
pub fn badge(ui: &mut Ui, text: &str, color: Color32) -> egui::Response {
    egui::Frame::new()
        .fill(color.gamma_multiply(0.25))
        .stroke(Stroke::new(1.0, color))
        .corner_radius(4.0)
        .inner_margin(egui::Margin::symmetric(6, 1))
        .show(ui, |ui| {
            ui.label(RichText::new(tr(text)).color(color).strong())
        })
        .response
}

/// A green MP-style action button.
pub fn action_button(ui: &mut Ui, text: &str) -> egui::Response {
    ui.add(
        egui::Button::new(RichText::new(tr(text)).color(Color32::BLACK).strong())
            .fill(MP_GREEN)
            .min_size(egui::vec2(90.0, 24.0)),
    )
}

pub fn section(ui: &mut Ui, title: &str) {
    ui.add_space(4.0);
    ui.label(RichText::new(tr(title)).strong().color(MP_GREEN).size(15.0));
    ui.separator();
}

// ---------------------------------------------------------------------------------------------
// Toasts
// ---------------------------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq)]
pub struct Toast {
    pub level: ToastLevel,
    pub text: String,
    pub created: f64,
}

#[derive(Debug, Default)]
pub struct Toasts {
    pub items: Vec<Toast>,
    pending: Vec<(ToastLevel, String)>,
}

pub const TOAST_SECONDS: f64 = 5.0;

impl Toasts {
    pub fn push(&mut self, level: ToastLevel, text: impl Into<String>) {
        self.pending.push((level, text.into()));
    }
    pub fn info(&mut self, t: impl Into<String>) {
        self.push(ToastLevel::Info, t)
    }
    pub fn ok(&mut self, t: impl Into<String>) {
        self.push(ToastLevel::Success, t)
    }
    pub fn warn(&mut self, t: impl Into<String>) {
        self.push(ToastLevel::Warning, t)
    }
    pub fn error(&mut self, t: impl Into<String>) {
        self.push(ToastLevel::Error, t)
    }

    /// Stamp pending toasts with `now`, drop expired ones, cap the stack at 6.
    pub fn update(&mut self, now: f64) {
        for (level, text) in self.pending.drain(..) {
            self.items.push(Toast {
                level,
                text,
                created: now,
            });
        }
        self.items.retain(|t| now - t.created < TOAST_SECONDS);
        if self.items.len() > 6 {
            let n = self.items.len() - 6;
            self.items.drain(..n);
        }
    }

    pub fn show(&mut self, ctx: &egui::Context) {
        let now = ctx.input(|i| i.time);
        self.update(now);
        if self.items.is_empty() {
            return;
        }
        ctx.request_repaint_after(std::time::Duration::from_millis(250));
        egui::Area::new(egui::Id::unique("toasts"))
            .anchor(egui::Align2::RIGHT_BOTTOM, egui::vec2(-12.0, -36.0))
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                let mut close = None;
                for (i, t) in self.items.iter().enumerate() {
                    let c = match t.level {
                        ToastLevel::Info => INFO,
                        ToastLevel::Success => OK,
                        ToastLevel::Warning => WARN,
                        ToastLevel::Error => BAD,
                    };
                    egui::Frame::new()
                        .fill(DARKER)
                        .stroke(Stroke::new(1.5, c))
                        .corner_radius(6.0)
                        .inner_margin(egui::Margin::symmetric(10, 6))
                        .show(ui, |ui| {
                            ui.set_max_width(380.0);
                            ui.horizontal(|ui| {
                                ui.label(RichText::new(&t.text).color(Color32::WHITE));
                                if ui.small_button("✕").clicked() {
                                    close = Some(i);
                                }
                            });
                        });
                    ui.add_space(4.0);
                }
                if let Some(i) = close {
                    self.items.remove(i);
                }
            });
    }
}

// ---------------------------------------------------------------------------------------------
// Panel guard
// ---------------------------------------------------------------------------------------------

/// Runs each panel under `catch_unwind`. A panicking panel is replaced by an error box with a
/// Retry button; the rest of the app keeps working.
#[derive(Debug, Default)]
pub struct PanelGuard {
    errors: HashMap<String, String>,
}

impl PanelGuard {
    pub fn failed(&self, name: &str) -> Option<&str> {
        self.errors.get(name).map(String::as_str)
    }

    /// First recorded panel failure, if any: (panel, message).
    pub fn any_failed(&self) -> Option<(&str, &str)> {
        self.errors
            .iter()
            .next()
            .map(|(k, v)| (k.as_str(), v.as_str()))
    }

    pub fn show(&mut self, ui: &mut Ui, name: &str, f: impl FnOnce(&mut Ui)) {
        if let Some(err) = self.errors.get(name).cloned() {
            let mut retry = false;
            egui::Frame::new().fill(Color32::from_rgb(0x40, 0x18, 0x18)).stroke(Stroke::new(1.0, BAD)).inner_margin(12.0).corner_radius(6.0).show(ui, |ui| {
                ui.label(RichText::new(format!("⚠ The {name} panel hit an internal error")).color(BAD).strong().size(16.0));
                ui.label(RichText::new(&err).monospace());
                ui.label(tr("The rest of the application is unaffected. You can retry; if it keeps failing, please report it with the log."));
                retry = ui.button(tr("Retry")).clicked();
            });
            if retry {
                self.errors.remove(name);
            }
            return;
        }
        let r = catch_unwind(AssertUnwindSafe(|| f(ui)));
        if let Err(p) = r {
            let msg = if let Some(s) = p.downcast_ref::<&str>() {
                (*s).to_owned()
            } else if let Some(s) = p.downcast_ref::<String>() {
                s.clone()
            } else {
                "unknown panic".to_owned()
            };
            log::error!("panel {name} panicked: {msg}");
            self.errors.insert(name.to_owned(), msg);
        }
    }
}

// ---------------------------------------------------------------------------------------------
// File dialogs (never on the UI thread)
// ---------------------------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FilePurpose {
    LoadMission,
    SaveMission,
    LoadPlan,
    SavePlan,
    ExportKml,
    LoadKml,
    LoadPoly,
    SavePoly,
    LoadParams,
    SaveParams,
    CompareParams,
    OpenLog,
    DownloadLogTo(u16),
    PlayTlog,
    FloorPlan,
    LoadFence,
    SaveFence,
    SikFirmware,
    CanFirmware(u8, u64),
    ScriptUpload,
    GeotagLog,
    GeotagFolder,
    GeotagExport,
}

#[derive(Debug)]
pub enum FileResult {
    /// File picked and read.
    Opened {
        purpose: FilePurpose,
        path: PathBuf,
        bytes: Result<Vec<u8>, String>,
    },
    /// Save path picked and written.
    Saved {
        purpose: FilePurpose,
        path: PathBuf,
        result: Result<(), String>,
    },
    /// Only a path was requested.
    Picked { purpose: FilePurpose, path: PathBuf },
}

pub struct FileDialogs {
    tx: Sender<FileResult>,
    rx: Receiver<FileResult>,
    /// Disable dialogs entirely (headless tests).
    pub enabled: bool,
}

impl Default for FileDialogs {
    fn default() -> Self {
        let (tx, rx) = unbounded();
        FileDialogs {
            tx,
            rx,
            enabled: true,
        }
    }
}

fn dialog(filters: &[(&str, &[&str])]) -> rfd::FileDialog {
    let mut d = rfd::FileDialog::new();
    for (name, exts) in filters {
        d = d.add_filter(*name, exts);
    }
    d
}

impl FileDialogs {
    /// Pick a file and read it, on a worker thread.
    pub fn open(
        &self,
        purpose: FilePurpose,
        filters: &'static [(&'static str, &'static [&'static str])],
    ) {
        if !self.enabled {
            return;
        }
        let tx = self.tx.clone();
        let _ = std::thread::Builder::new()
            .name("file-open".into())
            .spawn(move || {
                if let Some(path) = dialog(filters).pick_file() {
                    let bytes = std::fs::read(&path).map_err(|e| e.to_string());
                    let _ = tx.send(FileResult::Opened {
                        purpose,
                        path,
                        bytes,
                    });
                }
            });
    }

    /// Pick a destination and write `contents`, on a worker thread.
    pub fn save(
        &self,
        purpose: FilePurpose,
        default_name: &str,
        filters: &'static [(&'static str, &'static [&'static str])],
        contents: String,
    ) {
        if !self.enabled {
            return;
        }
        let tx = self.tx.clone();
        let name = default_name.to_owned();
        let _ = std::thread::Builder::new()
            .name("file-save".into())
            .spawn(move || {
                if let Some(path) = dialog(filters).set_file_name(&name).save_file() {
                    let result = std::fs::write(&path, contents).map_err(|e| e.to_string());
                    let _ = tx.send(FileResult::Saved {
                        purpose,
                        path,
                        result,
                    });
                }
            });
    }

    /// Pick a path only (file to open by the backend, or a save destination).
    pub fn pick(
        &self,
        purpose: FilePurpose,
        save: bool,
        default_name: &str,
        filters: &'static [(&'static str, &'static [&'static str])],
    ) {
        if !self.enabled {
            return;
        }
        let tx = self.tx.clone();
        let name = default_name.to_owned();
        let _ = std::thread::Builder::new()
            .name("file-pick".into())
            .spawn(move || {
                let d = dialog(filters);
                let p = if save {
                    d.set_file_name(&name).save_file()
                } else {
                    d.pick_file()
                };
                if let Some(path) = p {
                    let _ = tx.send(FileResult::Picked { purpose, path });
                }
            });
    }

    /// Pick a folder (result is `Picked`).
    pub fn pick_folder(&self, purpose: FilePurpose) {
        if !self.enabled {
            return;
        }
        let tx = self.tx.clone();
        let _ = std::thread::Builder::new()
            .name("folder-pick".into())
            .spawn(move || {
                if let Some(path) = rfd::FileDialog::new().pick_folder() {
                    let _ = tx.send(FileResult::Picked { purpose, path });
                }
            });
    }

    pub fn poll(&self) -> Vec<FileResult> {
        self.rx.try_iter().collect()
    }

    /// Inject a result (tests).
    pub fn inject(&self, r: FileResult) {
        let _ = self.tx.send(r);
    }
}

pub const WP_FILTERS: &[(&str, &[&str])] =
    &[("Waypoints", &["waypoints", "txt"]), ("All files", &["*"])];
pub const PLAN_FILTERS: &[(&str, &[&str])] = &[("QGC Plan", &["plan"])];
pub const KML_FILTERS: &[(&str, &[&str])] = &[("KML", &["kml"])];
pub const POLY_FILTERS: &[(&str, &[&str])] = &[("Polygon", &["poly", "txt"])];
pub const PARAM_FILTERS: &[(&str, &[&str])] = &[
    ("Parameter files", &["param", "parm", "params"]),
    ("All files", &["*"]),
];
pub const LOG_FILTERS: &[(&str, &[&str])] = &[
    ("Logs", &["bin", "BIN", "log", "LOG", "tlog"]),
    ("All files", &["*"]),
];
pub const TLOG_FILTERS: &[(&str, &[&str])] = &[("Telemetry logs", &["tlog"])];
pub const IMAGE_FILTERS: &[(&str, &[&str])] = &[("Images", &["png", "jpg", "jpeg"])];
pub const FIRMWARE_FILTERS: &[(&str, &[&str])] = &[
    ("Firmware", &["bin", "ihx", "hex", "apj"]),
    ("All files", &["*"]),
];

/// Drag value that shows/edits an SI quantity in the user's units (the one conversion layer for
/// editable numbers). `range_si` is in SI units.
pub fn unit_drag64(
    ui: &mut Ui,
    value_si: &mut f64,
    units: &crate::units::Units,
    q: crate::units::Quantity,
    range_si: std::ops::RangeInclusive<f64>,
) -> egui::Response {
    let mut shown = units.to_display(q, *value_si);
    let lo = units.to_display(q, *range_si.start());
    let hi = units.to_display(q, *range_si.end());
    let speed = ((hi - lo) / 1000.0).clamp(0.01, 10.0);
    let r = ui.add(
        egui::DragValue::new(&mut shown)
            .range(lo..=hi)
            .speed(speed)
            .max_decimals(2)
            .suffix(format!(" {}", units.suffix(q))),
    );
    if r.changed() {
        *value_si = units.from_display(q, shown);
    }
    r
}

/// `f32` flavour of [`unit_drag64`].
pub fn unit_drag(
    ui: &mut Ui,
    value_si: &mut f32,
    units: &crate::units::Units,
    q: crate::units::Quantity,
    range_si: std::ops::RangeInclusive<f64>,
) -> egui::Response {
    let mut v = *value_si as f64;
    let r = unit_drag64(ui, &mut v, units, q, range_si);
    if r.changed() {
        *value_si = v as f32;
    }
    r
}

/// Run one headless egui frame (tests only). Texture deltas are discarded, as egui requires.
#[cfg(test)]
pub(crate) fn frame(ctx: &egui::Context, f: impl FnMut(&mut Ui)) -> egui::FullOutput {
    frame_with(
        ctx,
        egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(1600.0, 1000.0),
            )),
            ..Default::default()
        },
        f,
    )
}

#[cfg(test)]
pub(crate) fn frame_with(
    ctx: &egui::Context,
    raw: egui::RawInput,
    f: impl FnMut(&mut Ui),
) -> egui::FullOutput {
    let mut out = ctx.run_ui(raw, f);
    out.textures_delta.clear();
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn toasts_expire_and_cap() {
        let mut t = Toasts::default();
        t.info("a");
        t.update(0.0);
        assert_eq!(t.items.len(), 1);
        t.update(TOAST_SECONDS + 0.1);
        assert!(t.items.is_empty());
        for i in 0..10 {
            t.warn(format!("{i}"));
        }
        t.update(10.0);
        assert_eq!(t.items.len(), 6);
        assert_eq!(t.items[0].text, "4");
    }

    #[test]
    fn guard_catches_panics_and_retries() {
        let ctx = egui::Context::default();
        let mut g = PanelGuard::default();
        frame(&ctx, |ui| {
            g.show(ui, "boom", |_ui| panic!("kaboom"));
            g.show(ui, "fine", |ui| {
                ui.label("ok");
            });
        });
        assert_eq!(g.failed("boom"), Some("kaboom"));
        assert!(g.failed("fine").is_none());
        // the error box renders without panicking
        frame(&ctx, |ui| g.show(ui, "boom", |_| {}));
    }

    #[test]
    fn colors_are_distinct() {
        assert_ne!(grade_color(Grade::Good), grade_color(Grade::Bad));
        assert_ne!(check_color(CheckState::Pass), check_color(CheckState::Fail));
        assert_eq!(check_icon(CheckState::Pass), "✔");
        assert_eq!(severity_color(2), BAD);
        assert_ne!(
            alert_color(AlertLevel::Info),
            alert_color(AlertLevel::Critical)
        );
    }

    #[test]
    fn dialogs_disabled_and_inject() {
        let d = FileDialogs {
            enabled: false,
            ..Default::default()
        };
        d.open(FilePurpose::LoadMission, WP_FILTERS);
        assert!(d.poll().is_empty());
        d.inject(FileResult::Picked {
            purpose: FilePurpose::OpenLog,
            path: "x".into(),
        });
        assert_eq!(d.poll().len(), 1);
    }
}
