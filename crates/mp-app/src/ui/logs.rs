//! LOGS screen: open DataFlash (.bin/.log) and telemetry (.tlog) logs, browse the message/field
//! tree, plot fields, show automatic analysis, download logs from the vehicle.

use super::common::{self, FilePurpose, FileResult, MUTED, OK, check_color, check_icon};
use crate::app::MpApp;
use crate::backend::{Command, LogData};
use crate::i18n::tr;
use egui::{Color32, RichText, Ui};
use egui_plot::{Legend, Line, Plot};
use std::collections::BTreeSet;
use std::sync::Arc;

pub const PLOT_COLORS: [Color32; 8] = [
    Color32::from_rgb(0xE6, 0x55, 0x3C),
    Color32::from_rgb(0x3C, 0xA0, 0xE6),
    Color32::from_rgb(0x6C, 0xD0, 0x50),
    Color32::from_rgb(0xE6, 0xC8, 0x3C),
    Color32::from_rgb(0xB0, 0x60, 0xE6),
    Color32::from_rgb(0x3C, 0xE6, 0xC8),
    Color32::from_rgb(0xE6, 0x7A, 0xB4),
    Color32::from_rgb(0xC8, 0xC8, 0xC8),
];

#[derive(Default)]
pub struct LogsState {
    pub log: Option<Arc<LogData>>,
    /// Selected (message, field) pairs to plot.
    pub selected: BTreeSet<(String, String)>,
    pub filter: String,
    pub loading: bool,
}

impl LogsState {
    pub fn set_log(&mut self, d: Arc<LogData>) {
        // keep selections that still exist; otherwise pick a sensible default
        self.selected.retain(|(m, f)| {
            d.messages
                .iter()
                .any(|mt| &mt.name == m && mt.fields.iter().any(|x| &x.name == f))
        });
        if self.selected.is_empty() {
            for (m, f) in [
                ("ATT", "Roll"),
                ("ATT", "Pitch"),
                ("VIBE", "VibeX"),
                ("BAT", "Volt"),
            ] {
                if d.messages
                    .iter()
                    .any(|mt| mt.name == m && mt.fields.iter().any(|x| x.name == f))
                {
                    self.selected.insert((m.to_owned(), f.to_owned()));
                    break;
                }
            }
        }
        self.log = Some(d);
        self.loading = false;
    }

    pub fn toggle(&mut self, msg: &str, field: &str) {
        let k = (msg.to_owned(), field.to_owned());
        if !self.selected.remove(&k) {
            self.selected.insert(k);
        }
    }

    /// Series currently selected, decimated to at most `max_points` each.
    pub fn series(&self, max_points: usize) -> Vec<(String, Vec<[f64; 2]>)> {
        let Some(d) = &self.log else {
            return Vec::new();
        };
        self.selected
            .iter()
            .filter_map(|(m, f)| {
                let mt = d.messages.iter().find(|x| &x.name == m)?;
                let fld = mt.fields.iter().find(|x| &x.name == f)?;
                Some((format!("{m}.{f}"), decimate(&fld.data, max_points)))
            })
            .collect()
    }
}

/// Min/max-preserving decimation into buckets.
pub fn decimate(data: &[[f64; 2]], max_points: usize) -> Vec<[f64; 2]> {
    if data.len() <= max_points || max_points < 4 {
        return data.to_vec();
    }
    let buckets = max_points / 2;
    let per = data.len().div_ceil(buckets);
    let mut out = Vec::with_capacity(buckets * 2);
    for chunk in data.chunks(per) {
        let (mut lo, mut hi) = (chunk[0], chunk[0]);
        for p in chunk {
            if p[1] < lo[1] {
                lo = *p;
            }
            if p[1] > hi[1] {
                hi = *p;
            }
        }
        if lo[0] <= hi[0] {
            out.push(lo);
            if hi != lo {
                out.push(hi);
            }
        } else {
            out.push(hi);
            out.push(lo);
        }
    }
    out
}

pub fn on_file(app: &mut MpApp, r: FileResult) {
    match r {
        FileResult::Picked {
            purpose: FilePurpose::OpenLog,
            path,
        } => {
            app.logs.loading = true;
            app.send(Command::OpenLog(path.display().to_string()));
        }
        FileResult::Picked {
            purpose: FilePurpose::DownloadLogTo(id),
            path,
        } => {
            app.send(Command::DownloadLog {
                id,
                dest: path.display().to_string(),
            });
        }
        FileResult::Opened { path, .. } => {
            app.logs.loading = true;
            app.send(Command::OpenLog(path.display().to_string()));
        }
        _ => {}
    }
}

pub fn show(ui: &mut Ui, app: &mut MpApp) {
    ui.horizontal_wrapped(|ui| {
        if common::action_button(ui, tr("📂 Open log…")).clicked() {
            app.files
                .pick(FilePurpose::OpenLog, false, "", common::LOG_FILTERS);
        }
        if app.logs.loading {
            ui.spinner();
            ui.label(tr("Parsing…"));
        }
        if let Some(d) = &app.logs.log {
            ui.label(
                RichText::new(format!(
                    "{}  —  {}  —  {} message types",
                    d.path,
                    crate::units::format_duration(d.duration_s),
                    d.messages.len()
                ))
                .color(MUTED),
            );
        }
    });
    ui.separator();
    egui::Panel::right("logs_vehicle")
        .resizable(true)
        .default_size(280.0)
        .show(ui, |ui| vehicle_logs(ui, app));
    egui::Panel::left("logs_tree")
        .resizable(true)
        .default_size(240.0)
        .show(ui, |ui| tree(ui, app));
    egui::CentralPanel::default_margins().show(ui, |ui| {
        let Some(d) = app.logs.log.clone() else {
            ui.add_space(40.0);
            ui.vertical_centered(|ui| {
                ui.label(RichText::new(tr("Open a DataFlash (.bin / .log) or telemetry (.tlog) log, or download one from the vehicle.")).size(15.0).color(MUTED));
            });
            return;
        };
        let series = app.logs.series(4000);
        let plot_h = (ui.available_height() * 0.62).max(160.0);
        Plot::new("log_plot").height(plot_h).legend(Legend::default()).x_axis_label("time (s)").show(ui, |pu| {
            for (i, (name, pts)) in series.into_iter().enumerate() {
                pu.line(Line::new(name, pts).color(PLOT_COLORS[i % PLOT_COLORS.len()]).width(1.4));
            }
        });
        common::section(ui, tr("Automatic analysis"));
        egui::ScrollArea::vertical().id_salt("analysis").show(ui, |ui| {
            egui::Grid::new("analysis").num_columns(3).striped(true).show(ui, |ui| {
                for a in &d.analysis {
                    ui.label(RichText::new(format!("{} {}", check_icon(a.state), a.check)).strong().color(check_color(a.state)));
                    ui.label(RichText::new(format!("{:?}", a.state)).color(check_color(a.state)));
                    ui.label(&a.detail);
                    ui.end_row();
                }
            });
        });
    });
}

fn tree(ui: &mut Ui, app: &mut MpApp) {
    ui.add(
        egui::TextEdit::singleline(&mut app.logs.filter).hint_text(tr("filter messages/fields")),
    );
    if !app.logs.selected.is_empty() && ui.small_button(tr("Clear plot")).clicked() {
        app.logs.selected.clear();
    }
    let Some(d) = app.logs.log.clone() else {
        return;
    };
    let f = app.logs.filter.to_lowercase();
    egui::ScrollArea::vertical()
        .id_salt("log_tree")
        .show(ui, |ui| {
            for mt in &d.messages {
                let msg_match = f.is_empty() || mt.name.to_lowercase().contains(&f);
                let fields: Vec<_> = mt
                    .fields
                    .iter()
                    .filter(|x| msg_match || x.name.to_lowercase().contains(&f))
                    .collect();
                if fields.is_empty() {
                    continue;
                }
                let n_sel = mt
                    .fields
                    .iter()
                    .filter(|x| {
                        app.logs
                            .selected
                            .contains(&(mt.name.clone(), x.name.clone()))
                    })
                    .count();
                let title = if n_sel > 0 {
                    RichText::new(format!("{} ({n_sel})", mt.name)).color(OK)
                } else {
                    RichText::new(&mt.name)
                };
                egui::CollapsingHeader::new(title)
                    .id_salt(("lm", &mt.name))
                    .default_open(!f.is_empty())
                    .show(ui, |ui| {
                        for fld in fields {
                            let mut on = app
                                .logs
                                .selected
                                .contains(&(mt.name.clone(), fld.name.clone()));
                            let label = if fld.unit.is_empty() {
                                format!("{} ({} pts)", fld.name, fld.data.len())
                            } else {
                                format!("{} [{}] ({} pts)", fld.name, fld.unit, fld.data.len())
                            };
                            if ui.checkbox(&mut on, label).changed() {
                                app.logs.toggle(&mt.name, &fld.name);
                            }
                        }
                    });
            }
        });
}

fn vehicle_logs(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, tr("Logs on vehicle"));
    ui.horizontal(|ui| {
        if ui
            .add_enabled(app.connected(), egui::Button::new(tr("⟳ List logs")))
            .clicked()
        {
            app.send(Command::ListLogs);
        }
    });
    if let Some((id, f)) = app.snap.log_download {
        ui.add(
            egui::ProgressBar::new(f)
                .text(format!("Downloading log {id} {:.0}%", f * 100.0))
                .animate(true),
        );
    }
    if !app.connected() {
        ui.label(RichText::new(tr("Connect to list onboard logs")).color(MUTED));
    }
    let list = app.snap.log_list.clone();
    egui::ScrollArea::vertical()
        .id_salt("vlogs")
        .show(ui, |ui| {
            egui::Grid::new("vlogs")
                .num_columns(4)
                .striped(true)
                .show(ui, |ui| {
                    for l in &list {
                        ui.label(format!("#{}", l.id));
                        ui.label(&l.date);
                        ui.label(crate::units::format_bytes(l.size_bytes));
                        if ui
                            .add_enabled(
                                app.snap.log_download.is_none(),
                                egui::Button::new("⬇").small(),
                            )
                            .on_hover_text(tr("Download and save"))
                            .clicked()
                        {
                            app.files.pick(
                                FilePurpose::DownloadLogTo(l.id),
                                true,
                                &format!("log_{}.log", l.id),
                                common::LOG_FILTERS,
                            );
                        }
                        ui.end_row();
                    }
                });
        });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::backend::{LogField, LogMessageType};

    fn log() -> Arc<LogData> {
        let data: Vec<[f64; 2]> = (0..1000)
            .map(|i| [i as f64 * 0.1, (i as f64 * 0.05).sin()])
            .collect();
        Arc::new(LogData {
            path: "x.log".into(),
            duration_s: 100.0,
            messages: vec![LogMessageType {
                name: "ATT".into(),
                fields: vec![
                    LogField {
                        name: "Roll".into(),
                        unit: "deg".into(),
                        data: data.clone(),
                    },
                    LogField {
                        name: "Pitch".into(),
                        unit: "deg".into(),
                        data,
                    },
                ],
            }],
            analysis: vec![],
        })
    }

    #[test]
    fn decimate_keeps_extremes() {
        let data: Vec<[f64; 2]> = (0..10_000)
            .map(|i| [i as f64, if i == 5000 { 100.0 } else { (i % 7) as f64 }])
            .collect();
        let d = decimate(&data, 200);
        assert!(d.len() <= 210);
        assert!(d.iter().any(|p| p[1] == 100.0));
        assert!(d.windows(2).all(|w| w[0][0] <= w[1][0]));
        assert_eq!(decimate(&data[..10], 200).len(), 10);
    }

    #[test]
    fn default_selection_and_toggle() {
        let mut s = LogsState::default();
        s.set_log(log());
        assert!(s.selected.contains(&("ATT".into(), "Roll".into())));
        s.toggle("ATT", "Pitch");
        assert_eq!(s.series(100).len(), 2);
        s.toggle("ATT", "Pitch");
        assert_eq!(s.series(100).len(), 1);
        s.toggle("NOPE", "X");
        assert_eq!(s.series(100).len(), 1);
    }
}
