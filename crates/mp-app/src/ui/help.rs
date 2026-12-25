//! HELP screen: shortcuts, about, diagnostics.

use super::common::{self, MP_GREEN, MUTED};
use crate::app::MpApp;
use crate::i18n::tr;
use egui::{RichText, Ui};

#[derive(Default)]
pub struct HelpState {
    pub show_diag: bool,
}

pub const SHORTCUTS: [(&str, &str); 13] = [
    ("Ctrl/Cmd + 1…8", "Switch tab (DATA … HELP)"),
    ("F1", "Help"),
    ("Ctrl/Cmd + D", "Connect / disconnect"),
    ("F5", "Refresh parameters"),
    ("Ctrl/Cmd + R", "Read mission from vehicle"),
    ("Ctrl/Cmd + S", "Save mission to file (PLAN)"),
    ("Ctrl/Cmd + O", "Load mission file (PLAN)"),
    ("Ctrl/Cmd + Z", "Undo (PLAN)"),
    ("Ctrl/Cmd + Y / Shift+Z", "Redo (PLAN)"),
    ("Delete", "Delete selected waypoint (PLAN)"),
    (
        "Right click map",
        "Fly to here / Set home / insert waypoint",
    ),
    ("Scroll / drag", "Zoom / pan map and plots"),
    ("Double click map", "Zoom in"),
];

pub fn show(ui: &mut Ui, app: &mut MpApp) {
    egui::ScrollArea::vertical().show(ui, |ui| {
        ui.label(RichText::new("Mission Planner RS").size(26.0).strong().color(MP_GREEN));
        ui.label(format!("Version {} — a Rust rebuild of ArduPilot Mission Planner. GPL-3.0.", env!("CARGO_PKG_VERSION")));
        ui.label(RichText::new(tr("Not affiliated with or endorsed by the original Mission Planner project. Always test with props off and in simulation first.")).color(MUTED));
        common::section(ui, tr("Keyboard shortcuts"));
        egui::Grid::new("shortcuts").num_columns(2).striped(true).show(ui, |ui| {
            for (k, d) in SHORTCUTS {
                ui.label(RichText::new(tr(k)).monospace().strong());
                ui.label(tr(d));
                ui.end_row();
            }
        });
        common::section(ui, tr("Getting started"));
        for line in [
            tr("1. Pick a connection (serial port + baud, UDP 14550, TCP 5760 …) in the top bar and press Connect."),
            tr("2. No hardware? Open SIMULATION and start the built-in simulator, then connect."),
            tr("3. DATA shows the HUD, map and live status. Right-click the map to fly there in Guided mode."),
            tr("4. PLAN: click the map to add waypoints, drag to move, then Write to send them to the vehicle."),
            "5. GNSS-DENIED: configure EKF source sets, check estimator health and run the pre-arm checklist before flying without GPS.",
        ] {
            ui.label(tr(line));
        }
        common::section(ui, tr("Links"));
        ui.hyperlink_to(tr("ArduPilot documentation"), "https://ardupilot.org/copter/");
        ui.hyperlink_to("GPS / Non-GPS transitions (EKF source sets)", "https://ardupilot.org/copter/docs/common-non-gps-to-gps.html");
        ui.hyperlink_to("Mission Planner (original)", "https://ardupilot.org/planner/");
        common::section(ui, tr("Diagnostics"));
        ui.checkbox(&mut app.help.show_diag, tr("Show diagnostics"));
        if app.help.show_diag {
            let s = &app.snap;
            egui::Grid::new("diag").num_columns(2).show(ui, |ui| {
                let rows = [
                    (tr("Backend"), app.backend.name().to_owned()),
                    (tr("Link"), format!("{:?}", s.link.state)),
                    (tr("Packets rx / lost"), format!("{} / {}", s.link.packets_rx, s.link.packets_lost)),
                    (tr("Parameters"), format!("{} (gen {})", app.params.entries.len(), app.params.generation)),
                    (tr("Backend time"), crate::units::format_duration(s.time_s)),
                    (tr("Settings file"), crate::settings::config_dir().map(|d| d.display().to_string()).unwrap_or_else(|| "-".into())),
                    (tr("Map tile cache"), crate::settings::cache_dir().map(|d| d.display().to_string()).unwrap_or_else(|| "-".into())),
                ];
                for (k, v) in rows {
                    ui.label(RichText::new(tr(k)).color(MUTED));
                    ui.label(v);
                    ui.end_row();
                }
            });
        }
    });
}
