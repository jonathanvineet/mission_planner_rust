//! Top-level application: tab bar, connection picker, status bar, event routing, shortcuts,
//! settings persistence, confirmations.

use crate::backend::{
    Backend, BackendEvent, BackendSnapshot, Command, ConnectionKind, ConnectionRequest, LinkState,
    MissionKind, ParamSet, ToastLevel,
};
use crate::i18n::tr;
use crate::settings::{ConnKindSetting, Settings, SettingsStore};
use crate::ui::common::{
    self, BAD, FileDialogs, FileResult, MP_GREEN, OK, PanelGuard, Toasts, WARN,
};
use crate::ui::{config, data, gnss, help, logs, plan, setup, sim};
use egui::{Color32, Key, KeyboardShortcut, Modifiers, RichText, Ui};
use std::sync::Arc;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tab {
    Data,
    Plan,
    Setup,
    Config,
    Simulation,
    GnssDenied,
    Logs,
    Tools,
    Help,
}

impl Tab {
    pub const ALL: [Tab; 9] = [
        Tab::Data,
        Tab::Plan,
        Tab::Setup,
        Tab::Config,
        Tab::Simulation,
        Tab::GnssDenied,
        Tab::Logs,
        Tab::Tools,
        Tab::Help,
    ];
    pub fn label(self) -> &'static str {
        match self {
            Tab::Data => "DATA",
            Tab::Plan => "PLAN",
            Tab::Setup => "SETUP",
            Tab::Config => "CONFIG",
            Tab::Simulation => "SIMULATION",
            Tab::GnssDenied => "GNSS-DENIED",
            Tab::Logs => "LOGS",
            Tab::Tools => "TOOLS",
            Tab::Help => "HELP",
        }
    }
    pub fn icon(self) -> &'static str {
        match self {
            Tab::Data => "✈",
            Tab::Plan => "🗺",
            Tab::Setup => "🔧",
            Tab::Config => "⚙",
            Tab::Simulation => "🖥",
            Tab::GnssDenied => "📡",
            Tab::Logs => "📄",
            Tab::Tools => "🛠",
            Tab::Help => "❓",
        }
    }
    pub fn from_label(s: &str) -> Tab {
        Tab::ALL
            .into_iter()
            .find(|t| t.label() == s)
            .unwrap_or(Tab::Data)
    }
}

pub const BAUDS: [u32; 12] = [
    0, 1200, 2400, 4800, 9600, 19200, 38400, 57600, 111100, 115200, 460800, 921600,
];

/// Pending yes/no confirmation; `commands` are sent on Yes.
pub struct Confirm {
    pub title: String,
    pub text: String,
    pub commands: Vec<Command>,
}

pub struct MpApp {
    pub backend: Box<dyn Backend>,
    pub snap: Arc<BackendSnapshot>,
    pub params: Arc<ParamSet>,
    pub settings: Settings,
    store: SettingsStore,
    saved_settings: Settings,
    settings_changed_at: Option<f64>,
    pub tab: Tab,
    pub toasts: Toasts,
    pub guard: PanelGuard,
    pub files: FileDialogs,
    pub tiles: Option<walkers::HttpTiles>,
    pub confirm: Option<Confirm>,
    pub data: data::DataState,
    pub plan: plan::PlanState,
    pub setup: setup::SetupState,
    pub config: config::ConfigState,
    pub sim: sim::SimState,
    pub gnss: gnss::GnssState,
    pub logs: logs::LogsState,
    pub help: help::HelpState,
    pub tools: crate::ui::tools::ToolsState,
    was_connected: bool,
    theme_applied: bool,
    want_tiles: bool,
    pub now: f64,
    speech: Box<dyn crate::speech::Speech>,
    announcer: crate::speech::Announcer,
}

impl MpApp {
    /// `want_tiles = false` keeps the map offline (headless tests).
    pub fn new(backend: Box<dyn Backend>, store: SettingsStore, want_tiles: bool) -> Self {
        let settings = store.load();
        let snap = backend.snapshot();
        let params = backend.params();
        let tab = Tab::from_label(&settings.last_tab);
        let plan = plan::PlanState::new(&settings);
        MpApp {
            backend,
            snap,
            params,
            saved_settings: settings.clone(),
            data: data::DataState::default(),
            plan,
            setup: setup::SetupState::default(),
            config: config::ConfigState::default(),
            sim: sim::SimState::default(),
            gnss: gnss::GnssState::new(&settings),
            logs: logs::LogsState::default(),
            help: help::HelpState::default(),
            tools: crate::ui::tools::ToolsState::default(),
            settings,
            store,
            settings_changed_at: None,
            tab,
            toasts: Toasts::default(),
            guard: PanelGuard::default(),
            files: FileDialogs::default(),
            tiles: None,
            confirm: None,
            was_connected: false,
            theme_applied: false,
            want_tiles,
            now: 0.0,
            speech: Box::new(crate::speech::NoSpeech),
            announcer: crate::speech::Announcer::default(),
        }
    }

    pub fn send(&self, cmd: Command) {
        self.backend.send(cmd);
    }

    pub fn ask(
        &mut self,
        title: impl Into<String>,
        text: impl Into<String>,
        commands: Vec<Command>,
    ) {
        self.confirm = Some(Confirm {
            title: title.into(),
            text: text.into(),
            commands,
        });
    }

    pub fn connected(&self) -> bool {
        self.snap.link.state == LinkState::Connected
    }

    pub fn connection_request(&self) -> ConnectionRequest {
        let s = &self.settings;
        let kind = match s.conn_kind {
            ConnKindSetting::Serial => ConnectionKind::Serial {
                port: s.serial_port.clone(),
                baud: (s.baud != 0).then_some(s.baud),
            },
            ConnKindSetting::Udp => ConnectionKind::Udp { port: s.port },
            ConnKindSetting::UdpClient => ConnectionKind::UdpClient {
                host: s.host.clone(),
                port: s.port,
            },
            ConnKindSetting::Tcp => ConnectionKind::Tcp {
                host: s.host.clone(),
                port: s.port,
            },
            ConnKindSetting::TcpServer => ConnectionKind::TcpServer { port: s.port },
        };
        ConnectionRequest {
            kind,
            target_sysid: s.target_sysid,
        }
    }

    /// Pull snapshots and route one-shot events. Called once per frame.
    /// Install a text-to-speech implementation (the default speaks nothing).
    pub fn set_speech(&mut self, speech: Box<dyn crate::speech::Speech>) {
        self.speech = speech;
    }

    pub fn pump_backend(&mut self) {
        self.snap = self.backend.snapshot();
        let phrases = self.announcer.update(&self.snap, &self.settings.units);
        if self.settings.speech {
            for p in &phrases {
                self.speech.say(p);
            }
        }
        let p = self.backend.params();
        if p.generation != self.params.generation
            || p.entries.len() != self.params.entries.len()
            || p.fetching != self.params.fetching
        {
            self.params = p;
        }
        let connected = self.connected();
        if connected && !self.was_connected {
            for k in [MissionKind::Mission, MissionKind::Fence, MissionKind::Rally] {
                self.send(Command::ReadMission(k));
            }
            self.plan.auto_read = true;
        }
        self.was_connected = connected;
        for ev in self.backend.drain_events() {
            self.route_event(ev);
        }
        for r in self.files.poll() {
            self.route_file(r);
        }
    }

    fn route_event(&mut self, ev: BackendEvent) {
        match ev {
            BackendEvent::Toast { level, text } => self.toasts.push(level, text),
            BackendEvent::MissionDownloaded { kind, rows, home } => {
                let n = rows.len();
                self.plan.on_downloaded(kind, rows, home);
                if !self.plan.auto_read || kind == MissionKind::Mission {
                    self.toasts.ok(format!(
                        "Read {n} {} items from vehicle",
                        kind.label().to_lowercase()
                    ));
                }
            }
            BackendEvent::MissionUploaded { kind, count } => {
                self.plan.editor.dirty = false;
                self.toasts.ok(format!(
                    "Wrote {count} {} items",
                    kind.label().to_lowercase()
                ));
            }
            BackendEvent::ParamWritten { name, ok } => {
                self.config.on_param_written(&name, ok, &mut self.toasts)
            }
            BackendEvent::LogOpened(d) => {
                self.toasts.ok(format!("Opened log {}", d.path));
                self.logs.set_log(d);
                self.tab = Tab::Logs;
            }
            BackendEvent::LogDownloaded { id, path } => {
                self.toasts.ok(format!("Log {id} saved to {path}"))
            }
            BackendEvent::CommandResult { what, ok, text } => {
                self.toasts.push(
                    if ok {
                        ToastLevel::Success
                    } else {
                        ToastLevel::Error
                    },
                    format!("{what}: {text}"),
                );
            }
        }
    }

    fn route_file(&mut self, r: FileResult) {
        use common::FilePurpose as P;
        let purpose = match &r {
            FileResult::Opened { purpose, .. }
            | FileResult::Saved { purpose, .. }
            | FileResult::Picked { purpose, .. } => *purpose,
        };
        if let FileResult::Saved { path, result, .. } = &r {
            match result {
                Ok(()) => self.toasts.ok(format!("Saved {}", path.display())),
                Err(e) => self
                    .toasts
                    .error(format!("Could not save {}: {e}", path.display())),
            }
            return;
        }
        match purpose {
            P::LoadMission | P::LoadPlan | P::LoadKml | P::LoadPoly | P::LoadFence => {
                plan::on_file(self, r)
            }
            P::LoadParams | P::CompareParams => config::on_file(self, r),
            P::OpenLog | P::DownloadLogTo(_) => logs::on_file(self, r),
            P::PlayTlog => data::on_file(self, r),
            P::FloorPlan => gnss::on_file(self, r),
            P::SikFirmware | P::CanFirmware(..) => crate::ui::hardware::on_file(self, r),
            P::ScriptUpload | P::GeotagLog | P::GeotagFolder | P::GeotagExport => {
                crate::ui::tools::on_file(self, r)
            }
            _ => {}
        }
    }

    fn shortcuts(&mut self, ctx: &egui::Context) {
        let typing = ctx.egui_wants_keyboard_input();
        let pressed = |m: Modifiers, k: Key| {
            ctx.input_mut(|i| i.consume_shortcut(&KeyboardShortcut::new(m, k)))
        };
        let tabs = [
            Key::Num1,
            Key::Num2,
            Key::Num3,
            Key::Num4,
            Key::Num5,
            Key::Num6,
            Key::Num7,
            Key::Num8,
            Key::Num9,
        ];
        for (i, k) in tabs.iter().enumerate() {
            if pressed(Modifiers::COMMAND, *k) {
                if let Some(t) = Tab::ALL.get(i) {
                    self.tab = *t;
                }
            }
        }
        if pressed(Modifiers::NONE, Key::F1) {
            self.tab = Tab::Help;
        }
        // Mission Planner's Ctrl-F opens the hidden tools menu
        if pressed(Modifiers::COMMAND, Key::F) {
            self.tab = Tab::Tools;
        }
        if typing {
            return;
        }
        if self.tab == Tab::Plan {
            if pressed(Modifiers::COMMAND, Key::Z) {
                self.plan.editor.undo();
            }
            if pressed(Modifiers::COMMAND, Key::Y)
                || pressed(Modifiers::COMMAND | Modifiers::SHIFT, Key::Z)
            {
                self.plan.editor.redo();
            }
            if pressed(Modifiers::COMMAND, Key::S) {
                plan::save_mission(self);
            }
            if pressed(Modifiers::COMMAND, Key::O) {
                plan::load_mission(self);
            }
            if pressed(Modifiers::NONE, Key::Delete) {
                plan::delete_selected(self);
            }
        }
        if pressed(Modifiers::NONE, Key::F5) {
            self.send(Command::RefreshParams);
        }
        if pressed(Modifiers::COMMAND, Key::R) {
            self.send(Command::ReadMission(self.plan.kind));
        }
        if pressed(Modifiers::COMMAND, Key::D) {
            if self.connected() {
                self.send(Command::Disconnect);
            } else {
                let req = self.connection_request();
                self.send(Command::Connect(req));
            }
        }
    }

    fn persist(&mut self, ctx: &egui::Context) {
        if let Some(r) = ctx.input(|i| i.viewport().inner_rect) {
            let sz = [r.width().round(), r.height().round()];
            if sz[0] > 200.0 && sz[1] > 200.0 {
                self.settings.window_size = sz;
            }
        }
        self.settings.last_tab = self.tab.label().to_owned();
        if self.settings != self.saved_settings {
            let since = *self.settings_changed_at.get_or_insert(self.now);
            if self.now - since > 1.5 {
                if let Err(e) = self.store.save(&self.settings) {
                    self.toasts.error(format!("Could not save settings: {e}"));
                }
                self.saved_settings = self.settings.clone();
                self.settings_changed_at = None;
            }
        } else {
            self.settings_changed_at = None;
        }
    }

    pub fn save_settings_now(&mut self) {
        if let Err(e) = self.store.save(&self.settings) {
            log::warn!("settings save failed: {e}");
        }
        self.saved_settings = self.settings.clone();
    }

    /// Draw one frame (everything inside the root `Ui`).
    pub fn ui(&mut self, ui: &mut Ui) {
        let _language = self.settings.language.activate();
        let ctx = ui.ctx().clone();
        self.now = ctx.input(|i| i.time);
        if !self.theme_applied {
            common::apply_theme(&ctx, self.settings.ui_scale);
            self.theme_applied = true;
        }
        if self.want_tiles && self.settings.map_online && self.tiles.is_none() {
            self.tiles = Some(crate::ui::map::make_tiles(&ctx));
        }
        if !self.settings.map_online {
            self.tiles = None;
        }
        self.pump_backend();
        self.shortcuts(&ctx);

        egui::Panel::top("top_bar").show(ui, |ui| self.top_bar(ui));
        egui::Panel::bottom("status_bar").show(ui, |ui| self.status_bar(ui));
        egui::CentralPanel::default_margins().show(ui, |ui| {
            let tab = self.tab;
            let mut guard = std::mem::take(&mut self.guard);
            guard.show(ui, tab.label(), |ui| match tab {
                Tab::Data => data::show(ui, self),
                Tab::Plan => plan::show(ui, self),
                Tab::Setup => setup::show(ui, self),
                Tab::Config => config::show(ui, self),
                Tab::Simulation => sim::show(ui, self),
                Tab::GnssDenied => gnss::show(ui, self),
                Tab::Logs => logs::show(ui, self),
                Tab::Tools => crate::ui::tools::show(ui, self),
                Tab::Help => help::show(ui, self),
            });
            self.guard = guard;
        });
        self.confirm_dialog(&ctx);
        self.toasts.show(&ctx);
        self.persist(&ctx);
        // live data: repaint at ~20 Hz while connected
        ctx.request_repaint_after(std::time::Duration::from_millis(if self.connected() {
            50
        } else {
            250
        }));
    }

    fn confirm_dialog(&mut self, ctx: &egui::Context) {
        let Some(c) = &self.confirm else { return };
        let mut answer = None;
        egui::Modal::new(egui::Id::unique("confirm")).show(ctx, |ui| {
            ui.set_max_width(420.0);
            ui.heading(tr(&c.title));
            ui.label(tr(&c.text));
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                if common::action_button(ui, tr("Yes")).clicked() {
                    answer = Some(true);
                }
                if ui.button(tr("Cancel")).clicked() || ui.input(|i| i.key_pressed(Key::Escape)) {
                    answer = Some(false);
                }
            });
        });
        match answer {
            Some(true) => {
                if let Some(c) = self.confirm.take() {
                    for cmd in c.commands {
                        self.send(cmd);
                    }
                }
            }
            Some(false) => self.confirm = None,
            None => {}
        }
    }

    fn top_bar(&mut self, ui: &mut Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.label(
                RichText::new("Mission Planner")
                    .strong()
                    .color(MP_GREEN)
                    .size(16.0),
            );
            ui.label(RichText::new("RS").color(Color32::WHITE).size(16.0));
            ui.separator();
            for t in Tab::ALL {
                let sel = self.tab == t;
                let txt = RichText::new(format!("{} {}", t.icon(), tr(t.label())))
                    .strong()
                    .color(if sel { Color32::BLACK } else { Color32::WHITE });
                let b = egui::Button::new(txt)
                    .fill(if sel { MP_GREEN } else { Color32::TRANSPARENT })
                    .min_size(egui::vec2(0.0, 30.0));
                let r = ui.add(b);
                // badge for GNSS-DENIED when there are unacknowledged critical alerts
                if t == Tab::GnssDenied
                    && self
                        .snap
                        .alerts
                        .iter()
                        .any(|a| !a.acknowledged && a.level == crate::backend::AlertLevel::Critical)
                {
                    ui.painter().circle_filled(
                        r.rect.right_top() + egui::vec2(-4.0, 4.0),
                        4.0,
                        BAD,
                    );
                }
                if r.clicked() {
                    self.tab = t;
                }
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                self.connection_picker(ui)
            });
        });
    }

    fn connection_picker(&mut self, ui: &mut Ui) {
        let connected = self.connected();
        let connecting = self.snap.link.state == LinkState::Connecting;
        let label = if connected {
            tr("⏏ DISCONNECT")
        } else if connecting {
            tr("… CONNECTING")
        } else {
            tr("🔌 CONNECT")
        };
        let b = egui::Button::new(RichText::new(label).strong().color(Color32::BLACK))
            .fill(if connected { WARN } else { MP_GREEN })
            .min_size(egui::vec2(120.0, 30.0));
        if ui.add(b).on_hover_text("Ctrl+D").clicked() {
            if connected || connecting {
                self.send(Command::Disconnect);
            } else {
                let req = self.connection_request();
                self.send(Command::Connect(req));
            }
        }
        // sysid
        let seen = self.snap.link.sysids_seen.clone();
        let cur = self.settings.target_sysid;
        egui::ComboBox::from_id_salt("sysid")
            .width(60.0)
            .selected_text(
                cur.map(|s| format!("ID {s}"))
                    .unwrap_or_else(|| tr("ID any").into()),
            )
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut self.settings.target_sysid, None, tr("any"));
                for s in seen
                    .iter()
                    .copied()
                    .chain(1..=10u8)
                    .collect::<std::collections::BTreeSet<_>>()
                {
                    if ui
                        .selectable_value(&mut self.settings.target_sysid, Some(s), format!("{s}"))
                        .clicked()
                    {
                        self.backend.send(Command::SelectSysid(s));
                    }
                }
            });
        let s = &mut self.settings;
        match s.conn_kind {
            ConnKindSetting::Serial => {
                egui::ComboBox::from_id_salt("baud")
                    .width(80.0)
                    .selected_text(if s.baud == 0 {
                        "AUTO".to_owned()
                    } else {
                        s.baud.to_string()
                    })
                    .show_ui(ui, |ui| {
                        for b in BAUDS {
                            ui.selectable_value(
                                &mut s.baud,
                                b,
                                if b == 0 {
                                    "AUTO".to_owned()
                                } else {
                                    b.to_string()
                                },
                            );
                        }
                    });
                let ports = self.snap.serial_ports.clone();
                if s.serial_port.is_empty() {
                    if let Some(p) = ports.first() {
                        s.serial_port = p.name.clone();
                    }
                }
                let r = egui::ComboBox::from_id_salt("port")
                    .width(170.0)
                    .selected_text(s.serial_port.clone())
                    .show_ui(ui, |ui| {
                        for p in &ports {
                            ui.selectable_value(
                                &mut s.serial_port,
                                p.name.clone(),
                                format!("{} — {}", p.name, p.description),
                            );
                        }
                        if ports.is_empty() {
                            ui.label(tr("No serial ports found"));
                        }
                    });
                if r.response.clicked() {
                    self.backend.send(Command::RefreshPorts);
                }
            }
            ConnKindSetting::Udp | ConnKindSetting::TcpServer => {
                ui.add(
                    egui::DragValue::new(&mut s.port)
                        .range(1..=65535)
                        .prefix("port "),
                );
            }
            ConnKindSetting::UdpClient | ConnKindSetting::Tcp => {
                ui.add(
                    egui::DragValue::new(&mut s.port)
                        .range(1..=65535)
                        .prefix(":"),
                );
                ui.add(
                    egui::TextEdit::singleline(&mut s.host)
                        .desired_width(110.0)
                        .hint_text("host"),
                );
            }
        }
        egui::ComboBox::from_id_salt("conn_kind")
            .width(90.0)
            .selected_text(s.conn_kind.label())
            .show_ui(ui, |ui| {
                for k in ConnKindSetting::ALL {
                    ui.selectable_value(&mut s.conn_kind, k, k.label());
                }
            });
    }

    fn status_bar(&mut self, ui: &mut Ui) {
        let l = &self.snap.link;
        let v = &self.snap.vehicle;
        ui.horizontal(|ui| {
            let (txt, col) = match &l.state {
                LinkState::Connected => (tr("● Connected"), OK),
                LinkState::Connecting => (tr("● Connecting"), WARN),
                LinkState::Disconnected => (tr("● Disconnected"), Color32::GRAY),
                LinkState::Error(_) => (tr("● Link error"), BAD),
            };
            ui.label(RichText::new(txt).color(col));
            if let LinkState::Error(e) = &l.state {
                ui.label(RichText::new(e).color(BAD));
            }
            ui.label(&l.description);
            ui.separator();
            ui.label(format!(
                "rx {:.1} kB/s  tx {:.2} kB/s  loss {:.1}%  {} pkts",
                l.rx_bytes_per_s / 1000.0,
                l.tx_bytes_per_s / 1000.0,
                l.loss_pct,
                l.packets_rx
            ));
            if let Some(hb) = l.since_heartbeat_s {
                ui.label(RichText::new(format!("hb {hb:.1}s")).color(if hb > 3.0 {
                    BAD
                } else {
                    Color32::GRAY
                }));
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(
                    RichText::new(format!("backend: {}", self.backend.name())).color(Color32::GRAY),
                );
                if v.connected {
                    ui.separator();
                    ui.label(format!("{:.1} V", v.battery.voltage));
                    ui.label(format!(
                        "GPS {} {}",
                        v.gps[0].fix_label(),
                        v.gps[0].satellites
                    ));
                    ui.label(RichText::new(&v.mode).strong());
                    ui.label(
                        RichText::new(if v.armed { tr("ARMED") } else { tr("DISARMED") })
                            .color(if v.armed { BAD } else { OK })
                            .strong(),
                    );
                    ui.label(format!("{} #{}", v.vehicle_type.label(), v.sysid));
                }
            });
        });
    }
}

impl eframe::App for MpApp {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        self.ui(ui);
    }
}

impl Drop for MpApp {
    fn drop(&mut self) {
        if self.settings != self.saved_settings {
            self.save_settings_now();
        }
    }
}
