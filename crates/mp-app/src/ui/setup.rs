//! SETUP screen (Mission Planner "Initial Setup").

use super::common::{self, BAD, MP_GREEN, MUTED, OK, WARN, check_icon};
use super::config::param_row;
use crate::app::MpApp;
use crate::backend::{AccelPosition, CheckState, Command, CompassCalStatus};
use egui::{Align2, Color32, FontId, Pos2, RichText, Sense, Stroke, Ui, pos2, vec2};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SetupPage {
    Firmware,
    Frame,
    Accel,
    Compass,
    Radio,
    Esc,
    FlightModes,
    Failsafe,
    Battery,
    Rangefinder,
    Airspeed,
    OpticalFlow,
    Gps,
    Serial,
    Can,
    Osd,
    MotorTest,
}

impl SetupPage {
    pub const MANDATORY: [SetupPage; 8] = [
        SetupPage::Frame,
        SetupPage::Accel,
        SetupPage::Compass,
        SetupPage::Radio,
        SetupPage::Esc,
        SetupPage::FlightModes,
        SetupPage::Failsafe,
        SetupPage::Firmware,
    ];
    pub const OPTIONAL: [SetupPage; 9] = [
        SetupPage::Battery,
        SetupPage::Rangefinder,
        SetupPage::Airspeed,
        SetupPage::OpticalFlow,
        SetupPage::Gps,
        SetupPage::Serial,
        SetupPage::Can,
        SetupPage::Osd,
        SetupPage::MotorTest,
    ];
    pub fn label(self) -> &'static str {
        match self {
            SetupPage::Firmware => "Install Firmware",
            SetupPage::Frame => "Frame Type",
            SetupPage::Accel => "Accel Calibration",
            SetupPage::Compass => "Compass",
            SetupPage::Radio => "Radio Calibration",
            SetupPage::Esc => "ESC Calibration",
            SetupPage::FlightModes => "Flight Modes",
            SetupPage::Failsafe => "FailSafe",
            SetupPage::Battery => "Battery Monitor",
            SetupPage::Rangefinder => "Rangefinder",
            SetupPage::Airspeed => "Airspeed",
            SetupPage::OpticalFlow => "Optical Flow",
            SetupPage::Gps => "GPS",
            SetupPage::Serial => "Serial Ports",
            SetupPage::Can => "CAN / DroneCAN",
            SetupPage::Osd => "OSD",
            SetupPage::MotorTest => "Motor Test",
        }
    }
}

pub struct SetupState {
    pub page: SetupPage,
    pub motor_throttle: f32,
    pub motor_duration: f32,
}

impl Default for SetupState {
    fn default() -> Self {
        SetupState { page: SetupPage::Frame, motor_throttle: 5.0, motor_duration: 2.0 }
    }
}

/// ArduPilot flight-mode slot (0..=5) for a PWM value on the mode channel.
pub fn flight_mode_slot(pwm: u16) -> usize {
    match pwm {
        0..=1230 => 0,
        1231..=1360 => 1,
        1361..=1490 => 2,
        1491..=1620 => 3,
        1621..=1749 => 4,
        _ => 5,
    }
}

pub fn show(ui: &mut Ui, app: &mut MpApp) {
    egui::Panel::left("setup_nav").resizable(false).exact_size(200.0).show(ui, |ui| {
        egui::ScrollArea::vertical().show(ui, |ui| {
            ui.label(RichText::new("Mandatory Hardware").strong().color(MP_GREEN));
            for p in SetupPage::MANDATORY {
                if ui.add_sized([190.0, 26.0], egui::Button::selectable(app.setup.page == p, p.label())).clicked() {
                    app.setup.page = p;
                }
            }
            ui.add_space(8.0);
            ui.label(RichText::new("Optional Hardware").strong().color(MP_GREEN));
            for p in SetupPage::OPTIONAL {
                if ui.add_sized([190.0, 26.0], egui::Button::selectable(app.setup.page == p, p.label())).clicked() {
                    app.setup.page = p;
                }
            }
        });
    });
    egui::CentralPanel::default_margins().show(ui, |ui| {
        egui::ScrollArea::vertical().id_salt("setup_page").show(ui, |ui| {
            if !app.connected() && app.setup.page != SetupPage::Firmware {
                ui.label(RichText::new("Not connected — values below are not live. Connect to configure the vehicle.").color(WARN));
                ui.separator();
            }
            match app.setup.page {
                SetupPage::Firmware => firmware(ui, app),
                SetupPage::Frame => frame(ui, app),
                SetupPage::Accel => accel(ui, app),
                SetupPage::Compass => compass(ui, app),
                SetupPage::Radio => radio(ui, app),
                SetupPage::Esc => esc(ui, app),
                SetupPage::FlightModes => flight_modes(ui, app),
                SetupPage::Failsafe => failsafe(ui, app),
                SetupPage::Battery => param_page(ui, app, "Battery Monitor", &["BATT_MONITOR", "BATT_CAPACITY", "BATT_VOLT_PIN", "BATT_CURR_PIN", "BATT_VOLT_MULT", "BATT_AMP_PERVLT", "BATT_ARM_VOLT"], Live::Battery),
                SetupPage::Rangefinder => param_page(ui, app, "Rangefinder", &["RNGFND1_TYPE", "RNGFND1_MIN_CM", "RNGFND1_MAX_CM", "RNGFND1_ORIENT", "RNGFND1_GNDCLEAR"], Live::Rangefinder),
                SetupPage::Airspeed => param_page(ui, app, "Airspeed", &["ARSPD_TYPE", "ARSPD_USE", "ARSPD_RATIO"], Live::Airspeed),
                SetupPage::OpticalFlow => param_page(ui, app, "Optical Flow", &["FLOW_TYPE", "FLOW_FXSCALER", "FLOW_FYSCALER", "FLOW_ORIENT_YAW", "EK3_FLOW_DELAY"], Live::None),
                SetupPage::Gps => param_page(ui, app, "GPS", &["GPS_TYPE", "GPS_TYPE2", "GPS_AUTO_SWITCH", "GPS_GNSS_MODE", "GPS_RATE_MS", "GPS_HDOP_GOOD", "GPS_MIN_ELEV"], Live::Gps),
                SetupPage::Serial => serial(ui, app),
                SetupPage::Can => param_page(ui, app, "CAN / DroneCAN", &["CAN_P1_DRIVER", "CAN_P1_BITRATE", "CAN_D1_PROTOCOL", "CAN_D1_UC_NODE"], Live::None),
                SetupPage::Osd => param_page(ui, app, "OSD", &["OSD_TYPE", "OSD_CHAN", "OSD_UNITS"], Live::None),
                SetupPage::MotorTest => motor_test(ui, app),
            }
        });
    });
}

fn firmware(ui: &mut Ui, app: &mut MpApp) {
    let fw = app.snap.firmware.clone();
    common::section(ui, "Install Firmware");
    egui::Grid::new("fw_info").num_columns(2).show(ui, |ui| {
        ui.label("Board");
        ui.label(if fw.board.is_empty() { "unknown (connect via USB)".into() } else { fw.board.clone() });
        ui.end_row();
        ui.label("Installed");
        ui.label(if fw.installed.is_empty() { "-".into() } else { format!("{} ({})", fw.installed, fw.git_hash) });
        ui.end_row();
    });
    if let Some((f, msg)) = &fw.install_progress {
        ui.add(egui::ProgressBar::new(*f).text(format!("{msg} {:.0}%", f * 100.0)).animate(true));
    }
    ui.add_space(8.0);
    ui.horizontal_wrapped(|ui| {
        for opt in fw.available.clone() {
            egui::Frame::new().fill(common::DARKER).corner_radius(6.0).inner_margin(10.0).show(ui, |ui| {
                ui.set_width(180.0);
                ui.vertical_centered(|ui| {
                    ui.label(RichText::new(&opt.vehicle).size(18.0).strong().color(MP_GREEN));
                    ui.label(&opt.version);
                    ui.label(RichText::new(&opt.frame).color(MUTED));
                    if ui.add_enabled(fw.install_progress.is_none(), egui::Button::new("Install")).clicked() {
                        app.ask(
                            "Install firmware",
                            format!("Upload {} {} to the board? Do not unplug until it finishes.", opt.vehicle, opt.version),
                            vec![Command::InstallFirmware(opt.clone())],
                        );
                    }
                });
            });
        }
    });
    ui.add_space(8.0);
    ui.label(RichText::new("Firmware is downloaded from firmware.ardupilot.org by the backend; the UI never blocks during download or flashing.").color(MUTED));
}

fn frame(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, "Frame Class / Type");
    egui::Grid::new("frame").num_columns(3).show(ui, |ui| {
        param_row(ui, app, "FRAME_CLASS", true);
        param_row(ui, app, "FRAME_TYPE", true);
    });
    let ft = app.params.value("FRAME_TYPE").unwrap_or(1.0) as i32;
    ui.add_space(10.0);
    ui.horizontal_wrapped(|ui| {
        for (v, name) in [(0, "Plus"), (1, "X"), (2, "V"), (3, "H")] {
            let (rect, resp) = ui.allocate_exact_size(vec2(120.0, 140.0), Sense::click());
            let p = ui.painter_at(rect);
            p.rect_filled(rect, 6.0, if ft == v { common::MP_GREEN_DARK } else { common::DARKER });
            draw_quad(&p, rect.center() - vec2(0.0, 10.0), v);
            p.text(pos2(rect.center().x, rect.bottom() - 12.0), Align2::CENTER_CENTER, name, FontId::proportional(14.0), Color32::WHITE);
            if resp.clicked() {
                app.send(Command::SetParam { name: "FRAME_TYPE".into(), value: v as f64 });
            }
        }
    });
}

/// Simple quad diagram with motor numbers and spin direction.
fn draw_quad(p: &egui::Painter, c: Pos2, frame_type: i32) {
    let r = 38.0;
    let angles: [f32; 4] = match frame_type {
        0 => [90.0, 270.0, 0.0, 180.0],
        _ => [45.0, 225.0, 315.0, 135.0],
    };
    let squash = if frame_type == 2 { 0.6 } else if frame_type == 3 { 1.0 } else { 1.0 };
    for (i, a) in angles.iter().enumerate() {
        let rad = (a - 90.0).to_radians();
        let m = c + vec2(rad.cos() * r, rad.sin() * r * squash);
        p.line_segment([c, m], Stroke::new(3.0, Color32::GRAY));
        let ccw = i < 2;
        p.circle_stroke(m, 13.0, Stroke::new(2.0, if ccw { OK } else { Color32::from_rgb(0x50, 0x9A, 0xE6) }));
        p.text(m, Align2::CENTER_CENTER, format!("{}", i + 1), FontId::proportional(12.0), Color32::WHITE);
    }
    p.add(egui::Shape::convex_polygon(vec![c + vec2(0.0, -10.0), c + vec2(6.0, 6.0), c + vec2(-6.0, 6.0)], MP_GREEN, Stroke::NONE));
}

fn accel(ui: &mut Ui, app: &mut MpApp) {
    let cal = app.snap.calibration.accel.clone();
    common::section(ui, "Accelerometer Calibration");
    ui.horizontal(|ui| {
        if common::action_button(ui, "Calibrate Level").clicked() {
            app.send(Command::AccelCalLevelOnly);
        }
        ui.label(RichText::new(&app.snap.calibration.level_message).color(OK));
    });
    ui.add_space(8.0);
    ui.horizontal(|ui| {
        if !cal.active {
            if common::action_button(ui, "Calibrate Accel").clicked() {
                app.send(Command::AccelCalStart);
            }
        } else if common::action_button(ui, "Click when Done").clicked() {
            app.send(Command::AccelCalNext);
        }
        ui.label(RichText::new(&cal.message).size(16.0).strong());
    });
    ui.add_space(8.0);
    ui.horizontal_wrapped(|ui| {
        for pos in AccelPosition::ALL {
            let done = cal.completed.contains(&pos);
            let cur = cal.waiting_for == Some(pos);
            let (rect, _) = ui.allocate_exact_size(vec2(110.0, 110.0), Sense::hover());
            let p = ui.painter_at(rect);
            p.rect_filled(rect, 6.0, if cur { common::MP_GREEN_DARK } else { common::DARKER });
            p.rect_stroke(rect, 6.0, Stroke::new(if cur { 2.0 } else { 1.0 }, if done { OK } else { Color32::GRAY }), egui::StrokeKind::Inside);
            draw_accel_pose(&p, rect.center() - vec2(0.0, 10.0), pos);
            let name = format!("{pos:?}");
            p.text(pos2(rect.center().x, rect.bottom() - 12.0), Align2::CENTER_CENTER, format!("{} {name}", if done { "✔" } else { "" }), FontId::proportional(12.0), if done { OK } else { Color32::WHITE });
        }
    });
}

fn draw_accel_pose(p: &egui::Painter, c: Pos2, pos: AccelPosition) {
    // body as a rectangle seen from the side, arrow shows "up"
    let (w, h, rot): (f32, f32, f32) = match pos {
        AccelPosition::Level => (60.0, 14.0, 0.0),
        AccelPosition::Left => (14.0, 60.0, 0.0),
        AccelPosition::Right => (14.0, 60.0, 0.0),
        AccelPosition::NoseDown => (60.0, 14.0, -1.2),
        AccelPosition::NoseUp => (60.0, 14.0, 1.2),
        AccelPosition::Back => (60.0, 14.0, std::f32::consts::PI),
    };
    let corners = [vec2(-w / 2.0, -h / 2.0), vec2(w / 2.0, -h / 2.0), vec2(w / 2.0, h / 2.0), vec2(-w / 2.0, h / 2.0)];
    let (s, co) = rot.sin_cos();
    let pts: Vec<Pos2> = corners.iter().map(|v| c + vec2(v.x * co - v.y * s, v.x * s + v.y * co)).collect();
    p.add(egui::Shape::convex_polygon(pts, Color32::from_gray(160), Stroke::new(1.0, Color32::WHITE)));
    let top = c + vec2(s * -(h / 2.0 + 10.0), co * -(h / 2.0 + 10.0));
    p.circle_filled(top, 4.0, if matches!(pos, AccelPosition::Back) { BAD } else { MP_GREEN });
}

fn compass(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, "Compass");
    egui::Grid::new("compass_params").num_columns(3).show(ui, |ui| {
        for n in ["COMPASS_ENABLE", "COMPASS_USE", "COMPASS_USE2", "COMPASS_USE3", "COMPASS_ORIENT", "COMPASS_AUTODEC", "COMPASS_LEARN", "COMPASS_CAL_FIT"] {
            param_row(ui, app, n, true);
        }
    });
    common::section(ui, "Onboard Mag Calibration");
    let cal = app.snap.calibration.clone();
    ui.horizontal(|ui| {
        if common::action_button(ui, "Start").clicked() {
            app.send(Command::CompassCalStart);
        }
        let any_ok = cal.compass.iter().any(|c| c.status == CompassCalStatus::Success);
        if ui.add_enabled(any_ok, egui::Button::new("Accept")).clicked() {
            app.send(Command::CompassCalAccept);
        }
        if ui.add_enabled(cal.compass_active, egui::Button::new("Cancel")).clicked() {
            app.send(Command::CompassCalCancel);
        }
        if cal.compass_active {
            ui.label("Rotate the vehicle around all axes…");
        }
    });
    egui::Grid::new("compass_cal").num_columns(5).striped(true).show(ui, |ui| {
        for h in ["#", "Device", "Progress", "Status", "Fitness / offsets"] {
            ui.label(RichText::new(h).strong());
        }
        ui.end_row();
        for c in &cal.compass {
            ui.label(format!("{}", c.id + 1));
            ui.label(&c.name);
            ui.add(egui::ProgressBar::new(c.progress_pct / 100.0).desired_width(220.0).text(format!("{:.0}%", c.progress_pct)));
            let (t, col) = match c.status {
                CompassCalStatus::NotStarted => ("not started", MUTED),
                CompassCalStatus::Running => ("running", common::INFO),
                CompassCalStatus::Success => ("success", OK),
                CompassCalStatus::Failed => ("FAILED", BAD),
            };
            ui.label(RichText::new(t).color(col));
            if c.status == CompassCalStatus::Success || c.status == CompassCalStatus::Failed {
                ui.label(format!("fit {:.1}  ofs ({:.0}, {:.0}, {:.0})", c.fitness, c.offsets[0], c.offsets[1], c.offsets[2]));
            } else {
                ui.label("");
            }
            ui.end_row();
        }
    });
}

fn radio(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, "Radio Calibration");
    let rc = app.snap.vehicle.rc_in;
    let cal = app.snap.calibration.radio.clone();
    ui.horizontal(|ui| {
        if !cal.active {
            if common::action_button(ui, "Calibrate Radio").clicked() {
                app.ask("Radio calibration", "Make sure the transmitter is on, the receiver is powered and connected, and the motor power is disconnected. Then move all sticks and switches to their extremes.", vec![Command::RadioCalStart]);
            }
        } else if common::action_button(ui, "Click when Done").clicked() {
            app.send(Command::RadioCalFinish);
        }
        if cal.active {
            ui.label(RichText::new("Move all sticks and switches to their extreme positions").color(WARN));
        }
    });
    let names = ["Roll", "Pitch", "Throttle", "Yaw", "Radio 5", "Radio 6", "Radio 7", "Radio 8", "Radio 9", "Radio 10", "Radio 11", "Radio 12", "Radio 13", "Radio 14", "Radio 15", "Radio 16"];
    egui::Grid::new("rc_bars").num_columns(3).show(ui, |ui| {
        for i in 0..16 {
            ui.label(names[i]);
            let (rect, _) = ui.allocate_exact_size(vec2(360.0, 18.0), Sense::hover());
            let p = ui.painter_at(rect);
            p.rect_filled(rect, 2.0, common::DARKER);
            let x_of = |pwm: u16| rect.left() + (pwm.clamp(800, 2200) as f32 - 800.0) / 1400.0 * rect.width();
            let fill = egui::Rect::from_min_max(rect.left_top(), pos2(x_of(rc[i]), rect.bottom()));
            p.rect_filled(fill, 2.0, MP_GREEN);
            if cal.active && cal.max[i] > cal.min[i] {
                p.line_segment([pos2(x_of(cal.min[i]), rect.top()), pos2(x_of(cal.min[i]), rect.bottom())], Stroke::new(2.0, Color32::RED));
                p.line_segment([pos2(x_of(cal.max[i]), rect.top()), pos2(x_of(cal.max[i]), rect.bottom())], Stroke::new(2.0, Color32::RED));
            }
            p.text(rect.center(), Align2::CENTER_CENTER, format!("{}", rc[i]), FontId::monospace(11.0), Color32::WHITE);
            if cal.active && cal.max[i] > cal.min[i] {
                ui.label(RichText::new(format!("{}–{}", cal.min[i], cal.max[i])).monospace().color(MUTED));
            } else {
                ui.label("");
            }
            ui.end_row();
        }
    });
}

fn esc(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, "ESC Calibration");
    ui.label("1. Remove props.  2. Press Calibrate ESCs.  3. Disconnect battery and USB.  4. Reconnect the battery — ESCs learn max then min throttle.  5. Reboot.");
    ui.horizontal(|ui| {
        if common::action_button(ui, "Calibrate ESCs").clicked() {
            app.ask("ESC calibration", "Props removed? The vehicle will enter ESC calibration on next power-up.", vec![Command::EscCalStart]);
        }
        ui.label(RichText::new(&app.snap.calibration.esc_message).strong());
    });
    egui::Grid::new("esc_params").num_columns(3).show(ui, |ui| {
        for n in ["MOT_PWM_TYPE", "MOT_SPIN_ARM", "MOT_SPIN_MIN", "MOT_SPIN_MAX", "MOT_THST_EXPO"] {
            param_row(ui, app, n, true);
        }
    });
}

fn flight_modes(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, "Flight Modes");
    let ch = app.params.value("FLTMODE_CH").unwrap_or(5.0) as usize;
    let pwm = app.snap.vehicle.rc_in.get(ch.saturating_sub(1)).copied().unwrap_or(0);
    let slot = flight_mode_slot(pwm);
    ui.label(format!("Current mode: {}    Mode channel {} PWM: {}", app.snap.vehicle.mode, ch, pwm));
    let ranges = ["0–1230", "1231–1360", "1361–1490", "1491–1620", "1621–1749", "1750+"];
    let simple = app.params.value("SIMPLE").unwrap_or(0.0) as u32;
    let ssimple = app.params.value("SUPER_SIMPLE").unwrap_or(0.0) as u32;
    egui::Grid::new("fm").num_columns(5).spacing(vec2(12.0, 6.0)).show(ui, |ui| {
        for i in 0..6 {
            let active = i == slot;
            ui.label(RichText::new(format!("Flight Mode {}", i + 1)).strong().color(if active { MP_GREEN } else { Color32::WHITE }));
            super::config::param_widget(ui, app, &format!("FLTMODE{}", i + 1), true);
            let mut s = simple & (1 << i) != 0;
            if ui.checkbox(&mut s, "Simple").changed() {
                let v = if s { simple | (1 << i) } else { simple & !(1 << i) };
                app.send(Command::SetParam { name: "SIMPLE".into(), value: v as f64 });
            }
            let mut ss = ssimple & (1 << i) != 0;
            if ui.checkbox(&mut ss, "Super Simple").changed() {
                let v = if ss { ssimple | (1 << i) } else { ssimple & !(1 << i) };
                app.send(Command::SetParam { name: "SUPER_SIMPLE".into(), value: v as f64 });
            }
            ui.label(RichText::new(format!("PWM {}", ranges[i])).color(if active { MP_GREEN } else { MUTED }));
            ui.end_row();
        }
    });
}

fn failsafe(ui: &mut Ui, app: &mut MpApp) {
    let v = app.snap.vehicle.clone();
    common::section(ui, "FailSafe");
    ui.horizontal(|ui| {
        ui.label(format!("Throttle PWM {}", v.rc_in[2]));
        ui.add(egui::ProgressBar::new(((v.rc_in[2] as f32 - 900.0) / 1200.0).clamp(0.0, 1.0)).desired_width(200.0));
        ui.label(format!("Battery {:.2} V  {:.1} A", v.battery.voltage, v.battery.current));
        ui.label(format!("Mode {}  {}", v.mode, if v.armed { "ARMED" } else { "Disarmed" }));
    });
    egui::Grid::new("fs").num_columns(3).spacing(vec2(12.0, 6.0)).show(ui, |ui| {
        for n in ["FS_THR_ENABLE", "FS_THR_VALUE", "BATT_FS_LOW_ACT", "BATT_LOW_VOLT", "BATT_LOW_MAH", "BATT_FS_CRT_ACT", "BATT_CRT_VOLT", "BATT_CRT_MAH", "FS_GCS_ENABLE", "FS_EKF_ACTION", "FS_EKF_THRESH", "FS_CRASH_CHECK", "FS_VIBE_ENABLE", "FS_DR_ENABLE", "FS_DR_TIMEOUT", "FS_OPTIONS"] {
            param_row(ui, app, n, true);
        }
    });
}

#[derive(Clone, Copy)]
enum Live {
    None,
    Battery,
    Rangefinder,
    Airspeed,
    Gps,
}

fn param_page(ui: &mut Ui, app: &mut MpApp, title: &str, names: &[&str], live: Live) {
    common::section(ui, title);
    let v = app.snap.vehicle.clone();
    match live {
        Live::Battery => {
            ui.label(RichText::new(format!("Live: {:.2} V   {:.2} A   {:.0} mAh used", v.battery.voltage, v.battery.current, v.battery.consumed_mah)).strong());
        }
        Live::Rangefinder => {
            ui.label(RichText::new(match v.rangefinder {
                Some(r) => format!("Live distance: {r:.2} m"),
                None => "Live distance: out of range / no sensor".into(),
            }).strong());
        }
        Live::Airspeed => {
            ui.label(RichText::new(format!("Live airspeed: {:.1} m/s", v.airspeed)).strong());
        }
        Live::Gps => {
            for (i, g) in v.gps.iter().enumerate() {
                ui.label(RichText::new(format!("GPS{}: {} — {} sats, HDOP {:.1}", i + 1, g.fix_label(), g.satellites, g.hdop)).strong().color(if g.fix_type >= 3 { OK } else { BAD }));
            }
        }
        Live::None => {}
    }
    egui::Grid::new(("pp", title)).num_columns(3).spacing(vec2(12.0, 6.0)).show(ui, |ui| {
        for n in names {
            param_row(ui, app, n, true);
        }
    });
    let reboot = names.iter().any(|n| app.params.get(n).is_some_and(|e| e.meta.reboot_required));
    if reboot {
        ui.add_space(6.0);
        ui.horizontal(|ui| {
            ui.label(RichText::new("⟲ Some of these parameters need a reboot to take effect.").color(WARN));
            if ui.button("Reboot now").clicked() {
                app.ask("Reboot autopilot", "Reboot the flight controller now?", vec![Command::Reboot]);
            }
        });
    }
}

fn serial(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, "Serial Ports");
    egui::Grid::new("serial").num_columns(4).striped(true).spacing(vec2(12.0, 6.0)).show(ui, |ui| {
        for h in ["Port", "Protocol", "Baud", "Options"] {
            ui.label(RichText::new(h).strong());
        }
        ui.end_row();
        for n in 0..=7 {
            ui.label(if n == 0 { "SERIAL0 (USB)".to_owned() } else { format!("SERIAL{n}") });
            super::config::param_widget(ui, app, &format!("SERIAL{n}_PROTOCOL"), true);
            super::config::param_widget(ui, app, &format!("SERIAL{n}_BAUD"), true);
            super::config::param_widget(ui, app, &format!("SERIAL{n}_OPTIONS"), true);
            ui.end_row();
        }
    });
}

fn motor_test(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, "Motor Test");
    ui.label(RichText::new("⚠ Remove propellers before testing motors.").color(BAD).strong());
    ui.horizontal(|ui| {
        ui.label("Throttle");
        ui.add(egui::Slider::new(&mut app.setup.motor_throttle, 0.0..=100.0).suffix(" %"));
        ui.label("Duration");
        ui.add(egui::DragValue::new(&mut app.setup.motor_duration).range(0.5..=10.0).suffix(" s"));
    });
    let (t, d) = (app.setup.motor_throttle, app.setup.motor_duration);
    ui.horizontal(|ui| {
        for m in 1..=4u8 {
            if common::action_button(ui, &format!("Test motor {}", (b'A' + m - 1) as char)).clicked() {
                app.send(Command::MotorTest { motor: m, throttle_pct: t, duration_s: d });
            }
        }
        if ui.button("Test all in sequence").clicked() {
            for m in 1..=4u8 {
                app.send(Command::MotorTest { motor: m, throttle_pct: t, duration_s: d });
            }
        }
    });
    let msg = app.snap.calibration.motor_test_message.clone();
    if !msg.is_empty() {
        ui.label(RichText::new(format!("{} {msg}", check_icon(CheckState::Running))).color(common::INFO));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mode_slots_match_ardupilot() {
        assert_eq!(flight_mode_slot(1000), 0);
        assert_eq!(flight_mode_slot(1230), 0);
        assert_eq!(flight_mode_slot(1231), 1);
        assert_eq!(flight_mode_slot(1425), 2);
        assert_eq!(flight_mode_slot(1555), 3);
        assert_eq!(flight_mode_slot(1700), 4);
        assert_eq!(flight_mode_slot(1750), 5);
        assert_eq!(flight_mode_slot(2200), 5);
    }

    #[test]
    fn page_lists_cover_everything() {
        assert_eq!(SetupPage::MANDATORY.len() + SetupPage::OPTIONAL.len(), 17);
        assert_eq!(SetupPage::MotorTest.label(), "Motor Test");
    }
}
