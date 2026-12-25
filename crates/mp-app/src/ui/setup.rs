//! SETUP screen (Mission Planner tr("Initial Setup")).

use super::common::{self, BAD, MP_GREEN, MUTED, OK, WARN, check_icon};
use super::config::param_row;
use super::frame_view;
use crate::app::MpApp;
use crate::backend::{AccelPosition, CheckState, Command, CompassCalStatus, VehicleType};
use crate::frames::{self, FrameLayout};
use crate::i18n::tr;
use egui::{Align2, Color32, FontId, Pos2, RichText, Sense, Stroke, Ui, pos2, vec2};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SetupPage {
    Firmware,
    Frame,
    HeliSetup,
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
    DroneCan,
    Osd,
    Joystick,
    SikRadio,
    AntennaTracker,
    MotorTest,
}

impl SetupPage {
    pub const ALL: [SetupPage; 21] = [
        SetupPage::Firmware,
        SetupPage::Frame,
        SetupPage::HeliSetup,
        SetupPage::Accel,
        SetupPage::Compass,
        SetupPage::Radio,
        SetupPage::Esc,
        SetupPage::FlightModes,
        SetupPage::Failsafe,
        SetupPage::Battery,
        SetupPage::Rangefinder,
        SetupPage::Airspeed,
        SetupPage::OpticalFlow,
        SetupPage::Gps,
        SetupPage::Serial,
        SetupPage::DroneCan,
        SetupPage::Osd,
        SetupPage::Joystick,
        SetupPage::SikRadio,
        SetupPage::AntennaTracker,
        SetupPage::MotorTest,
    ];

    pub fn label(self) -> &'static str {
        match self {
            SetupPage::Firmware => tr("Install Firmware"),
            SetupPage::Frame => tr("Frame Type"),
            SetupPage::HeliSetup => tr("Heli Setup"),
            SetupPage::Accel => tr("Accel Calibration"),
            SetupPage::Compass => tr("Compass"),
            SetupPage::Radio => tr("Radio Calibration"),
            SetupPage::Esc => tr("ESC Calibration"),
            SetupPage::FlightModes => tr("Flight Modes"),
            SetupPage::Failsafe => tr("FailSafe"),
            SetupPage::Battery => tr("Battery Monitor"),
            SetupPage::Rangefinder => tr("Rangefinder"),
            SetupPage::Airspeed => tr("Airspeed"),
            SetupPage::OpticalFlow => tr("Optical Flow"),
            SetupPage::Gps => "GPS",
            SetupPage::Serial => tr("Serial Ports"),
            SetupPage::DroneCan => "DroneCAN / UAVCAN",
            SetupPage::Osd => "OSD",
            SetupPage::Joystick => tr("Joystick"),
            SetupPage::SikRadio => "SiK Radio",
            SetupPage::AntennaTracker => tr("Antenna Tracker"),
            SetupPage::MotorTest => tr("Motor Test"),
        }
    }

    /// (mandatory, optional) pages for a vehicle type, in display order.
    pub fn pages_for(vt: VehicleType) -> (Vec<SetupPage>, Vec<SetupPage>) {
        use SetupPage::*;
        let mandatory = match vt {
            VehicleType::Copter => vec![
                Frame,
                Accel,
                Compass,
                Radio,
                Esc,
                FlightModes,
                Failsafe,
                Firmware,
            ],
            VehicleType::Heli => vec![
                Frame,
                HeliSetup,
                Accel,
                Compass,
                Radio,
                FlightModes,
                Failsafe,
                Firmware,
            ],
            VehicleType::Plane => vec![
                Frame,
                Accel,
                Compass,
                Radio,
                Airspeed,
                FlightModes,
                Failsafe,
                Firmware,
            ],
            VehicleType::QuadPlane => vec![
                Frame,
                Accel,
                Compass,
                Radio,
                Airspeed,
                Esc,
                FlightModes,
                Failsafe,
                Firmware,
            ],
            VehicleType::Rover => vec![
                Frame,
                Accel,
                Compass,
                Radio,
                FlightModes,
                Failsafe,
                Firmware,
            ],
            VehicleType::Sub => vec![Frame, Accel, Compass, Joystick, Failsafe, Firmware],
        };
        let mut optional = vec![Battery, Rangefinder];
        if !matches!(
            vt,
            VehicleType::Plane | VehicleType::QuadPlane | VehicleType::Rover | VehicleType::Sub
        ) {
            optional.push(Airspeed);
        }
        if vt != VehicleType::Sub {
            optional.push(OpticalFlow);
        }
        optional.extend([Gps, Serial, DroneCan, Osd, SikRadio]);
        if vt != VehicleType::Sub {
            optional.push(Joystick);
        }
        optional.extend([AntennaTracker, MotorTest]);
        (mandatory, optional)
    }

    pub fn available_for(self, vt: VehicleType) -> bool {
        let (m, o) = Self::pages_for(vt);
        m.contains(&self) || o.contains(&self)
    }
}

pub struct SetupState {
    pub page: SetupPage,
    pub motor_throttle: f32,
    pub motor_duration: f32,
    /// Output number hovered on the motor test page.
    pub motor_hover: Option<u8>,
    pub hw: super::hardware::HwState,
}

impl Default for SetupState {
    fn default() -> Self {
        SetupState {
            page: SetupPage::Frame,
            motor_throttle: 5.0,
            motor_duration: 2.0,
            motor_hover: None,
            hw: Default::default(),
        }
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
    let vt = app.snap.vehicle.vehicle_type;
    if !app.setup.page.available_for(vt) {
        app.setup.page = SetupPage::Frame;
    }
    let (mandatory, optional) = SetupPage::pages_for(vt);
    egui::Panel::left("setup_nav")
        .resizable(false)
        .exact_size(200.0)
        .show(ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.label(
                    RichText::new(format!("{} — Mandatory", vt.label()))
                        .strong()
                        .color(MP_GREEN),
                );
                for p in mandatory {
                    if ui
                        .add_sized(
                            [190.0, 26.0],
                            egui::Button::selectable(app.setup.page == p, p.label()),
                        )
                        .clicked()
                    {
                        app.setup.page = p;
                    }
                }
                ui.add_space(8.0);
                ui.label(
                    RichText::new(tr("Optional Hardware"))
                        .strong()
                        .color(MP_GREEN),
                );
                for p in optional {
                    if ui
                        .add_sized(
                            [190.0, 26.0],
                            egui::Button::selectable(app.setup.page == p, p.label()),
                        )
                        .clicked()
                    {
                        app.setup.page = p;
                    }
                }
            });
        });
    egui::CentralPanel::default_margins().show(ui, |ui| {
        egui::ScrollArea::vertical().id_salt("setup_page").show(ui, |ui| {
            let local_device = matches!(app.setup.page, SetupPage::Firmware | SetupPage::Joystick | SetupPage::SikRadio | SetupPage::AntennaTracker);
            if !app.connected() && !local_device {
                ui.label(RichText::new(tr("Not connected — values below are not live. Connect to configure the vehicle.")).color(WARN));
                ui.separator();
            }
            match app.setup.page {
                SetupPage::Firmware => firmware(ui, app),
                SetupPage::Frame => frame(ui, app),
                SetupPage::HeliSetup => heli_setup(ui, app),
                SetupPage::Accel => accel(ui, app),
                SetupPage::Compass => compass(ui, app),
                SetupPage::Radio => radio(ui, app),
                SetupPage::Esc => esc(ui, app),
                SetupPage::FlightModes => flight_modes(ui, app),
                SetupPage::Failsafe => failsafe(ui, app),
                SetupPage::Battery => param_page(ui, app, tr("Battery Monitor"), &["BATT_MONITOR", "BATT_CAPACITY", "BATT_VOLT_PIN", "BATT_CURR_PIN", "BATT_VOLT_MULT", "BATT_AMP_PERVLT", "BATT_ARM_VOLT"], Live::Battery),
                SetupPage::Rangefinder => param_page(ui, app, tr("Rangefinder"), &["RNGFND1_TYPE", "RNGFND1_MIN_CM", "RNGFND1_MAX_CM", "RNGFND1_ORIENT", "RNGFND1_GNDCLEAR"], Live::Rangefinder),
                SetupPage::Airspeed => param_page(ui, app, tr("Airspeed"), &["ARSPD_TYPE", "ARSPD_USE", "ARSPD_RATIO", "ARSPD_FBW_MIN", "ARSPD_FBW_MAX"], Live::Airspeed),
                SetupPage::OpticalFlow => param_page(ui, app, tr("Optical Flow"), &["FLOW_TYPE", "FLOW_FXSCALER", "FLOW_FYSCALER", "FLOW_ORIENT_YAW", "EK3_FLOW_DELAY"], Live::None),
                SetupPage::Gps => param_page(ui, app, "GPS", &["GPS_TYPE", "GPS_TYPE2", "GPS_AUTO_SWITCH", "GPS_GNSS_MODE", "GPS_RATE_MS", "GPS_HDOP_GOOD", "GPS_MIN_ELEV"], Live::Gps),
                SetupPage::Serial => serial(ui, app),
                SetupPage::DroneCan => super::hardware::dronecan(ui, app),
                SetupPage::Osd => param_page(ui, app, "OSD", &["OSD_TYPE", "OSD_CHAN", "OSD_UNITS"], Live::None),
                SetupPage::Joystick => super::hardware::joystick(ui, app),
                SetupPage::SikRadio => super::hardware::sik(ui, app),
                SetupPage::AntennaTracker => super::hardware::tracker(ui, app),
                SetupPage::MotorTest => motor_test(ui, app),
            }
        });
    });
}

fn firmware(ui: &mut Ui, app: &mut MpApp) {
    let fw = app.snap.firmware.clone();
    common::section(ui, tr("Install Firmware"));
    egui::Grid::new("fw_info").num_columns(2).show(ui, |ui| {
        ui.label(tr("Board"));
        ui.label(if fw.board.is_empty() {
            "unknown (connect via USB)".into()
        } else {
            fw.board.clone()
        });
        ui.end_row();
        ui.label(tr("Installed"));
        ui.label(if fw.installed.is_empty() {
            "-".into()
        } else {
            format!("{} ({})", fw.installed, fw.git_hash)
        });
        ui.end_row();
    });
    if let Some((f, msg)) = &fw.install_progress {
        ui.add(
            egui::ProgressBar::new(*f)
                .text(format!("{msg} {:.0}%", f * 100.0))
                .animate(true),
        );
    }
    if !fw.port_choices.is_empty() {
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.label(
                RichText::new(tr(
                    "Several serial ports appeared — which one is the board's bootloader?",
                ))
                .color(WARN),
            );
            ui.horizontal_wrapped(|ui| {
                for p in &fw.port_choices {
                    if ui.button(p).clicked() {
                        app.send(Command::FirmwareSelectPort(p.clone()));
                    }
                }
            });
        });
    }
    ui.add_space(8.0);
    ui.horizontal_wrapped(|ui| {
        for opt in fw.available.clone() {
            egui::Frame::new()
                .fill(common::DARKER)
                .corner_radius(6.0)
                .inner_margin(10.0)
                .show(ui, |ui| {
                    ui.set_width(180.0);
                    ui.vertical_centered(|ui| {
                        ui.label(
                            RichText::new(&opt.vehicle)
                                .size(18.0)
                                .strong()
                                .color(MP_GREEN),
                        );
                        ui.label(&opt.version);
                        ui.label(RichText::new(&opt.frame).color(MUTED));
                        if ui
                            .add_enabled(
                                fw.install_progress.is_none(),
                                egui::Button::new(tr("Install")),
                            )
                            .clicked()
                        {
                            app.ask(
                                tr("Install firmware"),
                                format!(
                                    "Upload {} {} to the board? Do not unplug until it finishes.",
                                    opt.vehicle, opt.version
                                ),
                                vec![Command::InstallFirmware(opt.clone())],
                            );
                        }
                    });
                });
        }
    });
    ui.add_space(8.0);
    ui.label(RichText::new(tr("Firmware is downloaded from firmware.ardupilot.org by the backend; the UI never blocks during download or flashing.")).color(MUTED));
}

/// Current layout of the connected vehicle (falls back to Quad X).
pub fn current_layout(app: &MpApp) -> &'static FrameLayout {
    let params = app.params.clone();
    frames::layout_for(app.snap.vehicle.vehicle_type, |n| params.value(n))
        .or_else(|| frames::copter_layout(1, 1))
        .unwrap_or(&frames::all_layouts()[0])
}

fn frame(ui: &mut Ui, app: &mut MpApp) {
    let vt = app.snap.vehicle.vehicle_type;
    let cur = current_layout(app);
    common::section(ui, &format!("Frame — {}", cur.title()));
    let (class_p, type_p) = match vt {
        VehicleType::QuadPlane => (Some("Q_FRAME_CLASS"), Some("Q_FRAME_TYPE")),
        VehicleType::Copter | VehicleType::Heli => (Some("FRAME_CLASS"), Some("FRAME_TYPE")),
        VehicleType::Rover => (Some("FRAME_CLASS"), None),
        VehicleType::Sub => (Some("FRAME_CONFIG"), None),
        VehicleType::Plane => (None, None),
    };
    ui.horizontal_top(|ui| {
        ui.vertical(|ui| {
            egui::Grid::new("frame_params").num_columns(3).show(ui, |ui| {
                for n in [class_p, type_p].into_iter().flatten() {
                    param_row(ui, app, n, true);
                }
                if vt == VehicleType::QuadPlane {
                    param_row(ui, app, "Q_ENABLE", true);
                }
            });
            if vt == VehicleType::Plane {
                ui.label("Plane outputs are set with SERVOn_FUNCTION (CONFIG → Servo Output).");
            }
            if !cur.note.is_empty() {
                ui.label(RichText::new(cur.note).color(MUTED));
            }
            frame_view::legend(ui);
            if cur.motors.iter().any(|m| m.role == frames::MotorRole::Motor) {
                ui.label(RichText::new(tr("Check every motor spins the way shown before the first flight (Motor Test page).")).color(MUTED));
            }
        });
        let (rect, _) = ui.allocate_exact_size(vec2(300.0, 300.0), Sense::hover());
        let p = ui.painter_at(rect);
        p.rect_filled(rect, 8.0, common::DARKER);
        frame_view::draw_layout(&p, rect.shrink(10.0), cur, None);
    });
    ui.add_space(8.0);
    // choices
    match vt {
        VehicleType::Copter | VehicleType::Heli | VehicleType::QuadPlane => {
            let (cp, tp) = if vt == VehicleType::QuadPlane {
                ("Q_FRAME_CLASS", "Q_FRAME_TYPE")
            } else {
                ("FRAME_CLASS", "FRAME_TYPE")
            };
            let class = app.params.value(cp).unwrap_or(1.0) as u8;
            common::section(ui, tr("Frame class"));
            ui.horizontal_wrapped(|ui| {
                let classes: Vec<u8> = frames::layouts_for_vehicle(vt)
                    .iter()
                    .map(|l| l.class)
                    .fold(Vec::new(), |mut v, c| {
                        if !v.contains(&c) {
                            v.push(c);
                        }
                        v
                    });
                for c in classes {
                    let rep =
                        frames::copter_layout(c, if frames::class_uses_type(c) { 1 } else { 0 })
                            .or_else(|| frames::copter_layout(c, 0));
                    if let Some(l) = rep {
                        let mut shown = l.clone();
                        shown.type_name = String::new();
                        if frame_view::layout_card(ui, &shown, c == class, 96.0).clicked()
                            && c != class
                        {
                            app.ask(
                                tr("Change frame class"),
                                format!("Set {cp} = {c} ({})? A reboot is required.", l.class_name),
                                vec![Command::SetParam {
                                    name: cp.into(),
                                    value: c as f64,
                                }],
                            );
                        }
                    }
                }
            });
            if frames::class_uses_type(class) {
                common::section(ui, tr("Frame type"));
                let ft = app.params.value(tp).unwrap_or(1.0) as u8;
                ui.horizontal_wrapped(|ui| {
                    for (t, _) in frames::types_for_class(class) {
                        if let Some(l) = frames::copter_layout(class, t) {
                            if frame_view::layout_card(ui, l, t == ft, 120.0).clicked() && t != ft {
                                app.send(Command::SetParam {
                                    name: tp.into(),
                                    value: t as f64,
                                });
                            }
                        }
                    }
                });
            }
        }
        VehicleType::Rover | VehicleType::Sub => {
            common::section(ui, tr("Available layouts"));
            let pname = if vt == VehicleType::Sub {
                "FRAME_CONFIG"
            } else {
                "FRAME_CLASS"
            };
            ui.horizontal_wrapped(|ui| {
                for l in frames::layouts_for_vehicle(vt) {
                    let value = if vt == VehicleType::Sub {
                        l.frame_type
                    } else {
                        l.class
                    };
                    if frame_view::layout_card(ui, l, std::ptr::eq(l, cur), 120.0).clicked() {
                        app.send(Command::SetParam {
                            name: pname.into(),
                            value: value as f64,
                        });
                    }
                }
            });
        }
        VehicleType::Plane => {
            ui.horizontal_wrapped(|ui| {
                for l in frames::layouts_for_vehicle(vt) {
                    frame_view::layout_card(ui, l, std::ptr::eq(l, cur), 120.0);
                }
            });
        }
    }
}

fn heli_setup(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, tr("Swashplate"));
    egui::Grid::new("heli_swash").num_columns(3).show(ui, |ui| {
        for n in [
            "H_SW_TYPE",
            "H_COL_MIN",
            "H_COL_MAX",
            "H_COL_HOVER",
            "H_CYC_MAX",
            "H_SV_MAN",
        ] {
            param_row(ui, app, n, true);
        }
    });
    ui.horizontal(|ui| {
        ui.label(tr("Manual servo:"));
        for (v, l) in [
            (0.0, tr("Off")),
            (2.0, tr("Max collective")),
            (3.0, tr("Mid collective")),
            (4.0, tr("Min collective")),
        ] {
            if ui.button(l).clicked() {
                app.send(Command::SetParam {
                    name: "H_SV_MAN".into(),
                    value: v,
                });
            }
        }
    });
    common::section(ui, tr("Rotor speed control & tail"));
    egui::Grid::new("heli_rsc").num_columns(3).show(ui, |ui| {
        for n in [
            "H_RSC_MODE",
            "H_RSC_SETPOINT",
            "H_RSC_RUNUP_TIME",
            "H_RSC_RAMP_TIME",
            "H_TAIL_TYPE",
            "H_GYR_GAIN",
        ] {
            param_row(ui, app, n, true);
        }
    });
}

fn accel(ui: &mut Ui, app: &mut MpApp) {
    let cal = app.snap.calibration.accel.clone();
    common::section(ui, tr("Accelerometer Calibration"));
    ui.horizontal(|ui| {
        if common::action_button(ui, tr("Calibrate Level")).clicked() {
            app.send(Command::AccelCalLevelOnly);
        }
        ui.label(RichText::new(&app.snap.calibration.level_message).color(OK));
    });
    ui.add_space(8.0);
    ui.horizontal(|ui| {
        if !cal.active {
            if common::action_button(ui, tr("Calibrate Accel")).clicked() {
                app.send(Command::AccelCalStart);
            }
        } else if common::action_button(ui, tr("Click when Done")).clicked() {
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
            p.rect_filled(
                rect,
                6.0,
                if cur {
                    common::MP_GREEN_DARK
                } else {
                    common::DARKER
                },
            );
            p.rect_stroke(
                rect,
                6.0,
                Stroke::new(
                    if cur { 2.0 } else { 1.0 },
                    if done { OK } else { Color32::GRAY },
                ),
                egui::StrokeKind::Inside,
            );
            draw_accel_pose(&p, rect.center() - vec2(0.0, 10.0), pos);
            let name = format!("{pos:?}");
            p.text(
                pos2(rect.center().x, rect.bottom() - 12.0),
                Align2::CENTER_CENTER,
                format!("{} {name}", if done { "✔" } else { "" }),
                FontId::proportional(12.0),
                if done { OK } else { Color32::WHITE },
            );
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
    let corners = [
        vec2(-w / 2.0, -h / 2.0),
        vec2(w / 2.0, -h / 2.0),
        vec2(w / 2.0, h / 2.0),
        vec2(-w / 2.0, h / 2.0),
    ];
    let (s, co) = rot.sin_cos();
    let pts: Vec<Pos2> = corners
        .iter()
        .map(|v| c + vec2(v.x * co - v.y * s, v.x * s + v.y * co))
        .collect();
    p.add(egui::Shape::convex_polygon(
        pts,
        Color32::from_gray(160),
        Stroke::new(1.0, Color32::WHITE),
    ));
    let top = c + vec2(s * -(h / 2.0 + 10.0), co * -(h / 2.0 + 10.0));
    p.circle_filled(
        top,
        4.0,
        if matches!(pos, AccelPosition::Back) {
            BAD
        } else {
            MP_GREEN
        },
    );
}

fn compass(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, tr("Compass"));
    egui::Grid::new("compass_params")
        .num_columns(3)
        .show(ui, |ui| {
            for n in [
                "COMPASS_ENABLE",
                "COMPASS_USE",
                "COMPASS_USE2",
                "COMPASS_USE3",
                "COMPASS_ORIENT",
                "COMPASS_AUTODEC",
                "COMPASS_LEARN",
                "COMPASS_CAL_FIT",
            ] {
                param_row(ui, app, n, true);
            }
        });
    common::section(ui, tr("Onboard Mag Calibration"));
    let cal = app.snap.calibration.clone();
    ui.horizontal(|ui| {
        if common::action_button(ui, tr("Start")).clicked() {
            app.send(Command::CompassCalStart);
        }
        let any_ok = cal
            .compass
            .iter()
            .any(|c| c.status == CompassCalStatus::Success);
        if ui
            .add_enabled(any_ok, egui::Button::new(tr("Accept")))
            .clicked()
        {
            app.send(Command::CompassCalAccept);
        }
        if ui
            .add_enabled(cal.compass_active, egui::Button::new(tr("Cancel")))
            .clicked()
        {
            app.send(Command::CompassCalCancel);
        }
        if cal.compass_active {
            ui.label(tr("Rotate the vehicle around all axes…"));
        }
    });
    egui::Grid::new("compass_cal")
        .num_columns(5)
        .striped(true)
        .show(ui, |ui| {
            for h in [
                "#",
                tr("Device"),
                tr("Progress"),
                tr("Status"),
                tr("Fitness / offsets"),
            ] {
                ui.label(RichText::new(h).strong());
            }
            ui.end_row();
            for c in &cal.compass {
                ui.label(format!("{}", c.id + 1));
                ui.label(&c.name);
                ui.add(
                    egui::ProgressBar::new(c.progress_pct / 100.0)
                        .desired_width(220.0)
                        .text(format!("{:.0}%", c.progress_pct)),
                );
                let (t, col) = match c.status {
                    CompassCalStatus::NotStarted => (tr("not started"), MUTED),
                    CompassCalStatus::Running => (tr("running"), common::INFO),
                    CompassCalStatus::Success => ("success", OK),
                    CompassCalStatus::Failed => (tr("FAILED"), BAD),
                };
                ui.label(RichText::new(t).color(col));
                if c.status == CompassCalStatus::Success || c.status == CompassCalStatus::Failed {
                    ui.label(format!(
                        "fit {:.1}  ofs ({:.0}, {:.0}, {:.0})",
                        c.fitness, c.offsets[0], c.offsets[1], c.offsets[2]
                    ));
                } else {
                    ui.label("");
                }
                ui.end_row();
            }
        });
}

fn radio(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, tr("Radio Calibration"));
    let rc = app.snap.vehicle.rc_in;
    let cal = app.snap.calibration.radio.clone();
    ui.horizontal(|ui| {
        if !cal.active {
            if common::action_button(ui, tr("Calibrate Radio")).clicked() {
                app.ask(tr("Radio calibration"), "Make sure the transmitter is on, the receiver is powered and connected, and the motor power is disconnected. Then move all sticks and switches to their extremes.", vec![Command::RadioCalStart]);
            }
        } else if common::action_button(ui, tr("Click when Done")).clicked() {
            app.send(Command::RadioCalFinish);
        }
        if cal.active {
            ui.label(RichText::new(tr("Move all sticks and switches to their extreme positions")).color(WARN));
        }
    });
    let names = [
        tr("Roll"),
        tr("Pitch"),
        tr("Throttle"),
        tr("Yaw"),
        "Radio 5",
        "Radio 6",
        "Radio 7",
        "Radio 8",
        "Radio 9",
        "Radio 10",
        "Radio 11",
        "Radio 12",
        "Radio 13",
        "Radio 14",
        "Radio 15",
        "Radio 16",
    ];
    egui::Grid::new("rc_bars").num_columns(3).show(ui, |ui| {
        for i in 0..16 {
            ui.label(names[i]);
            let (rect, _) = ui.allocate_exact_size(vec2(360.0, 18.0), Sense::hover());
            let p = ui.painter_at(rect);
            p.rect_filled(rect, 2.0, common::DARKER);
            let x_of = |pwm: u16| {
                rect.left() + (pwm.clamp(800, 2200) as f32 - 800.0) / 1400.0 * rect.width()
            };
            let fill = egui::Rect::from_min_max(rect.left_top(), pos2(x_of(rc[i]), rect.bottom()));
            p.rect_filled(fill, 2.0, MP_GREEN);
            if cal.active && cal.max[i] > cal.min[i] {
                p.line_segment(
                    [
                        pos2(x_of(cal.min[i]), rect.top()),
                        pos2(x_of(cal.min[i]), rect.bottom()),
                    ],
                    Stroke::new(2.0, Color32::RED),
                );
                p.line_segment(
                    [
                        pos2(x_of(cal.max[i]), rect.top()),
                        pos2(x_of(cal.max[i]), rect.bottom()),
                    ],
                    Stroke::new(2.0, Color32::RED),
                );
            }
            p.text(
                rect.center(),
                Align2::CENTER_CENTER,
                format!("{}", rc[i]),
                FontId::monospace(11.0),
                Color32::WHITE,
            );
            if cal.active && cal.max[i] > cal.min[i] {
                ui.label(
                    RichText::new(format!("{}–{}", cal.min[i], cal.max[i]))
                        .monospace()
                        .color(MUTED),
                );
            } else {
                ui.label("");
            }
            ui.end_row();
        }
    });
}

fn esc(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, tr("ESC Calibration"));
    ui.label(tr("1. Remove props.  2. Press Calibrate ESCs.  3. Disconnect battery and USB.  4. Reconnect the battery — ESCs learn max then min throttle.  5. Reboot."));
    ui.horizontal(|ui| {
        if common::action_button(ui, tr("Calibrate ESCs")).clicked() {
            app.ask(
                tr("ESC calibration"),
                "Props removed? The vehicle will enter ESC calibration on next power-up.",
                vec![Command::EscCalStart],
            );
        }
        ui.label(RichText::new(&app.snap.calibration.esc_message).strong());
    });
    egui::Grid::new("esc_params").num_columns(3).show(ui, |ui| {
        for n in [
            "MOT_PWM_TYPE",
            "MOT_SPIN_ARM",
            "MOT_SPIN_MIN",
            "MOT_SPIN_MAX",
            "MOT_THST_EXPO",
        ] {
            param_row(ui, app, n, true);
        }
    });
}

fn flight_modes(ui: &mut Ui, app: &mut MpApp) {
    let vt = app.snap.vehicle.vehicle_type;
    common::section(ui, tr("Flight Modes"));
    let Some((prefix, ch_param)) = vt.mode_param_prefix() else {
        ui.label("ArduSub selects modes with joystick buttons (BTNn_FUNCTION). See Joystick.");
        if ui.button(tr("Open Joystick setup")).clicked() {
            app.setup.page = SetupPage::Joystick;
        }
        return;
    };
    let ch = app
        .params
        .value(ch_param)
        .unwrap_or(if vt == VehicleType::Copter { 5.0 } else { 8.0 }) as usize;
    let pwm = app
        .snap
        .vehicle
        .rc_in
        .get(ch.saturating_sub(1))
        .copied()
        .unwrap_or(0);
    let slot = flight_mode_slot(pwm);
    ui.label(format!(
        "Current mode: {}    Mode channel {} PWM: {}",
        app.snap.vehicle.mode, ch, pwm
    ));
    egui::Grid::new("fm_ch")
        .num_columns(3)
        .show(ui, |ui| param_row(ui, app, ch_param, true));
    let ranges = [
        "0–1230",
        "1231–1360",
        "1361–1490",
        "1491–1620",
        "1621–1749",
        "1750+",
    ];
    let simple_modes = vt.is_copter_like();
    let simple = app.params.value("SIMPLE").unwrap_or(0.0) as u32;
    let ssimple = app.params.value("SUPER_SIMPLE").unwrap_or(0.0) as u32;
    egui::Grid::new("fm")
        .num_columns(5)
        .spacing(vec2(12.0, 6.0))
        .show(ui, |ui| {
            for (i, range) in ranges.iter().enumerate() {
                let active = i == slot;
                ui.label(
                    RichText::new(format!("Flight Mode {}", i + 1))
                        .strong()
                        .color(if active { MP_GREEN } else { Color32::WHITE }),
                );
                super::config::param_widget(ui, app, &format!("{prefix}{}", i + 1), true);
                if simple_modes {
                    let mut s = simple & (1 << i) != 0;
                    if ui.checkbox(&mut s, "Simple").changed() {
                        let v = if s {
                            simple | (1 << i)
                        } else {
                            simple & !(1 << i)
                        };
                        app.send(Command::SetParam {
                            name: "SIMPLE".into(),
                            value: v as f64,
                        });
                    }
                    let mut ss = ssimple & (1 << i) != 0;
                    if ui.checkbox(&mut ss, "Super Simple").changed() {
                        let v = if ss {
                            ssimple | (1 << i)
                        } else {
                            ssimple & !(1 << i)
                        };
                        app.send(Command::SetParam {
                            name: "SUPER_SIMPLE".into(),
                            value: v as f64,
                        });
                    }
                } else {
                    ui.label("");
                    ui.label("");
                }
                ui.label(RichText::new(format!("PWM {}", range)).color(if active {
                    MP_GREEN
                } else {
                    MUTED
                }));
                ui.end_row();
            }
        });
    ui.label(
        RichText::new(format!(
            "Available {} modes: {}",
            vt.label(),
            vt.modes().join(", ")
        ))
        .color(MUTED),
    );
}

fn failsafe(ui: &mut Ui, app: &mut MpApp) {
    let v = app.snap.vehicle.clone();
    common::section(ui, "FailSafe");
    ui.horizontal(|ui| {
        ui.label(format!("Throttle PWM {}", v.rc_in[2]));
        ui.add(
            egui::ProgressBar::new(((v.rc_in[2] as f32 - 900.0) / 1200.0).clamp(0.0, 1.0))
                .desired_width(200.0),
        );
        ui.label(format!(
            "Battery {:.2} V  {:.1} A",
            v.battery.voltage, v.battery.current
        ));
        ui.label(format!(
            "Mode {}  {}",
            v.mode,
            if v.armed { tr("ARMED") } else { tr("Disarmed") }
        ));
    });
    egui::Grid::new("fs")
        .num_columns(3)
        .spacing(vec2(12.0, 6.0))
        .show(ui, |ui| {
            for n in [
                "FS_THR_ENABLE",
                "FS_THR_VALUE",
                "BATT_FS_LOW_ACT",
                "BATT_LOW_VOLT",
                "BATT_LOW_MAH",
                "BATT_FS_CRT_ACT",
                "BATT_CRT_VOLT",
                "BATT_CRT_MAH",
                "FS_GCS_ENABLE",
                "FS_EKF_ACTION",
                "FS_EKF_THRESH",
                "FS_CRASH_CHECK",
                "FS_VIBE_ENABLE",
                "FS_DR_ENABLE",
                "FS_DR_TIMEOUT",
                "FS_OPTIONS",
            ] {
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
            ui.label(
                RichText::new(format!(
                    "Live: {:.2} V   {:.2} A   {:.0} mAh used",
                    v.battery.voltage, v.battery.current, v.battery.consumed_mah
                ))
                .strong(),
            );
        }
        Live::Rangefinder => {
            ui.label(
                RichText::new(match v.rangefinder {
                    Some(r) => format!(
                        "Live distance: {}",
                        app.settings
                            .units
                            .fmt(crate::units::Quantity::Altitude, r as f64, 2)
                    ),
                    None => tr("Live distance: out of range / no sensor").into(),
                })
                .strong(),
            );
        }
        Live::Airspeed => {
            ui.label(
                RichText::new(format!(
                    "Live airspeed: {}",
                    app.settings.units.speed(v.airspeed as f64)
                ))
                .strong(),
            );
        }
        Live::Gps => {
            for (i, g) in v.gps.iter().enumerate() {
                ui.label(
                    RichText::new(format!(
                        "GPS{}: {} — {} sats, HDOP {:.1}",
                        i + 1,
                        g.fix_label(),
                        g.satellites,
                        g.hdop
                    ))
                    .strong()
                    .color(if g.fix_type >= 3 { OK } else { BAD }),
                );
            }
        }
        Live::None => {}
    }
    egui::Grid::new(("pp", title))
        .num_columns(3)
        .spacing(vec2(12.0, 6.0))
        .show(ui, |ui| {
            for n in names {
                param_row(ui, app, n, true);
            }
        });
    let reboot = names
        .iter()
        .any(|n| app.params.get(n).is_some_and(|e| e.meta.reboot_required));
    if reboot {
        ui.add_space(6.0);
        ui.horizontal(|ui| {
            ui.label(
                RichText::new(tr(
                    "⟲ Some of these parameters need a reboot to take effect.",
                ))
                .color(WARN),
            );
            if ui.button(tr("Reboot now")).clicked() {
                app.ask(
                    tr("Reboot autopilot"),
                    tr("Reboot the flight controller now?"),
                    vec![Command::Reboot],
                );
            }
        });
    }
}

fn serial(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, tr("Serial Ports"));
    egui::Grid::new("serial")
        .num_columns(4)
        .striped(true)
        .spacing(vec2(12.0, 6.0))
        .show(ui, |ui| {
            for h in [tr("Port"), tr("Protocol"), tr("Baud"), tr("Options")] {
                ui.label(RichText::new(h).strong());
            }
            ui.end_row();
            for n in 0..=7 {
                ui.label(if n == 0 {
                    "SERIAL0 (USB)".to_owned()
                } else {
                    format!("SERIAL{n}")
                });
                super::config::param_widget(ui, app, &format!("SERIAL{n}_PROTOCOL"), true);
                super::config::param_widget(ui, app, &format!("SERIAL{n}_BAUD"), true);
                super::config::param_widget(ui, app, &format!("SERIAL{n}_OPTIONS"), true);
                ui.end_row();
            }
        });
}

fn motor_test(ui: &mut Ui, app: &mut MpApp) {
    let layout = current_layout(app);
    let seq = layout.test_sequence();
    common::section(
        ui,
        &format!("Motor Test — {} ({} outputs)", layout.title(), seq.len()),
    );
    ui.label(
        RichText::new(tr(
            "⚠ Remove propellers before testing motors. The vehicle must be disarmed.",
        ))
        .color(BAD)
        .strong(),
    );
    ui.horizontal(|ui| {
        ui.label(tr("Throttle"));
        ui.add(egui::Slider::new(&mut app.setup.motor_throttle, 0.0..=100.0).suffix(" %"));
        ui.label(tr("Duration"));
        ui.add(
            egui::DragValue::new(&mut app.setup.motor_duration)
                .range(0.5..=10.0)
                .suffix(" s"),
        );
    });
    let (t, d) = (app.setup.motor_throttle, app.setup.motor_duration);
    let mut hover = None;
    ui.horizontal_top(|ui| {
        ui.vertical(|ui| {
            for m in &seq {
                let label = format!(
                    "Test motor {}  (output {}{})",
                    m.letter(),
                    m.number,
                    match m.rotation {
                        frames::Rotation::Cw => ", CW",
                        frames::Rotation::Ccw => ", CCW",
                        frames::Rotation::None => "",
                    }
                );
                let r = ui.add_sized([230.0, 26.0], egui::Button::new(label));
                if r.hovered() {
                    hover = Some(m.number);
                }
                if r.clicked() {
                    app.send(Command::MotorTest {
                        motor: m.test_order,
                        throttle_pct: t,
                        duration_s: d,
                        count: 1,
                    });
                }
            }
            ui.add_space(6.0);
            let n = seq.len() as u8;
            if common::action_button(ui, tr("Test all motors")).clicked() {
                for m in &seq {
                    app.send(Command::MotorTest {
                        motor: m.test_order,
                        throttle_pct: t,
                        duration_s: d,
                        count: 1,
                    });
                }
            }
            if common::action_button(ui, tr("Test all in sequence")).clicked() {
                app.send(Command::MotorTest {
                    motor: 1,
                    throttle_pct: t,
                    duration_s: d,
                    count: n,
                });
            }
            if ui
                .add_sized(
                    [230.0, 30.0],
                    egui::Button::new(
                        RichText::new(tr("■ Stop all motors"))
                            .strong()
                            .color(Color32::WHITE),
                    )
                    .fill(BAD),
                )
                .clicked()
            {
                app.send(Command::MotorTestStopAll);
            }
        });
        let (rect, _) = ui.allocate_exact_size(vec2(300.0, 300.0), Sense::hover());
        let p = ui.painter_at(rect);
        p.rect_filled(rect, 8.0, common::DARKER);
        frame_view::draw_layout(
            &p,
            rect.shrink(10.0),
            layout,
            hover.or(app.setup.motor_hover),
        );
    });
    app.setup.motor_hover = hover;
    frame_view::legend(ui);
    let msg = app.snap.calibration.motor_test_message.clone();
    if !msg.is_empty() {
        ui.label(
            RichText::new(format!("{} {msg}", check_icon(CheckState::Running))).color(common::INFO),
        );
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
    fn pages_per_vehicle() {
        for vt in VehicleType::ALL {
            let (m, o) = SetupPage::pages_for(vt);
            assert!(
                m.contains(&SetupPage::Frame) && o.contains(&SetupPage::MotorTest),
                "{vt:?}"
            );
            let mut all: Vec<_> = m.iter().chain(o.iter()).collect();
            let n = all.len();
            all.dedup();
            assert_eq!(all.len(), n, "duplicate page for {vt:?}");
        }
        assert!(SetupPage::Esc.available_for(VehicleType::Copter));
        assert!(!SetupPage::Esc.available_for(VehicleType::Plane));
        assert!(SetupPage::HeliSetup.available_for(VehicleType::Heli));
        assert!(!SetupPage::HeliSetup.available_for(VehicleType::Copter));
        assert!(!SetupPage::FlightModes.available_for(VehicleType::Sub));
        assert!(SetupPage::Joystick.available_for(VehicleType::Sub));
        assert!(
            SetupPage::ALL
                .iter()
                .all(|p| VehicleType::ALL.iter().any(|vt| p.available_for(*vt)))
        );
    }
}
