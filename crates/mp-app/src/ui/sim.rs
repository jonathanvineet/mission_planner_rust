//! SIMULATION screen: built-in simulator control, GNSS-denied scenarios and live injections.

use super::common::{self, BAD, MP_GREEN, MUTED, OK, grade_color};
use crate::app::{MpApp, Tab};
use crate::backend::{
    Command, ConnectionKind, ConnectionRequest, GAZEBO_IRIS_MAVLINK_PORT, GazeboPhase, Injection,
    LinkState, SCENARIOS, VehicleType,
};
use crate::i18n::tr;
use egui::{RichText, Ui};

pub struct SimState {
    pub vehicle: VehicleType,
    pub speed: f32,
    pub gazebo_headless: bool,
}

impl Default for SimState {
    fn default() -> Self {
        SimState {
            vehicle: VehicleType::Copter,
            speed: 1.0,
            gazebo_headless: false,
        }
    }
}

pub fn show(ui: &mut Ui, app: &mut MpApp) {
    let st = app.snap.sim.clone();
    egui::ScrollArea::vertical().show(ui, |ui| {
        show_gazebo(ui, app);
        if cfg!(target_os = "linux") {
            show_ros(ui, app);
        }
        common::section(ui, tr("Simulator"));
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("Vehicle"));
            egui::ComboBox::from_id_salt("sim_vehicle").selected_text(app.sim.vehicle.label()).show_ui(ui, |ui| {
                for v in VehicleType::ALL {
                    ui.selectable_value(&mut app.sim.vehicle, v, v.label());
                }
            });
            if st.running {
                if ui.button(RichText::new(tr("⏹ Stop simulator")).color(BAD)).clicked() {
                    app.send(Command::SimStop);
                }
            } else if common::action_button(ui, tr("▶ Start simulator")).clicked() {
                app.send(Command::SimStart(app.sim.vehicle));
            }
            ui.separator();
            ui.label(tr("Speed"));
            let r = ui.add(egui::Slider::new(&mut app.sim.speed, 0.1..=10.0).logarithmic(true).suffix("×"));
            if r.drag_stopped() || r.lost_focus() {
                app.send(Command::SimSpeed(app.sim.speed));
            }
        });
        ui.horizontal(|ui| {
            let (t, c) = if st.running { (tr("running"), OK) } else { (tr("stopped"), MUTED) };
            ui.label(RichText::new(format!("● {t}")).color(c).strong());
            if st.running {
                ui.label(format!("{}  sim time {}  speed {:.1}×", st.vehicle_type.label(), crate::units::format_duration(st.sim_time_s), st.speed));
            }
            if let Some(s) = &st.scenario {
                ui.label(RichText::new(format!("scenario: {s}")).color(MP_GREEN));
            }
        });
        ui.label(RichText::new(tr("The simulator speaks MAVLink over UDP 14550 / TCP 5760, so external GCSs (or real Mission Planner) can connect too.")).color(MUTED));

        common::section(ui, tr("GNSS-denied scenarios"));
        for (name, desc) in SCENARIOS {
            egui::Frame::new().fill(common::DARKER).corner_radius(6.0).inner_margin(8.0).show(ui, |ui| {
                ui.horizontal(|ui| {
                    let active = st.scenario.as_deref() == Some(name);
                    ui.vertical(|ui| {
                        ui.set_width(ui.available_width() - 110.0);
                        ui.label(RichText::new(name).strong().monospace().color(if active { MP_GREEN } else { egui::Color32::WHITE }));
                        ui.label(RichText::new(desc).color(egui::Color32::LIGHT_GRAY));
                    });
                    if common::action_button(ui, if active { tr("Restart") } else { tr("Run") }).clicked() {
                        if !st.running {
                            app.send(Command::SimStart(app.sim.vehicle));
                        }
                        app.send(Command::SimScenario(name.to_owned()));
                    }
                });
            });
            ui.add_space(4.0);
        }

        common::section(ui, tr("Live injection"));
        ui.horizontal_wrapped(|ui| {
            for inj in [Injection::JamGps, Injection::SpoofGps, Injection::VioLoss, Injection::Wind, Injection::ClearAll] {
                let b = egui::Button::new(RichText::new(inj.label()).strong()).min_size(egui::vec2(150.0, 32.0));
                if ui.add(b).clicked() {
                    app.send(Command::SimInject(inj));
                }
            }
        });
        if !st.active_injections.is_empty() {
            ui.label(format!("Active: {}", st.active_injections.join(", ")));
        }

        common::section(ui, tr("Effect on navigation (live)"));
        let v = &app.snap.vehicle;
        let g = &app.snap.gnss;
        egui::Grid::new("sim_live").num_columns(2).show(ui, |ui| {
            ui.label("GPS");
            ui.label(RichText::new(format!("{} — {} sats, HDOP {:.1}", v.gps[0].fix_label(), v.gps[0].satellites, v.gps[0].hdop)).color(grade_color(g.gnss_level)));
            ui.end_row();
            ui.label(tr("Active source set"));
            ui.label(format!("{} — {}", g.active_set, g.source_sets.get((g.active_set.clamp(1, 3) - 1) as usize).map(|s| s.describe()).unwrap_or_default()));
            ui.end_row();
            ui.label(tr("Estimator"));
            ui.label(RichText::new(g.estimator_grade.label()).color(grade_color(g.estimator_grade)).strong());
            ui.end_row();
            ui.label("VIO");
            ui.label(format!("{} quality {:.0}%, drift {}", if g.vio.tracking { "tracking" } else { "LOST" }, g.vio.quality_pct, app.settings.units.dist(g.vio.drift_m as f64)));
            ui.end_row();
            ui.label(tr("Fallback"));
            ui.label(&g.fallback_state);
            ui.end_row();
        });
        if ui.button(tr("Open GNSS-DENIED view →")).clicked() {
            app.tab = Tab::GnssDenied;
        }
    });
}

fn show_gazebo(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, "ROS 2 / Gazebo");
    let status = app.snap.gazebo.clone();
    let can_connect = matches!(
        app.snap.link.state,
        LinkState::Disconnected | LinkState::Error(_)
    ) && !app.snap.sim.running;
    let idle = matches!(status.phase, GazeboPhase::Stopped | GazeboPhase::Failed);
    if cfg!(target_os = "linux") {
        ui.horizontal_wrapped(|ui| match status.phase {
            GazeboPhase::Stopped | GazeboPhase::Failed => {
                if ui
                    .add_enabled(can_connect, egui::Button::new(tr("Start Gazebo")))
                    .clicked()
                {
                    app.send(Command::GazeboStart {
                        headless: app.sim.gazebo_headless,
                    });
                }
                ui.checkbox(&mut app.sim.gazebo_headless, tr("Headless"));
            }
            GazeboPhase::Starting | GazeboPhase::Running => {
                if ui.button(tr("Stop Gazebo")).clicked() {
                    app.send(Command::GazeboStop);
                }
                if status.phase == GazeboPhase::Starting {
                    ui.spinner();
                    ui.label(tr("Waiting for Gazebo heartbeat"));
                }
            }
            GazeboPhase::Stopping => {
                ui.spinner();
                ui.label(tr("Stopping Gazebo"));
            }
        });
    }
    if let Some(error) = &status.error {
        ui.colored_label(BAD, error);
    }
    if let Some(log) = &status.log {
        ui.label(
            RichText::new(log.display().to_string())
                .monospace()
                .color(MUTED),
        );
    }
    ui.horizontal_wrapped(|ui| {
        let connect = egui::Button::new(tr("Connect to Gazebo"));
        if ui.add_enabled(can_connect && idle, connect).clicked() {
            app.send(Command::Connect(ConnectionRequest {
                kind: ConnectionKind::GazeboIris,
                target_sysid: None,
            }));
        }
        ui.label(format!("UDP {GAZEBO_IRIS_MAVLINK_PORT}"));
        ui.hyperlink_to(
            tr("Gazebo setup guide"),
            "https://github.com/jonathanvineet/mission_planner_rust/blob/main/docs/ros2-gazebo.md",
        );
    });
}

fn show_ros(ui: &mut Ui, app: &mut MpApp) {
    common::section(ui, tr("ROS 2 telemetry"));
    let status = app.snap.ros.clone();
    let active = status.starting || status.connected;
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Odometry topic"));
        ui.add_enabled(
            !active,
            egui::TextEdit::singleline(&mut app.settings.ros_odometry_topic).desired_width(150.0),
        );
        ui.label(tr("Map topic"));
        ui.add_enabled(
            !active,
            egui::TextEdit::singleline(&mut app.settings.ros_map_topic).desired_width(110.0),
        );
        ui.label(tr("Vehicle TF frame"));
        ui.add_enabled(
            !active,
            egui::TextEdit::singleline(&mut app.settings.ros_base_frame).desired_width(110.0),
        );
        if active {
            if ui.button(tr("Disconnect ROS 2")).clicked() {
                app.send(Command::RosStop);
            }
        } else if ui
            .add_enabled(
                !app.settings.ros_odometry_topic.trim().is_empty()
                    && !app.settings.ros_map_topic.trim().is_empty()
                    && !app.settings.ros_base_frame.trim().is_empty(),
                egui::Button::new(tr("Connect ROS 2")),
            )
            .clicked()
        {
            app.send(Command::RosStart {
                odometry: app.settings.ros_odometry_topic.clone(),
                map_topic: app.settings.ros_map_topic.clone(),
                base_frame: app.settings.ros_base_frame.clone(),
            });
        }
    });
    if ui.button(tr("Live ROS map")).clicked() {
        app.gnss.tab = crate::ui::gnss::GnssTab::RosMap;
        app.tab = Tab::GnssDenied;
    }
    if status.starting {
        ui.spinner();
    }
    if let Some(error) = status.error {
        ui.colored_label(BAD, error);
        if let Some(log) = status.log {
            ui.label(
                RichText::new(log.display().to_string())
                    .monospace()
                    .color(MUTED),
            );
        }
    }
    if !status.connected {
        return;
    }
    let (clock, clock_age) = status.clock.map_or_else(
        || (tr("Waiting for samples").to_owned(), None),
        |(ns, age)| (format!("{:.2} s", ns as f64 / 1e9), Some(age)),
    );
    ros_sample(ui, "/clock", &clock, clock_age);
    let (odom, odom_age) = status.odometry.map_or_else(
        || (tr("Waiting for samples").to_owned(), None),
        |(odom, age)| {
            let [x, y, z] = odom.position;
            (
                format!(
                    "{} → {}   [{x:.2}, {y:.2}, {z:.2}] m   {:.0}°",
                    odom.frame,
                    odom.child_frame,
                    odom.yaw.to_degrees()
                ),
                Some(age),
            )
        },
    );
    ros_sample(ui, app.settings.ros_odometry_topic.trim(), &odom, odom_age);
}

fn ros_sample(ui: &mut Ui, topic: &str, text: &str, age: Option<f64>) {
    ui.horizontal_wrapped(|ui| {
        ui.monospace(topic);
        let color = if age.is_some_and(|a| a > 2.0) {
            MUTED
        } else {
            OK
        };
        ui.colored_label(color, text);
        if let Some(age) = age.filter(|a| *a > 2.0) {
            ui.label(format!("{} ({age:.1} s)", tr("Stale")));
        }
    });
}
