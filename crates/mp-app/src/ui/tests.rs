//! Headless egui frame tests: every screen and sub-page is rendered against the DemoBackend
//! (disconnected and connected, across a GPS-loss event) and must not panic or trip a
//! PanelGuard.

use super::common::{FilePurpose, FileResult, frame, frame_with};
use super::{config, data, gnss, plan, setup};
use crate::app::{MpApp, Tab};
use crate::backend::demo::DemoBackend;
use crate::backend::{Backend, Command, ConnectionKind, ConnectionRequest, MissionKind};
use crate::settings::SettingsStore;
use egui::{Event, Key, Modifiers, RawInput};

struct Harness {
    ctx: egui::Context,
    app: MpApp,
    demo: DemoBackend,
}

impl Harness {
    fn new() -> Self {
        let demo = DemoBackend::manual();
        let mut app = MpApp::new(Box::new(demo.clone()), SettingsStore::memory(), false);
        app.files.enabled = false;
        Harness {
            ctx: egui::Context::default(),
            app,
            demo,
        }
    }

    fn connected() -> Self {
        let mut h = Self::new();
        h.app.send(Command::Connect(ConnectionRequest {
            kind: ConnectionKind::Udp { port: 14550 },
            target_sysid: None,
        }));
        h.advance(4.0);
        assert!(h.app.connected(), "demo backend should connect");
        h
    }

    /// Advance the backend by `secs` in 0.1 s steps, rendering a frame each 0.5 s.
    fn advance(&mut self, secs: f64) {
        let steps = (secs / 0.1).round() as usize;
        for i in 0..steps {
            self.demo.pump(0.1);
            if i % 5 == 4 {
                self.frame();
            }
        }
        self.frame();
    }

    fn frame(&mut self) {
        let app = &mut self.app;
        frame(&self.ctx, |ui| app.ui(ui));
        if let Some((panel, msg)) = self.app.guard.any_failed() {
            panic!("panel {panel} failed: {msg}");
        }
    }

    fn frames(&mut self, n: usize) {
        for _ in 0..n {
            self.demo.pump(0.05);
            self.frame();
        }
    }

    fn key(&mut self, modifiers: Modifiers, key: Key) {
        let raw = RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(1600.0, 1000.0),
            )),
            events: vec![Event::Key {
                key,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers,
            }],
            ..Default::default()
        };
        let app = &mut self.app;
        frame_with(&self.ctx, raw, |ui| app.ui(ui));
    }
}

#[test]
fn language_switch_keeps_stable_tab_ids() {
    let mut h = Harness::connected();
    for language in crate::i18n::Language::ALL {
        h.app.settings.language = language;
        for tab in Tab::ALL {
            h.app.tab = tab;
            h.frames(2);
            assert_eq!(h.app.settings.last_tab, tab.label());
            assert!(h.app.guard.any_failed().is_none());
        }
    }
}

#[test]
fn every_tab_renders_disconnected() {
    let mut h = Harness::new();
    for t in Tab::ALL {
        h.app.tab = t;
        h.frames(3);
    }
}

#[test]
fn every_tab_renders_connected_through_gps_loss() {
    let mut h = Harness::connected();
    // walk into the periodic GPS-loss window (starts at 70 s of each 150 s cycle)
    for t in Tab::ALL {
        h.app.tab = t;
        h.advance(12.0);
    }
    assert!(h.app.snap.time_s > 70.0);
    h.app.tab = Tab::GnssDenied;
    h.advance(10.0);
    assert!(
        !h.app.snap.alerts.is_empty(),
        "GPS loss should raise alerts"
    );
}

#[test]
fn data_lower_tabs_render() {
    let mut h = Harness::connected();
    h.app.tab = Tab::Data;
    for t in data::LowerTab::ALL {
        h.app.data.lower = t;
        h.frames(2);
    }
    h.app.data.quick_edit = true;
    h.app.data.lower = data::LowerTab::Quick;
    h.frames(2);
    // right-click context menu state
    h.app.data.ctx_click = Some((h.app.snap.vehicle.lat, h.app.snap.vehicle.lon));
    h.frames(2);
}

#[test]
fn setup_pages_render() {
    let mut h = Harness::connected();
    h.app.tab = Tab::Setup;
    let (m, o) = setup::SetupPage::pages_for(h.app.snap.vehicle.vehicle_type);
    for p in m.into_iter().chain(o) {
        h.app.setup.page = p;
        h.frames(2);
    }
    // run calibrations while their pages are visible
    h.app.setup.page = setup::SetupPage::Accel;
    h.app.send(Command::AccelCalStart);
    h.advance(1.0);
    assert!(h.app.snap.calibration.accel.active);
    h.app.setup.page = setup::SetupPage::Compass;
    h.app.send(Command::CompassCalStart);
    h.advance(3.0);
    h.app.setup.page = setup::SetupPage::Radio;
    h.app.send(Command::RadioCalStart);
    h.advance(2.0);
    assert!(h.app.snap.calibration.radio.active);
}

#[test]
fn config_pages_render_and_write_params() {
    let mut h = Harness::connected();
    h.app.tab = Tab::Config;
    for p in config::ConfigPage::ALL {
        h.app.config.page = p;
        h.frames(2);
    }
    h.app.config.page = config::ConfigPage::FullList;
    h.app.config.search = "batt".into();
    h.frames(2);
    // stage an edit and write it
    h.app.config.edits.insert("BATT_CAPACITY".into(), 4321.0);
    h.app.config.only_modified = true;
    h.frames(2);
    for c in h.app.config.write_all() {
        h.app.send(c);
    }
    h.advance(1.0);
    assert!(h.app.config.edits.is_empty(), "edit cleared after ack");
    assert_eq!(h.app.params.value("BATT_CAPACITY"), Some(4321.0));
    // load a param file through the file-result path
    h.app.files.inject(FileResult::Opened {
        purpose: FilePurpose::LoadParams,
        path: "t.param".into(),
        bytes: Ok(b"BATT_CAPACITY,1000\nNOT_A_PARAM,1\n".to_vec()),
    });
    h.frames(2);
    assert_eq!(h.app.config.edits.get("BATT_CAPACITY"), Some(&1000.0));
    h.app.files.inject(FileResult::Opened {
        purpose: FilePurpose::CompareParams,
        path: "t.param".into(),
        bytes: Ok(b"BATT_CAPACITY,1000\n".to_vec()),
    });
    h.frames(2);
    assert!(h.app.config.compare.is_some());
}

#[test]
fn plan_screen_modes_and_files() {
    let mut h = Harness::connected();
    h.app.tab = Tab::Plan;
    h.advance(1.0);
    assert!(
        !h.app.plan.editor.rows(MissionKind::Mission).is_empty(),
        "mission auto-read on connect"
    );
    for k in [MissionKind::Mission, MissionKind::Fence, MissionKind::Rally] {
        h.app.plan.kind = k;
        h.frames(2);
    }
    h.app.plan.kind = MissionKind::Mission;
    h.app.plan.show_terrain = true;
    h.app.plan.show_survey = true;
    h.app.plan.draw = plan::DrawMode::Polygon;
    let home = h.app.plan.editor.home();
    h.app.plan.polygon = vec![
        (home.lat + 0.001, home.lon - 0.001),
        (home.lat + 0.001, home.lon + 0.001),
        (home.lat - 0.001, home.lon + 0.001),
        (home.lat - 0.001, home.lon - 0.001),
    ];
    h.frames(3);
    h.app.plan.ctx_click = Some((home.lat, home.lon));
    h.frames(2);
    // load a .waypoints file
    let wpl = "QGC WPL 110\n0\t1\t0\t16\t0\t0\t0\t0\t-35.0\t149.0\t580\t1\n1\t0\t3\t22\t0\t0\t0\t0\t0\t0\t20\t1\n2\t0\t3\t16\t0\t0\t0\t0\t-35.001\t149.001\t50\t1\n";
    h.app.files.inject(FileResult::Opened {
        purpose: FilePurpose::LoadMission,
        path: "m.waypoints".into(),
        bytes: Ok(wpl.as_bytes().to_vec()),
    });
    h.frames(2);
    assert_eq!(h.app.plan.editor.rows(MissionKind::Mission).len(), 2);
    // undo / redo shortcuts
    h.key(Modifiers::COMMAND, Key::Z);
    h.frames(1);
    h.key(Modifiers::COMMAND, Key::Y);
    h.frames(1);
    assert_eq!(h.app.plan.editor.rows(MissionKind::Mission).len(), 2);
    // write to vehicle and read back
    let rows = h.app.plan.editor.rows(MissionKind::Mission).to_vec();
    h.app.send(Command::WriteMission {
        kind: MissionKind::Mission,
        rows,
    });
    h.advance(1.0);
    assert!(!h.app.plan.editor.dirty);
}

#[test]
fn gnss_tabs_render_and_planner_sends_targets() {
    let mut h = Harness::connected();
    h.app.tab = Tab::GnssDenied;
    for t in gnss::GnssTab::ALL {
        h.app.gnss.tab = t;
        h.frames(2);
    }
    h.app.gnss.tab = gnss::GnssTab::Planner;
    let v = &h.app.snap.vehicle;
    let here = [v.local_ned[0], v.local_ned[1]];
    let at = |n: f32, e: f32| [here[0] + n, here[1] + e];
    h.app.gnss.planner.center_on(here);
    h.app.gnss.planner.goals = vec![at(5.0, 5.0), at(-4.0, 6.0)];
    h.app.gnss.planner.nogo = vec![vec![at(1.0, 1.0), at(1.0, 3.0), at(3.0, 3.0), at(3.0, 1.0)]];
    h.app.gnss.planner.mark_dirty();
    h.frames(2);
    let targets = h.app.gnss.planner.targets();
    assert!(targets.len() >= 2, "route: {:?}", h.app.gnss.planner.route);
    h.app.send(Command::GuidedLocalTargets(targets));
    h.advance(1.0);
    assert!(h.app.snap.vehicle.mode.eq_ignore_ascii_case("guided"));
    // checklist with hand test in progress
    h.app.gnss.tab = gnss::GnssTab::Checklist;
    h.app.send(Command::HandTestStart);
    h.advance(1.0);
    // source switch through the confirmation dialog
    h.app.gnss.tab = gnss::GnssTab::Source;
    h.app
        .ask("Switch", "Switch to set 2?", vec![Command::SetSourceSet(2)]);
    h.frames(2);
    assert!(h.app.confirm.is_some(), "dialog stays open until answered");
    let cmds = h.app.confirm.take().map(|c| c.commands).unwrap_or_default();
    for c in cmds {
        h.app.send(c);
    }
    h.advance(1.0);
    assert_eq!(h.app.snap.gnss.active_set, 2);
}

#[test]
fn floor_plan_image_loads() {
    let mut h = Harness::connected();
    h.app.tab = Tab::GnssDenied;
    h.app.gnss.tab = gnss::GnssTab::Planner;
    let mut png = Vec::new();
    let img = image::RgbaImage::from_fn(32, 16, |x, _| {
        if x == 10 {
            image::Rgba([0, 0, 0, 255])
        } else {
            image::Rgba([255, 255, 255, 255])
        }
    });
    image::DynamicImage::ImageRgba8(img)
        .write_to(&mut std::io::Cursor::new(&mut png), image::ImageFormat::Png)
        .unwrap();
    h.app.files.inject(FileResult::Opened {
        purpose: FilePurpose::FloorPlan,
        path: "floor.png".into(),
        bytes: Ok(png),
    });
    for _ in 0..50 {
        h.frames(1);
        if h.app.gnss.planner.floor.is_some() {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(20));
    }
    assert!(h.app.gnss.planner.floor.is_some());
    assert!((h.app.gnss.planner.size_m[0] - h.app.gnss.planner.size_m[1] / 2.0).abs() < 0.01);
    h.frames(2);
}

#[test]
fn sim_and_logs_flows() {
    let mut h = Harness::new();
    h.app.tab = Tab::Simulation;
    h.app
        .send(Command::SimStart(crate::backend::VehicleType::Copter));
    h.app
        .send(Command::SimScenario("gps-jam-mid-mission".into()));
    h.advance(2.0);
    assert!(h.app.snap.sim.running);
    h.app
        .send(Command::SimInject(crate::backend::Injection::JamGps));
    h.advance(1.0);
    h.app.tab = Tab::Logs;
    let dir = std::env::temp_dir().join(format!("mp-app-ui-test-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("t.log");
    std::fs::write(&path, crate::backend::demo::synth_text_log(3)).unwrap();
    h.app.files.inject(FileResult::Picked {
        purpose: FilePurpose::OpenLog,
        path: path.clone(),
    });
    h.advance(1.0);
    let log = h.app.logs.log.clone().expect("log opened");
    assert!(!log.messages.is_empty());
    assert!(!h.app.logs.selected.is_empty());
    h.app.logs.filter = "att".into();
    h.frames(2);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn shortcuts_switch_tabs_and_connect() {
    let mut h = Harness::new();
    h.frames(1);
    h.key(Modifiers::COMMAND, Key::Num2);
    assert_eq!(h.app.tab, Tab::Plan);
    h.key(Modifiers::NONE, Key::F1);
    assert_eq!(h.app.tab, Tab::Help);
    h.key(Modifiers::COMMAND, Key::D);
    h.advance(3.0);
    assert!(h.app.connected());
    h.app.help.show_diag = true;
    h.frames(2);
}

#[test]
fn confirm_dialog_renders_and_toasts_show() {
    let mut h = Harness::connected();
    h.app.ask(
        "Arm",
        "Arm the vehicle?",
        vec![Command::Arm {
            arm: true,
            force: false,
        }],
    );
    h.app.toasts.warn("hello");
    h.app.toasts.error("bad");
    h.frames(3);
    assert!(h.app.confirm.is_some());
    assert!(h.demo.snapshot().vehicle.connected);
}

fn switch_vehicle(h: &mut Harness, vt: crate::backend::VehicleType) {
    h.app.send(Command::SimStart(vt));
    h.advance(3.0);
    assert_eq!(h.app.snap.vehicle.vehicle_type, vt);
}

#[test]
fn every_vehicle_type_renders_setup_and_config() {
    use crate::backend::VehicleType;
    let mut h = Harness::connected();
    for vt in VehicleType::ALL {
        switch_vehicle(&mut h, vt);
        h.app.tab = Tab::Setup;
        let (m, o) = setup::SetupPage::pages_for(vt);
        for p in m.into_iter().chain(o) {
            h.app.setup.page = p;
            h.frames(2);
            assert_eq!(h.app.setup.page, p, "{vt:?} {p:?} reset unexpectedly");
        }
        h.app.tab = Tab::Config;
        for p in config::ConfigPage::pages_for(vt) {
            h.app.config.page = p;
            h.frames(2);
        }
        // a page that does not exist for this vehicle falls back
        if vt != VehicleType::Copter && vt != VehicleType::Heli {
            h.app.config.page = config::ConfigPage::BasicTuning;
            h.frames(1);
            assert_eq!(h.app.config.page, config::ConfigPage::FullList);
        }
        for t in [Tab::Data, Tab::Plan] {
            h.app.tab = t;
            h.frames(2);
        }
    }
}

#[test]
fn vehicle_specific_params_and_modes() {
    use crate::backend::VehicleType;
    let mut h = Harness::connected();
    switch_vehicle(&mut h, VehicleType::Rover);
    assert!(h.app.params.get("ATC_STR_RAT_P").is_some());
    assert!(h.app.params.get("MODE1").is_some());
    let layout = setup::current_layout(&h.app);
    assert_eq!(layout.class_name, "Rover");
    switch_vehicle(&mut h, VehicleType::Sub);
    assert_eq!(setup::current_layout(&h.app).motor_count(), 6);
    assert!(!setup::SetupPage::FlightModes.available_for(VehicleType::Sub));
    switch_vehicle(&mut h, VehicleType::QuadPlane);
    assert!(h.app.params.get("Q_FRAME_CLASS").is_some());
    assert_eq!(setup::current_layout(&h.app).motor_count(), 4);
}

#[test]
fn frame_change_updates_motor_test_layout() {
    let mut h = Harness::connected();
    h.app.tab = Tab::Setup;
    h.app.setup.page = setup::SetupPage::MotorTest;
    h.frames(1);
    assert_eq!(setup::current_layout(&h.app).motor_count(), 4);
    for (class, n) in [
        (2.0, 6),
        (3.0, 8),
        (12.0, 12),
        (14.0, 10),
        (7.0, 3),
        (6.0, 2),
    ] {
        h.app.send(Command::SetParam {
            name: "FRAME_CLASS".into(),
            value: class,
        });
        h.advance(0.5);
        assert_eq!(
            setup::current_layout(&h.app).motor_count(),
            n,
            "class {class}"
        );
        h.frames(2);
    }
    // disarm then run a sequence test and stop
    h.app.send(Command::Arm {
        arm: false,
        force: true,
    });
    h.advance(0.5);
    h.app.send(Command::MotorTest {
        motor: 1,
        throttle_pct: 5.0,
        duration_s: 1.0,
        count: 3,
    });
    h.advance(0.3);
    assert!(
        h.app
            .snap
            .calibration
            .motor_test_message
            .contains("in sequence"),
        "{}",
        h.app.snap.calibration.motor_test_message
    );
    h.app.send(Command::MotorTestStopAll);
    h.advance(0.3);
    assert!(
        h.app
            .snap
            .calibration
            .motor_test_message
            .contains("stopped")
    );
}

#[test]
fn hardware_pages_flow() {
    let mut h = Harness::connected();
    h.app.tab = Tab::Setup;
    // joystick
    h.app.setup.page = setup::SetupPage::Joystick;
    h.app.send(Command::JoystickSelect(Some(0)));
    h.app.send(Command::JoystickEnable(true));
    h.advance(1.0);
    assert!(h.app.snap.joystick.enabled);
    assert!(h.app.setup.hw.joy_edit.is_some());
    // SiK
    h.app.setup.page = setup::SetupPage::SikRadio;
    h.app.send(Command::SikLoad);
    h.advance(2.0);
    assert!(
        h.app.setup.hw.sik_edit.is_some(),
        "edit copy created from loaded settings"
    );
    if let Some((_, Some(r))) = h.app.setup.hw.sik_edit.as_mut() {
        r.params[2].value = 99;
    }
    h.frames(2);
    // DroneCAN
    h.app.setup.page = setup::SetupPage::DroneCan;
    h.app.send(Command::CanStartBus(1));
    h.advance(1.5);
    assert_eq!(h.app.snap.dronecan.nodes.len(), 5);
    h.app.send(Command::CanReadNodeParams(10));
    h.advance(0.5);
    assert_eq!(
        h.app.setup.hw.can_param_edit.len(),
        h.app
            .snap
            .dronecan
            .node_params
            .as_ref()
            .map(|p| p.1.len())
            .unwrap_or(0)
    );
    h.app.files.inject(FileResult::Picked {
        purpose: FilePurpose::CanFirmware(21, h.app.snap.dronecan.session),
        path: "esc.bin".into(),
    });
    h.advance(1.0);
    assert!(h.app.snap.dronecan.update_progress.is_some());
    // tracker
    h.app.setup.page = setup::SetupPage::AntennaTracker;
    h.app.setup.hw.tracker_kind = 1;
    let k = h.app.setup.hw.tracker_connection();
    h.app.send(Command::TrackerConnect(k));
    h.advance(2.0);
    assert!(h.app.snap.tracker.connected);
    h.app.send(Command::TrackerServoTest {
        yaw_pwm: 1700,
        pitch_pwm: 1600,
    });
    h.advance(1.0);
    assert_eq!(h.app.snap.tracker.mode, "ServoTest");
}

#[test]
fn adsb_layer_and_imperial_units_render() {
    let mut h = Harness::connected();
    h.app.settings.units = crate::units::Units::imperial();
    assert!(!h.app.snap.adsb.is_empty());
    for t in Tab::ALL {
        h.app.tab = t;
        h.frames(2);
    }
    h.app.tab = Tab::Plan;
    h.app.plan.show_survey = true;
    h.app.plan.show_terrain = true;
    h.frames(2);
    h.app.settings.show_adsb = false;
    h.app.tab = Tab::Data;
    h.frames(1);
}

#[derive(Clone, Default)]
struct Recorder(std::sync::Arc<std::sync::Mutex<Vec<String>>>);

impl crate::speech::Speech for Recorder {
    fn say(&self, text: &str) {
        if let Ok(mut v) = self.0.lock() {
            v.push(text.to_owned());
        }
    }
}

#[test]
fn speech_hook_receives_announcements() {
    let mut h = Harness::new();
    let rec = Recorder::default();
    h.app.set_speech(Box::new(rec.clone()));
    h.app.settings.speech = true;
    h.app.send(Command::Connect(ConnectionRequest {
        kind: ConnectionKind::Udp { port: 14550 },
        target_sysid: None,
    }));
    h.advance(4.0);
    h.app.send(Command::SetMode("Loiter".into()));
    h.advance(1.0);
    let said = rec.0.lock().map(|v| v.clone()).unwrap_or_default();
    assert!(said.iter().any(|s| s.starts_with("Connected")), "{said:?}");
    assert!(said.iter().any(|s| s == "Mode Loiter"), "{said:?}");
    // disabled: nothing more is spoken
    h.app.settings.speech = false;
    h.app.send(Command::SetMode("RTL".into()));
    h.advance(1.0);
    assert!(
        !rec.0
            .lock()
            .map(|v| v.iter().any(|s| s == "Mode RTL"))
            .unwrap_or(true)
    );
}

#[test]
fn tools_pages_flow() {
    use super::tools::ToolsPage;
    use crate::backend::{Formation, GeotagMatch, NmeaSource};
    let mut h = Harness::connected();
    // Ctrl+F opens TOOLS, like Mission Planner's hidden menu
    h.app.tab = Tab::Data;
    h.key(Modifiers::COMMAND, Key::F);
    assert_eq!(h.app.tab, Tab::Tools);
    for p in ToolsPage::ALL {
        h.app.tools.page = p;
        h.frames(2);
    }
    // inspector: filter + expand + pause
    h.app.tools.page = ToolsPage::Inspector;
    h.advance(1.0);
    assert!(h.app.snap.inspector.entries.len() > 10);
    h.app.tools.inspector_filter = "GLOBAL_POSITION".into();
    let e = h.app.snap.inspector.filtered(&h.app.tools.inspector_filter)[0].clone();
    h.app
        .tools
        .inspector_open
        .push((e.sysid, e.compid, e.msgid));
    h.frames(2);
    h.app.send(Command::InspectorPause(true));
    h.advance(0.5);
    assert!(h.app.snap.inspector.paused);
    // follow-me over UDP
    h.app.tools.page = ToolsPage::FollowMe;
    h.app.tools.follow_udp = true;
    h.app.tools.follow.offset_e_m = 8.0;
    let cfg = h.app.tools.follow_config();
    assert_eq!(cfg.source, NmeaSource::Udp { port: 10110 });
    h.app.send(Command::FollowMeStart(cfg));
    h.advance(3.0);
    assert!(h.app.snap.follow_me.active && h.app.snap.follow_me.targets_sent > 0);
    h.app.send(Command::FollowMeStop);
    h.advance(0.3);
    assert!(!h.app.snap.follow_me.active);
    // swarm
    h.app.tools.page = ToolsPage::Swarm;
    assert_eq!(h.app.snap.swarm.vehicles.len(), 4);
    h.app.send(Command::SwarmSetFormation {
        formation: Formation::Ring,
        spacing_m: 15.0,
    });
    h.app
        .send(Command::SwarmSetLeader(h.app.snap.vehicle.sysid));
    h.app.send(Command::SwarmArmAll(true));
    h.app.send(Command::SwarmTakeoffAll(12.0));
    h.app.send(Command::SwarmFollow(true));
    h.advance(2.0);
    let s = &h.app.snap.swarm;
    assert_eq!(
        (s.formation, s.spacing_m, s.following),
        (Formation::Ring, 15.0, true)
    );
    assert!(
        s.vehicles
            .iter()
            .filter(|v| v.sysid != h.app.snap.vehicle.sysid)
            .all(|v| v.armed && v.slot_error_m.is_some())
    );
    // geotag: files picked via the dialog plumbing, then match + offset
    h.app.tools.page = ToolsPage::Geotag;
    h.app.files.inject(FileResult::Picked {
        purpose: FilePurpose::GeotagLog,
        path: "flight.bin".into(),
    });
    h.app.files.inject(FileResult::Picked {
        purpose: FilePurpose::GeotagFolder,
        path: "/photos".into(),
    });
    h.frames(1);
    assert_eq!(h.app.tools.geotag_log, "flight.bin");
    h.app.send(Command::GeotagLoad {
        log: h.app.tools.geotag_log.clone(),
        folder: h.app.tools.geotag_folder.clone(),
    });
    h.advance(1.0);
    assert_eq!(h.app.snap.geotag.photos, 24);
    h.app.send(Command::GeotagSetMode(GeotagMatch::ByTrack));
    h.app.send(Command::GeotagEstimateOffset);
    h.advance(0.5);
    assert!(h.app.snap.geotag.rows.iter().all(|r| r.matched));
    // terrain server
    h.app.tools.page = ToolsPage::Terrain;
    h.advance(4.0);
    assert!(h.app.snap.terrain.requests_served > 0);
    h.app.send(Command::TerrainServerEnable(false));
    h.advance(0.3);
    assert!(!h.app.snap.terrain.enabled);
}

#[test]
fn camera_nmea_out_and_firmware_port_prompt() {
    let mut h = Harness::connected();
    h.app.tab = Tab::Tools;
    h.app.tools.page = super::tools::ToolsPage::Camera;
    h.frames(2);
    h.app.send(Command::CameraRefresh);
    h.advance(0.3);
    assert_eq!(h.app.snap.camera.streams.len(), 1);
    h.app.send(Command::CameraCapture);
    h.app.send(Command::CameraRecord(true));
    h.advance(0.3);
    assert!(h.app.snap.camera.recording && h.app.snap.camera.images_captured == 1);
    h.frames(2);
    h.app.tools.page = super::tools::ToolsPage::NmeaOut;
    h.frames(2);
    h.app.tools.nmea_out_serial = true;
    h.frames(2);
    assert!(matches!(
        h.app.tools.nmea_out,
        crate::backend::NmeaOutput::Serial { .. }
    ));
    h.app.tools.nmea_out_serial = false;
    h.frames(2);
    h.app
        .send(Command::NmeaOutStart(h.app.tools.nmea_out.clone()));
    h.advance(0.3);
    assert!(h.app.snap.nmea_out.active);
    h.frames(2);
    h.app.send(Command::NmeaOutStop);
    h.advance(0.3);
    assert!(!h.app.snap.nmea_out.active);
    // DroneCAN save/erase
    h.app.tab = Tab::Setup;
    h.app.setup.page = setup::SetupPage::DroneCan;
    h.app.send(Command::CanSaveNodeParams(10));
    h.app.send(Command::CanEraseNodeParams(10));
    h.advance(0.3);
    h.frames(2);
}

#[test]
fn quick_derived_values_and_script_commands() {
    let mut h = Harness::connected();
    h.advance(20.0);
    let q = h.app.snap.quick;
    assert!(q.time_in_air_s > 0.0 && q.mah_used > 0.0 && q.distance_travelled_m > 0.0);
    let names: Vec<&str> = q.named_values().iter().map(|n| n.name).collect();
    assert!(names.contains(&"dist_to_home") && names.contains(&"battery_time_left"));
    h.app.tab = Tab::Data;
    h.app.data.lower = data::LowerTab::Quick;
    h.app.settings.quick_fields = vec![
        "mah_used".into(),
        "battery_time_left".into(),
        "dist_to_wp".into(),
    ];
    h.frames(2);
    assert_eq!(
        data::quick_value(h.app.settings.units, "battery_time_left", 754.0, "s").0,
        "12:34"
    );
    // scripts: upload, restart, delete
    h.app.data.lower = data::LowerTab::Scripts;
    h.app.files.inject(FileResult::Picked {
        purpose: FilePurpose::ScriptUpload,
        path: "/tmp/terrain_warn.lua".into(),
    });
    h.frames(1);
    h.advance(0.3);
    assert!(
        h.app
            .snap
            .scripts
            .iter()
            .any(|s| s.name == "terrain_warn.lua" && !s.running)
    );
    h.app.send(Command::RestartScripting);
    h.advance(0.3);
    assert!(
        h.app
            .snap
            .scripts
            .iter()
            .any(|s| s.name == "terrain_warn.lua" && s.running)
    );
    h.app.send(Command::DeleteScript("terrain_warn.lua".into()));
    h.advance(0.3);
    assert!(
        !h.app
            .snap
            .scripts
            .iter()
            .any(|s| s.name == "terrain_warn.lua")
    );
    h.frames(2);
}
