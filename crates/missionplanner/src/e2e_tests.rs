//! End-to-end tests: LiveBackend against mp-core's FakeAutopilot, the built-in simulator, tlog
//! files, and a headless egui run of the whole GUI.

use std::sync::Arc;
use std::time::Duration;

use mavlink::{MavHeader, MavlinkVersion};
use mp_app::backend::{
    Backend, BackendEvent, Command, LinkState, MissionKind, MissionRow, VehicleType,
};
use mp_core::dialect::{
    GLOBAL_POSITION_INT_DATA, HEARTBEAT_DATA, MavAutopilot, MavMessage, MavModeFlag, MavState,
    MavType,
};
use mp_core::testing::{FakeAutopilot, FakeConfig};

use crate::{LiveBackend, LiveConfig};

const T: Duration = Duration::from_secs(20);

fn connect_fake(cfg: FakeConfig) -> (LiveBackend, FakeAutopilot) {
    let (gcs, fake) = FakeAutopilot::spawn_pair(cfg);
    let b = LiveBackend::spawn(LiveConfig::for_tests());
    b.attach_transport(gcs, "fake autopilot");
    (b, fake)
}

fn result_for(b: &LiveBackend, what: &str) -> (bool, String) {
    let w = what.to_string();
    let (ev, others) = b.wait_event(
        T,
        move |e| matches!(e, BackendEvent::CommandResult { what, .. } if *what == w),
    );
    match ev {
        Some(BackendEvent::CommandResult { ok, text, .. }) => (ok, text),
        _ => panic!("no CommandResult for {what}; got {others:?}"),
    }
}

fn chars50(s: &str) -> mavlink::types::CharArray<50> {
    let mut b = [0u8; 50];
    for (d, c) in b.iter_mut().zip(s.bytes()) {
        *d = c;
    }
    b.into()
}

/// Lets a test keep a handle on the backend it gives to the GUI.
struct SharedBackend(Arc<LiveBackend>);

impl Backend for SharedBackend {
    fn name(&self) -> &str {
        self.0.name()
    }
    fn send(&self, cmd: Command) {
        self.0.send(cmd)
    }
    fn snapshot(&self) -> Arc<mp_app::backend::BackendSnapshot> {
        self.0.snapshot()
    }
    fn params(&self) -> Arc<mp_app::backend::ParamSet> {
        self.0.params()
    }
    fn drain_events(&self) -> Vec<BackendEvent> {
        self.0.drain_events()
    }
    fn terrain_height(&self, lat: f64, lon: f64) -> Option<f64> {
        self.0.terrain_height(lat, lon)
    }
}

fn row(cmd: u16, lat: f64, lon: f64, alt: f32) -> MissionRow {
    MissionRow {
        command: cmd,
        frame: 3,
        p1: 0.0,
        p2: 0.0,
        p3: 0.0,
        p4: 0.0,
        lat,
        lon,
        alt,
        autocontinue: true,
    }
}

#[test]
fn fake_autopilot_end_to_end() {
    let (b, fake) = connect_fake(FakeConfig {
        custom_mode: 4,
        ..Default::default()
    });
    assert_eq!(b.name(), "Live");
    fake.with_state(|s| s.armed = true);

    // connect: snapshot shows armed / mode / position
    assert!(
        b.wait_snapshot(T, |s| s.link.state == LinkState::Connected
            && s.vehicle.connected
            && s.vehicle.armed
            && s.vehicle.lat != 0.0),
        "snapshot never showed the vehicle: {:?}",
        b.snapshot().link
    );
    let s = b.snapshot();
    assert_eq!(s.vehicle.mode, "Guided");
    assert_eq!(s.vehicle.sysid, 1);
    assert_eq!(s.vehicle.vehicle_type, VehicleType::Copter);
    assert_eq!(s.link.description, "fake autopilot");

    // param download populates ParamSet (auto fetch on connect)
    let n = mp_core::testing::default_params().len();
    assert!(
        b.wait_params(T, |p| p.entries.len() >= n && !p.fetching),
        "params: {}",
        b.params().entries.len()
    );
    let p = b.params();
    assert_eq!(p.value("ANGLE_MAX"), Some(3000.0));
    assert!(p.entries.windows(2).all(|w| w[0].name < w[1].name));
    let gen0 = p.generation;

    // write param
    b.send(Command::SetParam {
        name: "ANGLE_MAX".into(),
        value: 3500.0,
    });
    let (ev, _) = b.wait_event(T, |e| matches!(e, BackendEvent::ParamWritten { .. }));
    assert!(
        matches!(ev, Some(BackendEvent::ParamWritten { ref name, ok: true }) if name == "ANGLE_MAX"),
        "{ev:?}"
    );
    assert!(b.wait_params(T, |p| p.value("ANGLE_MAX") == Some(3500.0)));
    assert!(b.params().generation > gen0);
    assert!(
        fake.state()
            .params
            .iter()
            .any(|(k, v)| k == "ANGLE_MAX" && v.as_f64() == 3500.0)
    );

    // mission upload / download round-trip
    let rows = vec![
        row(22, 0.0, 0.0, 20.0),
        row(16, -35.36, 149.16, 30.0),
        row(16, -35.361, 149.161, 40.0),
    ];
    b.send(Command::WriteMission {
        kind: MissionKind::Mission,
        rows: rows.clone(),
    });
    let (ev, _) = b.wait_event(T, |e| matches!(e, BackendEvent::MissionUploaded { .. }));
    assert!(
        matches!(
            ev,
            Some(BackendEvent::MissionUploaded {
                kind: MissionKind::Mission,
                count: 3
            })
        ),
        "{ev:?}"
    );
    assert_eq!(
        fake.state().missions[&mp_core::MissionType::Mission].len(),
        4
    );
    b.send(Command::ReadMission(MissionKind::Mission));
    let (ev, _) = b.wait_event(T, |e| matches!(e, BackendEvent::MissionDownloaded { .. }));
    match ev {
        Some(BackendEvent::MissionDownloaded {
            kind: MissionKind::Mission,
            rows: back,
            home,
        }) => {
            assert_eq!(back.len(), 3);
            assert!(home.is_some());
            for (a, b) in rows.iter().zip(&back) {
                assert_eq!(a.command, b.command);
                assert!((a.lat - b.lat).abs() < 1e-6 && (a.alt - b.alt).abs() < 1e-3);
            }
        }
        other => panic!("{other:?}"),
    }
    assert!(b.wait_snapshot(T, |s| s.vehicle.mission_count == 3));

    // arm / disarm → CommandResult
    b.send(Command::Arm {
        arm: false,
        force: false,
    });
    assert!(result_for(&b, "Disarm").0);
    assert!(b.wait_snapshot(T, |s| !s.vehicle.armed));
    b.send(Command::Arm {
        arm: true,
        force: false,
    });
    let (ok, text) = result_for(&b, "Arm");
    assert!(ok, "{text}");
    assert!(b.wait_snapshot(T, |s| s.vehicle.armed));

    // mode change and a few plain commands
    b.send(Command::SetMode("Loiter".into()));
    assert!(result_for(&b, "Mode Loiter").0);
    b.send(Command::SetMode("NoSuchMode".into()));
    assert!(!result_for(&b, "Mode NoSuchMode").0);
    b.send(Command::Takeoff { alt: 10.0 });
    assert!(result_for(&b, "Takeoff").0);
    b.send(Command::SetServo {
        channel: 9,
        pwm: 1500,
    });
    assert!(result_for(&b, "Servo 9").0);

    // features without a plug-in answer cleanly
    b.send(Command::SikLoad);
    let (ok, text) = result_for(&b, "SikLoad");
    assert!(!ok && text.contains("SiK"), "{text}");

    // status text reaches the message list
    fake.inject(&MavMessage::STATUSTEXT(mp_core::dialect::STATUSTEXT_DATA {
        severity: mp_core::dialect::MavSeverity::MAV_SEVERITY_WARNING,
        text: chars50("Hello from fake"),
        ..Default::default()
    }));
    assert!(b.wait_snapshot(T, |s| {
        s.messages.iter().any(|m| m.text == "Hello from fake")
    }));

    // MAVLink inspector, Quick derived values and terrain-server status
    assert!(b.wait_snapshot(T, |s| {
        s.inspector
            .entries
            .iter()
            .any(|e| e.name == "HEARTBEAT" && e.count > 0)
    }));
    assert!(b.wait_snapshot(T, |s| s.terrain.enabled && s.quick.time_in_air_s >= 0.0));
    b.send(Command::InspectorPause(true));
    assert!(b.wait_snapshot(T, |s| s.inspector.paused));
    b.send(Command::InspectorClear);
    assert!(b.wait_snapshot(T, |s| s.inspector.entries.is_empty()));
    b.send(Command::InspectorPause(false));
    b.send(Command::TerrainServerEnable(false));
    assert!(b.wait_snapshot(T, |s| !s.terrain.enabled && !s.inspector.paused));
    b.send(Command::TerrainServerEnable(true));
    assert!(b.wait_snapshot(T, |s| s.terrain.enabled));
    // tools hook is not installed in the test config: a clean refusal
    b.send(Command::SwarmArmAll(true));
    let (ok, text) = result_for(&b, "SwarmArmAll");
    assert!(!ok && text.contains("swarm"), "{text}");

    // tlog recording needs a real link
    b.send(Command::StartTlogRecording);
    assert!(!result_for(&b, "Record tlog").0);

    b.send(Command::Disconnect);
    assert!(
        b.wait_snapshot(T, |s| s.link.state == LinkState::Disconnected
            && !s.vehicle.connected)
    );
    b.send(Command::Arm {
        arm: true,
        force: false,
    });
    assert!(!result_for(&b, "Arm").0);
}

#[test]
fn connect_failure_reports_error() {
    let b = LiveBackend::spawn(LiveConfig::for_tests());
    b.send(Command::Connect(mp_app::backend::ConnectionRequest {
        kind: mp_app::backend::ConnectionKind::Serial {
            port: "/dev/definitely-not-a-port".into(),
            baud: Some(57600),
        },
        target_sysid: None,
    }));
    let (ok, _) = result_for(&b, "Connect");
    assert!(!ok);
    assert!(b.wait_snapshot(T, |s| matches!(s.link.state, LinkState::Error(_))));
    // terrain lookups never block and are None without tiles
    assert_eq!(b.terrain_height(-35.0, 149.0), None);
    assert_eq!(b.terrain_height(f64::NAN, 0.0), None);
}

fn write_tlog(path: &std::path::Path) {
    let mut w = mp_mavlink::TlogWriter::create(path).unwrap();
    let hb = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        custom_mode: 5,
        mavtype: MavType::MAV_TYPE_QUADROTOR,
        autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
        base_mode: MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        system_status: MavState::MAV_STATE_ACTIVE,
        mavlink_version: 3,
    });
    let t0 = mp_mavlink::tlog::now_unix_us();
    for i in 0..60u32 {
        let h = MavHeader {
            system_id: 1,
            component_id: 1,
            sequence: (i % 256) as u8,
        };
        let gp = MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
            lat: -353_632_610,
            lon: 1_491_652_300,
            alt: 600_000,
            relative_alt: 15_000 + i as i32 * 100,
            ..Default::default()
        });
        let t = t0 + u64::from(i) * 100_000;
        w.write_raw(
            t,
            &mp_mavlink::encode_frame(h, &hb, MavlinkVersion::V2, None),
        )
        .unwrap();
        w.write_raw(
            t + 50_000,
            &mp_mavlink::encode_frame(h, &gp, MavlinkVersion::V2, None),
        )
        .unwrap();
    }
    w.flush().unwrap();
}

#[test]
fn tlog_open_and_playback() {
    let dir = std::env::temp_dir().join(format!("mp-live-tlog-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("flight.tlog");
    write_tlog(&path);
    let b = LiveBackend::spawn(LiveConfig::for_tests());

    b.send(Command::OpenLog(path.display().to_string()));
    let (ev, others) = b.wait_event(T, |e| matches!(e, BackendEvent::LogOpened(_)));
    let Some(BackendEvent::LogOpened(d)) = ev else {
        panic!("{others:?}")
    };
    assert!(
        d.messages.iter().any(|m| m.name == "GLOBAL_POSITION_INT"),
        "{:?}",
        d.messages.iter().map(|m| &m.name).collect::<Vec<_>>()
    );
    assert!(!d.analysis.is_empty());
    b.send(Command::OpenLog(
        dir.join("missing.bin").display().to_string(),
    ));
    assert!(!result_for(&b, "Open log").0);

    b.send(Command::PlayTlog {
        path: path.display().to_string(),
        speed: 1.0,
    });
    assert!(
        b.wait_snapshot(T, |s| s.vehicle.connected
            && s.vehicle.mode == "Loiter"
            && s.tlog.playback.is_some()),
        "{:?}",
        b.snapshot().link
    );
    b.send(Command::PauseTlog(true));
    assert!(b.wait_snapshot(T, |s| {
        s.tlog
            .playback
            .as_ref()
            .is_some_and(|p| p.paused && p.length_s > 5.0)
    }));
    b.send(Command::StopTlog);
    assert!(b.wait_snapshot(T, |s| s.tlog.playback.is_none()
        && s.link.state == LinkState::Disconnected));
}

#[test]
fn headless_gui_frames_with_live_backend() {
    use mp_app::app::{MpApp, Tab};
    let (gcs, fake) = FakeAutopilot::spawn_pair(FakeConfig::default());
    let live = Arc::new(LiveBackend::spawn(LiveConfig::for_tests()));
    let mut app = MpApp::new(
        Box::new(SharedBackend(live.clone())),
        mp_app::settings::SettingsStore::memory(),
        false,
    );
    app.files.enabled = false;
    let ctx = egui::Context::default();
    let raw = || egui::RawInput {
        screen_rect: Some(egui::Rect::from_min_size(
            egui::Pos2::ZERO,
            egui::vec2(1600.0, 1000.0),
        )),
        ..Default::default()
    };
    let run = |app: &mut MpApp, n: usize| {
        for _ in 0..n {
            let mut out = ctx.run_ui(raw(), |ui| app.ui(ui));
            out.textures_delta.clear();
            if let Some((panel, msg)) = app.guard.any_failed() {
                panic!("panel {panel} failed: {msg}");
            }
            std::thread::sleep(Duration::from_millis(5));
        }
    };
    // disconnected: every tab
    for tab in Tab::ALL {
        app.tab = tab;
        run(&mut app, 3);
    }
    // connected through the live backend (hand the transport to the worker via a command-less path)
    live.attach_transport(gcs.clone(), "fake");
    let _ = &fake;
    let t0 = std::time::Instant::now();
    while !app.connected() && t0.elapsed() < T {
        run(&mut app, 1);
    }
    for tab in Tab::ALL {
        app.tab = tab;
        run(&mut app, 5);
    }
    app.send(Command::Disconnect);
    for tab in Tab::ALL {
        app.tab = tab;
        run(&mut app, 2);
    }
}

/// Built-in simulator + GNSS-denied assistant, all through the GUI command surface.
#[test]
fn sim_gps_jam_and_source_switch() {
    let cfg = LiveConfig {
        hooks: LiveConfig::with_builtin_hooks().hooks,
        ..LiveConfig::for_tests()
    };
    let b = LiveBackend::spawn(cfg);
    b.send(Command::SimStart(VehicleType::Copter));
    assert!(result_for(&b, "Start simulator").0);
    assert!(
        b.wait_snapshot(T, |s| s.sim.running
            && s.vehicle.connected
            && s.vehicle.gps[0].fix_type >= 3),
        "{:?}",
        b.snapshot().link
    );
    b.send(Command::SimSpeed(2.0));

    // arm + takeoff in Guided (retry while the EKF settles)
    b.send(Command::SetMode("Guided".into()));
    assert!(result_for(&b, "Mode Guided").0);
    let mut armed = false;
    for _ in 0..30 {
        b.send(Command::Arm {
            arm: true,
            force: false,
        });
        if result_for(&b, "Arm").0 {
            armed = true;
            break;
        }
        std::thread::sleep(Duration::from_millis(500));
    }
    assert!(armed, "simulated copter never armed");
    b.send(Command::Takeoff { alt: 10.0 });
    assert!(result_for(&b, "Takeoff").0);
    assert!(
        b.wait_snapshot(Duration::from_secs(40), |s| s.vehicle.alt_rel > 5.0),
        "alt {}",
        b.snapshot().vehicle.alt_rel
    );

    // jam GPS → alert in the snapshot
    b.send(Command::SimInject(mp_app::backend::Injection::JamGps));
    assert!(result_for(&b, "Inject").0);
    assert!(
        b.wait_snapshot(Duration::from_secs(30), |s| s
            .alerts
            .iter()
            .any(
                |a| a.level >= mp_app::backend::AlertLevel::Warning && a.source == "GNSS"
            )
            && s.sim.active_injections.iter().any(|i| i.contains("Jam"))),
        "alerts: {:?}",
        b.snapshot().alerts
    );
    assert!(b.snapshot().gnss.gnss_level >= mp_app::backend::Grade::Poor);

    // switch source set → ack, tracked as active
    b.send(Command::SetSourceSet(2));
    let (ok, text) = result_for(&b, "EKF source set 2");
    assert!(ok, "{text}");
    assert!(b.wait_snapshot(T, |s| s.gnss.active_set == 2));

    b.send(Command::SimStop);
    assert!(result_for(&b, "Stop simulator").0);
    assert!(b.wait_snapshot(T, |s| !s.sim.running
        && s.link.state == LinkState::Disconnected));
}

#[test]
fn tools_swarm_against_fake_autopilot() {
    let (gcs, fake) = FakeAutopilot::spawn_pair(FakeConfig {
        custom_mode: 4,
        ..Default::default()
    });
    let mut cfg = LiveConfig::for_tests();
    cfg.hooks
        .extra
        .push(Box::new(crate::tools_hook::ToolsHook::new()));
    let b = LiveBackend::spawn(cfg);
    b.attach_transport(gcs, "fake autopilot");
    assert!(
        b.wait_snapshot(T, |s| s.swarm.vehicles.len() == 1
            && s.swarm.vehicles[0].lat != 0.0),
        "{:?}",
        b.snapshot().swarm
    );
    b.send(Command::SwarmArmAll(true));
    let (ok, text) = result_for(&b, "Arm all");
    assert!(ok, "{text}");
    assert!(b.wait_snapshot(T, |s| s.swarm.vehicles[0].armed));
    b.send(Command::SwarmSetModeAll("Loiter".into()));
    let (ok, text) = result_for(&b, "Set mode all");
    assert!(ok, "{text}");
    b.send(Command::SwarmSetLeader(1));
    b.send(Command::SwarmFollow(true));
    assert!(b.wait_snapshot(T, |s| s.swarm.following && s.swarm.leader == Some(1)));
    // NMEA output to a local UDP listener
    let sock = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    sock.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
    let port = sock.local_addr().unwrap().port();
    b.send(Command::NmeaOutStart(mp_app::backend::NmeaOutput::Udp {
        host: "127.0.0.1".into(),
        port,
    }));
    let (ok, text) = result_for(&b, "NMEA output");
    assert!(ok, "{text}");
    let mut buf = [0u8; 2048];
    let (n, _) = sock.recv_from(&mut buf).unwrap();
    let got = String::from_utf8_lossy(&buf[..n]).to_string();
    assert!(got.contains("$GPGGA") && got.contains("$GPRMC"), "{got}");
    assert!(b.wait_snapshot(T, |s| s.nmea_out.active && s.nmea_out.sentences_sent > 0));
    b.send(Command::NmeaOutStop);
    assert!(b.wait_snapshot(T, |s| !s.nmea_out.active));
    drop(fake);
}
