//! Exercise the same TCP connection and backend commands used by the desktop.

use std::net::TcpListener;
use std::path::PathBuf;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use missionplanner::{LiveBackend, LiveConfig};
use mp_app::backend::{
    Backend, BackendEvent, Command, ConnectionKind, ConnectionRequest, LinkState, MissionKind,
    VehicleType,
};
use mp_sim::sitl::{SitlConfig, launch_with_log, tcp_port};

fn wait_until(timeout: Duration, mut condition: impl FnMut() -> bool) -> bool {
    let start = Instant::now();
    loop {
        if condition() {
            return true;
        }
        if start.elapsed() >= timeout {
            return false;
        }
        std::thread::sleep(Duration::from_millis(25));
    }
}

#[test]
#[ignore = "requires an ArduCopter SITL executable in ARDUPILOT_SITL_BIN"]
fn arducopter_tcp_smoke() {
    let binary = PathBuf::from(
        std::env::var_os("ARDUPILOT_SITL_BIN").expect("set ARDUPILOT_SITL_BIN to ArduCopter SITL"),
    );
    let stamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let workdir =
        std::env::temp_dir().join(format!("mp-arducopter-{}-{stamp}", std::process::id()));
    let instance = (20..=100)
        .find(|&instance| TcpListener::bind(("127.0.0.1", tcp_port(instance))).is_ok())
        .expect("no free SITL TCP port");
    let cfg = SitlConfig {
        binary: Some(binary),
        instance,
        workdir: workdir.clone(),
        wipe: true,
        ..Default::default()
    };
    let mut sitl = launch_with_log(&cfg).expect("start ArduCopter SITL");
    eprintln!(
        "ArduCopter SITL log: {}",
        workdir.join("sitl.log").display()
    );
    let backend = LiveBackend::spawn(LiveConfig {
        tlog_dir: None,
        script_backup_dir: None,
        log_dir: None,
        ..LiveConfig::for_tests()
    });

    // Retry via the normal backend command while the child initializes its TCP listener.
    let mut connect_sent = false;
    assert!(
        wait_until(Duration::from_secs(40), || {
            if !sitl.is_running() {
                panic!("ArduCopter exited during startup");
            }
            let snap = backend.snapshot();
            if !connect_sent || matches!(snap.link.state, LinkState::Error(_)) {
                backend.send(Command::Connect(ConnectionRequest {
                    kind: ConnectionKind::Tcp {
                        host: "127.0.0.1".into(),
                        port: sitl.port,
                    },
                    target_sysid: Some(1),
                }));
                connect_sent = true;
                // Allow the worker to publish the new connection state before retrying.
                std::thread::sleep(Duration::from_millis(250));
            }
            snap.vehicle.connected && snap.vehicle.vehicle_type == VehicleType::Copter
        }),
        "ArduCopter heartbeat not discovered: {:?}",
        backend.snapshot().link
    );

    assert!(
        backend.wait_snapshot(Duration::from_secs(45), |s| {
            s.vehicle.gps[0].fix_type >= 3
                && (s.vehicle.lat - cfg.home.lat).abs() < 0.001
                && (s.vehicle.lon - cfg.home.lon).abs() < 0.001
        }),
        "position telemetry did not reach the configured home: {:?}",
        backend.snapshot().vehicle.gps[0]
    );
    assert!(!backend.snapshot().vehicle.armed);

    assert!(
        wait_until(Duration::from_secs(90), || {
            let params = backend.params();
            !params.fetching
                && params.expected > 0
                && params.entries.len() >= params.expected
                && params
                    .value("MAV_SYSID")
                    .or_else(|| params.value("SYSID_THISMAV"))
                    == Some(1.0)
        }),
        "parameter verification failed ({} of {}, MAV_SYSID={:?}, SYSID_THISMAV={:?})",
        backend.params().entries.len(),
        backend.params().expected,
        backend.params().value("MAV_SYSID"),
        backend.params().value("SYSID_THISMAV"),
    );

    backend.send(Command::ReadMission(MissionKind::Mission));
    let (event, seen) = backend.wait_event(Duration::from_secs(12), |e| {
        matches!(
            e,
            BackendEvent::MissionDownloaded {
                kind: MissionKind::Mission,
                ..
            }
        )
    });
    assert!(
        event.is_some(),
        "mission download never completed: {seen:?}"
    );

    sitl.kill();
    assert!(
        backend.wait_snapshot(Duration::from_secs(15), |s| !s.vehicle.connected),
        "vehicle still shown as connected after SITL exit"
    );
    drop(backend);
    std::fs::remove_dir_all(workdir).expect("remove successful SITL run directory");
}
