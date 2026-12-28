//! Smoke test for the external ROS 2 and Gazebo Iris runway simulation.
#![cfg(target_os = "linux")]

use std::process::Command as ProcessCommand;
use std::time::Duration;

use missionplanner::{LiveBackend, LiveConfig};
use mp_app::backend::{
    Backend, BackendEvent, Command, ConnectionKind, ConnectionRequest, MissionKind, MissionRow,
    VehicleType,
};

fn require_ros_sample(topic: &str, message_type: &str) {
    let output = ProcessCommand::new("timeout")
        .args([
            "30s",
            "ros2",
            "topic",
            "echo",
            "--no-daemon",
            "--qos-reliability",
            "best_effort",
            "--once",
            topic,
            message_type,
        ])
        .output()
        .expect("run ROS 2 CLI in the sourced Humble environment");
    assert!(
        output.status.success() && !output.stdout.is_empty(),
        "no {message_type} sample on {topic}: {} ({})",
        String::from_utf8_lossy(&output.stderr),
        output.status,
    );
}

#[test]
#[ignore = "requires a fresh ROS 2/Gazebo Iris session and exclusive UDP port 14550"]
fn gazebo_iris_smoke() {
    let backend = LiveBackend::spawn(LiveConfig {
        tlog_dir: None,
        script_backup_dir: None,
        log_dir: None,
        ..LiveConfig::for_tests()
    });
    backend.send(Command::Connect(ConnectionRequest {
        kind: ConnectionKind::GazeboIris,
        target_sysid: Some(1),
    }));

    assert!(
        backend.wait_snapshot(Duration::from_secs(45), |snap| {
            snap.vehicle.connected && snap.vehicle.vehicle_type == VehicleType::Copter
        }),
        "no ArduCopter heartbeat on Gazebo's MAVLink output: {:?}",
        backend.snapshot().link,
    );

    require_ros_sample("/clock", "rosgraph_msgs/msg/Clock");
    require_ros_sample("/odometry", "nav_msgs/msg/Odometry");
    // ArduPilot can send heartbeats before mission storage is ready. Its DDS
    // time publisher comes online after vehicle initialization.
    require_ros_sample("/ap/v1/time", "builtin_interfaces/msg/Time");

    assert!(
        backend.wait_params(Duration::from_secs(90), |params| {
            !params.fetching && params.expected > 0 && params.entries.len() >= params.expected
        }),
        "parameter fetch incomplete ({} of {})",
        backend.params().entries.len(),
        backend.params().expected,
    );
    assert!(
        backend.wait_snapshot(Duration::from_secs(45), |snap| {
            snap.vehicle.gps[0].fix_type >= 3 && snap.vehicle.home.is_some()
        }),
        "SITL did not report a GPS fix and home position",
    );
    let snapshot = backend.snapshot();
    assert!(!snapshot.vehicle.armed, "use a freshly started simulator");
    let home = snapshot.vehicle.home.expect("home from Gazebo SITL");
    let waypoint = MissionRow::waypoint(home.lat + 0.0001, home.lon, 15.0);

    backend.send(Command::WriteMission {
        kind: MissionKind::Mission,
        rows: vec![waypoint.clone()],
    });
    let (uploaded, events) = backend.wait_event(Duration::from_secs(20), |event| {
        matches!(
            event,
            BackendEvent::MissionUploaded {
                kind: MissionKind::Mission,
                count: 1
            }
        )
    });
    assert!(uploaded.is_some(), "mission upload failed: {events:?}");

    backend.send(Command::ReadMission(MissionKind::Mission));
    let (downloaded, events) = backend.wait_event(Duration::from_secs(20), |event| {
        matches!(
            event,
            BackendEvent::MissionDownloaded {
                kind: MissionKind::Mission,
                ..
            }
        )
    });
    let Some(BackendEvent::MissionDownloaded { rows, .. }) = downloaded else {
        panic!("mission download failed: {events:?}");
    };
    let [row] = rows.as_slice() else {
        panic!("expected one waypoint, received {rows:?}");
    };
    assert_eq!(row.command, waypoint.command);
    // A vehicle can transfer a waypoint through the legacy float mission protocol.
    assert!(
        (row.lat - waypoint.lat).abs() < 1e-5 && (row.lon - waypoint.lon).abs() < 1e-5,
        "expected {waypoint:?}, received {row:?}",
    );
    assert!((row.alt - waypoint.alt).abs() < 1e-3);
}

#[test]
#[ignore = "requires the sourced ROS and Gazebo stack and exclusive simulator ports"]
fn managed_gazebo_start_stop_restart() {
    use mp_app::backend::{GazeboPhase, LinkState};

    let backend = LiveBackend::spawn(LiveConfig {
        hooks: LiveConfig::with_builtin_hooks().hooks,
        ..LiveConfig::for_tests()
    });
    for _ in 0..2 {
        backend.send(Command::GazeboStart { headless: true });
        assert!(
            backend.wait_snapshot(Duration::from_secs(65), |snap| {
                snap.gazebo.phase == GazeboPhase::Running && snap.vehicle.connected
            }),
            "managed start failed: {:?}",
            backend.snapshot().gazebo,
        );
        assert!(
            backend
                .snapshot()
                .gazebo
                .log
                .as_ref()
                .is_some_and(|log| log.is_file())
        );
        backend.send(Command::RosStart {
            odometry: "/odometry".into(),
            map_topic: "/map".into(),
            base_frame: "base_link".into(),
        });
        assert!(
            backend.wait_snapshot(Duration::from_secs(25), |snap| {
                snap.ros.connected && snap.ros.clock.is_some() && snap.ros.odometry.is_some()
            }),
            "desktop ROS 2 samples missing: {:?}",
            backend.snapshot().ros,
        );
        backend.send(Command::RosStop);
        backend.send(Command::GazeboStop);
        assert!(
            backend.wait_snapshot(Duration::from_secs(12), |snap| {
                snap.gazebo.phase == GazeboPhase::Stopped
                    && snap.link.state == LinkState::Disconnected
            }),
            "managed stop failed: {:?}",
            backend.snapshot().gazebo,
        );
    }
}
