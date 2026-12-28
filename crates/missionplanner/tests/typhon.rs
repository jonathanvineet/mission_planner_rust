//! Observe a disarmed external Typhon SITL session through the desktop backend.
#![cfg(target_os = "linux")]

use std::time::Duration;

use missionplanner::{LiveBackend, LiveConfig};
use mp_app::backend::{Backend, Command, ConnectionKind, ConnectionRequest};

#[test]
#[ignore = "requires Typhon running with SLAM, PX4 MAVLink on UDP 14550 and the same ROS environment"]
fn typhon_map_and_vehicle_telemetry() {
    let backend = LiveBackend::spawn(LiveConfig {
        hooks: LiveConfig::with_builtin_hooks().hooks,
        auto_fetch_params: false,
        ..LiveConfig::for_tests()
    });
    let port = std::env::var("TYPHON_MAVLINK_PORT")
        .map_or(14550, |value| value.parse().expect("valid Typhon UDP port"));
    backend.send(Command::Connect(ConnectionRequest {
        kind: ConnectionKind::Udp { port },
        target_sysid: None,
    }));
    backend.send(Command::RosStart {
        odometry: "/odom".into(),
        map_topic: "/map".into(),
        base_frame: "base_footprint".into(),
    });
    assert!(
        backend.wait_snapshot(Duration::from_secs(50), |snapshot| {
            snapshot.vehicle.connected
                && snapshot.vehicle.firmware.starts_with("PX4")
                && !snapshot.vehicle.mode.starts_with("PX4 mode")
                && snapshot.ros.clock.is_some()
                && snapshot.ros.odometry.as_ref().is_some_and(|(odom, age)| {
                    odom.frame == "odom" && odom.child_frame == "base_link" && *age < 2.0
                })
                && snapshot
                    .ros
                    .map
                    .as_ref()
                    .is_some_and(|(map, _)| map.frame == "map")
                && snapshot
                    .ros
                    .map_pose
                    .as_ref()
                    .is_some_and(|(pose, age)| pose.frame == "map" && *age < 2.0)
        }),
        "expected PX4 heartbeat, ROS clock, odometry, SLAM map and vehicle TF; link={:?}, ROS={:?}",
        backend.snapshot().link,
        backend.snapshot().ros,
    );
    assert!(
        !backend.snapshot().vehicle.armed,
        "run this check before flight"
    );
}
