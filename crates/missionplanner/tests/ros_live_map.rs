//! End-to-end test of the ROS middleware, child-process protocol and map conversion.
#![cfg(target_os = "linux")]

use std::io::{BufRead, BufReader, Write};
use std::process::{Child, Command as ProcessCommand, Stdio};
use std::time::Duration;

use egui::Color32;
use missionplanner::{LiveBackend, LiveConfig};
use mp_app::backend::{Backend, Command};

struct Publisher(Child);

impl Drop for Publisher {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

#[test]
#[ignore = "requires a sourced ROS 2 Humble installation with nav_msgs and tf2_ros"]
fn latched_map_updates_and_tracks_vehicle_tf() {
    let suffix = std::process::id();
    let map_topic = format!("/missionplanner_test_map_{suffix}");
    let frame = format!("map_{suffix}");
    let base_frame = format!("base_{suffix}");
    let mut publisher = Publisher(
        ProcessCommand::new("/usr/bin/python3")
            .args([
                "-u",
                "-c",
                include_str!("fixtures/live_map.py"),
                &map_topic,
                &frame,
                &base_frame,
            ])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .expect("start ROS 2 fixture"),
    );
    let (ready_tx, ready_rx) = std::sync::mpsc::sync_channel(1);
    let stdout = publisher.0.stdout.take().unwrap();
    std::thread::spawn(move || {
        let mut line = String::new();
        let _ = BufReader::new(stdout).read_line(&mut line);
        let _ = ready_tx.send(line);
    });
    assert_eq!(
        ready_rx
            .recv_timeout(Duration::from_secs(15))
            .unwrap()
            .trim(),
        "ready"
    );

    let backend = LiveBackend::spawn(LiveConfig {
        hooks: LiveConfig::with_builtin_hooks().hooks,
        ..LiveConfig::for_tests()
    });
    backend.send(Command::RosStart {
        odometry: "/odometry".into(),
        map_topic,
        base_frame,
    });
    assert!(
        backend.wait_snapshot(Duration::from_secs(15), |snap| {
            snap.ros.map.is_some() && snap.ros.map_pose.is_some()
        }),
        "latched grid or TF missing: {:?}",
        backend.snapshot().ros,
    );

    let snap = backend.snapshot();
    let (map, _) = snap.ros.map.as_ref().unwrap();
    let (pose, _) = snap.ros.map_pose.as_ref().unwrap();
    assert_eq!(map.frame, frame);
    assert_eq!(map.origin, [10.0, -4.0]);
    assert!((map.yaw - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
    assert_eq!(map.image.resolution(), [3, 2]);
    assert_eq!(map.image.pixels()[0], Color32::from_rgb(84, 96, 108));
    assert_eq!(map.image.pixels()[1], Color32::from_gray(35));
    assert_eq!(map.image.pixels()[3], Color32::from_gray(235));
    assert_eq!(pose.frame, frame);
    assert_eq!(pose.position, [9.25, -2.75]);

    publisher
        .0
        .stdin
        .as_mut()
        .unwrap()
        .write_all(b"update\n")
        .unwrap();
    assert!(backend.wait_snapshot(Duration::from_secs(5), |snap| {
        snap.ros
            .map
            .as_ref()
            .and_then(|(map, _)| map.image.pixels().get(3))
            == Some(&Color32::from_gray(35))
    }));

    drop(publisher);
    assert!(backend.wait_snapshot(Duration::from_secs(8), |snap| {
        snap.ros.map.is_some() && snap.ros.map_pose.as_ref().is_none_or(|(_, age)| *age > 2.0)
    }));
    backend.send(Command::RosStop);
    assert!(backend.wait_snapshot(Duration::from_secs(3), |snap| {
        !snap.ros.connected && snap.ros.map.is_none() && snap.ros.map_pose.is_none()
    }));
}
