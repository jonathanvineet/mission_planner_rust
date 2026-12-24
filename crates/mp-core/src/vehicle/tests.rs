use super::*;
use crate::testing::{FakeAutopilot, FakeConfig};
use mavlink::dialects::ardupilotmega::{MavSeverity, STATUSTEXT_DATA};

const T: Duration = Duration::from_secs(10);

fn wait_until(mut f: impl FnMut() -> bool) {
    let start = Instant::now();
    while !f() {
        assert!(start.elapsed() < T, "condition not reached");
        std::thread::sleep(Duration::from_millis(10));
    }
}

fn fast_cfg() -> VehicleConfig {
    VehicleConfig {
        link_timeout: Duration::from_millis(400),
        gcs_heartbeat: true,
        request_streams: Some(StreamRates::default()),
        request_version: true,
    }
}

#[test]
fn binds_aggregates_and_notifies() {
    let (link, fake) = FakeAutopilot::spawn_pair(FakeConfig {
        custom_mode: 5,
        ..Default::default()
    });
    let v = Vehicle::with_target(link, 255, 190, None, fast_cfg());
    let ev = v.subscribe_events();
    wait_until(|| v.target().is_some());
    assert_eq!(
        v.target(),
        Some(Target {
            sysid: 1,
            compid: 1
        })
    );
    wait_until(|| v.state().position.is_some() && v.state().version.is_some());
    let s = v.state();
    assert_eq!(s.sysid, 1);
    assert_eq!(s.mode.name, "LOITER");
    assert_eq!(s.vehicle_type, crate::modes::VehicleType::Copter);
    assert_eq!(s.version.unwrap().version_string, "4.6.0");
    assert!(v.state_handle().read().last_heartbeat.is_some());
    // streams were requested and GCS heartbeats sent
    wait_until(|| fake.state().received.get("HEARTBEAT").copied().unwrap_or(0) > 0);
    assert!(!fake.state().streams_requested.is_empty());

    // arm via commands -> ArmedChanged event
    v.commands().arm(false).wait_timeout(T).unwrap().unwrap();
    v.commands()
        .set_mode("RTL")
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    let mut saw_arm = false;
    let mut saw_mode = false;
    let mut saw_conn = false;
    let start = Instant::now();
    while start.elapsed() < T && !(saw_arm && saw_mode && saw_conn) {
        match ev.recv_timeout(Duration::from_millis(100)) {
            Ok(VehicleEvent::ArmedChanged(true)) => saw_arm = true,
            Ok(VehicleEvent::ModeChanged(m)) if m.name == "RTL" => saw_mode = true,
            Ok(VehicleEvent::Connected { sysid: 1, .. }) => saw_conn = true,
            _ => {}
        }
    }
    assert!(saw_arm && saw_mode && saw_conn);
    assert!(v.state().armed);
    assert_eq!(v.conn().gcs_sysid(), 255);
}

#[test]
fn status_text_and_link_loss() {
    let (link, fake) = FakeAutopilot::spawn_pair(FakeConfig::default());
    let v = Vehicle::with_target(
        link,
        255,
        190,
        Some(Target {
            sysid: 1,
            compid: 1,
        }),
        fast_cfg(),
    );
    let ev = v.subscribe_events();
    wait_until(|| v.state().last_heartbeat.is_some());
    fake.inject(&MavMessage::STATUSTEXT(STATUSTEXT_DATA {
        severity: MavSeverity::MAV_SEVERITY_WARNING,
        text: crate::util::string_to_chars(&"A".repeat(50)),
        id: 9,
        chunk_seq: 0,
    }));
    fake.inject(&MavMessage::STATUSTEXT(STATUSTEXT_DATA {
        severity: MavSeverity::MAV_SEVERITY_WARNING,
        text: crate::util::string_to_chars("tail"),
        id: 9,
        chunk_seq: 1,
    }));
    wait_until(|| {
        v.state()
            .status_text
            .iter()
            .any(|t| t.text.ends_with("tail") && t.text.len() == 54)
    });
    fake.set_silent(true);
    wait_until(|| v.is_link_lost());
    fake.set_silent(false);
    wait_until(|| !v.is_link_lost());
    let evs: Vec<_> = ev.try_iter().collect();
    assert!(evs.contains(&VehicleEvent::LinkLost));
    assert!(evs.contains(&VehicleEvent::LinkRegained));
    assert!(
        evs.iter()
            .any(|e| matches!(e, VehicleEvent::StatusText(t) if t.text.ends_with("tail")))
    );
    assert!(evs.iter().any(|e| matches!(e, VehicleEvent::Telemetry(_))));
}

#[test]
fn managers_reachable_and_home_event() {
    let (link, fake) = FakeAutopilot::spawn_pair(FakeConfig::default());
    let v = Vehicle::new(link, 255, 190);
    let ev = v.subscribe_events();
    wait_until(|| v.target().is_some());
    v.params().set_config(crate::params::ParamConfig {
        use_ftp: true,
        ..Default::default()
    });
    assert!(
        v.params()
            .fetch_all()
            .wait_timeout(Duration::from_secs(20))
            .unwrap()
            .unwrap()
            > 10
    );
    assert_eq!(
        v.mission()
            .download(crate::mission::MissionType::Mission)
            .wait_timeout(T)
            .unwrap()
            .unwrap()
            .len(),
        1
    );
    assert!(v.ftp().list("/").wait_timeout(T).unwrap().is_ok());
    assert!(v.logs().list().wait_timeout(T).unwrap().unwrap().is_empty());
    fake.inject(&MavMessage::HOME_POSITION(
        mavlink::dialects::ardupilotmega::HOME_POSITION_DATA {
            latitude: 10,
            longitude: 20,
            altitude: 30,
            ..Default::default()
        },
    ));
    wait_until(|| v.state().home.is_some());
    wait_until(|| ev.try_iter().any(|e| e == VehicleEvent::HomeChanged));
    // calibrations wire up
    let rc = v.radio_calibration();
    wait_until(|| !rc.snapshot().is_empty());
    let mc = v.mag_calibration(0);
    wait_until(|| mc.all_reported());
    let ac = v.accel_calibration();
    wait_until(|| ac.requested().is_some());
    ac.cancel();
    v.close();
}

#[test]
fn ignores_gcs_heartbeats_and_other_systems() {
    let (link, fake) = FakeAutopilot::spawn_pair(FakeConfig::default());
    fake.set_silent(true);
    let v = Vehicle::new(link, 255, 190);
    // another GCS heartbeat must not bind
    fake.link()
        .send(
            mp_mavlink::MavHeader {
                system_id: 254,
                component_id: 190,
                sequence: 0,
            },
            &MavMessage::HEARTBEAT(HEARTBEAT_DATA {
                mavtype: MavType::MAV_TYPE_GCS,
                ..Default::default()
            }),
        )
        .unwrap();
    std::thread::sleep(Duration::from_millis(150));
    assert!(v.target().is_none());
    fake.set_silent(false);
    wait_until(|| v.target().is_some());
    // messages from another system are not applied
    fake.link()
        .send(
            mp_mavlink::MavHeader {
                system_id: 7,
                component_id: 1,
                sequence: 0,
            },
            &MavMessage::VFR_HUD(mavlink::dialects::ardupilotmega::VFR_HUD_DATA {
                airspeed: 99.0,
                ..Default::default()
            }),
        )
        .unwrap();
    std::thread::sleep(Duration::from_millis(150));
    assert_ne!(v.state().vfr.airspeed, 99.0);
}

#[test]
fn vehicle_manager_multi_vehicle() {
    let (gcs, veh) = mp_mavlink::memory_pair();
    let veh: Arc<dyn MavTransport> = Arc::new(veh);
    let f1 = FakeAutopilot::spawn(
        veh.clone(),
        FakeConfig {
            sysid: 1,
            ..Default::default()
        },
    );
    let f2 = FakeAutopilot::spawn(
        veh.clone(),
        FakeConfig {
            sysid: 2,
            mav_type: MavType::MAV_TYPE_FIXED_WING,
            custom_mode: 10,
            ..Default::default()
        },
    );
    let mgr = VehicleManager::new(Arc::new(gcs), 255, 190, fast_cfg());
    let ev = mgr.subscribe();
    wait_until(|| mgr.sysids() == vec![1, 2]);
    assert_eq!(mgr.vehicles().len(), 2);
    let plane = mgr.get(2).unwrap();
    wait_until(|| plane.state().mode.name == "AUTO");
    assert_eq!(plane.state().vehicle_type, crate::modes::VehicleType::Plane);
    // commands go to the right vehicle
    plane
        .commands()
        .arm(false)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert!(f2.state().armed);
    assert!(!f1.state().armed);
    assert!(mgr.remove(1));
    assert!(!mgr.remove(1));
    let evs: Vec<_> = ev.try_iter().collect();
    assert!(evs.contains(&ManagerEvent::VehicleAdded(2)));
    assert!(evs.contains(&ManagerEvent::VehicleRemoved(1)));
    // re-added on next heartbeat
    wait_until(|| mgr.get(1).is_some());
    mgr.close();
}
