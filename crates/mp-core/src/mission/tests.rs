use super::*;
use crate::testing::{FakeConfig, Faults, conn_pair};

const T: Duration = Duration::from_secs(30);

fn fast(conn: Conn) -> MissionManager {
    let m = MissionManager::new(conn);
    m.set_config(MissionConfig {
        item_timeout: Duration::from_millis(120),
        retries: 25,
    });
    m
}

fn mission(n: usize) -> Vec<MissionItem> {
    let mut v = vec![MissionItem {
        frame: MavFrame::MAV_FRAME_GLOBAL,
        ..MissionItem::waypoint(0, -35.36, 149.16, 584.0)
    }];
    for i in 1..n {
        v.push(MissionItem::waypoint(
            i as u16,
            -35.36 + i as f64 * 1e-4,
            149.16,
            30.0 + i as f32,
        ));
    }
    v
}

#[test]
fn upload_download_roundtrip_50() {
    let (conn, fake) = conn_pair(FakeConfig::default());
    let m = fast(conn);
    let items = mission(50);
    m.upload(MissionType::Mission, items.clone())
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(fake.state().missions[&MissionType::Mission].len(), 50);
    let down = m
        .download(MissionType::Mission)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(down, items);
    assert_eq!(m.items(MissionType::Mission), items);
    assert_eq!(m.config().retries, 25);
}

#[test]
fn lossy_upload_download() {
    let cfg = FakeConfig {
        faults: Faults {
            drop: 0.2,
            duplicate: 0.15,
            reorder: 0.15,
            seed: 42,
            ..Default::default()
        },
        ..Default::default()
    };
    let (conn, fake) = conn_pair(cfg);
    let m = fast(conn);
    let items = mission(30);
    m.upload(MissionType::Mission, items.clone())
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(fake.state().missions[&MissionType::Mission], items);
    let down = m
        .download(MissionType::Mission)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(down, items);
}

#[test]
fn legacy_vehicle() {
    let (conn, fake) = conn_pair(FakeConfig {
        legacy_mission_only: true,
        ..Default::default()
    });
    let m = fast(conn);
    let items = mission(5);
    m.upload(MissionType::Mission, items.clone())
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert!(
        fake.state()
            .received
            .get("MISSION_ITEM")
            .copied()
            .unwrap_or(0)
            >= 5
    );
    let down = m
        .download(MissionType::Mission)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(down.len(), 5);
    // float round trip loses a little precision
    assert!((down[3].lat() - items[3].lat()).abs() < 1e-5);
}

#[test]
fn fence_rally_clear_and_empty() {
    let (conn, fake) = conn_pair(FakeConfig::default());
    let m = fast(conn);
    let fence = crate::fence::fence_to_items(&[crate::fence::FenceShape::Circle {
        inclusion: true,
        lat: -35.0,
        lon: 149.0,
        radius: 300.0,
    }])
    .unwrap();
    m.upload(MissionType::Fence, fence.clone())
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    let rally = crate::fence::rally_to_items(&[crate::fence::RallyPoint {
        lat: -35.0,
        lon: 149.0,
        alt: 50.0,
    }]);
    m.upload(MissionType::Rally, rally.clone())
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(
        m.download(MissionType::Fence)
            .wait_timeout(T)
            .unwrap()
            .unwrap(),
        fence
    );
    assert_eq!(
        m.download(MissionType::Rally)
            .wait_timeout(T)
            .unwrap()
            .unwrap(),
        rally
    );
    assert_eq!(fake.state().missions[&MissionType::Mission].len(), 1);
    m.clear(MissionType::Fence)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert!(
        m.download(MissionType::Fence)
            .wait_timeout(T)
            .unwrap()
            .unwrap()
            .is_empty()
    );
    m.upload(MissionType::Rally, Vec::new())
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert!(fake.state().missions[&MissionType::Rally].is_empty());
}

#[test]
fn partial_read_write_and_set_current() {
    let (conn, fake) = conn_pair(FakeConfig::default());
    let m = fast(conn);
    m.upload(MissionType::Mission, mission(10))
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    let part = m
        .download_partial(MissionType::Mission, 3, 5)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(
        part.iter().map(|i| i.seq).collect::<Vec<_>>(),
        vec![3, 4, 5]
    );
    assert!(
        m.download_partial(MissionType::Mission, 5, 3)
            .wait_timeout(T)
            .unwrap()
            .is_err()
    );
    let new = vec![
        MissionItem::waypoint(0, 1.0, 2.0, 99.0),
        MissionItem::waypoint(0, 1.5, 2.5, 98.0),
    ];
    m.upload_partial(MissionType::Mission, 4, new)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    let st = fake.state();
    assert_eq!(st.missions[&MissionType::Mission][5].z, 98.0);
    assert_eq!(st.missions[&MissionType::Mission].len(), 10);
    assert_eq!(m.items(MissionType::Mission)[4].z, 99.0);
    assert!(
        m.upload_partial(MissionType::Mission, 0, Vec::new())
            .wait_timeout(T)
            .unwrap()
            .is_err()
    );
    // out of range partial write is refused by the vehicle
    let r = m
        .upload_partial(MissionType::Mission, 9, vec![MissionItem::default(); 3])
        .wait_timeout(T)
        .unwrap();
    assert!(matches!(
        r,
        Err(CoreError::Mission(MavMissionResult::MAV_MISSION_ERROR))
    ));
    m.set_current(3).wait_timeout(T).unwrap().unwrap();
    assert_eq!(fake.state().current_seq, 3);
    assert!(m.set_current(200).wait_timeout(T).unwrap().is_err());
}

#[test]
fn download_invalid_sequence_and_timeouts() {
    let (conn, fake) = conn_pair(FakeConfig::default());
    let m = fast(conn);
    // reading past the end -> vehicle NACKs with INVALID_SEQUENCE
    let r = m
        .download_partial(MissionType::Mission, 5, 6)
        .wait_timeout(T)
        .unwrap();
    assert!(matches!(
        r,
        Err(CoreError::Mission(
            MavMissionResult::MAV_MISSION_INVALID_SEQUENCE
        ))
    ));
    fake.set_silent(true);
    m.set_config(MissionConfig {
        item_timeout: Duration::from_millis(40),
        retries: 2,
    });
    assert!(matches!(
        m.download(MissionType::Mission).wait_timeout(T).unwrap(),
        Err(CoreError::Timeout(_))
    ));
    assert!(matches!(
        m.upload(MissionType::Mission, mission(3))
            .wait_timeout(T)
            .unwrap(),
        Err(CoreError::Timeout(_))
    ));
    assert!(matches!(
        m.clear(MissionType::Mission).wait_timeout(T).unwrap(),
        Err(CoreError::Timeout(_))
    ));
}

#[test]
fn conversions() {
    let it = MissionItem::waypoint(2, -35.3632621, 149.1652374, 30.0);
    let row = it.to_wp_row();
    assert!((row.lat + 35.3632621).abs() < 1e-9);
    assert_eq!(row.command, 16);
    let back = MissionItem::from_wp_row(&row, MissionType::Mission).unwrap();
    assert_eq!(back, it);
    let bad = WpRow {
        command: 65000,
        ..row
    };
    assert!(MissionItem::from_wp_row(&bad, MissionType::Mission).is_err());
    let bad = WpRow { frame: 200, ..row };
    assert!(MissionItem::from_wp_row(&bad, MissionType::Mission).is_err());
    let local = MissionItem {
        frame: MavFrame::MAV_FRAME_LOCAL_NED,
        x: 12_345,
        ..Default::default()
    };
    assert!((local.lat() - 1.2345).abs() < 1e-9);
    assert!(is_local_frame(MavFrame::MAV_FRAME_LOCAL_NED));
    assert!(!is_local_frame(MavFrame::MAV_FRAME_GLOBAL));
    let rows = rows_from_items(&[it, it]);
    let items = items_from_rows(&rows, MissionType::Rally).unwrap();
    assert_eq!(items[1].seq, 1);
    assert_eq!(items[0].mission_type, MissionType::Rally);
    let t = Target {
        sysid: 1,
        compid: 1,
    };
    assert_eq!(MissionItem::from_item_int(&it.to_item_int(t)), it);
    let f = MissionItem::from_item_float(&it.to_item_float(t));
    assert!((f.lat() - it.lat()).abs() < 1e-5);
    for mt in [MissionType::Mission, MissionType::Fence, MissionType::Rally] {
        assert_eq!(MissionType::from_mav(mt.to_mav()), Some(mt));
    }
    assert_eq!(
        MissionType::from_mav(MavMissionType::MAV_MISSION_TYPE_ALL),
        None
    );
    let nan = WpRow {
        lat: f64::NAN,
        ..row
    };
    assert_eq!(
        MissionItem::from_wp_row(&nan, MissionType::Mission)
            .unwrap()
            .x,
        0
    );
}

#[test]
fn stray_error_ack_does_not_abort_download_and_e7_is_exact() {
    let (conn, fake) = conn_pair(FakeConfig::default());
    let m = fast(conn);
    let items = mission(5);
    m.upload(MissionType::Mission, items.clone())
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    let stray = MavMessage::MISSION_ACK(MISSION_ACK_DATA {
        target_system: 255,
        target_component: 190,
        mavtype: MavMissionResult::MAV_MISSION_ERROR,
        mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
        opaque_id: 0,
    });
    let task = m.download(MissionType::Mission);
    for _ in 0..3 {
        fake.inject(&stray);
        std::thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(task.wait_timeout(T).unwrap().unwrap(), items);
    // a genuine error (vehicle never answers + ERROR) is still reported
    fake.set_silent(true);
    let task = m.download_partial(MissionType::Mission, 1, 1);
    std::thread::sleep(Duration::from_millis(30));
    fake.inject(&stray);
    assert!(matches!(
        task.wait_timeout(T).unwrap(),
        Err(CoreError::Mission(MavMissionResult::MAV_MISSION_ERROR))
    ));
    assert_eq!(crate::util::e7_to_deg(1_491_652_300), 149.16523);
}
