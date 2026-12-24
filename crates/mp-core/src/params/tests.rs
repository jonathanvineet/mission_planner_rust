use super::*;
use crate::testing::{FakeConfig, Faults, conn_pair};

fn fast_cfg(use_ftp: bool) -> ParamConfig {
    ParamConfig {
        gap_timeout: Duration::from_millis(150),
        ack_timeout: Duration::from_millis(150),
        max_rounds: 40,
        use_ftp,
        ftp: FtpConfig {
            timeout: Duration::from_millis(150),
            retries: 8,
            burst: true,
            ..Default::default()
        },
        ..Default::default()
    }
}

const T: Duration = Duration::from_secs(20);

#[test]
fn fetch_all_mavlink_clean() {
    let (conn, fake) = conn_pair(FakeConfig::default());
    let pm = ParamManager::with_config(conn, fast_cfg(false));
    let n = pm.fetch_all_mavlink().wait_timeout(T).unwrap().unwrap();
    assert_eq!(n, fake.state().params.len());
    assert!(pm.is_complete());
    assert!(!pm.is_empty());
    assert_eq!(pm.len(), n);
    assert_eq!(pm.get("WPNAV_SPEED"), Some(ParamValue::F32(500.0)));
    assert_eq!(pm.get("RC3_MIN"), Some(ParamValue::I16(1100)));
    assert_eq!(pm.table().total as usize, n);
    assert_eq!(pm.config().gap_timeout, Duration::from_millis(150));
}

#[test]
fn fetch_all_mavlink_lossy_fills_gaps() {
    let cfg = FakeConfig {
        faults: Faults {
            drop: 0.3,
            duplicate: 0.1,
            reorder: 0.2,
            seed: 7,
            ..Default::default()
        },
        ..Default::default()
    };
    let (conn, fake) = conn_pair(cfg);
    let pm = ParamManager::with_config(conn, fast_cfg(false));
    let t = pm.fetch_all_mavlink();
    let n = t.wait_timeout(T).unwrap().unwrap();
    assert_eq!(n, fake.state().params.len());
    // gap filling used PARAM_REQUEST_READ
    assert!(
        fake.state()
            .received
            .get("PARAM_REQUEST_READ")
            .copied()
            .unwrap_or(0)
            > 0
    );
}

#[test]
fn fetch_all_times_out_when_silent() {
    let (conn, fake) = conn_pair(FakeConfig::default());
    fake.set_silent(true);
    let mut cfg = fast_cfg(false);
    cfg.max_rounds = 2;
    cfg.gap_timeout = Duration::from_millis(50);
    let pm = ParamManager::with_config(conn, cfg);
    assert!(matches!(
        pm.fetch_all_mavlink().wait_timeout(T).unwrap(),
        Err(CoreError::Timeout(_))
    ));
}

#[test]
fn fetch_all_ftp_and_fallback() {
    let (conn, fake) = conn_pair(FakeConfig::default());
    let pm = ParamManager::with_config(conn, fast_cfg(true));
    let n = pm.fetch_all_ftp().wait_timeout(T).unwrap().unwrap();
    assert_eq!(n, fake.state().params.len());
    assert!(pm.table().params["ANGLE_MAX"].default.is_some());
    assert_eq!(fake.state().received.get("PARAM_REQUEST_LIST"), None);

    // FTP disabled on vehicle -> fetch_all falls back to the list protocol
    let (conn2, fake2) = conn_pair(FakeConfig {
        ftp_enabled: false,
        ..Default::default()
    });
    let pm2 = ParamManager::with_config(conn2, fast_cfg(true));
    let t = pm2.fetch_all();
    let n2 = t.wait_timeout(T).unwrap().unwrap();
    assert_eq!(n2, fake2.state().params.len());
    assert!(fake2.state().received.contains_key("PARAM_REQUEST_LIST"));

    // fetch_all with FTP working
    let (conn3, _f3) = conn_pair(FakeConfig::default());
    let pm3 = ParamManager::with_config(conn3, fast_cfg(true));
    assert!(pm3.fetch_all().wait_timeout(T).unwrap().is_ok());
}

#[test]
fn ftp_param_download_lossy() {
    let cfg = FakeConfig {
        faults: Faults {
            drop: 0.15,
            reorder: 0.1,
            seed: 3,
            ..Default::default()
        },
        ..Default::default()
    };
    let (conn, fake) = conn_pair(cfg);
    let pm = ParamManager::with_config(conn, fast_cfg(true));
    let n = pm.fetch_all_ftp().wait_timeout(T).unwrap().unwrap();
    assert_eq!(n, fake.state().params.len());
}

#[test]
fn read_set_and_reject() {
    let mut cfg = FakeConfig::default();
    cfg.param_limits
        .insert("ANGLE_MAX".into(), (1000.0, 8000.0));
    let (conn, fake) = conn_pair(cfg);
    let pm = ParamManager::with_config(conn, fast_cfg(false));
    // unknown before fetch
    assert!(matches!(
        pm.set("ANGLE_MAX", 1.0).wait_timeout(T).unwrap(),
        Err(CoreError::UnknownParam(_))
    ));
    assert_eq!(
        pm.read("ANGLE_MAX").wait_timeout(T).unwrap().unwrap(),
        ParamValue::I16(3000)
    );
    let v = pm
        .set("ANGLE_MAX", 4500.0)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(v, ParamValue::I16(4500));
    assert_eq!(pm.get("ANGLE_MAX"), Some(ParamValue::I16(4500)));
    assert!(
        fake.state()
            .params
            .iter()
            .any(|(n, v)| n == "ANGLE_MAX" && *v == ParamValue::I16(4500))
    );
    // clamped by vehicle -> rejected with actual value
    match pm.set("ANGLE_MAX", 9000.0).wait_timeout(T).unwrap() {
        Err(CoreError::ParamRejected { actual, .. }) => assert_eq!(actual, 8000.0),
        other => panic!("{other:?}"),
    }
    let v = pm
        .set_typed("WPNAV_SPEED", ParamValue::F32(750.5))
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(v, ParamValue::F32(750.5));
    assert!(
        pm.set_typed("", ParamValue::F32(1.0))
            .wait_timeout(T)
            .unwrap()
            .is_err()
    );
    assert!(pm.read("NO_SUCH").wait_timeout(T).unwrap().is_err());
}

#[test]
fn set_retries_over_lossy_link() {
    let cfg = FakeConfig {
        faults: Faults {
            drop: 0.4,
            seed: 11,
            ..Default::default()
        },
        ..Default::default()
    };
    let (conn, _fake) = conn_pair(cfg);
    let mut pc = fast_cfg(false);
    pc.retries = 15;
    let pm = ParamManager::with_config(conn, pc);
    let v = pm
        .set_typed("WPNAV_SPEED", ParamValue::F32(600.0))
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(v, ParamValue::F32(600.0));
}

#[test]
fn set_many_files_compare_and_defaults() {
    let (conn, fake) = conn_pair(FakeConfig::default());
    let pm = ParamManager::with_config(conn, fast_cfg(true));
    pm.fetch_all_ftp().wait_timeout(T).unwrap().unwrap();
    let rep = pm
        .set_many(vec![("RC1_MIN".into(), 1000.0), ("BOGUS".into(), 1.0)])
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(rep.ok.len(), 1);
    assert_eq!(rep.failed.len(), 1);

    let mut file = pm.table().to_set();
    file.insert("RC2_MAX".into(), 2000.0);
    let d = pm.compare(&file);
    assert_eq!(
        d,
        vec![ParamDiff::Changed("RC2_MAX".into(), 1900.0, 2000.0)]
    );
    let rep = pm.write_changed(&file).wait_timeout(T).unwrap().unwrap();
    assert_eq!(rep.ok.len(), 1);
    assert!(pm.compare(&file).is_empty());

    // defaults recorded from param.pck -> write them back
    let rep = pm.write_defaults().wait_timeout(T).unwrap().unwrap();
    assert!(rep.ok.iter().any(|(n, _)| n == "RC1_MIN"));
    assert!(
        fake.state()
            .params
            .iter()
            .any(|(n, v)| n == "RC1_MIN" && *v == ParamValue::I16(1100))
    );

    let o = pm.reset_to_defaults().wait_timeout(T).unwrap().unwrap();
    assert_eq!(
        o.result,
        mavlink::dialects::ardupilotmega::MavResult::MAV_RESULT_ACCEPTED
    );

    let dir = std::env::temp_dir().join(format!("mpcore-pm-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    for fmt in [ParamFileFormat::MissionPlanner, ParamFileFormat::Qgc] {
        let p = dir.join("p.param");
        pm.save(&p, fmt).unwrap();
        let loaded = file::load_param_file(&p).unwrap();
        assert!(pm.compare(&loaded).is_empty(), "{fmt:?}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn observe_passive_updates_and_cancel() {
    let (conn, fake) = conn_pair(FakeConfig::default());
    let pm = ParamManager::new(conn.clone());
    pm.set_config(fast_cfg(false));
    let rx = conn.subscribe();
    fake.inject(&MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
        param_value: 3.0,
        param_count: 10,
        param_index: 4,
        param_id: string_to_chars("FOO"),
        param_type: mavlink::dialects::ardupilotmega::MavParamType::MAV_PARAM_TYPE_INT8,
    }));
    let f = loop {
        let f = rx.recv_timeout(Duration::from_secs(2)).unwrap();
        if matches!(f.msg, MavMessage::PARAM_VALUE(_)) {
            break f;
        }
    };
    pm.observe(&f);
    assert_eq!(pm.get("FOO"), Some(ParamValue::I8(3)));
    fake.set_silent(true);
    let t = pm.fetch_all_mavlink();
    t.cancel();
    assert!(matches!(
        t.wait_timeout(T).unwrap(),
        Err(CoreError::Cancelled)
    ));
}

#[test]
fn no_target_errors() {
    let (a, _b) = mp_mavlink::memory_pair();
    let pm = ParamManager::new(Conn::new(Arc::new(a), 255, 190, None));
    assert!(matches!(
        pm.fetch_all_mavlink().wait_timeout(T).unwrap(),
        Err(CoreError::NoTarget)
    ));
}
