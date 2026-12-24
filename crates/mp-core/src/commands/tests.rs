use super::*;
use crate::testing::{FakeAutopilot, FakeConfig, Faults, conn_pair};
use std::sync::Arc;

const T: Duration = Duration::from_secs(10);

fn fast(conn: Conn, state: Option<Arc<RwLock<VehicleState>>>) -> Commands {
    let c = Commands::new(conn, state);
    c.set_config(CommandConfig {
        ack_timeout: Duration::from_millis(150),
        retries: 3,
        in_progress_timeout: Duration::from_secs(2),
    });
    c
}

fn last_cmd(f: &FakeAutopilot) -> COMMAND_LONG_DATA {
    f.state().commands.last().cloned().unwrap()
}

#[test]
fn arm_disarm_force() {
    let (conn, fake) = conn_pair(FakeConfig::default());
    let c = fast(conn, None);
    assert_eq!(c.config().retries, 3);
    c.arm(false).wait_timeout(T).unwrap().unwrap();
    assert!(fake.state().armed);
    c.disarm(true).wait_timeout(T).unwrap().unwrap();
    assert!(!fake.state().armed);
    assert_eq!(last_cmd(&fake).param2, FORCE_ARM_MAGIC);
}

#[test]
fn rejected_unacked_and_in_progress() {
    let mut cfg = FakeConfig::default();
    cfg.command_results.insert(
        MavCmd::MAV_CMD_COMPONENT_ARM_DISARM as u16,
        Some(MavResult::MAV_RESULT_DENIED),
    );
    cfg.command_results
        .insert(MavCmd::MAV_CMD_NAV_LAND as u16, None);
    cfg.in_progress_commands
        .push(MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION);
    let (conn, fake) = conn_pair(cfg);
    let c = fast(conn, None);
    match c.arm(false).wait_timeout(T).unwrap() {
        Err(CoreError::CommandRejected { result, .. }) => {
            assert_eq!(result, MavResult::MAV_RESULT_DENIED)
        }
        other => panic!("{other:?}"),
    }
    assert!(matches!(
        c.land().wait_timeout(T).unwrap(),
        Err(CoreError::Timeout(_))
    ));
    // retries with increasing confirmation
    let lands: Vec<_> = fake
        .state()
        .commands
        .iter()
        .filter(|c| c.command == MavCmd::MAV_CMD_NAV_LAND)
        .map(|c| c.confirmation)
        .collect();
    assert_eq!(lands, vec![0, 1, 2, 3]);
    let o = c
        .preflight_calibration(PreflightCalibration::Gyro)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(o.progress, Some(50));
}

#[test]
fn modes_by_name_and_fallback() {
    let mut cfg = FakeConfig::default();
    let (conn, fake) = conn_pair(cfg.clone());
    let state = Arc::new(RwLock::new(VehicleState {
        vehicle_type: crate::modes::VehicleType::Copter,
        ..Default::default()
    }));
    let c = fast(conn, Some(state));
    c.set_mode("Loiter").wait_timeout(T).unwrap().unwrap();
    assert_eq!(fake.state().custom_mode, 5);
    assert!(matches!(
        c.set_mode("QHover").wait_timeout(T).unwrap(),
        Err(CoreError::InvalidArgument(_))
    ));
    drop(fake);

    // vehicle that does not support DO_SET_MODE: SET_MODE fallback confirmed by heartbeat
    cfg.command_results.insert(
        MavCmd::MAV_CMD_DO_SET_MODE as u16,
        Some(MavResult::MAV_RESULT_UNSUPPORTED),
    );
    let (conn, fake) = conn_pair(cfg);
    let c = fast(conn, None);
    c.set_mode_number(6).wait_timeout(T).unwrap().unwrap();
    assert_eq!(fake.state().custom_mode, 6);
}

#[test]
fn navigation_commands() {
    let (conn, fake) = conn_pair(FakeConfig::default());
    let c = fast(conn, None);
    c.takeoff(25.0).wait_timeout(T).unwrap().unwrap();
    assert_eq!(last_cmd(&fake).param7, 25.0);
    c.land().wait_timeout(T).unwrap().unwrap();
    c.rtl().wait_timeout(T).unwrap().unwrap();
    assert_eq!(
        last_cmd(&fake).command,
        MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH
    );
    c.change_speed(SpeedKind::Groundspeed, 7.5)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    let l = last_cmd(&fake);
    assert_eq!((l.param1, l.param2), (1.0, 7.5));
    c.change_altitude(40.0).wait_timeout(T).unwrap().unwrap();
    assert_eq!(last_cmd(&fake).param1, 40.0);
    c.set_home_current().wait_timeout(T).unwrap().unwrap();
    c.set_home(-35.1, 149.2, 600.0)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    let ci = fake.state().commands_int.last().cloned().unwrap();
    assert_eq!(ci.x, -351_000_000);
    assert_eq!(ci.z, 600.0);
    c.mission_start(0, 0).wait_timeout(T).unwrap().unwrap();
    c.pause_continue(true).wait_timeout(T).unwrap().unwrap();
    assert_eq!(last_cmd(&fake).param1, 0.0);
    c.fence_enable(true).wait_timeout(T).unwrap().unwrap();
    c.guided_goto(-35.0, 149.0, 20.0).unwrap();
    assert!(c.guided_goto(95.0, 0.0, 1.0).is_err());
    c.guided_goto_local_ned(1.0, 2.0, -3.0, Some(0.5)).unwrap();
    c.guided_goto_local_ned(1.0, 2.0, -3.0, None).unwrap();
    c.guided_velocity_ned(1.0, 0.0, 0.0).unwrap();
    std::thread::sleep(Duration::from_millis(200));
    assert_eq!(fake.state().position_targets, 4);
}

#[test]
fn payload_and_system_commands() {
    let (conn, fake) = conn_pair(FakeConfig::default());
    let c = fast(conn, None);
    c.set_servo(9, 1900).wait_timeout(T).unwrap().unwrap();
    assert_eq!(
        (last_cmd(&fake).param1, last_cmd(&fake).param2),
        (9.0, 1900.0)
    );
    c.repeat_servo(9, 1900, 3, 0.5)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    c.set_relay(0, true).wait_timeout(T).unwrap().unwrap();
    c.repeat_relay(0, 2, 1.0).wait_timeout(T).unwrap().unwrap();
    c.mount_control(-std::f32::consts::FRAC_PI_2, 0.0, 0.0)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert!((last_cmd(&fake).param1 + 90.0).abs() < 1e-3);
    c.gimbal_pitch_yaw(-0.5, 0.2, 0)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    c.camera_trigger().wait_timeout(T).unwrap().unwrap();
    assert_eq!(last_cmd(&fake).param5, 1.0);
    c.image_start_capture(2.0, 0)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    c.image_stop_capture().wait_timeout(T).unwrap().unwrap();
    c.camera_trigger_distance(30.0)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    c.motor_test(1, MotorTestThrottle::Percent, 10.0, 2.0, 1)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(last_cmd(&fake).param3, 10.0);
    c.reboot().wait_timeout(T).unwrap().unwrap();
    assert_eq!(last_cmd(&fake).param1, 1.0);
    c.reboot_bootloader().wait_timeout(T).unwrap().unwrap();
    c.shutdown().wait_timeout(T).unwrap().unwrap();
    assert_eq!(last_cmd(&fake).param1, 2.0);
    c.request_message(33).wait_timeout(T).unwrap().unwrap();
    c.set_message_interval(33, Some(10.0))
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(last_cmd(&fake).param2, 100_000.0);
    c.set_message_interval(33, None)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(last_cmd(&fake).param2, -1.0);
    c.set_message_interval(33, Some(0.0))
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(last_cmd(&fake).param2, 0.0);
    c.request_autopilot_version()
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    c.request_home().wait_timeout(T).unwrap().unwrap();
    c.send_banner().wait_timeout(T).unwrap().unwrap();
    c.set_ekf_source_set(2).wait_timeout(T).unwrap().unwrap();
    assert_eq!(last_cmd(&fake).command, MavCmd::MAV_CMD_SET_EKF_SOURCE_SET);
    assert!(c.set_ekf_source_set(4).wait_timeout(T).unwrap().is_err());
    c.start_mag_cal(0, true, false, 0.0, false)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    c.accept_mag_cal(0).wait_timeout(T).unwrap().unwrap();
    c.cancel_mag_cal(0).wait_timeout(T).unwrap().unwrap();
    for p in [
        PreflightCalibration::Baro,
        PreflightCalibration::Level,
        PreflightCalibration::AccelSimple,
        PreflightCalibration::Airspeed,
        PreflightCalibration::CompassMot,
        PreflightCalibration::RadioTrim,
    ] {
        c.preflight_calibration(p).wait_timeout(T).unwrap().unwrap();
        assert_eq!(
            last_cmd(&fake).command,
            MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION
        );
    }
    c.long(
        MavCmd::MAV_CMD_DO_GRIPPER,
        [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    )
    .wait_timeout(T)
    .unwrap()
    .unwrap();
    c.int(
        MavCmd::MAV_CMD_DO_REPOSITION,
        MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
        [-1.0, 0.0, 0.0, 0.0],
        1.0,
        2.0,
        30.0,
    )
    .wait_timeout(T)
    .unwrap()
    .unwrap();
}

#[test]
fn streams_origin_and_heartbeat() {
    let (conn, fake) = conn_pair(FakeConfig::default());
    let c = fast(conn, None);
    c.request_default_streams(&StreamRates::default()).unwrap();
    c.request_data_stream(MavDataStream::MAV_DATA_STREAM_POSITION, 5, true)
        .unwrap();
    c.set_gps_global_origin(-35.0, 149.0, 584.5).unwrap();
    assert!(
        c.wait_heartbeat(&TaskCtx::detached(), Duration::from_secs(2))
            .unwrap()
    );
    std::thread::sleep(Duration::from_millis(200));
    let s = fake.state();
    assert_eq!(s.streams_requested.len(), 9);
    assert!(
        s.streams_requested
            .contains(&(MavDataStream::MAV_DATA_STREAM_EXTRA1 as u8, 4))
    );
    assert_eq!(s.gps_origin, Some((-350_000_000, 1_490_000_000, 584_500)));
    fake.set_silent(true);
    std::thread::sleep(Duration::from_millis(50));
    assert!(
        !c.wait_heartbeat(&TaskCtx::detached(), Duration::from_millis(300))
            .unwrap()
    );
}

#[test]
fn lossy_commands_still_ack() {
    let cfg = FakeConfig {
        faults: Faults {
            drop: 0.3,
            duplicate: 0.2,
            seed: 5,
            ..Default::default()
        },
        ..Default::default()
    };
    let (conn, _fake) = conn_pair(cfg);
    let c = fast(conn, None);
    c.set_config(CommandConfig {
        ack_timeout: Duration::from_millis(100),
        retries: 12,
        in_progress_timeout: Duration::from_secs(1),
    });
    for _ in 0..5 {
        c.arm(false).wait_timeout(T).unwrap().unwrap();
    }
}

#[test]
fn helpers_and_no_target() {
    assert_eq!(PreflightCalibration::Gyro.params()[0], 1.0);
    assert_eq!(PreflightCalibration::AccelFull.params()[4], 1.0);
    assert_eq!(StreamRates::default().streams().len(), 8);
    let (a, _b) = mp_mavlink::memory_pair();
    let c = Commands::new(Conn::new(Arc::new(a), 255, 190, None), None);
    assert!(matches!(
        c.arm(false).wait_timeout(T).unwrap(),
        Err(CoreError::NoTarget)
    ));
    assert!(c.guided_goto(0.0, 0.0, 1.0).is_err());
    assert!(
        c.request_data_stream(MavDataStream::MAV_DATA_STREAM_ALL, 1, true)
            .is_err()
    );
    assert!(c.set_gps_global_origin(0.0, 0.0, 0.0).is_err());
    assert!(c.guided_velocity_ned(0.0, 0.0, 0.0).is_err());
    assert!(c.guided_goto_local_ned(0.0, 0.0, 0.0, None).is_err());
}
