//! GCS services of the simulator over a MAVLink link: FTP, log download, calibrations, motor test,
//! camera, ADS-B, terrain, capabilities, multi-vehicle, plus vehicle/frame/terrain-follow flights.
#![allow(deprecated)]

use std::sync::Arc;

use crossbeam_channel::Receiver;
use mavlink::MessageData;
use mavlink::dialects::ardupilotmega::*;
use mp_mavlink::{Frame, MavHeader, MavMsg, MavTransport, MemoryLink, memory_pair};
use mp_sim::dataflash;
use mp_sim::ftp::{self, FtpPayload, op};
use mp_sim::physics::MotorFrame;
use mp_sim::scenario::builtin;
use mp_sim::services::{SimFleet, ftp_message, terrain_replies};
use mp_sim::{Mode, Sim, SimConfig, SimServer, VehicleKind};

const GCS: MavHeader = MavHeader {
    system_id: 255,
    component_id: 190,
    sequence: 0,
};

struct Gcs {
    server: SimServer,
    link: MemoryLink,
    rx: Receiver<Frame>,
    inbox: Vec<Frame>,
}

impl Gcs {
    fn new(cfg: SimConfig) -> Self {
        let (a, b) = memory_pair();
        let rx = b.subscribe();
        let g = Gcs {
            server: SimServer::new(Sim::new(cfg), Arc::new(a)),
            link: b,
            rx,
            inbox: Vec::new(),
        };
        g.send(MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            mavtype: MavType::MAV_TYPE_GCS,
            ..Default::default()
        }));
        g
    }
    fn send(&self, m: MavMsg) {
        self.link.send(GCS, &m).unwrap();
    }
    fn tick(&mut self, dt: f64) {
        self.server.tick(dt);
        while let Ok(f) = self.rx.try_recv() {
            self.inbox.push(f);
        }
    }
    fn run(&mut self, secs: f64) {
        let n = (secs / 0.05).round() as usize;
        for _ in 0..n {
            self.tick(0.05);
        }
    }
    fn take(&mut self) -> Vec<MavMsg> {
        std::mem::take(&mut self.inbox)
            .into_iter()
            .map(|f| f.msg)
            .collect()
    }
    fn command(&mut self, command: MavCmd, p: [f32; 7]) -> MavResult {
        self.send(MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            param1: p[0],
            param2: p[1],
            param3: p[2],
            param4: p[3],
            param5: p[4],
            param6: p[5],
            param7: p[6],
            command,
            target_system: 1,
            target_component: 1,
            confirmation: 0,
        }));
        for _ in 0..20 {
            self.tick(0.01);
            if let Some(r) = self.inbox.iter().find_map(|f| match &f.msg {
                MavMessage::COMMAND_ACK(a) if a.command == command => Some(a.result),
                _ => None,
            }) {
                self.inbox.retain(
                    |f| !matches!(&f.msg, MavMessage::COMMAND_ACK(a) if a.command == command),
                );
                return r;
            }
        }
        panic!("no ack for {command:?}");
    }
    fn ftp(&mut self, req: FtpPayload) -> Vec<FtpPayload> {
        self.inbox.clear();
        self.send(ftp_message(1, 1, &req));
        self.tick(0.01);
        self.take()
            .into_iter()
            .filter_map(|m| match m {
                MavMessage::FILE_TRANSFER_PROTOCOL(d) => FtpPayload::decode(&d.payload),
                _ => None,
            })
            .collect()
    }
    fn fly_and_land(&mut self) {
        self.run(3.0);
        assert!(self.server.sim.set_mode(Mode::Guided).is_ok());
        assert!(self.server.sim.arm(false).is_ok(), "arm");
        assert!(self.server.sim.takeoff(5.0).is_ok());
        self.run(10.0);
        let _ = self.server.sim.set_mode(Mode::Land);
        assert!(
            self.server.sim.run_until(30.0, |s| !s.ap.armed),
            "did not land/disarm"
        );
        self.run(0.2);
    }
}

fn req(seq: u16, opcode: u8, session: u8, offset: u32, data: &[u8]) -> FtpPayload {
    FtpPayload {
        seq,
        session,
        opcode,
        offset,
        data: data.to_vec(),
        ..Default::default()
    }
}

#[test]
fn ftp_param_pck_scripts_and_logs() {
    let mut g = Gcs::new(SimConfig::default());
    g.run(0.5);
    // list root
    let r = g.ftp(req(1, op::LIST_DIRECTORY, 0, 0, b"/"));
    let listing = String::from_utf8_lossy(&r[0].data).to_string();
    assert!(
        listing.contains("D@PARAM") && listing.contains("DAPM"),
        "{listing}"
    );
    // param.pck matches the parameter store
    let r = g.ftp(req(
        2,
        op::OPEN_FILE_RO,
        0,
        0,
        b"@PARAM/param.pck?withdefaults=1",
    ));
    assert_eq!(r[0].opcode, op::ACK);
    let size = u32::from_le_bytes(r[0].data[..4].try_into().unwrap()) as usize;
    let sess = r[0].session;
    let mut blob = Vec::new();
    let mut seq = 3;
    while blob.len() < size {
        let r = g.ftp(req(seq, op::BURST_READ_FILE, sess, blob.len() as u32, &[]));
        seq += 100;
        for p in r.iter().filter(|p| p.opcode == op::ACK) {
            assert_eq!(p.offset as usize, blob.len());
            blob.extend_from_slice(&p.data);
        }
    }
    let parsed = ftp::parse_param_pck(&blob).unwrap();
    assert_eq!(parsed.len(), g.server.sim.params.len());
    let sysid = parsed.iter().find(|p| p.0 == "SYSID_THISMAV").unwrap();
    assert_eq!(sysid.1, 1.0);
    g.ftp(req(seq, op::TERMINATE_SESSION, sess, 0, &[]));
    // upload a script
    let r = g.ftp(req(
        seq + 1,
        op::CREATE_FILE,
        0,
        0,
        b"APM/scripts/mission.lua",
    ));
    let sess = r[0].session;
    let body = b"-- mp-sim\nreturn function() end\n";
    assert_eq!(
        g.ftp(req(seq + 2, op::WRITE_FILE, sess, 0, body))[0].opcode,
        op::ACK
    );
    g.ftp(req(seq + 3, op::TERMINATE_SESSION, sess, 0, &[]));
    assert_eq!(
        g.server
            .ftp_fs()
            .get("APM/scripts/mission.lua")
            .unwrap()
            .as_slice(),
        body
    );
    let r = g.ftp(req(seq + 4, op::LIST_DIRECTORY, 0, 0, b"APM/scripts"));
    assert!(String::from_utf8_lossy(&r[0].data).contains("Fmission.lua"));
    // a flight produces a log in APM/LOGS
    g.fly_and_land();
    let r = g.ftp(req(seq + 5, op::LIST_DIRECTORY, 0, 0, b"APM/LOGS"));
    let l = String::from_utf8_lossy(&r[0].data).to_string();
    assert!(l.starts_with("F00000001.BIN\t"), "{l}");
    let r = g.ftp(req(
        seq + 6,
        op::CALC_FILE_CRC32,
        0,
        0,
        b"APM/LOGS/00000001.BIN",
    ));
    let crc = u32::from_le_bytes(r[0].data[..4].try_into().unwrap());
    assert_eq!(crc, ftp::crc32_ap(0, &g.server.sim.recorder.logs()[0]));
}

#[test]
fn log_list_and_download_returns_valid_dataflash() {
    let mut g = Gcs::new(SimConfig::default());
    g.send(MavMessage::LOG_REQUEST_LIST(LOG_REQUEST_LIST_DATA {
        start: 0,
        end: 0xffff,
        target_system: 1,
        target_component: 1,
    }));
    g.tick(0.05);
    let entries: Vec<_> = g
        .take()
        .into_iter()
        .filter_map(|m| {
            if let MavMessage::LOG_ENTRY(e) = m {
                Some(e)
            } else {
                None
            }
        })
        .collect();
    assert_eq!(entries.len(), 1);
    assert_eq!(entries[0].num_logs, 0);
    g.fly_and_land();
    g.fly_and_land();
    g.send(MavMessage::LOG_REQUEST_LIST(LOG_REQUEST_LIST_DATA {
        start: 0,
        end: 0xffff,
        target_system: 1,
        target_component: 1,
    }));
    g.tick(0.05);
    let entries: Vec<_> = g
        .take()
        .into_iter()
        .filter_map(|m| {
            if let MavMessage::LOG_ENTRY(e) = m {
                Some(e)
            } else {
                None
            }
        })
        .collect();
    assert_eq!(entries.len(), 2);
    assert_eq!(
        (
            entries[0].id,
            entries[1].id,
            entries[1].num_logs,
            entries[1].last_log_num
        ),
        (1, 2, 2, 2)
    );
    let size = entries[1].size as usize;
    assert!(size > 10_000, "log too small: {size}");
    // download log 2
    g.send(MavMessage::LOG_REQUEST_DATA(LOG_REQUEST_DATA_DATA {
        ofs: 0,
        count: u32::MAX,
        id: 2,
        target_system: 1,
        target_component: 1,
    }));
    let mut buf = vec![0u8; size];
    let mut got = 0usize;
    let mut done = false;
    for _ in 0..2000 {
        g.tick(0.01);
        for m in g.take() {
            if let MavMessage::LOG_DATA(d) = m {
                assert_eq!(d.id, 2);
                let n = usize::from(d.count);
                if n == 0 || (d.ofs as usize + n) >= size {
                    done = true;
                }
                buf[d.ofs as usize..d.ofs as usize + n].copy_from_slice(&d.data[..n]);
                got += n;
            }
        }
        if done {
            break;
        }
    }
    assert!(done);
    assert_eq!(got, size);
    let msgs = dataflash::parse(&buf);
    for name in [
        "FMT", "PARM", "MODE", "ATT", "GPS", "POS", "BAT", "XKF4", "RCOU", "MSG",
    ] {
        assert!(msgs.iter().any(|m| m.name == name), "missing {name}");
    }
    let max_alt = msgs
        .iter()
        .filter(|m| m.name == "POS")
        .filter_map(|m| m.get("RelHomeAlt")?.as_f64())
        .fold(0.0, f64::max);
    assert!((4.0..6.5).contains(&max_alt), "max rel alt {max_alt}");
    // partial request + end + erase
    g.send(MavMessage::LOG_REQUEST_DATA(LOG_REQUEST_DATA_DATA {
        ofs: 90,
        count: 180,
        id: 1,
        target_system: 1,
        target_component: 1,
    }));
    g.tick(0.01);
    let parts: Vec<_> = g
        .take()
        .into_iter()
        .filter_map(|m| {
            if let MavMessage::LOG_DATA(d) = m {
                Some(d)
            } else {
                None
            }
        })
        .collect();
    assert_eq!(parts.len(), 2);
    assert_eq!(parts[0].ofs, 90);
    g.send(MavMessage::LOG_REQUEST_DATA(LOG_REQUEST_DATA_DATA {
        ofs: 0,
        count: 90,
        id: 9,
        target_system: 1,
        target_component: 1,
    }));
    g.tick(0.01);
    assert!(
        g.take()
            .iter()
            .any(|m| matches!(m, MavMessage::LOG_DATA(d) if d.count == 0 && d.id == 9))
    );
    g.send(MavMessage::LOG_REQUEST_END(LOG_REQUEST_END_DATA {
        target_system: 1,
        target_component: 1,
    }));
    g.send(MavMessage::LOG_ERASE(LOG_ERASE_DATA {
        target_system: 1,
        target_component: 1,
    }));
    g.tick(0.05);
    assert!(g.server.sim.recorder.logs().is_empty());
}

#[test]
fn accel_and_level_and_gyro_calibration() {
    let mut g = Gcs::new(SimConfig::default());
    g.run(0.5);
    g.take();
    assert_eq!(
        g.command(
            MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION,
            [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_ACCEPTED
    );
    let mut positions = Vec::new();
    for _ in 0..10 {
        g.tick(0.05);
        let asks: Vec<f32> = g
            .take()
            .into_iter()
            .filter_map(|m| match m {
                MavMessage::COMMAND_LONG(c)
                    if c.command == MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS =>
                {
                    assert_eq!((c.target_system, c.target_component), (255, 190));
                    Some(c.param1)
                }
                _ => None,
            })
            .collect();
        let Some(&p) = asks.last() else { continue };
        positions.push(p as u32);
        if p as u32 >= 16_777_215 {
            break;
        }
        assert_eq!(
            g.command(
                MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS,
                [p, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
            ),
            MavResult::MAV_RESULT_ACCEPTED
        );
    }
    assert_eq!(positions, vec![1, 2, 3, 4, 5, 6, 16_777_215]);
    assert_ne!(g.server.sim.params.get("INS_ACCOFFS_X"), Some(0.0));
    // confirming when not running is denied
    assert_eq!(
        g.command(
            MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS,
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_DENIED
    );
    // level + gyro + baro
    assert_eq!(
        g.command(
            MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION,
            [0.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_ACCEPTED
    );
    assert_eq!(
        g.command(
            MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION,
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_ACCEPTED
    );
    assert_ne!(g.server.sim.params.get("INS_GYROFFS_X"), Some(0.0));
    assert_eq!(
        g.command(
            MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION,
            [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_ACCEPTED
    );
    // wrong position fails the run
    g.command(
        MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION,
        [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
    );
    g.take();
    g.command(
        MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS,
        [4.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    );
    g.tick(0.05);
    let msgs = g.take();
    assert!(
        msgs.iter()
            .any(|m| matches!(m, MavMessage::COMMAND_LONG(c) if c.param1 as u32 == 16_777_216))
    );
}

#[test]
fn compass_calibration_progress_report_accept() {
    let mut g = Gcs::new(SimConfig::default());
    g.run(0.5);
    assert_eq!(
        g.command(
            MavCmd::MAV_CMD_DO_START_MAG_CAL,
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_ACCEPTED
    );
    let mut pct = Vec::new();
    let mut report = None;
    for _ in 0..240 {
        g.tick(0.05);
        for m in g.take() {
            match m {
                MavMessage::MAG_CAL_PROGRESS(p) => pct.push(p.completion_pct),
                MavMessage::MAG_CAL_REPORT(r) => report = Some(r),
                _ => {}
            }
        }
        if report.is_some() {
            break;
        }
    }
    let r = report.expect("no MAG_CAL_REPORT");
    assert_eq!(r.cal_status, MagCalStatus::MAG_CAL_SUCCESS);
    assert_eq!(r.autosaved, 0);
    assert!(pct.len() > 20 && pct.windows(2).all(|w| w[1] >= w[0]));
    assert_eq!(g.server.sim.params.get("COMPASS_OFS_X"), Some(0.0));
    assert_eq!(
        g.command(MavCmd::MAV_CMD_DO_ACCEPT_MAG_CAL, [0.0; 7]),
        MavResult::MAV_RESULT_ACCEPTED
    );
    assert_eq!(g.server.sim.params.get("COMPASS_OFS_X"), Some(r.ofs_x));
    assert_eq!(
        g.command(MavCmd::MAV_CMD_DO_ACCEPT_MAG_CAL, [0.0; 7]),
        MavResult::MAV_RESULT_FAILED
    );
    // autosave + cancel
    g.command(
        MavCmd::MAV_CMD_DO_START_MAG_CAL,
        [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
    );
    g.run(1.0);
    assert_eq!(
        g.command(MavCmd::MAV_CMD_DO_CANCEL_MAG_CAL, [0.0; 7]),
        MavResult::MAV_RESULT_ACCEPTED
    );
    g.take();
    g.run(10.0);
    assert!(
        !g.take()
            .iter()
            .any(|m| matches!(m, MavMessage::MAG_CAL_REPORT(_)))
    );
}

#[test]
fn motor_test_spins_one_motor_and_camera_feedback() {
    let mut g = Gcs::new(SimConfig {
        frame: MotorFrame::HexaX,
        ..Default::default()
    });
    g.run(0.5);
    assert_eq!(
        g.command(
            MavCmd::MAV_CMD_DO_MOTOR_TEST,
            [3.0, 0.0, 30.0, 2.0, 1.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_ACCEPTED
    );
    g.run(0.5);
    let pwm = g.server.sim.servo_pwm();
    assert!(pwm[2] > 1200, "{pwm:?}");
    assert!(
        pwm.iter()
            .enumerate()
            .filter(|(i, _)| *i != 2 && *i < 6)
            .all(|(_, p)| *p <= 1000),
        "{pwm:?}"
    );
    g.run(2.0);
    assert!(g.server.sim.servo_pwm()[2] <= 1000);
    assert_eq!(
        g.command(
            MavCmd::MAV_CMD_DO_MOTOR_TEST,
            [7.0, 1.0, 1300.0, 1.0, 1.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_FAILED
    );
    // camera
    g.take();
    assert_eq!(
        g.command(
            MavCmd::MAV_CMD_DO_DIGICAM_CONTROL,
            [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_ACCEPTED
    );
    assert_eq!(
        g.command(
            MavCmd::MAV_CMD_IMAGE_START_CAPTURE,
            [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_ACCEPTED
    );
    g.tick(0.05);
    let fb: Vec<_> = g
        .take()
        .into_iter()
        .filter_map(|m| {
            if let MavMessage::CAMERA_FEEDBACK(c) = m {
                Some(c)
            } else {
                None
            }
        })
        .collect();
    assert_eq!(fb.len(), 2);
    assert_eq!((fb[0].img_idx, fb[1].img_idx), (0, 1));
    assert!(fb[0].lat != 0);
    assert_eq!(
        g.command(
            MavCmd::MAV_CMD_DO_SET_CAM_TRIGG_DIST,
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_ACCEPTED
    );
}

#[test]
fn adsb_traffic_and_capabilities() {
    let mut g = Gcs::new(SimConfig::default());
    g.server
        .sim
        .load_scenario(builtin("adsb-crossing-traffic").unwrap());
    g.run(25.0);
    let adsb: Vec<_> = g
        .take()
        .into_iter()
        .filter_map(|m| {
            if let MavMessage::ADSB_VEHICLE(a) = m {
                Some(a)
            } else {
                None
            }
        })
        .collect();
    let cessna: Vec<_> = adsb.iter().filter(|a| a.ICAO_address == 0x7C1234).collect();
    assert!(cessna.len() > 20);
    assert!(adsb.iter().any(|a| a.ICAO_address == 0x7C5678));
    let (first, last) = (cessna[0], cessna[cessna.len() - 1]);
    assert!(last.lon > first.lon, "Cessna should fly east");
    assert_eq!(first.heading, 9000);
    assert_eq!(first.hor_velocity, 5000);
    assert!(
        (first.altitude - 734_000).abs() < 1000,
        "{}",
        first.altitude
    );
    assert!(first.flags.contains(AdsbFlags::ADSB_FLAGS_SIMULATED));
    // capabilities
    g.command(
        MavCmd::MAV_CMD_REQUEST_MESSAGE,
        [
            AUTOPILOT_VERSION_DATA::ID as f32,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ],
    );
    g.tick(0.05);
    let v = g
        .take()
        .into_iter()
        .find_map(|m| {
            if let MavMessage::AUTOPILOT_VERSION(v) = m {
                Some(v)
            } else {
                None
            }
        })
        .expect("AUTOPILOT_VERSION");
    for c in [
        MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_FTP,
        MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_TERRAIN,
        MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_COMPASS_CALIBRATION,
        MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_MISSION_INT,
        MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_MAVLINK2,
    ] {
        assert!(v.capabilities.contains(c), "{c:?}");
    }
}

#[test]
fn vehicle_requests_terrain_and_reports_it() {
    let mut cfg = SimConfig::default();
    cfg.home.alt = 500.0;
    let mut g = Gcs::new(cfg);
    g.server.sim.set_terrain(mp_sim::terrain::slope(0.01, 0.0));
    let home = g.server.sim.config.home;
    let mut answered = 0;
    let mut requests = 0;
    for _ in 0..120 {
        g.tick(0.05);
        for m in g.take() {
            if let MavMessage::TERRAIN_REQUEST(r) = m {
                requests += 1;
                // answer like a GCS: AMSL from the same slope
                for d in terrain_replies(&r, &|lat, lon| {
                    let p = home.ned_to(&mp_sim::Lla::new(lat, lon, 0.0));
                    500.0 + 0.01 * p.x
                }) {
                    g.send(MavMessage::TERRAIN_DATA(d));
                    answered += 1;
                }
            }
        }
    }
    assert!(requests >= 1);
    assert_eq!(answered, 56);
    let grid = g.server.terrain_grid().unwrap();
    assert!(grid.complete());
    // TERRAIN_CHECK at a point 1 km north of the corner → 500 + slope
    let c = grid.sw_corner;
    let probe = c.offset(&nalgebra::Vector3::new(1000.0, 500.0, 0.0));
    let rel = home.ned_to(&probe);
    g.send(MavMessage::TERRAIN_CHECK(TERRAIN_CHECK_DATA {
        lat: mp_sim::geo::deg_to_e7(probe.lat),
        lon: mp_sim::geo::deg_to_e7(probe.lon),
    }));
    g.tick(0.05);
    let rep = g
        .take()
        .into_iter()
        .find_map(|m| {
            if let MavMessage::TERRAIN_REPORT(r) = m {
                Some(r)
            } else {
                None
            }
        })
        .unwrap();
    assert!(
        (f64::from(rep.terrain_height) - (500.0 + 0.01 * rel.x)).abs() < 1.5,
        "{rep:?}"
    );
    assert_eq!((rep.pending, rep.loaded, rep.spacing), (0, 56, 100));
}

#[test]
fn fleet_of_three_shares_one_link() {
    let (a, b) = memory_pair();
    let rx = b.subscribe();
    let mut fleet = SimFleet::uniform(SimConfig::default(), 3, Arc::new(a));
    assert_eq!(fleet.len(), 3);
    assert!(!fleet.is_empty());
    for _ in 0..20 {
        fleet.tick(0.05);
    }
    let mut ids = std::collections::BTreeSet::new();
    while let Ok(f) = rx.try_recv() {
        if matches!(f.msg, MavMessage::HEARTBEAT(_)) {
            ids.insert(f.header.system_id);
        }
    }
    assert_eq!(ids.into_iter().collect::<Vec<_>>(), vec![1, 2, 3]);
    // a command for sysid 2 only reaches vehicle 2
    b.send(
        GCS,
        &MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            command: MavCmd::MAV_CMD_DO_SET_MODE,
            param1: 1.0,
            param2: 4.0,
            target_system: 2,
            target_component: 1,
            ..Default::default()
        }),
    )
    .unwrap();
    for _ in 0..5 {
        fleet.tick(0.05);
    }
    let modes: Vec<Mode> = fleet.servers.iter().map(|s| s.sim.ap.mode).collect();
    assert_eq!(modes[1], Mode::Guided, "{modes:?}");
    assert_ne!(modes[0], Mode::Guided);
    assert_ne!(modes[2], Mode::Guided);
    assert!(fleet.by_sysid(3).is_some());
    assert!(fleet.by_sysid(9).is_none());
    // homes are 5 m apart
    let d = fleet.servers[0]
        .sim
        .config
        .home
        .ned_to(&fleet.servers[2].sim.config.home);
    assert!((d.y - 10.0).abs() < 0.01);
}

#[test]
fn sub_rover_plane_and_frames_fly_through_the_server() {
    // Sub: dive in ALT_HOLD-ish guided and come back to surface
    let mut g = Gcs::new(SimConfig {
        kind: VehicleKind::Sub,
        ..Default::default()
    });
    // like an ArduSub GCS with a DVL: set the EKF origin explicitly
    let h = g.server.sim.config.home;
    g.send(MavMessage::SET_GPS_GLOBAL_ORIGIN(
        SET_GPS_GLOBAL_ORIGIN_DATA {
            latitude: h.lat_e7(),
            longitude: h.lon_e7(),
            altitude: (h.alt * 1000.0) as i32,
            target_system: 1,
            ..Default::default()
        },
    ));
    g.run(3.0);
    let r = g.server.sim.set_mode(Mode::Guided);
    assert!(r.is_ok(), "{r:?} {:?}", g.server.sim.take_events());
    assert!(g.server.sim.arm(false).is_ok());
    assert!(
        g.server
            .sim
            .guided_local(nalgebra::Vector3::new(5.0, 0.0, 4.0), None)
            .is_ok()
    );
    g.run(25.0);
    let p = g.server.sim.truth.pos;
    assert!(p.z > 2.5 && p.x > 3.0, "sub at {p:?}");
    assert!(g.server.sim.set_mode(Mode::Land).is_ok()); // SURFACE
    g.run(25.0);
    assert!(
        g.server.sim.truth.pos.z < 0.5,
        "sub did not surface: {:?}",
        g.server.sim.truth.pos
    );
    let hb = g
        .take()
        .into_iter()
        .rev()
        .find_map(|m| {
            if let MavMessage::HEARTBEAT(h) = m {
                Some(h)
            } else {
                None
            }
        })
        .unwrap();
    assert_eq!(hb.mavtype, MavType::MAV_TYPE_SUBMARINE);
    assert_eq!(hb.custom_mode, 9);
    // Octa / Y6 / tri report their MAV_TYPE
    for (frame, ty) in [
        (MotorFrame::OctaX, MavType::MAV_TYPE_OCTOROTOR),
        (MotorFrame::Y6, MavType::MAV_TYPE_HEXAROTOR),
        (MotorFrame::Tri, MavType::MAV_TYPE_TRICOPTER),
    ] {
        let mut g = Gcs::new(SimConfig {
            frame,
            ..Default::default()
        });
        g.fly_and_land();
        let hb = g
            .take()
            .into_iter()
            .find_map(|m| {
                if let MavMessage::HEARTBEAT(h) = m {
                    Some(h)
                } else {
                    None
                }
            })
            .unwrap();
        assert_eq!(hb.mavtype, ty, "{frame:?}");
        assert_eq!(g.server.sim.recorder.logs().len(), 1);
    }
}

#[test]
fn terrain_following_mission_keeps_height_above_ground() {
    let mut g = Gcs::new(SimConfig::default());
    g.server.sim.set_terrain(mp_sim::terrain::slope(0.05, 0.0)); // 5 % rising to the north
    let home = g.server.sim.config.home;
    let wp = |seq: u16, cmd: MavCmd, n: f64, alt: f32, frame: MavFrame| {
        let l = home.offset(&nalgebra::Vector3::new(n, 0.0, 0.0));
        let mut it = mp_sim::mission::MissionItem::nav(seq, cmd, l.lat, l.lon, alt);
        it.frame = frame;
        it
    };
    let items = vec![
        wp(
            0,
            MavCmd::MAV_CMD_NAV_WAYPOINT,
            0.0,
            0.0,
            MavFrame::MAV_FRAME_GLOBAL,
        ),
        wp(
            1,
            MavCmd::MAV_CMD_NAV_TAKEOFF,
            0.0,
            10.0,
            MavFrame::MAV_FRAME_GLOBAL_TERRAIN_ALT,
        ),
        wp(
            2,
            MavCmd::MAV_CMD_NAV_WAYPOINT,
            150.0,
            10.0,
            MavFrame::MAV_FRAME_GLOBAL_TERRAIN_ALT,
        ),
    ];
    g.server
        .sim
        .missions
        .set(MavMissionType::MAV_MISSION_TYPE_MISSION, items);
    g.run(3.0);
    assert!(g.server.sim.set_mode(Mode::Guided).is_ok());
    assert!(g.server.sim.arm(false).is_ok());
    assert!(g.server.sim.set_mode(Mode::Auto).is_ok());
    let mut agl = Vec::new();
    for _ in 0..1200 {
        g.tick(0.05);
        let t = &g.server.sim.truth;
        if t.pos.x > 30.0 && t.pos.x < 140.0 {
            agl.push(t.height_agl());
        }
    }
    assert!(agl.len() > 50, "never flew the leg");
    let (lo, hi) = agl
        .iter()
        .fold((f64::MAX, f64::MIN), |(a, b), v| (a.min(*v), b.max(*v)));
    assert!(lo > 7.0 && hi < 13.0, "AGL range {lo:.1}..{hi:.1}");
}

fn mission_acks(g: &mut Gcs) -> Vec<MavMissionResult> {
    g.take()
        .into_iter()
        .filter_map(|m| {
            if let MavMessage::MISSION_ACK(a) = m {
                Some(a.mavtype)
            } else {
                None
            }
        })
        .collect()
}

#[test]
fn guided_fly_to_here_item_and_stray_items() {
    let mut g = Gcs::new(SimConfig::default());
    let home = g.server.sim.config.home;
    let there = home.offset(&nalgebra::Vector3::new(20.0, 10.0, 0.0));
    let item = |current: u8, alt: f32| {
        MavMessage::MISSION_ITEM_INT(MISSION_ITEM_INT_DATA {
            x: mp_sim::geo::deg_to_e7(there.lat),
            y: mp_sim::geo::deg_to_e7(there.lon),
            z: alt,
            command: MavCmd::MAV_CMD_NAV_WAYPOINT,
            frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            current,
            target_system: 1,
            target_component: 1,
            ..Default::default()
        })
    };
    // a stray item outside an upload gets MAV_MISSION_ERROR (ArduPilot GCS_Common.cpp)
    g.send(item(0, 10.0));
    g.tick(0.05);
    assert_eq!(
        mission_acks(&mut g),
        vec![MavMissionResult::MAV_MISSION_ERROR]
    );
    // fly-to-here needs GUIDED on a copter
    g.run(3.0);
    g.take();
    g.send(item(2, 10.0));
    g.tick(0.05);
    assert_eq!(
        mission_acks(&mut g),
        vec![MavMissionResult::MAV_MISSION_ERROR]
    );
    g.fly_and_land(); // establishes home/origin
    assert!(g.server.sim.set_mode(Mode::Guided).is_ok());
    assert!(g.server.sim.arm(false).is_ok());
    assert!(g.server.sim.takeoff(5.0).is_ok());
    g.run(8.0);
    g.take();
    g.send(item(2, 12.0));
    g.tick(0.05);
    assert_eq!(
        mission_acks(&mut g),
        vec![MavMissionResult::MAV_MISSION_ACCEPTED]
    );
    g.run(20.0);
    let p = g.server.sim.truth.pos;
    assert!(
        (p.x - 20.0).abs() < 2.0 && (p.y - 10.0).abs() < 2.0 && (-p.z - 12.0).abs() < 1.5,
        "{p:?}"
    );
    // alt change keeps the horizontal target
    g.send(item(3, 18.0));
    g.tick(0.05);
    assert_eq!(
        mission_acks(&mut g),
        vec![MavMissionResult::MAV_MISSION_ACCEPTED]
    );
    g.run(10.0);
    let p = g.server.sim.truth.pos;
    assert!(
        (p.x - 20.0).abs() < 2.0 && (-p.z - 18.0).abs() < 1.5,
        "{p:?}"
    );
}

#[test]
fn auto_without_mission_per_vehicle() {
    // Copter / Sub / Rover refuse AUTO without a mission; Plane enters and RTLs at once
    for kind in [VehicleKind::Copter, VehicleKind::Rover, VehicleKind::Plane] {
        let mut g = Gcs::new(SimConfig {
            kind,
            ..Default::default()
        });
        g.run(3.0);
        let r = g.server.sim.set_mode(Mode::Auto);
        match kind {
            VehicleKind::Rover => assert_eq!(r, Err("No Mission. Can't set AUTO.".to_string())),
            VehicleKind::Copter => assert!(r.is_err()),
            _ => {
                assert!(r.is_ok(), "{r:?}");
                g.run(0.5);
                assert_eq!(g.server.sim.ap.mode, Mode::Rtl);
                let texts: Vec<String> = g
                    .take()
                    .into_iter()
                    .filter_map(|m| {
                        if let MavMessage::STATUSTEXT(t) = m {
                            Some(t.text.to_str().unwrap_or("").to_string())
                        } else {
                            None
                        }
                    })
                    .collect();
                assert!(
                    texts
                        .iter()
                        .any(|t| t.contains("Mission complete, changing mode to RTL")),
                    "{texts:?}"
                );
            }
        }
    }
    // Copter armed on the ground with a mission that does not start with a takeoff
    let mut g = Gcs::new(SimConfig::default());
    let home = g.server.sim.config.home;
    g.server.sim.missions.set(
        MavMissionType::MAV_MISSION_TYPE_MISSION,
        vec![
            mp_sim::mission::MissionItem::nav(
                0,
                MavCmd::MAV_CMD_NAV_WAYPOINT,
                home.lat,
                home.lon,
                0.0,
            ),
            mp_sim::mission::MissionItem::nav(
                1,
                MavCmd::MAV_CMD_NAV_WAYPOINT,
                home.lat + 0.0001,
                home.lon,
                10.0,
            ),
        ],
    );
    g.run(3.0);
    assert!(g.server.sim.set_mode(Mode::Guided).is_ok());
    assert!(g.server.sim.arm(false).is_ok());
    assert_eq!(
        g.server.sim.set_mode(Mode::Auto),
        Err("Auto: Missing Takeoff Cmd".to_string())
    );
}
