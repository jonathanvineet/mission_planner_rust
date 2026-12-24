//! End-to-end closed-loop tests: the test plays the GCS over an in-memory MAVLink link.

use std::sync::Arc;

use crossbeam_channel::Receiver;
use mavlink::dialects::ardupilotmega::*;
use mp_mavlink::{Frame, MavHeader, MavMsg, MavTransport, MemoryLink, memory_pair};

use crate::autopilot::Mode;
use crate::physics::{V3, VehicleKind};
use crate::scenario::builtin;
use crate::server::{SimControl, SimServer, Stream};
use crate::sim::{Sim, SimConfig};

const GCS: MavHeader = MavHeader {
    system_id: 255,
    component_id: 190,
    sequence: 0,
};
const TICK: f64 = 0.02;

struct Rig {
    server: SimServer,
    gcs: MemoryLink,
    rx: Receiver<Frame>,
    /// Messages seen while waiting for command acks.
    log: Vec<MavMsg>,
}

impl Rig {
    fn new(kind: VehicleKind) -> Self {
        let (a, b) = memory_pair();
        let rx = b.subscribe();
        let server = SimServer::new(
            Sim::new(SimConfig {
                kind,
                ..Default::default()
            }),
            Arc::new(a),
        );
        Rig {
            server,
            gcs: b,
            rx,
            log: Vec::new(),
        }
    }
    fn send(&self, m: MavMsg) {
        self.gcs.send(GCS, &m).unwrap();
    }
    fn drain(&self) -> Vec<MavMsg> {
        self.rx.try_iter().map(|f| f.msg).collect()
    }
    fn run(&mut self, secs: f64) -> Vec<MavMsg> {
        let mut out = Vec::new();
        let n = (secs / TICK).round() as usize;
        for _ in 0..n {
            self.server.tick(TICK);
            out.extend(self.drain());
        }
        out
    }
    fn command(&mut self, cmd: MavCmd, p: [f32; 7]) -> MavResult {
        self.send(MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            command: cmd,
            param1: p[0],
            param2: p[1],
            param3: p[2],
            param4: p[3],
            param5: p[4],
            param6: p[5],
            param7: p[6],
            target_system: 1,
            target_component: 1,
            confirmation: 0,
        }));
        let mut result = None;
        for _ in 0..10 {
            self.server.tick(TICK);
            for m in self.drain() {
                match m {
                    MavMessage::COMMAND_ACK(a) if a.command == cmd && result.is_none() => {
                        result = Some(a.result)
                    }
                    other => self.log.push(other),
                }
            }
            if let Some(r) = result {
                return r;
            }
        }
        panic!("no ack for {cmd:?}");
    }
    fn heartbeat(&self) {
        self.send(MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            mavtype: MavType::MAV_TYPE_GCS,
            autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
            ..Default::default()
        }));
    }
    fn set_mode(&mut self, m: Mode) -> MavResult {
        let cm = m.custom_mode(self.server.sim.config.kind).unwrap() as f32;
        self.command(
            MavCmd::MAV_CMD_DO_SET_MODE,
            [1.0, cm, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }
    fn takeoff(&mut self, alt: f32) {
        self.heartbeat();
        self.run(3.0);
        assert_eq!(self.set_mode(Mode::Guided), MavResult::MAV_RESULT_ACCEPTED);
        assert_eq!(
            self.command(
                MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
            ),
            MavResult::MAV_RESULT_ACCEPTED
        );
        assert_eq!(
            self.command(
                MavCmd::MAV_CMD_NAV_TAKEOFF,
                [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, alt]
            ),
            MavResult::MAV_RESULT_ACCEPTED
        );
        self.run(f64::from(alt) * 1.0 + 8.0);
    }
}

#[test]
fn telemetry_streams_and_params_over_mavlink() {
    let mut r = Rig::new(VehicleKind::Copter);
    r.heartbeat();
    let msgs = r.run(3.0);
    let ids: std::collections::HashSet<u32> =
        msgs.iter().map(mavlink::Message::message_id).collect();
    for s in [
        Stream::Heartbeat,
        Stream::SysStatus,
        Stream::Attitude,
        Stream::GlobalPositionInt,
        Stream::LocalPositionNed,
        Stream::GpsRawInt,
        Stream::VfrHud,
        Stream::RcChannels,
        Stream::ServoOutputRaw,
        Stream::BatteryStatus,
        Stream::EkfStatusReport,
        Stream::Vibration,
        Stream::HomePosition,
        Stream::NavControllerOutput,
        Stream::MissionCurrent,
        Stream::Odometry,
        Stream::VisionPositionEstimate,
        Stream::DistanceSensor,
    ] {
        assert!(ids.contains(&s.message_id()), "missing {s:?}");
    }
    assert!(msgs.iter().any(|m| matches!(m, MavMessage::STATUSTEXT(_))));
    // every stream builds or is legitimately absent
    for s in Stream::ALL {
        let _ = r.server.build(s);
        assert_eq!(Stream::from_message_id(s.message_id()), Some(s));
    }
    // optical flow on request once enabled
    r.send(MavMessage::PARAM_SET(PARAM_SET_DATA {
        param_value: 6.0,
        target_system: 1,
        target_component: 1,
        param_id: "FLOW_TYPE".into(),
        param_type: MavParamType::MAV_PARAM_TYPE_INT8,
    }));
    let m = r.run(0.1);
    assert!(m.iter().any(|m| matches!(m, MavMessage::PARAM_VALUE(p) if p.param_id.to_str().unwrap() == "FLOW_TYPE" && p.param_value == 6.0)));
    assert_eq!(
        r.command(
            MavCmd::MAV_CMD_REQUEST_MESSAGE,
            [OPTICAL_FLOW_DATA::ID_F, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_ACCEPTED
    );
    // autopilot version
    assert_eq!(
        r.command(
            MavCmd::MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES,
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_ACCEPTED
    );
    // full param list
    r.send(MavMessage::PARAM_REQUEST_LIST(PARAM_REQUEST_LIST_DATA {
        target_system: 1,
        target_component: 1,
    }));
    let msgs = r.run(1.0);
    let n = msgs
        .iter()
        .filter(|m| matches!(m, MavMessage::PARAM_VALUE(_)))
        .count();
    assert_eq!(n, r.server.sim.params.len());
    // read by name
    r.send(MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
        param_index: -1,
        target_system: 1,
        target_component: 1,
        param_id: "EK3_SRC2_POSXY".into(),
    }));
    let msgs = r.run(0.1);
    assert!(
        msgs.iter()
            .any(|m| matches!(m, MavMessage::PARAM_VALUE(p) if p.param_value == 6.0))
    );
    // message interval: ATTITUDE at 50 Hz, then disabled
    assert_eq!(
        r.command(
            MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
            [ATTITUDE_DATA::ID_F, 20_000.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_ACCEPTED
    );
    let att = r
        .run(1.0)
        .iter()
        .filter(|m| matches!(m, MavMessage::ATTITUDE(_)))
        .count();
    assert!((45..=55).contains(&att), "{att}");
    assert_eq!(
        r.command(
            MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
            [ATTITUDE_DATA::ID_F, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_ACCEPTED
    );
    assert_eq!(
        r.run(1.0)
            .iter()
            .filter(|m| matches!(m, MavMessage::ATTITUDE(_)))
            .count(),
        0
    );
    // REQUEST_DATA_STREAM for EXTRA1 at 2 Hz resets the override
    r.send(MavMessage::REQUEST_DATA_STREAM(REQUEST_DATA_STREAM_DATA {
        req_message_rate: 2,
        target_system: 1,
        target_component: 1,
        req_stream_id: MavDataStream::MAV_DATA_STREAM_EXTRA1,
        start_stop: 1,
    }));
    let att = r
        .run(2.0)
        .iter()
        .filter(|m| matches!(m, MavMessage::ATTITUDE(_)))
        .count();
    assert!((3..=5).contains(&att), "{att}");
    assert_eq!(
        r.command(
            MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
            [99_999.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_UNSUPPORTED
    );
    // timesync reply
    r.send(MavMessage::TIMESYNC(TIMESYNC_DATA {
        tc1: 0,
        ts1: 42,
        ..Default::default()
    }));
    assert!(
        r.run(0.05)
            .iter()
            .any(|m| matches!(m, MavMessage::TIMESYNC(t) if t.ts1 == 42 && t.tc1 > 0))
    );
    assert!(r.server.sent_count() > 100);
    assert!(r.server.interval(Stream::Heartbeat).is_some());
    let snap = r.server.snapshot(false, 1.0);
    assert_eq!(snap.mode, "STABILIZE");
    assert_eq!(snap.active_source_set, 1);
}

trait IdF {
    const ID_F: f32;
}
impl<T: mavlink::MessageData> IdF for T {
    const ID_F: f32 = T::ID as f32;
}

fn upload(
    r: &mut Rig,
    mtype: MavMissionType,
    items: Vec<MISSION_ITEM_INT_DATA>,
    drop_first: bool,
) -> MavMissionResult {
    r.send(MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
        count: items.len() as u16,
        target_system: 1,
        target_component: 1,
        mission_type: mtype,
        ..Default::default()
    }));
    let mut dropped = !drop_first;
    for _ in 0..1000 {
        r.server.tick(TICK);
        for m in r.drain() {
            match m {
                MavMessage::MISSION_REQUEST_INT(q) => {
                    if !dropped {
                        dropped = true; // simulate a lost item: the server must re-request
                        continue;
                    }
                    let mut it = items[q.seq as usize].clone();
                    it.seq = q.seq;
                    it.mission_type = mtype;
                    it.target_system = 1;
                    r.send(MavMessage::MISSION_ITEM_INT(it));
                }
                MavMessage::MISSION_ACK(a) if a.mission_type == mtype => return a.mavtype,
                _ => {}
            }
        }
    }
    panic!("upload timed out");
}

fn download(r: &mut Rig, mtype: MavMissionType) -> Vec<MISSION_ITEM_INT_DATA> {
    r.send(MavMessage::MISSION_REQUEST_LIST(
        MISSION_REQUEST_LIST_DATA {
            target_system: 1,
            target_component: 1,
            mission_type: mtype,
        },
    ));
    let mut count = None;
    let mut items = Vec::new();
    for _ in 0..500 {
        r.server.tick(TICK);
        for m in r.drain() {
            match m {
                MavMessage::MISSION_COUNT(c) if c.mission_type == mtype => {
                    count = Some(c.count);
                    if c.count > 0 {
                        r.send(MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA {
                            seq: 0,
                            target_system: 1,
                            target_component: 1,
                            mission_type: mtype,
                        }));
                    }
                }
                MavMessage::MISSION_ITEM_INT(it) => {
                    items.push(it);
                    let next = items.len() as u16;
                    if Some(next) == count {
                        return items;
                    }
                    r.send(MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA {
                        seq: next,
                        target_system: 1,
                        target_component: 1,
                        mission_type: mtype,
                    }));
                }
                _ => {}
            }
        }
        if count == Some(0) {
            return items;
        }
    }
    panic!("download timed out");
}

fn wp(cmd: MavCmd, lat: f64, lon: f64, alt: f32) -> MISSION_ITEM_INT_DATA {
    MISSION_ITEM_INT_DATA {
        command: cmd,
        frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        x: (lat * 1e7).round() as i32,
        y: (lon * 1e7).round() as i32,
        z: alt,
        autocontinue: 1,
        ..Default::default()
    }
}

#[test]
fn mission_fence_rally_protocol_and_auto_flight() {
    let mut r = Rig::new(VehicleKind::Copter);
    r.heartbeat();
    r.run(3.0);
    let h = r.server.sim.config.home;
    let a = h.offset(&V3::new(25.0, 0.0, 0.0));
    let b = h.offset(&V3::new(25.0, 25.0, 0.0));
    let mission = vec![
        wp(MavCmd::MAV_CMD_NAV_WAYPOINT, h.lat, h.lon, 0.0),
        wp(MavCmd::MAV_CMD_NAV_TAKEOFF, 0.0, 0.0, 10.0),
        wp(MavCmd::MAV_CMD_NAV_WAYPOINT, a.lat, a.lon, 12.0),
        wp(MavCmd::MAV_CMD_NAV_WAYPOINT, b.lat, b.lon, 12.0),
        wp(MavCmd::MAV_CMD_NAV_LAND, h.lat, h.lon, 0.0),
    ];
    assert_eq!(
        upload(
            &mut r,
            MavMissionType::MAV_MISSION_TYPE_MISSION,
            mission.clone(),
            true
        ),
        MavMissionResult::MAV_MISSION_ACCEPTED
    );
    let down = download(&mut r, MavMissionType::MAV_MISSION_TYPE_MISSION);
    assert_eq!(down.len(), 5);
    assert_eq!(down[2].x, mission[2].x);
    assert_eq!(down[4].command, MavCmd::MAV_CMD_NAV_LAND);
    // fence: 200 m inclusion circle + rally point
    let mut circle = wp(
        MavCmd::MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION,
        h.lat,
        h.lon,
        0.0,
    );
    circle.param1 = 200.0;
    circle.frame = MavFrame::MAV_FRAME_GLOBAL_INT;
    assert_eq!(
        upload(
            &mut r,
            MavMissionType::MAV_MISSION_TYPE_FENCE,
            vec![circle],
            false
        ),
        MavMissionResult::MAV_MISSION_ACCEPTED
    );
    assert_eq!(
        download(&mut r, MavMissionType::MAV_MISSION_TYPE_FENCE).len(),
        1
    );
    let rally = wp(MavCmd::MAV_CMD_NAV_RALLY_POINT, b.lat, b.lon, 15.0);
    assert_eq!(
        upload(
            &mut r,
            MavMissionType::MAV_MISSION_TYPE_RALLY,
            vec![rally],
            false
        ),
        MavMissionResult::MAV_MISSION_ACCEPTED
    );
    r.send(MavMessage::MISSION_CLEAR_ALL(MISSION_CLEAR_ALL_DATA {
        target_system: 1,
        target_component: 1,
        mission_type: MavMissionType::MAV_MISSION_TYPE_RALLY,
    }));
    r.run(0.1);
    assert!(download(&mut r, MavMissionType::MAV_MISSION_TYPE_RALLY).is_empty());
    // invalid sequence
    r.send(MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA {
        seq: 99,
        target_system: 1,
        target_component: 1,
        mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
    }));
    assert!(r.run(0.05).iter().any(|m| matches!(m, MavMessage::MISSION_ACK(a) if a.mavtype == MavMissionResult::MAV_MISSION_INVALID_SEQUENCE)));
    // fly it: arm in Auto, mission start
    assert_eq!(r.set_mode(Mode::Auto), MavResult::MAV_RESULT_ACCEPTED);
    assert_eq!(
        r.command(
            MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_ACCEPTED
    );
    let mut reached = Vec::new();
    for _ in 0..120 {
        for m in r.run(1.0) {
            if let MavMessage::MISSION_ITEM_REACHED(x) = m {
                reached.push(x.seq);
            }
        }
        if !r.server.sim.ap.armed {
            break;
        }
    }
    assert!(
        !r.server.sim.ap.armed,
        "mission did not end; reached {reached:?} mode {:?}",
        r.server.sim.ap.mode
    );
    assert!(reached.contains(&2) && reached.contains(&3), "{reached:?}");
    assert!(r.server.sim.truth.pos.xy().norm() < 3.0);
}

#[test]
fn guided_commands_rc_override_and_errors() {
    let mut r = Rig::new(VehicleKind::Copter);
    // position modes need a position estimate (no GPS yet)
    assert_eq!(r.set_mode(Mode::Guided), MavResult::MAV_RESULT_FAILED);
    assert_eq!(
        r.command(
            MavCmd::MAV_CMD_DO_SET_MODE,
            [1.0, 99.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_UNSUPPORTED
    );
    assert_eq!(
        r.command(
            MavCmd::MAV_CMD_DO_CHANGE_SPEED,
            [1.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_DENIED
    );
    assert_eq!(
        r.command(MavCmd::MAV_CMD_DO_REPOSITION, [0.0; 7]),
        MavResult::MAV_RESULT_COMMAND_INT_ONLY
    );
    assert_eq!(
        r.command(MavCmd::MAV_CMD_DO_DIGICAM_CONTROL, [0.0; 7]),
        MavResult::MAV_RESULT_ACCEPTED
    );
    assert_eq!(
        r.command(MavCmd::MAV_CMD_DO_GRIPPER, [0.0; 7]),
        MavResult::MAV_RESULT_UNSUPPORTED
    );
    assert_eq!(
        r.command(
            MavCmd::MAV_CMD_SET_EKF_SOURCE_SET,
            [7.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_DENIED
    );
    assert_eq!(
        r.command(MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, [0.0; 7]),
        MavResult::MAV_RESULT_ACCEPTED
    );
    assert_eq!(
        r.command(
            MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_ACCEPTED
    );
    r.takeoff(10.0);
    assert!(
        (r.server.sim.relative_alt() - 10.0).abs() < 1.0,
        "alt {}",
        r.server.sim.relative_alt()
    );
    assert_eq!(
        r.command(
            MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_DENIED
    );
    // SET_POSITION_TARGET_LOCAL_NED, position only
    let tm = PositionTargetTypemask::from_bits_truncate(3576);
    r.send(MavMessage::SET_POSITION_TARGET_LOCAL_NED(
        SET_POSITION_TARGET_LOCAL_NED_DATA {
            x: 10.0,
            y: -5.0,
            z: -10.0,
            type_mask: tm,
            target_system: 1,
            target_component: 1,
            coordinate_frame: MavFrame::MAV_FRAME_LOCAL_NED,
            ..Default::default()
        },
    ));
    r.run(12.0);
    let l = r.server.sim.est.local_ned();
    assert!((l - V3::new(10.0, -5.0, -10.0)).norm() < 1.5, "{l:?}");
    // velocity in body frame
    let vel_mask = PositionTargetTypemask::from_bits_truncate(0b0000_1111_1100_0111);
    r.send(MavMessage::SET_POSITION_TARGET_LOCAL_NED(
        SET_POSITION_TARGET_LOCAL_NED_DATA {
            vx: 2.0,
            type_mask: vel_mask,
            target_system: 1,
            coordinate_frame: MavFrame::MAV_FRAME_BODY_NED,
            ..Default::default()
        },
    ));
    r.run(2.0);
    assert!(r.server.sim.truth.vel.xy().norm() > 1.0);
    // global reposition via COMMAND_INT
    let h = r.server.sim.config.home;
    let tgt = h.offset(&V3::new(-10.0, 10.0, 0.0));
    r.send(MavMessage::COMMAND_INT(COMMAND_INT_DATA {
        command: MavCmd::MAV_CMD_DO_REPOSITION,
        x: tgt.lat_e7(),
        y: tgt.lon_e7(),
        z: 8.0,
        frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        target_system: 1,
        target_component: 1,
        param1: -1.0,
        ..Default::default()
    }));
    r.run(12.0);
    let p = r.server.sim.truth.pos;
    assert!(
        (p.xy() - V3::new(-10.0, 10.0, 0.0).xy()).norm() < 2.0,
        "{p:?}"
    );
    assert!((r.server.sim.relative_alt() - 8.0).abs() < 1.0);
    // SET_MODE message to Loiter, then RC override pitch forward moves north
    r.send(MavMessage::SET_MODE(SET_MODE_DATA {
        custom_mode: 5,
        target_system: 1,
        base_mode: MavModeFlag::empty(),
    }));
    r.run(0.1);
    assert_eq!(r.server.sim.ap.mode, Mode::Loiter);
    let n0 = r.server.sim.truth.pos.x;
    for _ in 0..30 {
        r.send(MavMessage::RC_CHANNELS_OVERRIDE(
            RC_CHANNELS_OVERRIDE_DATA {
                chan1_raw: 1500,
                chan2_raw: 1200,
                chan3_raw: 1500,
                chan4_raw: 1500,
                target_system: 1,
                target_component: 1,
                ..Default::default()
            },
        ));
        r.run(0.1);
    }
    assert!(
        r.server.sim.truth.pos.x - n0 > 3.0,
        "moved {}",
        r.server.sim.truth.pos.x - n0
    );
    // RTL and land
    assert_eq!(
        r.command(MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, [0.0; 7]),
        MavResult::MAV_RESULT_ACCEPTED
    );
    for _ in 0..90 {
        r.run(1.0);
        if !r.server.sim.ap.armed {
            break;
        }
    }
    assert!(!r.server.sim.ap.armed);
    assert!(
        r.server.sim.truth.pos.xy().norm() < 3.0,
        "{:?}",
        r.server.sim.truth.pos
    );
}

/// The test acts as a GNSS-denied-aware GCS: it watches GPS_RAW_INT / EKF_STATUS_REPORT, detects the jam,
/// commands MAV_CMD_SET_EKF_SOURCE_SET 2 (ExtNav/VIO) and checks the position error stays bounded.
#[test]
fn gps_jam_detect_switch_to_vio_bounded_error() {
    let mut r = Rig::new(VehicleKind::Copter);
    r.takeoff(10.0);
    let local_target = r.server.sim.est.local_ned();
    let mut sc = builtin("gps-jam-mid-mission").unwrap();
    for e in &mut sc.events {
        e.at_s -= 38.0; // jam 2 s from now
    }
    r.server.control(SimControl::LoadScenario(sc));
    let jam_at = r.server.sim.t + 2.0;
    // simple detector: 3 consecutive GPS_RAW_INT without a 3D fix or with sats < 6
    let mut bad = 0;
    let mut detected_at = None;
    let mut source_msgs = Vec::new();
    while r.server.sim.t < jam_at + 10.0 {
        for m in r.run(0.1) {
            match m {
                MavMessage::GPS_RAW_INT(g) if detected_at.is_none() => {
                    if (g.fix_type as u8) < 3 || g.satellites_visible < 6 {
                        bad += 1;
                    } else {
                        bad = 0;
                    }
                    if bad >= 3 {
                        detected_at = Some(r.server.sim.t);
                    }
                }
                MavMessage::STATUSTEXT(s) => {
                    source_msgs.push(s.text.to_str().unwrap_or("").to_string())
                }
                _ => {}
            }
        }
        if detected_at.is_some() {
            break;
        }
    }
    let det = detected_at.expect("jam not detected");
    assert!(det - jam_at < 3.0, "detection latency {}", det - jam_at);
    assert_eq!(
        r.command(
            MavCmd::MAV_CMD_SET_EKF_SOURCE_SET,
            [2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        ),
        MavResult::MAV_RESULT_ACCEPTED
    );
    let logged = std::mem::take(&mut r.log);
    for m in logged.into_iter().chain(r.run(1.0)) {
        if let MavMessage::STATUSTEXT(s) = m {
            source_msgs.push(s.text.to_str().unwrap_or("").to_string());
        }
    }
    assert!(
        source_msgs.iter().any(|t| t.contains("source set 2")),
        "{source_msgs:?}"
    );
    assert_eq!(r.server.sim.est.active_set, 2);
    // hold for 60 s under jamming
    let mut max_err: f64 = 0.0;
    for _ in 0..60 {
        r.run(1.0);
        let origin_off = r
            .server
            .sim
            .config
            .home
            .ned_to(&r.server.sim.est.origin.unwrap());
        let err = (r.server.sim.truth.pos - (local_target + origin_off))
            .xy()
            .norm();
        max_err = max_err.max(err);
    }
    assert!(
        r.server.sim.ap.armed && r.server.sim.ap.mode == Mode::Guided,
        "mode {:?}",
        r.server.sim.ap.mode
    );
    assert!(max_err < 3.0, "max position error {max_err}");
    let ekf = r.server.build(Stream::EkfStatusReport).unwrap();
    if let MavMessage::EKF_STATUS_REPORT(e) = ekf {
        assert!(e.pos_horiz_variance < 0.5, "{}", e.pos_horiz_variance);
    }
}

/// Retrace (SmartRTL) brings the vehicle back along its breadcrumb trail to near the start, with GPS jammed
/// and VIO as the position source.
#[test]
fn retrace_returns_near_start_under_vio() {
    let mut r = Rig::new(VehicleKind::Copter);
    r.takeoff(10.0);
    let start = r.server.sim.truth.pos;
    for (n, e) in [(20.0, 0.0), (20.0, 20.0), (40.0, 20.0)] {
        r.send(MavMessage::SET_POSITION_TARGET_LOCAL_NED(
            SET_POSITION_TARGET_LOCAL_NED_DATA {
                x: n,
                y: e,
                z: -10.0,
                type_mask: PositionTargetTypemask::from_bits_truncate(3576),
                target_system: 1,
                coordinate_frame: MavFrame::MAV_FRAME_LOCAL_NED,
                ..Default::default()
            },
        ));
        r.run(12.0);
    }
    assert!(r.server.sim.ap.smart_rtl_path().len() > 5);
    r.server.control(SimControl::Event(
        crate::scenario::ScenarioEvent::GpsJamStart { strength: 1.0 },
    ));
    r.server.control(SimControl::SetSourceSet(2));
    assert_eq!(r.set_mode(Mode::SmartRtl), MavResult::MAV_RESULT_ACCEPTED);
    for _ in 0..120 {
        r.run(1.0);
        if !r.server.sim.ap.armed {
            break;
        }
    }
    let end = r.server.sim.truth.pos;
    assert!(
        (end - start).xy().norm() < 4.0,
        "ended {:?} from start",
        end - start
    );
    assert!(r.server.sim.truth.on_ground);
}

#[test]
fn rc_aux_switch_selects_source_set() {
    let mut r = Rig::new(VehicleKind::Copter);
    r.run(3.0);
    let ov = |c7: u16| {
        MavMessage::RC_CHANNELS_OVERRIDE(RC_CHANNELS_OVERRIDE_DATA {
            chan1_raw: 1500,
            chan2_raw: 1500,
            chan3_raw: 1000,
            chan4_raw: 1500,
            chan7_raw: c7,
            target_system: 1,
            ..Default::default()
        })
    };
    r.send(ov(1500));
    r.run(0.1);
    assert_eq!(r.server.sim.est.active_set, 2);
    r.send(ov(1900));
    r.run(0.1);
    assert_eq!(r.server.sim.est.active_set, 3);
    r.send(ov(1000));
    r.run(0.1);
    assert_eq!(r.server.sim.est.active_set, 1);
    // manual control maps to RC
    r.send(MavMessage::MANUAL_CONTROL(MANUAL_CONTROL_DATA {
        x: 1000,
        y: 0,
        z: 500,
        r: 0,
        target: 1,
        ..Default::default()
    }));
    r.run(0.05);
    assert_eq!(r.server.sim.ap.rc[1], 2000);
    // EKF origin
    let o = r.server.sim.config.home.offset(&V3::new(5.0, 5.0, 0.0));
    r.send(MavMessage::SET_GPS_GLOBAL_ORIGIN(
        SET_GPS_GLOBAL_ORIGIN_DATA {
            latitude: o.lat_e7(),
            longitude: o.lon_e7(),
            altitude: 584_000,
            target_system: 1,
            ..Default::default()
        },
    ));
    assert!(
        r.run(0.1)
            .iter()
            .any(|m| matches!(m, MavMessage::GPS_GLOBAL_ORIGIN(g) if g.latitude == o.lat_e7()))
    );
}

#[test]
fn plane_and_rover_fly_guided_over_mavlink() {
    for kind in [VehicleKind::Rover, VehicleKind::Plane] {
        let mut r = Rig::new(kind);
        r.heartbeat();
        r.run(3.0);
        let msgs = r.run(1.0);
        let hb = msgs
            .iter()
            .find_map(|m| {
                if let MavMessage::HEARTBEAT(h) = m {
                    Some(h.clone())
                } else {
                    None
                }
            })
            .unwrap();
        let expect = if kind == VehicleKind::Rover {
            MavType::MAV_TYPE_GROUND_ROVER
        } else {
            MavType::MAV_TYPE_FIXED_WING
        };
        assert_eq!(hb.mavtype, expect);
        let h = r.server.sim.config.home;
        if kind == VehicleKind::Rover {
            assert_eq!(r.set_mode(Mode::Guided), MavResult::MAV_RESULT_ACCEPTED);
            assert_eq!(
                r.command(
                    MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
                    [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
                ),
                MavResult::MAV_RESULT_ACCEPTED
            );
            let tgt = h.offset(&V3::new(20.0, 10.0, 0.0));
            r.send(MavMessage::SET_POSITION_TARGET_GLOBAL_INT(
                SET_POSITION_TARGET_GLOBAL_INT_DATA {
                    lat_int: tgt.lat_e7(),
                    lon_int: tgt.lon_e7(),
                    alt: 0.0,
                    type_mask: PositionTargetTypemask::from_bits_truncate(3576),
                    target_system: 1,
                    coordinate_frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                    ..Default::default()
                },
            ));
            r.run(25.0);
            let p = r.server.sim.truth.pos;
            assert!(
                (p.xy() - V3::new(20.0, 10.0, 0.0).xy()).norm() < 3.0,
                "rover at {p:?}"
            );
        } else {
            let a = h.offset(&V3::new(400.0, 0.0, 0.0));
            let mission = vec![
                wp(MavCmd::MAV_CMD_NAV_WAYPOINT, h.lat, h.lon, 0.0),
                wp(MavCmd::MAV_CMD_NAV_TAKEOFF, 0.0, 0.0, 40.0),
                wp(MavCmd::MAV_CMD_NAV_WAYPOINT, a.lat, a.lon, 60.0),
                wp(MavCmd::MAV_CMD_NAV_LOITER_UNLIM, h.lat, h.lon, 60.0),
            ];
            assert_eq!(
                upload(
                    &mut r,
                    MavMissionType::MAV_MISSION_TYPE_MISSION,
                    mission,
                    false
                ),
                MavMissionResult::MAV_MISSION_ACCEPTED
            );
            assert_eq!(r.set_mode(Mode::Auto), MavResult::MAV_RESULT_ACCEPTED);
            assert_eq!(
                r.command(
                    MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
                    [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
                ),
                MavResult::MAV_RESULT_ACCEPTED
            );
            let mut reached = Vec::new();
            for m in r.run(90.0) {
                if let MavMessage::MISSION_ITEM_REACHED(x) = m {
                    reached.push(x.seq);
                }
            }
            assert!(
                reached.contains(&2),
                "plane reached {reached:?}, pos {:?}",
                r.server.sim.truth.pos
            );
            assert!(r.server.sim.truth.height() > 30.0);
        }
    }
}

#[test]
fn realtime_thread_runs_and_stops() {
    let (a, b) = memory_pair();
    let rx = b.subscribe();
    let handle = SimServer::new(Sim::new(SimConfig::default()), Arc::new(a)).spawn();
    assert!(handle.control(SimControl::SetSpeedup(10.0)));
    let f = rx.recv_timeout(std::time::Duration::from_secs(3)).unwrap();
    assert_eq!(f.header.system_id, 1);
    std::thread::sleep(std::time::Duration::from_millis(300));
    let s = handle.snapshot();
    assert!(s.t > 0.0);
    assert!(handle.is_running());
    assert!(handle.control(SimControl::Pause(true)));
    handle.stop();
}
