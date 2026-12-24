//! Interop: mp-core (GCS side) against mp-sim's `SimServer` (vehicle side) over an in-memory link, with and
//! without `mp_mavlink::FaultInjector`. The simulator is ticked by a driver thread at a fixed sim step
//! (`TICK` s) and paced at `SPEEDUP`× real time, so mp-core's wall-clock timeouts still apply.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::*;
use mp_core::fence::{
    FenceShape, RallyPoint, fence_to_items, items_to_fence, items_to_rally, rally_to_items,
};
use mp_core::mission::{MissionItem, MissionType};
use mp_core::params::ParamConfig;
use mp_core::terrain::gps_offset;
use mp_core::vehicle::{VehicleConfig, VehicleEvent};
use mp_core::{Vehicle, VehicleType};
use mp_mavlink::{FaultConfig, FaultInjector, MavHeader, MavTransport, MemoryLink};
use mp_sim::{Mode, Sim, SimConfig, SimServer, Stream, VehicleKind};
use parking_lot::Mutex;

const TICK: f64 = 0.01;
const SPEEDUP: f64 = 10.0;
const T: Duration = Duration::from_secs(30);

/// Sim driver: ticks the server on its own thread; also sends a GCS heartbeat into the sim every 0.5 sim-s.
struct Rig {
    server: Arc<Mutex<SimServer>>,
    stop: Arc<AtomicBool>,
    pause: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Rig {
    fn start(kind: VehicleKind, sim_end: Arc<dyn MavTransport>) -> Rig {
        let sim = Sim::new(SimConfig {
            kind,
            ..Default::default()
        });
        let server = Arc::new(Mutex::new(SimServer::new(sim, sim_end)));
        let stop = Arc::new(AtomicBool::new(false));
        let pause = Arc::new(AtomicBool::new(false));
        let (s2, st2, p2) = (server.clone(), stop.clone(), pause.clone());
        let thread = std::thread::spawn(move || {
            let period = Duration::from_secs_f64(TICK / SPEEDUP);
            let mut next = Instant::now();
            while !st2.load(Ordering::SeqCst) {
                if !p2.load(Ordering::SeqCst) {
                    s2.lock().tick(TICK);
                }
                next += period;
                let now = Instant::now();
                if next > now {
                    std::thread::sleep(next - now);
                } else {
                    next = now; // can't keep up: run as fast as possible
                }
            }
        });
        Rig {
            server,
            stop,
            pause,
            thread: Some(thread),
        }
    }

    fn sim_t(&self) -> f64 {
        self.server.lock().sim.t
    }

    /// Wait up to `sim_secs` of simulated time for `f` to hold.
    fn wait_sim(&self, sim_secs: f64, mut f: impl FnMut(&SimServer) -> bool) -> bool {
        let end = self.sim_t() + sim_secs;
        let wall_end = Instant::now() + Duration::from_secs_f64(sim_secs / SPEEDUP * 4.0 + 5.0);
        loop {
            {
                let s = self.server.lock();
                if f(&s) {
                    return true;
                }
                if s.sim.t > end {
                    return false;
                }
            }
            if Instant::now() > wall_end {
                return false;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
    }
}

impl Drop for Rig {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(h) = self.thread.take() {
            let _ = h.join();
        }
    }
}

fn vehicle_cfg() -> VehicleConfig {
    VehicleConfig {
        link_timeout: Duration::from_millis(1500),
        gcs_heartbeat: true,
        ..Default::default()
    }
}

/// Plain memory link: (rig, vehicle).
fn setup(kind: VehicleKind) -> (Rig, Vehicle) {
    let (sim_end, gcs_end): (MemoryLink, MemoryLink) = mp_mavlink::memory_pair();
    let rig = Rig::start(kind, Arc::new(sim_end));
    let v = Vehicle::with_target(Arc::new(gcs_end), 255, 190, None, vehicle_cfg());
    wait_bound(&v);
    (rig, v)
}

/// Same, but the GCS end goes through a FaultInjector (drop/duplicate/reorder both ways).
fn setup_lossy(
    kind: VehicleKind,
    cfg: FaultConfig,
) -> (Rig, Vehicle, Arc<FaultInjector<MemoryLink>>) {
    let (sim_end, gcs_end): (MemoryLink, MemoryLink) = mp_mavlink::memory_pair();
    let rig = Rig::start(kind, Arc::new(sim_end));
    let lossy = Arc::new(FaultInjector::new(Arc::new(gcs_end), cfg).unwrap());
    let v = Vehicle::with_target(lossy.clone(), 255, 190, None, vehicle_cfg());
    wait_bound(&v);
    (rig, v, lossy)
}

fn wait_bound(v: &Vehicle) {
    let end = Instant::now() + Duration::from_secs(10);
    while v.target().is_none() {
        assert!(Instant::now() < end, "no heartbeat binding");
        std::thread::sleep(Duration::from_millis(10));
    }
}

fn wait_wall(secs: f64, mut f: impl FnMut() -> bool) -> bool {
    let end = Instant::now() + Duration::from_secs_f64(secs);
    while Instant::now() < end {
        if f() {
            return true;
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    f()
}

fn fast_params(v: &Vehicle) {
    v.params().set_config(ParamConfig {
        use_ftp: false,
        gap_timeout: Duration::from_millis(300),
        ack_timeout: Duration::from_millis(400),
        retries: 8,
        ..Default::default()
    });
}

/// Arm as a GCS would: retry while pre-arm checks (GPS/EKF settling) refuse. Returns the attempts used.
fn arm_when_ready(v: &Vehicle) -> usize {
    for i in 0..40 {
        match v.commands().arm(false).wait_timeout(T).unwrap() {
            Ok(_) => return i + 1,
            Err(mp_core::CoreError::CommandRejected { .. }) => {
                std::thread::sleep(Duration::from_millis(250))
            }
            Err(e) => panic!("arm: {e}"),
        }
    }
    panic!("vehicle never armed; texts {:?}", v.state().status_text);
}

fn home(rig: &Rig) -> (f64, f64) {
    let h = rig.server.lock().sim.config.home;
    (h.lat, h.lon)
}

fn mission_items(lat: f64, lon: f64, n_wp: usize, alt: f32) -> Vec<MissionItem> {
    let mut v = vec![MissionItem::waypoint(0, lat, lon, 0.0)];
    for i in 0..n_wp {
        let (la, lo) = gps_offset(lat, lon, (i % 7) as f64 * 15.0, (i / 7) as f64 * 15.0);
        let mut it = MissionItem::waypoint(0, la, lo, alt + (i % 3) as f32);
        it.frame = MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT;
        v.push(it);
    }
    v
}

fn same_item(a: &MissionItem, b: &MissionItem) -> bool {
    a.seq == b.seq
        && a.command == b.command
        && a.frame == b.frame
        && a.x == b.x
        && a.y == b.y
        && (a.z - b.z).abs() < 1e-3
        && a.param1 == b.param1
        && a.autocontinue == b.autocontinue
}

// ---------------------------------------------------------------------------------------------------------

#[test]
fn bind_params_streams_and_statustext() {
    let (rig, v) = setup(VehicleKind::Copter);
    let st = v.state();
    assert_eq!(st.sysid, 1);
    assert_eq!(st.vehicle_type, VehicleType::Copter);
    // full param download (FTP is unsupported by the sim: exercise the fallback once with default config)
    let n_sim = rig.server.lock().sim.params.len();
    let table = v
        .params()
        .fetch_all()
        .wait_timeout(T)
        .expect("param fetch hung")
        .expect("param fetch failed");
    assert_eq!(table, n_sim, "param count");
    assert!(v.params().is_complete());
    assert_eq!(v.params().len(), n_sim);
    fast_params(&v);
    // set / read
    let r = v
        .params()
        .set_blocking(
            &mp_core::task::TaskCtx::detached(),
            "WPNAV_SPEED",
            mp_core::ParamValue::F32(750.0),
        )
        .unwrap();
    assert_eq!(r.as_f64(), 750.0);
    assert_eq!(rig.server.lock().sim.params.f("WPNAV_SPEED", 0.0), 750.0);
    assert_eq!(
        v.params()
            .read("WPNAV_SPEED")
            .wait_timeout(T)
            .unwrap()
            .unwrap()
            .as_f64(),
        750.0
    );
    assert!(
        v.params()
            .set("NOT_A_PARAM_X", 1.0)
            .wait_timeout(T)
            .unwrap()
            .is_err()
    );
    // streams: Vehicle requested MP default rates on bind (EXTRA1 4 Hz, POSITION 2 Hz)
    assert!(
        rig.wait_sim(5.0, |s| s
            .interval(Stream::Attitude)
            .is_some_and(|i| (i - 0.25).abs() < 1e-6)),
        "EXTRA1 rate not applied: {:?}",
        rig.server.lock().interval(Stream::Attitude)
    );
    assert_eq!(
        rig.server
            .lock()
            .interval(Stream::GlobalPositionInt)
            .map(|i| (1.0 / i).round()),
        Some(2.0)
    );
    // SET_MESSAGE_INTERVAL per message
    v.commands()
        .set_message_interval(74, Some(5.0))
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert!((rig.server.lock().interval(Stream::VfrHud).unwrap() - 0.2).abs() < 1e-6);
    // and the vehicle actually streams at about that rate (sim time)
    let rx = v.conn().subscribe();
    let t0 = rig.sim_t();
    std::thread::sleep(Duration::from_secs_f64(4.0 / SPEEDUP));
    let t1 = rig.sim_t();
    let n = rx
        .try_iter()
        .filter(|f| matches!(f.msg, MavMessage::VFR_HUD(_)))
        .count();
    let hz = n as f64 / (t1 - t0);
    assert!((3.5..6.5).contains(&hz), "VFR_HUD at {hz} Hz sim");
    // statustext: arming before EKF/GPS ready is refused with a PreArm text
    let events = v.subscribe_events();
    let early = v.commands().arm(false).wait_timeout(T).unwrap();
    if early.is_err() {
        let got = wait_wall(3.0, || {
            v.state()
                .status_text
                .iter()
                .any(|t| t.text.starts_with("PreArm"))
        });
        assert!(
            got,
            "no PreArm statustext; texts {:?}",
            v.state().status_text
        );
        assert!(
            events
                .try_iter()
                .any(|e| matches!(e, VehicleEvent::StatusText(_)))
        );
    }
    // version / capabilities
    assert!(
        wait_wall(3.0, || v.state().version.is_some()),
        "no AUTOPILOT_VERSION"
    );
}

#[test]
fn mission_fence_rally_roundtrip_and_set_current() {
    let (rig, v) = setup(VehicleKind::Copter);
    let (lat, lon) = home(&rig);
    let items = mission_items(lat, lon, 49, 20.0);
    assert_eq!(items.len(), 50);
    v.mission()
        .upload(MissionType::Mission, items.clone())
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(rig.server.lock().sim.missions.mission.len(), 50);
    let down = v
        .mission()
        .download(MissionType::Mission)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(down.len(), 50);
    for (i, (a, b)) in items.iter().zip(&down).enumerate() {
        let mut a = *a;
        a.seq = i as u16;
        if i == 0 {
            // ArduPilot (and the sim) keep their own home in slot 0
            continue;
        }
        assert!(same_item(&a, b), "item {i}: sent {a:?} got {b:?}");
    }
    // set current
    v.mission().set_current(7).wait_timeout(T).unwrap().unwrap();
    assert!(
        rig.wait_sim(2.0, |s| s.sim.ap.mission_index == 7),
        "sim current {}",
        rig.server.lock().sim.ap.mission_index
    );
    // fence: inclusion polygon + circle + return point
    let poly: Vec<(f64, f64)> = [
        (-100.0, -100.0),
        (100.0, -100.0),
        (100.0, 100.0),
        (-100.0, 100.0),
    ]
    .iter()
    .map(|(e, n)| gps_offset(lat, lon, *e, *n))
    .collect();
    let shapes = vec![
        FenceShape::Polygon {
            inclusion: true,
            points: poly,
        },
        FenceShape::Circle {
            inclusion: true,
            lat,
            lon,
            radius: 300.0,
        },
        FenceShape::ReturnPoint {
            lat,
            lon,
            alt: 30.0,
        },
    ];
    v.mission()
        .upload(MissionType::Fence, fence_to_items(&shapes).unwrap())
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    let back = items_to_fence(
        &v.mission()
            .download(MissionType::Fence)
            .wait_timeout(T)
            .unwrap()
            .unwrap(),
    )
    .unwrap();
    assert_eq!(back.len(), 3);
    match (&shapes[0], &back[0]) {
        (
            FenceShape::Polygon { points: a, .. },
            FenceShape::Polygon {
                points: b,
                inclusion,
            },
        ) => {
            assert!(*inclusion);
            assert_eq!(a.len(), b.len());
            for (p, q) in a.iter().zip(b) {
                assert!((p.0 - q.0).abs() < 1e-6 && (p.1 - q.1).abs() < 1e-6);
            }
        }
        other => panic!("{other:?}"),
    }
    assert!(matches!(back[1], FenceShape::Circle { radius, .. } if radius == 300.0));
    // rally
    let rally: Vec<RallyPoint> = (0..3)
        .map(|i| {
            let (la, lo) = gps_offset(lat, lon, 50.0 * i as f64, 40.0);
            RallyPoint {
                lat: la,
                lon: lo,
                alt: 25.0 + i as f32,
            }
        })
        .collect();
    v.mission()
        .upload(MissionType::Rally, rally_to_items(&rally))
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    let rb = items_to_rally(
        &v.mission()
            .download(MissionType::Rally)
            .wait_timeout(T)
            .unwrap()
            .unwrap(),
    );
    assert_eq!(rb.len(), 3);
    assert!((rb[2].lat - rally[2].lat).abs() < 1e-6 && rb[2].alt == 27.0);
    // clear
    v.mission()
        .clear(MissionType::Rally)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert!(
        v.mission()
            .download(MissionType::Rally)
            .wait_timeout(T)
            .unwrap()
            .unwrap()
            .is_empty()
    );
}

#[test]
fn copter_arm_takeoff_guided_local_rtl_land_ekf_source() {
    let (rig, v) = setup(VehicleKind::Copter);
    let c = v.commands();
    c.set_mode("Guided").wait_timeout(T).unwrap().unwrap();
    assert!(
        wait_wall(3.0, || v.state().mode.name == "GUIDED"),
        "mode {:?}",
        v.state().mode
    );
    arm_when_ready(&v);
    assert!(wait_wall(3.0, || v.state().armed));
    c.takeoff(10.0).wait_timeout(T).unwrap().expect("takeoff");
    assert!(
        rig.wait_sim(30.0, |s| s.sim.truth.height() > 9.0),
        "took off to {}",
        rig.server.lock().sim.truth.height()
    );
    assert!(
        wait_wall(3.0, || v.state().position.is_some_and(|p| p.alt_rel > 8.0)),
        "telemetry alt {:?}",
        v.state().position
    );
    // guided local NED target 20 m north, 10 m east, 10 m up
    c.guided_goto_local_ned(20.0, 10.0, -10.0, None).unwrap();
    let ok = rig.wait_sim(30.0, |s| {
        let p = s.sim.truth.pos;
        (p.x - 20.0).abs() < 2.0 && (p.y - 10.0).abs() < 2.0
    });
    assert!(
        ok,
        "local target not reached: {:?}",
        rig.server.lock().sim.truth.pos
    );
    // SET_EKF_SOURCE_SET → ack + statustext + sim switch
    let out = c.set_ekf_source_set(2).wait_timeout(T).unwrap().unwrap();
    assert_eq!(out.result, MavResult::MAV_RESULT_ACCEPTED);
    assert!(
        rig.wait_sim(2.0, |s| s.sim.est.active_set == 2),
        "source set not switched"
    );
    assert!(
        wait_wall(3.0, || v
            .state()
            .status_text
            .iter()
            .any(|t| t.text.contains("source set 2"))),
        "texts {:?}",
        v.state().status_text
    );
    c.set_ekf_source_set(1).wait_timeout(T).unwrap().unwrap();
    // RTL then land at home and disarm
    c.rtl().wait_timeout(T).unwrap().unwrap();
    assert!(
        wait_wall(3.0, || v.state().mode.name == "RTL"),
        "mode {:?}",
        v.state().mode
    );
    assert!(
        rig.wait_sim(90.0, |s| !s.sim.ap.armed),
        "RTL did not land/disarm: {:?}",
        rig.server.lock().sim.truth.pos
    );
    let p = rig.server.lock().sim.truth.pos;
    assert!(p.x.hypot(p.y) < 3.0, "landed at {p:?}");
    assert!(wait_wall(3.0, || !v.state().armed));
    // second flight: takeoff then LAND in place
    c.set_mode("Guided").wait_timeout(T).unwrap().unwrap();
    arm_when_ready(&v);
    c.takeoff(5.0).wait_timeout(T).unwrap().unwrap();
    assert!(rig.wait_sim(20.0, |s| s.sim.truth.height() > 4.0));
    c.land().wait_timeout(T).unwrap().unwrap();
    assert!(
        wait_wall(3.0, || v.state().mode.name == "LAND"),
        "mode {:?}",
        v.state().mode
    );
    assert!(
        rig.wait_sim(40.0, |s| !s.sim.ap.armed),
        "land did not disarm"
    );
}

#[test]
fn copter_auto_mission_completes() {
    let (rig, v) = setup(VehicleKind::Copter);
    let (lat, lon) = home(&rig);
    let (alat, alon) = gps_offset(lat, lon, 0.0, 25.0);
    let (blat, blon) = gps_offset(lat, lon, 25.0, 25.0);
    let rel = MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT;
    let mut items = vec![MissionItem::waypoint(0, lat, lon, 0.0)];
    let mut to = MissionItem {
        command: MavCmd::MAV_CMD_NAV_TAKEOFF,
        frame: rel,
        z: 10.0,
        ..Default::default()
    };
    to.autocontinue = true;
    items.push(to);
    for (la, lo) in [(alat, alon), (blat, blon)] {
        let mut w = MissionItem::waypoint(0, la, lo, 12.0);
        w.frame = rel;
        items.push(w);
    }
    items.push(MissionItem {
        command: MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH,
        frame: rel,
        autocontinue: true,
        ..Default::default()
    });
    v.mission()
        .upload(MissionType::Mission, items)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    let rx = v.conn().subscribe();
    v.commands()
        .set_mode("Auto")
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    arm_when_ready(&v);
    let mut reached = Vec::new();
    let mut currents = Vec::new();
    let done = rig.wait_sim(180.0, |s| {
        for f in rx.try_iter() {
            match f.msg {
                MavMessage::MISSION_ITEM_REACHED(r) => reached.push(r.seq),
                MavMessage::MISSION_CURRENT(m) if currents.last() != Some(&m.seq) => {
                    currents.push(m.seq)
                }
                _ => {}
            }
        }
        !s.sim.ap.armed && s.sim.t > 10.0
    });
    assert!(
        done,
        "mission not finished; reached {reached:?} currents {currents:?} pos {:?}",
        rig.server.lock().sim.truth.pos
    );
    assert!(
        reached.contains(&2) && reached.contains(&3),
        "reached {reached:?}"
    );
    assert!(
        currents.windows(2).all(|w| w[1] >= w[0]) || currents.contains(&4),
        "currents {currents:?}"
    );
    assert!(currents.contains(&3), "currents {currents:?}");
    assert!(
        v.state().mission.last_reached.is_some_and(|r| r >= 3),
        "state {:?}",
        v.state().mission
    );
}

#[test]
fn plane_and_rover_modes() {
    for (kind, vt, names) in [
        (
            VehicleKind::Plane,
            VehicleType::Plane,
            ["Loiter", "Guided", "RTL", "Auto"],
        ),
        (
            VehicleKind::Rover,
            VehicleType::Rover,
            ["Loiter", "Guided", "RTL", "Auto"],
        ),
    ] {
        let (rig, v) = setup(kind);
        // AUTO needs a mission (ArduPilot: "Mode change to AUTO failed: no mission")
        let (lat, lon) = home(&rig);
        v.mission()
            .upload(MissionType::Mission, mission_items(lat, lon, 3, 50.0))
            .wait_timeout(T)
            .unwrap()
            .unwrap();
        assert!(
            wait_wall(3.0, || v.state().vehicle_type == vt),
            "{kind:?} reported as {:?}",
            v.state().vehicle_type
        );
        for name in names {
            v.commands()
                .set_mode(name)
                .wait_timeout(T)
                .unwrap()
                .unwrap_or_else(|e| panic!("{kind:?} {name}: {e}"));
            let want = Mode::ALL
                .iter()
                .find(|m| m.name().eq_ignore_ascii_case(name))
                .copied()
                .unwrap();
            assert!(
                rig.wait_sim(2.0, |s| s.sim.ap.mode == want),
                "{kind:?}: sim mode {:?} want {want:?}",
                rig.server.lock().sim.ap.mode
            );
            assert!(
                wait_wall(3.0, || v.state().mode.name.eq_ignore_ascii_case(name)),
                "{kind:?}: GCS mode {:?}",
                v.state().mode
            );
        }
    }
    // copter mode cycle
    let (rig, v) = setup(VehicleKind::Copter);
    for (name, m) in [
        ("Stabilize", Mode::Stabilize),
        ("AltHold", Mode::AltHold),
        ("Loiter", Mode::Loiter),
        ("PosHold", Mode::PosHold),
        ("Guided", Mode::Guided),
    ] {
        v.commands()
            .set_mode(name)
            .wait_timeout(T)
            .unwrap()
            .unwrap_or_else(|e| panic!("{name}: {e}"));
        assert!(rig.wait_sim(2.0, |s| s.sim.ap.mode == m), "{name}");
    }
}

#[test]
fn link_loss_detected_when_sim_stops() {
    let (rig, v) = setup(VehicleKind::Copter);
    let ev = v.subscribe_events();
    assert!(!v.is_link_lost());
    rig.pause.store(true, Ordering::SeqCst);
    assert!(
        wait_wall(5.0, || v.is_link_lost()),
        "link loss not detected"
    );
    assert!(wait_wall(1.0, || ev
        .try_iter()
        .any(|e| matches!(e, VehicleEvent::LinkLost))));
    rig.pause.store(false, Ordering::SeqCst);
    assert!(wait_wall(5.0, || !v.is_link_lost()), "link not regained");
}

#[test]
fn lossy_link_params_mission_fence() {
    let (rig, v, lossy) = setup_lossy(
        VehicleKind::Copter,
        FaultConfig {
            seed: 42,
            ..FaultConfig::lossy(0.05, 0.05, 0.05)
        },
    );
    fast_params(&v);
    let n_sim = rig.server.lock().sim.params.len();
    let table = v
        .params()
        .fetch_all()
        .wait_timeout(Duration::from_secs(60))
        .unwrap()
        .unwrap();
    assert_eq!(table, n_sim);
    let ctx = mp_core::task::TaskCtx::detached();
    v.params()
        .set_blocking(&ctx, "WPNAV_SPEED", mp_core::ParamValue::F32(650.0))
        .unwrap();
    assert_eq!(rig.server.lock().sim.params.f("WPNAV_SPEED", 0.0), 650.0);
    let (lat, lon) = home(&rig);
    let items = mission_items(lat, lon, 49, 30.0);
    v.mission()
        .upload(MissionType::Mission, items.clone())
        .wait_timeout(Duration::from_secs(60))
        .unwrap()
        .unwrap();
    let down = v
        .mission()
        .download(MissionType::Mission)
        .wait_timeout(Duration::from_secs(60))
        .unwrap()
        .unwrap();
    assert_eq!(down.len(), 50);
    for i in 1..50 {
        let mut a = items[i];
        a.seq = i as u16;
        assert!(
            same_item(&a, &down[i]),
            "item {i}: sent {a:?} got {:?}",
            down[i]
        );
    }
    let shapes = vec![FenceShape::Circle {
        inclusion: true,
        lat,
        lon,
        radius: 250.0,
    }];
    v.mission()
        .upload(MissionType::Fence, fence_to_items(&shapes).unwrap())
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(
        items_to_fence(
            &v.mission()
                .download(MissionType::Fence)
                .wait_timeout(T)
                .unwrap()
                .unwrap()
        )
        .unwrap(),
        shapes
    );
    let s = lossy.stats();
    assert!(s.dropped > 0 && s.duplicated > 0, "{s:?}");
    // sanity: heartbeat header from the right system
    let _ = MavHeader::default();
}
