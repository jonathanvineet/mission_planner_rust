//! Antenna tracker: pan/tilt geometry, servo PWM mapping, Pololu Maestro output, and MAVLink tracker mode
//! (forward the vehicle's `GLOBAL_POSITION_INT` to an ArduPilot AntennaTracker).

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use crossbeam_channel::Receiver;
use mavlink::dialects::ardupilotmega::{GLOBAL_POSITION_INT_DATA, MavMessage};
use mp_mavlink::{Frame, MavHeader, MavMsg, MavTransport};

use crate::geo::{GeoPoint, bearing_deg, distance_m, wrap_180};

/// Look angles from the tracker to the vehicle.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PanTilt {
    /// True bearing, degrees [0, 360).
    pub bearing_deg: f64,
    /// Elevation above the horizon, degrees [-90, 90].
    pub elevation_deg: f64,
    pub ground_distance_m: f64,
    pub slant_distance_m: f64,
}

/// Bearing/elevation/distance from `tracker` to `vehicle` (both AMSL).
pub fn pan_tilt(tracker: GeoPoint, vehicle: GeoPoint) -> PanTilt {
    let ground = distance_m(tracker, vehicle);
    let dalt = vehicle.alt - tracker.alt;
    PanTilt {
        bearing_deg: bearing_deg(tracker, vehicle),
        elevation_deg: dalt.atan2(ground).to_degrees(),
        ground_distance_m: ground,
        slant_distance_m: ground.hypot(dalt),
    }
}

/// One servo axis: the angle range the servo covers and the PWM at its ends.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ServoAxis {
    pub angle_min_deg: f64,
    pub angle_max_deg: f64,
    pub pwm_min: u16,
    pub pwm_max: u16,
    /// Mechanical offset added to the commanded angle.
    pub trim_deg: f64,
    pub reverse: bool,
}

impl ServoAxis {
    /// Map an angle to PWM, clamped into the range.
    pub fn angle_to_pwm(&self, angle_deg: f64) -> u16 {
        let span = self.angle_max_deg - self.angle_min_deg;
        if !angle_deg.is_finite() || span.abs() < 1e-9 {
            return ((u32::from(self.pwm_min) + u32::from(self.pwm_max)) / 2) as u16;
        }
        let mut f = ((angle_deg + self.trim_deg - self.angle_min_deg) / span).clamp(0.0, 1.0);
        if self.reverse {
            f = 1.0 - f;
        }
        let lo = f64::from(self.pwm_min);
        let hi = f64::from(self.pwm_max);
        (lo + f * (hi - lo)).round().clamp(lo.min(hi), lo.max(hi)) as u16
    }

    /// Inverse of [`angle_to_pwm`](Self::angle_to_pwm) (for showing servo feedback).
    pub fn pwm_to_angle(&self, pwm: u16) -> f64 {
        let span = f64::from(self.pwm_max) - f64::from(self.pwm_min);
        if span.abs() < 1e-9 {
            return self.angle_min_deg;
        }
        let mut f = ((f64::from(pwm) - f64::from(self.pwm_min)) / span).clamp(0.0, 1.0);
        if self.reverse {
            f = 1.0 - f;
        }
        self.angle_min_deg + f * (self.angle_max_deg - self.angle_min_deg) - self.trim_deg
    }
}

/// Tracker setup.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TrackerConfig {
    pub home: GeoPoint,
    /// True bearing the pan servo's 0° points at.
    pub heading_deg: f64,
    pub pan: ServoAxis,
    pub tilt: ServoAxis,
}

impl Default for TrackerConfig {
    fn default() -> Self {
        Self {
            home: GeoPoint::default(),
            heading_deg: 0.0,
            pan: ServoAxis {
                angle_min_deg: -180.0,
                angle_max_deg: 180.0,
                pwm_min: 1000,
                pwm_max: 2000,
                trim_deg: 0.0,
                reverse: false,
            },
            tilt: ServoAxis {
                angle_min_deg: -10.0,
                angle_max_deg: 90.0,
                pwm_min: 1000,
                pwm_max: 2000,
                trim_deg: 0.0,
                reverse: false,
            },
        }
    }
}

/// Computed tracker command.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TrackerOutput {
    pub look: PanTilt,
    /// Pan relative to the tracker heading, (-180, 180].
    pub pan_deg: f64,
    pub tilt_deg: f64,
    pub pan_pwm: u16,
    pub tilt_pwm: u16,
}

impl TrackerConfig {
    pub fn compute(&self, vehicle: GeoPoint) -> TrackerOutput {
        let look = pan_tilt(self.home, vehicle);
        let pan_deg = wrap_180(look.bearing_deg - self.heading_deg);
        let tilt_deg = look.elevation_deg;
        TrackerOutput {
            look,
            pan_deg,
            tilt_deg,
            pan_pwm: self.pan.angle_to_pwm(pan_deg),
            tilt_pwm: self.tilt.angle_to_pwm(tilt_deg),
        }
    }
}

/// Pololu Maestro compact-protocol "set target" (target in quarter-microseconds).
pub fn maestro_set_target(channel: u8, pwm_us: u16) -> [u8; 4] {
    let q = u32::from(pwm_us) * 4;
    [
        0x84,
        channel & 0x7f,
        (q & 0x7f) as u8,
        ((q >> 7) & 0x7f) as u8,
    ]
}

/// GLOBAL_POSITION_INT for a vehicle position (alt AMSL m, relative alt m, NED velocity m/s, heading deg).
pub fn position_msg(
    time_boot_ms: u32,
    pos: GeoPoint,
    relative_alt_m: f64,
    vel_ned: [f64; 3],
    heading_deg: f64,
) -> MavMsg {
    let cm = |v: f64| {
        (v * 100.0)
            .round()
            .clamp(f64::from(i16::MIN), f64::from(i16::MAX)) as i16
    };
    MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
        time_boot_ms,
        lat: (pos.lat * 1e7).round() as i32,
        lon: (pos.lon * 1e7).round() as i32,
        alt: (pos.alt * 1000.0).round() as i32,
        relative_alt: (relative_alt_m * 1000.0).round() as i32,
        vx: cm(vel_ned[0]),
        vy: cm(vel_ned[1]),
        vz: cm(vel_ned[2]),
        hdg: if heading_deg.is_finite() {
            (crate::geo::wrap_360(heading_deg) * 100.0).round() as u16
        } else {
            u16::MAX
        },
    })
}

/// Vehicle position from a GLOBAL_POSITION_INT.
pub fn position_from_msg(d: &GLOBAL_POSITION_INT_DATA) -> GeoPoint {
    GeoPoint {
        lat: f64::from(d.lat) / 1e7,
        lon: f64::from(d.lon) / 1e7,
        alt: f64::from(d.alt) / 1000.0,
    }
}

/// Background forwarder for MAVLink tracker mode: re-sends every `GLOBAL_POSITION_INT` of `vehicle_sysid`
/// arriving on `vehicle_rx` to the tracker link, at most once per `min_interval`.
pub struct TrackerForwarder {
    stop: Arc<AtomicBool>,
    forwarded: Arc<std::sync::atomic::AtomicU64>,
    handle: Option<JoinHandle<()>>,
}

impl TrackerForwarder {
    pub fn spawn(
        vehicle_rx: Receiver<Frame>,
        tracker: Arc<dyn MavTransport>,
        header: MavHeader,
        vehicle_sysid: u8,
        min_interval: Duration,
    ) -> TrackerForwarder {
        let stop = Arc::new(AtomicBool::new(false));
        let forwarded = Arc::new(std::sync::atomic::AtomicU64::new(0));
        let (s2, f2) = (stop.clone(), forwarded.clone());
        let handle = std::thread::Builder::new()
            .name("mp-hw-tracker".into())
            .spawn(move || {
                let mut last: Option<Instant> = None;
                while !s2.load(Ordering::Relaxed) {
                    let f = match vehicle_rx.recv_timeout(Duration::from_millis(50)) {
                        Ok(f) => f,
                        Err(crossbeam_channel::RecvTimeoutError::Timeout) => continue,
                        Err(crossbeam_channel::RecvTimeoutError::Disconnected) => break,
                    };
                    if f.header.system_id != u32::from(vehicle_sysid) {
                        continue;
                    }
                    if let MavMessage::GLOBAL_POSITION_INT(_) = &f.msg {
                        if last.is_some_and(|t| t.elapsed() < min_interval) {
                            continue;
                        }
                        if tracker.send(header, &f.msg).is_ok() {
                            f2.fetch_add(1, Ordering::Relaxed);
                            last = Some(Instant::now());
                        }
                    }
                }
            })
            .ok();
        TrackerForwarder {
            stop,
            forwarded,
            handle,
        }
    }

    /// Messages forwarded so far.
    pub fn forwarded(&self) -> u64 {
        self.forwarded.load(Ordering::Relaxed)
    }

    /// Whether the worker thread started.
    pub fn is_running(&self) -> bool {
        self.handle.as_ref().is_some_and(|h| !h.is_finished())
    }

    pub fn stop(mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

impl Drop for TrackerForwarder {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pan_tilt_geometry() {
        let t = GeoPoint::new(-35.0, 149.0, 600.0);
        let v = GeoPoint::new(-35.0 + 0.009, 149.0, 700.0); // ~1 km north, 100 m up
        let pt = pan_tilt(t, v);
        assert!(pt.bearing_deg < 0.01 || pt.bearing_deg > 359.99);
        assert!((pt.ground_distance_m - 1000.0).abs() < 5.0);
        assert!((pt.elevation_deg - (100.0f64 / 1000.0).atan().to_degrees()).abs() < 0.1);
        assert!(pt.slant_distance_m > pt.ground_distance_m);
        let above = pan_tilt(t, GeoPoint::new(-35.0, 149.0, 700.0));
        assert!((above.elevation_deg - 90.0).abs() < 1e-6);
    }

    #[test]
    fn servo_mapping() {
        let a = ServoAxis {
            angle_min_deg: -90.0,
            angle_max_deg: 90.0,
            pwm_min: 1000,
            pwm_max: 2000,
            trim_deg: 0.0,
            reverse: false,
        };
        assert_eq!(a.angle_to_pwm(0.0), 1500);
        assert_eq!(a.angle_to_pwm(90.0), 2000);
        assert_eq!(a.angle_to_pwm(200.0), 2000);
        assert_eq!(a.angle_to_pwm(-200.0), 1000);
        assert_eq!(a.angle_to_pwm(f64::NAN), 1500);
        let r = ServoAxis {
            reverse: true,
            trim_deg: 9.0,
            ..a
        };
        assert_eq!(r.angle_to_pwm(-9.0), 1500);
        assert_eq!(r.angle_to_pwm(81.0), 1000);
        assert!((a.pwm_to_angle(1750) - 45.0).abs() < 1e-9);
        assert!((r.pwm_to_angle(1500) + 9.0).abs() < 1e-9);
        let degenerate = ServoAxis {
            angle_max_deg: -90.0,
            ..a
        };
        assert_eq!(degenerate.angle_to_pwm(10.0), 1500);
        let zero_pwm = ServoAxis { pwm_max: 1000, ..a };
        assert_eq!(zero_pwm.pwm_to_angle(1200), -90.0);
    }

    #[test]
    fn tracker_compute_relative_to_heading() {
        let cfg = TrackerConfig {
            home: GeoPoint::new(0.0, 0.0, 0.0),
            heading_deg: 90.0,
            ..Default::default()
        };
        let out = cfg.compute(GeoPoint::new(0.0, 0.01, 0.0)); // due east
        assert!(out.pan_deg.abs() < 1e-6);
        assert_eq!(out.pan_pwm, 1500);
        let out = cfg.compute(GeoPoint::new(0.01, 0.0, 0.0)); // due north = -90 relative
        assert!((out.pan_deg + 90.0).abs() < 1e-6);
        assert_eq!(out.pan_pwm, 1250);
        assert_eq!(out.tilt_pwm, 1100); // 0° on a -10..90 range
    }

    #[test]
    fn maestro_bytes() {
        assert_eq!(maestro_set_target(0, 1500), [0x84, 0, 0x70, 0x2e]);
        assert_eq!(maestro_set_target(200, 1000)[1], 200 & 0x7f);
    }

    #[test]
    fn position_message_roundtrip() {
        let p = GeoPoint::new(-35.3632621, 149.1652374, 584.5);
        match position_msg(1000, p, 10.0, [1.0, -2.0, 0.5], 370.0) {
            MavMessage::GLOBAL_POSITION_INT(d) => {
                assert_eq!(d.lat, -353632621);
                assert_eq!(d.relative_alt, 10_000);
                assert_eq!((d.vx, d.vy, d.vz), (100, -200, 50));
                assert_eq!(d.hdg, 1000);
                let back = position_from_msg(&d);
                assert!((back.lat - p.lat).abs() < 1e-7 && (back.alt - 584.5).abs() < 1e-3);
            }
            _ => unreachable!(),
        }
        match position_msg(0, p, 0.0, [1e9, 0.0, 0.0], f64::NAN) {
            MavMessage::GLOBAL_POSITION_INT(d) => {
                assert_eq!(d.vx, i16::MAX);
                assert_eq!(d.hdg, u16::MAX);
            }
            _ => unreachable!(),
        }
    }

    #[test]
    fn forwarder_sends_vehicle_positions_to_tracker() {
        let (veh_gcs, veh) = mp_mavlink::memory_pair();
        let (trk_gcs, trk) = mp_mavlink::memory_pair();
        let tracker_rx = trk.subscribe();
        let fwd = TrackerForwarder::spawn(
            veh_gcs.subscribe(),
            Arc::new(trk_gcs),
            crate::GCS_HEADER,
            1,
            Duration::ZERO,
        );
        assert!(fwd.is_running());
        let p = position_msg(1, GeoPoint::new(1.0, 2.0, 3.0), 0.0, [0.0; 3], 0.0);
        let vh = MavHeader {
            system_id: 1,
            component_id: 1,
            sequence: 0,
        };
        veh.send(vh, &p).unwrap();
        veh.send(MavHeader { system_id: 7, ..vh }, &p).unwrap(); // other vehicle ignored
        veh.send(vh, &MavMessage::HEARTBEAT(Default::default()))
            .unwrap(); // other msg ignored
        let got = tracker_rx.recv_timeout(Duration::from_secs(2)).unwrap();
        assert!(matches!(got.msg, MavMessage::GLOBAL_POSITION_INT(_)));
        assert_eq!(got.header.system_id, 255);
        std::thread::sleep(Duration::from_millis(100));
        assert_eq!(fwd.forwarded(), 1);
        fwd.stop();
    }
}
