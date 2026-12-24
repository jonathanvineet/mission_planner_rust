//! ADS-B traffic: aircraft table fed from `ADSB_VEHICLE` messages or any [`AdsbFeed`] (e.g. SBS-1 /
//! BaseStation text on TCP port 30003), staleness expiry, and collision threat assessment.

pub mod sbs;
pub mod threat;

use std::collections::HashMap;
use std::io::BufRead;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{ADSB_VEHICLE_DATA, AdsbFlags, MavMessage};
use mp_mavlink::Frame;
use parking_lot::Mutex;

pub use sbs::{SBS_PORT, SbsError, SbsFeed, parse_sbs_line};
pub use threat::{Ownship, Threat, ThreatConfig, ThreatLevel, assess};

use crate::geo::GeoPoint;

/// Where an aircraft report came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum AdsbSource {
    /// ADSB_VEHICLE from the autopilot's receiver.
    Mavlink,
    /// External feed (SBS-1, dump1090, ...).
    Feed,
}

/// A partial update (feeds deliver fields piecemeal).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct AircraftUpdate {
    pub icao: u32,
    pub callsign: Option<String>,
    pub lat: Option<f64>,
    pub lon: Option<f64>,
    /// Altitude in metres (AMSL / pressure as reported).
    pub alt_m: Option<f64>,
    pub heading_deg: Option<f64>,
    pub ground_speed_mps: Option<f64>,
    /// Positive up.
    pub vertical_speed_mps: Option<f64>,
    pub squawk: Option<u16>,
    pub on_ground: Option<bool>,
    pub emitter_type: Option<u8>,
    pub simulated: bool,
}

/// Current knowledge of one aircraft.
#[derive(Debug, Clone, PartialEq)]
pub struct Aircraft {
    pub icao: u32,
    pub callsign: Option<String>,
    pub position: Option<GeoPoint>,
    pub alt_m: Option<f64>,
    pub heading_deg: Option<f64>,
    pub ground_speed_mps: Option<f64>,
    pub vertical_speed_mps: Option<f64>,
    pub squawk: Option<u16>,
    pub on_ground: bool,
    pub emitter_type: u8,
    pub simulated: bool,
    pub source: AdsbSource,
    pub last_update: Instant,
}

impl Aircraft {
    /// ICAO address formatted as six hex digits.
    pub fn icao_hex(&self) -> String {
        format!("{:06X}", self.icao)
    }

    /// Emergency squawks 7500 (hijack), 7600 (radio failure), 7700 (emergency).
    pub fn is_emergency(&self) -> bool {
        matches!(self.squawk, Some(7500 | 7600 | 7700))
    }

    /// NED velocity (m/s) when heading and speed are known.
    pub fn velocity_ned(&self) -> Option<[f64; 3]> {
        let (h, s) = (self.heading_deg?, self.ground_speed_mps?);
        let r = h.to_radians();
        Some([
            s * r.cos(),
            s * r.sin(),
            -self.vertical_speed_mps.unwrap_or(0.0),
        ])
    }
}

/// Convert an ADSB_VEHICLE message into an update, honouring the validity flags. Pressure (QNH) and geometric
/// altitudes are both treated as AMSL for separation purposes.
pub fn update_from_mavlink(d: &ADSB_VEHICLE_DATA) -> AircraftUpdate {
    let f = d.flags;
    let has = |x: AdsbFlags| f.contains(x);
    let coords = has(AdsbFlags::ADSB_FLAGS_VALID_COORDS);
    let vel = has(AdsbFlags::ADSB_FLAGS_VALID_VELOCITY);
    let callsign = crate::c_string(&d.callsign[..]);
    AircraftUpdate {
        icao: d.ICAO_address,
        callsign: (has(AdsbFlags::ADSB_FLAGS_VALID_CALLSIGN) && !callsign.is_empty())
            .then_some(callsign),
        lat: coords.then(|| f64::from(d.lat) / 1e7),
        lon: coords.then(|| f64::from(d.lon) / 1e7),
        alt_m: has(AdsbFlags::ADSB_FLAGS_VALID_ALTITUDE).then(|| f64::from(d.altitude) / 1000.0),
        heading_deg: has(AdsbFlags::ADSB_FLAGS_VALID_HEADING).then(|| f64::from(d.heading) / 100.0),
        ground_speed_mps: vel.then(|| f64::from(d.hor_velocity) / 100.0),
        vertical_speed_mps: (vel || has(AdsbFlags::ADSB_FLAGS_VERTICAL_VELOCITY_VALID))
            .then(|| f64::from(d.ver_velocity) / 100.0),
        squawk: has(AdsbFlags::ADSB_FLAGS_VALID_SQUAWK).then_some(d.squawk),
        on_ground: None,
        emitter_type: Some(d.emitter_type as u8),
        simulated: has(AdsbFlags::ADSB_FLAGS_SIMULATED),
    }
}

/// The traffic table.
#[derive(Debug, Clone)]
pub struct AdsbTable {
    aircraft: HashMap<u32, Aircraft>,
    /// Aircraft not updated for this long are removed by [`expire`](Self::expire).
    pub stale_after: Duration,
    /// Hard cap on tracked aircraft (oldest dropped first).
    pub max_aircraft: usize,
}

impl Default for AdsbTable {
    fn default() -> Self {
        Self::new(Duration::from_secs(30))
    }
}

impl AdsbTable {
    pub fn new(stale_after: Duration) -> Self {
        Self {
            aircraft: HashMap::new(),
            stale_after,
            max_aircraft: 2000,
        }
    }

    /// Merge an update. Out-of-range coordinates are ignored (the rest of the update still applies).
    pub fn apply(&mut self, u: AircraftUpdate, source: AdsbSource, now: Instant) {
        if self.aircraft.len() >= self.max_aircraft && !self.aircraft.contains_key(&u.icao) {
            if let Some(oldest) = self
                .aircraft
                .values()
                .min_by_key(|a| a.last_update)
                .map(|a| a.icao)
            {
                self.aircraft.remove(&oldest);
            }
        }
        let a = self.aircraft.entry(u.icao).or_insert_with(|| Aircraft {
            icao: u.icao,
            callsign: None,
            position: None,
            alt_m: None,
            heading_deg: None,
            ground_speed_mps: None,
            vertical_speed_mps: None,
            squawk: None,
            on_ground: false,
            emitter_type: 0,
            simulated: false,
            source,
            last_update: now,
        });
        a.source = source;
        a.last_update = now;
        a.simulated = u.simulated;
        let finite = |v: Option<f64>| v.filter(|x| x.is_finite());
        if let Some(c) = u.callsign.filter(|c| !c.trim().is_empty()) {
            a.callsign = Some(c.trim().to_string());
        }
        if let Some(alt) = finite(u.alt_m) {
            a.alt_m = Some(alt);
        }
        if let (Some(lat), Some(lon)) = (finite(u.lat), finite(u.lon)) {
            let p = GeoPoint::new(lat, lon, a.alt_m.unwrap_or(0.0));
            if p.is_valid() && !(lat == 0.0 && lon == 0.0) {
                a.position = Some(p);
            }
        }
        if let (Some(p), Some(alt)) = (a.position.as_mut(), a.alt_m) {
            p.alt = alt;
        }
        if let Some(h) = finite(u.heading_deg) {
            a.heading_deg = Some(crate::geo::wrap_360(h));
        }
        if let Some(s) = finite(u.ground_speed_mps) {
            a.ground_speed_mps = Some(s.max(0.0));
        }
        if let Some(v) = finite(u.vertical_speed_mps) {
            a.vertical_speed_mps = Some(v);
        }
        if let Some(s) = u.squawk {
            a.squawk = Some(s);
        }
        if let Some(g) = u.on_ground {
            a.on_ground = g;
        }
        if let Some(e) = u.emitter_type {
            a.emitter_type = e;
        }
    }

    /// Feed a MAVLink frame; returns true if it was ADSB_VEHICLE.
    pub fn handle_frame(&mut self, f: &Frame) -> bool {
        if let MavMessage::ADSB_VEHICLE(d) = &f.msg {
            self.apply(update_from_mavlink(d), AdsbSource::Mavlink, f.rx_time);
            return true;
        }
        false
    }

    /// Remove stale aircraft; returns their ICAO addresses.
    pub fn expire(&mut self, now: Instant) -> Vec<u32> {
        let stale: Vec<u32> = self
            .aircraft
            .values()
            .filter(|a| now.saturating_duration_since(a.last_update) > self.stale_after)
            .map(|a| a.icao)
            .collect();
        for i in &stale {
            self.aircraft.remove(i);
        }
        stale
    }

    pub fn get(&self, icao: u32) -> Option<&Aircraft> {
        self.aircraft.get(&icao)
    }

    pub fn len(&self) -> usize {
        self.aircraft.len()
    }

    pub fn is_empty(&self) -> bool {
        self.aircraft.is_empty()
    }

    /// All aircraft sorted by ICAO.
    pub fn list(&self) -> Vec<Aircraft> {
        let mut v: Vec<Aircraft> = self.aircraft.values().cloned().collect();
        v.sort_by_key(|a| a.icao);
        v
    }

    /// Threat assessment for every aircraft with a position, most severe / closest first.
    pub fn threats(&self, own: &Ownship, cfg: &ThreatConfig) -> Vec<Threat> {
        let mut v: Vec<Threat> = self
            .aircraft
            .values()
            .filter_map(|a| assess(own, a, cfg))
            .collect();
        v.sort_by(|a, b| {
            b.level
                .cmp(&a.level)
                .then(a.distance_m.total_cmp(&b.distance_m))
        });
        v
    }
}

/// A source of aircraft updates (SBS-1 socket, file replay, another receiver).
pub trait AdsbFeed: Send {
    /// Block up to roughly `timeout` and return whatever updates arrived. `Err` ends the feed.
    fn poll(&mut self, timeout: Duration) -> Result<Vec<AircraftUpdate>, SbsError>;
}

/// Background worker pumping a feed into a shared table.
pub struct FeedWorker {
    stop: Arc<AtomicBool>,
    handle: Option<JoinHandle<Option<SbsError>>>,
}

impl FeedWorker {
    /// Spawn a thread polling `feed` into `table` and expiring stale entries.
    pub fn spawn<F: AdsbFeed + 'static>(mut feed: F, table: Arc<Mutex<AdsbTable>>) -> FeedWorker {
        let stop = Arc::new(AtomicBool::new(false));
        let s2 = stop.clone();
        let handle = std::thread::Builder::new()
            .name("mp-hw-adsb".into())
            .spawn(move || {
                while !s2.load(Ordering::Relaxed) {
                    match feed.poll(Duration::from_millis(100)) {
                        Ok(ups) => {
                            let now = Instant::now();
                            let mut t = table.lock();
                            for u in ups {
                                t.apply(u, AdsbSource::Feed, now);
                            }
                            t.expire(now);
                        }
                        Err(e) => return Some(e),
                    }
                }
                None
            })
            .ok();
        FeedWorker { stop, handle }
    }

    pub fn is_running(&self) -> bool {
        self.handle.as_ref().is_some_and(|h| !h.is_finished())
    }

    /// Stop and return the error that ended the feed, if any.
    pub fn stop(mut self) -> Option<SbsError> {
        self.stop.store(true, Ordering::Relaxed);
        self.handle.take().and_then(|h| h.join().ok().flatten())
    }
}

impl Drop for FeedWorker {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

/// Convenience: an SBS feed over any buffered reader (e.g. `BufReader<TcpStream>` with a read timeout).
pub fn sbs_feed<R: BufRead + Send>(reader: R) -> SbsFeed<R> {
    SbsFeed::new(reader)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mp_mavlink::MavHeader;

    fn adsb(icao: u32, lat: f64, lon: f64, alt_m: f64) -> ADSB_VEHICLE_DATA {
        ADSB_VEHICLE_DATA {
            ICAO_address: icao,
            lat: (lat * 1e7) as i32,
            lon: (lon * 1e7) as i32,
            altitude: (alt_m * 1000.0) as i32,
            heading: 9000,
            hor_velocity: 5000,
            ver_velocity: -200,
            flags: AdsbFlags::ADSB_FLAGS_VALID_COORDS
                | AdsbFlags::ADSB_FLAGS_VALID_ALTITUDE
                | AdsbFlags::ADSB_FLAGS_VALID_HEADING
                | AdsbFlags::ADSB_FLAGS_VALID_VELOCITY
                | AdsbFlags::ADSB_FLAGS_VALID_CALLSIGN
                | AdsbFlags::ADSB_FLAGS_VALID_SQUAWK,
            squawk: 7700,
            callsign: "QFA1    ".into(),
            ..Default::default()
        }
    }

    #[test]
    fn mavlink_conversion_respects_flags() {
        let u = update_from_mavlink(&adsb(0xABCDEF, -35.0, 149.0, 1000.0));
        assert_eq!(u.callsign.as_deref(), Some("QFA1"));
        assert_eq!(u.alt_m, Some(1000.0));
        assert_eq!(u.heading_deg, Some(90.0));
        assert_eq!(u.ground_speed_mps, Some(50.0));
        assert_eq!(u.vertical_speed_mps, Some(-2.0));
        let mut d = adsb(1, 1.0, 1.0, 1.0);
        d.flags = AdsbFlags::ADSB_FLAGS_SIMULATED;
        let u = update_from_mavlink(&d);
        assert!(u.lat.is_none() && u.alt_m.is_none() && u.callsign.is_none() && u.squawk.is_none());
        assert!(u.simulated);
    }

    #[test]
    fn table_merges_expires_and_lists() {
        let mut t = AdsbTable::new(Duration::from_secs(10));
        let now = Instant::now();
        let f = Frame {
            header: MavHeader::default(),
            msg: MavMessage::ADSB_VEHICLE(adsb(0xABCDEF, -35.0, 149.0, 1000.0)),
            link_id: 0,
            rx_time: now,
        };
        assert!(t.handle_frame(&f));
        assert!(!t.handle_frame(&Frame {
            msg: MavMessage::HEARTBEAT(Default::default()),
            ..f.clone()
        }));
        let a = t.get(0xABCDEF).unwrap();
        assert_eq!(a.icao_hex(), "ABCDEF");
        assert!(a.is_emergency());
        assert_eq!(a.source, AdsbSource::Mavlink);
        let v = a.velocity_ned().unwrap();
        assert!(v[0].abs() < 1e-9 && (v[1] - 50.0).abs() < 1e-9 && (v[2] - 2.0).abs() < 1e-9);
        // partial update keeps old fields
        t.apply(
            AircraftUpdate {
                icao: 0xABCDEF,
                alt_m: Some(1200.0),
                ..Default::default()
            },
            AdsbSource::Feed,
            now,
        );
        let a = t.get(0xABCDEF).unwrap();
        assert_eq!(a.position.unwrap().alt, 1200.0);
        assert_eq!(a.callsign.as_deref(), Some("QFA1"));
        // invalid coordinates ignored
        t.apply(
            AircraftUpdate {
                icao: 2,
                lat: Some(200.0),
                lon: Some(0.0),
                ..Default::default()
            },
            AdsbSource::Feed,
            now,
        );
        t.apply(
            AircraftUpdate {
                icao: 3,
                lat: Some(f64::NAN),
                lon: Some(0.0),
                heading_deg: Some(-90.0),
                ..Default::default()
            },
            AdsbSource::Feed,
            now,
        );
        assert!(t.get(2).unwrap().position.is_none());
        assert_eq!(t.get(3).unwrap().heading_deg, Some(270.0));
        assert!(t.get(3).unwrap().velocity_ned().is_none());
        assert_eq!(t.len(), 3);
        assert_eq!(
            t.list().iter().map(|a| a.icao).collect::<Vec<_>>(),
            vec![2, 3, 0xABCDEF]
        );
        t.apply(
            AircraftUpdate {
                icao: 2,
                ..Default::default()
            },
            AdsbSource::Feed,
            now + Duration::from_secs(8),
        );
        let gone = t.expire(now + Duration::from_secs(15));
        assert_eq!(gone.len(), 2);
        assert_eq!(t.len(), 1);
        assert!(!t.is_empty());
        assert!(AdsbTable::default().is_empty());
    }

    #[test]
    fn table_cap_drops_oldest() {
        let mut t = AdsbTable::new(Duration::from_secs(10));
        t.max_aircraft = 2;
        let now = Instant::now();
        for i in 0..3u32 {
            t.apply(
                AircraftUpdate {
                    icao: i,
                    ..Default::default()
                },
                AdsbSource::Feed,
                now + Duration::from_millis(u64::from(i)),
            );
        }
        assert_eq!(t.len(), 2);
        assert!(t.get(0).is_none());
    }

    #[test]
    fn threats_sorted() {
        let mut t = AdsbTable::default();
        let now = Instant::now();
        let own = Ownship {
            position: GeoPoint::new(0.0, 0.0, 100.0),
            velocity_ned: [0.0; 3],
        };
        t.apply(
            AircraftUpdate {
                icao: 1,
                lat: Some(0.0),
                lon: Some(0.001),
                alt_m: Some(100.0),
                ..Default::default()
            },
            AdsbSource::Feed,
            now,
        );
        t.apply(
            AircraftUpdate {
                icao: 2,
                lat: Some(0.3),
                lon: Some(0.3),
                alt_m: Some(100.0),
                ..Default::default()
            },
            AdsbSource::Feed,
            now,
        );
        t.apply(
            AircraftUpdate {
                icao: 3,
                ..Default::default()
            },
            AdsbSource::Feed,
            now,
        );
        let th = t.threats(&own, &ThreatConfig::default());
        assert_eq!(th.len(), 2);
        assert_eq!(th[0].icao, 1);
        assert_eq!(th[0].level, ThreatLevel::Danger);
        assert_eq!(th[1].level, ThreatLevel::None);
    }

    struct VecFeed(Vec<Vec<AircraftUpdate>>);
    impl AdsbFeed for VecFeed {
        fn poll(&mut self, _t: Duration) -> Result<Vec<AircraftUpdate>, SbsError> {
            if self.0.is_empty() {
                return Err(SbsError::Closed);
            }
            Ok(self.0.remove(0))
        }
    }

    #[test]
    fn feed_worker_pumps_into_table() {
        let table = Arc::new(Mutex::new(AdsbTable::default()));
        let feed = VecFeed(vec![vec![AircraftUpdate {
            icao: 42,
            callsign: Some("TEST".into()),
            ..Default::default()
        }]]);
        let w = FeedWorker::spawn(feed, table.clone());
        for _ in 0..100 {
            if !w.is_running() {
                break;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(w.stop(), Some(SbsError::Closed));
        assert_eq!(
            table.lock().get(42).unwrap().callsign.as_deref(),
            Some("TEST")
        );
        let f = sbs_feed(std::io::Cursor::new(Vec::<u8>::new()));
        drop(f);
    }
}
