//! Terrain server — Mission Planner's `TerrainFollow`:
//!
//! * The vehicle sends TERRAIN_REQUEST (SW corner lat/lon, grid_spacing m, 56-bit mask over an 8 (east) × 7
//!   (north) grid of 4×4 blocks). For every set bit `i` the block origin is offset from the request corner by
//!   `4·spacing·(i % 8)` m east and `4·spacing·(i / 8)` m north; sample `k` of the block lies a further
//!   `spacing·(k % 4)` m east and `spacing·(k / 4)` m north (MP `gps_offset` on its 6378.1 km sphere).
//!   One TERRAIN_DATA per block carries the *request's* lat/lon, grid_spacing, gridbit = i and the 16 heights
//!   (metres AMSL, truncated to i16). A block with any sample missing from the terrain source is not sent.
//!   Blocks are paced at 12 Hz, and requests arriving while a batch is being sent are ignored (as MP).
//! * [`TerrainServer::check`] sends TERRAIN_CHECK; TERRAIN_REPORT replies are kept ([`TerrainServer::last_report`]).

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{
    MavMessage, TERRAIN_CHECK_DATA, TERRAIN_DATA_DATA, TERRAIN_REQUEST_DATA,
};
use mp_geo::Lla;
use mp_geo::srtm::Terrain;
use parking_lot::Mutex;
use serde::{Deserialize, Serialize};

use crate::conn::{Conn, wait_for};
use crate::error::{CoreError, Result};
use crate::task::TaskCtx;
use crate::util::{deg_to_e7, e7_to_deg};

/// Grid width (blocks east) and height (blocks north) of a TERRAIN_REQUEST mask.
pub const GRID_BLOCKS_X: u8 = 8;
pub const GRID_BLOCKS_Y: u8 = 7;

/// MP `PointLatLngAlt.gps_offset(east, north)`.
pub fn gps_offset(lat: f64, lon: f64, east: f64, north: f64) -> (f64, f64) {
    let bearing = east.atan2(north).to_degrees();
    let dist = east.hypot(north);
    let p = mp_geo::geodesy::mp_newpos(Lla { lat, lon, alt: 0.0 }, bearing, dist);
    (p.lat, p.lon)
}

/// Build the TERRAIN_DATA for one block (`gridbit` 0..56). `None` when the bit is out of range or any
/// sample is unavailable.
pub fn terrain_block(
    terrain: &dyn Terrain,
    req_lat_e7: i32,
    req_lon_e7: i32,
    grid_spacing: u16,
    gridbit: u8,
) -> Option<TERRAIN_DATA_DATA> {
    if gridbit >= GRID_BLOCKS_X * GRID_BLOCKS_Y || grid_spacing == 0 {
        return None;
    }
    let lat = e7_to_deg(req_lat_e7);
    let lon = e7_to_deg(req_lon_e7);
    let block = grid_spacing as f64 * 4.0;
    let (blat, blon) = gps_offset(
        lat,
        lon,
        block * (gridbit % 8) as f64,
        block * (gridbit / 8) as f64,
    );
    let mut data = [0i16; 16];
    for (k, d) in data.iter_mut().enumerate() {
        let (x, y) = ((k % 4) as f64, (k / 4) as f64);
        let (plat, plon) = gps_offset(blat, blon, x * grid_spacing as f64, y * grid_spacing as f64);
        let alt = terrain.elevation(plat, plon)?;
        if !alt.is_finite() {
            return None;
        }
        *d = alt as i16;
    }
    Some(TERRAIN_DATA_DATA {
        lat: req_lat_e7,
        lon: req_lon_e7,
        grid_spacing,
        data,
        gridbit,
    })
}

/// All blocks requested by `req` that the terrain source can fill, in bit order.
pub fn terrain_blocks(terrain: &dyn Terrain, req: &TERRAIN_REQUEST_DATA) -> Vec<TERRAIN_DATA_DATA> {
    (0..GRID_BLOCKS_X * GRID_BLOCKS_Y)
        .filter(|i| req.mask & (1u64 << i) != 0)
        .filter_map(|i| terrain_block(terrain, req.lat, req.lon, req.grid_spacing, i))
        .collect()
}

/// Last TERRAIN_REPORT from the vehicle.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct TerrainReport {
    pub lat: f64,
    pub lon: f64,
    /// Terrain height AMSL (m).
    pub terrain_height: f32,
    /// Vehicle height above terrain (m).
    pub current_height: f32,
    pub spacing: u16,
    pub pending: u16,
    pub loaded: u16,
}

/// Server statistics.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct TerrainStats {
    pub requests: u64,
    pub ignored_busy: u64,
    pub blocks_sent: u64,
    pub blocks_missing: u64,
}

/// Server configuration.
#[derive(Debug, Clone)]
pub struct TerrainConfig {
    /// Gap between TERRAIN_DATA packets (MP: 1000/12 ms).
    pub block_interval: Duration,
}

impl Default for TerrainConfig {
    fn default() -> Self {
        TerrainConfig {
            block_interval: Duration::from_millis(1000 / 12),
        }
    }
}

#[derive(Default)]
struct Shared {
    report: Option<TerrainReport>,
    stats: TerrainStats,
}

/// Background terrain server for one vehicle connection.
pub struct TerrainServer {
    conn: Conn,
    stop: Arc<AtomicBool>,
    shared: Arc<Mutex<Shared>>,
    thread: Option<JoinHandle<()>>,
}

impl TerrainServer {
    /// Start answering TERRAIN_REQUESTs from the connection's target with data from `terrain`.
    pub fn start(
        conn: Conn,
        terrain: Arc<dyn Terrain + Send + Sync>,
        cfg: TerrainConfig,
    ) -> TerrainServer {
        let stop = Arc::new(AtomicBool::new(false));
        let shared: Arc<Mutex<Shared>> = Arc::default();
        let rx = conn.subscribe();
        let (c2, s2, sh2) = (conn.clone(), stop.clone(), shared.clone());
        let thread = std::thread::Builder::new()
            .name("mp-core:terrain".into())
            .spawn(move || {
                while !s2.load(Ordering::SeqCst) {
                    let Ok(f) = rx.recv_timeout(Duration::from_millis(50)) else {
                        continue;
                    };
                    if !c2
                        .target()
                        .is_some_and(|t| f.header.system_id == t.sysid as u32)
                    {
                        continue;
                    }
                    match &f.msg {
                        MavMessage::TERRAIN_REPORT(d) => {
                            sh2.lock().report = Some(TerrainReport {
                                lat: e7_to_deg(d.lat),
                                lon: e7_to_deg(d.lon),
                                terrain_height: d.terrain_height,
                                current_height: d.current_height,
                                spacing: d.spacing,
                                pending: d.pending,
                                loaded: d.loaded,
                            });
                        }
                        MavMessage::TERRAIN_REQUEST(req) => {
                            sh2.lock().stats.requests += 1;
                            for i in (0..GRID_BLOCKS_X * GRID_BLOCKS_Y)
                                .filter(|i| req.mask & (1u64 << i) != 0)
                            {
                                if s2.load(Ordering::SeqCst) {
                                    return;
                                }
                                match terrain_block(
                                    terrain.as_ref(),
                                    req.lat,
                                    req.lon,
                                    req.grid_spacing,
                                    i,
                                ) {
                                    Some(b) => {
                                        let _ = c2.send(&MavMessage::TERRAIN_DATA(b));
                                        sh2.lock().stats.blocks_sent += 1;
                                    }
                                    None => sh2.lock().stats.blocks_missing += 1,
                                }
                                std::thread::sleep(cfg.block_interval);
                            }
                            // requests that arrived while sending are dropped (MP `issending`); keep reports
                            while let Ok(f) = rx.try_recv() {
                                match &f.msg {
                                    MavMessage::TERRAIN_REQUEST(_) => {
                                        sh2.lock().stats.ignored_busy += 1
                                    }
                                    MavMessage::TERRAIN_REPORT(d) => {
                                        sh2.lock().report = Some(TerrainReport {
                                            lat: e7_to_deg(d.lat),
                                            lon: e7_to_deg(d.lon),
                                            terrain_height: d.terrain_height,
                                            current_height: d.current_height,
                                            spacing: d.spacing,
                                            pending: d.pending,
                                            loaded: d.loaded,
                                        })
                                    }
                                    _ => {}
                                }
                            }
                        }
                        _ => {}
                    }
                }
            })
            .map_err(|e| log::error!("terrain thread: {e}"))
            .ok();
        TerrainServer {
            conn,
            stop,
            shared,
            thread,
        }
    }

    /// Send TERRAIN_CHECK for a point (MP `checkTerrain`), e.g. for each waypoint of a terrain mission.
    pub fn check(&self, lat: f64, lon: f64) -> Result<()> {
        self.conn
            .send(&MavMessage::TERRAIN_CHECK(TERRAIN_CHECK_DATA {
                lat: deg_to_e7(lat),
                lon: deg_to_e7(lon),
            }))
    }

    /// Send TERRAIN_CHECK and wait for the matching TERRAIN_REPORT (blocking).
    pub fn check_blocking(
        &self,
        ctx: &TaskCtx,
        lat: f64,
        lon: f64,
        timeout: Duration,
    ) -> Result<TerrainReport> {
        let t = self.conn.require_target()?;
        let rx = self.conn.subscribe();
        let (la, lo) = (deg_to_e7(lat), deg_to_e7(lon));
        let deadline = Instant::now() + timeout;
        while Instant::now() < deadline {
            self.check(lat, lon)?;
            let slice = deadline
                .saturating_duration_since(Instant::now())
                .min(Duration::from_millis(500));
            let r = wait_for(&rx, ctx, slice, |f| match &f.msg {
                MavMessage::TERRAIN_REPORT(d)
                    if f.header.system_id == t.sysid as u32 && d.lat == la && d.lon == lo =>
                {
                    Some(TerrainReport {
                        lat,
                        lon,
                        terrain_height: d.terrain_height,
                        current_height: d.current_height,
                        spacing: d.spacing,
                        pending: d.pending,
                        loaded: d.loaded,
                    })
                }
                _ => None,
            })?;
            if let Some(r) = r {
                return Ok(r);
            }
        }
        Err(CoreError::Timeout("TERRAIN_REPORT".into()))
    }

    /// Last TERRAIN_REPORT received.
    pub fn last_report(&self) -> Option<TerrainReport> {
        self.shared.lock().report
    }

    /// Counters.
    pub fn stats(&self) -> TerrainStats {
        self.shared.lock().stats
    }

    /// Stop the server thread.
    pub fn stop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(h) = self.thread.take() {
            let _ = h.join();
        }
    }
}

impl Drop for TerrainServer {
    fn drop(&mut self) {
        self.stop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{FakeConfig, conn_pair};

    fn ramp(lat: f64, lon: f64) -> Option<f64> {
        if lat > -35.0 {
            None
        } else {
            Some(500.0 + (lat + 35.4) * 10_000.0 + (lon - 149.1) * 1_000.0)
        }
    }

    #[test]
    fn gps_offset_matches_mp_sphere() {
        let (la, lo) = gps_offset(-35.0, 149.0, 0.0, 1000.0);
        assert!((lo - 149.0).abs() < 1e-12);
        assert!((la + 35.0 - (1000.0f64 / 6_378_100.0).to_degrees()).abs() < 1e-9);
        let (_, lo2) = gps_offset(-35.0, 149.0, 1000.0, 0.0);
        assert!(lo2 > 149.0);
    }

    #[test]
    fn block_layout() {
        let lat = deg_to_e7(-35.4);
        let lon = deg_to_e7(149.1);
        let b0 = terrain_block(&ramp, lat, lon, 100, 0).unwrap();
        assert_eq!(
            (b0.lat, b0.lon, b0.grid_spacing, b0.gridbit),
            (lat, lon, 100, 0)
        );
        assert_eq!(b0.data[0], 500);
        // data[1] is 100 m east, data[4] 100 m north (north gradient is ~10x the east one here)
        assert!(b0.data[1] > b0.data[0] && b0.data[4] - b0.data[0] > b0.data[1] - b0.data[0]);
        // block 1 is 400 m east of block 0; block 8 is 400 m north
        let b1 = terrain_block(&ramp, lat, lon, 100, 1).unwrap();
        let b8 = terrain_block(&ramp, lat, lon, 100, 8).unwrap();
        let (elat, elon) = gps_offset(-35.4, 149.1, 400.0, 0.0);
        assert_eq!(b1.data[0], ramp(elat, elon).unwrap() as i16);
        let (nlat, nlon) = gps_offset(-35.4, 149.1, 0.0, 400.0);
        assert_eq!(b8.data[0], ramp(nlat, nlon).unwrap() as i16);
        assert!(terrain_block(&ramp, lat, lon, 100, 56).is_none());
        assert!(terrain_block(&ramp, lat, lon, 0, 0).is_none());
        // no data -> block skipped
        assert!(terrain_block(&ramp, deg_to_e7(-34.9), lon, 100, 0).is_none());
        let req = TERRAIN_REQUEST_DATA {
            mask: 0b1_0000_0011 | (1 << 55),
            lat,
            lon,
            grid_spacing: 100,
        };
        let all = terrain_blocks(&ramp, &req);
        assert_eq!(
            all.iter().map(|b| b.gridbit).collect::<Vec<_>>(),
            vec![0, 1, 8, 55]
        );
    }

    #[test]
    fn server_answers_request_and_check() {
        let (conn, fake) = conn_pair(FakeConfig::default());
        let mut srv = TerrainServer::start(
            conn,
            Arc::new(ramp),
            TerrainConfig {
                block_interval: Duration::from_millis(2),
            },
        );
        let lat = deg_to_e7(-35.4);
        let lon = deg_to_e7(149.1);
        let req = TERRAIN_REQUEST_DATA {
            mask: (1 << 56) - 1,
            lat,
            lon,
            grid_spacing: 30,
        };
        fake.inject(&MavMessage::TERRAIN_REQUEST(req.clone()));
        let expect = terrain_blocks(&ramp, &req);
        assert_eq!(expect.len(), 56);
        let mut n = 0;
        while fake.state().terrain_data.len() < 56 && n < 300 {
            std::thread::sleep(Duration::from_millis(10));
            n += 1;
        }
        assert_eq!(fake.state().terrain_data, expect);
        assert_eq!(srv.stats().blocks_sent, 56);
        let r = srv
            .check_blocking(&TaskCtx::detached(), -35.39, 149.11, Duration::from_secs(5))
            .unwrap();
        assert_eq!(r.terrain_height, 584.0);
        // the server thread records the report independently of check_blocking's own subscription
        let mut n = 0;
        while srv.last_report().is_none() && n < 200 {
            std::thread::sleep(Duration::from_millis(5));
            n += 1;
        }
        assert!(srv.last_report().is_some());
        srv.stop();
    }
}
