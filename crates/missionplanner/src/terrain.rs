//! Non-blocking terrain lookups over mp-geo's SRTM cache.
//!
//! [`TerrainService::height`] only reads tiles that are already in memory. A miss queues the tile
//! for a loader thread (disk read / decode) and returns `None`; the next call after it loaded
//! answers. This keeps `Backend::terrain_height` in the microsecond range.

use std::collections::{HashMap, HashSet};
use std::path::PathBuf;
use std::sync::Arc;

use crossbeam_channel::{Sender, TrySendError};
use mp_geo::srtm::{HgtTile, SrtmCache, tile_origin};
use parking_lot::RwLock;

type Tiles = Arc<RwLock<HashMap<(i32, i32), Option<Arc<HgtTile>>>>>;

pub struct TerrainService {
    cache: Arc<SrtmCache>,
    tiles: Tiles,
    pending: parking_lot::Mutex<HashSet<(i32, i32)>>,
    tx: Option<Sender<(i32, i32)>>,
    dir: Option<PathBuf>,
}

/// Default SRTM directory: `<OS cache dir>/srtm`.
pub fn default_srtm_dir() -> Option<PathBuf> {
    mp_app::settings::cache_dir().map(|d| d.join("srtm"))
}

impl TerrainService {
    /// Service over `cache` (moved into the loader thread).
    pub fn new(cache: SrtmCache, dir: Option<PathBuf>) -> TerrainService {
        let tiles: Tiles = Arc::default();
        let (tx, rx) = crossbeam_channel::bounded::<(i32, i32)>(64);
        let cache = Arc::new(cache);
        let (t2, c2) = (tiles.clone(), cache.clone());
        let spawned = std::thread::Builder::new()
            .name("mp:terrain".into())
            .spawn(move || {
                while let Ok((lat0, lon0)) = rx.recv() {
                    let tile = c2.tile(lat0, lon0);
                    t2.write().insert((lat0, lon0), tile);
                }
            });
        let tx = match spawned {
            Ok(_) => Some(tx),
            Err(e) => {
                log::warn!("terrain loader thread: {e}");
                None
            }
        };
        TerrainService {
            cache,
            tiles,
            pending: Default::default(),
            tx,
            dir,
        }
    }

    /// SRTM tiles from `dir` (created if missing).
    pub fn with_dir(dir: PathBuf) -> TerrainService {
        Self::with_dir_and_fetcher(dir, None)
    }

    /// SRTM tiles from `dir`, downloading missing ones with `fetcher` (on the loader thread).
    pub fn with_dir_and_fetcher(
        dir: PathBuf,
        fetcher: Option<Box<dyn mp_geo::srtm::TileFetcher>>,
    ) -> TerrainService {
        if let Err(e) = std::fs::create_dir_all(&dir) {
            log::debug!("srtm dir {}: {e}", dir.display());
        }
        let mut cache = SrtmCache::new(dir.clone());
        if let Some(f) = fetcher {
            cache = cache.with_fetcher(f);
        }
        Self::new(cache, Some(dir))
    }

    /// The default location, or a memory-only cache when the OS has no cache dir.
    pub fn default_location() -> TerrainService {
        match default_srtm_dir() {
            Some(d) => {
                Self::with_dir_and_fetcher(d, Some(Box::new(crate::net::SrtmFetcher::default())))
            }
            None => Self::new(SrtmCache::in_memory(), None),
        }
    }

    /// The underlying (blocking) SRTM cache, for background users such as the TERRAIN_REQUEST server.
    pub fn cache(&self) -> Arc<SrtmCache> {
        self.cache.clone()
    }

    /// Counts tiles currently held in memory (callable from other threads).
    pub fn tile_counter(&self) -> impl Fn() -> usize + Send + Sync + 'static {
        let tiles = self.tiles.clone();
        move || tiles.read().values().filter(|t| t.is_some()).count()
    }

    /// Where heights come from (for status displays).
    pub fn source(&self) -> String {
        match &self.dir {
            Some(d) => format!("SRTM ({})", d.display()),
            None => "SRTM (memory)".to_string(),
        }
    }

    /// Directory tiles are read from.
    pub fn dir(&self) -> Option<&PathBuf> {
        self.dir.as_ref()
    }

    /// Add a tile directly (tests, or tiles downloaded elsewhere).
    pub fn insert(&self, tile: HgtTile) {
        let key = (tile.lat0, tile.lon0);
        self.tiles.write().insert(key, Some(Arc::new(tile)));
    }

    /// Terrain height (m AMSL) if the tile is loaded; otherwise schedules a load and returns None.
    pub fn height(&self, lat: f64, lon: f64) -> Option<f64> {
        if !lat.is_finite() || !lon.is_finite() || lat.abs() > 90.0 || lon.abs() > 180.0 {
            return None;
        }
        let key = tile_origin(lat, lon);
        if let Some(entry) = self.tiles.read().get(&key) {
            return entry.as_ref().and_then(|t| t.elevation(lat, lon));
        }
        let mut pending = self.pending.lock();
        if !pending.insert(key) {
            return None;
        }
        let queued = match &self.tx {
            Some(tx) => !matches!(tx.try_send(key), Err(TrySendError::Full(_))),
            None => false,
        };
        if !queued {
            pending.remove(&key);
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, Instant};

    fn flat_tile(lat0: i32, lon0: i32, h: i16) -> HgtTile {
        let n = 1201usize;
        let mut bytes = Vec::with_capacity(n * n * 2);
        for _ in 0..n * n {
            bytes.extend_from_slice(&h.to_be_bytes());
        }
        HgtTile::from_bytes(lat0, lon0, &bytes).unwrap()
    }

    #[test]
    fn lookups_are_non_blocking_and_load_in_background() {
        let cache = SrtmCache::in_memory();
        cache.insert(flat_tile(-36, 149, 584));
        let svc = TerrainService::new(cache, None);
        assert_eq!(svc.height(f64::NAN, 0.0), None);
        // first call misses and schedules the load
        let _ = svc.height(-35.5, 149.5);
        let t0 = Instant::now();
        let mut got = None;
        while t0.elapsed() < Duration::from_secs(5) {
            got = svc.height(-35.5, 149.5);
            if got.is_some() {
                break;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(got.map(|h| h.round()), Some(584.0));
        // unknown tile is remembered as missing
        let _ = svc.height(10.5, 10.5);
        std::thread::sleep(Duration::from_millis(50));
        assert_eq!(svc.height(10.5, 10.5), None);
        svc.insert(flat_tile(10, 10, 7));
        assert_eq!(svc.height(10.5, 10.5).map(|h| h.round()), Some(7.0));
        assert!(svc.dir().is_none());
    }
}
