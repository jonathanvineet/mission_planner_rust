//! SRTM `.hgt` terrain: tile naming, 1" (3601²) and 3" (1201²) tile reader with bilinear
//! interpolation, a cache-directory loader with a pluggable [`TileFetcher`] (the library never
//! touches the network), elevation profiles and mission terrain-clearance checks.

use crate::geodesy::{haversine_distance, intermediate};
use crate::mission::{AltFrame, convert_alt, flatten};
use crate::types::Lla;
use crate::waypoint_file::{WpRow, cmd};
use std::collections::HashMap;
use std::io::{Cursor, Read};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use thiserror::Error;

/// SRTM void marker.
pub const VOID: i16 = -32768;

#[derive(Debug, Error)]
pub enum SrtmError {
    #[error("unexpected .hgt size {0} bytes (expected 1201² or 3601² samples)")]
    BadSize(usize),
    #[error("I/O error: {0}")]
    Io(String),
    #[error("archive error: {0}")]
    Archive(String),
    #[error("fetch failed: {0}")]
    Fetch(String),
}

/// Tile file name for the tile containing (lat, lon), e.g. `N34W119.hgt`. `None` if out of range.
pub fn tile_name(lat: f64, lon: f64) -> Option<String> {
    if !(lat.is_finite() && lon.is_finite())
        || !(-90.0..=90.0).contains(&lat)
        || !(-180.0..=180.0).contains(&lon)
    {
        return None;
    }
    let (y, x) = tile_origin(lat, lon);
    Some(tile_name_for(y, x))
}

/// Name of the tile whose south-west corner is (lat0, lon0).
pub fn tile_name_for(lat0: i32, lon0: i32) -> String {
    format!(
        "{}{:02}{}{:03}.hgt",
        if lat0 >= 0 { 'N' } else { 'S' },
        lat0.abs(),
        if lon0 >= 0 { 'E' } else { 'W' },
        lon0.abs()
    )
}

/// South-west corner (integer degrees) of the tile containing (lat, lon).
pub fn tile_origin(lat: f64, lon: f64) -> (i32, i32) {
    let y = (lat.floor() as i32).min(89);
    let x = (lon.floor() as i32).min(179);
    (y, x)
}

/// Parse a tile name like `N34W119`, `s01e000.hgt` → (lat0, lon0).
pub fn parse_tile_name(name: &str) -> Option<(i32, i32)> {
    let base = Path::new(name).file_name()?.to_str()?;
    let stem = base.split('.').next()?.to_ascii_uppercase();
    let b = stem.as_bytes();
    if b.len() != 7 {
        return None;
    }
    let ns = match b[0] {
        b'N' => 1,
        b'S' => -1,
        _ => return None,
    };
    let ew = match b[3] {
        b'E' => 1,
        b'W' => -1,
        _ => return None,
    };
    let lat: i32 = stem.get(1..3)?.parse().ok()?;
    let lon: i32 = stem.get(4..7)?.parse().ok()?;
    if lat > 90 || lon > 180 {
        return None;
    }
    Some((ns * lat, ew * lon))
}

/// One decoded `.hgt` tile (big-endian i16 samples, row 0 = north edge).
#[derive(Debug, Clone, PartialEq)]
pub struct HgtTile {
    pub lat0: i32,
    pub lon0: i32,
    /// Samples per side (1201 or 3601).
    pub size: usize,
    pub data: Vec<i16>,
}

impl HgtTile {
    /// Decode raw `.hgt` bytes for the tile with south-west corner (lat0, lon0).
    pub fn from_bytes(lat0: i32, lon0: i32, bytes: &[u8]) -> Result<HgtTile, SrtmError> {
        let size = match bytes.len() {
            n if n == 1201 * 1201 * 2 => 1201,
            n if n == 3601 * 3601 * 2 => 3601,
            n => return Err(SrtmError::BadSize(n)),
        };
        let data = bytes
            .chunks_exact(2)
            .map(|c| i16::from_be_bytes([c[0], c[1]]))
            .collect();
        Ok(HgtTile {
            lat0,
            lon0,
            size,
            data,
        })
    }

    /// Encode as raw `.hgt` bytes.
    pub fn to_bytes(&self) -> Vec<u8> {
        self.data.iter().flat_map(|v| v.to_be_bytes()).collect()
    }

    /// Arc-second resolution (1 or 3).
    pub fn resolution_arcsec(&self) -> u32 {
        if self.size == 3601 { 1 } else { 3 }
    }

    /// Raw sample at (row, col), `None` if void or out of range.
    pub fn sample(&self, row: usize, col: usize) -> Option<i16> {
        if row >= self.size || col >= self.size {
            return None;
        }
        self.data
            .get(row * self.size + col)
            .copied()
            .filter(|v| *v != VOID)
    }

    /// Bilinear elevation (m AMSL) at a position inside this tile. Voids are skipped by
    /// averaging the valid corners; `None` if outside the tile or all corners are void.
    pub fn elevation(&self, lat: f64, lon: f64) -> Option<f64> {
        let fy = (self.lat0 as f64 + 1.0 - lat) * (self.size - 1) as f64;
        let fx = (lon - self.lon0 as f64) * (self.size - 1) as f64;
        let max = (self.size - 1) as f64;
        if !(fx.is_finite() && fy.is_finite())
            || fx < -1e-9
            || fy < -1e-9
            || fx > max + 1e-9
            || fy > max + 1e-9
        {
            return None;
        }
        let r0 = (fy.floor().max(0.0) as usize).min(self.size - 2);
        let c0 = (fx.floor().max(0.0) as usize).min(self.size - 2);
        let ty = (fy - r0 as f64).clamp(0.0, 1.0);
        let tx = (fx - c0 as f64).clamp(0.0, 1.0);
        let corners = [
            (self.sample(r0, c0), (1.0 - tx) * (1.0 - ty)),
            (self.sample(r0, c0 + 1), tx * (1.0 - ty)),
            (self.sample(r0 + 1, c0), (1.0 - tx) * ty),
            (self.sample(r0 + 1, c0 + 1), tx * ty),
        ];
        if corners.iter().all(|(v, _)| v.is_some()) {
            return Some(
                corners
                    .iter()
                    .map(|(v, w)| v.map_or(0.0, f64::from) * w)
                    .sum(),
            );
        }
        let valid: Vec<f64> = corners
            .iter()
            .filter_map(|(v, _)| v.map(f64::from))
            .collect();
        if valid.is_empty() {
            None
        } else {
            Some(valid.iter().sum::<f64>() / valid.len() as f64)
        }
    }
}

/// Decode tile bytes that may be raw `.hgt` or a zip containing one.
pub fn decode_tile(lat0: i32, lon0: i32, bytes: &[u8]) -> Result<HgtTile, SrtmError> {
    if bytes.starts_with(b"PK") {
        let mut z = zip::ZipArchive::new(Cursor::new(bytes))
            .map_err(|e| SrtmError::Archive(e.to_string()))?;
        let idx = (0..z.len())
            .find(|i| {
                z.name_for_index(*i)
                    .is_some_and(|n| n.to_ascii_lowercase().ends_with(".hgt"))
            })
            .ok_or_else(|| SrtmError::Archive("no .hgt in archive".into()))?;
        let e = z
            .by_index(idx)
            .map_err(|e| SrtmError::Archive(e.to_string()))?;
        let mut buf = Vec::new();
        e.take(3601 * 3601 * 2 + 1)
            .read_to_end(&mut buf)
            .map_err(|e| SrtmError::Archive(e.to_string()))?;
        return HgtTile::from_bytes(lat0, lon0, &buf);
    }
    HgtTile::from_bytes(lat0, lon0, bytes)
}

/// Source of terrain elevation (m AMSL).
pub trait Terrain {
    fn elevation(&self, lat: f64, lon: f64) -> Option<f64>;
}

impl<F: Fn(f64, f64) -> Option<f64>> Terrain for F {
    fn elevation(&self, lat: f64, lon: f64) -> Option<f64> {
        self(lat, lon)
    }
}

/// Supplies tile bytes (raw `.hgt` or zipped) for a tile name such as `N34W119.hgt`.
/// Implemented by the application (e.g. an HTTP downloader); the library never does network I/O.
pub trait TileFetcher: Send + Sync {
    fn fetch(&self, name: &str) -> Result<Vec<u8>, String>;
}

type TileMap = HashMap<(i32, i32), Option<Arc<HgtTile>>>;

/// Tile cache backed by an optional directory and an optional fetcher. Missing tiles are
/// remembered (negative cache) until [`SrtmCache::clear_missing`].
pub struct SrtmCache {
    dir: Option<PathBuf>,
    fetcher: Option<Box<dyn TileFetcher>>,
    tiles: Mutex<TileMap>,
    max_tiles: usize,
}

impl std::fmt::Debug for SrtmCache {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SrtmCache")
            .field("dir", &self.dir)
            .field("fetcher", &self.fetcher.is_some())
            .finish()
    }
}

impl SrtmCache {
    /// Cache reading `.hgt` / `.hgt.zip` files from `dir`.
    pub fn new(dir: impl Into<PathBuf>) -> Self {
        SrtmCache {
            dir: Some(dir.into()),
            fetcher: None,
            tiles: Mutex::new(HashMap::new()),
            max_tiles: 64,
        }
    }
    /// Purely in-memory cache (tiles added with [`SrtmCache::insert`]).
    pub fn in_memory() -> Self {
        SrtmCache {
            dir: None,
            fetcher: None,
            tiles: Mutex::new(HashMap::new()),
            max_tiles: 64,
        }
    }
    /// Attach a fetcher used when a tile is not in the directory; fetched tiles are saved there.
    pub fn with_fetcher(mut self, f: Box<dyn TileFetcher>) -> Self {
        self.fetcher = Some(f);
        self
    }
    /// Maximum tiles kept in memory (older entries are evicted arbitrarily).
    pub fn with_max_tiles(mut self, n: usize) -> Self {
        self.max_tiles = n.max(1);
        self
    }
    /// Add a decoded tile.
    pub fn insert(&self, tile: HgtTile) {
        if let Ok(mut m) = self.tiles.lock() {
            m.insert((tile.lat0, tile.lon0), Some(Arc::new(tile)));
        }
    }
    /// Forget tiles that previously failed to load.
    pub fn clear_missing(&self) {
        if let Ok(mut m) = self.tiles.lock() {
            m.retain(|_, v| v.is_some());
        }
    }

    fn load(&self, lat0: i32, lon0: i32) -> Result<HgtTile, SrtmError> {
        let name = tile_name_for(lat0, lon0);
        if let Some(dir) = &self.dir {
            for cand in [
                name.clone(),
                format!("{name}.zip"),
                name.replace(".hgt", ".zip"),
            ] {
                let p = dir.join(&cand);
                if p.is_file() {
                    let bytes = std::fs::read(&p).map_err(|e| SrtmError::Io(e.to_string()))?;
                    return decode_tile(lat0, lon0, &bytes);
                }
            }
        }
        let f = self
            .fetcher
            .as_ref()
            .ok_or_else(|| SrtmError::Fetch(format!("{name} not cached and no fetcher")))?;
        let bytes = f.fetch(&name).map_err(SrtmError::Fetch)?;
        let tile = decode_tile(lat0, lon0, &bytes)?;
        if let Some(dir) = &self.dir {
            // best effort: cache to disk
            let _ = std::fs::create_dir_all(dir)
                .and_then(|_| std::fs::write(dir.join(&name), tile.to_bytes()));
        }
        Ok(tile)
    }

    /// Get (loading if needed) the tile with south-west corner (lat0, lon0).
    pub fn tile(&self, lat0: i32, lon0: i32) -> Option<Arc<HgtTile>> {
        if let Ok(m) = self.tiles.lock() {
            if let Some(t) = m.get(&(lat0, lon0)) {
                return t.clone();
            }
        }
        let t = self.load(lat0, lon0).ok().map(Arc::new);
        if let Ok(mut m) = self.tiles.lock() {
            if m.len() >= self.max_tiles {
                if let Some(k) = m.keys().find(|k| **k != (lat0, lon0)).copied() {
                    m.remove(&k);
                }
            }
            m.insert((lat0, lon0), t.clone());
        }
        t
    }
}

impl Terrain for SrtmCache {
    fn elevation(&self, lat: f64, lon: f64) -> Option<f64> {
        if !(-90.0..=90.0).contains(&lat) || !(-180.0..=180.0).contains(&lon) {
            return None;
        }
        let (y, x) = tile_origin(lat, lon);
        self.tile(y, x)?.elevation(lat, lon)
    }
}

/// A sample of an elevation profile.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ProfilePoint {
    /// Distance from the start of the path (m).
    pub distance: f64,
    /// Position; `alt` interpolated from the path vertices.
    pub pos: Lla,
    /// Ground elevation (m AMSL) if known.
    pub ground: Option<f64>,
}

/// Sample terrain along `path` every `step` metres (vertices always included).
pub fn elevation_profile(path: &[Lla], step: f64, terrain: &dyn Terrain) -> Vec<ProfilePoint> {
    let step = if step.is_finite() && step > 0.0 {
        step
    } else {
        30.0
    };
    let mut out = Vec::new();
    let mut dist = 0.0;
    if let Some(p) = path.first() {
        out.push(ProfilePoint {
            distance: 0.0,
            pos: *p,
            ground: terrain.elevation(p.lat, p.lon),
        });
    }
    for w in path.windows(2) {
        let len = haversine_distance(w[0], w[1]);
        let n = ((len / step - 1e-6).ceil() as usize).clamp(1, 100_000);
        for i in 1..=n {
            let f = i as f64 / n as f64;
            let p = intermediate(w[0], w[1], f);
            out.push(ProfilePoint {
                distance: dist + len * f,
                pos: p,
                ground: terrain.elevation(p.lat, p.lon),
            });
        }
        dist += len;
    }
    out
}

/// A sample where the vehicle is closer to the ground than allowed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClearanceViolation {
    pub distance: f64,
    pub pos: Lla,
    pub ground: f64,
    /// Vehicle altitude AMSL.
    pub vehicle_amsl: f64,
    pub clearance: f64,
}

/// Result of a terrain clearance check.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ClearanceReport {
    /// Lowest clearance found (m) and where.
    pub min_clearance: Option<ClearanceViolation>,
    pub violations: Vec<ClearanceViolation>,
    /// Samples with no terrain data.
    pub unknown_samples: usize,
    pub samples: usize,
}

/// Check a mission against terrain. `home.alt` must be home's altitude AMSL; row altitudes are
/// interpreted per their MAV_FRAME. The vehicle is assumed to climb vertically at home to the
/// first item's altitude; final landing descents are excluded. Reports every sample whose
/// clearance is below `min_clearance` metres.
pub fn terrain_clearance(
    rows: &[WpRow],
    home: Lla,
    min_clearance: f64,
    step: f64,
    terrain: &dyn Terrain,
) -> ClearanceReport {
    let mut pts: Vec<Lla> = Vec::new();
    let mut cur = home;
    for it in flatten(rows, 100_000) {
        let r = it.row;
        let from = AltFrame::from_mav_frame(r.frame).unwrap_or(AltFrame::Relative);
        let amsl_at = |lat: f64, lon: f64| {
            convert_alt(
                r.alt as f64,
                from,
                AltFrame::Absolute,
                home.alt,
                terrain.elevation(lat, lon),
            )
        };
        match r.command {
            cmd::NAV_RETURN_TO_LAUNCH => {
                pts.push(home.with_alt(cur.alt));
                break;
            }
            cmd::NAV_LAND | cmd::NAV_VTOL_LAND => break,
            cmd::NAV_TAKEOFF | cmd::NAV_VTOL_TAKEOFF if !r.has_location() => {
                if let Some(a) = amsl_at(cur.lat, cur.lon) {
                    cur = cur.with_alt(a);
                    pts.push(cur);
                }
            }
            c if cmd::is_nav_with_location(c) && r.has_location() => {
                if let Some(a) = amsl_at(r.lat, r.lon) {
                    if pts.is_empty() {
                        pts.push(home.with_alt(a));
                    }
                    cur = Lla::new(r.lat, r.lon, a);
                    pts.push(cur);
                }
            }
            _ => {}
        }
    }
    let mut rep = ClearanceReport::default();
    for s in elevation_profile(&pts, step, terrain) {
        rep.samples += 1;
        let Some(g) = s.ground else {
            rep.unknown_samples += 1;
            continue;
        };
        let v = ClearanceViolation {
            distance: s.distance,
            pos: s.pos,
            ground: g,
            vehicle_amsl: s.pos.alt,
            clearance: s.pos.alt - g,
        };
        if rep.min_clearance.is_none_or(|m| v.clearance < m.clearance) {
            rep.min_clearance = Some(v);
        }
        if v.clearance < min_clearance {
            rep.violations.push(v);
        }
    }
    rep
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geodesy::destination;
    use crate::waypoint_file::frame;
    use approx::assert_abs_diff_eq;
    use proptest::prelude::*;

    /// 3" tile where elevation = row + col (simple plane), one void sample.
    fn plane_tile(lat0: i32, lon0: i32) -> HgtTile {
        let n = 1201;
        let mut data: Vec<i16> = (0..n * n).map(|i| ((i / n) + (i % n)) as i16).collect();
        data[10 * n + 10] = VOID;
        HgtTile {
            lat0,
            lon0,
            size: n,
            data,
        }
    }

    fn tmpdir(tag: &str) -> PathBuf {
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let d = std::env::temp_dir().join(format!("mpgeo-{tag}-{}-{nanos}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn names() {
        assert_eq!(tile_name(34.5, -118.2).as_deref(), Some("N34W119.hgt"));
        assert_eq!(tile_name(-0.5, 0.5).as_deref(), Some("S01E000.hgt"));
        assert_eq!(tile_name(-35.36, 149.16).as_deref(), Some("S36E149.hgt"));
        assert_eq!(tile_name(91.0, 0.0), None);
        assert_eq!(tile_name(f64::NAN, 0.0), None);
        assert_eq!(parse_tile_name("N34W119.hgt"), Some((34, -119)));
        assert_eq!(parse_tile_name("/x/s01e000.hgt.zip"), Some((-1, 0)));
        assert_eq!(parse_tile_name("X34W119"), None);
        assert_eq!(parse_tile_name("N34Q119"), None);
        assert_eq!(parse_tile_name("N99W119"), None);
        assert_eq!(parse_tile_name("N3"), None);
        assert_eq!(tile_origin(90.0, 180.0), (89, 179));
        assert_eq!(tile_name_for(-36, 149), "S36E149.hgt");
        assert_eq!(tile_name_for(5, -7), "N05W007.hgt");
    }

    #[test]
    fn tile_decode_and_interpolate() {
        let t = plane_tile(10, 20);
        let bytes = t.to_bytes();
        assert_eq!(bytes.len(), 1201 * 1201 * 2);
        let d = HgtTile::from_bytes(10, 20, &bytes).unwrap();
        assert_eq!(d, t);
        assert_eq!(d.resolution_arcsec(), 3);
        assert!(matches!(
            HgtTile::from_bytes(0, 0, &[0u8; 10]),
            Err(SrtmError::BadSize(10))
        ));
        // north-west corner: row 0 col 0 -> 0
        assert_abs_diff_eq!(t.elevation(11.0, 20.0).unwrap(), 0.0);
        // south-east corner -> 2400
        assert_abs_diff_eq!(t.elevation(10.0, 21.0).unwrap(), 2400.0);
        // halfway between samples: row 100.5, col 200.25 -> 300.75
        let lat = 11.0 - 100.5 / 1200.0;
        let lon = 20.0 + 200.25 / 1200.0;
        assert_abs_diff_eq!(t.elevation(lat, lon).unwrap(), 300.75, epsilon = 1e-6);
        // near void: average of valid corners
        let lat = 11.0 - 10.5 / 1200.0;
        let lon = 20.0 + 10.5 / 1200.0;
        let v = t.elevation(lat, lon).unwrap();
        assert_abs_diff_eq!(v, (21.0 + 21.0 + 22.0) / 3.0, epsilon = 1e-9);
        assert_eq!(t.elevation(12.0, 20.0), None);
        assert_eq!(t.sample(5000, 0), None);
        let mut all_void = plane_tile(0, 0);
        all_void.data.iter_mut().for_each(|v| *v = VOID);
        assert_eq!(all_void.elevation(0.5, 0.5), None);
    }

    struct MemFetcher(Vec<u8>, bool);
    impl TileFetcher for MemFetcher {
        fn fetch(&self, name: &str) -> Result<Vec<u8>, String> {
            if self.1 {
                Ok(self.0.clone())
            } else {
                Err(format!("no {name}"))
            }
        }
    }

    #[test]
    fn cache_dir_fetcher_and_zip() {
        let dir = tmpdir("srtm");
        let t = plane_tile(-36, 149);
        std::fs::write(dir.join("S36E149.hgt"), t.to_bytes()).unwrap();
        // zipped tile
        let mut w = zip::ZipWriter::new(Cursor::new(Vec::new()));
        w.start_file("S35E149.hgt", zip::write::SimpleFileOptions::default())
            .unwrap();
        std::io::Write::write_all(&mut w, &plane_tile(-35, 149).to_bytes()).unwrap();
        let zbytes = w.finish().unwrap().into_inner();
        std::fs::write(dir.join("S35E149.hgt.zip"), &zbytes).unwrap();

        let c = SrtmCache::new(&dir).with_max_tiles(2);
        assert!(c.elevation(-35.5, 149.5).is_some());
        assert!(c.elevation(-34.5, 149.5).is_some());
        assert_eq!(c.elevation(-30.5, 149.5), None); // missing, no fetcher
        assert_eq!(c.elevation(100.0, 0.0), None);
        c.clear_missing();

        let f = SrtmCache::new(&dir).with_fetcher(Box::new(MemFetcher(zbytes.clone(), true)));
        assert!(f.elevation(-20.5, 10.5).is_some());
        assert!(dir.join("S21E010.hgt").is_file()); // saved to cache dir
        let bad = SrtmCache::in_memory().with_fetcher(Box::new(MemFetcher(vec![], false)));
        assert_eq!(bad.elevation(1.5, 1.5), None);
        let junk =
            SrtmCache::in_memory().with_fetcher(Box::new(MemFetcher(b"PKjunk".to_vec(), true)));
        assert_eq!(junk.elevation(1.5, 1.5), None);
        assert!(decode_tile(0, 0, &zbytes).is_ok());
        let m = SrtmCache::in_memory();
        m.insert(plane_tile(0, 0));
        assert!(m.elevation(0.5, 0.5).is_some());
        assert!(format!("{m:?}").contains("SrtmCache"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn profile_and_clearance() {
        // flat terrain at 100 m except a 300 m "hill" east of 149.005
        let terrain = |_lat: f64, lon: f64| Some(if lon > 149.005 { 300.0 } else { 100.0 });
        let a = Lla::new(-35.0, 149.0, 150.0);
        let b = destination(a, 90.0, 1000.0).with_alt(150.0);
        let prof = elevation_profile(&[a, b], 100.0, &terrain);
        assert_eq!(prof.len(), 11);
        assert_abs_diff_eq!(prof[10].distance, 1000.0, epsilon = 1e-6);
        assert_eq!(prof[0].ground, Some(100.0));
        assert_eq!(prof[10].ground, Some(300.0));
        assert_eq!(elevation_profile(&[], 10.0, &terrain).len(), 0);

        let home = Lla::new(-35.0, 149.0, 100.0);
        let rows = vec![
            WpRow {
                seq: 1,
                alt: 50.0,
                ..WpRow::command(cmd::NAV_TAKEOFF, [0.0; 4])
            },
            WpRow {
                seq: 2,
                frame: frame::GLOBAL_RELATIVE_ALT,
                ..WpRow::nav(cmd::NAV_WAYPOINT, b.with_alt(50.0))
            },
            WpRow {
                seq: 3,
                ..WpRow::command(cmd::NAV_RETURN_TO_LAUNCH, [0.0; 4])
            },
        ];
        let rep = terrain_clearance(&rows, home, 30.0, 50.0, &terrain);
        assert!(!rep.violations.is_empty());
        let m = rep.min_clearance.unwrap();
        assert_abs_diff_eq!(m.clearance, -150.0, epsilon = 1e-6);
        assert_eq!(rep.unknown_samples, 0);
        // terrain-relative waypoint follows the ground at its own location
        let rows2 = vec![WpRow {
            seq: 1,
            frame: frame::GLOBAL_TERRAIN_ALT,
            ..WpRow::nav(
                cmd::NAV_WAYPOINT,
                destination(a, 90.0, 300.0).with_alt(60.0),
            )
        }];
        let rep = terrain_clearance(&rows2, home, 30.0, 50.0, &terrain);
        assert!(rep.violations.is_empty(), "{:?}", rep.violations);
        assert_abs_diff_eq!(rep.min_clearance.unwrap().clearance, 60.0, epsilon = 1e-6);
        let none = |_: f64, _: f64| None;
        let rep = terrain_clearance(&rows, home, 30.0, 50.0, &none);
        assert!(rep.unknown_samples > 0 || rep.samples == 0);
        let land = vec![WpRow {
            seq: 1,
            ..WpRow::command(cmd::NAV_LAND, [0.0; 4])
        }];
        assert_eq!(
            terrain_clearance(&land, home, 1.0, 10.0, &terrain).samples,
            0
        );
    }

    proptest! {
        #[test]
        fn interpolation_within_tile_never_panics(lat in -1.5f64..2.5, lon in -1.5f64..2.5) {
            static TILE: std::sync::OnceLock<HgtTile> = std::sync::OnceLock::new();
            let t = TILE.get_or_init(|| plane_tile(0, 0));
            if let Some(v) = t.elevation(lat, lon) {
                prop_assert!((0.0..=2400.0).contains(&v));
            }
        }

        #[test]
        fn bytes_never_panic(b in prop::collection::vec(any::<u8>(), 0..64)) {
            let _ = decode_tile(0, 0, &b);
            let _ = parse_tile_name(&String::from_utf8_lossy(&b));
        }
    }
}
