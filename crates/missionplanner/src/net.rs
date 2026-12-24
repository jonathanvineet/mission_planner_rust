//! HTTPS downloads (ureq, rustls) for firmware manifests/images and SRTM terrain tiles.
//!
//! Every call blocks; callers run them on worker threads only (firmware thread, terrain loader,
//! TERRAIN_REQUEST server). All requests carry global timeouts and a body size cap.

use std::time::Duration;

/// ArduPilot's SRTM3 mirror (flat layout of `N34W119.hgt.zip`, as used by MAVProxy).
pub const SRTM_BASE_URL: &str = "https://terrain.ardupilot.org/SRTM3/";

/// Blocking HTTP GET client.
#[derive(Clone)]
pub struct Http {
    agent: ureq::Agent,
    max_bytes: u64,
}

impl Http {
    /// Client with an overall per-request `timeout` and a `max_bytes` response cap.
    pub fn new(timeout: Duration, max_bytes: u64) -> Http {
        let agent: ureq::Agent = ureq::Agent::config_builder()
            .timeout_global(Some(timeout))
            .user_agent("MissionPlannerRS")
            .build()
            .into();
        Http { agent, max_bytes }
    }

    /// GET `url`; non-2xx statuses are errors.
    pub fn get(&self, url: &str) -> Result<Vec<u8>, String> {
        let mut resp = self
            .agent
            .get(url)
            .call()
            .map_err(|e| format!("{url}: {e}"))?;
        resp.body_mut()
            .with_config()
            .limit(self.max_bytes)
            .read_to_vec()
            .map_err(|e| format!("{url}: {e}"))
    }
}

impl Default for Http {
    fn default() -> Self {
        Http::new(Duration::from_secs(60), 64 << 20)
    }
}

impl mp_hw::firmware::Fetcher for Http {
    fn fetch(&self, url: &str) -> Result<Vec<u8>, String> {
        self.get(url)
    }
}

/// SRTM tile downloader for `mp_geo::srtm::SrtmCache` (tiles are then cached on disk by the cache).
pub struct SrtmFetcher {
    http: Http,
    base: String,
}

impl SrtmFetcher {
    pub fn new(base: impl Into<String>) -> SrtmFetcher {
        SrtmFetcher {
            http: Http::new(Duration::from_secs(30), 16 << 20),
            base: base.into(),
        }
    }
}

impl Default for SrtmFetcher {
    fn default() -> Self {
        Self::new(SRTM_BASE_URL)
    }
}

/// `N34W119.hgt` → `<base>N34W119.hgt.zip`.
pub fn srtm_url(base: &str, name: &str) -> String {
    let name = name.trim_end_matches(".zip");
    format!("{base}{name}.zip")
}

impl mp_geo::srtm::TileFetcher for SrtmFetcher {
    fn fetch(&self, name: &str) -> Result<Vec<u8>, String> {
        self.http.get(&srtm_url(&self.base, name))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn urls_and_offline_errors() {
        assert_eq!(
            srtm_url(SRTM_BASE_URL, "N34W119.hgt"),
            "https://terrain.ardupilot.org/SRTM3/N34W119.hgt.zip"
        );
        assert_eq!(
            srtm_url("http://x/", "S01E002.hgt.zip"),
            "http://x/S01E002.hgt.zip"
        );
        // an unroutable local port fails fast and returns an error instead of panicking
        let h = Http::new(Duration::from_secs(2), 1024);
        assert!(h.get("http://127.0.0.1:9/nothing").is_err());
        assert!(mp_hw::firmware::Fetcher::fetch(&h, "not a url").is_err());
        let _ = SrtmFetcher::default();
    }
}
