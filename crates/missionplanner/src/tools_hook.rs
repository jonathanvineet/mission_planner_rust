//! TOOLS screen: Follow-Me (NMEA GPS → guided targets), swarm / formation flying and photo geotagging,
//! wired to mp-core's `followme`, `swarm` and `geotag`. Serial/UDP reads, swarm commands that wait for
//! acks and log/photo loading run on worker threads; the hook only polls.

use std::collections::BTreeMap;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, TryRecvError};
use mp_app::backend::{
    BackendSnapshot, Command, FollowMeConfig, FollowMeStatus, Formation, GeoPoint, GeotagMatch,
    GeotagRow, GeotagStatus, NmeaOutStatus, NmeaOutput, NmeaSource, SwarmStatus, SwarmVehicle,
    ToastLevel,
};
use mp_core::Vehicle;
use mp_core::followme::FollowMe;
use mp_core::geotag::{self, CamEvent, GeoTag, MatchMode, Photo, TrackSample};
use mp_core::swarm::{FormationOffset, FormationShape, Swarm};

use crate::hooks::{BackendHook, HookContext};

/// Swarm follow update period.
const FOLLOW_PERIOD: Duration = Duration::from_millis(200);
/// Photo/CAM pairing tolerance for "by time" matching (s).
const TIME_TOLERANCE_S: f64 = 2.0;

/// Per-member outcome of a fleet command.
type SwarmResults = Vec<(u8, Result<(), String>)>;

struct FollowRun {
    fm: FollowMe,
    rx: Receiver<Vec<u8>>,
    stop: Arc<AtomicBool>,
    config: FollowMeConfig,
    bytes: u64,
    sent: u64,
    error: Option<String>,
}

impl Drop for FollowRun {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

/// Everything a geotag session needs (loaded off-thread).
#[derive(Debug, Clone, Default)]
pub struct GeotagData {
    pub cams: Vec<CamEvent>,
    pub track: Vec<TrackSample>,
    pub photos: Vec<Photo>,
}

/// NMEA output period (MP sends at 2–5 Hz).
pub const NMEA_OUT_PERIOD: Duration = Duration::from_millis(200);

/// Writes one NMEA burst to the output device.
type NmeaSink = Box<dyn FnMut(&[u8]) -> std::io::Result<()> + Send>;

struct NmeaOutRun {
    tx: crossbeam_channel::Sender<Vec<u8>>,
    stop: Arc<AtomicBool>,
    target: NmeaOutput,
    sent: u64,
    error: Arc<parking_lot::Mutex<Option<String>>>,
    last: Option<Instant>,
}

impl Drop for NmeaOutRun {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

/// Background writer for NMEA output to a serial port or UDP target.
fn spawn_nmea_writer(target: &NmeaOutput) -> Result<NmeaOutRun, String> {
    let (tx, rx) = crossbeam_channel::bounded::<Vec<u8>>(16);
    let stop = Arc::new(AtomicBool::new(false));
    let error: Arc<parking_lot::Mutex<Option<String>>> = Arc::default();
    let (s2, e2) = (stop.clone(), error.clone());
    let mut sink: NmeaSink = match target.clone() {
        NmeaOutput::Serial { port, baud } => {
            if port.is_empty() {
                return Err("choose the output serial port".into());
            }
            let mut p = mp_hw::port::open_serial(&port, baud, Duration::from_millis(200))
                .map_err(|e| format!("{port}: {e}"))?;
            Box::new(move |b: &[u8]| std::io::Write::write_all(&mut p, b))
        }
        NmeaOutput::Udp { host, port } => {
            let sock = std::net::UdpSocket::bind(("0.0.0.0", 0)).map_err(|e| e.to_string())?;
            sock.connect((host.as_str(), port))
                .map_err(|e| format!("{host}:{port}: {e}"))?;
            Box::new(move |b: &[u8]| sock.send(b).map(|_| ()))
        }
    };
    std::thread::Builder::new()
        .name("mp:nmea-out".into())
        .spawn(move || {
            while !s2.load(Ordering::Relaxed) {
                match rx.recv_timeout(Duration::from_millis(200)) {
                    Ok(b) => *e2.lock() = sink(&b).err().map(|e| e.to_string()),
                    Err(crossbeam_channel::RecvTimeoutError::Timeout) => {}
                    Err(crossbeam_channel::RecvTimeoutError::Disconnected) => return,
                }
            }
        })
        .map_err(|e| e.to_string())?;
    Ok(NmeaOutRun {
        tx,
        stop,
        target: target.clone(),
        sent: 0,
        error,
        last: None,
    })
}

/// NMEA sentences for the vehicle state (None without a position).
pub fn nmea_burst(st: &mp_core::VehicleState, unix_s: f64) -> Option<String> {
    mp_core::nmea::NmeaPosition::from_state(st).map(|p| mp_core::nmea::output_burst(&p, unix_s))
}

/// The tools hook (installed in `HookSet::extra`).
#[derive(Default)]
pub struct ToolsHook {
    follow: Option<FollowRun>,
    follow_last: FollowMeStatus,
    // swarm
    swarm: SwarmStatus,
    last_follow_step: Option<Instant>,
    slot_targets: BTreeMap<u8, (f64, f64)>,
    swarm_jobs: Vec<(String, Receiver<SwarmResults>)>,
    // geotag
    geotag: GeotagStatus,
    geo_data: GeotagData,
    geo_tags: Vec<GeoTag>,
    geo_rx: Option<Receiver<Result<GeotagData, String>>>,
    // NMEA output
    nmea_out: Option<NmeaOutRun>,
    nmea_out_last: NmeaOutStatus,
}

impl ToolsHook {
    pub fn new() -> Self {
        ToolsHook {
            swarm: SwarmStatus {
                spacing_m: 10.0,
                ..Default::default()
            },
            ..Default::default()
        }
    }

    // ---------------------------------------------------------------------------------------
    // Follow-Me

    fn follow_start(&mut self, cfg: FollowMeConfig, ctx: &mut HookContext<'_>) {
        self.follow = None;
        let Some(v) = ctx.vehicle.clone() else {
            ctx.result("Follow-Me", false, "connect to a vehicle first");
            return;
        };
        let rx_stop = Arc::new(AtomicBool::new(false));
        let rx = match spawn_nmea_reader(&cfg.source, rx_stop.clone()) {
            Ok(rx) => rx,
            Err(e) => {
                ctx.result("Follow-Me", false, e);
                return;
            }
        };
        let core = mp_core::followme::FollowMeConfig {
            rate_hz: cfg.rate_hz,
            alt_rel_m: cfg.alt_m,
            offset_north_m: f64::from(cfg.offset_n_m),
            offset_east_m: f64::from(cfg.offset_e_m),
        };
        // ArduPilot only follows guided targets in Guided mode
        drop(v.commands().set_mode("Guided"));
        self.follow = Some(FollowRun {
            fm: FollowMe::new(core),
            rx,
            stop: rx_stop,
            config: cfg.clone(),
            bytes: 0,
            sent: 0,
            error: None,
        });
        ctx.result(
            "Follow-Me",
            true,
            format!("following {}", cfg.source.describe()),
        );
    }

    fn follow_tick(&mut self, ctx: &mut HookContext<'_>) {
        let Some(run) = &mut self.follow else { return };
        let now = Instant::now();
        let mut disconnected = false;
        loop {
            match run.rx.try_recv() {
                Ok(b) => {
                    run.bytes += b.len() as u64;
                    run.fm.feed(&b, now);
                }
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    disconnected = true;
                    break;
                }
            }
        }
        if let Some(t) = run.fm.poll(now) {
            match ctx
                .vehicle
                .as_ref()
                .map(|v| v.commands().guided_goto(t.lat, t.lon, t.alt_rel_m))
            {
                Some(Ok(())) => {
                    run.sent += 1;
                    run.error = None;
                }
                Some(Err(e)) => run.error = Some(crate::convert::err_text(&e)),
                None => run.error = Some("vehicle disconnected".into()),
            }
        }
        if disconnected {
            run.error = Some("GPS source closed".into());
            self.follow_last = self.follow_status();
            self.follow_last.active = false;
            self.follow = None;
            ctx.toast(ToastLevel::Warning, "Follow-Me stopped: GPS source closed");
        }
    }

    fn nmea_out_tick(&mut self, ctx: &mut HookContext<'_>) {
        let Some(run) = &mut self.nmea_out else {
            return;
        };
        let now = Instant::now();
        if run
            .last
            .is_some_and(|t| now.duration_since(t) < NMEA_OUT_PERIOD)
        {
            return;
        }
        run.last = Some(now);
        let unix = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_secs_f64())
            .unwrap_or(0.0);
        let Some(burst) = ctx
            .vehicle
            .as_ref()
            .and_then(|v| nmea_burst(&v.state(), unix))
        else {
            return;
        };
        let lines = burst.matches('\n').count() as u64;
        match run.tx.try_send(burst.into_bytes()) {
            Ok(()) => run.sent += lines,
            Err(crossbeam_channel::TrySendError::Full(_)) => {}
            Err(crossbeam_channel::TrySendError::Disconnected(_)) => {
                self.nmea_out_last = self.nmea_out_status();
                self.nmea_out_last.active = false;
                self.nmea_out = None;
            }
        }
    }

    fn nmea_out_status(&self) -> NmeaOutStatus {
        match &self.nmea_out {
            Some(r) => NmeaOutStatus {
                active: true,
                target: Some(r.target.clone()),
                sentences_sent: r.sent,
                error: r.error.lock().clone(),
            },
            None => self.nmea_out_last.clone(),
        }
    }

    fn follow_status(&self) -> FollowMeStatus {
        let Some(r) = &self.follow else {
            return self.follow_last.clone();
        };
        FollowMeStatus {
            active: true,
            config: r.config.clone(),
            gcs: r.fm.gcs_fix().map(|f| GeoPoint {
                lat: f.lat,
                lon: f.lon,
                alt: f.alt_msl.unwrap_or(0.0),
            }),
            target: r.fm.last_target().map(|t| GeoPoint {
                lat: t.lat,
                lon: t.lon,
                alt: f64::from(t.alt_rel_m),
            }),
            sentences: r.bytes / 70,
            targets_sent: r.sent,
            error: r.error.clone(),
        }
    }

    // ---------------------------------------------------------------------------------------
    // swarm

    fn swarm_of(vehicles: &[Arc<Vehicle>]) -> Swarm {
        Swarm::from_commands(
            vehicles
                .iter()
                .filter_map(|v| v.target().map(|t| (t.sysid, v.commands().clone()))),
        )
    }

    fn swarm_job(
        &mut self,
        what: &str,
        vehicles: &[Arc<Vehicle>],
        ctx: &mut HookContext<'_>,
        f: impl FnOnce(&Swarm) -> Vec<(u8, Result<mp_core::CommandOutcome, mp_core::CoreError>)>
        + Send
        + 'static,
    ) {
        if vehicles.is_empty() {
            ctx.result(what, false, "no vehicles connected");
            return;
        }
        let swarm = Self::swarm_of(vehicles);
        let (tx, rx) = crossbeam_channel::bounded(1);
        let spawned = std::thread::Builder::new()
            .name("mp:swarm-cmd".into())
            .spawn(move || {
                let r = f(&swarm)
                    .into_iter()
                    .map(|(s, r)| {
                        let r = match r {
                            Ok(o)
                                if o.result == mp_core::dialect::MavResult::MAV_RESULT_ACCEPTED =>
                            {
                                Ok(())
                            }
                            Ok(o) => Err(crate::convert::mav_result_text(o.result)),
                            Err(e) => Err(crate::convert::err_text(&e)),
                        };
                        (s, r)
                    })
                    .collect();
                let _ = tx.send(r);
            });
        match spawned {
            Ok(_) => self.swarm_jobs.push((what.to_string(), rx)),
            Err(e) => ctx.result(what, false, e.to_string()),
        }
    }

    fn swarm_tick(&mut self, ctx: &mut HookContext<'_>) {
        // finished fleet commands
        let jobs = std::mem::take(&mut self.swarm_jobs);
        for (what, rx) in jobs {
            match rx.try_recv() {
                Ok(results) => {
                    let failed: Vec<String> = results
                        .iter()
                        .filter_map(|(s, r)| r.as_ref().err().map(|e| format!("#{s}: {e}")))
                        .collect();
                    let text = if failed.is_empty() {
                        format!("{} vehicles OK", results.len())
                    } else {
                        failed.join(", ")
                    };
                    ctx.result(what, failed.is_empty(), text);
                }
                Err(TryRecvError::Empty) => self.swarm_jobs.push((what, rx)),
                Err(TryRecvError::Disconnected) => {
                    ctx.result(what, false, "swarm command thread ended")
                }
            }
        }
        // vehicle table
        let now = Instant::now();
        let mut list: Vec<SwarmVehicle> = ctx
            .vehicles
            .iter()
            .map(|v| {
                let st = v.state();
                let s = crate::convert::vehicle_snapshot(
                    &st,
                    crate::convert::SessionExtras::default(),
                    now,
                );
                let slot_error_m = self
                    .slot_targets
                    .get(&s.sysid)
                    .filter(|_| self.swarm.following)
                    .map(|(lat, lon)| {
                        mp_geo::geodesy::haversine_distance(
                            mp_geo::Lla {
                                lat: s.lat,
                                lon: s.lon,
                                alt: 0.0,
                            },
                            mp_geo::Lla {
                                lat: *lat,
                                lon: *lon,
                                alt: 0.0,
                            },
                        ) as f32
                    });
                SwarmVehicle {
                    sysid: s.sysid,
                    vehicle_type: s.vehicle_type,
                    lat: s.lat,
                    lon: s.lon,
                    alt_m: s.alt_rel,
                    heading_deg: s.heading_deg,
                    mode: s.mode,
                    armed: s.armed,
                    battery_pct: s.battery.remaining_pct.map(f32::from).unwrap_or(0.0),
                    gps_ok: s.gps[0].fix_type >= 3,
                    slot_error_m,
                }
            })
            .collect();
        list.sort_by_key(|v| v.sysid);
        self.swarm.vehicles = list;
        if self
            .swarm
            .leader
            .is_some_and(|l| !self.swarm.vehicles.iter().any(|v| v.sysid == l))
            && !self.swarm.vehicles.is_empty()
        {
            self.swarm.following = false;
        }
        // leader-follower step
        if !self.swarm.following
            || self
                .last_follow_step
                .is_some_and(|t| now.duration_since(t) < FOLLOW_PERIOD)
        {
            return;
        }
        self.last_follow_step = Some(now);
        let Some(leader_id) = self.swarm.leader else {
            return;
        };
        let Some(leader) = ctx
            .vehicles
            .iter()
            .find(|v| v.target().is_some_and(|t| t.sysid == leader_id))
        else {
            return;
        };
        let followers: Vec<u8> = self
            .swarm
            .vehicles
            .iter()
            .map(|v| v.sysid)
            .filter(|s| *s != leader_id)
            .collect();
        let offsets = slot_offsets(self.swarm.formation, &followers, self.swarm.spacing_m);
        let swarm = Self::swarm_of(&ctx.vehicles);
        match swarm.follow_leader_step(&leader.state(), &offsets) {
            Ok(targets) => {
                for t in targets {
                    self.slot_targets.insert(t.sysid, (t.lat, t.lon));
                }
            }
            Err(e) => log::debug!("swarm follow: {e}"),
        }
    }

    // ---------------------------------------------------------------------------------------
    // geotag

    fn geotag_load(&mut self, log: String, folder: String, ctx: &mut HookContext<'_>) {
        if self.geo_rx.is_some() {
            ctx.result("Geotag", false, "already loading");
            return;
        }
        let (tx, rx) = crossbeam_channel::bounded(1);
        let (l2, f2) = (PathBuf::from(&log), PathBuf::from(&folder));
        let spawned = std::thread::Builder::new()
            .name("mp:geotag-load".into())
            .spawn(move || {
                let _ = tx.send(load_geotag_data(&l2, &f2));
            });
        match spawned {
            Ok(_) => {
                self.geotag.busy = true;
                self.geotag.log = Some(log);
                self.geotag.folder = Some(folder);
                self.geotag.exported = None;
                self.geo_rx = Some(rx);
            }
            Err(e) => ctx.result("Geotag", false, e.to_string()),
        }
    }

    fn geotag_recompute(&mut self) {
        let d = &self.geo_data;
        self.geo_tags = match self.geotag.mode {
            GeotagMatch::Sequential => geotag::match_cam(&d.photos, &d.cams, MatchMode::Sequential),
            GeotagMatch::ByTime => geotag::match_cam(
                &d.photos,
                &d.cams,
                MatchMode::ByTime {
                    offset: self.geotag.offset_s,
                    tolerance: TIME_TOLERANCE_S,
                },
            ),
            GeotagMatch::ByTrack => {
                geotag::geotag_by_track(&d.photos, &d.track, self.geotag.offset_s)
            }
        };
        self.geotag.rows = geotag_rows(&d.photos, &self.geo_tags);
        self.geotag.cam_events = d.cams.len();
        self.geotag.photos = d.photos.len();
    }

    fn geotag_tick(&mut self, ctx: &mut HookContext<'_>) {
        let Some(rx) = &self.geo_rx else { return };
        match rx.try_recv() {
            Ok(Ok(d)) => {
                self.geo_data = d;
                self.geotag.estimated_offset_s =
                    geotag::estimate_offset(&self.geo_data.photos, &self.geo_data.cams);
                self.geotag_recompute();
                let text = format!(
                    "{} photos, {} CAM events, {} GPS samples",
                    self.geotag.photos,
                    self.geotag.cam_events,
                    self.geo_data.track.len()
                );
                ctx.result("Geotag", true, text);
            }
            Ok(Err(e)) => ctx.result("Geotag", false, e),
            Err(TryRecvError::Empty) => return,
            Err(TryRecvError::Disconnected) => ctx.result("Geotag", false, "loader thread ended"),
        }
        self.geotag.busy = false;
        self.geo_rx = None;
    }

    fn geotag_export(&mut self, dest: String, ctx: &mut HookContext<'_>) {
        if self.geo_tags.is_empty() {
            ctx.result("Geotag export", false, "nothing matched yet");
            return;
        }
        let mut path = PathBuf::from(&dest);
        if dest.is_empty() {
            path = self
                .geotag
                .folder
                .as_ref()
                .map(PathBuf::from)
                .unwrap_or_default();
        }
        if path.is_dir() || dest.is_empty() {
            path = path.join("location.txt");
        }
        let text = format!(
            "#name latitude/Y longitude/X height/Z yaw\n{}",
            geotag::to_location_txt(&self.geo_tags)
        );
        match std::fs::write(&path, text) {
            Ok(()) => {
                let p = path.display().to_string();
                self.geotag.exported = Some(p.clone());
                ctx.result("Geotag export", true, p);
            }
            Err(e) => ctx.result("Geotag export", false, format!("{}: {e}", path.display())),
        }
    }
}

/// mp-app formation → mp-core shape.
pub fn formation_shape(f: Formation) -> FormationShape {
    match f {
        Formation::LineAbreast => FormationShape::LineAbreast,
        Formation::Column => FormationShape::Column,
        Formation::Vee => FormationShape::Vee,
        Formation::Ring => FormationShape::Ring,
    }
}

/// Followers (sorted sysids) → formation slot per sysid.
pub fn slot_offsets(
    f: Formation,
    followers: &[u8],
    spacing_m: f32,
) -> BTreeMap<u8, FormationOffset> {
    let spacing = if spacing_m.is_finite() && spacing_m > 0.5 {
        f64::from(spacing_m)
    } else {
        10.0
    };
    let offs = mp_core::swarm::formation_offsets(formation_shape(f), followers.len(), spacing);
    followers.iter().copied().zip(offs).collect()
}

/// One row per photo (unmatched photos keep `matched = false`).
pub fn geotag_rows(photos: &[Photo], tags: &[GeoTag]) -> Vec<GeotagRow> {
    let by_name: BTreeMap<&str, &GeoTag> = tags.iter().map(|t| (t.photo.as_str(), t)).collect();
    let mut rows: Vec<GeotagRow> = photos
        .iter()
        .map(|p| match by_name.get(p.name.as_str()) {
            Some(t) => GeotagRow {
                file: p.name.clone(),
                photo_time_s: p.time,
                matched: true,
                lat: t.lat,
                lon: t.lon,
                alt_m: t.alt_msl,
                yaw_deg: t.yaw as f32,
                pitch_deg: t.pitch as f32,
                roll_deg: t.roll as f32,
            },
            None => GeotagRow {
                file: p.name.clone(),
                photo_time_s: p.time,
                ..Default::default()
            },
        })
        .collect();
    rows.sort_by(|a, b| a.photo_time_s.total_cmp(&b.photo_time_s));
    rows
}

/// CAM/TRIG events and the GPS track from a dataflash log, photos (EXIF time) from a folder.
pub fn load_geotag_data(log: &Path, folder: &Path) -> Result<GeotagData, String> {
    let data = mp_logs::load(log).map_err(|e| format!("{}: {e}", log.display()))?;
    let (cams, track) = log_cams_and_track(&data);
    let photos = photos_in(folder)?;
    if photos.is_empty() {
        return Err(format!("no JPEG photos in {}", folder.display()));
    }
    Ok(GeotagData {
        cams,
        track,
        photos,
    })
}

fn table_rows(t: &mp_logs::MessageTable) -> Vec<BTreeMap<String, f64>> {
    (0..t.len())
        .map(|i| {
            let mut m: BTreeMap<String, f64> = t
                .format
                .columns
                .iter()
                .filter_map(|c| t.num(c).and_then(|v| v.get(i)).map(|v| (c.clone(), *v)))
                .collect();
            if let Some(us) = t.time_us.get(i) {
                m.entry("TimeUS".into()).or_insert(*us as f64);
            }
            m
        })
        .collect()
}

/// Extract camera events and the GPS track (unix seconds) from a parsed log.
pub fn log_cams_and_track(data: &mp_logs::LogData) -> (Vec<CamEvent>, Vec<TrackSample>) {
    let gps = data.table("GPS").map(table_rows).unwrap_or_default();
    let mut boot_unix = None;
    let mut track = Vec::new();
    for g in &gps {
        let (Some(wk), Some(ms), Some(lat), Some(lon)) =
            (g.get("GWk"), g.get("GMS"), g.get("Lat"), g.get("Lng"))
        else {
            continue;
        };
        if *wk <= 0.0 || (*lat == 0.0 && *lon == 0.0) {
            continue;
        }
        let t = geotag::gps_to_unix(*wk as u32, *ms);
        if boot_unix.is_none() {
            boot_unix = g.get("TimeUS").map(|us| t - us / 1e6);
        }
        track.push(TrackSample {
            time: t,
            lat: *lat,
            lon: *lon,
            alt_msl: g.get("Alt").copied().unwrap_or(0.0),
            yaw: g.get("GCrs").copied().unwrap_or(0.0),
        });
    }
    let mut msgs: Vec<(&str, BTreeMap<String, f64>)> = Vec::new();
    for name in ["CAM", "TRIG"] {
        if let Some(t) = data.table(name) {
            msgs.extend(table_rows(t).into_iter().map(|r| (name, r)));
        }
    }
    let cams = geotag::cam_events_from_log(msgs.iter().map(|(n, m)| (*n, m)), boot_unix);
    (cams, track)
}

/// JPEGs in `folder` with their capture time (EXIF DateTimeOriginal as UTC, else file mtime).
pub fn photos_in(folder: &Path) -> Result<Vec<Photo>, String> {
    let rd = std::fs::read_dir(folder).map_err(|e| format!("{}: {e}", folder.display()))?;
    let mut out = Vec::new();
    for e in rd.flatten() {
        let p = e.path();
        let ext = p
            .extension()
            .map(|x| x.to_string_lossy().to_lowercase())
            .unwrap_or_default();
        if ext != "jpg" && ext != "jpeg" {
            continue;
        }
        let mut head = Vec::new();
        if let Ok(f) = std::fs::File::open(&p) {
            let _ = f.take(256 * 1024).read_to_end(&mut head);
        }
        let time = exif_datetime_original(&head).or_else(|| {
            e.metadata()
                .ok()
                .and_then(|m| m.modified().ok())
                .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
                .map(|d| d.as_secs_f64())
        });
        if let Some(time) = time {
            out.push(Photo {
                name: e.file_name().to_string_lossy().to_string(),
                time,
            });
        }
    }
    out.sort_by(|a, b| a.time.total_cmp(&b.time));
    Ok(out)
}

/// EXIF DateTimeOriginal (tag 0x9003, else DateTime 0x0132) of a JPEG, as unix seconds (assumed UTC).
pub fn exif_datetime_original(jpeg: &[u8]) -> Option<f64> {
    if jpeg.get(..2)? != [0xFF, 0xD8] {
        return None;
    }
    let mut i = 2;
    while i + 4 <= jpeg.len() {
        if jpeg[i] != 0xFF {
            return None;
        }
        let marker = jpeg[i + 1];
        let len = usize::from(u16::from_be_bytes([jpeg[i + 2], jpeg[i + 3]]));
        if marker == 0xE1 && jpeg.get(i + 4..i + 10) == Some(b"Exif\0\0") {
            let tiff = jpeg.get(i + 10..(i + 2 + len).min(jpeg.len()))?;
            return parse_tiff_datetime(tiff);
        }
        if marker == 0xDA {
            return None;
        }
        i += 2 + len;
    }
    None
}

fn parse_tiff_datetime(t: &[u8]) -> Option<f64> {
    let le = match t.get(..2)? {
        b"II" => true,
        b"MM" => false,
        _ => return None,
    };
    let u16_at = |o: usize| {
        t.get(o..o + 2).map(|b| {
            if le {
                u16::from_le_bytes([b[0], b[1]])
            } else {
                u16::from_be_bytes([b[0], b[1]])
            }
        })
    };
    let u32_at = |o: usize| {
        t.get(o..o + 4).map(|b| {
            if le {
                u32::from_le_bytes([b[0], b[1], b[2], b[3]])
            } else {
                u32::from_be_bytes([b[0], b[1], b[2], b[3]])
            }
        })
    };
    // (tag → value offset) of one IFD
    let ifd = |off: usize| -> Vec<(u16, u32, u32)> {
        let n = u16_at(off).unwrap_or(0) as usize;
        (0..n.min(512))
            .filter_map(|k| {
                let e = off + 2 + k * 12;
                Some((u16_at(e)?, u32_at(e + 4)?, u32_at(e + 8)?))
            })
            .collect()
    };
    let ascii = |count: u32, off: u32| -> Option<String> {
        let (o, n) = (off as usize, count as usize);
        t.get(o..o + n).map(|b| {
            b.iter()
                .take_while(|c| **c != 0)
                .map(|c| *c as char)
                .collect()
        })
    };
    let ifd0 = ifd(u32_at(4)? as usize);
    let mut stamp = None;
    if let Some((_, _, sub)) = ifd0.iter().find(|(tag, _, _)| *tag == 0x8769) {
        stamp = ifd(*sub as usize)
            .iter()
            .find(|(tag, _, _)| *tag == 0x9003)
            .and_then(|(_, c, o)| ascii(*c, *o));
    }
    let s = stamp.or_else(|| {
        ifd0.iter()
            .find(|(tag, _, _)| *tag == 0x0132)
            .and_then(|(_, c, o)| ascii(*c, *o))
    })?;
    parse_exif_stamp(&s)
}

/// `YYYY:MM:DD HH:MM:SS` → unix seconds (UTC).
pub fn parse_exif_stamp(s: &str) -> Option<f64> {
    let n: Vec<i64> = s
        .split([':', ' '])
        .filter(|x| !x.is_empty())
        .map(|x| x.trim().parse().ok())
        .collect::<Option<_>>()?;
    let [y, mo, d, h, mi, se] = n.get(..6)? else {
        return None;
    };
    if !(1..=12).contains(mo) || !(1..=31).contains(d) || *y < 1970 {
        return None;
    }
    // days from civil (Howard Hinnant)
    let (y2, m2) = if *mo <= 2 {
        (y - 1, mo + 9)
    } else {
        (*y, mo - 3)
    };
    let era = y2.div_euclid(400);
    let yoe = y2 - era * 400;
    let doy = (153 * m2 + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    let days = era * 146_097 + doe - 719_468;
    Some((days * 86_400 + h * 3600 + mi * 60 + se) as f64)
}

/// Background reader for an NMEA GPS on a serial port or UDP socket.
fn spawn_nmea_reader(src: &NmeaSource, stop: Arc<AtomicBool>) -> Result<Receiver<Vec<u8>>, String> {
    let (tx, rx) = crossbeam_channel::bounded(256);
    let spawned = match src.clone() {
        NmeaSource::Serial { port, baud } => {
            if port.is_empty() {
                return Err("choose the GPS serial port".into());
            }
            let mut p = mp_hw::port::open_serial(&port, baud, Duration::from_millis(200))
                .map_err(|e| format!("{port}: {e}"))?;
            std::thread::Builder::new()
                .name("mp:nmea-serial".into())
                .spawn(move || {
                    let mut buf = [0u8; 512];
                    while !stop.load(Ordering::Relaxed) {
                        match p.read(&mut buf) {
                            Ok(0) => {}
                            Ok(n) => {
                                if tx.send(buf[..n].to_vec()).is_err() {
                                    return;
                                }
                            }
                            Err(e)
                                if e.kind() == std::io::ErrorKind::TimedOut
                                    || e.kind() == std::io::ErrorKind::WouldBlock => {}
                            Err(_) => return,
                        }
                    }
                })
        }
        NmeaSource::Udp { port } => {
            let sock = std::net::UdpSocket::bind(("0.0.0.0", port))
                .map_err(|e| format!("UDP {port}: {e}"))?;
            sock.set_read_timeout(Some(Duration::from_millis(200)))
                .map_err(|e| e.to_string())?;
            std::thread::Builder::new()
                .name("mp:nmea-udp".into())
                .spawn(move || {
                    let mut buf = [0u8; 2048];
                    while !stop.load(Ordering::Relaxed) {
                        if let Ok((n, _)) = sock.recv_from(&mut buf) {
                            if tx.send(buf[..n].to_vec()).is_err() {
                                return;
                            }
                        }
                    }
                })
        }
    };
    spawned.map(|_| rx).map_err(|e| e.to_string())
}

impl BackendHook for ToolsHook {
    fn name(&self) -> &str {
        "tools"
    }

    fn handles(&self, cmd: &Command) -> bool {
        use Command as C;
        matches!(
            cmd,
            C::FollowMeStart(_)
                | C::FollowMeStop
                | C::SwarmSetLeader(_)
                | C::SwarmSetFormation { .. }
                | C::SwarmFollow(_)
                | C::SwarmArmAll(_)
                | C::SwarmSetModeAll(_)
                | C::SwarmTakeoffAll(_)
                | C::GeotagLoad { .. }
                | C::GeotagEstimateOffset
                | C::GeotagSetOffset(_)
                | C::GeotagSetMode(_)
                | C::GeotagExport(_)
                | C::NmeaOutStart(_)
                | C::NmeaOutStop
        )
    }

    fn handle(&mut self, cmd: Command, ctx: &mut HookContext<'_>) {
        use Command as C;
        let vehicles = ctx.vehicles.clone();
        match cmd {
            C::FollowMeStart(cfg) => self.follow_start(cfg, ctx),
            C::FollowMeStop => {
                if self.follow.is_some() {
                    self.follow_last = self.follow_status();
                    self.follow_last.active = false;
                }
                self.follow = None;
            }
            C::SwarmSetLeader(s) => {
                self.swarm.leader = Some(s);
                self.slot_targets.clear();
            }
            C::SwarmSetFormation {
                formation,
                spacing_m,
            } => {
                self.swarm.formation = formation;
                self.swarm.spacing_m = spacing_m;
                self.slot_targets.clear();
            }
            C::SwarmFollow(on) => {
                if on && self.swarm.leader.is_none() {
                    ctx.result("Swarm follow", false, "choose a leader first");
                    return;
                }
                if on {
                    // followers fly guided targets
                    let leader = self.swarm.leader;
                    for v in vehicles
                        .iter()
                        .filter(|v| v.target().map(|t| t.sysid) != leader)
                    {
                        drop(v.commands().set_mode("Guided"));
                    }
                }
                self.swarm.following = on;
                self.last_follow_step = None;
            }
            C::SwarmArmAll(arm) => {
                let what = if arm { "Arm all" } else { "Disarm all" };
                self.swarm_job(what, &vehicles, ctx, move |s| {
                    if arm {
                        s.arm_all(false, Duration::from_secs(5))
                    } else {
                        s.disarm_all(false, Duration::from_secs(5))
                    }
                });
            }
            C::SwarmSetModeAll(mode) => {
                let vt = vehicles
                    .first()
                    .map(|v| crate::convert::app_vehicle_type(v.state().vehicle_type))
                    .unwrap_or_default();
                let Some(n) = crate::convert::mode_number(vt, &mode) else {
                    ctx.result("Set mode all", false, format!("unknown mode {mode}"));
                    return;
                };
                self.swarm_job("Set mode all", &vehicles, ctx, move |s| {
                    s.set_mode_all(n, Duration::from_secs(5))
                });
            }
            C::SwarmTakeoffAll(alt) => {
                if !(alt.is_finite() && alt > 0.0) {
                    ctx.result("Takeoff all", false, "invalid altitude");
                    return;
                }
                self.swarm_job("Takeoff all", &vehicles, ctx, move |s| {
                    s.takeoff_all(alt, Duration::from_secs(5))
                });
            }
            C::GeotagLoad { log, folder } => self.geotag_load(log, folder, ctx),
            C::GeotagEstimateOffset => {
                match geotag::estimate_offset(&self.geo_data.photos, &self.geo_data.cams) {
                    Some(o) => {
                        self.geotag.estimated_offset_s = Some(o);
                        self.geotag.offset_s = o;
                        self.geotag_recompute();
                        ctx.result("Geotag offset", true, format!("{o:.1} s"));
                    }
                    None => ctx.result("Geotag offset", false, "need photos and CAM events"),
                }
            }
            C::GeotagSetOffset(o) => {
                if o.is_finite() {
                    self.geotag.offset_s = o;
                    self.geotag_recompute();
                }
            }
            C::GeotagSetMode(m) => {
                self.geotag.mode = m;
                self.geotag_recompute();
            }
            C::GeotagExport(dest) => self.geotag_export(dest, ctx),
            C::NmeaOutStart(target) => {
                self.nmea_out = None;
                match spawn_nmea_writer(&target) {
                    Ok(run) => {
                        self.nmea_out = Some(run);
                        ctx.result(
                            "NMEA output",
                            true,
                            format!("sending to {}", target.describe()),
                        );
                    }
                    Err(e) => {
                        self.nmea_out_last = NmeaOutStatus {
                            active: false,
                            target: Some(target),
                            sentences_sent: 0,
                            error: Some(e.clone()),
                        };
                        ctx.result("NMEA output", false, e);
                    }
                }
            }
            C::NmeaOutStop => {
                if self.nmea_out.is_some() {
                    self.nmea_out_last = self.nmea_out_status();
                    self.nmea_out_last.active = false;
                }
                self.nmea_out = None;
            }
            _ => {}
        }
    }

    fn tick(&mut self, ctx: &mut HookContext<'_>) {
        self.follow_tick(ctx);
        self.swarm_tick(ctx);
        self.geotag_tick(ctx);
        self.nmea_out_tick(ctx);
    }

    fn fill_snapshot(&self, snap: &mut BackendSnapshot) {
        snap.follow_me = self.follow_status();
        snap.swarm = self.swarm.clone();
        snap.geotag = self.geotag.clone();
        snap.nmea_out = self.nmea_out_status();
    }

    fn on_link_changed(&mut self, connected: bool) {
        if !connected {
            self.swarm.following = false;
            self.follow = None;
        }
    }

    fn shutdown(&mut self) {
        self.follow = None;
        self.nmea_out = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exif_parsing() {
        assert_eq!(parse_exif_stamp("1970:01:01 00:00:10"), Some(10.0));
        assert_eq!(
            parse_exif_stamp("2024:03:01 12:00:00"),
            Some(1_709_294_400.0)
        );
        assert_eq!(parse_exif_stamp("garbage"), None);
        assert_eq!(parse_exif_stamp("2024:13:01 00:00:00"), None);
        // minimal JPEG: SOI, APP1 Exif with IFD0 → ExifIFD → DateTimeOriginal (little-endian)
        let stamp = b"2024:03:01 12:00:00\0";
        let mut tiff = Vec::new();
        tiff.extend_from_slice(b"II*\0");
        tiff.extend_from_slice(&8u32.to_le_bytes());
        // IFD0 @8: 1 entry (ExifIFD pointer → 26)
        tiff.extend_from_slice(&1u16.to_le_bytes());
        tiff.extend_from_slice(&0x8769u16.to_le_bytes());
        tiff.extend_from_slice(&4u16.to_le_bytes());
        tiff.extend_from_slice(&1u32.to_le_bytes());
        tiff.extend_from_slice(&26u32.to_le_bytes());
        tiff.extend_from_slice(&0u32.to_le_bytes());
        // Exif IFD @26: DateTimeOriginal ASCII x20 @44
        tiff.extend_from_slice(&1u16.to_le_bytes());
        tiff.extend_from_slice(&0x9003u16.to_le_bytes());
        tiff.extend_from_slice(&2u16.to_le_bytes());
        tiff.extend_from_slice(&20u32.to_le_bytes());
        tiff.extend_from_slice(&44u32.to_le_bytes());
        tiff.extend_from_slice(&0u32.to_le_bytes());
        tiff.extend_from_slice(stamp);
        let mut jpg = vec![0xFF, 0xD8, 0xFF, 0xE1];
        jpg.extend_from_slice(&((tiff.len() + 8) as u16).to_be_bytes());
        jpg.extend_from_slice(b"Exif\0\0");
        jpg.extend_from_slice(&tiff);
        jpg.extend_from_slice(&[0xFF, 0xD9]);
        assert_eq!(exif_datetime_original(&jpg), Some(1_709_294_400.0));
        assert_eq!(exif_datetime_original(&[0xFF, 0xD8, 0xFF]), None);
        assert_eq!(exif_datetime_original(b"not a jpeg"), None);
    }

    #[test]
    fn formations_and_rows() {
        let o = slot_offsets(Formation::Column, &[2, 3], 5.0);
        assert_eq!(o.len(), 2);
        assert!(o[&2].forward_m < 0.0 && o[&3].forward_m < o[&2].forward_m);
        assert_eq!(slot_offsets(Formation::Ring, &[], 5.0).len(), 0);
        for f in Formation::ALL {
            let _ = formation_shape(f);
        }
        let photos = vec![
            Photo {
                name: "b.jpg".into(),
                time: 20.0,
            },
            Photo {
                name: "a.jpg".into(),
                time: 10.0,
            },
        ];
        let tags = vec![GeoTag {
            photo: "a.jpg".into(),
            lat: 1.0,
            lon: 2.0,
            alt_msl: 3.0,
            alt_rel: None,
            roll: 0.0,
            pitch: 0.0,
            yaw: 90.0,
            cam_index: Some(0),
            time_error: 0.0,
        }];
        let rows = geotag_rows(&photos, &tags);
        assert_eq!(rows[0].file, "a.jpg");
        assert!(rows[0].matched && !rows[1].matched);
        assert_eq!(rows[0].yaw_deg, 90.0);
    }

    fn run(
        h: &mut ToolsHook,
        ev: &mut Vec<mp_app::backend::BackendEvent>,
        f: impl FnOnce(&mut ToolsHook, &mut HookContext<'_>),
    ) {
        let (mut at, mut dc) = (None, false);
        let mut ctx = HookContext {
            vehicle: None,
            vehicles: Vec::new(),
            transport: None,
            time_s: 0.0,
            events: ev,
            attach: &mut at,
            disconnect: &mut dc,
        };
        f(h, &mut ctx);
    }

    #[test]
    fn commands_without_vehicles_and_geotag_flow() {
        let mut h = ToolsHook::new();
        let mut ev = Vec::new();
        for c in [
            Command::FollowMeStart(FollowMeConfig::default()),
            Command::SwarmFollow(true),
            Command::SwarmArmAll(true),
            Command::SwarmTakeoffAll(10.0),
            Command::GeotagEstimateOffset,
            Command::GeotagExport(String::new()),
        ] {
            assert!(h.handles(&c));
            run(&mut h, &mut ev, |h, ctx| h.handle(c.clone(), ctx));
        }
        assert_eq!(
            ev.iter()
                .filter(|e| matches!(
                    e,
                    mp_app::backend::BackendEvent::CommandResult { ok: false, .. }
                ))
                .count(),
            6
        );
        assert!(!h.handles(&Command::Land));
        run(&mut h, &mut ev, |h, ctx| {
            h.handle(
                Command::SwarmSetFormation {
                    formation: Formation::Vee,
                    spacing_m: 7.0,
                },
                ctx,
            )
        });
        run(&mut h, &mut ev, |h, ctx| {
            h.handle(Command::SwarmSetLeader(1), ctx)
        });
        run(&mut h, &mut ev, |h, ctx| {
            h.handle(Command::FollowMeStop, ctx)
        });
        let mut snap = BackendSnapshot::default();
        h.fill_snapshot(&mut snap);
        assert_eq!(snap.swarm.formation, Formation::Vee);
        assert_eq!(snap.swarm.leader, Some(1));
        assert!(!snap.follow_me.active);

        // geotag: in-memory data, sequential + by-time matching and export
        h.geo_data = GeotagData {
            cams: (0..3)
                .map(|i| CamEvent {
                    time: 1000.0 + f64::from(i) * 5.0,
                    lat: 10.0 + f64::from(i),
                    lon: 20.0,
                    alt_msl: 100.0,
                    alt_rel: None,
                    roll: 0.0,
                    pitch: 0.0,
                    yaw: 0.0,
                })
                .collect(),
            track: Vec::new(),
            photos: (0..3)
                .map(|i| Photo {
                    name: format!("p{i}.jpg"),
                    time: 900.0 + f64::from(i) * 5.0,
                })
                .collect(),
        };
        run(&mut h, &mut ev, |h, ctx| {
            h.handle(Command::GeotagEstimateOffset, ctx)
        });
        assert_eq!(h.geotag.offset_s, 100.0);
        assert_eq!(h.geotag.rows.iter().filter(|r| r.matched).count(), 3);
        run(&mut h, &mut ev, |h, ctx| {
            h.handle(Command::GeotagSetMode(GeotagMatch::ByTime), ctx)
        });
        assert_eq!(h.geotag.rows.iter().filter(|r| r.matched).count(), 3);
        run(&mut h, &mut ev, |h, ctx| {
            h.handle(Command::GeotagSetOffset(0.0), ctx)
        });
        assert_eq!(h.geotag.rows.iter().filter(|r| r.matched).count(), 0);
        run(&mut h, &mut ev, |h, ctx| {
            h.handle(Command::GeotagSetOffset(100.0), ctx)
        });
        let dir = std::env::temp_dir().join(format!("mp-geotag-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        run(&mut h, &mut ev, |h, ctx| {
            h.handle(
                Command::GeotagExport(dir.to_string_lossy().to_string()),
                ctx,
            )
        });
        let txt = std::fs::read_to_string(dir.join("location.txt")).unwrap();
        assert_eq!(txt.lines().count(), 4, "{txt}");
        // loading a missing log fails cleanly on the loader thread
        run(&mut h, &mut ev, |h, ctx| {
            h.handle(
                Command::GeotagLoad {
                    log: "/nonexistent.bin".into(),
                    folder: dir.to_string_lossy().to_string(),
                },
                ctx,
            )
        });
        let t0 = Instant::now();
        while h.geo_rx.is_some() && t0.elapsed() < Duration::from_secs(10) {
            run(&mut h, &mut ev, |h, ctx| h.tick(ctx));
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(!h.geotag.busy);
        assert!(matches!(
            ev.last(),
            Some(mp_app::backend::BackendEvent::CommandResult { ok: false, .. })
        ));
        let _ = std::fs::remove_dir_all(&dir);
        assert!(photos_in(Path::new("/nonexistent-dir")).is_err());
    }
}
