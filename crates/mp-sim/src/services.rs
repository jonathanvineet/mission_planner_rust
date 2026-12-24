//! GCS-facing services of [`SimServer`] beyond telemetry/params/missions: MAVLink FTP, DataFlash log
//! list/download, onboard calibrations, motor test, camera, ADS-B traffic, vehicle-side terrain
//! requests — and [`SimFleet`], several simulated vehicles with distinct system ids on one link.

use std::collections::BTreeMap;
use std::sync::Arc;

use mavlink::dialects::ardupilotmega::*;
use mp_mavlink::{Frame, MavTransport};

use crate::calibration::{self, AccelCalStep, MagCalOutput};
use crate::dataflash;
use crate::ftp::{self, FtpPayload, FtpServer, VirtualFs};
use crate::geo::{Lla, deg_to_e7, e7_to_deg, sat_i16, sat_i32, sat_u16};
use crate::params::ParamType;
use crate::server::SimServer;
use crate::sim::{Sim, SimConfig};

/// LOG_DATA payload size.
pub const LOG_CHUNK: usize = 90;
/// LOG_DATA messages sent per server tick while a download runs.
pub const LOG_PACKETS_PER_TICK: usize = 64;
/// Terrain grid: 8 x 7 blocks of 4 x 4 points (ArduPilot `TERRAIN_GRID_BLOCK_*`).
pub const TERRAIN_BLOCKS: u8 = 56;

#[derive(Debug, Clone)]
struct LogXfer {
    id: u16,
    data: Arc<Vec<u8>>,
    ofs: usize,
    end: usize,
}

/// Terrain grid the vehicle is asking the GCS for.
#[derive(Debug, Clone, PartialEq)]
pub struct TerrainGrid {
    pub sw_corner: Lla,
    pub spacing: u16,
    /// Received 4x4 blocks by gridbit (heights m AMSL).
    pub blocks: BTreeMap<u8, [i16; 16]>,
}

impl TerrainGrid {
    pub fn mask(&self) -> u64 {
        self.blocks.keys().fold(0u64, |m, b| m | (1u64 << b))
    }
    pub fn complete(&self) -> bool {
        self.blocks.len() >= usize::from(TERRAIN_BLOCKS)
    }
    /// North/east offset (m) of point `i` (0..16) of block `gridbit` from the SW corner.
    pub fn point_offset(gridbit: u8, i: usize, spacing: u16) -> (f64, f64) {
        let bx = usize::from(gridbit / 8) * 4 + i / 4;
        let by = usize::from(gridbit % 8) * 4 + i % 4;
        (
            bx as f64 * f64::from(spacing),
            by as f64 * f64::from(spacing),
        )
    }
    /// Height (m AMSL) from received data nearest to a NED offset from the corner, if loaded.
    pub fn height_at(&self, n: f64, e: f64) -> Option<f64> {
        let sp = f64::from(self.spacing.max(1));
        let (x, y) = ((n / sp).round(), (e / sp).round());
        if x < 0.0 || y < 0.0 || x >= 28.0 || y >= 32.0 {
            return None;
        }
        let (x, y) = (x as usize, y as usize);
        let gridbit = u8::try_from((x / 4) * 8 + y / 4).ok()?;
        let block = self.blocks.get(&gridbit)?;
        Some(f64::from(*block.get((x % 4) * 4 + y % 4)?))
    }
}

/// State of the services.
#[derive(Debug, Default)]
pub struct Services {
    pub ftp: FtpServer,
    ftp_ready: bool,
    logs_published: usize,
    log_xfer: Option<LogXfer>,
    pub terrain: Option<TerrainGrid>,
    next_terrain_req: f64,
    next_adsb: f64,
}

/// FILE_TRANSFER_PROTOCOL message from an [`FtpPayload`].
pub fn ftp_message(target_system: u8, target_component: u8, p: &FtpPayload) -> MavMessage {
    MavMessage::FILE_TRANSFER_PROTOCOL(FILE_TRANSFER_PROTOCOL_DATA {
        target_network: 0,
        target_system,
        target_component,
        payload: p.encode(),
    })
}

/// Name of log `id` in `APM/LOGS`.
pub fn log_file_name(id: usize) -> String {
    format!("{id:08}.BIN")
}

/// param.pck entries for a parameter store.
pub fn pck_entries(sim: &Sim) -> Vec<(String, f32, u8, Option<f32>)> {
    let defaults = crate::params::ParamStore::new();
    let mut v: Vec<(String, f32, u8, Option<f32>)> = sim
        .params
        .iter()
        .map(|p| {
            let t = match p.ptype {
                ParamType::Int8 => 1,
                ParamType::Int16 => 2,
                ParamType::Int32 => 3,
                ParamType::Real32 => 4,
            };
            (p.name.clone(), p.value, t, defaults.get(&p.name))
        })
        .collect();
    v.sort_by(|a, b| a.0.cmp(&b.0));
    v
}

impl SimServer {
    /// Requests handled by the services; returns true when consumed.
    pub(crate) fn service_handle(&mut self, f: &Frame) -> bool {
        let src = (
            u8::try_from(f.header.system_id).unwrap_or(u8::MAX),
            f.header.component_id,
        );
        match &f.msg {
            MavMessage::FILE_TRANSFER_PROTOCOL(d) if self.for_us(d.target_system) => {
                self.gcs = src;
                self.ensure_ftp();
                let Some(req) = FtpPayload::decode(&d.payload) else {
                    return true;
                };
                let entries = pck_entries(&self.sim);
                let pck = move |defaults: bool| ftp::build_param_pck(&entries, defaults);
                let out = self.svc.ftp.handle(&req, &pck);
                for p in out {
                    self.send(ftp_message(src.0, src.1, &p));
                }
                true
            }
            MavMessage::LOG_REQUEST_LIST(d) if self.for_us(d.target_system) => {
                self.gcs = src;
                let n = self.sim.recorder.logs().len();
                let num = u16::try_from(n).unwrap_or(u16::MAX);
                if n == 0 {
                    self.send(MavMessage::LOG_ENTRY(LOG_ENTRY_DATA {
                        id: 0,
                        num_logs: 0,
                        last_log_num: 0,
                        ..Default::default()
                    }));
                    return true;
                }
                let start = usize::from(d.start.max(1));
                let end = usize::from(d.end).min(n);
                for id in start..=end {
                    let size = self
                        .sim
                        .recorder
                        .logs()
                        .get(id - 1)
                        .map(|l| l.len())
                        .unwrap_or(0);
                    let t0 = self.sim.recorder.start_time(id).unwrap_or(0.0);
                    self.send(MavMessage::LOG_ENTRY(LOG_ENTRY_DATA {
                        time_utc: 1_767_225_600u32.saturating_add(t0 as u32),
                        size: u32::try_from(size).unwrap_or(u32::MAX),
                        id: u16::try_from(id).unwrap_or(u16::MAX),
                        num_logs: num,
                        last_log_num: num,
                    }));
                }
                true
            }
            MavMessage::LOG_REQUEST_DATA(d) if self.for_us(d.target_system) => {
                self.gcs = src;
                let Some(log) = usize::from(d.id)
                    .checked_sub(1)
                    .and_then(|i| self.sim.recorder.logs().get(i))
                    .cloned()
                else {
                    self.send(MavMessage::LOG_DATA(LOG_DATA_DATA {
                        ofs: d.ofs,
                        id: d.id,
                        count: 0,
                        data: [0; 90],
                    }));
                    return true;
                };
                let ofs = (d.ofs as usize).min(log.len());
                let end = ofs.saturating_add(d.count as usize).min(log.len());
                self.svc.log_xfer = Some(LogXfer {
                    id: d.id,
                    data: log,
                    ofs,
                    end,
                });
                self.pump_logs();
                true
            }
            MavMessage::LOG_ERASE(d) if self.for_us(d.target_system) => {
                self.sim.recorder.erase();
                self.svc.log_xfer = None;
                true
            }
            MavMessage::LOG_REQUEST_END(d) if self.for_us(d.target_system) => {
                self.svc.log_xfer = None;
                true
            }
            MavMessage::TERRAIN_DATA(d) => {
                if let Some(g) = self.svc.terrain.as_mut() {
                    if d.lat == deg_to_e7(g.sw_corner.lat)
                        && d.lon == deg_to_e7(g.sw_corner.lon)
                        && d.grid_spacing == g.spacing
                        && d.gridbit < TERRAIN_BLOCKS
                    {
                        g.blocks.insert(d.gridbit, d.data);
                    }
                }
                true
            }
            MavMessage::TERRAIN_CHECK(d) => {
                let lla = Lla::new(e7_to_deg(d.lat), e7_to_deg(d.lon), 0.0);
                let (pending, loaded) = self.terrain_counts();
                let rel = self.sim.config.home.ned_to(&lla);
                let h = self.terrain_amsl_at(rel.x, rel.y);
                let cur = self.sim.est.global().map(|g| g.alt - h).unwrap_or(0.0);
                self.send(MavMessage::TERRAIN_REPORT(TERRAIN_REPORT_DATA {
                    lat: d.lat,
                    lon: d.lon,
                    terrain_height: h as f32,
                    current_height: cur as f32,
                    spacing: self.terrain_spacing(),
                    pending,
                    loaded,
                }));
                true
            }
            _ => false,
        }
    }

    fn terrain_spacing(&self) -> u16 {
        self.sim.params.i("TERRAIN_SPACING", 100).clamp(1, 1000) as u16
    }

    fn terrain_counts(&self) -> (u16, u16) {
        match &self.svc.terrain {
            Some(g) => {
                let loaded = u16::try_from(g.blocks.len()).unwrap_or(0);
                (u16::from(TERRAIN_BLOCKS).saturating_sub(loaded), loaded)
            }
            None => (0, 0),
        }
    }

    /// Terrain height (m AMSL) at local (n, e): GCS-supplied data if loaded, else the sim's model.
    pub fn terrain_amsl_at(&self, n: f64, e: f64) -> f64 {
        if let Some(g) = &self.svc.terrain {
            let c = self.sim.config.home.ned_to(&g.sw_corner);
            if let Some(h) = g.height_at(n - c.x, e - c.y) {
                return h;
            }
        }
        self.sim.config.home.alt + self.sim.terrain_height(n, e)
    }

    /// The terrain grid requested from / supplied by the GCS.
    pub fn terrain_grid(&self) -> Option<&TerrainGrid> {
        self.svc.terrain.as_ref()
    }

    fn ensure_ftp(&mut self) {
        if !self.svc.ftp_ready {
            self.svc.ftp = FtpServer::new(VirtualFs::ardupilot());
            self.svc.ftp_ready = true;
            self.svc.logs_published = usize::MAX;
        }
        let n = self.sim.recorder.logs().len();
        if n != self.svc.logs_published {
            let files = self
                .sim
                .recorder
                .logs()
                .iter()
                .enumerate()
                .map(|(i, l)| (log_file_name(i + 1), l.clone()))
                .collect();
            self.svc.ftp.fs.sync_dir("APM/LOGS", files);
            self.svc.logs_published = n;
        }
    }

    /// Virtual file system served over FTP (e.g. to pre-load `APM/scripts`).
    pub fn ftp_fs(&mut self) -> &mut VirtualFs {
        self.ensure_ftp();
        &mut self.svc.ftp.fs
    }

    fn pump_logs(&mut self) {
        let Some(mut x) = self.svc.log_xfer.take() else {
            return;
        };
        for _ in 0..LOG_PACKETS_PER_TICK {
            let n = (x.end - x.ofs).min(LOG_CHUNK);
            let mut data = [0u8; 90];
            if let (Some(dst), Some(src)) = (data.get_mut(..n), x.data.get(x.ofs..x.ofs + n)) {
                dst.copy_from_slice(src);
            }
            self.send(MavMessage::LOG_DATA(LOG_DATA_DATA {
                ofs: u32::try_from(x.ofs).unwrap_or(u32::MAX),
                id: x.id,
                count: n as u8,
                data,
            }));
            x.ofs += n;
            if n == 0 || x.ofs >= x.end {
                // a short (or empty) packet marks the end, as on ArduPilot
                if n == LOG_CHUNK && x.end == x.data.len() {
                    self.send(MavMessage::LOG_DATA(LOG_DATA_DATA {
                        ofs: u32::try_from(x.ofs).unwrap_or(u32::MAX),
                        id: x.id,
                        count: 0,
                        data: [0; 90],
                    }));
                }
                return;
            }
        }
        self.svc.log_xfer = Some(x);
    }

    fn send_to_gcs_command(&mut self, command: MavCmd, p1: f32) {
        let (ts, tc) = self.gcs;
        self.send(MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            param1: p1,
            command,
            target_system: ts,
            target_component: tc,
            ..Default::default()
        }));
    }

    /// Commands implemented by the services (None = not ours).
    pub(crate) fn service_command(&mut self, cmd: MavCmd, p: [f32; 7]) -> Option<MavResult> {
        use MavResult::*;
        Some(match cmd {
            MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION => {
                if self.sim.ap.armed {
                    return Some(MAV_RESULT_DENIED);
                }
                let p5 = p[4].round() as i32;
                if p5 == 1 {
                    if let AccelCalStep::Request(pos) = self.sim.accel_cal.start() {
                        self.send_statustext(6, calibration::accel_prompt(pos));
                        self.send_to_gcs_command(MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS, pos as f32);
                    }
                } else if p5 == 2 {
                    let (roll, pitch, _) = self.sim.truth.euler();
                    let _ = self.sim.params.set("AHRS_TRIM_X", roll as f32);
                    let _ = self.sim.params.set("AHRS_TRIM_Y", pitch as f32);
                    self.send_statustext(6, "Trim OK");
                } else if p5 == 4 {
                    self.send_statustext(6, "Simple accel calibration done");
                } else if p[0] > 0.5 {
                    for a in ["X", "Y", "Z"] {
                        let _ = self.sim.params.set(&format!("INS_GYROFFS_{a}"), 0.0012);
                    }
                    self.send_statustext(6, "Gyro calibration complete");
                } else if p[2] > 0.5 {
                    self.send_statustext(6, "Barometer calibration complete");
                }
                MAV_RESULT_ACCEPTED
            }
            MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS => {
                let pos = p[0].round().max(0.0) as u32;
                match self.sim.accel_cal.confirm(pos) {
                    None => MAV_RESULT_DENIED,
                    Some(step) => {
                        match step {
                            AccelCalStep::Request(next) => {
                                self.send_statustext(6, calibration::accel_prompt(next));
                                self.send_to_gcs_command(
                                    MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS,
                                    next as f32,
                                );
                            }
                            AccelCalStep::Success => {
                                for (a, v) in [("X", 0.08f32), ("Y", -0.05), ("Z", 0.11)] {
                                    let _ = self.sim.params.set(&format!("INS_ACCOFFS_{a}"), v);
                                    let _ = self.sim.params.set(&format!("INS_ACCSCAL_{a}"), 1.002);
                                }
                                self.send_statustext(
                                    6,
                                    calibration::accel_prompt(calibration::pos::SUCCESS),
                                );
                                self.send_to_gcs_command(
                                    MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS,
                                    calibration::pos::SUCCESS as f32,
                                );
                            }
                            AccelCalStep::Failed => {
                                self.send_statustext(
                                    3,
                                    calibration::accel_prompt(calibration::pos::FAILED),
                                );
                                self.send_to_gcs_command(
                                    MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS,
                                    calibration::pos::FAILED as f32,
                                );
                            }
                        }
                        MAV_RESULT_ACCEPTED
                    }
                }
            }
            MavCmd::MAV_CMD_DO_START_MAG_CAL => {
                if self.sim.ap.armed {
                    return Some(MAV_RESULT_DENIED);
                }
                let t = self.sim.t + f64::from(p[3].max(0.0));
                self.sim.mag_cal.start(t, p[2] > 0.5);
                MAV_RESULT_ACCEPTED
            }
            MavCmd::MAV_CMD_DO_ACCEPT_MAG_CAL => match self.sim.mag_cal.accept() {
                Some(ofs) => {
                    self.save_compass(ofs);
                    MAV_RESULT_ACCEPTED
                }
                None => MAV_RESULT_FAILED,
            },
            MavCmd::MAV_CMD_DO_CANCEL_MAG_CAL => {
                self.sim.mag_cal.cancel();
                MAV_RESULT_ACCEPTED
            }
            MavCmd::MAV_CMD_DO_MOTOR_TEST => {
                let throttle = match p[1].round() as i32 {
                    0 => f64::from(p[2]) / 100.0,
                    1 => (f64::from(p[2]) - 1000.0) / 1000.0,
                    _ => 0.0,
                };
                let count = p[4].round().max(1.0) as usize;
                let motor = p[0].round().max(0.0) as usize;
                // count > 1 spins motors in sequence; the sim runs the first one
                let _ = count;
                match self.sim.motor_test(motor, throttle, f64::from(p[3])) {
                    Ok(()) => MAV_RESULT_ACCEPTED,
                    Err(e) => {
                        self.send_statustext(3, &e);
                        MAV_RESULT_FAILED
                    }
                }
            }
            MavCmd::MAV_CMD_DO_DIGICAM_CONTROL => {
                if p[4] > 0.5 {
                    self.sim.take_photo();
                }
                MAV_RESULT_ACCEPTED
            }
            MavCmd::MAV_CMD_DO_SET_CAM_TRIGG_DIST => {
                self.sim
                    .camera_command(crate::autopilot::CameraCommand::TriggerDistance(f64::from(
                        p[0],
                    )));
                MAV_RESULT_ACCEPTED
            }
            MavCmd::MAV_CMD_IMAGE_START_CAPTURE => {
                self.sim.take_photo();
                MAV_RESULT_ACCEPTED
            }
            _ => return None,
        })
    }

    fn save_compass(&mut self, ofs: [f32; 3]) {
        for (a, v) in ["X", "Y", "Z"].iter().zip(ofs) {
            let _ = self.sim.params.set(&format!("COMPASS_OFS_{a}"), v);
        }
    }

    /// Periodic service work: log download, calibration progress, ADS-B, terrain requests.
    pub(crate) fn service_tick(&mut self) {
        self.pump_logs();
        let t = self.sim.t;
        for o in self.sim.mag_cal.update(t) {
            match o {
                MagCalOutput::Progress {
                    status,
                    pct,
                    mask,
                    direction,
                } => self.send(MavMessage::MAG_CAL_PROGRESS(MAG_CAL_PROGRESS_DATA {
                    direction_x: direction[0],
                    direction_y: direction[1],
                    direction_z: direction[2],
                    compass_id: 0,
                    cal_mask: 1,
                    cal_status: mag_status(status),
                    attempt: 1,
                    completion_pct: pct,
                    completion_mask: mask,
                })),
                MagCalOutput::Report {
                    status,
                    fitness,
                    offsets,
                    diag,
                    offdiag,
                    autosaved,
                } => {
                    if autosaved {
                        self.save_compass(offsets);
                    }
                    self.send(MavMessage::MAG_CAL_REPORT(MAG_CAL_REPORT_DATA {
                        fitness,
                        ofs_x: offsets[0],
                        ofs_y: offsets[1],
                        ofs_z: offsets[2],
                        diag_x: diag[0],
                        diag_y: diag[1],
                        diag_z: diag[2],
                        offdiag_x: offdiag[0],
                        offdiag_y: offdiag[1],
                        offdiag_z: offdiag[2],
                        compass_id: 0,
                        cal_mask: 1,
                        cal_status: mag_status(status),
                        autosaved: u8::from(autosaved),
                        orientation_confidence: 1.0,
                        scale_factor: 1.0,
                        ..Default::default()
                    }));
                }
            }
        }
        if t >= self.svc.next_adsb && !self.sim.env.traffic.is_empty() {
            self.svc.next_adsb = t + 0.5;
            let home = self.sim.config.home;
            let traffic = self.sim.env.traffic.clone();
            for tr in traffic {
                let p = tr.position(t);
                let lla = home.offset(&nalgebra::Vector3::new(p[0], p[1], p[2]));
                let mut cs = tr.callsign.clone().into_bytes();
                cs.resize(9, 0);
                let mut callsign = [0u8; 9];
                callsign.copy_from_slice(&cs[..9]);
                self.send(MavMessage::ADSB_VEHICLE(ADSB_VEHICLE_DATA {
                    ICAO_address: tr.icao,
                    lat: deg_to_e7(lla.lat),
                    lon: deg_to_e7(lla.lon),
                    altitude: sat_i32(lla.alt * 1000.0),
                    heading: sat_u16(tr.heading_deg() * 100.0),
                    hor_velocity: sat_u16(tr.vel[0].hypot(tr.vel[1]) * 100.0),
                    ver_velocity: sat_i16(-tr.vel[2] * 100.0),
                    flags: AdsbFlags::ADSB_FLAGS_VALID_COORDS
                        | AdsbFlags::ADSB_FLAGS_VALID_ALTITUDE
                        | AdsbFlags::ADSB_FLAGS_VALID_HEADING
                        | AdsbFlags::ADSB_FLAGS_VALID_VELOCITY
                        | AdsbFlags::ADSB_FLAGS_VALID_CALLSIGN
                        | AdsbFlags::ADSB_FLAGS_SIMULATED
                        | AdsbFlags::ADSB_FLAGS_VERTICAL_VELOCITY_VALID,
                    squawk: 1200,
                    altitude_type: AdsbAltitudeType::ADSB_ALTITUDE_TYPE_GEOMETRIC,
                    callsign: callsign.into(),
                    emitter_type: AdsbEmitterType::ADSB_EMITTER_TYPE_LIGHT,
                    tslc: 0,
                }));
            }
        }
        self.terrain_requests();
    }

    fn terrain_requests(&mut self) {
        if !self.gcs_seen
            || self.sim.params.i("TERRAIN_ENABLE", 1) == 0
            || self.sim.t < self.svc.next_terrain_req
        {
            return;
        }
        self.svc.next_terrain_req = self.sim.t + 1.0;
        let sp = self.terrain_spacing();
        let spf = f64::from(sp);
        let p = self.sim.truth.pos;
        let corner_n = (p.x / (27.0 * spf)).floor() * 27.0 * spf;
        let corner_e = (p.y / (31.0 * spf)).floor() * 31.0 * spf;
        let corner = self
            .sim
            .config
            .home
            .offset(&nalgebra::Vector3::new(corner_n, corner_e, 0.0));
        let corner = Lla::new(
            e7_to_deg(deg_to_e7(corner.lat)),
            e7_to_deg(deg_to_e7(corner.lon)),
            0.0,
        );
        let same = self.svc.terrain.as_ref().is_some_and(|g| {
            g.spacing == sp
                && deg_to_e7(g.sw_corner.lat) == deg_to_e7(corner.lat)
                && deg_to_e7(g.sw_corner.lon) == deg_to_e7(corner.lon)
        });
        if !same {
            self.svc.terrain = Some(TerrainGrid {
                sw_corner: corner,
                spacing: sp,
                blocks: BTreeMap::new(),
            });
        }
        let Some(g) = self.svc.terrain.as_ref() else {
            return;
        };
        if g.complete() {
            return;
        }
        let msg = MavMessage::TERRAIN_REQUEST(TERRAIN_REQUEST_DATA {
            mask: !g.mask() & ((1u64 << TERRAIN_BLOCKS) - 1),
            lat: deg_to_e7(g.sw_corner.lat),
            lon: deg_to_e7(g.sw_corner.lon),
            grid_spacing: sp,
        });
        self.send(msg);
    }
}

fn mag_status(s: u8) -> MagCalStatus {
    match s {
        calibration::mag_status::WAITING_TO_START => MagCalStatus::MAG_CAL_WAITING_TO_START,
        calibration::mag_status::RUNNING_STEP_ONE => MagCalStatus::MAG_CAL_RUNNING_STEP_ONE,
        calibration::mag_status::RUNNING_STEP_TWO => MagCalStatus::MAG_CAL_RUNNING_STEP_TWO,
        calibration::mag_status::SUCCESS => MagCalStatus::MAG_CAL_SUCCESS,
        calibration::mag_status::FAILED => MagCalStatus::MAG_CAL_FAILED,
        _ => MagCalStatus::MAG_CAL_NOT_STARTED,
    }
}

/// Fill a TERRAIN_DATA reply for a request (what a GCS does) from a height function
/// `h(lat, lon) -> m AMSL`. Returns one message per requested block.
pub fn terrain_replies(
    req: &TERRAIN_REQUEST_DATA,
    h: &dyn Fn(f64, f64) -> f64,
) -> Vec<TERRAIN_DATA_DATA> {
    let corner = Lla::new(e7_to_deg(req.lat), e7_to_deg(req.lon), 0.0);
    (0..TERRAIN_BLOCKS)
        .filter(|b| req.mask & (1u64 << b) != 0)
        .map(|b| {
            let mut data = [0i16; 16];
            for (i, d) in data.iter_mut().enumerate() {
                let (n, e) = TerrainGrid::point_offset(b, i, req.grid_spacing);
                let p = corner.offset(&nalgebra::Vector3::new(n, e, 0.0));
                *d = sat_i16(h(p.lat, p.lon));
            }
            TERRAIN_DATA_DATA {
                lat: req.lat,
                lon: req.lon,
                grid_spacing: req.grid_spacing,
                data,
                gridbit: b,
            }
        })
        .collect()
}

/// Parse a downloaded log (convenience re-export for GUI tests).
pub fn parse_log(bytes: &[u8]) -> Vec<dataflash::Message> {
    dataflash::parse(bytes)
}

/// Several simulated vehicles with distinct system ids sharing one link (sysid 1, 2, ...).
pub struct SimFleet {
    pub servers: Vec<SimServer>,
}

impl SimFleet {
    /// One server per config; vehicle `i` gets `SYSID_THISMAV = first_sysid + i` and a distinct seed.
    pub fn new(configs: Vec<SimConfig>, link: Arc<dyn MavTransport>, first_sysid: u8) -> Self {
        let servers = configs
            .into_iter()
            .enumerate()
            .map(|(i, mut c)| {
                c.seed = c.seed.wrapping_add(i as u64);
                c.sysid = first_sysid
                    .saturating_add(u8::try_from(i).unwrap_or(u8::MAX))
                    .max(1);
                SimServer::new(Sim::new(c), link.clone())
            })
            .collect();
        Self { servers }
    }

    /// `n` copies of `config`, each offset 5 m east of the previous.
    pub fn uniform(config: SimConfig, n: usize, link: Arc<dyn MavTransport>) -> Self {
        let configs = (0..n)
            .map(|i| {
                let mut c = config.clone();
                c.home = config
                    .home
                    .offset(&nalgebra::Vector3::new(0.0, 5.0 * i as f64, 0.0));
                c
            })
            .collect();
        Self::new(configs, link, 1)
    }

    pub fn len(&self) -> usize {
        self.servers.len()
    }

    pub fn is_empty(&self) -> bool {
        self.servers.is_empty()
    }

    /// Advance every vehicle by `dt`.
    pub fn tick(&mut self, dt: f64) {
        for s in &mut self.servers {
            s.tick(dt);
        }
    }

    /// Server by system id.
    pub fn by_sysid(&mut self, id: u8) -> Option<&mut SimServer> {
        self.servers.iter_mut().find(|s| s.sysid() == id)
    }
}
