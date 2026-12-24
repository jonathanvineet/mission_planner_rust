//! Legacy (pre-4.0 ArduPilot) geofence and rally protocols, as Mission Planner's `getFencePoint` /
//! `setFencePoint` / `getRallyPoint` / `setRallyPoint`:
//!
//! * fence: `FENCE_TOTAL` param, `FENCE_FETCH_POINT` → `FENCE_POINT` (float lat/lng). Index 0 is the
//!   return point, 1..n the polygon, the last point closes the polygon (copy of point 1). Uploads disable
//!   the fence (`FENCE_ACTION` = 0) while writing, set `FENCE_TOTAL`, write every point verifying it
//!   by reading it back (< 5 m), then restore `FENCE_ACTION`.
//! * rally: `RALLY_TOTAL` param, `RALLY_FETCH_POINT` → `RALLY_POINT` (lat/lng 1e7, alt m).
//!
//! [`select_geo_protocol`] picks between this and the mission-item protocol from AUTOPILOT_VERSION.

use std::time::Duration;

use crossbeam_channel::Receiver;
use mavlink::dialects::ardupilotmega::{
    FENCE_FETCH_POINT_DATA, FENCE_POINT_DATA, MavMessage, MavProtocolCapability,
    RALLY_FETCH_POINT_DATA, RALLY_POINT_DATA, RallyFlags,
};
use mp_mavlink::Frame;
use serde::{Deserialize, Serialize};

use crate::conn::{Conn, Target, wait_for};
use crate::error::{CoreError, Result};
use crate::fence::{
    FenceShape, RallyPoint, fence_to_items, items_to_fence, items_to_rally, rally_to_items,
};
use crate::mission::{MissionManager, MissionType};
use crate::params::{ParamManager, ParamValue};
use crate::state::AutopilotVersionInfo;
use crate::task::{Task, TaskCtx};

/// Which protocol transfers fence / rally points.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum GeoProtocol {
    /// MISSION_* with mission_type FENCE / RALLY (ArduPilot ≥ 4.0).
    MissionItems,
    /// FENCE_POINT / RALLY_POINT messages.
    Legacy,
}

/// Choose the protocol for `kind` (Fence or Rally) like Mission Planner: the
/// `MAV_PROTOCOL_CAPABILITY_MISSION_FENCE` / `_RALLY` bit decides; when the vehicle reports no capabilities
/// at all, firmware ≥ 4.0 means mission items. No AUTOPILOT_VERSION ⇒ legacy (as MP with zero capabilities).
pub fn select_geo_protocol(info: Option<&AutopilotVersionInfo>, kind: MissionType) -> GeoProtocol {
    let Some(info) = info else {
        return GeoProtocol::Legacy;
    };
    let bit = match kind {
        MissionType::Rally => MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_MISSION_RALLY.bits(),
        _ => MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_MISSION_FENCE.bits(),
    };
    if info.capabilities & bit != 0 {
        return GeoProtocol::MissionItems;
    }
    if info.capabilities == 0 && (info.flight_sw_version >> 24) >= 4 {
        return GeoProtocol::MissionItems;
    }
    GeoProtocol::Legacy
}

/// Legacy protocol timing (MP: 700 ms, 3 retries).
#[derive(Debug, Clone)]
pub struct LegacyGeoConfig {
    pub timeout: Duration,
    pub retries: u32,
    /// Readback tolerance for fence points (MP: 5 m).
    pub verify_tolerance_m: f64,
}

impl Default for LegacyGeoConfig {
    fn default() -> Self {
        LegacyGeoConfig {
            timeout: Duration::from_millis(700),
            retries: 3,
            verify_tolerance_m: 5.0,
        }
    }
}

/// Extra rally point fields of the legacy message.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct RallyExtra {
    /// Break altitude (m).
    pub break_alt: i16,
    /// Landing direction (centidegrees).
    pub land_dir_cd: u16,
    /// Flag value (1 favourable wind, 2 land immediately, 4 alt frame valid, 24 alt frame).
    pub flags: u8,
}

/// Legacy fence/rally client.
#[derive(Clone)]
pub struct LegacyGeo {
    conn: Conn,
    params: ParamManager,
    cfg: LegacyGeoConfig,
}

impl LegacyGeo {
    pub fn new(conn: Conn, params: ParamManager) -> Self {
        Self::with_config(conn, params, LegacyGeoConfig::default())
    }

    pub fn with_config(conn: Conn, params: ParamManager, cfg: LegacyGeoConfig) -> Self {
        LegacyGeo { conn, params, cfg }
    }

    fn total(&self, ctx: &TaskCtx, name: &str) -> Result<(ParamValue, usize)> {
        let v = self.params.read_blocking(ctx, name)?;
        Ok((v, v.as_f64().max(0.0) as usize))
    }

    fn set_param(&self, ctx: &TaskCtx, cur: ParamValue, name: &str, v: f64) -> Result<()> {
        self.params
            .set_blocking(ctx, name, cur.with_value(v))
            .map(|_| ())
    }

    fn for_us(&self, f: &Frame, t: Target) -> bool {
        f.header.system_id == t.sysid as u32
    }

    fn fetch_fence(
        &self,
        ctx: &TaskCtx,
        rx: &Receiver<Frame>,
        t: Target,
        idx: u8,
    ) -> Result<(f32, f32, u8)> {
        let gcs = self.conn.gcs_sysid();
        for _ in 0..=self.cfg.retries {
            self.conn
                .send(&MavMessage::FENCE_FETCH_POINT(FENCE_FETCH_POINT_DATA {
                    target_system: t.sysid,
                    target_component: t.compid,
                    idx,
                }))?;
            let r = wait_for(rx, ctx, self.cfg.timeout, |f| match &f.msg {
                MavMessage::FENCE_POINT(d)
                    if self.for_us(f, t)
                        && d.idx == idx
                        && (d.target_system == gcs || d.target_system == 0) =>
                {
                    Some((d.lat, d.lng, d.count))
                }
                _ => None,
            })?;
            if let Some(r) = r {
                return Ok(r);
            }
        }
        Err(CoreError::Timeout(format!(
            "Timeout on read - getFencePoint {idx}"
        )))
    }

    fn fetch_rally(
        &self,
        ctx: &TaskCtx,
        rx: &Receiver<Frame>,
        t: Target,
        idx: u8,
    ) -> Result<RALLY_POINT_DATA> {
        let gcs = self.conn.gcs_sysid();
        for _ in 0..=self.cfg.retries {
            self.conn
                .send(&MavMessage::RALLY_FETCH_POINT(RALLY_FETCH_POINT_DATA {
                    target_system: t.sysid,
                    target_component: t.compid,
                    idx,
                }))?;
            let r = wait_for(rx, ctx, self.cfg.timeout, |f| match &f.msg {
                MavMessage::RALLY_POINT(d)
                    if self.for_us(f, t)
                        && d.idx == idx
                        && (d.target_system == gcs || d.target_system == 0) =>
                {
                    Some(d.clone())
                }
                _ => None,
            })?;
            if let Some(r) = r {
                return Ok(r);
            }
        }
        Err(CoreError::Timeout(format!(
            "Timeout on read - getRallyPoint {idx}"
        )))
    }

    /// Raw fence points `(lat, lng)` 0..FENCE_TOTAL (blocking).
    pub fn download_fence_points_blocking(&self, ctx: &TaskCtx) -> Result<Vec<(f64, f64)>> {
        let t = self.conn.require_target()?;
        let (_, total) = self.total(ctx, "FENCE_TOTAL")?;
        let total = total.min(255);
        let rx = self.conn.subscribe();
        let mut out = Vec::with_capacity(total);
        for i in 0..total {
            let (lat, lng, _) = self.fetch_fence(ctx, &rx, t, i as u8)?;
            out.push((lat as f64, lng as f64));
            ctx.progress(i as u64 + 1, total as u64, format!("Fence point {i}"));
        }
        Ok(out)
    }

    /// Download the fence as shapes: return point + inclusion polygon (closing point removed) (blocking).
    pub fn download_fence_blocking(&self, ctx: &TaskCtx) -> Result<Vec<FenceShape>> {
        Ok(points_to_shapes(&self.download_fence_points_blocking(ctx)?))
    }

    /// Upload a return point + polygon (≥ 3 vertices) (blocking).
    pub fn upload_fence_blocking(
        &self,
        ctx: &TaskCtx,
        ret: (f64, f64),
        polygon: &[(f64, f64)],
    ) -> Result<()> {
        let pts = shapes_to_points(ret, polygon)?;
        let t = self.conn.require_target()?;
        let (action_v, action) = self.total(ctx, "FENCE_ACTION")?;
        let (total_v, _) = self.total(ctx, "FENCE_TOTAL")?;
        self.set_param(ctx, action_v, "FENCE_ACTION", 0.0)?;
        let r = (|| {
            self.set_param(ctx, total_v, "FENCE_TOTAL", pts.len() as f64)?;
            let rx = self.conn.subscribe();
            let count = pts.len() as u8;
            for (i, (lat, lng)) in pts.iter().enumerate() {
                let msg = MavMessage::FENCE_POINT(FENCE_POINT_DATA {
                    lat: *lat as f32,
                    lng: *lng as f32,
                    target_system: t.sysid,
                    target_component: t.compid,
                    idx: i as u8,
                    count,
                });
                let mut ok = false;
                for _ in 0..3 {
                    self.conn.send(&msg)?;
                    let (rl, rn, _) = self.fetch_fence(ctx, &rx, t, i as u8)?;
                    if mp_geo::geodesy::haversine_distance(
                        mp_geo::Lla {
                            lat: *lat,
                            lon: *lng,
                            alt: 0.0,
                        },
                        mp_geo::Lla {
                            lat: rl as f64,
                            lon: rn as f64,
                            alt: 0.0,
                        },
                    ) < self.cfg.verify_tolerance_m
                    {
                        ok = true;
                        break;
                    }
                }
                if !ok {
                    return Err(CoreError::Protocol(
                        "Could not verify GeoFence Point".into(),
                    ));
                }
                ctx.progress(i as u64 + 1, pts.len() as u64, format!("Fence point {i}"));
            }
            Ok(())
        })();
        // always restore the fence action
        let restore = self.set_param(ctx, action_v, "FENCE_ACTION", action as f64);
        r.and(restore)
    }

    /// Upload shapes (exactly one return point and one inclusion polygon; legacy can't express more).
    pub fn upload_fence_shapes_blocking(&self, ctx: &TaskCtx, shapes: &[FenceShape]) -> Result<()> {
        let mut ret = None;
        let mut poly = None;
        for s in shapes {
            match s {
                FenceShape::ReturnPoint { lat, lon, .. } => ret = Some((*lat, *lon)),
                FenceShape::Polygon {
                    inclusion: true,
                    points,
                } if poly.is_none() => poly = Some(points.clone()),
                other => {
                    return Err(CoreError::InvalidArgument(format!(
                        "legacy fence cannot store {other:?}"
                    )));
                }
            }
        }
        let ret = ret.ok_or_else(|| CoreError::InvalidArgument("No return location set".into()))?;
        let poly = poly.ok_or_else(|| CoreError::InvalidArgument("no inclusion polygon".into()))?;
        self.upload_fence_blocking(ctx, ret, &poly)
    }

    /// Download all rally points (blocking). (MP's loop stops one short of RALLY_TOTAL; we fetch all.)
    pub fn download_rally_blocking(&self, ctx: &TaskCtx) -> Result<Vec<RallyPoint>> {
        let t = self.conn.require_target()?;
        let (_, total) = self.total(ctx, "RALLY_TOTAL")?;
        let total = total.min(255);
        let rx = self.conn.subscribe();
        let mut out = Vec::with_capacity(total);
        for i in 0..total {
            let p = self.fetch_rally(ctx, &rx, t, i as u8)?;
            out.push(RallyPoint {
                lat: p.lat as f64 / 1e7,
                lon: p.lng as f64 / 1e7,
                alt: p.alt as f32,
            });
            ctx.progress(i as u64 + 1, total as u64, format!("Rally point {i}"));
        }
        Ok(out)
    }

    /// Upload rally points (sets RALLY_TOTAL, writes each point and reads it back) (blocking).
    pub fn upload_rally_blocking(
        &self,
        ctx: &TaskCtx,
        points: &[RallyPoint],
        extra: RallyExtra,
    ) -> Result<()> {
        if points.len() > 255 {
            return Err(CoreError::InvalidArgument("too many rally points".into()));
        }
        let t = self.conn.require_target()?;
        let (total_v, _) = self.total(ctx, "RALLY_TOTAL")?;
        self.set_param(ctx, total_v, "RALLY_TOTAL", points.len() as f64)?;
        let rx = self.conn.subscribe();
        let count = points.len() as u8;
        for (i, p) in points.iter().enumerate() {
            let d = RALLY_POINT_DATA {
                lat: crate::util::deg_to_e7(p.lat),
                lng: crate::util::deg_to_e7(p.lon),
                alt: p.alt.clamp(i16::MIN as f32, i16::MAX as f32) as i16,
                break_alt: extra.break_alt,
                land_dir: extra.land_dir_cd,
                target_system: t.sysid,
                target_component: t.compid,
                idx: i as u8,
                count,
                flags: rally_flags(extra.flags),
            };
            let mut ok = false;
            for _ in 0..3 {
                self.conn.send(&MavMessage::RALLY_POINT(d.clone()))?;
                let back = self.fetch_rally(ctx, &rx, t, i as u8)?;
                if back.lat == d.lat && back.lng == d.lng {
                    ok = true;
                    break;
                }
            }
            if !ok {
                return Err(CoreError::Protocol(format!(
                    "Could not verify rally point {i}"
                )));
            }
            ctx.progress(
                i as u64 + 1,
                points.len() as u64,
                format!("Rally point {i}"),
            );
        }
        Ok(())
    }

    /// Task wrapper.
    pub fn download_fence(&self) -> Task<Vec<FenceShape>> {
        let me = self.clone();
        Task::spawn("legacy-fence-download", move |ctx| {
            me.download_fence_blocking(ctx)
        })
    }

    /// Task wrapper.
    pub fn upload_fence(&self, shapes: Vec<FenceShape>) -> Task<()> {
        let me = self.clone();
        Task::spawn("legacy-fence-upload", move |ctx| {
            me.upload_fence_shapes_blocking(ctx, &shapes)
        })
    }

    /// Task wrapper.
    pub fn download_rally(&self) -> Task<Vec<RallyPoint>> {
        let me = self.clone();
        Task::spawn("legacy-rally-download", move |ctx| {
            me.download_rally_blocking(ctx)
        })
    }

    /// Task wrapper.
    pub fn upload_rally(&self, points: Vec<RallyPoint>, extra: RallyExtra) -> Task<()> {
        let me = self.clone();
        Task::spawn("legacy-rally-upload", move |ctx| {
            me.upload_rally_blocking(ctx, &points, extra)
        })
    }
}

/// The dialect models RALLY_POINT.flags as a single-valued enum without a zero value; map the common
/// single-flag values and fall back to the dialect default for anything else.
fn rally_flags(f: u8) -> RallyFlags {
    match f {
        2 => RallyFlags::LAND_IMMEDIATELY,
        4 => RallyFlags::ALT_FRAME_VALID,
        24 => RallyFlags::ALT_FRAME,
        _ => RallyFlags::FAVORABLE_WIND,
    }
}

/// Legacy fence point list → shapes (index 0 return point, closing point dropped).
pub fn points_to_shapes(pts: &[(f64, f64)]) -> Vec<FenceShape> {
    let mut out = Vec::new();
    let Some(&(rlat, rlon)) = pts.first() else {
        return out;
    };
    out.push(FenceShape::ReturnPoint {
        lat: rlat,
        lon: rlon,
        alt: 0.0,
    });
    let mut poly: Vec<(f64, f64)> = pts.iter().skip(1).copied().collect();
    if poly.len() > 1 && poly.first() == poly.last() {
        poly.pop();
    }
    if poly.len() >= 3 {
        out.push(FenceShape::Polygon {
            inclusion: true,
            points: poly,
        });
    }
    out
}

/// Return point + polygon → legacy point list (return, vertices, closing copy of the first vertex).
pub fn shapes_to_points(ret: (f64, f64), polygon: &[(f64, f64)]) -> Result<Vec<(f64, f64)>> {
    let mut poly = polygon.to_vec();
    if poly.len() > 1 && poly.first() == poly.last() {
        poly.pop();
    }
    if poly.len() < 3 {
        return Err(CoreError::InvalidArgument(
            "fence polygon needs at least 3 points".into(),
        ));
    }
    if poly.len() + 2 > 255 {
        return Err(CoreError::InvalidArgument("too many fence points".into()));
    }
    let mut pts = Vec::with_capacity(poly.len() + 2);
    pts.push(ret);
    pts.extend_from_slice(&poly);
    pts.push(poly[0]);
    Ok(pts)
}

/// Fence / rally transfer that picks the protocol automatically.
#[derive(Clone)]
pub struct GeoTransfer {
    pub mission: MissionManager,
    pub legacy: LegacyGeo,
}

impl GeoTransfer {
    pub fn new(mission: MissionManager, legacy: LegacyGeo) -> Self {
        GeoTransfer { mission, legacy }
    }

    /// Download the fence with `proto`.
    pub fn download_fence_blocking(
        &self,
        ctx: &TaskCtx,
        proto: GeoProtocol,
    ) -> Result<Vec<FenceShape>> {
        match proto {
            GeoProtocol::MissionItems => {
                items_to_fence(&self.mission.download_blocking(ctx, MissionType::Fence)?)
            }
            GeoProtocol::Legacy => self.legacy.download_fence_blocking(ctx),
        }
    }

    /// Upload the fence with `proto`.
    pub fn upload_fence_blocking(
        &self,
        ctx: &TaskCtx,
        proto: GeoProtocol,
        shapes: &[FenceShape],
    ) -> Result<()> {
        match proto {
            GeoProtocol::MissionItems => {
                self.mission
                    .upload_blocking(ctx, MissionType::Fence, fence_to_items(shapes)?)
            }
            GeoProtocol::Legacy => self.legacy.upload_fence_shapes_blocking(ctx, shapes),
        }
    }

    /// Download rally points with `proto`.
    pub fn download_rally_blocking(
        &self,
        ctx: &TaskCtx,
        proto: GeoProtocol,
    ) -> Result<Vec<RallyPoint>> {
        match proto {
            GeoProtocol::MissionItems => Ok(items_to_rally(
                &self.mission.download_blocking(ctx, MissionType::Rally)?,
            )),
            GeoProtocol::Legacy => self.legacy.download_rally_blocking(ctx),
        }
    }

    /// Upload rally points with `proto`.
    pub fn upload_rally_blocking(
        &self,
        ctx: &TaskCtx,
        proto: GeoProtocol,
        points: &[RallyPoint],
    ) -> Result<()> {
        match proto {
            GeoProtocol::MissionItems => {
                self.mission
                    .upload_blocking(ctx, MissionType::Rally, rally_to_items(points))
            }
            GeoProtocol::Legacy => {
                self.legacy
                    .upload_rally_blocking(ctx, points, RallyExtra::default())
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{FakeConfig, Faults, conn_pair};

    const T: Duration = Duration::from_secs(30);

    fn fast_params(conn: &Conn) -> ParamManager {
        let p = ParamManager::new(conn.clone());
        p.set_config(crate::params::ParamConfig {
            ack_timeout: Duration::from_millis(200),
            retries: 10,
            ..Default::default()
        });
        p
    }

    fn legacy(conn: &Conn) -> LegacyGeo {
        LegacyGeo::with_config(
            conn.clone(),
            fast_params(conn),
            LegacyGeoConfig {
                timeout: Duration::from_millis(150),
                retries: 10,
                verify_tolerance_m: 5.0,
            },
        )
    }

    #[test]
    fn protocol_selection() {
        let mut info = AutopilotVersionInfo::default();
        assert_eq!(
            select_geo_protocol(None, MissionType::Fence),
            GeoProtocol::Legacy
        );
        info.flight_sw_version = 3 << 24 | 6 << 16;
        assert_eq!(
            select_geo_protocol(Some(&info), MissionType::Fence),
            GeoProtocol::Legacy
        );
        info.flight_sw_version = 4 << 24;
        assert_eq!(
            select_geo_protocol(Some(&info), MissionType::Rally),
            GeoProtocol::MissionItems
        );
        info.capabilities = MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_MISSION_FENCE.bits();
        assert_eq!(
            select_geo_protocol(Some(&info), MissionType::Fence),
            GeoProtocol::MissionItems
        );
        assert_eq!(
            select_geo_protocol(Some(&info), MissionType::Rally),
            GeoProtocol::Legacy
        );
    }

    #[test]
    fn points_shapes_conversion() {
        let poly = vec![(1.0, 1.0), (1.0, 2.0), (2.0, 2.0)];
        let pts = shapes_to_points((0.5, 0.5), &poly).unwrap();
        assert_eq!(pts.len(), 5);
        assert_eq!(pts[4], pts[1]);
        let shapes = points_to_shapes(&pts);
        assert_eq!(
            shapes[1],
            FenceShape::Polygon {
                inclusion: true,
                points: poly.clone()
            }
        );
        assert!(shapes_to_points((0.0, 0.0), &poly[..2]).is_err());
        assert!(points_to_shapes(&[]).is_empty());
        assert_eq!(points_to_shapes(&[(1.0, 1.0)]).len(), 1);
    }

    #[test]
    fn legacy_fence_roundtrip_lossy() {
        let (conn, fake) = conn_pair(FakeConfig {
            legacy_geo: true,
            faults: Faults {
                drop: 0.1,
                duplicate: 0.1,
                seed: 5,
                ..Default::default()
            },
            ..Default::default()
        });
        let l = legacy(&conn);
        let poly = vec![
            (-35.36, 149.16),
            (-35.36, 149.17),
            (-35.37, 149.17),
            (-35.37, 149.16),
        ];
        let shapes = vec![
            FenceShape::ReturnPoint {
                lat: -35.365,
                lon: 149.165,
                alt: 0.0,
            },
            FenceShape::Polygon {
                inclusion: true,
                points: poly.clone(),
            },
        ];
        l.upload_fence(shapes).wait_timeout(T).unwrap().unwrap();
        let st = fake.state();
        assert_eq!(st.legacy_fence.len(), 6);
        // fence action restored
        assert!(
            st.params
                .iter()
                .any(|(n, v)| n == "FENCE_ACTION" && v.as_f64() == 1.0)
        );
        let back = l.download_fence().wait_timeout(T).unwrap().unwrap();
        let FenceShape::Polygon { points, .. } = &back[1] else {
            panic!()
        };
        assert_eq!(points.len(), 4);
        assert!((points[2].0 - -35.37).abs() < 1e-5);
        assert!(
            l.upload_fence(vec![FenceShape::Circle {
                inclusion: true,
                lat: 0.0,
                lon: 0.0,
                radius: 5.0
            }])
            .wait_timeout(T)
            .unwrap()
            .is_err()
        );
        assert!(
            l.upload_fence(vec![FenceShape::Polygon {
                inclusion: true,
                points: poly
            }])
            .wait_timeout(T)
            .unwrap()
            .is_err()
        );
    }

    #[test]
    fn legacy_rally_roundtrip() {
        let (conn, fake) = conn_pair(FakeConfig {
            legacy_geo: true,
            ..Default::default()
        });
        let l = legacy(&conn);
        let pts = vec![
            RallyPoint {
                lat: -35.1,
                lon: 149.1,
                alt: 50.0,
            },
            RallyPoint {
                lat: -35.2,
                lon: 149.2,
                alt: 60.0,
            },
        ];
        l.upload_rally(
            pts.clone(),
            RallyExtra {
                break_alt: 40,
                land_dir_cd: 9000,
                flags: 0,
            },
        )
        .wait_timeout(T)
        .unwrap()
        .unwrap();
        assert_eq!(fake.state().legacy_rally.len(), 2);
        assert_eq!(fake.state().legacy_rally[1].break_alt, 40);
        let back = l.download_rally().wait_timeout(T).unwrap().unwrap();
        assert_eq!(back.len(), 2);
        assert!((back[1].lat - -35.2).abs() < 1e-7 && back[1].alt == 60.0);
    }

    #[test]
    fn auto_transfer_both_protocols() {
        let (conn, _fake) = conn_pair(FakeConfig {
            legacy_geo: true,
            ..Default::default()
        });
        let mm = MissionManager::new(conn.clone());
        mm.set_config(crate::mission::MissionConfig {
            item_timeout: Duration::from_millis(200),
            retries: 10,
        });
        let g = GeoTransfer::new(mm, legacy(&conn));
        let ctx = TaskCtx::detached();
        let pts = vec![RallyPoint {
            lat: -35.1,
            lon: 149.1,
            alt: 50.0,
        }];
        for proto in [GeoProtocol::Legacy, GeoProtocol::MissionItems] {
            g.upload_rally_blocking(&ctx, proto, &pts).unwrap();
            assert_eq!(g.download_rally_blocking(&ctx, proto).unwrap().len(), 1);
            let shapes = vec![
                FenceShape::ReturnPoint {
                    lat: -35.0,
                    lon: 149.0,
                    alt: 0.0,
                },
                FenceShape::Polygon {
                    inclusion: true,
                    points: vec![(-35.0, 149.0), (-35.0, 149.1), (-35.1, 149.1)],
                },
            ];
            g.upload_fence_blocking(&ctx, proto, &shapes).unwrap();
            assert_eq!(g.download_fence_blocking(&ctx, proto).unwrap().len(), 2);
        }
    }
}
