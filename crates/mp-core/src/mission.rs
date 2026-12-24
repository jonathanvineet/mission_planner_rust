//! Mission protocol (MISSION_COUNT / MISSION_REQUEST_INT / MISSION_ITEM_INT / MISSION_ACK, with legacy
//! MISSION_REQUEST / MISSION_ITEM fallback) for the Mission, Fence and Rally lists; partial read/write, clear,
//! set-current; retries and duplicate handling. For ArduPilot, mission item 0 is home.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{
    MISSION_ACK_DATA, MISSION_CLEAR_ALL_DATA, MISSION_COUNT_DATA, MISSION_ITEM_DATA,
    MISSION_ITEM_INT_DATA, MISSION_REQUEST_DATA, MISSION_REQUEST_INT_DATA,
    MISSION_REQUEST_LIST_DATA, MISSION_SET_CURRENT_DATA, MISSION_WRITE_PARTIAL_LIST_DATA, MavCmd,
    MavFrame, MavMessage, MavMissionResult, MavMissionType,
};
use parking_lot::RwLock;
use serde::{Deserialize, Serialize};

use crate::conn::{Conn, Target, wait_for};
use crate::error::{CoreError, Result};
use crate::task::{Task, TaskCtx};
use crate::util::deg_to_e7;

/// Which on-board list.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum MissionType {
    #[default]
    Mission,
    Fence,
    Rally,
}

impl MissionType {
    pub fn to_mav(self) -> MavMissionType {
        match self {
            MissionType::Mission => MavMissionType::MAV_MISSION_TYPE_MISSION,
            MissionType::Fence => MavMissionType::MAV_MISSION_TYPE_FENCE,
            MissionType::Rally => MavMissionType::MAV_MISSION_TYPE_RALLY,
        }
    }
    pub fn from_mav(t: MavMissionType) -> Option<MissionType> {
        match t {
            MavMissionType::MAV_MISSION_TYPE_MISSION => Some(MissionType::Mission),
            MavMissionType::MAV_MISSION_TYPE_FENCE => Some(MissionType::Fence),
            MavMissionType::MAV_MISSION_TYPE_RALLY => Some(MissionType::Rally),
            _ => None,
        }
    }
}

/// A mission/fence/rally item. `x`/`y` are lat/lon × 1e7 for global frames, metres × 1e4 for local frames.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MissionItem {
    pub seq: u16,
    pub frame: MavFrame,
    pub command: MavCmd,
    pub current: bool,
    pub autocontinue: bool,
    pub param1: f32,
    pub param2: f32,
    pub param3: f32,
    pub param4: f32,
    pub x: i32,
    pub y: i32,
    pub z: f32,
    pub mission_type: MissionType,
}

impl Default for MissionItem {
    fn default() -> Self {
        MissionItem {
            seq: 0,
            frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
            command: MavCmd::MAV_CMD_NAV_WAYPOINT,
            current: false,
            autocontinue: true,
            param1: 0.0,
            param2: 0.0,
            param3: 0.0,
            param4: 0.0,
            x: 0,
            y: 0,
            z: 0.0,
            mission_type: MissionType::Mission,
        }
    }
}

/// Plain waypoint row (lat/lon degrees, alt metres) — the shared `mp-geo` contract struct.
pub use mp_geo::WpRow;

/// Frames whose x/y are local metres (scaled 1e4 in the INT messages) rather than lat/lon.
pub fn is_local_frame(f: MavFrame) -> bool {
    matches!(
        f,
        MavFrame::MAV_FRAME_LOCAL_NED
            | MavFrame::MAV_FRAME_LOCAL_ENU
            | MavFrame::MAV_FRAME_LOCAL_OFFSET_NED
            | MavFrame::MAV_FRAME_BODY_NED
            | MavFrame::MAV_FRAME_BODY_OFFSET_NED
            | MavFrame::MAV_FRAME_BODY_FRD
            | MavFrame::MAV_FRAME_LOCAL_FRD
            | MavFrame::MAV_FRAME_LOCAL_FLU
    )
}

fn xy_scale(f: MavFrame) -> f64 {
    if is_local_frame(f) { 1e4 } else { 1e7 }
}

impl MissionItem {
    /// A global waypoint at `lat, lon` (degrees), `alt` metres relative to home.
    pub fn waypoint(seq: u16, lat: f64, lon: f64, alt: f32) -> MissionItem {
        MissionItem {
            seq,
            x: deg_to_e7(lat),
            y: deg_to_e7(lon),
            z: alt,
            ..Default::default()
        }
    }

    /// Latitude/x in degrees (or metres for local frames).
    pub fn lat(&self) -> f64 {
        self.x as f64 / xy_scale(self.frame)
    }

    /// Longitude/y in degrees (or metres for local frames).
    pub fn lon(&self) -> f64 {
        self.y as f64 / xy_scale(self.frame)
    }

    /// Convert to a plain row.
    pub fn to_wp_row(&self) -> WpRow {
        WpRow {
            seq: self.seq,
            current: self.current,
            frame: self.frame as u8,
            command: self.command as u16,
            p1: self.param1,
            p2: self.param2,
            p3: self.param3,
            p4: self.param4,
            lat: self.lat(),
            lon: self.lon(),
            alt: self.z,
            autocontinue: self.autocontinue,
        }
    }

    /// Convert from a plain row (fails on unknown command/frame numbers).
    pub fn from_wp_row(r: &WpRow, mission_type: MissionType) -> Result<MissionItem> {
        let frame = crate::util::mav_frame_from_u8(r.frame)
            .ok_or_else(|| CoreError::InvalidArgument(format!("unknown frame {}", r.frame)))?;
        let command = crate::util::mav_cmd_from_u16(r.command)
            .ok_or_else(|| CoreError::InvalidArgument(format!("unknown command {}", r.command)))?;
        let sc = xy_scale(frame);
        let conv = |v: f64| -> i32 {
            let s = (v * sc).round();
            if s.is_nan() {
                0
            } else {
                s.clamp(i32::MIN as f64, i32::MAX as f64) as i32
            }
        };
        Ok(MissionItem {
            seq: r.seq,
            frame,
            command,
            current: r.current,
            autocontinue: r.autocontinue,
            param1: r.p1,
            param2: r.p2,
            param3: r.p3,
            param4: r.p4,
            x: conv(r.lat),
            y: conv(r.lon),
            z: r.alt,
            mission_type,
        })
    }

    /// Build MISSION_ITEM_INT for a target.
    pub fn to_item_int(&self, t: Target) -> MISSION_ITEM_INT_DATA {
        MISSION_ITEM_INT_DATA {
            param1: self.param1,
            param2: self.param2,
            param3: self.param3,
            param4: self.param4,
            x: self.x,
            y: self.y,
            z: self.z,
            seq: self.seq,
            command: self.command,
            target_system: t.sysid,
            target_component: t.compid,
            frame: self.frame,
            current: self.current as u8,
            autocontinue: self.autocontinue as u8,
            mission_type: self.mission_type.to_mav(),
        }
    }

    /// Build legacy float MISSION_ITEM for a target.
    pub fn to_item_float(&self, t: Target) -> MISSION_ITEM_DATA {
        MISSION_ITEM_DATA {
            param1: self.param1,
            param2: self.param2,
            param3: self.param3,
            param4: self.param4,
            x: self.lat() as f32,
            y: self.lon() as f32,
            z: self.z,
            seq: self.seq,
            command: self.command,
            target_system: t.sysid,
            target_component: t.compid,
            frame: self.frame,
            current: self.current as u8,
            autocontinue: self.autocontinue as u8,
            mission_type: self.mission_type.to_mav(),
        }
    }

    /// From MISSION_ITEM_INT.
    pub fn from_item_int(d: &MISSION_ITEM_INT_DATA) -> MissionItem {
        MissionItem {
            seq: d.seq,
            frame: d.frame,
            command: d.command,
            current: d.current != 0,
            autocontinue: d.autocontinue != 0,
            param1: d.param1,
            param2: d.param2,
            param3: d.param3,
            param4: d.param4,
            x: d.x,
            y: d.y,
            z: d.z,
            mission_type: MissionType::from_mav(d.mission_type).unwrap_or_default(),
        }
    }

    /// From legacy MISSION_ITEM (float lat/lon).
    pub fn from_item_float(d: &MISSION_ITEM_DATA) -> MissionItem {
        let sc = xy_scale(d.frame);
        let conv = |v: f32| -> i32 {
            let s = (v as f64 * sc).round();
            if s.is_nan() {
                0
            } else {
                s.clamp(i32::MIN as f64, i32::MAX as f64) as i32
            }
        };
        MissionItem {
            seq: d.seq,
            frame: d.frame,
            command: d.command,
            current: d.current != 0,
            autocontinue: d.autocontinue != 0,
            param1: d.param1,
            param2: d.param2,
            param3: d.param3,
            param4: d.param4,
            x: conv(d.x),
            y: conv(d.y),
            z: d.z,
            mission_type: MissionType::from_mav(d.mission_type).unwrap_or_default(),
        }
    }
}

/// Convert rows → items (renumbering seq from 0).
pub fn items_from_rows(rows: &[WpRow], mission_type: MissionType) -> Result<Vec<MissionItem>> {
    rows.iter()
        .enumerate()
        .map(|(i, r)| {
            MissionItem::from_wp_row(r, mission_type).map(|mut m| {
                m.seq = i as u16;
                m
            })
        })
        .collect()
}

/// Convert items → rows.
pub fn rows_from_items(items: &[MissionItem]) -> Vec<WpRow> {
    items.iter().map(MissionItem::to_wp_row).collect()
}

/// Timeouts / retries.
#[derive(Debug, Clone)]
pub struct MissionConfig {
    pub item_timeout: Duration,
    pub retries: u32,
}

impl Default for MissionConfig {
    fn default() -> Self {
        MissionConfig {
            item_timeout: Duration::from_millis(1500),
            retries: 5,
        }
    }
}

/// Mission manager for one vehicle. Keeps the last transferred list of each type.
#[derive(Clone)]
pub struct MissionManager {
    conn: Conn,
    cfg: Arc<RwLock<MissionConfig>>,
    cache: Arc<RwLock<HashMap<MissionType, Vec<MissionItem>>>>,
}

enum Incoming {
    /// Item, and whether it came as MISSION_ITEM_INT.
    Item(MissionItem, bool),
    Ack(MavMissionResult),
    Count(u16),
    Request(u16, bool),
}

fn classify(f: &mp_mavlink::Frame, t: Target, mt: MissionType, gcs: u8) -> Option<Incoming> {
    if f.header.system_id != t.sysid as u32 {
        return None;
    }
    let ok_type = |m: MavMissionType| m == mt.to_mav();
    let for_us = |ts: u8| ts == gcs || ts == 0;
    match &f.msg {
        MavMessage::MISSION_ITEM_INT(d) if ok_type(d.mission_type) && for_us(d.target_system) => {
            Some(Incoming::Item(MissionItem::from_item_int(d), true))
        }
        MavMessage::MISSION_ITEM(d) if ok_type(d.mission_type) && for_us(d.target_system) => {
            Some(Incoming::Item(MissionItem::from_item_float(d), false))
        }
        MavMessage::MISSION_ACK(d) if ok_type(d.mission_type) && for_us(d.target_system) => {
            Some(Incoming::Ack(d.mavtype))
        }
        MavMessage::MISSION_COUNT(d) if ok_type(d.mission_type) && for_us(d.target_system) => {
            Some(Incoming::Count(d.count))
        }
        MavMessage::MISSION_REQUEST_INT(d)
            if ok_type(d.mission_type) && for_us(d.target_system) =>
        {
            Some(Incoming::Request(d.seq, true))
        }
        MavMessage::MISSION_REQUEST(d) if ok_type(d.mission_type) && for_us(d.target_system) => {
            Some(Incoming::Request(d.seq, false))
        }
        _ => None,
    }
}

impl MissionManager {
    pub fn new(conn: Conn) -> Self {
        MissionManager {
            conn,
            cfg: Arc::new(RwLock::new(MissionConfig::default())),
            cache: Arc::default(),
        }
    }

    /// Current configuration.
    pub fn config(&self) -> MissionConfig {
        self.cfg.read().clone()
    }

    /// Replace the configuration.
    pub fn set_config(&self, c: MissionConfig) {
        *self.cfg.write() = c;
    }

    /// Last list transferred (downloaded or uploaded) for a type.
    pub fn items(&self, mt: MissionType) -> Vec<MissionItem> {
        self.cache.read().get(&mt).cloned().unwrap_or_default()
    }

    fn send_ack(&self, t: Target, mt: MissionType, r: MavMissionResult) -> Result<()> {
        self.conn.send(&MavMessage::MISSION_ACK(MISSION_ACK_DATA {
            target_system: t.sysid,
            target_component: t.compid,
            mavtype: r,
            mission_type: mt.to_mav(),
            opaque_id: 0,
        }))
    }

    fn request_item(&self, t: Target, mt: MissionType, seq: u16, legacy: bool) -> Result<()> {
        if legacy {
            self.conn
                .send(&MavMessage::MISSION_REQUEST(MISSION_REQUEST_DATA {
                    seq,
                    target_system: t.sysid,
                    target_component: t.compid,
                    mission_type: mt.to_mav(),
                }))
        } else {
            self.conn
                .send(&MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA {
                    seq,
                    target_system: t.sysid,
                    target_component: t.compid,
                    mission_type: mt.to_mav(),
                }))
        }
    }

    /// Fetch items `seqs` one by one (shared by full and partial download).
    fn fetch_items(
        &self,
        ctx: &TaskCtx,
        rx: &crossbeam_channel::Receiver<mp_mavlink::Frame>,
        t: Target,
        mt: MissionType,
        seqs: std::ops::Range<u16>,
    ) -> Result<Vec<MissionItem>> {
        let cfg = self.config();
        let gcs = self.conn.gcs_sysid();
        let total = seqs.len() as u64;
        let mut out = Vec::with_capacity(seqs.len());
        // Once the vehicle has answered with MISSION_ITEM_INT we never fall back to the legacy float
        // request (a lost reply would otherwise cost f32 precision) and ignore float replies.
        let mut int_seen = false;
        let mut stray_error = false;
        for seq in seqs.clone() {
            let mut got = None;
            for attempt in 0..=cfg.retries {
                // legacy fallback after two unanswered INT requests
                let legacy = !int_seen && attempt >= 2 && attempt % 2 == 0;
                self.request_item(t, mt, seq, legacy)?;
                let r = wait_for(rx, ctx, cfg.item_timeout, |f| {
                    match classify(f, t, mt, gcs)? {
                        Incoming::Item(it, int) if it.seq == seq && (int || !int_seen) => {
                            int_seen |= int;
                            Some(Ok(it))
                        }
                        // a generic ERROR can be a stray answer to a late/duplicated item of the previous
                        // upload: remember it, keep going, and only report it if the item never arrives
                        Incoming::Ack(MavMissionResult::MAV_MISSION_ERROR) => {
                            stray_error = true;
                            None
                        }
                        Incoming::Ack(r) if r != MavMissionResult::MAV_MISSION_ACCEPTED => {
                            Some(Err(r))
                        }
                        _ => None,
                    }
                })?;
                match r {
                    Some(Ok(mut it)) => {
                        it.mission_type = mt;
                        got = Some(it);
                        break;
                    }
                    Some(Err(r)) => return Err(CoreError::Mission(r)),
                    None => {}
                }
            }
            let it = match got {
                Some(it) => it,
                None if stray_error => {
                    return Err(CoreError::Mission(MavMissionResult::MAV_MISSION_ERROR));
                }
                None => return Err(CoreError::Timeout(format!("mission item {seq}"))),
            };
            out.push(it);
            ctx.progress(
                (seq - seqs.start + 1) as u64,
                total,
                format!("Got item {seq}"),
            );
        }
        Ok(out)
    }

    /// Download a whole list.
    pub fn download(&self, mt: MissionType) -> Task<Vec<MissionItem>> {
        let me = self.clone();
        Task::spawn("mission-download", move |ctx| me.download_blocking(ctx, mt))
    }

    /// Download (blocking; for worker threads).
    pub fn download_blocking(&self, ctx: &TaskCtx, mt: MissionType) -> Result<Vec<MissionItem>> {
        let t = self.conn.require_target()?;
        let cfg = self.config();
        let gcs = self.conn.gcs_sysid();
        let rx = self.conn.subscribe();
        let mut count = None;
        for _ in 0..=cfg.retries {
            self.conn.send(&MavMessage::MISSION_REQUEST_LIST(
                MISSION_REQUEST_LIST_DATA {
                    target_system: t.sysid,
                    target_component: t.compid,
                    mission_type: mt.to_mav(),
                },
            ))?;
            count = wait_for(&rx, ctx, cfg.item_timeout, |f| {
                match classify(f, t, mt, gcs)? {
                    Incoming::Count(c) => Some(Ok(c)),
                    Incoming::Ack(r)
                        if r != MavMissionResult::MAV_MISSION_ACCEPTED
                            && r != MavMissionResult::MAV_MISSION_ERROR =>
                    {
                        Some(Err(r))
                    }
                    _ => None,
                }
            })?;
            if count.is_some() {
                break;
            }
        }
        let count = match count {
            Some(Ok(c)) => c,
            Some(Err(r)) => return Err(CoreError::Mission(r)),
            None => return Err(CoreError::Timeout("no MISSION_COUNT".into())),
        };
        ctx.progress(0, count as u64, format!("{count} items"));
        let items = self.fetch_items(ctx, &rx, t, mt, 0..count)?;
        self.send_ack(t, mt, MavMissionResult::MAV_MISSION_ACCEPTED)?;
        self.cache.write().insert(mt, items.clone());
        Ok(items)
    }

    /// Download items `start..=end` only (requests each item directly; no list handshake).
    pub fn download_partial(
        &self,
        mt: MissionType,
        start: u16,
        end: u16,
    ) -> Task<Vec<MissionItem>> {
        let me = self.clone();
        Task::spawn("mission-download-partial", move |ctx| {
            if end < start {
                return Err(CoreError::InvalidArgument("end < start".into()));
            }
            let t = me.conn.require_target()?;
            let rx = me.conn.subscribe();
            let items = me.fetch_items(ctx, &rx, t, mt, start..end.saturating_add(1))?;
            me.send_ack(t, mt, MavMissionResult::MAV_MISSION_ACCEPTED)?;
            Ok(items)
        })
    }

    /// Upload a whole list (items are renumbered 0..n and tagged with `mt`).
    pub fn upload(&self, mt: MissionType, items: Vec<MissionItem>) -> Task<()> {
        let me = self.clone();
        Task::spawn("mission-upload", move |ctx| {
            me.upload_blocking(ctx, mt, items)
        })
    }

    /// Upload (blocking; for worker threads).
    pub fn upload_blocking(
        &self,
        ctx: &TaskCtx,
        mt: MissionType,
        mut items: Vec<MissionItem>,
    ) -> Result<()> {
        if items.len() > u16::MAX as usize - 1 {
            return Err(CoreError::InvalidArgument("too many items".into()));
        }
        for (i, it) in items.iter_mut().enumerate() {
            it.seq = i as u16;
            it.mission_type = mt;
        }
        let t = self.conn.require_target()?;
        let rx = self.conn.subscribe();
        let n = items.len() as u16;
        let start = MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
            count: n,
            target_system: t.sysid,
            target_component: t.compid,
            mission_type: mt.to_mav(),
            opaque_id: 0,
        });
        self.serve_upload(ctx, &rx, t, mt, &items, 0, start)?;
        self.cache.write().insert(mt, items);
        Ok(())
    }

    /// Replace items `start..start+items.len()` with MISSION_WRITE_PARTIAL_LIST.
    pub fn upload_partial(&self, mt: MissionType, start: u16, items: Vec<MissionItem>) -> Task<()> {
        let me = self.clone();
        Task::spawn("mission-upload-partial", move |ctx| {
            if items.is_empty() {
                return Err(CoreError::InvalidArgument("no items".into()));
            }
            let mut items = items;
            for (i, it) in items.iter_mut().enumerate() {
                it.seq = start.saturating_add(i as u16);
                it.mission_type = mt;
            }
            let t = me.conn.require_target()?;
            let rx = me.conn.subscribe();
            let end = start.saturating_add(items.len() as u16 - 1);
            let msg = MavMessage::MISSION_WRITE_PARTIAL_LIST(MISSION_WRITE_PARTIAL_LIST_DATA {
                start_index: start as i16,
                end_index: end as i16,
                target_system: t.sysid,
                target_component: t.compid,
                mission_type: mt.to_mav(),
            });
            me.serve_upload(ctx, &rx, t, mt, &items, start, msg)?;
            let mut cache = me.cache.write();
            if let Some(list) = cache.get_mut(&mt) {
                for it in &items {
                    if let Some(slot) = list.get_mut(it.seq as usize) {
                        *slot = *it;
                    }
                }
            }
            Ok(())
        })
    }

    /// Answer the vehicle's item requests until it ACKs.
    /// Ask for the vehicle's item count (MISSION_REQUEST_LIST → MISSION_COUNT), closing the
    /// transaction with an ACK. Used to verify an upload whose final ACK was ambiguous.
    fn remote_count(
        &self,
        ctx: &TaskCtx,
        rx: &crossbeam_channel::Receiver<mp_mavlink::Frame>,
        t: Target,
        mt: MissionType,
    ) -> Result<Option<u16>> {
        let cfg = self.config();
        let gcs = self.conn.gcs_sysid();
        for _ in 0..=cfg.retries {
            self.conn.send(&MavMessage::MISSION_REQUEST_LIST(
                MISSION_REQUEST_LIST_DATA {
                    target_system: t.sysid,
                    target_component: t.compid,
                    mission_type: mt.to_mav(),
                },
            ))?;
            if let Some(c) = wait_for(rx, ctx, cfg.item_timeout, |f| {
                match classify(f, t, mt, gcs)? {
                    Incoming::Count(c) => Some(c),
                    _ => None,
                }
            })? {
                // end the (empty) download transaction politely
                self.send_ack(t, mt, MavMissionResult::MAV_MISSION_ACCEPTED)?;
                return Ok(Some(c));
            }
        }
        Ok(None)
    }

    #[allow(
        clippy::too_many_arguments,
        reason = "shared by full and partial uploads; the transaction state is local to one call"
    )]
    fn serve_upload(
        &self,
        ctx: &TaskCtx,
        rx: &crossbeam_channel::Receiver<mp_mavlink::Frame>,
        t: Target,
        mt: MissionType,
        items: &[MissionItem],
        base: u16,
        start_msg: MavMessage,
    ) -> Result<()> {
        let cfg = self.config();
        let gcs = self.conn.gcs_sysid();
        self.conn.send(&start_msg)?;
        let total = items.len() as u64;
        let mut last_sent: Option<(u16, bool)> = None;
        // Final item sent at least once: from then on an ERROR ack may answer a duplicated/late item that
        // reached the vehicle after it had already completed the transfer.
        let mut final_sent = false;
        let mut max_requested = 0u64;
        let mut timeouts = 0u32;
        let mut last_activity = Instant::now();
        loop {
            ctx.check()?;
            let r = wait_for(rx, ctx, Duration::from_millis(50), |f| {
                classify(f, t, mt, gcs)
            })?;
            match r {
                Some(Incoming::Request(seq, int)) => {
                    timeouts = 0;
                    last_activity = Instant::now();
                    let Some(it) = seq.checked_sub(base).and_then(|i| items.get(i as usize)) else {
                        log::warn!("vehicle requested out-of-range mission item {seq}");
                        continue;
                    };
                    if int {
                        self.conn
                            .send(&MavMessage::MISSION_ITEM_INT(it.to_item_int(t)))?;
                    } else {
                        self.conn
                            .send(&MavMessage::MISSION_ITEM(it.to_item_float(t)))?;
                    }
                    last_sent = Some((seq, int));
                    final_sent |= seq
                        .checked_sub(base)
                        .is_some_and(|i| i as usize + 1 == items.len());
                    max_requested = max_requested.max((seq - base) as u64 + 1);
                    ctx.progress(max_requested, total, format!("Sent item {seq}"));
                }
                Some(Incoming::Ack(res)) => {
                    // An ACK before any request is a stale ack unless the list is empty.
                    if res == MavMissionResult::MAV_MISSION_ACCEPTED {
                        if last_sent.is_some() || items.is_empty() {
                            ctx.progress(total, total, "Upload complete");
                            return Ok(());
                        }
                    } else {
                        // After the final item went out, an ERROR ack may answer a duplicated/re-sent item that
                        // arrived after the vehicle finished (its ACCEPTED lost or reordered). Wait briefly
                        // for the real ACCEPTED, then verify the count.
                        if final_sent && res == MavMissionResult::MAV_MISSION_ERROR {
                            let late = wait_for(rx, ctx, cfg.item_timeout, |f| {
                                match classify(f, t, mt, gcs)? {
                                    Incoming::Ack(MavMissionResult::MAV_MISSION_ACCEPTED) => {
                                        Some(())
                                    }
                                    _ => None,
                                }
                            })?;
                            if late.is_some()
                                || (base == 0
                                    && self.remote_count(ctx, rx, t, mt)?
                                        == Some(items.len() as u16))
                            {
                                ctx.progress(total, total, "Upload complete");
                                return Ok(());
                            }
                        }
                        return Err(CoreError::Mission(res));
                    }
                }
                _ => {
                    if last_activity.elapsed() >= cfg.item_timeout {
                        timeouts += 1;
                        if timeouts > cfg.retries {
                            return Err(CoreError::Timeout("mission upload stalled".into()));
                        }
                        last_activity = Instant::now();
                        match last_sent {
                            None => self.conn.send(&start_msg)?,
                            Some((seq, int)) => {
                                if let Some(it) =
                                    seq.checked_sub(base).and_then(|i| items.get(i as usize))
                                {
                                    if int {
                                        self.conn.send(&MavMessage::MISSION_ITEM_INT(
                                            it.to_item_int(t),
                                        ))?;
                                    } else {
                                        self.conn
                                            .send(&MavMessage::MISSION_ITEM(it.to_item_float(t)))?;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    /// Clear a list on the vehicle.
    pub fn clear(&self, mt: MissionType) -> Task<()> {
        let me = self.clone();
        Task::spawn("mission-clear", move |ctx| {
            let t = me.conn.require_target()?;
            let cfg = me.config();
            let gcs = me.conn.gcs_sysid();
            let rx = me.conn.subscribe();
            for _ in 0..=cfg.retries {
                me.conn
                    .send(&MavMessage::MISSION_CLEAR_ALL(MISSION_CLEAR_ALL_DATA {
                        target_system: t.sysid,
                        target_component: t.compid,
                        mission_type: mt.to_mav(),
                    }))?;
                let r = wait_for(&rx, ctx, cfg.item_timeout, |f| {
                    match classify(f, t, mt, gcs)? {
                        Incoming::Ack(r) => Some(r),
                        _ => None,
                    }
                })?;
                match r {
                    Some(MavMissionResult::MAV_MISSION_ACCEPTED) => {
                        me.cache.write().insert(mt, Vec::new());
                        return Ok(());
                    }
                    Some(other) => return Err(CoreError::Mission(other)),
                    None => {}
                }
            }
            Err(CoreError::Timeout("no ack for MISSION_CLEAR_ALL".into()))
        })
    }

    /// Set the current mission item (confirmed by MISSION_CURRENT).
    pub fn set_current(&self, seq: u16) -> Task<()> {
        let me = self.clone();
        Task::spawn("mission-set-current", move |ctx| {
            let t = me.conn.require_target()?;
            let cfg = me.config();
            let rx = me.conn.subscribe();
            for _ in 0..=cfg.retries {
                me.conn
                    .send(&MavMessage::MISSION_SET_CURRENT(MISSION_SET_CURRENT_DATA {
                        seq,
                        target_system: t.sysid,
                        target_component: t.compid,
                    }))?;
                let r = wait_for(&rx, ctx, cfg.item_timeout, |f| match &f.msg {
                    MavMessage::MISSION_CURRENT(m)
                        if f.header.system_id == t.sysid as u32 && m.seq == seq =>
                    {
                        Some(())
                    }
                    _ => None,
                })?;
                if r.is_some() {
                    return Ok(());
                }
            }
            Err(CoreError::Timeout(format!(
                "MISSION_CURRENT {seq} not confirmed"
            )))
        })
    }
}

#[cfg(test)]
mod tests;
