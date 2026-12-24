//! PARAM_EXT protocol (camera / gimbal components): PARAM_EXT_REQUEST_LIST / REQUEST_READ / SET and
//! PARAM_EXT_VALUE / PARAM_EXT_ACK. Values travel byte-wise (little endian) in a 128-byte field; the CUSTOM
//! type carries raw bytes (usually a string).

use std::collections::BTreeMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{
    MavMessage, MavParamExtType, PARAM_EXT_REQUEST_LIST_DATA, PARAM_EXT_REQUEST_READ_DATA,
    PARAM_EXT_SET_DATA, ParamAck,
};
use mavlink::types::CharArray;
use mp_mavlink::Frame;
use parking_lot::RwLock;
use serde::{Deserialize, Serialize};

use crate::conn::{Conn, wait_for};
use crate::error::{CoreError, Result};
use crate::task::{Task, TaskCtx};
use crate::util::{chars_to_string, string_to_chars};

/// Well-known component id of the first MAVLink camera.
pub const MAV_COMP_ID_CAMERA: u8 = 100;
/// Well-known component id of the first gimbal.
pub const MAV_COMP_ID_GIMBAL: u8 = 154;

/// A typed PARAM_EXT value.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum ParamExtValue {
    U8(u8),
    I8(i8),
    U16(u16),
    I16(i16),
    U32(u32),
    I32(i32),
    U64(u64),
    I64(i64),
    F32(f32),
    F64(f64),
    /// Custom (opaque bytes, trailing zeros stripped).
    Custom(Vec<u8>),
}

impl ParamExtValue {
    /// Wire type.
    pub fn ext_type(&self) -> MavParamExtType {
        use MavParamExtType::*;
        match self {
            ParamExtValue::U8(_) => MAV_PARAM_EXT_TYPE_UINT8,
            ParamExtValue::I8(_) => MAV_PARAM_EXT_TYPE_INT8,
            ParamExtValue::U16(_) => MAV_PARAM_EXT_TYPE_UINT16,
            ParamExtValue::I16(_) => MAV_PARAM_EXT_TYPE_INT16,
            ParamExtValue::U32(_) => MAV_PARAM_EXT_TYPE_UINT32,
            ParamExtValue::I32(_) => MAV_PARAM_EXT_TYPE_INT32,
            ParamExtValue::U64(_) => MAV_PARAM_EXT_TYPE_UINT64,
            ParamExtValue::I64(_) => MAV_PARAM_EXT_TYPE_INT64,
            ParamExtValue::F32(_) => MAV_PARAM_EXT_TYPE_REAL32,
            ParamExtValue::F64(_) => MAV_PARAM_EXT_TYPE_REAL64,
            ParamExtValue::Custom(_) => MAV_PARAM_EXT_TYPE_CUSTOM,
        }
    }

    /// Encode into the 128-byte value field.
    pub fn to_wire(&self) -> [u8; 128] {
        let mut out = [0u8; 128];
        let bytes: Vec<u8> = match self {
            ParamExtValue::U8(v) => v.to_le_bytes().to_vec(),
            ParamExtValue::I8(v) => v.to_le_bytes().to_vec(),
            ParamExtValue::U16(v) => v.to_le_bytes().to_vec(),
            ParamExtValue::I16(v) => v.to_le_bytes().to_vec(),
            ParamExtValue::U32(v) => v.to_le_bytes().to_vec(),
            ParamExtValue::I32(v) => v.to_le_bytes().to_vec(),
            ParamExtValue::U64(v) => v.to_le_bytes().to_vec(),
            ParamExtValue::I64(v) => v.to_le_bytes().to_vec(),
            ParamExtValue::F32(v) => v.to_le_bytes().to_vec(),
            ParamExtValue::F64(v) => v.to_le_bytes().to_vec(),
            ParamExtValue::Custom(b) => b.clone(),
        };
        for (d, s) in out.iter_mut().zip(bytes) {
            *d = s;
        }
        out
    }

    /// Decode from the 128-byte field.
    pub fn from_wire(b: &[u8; 128], t: MavParamExtType) -> ParamExtValue {
        use MavParamExtType::*;
        fn arr<const N: usize>(b: &[u8; 128]) -> [u8; N] {
            let mut a = [0u8; N];
            a.copy_from_slice(&b[..N]);
            a
        }
        match t {
            MAV_PARAM_EXT_TYPE_UINT8 => ParamExtValue::U8(b[0]),
            MAV_PARAM_EXT_TYPE_INT8 => ParamExtValue::I8(i8::from_le_bytes(arr(b))),
            MAV_PARAM_EXT_TYPE_UINT16 => ParamExtValue::U16(u16::from_le_bytes(arr(b))),
            MAV_PARAM_EXT_TYPE_INT16 => ParamExtValue::I16(i16::from_le_bytes(arr(b))),
            MAV_PARAM_EXT_TYPE_UINT32 => ParamExtValue::U32(u32::from_le_bytes(arr(b))),
            MAV_PARAM_EXT_TYPE_INT32 => ParamExtValue::I32(i32::from_le_bytes(arr(b))),
            MAV_PARAM_EXT_TYPE_UINT64 => ParamExtValue::U64(u64::from_le_bytes(arr(b))),
            MAV_PARAM_EXT_TYPE_INT64 => ParamExtValue::I64(i64::from_le_bytes(arr(b))),
            MAV_PARAM_EXT_TYPE_REAL32 => ParamExtValue::F32(f32::from_le_bytes(arr(b))),
            MAV_PARAM_EXT_TYPE_REAL64 => ParamExtValue::F64(f64::from_le_bytes(arr(b))),
            MAV_PARAM_EXT_TYPE_CUSTOM => {
                let end = b.iter().rposition(|x| *x != 0).map(|i| i + 1).unwrap_or(0);
                ParamExtValue::Custom(b[..end].to_vec())
            }
        }
    }

    /// Numeric value (None for Custom).
    pub fn as_f64(&self) -> Option<f64> {
        Some(match self {
            ParamExtValue::U8(v) => *v as f64,
            ParamExtValue::I8(v) => *v as f64,
            ParamExtValue::U16(v) => *v as f64,
            ParamExtValue::I16(v) => *v as f64,
            ParamExtValue::U32(v) => *v as f64,
            ParamExtValue::I32(v) => *v as f64,
            ParamExtValue::U64(v) => *v as f64,
            ParamExtValue::I64(v) => *v as f64,
            ParamExtValue::F32(v) => *v as f64,
            ParamExtValue::F64(v) => *v,
            ParamExtValue::Custom(_) => return None,
        })
    }

    /// Same type, new numeric value (saturating for integers; Custom unchanged).
    pub fn with_value(&self, v: f64) -> ParamExtValue {
        match self {
            ParamExtValue::U8(_) => ParamExtValue::U8(v as u8),
            ParamExtValue::I8(_) => ParamExtValue::I8(v as i8),
            ParamExtValue::U16(_) => ParamExtValue::U16(v as u16),
            ParamExtValue::I16(_) => ParamExtValue::I16(v as i16),
            ParamExtValue::U32(_) => ParamExtValue::U32(v as u32),
            ParamExtValue::I32(_) => ParamExtValue::I32(v as i32),
            ParamExtValue::U64(_) => ParamExtValue::U64(v as u64),
            ParamExtValue::I64(_) => ParamExtValue::I64(v as i64),
            ParamExtValue::F32(_) => ParamExtValue::F32(v as f32),
            ParamExtValue::F64(_) => ParamExtValue::F64(v),
            ParamExtValue::Custom(b) => ParamExtValue::Custom(b.clone()),
        }
    }
}

impl std::fmt::Display for ParamExtValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ParamExtValue::Custom(b) => write!(f, "{}", String::from_utf8_lossy(b)),
            ParamExtValue::F32(v) => write!(f, "{v}"),
            ParamExtValue::F64(v) => write!(f, "{v}"),
            other => write!(f, "{}", other.as_f64().unwrap_or(0.0)),
        }
    }
}

/// Timing for the PARAM_EXT protocol.
#[derive(Debug, Clone)]
pub struct ParamExtConfig {
    /// Silence after which missing indices are re-requested.
    pub gap_timeout: Duration,
    pub max_rounds: u32,
    /// Wait for PARAM_EXT_ACK / VALUE (IN_PROGRESS extends the wait).
    pub ack_timeout: Duration,
    pub retries: u32,
}

impl Default for ParamExtConfig {
    fn default() -> Self {
        ParamExtConfig {
            gap_timeout: Duration::from_millis(1000),
            max_rounds: 5,
            ack_timeout: Duration::from_millis(1500),
            retries: 3,
        }
    }
}

struct ExtValue {
    name: String,
    value: ParamExtValue,
    index: u16,
    count: u16,
}

/// PARAM_EXT client for one component of the target system (e.g. camera 100).
#[derive(Clone)]
pub struct ParamExtManager {
    conn: Conn,
    compid: u8,
    cfg: ParamExtConfig,
    table: Arc<RwLock<BTreeMap<String, ParamExtValue>>>,
}

impl ParamExtManager {
    /// Manager for component `compid` of the connection's target system.
    pub fn new(conn: Conn, compid: u8) -> Self {
        Self::with_config(conn, compid, ParamExtConfig::default())
    }

    pub fn with_config(conn: Conn, compid: u8, cfg: ParamExtConfig) -> Self {
        ParamExtManager {
            conn,
            compid,
            cfg,
            table: Arc::default(),
        }
    }

    /// Component id served.
    pub fn compid(&self) -> u8 {
        self.compid
    }

    /// Cached values (after fetch/read/set).
    pub fn table(&self) -> BTreeMap<String, ParamExtValue> {
        self.table.read().clone()
    }

    /// Cached value.
    pub fn get(&self, name: &str) -> Option<ParamExtValue> {
        self.table.read().get(name).cloned()
    }

    fn is_from_component(&self, f: &Frame) -> bool {
        self.conn
            .target()
            .is_some_and(|t| f.header.system_id == t.sysid as u32)
            && f.header.component_id == self.compid
    }

    fn value_of(&self, f: &Frame) -> Option<ExtValue> {
        if !self.is_from_component(f) {
            return None;
        }
        match &f.msg {
            MavMessage::PARAM_EXT_VALUE(d) => Some(ExtValue {
                name: chars_to_string(&d.param_id),
                value: ParamExtValue::from_wire(&d.param_value, d.param_type),
                index: d.param_index,
                count: d.param_count,
            }),
            _ => None,
        }
    }

    fn read_req(&self, sysid: u8, name: &str, index: i16) -> Result<()> {
        self.conn.send(&MavMessage::PARAM_EXT_REQUEST_READ(
            PARAM_EXT_REQUEST_READ_DATA {
                param_index: index,
                target_system: sysid,
                target_component: self.compid,
                param_id: string_to_chars(name),
            },
        ))
    }

    /// Fetch every parameter of the component (blocking).
    pub fn fetch_all_blocking(&self, ctx: &TaskCtx) -> Result<BTreeMap<String, ParamExtValue>> {
        let t = self.conn.require_target()?;
        let rx = self.conn.subscribe();
        self.conn.send(&MavMessage::PARAM_EXT_REQUEST_LIST(
            PARAM_EXT_REQUEST_LIST_DATA {
                target_system: t.sysid,
                target_component: self.compid,
            },
        ))?;
        let mut got: BTreeMap<u16, (String, ParamExtValue)> = BTreeMap::new();
        let mut count: Option<u16> = None;
        let mut rounds = 0;
        let mut last = Instant::now();
        loop {
            if let Some(c) = count {
                if got.len() >= c as usize {
                    break;
                }
            }
            let v = wait_for(&rx, ctx, Duration::from_millis(50), |f| self.value_of(f))?;
            if let Some(v) = v {
                last = Instant::now();
                if v.count > 0 {
                    count = Some(v.count);
                }
                if v.index != u16::MAX {
                    got.insert(v.index, (v.name, v.value));
                    ctx.progress(got.len() as u64, count.unwrap_or(0) as u64, "PARAM_EXT");
                }
                continue;
            }
            if last.elapsed() < self.cfg.gap_timeout {
                continue;
            }
            rounds += 1;
            if rounds > self.cfg.max_rounds {
                return Err(CoreError::Timeout(format!(
                    "PARAM_EXT list: {} of {:?}",
                    got.len(),
                    count
                )));
            }
            last = Instant::now();
            match count {
                None => self.conn.send(&MavMessage::PARAM_EXT_REQUEST_LIST(
                    PARAM_EXT_REQUEST_LIST_DATA {
                        target_system: t.sysid,
                        target_component: self.compid,
                    },
                ))?,
                Some(c) => {
                    for i in (0..c).filter(|i| !got.contains_key(i)) {
                        self.read_req(t.sysid, "", i as i16)?;
                    }
                }
            }
        }
        let map: BTreeMap<String, ParamExtValue> = got.into_values().collect();
        *self.table.write() = map.clone();
        Ok(map)
    }

    /// Read one parameter by name (blocking).
    pub fn read_blocking(&self, ctx: &TaskCtx, name: &str) -> Result<ParamExtValue> {
        let t = self.conn.require_target()?;
        let rx = self.conn.subscribe();
        for _ in 0..=self.cfg.retries {
            self.read_req(t.sysid, name, -1)?;
            if let Some(v) = wait_for(&rx, ctx, self.cfg.ack_timeout, |f| {
                self.value_of(f).filter(|v| v.name == name)
            })? {
                self.table.write().insert(v.name, v.value.clone());
                return Ok(v.value);
            }
        }
        Err(CoreError::Timeout(format!("PARAM_EXT read {name}")))
    }

    /// Set a parameter and wait for PARAM_EXT_ACK (blocking). IN_PROGRESS acks keep waiting.
    pub fn set_blocking(
        &self,
        ctx: &TaskCtx,
        name: &str,
        value: ParamExtValue,
    ) -> Result<ParamExtValue> {
        let t = self.conn.require_target()?;
        if name.is_empty() || name.len() > 16 {
            return Err(CoreError::InvalidArgument(format!(
                "bad PARAM_EXT name {name:?}"
            )));
        }
        let rx = self.conn.subscribe();
        let msg = MavMessage::PARAM_EXT_SET(PARAM_EXT_SET_DATA {
            target_system: t.sysid,
            target_component: self.compid,
            param_id: string_to_chars(name),
            param_value: CharArray::new(value.to_wire()),
            param_type: value.ext_type(),
        });
        for _ in 0..=self.cfg.retries {
            self.conn.send(&msg)?;
            let mut deadline = Instant::now() + self.cfg.ack_timeout;
            while Instant::now() < deadline {
                let left = deadline.saturating_duration_since(Instant::now());
                let ack = wait_for(&rx, ctx, left, |f| match &f.msg {
                    MavMessage::PARAM_EXT_ACK(d)
                        if self.is_from_component(f) && chars_to_string(&d.param_id) == name =>
                    {
                        Some((
                            d.param_result,
                            ParamExtValue::from_wire(&d.param_value, d.param_type),
                        ))
                    }
                    _ => None,
                })?;
                match ack {
                    Some((ParamAck::PARAM_ACK_ACCEPTED, v)) => {
                        self.table.write().insert(name.to_string(), v.clone());
                        return Ok(v);
                    }
                    Some((ParamAck::PARAM_ACK_IN_PROGRESS, _)) => {
                        deadline = Instant::now() + self.cfg.ack_timeout * 4
                    }
                    Some((r, v)) => {
                        return Err(CoreError::ParamRejected {
                            name: format!("{name} ({r:?})"),
                            requested: value.as_f64().unwrap_or(f64::NAN),
                            actual: v.as_f64().unwrap_or(f64::NAN),
                        });
                    }
                    None => break,
                }
            }
        }
        Err(CoreError::Timeout(format!("PARAM_EXT set {name}")))
    }

    /// Task wrapper of [`fetch_all_blocking`](Self::fetch_all_blocking).
    pub fn fetch_all(&self) -> Task<BTreeMap<String, ParamExtValue>> {
        let me = self.clone();
        Task::spawn("param-ext-list", move |ctx| me.fetch_all_blocking(ctx))
    }

    /// Task wrapper of [`read_blocking`](Self::read_blocking).
    pub fn read(&self, name: &str) -> Task<ParamExtValue> {
        let (me, n) = (self.clone(), name.to_string());
        Task::spawn("param-ext-read", move |ctx| me.read_blocking(ctx, &n))
    }

    /// Task wrapper of [`set_blocking`](Self::set_blocking).
    pub fn set(&self, name: &str, value: ParamExtValue) -> Task<ParamExtValue> {
        let (me, n) = (self.clone(), name.to_string());
        Task::spawn("param-ext-set", move |ctx| me.set_blocking(ctx, &n, value))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{FakeConfig, Faults, conn_pair};

    const T: Duration = Duration::from_secs(30);

    #[test]
    fn wire_roundtrip_all_types() {
        let vals = [
            ParamExtValue::U8(200),
            ParamExtValue::I8(-5),
            ParamExtValue::U16(60000),
            ParamExtValue::I16(-30000),
            ParamExtValue::U32(4_000_000_000),
            ParamExtValue::I32(-2_000_000_000),
            ParamExtValue::U64(u64::MAX - 3),
            ParamExtValue::I64(i64::MIN + 9),
            ParamExtValue::F32(1.25),
            ParamExtValue::F64(-3.5e100),
            ParamExtValue::Custom(b"hello".to_vec()),
        ];
        for v in vals {
            assert_eq!(ParamExtValue::from_wire(&v.to_wire(), v.ext_type()), v);
        }
        assert_eq!(ParamExtValue::Custom(b"x".to_vec()).as_f64(), None);
        assert_eq!(
            ParamExtValue::U8(3).with_value(300.0),
            ParamExtValue::U8(255)
        );
        assert_eq!(ParamExtValue::Custom(b"abc".to_vec()).to_string(), "abc");
        assert_eq!(ParamExtValue::I16(-4).to_string(), "-4");
    }

    fn fast() -> ParamExtConfig {
        ParamExtConfig {
            gap_timeout: Duration::from_millis(150),
            max_rounds: 20,
            ack_timeout: Duration::from_millis(200),
            retries: 10,
        }
    }

    #[test]
    fn camera_fetch_read_set() {
        let (conn, fake) = conn_pair(FakeConfig::default());
        let m = ParamExtManager::with_config(conn, MAV_COMP_ID_CAMERA, fast());
        let all = m.fetch_all().wait_timeout(T).unwrap().unwrap();
        assert_eq!(all.len(), fake.state().ext_params.len());
        assert_eq!(all["CAM_MODE"], ParamExtValue::U32(0));
        assert_eq!(
            m.read("CAM_EV").wait_timeout(T).unwrap().unwrap(),
            ParamExtValue::F32(0.0)
        );
        let v = m
            .set("CAM_EV", ParamExtValue::F32(1.5))
            .wait_timeout(T)
            .unwrap()
            .unwrap();
        assert_eq!(v, ParamExtValue::F32(1.5));
        assert_eq!(m.get("CAM_EV"), Some(ParamExtValue::F32(1.5)));
        assert!(
            fake.state()
                .ext_params
                .iter()
                .any(|(n, v)| n == "CAM_EV" && *v == ParamExtValue::F32(1.5))
        );
        // slow param: IN_PROGRESS then ACCEPTED
        let v = m
            .set("CAM_WBMODE", ParamExtValue::U32(3))
            .wait_timeout(T)
            .unwrap()
            .unwrap();
        assert_eq!(v, ParamExtValue::U32(3));
        // unknown -> FAILED ack -> rejected
        assert!(matches!(
            m.set("NOPE", ParamExtValue::U8(1)).wait_timeout(T).unwrap(),
            Err(CoreError::ParamRejected { .. })
        ));
        assert!(
            m.set("", ParamExtValue::U8(1))
                .wait_timeout(T)
                .unwrap()
                .is_err()
        );
    }

    #[test]
    fn camera_fetch_lossy() {
        let (conn, fake) = conn_pair(FakeConfig {
            faults: Faults {
                drop: 0.3,
                drop_incoming: 0.1,
                seed: 11,
                ..Default::default()
            },
            ..Default::default()
        });
        let m = ParamExtManager::with_config(conn, MAV_COMP_ID_CAMERA, fast());
        let all = m.fetch_all().wait_timeout(T).unwrap().unwrap();
        assert_eq!(all.len(), fake.state().ext_params.len());
    }

    #[test]
    fn wrong_component_times_out() {
        let (conn, _fake) = conn_pair(FakeConfig::default());
        let m = ParamExtManager::with_config(
            conn,
            MAV_COMP_ID_GIMBAL,
            ParamExtConfig {
                gap_timeout: Duration::from_millis(50),
                max_rounds: 1,
                ack_timeout: Duration::from_millis(50),
                retries: 0,
            },
        );
        assert!(matches!(
            m.fetch_all().wait_timeout(T).unwrap(),
            Err(CoreError::Timeout(_))
        ));
        assert!(matches!(
            m.read("X").wait_timeout(T).unwrap(),
            Err(CoreError::Timeout(_))
        ));
    }
}
