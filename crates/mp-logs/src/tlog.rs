//! Mission Planner telemetry logs (`.tlog`) → [`LogData`]: each MAVLink message type becomes a table whose
//! columns are the message's fields (plus `_sysid` / `_compid`), timestamped with the tlog's Unix µs clock.

use mavlink::{MavlinkVersion, Message};

use crate::data::{LogData, LogFormat, LogKind, Value, VehicleKind};

type MavMsg = mavlink::dialects::ardupilotmega::MavMessage;

const MIN_TS_US: u64 = 946_684_800_000_000; // 2000-01-01
const MAX_TS_US: u64 = 4_102_444_800_000_000; // 2100-01-01

/// One decoded tlog record.
#[derive(Debug, Clone)]
pub struct TlogMessage {
    pub timestamp_us: u64,
    pub sysid: u32,
    pub compid: u8,
    pub msg: MavMsg,
}

enum One {
    NeedMore,
    Invalid,
    Frame(Box<(u32, u8, MavMsg)>, usize),
}

fn decode_one(b: &[u8]) -> One {
    let Some(&stx) = b.first() else {
        return One::NeedMore;
    };
    let (version, hs, sig) = match stx {
        0xFE => (MavlinkVersion::V1, 5usize, 0usize),
        0xFD => {
            let Some(&fl) = b.get(2) else {
                return One::NeedMore;
            };
            if fl & !0x03 != 0 {
                return One::Invalid;
            }
            (
                MavlinkVersion::V2,
                if fl & 0x02 != 0 { 12 } else { 9 },
                if fl & 0x01 != 0 { 13 } else { 0 },
            )
        }
        _ => return One::Invalid,
    };
    let Some(&len) = b.get(1) else {
        return One::NeedMore;
    };
    let plen = usize::from(len);
    let total = 1 + hs + plen + 2 + sig;
    if b.len() < total {
        return One::NeedMore;
    }
    let h = b.get(1..1 + hs).unwrap_or(&[]);
    let (sysid, compid, msgid) = if version == MavlinkVersion::V1 {
        (
            u32::from(h.get(2).copied().unwrap_or(0)),
            h.get(3).copied().unwrap_or(0),
            u32::from(h.get(4).copied().unwrap_or(0)),
        )
    } else if hs == 12 {
        let s = h
            .get(4..8)
            .map(|x| u32::from_le_bytes([x[0], x[1], x[2], x[3]]))
            .unwrap_or(0);
        let m = h
            .get(9..12)
            .map(|x| u32::from_le_bytes([x[0], x[1], x[2], 0]))
            .unwrap_or(0);
        (s, h.get(8).copied().unwrap_or(0), m)
    } else {
        let m = h
            .get(6..9)
            .map(|x| u32::from_le_bytes([x[0], x[1], x[2], 0]))
            .unwrap_or(0);
        (
            u32::from(h.get(4).copied().unwrap_or(0)),
            h.get(5).copied().unwrap_or(0),
            m,
        )
    };
    let extra = MavMsg::extra_crc(msgid);
    let crc = mavlink::calculate_crc(b.get(1..1 + hs + plen).unwrap_or(&[]), extra);
    let got = b
        .get(1 + hs + plen..3 + hs + plen)
        .map(|x| u16::from_le_bytes([x[0], x[1]]));
    if got != Some(crc) {
        return One::Invalid;
    }
    match MavMsg::parse(version, msgid, b.get(1 + hs..1 + hs + plen).unwrap_or(&[])) {
        Ok(m) => One::Frame(Box::new((sysid, compid, m)), total),
        Err(_) => One::Invalid,
    }
}

/// Decode every valid record of a tlog, resynchronising over corruption.
pub fn read_tlog(bytes: &[u8]) -> (Vec<TlogMessage>, u64) {
    let mut out = Vec::new();
    let mut skipped = 0u64;
    let mut i = 0usize;
    while i + 16 <= bytes.len() {
        let ts = bytes
            .get(i..i + 8)
            .map(|b| u64::from_be_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]))
            .unwrap_or(0);
        if (MIN_TS_US..MAX_TS_US).contains(&ts) {
            if let One::Frame(f, len) = decode_one(bytes.get(i + 8..).unwrap_or(&[])) {
                let (sysid, compid, msg) = *f;
                out.push(TlogMessage {
                    timestamp_us: ts,
                    sysid,
                    compid,
                    msg,
                });
                i += 8 + len;
                continue;
            }
        }
        i += 1;
        skipped += 1;
    }
    skipped += (bytes.len().saturating_sub(i)) as u64;
    (out, skipped)
}

fn is_text_field(name: &str) -> bool {
    matches!(
        name,
        "text" | "param_id" | "name" | "key" | "callsign" | "vendor_name" | "model_name" | "uri"
    )
}

/// Flatten one MAVLink message to (field names, values) via its serde representation.
pub fn flatten(msg: &MavMsg) -> (Vec<String>, Vec<Value>) {
    let mut names = Vec::new();
    let mut vals = Vec::new();
    let Ok(serde_json::Value::Object(map)) = serde_json::to_value(msg) else {
        return (names, vals);
    };
    for (k, v) in map {
        if k == "type" {
            continue;
        }
        let val = match v {
            serde_json::Value::Number(n) => Value::Num(n.as_f64().unwrap_or(f64::NAN)),
            serde_json::Value::Bool(b) => Value::Num(if b { 1.0 } else { 0.0 }),
            serde_json::Value::String(s) => Value::Text(s.trim_end_matches('\0').to_string()),
            serde_json::Value::Object(o) => match (o.get("type"), o.get("bits")) {
                (Some(serde_json::Value::String(s)), _) => Value::Text(s.clone()),
                (_, Some(serde_json::Value::Number(n))) => {
                    Value::Num(n.as_f64().unwrap_or(f64::NAN))
                }
                _ => Value::Text(serde_json::Value::Object(o).to_string()),
            },
            serde_json::Value::Array(a) => {
                let nums: Vec<f64> = a.iter().filter_map(serde_json::Value::as_f64).collect();
                if is_text_field(&k) && nums.len() == a.len() {
                    let bytes: Vec<u8> = nums
                        .iter()
                        .map(|x| *x as u8)
                        .take_while(|b| *b != 0)
                        .collect();
                    Value::Text(String::from_utf8_lossy(&bytes).into_owned())
                } else if nums.len() == a.len() {
                    Value::Array(nums)
                } else {
                    Value::Text(serde_json::Value::Array(a).to_string())
                }
            }
            serde_json::Value::Null => Value::Num(f64::NAN),
        };
        names.push(k);
        vals.push(val);
    }
    (names, vals)
}

fn vehicle_from_mavtype(s: &str) -> VehicleKind {
    if s.contains("ROTOR")
        || s.contains("COPTER")
        || s.contains("HELICOPTER")
        || s.contains("COAXIAL")
    {
        VehicleKind::Copter
    } else if s.contains("FIXED_WING") || s.contains("VTOL") {
        VehicleKind::Plane
    } else if s.contains("GROUND_ROVER") || s.contains("SURFACE_BOAT") {
        VehicleKind::Rover
    } else if s.contains("SUBMARINE") {
        VehicleKind::Sub
    } else if s.contains("ANTENNA_TRACKER") {
        VehicleKind::Tracker
    } else {
        VehicleKind::Unknown
    }
}

/// Parse a tlog into the unified log model.
pub fn parse_tlog(bytes: &[u8]) -> LogData {
    let (msgs, skipped) = read_tlog(bytes);
    let mut d = LogData::new(LogKind::Tlog);
    d.stats.bad_bytes = skipped;
    for m in &msgs {
        let name = m.msg.message_name();
        let (fields, mut vals) = flatten(&m.msg);
        if d.format(name).is_none() {
            let mut columns = vec!["_sysid".to_string(), "_compid".to_string()];
            columns.extend(fields);
            d.add_format(LogFormat {
                type_id: 0,
                name: name.to_string(),
                columns,
                instance_column: Some(0),
                ..Default::default()
            });
        }
        let mut row = Vec::with_capacity(vals.len() + 2);
        row.push(Value::Num(f64::from(m.sysid)));
        row.push(Value::Num(f64::from(m.compid)));
        row.append(&mut vals);
        d.push(name, Some(m.timestamp_us), row);
        if let mavlink::dialects::ardupilotmega::MavMessage::PARAM_VALUE(p) = &m.msg {
            let id = p
                .param_id
                .to_str()
                .unwrap_or("")
                .trim_end_matches('\0')
                .to_string();
            if !id.is_empty() {
                d.params.insert(id, f64::from(p.param_value));
            }
        }
        if d.vehicle == VehicleKind::Unknown {
            if let mavlink::dialects::ardupilotmega::MavMessage::HEARTBEAT(h) = &m.msg {
                d.vehicle = vehicle_from_mavtype(&format!("{:?}", h.mavtype));
            }
        }
    }
    let vehicle = d.vehicle;
    d.finalize();
    if vehicle != VehicleKind::Unknown {
        d.vehicle = vehicle;
    }
    d
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use mavlink::MavHeader;
    use mavlink::dialects::ardupilotmega::*;
    use proptest::prelude::*;

    pub(crate) fn build_tlog() -> Vec<u8> {
        let mut out = Vec::new();
        let t0 = 1_700_000_000_000_000u64;
        let mut push = |i: u64, sysid: u32, msg: &MavMessage, v: MavlinkVersion| {
            out.extend_from_slice(&(t0 + i * 100_000).to_be_bytes());
            let h = MavHeader {
                system_id: sysid,
                component_id: 1,
                sequence: i as u8,
            };
            mavlink::write_versioned_msg(&mut out, v, h, msg).unwrap();
        };
        let hb = |mode: u32, armed: bool| {
            MavMessage::HEARTBEAT(HEARTBEAT_DATA {
                custom_mode: mode,
                mavtype: MavType::MAV_TYPE_QUADROTOR,
                autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
                base_mode: if armed {
                    MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED
                } else {
                    MavModeFlag::empty()
                },
                system_status: MavState::MAV_STATE_ACTIVE,
                mavlink_version: 3,
            })
        };
        push(0, 1, &hb(0, false), MavlinkVersion::V2);
        push(1, 1, &hb(5, true), MavlinkVersion::V1);
        let gcs = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            mavtype: MavType::MAV_TYPE_GCS,
            autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
            ..Default::default()
        });
        push(2, 255, &gcs, MavlinkVersion::V2);
        for i in 0..5u64 {
            let gp = MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
                lat: -353_632_621 + i as i32 * 100,
                lon: 1_491_652_374,
                alt: 584_000,
                relative_alt: 10_000 + i as i32 * 1000,
                ..Default::default()
            });
            push(3 + i, 1, &gp, MavlinkVersion::V2);
        }
        let mut text = [0u8; 50];
        text[..11].copy_from_slice(b"PreArm: Bad");
        push(
            9,
            1,
            &MavMessage::STATUSTEXT(STATUSTEXT_DATA {
                severity: MavSeverity::MAV_SEVERITY_CRITICAL,
                text: text.into(),
                ..Default::default()
            }),
            MavlinkVersion::V2,
        );
        let mut pid = [0u8; 16];
        pid[..12].copy_from_slice(b"ARMING_CHECK");
        push(
            10,
            1,
            &MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
                param_id: pid.into(),
                param_value: 1.0,
                ..Default::default()
            }),
            MavlinkVersion::V2,
        );
        push(11, 1, &hb(6, false), MavlinkVersion::V2);
        out
    }

    #[test]
    fn tlog_to_logdata() {
        let mut b = vec![1, 2, 3];
        b.extend(build_tlog());
        let d = parse_tlog(&b);
        assert_eq!(d.kind, LogKind::Tlog);
        assert!(d.stats.bad_bytes >= 3);
        assert_eq!(d.count("HEARTBEAT"), 4);
        assert_eq!(d.vehicle, VehicleKind::Copter);
        assert_eq!(d.params.get("ARMING_CHECK"), Some(&1.0));
        let s = d.series("GLOBAL_POSITION_INT", "relative_alt").unwrap();
        assert_eq!(s.v.len(), 5);
        assert_eq!(s.v[4], 14_000.0);
        let hb = d.table("HEARTBEAT").unwrap();
        assert_eq!(
            hb.get(0, "mavtype"),
            Some(Value::Text("MAV_TYPE_QUADROTOR".into()))
        );
        let st = d.table("STATUSTEXT").unwrap();
        assert_eq!(st.get(0, "text"), Some(Value::Text("PreArm: Bad".into())));
        assert_eq!(
            d.series_key("HEARTBEAT[255].custom_mode").unwrap().v.len(),
            1
        );

        let modes = crate::events::mode_changes(&d);
        let names: Vec<&str> = modes.iter().map(|m| m.name.as_str()).collect();
        assert_eq!(names, vec!["Stabilize", "Loiter", "RTL"]);
        let ev = crate::events::events(&d);
        assert!(ev.iter().any(|e| e.kind == crate::events::EventKind::Armed));
        assert!(
            ev.iter()
                .any(|e| e.kind == crate::events::EventKind::Disarmed)
        );
        assert!(
            ev.iter()
                .any(|e| e.text == "PreArm: Bad" && e.code == Some(2))
        );
    }

    #[test]
    fn read_and_flatten() {
        let (m, skipped) = read_tlog(&build_tlog());
        assert_eq!(m.len(), 11);
        assert_eq!(skipped, 0);
        let (names, vals) = flatten(&m[0].msg);
        assert_eq!(names.len(), vals.len());
        assert!(names.contains(&"custom_mode".to_string()));
        assert_eq!(
            vehicle_from_mavtype("MAV_TYPE_FIXED_WING"),
            VehicleKind::Plane
        );
        assert_eq!(
            vehicle_from_mavtype("MAV_TYPE_GROUND_ROVER"),
            VehicleKind::Rover
        );
        assert_eq!(vehicle_from_mavtype("MAV_TYPE_SUBMARINE"), VehicleKind::Sub);
        assert_eq!(
            vehicle_from_mavtype("MAV_TYPE_ANTENNA_TRACKER"),
            VehicleKind::Tracker
        );
        assert_eq!(vehicle_from_mavtype("MAV_TYPE_GCS"), VehicleKind::Unknown);
    }

    proptest! {
        #[test]
        fn random_bytes_never_panic(data in proptest::collection::vec(any::<u8>(), 0..4096)) {
            let _ = parse_tlog(&data);
        }
    }
}
