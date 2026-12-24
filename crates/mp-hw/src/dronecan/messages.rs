//! `uavcan.protocol.NodeStatus` (341) and `uavcan.protocol.GetNodeInfo` (service 1) codecs.
//!
//! UAVCAN v0 packing: multi-byte integers little-endian; sub-byte fields fill each byte from its most
//! significant bit.

use super::CanError;
use super::bits::{BitReader, BitWriter, len_bits};
use super::frame::CanId;

pub const NODE_STATUS_ID: u16 = 341;
pub const NODE_STATUS_SIGNATURE: u64 = 0x0F08_68D0_C1A7_C6F1;
pub const GET_NODE_INFO_ID: u8 = 1;
pub const GET_NODE_INFO_SIGNATURE: u64 = 0xEE46_8A81_21C4_6A9E;

/// Data type signature for the transfers this crate understands.
pub fn signature_for(id: &CanId) -> Option<u64> {
    match *id {
        CanId::Message {
            type_id: NODE_STATUS_ID,
            ..
        } => Some(NODE_STATUS_SIGNATURE),
        CanId::Service {
            service_id: GET_NODE_INFO_ID,
            ..
        } => Some(GET_NODE_INFO_SIGNATURE),
        CanId::Service {
            service_id: super::param::GET_SET_ID,
            ..
        } => Some(super::param::GET_SET_SIGNATURE),
        CanId::Service {
            service_id: super::param::EXECUTE_OPCODE_ID,
            ..
        } => Some(super::param::EXECUTE_OPCODE_SIGNATURE),
        CanId::Service {
            service_id: super::file::BEGIN_FIRMWARE_UPDATE_ID,
            ..
        } => Some(super::file::BEGIN_FIRMWARE_UPDATE_SIGNATURE),
        CanId::Service {
            service_id: super::file::FILE_READ_ID,
            ..
        } => Some(super::file::FILE_READ_SIGNATURE),
        _ => None,
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum NodeHealth {
    Ok,
    Warning,
    Error,
    Critical,
}

impl NodeHealth {
    pub fn from_bits(b: u8) -> Self {
        match b & 3 {
            0 => NodeHealth::Ok,
            1 => NodeHealth::Warning,
            2 => NodeHealth::Error,
            _ => NodeHealth::Critical,
        }
    }
    pub fn bits(self) -> u8 {
        self as u8
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum NodeMode {
    Operational,
    Initialization,
    Maintenance,
    SoftwareUpdate,
    Offline,
    Unknown(u8),
}

impl NodeMode {
    pub fn from_bits(b: u8) -> Self {
        match b & 7 {
            0 => NodeMode::Operational,
            1 => NodeMode::Initialization,
            2 => NodeMode::Maintenance,
            3 => NodeMode::SoftwareUpdate,
            7 => NodeMode::Offline,
            x => NodeMode::Unknown(x),
        }
    }
    pub fn bits(self) -> u8 {
        match self {
            NodeMode::Operational => 0,
            NodeMode::Initialization => 1,
            NodeMode::Maintenance => 2,
            NodeMode::SoftwareUpdate => 3,
            NodeMode::Offline => 7,
            NodeMode::Unknown(x) => x & 7,
        }
    }
}

/// NodeStatus (7 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct NodeStatus {
    pub uptime_sec: u32,
    pub health: NodeHealth,
    pub mode: NodeMode,
    pub sub_mode: u8,
    pub vendor_status: u16,
}

impl NodeStatus {
    pub const SIZE: usize = 7;

    pub fn decode(p: &[u8]) -> Result<Self, CanError> {
        let b = p.get(..7).ok_or(CanError::TooShort("NodeStatus"))?;
        Ok(Self {
            uptime_sec: u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            health: NodeHealth::from_bits(b[4] >> 6),
            mode: NodeMode::from_bits(b[4] >> 3),
            sub_mode: b[4] & 7,
            vendor_status: u16::from_le_bytes([b[5], b[6]]),
        })
    }

    pub fn encode(&self) -> [u8; 7] {
        let u = self.uptime_sec.to_le_bytes();
        let v = self.vendor_status.to_le_bytes();
        [
            u[0],
            u[1],
            u[2],
            u[3],
            (self.health.bits() << 6) | (self.mode.bits() << 3) | (self.sub_mode & 7),
            v[0],
            v[1],
        ]
    }
}

/// uavcan.protocol.SoftwareVersion (15 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub struct SoftwareVersion {
    pub major: u8,
    pub minor: u8,
    pub optional_field_flags: u8,
    pub vcs_commit: u32,
    pub image_crc: u64,
}

impl SoftwareVersion {
    /// `1.2 (abcdef12)` style display (commit only when its flag is set).
    pub fn display(&self) -> String {
        if self.optional_field_flags & 1 != 0 {
            format!("{}.{} ({:08x})", self.major, self.minor, self.vcs_commit)
        } else {
            format!("{}.{}", self.major, self.minor)
        }
    }
}

/// uavcan.protocol.HardwareVersion.
#[derive(Debug, Clone, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub struct HardwareVersion {
    pub major: u8,
    pub minor: u8,
    pub unique_id: [u8; 16],
    pub certificate: Vec<u8>,
}

/// GetNodeInfo response (the request is empty).
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct GetNodeInfoResponse {
    pub status: NodeStatus,
    pub software: SoftwareVersion,
    pub hardware: HardwareVersion,
    pub name: String,
}

impl GetNodeInfoResponse {
    /// Decode. `fd` = the transfer came over CAN FD, where tail-array optimisation is disabled (the name carries a
    /// 7-bit length prefix and any trailing frame padding is ignored).
    pub fn decode(p: &[u8], fd: bool) -> Result<Self, CanError> {
        let short = CanError::TooShort("GetNodeInfo");
        let status = NodeStatus::decode(p)?;
        let mut r = BitReader::new(p.get(7..).ok_or(short.clone())?);
        let mut u = |n| r.read(n).ok_or(short.clone());
        let software = SoftwareVersion {
            major: u(8)? as u8,
            minor: u(8)? as u8,
            optional_field_flags: u(8)? as u8,
            vcs_commit: u(32)? as u32,
            image_crc: u(64)?,
        };
        let (hw_major, hw_minor) = (u(8)? as u8, u(8)? as u8);
        drop(u);
        let mut unique_id = [0u8; 16];
        unique_id.copy_from_slice(&r.read_bytes(16).ok_or(short.clone())?);
        let cert_len = r.read(8).ok_or(short.clone())? as usize;
        let certificate = r.read_bytes(cert_len).ok_or(short.clone())?;
        let name_len = if fd {
            (r.read(len_bits(80)).ok_or(short.clone())? as usize).min(80)
        } else {
            r.remaining_bytes().min(80)
        };
        let name_bytes = r.read_bytes(name_len).ok_or(short)?;
        Ok(Self {
            status,
            software,
            hardware: HardwareVersion {
                major: hw_major,
                minor: hw_minor,
                unique_id,
                certificate,
            },
            name: crate::c_string(&name_bytes),
        })
    }

    pub fn encode(&self, fd: bool) -> Vec<u8> {
        let mut w = BitWriter::new();
        w.write_bytes(&self.status.encode());
        let s = &self.software;
        w.write_bytes(&[s.major, s.minor, s.optional_field_flags]);
        w.write(u64::from(s.vcs_commit), 32);
        w.write(s.image_crc, 64);
        w.write_bytes(&[self.hardware.major, self.hardware.minor]);
        w.write_bytes(&self.hardware.unique_id);
        let cert = &self.hardware.certificate[..self.hardware.certificate.len().min(255)];
        w.write(cert.len() as u64, 8);
        w.write_bytes(cert);
        let name = self.name.as_bytes();
        let name = &name[..name.len().min(80)];
        if fd {
            w.write(name.len() as u64, len_bits(80));
        }
        w.write_bytes(name);
        w.finish()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn status() -> NodeStatus {
        NodeStatus {
            uptime_sec: 1234,
            health: NodeHealth::Warning,
            mode: NodeMode::Maintenance,
            sub_mode: 5,
            vendor_status: 0xBEEF,
        }
    }

    #[test]
    fn node_status_codec() {
        let b = status().encode();
        assert_eq!(b[4], (1 << 6) | (2 << 3) | 5);
        assert_eq!(NodeStatus::decode(&b).unwrap(), status());
        assert!(NodeStatus::decode(&b[..6]).is_err());
        assert_eq!(NodeMode::from_bits(7), NodeMode::Offline);
        assert_eq!(NodeMode::from_bits(5), NodeMode::Unknown(5));
        assert_eq!(NodeMode::Unknown(5).bits(), 5);
        assert_eq!(NodeHealth::from_bits(3), NodeHealth::Critical);
        assert_eq!(NodeHealth::Error.bits(), 2);
    }

    #[test]
    fn node_info_codec() {
        let r = GetNodeInfoResponse {
            status: status(),
            software: SoftwareVersion {
                major: 1,
                minor: 4,
                optional_field_flags: 1,
                vcs_commit: 0xabcdef12,
                image_crc: 99,
            },
            hardware: HardwareVersion {
                major: 2,
                minor: 0,
                unique_id: [7; 16],
                certificate: vec![1, 2, 3],
            },
            name: "org.ardupilot.here3".into(),
        };
        let b = r.encode(false);
        assert_eq!(b.len(), 41 + 3 + r.name.len());
        assert_eq!(GetNodeInfoResponse::decode(&b, false).unwrap(), r);
        // FD: explicit name length, trailing padding ignored
        let mut fdb = r.encode(true);
        fdb.extend([0u8; 5]);
        assert_eq!(GetNodeInfoResponse::decode(&fdb, true).unwrap(), r);
        assert_eq!(r.software.display(), "1.4 (abcdef12)");
        assert_eq!(
            SoftwareVersion {
                major: 1,
                minor: 2,
                ..Default::default()
            }
            .display(),
            "1.2"
        );
        assert!(GetNodeInfoResponse::decode(&b[..30], false).is_err());
        assert!(GetNodeInfoResponse::decode(&b[..42], false).is_err()); // certificate truncated
        assert!(GetNodeInfoResponse::decode(&b[..10], false).is_err());
    }

    #[test]
    fn signatures() {
        assert_eq!(
            signature_for(&CanId::Message {
                priority: 0,
                type_id: 341,
                source: 1
            }),
            Some(NODE_STATUS_SIGNATURE)
        );
        assert_eq!(
            signature_for(&CanId::Service {
                priority: 0,
                service_id: 1,
                request: false,
                destination: 1,
                source: 2
            }),
            Some(GET_NODE_INFO_SIGNATURE)
        );
        assert_eq!(
            signature_for(&CanId::Message {
                priority: 0,
                type_id: 1,
                source: 1
            }),
            None
        );
        let svc = |service_id| CanId::Service {
            priority: 0,
            service_id,
            request: true,
            destination: 1,
            source: 2,
        };
        assert_eq!(signature_for(&svc(11)), Some(0xA7B6_22F9_39D1_A4D5));
        assert_eq!(signature_for(&svc(10)), Some(0x3B13_1AC5_EB69_D2CD));
        assert_eq!(signature_for(&svc(40)), Some(0xB7D7_25DF_7272_4126));
        assert_eq!(signature_for(&svc(48)), Some(0x8DCD_CA93_9F33_F678));
        assert_eq!(signature_for(&svc(99)), None);
    }
}
