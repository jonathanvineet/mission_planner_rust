//! `uavcan.protocol.NodeStatus` (341) and `uavcan.protocol.GetNodeInfo` (service 1) codecs.
//!
//! UAVCAN v0 packing: multi-byte integers little-endian; sub-byte fields fill each byte from its most
//! significant bit.

use super::CanError;
use super::frame::CanId;

pub const NODE_STATUS_ID: u16 = 341;
pub const NODE_STATUS_SIGNATURE: u64 = 0x0F08_68D0_C1A7_C6F1;
pub const GET_NODE_INFO_ID: u8 = 1;
pub const GET_NODE_INFO_SIGNATURE: u64 = 0xEE46_8A81_21C4_6A9E;

/// Data type signature for the transfers this crate understands.
pub fn signature_for(id: &CanId) -> Option<u64> {
    match *id {
        CanId::Message { type_id: NODE_STATUS_ID, .. } => Some(NODE_STATUS_SIGNATURE),
        CanId::Service { service_id: GET_NODE_INFO_ID, .. } => Some(GET_NODE_INFO_SIGNATURE),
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
        [u[0], u[1], u[2], u[3], (self.health.bits() << 6) | (self.mode.bits() << 3) | (self.sub_mode & 7), v[0], v[1]]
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
    pub fn decode(p: &[u8]) -> Result<Self, CanError> {
        let short = CanError::TooShort("GetNodeInfo");
        let status = NodeStatus::decode(p)?;
        let s = p.get(7..22).ok_or(short.clone())?;
        let software = SoftwareVersion {
            major: s[0],
            minor: s[1],
            optional_field_flags: s[2],
            vcs_commit: u32::from_le_bytes([s[3], s[4], s[5], s[6]]),
            image_crc: u64::from_le_bytes([s[7], s[8], s[9], s[10], s[11], s[12], s[13], s[14]]),
        };
        let h = p.get(22..41).ok_or(short.clone())?;
        let mut unique_id = [0u8; 16];
        unique_id.copy_from_slice(&h[2..18]);
        let cert_len = usize::from(h[18]);
        let certificate = p.get(41..41 + cert_len).ok_or(short)?.to_vec();
        let name_bytes = p.get(41 + cert_len..).unwrap_or(&[]);
        let name_bytes = name_bytes.get(..name_bytes.len().min(80)).unwrap_or(&[]);
        Ok(Self {
            status,
            software,
            hardware: HardwareVersion { major: h[0], minor: h[1], unique_id, certificate },
            name: crate::c_string(name_bytes),
        })
    }

    pub fn encode(&self) -> Vec<u8> {
        let mut out = self.status.encode().to_vec();
        let s = &self.software;
        out.extend([s.major, s.minor, s.optional_field_flags]);
        out.extend(s.vcs_commit.to_le_bytes());
        out.extend(s.image_crc.to_le_bytes());
        out.extend([self.hardware.major, self.hardware.minor]);
        out.extend(self.hardware.unique_id);
        let cert = &self.hardware.certificate[..self.hardware.certificate.len().min(255)];
        out.push(cert.len() as u8);
        out.extend_from_slice(cert);
        let name = self.name.as_bytes();
        out.extend_from_slice(&name[..name.len().min(80)]);
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn status() -> NodeStatus {
        NodeStatus { uptime_sec: 1234, health: NodeHealth::Warning, mode: NodeMode::Maintenance, sub_mode: 5, vendor_status: 0xBEEF }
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
            software: SoftwareVersion { major: 1, minor: 4, optional_field_flags: 1, vcs_commit: 0xabcdef12, image_crc: 99 },
            hardware: HardwareVersion { major: 2, minor: 0, unique_id: [7; 16], certificate: vec![1, 2, 3] },
            name: "org.ardupilot.here3".into(),
        };
        let b = r.encode();
        assert_eq!(b.len(), 41 + 3 + r.name.len());
        assert_eq!(GetNodeInfoResponse::decode(&b).unwrap(), r);
        assert_eq!(r.software.display(), "1.4 (abcdef12)");
        assert_eq!(SoftwareVersion { major: 1, minor: 2, ..Default::default() }.display(), "1.2");
        assert!(GetNodeInfoResponse::decode(&b[..30]).is_err());
        assert!(GetNodeInfoResponse::decode(&b[..42]).is_err()); // certificate truncated
        assert!(GetNodeInfoResponse::decode(&b[..10]).is_err());
    }

    #[test]
    fn signatures() {
        assert_eq!(signature_for(&CanId::Message { priority: 0, type_id: 341, source: 1 }), Some(NODE_STATUS_SIGNATURE));
        assert_eq!(
            signature_for(&CanId::Service { priority: 0, service_id: 1, request: false, destination: 1, source: 2 }),
            Some(GET_NODE_INFO_SIGNATURE)
        );
        assert_eq!(signature_for(&CanId::Message { priority: 0, type_id: 1, source: 1 }), None);
    }
}
