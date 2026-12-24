//! DroneCAN (UAVCAN v0) over the MAVLink CAN tunnel (`CAN_FRAME` / `CANFD_FRAME`, enabled with
//! `MAV_CMD_CAN_FORWARD`): frame-id codec, tail byte, multi-frame transfer reassembly with transfer CRC,
//! `uavcan.protocol.NodeStatus` and `GetNodeInfo`, and a node table for the GUI.

pub mod frame;
pub mod messages;
pub mod monitor;
pub mod transfer;

pub use frame::{CanFrame, CanId, TailByte, can_forward_cmd, frame_from_mavlink, frame_to_mavlink};
pub use messages::{
    GET_NODE_INFO_ID, GET_NODE_INFO_SIGNATURE, GetNodeInfoResponse, HardwareVersion, NODE_STATUS_ID, NODE_STATUS_SIGNATURE,
    NodeHealth, NodeMode, NodeStatus, SoftwareVersion, signature_for,
};
pub use monitor::{CanNode, DroneCanMonitor, MonitorConfig, NodeTable, get_node_info_request};
pub use transfer::{Reassembler, Transfer, crc16_ccitt, encode_transfer, transfer_crc};

/// Errors decoding DroneCAN data.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum CanError {
    #[error("payload too short for {0}")]
    TooShort(&'static str),
    #[error("frame has no data")]
    Empty,
    #[error("payload too large ({0} bytes)")]
    TooLarge(usize),
}
