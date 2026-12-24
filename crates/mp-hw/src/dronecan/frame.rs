//! CAN frames, DroneCAN 29-bit id layout, tail byte, and MAVLink tunnel conversion.

use mavlink::dialects::ardupilotmega::{
    CAN_FRAME_DATA, CANFD_FRAME_DATA, COMMAND_LONG_DATA, MavCmd, MavMessage,
};
use mp_mavlink::MavMsg;

/// Bit 31 marks an extended (29-bit) id in ArduPilot's CAN_FRAME ids.
pub const EFF_FLAG: u32 = 0x8000_0000;
pub const EXT_ID_MASK: u32 = 0x1FFF_FFFF;

/// Valid CAN FD data lengths.
pub const FD_LENGTHS: [usize; 16] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64];

/// A CAN (or CAN FD) frame.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CanFrame {
    /// 29-bit id (flag bits stripped).
    pub id: u32,
    pub data: Vec<u8>,
    /// 0-based bus index as used in CAN_FRAME.
    pub bus: u8,
    pub fd: bool,
}

/// Decoded DroneCAN 29-bit identifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CanId {
    Message {
        priority: u8,
        type_id: u16,
        source: u8,
    },
    Anonymous {
        priority: u8,
        discriminator: u16,
        type_id_low: u8,
    },
    Service {
        priority: u8,
        service_id: u8,
        request: bool,
        destination: u8,
        source: u8,
    },
}

impl CanId {
    pub fn decode(id: u32) -> CanId {
        let id = id & EXT_ID_MASK;
        let priority = ((id >> 24) & 0x1f) as u8;
        let source = (id & 0x7f) as u8;
        if id & 0x80 != 0 {
            CanId::Service {
                priority,
                service_id: ((id >> 16) & 0xff) as u8,
                request: id & 0x8000 != 0,
                destination: ((id >> 8) & 0x7f) as u8,
                source,
            }
        } else if source == 0 {
            CanId::Anonymous {
                priority,
                discriminator: ((id >> 10) & 0x3fff) as u16,
                type_id_low: ((id >> 8) & 0x3) as u8,
            }
        } else {
            CanId::Message {
                priority,
                type_id: ((id >> 8) & 0xffff) as u16,
                source,
            }
        }
    }

    pub fn encode(&self) -> u32 {
        match *self {
            CanId::Message {
                priority,
                type_id,
                source,
            } => {
                (u32::from(priority & 0x1f) << 24)
                    | (u32::from(type_id) << 8)
                    | u32::from(source & 0x7f)
            }
            CanId::Anonymous {
                priority,
                discriminator,
                type_id_low,
            } => {
                (u32::from(priority & 0x1f) << 24)
                    | (u32::from(discriminator & 0x3fff) << 10)
                    | (u32::from(type_id_low & 3) << 8)
            }
            CanId::Service {
                priority,
                service_id,
                request,
                destination,
                source,
            } => {
                (u32::from(priority & 0x1f) << 24)
                    | (u32::from(service_id) << 16)
                    | (u32::from(request) << 15)
                    | (u32::from(destination & 0x7f) << 8)
                    | 0x80
                    | u32::from(source & 0x7f)
            }
        }
    }

    /// Source node id (0 for anonymous).
    pub fn source(&self) -> u8 {
        match *self {
            CanId::Message { source, .. } | CanId::Service { source, .. } => source,
            CanId::Anonymous { .. } => 0,
        }
    }
}

/// The last byte of every DroneCAN frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TailByte {
    pub start: bool,
    pub end: bool,
    pub toggle: bool,
    pub transfer_id: u8,
}

impl TailByte {
    pub fn decode(b: u8) -> TailByte {
        TailByte {
            start: b & 0x80 != 0,
            end: b & 0x40 != 0,
            toggle: b & 0x20 != 0,
            transfer_id: b & 0x1f,
        }
    }

    pub fn encode(&self) -> u8 {
        (u8::from(self.start) << 7)
            | (u8::from(self.end) << 6)
            | (u8::from(self.toggle) << 5)
            | (self.transfer_id & 0x1f)
    }
}

/// Decode a tunnelled frame from CAN_FRAME / CANFD_FRAME (other messages → None). Lengths are clamped.
pub fn frame_from_mavlink(msg: &MavMsg) -> Option<CanFrame> {
    match msg {
        MavMessage::CAN_FRAME(d) => {
            let n = usize::from(d.len).min(8);
            Some(CanFrame {
                id: d.id & EXT_ID_MASK,
                data: d.data.get(..n)?.to_vec(),
                bus: d.bus,
                fd: false,
            })
        }
        MavMessage::CANFD_FRAME(d) => {
            let n = usize::from(d.len).min(64);
            Some(CanFrame {
                id: d.id & EXT_ID_MASK,
                data: d.data.get(..n)?.to_vec(),
                bus: d.bus,
                fd: true,
            })
        }
        _ => None,
    }
}

/// Wrap a frame for sending to the autopilot (`CANFD_FRAME` when `fd`, data truncated to 8/64 bytes).
pub fn frame_to_mavlink(f: &CanFrame, target_system: u8, target_component: u8) -> MavMsg {
    if f.fd {
        let mut data = [0u8; 64];
        let n = f.data.len().min(64);
        data[..n].copy_from_slice(f.data.get(..n).unwrap_or(&[]));
        MavMessage::CANFD_FRAME(CANFD_FRAME_DATA {
            id: (f.id & EXT_ID_MASK) | EFF_FLAG,
            target_system,
            target_component,
            bus: f.bus,
            len: n as u8,
            data,
        })
    } else {
        let mut data = [0u8; 8];
        let n = f.data.len().min(8);
        data[..n].copy_from_slice(f.data.get(..n).unwrap_or(&[]));
        MavMessage::CAN_FRAME(CAN_FRAME_DATA {
            id: (f.id & EXT_ID_MASK) | EFF_FLAG,
            target_system,
            target_component,
            bus: f.bus,
            len: n as u8,
            data,
        })
    }
}

/// `MAV_CMD_CAN_FORWARD`: forward bus `bus` (0-based) to this GCS, or `None` to stop forwarding.
/// ArduPilot stops forwarding after a few seconds without a refresh.
pub fn can_forward_cmd(target_system: u8, target_component: u8, bus: Option<u8>) -> MavMsg {
    MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_CAN_FORWARD,
        param1: bus.map(|b| f32::from(b) + 1.0).unwrap_or(0.0),
        target_system,
        target_component,
        ..Default::default()
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn id_roundtrips() {
        let m = CanId::Message {
            priority: 16,
            type_id: 341,
            source: 10,
        };
        assert_eq!(CanId::decode(m.encode()), m);
        assert_eq!(m.encode(), 0x1001_550A);
        assert_eq!(m.source(), 10);
        let s = CanId::Service {
            priority: 30,
            service_id: 1,
            request: true,
            destination: 10,
            source: 127,
        };
        assert_eq!(CanId::decode(s.encode()), s);
        assert_eq!(CanId::decode(s.encode() | EFF_FLAG), s);
        let a = CanId::Anonymous {
            priority: 30,
            discriminator: 0x1234,
            type_id_low: 1,
        };
        assert_eq!(CanId::decode(a.encode()), a);
        assert_eq!(a.source(), 0);
    }

    #[test]
    fn tail_byte() {
        let t = TailByte {
            start: true,
            end: false,
            toggle: true,
            transfer_id: 31,
        };
        assert_eq!(t.encode(), 0xBF);
        assert_eq!(TailByte::decode(0xBF), t);
        assert!(TailByte::decode(0x40).end);
    }

    #[test]
    fn mavlink_tunnel_roundtrip() {
        let f = CanFrame {
            id: 0x1001_550A,
            data: vec![1, 2, 3],
            bus: 0,
            fd: false,
        };
        let m = frame_to_mavlink(&f, 1, 1);
        match &m {
            MavMessage::CAN_FRAME(d) => assert_eq!(d.id & EFF_FLAG, EFF_FLAG),
            _ => unreachable!(),
        }
        assert_eq!(frame_from_mavlink(&m), Some(f));
        let fd = CanFrame {
            id: 5,
            data: vec![7; 20],
            bus: 1,
            fd: true,
        };
        assert_eq!(frame_from_mavlink(&frame_to_mavlink(&fd, 1, 1)), Some(fd));
        // over-long len fields are clamped
        let bogus = MavMessage::CAN_FRAME(CAN_FRAME_DATA {
            len: 200,
            ..Default::default()
        });
        assert_eq!(frame_from_mavlink(&bogus).unwrap().data.len(), 8);
        let bogus = MavMessage::CANFD_FRAME(CANFD_FRAME_DATA {
            len: 255,
            ..Default::default()
        });
        assert_eq!(frame_from_mavlink(&bogus).unwrap().data.len(), 64);
        assert!(frame_from_mavlink(&MavMessage::HEARTBEAT(Default::default())).is_none());
        let big = CanFrame {
            id: 1,
            data: vec![0; 100],
            bus: 0,
            fd: false,
        };
        match frame_to_mavlink(&big, 1, 1) {
            MavMessage::CAN_FRAME(d) => assert_eq!(d.len, 8),
            _ => unreachable!(),
        }
        assert_eq!(FD_LENGTHS[15], 64);
    }

    #[test]
    fn forward_command() {
        match can_forward_cmd(1, 1, Some(0)) {
            MavMessage::COMMAND_LONG(c) => {
                assert_eq!(c.command, MavCmd::MAV_CMD_CAN_FORWARD);
                assert_eq!(c.param1, 1.0);
            }
            _ => unreachable!(),
        }
        match can_forward_cmd(1, 1, None) {
            MavMessage::COMMAND_LONG(c) => assert_eq!(c.param1, 0.0),
            _ => unreachable!(),
        }
    }
}
