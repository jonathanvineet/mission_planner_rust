//! DroneCAN transfers: transfer CRC, segmentation into frames, and reassembly with toggle / transfer-id checks.

use std::collections::HashMap;
use std::time::{Duration, Instant};

use super::frame::{CanFrame, CanId, FD_LENGTHS, TailByte};

/// Largest transfer we reassemble (GetNodeInfo is < 400 bytes; firmware chunks are 256).
pub const MAX_TRANSFER: usize = 4096;
/// Incomplete transfers are dropped after this long.
pub const TRANSFER_TIMEOUT: Duration = Duration::from_secs(2);

/// CRC-16-CCITT-FALSE (poly 0x1021, MSB first) continued from `crc`.
pub fn crc16_ccitt(mut crc: u16, data: &[u8]) -> u16 {
    for b in data {
        crc ^= u16::from(*b) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// Multi-frame transfer CRC: CRC-16-CCITT over the data type signature (little-endian) then the payload.
pub fn transfer_crc(signature: u64, payload: &[u8]) -> u16 {
    let crc = crc16_ccitt(0xFFFF, &signature.to_le_bytes());
    crc16_ccitt(crc, payload)
}

/// A complete received transfer.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Transfer {
    pub id: CanId,
    pub bus: u8,
    pub transfer_id: u8,
    pub payload: Vec<u8>,
    /// False when the transfer was multi-frame and its data type signature was unknown, so the CRC could not
    /// be checked. Single-frame transfers carry no CRC and report true.
    pub crc_verified: bool,
    /// Received over CAN FD: message decoders must not apply tail-array optimisation, and trailing frame padding
    /// (zeros inserted before the tail byte to reach a valid DLC) may follow the real payload.
    pub fd: bool,
}

fn fd_padded_len(n: usize) -> usize {
    FD_LENGTHS.iter().copied().find(|l| *l >= n).unwrap_or(64)
}

/// Split a payload into frames (classic CAN: 7 payload bytes per frame; FD: 63). Multi-frame transfers start
/// with the little-endian transfer CRC. For FD the final frame is zero-padded to a valid length (padding is
/// part of the CRC'd payload, as receivers cannot tell it apart).
pub fn encode_transfer(
    id: CanId,
    bus: u8,
    fd: bool,
    transfer_id: u8,
    signature: u64,
    payload: &[u8],
) -> Vec<CanFrame> {
    let per = if fd { 63 } else { 7 };
    let raw = id.encode();
    let mk = |mut data: Vec<u8>, tail: TailByte| {
        if fd {
            let want = fd_padded_len(data.len() + 1);
            data.resize(want - 1, 0);
        }
        data.push(tail.encode());
        CanFrame {
            id: raw,
            data,
            bus,
            fd,
        }
    };
    let tid = transfer_id & 0x1f;
    if payload.len() <= per {
        return vec![mk(
            payload.to_vec(),
            TailByte {
                start: true,
                end: true,
                toggle: false,
                transfer_id: tid,
            },
        )];
    }
    let mut body = payload.to_vec();
    if fd {
        // pad so the final frame lands on a valid FD length
        let total = body.len() + 2;
        let last = total % per;
        if last != 0 {
            let padded = fd_padded_len(last + 1) - 1;
            body.resize(body.len() + (padded - last), 0);
        }
    }
    let crc = transfer_crc(signature, &body);
    let mut stream = crc.to_le_bytes().to_vec();
    stream.extend_from_slice(&body);
    let chunks: Vec<&[u8]> = stream.chunks(per).collect();
    let n = chunks.len();
    chunks
        .into_iter()
        .enumerate()
        .map(|(i, c)| {
            let tail = TailByte {
                start: i == 0,
                end: i + 1 == n,
                toggle: i % 2 == 1,
                transfer_id: tid,
            };
            let mut data = c.to_vec();
            data.push(tail.encode());
            CanFrame {
                id: raw,
                data,
                bus,
                fd,
            }
        })
        .collect()
}

#[derive(Debug, Clone)]
struct Session {
    transfer_id: u8,
    toggle: bool,
    crc: u16,
    buf: Vec<u8>,
    started: Instant,
}

/// Reassembles transfers from a frame stream.
#[derive(Debug, Clone, Default)]
pub struct Reassembler {
    sessions: HashMap<(u8, u32), Session>,
    /// Frames dropped (bad toggle, missing start, CRC failure, oversize, empty).
    pub errors: u64,
}

impl Reassembler {
    pub fn new() -> Self {
        Self::default()
    }

    /// Number of in-progress multi-frame transfers.
    pub fn pending(&self) -> usize {
        self.sessions.len()
    }

    /// Feed one frame. `signature` maps a transfer id to its data type signature for CRC checking.
    pub fn push(
        &mut self,
        f: &CanFrame,
        now: Instant,
        signature: &dyn Fn(&CanId) -> Option<u64>,
    ) -> Option<Transfer> {
        self.sessions
            .retain(|_, s| now.saturating_duration_since(s.started) < TRANSFER_TIMEOUT);
        let Some((&tail_b, payload)) = f.data.split_last() else {
            self.errors += 1;
            return None;
        };
        let tail = TailByte::decode(tail_b);
        let id = CanId::decode(f.id);
        // priority bits are not part of the session key
        let key = (f.bus, f.id & 0x00FF_FFFF);
        if tail.start && tail.end {
            if tail.toggle {
                self.errors += 1;
                return None;
            }
            return Some(Transfer {
                id,
                bus: f.bus,
                transfer_id: tail.transfer_id,
                payload: payload.to_vec(),
                crc_verified: true,
                fd: f.fd,
            });
        }
        if tail.start {
            if tail.toggle || payload.len() < 2 {
                self.errors += 1;
                return None;
            }
            let crc = u16::from_le_bytes([payload[0], payload[1]]);
            let buf = payload.get(2..).unwrap_or(&[]).to_vec();
            self.sessions.insert(
                key,
                Session {
                    transfer_id: tail.transfer_id,
                    toggle: true,
                    crc,
                    buf,
                    started: now,
                },
            );
            return None;
        }
        let Some(s) = self.sessions.get_mut(&key) else {
            self.errors += 1;
            return None;
        };
        if s.transfer_id != tail.transfer_id || s.toggle != tail.toggle {
            self.sessions.remove(&key);
            self.errors += 1;
            return None;
        }
        s.buf.extend_from_slice(payload);
        s.toggle = !s.toggle;
        if s.buf.len() > MAX_TRANSFER {
            self.sessions.remove(&key);
            self.errors += 1;
            return None;
        }
        if !tail.end {
            return None;
        }
        let s = self.sessions.remove(&key)?;
        let crc_verified = match signature(&id) {
            Some(sig) => {
                if transfer_crc(sig, &s.buf) != s.crc {
                    self.errors += 1;
                    return None;
                }
                true
            }
            None => false,
        };
        Some(Transfer {
            id,
            bus: f.bus,
            transfer_id: s.transfer_id,
            payload: s.buf,
            crc_verified,
            fd: f.fd,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SIG: u64 = 0xEE46_8A81_21C4_6A9E;

    fn sig(_: &CanId) -> Option<u64> {
        Some(SIG)
    }

    fn id() -> CanId {
        CanId::Service {
            priority: 30,
            service_id: 1,
            request: false,
            destination: 127,
            source: 10,
        }
    }

    #[test]
    fn crc_reference_values() {
        assert_eq!(crc16_ccitt(0xFFFF, b"123456789"), 0x29B1);
        assert_ne!(transfer_crc(SIG, b"abc"), transfer_crc(SIG + 1, b"abc"));
    }

    #[test]
    fn single_frame_roundtrip() {
        let frames = encode_transfer(id(), 0, false, 5, SIG, &[1, 2, 3]);
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].data, vec![1, 2, 3, 0xC5]);
        let mut r = Reassembler::new();
        let t = r.push(&frames[0], Instant::now(), &sig).unwrap();
        assert_eq!(t.payload, vec![1, 2, 3]);
        assert_eq!(t.transfer_id, 5);
        assert!(t.crc_verified);
    }

    #[test]
    fn multi_frame_roundtrip_classic_and_fd() {
        let payload: Vec<u8> = (0..100u8).collect();
        let frames = encode_transfer(id(), 1, false, 3, SIG, &payload);
        assert_eq!(frames.len(), (102usize).div_ceil(7));
        assert!(frames.iter().all(|f| f.data.len() <= 8));
        let mut r = Reassembler::new();
        let now = Instant::now();
        let mut out = None;
        for f in &frames {
            out = r.push(f, now, &sig);
        }
        let t = out.unwrap();
        assert_eq!(t.payload, payload);
        assert_eq!(t.bus, 1);
        assert_eq!(r.pending(), 0);
        let fd_frames = encode_transfer(id(), 0, true, 4, SIG, &payload);
        assert_eq!(fd_frames.len(), 2);
        assert!(fd_frames.iter().all(|f| FD_LENGTHS.contains(&f.data.len())));
        let mut out = None;
        for f in &fd_frames {
            out = r.push(f, now, &sig);
        }
        let t = out.unwrap();
        assert_eq!(&t.payload[..100], &payload[..]);
        // FD single frame is padded to a valid DLC
        let single = encode_transfer(id(), 0, true, 0, SIG, &[1; 9]);
        assert_eq!(single[0].data.len(), 12);
    }

    #[test]
    fn errors_are_counted_not_panicked() {
        let payload: Vec<u8> = (0..30u8).collect();
        let frames = encode_transfer(id(), 0, false, 7, SIG, &payload);
        let now = Instant::now();
        let mut r = Reassembler::new();
        // missing start
        assert!(r.push(&frames[1], now, &sig).is_none());
        // wrong toggle (skip a frame)
        r.push(&frames[0], now, &sig);
        assert!(r.push(&frames[2], now, &sig).is_none());
        // bad crc
        let wrong = |_: &CanId| Some(SIG ^ 1);
        let mut out = None;
        for f in &frames {
            out = r.push(f, now, &wrong);
        }
        assert!(out.is_none());
        // unknown signature delivers unverified
        let mut out = None;
        for f in &frames {
            out = r.push(f, now, &|_| None);
        }
        assert!(!out.unwrap().crc_verified);
        // empty frame / toggled single / short start
        assert!(
            r.push(
                &CanFrame {
                    id: 1,
                    data: vec![],
                    bus: 0,
                    fd: false
                },
                now,
                &sig
            )
            .is_none()
        );
        assert!(
            r.push(
                &CanFrame {
                    id: 1,
                    data: vec![0xE0],
                    bus: 0,
                    fd: false
                },
                now,
                &sig
            )
            .is_none()
        );
        assert!(
            r.push(
                &CanFrame {
                    id: 1,
                    data: vec![1, 0x80],
                    bus: 0,
                    fd: false
                },
                now,
                &sig
            )
            .is_none()
        );
        assert!(r.errors >= 6);
        // stale sessions expire
        r.push(&frames[0], now, &sig);
        assert_eq!(r.pending(), 1);
        assert!(
            r.push(&frames[1], now + Duration::from_secs(5), &sig)
                .is_none()
        );
        assert_eq!(r.pending(), 0);
    }

    #[test]
    fn oversize_transfers_dropped() {
        let big = vec![0u8; MAX_TRANSFER + 100];
        let frames = encode_transfer(id(), 0, true, 1, SIG, &big);
        let mut r = Reassembler::new();
        let now = Instant::now();
        let mut out = None;
        for f in &frames {
            out = r.push(f, now, &sig);
        }
        assert!(out.is_none());
        assert!(r.errors >= 1);
    }
}
