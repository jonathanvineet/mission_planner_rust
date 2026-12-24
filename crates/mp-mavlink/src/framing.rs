//! MAVLink v1/v2 byte-level framing: encoder, resynchronising stream decoder, and v2 message signing.
//!
//! The decoder never panics on arbitrary input: it scans for a start-of-frame marker, waits for the whole
//! frame, validates the CRC (with the dialect's CRC_EXTRA) and resynchronises one byte after the marker on
//! any failure, so a garbage byte that happens to equal `0xFE`/`0xFD` cannot swallow a real packet.

use std::collections::HashMap;
use std::sync::OnceLock;
use std::time::SystemTime;

use mavlink::{MavHeader, MavlinkVersion, Message};

use crate::MavMsg;
use crate::sha256::Sha256;

/// MAVLink 1 start marker.
pub const STX_V1: u8 = 0xFE;
/// MAVLink 2 start marker.
pub const STX_V2: u8 = 0xFD;
/// v2 incompatibility flag: frame carries a signature.
pub const IFLAG_SIGNED: u8 = 0x01;
/// v2 incompatibility flag (mavlink-rs extension): 32-bit system id.
pub const IFLAG_SYSID32: u8 = 0x02;
const SUPPORTED_IFLAGS: u8 = IFLAG_SIGNED | IFLAG_SYSID32;
const SIGNATURE_LEN: usize = 13;
/// Largest possible frame on the wire.
pub const MAX_FRAME_LEN: usize = 1 + 12 + 255 + 2 + SIGNATURE_LEN;
/// RADIO_STATUS is accepted unsigned even when signing is enforced (MAVLink spec recommendation).
const RADIO_STATUS_ID: u32 = 109;

/// MAVLink 2 signing configuration.
#[derive(Clone, PartialEq, Eq)]
pub struct SigningConfig {
    /// 32-byte secret key.
    pub key: [u8; 32],
    /// Link id put into outgoing signatures.
    pub link_id: u8,
    /// Sign every outgoing frame (forces MAVLink 2).
    pub sign_outgoing: bool,
    /// Accept frames that carry no signature.
    pub allow_unsigned: bool,
}

impl std::fmt::Debug for SigningConfig {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SigningConfig")
            .field("key", &"<redacted>")
            .field("link_id", &self.link_id)
            .field("sign_outgoing", &self.sign_outgoing)
            .field("allow_unsigned", &self.allow_unsigned)
            .finish()
    }
}

impl SigningConfig {
    /// Config from a raw key: sign outgoing, reject unsigned.
    pub fn new(key: [u8; 32], link_id: u8) -> Self {
        Self {
            key,
            link_id,
            sign_outgoing: true,
            allow_unsigned: false,
        }
    }
    /// Mission Planner derives the key as `SHA256(passphrase)`.
    pub fn from_passphrase(passphrase: &str, link_id: u8) -> Self {
        Self::new(crate::sha256::sha256(passphrase.as_bytes()), link_id)
    }
    /// Builder: accept unsigned incoming frames.
    pub fn with_allow_unsigned(mut self, allow: bool) -> Self {
        self.allow_unsigned = allow;
        self
    }
}

/// Outcome of checking an incoming frame against the signing policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SignatureCheck {
    /// Signed and the signature is valid and fresh.
    Valid,
    /// Unsigned and the policy accepts it.
    UnsignedAccepted,
    /// Unsigned and the policy rejects it.
    UnsignedRejected,
    /// Signed but the signature does not match the key.
    BadSignature,
    /// Valid signature but timestamp not newer than the last one on this stream.
    Replay,
}

impl SignatureCheck {
    /// Whether the frame should be delivered.
    pub fn accepted(self) -> bool {
        matches!(
            self,
            SignatureCheck::Valid | SignatureCheck::UnsignedAccepted
        )
    }
}

/// Stateful signer/verifier (timestamps per stream for replay protection).
#[derive(Debug, Clone)]
pub struct Signer {
    cfg: SigningConfig,
    timestamp: u64,
    streams: HashMap<(u8, u32, u8), u64>,
}

/// MAVLink signing timestamp: units of 10 µs since 2015-01-01T00:00:00Z.
pub fn signing_timestamp_now() -> u64 {
    let us = SystemTime::now()
        .duration_since(SystemTime::UNIX_EPOCH)
        .map(|d| d.as_micros())
        .unwrap_or(0);
    (us.saturating_sub(1_420_070_400u128 * 1_000_000) / 10) as u64
}

fn compute_signature(key: &[u8; 32], frame_without_sig_value: &[u8]) -> [u8; 6] {
    let mut h = Sha256::new();
    h.update(key);
    h.update(frame_without_sig_value);
    let d = h.finalize();
    [d[0], d[1], d[2], d[3], d[4], d[5]]
}

impl Signer {
    /// New signer for `cfg`.
    pub fn new(cfg: SigningConfig) -> Self {
        Self {
            cfg,
            timestamp: 0,
            streams: HashMap::new(),
        }
    }
    /// The configuration in use.
    pub fn config(&self) -> &SigningConfig {
        &self.cfg
    }

    /// Fill in the 13-byte signature trailer of a v2 frame whose `IFLAG_SIGNED` is set. Returns false (and
    /// leaves the frame untouched) if the frame is not a well-formed signed v2 frame.
    pub fn sign(&mut self, frame: &mut [u8]) -> bool {
        if frame.first() != Some(&STX_V2) || frame.len() < 1 + 9 + 2 + SIGNATURE_LEN {
            return false;
        }
        if frame.get(2).is_none_or(|f| f & IFLAG_SIGNED == 0) {
            return false;
        }
        self.timestamp = self.timestamp.max(signing_timestamp_now());
        let n = frame.len();
        let ts = self.timestamp.to_le_bytes();
        let Some(trailer) = frame.get_mut(n - SIGNATURE_LEN..) else {
            return false;
        };
        trailer[0] = self.cfg.link_id;
        trailer[1..7].copy_from_slice(&ts[0..6]);
        let sig = compute_signature(&self.cfg.key, frame.get(..n - 6).unwrap_or(&[]));
        if let Some(dst) = frame.get_mut(n - 6..) {
            dst.copy_from_slice(&sig);
        }
        self.timestamp += 1;
        true
    }

    /// Check an incoming raw frame (as produced by [`Decoder`]) against the policy.
    pub fn verify(&mut self, frame: &[u8], msg_id: u32, header: &MavHeader) -> SignatureCheck {
        let signed =
            frame.first() == Some(&STX_V2) && frame.get(2).is_some_and(|f| f & IFLAG_SIGNED != 0);
        if !signed {
            return if self.cfg.allow_unsigned || msg_id == RADIO_STATUS_ID {
                SignatureCheck::UnsignedAccepted
            } else {
                SignatureCheck::UnsignedRejected
            };
        }
        let n = frame.len();
        if n < SIGNATURE_LEN + 12 {
            return SignatureCheck::BadSignature;
        }
        let trailer = frame.get(n - SIGNATURE_LEN..).unwrap_or(&[]);
        let (Some(&link), Some(ts_bytes), Some(sig)) =
            (trailer.first(), trailer.get(1..7), trailer.get(7..13))
        else {
            return SignatureCheck::BadSignature;
        };
        let mut ts8 = [0u8; 8];
        ts8[..6].copy_from_slice(ts_bytes);
        let ts = u64::from_le_bytes(ts8);
        if compute_signature(&self.cfg.key, frame.get(..n - 6).unwrap_or(&[])) != sig {
            return SignatureCheck::BadSignature;
        }
        let key = (link, header.system_id, header.component_id);
        self.timestamp = self.timestamp.max(signing_timestamp_now());
        match self.streams.get(&key) {
            Some(&last) if ts <= last => return SignatureCheck::Replay,
            None if ts + 60 * 1000 * 100 < self.timestamp => return SignatureCheck::Replay,
            _ => {}
        }
        self.streams.insert(key, ts);
        self.timestamp = self.timestamp.max(ts);
        SignatureCheck::Valid
    }
}

/// Serialise `msg` into a complete wire frame.
///
/// MAVLink 1 is used only when requested and representable (msgid ≤ 255, sysid ≤ 255, not signing);
/// otherwise MAVLink 2. If `signer` is given and its config says `sign_outgoing`, the frame is signed.
pub fn encode_frame(
    header: MavHeader,
    msg: &MavMsg,
    version: MavlinkVersion,
    signer: Option<&mut Signer>,
) -> Vec<u8> {
    let msg_id = msg.message_id();
    let extra = MavMsg::extra_crc(msg_id);
    let signer = signer.filter(|s| s.cfg.sign_outgoing);
    let use_v1 = version == MavlinkVersion::V1
        && msg_id <= 255
        && header.system_id <= 255
        && signer.is_none();
    let mut payload = [0u8; 255];
    if use_v1 {
        let len = msg.ser(MavlinkVersion::V1, &mut payload).min(255);
        let mut out = Vec::with_capacity(8 + len);
        out.extend_from_slice(&[
            STX_V1,
            len as u8,
            header.sequence,
            header.system_id as u8,
            header.component_id,
            msg_id as u8,
        ]);
        out.extend_from_slice(payload.get(..len).unwrap_or(&[]));
        let crc = mavlink::calculate_crc(out.get(1..).unwrap_or(&[]), extra);
        out.extend_from_slice(&crc.to_le_bytes());
        return out;
    }
    let len = msg.ser(MavlinkVersion::V2, &mut payload).min(255);
    let mut iflags = 0u8;
    if signer.is_some() {
        iflags |= IFLAG_SIGNED;
    }
    let sys32 = header.system_id > 255;
    if sys32 {
        iflags |= IFLAG_SYSID32;
    }
    let id = msg_id.to_le_bytes();
    let mut out = Vec::with_capacity(MAX_FRAME_LEN);
    out.extend_from_slice(&[STX_V2, len as u8, iflags, 0, header.sequence]);
    if sys32 {
        out.extend_from_slice(&header.system_id.to_le_bytes());
    } else {
        out.push(header.system_id as u8);
    }
    out.extend_from_slice(&[header.component_id, id[0], id[1], id[2]]);
    out.extend_from_slice(payload.get(..len).unwrap_or(&[]));
    let crc = mavlink::calculate_crc(out.get(1..).unwrap_or(&[]), extra);
    out.extend_from_slice(&crc.to_le_bytes());
    if let Some(s) = signer {
        out.extend_from_slice(&[0u8; SIGNATURE_LEN]);
        s.sign(&mut out);
    }
    out
}

/// Message id of an encoded frame, or None if `frame` does not start with a recognisable header.
pub fn frame_msg_id(frame: &[u8]) -> Option<u32> {
    match *frame.first()? {
        STX_V1 => frame.get(5).map(|b| u32::from(*b)),
        STX_V2 => {
            let off = if frame.get(2)? & IFLAG_SYSID32 != 0 {
                10
            } else {
                7
            };
            let b = frame.get(off..off + 3)?;
            Some(u32::from_le_bytes([b[0], b[1], b[2], 0]))
        }
        _ => None,
    }
}

/// A frame pulled out of a byte stream.
#[derive(Debug, Clone)]
pub struct DecodedFrame {
    pub header: MavHeader,
    pub msg: MavMsg,
    pub msg_id: u32,
    pub version: MavlinkVersion,
    /// The exact bytes of the frame as received (for tlog recording, forwarding, signature checks).
    pub raw: Vec<u8>,
    pub signed: bool,
}

/// Counters kept by a [`Decoder`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DecoderStats {
    pub frames: u64,
    pub crc_errors: u64,
    pub garbage_bytes: u64,
    pub unknown_msg_ids: u64,
    pub parse_errors: u64,
}

/// Streaming MAVLink v1+v2 decoder with resync.
#[derive(Debug, Default, Clone)]
pub struct Decoder {
    buf: Vec<u8>,
    stats: DecoderStats,
}

/// Per message id: (MAVLink 1 payload length, maximum MAVLink 2 payload length).
fn length_table() -> &'static HashMap<u32, (u8, u8)> {
    static TABLE: OnceLock<HashMap<u32, (u8, u8)>> = OnceLock::new();
    TABLE.get_or_init(|| {
        let mut t = HashMap::new();
        let mut buf = [0u8; 255];
        for id in 0..=u32::from(u16::MAX) {
            let Some(m) = MavMsg::default_message_from_id(id) else {
                continue;
            };
            let v1 = m.ser(MavlinkVersion::V1, &mut buf).min(255) as u8;
            // all-ones payload has no trailing zeros, so its v2 encoding has the full (extended) length
            let v2 = match MavMsg::parse(MavlinkVersion::V2, id, &[1u8; 255]) {
                Ok(full) => full.ser(MavlinkVersion::V2, &mut buf).min(255) as u8,
                Err(_) => 255,
            };
            t.insert(id, (v1, v2.max(v1)));
        }
        t
    })
}

/// Whether `id` is part of the ardupilotmega dialect.
pub fn is_known_id(id: u32) -> bool {
    length_table().contains_key(&id)
}

impl Decoder {
    /// Empty decoder.
    pub fn new() -> Self {
        Self::default()
    }
    /// Counters so far.
    pub fn stats(&self) -> DecoderStats {
        self.stats
    }
    /// Discard any partial frame (e.g. after a reconnect).
    pub fn reset(&mut self) {
        self.buf.clear();
    }
    /// Bytes currently buffered waiting for the rest of a frame.
    pub fn buffered(&self) -> usize {
        self.buf.len()
    }

    /// Feed bytes; returns every complete valid frame now available.
    pub fn push(&mut self, bytes: &[u8]) -> Vec<DecodedFrame> {
        self.buf.extend_from_slice(bytes);
        let mut out = Vec::new();
        let mut pos = 0usize;
        while let Some(rest) = self.buf.get(pos..) {
            match rest.iter().position(|b| *b == STX_V1 || *b == STX_V2) {
                None => {
                    self.stats.garbage_bytes += rest.len() as u64;
                    pos = self.buf.len();
                    break;
                }
                Some(i) => {
                    self.stats.garbage_bytes += i as u64;
                    pos += i;
                }
            }
            let rem = self.buf.get(pos..).unwrap_or(&[]);
            match Self::try_frame(rem) {
                Step::NeedMore => break,
                Step::Skip { unknown } => {
                    if unknown {
                        self.stats.unknown_msg_ids += 1;
                    }
                    self.stats.garbage_bytes += 1;
                    pos += 1;
                }
                Step::BadCrc => {
                    self.stats.crc_errors += 1;
                    self.stats.garbage_bytes += 1;
                    pos += 1;
                }
                Step::ParseError(total) => {
                    self.stats.parse_errors += 1;
                    pos += total;
                }
                Step::Frame(f, total) => {
                    self.stats.frames += 1;
                    out.push(*f);
                    pos += total;
                }
            }
        }
        let pos = pos.min(self.buf.len());
        self.buf.drain(..pos);
        out
    }

    fn try_frame(rem: &[u8]) -> Step {
        let Some(&stx) = rem.first() else {
            return Step::NeedMore;
        };
        let (version, hs, sig_len, iflags) = if stx == STX_V1 {
            (MavlinkVersion::V1, 5usize, 0usize, 0u8)
        } else {
            let Some(&iflags) = rem.get(2) else {
                return Step::NeedMore;
            };
            if iflags & !SUPPORTED_IFLAGS != 0 {
                return Step::Skip { unknown: false };
            }
            let hs = if iflags & IFLAG_SYSID32 != 0 { 12 } else { 9 };
            let sig = if iflags & IFLAG_SIGNED != 0 {
                SIGNATURE_LEN
            } else {
                0
            };
            (MavlinkVersion::V2, hs, sig, iflags)
        };
        if rem.len() < 1 + hs {
            return Step::NeedMore;
        }
        let plen = usize::from(rem.get(1).copied().unwrap_or(0));
        let total = 1 + hs + plen + 2 + sig_len;
        let h = rem.get(1..1 + hs).unwrap_or(&[]);
        let (seq, sysid, compid, msg_id) = match version {
            MavlinkVersion::V1 => {
                let (Some(&s), Some(&sy), Some(&c), Some(&m)) =
                    (h.get(1), h.get(2), h.get(3), h.get(4))
                else {
                    return Step::NeedMore;
                };
                (s, u32::from(sy), c, u32::from(m))
            }
            MavlinkVersion::V2 => {
                // h = [len, incompat, compat, seq, sysid(1 or 4), compid, msgid(3)]
                let seq = h.get(3).copied().unwrap_or(0);
                let (sysid, rest) = if iflags & IFLAG_SYSID32 != 0 {
                    let b = h.get(4..8).unwrap_or(&[0, 0, 0, 0]);
                    (
                        u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
                        h.get(8..).unwrap_or(&[]),
                    )
                } else {
                    (
                        u32::from(h.get(4).copied().unwrap_or(0)),
                        h.get(5..).unwrap_or(&[]),
                    )
                };
                let (Some(&c), Some(&a), Some(&b), Some(&d)) =
                    (rest.first(), rest.get(1), rest.get(2), rest.get(3))
                else {
                    return Step::NeedMore;
                };
                (seq, sysid, c, u32::from_le_bytes([a, b, d, 0]))
            }
        };
        // validate the header before waiting for the rest, so a stray STX in garbage cannot stall the stream
        let Some(&(v1_len, v2_max)) = length_table().get(&msg_id) else {
            return Step::Skip { unknown: true };
        };
        let len_ok = match version {
            MavlinkVersion::V1 => plen == usize::from(v1_len),
            MavlinkVersion::V2 => plen <= usize::from(v2_max),
        };
        if !len_ok {
            return Step::Skip { unknown: false };
        }
        if rem.len() < total {
            return Step::NeedMore;
        }
        let crc_data = rem.get(1..1 + hs + plen).unwrap_or(&[]);
        let crc = mavlink::calculate_crc(crc_data, MavMsg::extra_crc(msg_id));
        let got = rem
            .get(1 + hs + plen..1 + hs + plen + 2)
            .map(|b| u16::from_le_bytes([b[0], b[1]]));
        if got != Some(crc) {
            return Step::BadCrc;
        }
        let payload = rem.get(1 + hs..1 + hs + plen).unwrap_or(&[]);
        match MavMsg::parse(version, msg_id, payload) {
            Ok(msg) => Step::Frame(
                Box::new(DecodedFrame {
                    header: MavHeader {
                        system_id: sysid,
                        component_id: compid,
                        sequence: seq,
                    },
                    msg,
                    msg_id,
                    version,
                    raw: rem.get(..total).unwrap_or(&[]).to_vec(),
                    signed: sig_len > 0,
                }),
                total,
            ),
            Err(_) => Step::ParseError(total),
        }
    }
}

/// Result of [`decode_one`].
#[derive(Debug)]
pub enum DecodeOne {
    /// Not enough bytes for a complete frame yet.
    NeedMore,
    /// The bytes at the start are not a valid frame.
    Invalid,
    /// A valid frame and its length in bytes.
    Frame(Box<DecodedFrame>, usize),
}

/// Decode exactly one frame that must start at `bytes[0]` (no scanning).
pub fn decode_one(bytes: &[u8]) -> DecodeOne {
    match bytes.first() {
        None => return DecodeOne::NeedMore,
        Some(&b) if b != STX_V1 && b != STX_V2 => return DecodeOne::Invalid,
        _ => {}
    }
    match Decoder::try_frame(bytes) {
        Step::NeedMore => DecodeOne::NeedMore,
        Step::Frame(f, n) => DecodeOne::Frame(f, n),
        Step::Skip { .. } | Step::BadCrc | Step::ParseError(_) => DecodeOne::Invalid,
    }
}

enum Step {
    NeedMore,
    Skip { unknown: bool },
    BadCrc,
    ParseError(usize),
    Frame(Box<DecodedFrame>, usize),
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::dialects::ardupilotmega::*;
    use proptest::prelude::*;

    fn hb() -> MavMsg {
        MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: 5,
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            ..Default::default()
        })
    }
    fn h(seq: u8) -> MavHeader {
        MavHeader {
            system_id: 1,
            component_id: 1,
            sequence: seq,
        }
    }

    #[test]
    fn v1_and_v2_roundtrip() {
        for v in [MavlinkVersion::V1, MavlinkVersion::V2] {
            let bytes = encode_frame(h(7), &hb(), v, None);
            assert_eq!(
                bytes[0],
                if v == MavlinkVersion::V1 {
                    STX_V1
                } else {
                    STX_V2
                }
            );
            let mut d = Decoder::new();
            let f = d.push(&bytes);
            assert_eq!(f.len(), 1);
            assert_eq!(f[0].header, h(7));
            assert_eq!(f[0].version, v);
            assert_eq!(f[0].raw, bytes);
            assert_eq!(f[0].msg_id, 0);
            assert!(matches!(&f[0].msg, MavMessage::HEARTBEAT(d) if d.custom_mode == 5));
        }
    }

    #[test]
    fn matches_mavlink_crate_encoding() {
        let mut ours = encode_frame(h(3), &hb(), MavlinkVersion::V2, None);
        let mut theirs = Vec::new();
        mavlink::write_versioned_msg(&mut theirs, MavlinkVersion::V2, h(3), &hb()).unwrap();
        assert_eq!(ours, theirs);
        ours = encode_frame(h(3), &hb(), MavlinkVersion::V1, None);
        theirs.clear();
        mavlink::write_versioned_msg(&mut theirs, MavlinkVersion::V1, h(3), &hb()).unwrap();
        assert_eq!(ours, theirs);
    }

    #[test]
    fn v1_falls_back_to_v2_for_large_ids() {
        let m = MavMessage::AUTOPILOT_VERSION_REQUEST(AUTOPILOT_VERSION_REQUEST_DATA::default());
        let id = m.message_id();
        let b = encode_frame(h(0), &m, MavlinkVersion::V1, None);
        assert_eq!(b[0], if id > 255 { STX_V2 } else { STX_V1 });
        let m = MavMessage::REQUEST_EVENT(REQUEST_EVENT_DATA::default());
        let id = m.message_id();
        assert!(id > 255);
        let b = encode_frame(h(0), &m, MavlinkVersion::V1, None);
        assert_eq!(b[0], STX_V2);
        assert_eq!(frame_msg_id(&b), Some(id));
        assert_eq!(Decoder::new().push(&b).len(), 1);
    }

    #[test]
    fn sysid32_roundtrip() {
        let hd = MavHeader {
            system_id: 70000,
            component_id: 2,
            sequence: 1,
        };
        let b = encode_frame(hd, &hb(), MavlinkVersion::V2, None);
        assert_eq!(frame_msg_id(&b), Some(0));
        let f = Decoder::new().push(&b);
        assert_eq!(f[0].header, hd);
    }

    #[test]
    fn resync_after_garbage_and_split_delivery() {
        let mut stream = vec![0x00, 0xFE, 0xFD, 0x12, 0xFE, 0x05, 0x99];
        let a = encode_frame(h(1), &hb(), MavlinkVersion::V2, None);
        let b = encode_frame(h(2), &hb(), MavlinkVersion::V1, None);
        stream.extend_from_slice(&a);
        stream.extend_from_slice(&[0xFD, 0xFD, 0x01]);
        stream.extend_from_slice(&b);
        let mut d = Decoder::new();
        let mut got = Vec::new();
        for c in stream.chunks(3) {
            got.extend(d.push(c));
        }
        // trailing garbage may leave a partial "frame" buffered; flush with a real frame
        got.extend(d.push(&a));
        let seqs: Vec<u8> = got.iter().map(|f| f.header.sequence).collect();
        assert_eq!(seqs, vec![1, 2, 1]);
        assert!(d.stats().garbage_bytes > 0);
        assert_eq!(d.stats().frames, 3);
    }

    #[test]
    fn crc_corruption_rejected() {
        let mut a = encode_frame(h(1), &hb(), MavlinkVersion::V2, None);
        let n = a.len();
        a[n - 1] ^= 0xFF;
        let good = encode_frame(h(2), &hb(), MavlinkVersion::V2, None);
        let mut d = Decoder::new();
        let mut got = d.push(&a);
        got.extend(d.push(&good));
        assert_eq!(got.len(), 1);
        assert_eq!(got[0].header.sequence, 2);
        assert!(d.stats().crc_errors >= 1);
        d.reset();
        assert_eq!(d.buffered(), 0);
    }

    #[test]
    fn unknown_message_id_skipped() {
        let bytes = [STX_V2, 0, 0, 0, 0, 1, 1, 0xEE, 0xEE, 0xEE, 0, 0];
        let mut d = Decoder::new();
        assert!(d.push(&bytes).is_empty());
        assert!(d.stats().unknown_msg_ids >= 1);
        assert!(is_known_id(0) && !is_known_id(0xEEEEEE));
    }

    #[test]
    fn signing_roundtrip_and_rejections() {
        let cfg = SigningConfig::from_passphrase("secret", 3);
        assert!(format!("{cfg:?}").contains("redacted"));
        let mut tx = Signer::new(cfg.clone());
        let mut rx = Signer::new(cfg.clone());
        let frame = encode_frame(h(1), &hb(), MavlinkVersion::V1, Some(&mut tx));
        assert_eq!(frame[0], STX_V2, "signing forces v2");
        let d = Decoder::new().push(&frame).pop().unwrap();
        assert!(d.signed);
        assert_eq!(
            rx.verify(&d.raw, d.msg_id, &d.header),
            SignatureCheck::Valid
        );
        // replay of the same frame is rejected
        assert_eq!(
            rx.verify(&d.raw, d.msg_id, &d.header),
            SignatureCheck::Replay
        );
        // wrong key
        let mut other = Signer::new(SigningConfig::from_passphrase("nope", 3));
        let f2 = encode_frame(h(2), &hb(), MavlinkVersion::V2, Some(&mut tx));
        assert_eq!(other.verify(&f2, 0, &h(2)), SignatureCheck::BadSignature);
        assert!(!SignatureCheck::BadSignature.accepted());
        // unsigned
        let plain = encode_frame(h(3), &hb(), MavlinkVersion::V2, None);
        assert_eq!(
            rx.verify(&plain, 0, &h(3)),
            SignatureCheck::UnsignedRejected
        );
        let mut lax = Signer::new(cfg.with_allow_unsigned(true));
        assert_eq!(
            lax.verify(&plain, 0, &h(3)),
            SignatureCheck::UnsignedAccepted
        );
        assert!(lax.config().allow_unsigned);
        assert_eq!(
            rx.verify(&plain, 109, &h(3)),
            SignatureCheck::UnsignedAccepted
        );
    }

    #[test]
    fn signature_matches_mavlink_crate() {
        let cfg = SigningConfig::new([7u8; 32], 1);
        let mut s = Signer::new(cfg);
        let frame = encode_frame(h(9), &hb(), MavlinkVersion::V2, Some(&mut s));
        let mut arr = [0u8; mavlink::consts::MAX_FRAME_SIZE];
        arr[..frame.len()].copy_from_slice(&frame);
        let raw = mavlink::MAVLinkV2MessageRaw::from_bytes_unparsed(arr);
        let mut sig = [0u8; 6];
        raw.calculate_signature(&[7u8; 32], &mut sig);
        assert_eq!(&frame[frame.len() - 6..], &sig);
        assert!(signing_timestamp_now() > 0);
        let mut bad = [0u8; 4];
        assert!(!s.sign(&mut bad));
    }

    #[test]
    fn decode_one_cases() {
        let f = encode_frame(h(1), &hb(), MavlinkVersion::V2, None);
        assert!(matches!(decode_one(&f), DecodeOne::Frame(_, n) if n == f.len()));
        assert!(matches!(decode_one(&f[..5]), DecodeOne::NeedMore));
        assert!(matches!(decode_one(&[]), DecodeOne::NeedMore));
        assert!(matches!(decode_one(&[1, 2, 3]), DecodeOne::Invalid));
        let mut bad = f.clone();
        bad[6] ^= 1;
        assert!(matches!(decode_one(&bad), DecodeOne::Invalid));
    }

    proptest! {
        #[test]
        fn random_bytes_never_panic(data in proptest::collection::vec(any::<u8>(), 0..2048)) {
            let mut d = Decoder::new();
            let _ = d.push(&data);
            let mut s = Signer::new(SigningConfig::new([1; 32], 0));
            let _ = s.verify(&data, 0, &MavHeader::default());
            let _ = frame_msg_id(&data);
        }

        #[test]
        fn frame_survives_random_prefix(prefix in proptest::collection::vec(any::<u8>(), 0..300)) {
            let mut d = Decoder::new();
            let mut got = d.push(&prefix);
            let f = encode_frame(h(42), &hb(), MavlinkVersion::V2, None);
            // feed twice: the first copy may be eaten if the prefix ended in a bogus partial header
            // a bogus partial header at the end of the prefix may hold back up to one max-size frame
            for _ in 0..15 {
                got.extend(d.push(&f));
            }
            prop_assert!(got.iter().any(|x| x.header.sequence == 42));
        }
    }
}
