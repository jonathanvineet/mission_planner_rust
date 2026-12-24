//! mp-mavlink — transport and link layer. See docs/ARCHITECTURE.md.
//!
//! The shared contract every other crate codes against is [`MavTransport`]: something that can send a
//! MAVLink message and hand out subscriptions to received [`Frame`]s. [`memory_pair`] gives two connected
//! in-memory endpoints (used by tests and to wire the GCS straight to the built-in simulator).
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

use std::sync::Arc;
use std::time::Instant;

use crossbeam_channel::{Receiver, Sender};
use parking_lot::Mutex;

pub use mavlink;
pub use mavlink::MavHeader;

pub mod fault;
pub mod framing;
pub mod heartbeat;
pub mod link;
pub mod manager;
pub mod serial_ports;
pub mod sha256;
pub mod spec;
pub mod stats;
pub mod tlog;

pub use fault::{FaultConfig, FaultInjector, FaultStats};
pub use framing::{
    DecodedFrame, Decoder, DecoderStats, SignatureCheck, Signer, SigningConfig, encode_frame,
};
pub use heartbeat::{HeartbeatEmitter, gcs_heartbeat};
pub use link::{Link, LinkConfig, PlaybackControl, RawPacket, detect_baud, link_pair};
pub use manager::{LinkManager, LinkRole};
pub use serial_ports::{DeviceHint, PortKind, SerialPortInfo, list_serial_ports};
pub use spec::{AUTO_BAUDS, ConnectionSpec};
pub use stats::{LinkStats, LossStats};
pub use tlog::{TlogEntry, TlogReader, TlogWriter};

/// The full ArduPilot dialect (superset of common).
pub type MavMsg = mavlink::dialects::ardupilotmega::MavMessage;

/// A received message with routing metadata.
#[derive(Debug, Clone)]
pub struct Frame {
    pub header: MavHeader,
    pub msg: MavMsg,
    /// Which link it arrived on (multi-link manager assigns these).
    pub link_id: u32,
    pub rx_time: Instant,
}

#[derive(Debug, thiserror::Error)]
pub enum LinkError {
    #[error("link closed")]
    Closed,
    #[error("io error: {0}")]
    Io(#[from] std::io::Error),
    #[error("serial error: {0}")]
    Serial(String),
    #[error("invalid connection spec: {0}")]
    InvalidSpec(String),
    #[error("timeout")]
    Timeout,
}

/// Anything that can carry MAVLink: serial, UDP, TCP, tlog playback, in-memory.
pub trait MavTransport: Send + Sync {
    /// Send `msg` with the given header (sysid/compid of the sender; sequence is managed by the transport
    /// if `header.sequence` is 0 and the transport tracks sequence numbers).
    fn send(&self, header: MavHeader, msg: &MavMsg) -> Result<(), LinkError>;
    /// A new receiver of every frame that arrives after this call. Subscribers that are dropped are pruned.
    fn subscribe(&self) -> Receiver<Frame>;
    /// Identifier of this link.
    fn link_id(&self) -> u32;
}

/// Fan-out helper: delivers each frame to every live subscriber.
#[derive(Default, Clone)]
pub struct Broadcaster {
    subs: Arc<Mutex<Vec<Sender<Frame>>>>,
}

impl Broadcaster {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn subscribe(&self) -> Receiver<Frame> {
        let (tx, rx) = crossbeam_channel::unbounded();
        self.subs.lock().push(tx);
        rx
    }
    /// Deliver to all subscribers, dropping ones whose receiver is gone.
    pub fn publish(&self, frame: Frame) {
        self.subs.lock().retain(|s| s.send(frame.clone()).is_ok());
    }
    pub fn subscriber_count(&self) -> usize {
        self.subs.lock().len()
    }
}

/// One end of an in-memory link created by [`memory_pair`].
#[derive(Clone)]
pub struct MemoryLink {
    id: u32,
    peer_inbox: Broadcaster,
    inbox: Broadcaster,
    seq: Arc<Mutex<u8>>,
    closed: Arc<std::sync::atomic::AtomicBool>,
}

impl MemoryLink {
    /// Stop delivering in both directions.
    pub fn close(&self) {
        self.closed.store(true, std::sync::atomic::Ordering::SeqCst);
    }
}

impl MavTransport for MemoryLink {
    fn send(&self, mut header: MavHeader, msg: &MavMsg) -> Result<(), LinkError> {
        if self.closed.load(std::sync::atomic::Ordering::SeqCst) {
            return Err(LinkError::Closed);
        }
        {
            let mut s = self.seq.lock();
            header.sequence = *s;
            *s = s.wrapping_add(1);
        }
        self.peer_inbox.publish(Frame {
            header,
            msg: msg.clone(),
            link_id: self.id,
            rx_time: Instant::now(),
        });
        Ok(())
    }
    fn subscribe(&self) -> Receiver<Frame> {
        self.inbox.subscribe()
    }
    fn link_id(&self) -> u32 {
        self.id
    }
}

/// Two connected in-memory endpoints: what `a` sends, `b`'s subscribers receive, and vice versa.
pub fn memory_pair() -> (MemoryLink, MemoryLink) {
    let a_in = Broadcaster::new();
    let b_in = Broadcaster::new();
    let closed = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let a = MemoryLink {
        id: 1,
        peer_inbox: b_in.clone(),
        inbox: a_in.clone(),
        seq: Arc::default(),
        closed: closed.clone(),
    };
    let b = MemoryLink {
        id: 2,
        peer_inbox: a_in,
        inbox: b_in,
        seq: Arc::default(),
        closed,
    };
    (a, b)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::dialects::ardupilotmega::{HEARTBEAT_DATA, MavMessage};
    use std::time::Duration;

    fn hb() -> MavMsg {
        MavMessage::HEARTBEAT(HEARTBEAT_DATA::default())
    }

    #[test]
    fn memory_pair_delivers_both_ways_with_sequence() {
        let (a, b) = memory_pair();
        let rb = b.subscribe();
        let ra = a.subscribe();
        let h = MavHeader {
            system_id: 255,
            component_id: 190,
            sequence: 0,
        };
        a.send(h, &hb()).unwrap();
        a.send(h, &hb()).unwrap();
        let f1 = rb.recv_timeout(Duration::from_secs(1)).unwrap();
        let f2 = rb.recv_timeout(Duration::from_secs(1)).unwrap();
        assert_eq!(f1.header.sequence, 0);
        assert_eq!(f2.header.sequence, 1);
        assert_eq!(f1.header.system_id, 255);
        b.send(
            MavHeader {
                system_id: 1,
                component_id: 1,
                sequence: 0,
            },
            &hb(),
        )
        .unwrap();
        assert_eq!(
            ra.recv_timeout(Duration::from_secs(1))
                .unwrap()
                .header
                .system_id,
            1
        );
    }

    #[test]
    fn closed_link_errors_and_dropped_subscribers_pruned() {
        let (a, b) = memory_pair();
        let r = b.subscribe();
        drop(r);
        a.send(MavHeader::default(), &hb()).unwrap();
        assert_eq!(b.inbox.subscriber_count(), 0);
        a.close();
        assert!(matches!(
            a.send(MavHeader::default(), &hb()),
            Err(LinkError::Closed)
        ));
    }
}
