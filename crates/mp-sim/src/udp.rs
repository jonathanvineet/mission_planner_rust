//! Standalone UDP transport (std::net + mavlink framing) so Mission Planner, QGroundControl or MAVProxy
//! can connect to the simulator exactly like ArduPilot SITL.
//!
//! - [`UdpMode::Out`]: send to a fixed address (SITL's `--out udp:127.0.0.1:14550`; Mission Planner and
//!   QGC listen on 14550 by default) and accept replies.
//! - [`UdpMode::In`]: listen on a port and reply to whoever sent the last packet.

use std::net::{SocketAddr, UdpSocket};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use mavlink::MavlinkReader;
use mp_mavlink::{Broadcaster, Frame, LinkError, MavHeader, MavMsg, MavTransport};
use parking_lot::Mutex;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UdpMode {
    Out { remote: SocketAddr },
    In { bind: SocketAddr },
}

impl Default for UdpMode {
    fn default() -> Self {
        UdpMode::Out {
            remote: SocketAddr::from(([127, 0, 0, 1], 14550)),
        }
    }
}

/// Encode a message as a MAVLink 2 frame.
pub fn encode_v2(header: MavHeader, msg: &MavMsg) -> Result<Vec<u8>, LinkError> {
    let mut buf = Vec::with_capacity(280);
    mavlink::write_v2_msg(&mut buf, header, msg)
        .map_err(|e| LinkError::Io(std::io::Error::other(e.to_string())))?;
    Ok(buf)
}

/// Decode every MAVLink (v1 or v2) frame in a datagram.
pub fn decode_all(data: &[u8]) -> Vec<(MavHeader, MavMsg)> {
    let mut out = Vec::new();
    let mut reader = MavlinkReader::new(data);
    for _ in 0..64 {
        match reader.read_any_message::<MavMsg>() {
            Ok(m) => out.push(m),
            Err(_) => break,
        }
    }
    out
}

/// UDP endpoint implementing [`MavTransport`].
pub struct UdpTransport {
    socket: Arc<UdpSocket>,
    peer: Arc<Mutex<Option<SocketAddr>>>,
    inbox: Broadcaster,
    seq: Mutex<u8>,
    stop: Arc<AtomicBool>,
    reader: Mutex<Option<JoinHandle<()>>>,
    id: u32,
}

impl UdpTransport {
    /// Open the socket and start the receive thread.
    pub fn open(mode: UdpMode) -> Result<Self, LinkError> {
        let (bind, peer, fixed) = match mode {
            UdpMode::Out { remote } => {
                let any: SocketAddr = if remote.is_ipv4() {
                    SocketAddr::from(([0, 0, 0, 0], 0))
                } else {
                    SocketAddr::from(([0u16; 8], 0))
                };
                (any, Some(remote), true)
            }
            UdpMode::In { bind } => (bind, None, false),
        };
        let socket = Arc::new(UdpSocket::bind(bind)?);
        socket.set_read_timeout(Some(Duration::from_millis(100)))?;
        let peer = Arc::new(Mutex::new(peer));
        let inbox = Broadcaster::new();
        let stop = Arc::new(AtomicBool::new(false));
        let id = 100 + u32::from(socket.local_addr().map(|a| a.port()).unwrap_or(0));
        let (s2, p2, i2, st2) = (socket.clone(), peer.clone(), inbox.clone(), stop.clone());
        let reader = std::thread::Builder::new()
            .name("mp-sim-udp".into())
            .spawn(move || {
                let mut buf = [0u8; 2048];
                while !st2.load(Ordering::Relaxed) {
                    match s2.recv_from(&mut buf) {
                        Ok((n, src)) => {
                            if !fixed {
                                *p2.lock() = Some(src);
                            }
                            for (header, msg) in decode_all(buf.get(..n).unwrap_or_default()) {
                                i2.publish(Frame {
                                    header,
                                    msg,
                                    link_id: id,
                                    rx_time: Instant::now(),
                                });
                            }
                        }
                        Err(e)
                            if matches!(
                                e.kind(),
                                std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                            ) => {}
                        Err(_) => std::thread::sleep(Duration::from_millis(50)),
                    }
                }
            })
            .ok();
        Ok(Self {
            socket,
            peer,
            inbox,
            seq: Mutex::new(0),
            stop,
            reader: Mutex::new(reader),
            id,
        })
    }

    pub fn local_addr(&self) -> Option<SocketAddr> {
        self.socket.local_addr().ok()
    }

    /// Where packets are currently sent (None in listen mode until a GCS speaks).
    pub fn peer(&self) -> Option<SocketAddr> {
        *self.peer.lock()
    }

    /// Stop the receive thread.
    pub fn close(&self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(h) = self.reader.lock().take() {
            let _ = h.join();
        }
    }
}

impl Drop for UdpTransport {
    fn drop(&mut self) {
        self.close();
    }
}

impl MavTransport for UdpTransport {
    fn send(&self, mut header: MavHeader, msg: &MavMsg) -> Result<(), LinkError> {
        if self.stop.load(Ordering::Relaxed) {
            return Err(LinkError::Closed);
        }
        {
            let mut s = self.seq.lock();
            header.sequence = *s;
            *s = s.wrapping_add(1);
        }
        let Some(peer) = self.peer() else {
            return Ok(());
        };
        let bytes = encode_v2(header, msg)?;
        self.socket.send_to(&bytes, peer)?;
        Ok(())
    }
    fn subscribe(&self) -> crossbeam_channel::Receiver<Frame> {
        self.inbox.subscribe()
    }
    fn link_id(&self) -> u32 {
        self.id
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::dialects::ardupilotmega::{HEARTBEAT_DATA, MavMessage};

    fn hb() -> MavMsg {
        MavMessage::HEARTBEAT(HEARTBEAT_DATA::default())
    }

    #[test]
    fn encode_decode_roundtrip() {
        let h = MavHeader {
            system_id: 7,
            component_id: 1,
            sequence: 3,
        };
        let mut bytes = encode_v2(h, &hb()).unwrap();
        bytes.extend(encode_v2(h, &hb()).unwrap());
        let d = decode_all(&bytes);
        assert_eq!(d.len(), 2);
        assert_eq!(d[0].0.system_id, 7);
        assert!(decode_all(&[0xfd, 1, 2]).is_empty());
        assert_eq!(
            UdpMode::default(),
            UdpMode::Out {
                remote: "127.0.0.1:14550".parse().unwrap()
            }
        );
    }

    #[test]
    fn udp_in_and_out_talk() {
        let server = UdpTransport::open(UdpMode::In {
            bind: "127.0.0.1:0".parse().unwrap(),
        })
        .unwrap();
        let addr = server.local_addr().unwrap();
        assert!(server.peer().is_none());
        // sending without a peer is a silent no-op
        server.send(MavHeader::default(), &hb()).unwrap();
        let client = UdpTransport::open(UdpMode::Out { remote: addr }).unwrap();
        let rx_server = server.subscribe();
        let rx_client = client.subscribe();
        client
            .send(
                MavHeader {
                    system_id: 255,
                    component_id: 190,
                    sequence: 0,
                },
                &hb(),
            )
            .unwrap();
        let f = rx_server.recv_timeout(Duration::from_secs(2)).unwrap();
        assert_eq!(f.header.system_id, 255);
        assert_eq!(f.link_id, server.link_id());
        assert!(server.peer().is_some());
        server
            .send(
                MavHeader {
                    system_id: 1,
                    component_id: 1,
                    sequence: 0,
                },
                &hb(),
            )
            .unwrap();
        let g = rx_client.recv_timeout(Duration::from_secs(2)).unwrap();
        assert_eq!(g.header.system_id, 1);
        server.close();
        assert!(matches!(
            server.send(MavHeader::default(), &hb()),
            Err(LinkError::Closed)
        ));
    }
}
