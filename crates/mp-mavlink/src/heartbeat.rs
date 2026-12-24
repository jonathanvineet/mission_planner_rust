//! GCS heartbeat emitter: sends a `HEARTBEAT` (MAV_TYPE_GCS) at a fixed rate on a background thread, as
//! Mission Planner does at 1 Hz so the autopilot's GCS failsafe stays satisfied.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use mavlink::MavHeader;
use mavlink::dialects::ardupilotmega::{
    HEARTBEAT_DATA, MavAutopilot, MavMessage, MavModeFlag, MavState, MavType,
};

use crate::{LinkError, MavMsg, MavTransport};

/// The heartbeat Mission Planner sends.
pub fn gcs_heartbeat() -> MavMsg {
    MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        custom_mode: 0,
        mavtype: MavType::MAV_TYPE_GCS,
        autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
        base_mode: MavModeFlag::empty(),
        system_status: MavState::MAV_STATE_ACTIVE,
        mavlink_version: 3,
    })
}

/// Background heartbeat sender. Stops on [`HeartbeatEmitter::stop`] or drop.
pub struct HeartbeatEmitter {
    stop: Arc<AtomicBool>,
    sent: Arc<AtomicU64>,
    handle: Option<JoinHandle<()>>,
}

impl HeartbeatEmitter {
    /// Start sending [`gcs_heartbeat`] from `header`'s sysid/compid every `interval` (1 s for MP behaviour).
    pub fn start<T: MavTransport + ?Sized + 'static>(
        transport: Arc<T>,
        header: MavHeader,
        interval: Duration,
    ) -> Result<Self, LinkError> {
        let stop = Arc::new(AtomicBool::new(false));
        let sent = Arc::new(AtomicU64::new(0));
        let (s2, c2) = (stop.clone(), sent.clone());
        let interval = interval.max(Duration::from_millis(10));
        let handle = std::thread::Builder::new()
            .name("gcs-heartbeat".into())
            .spawn(move || {
                let msg = gcs_heartbeat();
                let mut next = Instant::now();
                while !s2.load(Ordering::SeqCst) {
                    let now = Instant::now();
                    if now >= next {
                        match transport.send(header, &msg) {
                            Ok(()) => {
                                c2.fetch_add(1, Ordering::Relaxed);
                            }
                            Err(LinkError::Closed) => break,
                            Err(e) => log::debug!("heartbeat send failed: {e}"),
                        }
                        next += interval;
                        if next < now {
                            next = now + interval;
                        }
                    }
                    std::thread::sleep(
                        next.saturating_duration_since(Instant::now())
                            .min(Duration::from_millis(50)),
                    );
                }
            })?;
        Ok(Self {
            stop,
            sent,
            handle: Some(handle),
        })
    }

    /// Heartbeats sent so far.
    pub fn sent(&self) -> u64 {
        self.sent.load(Ordering::Relaxed)
    }

    /// Stop and join the thread.
    pub fn stop(mut self) {
        self.halt();
    }

    fn halt(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

impl Drop for HeartbeatEmitter {
    fn drop(&mut self) {
        self.halt();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::memory_pair;

    #[test]
    fn emits_gcs_heartbeats() {
        let (a, b) = memory_pair();
        let rx = b.subscribe();
        let hb = HeartbeatEmitter::start(
            Arc::new(a),
            MavHeader {
                system_id: 255,
                component_id: 190,
                sequence: 0,
            },
            Duration::from_millis(20),
        )
        .unwrap();
        for _ in 0..3 {
            let f = rx.recv_timeout(Duration::from_secs(2)).unwrap();
            assert!(
                matches!(f.msg, MavMessage::HEARTBEAT(ref d) if d.mavtype == MavType::MAV_TYPE_GCS)
            );
            assert_eq!(f.header.system_id, 255);
        }
        assert!(hb.sent() >= 3);
        hb.stop();
    }

    #[test]
    fn stops_when_link_closed() {
        let (a, _b) = memory_pair();
        a.close();
        let hb =
            HeartbeatEmitter::start(Arc::new(a), MavHeader::default(), Duration::from_millis(10))
                .unwrap();
        std::thread::sleep(Duration::from_millis(50));
        assert_eq!(hb.sent(), 0);
        drop(hb);
        assert!(matches!(gcs_heartbeat(), MavMessage::HEARTBEAT(_)));
    }
}
