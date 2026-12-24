//! A connection to one vehicle: shared transport + our GCS identity + the target system/component.

use std::sync::Arc;
use std::sync::atomic::{AtomicU16, Ordering};
use std::time::{Duration, Instant};

use crossbeam_channel::Receiver;
use mp_mavlink::{Frame, MavHeader, MavMsg, MavTransport};

use crate::error::{CoreError, Result};
use crate::task::TaskCtx;

/// Target vehicle identity (MAVLink system and component id).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Target {
    pub sysid: u8,
    pub compid: u8,
}

/// Cheap-to-clone handle used by every manager to talk to one vehicle.
#[derive(Clone)]
pub struct Conn {
    transport: Arc<dyn MavTransport>,
    gcs_sysid: u8,
    gcs_compid: u8,
    /// `sysid << 8 | compid`; 0 means "not known yet".
    target: Arc<AtomicU16>,
}

impl Conn {
    /// New connection; `target` may be `None` until the first heartbeat is seen (see [`Conn::set_target`]).
    pub fn new(
        transport: Arc<dyn MavTransport>,
        gcs_sysid: u8,
        gcs_compid: u8,
        target: Option<Target>,
    ) -> Conn {
        let c = Conn {
            transport,
            gcs_sysid,
            gcs_compid,
            target: Arc::new(AtomicU16::new(0)),
        };
        if let Some(t) = target {
            c.set_target(t);
        }
        c
    }

    /// Set (or change) the target vehicle. Shared by all clones.
    pub fn set_target(&self, t: Target) {
        self.target
            .store(((t.sysid as u16) << 8) | t.compid as u16, Ordering::SeqCst);
    }

    /// The current target, if known.
    pub fn target(&self) -> Option<Target> {
        let v = self.target.load(Ordering::SeqCst);
        if v == 0 {
            None
        } else {
            Some(Target {
                sysid: (v >> 8) as u8,
                compid: (v & 0xff) as u8,
            })
        }
    }

    /// The current target or `Err(NoTarget)`.
    pub fn require_target(&self) -> Result<Target> {
        self.target().ok_or(CoreError::NoTarget)
    }

    /// Our own (GCS) system id.
    pub fn gcs_sysid(&self) -> u8 {
        self.gcs_sysid
    }

    /// Our own (GCS) component id.
    pub fn gcs_compid(&self) -> u8 {
        self.gcs_compid
    }

    /// The underlying transport.
    pub fn transport(&self) -> &Arc<dyn MavTransport> {
        &self.transport
    }

    /// Send a message with our GCS header.
    pub fn send(&self, msg: &MavMsg) -> Result<()> {
        let h = MavHeader {
            system_id: self.gcs_sysid as u32,
            component_id: self.gcs_compid,
            sequence: 0,
        };
        self.transport.send(h, msg)?;
        Ok(())
    }

    /// Subscribe to every received frame (subscribe *before* sending a request to avoid races).
    pub fn subscribe(&self) -> Receiver<Frame> {
        self.transport.subscribe()
    }

    /// Is this frame from our target system (any component)?
    pub fn from_target_system(&self, f: &Frame) -> bool {
        self.target()
            .is_some_and(|t| t.sysid as u32 == f.header.system_id)
    }
}

/// Wait on `rx` until `pick` returns `Some`, the deadline passes (`Ok(None)`), or the task is cancelled.
pub(crate) fn wait_for<R>(
    rx: &Receiver<Frame>,
    ctx: &TaskCtx,
    timeout: Duration,
    mut pick: impl FnMut(&Frame) -> Option<R>,
) -> Result<Option<R>> {
    let deadline = Instant::now() + timeout;
    loop {
        ctx.check()?;
        let now = Instant::now();
        if now >= deadline {
            return Ok(None);
        }
        let slice = (deadline - now).min(Duration::from_millis(50));
        match rx.recv_timeout(slice) {
            Ok(f) => {
                if let Some(r) = pick(&f) {
                    return Ok(Some(r));
                }
            }
            Err(crossbeam_channel::RecvTimeoutError::Timeout) => {}
            Err(crossbeam_channel::RecvTimeoutError::Disconnected) => {
                return Err(CoreError::Link(mp_mavlink::LinkError::Closed));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::dialects::ardupilotmega::HEARTBEAT_DATA;

    #[test]
    fn target_roundtrip_and_send() {
        let (a, b) = mp_mavlink::memory_pair();
        let c = Conn::new(Arc::new(a), 255, 190, None);
        assert!(c.target().is_none());
        assert!(matches!(c.require_target(), Err(CoreError::NoTarget)));
        c.set_target(Target {
            sysid: 1,
            compid: 1,
        });
        assert_eq!(
            c.require_target().unwrap(),
            Target {
                sysid: 1,
                compid: 1
            }
        );
        assert_eq!((c.gcs_sysid(), c.gcs_compid()), (255, 190));
        let rx = b.subscribe();
        c.send(&MavMsg::HEARTBEAT(HEARTBEAT_DATA::default()))
            .unwrap();
        let f = rx.recv_timeout(Duration::from_secs(1)).unwrap();
        assert_eq!(f.header.system_id, 255);
        assert!(!c.from_target_system(&f));
        assert_eq!(c.transport().link_id(), 1);
        let _ = c.subscribe();
    }

    #[test]
    fn wait_for_times_out_and_picks() {
        let (a, b) = mp_mavlink::memory_pair();
        let rx = a.subscribe();
        let ctx = TaskCtx::detached();
        let r: Option<()> = wait_for(&rx, &ctx, Duration::from_millis(30), |_| Some(())).unwrap();
        assert!(r.is_none());
        b.send(
            MavHeader::default(),
            &MavMsg::HEARTBEAT(HEARTBEAT_DATA::default()),
        )
        .unwrap();
        let r = wait_for(&rx, &ctx, Duration::from_millis(500), |f| {
            Some(f.header.sequence)
        })
        .unwrap();
        assert_eq!(r, Some(0));
    }
}
