//! [`LinkManager`]: many simultaneous links behind one [`MavTransport`].
//!
//! * **Routing**: remembers which link each (sysid, compid) was last heard on; outgoing messages with a
//!   `target_system` go only to that link, broadcasts go to every vehicle link.
//! * **De-duplication**: the same packet arriving over redundant links (e.g. radio + LTE) is delivered once.
//! * **Forwarding / mirroring**: extra output links (e.g. `udpout:` to another GCS) receive a copy of every
//!   vehicle frame, and what they send is routed back to the vehicle(s) like Mission Planner's MAVLink mirror.

use std::collections::{BTreeMap, HashMap, VecDeque};
use std::hash::{Hash, Hasher};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use crossbeam_channel::Receiver;
use mavlink::{MavHeader, MavlinkVersion, Message};
use parking_lot::{Mutex, RwLock};

use crate::link::{Link, LinkConfig};
use crate::spec::ConnectionSpec;
use crate::stats::LinkStats;
use crate::{Broadcaster, Frame, LinkError, MavMsg, MavTransport};

/// Role of a link inside the manager.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkRole {
    /// Connects to vehicles; its frames are delivered to subscribers.
    Vehicle,
    /// Mirror output to another GCS; receives copies of vehicle traffic.
    Forward,
}

struct Entry {
    transport: Arc<dyn MavTransport>,
    link: Option<Arc<Link>>,
    role: LinkRole,
    pump: Option<JoinHandle<()>>,
    stop: Arc<AtomicBool>,
}

/// Recently seen packets for de-duplication.
struct Dedupe {
    window: Duration,
    seen: HashMap<u64, Instant>,
    order: VecDeque<(Instant, u64)>,
}

impl Dedupe {
    fn new(window: Duration) -> Self {
        Self {
            window,
            seen: HashMap::new(),
            order: VecDeque::new(),
        }
    }
    /// True if this key was already seen within the window (and records it otherwise).
    fn is_dup(&mut self, key: u64, now: Instant) -> bool {
        while let Some(&(t, k)) = self.order.front() {
            if now.saturating_duration_since(t) > self.window || self.order.len() > 8192 {
                self.order.pop_front();
                if self.seen.get(&k) == Some(&t) {
                    self.seen.remove(&k);
                }
            } else {
                break;
            }
        }
        if self.seen.contains_key(&key) {
            return true;
        }
        self.seen.insert(key, now);
        self.order.push_back((now, key));
        false
    }
}

/// Fingerprint of a frame: sender, sequence, message id and payload bytes.
pub fn frame_fingerprint(header: &MavHeader, msg: &MavMsg) -> u64 {
    let mut buf = [0u8; 255];
    let n = msg.ser(MavlinkVersion::V2, &mut buf).min(255);
    let mut h = std::collections::hash_map::DefaultHasher::new();
    header.system_id.hash(&mut h);
    header.component_id.hash(&mut h);
    header.sequence.hash(&mut h);
    msg.message_id().hash(&mut h);
    buf.get(..n).unwrap_or(&[]).hash(&mut h);
    h.finish()
}

struct Inner {
    links: RwLock<BTreeMap<u32, Entry>>,
    routes: Mutex<HashMap<(u32, u8), (u32, Instant)>>,
    dedupe: Mutex<Dedupe>,
    dedupe_enabled: AtomicBool,
    out: Broadcaster,
    duplicates: Mutex<u64>,
}

impl Inner {
    fn on_vehicle_frame(&self, f: Frame) {
        let now = Instant::now();
        self.routes.lock().insert(
            (f.header.system_id, f.header.component_id),
            (f.link_id, now),
        );
        if self.dedupe_enabled.load(Ordering::Relaxed)
            && self
                .dedupe
                .lock()
                .is_dup(frame_fingerprint(&f.header, &f.msg), now)
        {
            *self.duplicates.lock() += 1;
            return;
        }
        // mirror to forward outputs
        let forwards: Vec<Arc<dyn MavTransport>> = self
            .links
            .read()
            .values()
            .filter(|e| e.role == LinkRole::Forward)
            .map(|e| e.transport.clone())
            .collect();
        for t in forwards {
            let _ = t.send(f.header, &f.msg);
        }
        self.out.publish(f);
    }

    fn on_forward_frame(&self, f: Frame) {
        // traffic from another GCS: route to the vehicle it targets
        let _ = self.route_send(f.header, &f.msg);
    }

    fn vehicle_links(&self) -> Vec<(u32, Arc<dyn MavTransport>)> {
        self.links
            .read()
            .iter()
            .filter(|(_, e)| e.role == LinkRole::Vehicle)
            .map(|(id, e)| (*id, e.transport.clone()))
            .collect()
    }

    fn route_send(&self, header: MavHeader, msg: &MavMsg) -> Result<usize, LinkError> {
        let target = msg.target_system_id().filter(|t| *t != 0);
        let mut chosen: Vec<Arc<dyn MavTransport>> = Vec::new();
        if let Some(t) = target {
            let routes = self.routes.lock();
            let mut ids: Vec<u32> = routes
                .iter()
                .filter(|((s, _), _)| *s == u32::from(t))
                .map(|(_, (l, _))| *l)
                .collect();
            ids.sort_unstable();
            ids.dedup();
            drop(routes);
            let links = self.links.read();
            chosen = ids
                .iter()
                .filter_map(|id| links.get(id))
                .filter(|e| e.role == LinkRole::Vehicle)
                .map(|e| e.transport.clone())
                .collect();
        }
        if chosen.is_empty() {
            chosen = self.vehicle_links().into_iter().map(|(_, t)| t).collect();
        }
        if chosen.is_empty() {
            return Err(LinkError::Closed);
        }
        let mut ok = 0;
        let mut last_err = None;
        for t in chosen {
            match t.send(header, msg) {
                Ok(()) => ok += 1,
                Err(e) => last_err = Some(e),
            }
        }
        match (ok, last_err) {
            (0, Some(e)) => Err(e),
            _ => Ok(ok),
        }
    }
}

/// Multi-link manager. Implements [`MavTransport`] (link id 0) over all vehicle links.
pub struct LinkManager {
    inner: Arc<Inner>,
}

impl Default for LinkManager {
    fn default() -> Self {
        Self::new()
    }
}

impl LinkManager {
    /// Empty manager with de-duplication over a 2 s window.
    pub fn new() -> Self {
        Self {
            inner: Arc::new(Inner {
                links: RwLock::new(BTreeMap::new()),
                routes: Mutex::new(HashMap::new()),
                dedupe: Mutex::new(Dedupe::new(Duration::from_secs(2))),
                dedupe_enabled: AtomicBool::new(true),
                out: Broadcaster::new(),
                duplicates: Mutex::new(0),
            }),
        }
    }

    /// Enable/disable de-duplication across redundant links.
    pub fn set_dedupe(&self, enabled: bool) {
        self.inner.dedupe_enabled.store(enabled, Ordering::Relaxed);
    }

    /// Frames suppressed as duplicates.
    pub fn duplicates_suppressed(&self) -> u64 {
        *self.inner.duplicates.lock()
    }

    /// Open a link from a spec and add it as a vehicle link. Returns its id.
    pub fn open(&self, spec: ConnectionSpec, cfg: LinkConfig) -> Result<u32, LinkError> {
        let link = Arc::new(Link::open(spec, cfg)?);
        self.add_link(link, LinkRole::Vehicle)
    }

    /// Open a forwarding/mirror output (e.g. `udpout:127.0.0.1:14551`). Returns its id.
    pub fn open_forward(&self, spec: ConnectionSpec, cfg: LinkConfig) -> Result<u32, LinkError> {
        let link = Arc::new(Link::open(spec, cfg)?);
        self.add_link(link, LinkRole::Forward)
    }

    /// Add an opened [`Link`] (its stats become available through [`LinkManager::stats`]).
    pub fn add_link(&self, link: Arc<Link>, role: LinkRole) -> Result<u32, LinkError> {
        let t: Arc<dyn MavTransport> = link.clone();
        self.insert(t, Some(link), role)
    }

    /// Add any transport (memory link, fault injector, ...).
    pub fn add_transport(
        &self,
        transport: Arc<dyn MavTransport>,
        role: LinkRole,
    ) -> Result<u32, LinkError> {
        self.insert(transport, None, role)
    }

    fn insert(
        &self,
        transport: Arc<dyn MavTransport>,
        link: Option<Arc<Link>>,
        role: LinkRole,
    ) -> Result<u32, LinkError> {
        let id = transport.link_id();
        if self.inner.links.read().contains_key(&id) {
            return Err(LinkError::InvalidSpec(format!(
                "link id {id} already managed"
            )));
        }
        let rx = transport.subscribe();
        let stop = Arc::new(AtomicBool::new(false));
        let (inner, s2) = (Arc::downgrade(&self.inner), stop.clone());
        let pump = std::thread::Builder::new()
            .name(format!("linkmgr-{id}"))
            .spawn(move || {
                while !s2.load(Ordering::SeqCst) {
                    match rx.recv_timeout(Duration::from_millis(50)) {
                        Ok(mut f) => {
                            let Some(inner) = inner.upgrade() else { break };
                            f.link_id = id;
                            match role {
                                LinkRole::Vehicle => inner.on_vehicle_frame(f),
                                LinkRole::Forward => inner.on_forward_frame(f),
                            }
                        }
                        Err(crossbeam_channel::RecvTimeoutError::Timeout) => {}
                        Err(crossbeam_channel::RecvTimeoutError::Disconnected) => break,
                    }
                }
            })?;
        self.inner.links.write().insert(
            id,
            Entry {
                transport,
                link,
                role,
                pump: Some(pump),
                stop,
            },
        );
        Ok(id)
    }

    /// Remove (and, if it was opened by/added as a `Link` with no other owners, close) a link.
    pub fn remove(&self, id: u32) -> bool {
        let Some(mut e) = self.inner.links.write().remove(&id) else {
            return false;
        };
        e.stop.store(true, Ordering::SeqCst);
        if let Some(p) = e.pump.take() {
            let _ = p.join();
        }
        self.inner.routes.lock().retain(|_, (l, _)| *l != id);
        if let Some(l) = e.link.take() {
            drop(e.transport);
            if let Ok(link) = Arc::try_unwrap(l) {
                link.close();
            }
        }
        true
    }

    /// Ids of all managed links.
    pub fn link_ids(&self) -> Vec<u32> {
        self.inner.links.read().keys().copied().collect()
    }

    /// Role of a link.
    pub fn role(&self, id: u32) -> Option<LinkRole> {
        self.inner.links.read().get(&id).map(|e| e.role)
    }

    /// The `Link` behind an id, if it was added as one.
    pub fn link(&self, id: u32) -> Option<Arc<Link>> {
        self.inner
            .links
            .read()
            .get(&id)
            .and_then(|e| e.link.clone())
    }

    /// Stats of a managed `Link`.
    pub fn stats(&self, id: u32) -> Option<LinkStats> {
        self.link(id).map(|l| l.stats())
    }

    /// Known (sysid, compid) → link id routes.
    pub fn routes(&self) -> Vec<(u32, u8, u32)> {
        let mut v: Vec<(u32, u8, u32)> = self
            .inner
            .routes
            .lock()
            .iter()
            .map(|((s, c), (l, _))| (*s, *c, *l))
            .collect();
        v.sort_unstable();
        v
    }

    /// Distinct vehicle system ids heard (excluding GCS-range 255 is up to the caller).
    pub fn systems(&self) -> Vec<u32> {
        let mut v: Vec<u32> = self.inner.routes.lock().keys().map(|(s, _)| *s).collect();
        v.sort_unstable();
        v.dedup();
        v
    }

    /// Route a message: to the link(s) where its `target_system` was heard, else to all vehicle links.
    /// Returns how many links it was sent on.
    pub fn send_routed(&self, header: MavHeader, msg: &MavMsg) -> Result<usize, LinkError> {
        self.inner.route_send(header, msg)
    }

    /// Send on one specific link.
    pub fn send_to(&self, id: u32, header: MavHeader, msg: &MavMsg) -> Result<(), LinkError> {
        let t = self
            .inner
            .links
            .read()
            .get(&id)
            .map(|e| e.transport.clone())
            .ok_or(LinkError::Closed)?;
        t.send(header, msg)
    }

    /// Deduplicated frames from all vehicle links.
    pub fn subscribe(&self) -> Receiver<Frame> {
        self.inner.out.subscribe()
    }

    /// Remove every link.
    pub fn close_all(&self) {
        for id in self.link_ids() {
            self.remove(id);
        }
    }
}

impl Drop for LinkManager {
    fn drop(&mut self) {
        self.close_all();
    }
}

impl MavTransport for LinkManager {
    fn send(&self, header: MavHeader, msg: &MavMsg) -> Result<(), LinkError> {
        self.inner.route_send(header, msg).map(|_| ())
    }
    fn subscribe(&self) -> Receiver<Frame> {
        self.inner.out.subscribe()
    }
    fn link_id(&self) -> u32 {
        0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{link_pair, memory_pair};
    use mavlink::dialects::ardupilotmega::*;

    const T: Duration = Duration::from_secs(2);

    fn hb() -> MavMsg {
        MavMessage::HEARTBEAT(HEARTBEAT_DATA::default())
    }
    fn cmd(target: u8) -> MavMsg {
        MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            target_system: target,
            ..Default::default()
        })
    }
    fn h(sys: u32) -> MavHeader {
        MavHeader {
            system_id: sys,
            component_id: 1,
            sequence: 0,
        }
    }

    #[test]
    fn routes_by_target_system_and_broadcasts() {
        let m = LinkManager::new();
        let (g1, v1) = memory_pair();
        let (lg2, lv2) = link_pair(LinkConfig::default(), LinkConfig::default()).unwrap();
        let id1 = m.add_transport(Arc::new(g1), LinkRole::Vehicle).unwrap();
        let id2 = m.add_link(Arc::new(lg2), LinkRole::Vehicle).unwrap();
        assert_eq!(m.link_ids().len(), 2);
        assert_eq!(m.role(id1), Some(LinkRole::Vehicle));
        let rx = m.subscribe();
        v1.send(h(1), &hb()).unwrap();
        lv2.send_with_header(h(2), &hb()).unwrap();
        let a = rx.recv_timeout(T).unwrap();
        let b = rx.recv_timeout(T).unwrap();
        let mut got = vec![
            (a.header.system_id, a.link_id),
            (b.header.system_id, b.link_id),
        ];
        got.sort_unstable();
        assert_eq!(got, vec![(1, id1), (2, id2)]);
        assert_eq!(m.systems(), vec![1, 2]);
        assert_eq!(m.routes().len(), 2);

        let r1 = v1.subscribe();
        let r2 = lv2.subscribe();
        // targeted to sysid 2 → only link 2
        assert_eq!(m.send_routed(h(255), &cmd(2)).unwrap(), 1);
        assert!(r2.recv_timeout(T).is_ok());
        assert!(r1.recv_timeout(Duration::from_millis(200)).is_err());
        // broadcast → both
        assert_eq!(m.send_routed(h(255), &hb()).unwrap(), 2);
        assert!(r1.recv_timeout(T).is_ok() && r2.recv_timeout(T).is_ok());
        // unknown target → all
        MavTransport::send(&m, h(255), &cmd(77)).unwrap();
        assert!(r1.recv_timeout(T).is_ok());
        m.send_to(id1, h(255), &hb()).unwrap();
        assert!(r1.recv_timeout(T).is_ok());
        assert!(m.send_to(9999, h(255), &hb()).is_err());
        assert!(m.stats(id2).is_some() && m.stats(id1).is_none());
        assert!(m.link(id2).is_some());
        assert_eq!(MavTransport::link_id(&m), 0);
        assert!(m.remove(id2));
        assert!(!m.remove(id2));
        assert_eq!(m.routes().len(), 1);
    }

    #[test]
    fn dedupes_redundant_links() {
        let m = LinkManager::new();
        let (a1, b1) = link_pair(LinkConfig::default(), LinkConfig::default()).unwrap();
        let (a2, b2) = link_pair(LinkConfig::default(), LinkConfig::default()).unwrap();
        m.add_link(Arc::new(b1), LinkRole::Vehicle).unwrap();
        m.add_link(Arc::new(b2), LinkRole::Vehicle).unwrap();
        let rx = m.subscribe();
        // the vehicle sends the identical packet (same seq) on both radios
        let bytes = crate::encode_frame(h(1), &hb(), MavlinkVersion::V2, None);
        a1.send_raw(bytes.clone()).unwrap();
        a2.send_raw(bytes).unwrap();
        assert!(rx.recv_timeout(T).is_ok());
        assert!(rx.recv_timeout(Duration::from_millis(300)).is_err());
        assert_eq!(m.duplicates_suppressed(), 1);
        m.set_dedupe(false);
        let bytes = crate::encode_frame(h(1), &hb(), MavlinkVersion::V2, None);
        a1.send_raw(bytes.clone()).unwrap();
        a2.send_raw(bytes).unwrap();
        assert!(rx.recv_timeout(T).is_ok() && rx.recv_timeout(T).is_ok());
    }

    #[test]
    fn forwards_to_mirror_and_back() {
        let m = LinkManager::new();
        let (veh_gcs_end, veh) = link_pair(LinkConfig::default(), LinkConfig::default()).unwrap();
        let (fwd_end, other_gcs) = link_pair(LinkConfig::default(), LinkConfig::default()).unwrap();
        m.add_link(Arc::new(veh_gcs_end), LinkRole::Vehicle)
            .unwrap();
        let fid = m.add_link(Arc::new(fwd_end), LinkRole::Forward).unwrap();
        assert_eq!(m.role(fid), Some(LinkRole::Forward));
        let other_rx = other_gcs.subscribe();
        let veh_rx = veh.subscribe();
        veh.send_with_header(h(1), &hb()).unwrap();
        assert_eq!(other_rx.recv_timeout(T).unwrap().header.system_id, 1);
        other_gcs.send_with_header(h(254), &cmd(1)).unwrap();
        let f = veh_rx.recv_timeout(T).unwrap();
        assert!(matches!(f.msg, MavMessage::COMMAND_LONG(_)));
        assert_eq!(f.header.system_id, 254);
        m.close_all();
        assert!(m.link_ids().is_empty());
        assert!(m.send_routed(h(255), &hb()).is_err());
    }

    #[test]
    fn duplicate_id_rejected_and_fingerprint_stable() {
        let m = LinkManager::default();
        let (a, _b) = memory_pair();
        let a = Arc::new(a);
        m.add_transport(a.clone(), LinkRole::Vehicle).unwrap();
        assert!(m.add_transport(a, LinkRole::Vehicle).is_err());
        assert_eq!(
            frame_fingerprint(&h(1), &hb()),
            frame_fingerprint(&h(1), &hb())
        );
        assert_ne!(
            frame_fingerprint(&h(1), &hb()),
            frame_fingerprint(&h(2), &hb())
        );
        let mut d = Dedupe::new(Duration::from_millis(10));
        let t = Instant::now();
        assert!(!d.is_dup(1, t));
        assert!(d.is_dup(1, t));
        assert!(!d.is_dup(1, t + Duration::from_millis(50)));
    }

    #[test]
    fn open_via_spec() {
        let m = LinkManager::new();
        let port = std::net::UdpSocket::bind("127.0.0.1:0")
            .unwrap()
            .local_addr()
            .unwrap()
            .port();
        let id = m
            .open(
                format!("udp:127.0.0.1:{port}").parse().unwrap(),
                LinkConfig::default(),
            )
            .unwrap();
        let fid = m
            .open_forward(
                format!("udpout:127.0.0.1:{port}").parse().unwrap(),
                LinkConfig::default(),
            )
            .unwrap();
        assert!(m.stats(id).unwrap().connected);
        assert_ne!(id, fid);
    }
}
