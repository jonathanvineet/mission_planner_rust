//! CAN node table and a background monitor that tunnels DroneCAN through MAVLink.

use std::collections::BTreeMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use mp_mavlink::{Frame, MavHeader, MavTransport};
use parking_lot::Mutex;

use super::frame::{CanFrame, CanId, can_forward_cmd, frame_from_mavlink, frame_to_mavlink};
use super::messages::{
    GET_NODE_INFO_ID, GET_NODE_INFO_SIGNATURE, GetNodeInfoResponse, HardwareVersion,
    NODE_STATUS_ID, NodeStatus, SoftwareVersion, signature_for,
};
use super::transfer::{Reassembler, Transfer, encode_transfer};

/// One node on the bus.
#[derive(Debug, Clone, PartialEq)]
pub struct CanNode {
    pub node_id: u8,
    pub bus: u8,
    pub status: NodeStatus,
    pub last_seen: Instant,
    pub name: Option<String>,
    pub software: Option<SoftwareVersion>,
    pub hardware: Option<HardwareVersion>,
    pub info_requested_at: Option<Instant>,
    pub info_requests: u32,
}

impl CanNode {
    /// Whether a NodeStatus arrived within `timeout`.
    pub fn is_online(&self, now: Instant, timeout: Duration) -> bool {
        now.saturating_duration_since(self.last_seen) <= timeout
    }

    /// Unique id as hex (when GetNodeInfo answered).
    pub fn unique_id_hex(&self) -> Option<String> {
        self.hardware
            .as_ref()
            .map(|h| h.unique_id.iter().map(|b| format!("{b:02x}")).collect())
    }
}

/// Nodes keyed by node id.
#[derive(Debug, Clone, Default)]
pub struct NodeTable {
    pub nodes: BTreeMap<u8, CanNode>,
}

impl NodeTable {
    pub fn new() -> Self {
        Self::default()
    }

    /// Apply a received transfer. Returns true if the table changed.
    pub fn handle_transfer(&mut self, t: &Transfer, now: Instant) -> bool {
        match t.id {
            CanId::Message {
                type_id: NODE_STATUS_ID,
                source,
                ..
            } if source != 0 => {
                let Ok(status) = NodeStatus::decode(&t.payload) else {
                    return false;
                };
                let node = self.nodes.entry(source).or_insert_with(|| CanNode {
                    node_id: source,
                    bus: t.bus,
                    status,
                    last_seen: now,
                    name: None,
                    software: None,
                    hardware: None,
                    info_requested_at: None,
                    info_requests: 0,
                });
                // a restart (uptime went backwards) invalidates cached info
                if status.uptime_sec < node.status.uptime_sec {
                    node.name = None;
                    node.software = None;
                    node.hardware = None;
                    node.info_requests = 0;
                    node.info_requested_at = None;
                }
                node.status = status;
                node.bus = t.bus;
                node.last_seen = now;
                true
            }
            CanId::Service {
                service_id: GET_NODE_INFO_ID,
                request: false,
                source,
                ..
            } => {
                let Ok(info) = GetNodeInfoResponse::decode(&t.payload, t.fd) else {
                    return false;
                };
                let node = self.nodes.entry(source).or_insert_with(|| CanNode {
                    node_id: source,
                    bus: t.bus,
                    status: info.status,
                    last_seen: now,
                    name: None,
                    software: None,
                    hardware: None,
                    info_requested_at: None,
                    info_requests: 0,
                });
                node.name = Some(info.name);
                node.software = Some(info.software);
                node.hardware = Some(info.hardware);
                // keep the status from NodeStatus broadcasts (the one embedded here may be older)
                node.last_seen = now;
                true
            }
            _ => false,
        }
    }

    /// Nodes without a name whose last request is older than `retry` (at most `max_requests` attempts).
    pub fn needing_info(&self, now: Instant, retry: Duration, max_requests: u32) -> Vec<u8> {
        self.nodes
            .values()
            .filter(|n| n.name.is_none() && n.info_requests < max_requests)
            .filter(|n| {
                n.info_requested_at
                    .is_none_or(|t| now.saturating_duration_since(t) >= retry)
            })
            .map(|n| n.node_id)
            .collect()
    }

    /// Record that GetNodeInfo was sent.
    pub fn mark_requested(&mut self, node_id: u8, now: Instant) {
        if let Some(n) = self.nodes.get_mut(&node_id) {
            n.info_requested_at = Some(now);
            n.info_requests += 1;
        }
    }

    pub fn list(&self) -> Vec<CanNode> {
        self.nodes.values().cloned().collect()
    }
}

/// Monitor settings.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MonitorConfig {
    pub target_system: u8,
    pub target_component: u8,
    /// 0-based CAN bus to forward.
    pub bus: u8,
    /// Our node id when sending service requests.
    pub local_node_id: u8,
    /// Re-send MAV_CMD_CAN_FORWARD this often (ArduPilot times forwarding out).
    pub forward_refresh: Duration,
    pub info_retry: Duration,
    pub max_info_requests: u32,
    /// Use CANFD_FRAME for requests.
    pub fd: bool,
}

impl MonitorConfig {
    pub(super) fn accepts(&self, frame: &Frame) -> bool {
        frame.header.system_id == u32::from(self.target_system)
            && (self.target_component == 0 || frame.header.component_id == self.target_component)
    }
}

impl Default for MonitorConfig {
    fn default() -> Self {
        Self {
            target_system: 1,
            target_component: 1,
            bus: 0,
            local_node_id: 125,
            forward_refresh: Duration::from_secs(1),
            info_retry: Duration::from_secs(2),
            max_info_requests: 5,
            fd: false,
        }
    }
}

/// Frames for a GetNodeInfo request from `local` to `node` (empty payload, single frame).
pub fn get_node_info_request(cfg: &MonitorConfig, node: u8, transfer_id: u8) -> Vec<CanFrame> {
    let id = CanId::Service {
        priority: 30,
        service_id: GET_NODE_INFO_ID,
        request: true,
        destination: node,
        source: cfg.local_node_id,
    };
    encode_transfer(
        id,
        cfg.bus,
        cfg.fd,
        transfer_id,
        GET_NODE_INFO_SIGNATURE,
        &[],
    )
}

/// Background DroneCAN monitor over a MAVLink transport.
pub struct DroneCanMonitor {
    table: Arc<Mutex<NodeTable>>,
    stop: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
}

impl DroneCanMonitor {
    /// Start forwarding and listening. Sends `MAV_CMD_CAN_FORWARD` immediately and periodically; on stop
    /// it sends the disable command.
    pub fn spawn(
        transport: Arc<dyn MavTransport>,
        header: MavHeader,
        cfg: MonitorConfig,
    ) -> DroneCanMonitor {
        let table = Arc::new(Mutex::new(NodeTable::new()));
        let stop = Arc::new(AtomicBool::new(false));
        let rx = transport.subscribe();
        let (t2, s2) = (table.clone(), stop.clone());
        let handle = std::thread::Builder::new()
            .name("mp-hw-dronecan".into())
            .spawn(move || {
                let mut reasm = Reassembler::new();
                let mut last_forward: Option<Instant> = None;
                let mut tid: u8 = 0;
                while !s2.load(Ordering::Relaxed) {
                    let now = Instant::now();
                    if last_forward
                        .is_none_or(|t| now.saturating_duration_since(t) >= cfg.forward_refresh)
                    {
                        let _ = transport.send(
                            header,
                            &can_forward_cmd(
                                cfg.target_system,
                                cfg.target_component,
                                Some(cfg.bus),
                            ),
                        );
                        last_forward = Some(now);
                    }
                    match rx.recv_timeout(Duration::from_millis(20)) {
                        Ok(f) => {
                            if cfg.accepts(&f) {
                                Self::handle_frame(&f, cfg.bus, &mut reasm, &t2);
                            }
                        }
                        Err(crossbeam_channel::RecvTimeoutError::Timeout) => {}
                        Err(crossbeam_channel::RecvTimeoutError::Disconnected) => break,
                    }
                    let now = Instant::now();
                    let need = t2
                        .lock()
                        .needing_info(now, cfg.info_retry, cfg.max_info_requests);
                    for node in need {
                        for fr in get_node_info_request(&cfg, node, tid) {
                            let _ = transport.send(
                                header,
                                &frame_to_mavlink(&fr, cfg.target_system, cfg.target_component),
                            );
                        }
                        tid = (tid + 1) & 0x1f;
                        t2.lock().mark_requested(node, now);
                    }
                }
                let _ = transport.send(
                    header,
                    &can_forward_cmd(cfg.target_system, cfg.target_component, None),
                );
            })
            .ok();
        DroneCanMonitor {
            table,
            stop,
            handle,
        }
    }

    fn handle_frame(f: &Frame, bus: u8, reasm: &mut Reassembler, table: &Mutex<NodeTable>) {
        let Some(cf) = frame_from_mavlink(&f.msg) else {
            return;
        };
        if cf.bus != bus {
            return;
        }
        if let Some(t) = reasm.push(&cf, f.rx_time, &signature_for) {
            table.lock().handle_transfer(&t, f.rx_time);
        }
    }

    /// Snapshot of known nodes.
    pub fn nodes(&self) -> Vec<CanNode> {
        self.table.lock().list()
    }

    /// Shared table (for GUIs that want to lock once per frame).
    pub fn table(&self) -> Arc<Mutex<NodeTable>> {
        self.table.clone()
    }

    pub fn stop(mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

impl Drop for DroneCanMonitor {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dronecan::messages::{NODE_STATUS_SIGNATURE, NodeHealth, NodeMode};
    use mavlink::dialects::ardupilotmega::{MavCmd, MavMessage};

    fn status(uptime: u32) -> NodeStatus {
        NodeStatus {
            uptime_sec: uptime,
            health: NodeHealth::Ok,
            mode: NodeMode::Operational,
            sub_mode: 0,
            vendor_status: 0,
        }
    }

    fn info() -> GetNodeInfoResponse {
        GetNodeInfoResponse {
            status: status(10),
            software: SoftwareVersion {
                major: 1,
                minor: 2,
                ..Default::default()
            },
            hardware: HardwareVersion {
                major: 1,
                minor: 0,
                unique_id: [0xab; 16],
                certificate: vec![],
            },
            name: "com.cubepilot.here3".into(),
        }
    }

    #[test]
    fn table_tracks_status_info_and_restarts() {
        let mut t = NodeTable::new();
        let now = Instant::now();
        let ns = |u| Transfer {
            id: CanId::Message {
                priority: 16,
                type_id: NODE_STATUS_ID,
                source: 10,
            },
            bus: 0,
            transfer_id: 0,
            payload: status(u).encode().to_vec(),
            crc_verified: true,
            fd: false,
        };
        assert!(t.handle_transfer(&ns(5), now));
        assert_eq!(t.needing_info(now, Duration::from_secs(1), 3), vec![10]);
        t.mark_requested(10, now);
        assert!(t.needing_info(now, Duration::from_secs(1), 3).is_empty());
        assert_eq!(
            t.needing_info(now + Duration::from_secs(2), Duration::from_secs(1), 3),
            vec![10]
        );
        assert!(
            t.needing_info(now + Duration::from_secs(2), Duration::from_secs(1), 1)
                .is_empty()
        );
        let resp = Transfer {
            id: CanId::Service {
                priority: 30,
                service_id: 1,
                request: false,
                destination: 125,
                source: 10,
            },
            bus: 0,
            transfer_id: 0,
            payload: info().encode(false),
            fd: false,
            crc_verified: true,
        };
        assert!(t.handle_transfer(&resp, now));
        let n = &t.list()[0];
        assert_eq!(n.name.as_deref(), Some("com.cubepilot.here3"));
        assert_eq!(n.unique_id_hex().unwrap().len(), 32);
        assert!(n.is_online(now, Duration::from_secs(3)));
        assert!(!n.is_online(now + Duration::from_secs(5), Duration::from_secs(3)));
        // restart clears info
        t.handle_transfer(&ns(1), now);
        assert!(t.nodes[&10].name.is_none());
        // junk ignored
        let junk = Transfer {
            payload: vec![1],
            ..ns(1)
        };
        assert!(!t.handle_transfer(&junk, now));
        let junk_info = Transfer {
            payload: vec![1],
            ..resp.clone()
        };
        assert!(!t.handle_transfer(&junk_info, now));
        let anon = Transfer {
            id: CanId::Anonymous {
                priority: 0,
                discriminator: 1,
                type_id_low: 0,
            },
            ..ns(1)
        };
        assert!(!t.handle_transfer(&anon, now));
        // info for an unseen node creates it
        let mut t2 = NodeTable::new();
        assert!(t2.handle_transfer(&resp, now));
        t2.mark_requested(99, now); // unknown node: no-op
    }

    #[test]
    fn request_frames() {
        let fr = get_node_info_request(&MonitorConfig::default(), 10, 3);
        assert_eq!(fr.len(), 1);
        assert_eq!(fr[0].data, vec![0xC3]);
        match CanId::decode(fr[0].id) {
            CanId::Service {
                request,
                destination,
                source,
                ..
            } => {
                assert!(request);
                assert_eq!((destination, source), (10, 125));
            }
            _ => unreachable!(),
        }
    }

    /// Fake autopilot: publishes NodeStatus for node 10 and answers GetNodeInfo with a multi-frame response.
    #[test]
    fn monitor_end_to_end_over_memory_link() {
        let (gcs, ap) = mp_mavlink::memory_pair();
        let ap_rx = ap.subscribe();
        let cfg = MonitorConfig {
            forward_refresh: Duration::from_millis(50),
            info_retry: Duration::from_millis(50),
            ..Default::default()
        };
        let mon = DroneCanMonitor::spawn(Arc::new(gcs), crate::GCS_HEADER, cfg);
        let h = MavHeader {
            system_id: 1,
            component_id: 1,
            sequence: 0,
        };
        let deadline = Instant::now() + Duration::from_secs(5);
        let mut saw_forward = false;
        let mut tid = 0u8;
        while Instant::now() < deadline {
            let ns = encode_transfer(
                CanId::Message {
                    priority: 16,
                    type_id: NODE_STATUS_ID,
                    source: 10,
                },
                0,
                false,
                tid,
                NODE_STATUS_SIGNATURE,
                &status(42).encode(),
            );
            tid = (tid + 1) & 0x1f;
            for f in ns {
                ap.send(h, &frame_to_mavlink(&f, 255, 190)).unwrap();
            }
            while let Ok(f) = ap_rx.try_recv() {
                match &f.msg {
                    MavMessage::COMMAND_LONG(c) if c.command == MavCmd::MAV_CMD_CAN_FORWARD => {
                        saw_forward = true
                    }
                    _ => {
                        if let Some(cf) = frame_from_mavlink(&f.msg) {
                            if let CanId::Service {
                                service_id: 1,
                                request: true,
                                destination: 10,
                                source,
                                ..
                            } = CanId::decode(cf.id)
                            {
                                let tail =
                                    super::super::frame::TailByte::decode(*cf.data.last().unwrap());
                                let resp = encode_transfer(
                                    CanId::Service {
                                        priority: 30,
                                        service_id: 1,
                                        request: false,
                                        destination: source,
                                        source: 10,
                                    },
                                    0,
                                    false,
                                    tail.transfer_id,
                                    GET_NODE_INFO_SIGNATURE,
                                    &info().encode(false),
                                );
                                for r in resp {
                                    ap.send(h, &frame_to_mavlink(&r, 255, 190)).unwrap();
                                }
                            }
                        }
                    }
                }
            }
            if mon.nodes().first().is_some_and(|n| n.name.is_some()) {
                break;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        assert!(saw_forward);
        let nodes = mon.nodes();
        assert_eq!(nodes.len(), 1);
        assert_eq!(nodes[0].node_id, 10);
        assert_eq!(nodes[0].status.uptime_sec, 42);
        assert_eq!(nodes[0].name.as_deref(), Some("com.cubepilot.here3"));
        assert_eq!(mon.table().lock().nodes.len(), 1);
        mon.stop();
        // the disable command is sent on stop
        let mut saw_disable = false;
        while let Ok(f) = ap_rx.try_recv() {
            if let MavMessage::COMMAND_LONG(c) = &f.msg {
                if c.command == MavCmd::MAV_CMD_CAN_FORWARD && c.param1 == 0.0 {
                    saw_disable = true;
                }
            }
        }
        assert!(saw_disable);
    }
}
