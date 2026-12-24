//! DroneCAN service calls over the MAVLink CAN tunnel: parameter get/set/list/save/erase and node firmware
//! update (BeginFirmwareUpdate, then serving the node's `file.Read` requests).
//!
//! [`ServiceClient`] methods block until a response or timeout — call them from a worker thread.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, RecvTimeoutError};
use mp_mavlink::{Frame, MavHeader, MavTransport};

use super::CanError;
use super::file::{
    BEGIN_FIRMWARE_UPDATE_ID, BEGIN_FIRMWARE_UPDATE_SIGNATURE, BeginFirmwareUpdateRequest,
    BeginFirmwareUpdateResponse, FILE_READ_ID, FILE_READ_SIGNATURE, FileServer, READ_CHUNK,
    ReadRequest,
};
use super::frame::{CanId, can_forward_cmd, frame_from_mavlink, frame_to_mavlink};
use super::messages::signature_for;
use super::monitor::MonitorConfig;
use super::param::{
    EXECUTE_OPCODE_ID, EXECUTE_OPCODE_SIGNATURE, ExecuteOpcodeRequest, ExecuteOpcodeResponse,
    GET_SET_ID, GET_SET_SIGNATURE, GetSetRequest, GetSetResponse, Opcode,
};
use super::transfer::{Reassembler, Transfer, encode_transfer};

const PRIORITY: u8 = 30;

fn send_transfer(
    transport: &dyn MavTransport,
    header: MavHeader,
    cfg: &MonitorConfig,
    id: CanId,
    tid: u8,
    sig: u64,
    payload: &[u8],
) -> Result<(), CanError> {
    for f in encode_transfer(id, cfg.bus, cfg.fd, tid, sig, payload) {
        transport
            .send(
                header,
                &frame_to_mavlink(&f, cfg.target_system, cfg.target_component),
            )
            .map_err(|e| CanError::Link(e.to_string()))?;
    }
    Ok(())
}

fn next_transfer(
    rx: &Receiver<Frame>,
    reasm: &mut Reassembler,
    cfg: &MonitorConfig,
    deadline: Instant,
) -> Result<Option<Transfer>, CanError> {
    let wait = deadline
        .saturating_duration_since(Instant::now())
        .min(Duration::from_millis(50));
    match rx.recv_timeout(wait) {
        Ok(f) => {
            if !cfg.accepts(&f) {
                return Ok(None);
            }
            let Some(cf) = frame_from_mavlink(&f.msg) else {
                return Ok(None);
            };
            if cf.bus != cfg.bus {
                return Ok(None);
            }
            Ok(reasm.push(&cf, f.rx_time, &signature_for))
        }
        Err(RecvTimeoutError::Timeout) => Ok(None),
        Err(RecvTimeoutError::Disconnected) => Err(CanError::Link("link closed".into())),
    }
}

/// Blocking request/response client.
pub struct ServiceClient {
    transport: Arc<dyn MavTransport>,
    header: MavHeader,
    cfg: MonitorConfig,
    rx: Receiver<Frame>,
    reasm: Reassembler,
    tid: u8,
    last_forward: Option<Instant>,
    cancelled: Arc<AtomicBool>,
}

impl ServiceClient {
    pub fn new(transport: Arc<dyn MavTransport>, header: MavHeader, cfg: MonitorConfig) -> Self {
        let rx = transport.subscribe();
        Self {
            transport,
            header,
            cfg,
            rx,
            reasm: Reassembler::new(),
            tid: 0,
            last_forward: None,
            cancelled: Arc::default(),
        }
    }

    /// Signal this client to stop, including between requests in a parameter list.
    pub fn cancellation_flag(&self) -> Arc<AtomicBool> {
        self.cancelled.clone()
    }

    /// Send MAV_CMD_CAN_FORWARD if it has not been refreshed recently.
    pub fn keep_forwarding(&mut self) -> Result<(), CanError> {
        if self
            .last_forward
            .is_none_or(|t| t.elapsed() >= self.cfg.forward_refresh)
        {
            self.transport
                .send(
                    self.header,
                    &can_forward_cmd(
                        self.cfg.target_system,
                        self.cfg.target_component,
                        Some(self.cfg.bus),
                    ),
                )
                .map_err(|e| CanError::Link(e.to_string()))?;
            self.last_forward = Some(Instant::now());
        }
        Ok(())
    }

    /// Generic service call; returns the response payload.
    pub fn call(
        &mut self,
        node: u8,
        service_id: u8,
        signature: u64,
        payload: &[u8],
        timeout: Duration,
    ) -> Result<Transfer, CanError> {
        if self.cancelled.load(Ordering::Relaxed) {
            return Err(CanError::Cancelled);
        }
        self.keep_forwarding()?;
        let tid = self.tid;
        self.tid = (self.tid + 1) & 0x1f;
        let id = CanId::Service {
            priority: PRIORITY,
            service_id,
            request: true,
            destination: node,
            source: self.cfg.local_node_id,
        };
        send_transfer(
            self.transport.as_ref(),
            self.header,
            &self.cfg,
            id,
            tid,
            signature,
            payload,
        )?;
        let deadline = Instant::now() + timeout;
        while Instant::now() < deadline {
            if self.cancelled.load(Ordering::Relaxed) {
                return Err(CanError::Cancelled);
            }
            if let Some(t) = next_transfer(&self.rx, &mut self.reasm, &self.cfg, deadline)? {
                if let CanId::Service {
                    service_id: s,
                    request: false,
                    destination,
                    source,
                    ..
                } = t.id
                {
                    if s == service_id
                        && source == node
                        && destination == self.cfg.local_node_id
                        && t.transfer_id == tid
                    {
                        return Ok(t);
                    }
                }
            }
        }
        Err(CanError::Timeout(node))
    }

    /// `param.GetSet`.
    pub fn param_get_set(
        &mut self,
        node: u8,
        req: &GetSetRequest,
        timeout: Duration,
    ) -> Result<GetSetResponse, CanError> {
        let t = self.call(
            node,
            GET_SET_ID,
            GET_SET_SIGNATURE,
            &req.encode(self.cfg.fd),
            timeout,
        )?;
        GetSetResponse::decode(&t.payload, t.fd)
    }

    /// Read every parameter by index until the node returns an empty name (max 1024).
    pub fn param_list(
        &mut self,
        node: u8,
        timeout: Duration,
    ) -> Result<Vec<GetSetResponse>, CanError> {
        let mut out = Vec::new();
        for i in 0..1024u16 {
            let r = self.param_get_set(node, &GetSetRequest::get_index(i), timeout)?;
            if r.name.is_empty() {
                break;
            }
            out.push(r);
        }
        Ok(out)
    }

    fn opcode(&mut self, node: u8, opcode: Opcode, timeout: Duration) -> Result<(), CanError> {
        let req = ExecuteOpcodeRequest {
            opcode,
            argument: 0,
        };
        let t = self.call(
            node,
            EXECUTE_OPCODE_ID,
            EXECUTE_OPCODE_SIGNATURE,
            &req.encode(),
            timeout,
        )?;
        let r = ExecuteOpcodeResponse::decode(&t.payload)?;
        if r.ok {
            Ok(())
        } else {
            Err(CanError::Rejected(format!("{opcode:?}")))
        }
    }

    /// `ExecuteOpcode SAVE`.
    pub fn param_save(&mut self, node: u8, timeout: Duration) -> Result<(), CanError> {
        self.opcode(node, Opcode::Save, timeout)
    }

    /// `ExecuteOpcode ERASE`.
    pub fn param_erase(&mut self, node: u8, timeout: Duration) -> Result<(), CanError> {
        self.opcode(node, Opcode::Erase, timeout)
    }
}

/// Progress of a node firmware update.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FirmwareUpdateEvent {
    /// BeginFirmwareUpdate accepted (or the node started reading).
    Accepted,
    /// Bytes served so far / total.
    Progress {
        offset: u64,
        size: u64,
    },
    Finished(Result<(), CanError>),
}

/// Handle to a background node update.
pub struct FirmwareUpdateJob {
    pub events: Receiver<FirmwareUpdateEvent>,
    cancel: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
}

impl FirmwareUpdateJob {
    pub fn cancel(&self) {
        self.cancel.store(true, Ordering::Relaxed);
    }
    pub fn join(mut self) {
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

/// Update `node`: send BeginFirmwareUpdate (retried every second) naming `remote_path`, then serve the node's
/// Read requests from `image` until a short chunk (EOF) has been served. Fails after `idle_timeout` without
/// activity. The last event is always `Finished`.
pub fn spawn_firmware_update(
    transport: Arc<dyn MavTransport>,
    header: MavHeader,
    cfg: MonitorConfig,
    node: u8,
    image: Vec<u8>,
    remote_path: &str,
    idle_timeout: Duration,
) -> FirmwareUpdateJob {
    let (tx, events) = crossbeam_channel::unbounded();
    let cancel = Arc::new(AtomicBool::new(false));
    let c2 = cancel.clone();
    let path = remote_path.to_string();
    let rx = transport.subscribe();
    let handle = std::thread::Builder::new()
        .name("mp-hw-can-fwupdate".into())
        .spawn(move || {
            let size = image.len() as u64;
            let mut server = FileServer::new();
            server.serve(&path, image);
            let r = (|| -> Result<(), CanError> {
                let mut reasm = Reassembler::new();
                let mut tid = 0u8;
                let mut accepted = false;
                let mut last_begin: Option<Instant> = None;
                let mut last_forward: Option<Instant> = None;
                let mut last_activity = Instant::now();
                loop {
                    if c2.load(Ordering::Relaxed) {
                        return Err(CanError::Cancelled);
                    }
                    if last_activity.elapsed() > idle_timeout {
                        return Err(CanError::Timeout(node));
                    }
                    if last_forward.is_none_or(|t| t.elapsed() >= cfg.forward_refresh) {
                        transport
                            .send(
                                header,
                                &can_forward_cmd(
                                    cfg.target_system,
                                    cfg.target_component,
                                    Some(cfg.bus),
                                ),
                            )
                            .map_err(|e| CanError::Link(e.to_string()))?;
                        last_forward = Some(Instant::now());
                    }
                    if !accepted && last_begin.is_none_or(|t| t.elapsed() >= Duration::from_secs(1))
                    {
                        let req = BeginFirmwareUpdateRequest {
                            source_node_id: cfg.local_node_id,
                            image_file_remote_path: path.clone(),
                        };
                        let id = CanId::Service {
                            priority: PRIORITY,
                            service_id: BEGIN_FIRMWARE_UPDATE_ID,
                            request: true,
                            destination: node,
                            source: cfg.local_node_id,
                        };
                        send_transfer(
                            transport.as_ref(),
                            header,
                            &cfg,
                            id,
                            tid,
                            BEGIN_FIRMWARE_UPDATE_SIGNATURE,
                            &req.encode(cfg.fd),
                        )?;
                        tid = (tid + 1) & 0x1f;
                        last_begin = Some(Instant::now());
                    }
                    let Some(t) = next_transfer(
                        &rx,
                        &mut reasm,
                        &cfg,
                        Instant::now() + Duration::from_millis(50),
                    )?
                    else {
                        continue;
                    };
                    let CanId::Service {
                        service_id,
                        request,
                        destination,
                        source,
                        priority,
                    } = t.id
                    else {
                        continue;
                    };
                    if source != node || destination != cfg.local_node_id {
                        continue;
                    }
                    match (service_id, request) {
                        (BEGIN_FIRMWARE_UPDATE_ID, false) => {
                            let resp = BeginFirmwareUpdateResponse::decode(&t.payload, t.fd)?;
                            if !resp.accepted() {
                                return Err(CanError::Rejected(format!(
                                    "BeginFirmwareUpdate error {} {}",
                                    resp.error, resp.message
                                )));
                            }
                            if !accepted {
                                accepted = true;
                                let _ = tx.send(FirmwareUpdateEvent::Accepted);
                            }
                            last_activity = Instant::now();
                        }
                        (FILE_READ_ID, true) => {
                            if !accepted {
                                accepted = true;
                                let _ = tx.send(FirmwareUpdateEvent::Accepted);
                            }
                            last_activity = Instant::now();
                            let req = ReadRequest::decode(&t.payload, t.fd)?;
                            let resp = server.read(&req);
                            let id = CanId::Service {
                                priority,
                                service_id: FILE_READ_ID,
                                request: false,
                                destination: source,
                                source: cfg.local_node_id,
                            };
                            send_transfer(
                                transport.as_ref(),
                                header,
                                &cfg,
                                id,
                                t.transfer_id,
                                FILE_READ_SIGNATURE,
                                &resp.encode(cfg.fd),
                            )?;
                            let offset = (req.offset + resp.data.len() as u64).min(size);
                            let _ = tx.send(FirmwareUpdateEvent::Progress { offset, size });
                            if resp.error == 0 && resp.data.len() < READ_CHUNK {
                                return Ok(());
                            }
                        }
                        _ => {}
                    }
                }
            })();
            let _ = tx.send(FirmwareUpdateEvent::Finished(r));
        })
        .ok();
    FirmwareUpdateJob {
        events,
        cancel,
        handle,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dronecan::file::ReadResponse;
    use crate::dronecan::param::{NumericValue, ParamValue};
    use mavlink::dialects::ardupilotmega::MavMessage;
    use mp_mavlink::MemoryLink;

    /// Fake CAN node 10 behind an autopilot. `handler` maps (service_id, payload, fd) -> response payload.
    fn fake_node(
        ap: MemoryLink,
        stop: Arc<AtomicBool>,
        handler: impl Fn(u8, &[u8]) -> Option<Vec<u8>> + Send + 'static,
    ) -> JoinHandle<()> {
        let rx = ap.subscribe();
        std::thread::spawn(move || {
            let mut reasm = Reassembler::new();
            let h = MavHeader {
                system_id: 1,
                component_id: 1,
                sequence: 0,
            };
            while !stop.load(Ordering::Relaxed) {
                let Ok(f) = rx.recv_timeout(Duration::from_millis(20)) else {
                    continue;
                };
                let Some(cf) = frame_from_mavlink(&f.msg) else {
                    continue;
                };
                let Some(t) = reasm.push(&cf, f.rx_time, &signature_for) else {
                    continue;
                };
                if let CanId::Service {
                    service_id,
                    request: true,
                    destination: 10,
                    source,
                    ..
                } = t.id
                {
                    if let Some(resp) = handler(service_id, &t.payload) {
                        let id = CanId::Service {
                            priority: 30,
                            service_id,
                            request: false,
                            destination: source,
                            source: 10,
                        };
                        let sig = signature_for(&id).unwrap_or(0);
                        for fr in encode_transfer(id, 0, false, t.transfer_id, sig, &resp) {
                            let _ = ap.send(h, &frame_to_mavlink(&fr, 255, 190));
                        }
                    }
                }
            }
        })
    }

    fn params() -> Vec<(&'static str, i64)> {
        vec![("CAN_NODE", 10), ("GPS_TYPE", 1)]
    }

    #[test]
    fn replies_must_match_the_selected_autopilot_and_bus() {
        let (gcs, ap) = mp_mavlink::memory_pair();
        let rx = gcs.subscribe();
        let cfg = MonitorConfig::default();
        let mut reasm = Reassembler::new();
        let id = CanId::Service {
            priority: 30,
            service_id: GET_SET_ID,
            request: false,
            destination: cfg.local_node_id,
            source: 10,
        };
        for (system_id, component_id, bus, expected) in [
            (2, 1, 0, false),
            (1, 2, 0, false),
            (1, 1, 1, false),
            (1, 1, 0, true),
        ] {
            let header = MavHeader {
                system_id,
                component_id,
                sequence: 0,
            };
            let frames = encode_transfer(id, bus, false, 0, GET_SET_SIGNATURE, &[1]);
            assert_eq!(frames.len(), 1);
            ap.send(header, &frame_to_mavlink(&frames[0], 255, 190))
                .unwrap();
            let received = next_transfer(
                &rx,
                &mut reasm,
                &cfg,
                Instant::now() + Duration::from_secs(1),
            )
            .unwrap();
            assert_eq!(received.is_some(), expected);
        }
        let mut client = ServiceClient::new(Arc::new(gcs), crate::GCS_HEADER, cfg);
        let sent = ap.subscribe();
        client.cancellation_flag().store(true, Ordering::Relaxed);
        assert_eq!(
            client.param_list(10, Duration::from_secs(1)),
            Err(CanError::Cancelled)
        );
        assert!(sent.is_empty());
    }

    #[test]
    fn param_get_set_list_save_erase() {
        let (gcs, ap) = mp_mavlink::memory_pair();
        let stop = Arc::new(AtomicBool::new(false));
        let store = Arc::new(parking_lot::Mutex::new(params()));
        let s2 = store.clone();
        let node = fake_node(ap, stop.clone(), move |svc, p| match svc {
            GET_SET_ID => {
                let req = GetSetRequest::decode(p, false).ok()?;
                let mut st = s2.lock();
                let idx = if req.name.is_empty() {
                    Some(req.index as usize)
                } else {
                    st.iter().position(|x| x.0 == req.name)
                };
                let resp = match idx.and_then(|i| st.get_mut(i)) {
                    Some(entry) => {
                        if let ParamValue::Integer(v) = req.value {
                            entry.1 = v;
                        }
                        GetSetResponse {
                            value: ParamValue::Integer(entry.1),
                            default_value: ParamValue::Integer(0),
                            max_value: NumericValue::Integer(127),
                            min_value: NumericValue::Integer(0),
                            name: entry.0.to_string(),
                        }
                    }
                    None => GetSetResponse::default(),
                };
                Some(resp.encode(false))
            }
            EXECUTE_OPCODE_ID => {
                let req = ExecuteOpcodeRequest::decode(p).ok()?;
                Some(
                    ExecuteOpcodeResponse {
                        argument: 0,
                        ok: req.opcode == Opcode::Save,
                    }
                    .encode(),
                )
            }
            _ => None,
        });
        let mut c = ServiceClient::new(Arc::new(gcs), crate::GCS_HEADER, MonitorConfig::default());
        let t = Duration::from_secs(2);
        let list = c.param_list(10, t).unwrap();
        assert_eq!(list.len(), 2);
        assert_eq!(list[1].name, "GPS_TYPE");
        let r = c
            .param_get_set(
                10,
                &GetSetRequest::set("GPS_TYPE", ParamValue::Integer(9)),
                t,
            )
            .unwrap();
        assert_eq!(r.value, ParamValue::Integer(9));
        assert_eq!(store.lock()[1].1, 9);
        c.param_save(10, t).unwrap();
        assert_eq!(
            c.param_erase(10, t),
            Err(CanError::Rejected("Erase".into()))
        );
        assert_eq!(
            c.param_get_set(11, &GetSetRequest::get_index(0), Duration::from_millis(100)),
            Err(CanError::Timeout(11))
        );
        stop.store(true, Ordering::Relaxed);
        let _ = node.join();
    }

    #[test]
    fn firmware_update_serves_whole_image() {
        let (gcs, ap) = mp_mavlink::memory_pair();
        let image: Vec<u8> = (0..1000u32).map(|i| (i * 7) as u8).collect();
        let received = Arc::new(parking_lot::Mutex::new(Vec::<u8>::new()));
        // The fake node accepts BeginFirmwareUpdate, then acts as a client reading the file.
        let ap_rx = ap.subscribe();
        let r2 = received.clone();
        let node = std::thread::spawn(move || {
            let h = MavHeader {
                system_id: 1,
                component_id: 1,
                sequence: 0,
            };
            let mut reasm = Reassembler::new();
            let mut offset = 0u64;
            let mut tid = 0u8;
            let mut path = String::new();
            let deadline = Instant::now() + Duration::from_secs(10);
            let send = |id: CanId, tid: u8, payload: Vec<u8>| {
                let sig = signature_for(&id).unwrap_or(0);
                for fr in encode_transfer(id, 0, false, tid, sig, &payload) {
                    let _ = ap.send(h, &frame_to_mavlink(&fr, 255, 190));
                }
            };
            while Instant::now() < deadline {
                let Ok(f) = ap_rx.recv_timeout(Duration::from_millis(20)) else {
                    continue;
                };
                if matches!(f.msg, MavMessage::COMMAND_LONG(_)) {
                    continue;
                }
                let Some(cf) = frame_from_mavlink(&f.msg) else {
                    continue;
                };
                let Some(t) = reasm.push(&cf, f.rx_time, &signature_for) else {
                    continue;
                };
                match t.id {
                    CanId::Service {
                        service_id: BEGIN_FIRMWARE_UPDATE_ID,
                        request: true,
                        source,
                        ..
                    } if path.is_empty() => {
                        let req = BeginFirmwareUpdateRequest::decode(&t.payload, false).unwrap();
                        path = req.image_file_remote_path;
                        let ok = BeginFirmwareUpdateResponse {
                            error: 0,
                            message: String::new(),
                        };
                        send(
                            CanId::Service {
                                priority: 30,
                                service_id: BEGIN_FIRMWARE_UPDATE_ID,
                                request: false,
                                destination: source,
                                source: 10,
                            },
                            t.transfer_id,
                            ok.encode(false),
                        );
                        send(
                            CanId::Service {
                                priority: 30,
                                service_id: FILE_READ_ID,
                                request: true,
                                destination: source,
                                source: 10,
                            },
                            tid,
                            ReadRequest {
                                offset,
                                path: path.clone(),
                            }
                            .encode(false),
                        );
                    }
                    CanId::Service {
                        service_id: FILE_READ_ID,
                        request: false,
                        source,
                        ..
                    } => {
                        let resp = ReadResponse::decode(&t.payload, false).unwrap();
                        r2.lock().extend_from_slice(&resp.data);
                        offset += resp.data.len() as u64;
                        if resp.data.len() < READ_CHUNK {
                            return;
                        }
                        tid = (tid + 1) & 0x1f;
                        send(
                            CanId::Service {
                                priority: 30,
                                service_id: FILE_READ_ID,
                                request: true,
                                destination: source,
                                source: 10,
                            },
                            tid,
                            ReadRequest {
                                offset,
                                path: path.clone(),
                            }
                            .encode(false),
                        );
                    }
                    _ => {}
                }
            }
        });
        let job = spawn_firmware_update(
            Arc::new(gcs),
            crate::GCS_HEADER,
            MonitorConfig::default(),
            10,
            image.clone(),
            "fw.bin",
            Duration::from_secs(5),
        );
        let mut accepted = false;
        let mut last_progress = None;
        let result = loop {
            match job.events.recv_timeout(Duration::from_secs(10)).unwrap() {
                FirmwareUpdateEvent::Accepted => accepted = true,
                FirmwareUpdateEvent::Progress { offset, size } => {
                    last_progress = Some((offset, size))
                }
                FirmwareUpdateEvent::Finished(r) => break r,
            }
        };
        assert_eq!(result, Ok(()));
        assert!(accepted);
        assert_eq!(last_progress, Some((1000, 1000)));
        let _ = node.join();
        assert_eq!(*received.lock(), image);
        job.join();
    }

    #[test]
    fn firmware_update_rejected_or_timeout() {
        let (gcs, ap) = mp_mavlink::memory_pair();
        let stop = Arc::new(AtomicBool::new(false));
        let node = fake_node(ap, stop.clone(), |svc, _| {
            (svc == BEGIN_FIRMWARE_UPDATE_ID).then(|| {
                BeginFirmwareUpdateResponse {
                    error: 1,
                    message: "bad mode".into(),
                }
                .encode(false)
            })
        });
        let job = spawn_firmware_update(
            Arc::new(gcs),
            crate::GCS_HEADER,
            MonitorConfig::default(),
            10,
            vec![1; 10],
            "fw.bin",
            Duration::from_secs(5),
        );
        let r = loop {
            if let FirmwareUpdateEvent::Finished(r) =
                job.events.recv_timeout(Duration::from_secs(5)).unwrap()
            {
                break r;
            }
        };
        assert!(matches!(r, Err(CanError::Rejected(_))));
        stop.store(true, Ordering::Relaxed);
        let _ = node.join();
        let (gcs, _ap) = mp_mavlink::memory_pair();
        let job = spawn_firmware_update(
            Arc::new(gcs),
            crate::GCS_HEADER,
            MonitorConfig::default(),
            10,
            vec![1; 10],
            "fw.bin",
            Duration::from_millis(150),
        );
        let r = loop {
            if let FirmwareUpdateEvent::Finished(r) =
                job.events.recv_timeout(Duration::from_secs(5)).unwrap()
            {
                break r;
            }
        };
        assert_eq!(r, Err(CanError::Timeout(10)));
        let (gcs, _ap) = mp_mavlink::memory_pair();
        let job = spawn_firmware_update(
            Arc::new(gcs),
            crate::GCS_HEADER,
            MonitorConfig::default(),
            10,
            vec![1; 10],
            "fw.bin",
            Duration::from_secs(5),
        );
        job.cancel();
        let r = loop {
            if let FirmwareUpdateEvent::Finished(r) =
                job.events.recv_timeout(Duration::from_secs(5)).unwrap()
            {
                break r;
            }
        };
        assert_eq!(r, Err(CanError::Cancelled));
        job.join();
    }
}
