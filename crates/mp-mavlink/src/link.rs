//! [`Link`]: a MAVLink connection over serial, UDP, TCP, tlog playback or an in-memory byte pipe.
//!
//! Every link runs its I/O on worker threads: one writer thread fed by a bounded queue (so `send` never blocks
//! on the device) and one or more reader threads that frame the byte stream with [`Decoder`], enforce the
//! signing policy, update [`LinkStats`], optionally record a tlog and fan frames out to subscribers.
//! `close()` (or drop) stops and joins every thread.

use std::collections::HashMap;
use std::io::{self, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream, UdpSocket};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, Sender};
use mavlink::{MavHeader, MavlinkVersion};
use parking_lot::Mutex;

use crate::framing::{DecodedFrame, Decoder, DecoderStats, Signer, SigningConfig, encode_frame};
use crate::spec::{AUTO_BAUDS, ConnectionSpec};
use crate::stats::{LinkStats, StatsTracker};
use crate::tlog::{TlogReader, TlogWriter};
use crate::{Broadcaster, Frame, LinkError, MavMsg, MavTransport};

const POLL: Duration = Duration::from_millis(50);
static NEXT_LINK_ID: AtomicU32 = AtomicU32::new(100);

/// Allocate a process-unique link id.
pub fn next_link_id() -> u32 {
    NEXT_LINK_ID.fetch_add(1, Ordering::Relaxed)
}

/// Link options.
#[derive(Debug, Clone)]
pub struct LinkConfig {
    /// System id used by [`Link::send`] (Mission Planner uses 255).
    pub gcs_sysid: u8,
    /// Component id used by [`Link::send`] (MAV_COMP_ID_MISSIONPLANNER = 190).
    pub gcs_compid: u8,
    /// Outgoing protocol version (v1 automatically upgraded to v2 where required).
    pub version: MavlinkVersion,
    /// MAVLink 2 signing.
    pub signing: Option<SigningConfig>,
    /// Link id; 0 = allocate automatically.
    pub link_id: u32,
    /// TCP client: reconnect after the connection drops.
    pub tcp_reconnect: bool,
    /// Delay between reconnect attempts.
    pub reconnect_interval: Duration,
    /// TCP connect timeout.
    pub connect_timeout: Duration,
    /// UDP server: forget peers not heard from for this long.
    pub udp_peer_timeout: Duration,
    /// Serial autodetect: how long to listen at each baud for a heartbeat.
    pub autobaud_timeout: Duration,
    /// Outgoing queue depth; `send` fails with `Timeout` when full.
    pub tx_queue: usize,
}

impl Default for LinkConfig {
    fn default() -> Self {
        Self {
            gcs_sysid: 255,
            gcs_compid: 190,
            version: MavlinkVersion::V2,
            signing: None,
            link_id: 0,
            tcp_reconnect: true,
            reconnect_interval: Duration::from_millis(1000),
            connect_timeout: Duration::from_secs(3),
            udp_peer_timeout: Duration::from_secs(30),
            autobaud_timeout: Duration::from_millis(1500),
            tx_queue: 4096,
        }
    }
}

/// Raw bytes of a frame that crossed the link (for recording / forwarding without re-encoding).
#[derive(Debug, Clone)]
pub struct RawPacket {
    pub bytes: Vec<u8>,
    pub time: Instant,
    pub link_id: u32,
    /// true = received from the remote, false = sent by us.
    pub incoming: bool,
}

/// Shared state between the `Link` handle and its worker threads.
pub(crate) struct Shared {
    id: u32,
    cfg: LinkConfig,
    frames: Broadcaster,
    raw_subs: Mutex<Vec<Sender<RawPacket>>>,
    stats: Mutex<StatsTracker>,
    decoder_stats: Mutex<DecoderStats>,
    signer: Mutex<Option<Signer>>,
    seq: Mutex<u8>,
    closed: AtomicBool,
    tlog: Mutex<Option<TlogWriter<io::BufWriter<std::fs::File>>>>,
    tx_dropped: AtomicU64,
}

impl Shared {
    fn new(id: u32, cfg: LinkConfig) -> Self {
        let signer = cfg.signing.clone().map(Signer::new);
        Self {
            id,
            cfg,
            frames: Broadcaster::new(),
            raw_subs: Mutex::new(Vec::new()),
            stats: Mutex::new(StatsTracker::new()),
            decoder_stats: Mutex::new(DecoderStats::default()),
            signer: Mutex::new(signer),
            seq: Mutex::new(0),
            closed: AtomicBool::new(false),
            tlog: Mutex::new(None),
            tx_dropped: AtomicU64::new(0),
        }
    }

    fn is_closed(&self) -> bool {
        self.closed.load(Ordering::SeqCst)
    }

    fn publish_raw(&self, p: RawPacket) {
        let mut subs = self.raw_subs.lock();
        if !subs.is_empty() {
            subs.retain(|s| s.send(p.clone()).is_ok());
        }
    }

    fn record(&self, bytes: &[u8]) {
        let mut t = self.tlog.lock();
        if let Some(w) = t.as_mut() {
            if let Err(e) = w.write_now(bytes) {
                log::warn!(
                    "link {}: tlog write failed, stopping recording: {e}",
                    self.id
                );
                *t = None;
            }
        }
    }

    /// Feed bytes received from the transport through a per-source decoder.
    fn on_bytes(&self, decoder: &mut Decoder, bytes: &[u8]) {
        let now = Instant::now();
        self.stats.lock().on_rx_bytes(now, bytes.len());
        let before = decoder.stats();
        let frames = decoder.push(bytes);
        let after = decoder.stats();
        {
            let mut d = self.decoder_stats.lock();
            d.crc_errors += after.crc_errors - before.crc_errors;
            d.garbage_bytes += after.garbage_bytes - before.garbage_bytes;
            d.unknown_msg_ids += after.unknown_msg_ids - before.unknown_msg_ids;
            d.parse_errors += after.parse_errors - before.parse_errors;
            d.frames += after.frames - before.frames;
        }
        for f in frames {
            self.on_frame(f, now);
        }
    }

    fn on_frame(&self, f: DecodedFrame, now: Instant) {
        if let Some(signer) = self.signer.lock().as_mut() {
            if !signer.verify(&f.raw, f.msg_id, &f.header).accepted() {
                self.stats.lock().on_signature_reject();
                return;
            }
        }
        let is_hb = f.msg_id == 0;
        self.stats.lock().on_rx_packet(
            now,
            f.header.system_id,
            f.header.component_id,
            f.header.sequence,
            is_hb,
        );
        self.record(&f.raw);
        self.publish_raw(RawPacket {
            bytes: f.raw,
            time: now,
            link_id: self.id,
            incoming: true,
        });
        self.frames.publish(Frame {
            header: f.header,
            msg: f.msg,
            link_id: self.id,
            rx_time: now,
        });
    }

    fn next_seq(&self) -> u8 {
        let mut s = self.seq.lock();
        let v = *s;
        *s = s.wrapping_add(1);
        v
    }

    fn encode(&self, mut header: MavHeader, msg: &MavMsg) -> Vec<u8> {
        header.sequence = self.next_seq();
        let mut signer = self.signer.lock();
        encode_frame(header, msg, self.cfg.version, signer.as_mut())
    }
}

/// Byte sink used by the writer thread.
trait Writer: Send {
    fn write(&mut self, bytes: &[u8]) -> io::Result<()>;
}

type SerialSlot = Arc<Mutex<Option<Box<dyn serialport::SerialPort>>>>;

struct SerialWriter(SerialSlot);
impl Writer for SerialWriter {
    fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
        match self.0.lock().as_mut() {
            Some(p) => p.write_all(bytes),
            None => Err(io::Error::new(
                io::ErrorKind::NotConnected,
                "serial port not open yet",
            )),
        }
    }
}

type PeerMap = Arc<Mutex<HashMap<SocketAddr, Instant>>>;

struct UdpServerWriter {
    sock: Arc<UdpSocket>,
    peers: PeerMap,
    timeout: Duration,
}
impl Writer for UdpServerWriter {
    fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
        let now = Instant::now();
        let mut peers = self.peers.lock();
        peers.retain(|_, t| now.saturating_duration_since(*t) < self.timeout);
        if peers.is_empty() {
            return Err(io::Error::new(
                io::ErrorKind::NotConnected,
                "no UDP peer heard yet",
            ));
        }
        let mut last = Ok(());
        for addr in peers.keys() {
            if let Err(e) = self.sock.send_to(bytes, addr) {
                last = Err(e);
            }
        }
        last
    }
}

struct UdpClientWriter {
    sock: Arc<UdpSocket>,
    remote: SocketAddr,
}
impl Writer for UdpClientWriter {
    fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.sock.send_to(bytes, self.remote).map(|_| ())
    }
}

type TcpSlot = Arc<Mutex<Option<TcpStream>>>;
struct TcpClientWriter(TcpSlot);
impl Writer for TcpClientWriter {
    fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
        let mut slot = self.0.lock();
        match slot.as_mut() {
            Some(s) => {
                let r = s.write_all(bytes);
                if r.is_err() {
                    if let Some(s) = slot.take() {
                        let _ = s.shutdown(std::net::Shutdown::Both);
                    }
                }
                r
            }
            None => Err(io::Error::new(
                io::ErrorKind::NotConnected,
                "tcp not connected",
            )),
        }
    }
}

type TcpClients = Arc<Mutex<Vec<(u64, TcpStream)>>>;
struct TcpServerWriter(TcpClients);
impl Writer for TcpServerWriter {
    fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
        let mut clients = self.0.lock();
        if clients.is_empty() {
            return Err(io::Error::new(
                io::ErrorKind::NotConnected,
                "no tcp clients",
            ));
        }
        clients.retain_mut(|(_, s)| s.write_all(bytes).is_ok());
        Ok(())
    }
}

struct NullWriter;
impl Writer for NullWriter {
    fn write(&mut self, _bytes: &[u8]) -> io::Result<()> {
        Ok(())
    }
}

struct ChannelWriter(Sender<Vec<u8>>);
impl Writer for ChannelWriter {
    fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.0
            .send(bytes.to_vec())
            .map_err(|_| io::Error::new(io::ErrorKind::BrokenPipe, "peer gone"))
    }
}

/// Tlog playback position / control shared with the playback thread.
#[derive(Debug)]
struct PlayState {
    speed: f32,
    paused: bool,
    /// Next entry to emit.
    pos: usize,
    /// Set by seek/speed/pause changes so the thread re-bases its clock.
    rebase: bool,
    finished: bool,
}

/// Control handle for tlog playback (cheap to clone).
#[derive(Clone)]
pub struct PlaybackControl {
    state: Arc<Mutex<PlayState>>,
    /// (timestamp µs, raw frame) for every record.
    entries: Arc<Vec<(u64, Vec<u8>)>>,
}

impl PlaybackControl {
    fn new(entries: Vec<(u64, Vec<u8>)>, speed: f32) -> Self {
        Self {
            state: Arc::new(Mutex::new(PlayState {
                speed: sanitize_speed(speed),
                paused: false,
                pos: 0,
                rebase: true,
                finished: false,
            })),
            entries: Arc::new(entries),
        }
    }
    /// Pause playback.
    pub fn pause(&self) {
        let mut s = self.state.lock();
        s.paused = true;
        s.rebase = true;
    }
    /// Resume playback.
    pub fn resume(&self) {
        let mut s = self.state.lock();
        s.paused = false;
        s.rebase = true;
    }
    /// Whether paused.
    pub fn is_paused(&self) -> bool {
        self.state.lock().paused
    }
    /// Set speed multiplier (clamped to 0.01..=1000; non-finite or ≤ 0 → 1).
    pub fn set_speed(&self, speed: f32) {
        let mut s = self.state.lock();
        s.speed = sanitize_speed(speed);
        s.rebase = true;
    }
    /// Current speed multiplier.
    pub fn speed(&self) -> f32 {
        self.state.lock().speed
    }
    /// Jump to record index (clamped).
    pub fn seek_index(&self, index: usize) {
        let mut s = self.state.lock();
        s.pos = index.min(self.entries.len());
        s.finished = s.pos >= self.entries.len();
        s.rebase = true;
    }
    /// Jump to a fraction 0..=1 of the log's duration.
    pub fn seek_fraction(&self, frac: f64) {
        let f = if frac.is_finite() {
            frac.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let (start, end) = self.time_range();
        self.seek_time_us(start + ((end - start) as f64 * f) as u64);
    }
    /// Jump to the first record at or after `unix_us`.
    pub fn seek_time_us(&self, unix_us: u64) {
        let idx = self.entries.partition_point(|(t, _)| *t < unix_us);
        self.seek_index(idx);
    }
    /// (first, last) record timestamps in µs since the epoch; (0, 0) if empty.
    pub fn time_range(&self) -> (u64, u64) {
        match (self.entries.first(), self.entries.last()) {
            (Some(a), Some(b)) => (a.0, b.0.max(a.0)),
            _ => (0, 0),
        }
    }
    /// Total number of records.
    pub fn len(&self) -> usize {
        self.entries.len()
    }
    /// True if the log has no records.
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }
    /// Index of the next record to be played.
    pub fn position(&self) -> usize {
        self.state.lock().pos
    }
    /// Timestamp (µs since epoch) of the next record to be played, or the last one when finished.
    pub fn position_time_us(&self) -> u64 {
        let pos = self.position();
        self.entries
            .get(pos)
            .or(self.entries.last())
            .map(|e| e.0)
            .unwrap_or(0)
    }
    /// Reached the end of the log.
    pub fn is_finished(&self) -> bool {
        self.state.lock().finished
    }
}

fn sanitize_speed(s: f32) -> f32 {
    if s.is_finite() && s > 0.0 {
        s.clamp(0.01, 1000.0)
    } else {
        1.0
    }
}

type PeerCount = Arc<dyn Fn() -> usize + Send + Sync>;

/// A live MAVLink connection. Implements [`MavTransport`].
pub struct Link {
    shared: Arc<Shared>,
    spec: Option<ConnectionSpec>,
    tx: Mutex<Option<Sender<Vec<u8>>>>,
    threads: Mutex<Vec<JoinHandle<()>>>,
    dyn_threads: Arc<Mutex<Vec<JoinHandle<()>>>>,
    playback: Option<PlaybackControl>,
    peer_count: PeerCount,
}

impl std::fmt::Debug for Link {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Link")
            .field("id", &self.shared.id)
            .field("spec", &self.spec)
            .finish()
    }
}

fn spawn(name: &str, f: impl FnOnce() + Send + 'static) -> Result<JoinHandle<()>, LinkError> {
    std::thread::Builder::new()
        .name(name.to_string())
        .spawn(f)
        .map_err(LinkError::Io)
}

fn is_timeout(e: &io::Error) -> bool {
    matches!(
        e.kind(),
        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut | io::ErrorKind::Interrupted
    )
}

struct Parts {
    threads: Vec<JoinHandle<()>>,
    dyn_threads: Arc<Mutex<Vec<JoinHandle<()>>>>,
    playback: Option<PlaybackControl>,
    peer_count: PeerCount,
}

impl Link {
    /// Open a connection. Returns quickly for every transport except a TCP client, which waits up to
    /// `cfg.connect_timeout` for the first connection. Serial autodetect runs on the worker thread.
    /// Call from a background thread if the UI must never wait.
    pub fn open(spec: ConnectionSpec, cfg: LinkConfig) -> Result<Link, LinkError> {
        let id = if cfg.link_id == 0 {
            next_link_id()
        } else {
            cfg.link_id
        };
        let shared = Arc::new(Shared::new(id, cfg.clone()));
        let mut parts = Parts {
            threads: Vec::new(),
            dyn_threads: Arc::default(),
            playback: None,
            peer_count: Arc::new(|| 1),
        };
        let writer = match Self::start_io(&spec, &cfg, &shared, &mut parts) {
            Ok(w) => w,
            Err(e) => {
                shared.closed.store(true, Ordering::SeqCst);
                for t in parts.threads {
                    let _ = t.join();
                }
                return Err(e);
            }
        };
        Self::finish(shared, Some(spec), writer, parts)
    }

    fn start_io(
        spec: &ConnectionSpec,
        cfg: &LinkConfig,
        shared: &Arc<Shared>,
        parts: &mut Parts,
    ) -> Result<Box<dyn Writer>, LinkError> {
        Ok(match spec {
            ConnectionSpec::Serial { port, baud } => {
                let p = open_serial(port, *baud)?;
                let reader = p
                    .try_clone()
                    .map_err(|e| LinkError::Serial(e.to_string()))?;
                let slot: SerialSlot = Arc::new(Mutex::new(Some(p)));
                {
                    let mut st = shared.stats.lock();
                    st.s.baud = Some(*baud);
                    st.set_connected(true);
                }
                let sh = shared.clone();
                parts.threads.push(spawn("mav-serial-rx", move || {
                    serial_reader(sh, reader, Vec::new())
                })?);
                Box::new(SerialWriter(slot))
            }
            ConnectionSpec::SerialAuto { port } => {
                let slot: SerialSlot = Arc::new(Mutex::new(None));
                let (sh, port, sl) = (shared.clone(), port.clone(), slot.clone());
                parts
                    .threads
                    .push(spawn("mav-serial-auto", move || serial_auto(sh, port, sl))?);
                Box::new(SerialWriter(slot))
            }
            ConnectionSpec::UdpServer { bind } => {
                let sock = Arc::new(UdpSocket::bind(bind)?);
                sock.set_read_timeout(Some(POLL))?;
                let peers: PeerMap = Arc::default();
                shared.stats.lock().set_connected(true);
                let (sh, s2, p2) = (shared.clone(), sock.clone(), peers.clone());
                parts
                    .threads
                    .push(spawn("mav-udp-rx", move || udp_reader(sh, s2, Some(p2)))?);
                let p3 = peers.clone();
                parts.peer_count = Arc::new(move || p3.lock().len());
                Box::new(UdpServerWriter {
                    sock,
                    peers,
                    timeout: cfg.udp_peer_timeout,
                })
            }
            ConnectionSpec::UdpClient { remote } => {
                let local = if remote.is_ipv4() {
                    SocketAddr::from(([0, 0, 0, 0], 0))
                } else {
                    SocketAddr::from(([0u16; 8], 0))
                };
                let sock = Arc::new(UdpSocket::bind(local)?);
                sock.set_read_timeout(Some(POLL))?;
                shared.stats.lock().set_connected(true);
                let (sh, s2) = (shared.clone(), sock.clone());
                parts
                    .threads
                    .push(spawn("mav-udpout-rx", move || udp_reader(sh, s2, None))?);
                Box::new(UdpClientWriter {
                    sock,
                    remote: *remote,
                })
            }
            ConnectionSpec::TcpClient { remote } => {
                let stream = TcpStream::connect_timeout(remote, cfg.connect_timeout)?;
                let _ = stream.set_nodelay(true);
                let slot: TcpSlot = Arc::new(Mutex::new(Some(stream.try_clone()?)));
                shared.stats.lock().set_connected(true);
                let (sh, sl, remote) = (shared.clone(), slot.clone(), *remote);
                parts.threads.push(spawn("mav-tcp-rx", move || {
                    tcp_client_reader(sh, stream, sl, remote)
                })?);
                Box::new(TcpClientWriter(slot))
            }
            ConnectionSpec::TcpServer { bind } => {
                let listener = TcpListener::bind(bind)?;
                listener.set_nonblocking(true)?;
                let clients: TcpClients = Arc::default();
                shared.stats.lock().set_connected(true);
                let (sh, cl, dt) = (shared.clone(), clients.clone(), parts.dyn_threads.clone());
                parts.threads.push(spawn("mav-tcp-accept", move || {
                    tcp_acceptor(sh, listener, cl, dt)
                })?);
                let c2 = clients.clone();
                parts.peer_count = Arc::new(move || c2.lock().len());
                Box::new(TcpServerWriter(clients))
            }
            ConnectionSpec::TlogPlayback { path, speed } => {
                let entries = load_tlog_entries(path)?;
                let ctl = PlaybackControl::new(entries, *speed);
                shared.stats.lock().set_connected(true);
                let (sh, c2) = (shared.clone(), ctl.clone());
                parts
                    .threads
                    .push(spawn("mav-tlog-play", move || playback_thread(sh, c2))?);
                parts.playback = Some(ctl);
                Box::new(NullWriter)
            }
        })
    }

    fn finish(
        shared: Arc<Shared>,
        spec: Option<ConnectionSpec>,
        mut writer: Box<dyn Writer>,
        mut parts: Parts,
    ) -> Result<Link, LinkError> {
        let (tx, rx) = crossbeam_channel::bounded::<Vec<u8>>(shared.cfg.tx_queue.max(1));
        let sh = shared.clone();
        let w = spawn("mav-tx", move || {
            loop {
                match rx.recv_timeout(POLL) {
                    Ok(bytes) => match writer.write(&bytes) {
                        Ok(()) => sh.stats.lock().on_tx(Instant::now(), bytes.len()),
                        Err(e) => {
                            sh.tx_dropped.fetch_add(1, Ordering::Relaxed);
                            log::debug!("link {}: write failed: {e}", sh.id);
                        }
                    },
                    Err(crossbeam_channel::RecvTimeoutError::Timeout) => {
                        if sh.is_closed() {
                            break;
                        }
                    }
                    Err(crossbeam_channel::RecvTimeoutError::Disconnected) => break,
                }
            }
        });
        match w {
            Ok(w) => parts.threads.push(w),
            Err(e) => {
                shared.closed.store(true, Ordering::SeqCst);
                for t in parts.threads {
                    let _ = t.join();
                }
                return Err(e);
            }
        }
        Ok(Link {
            shared,
            spec,
            tx: Mutex::new(Some(tx)),
            threads: Mutex::new(parts.threads),
            dyn_threads: parts.dyn_threads,
            playback: parts.playback,
            peer_count: parts.peer_count,
        })
    }

    /// Send `msg` from the configured GCS sysid/compid.
    pub fn send(&self, msg: &MavMsg) -> Result<(), LinkError> {
        let h = MavHeader {
            system_id: u32::from(self.shared.cfg.gcs_sysid),
            component_id: self.shared.cfg.gcs_compid,
            sequence: 0,
        };
        self.send_with_header(h, msg)
    }

    /// Send with an explicit sender sysid/compid; the sequence number is assigned by the link.
    pub fn send_with_header(&self, header: MavHeader, msg: &MavMsg) -> Result<(), LinkError> {
        if self.shared.is_closed() {
            return Err(LinkError::Closed);
        }
        let bytes = self.shared.encode(header, msg);
        self.send_raw(bytes)
    }

    /// Queue already-encoded frame bytes (e.g. when forwarding another link's traffic unchanged).
    pub fn send_raw(&self, bytes: Vec<u8>) -> Result<(), LinkError> {
        if self.shared.is_closed() {
            return Err(LinkError::Closed);
        }
        self.shared.record(&bytes);
        self.shared.publish_raw(RawPacket {
            bytes: bytes.clone(),
            time: Instant::now(),
            link_id: self.shared.id,
            incoming: false,
        });
        let tx = self.tx.lock();
        let Some(tx) = tx.as_ref() else {
            return Err(LinkError::Closed);
        };
        match tx.try_send(bytes) {
            Ok(()) => Ok(()),
            Err(crossbeam_channel::TrySendError::Full(_)) => {
                self.shared.tx_dropped.fetch_add(1, Ordering::Relaxed);
                Err(LinkError::Timeout)
            }
            Err(crossbeam_channel::TrySendError::Disconnected(_)) => Err(LinkError::Closed),
        }
    }

    /// Receiver of every decoded frame arriving after this call.
    pub fn subscribe(&self) -> Receiver<Frame> {
        self.shared.frames.subscribe()
    }

    /// Receiver of raw frame bytes in both directions (incoming and outgoing).
    pub fn subscribe_raw(&self) -> Receiver<RawPacket> {
        let (tx, rx) = crossbeam_channel::unbounded();
        self.shared.raw_subs.lock().push(tx);
        rx
    }

    /// Statistics snapshot.
    pub fn stats(&self) -> LinkStats {
        let mut s = self.shared.stats.lock().snapshot(Instant::now());
        let d = *self.shared.decoder_stats.lock();
        s.crc_errors = d.crc_errors;
        s.garbage_bytes = d.garbage_bytes;
        s.unknown_msg_ids = d.unknown_msg_ids;
        s.parse_errors = d.parse_errors;
        s.peers = (self.peer_count)();
        s
    }

    /// Outgoing frames dropped (queue full or transport write failure).
    pub fn tx_dropped(&self) -> u64 {
        self.shared.tx_dropped.load(Ordering::Relaxed)
    }

    /// This link's id.
    pub fn id(&self) -> u32 {
        self.shared.id
    }

    /// The spec this link was opened with (None for in-memory pairs).
    pub fn spec(&self) -> Option<&ConnectionSpec> {
        self.spec.as_ref()
    }

    /// Configuration in use.
    pub fn config(&self) -> &LinkConfig {
        &self.shared.cfg
    }

    /// Enable, change or disable MAVLink 2 signing at runtime.
    pub fn set_signing(&self, cfg: Option<SigningConfig>) {
        *self.shared.signer.lock() = cfg.map(Signer::new);
    }

    /// Current signing configuration.
    pub fn signing(&self) -> Option<SigningConfig> {
        self.shared
            .signer
            .lock()
            .as_ref()
            .map(|s| s.config().clone())
    }

    /// Start recording every frame in both directions to a Mission Planner tlog.
    pub fn start_tlog(&self, path: impl AsRef<Path>) -> Result<(), LinkError> {
        let w = TlogWriter::create(path)?;
        *self.shared.tlog.lock() = Some(w);
        Ok(())
    }

    /// Stop recording (flushes the file). Returns the number of records written, None if not recording.
    pub fn stop_tlog(&self) -> Option<u64> {
        let w = self.shared.tlog.lock().take()?;
        let n = w.records();
        let _ = w.into_inner();
        Some(n)
    }

    /// Whether a tlog is being recorded.
    pub fn is_recording(&self) -> bool {
        self.shared.tlog.lock().is_some()
    }

    /// Playback controls when this link replays a tlog.
    pub fn playback(&self) -> Option<&PlaybackControl> {
        self.playback.as_ref()
    }

    /// Whether `close` has been called.
    pub fn is_closed(&self) -> bool {
        self.shared.is_closed()
    }

    fn shutdown(&self) {
        self.shared.closed.store(true, Ordering::SeqCst);
        self.tx.lock().take();
        let mut threads: Vec<JoinHandle<()>> = self.threads.lock().drain(..).collect();
        let me = std::thread::current().id();
        for t in threads.drain(..) {
            if t.thread().id() != me {
                let _ = t.join();
            }
        }
        // the acceptor has exited now, so no more client threads can appear
        for t in self.dyn_threads.lock().drain(..) {
            let _ = t.join();
        }
        if let Some(w) = self.shared.tlog.lock().take() {
            let _ = w.into_inner();
        }
        self.shared.stats.lock().set_connected(false);
    }

    /// Stop all worker threads and release the transport.
    pub fn close(self) {
        self.shutdown();
    }
}

impl Drop for Link {
    fn drop(&mut self) {
        self.shutdown();
    }
}

impl MavTransport for Link {
    fn send(&self, header: MavHeader, msg: &MavMsg) -> Result<(), LinkError> {
        self.send_with_header(header, msg)
    }
    fn subscribe(&self) -> Receiver<Frame> {
        Link::subscribe(self)
    }
    fn link_id(&self) -> u32 {
        self.shared.id
    }
}

/// Two `Link`s connected by an in-memory byte pipe: exercises the full framing/signing/stats stack
/// without sockets. Useful to wire the GCS to the built-in simulator.
pub fn link_pair(cfg_a: LinkConfig, cfg_b: LinkConfig) -> Result<(Link, Link), LinkError> {
    let (a_tx, b_rx) = crossbeam_channel::unbounded::<Vec<u8>>();
    let (b_tx, a_rx) = crossbeam_channel::unbounded::<Vec<u8>>();
    let a = channel_link(cfg_a, a_tx, a_rx)?;
    let b = channel_link(cfg_b, b_tx, b_rx)?;
    Ok((a, b))
}

fn channel_link(
    cfg: LinkConfig,
    tx: Sender<Vec<u8>>,
    rx: Receiver<Vec<u8>>,
) -> Result<Link, LinkError> {
    let id = if cfg.link_id == 0 {
        next_link_id()
    } else {
        cfg.link_id
    };
    let shared = Arc::new(Shared::new(id, cfg));
    shared.stats.lock().set_connected(true);
    let sh = shared.clone();
    let t = spawn("mav-mem-rx", move || {
        let mut dec = Decoder::new();
        while !sh.is_closed() {
            match rx.recv_timeout(POLL) {
                Ok(b) => sh.on_bytes(&mut dec, &b),
                Err(crossbeam_channel::RecvTimeoutError::Timeout) => {}
                Err(crossbeam_channel::RecvTimeoutError::Disconnected) => break,
            }
        }
    })?;
    let parts = Parts {
        threads: vec![t],
        dyn_threads: Arc::default(),
        playback: None,
        peer_count: Arc::new(|| 1),
    };
    Link::finish(shared, None, Box::new(ChannelWriter(tx)), parts)
}

fn open_serial(port: &str, baud: u32) -> Result<Box<dyn serialport::SerialPort>, LinkError> {
    serialport::new(port, baud)
        .timeout(POLL)
        .open()
        .map_err(|e| LinkError::Serial(format!("{port}: {e}")))
}

fn serial_reader(sh: Arc<Shared>, mut port: Box<dyn serialport::SerialPort>, initial: Vec<u8>) {
    let mut dec = Decoder::new();
    if !initial.is_empty() {
        sh.on_bytes(&mut dec, &initial);
    }
    let mut buf = [0u8; 4096];
    while !sh.is_closed() {
        match port.read(&mut buf) {
            Ok(0) => std::thread::sleep(Duration::from_millis(5)),
            Ok(n) => sh.on_bytes(&mut dec, buf.get(..n).unwrap_or(&[])),
            Err(e) if is_timeout(&e) => {}
            Err(e) => {
                log::warn!("link {}: serial read error: {e}", sh.id);
                sh.stats.lock().set_connected(false);
                break;
            }
        }
    }
}

/// Listen on `port` at each baud in `bauds` until a valid HEARTBEAT arrives; returns the baud and the bytes
/// read at that baud (so the caller can decode them). Blocks up to `per_baud × bauds.len()` — call it from a
/// worker thread.
pub fn detect_baud(
    port: &str,
    bauds: &[u32],
    per_baud: Duration,
) -> Result<(u32, Vec<u8>), LinkError> {
    detect_baud_until(port, bauds, per_baud, &AtomicBool::new(false))
}

fn detect_baud_until(
    port: &str,
    bauds: &[u32],
    per_baud: Duration,
    cancel: &AtomicBool,
) -> Result<(u32, Vec<u8>), LinkError> {
    let mut last_err = LinkError::Timeout;
    for &baud in bauds {
        if cancel.load(Ordering::SeqCst) {
            return Err(LinkError::Closed);
        }
        let mut p = match open_serial(port, baud) {
            Ok(p) => p,
            Err(e) => {
                last_err = e;
                continue;
            }
        };
        let _ = p.clear(serialport::ClearBuffer::Input);
        let deadline = Instant::now() + per_baud;
        let mut dec = Decoder::new();
        let mut seen = Vec::new();
        let mut buf = [0u8; 1024];
        while Instant::now() < deadline && !cancel.load(Ordering::SeqCst) {
            match p.read(&mut buf) {
                Ok(n) if n > 0 => {
                    let chunk = buf.get(..n).unwrap_or(&[]);
                    seen.extend_from_slice(chunk);
                    if dec.push(chunk).iter().any(|f| f.msg_id == 0) {
                        return Ok((baud, seen));
                    }
                }
                Ok(_) => {}
                Err(e) if is_timeout(&e) => {}
                Err(e) => {
                    last_err = LinkError::Serial(e.to_string());
                    break;
                }
            }
        }
    }
    Err(last_err)
}

fn serial_auto(sh: Arc<Shared>, port: String, slot: SerialSlot) {
    while !sh.is_closed() {
        match detect_baud_until(&port, &AUTO_BAUDS, sh.cfg.autobaud_timeout, &sh.closed) {
            Ok((baud, initial)) => match open_serial(&port, baud) {
                Ok(p) => {
                    let Ok(writer) = p.try_clone() else { continue };
                    *slot.lock() = Some(writer);
                    {
                        let mut st = sh.stats.lock();
                        st.s.baud = Some(baud);
                        st.set_connected(true);
                    }
                    log::info!("link {}: {port} autodetected at {baud} baud", sh.id);
                    serial_reader(sh.clone(), p, initial);
                    slot.lock().take();
                    if !sh.is_closed() {
                        sh.stats.lock().on_reconnect();
                    }
                }
                Err(e) => log::debug!("link {}: reopen failed: {e}", sh.id),
            },
            Err(e) => log::debug!("link {}: no heartbeat on {port}: {e}", sh.id),
        }
        sleep_unless_closed(&sh, sh.cfg.reconnect_interval);
    }
}

fn sleep_unless_closed(sh: &Shared, d: Duration) {
    let end = Instant::now() + d;
    while !sh.is_closed() && Instant::now() < end {
        std::thread::sleep(POLL.min(end.saturating_duration_since(Instant::now())));
    }
}

fn udp_reader(sh: Arc<Shared>, sock: Arc<UdpSocket>, peers: Option<PeerMap>) {
    let mut decoders: HashMap<SocketAddr, Decoder> = HashMap::new();
    let mut buf = vec![0u8; 65536];
    while !sh.is_closed() {
        match sock.recv_from(&mut buf) {
            Ok((n, from)) => {
                if let Some(p) = &peers {
                    p.lock().insert(from, Instant::now());
                }
                if decoders.len() > 256 && !decoders.contains_key(&from) {
                    decoders.clear();
                }
                let dec = decoders.entry(from).or_default();
                sh.on_bytes(dec, buf.get(..n).unwrap_or(&[]));
            }
            Err(e) if is_timeout(&e) => {}
            // Windows reports ICMP port-unreachable from a previous send_to as ConnectionReset.
            Err(e) if e.kind() == io::ErrorKind::ConnectionReset => {}
            Err(e) => {
                log::warn!("link {}: udp recv error: {e}", sh.id);
                std::thread::sleep(POLL);
            }
        }
    }
}

fn tcp_read_loop(sh: &Shared, stream: &mut TcpStream, dec: &mut Decoder) {
    let _ = stream.set_read_timeout(Some(POLL));
    let mut buf = [0u8; 8192];
    while !sh.is_closed() {
        match stream.read(&mut buf) {
            Ok(0) => break,
            Ok(n) => sh.on_bytes(dec, buf.get(..n).unwrap_or(&[])),
            Err(e) if is_timeout(&e) => {}
            Err(_) => break,
        }
    }
}

fn tcp_client_reader(sh: Arc<Shared>, mut stream: TcpStream, slot: TcpSlot, remote: SocketAddr) {
    let mut dec = Decoder::new();
    loop {
        tcp_read_loop(&sh, &mut stream, &mut dec);
        if let Some(s) = slot.lock().take() {
            let _ = s.shutdown(std::net::Shutdown::Both);
        }
        sh.stats.lock().set_connected(false);
        if sh.is_closed() || !sh.cfg.tcp_reconnect {
            return;
        }
        dec.reset();
        loop {
            sleep_unless_closed(&sh, sh.cfg.reconnect_interval);
            if sh.is_closed() {
                return;
            }
            match TcpStream::connect_timeout(&remote, sh.cfg.connect_timeout) {
                Ok(s) => {
                    let _ = s.set_nodelay(true);
                    if let Ok(w) = s.try_clone() {
                        *slot.lock() = Some(w);
                        let mut st = sh.stats.lock();
                        st.set_connected(true);
                        st.on_reconnect();
                        drop(st);
                        log::info!("link {}: reconnected to {remote}", sh.id);
                        stream = s;
                        break;
                    }
                }
                Err(e) => log::debug!("link {}: reconnect to {remote} failed: {e}", sh.id),
            }
        }
    }
}

fn tcp_acceptor(
    sh: Arc<Shared>,
    listener: TcpListener,
    clients: TcpClients,
    threads: Arc<Mutex<Vec<JoinHandle<()>>>>,
) {
    let mut next_id = 0u64;
    while !sh.is_closed() {
        match listener.accept() {
            Ok((stream, addr)) => {
                let _ = stream.set_nonblocking(false);
                let _ = stream.set_nodelay(true);
                let Ok(w) = stream.try_clone() else { continue };
                next_id += 1;
                let cid = next_id;
                clients.lock().push((cid, w));
                log::info!("link {}: tcp client {addr} connected", sh.id);
                let (sh2, cl2) = (sh.clone(), clients.clone());
                let mut stream = stream;
                let h = std::thread::Builder::new()
                    .name("mav-tcp-client".into())
                    .spawn(move || {
                        let mut dec = Decoder::new();
                        tcp_read_loop(&sh2, &mut stream, &mut dec);
                        cl2.lock().retain(|(id, _)| *id != cid);
                    });
                match h {
                    Ok(h) => {
                        let mut t = threads.lock();
                        t.retain(|h| !h.is_finished());
                        t.push(h);
                    }
                    Err(e) => log::warn!("link {}: cannot spawn client thread: {e}", sh.id),
                }
            }
            Err(e) if is_timeout(&e) => std::thread::sleep(POLL),
            Err(e) => {
                log::warn!("link {}: accept error: {e}", sh.id);
                std::thread::sleep(POLL);
            }
        }
    }
    for (_, s) in clients.lock().drain(..) {
        let _ = s.shutdown(std::net::Shutdown::Both);
    }
}

fn load_tlog_entries(path: &PathBuf) -> Result<Vec<(u64, Vec<u8>)>, LinkError> {
    let mut r = TlogReader::open(path)?;
    let entries: Vec<(u64, Vec<u8>)> = r.by_ref().map(|e| (e.timestamp_us, e.frame.raw)).collect();
    if let Some(e) = r.take_error() {
        return Err(LinkError::Io(e));
    }
    Ok(entries)
}

fn playback_thread(sh: Arc<Shared>, ctl: PlaybackControl) {
    let mut dec = Decoder::new();
    // (wall-clock anchor, log-time anchor µs, speed)
    let mut anchor: Option<(Instant, u64, f32)> = None;
    while !sh.is_closed() {
        let (pos, paused, speed, rebase) = {
            let mut s = ctl.state.lock();
            let r = s.rebase;
            s.rebase = false;
            (s.pos, s.paused, s.speed, r)
        };
        if rebase {
            anchor = None;
            dec.reset();
        }
        if paused {
            std::thread::sleep(Duration::from_millis(20));
            continue;
        }
        let Some((ts, bytes)) = ctl.entries.get(pos) else {
            ctl.state.lock().finished = true;
            std::thread::sleep(Duration::from_millis(20));
            continue;
        };
        let (t0, l0, sp) = *anchor.get_or_insert((Instant::now(), *ts, speed));
        let due = t0 + Duration::from_secs_f64(ts.saturating_sub(l0) as f64 / 1e6 / f64::from(sp));
        let now = Instant::now();
        if due > now {
            std::thread::sleep((due - now).min(Duration::from_millis(20)));
            continue;
        }
        // Deliver while holding the state lock: a pause/seek that returns has then either
        // happened before this check (frame skipped) or after delivery, never in between,
        // so no stale frame can reach subscribers after `pause()`/`seek_*()` returns.
        // `on_bytes` only pushes into channels and never touches the playback state.
        let mut s = ctl.state.lock();
        if s.rebase || s.pos != pos {
            continue; // seek happened while waiting
        }
        s.pos = pos + 1;
        sh.on_bytes(&mut dec, bytes);
        drop(s);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::framing::encode_frame;
    use mavlink::dialects::ardupilotmega::*;

    fn hb() -> MavMsg {
        MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            ..Default::default()
        })
    }
    fn vh() -> MavHeader {
        MavHeader {
            system_id: 1,
            component_id: 1,
            sequence: 0,
        }
    }
    const T: Duration = Duration::from_secs(3);

    fn tmp(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("mpm-link-{}-{name}", std::process::id()));
        let _ = std::fs::create_dir_all(&d);
        d
    }

    #[test]
    fn config_defaults() {
        let c = LinkConfig::default();
        assert_eq!((c.gcs_sysid, c.gcs_compid), (255, 190));
        assert!(next_link_id() >= 100);
    }

    #[test]
    fn memory_link_pair_full_stack() {
        let (a, b) = link_pair(
            LinkConfig::default(),
            LinkConfig {
                gcs_sysid: 1,
                gcs_compid: 1,
                ..Default::default()
            },
        )
        .unwrap();
        let rb = b.subscribe();
        let raw = b.subscribe_raw();
        for _ in 0..3 {
            a.send(&hb()).unwrap();
        }
        let f = rb.recv_timeout(T).unwrap();
        assert_eq!(f.header.system_id, 255);
        assert_eq!(f.link_id, b.id());
        assert_eq!(rb.recv_timeout(T).unwrap().header.sequence, 1);
        assert!(raw.recv_timeout(T).unwrap().incoming);
        let _ = rb.recv_timeout(T).unwrap();
        let st = b.stats();
        assert_eq!(st.rx_packets, 3);
        assert!(st.last_heartbeat.is_some());
        assert_eq!(st.loss_percent, 0.0);
        std::thread::sleep(Duration::from_millis(100));
        assert_eq!(a.stats().tx_packets, 3);
        assert_eq!(a.tx_dropped(), 0);
        assert!(a.spec().is_none());
        assert_eq!(MavTransport::link_id(&a), a.id());
        assert_eq!(a.config().gcs_sysid, 255);
        a.close();
        b.close();
    }

    #[test]
    fn signing_enforced_over_link() {
        let key = SigningConfig::from_passphrase("pw", 0);
        let (a, b) = link_pair(
            LinkConfig {
                signing: Some(key.clone()),
                ..Default::default()
            },
            LinkConfig {
                signing: Some(key.clone()),
                ..Default::default()
            },
        )
        .unwrap();
        let rb = b.subscribe();
        a.send(&hb()).unwrap();
        assert!(rb.recv_timeout(T).is_ok(), "signed frame accepted");
        // unsigned sender is rejected
        a.set_signing(None);
        assert!(a.signing().is_none());
        a.send(&hb()).unwrap();
        assert!(rb.recv_timeout(Duration::from_millis(300)).is_err());
        assert_eq!(b.stats().signature_rejects, 1);
        // wrong key is rejected
        a.set_signing(Some(SigningConfig::from_passphrase("other", 0)));
        a.send(&hb()).unwrap();
        assert!(rb.recv_timeout(Duration::from_millis(300)).is_err());
        // allow unsigned
        b.set_signing(Some(key.with_allow_unsigned(true)));
        a.set_signing(None);
        a.send(&hb()).unwrap();
        assert!(rb.recv_timeout(T).is_ok());
        assert!(b.signing().unwrap().allow_unsigned);
    }

    #[test]
    fn loss_measured_from_sequence_gaps() {
        let (a, b) = link_pair(LinkConfig::default(), LinkConfig::default()).unwrap();
        let rb = b.subscribe();
        for seq in [0u8, 1, 5, 6] {
            let bytes = encode_frame(
                MavHeader {
                    system_id: 9,
                    component_id: 1,
                    sequence: seq,
                },
                &hb(),
                MavlinkVersion::V2,
                None,
            );
            a.send_raw(bytes).unwrap();
        }
        for _ in 0..4 {
            rb.recv_timeout(T).unwrap();
        }
        let s = b.stats();
        assert_eq!(s.loss[&9].lost, 3);
        assert!((s.loss_percent - 3.0 * 100.0 / 7.0).abs() < 0.01);
    }

    #[test]
    fn udp_pair_heartbeat_exchange() {
        let port = free_udp_port();
        let server = Link::open(
            format!("udp:127.0.0.1:{port}").parse().unwrap(),
            LinkConfig::default(),
        )
        .unwrap();
        let client = Link::open(
            format!("udpout:127.0.0.1:{port}").parse().unwrap(),
            LinkConfig::default(),
        )
        .unwrap();
        let rs = server.subscribe();
        let rc = client.subscribe();
        // server can't send before hearing a peer
        server.send_with_header(vh(), &hb()).unwrap();
        wait_until(|| server.tx_dropped() >= 1);
        client.send(&hb()).unwrap();
        let f = rs.recv_timeout(T).unwrap();
        assert!(matches!(f.msg, MavMessage::HEARTBEAT(_)));
        assert_eq!(server.stats().peers, 1);
        server.send_with_header(vh(), &hb()).unwrap();
        let f = rc.recv_timeout(T).unwrap();
        assert_eq!(f.header.system_id, 1);
        server.close();
        client.close();
    }

    fn free_udp_port() -> u16 {
        UdpSocket::bind("127.0.0.1:0")
            .unwrap()
            .local_addr()
            .unwrap()
            .port()
    }
    fn free_tcp_port() -> u16 {
        TcpListener::bind("127.0.0.1:0")
            .unwrap()
            .local_addr()
            .unwrap()
            .port()
    }

    #[test]
    fn tcp_pair_heartbeat_exchange_and_reconnect() {
        let port = free_tcp_port();
        let spec: ConnectionSpec = format!("tcpin:127.0.0.1:{port}").parse().unwrap();
        let server = Link::open(spec.clone(), LinkConfig::default()).unwrap();
        let cfg = LinkConfig {
            reconnect_interval: Duration::from_millis(100),
            ..Default::default()
        };
        let client = Link::open(format!("tcp:127.0.0.1:{port}").parse().unwrap(), cfg).unwrap();
        let rs = server.subscribe();
        let rc = client.subscribe();
        client.send(&hb()).unwrap();
        rs.recv_timeout(T).unwrap();
        wait_until(|| server.stats().peers == 1);
        server.send_with_header(vh(), &hb()).unwrap();
        assert_eq!(rc.recv_timeout(T).unwrap().header.system_id, 1);

        // kill the server; client notices, then reconnects to a new server on the same port
        server.close();
        wait_until(|| !client.stats().connected);
        let server2 = Link::open(spec, LinkConfig::default()).unwrap();
        wait_until(|| client.stats().connected && client.stats().reconnects == 1);
        let rs2 = server2.subscribe();
        wait_until(|| {
            let _ = client.send(&hb());
            rs2.recv_timeout(Duration::from_millis(100)).is_ok()
        });
        client.close();
        server2.close();
    }

    fn wait_until(mut f: impl FnMut() -> bool) {
        let end = Instant::now() + Duration::from_secs(10);
        while Instant::now() < end {
            if f() {
                return;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        panic!("condition not met in time");
    }

    #[test]
    fn tcp_connect_failure_is_error() {
        let port = free_tcp_port();
        let r = Link::open(
            format!("tcp:127.0.0.1:{port}").parse().unwrap(),
            LinkConfig {
                connect_timeout: Duration::from_millis(300),
                ..Default::default()
            },
        );
        assert!(r.is_err());
    }

    #[test]
    fn serial_open_failure_is_error_and_auto_is_lazy() {
        assert!(
            Link::open(
                ConnectionSpec::Serial {
                    port: "/nonexistent/port".into(),
                    baud: 57600
                },
                LinkConfig::default()
            )
            .is_err()
        );
        let l = Link::open(
            ConnectionSpec::SerialAuto {
                port: "/nonexistent/port".into(),
            },
            LinkConfig::default(),
        )
        .unwrap();
        assert!(!l.stats().connected);
        assert!(l.send(&hb()).is_ok()); // queued; dropped by the writer since no port
        l.close();
        assert!(detect_baud("/nonexistent/port", &[57600], Duration::from_millis(10)).is_err());
    }

    #[test]
    fn tlog_record_and_playback_with_controls() {
        let dir = tmp("play");
        let path = dir.join("rec.tlog");
        let (a, b) = link_pair(LinkConfig::default(), LinkConfig::default()).unwrap();
        b.start_tlog(&path).unwrap();
        assert!(b.is_recording());
        let rb = b.subscribe();
        for _ in 0..20 {
            a.send_with_header(vh(), &hb()).unwrap();
        }
        for _ in 0..20 {
            rb.recv_timeout(T).unwrap();
        }
        b.send(&hb()).unwrap(); // outgoing also recorded
        assert_eq!(b.stop_tlog(), Some(21));
        assert_eq!(b.stop_tlog(), None);

        let play = Link::open(
            ConnectionSpec::TlogPlayback {
                path: path.clone(),
                speed: 100.0,
            },
            LinkConfig::default(),
        )
        .unwrap();
        let ctl = play.playback().unwrap().clone();
        assert_eq!(ctl.len(), 21);
        assert!(!ctl.is_empty());
        ctl.pause();
        let rp = play.subscribe();
        ctl.seek_index(0);
        ctl.resume();
        let first = rp.recv_timeout(T).unwrap();
        assert_eq!(first.header.system_id, 1);
        ctl.pause();
        assert!(ctl.is_paused());
        std::thread::sleep(Duration::from_millis(100));
        while rp.try_recv().is_ok() {}
        let p = ctl.position();
        std::thread::sleep(Duration::from_millis(100));
        assert_eq!(ctl.position(), p);
        ctl.set_speed(f32::NAN);
        assert_eq!(ctl.speed(), 1.0);
        ctl.set_speed(1000.0);
        ctl.seek_index(0);
        ctl.resume();
        let mut n = 0;
        while rp.recv_timeout(Duration::from_millis(500)).is_ok() {
            n += 1;
        }
        assert_eq!(n, 21);
        assert!(ctl.is_finished());
        let (s, e) = ctl.time_range();
        assert!(e >= s && s > 0);
        ctl.seek_fraction(1.0);
        assert!(ctl.position_time_us() >= s);
        ctl.seek_time_us(0);
        assert_eq!(ctl.position(), 0);
        // playback discards writes
        play.send(&hb()).unwrap();
        play.close();
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn closed_link_rejects_send() {
        let (a, _b) = link_pair(LinkConfig::default(), LinkConfig::default()).unwrap();
        a.shutdown();
        assert!(a.is_closed());
        assert!(matches!(a.send(&hb()), Err(LinkError::Closed)));
        assert!(matches!(a.send_raw(vec![1]), Err(LinkError::Closed)));
        assert!(format!("{a:?}").contains("Link"));
    }

    #[test]
    fn garbage_on_wire_counted() {
        let (a, b) = link_pair(LinkConfig::default(), LinkConfig::default()).unwrap();
        let rb = b.subscribe();
        a.send_raw(vec![0x00, 0x11, 0xFE, 0x22, 0xFD]).unwrap();
        a.send(&hb()).unwrap();
        rb.recv_timeout(T).unwrap();
        assert!(b.stats().garbage_bytes >= 3);
    }

    #[test]
    fn tx_queue_full_returns_timeout() {
        let port = free_udp_port();
        // UDP server with no peers: writer drops; with a queue of 1 and a burst we may see Timeout
        let l = Link::open(
            format!("udp:127.0.0.1:{port}").parse().unwrap(),
            LinkConfig {
                tx_queue: 1,
                ..Default::default()
            },
        )
        .unwrap();
        let mut saw_timeout = false;
        for _ in 0..10_000 {
            if matches!(l.send(&hb()), Err(LinkError::Timeout)) {
                saw_timeout = true;
                break;
            }
        }
        assert!(saw_timeout);
    }
}
