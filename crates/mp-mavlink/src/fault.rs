//! Fault-injection wrapper for any [`MavTransport`]: drop, duplicate, reorder and delay messages in both
//! directions with a deterministic seed. For protocol tests in other crates (param/mission retry logic).

use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, Sender};
use mavlink::MavHeader;
use parking_lot::Mutex;

use crate::{Broadcaster, Frame, LinkError, MavMsg, MavTransport};

/// Fault parameters (probabilities 0..=1).
#[derive(Debug, Clone, PartialEq)]
pub struct FaultConfig {
    pub drop_rate: f64,
    pub duplicate_rate: f64,
    /// Probability a message is held back by `reorder_delay` so later messages overtake it.
    pub reorder_rate: f64,
    pub reorder_delay: Duration,
    /// Fixed one-way latency.
    pub latency: Duration,
    /// Extra uniformly random latency 0..jitter.
    pub jitter: Duration,
    /// Apply to messages we send.
    pub outgoing: bool,
    /// Apply to messages we receive.
    pub incoming: bool,
    pub seed: u64,
}

impl Default for FaultConfig {
    fn default() -> Self {
        Self {
            drop_rate: 0.0,
            duplicate_rate: 0.0,
            reorder_rate: 0.0,
            reorder_delay: Duration::from_millis(30),
            latency: Duration::ZERO,
            jitter: Duration::ZERO,
            outgoing: true,
            incoming: true,
            seed: 0x5eed,
        }
    }
}

impl FaultConfig {
    /// A lossy link: `drop` loss, `dup` duplication, `reorder` reordering.
    pub fn lossy(drop: f64, dup: f64, reorder: f64) -> Self {
        Self {
            drop_rate: drop,
            duplicate_rate: dup,
            reorder_rate: reorder,
            ..Self::default()
        }
    }
}

/// Counters of injected faults.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct FaultStats {
    pub passed: u64,
    pub dropped: u64,
    pub duplicated: u64,
    pub reordered: u64,
}

/// xorshift64* — small deterministic PRNG (no external dependency).
#[derive(Debug, Clone)]
pub struct Rng(u64);

impl Rng {
    /// Seeded generator (seed 0 is remapped).
    pub fn new(seed: u64) -> Self {
        Self(if seed == 0 {
            0x9E37_79B9_7F4A_7C15
        } else {
            seed
        })
    }
    /// Next u64.
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    /// Uniform in [0, 1).
    pub fn next_f64(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    /// True with probability `p`.
    pub fn chance(&mut self, p: f64) -> bool {
        p > 0.0 && self.next_f64() < p
    }
}

#[derive(Default)]
struct Counters {
    passed: AtomicU64,
    dropped: AtomicU64,
    duplicated: AtomicU64,
    reordered: AtomicU64,
}

struct Core {
    cfg: Mutex<FaultConfig>,
    rng: Mutex<Rng>,
    counters: Counters,
}

impl Core {
    /// Decide delivery delays for one message: empty = dropped.
    fn plan(&self) -> Vec<Duration> {
        let cfg = self.cfg.lock().clone();
        let mut rng = self.rng.lock();
        if rng.chance(cfg.drop_rate) {
            self.counters.dropped.fetch_add(1, Ordering::Relaxed);
            return Vec::new();
        }
        let mut delay = cfg.latency;
        if !cfg.jitter.is_zero() {
            delay += cfg.jitter.mul_f64(rng.next_f64());
        }
        if rng.chance(cfg.reorder_rate) {
            delay += cfg.reorder_delay;
            self.counters.reordered.fetch_add(1, Ordering::Relaxed);
        }
        self.counters.passed.fetch_add(1, Ordering::Relaxed);
        let mut out = vec![delay];
        if rng.chance(cfg.duplicate_rate) {
            self.counters.duplicated.fetch_add(1, Ordering::Relaxed);
            out.push(delay);
        }
        out
    }
}

enum Item {
    Out(MavHeader, Box<MavMsg>),
    In(Box<Frame>),
}

struct Scheduled {
    due: Instant,
    order: u64,
    item: Item,
}
impl PartialEq for Scheduled {
    fn eq(&self, o: &Self) -> bool {
        (self.due, self.order) == (o.due, o.order)
    }
}
impl Eq for Scheduled {}
impl PartialOrd for Scheduled {
    fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Scheduled {
    fn cmp(&self, o: &Self) -> std::cmp::Ordering {
        (self.due, self.order).cmp(&(o.due, o.order))
    }
}

/// Wraps a transport and injects faults. Implements [`MavTransport`] itself.
pub struct FaultInjector<T: MavTransport + 'static> {
    inner: Arc<T>,
    core: Arc<Core>,
    out: Broadcaster,
    sched: Sender<(Duration, Item)>,
    stop: Arc<AtomicBool>,
    threads: Vec<JoinHandle<()>>,
}

impl<T: MavTransport + 'static> FaultInjector<T> {
    /// Wrap `inner`.
    pub fn new(inner: Arc<T>, cfg: FaultConfig) -> Result<Self, LinkError> {
        let core = Arc::new(Core {
            rng: Mutex::new(Rng::new(cfg.seed)),
            cfg: Mutex::new(cfg),
            counters: Counters::default(),
        });
        let out = Broadcaster::new();
        let stop = Arc::new(AtomicBool::new(false));
        let (tx, rx) = crossbeam_channel::unbounded::<(Duration, Item)>();
        let mut threads = Vec::new();
        // scheduler: delivers items when due
        {
            let (inner, out, stop) = (inner.clone(), out.clone(), stop.clone());
            threads.push(
                std::thread::Builder::new()
                    .name("fault-sched".into())
                    .spawn(move || scheduler(rx, inner, out, stop))?,
            );
        }
        // inbound pump
        {
            let (sub, core, tx, stop) = (inner.subscribe(), core.clone(), tx.clone(), stop.clone());
            threads.push(
                std::thread::Builder::new()
                    .name("fault-in".into())
                    .spawn(move || {
                        while !stop.load(Ordering::SeqCst) {
                            match sub.recv_timeout(Duration::from_millis(50)) {
                                Ok(f) => {
                                    let apply = core.cfg.lock().incoming;
                                    let delays = if apply {
                                        core.plan()
                                    } else {
                                        vec![Duration::ZERO]
                                    };
                                    for d in delays {
                                        let _ = tx.send((d, Item::In(Box::new(f.clone()))));
                                    }
                                }
                                Err(crossbeam_channel::RecvTimeoutError::Timeout) => {}
                                Err(crossbeam_channel::RecvTimeoutError::Disconnected) => break,
                            }
                        }
                    })?,
            );
        }
        Ok(Self {
            inner,
            core,
            out,
            sched: tx,
            stop,
            threads,
        })
    }

    /// Change the fault configuration at runtime (the RNG keeps its state).
    pub fn set_config(&self, cfg: FaultConfig) {
        *self.core.cfg.lock() = cfg;
    }

    /// Current configuration.
    pub fn config(&self) -> FaultConfig {
        self.core.cfg.lock().clone()
    }

    /// Injected fault counters.
    pub fn stats(&self) -> FaultStats {
        let c = &self.core.counters;
        FaultStats {
            passed: c.passed.load(Ordering::Relaxed),
            dropped: c.dropped.load(Ordering::Relaxed),
            duplicated: c.duplicated.load(Ordering::Relaxed),
            reordered: c.reordered.load(Ordering::Relaxed),
        }
    }

    /// The wrapped transport.
    pub fn inner(&self) -> &Arc<T> {
        &self.inner
    }
}

fn scheduler<T: MavTransport>(
    rx: Receiver<(Duration, Item)>,
    inner: Arc<T>,
    out: Broadcaster,
    stop: Arc<AtomicBool>,
) {
    let mut heap: BinaryHeap<Reverse<Scheduled>> = BinaryHeap::new();
    let mut order = 0u64;
    loop {
        if stop.load(Ordering::SeqCst) {
            break;
        }
        let now = Instant::now();
        while heap.peek().is_some_and(|Reverse(s)| s.due <= now) {
            if let Some(Reverse(s)) = heap.pop() {
                match s.item {
                    Item::Out(h, m) => {
                        let _ = inner.send(h, &m);
                    }
                    Item::In(f) => out.publish(*f),
                }
            }
        }
        let wait = heap
            .peek()
            .map(|Reverse(s)| s.due.saturating_duration_since(now))
            .unwrap_or(Duration::from_millis(50))
            .min(Duration::from_millis(50));
        match rx.recv_timeout(wait) {
            Ok((d, item)) => {
                order += 1;
                heap.push(Reverse(Scheduled {
                    due: Instant::now() + d,
                    order,
                    item,
                }));
            }
            Err(crossbeam_channel::RecvTimeoutError::Timeout) => {}
            Err(crossbeam_channel::RecvTimeoutError::Disconnected) => {
                if heap.is_empty() {
                    break;
                }
            }
        }
    }
}

impl<T: MavTransport + 'static> MavTransport for FaultInjector<T> {
    fn send(&self, header: MavHeader, msg: &MavMsg) -> Result<(), LinkError> {
        if self.stop.load(Ordering::SeqCst) {
            return Err(LinkError::Closed);
        }
        let apply = self.core.cfg.lock().outgoing;
        if !apply {
            return self.inner.send(header, msg);
        }
        for d in self.core.plan() {
            self.sched
                .send((d, Item::Out(header, Box::new(msg.clone()))))
                .map_err(|_| LinkError::Closed)?;
        }
        Ok(())
    }
    fn subscribe(&self) -> Receiver<Frame> {
        self.out.subscribe()
    }
    fn link_id(&self) -> u32 {
        self.inner.link_id()
    }
}

impl<T: MavTransport + 'static> Drop for FaultInjector<T> {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        for t in self.threads.drain(..) {
            let _ = t.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::memory_pair;
    use mavlink::dialects::ardupilotmega::*;

    fn msg(i: u16) -> MavMsg {
        MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
            param_index: i as i16,
            ..Default::default()
        })
    }

    fn idx(f: &Frame) -> i16 {
        match &f.msg {
            MavMessage::PARAM_REQUEST_READ(d) => d.param_index,
            _ => -1,
        }
    }

    fn collect(rx: &Receiver<Frame>) -> Vec<i16> {
        let mut v = Vec::new();
        while let Ok(f) = rx.recv_timeout(Duration::from_millis(300)) {
            v.push(idx(&f));
        }
        v
    }

    #[test]
    fn rng_is_deterministic_and_bounded() {
        let mut a = Rng::new(1);
        let mut b = Rng::new(1);
        for _ in 0..100 {
            let x = a.next_f64();
            assert_eq!(x, b.next_f64());
            assert!((0.0..1.0).contains(&x));
        }
        assert!(!Rng::new(0).chance(0.0));
        assert_ne!(Rng::new(0).next_u64(), 0);
    }

    #[test]
    fn passthrough_with_no_faults() {
        let (a, b) = memory_pair();
        let fa = FaultInjector::new(Arc::new(a), FaultConfig::default()).unwrap();
        let rb = b.subscribe();
        for i in 0..50 {
            fa.send(MavHeader::default(), &msg(i)).unwrap();
        }
        assert_eq!(collect(&rb), (0..50).collect::<Vec<i16>>());
        assert_eq!(fa.stats().passed, 50);
        assert_eq!(fa.link_id(), 1);
        assert!(fa.inner().link_id() == 1);
    }

    #[test]
    fn drops_duplicates_and_reorders() {
        let (a, b) = memory_pair();
        let fa = FaultInjector::new(Arc::new(a), FaultConfig::lossy(0.2, 0.2, 0.2)).unwrap();
        let rb = b.subscribe();
        for i in 0..300 {
            fa.send(MavHeader::default(), &msg(i)).unwrap();
        }
        let got = collect(&rb);
        let s = fa.stats();
        assert!(
            s.dropped > 20 && s.duplicated > 20 && s.reordered > 20,
            "{s:?}"
        );
        assert_eq!(got.len() as u64, s.passed + s.duplicated);
        assert!(
            got.windows(2).any(|w| w[1] < w[0]),
            "some reordering expected"
        );
    }

    #[test]
    fn incoming_faults_and_latency() {
        let (a, b) = memory_pair();
        let cfg = FaultConfig {
            drop_rate: 1.0,
            outgoing: false,
            ..Default::default()
        };
        let fb = FaultInjector::new(Arc::new(b), cfg).unwrap();
        let rb = fb.subscribe();
        a.send(MavHeader::default(), &msg(1)).unwrap();
        assert!(collect(&rb).is_empty());
        fb.set_config(FaultConfig {
            latency: Duration::from_millis(100),
            jitter: Duration::from_millis(5),
            ..Default::default()
        });
        assert_eq!(fb.config().latency, Duration::from_millis(100));
        let t0 = Instant::now();
        a.send(MavHeader::default(), &msg(2)).unwrap();
        let f = rb.recv_timeout(Duration::from_secs(2)).unwrap();
        assert_eq!(idx(&f), 2);
        assert!(t0.elapsed() >= Duration::from_millis(95));
    }
}
