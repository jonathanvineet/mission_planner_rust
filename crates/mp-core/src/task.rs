//! Background task handle: every long-running protocol operation runs on its own thread and reports progress
//! through a channel. The caller (GUI) polls [`Task::poll`] / [`Task::progress`] each frame, or blocks with
//! [`Task::wait`] from a worker thread / test.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use crossbeam_channel::{Receiver, Sender};
use parking_lot::Mutex;

use crate::error::{CoreError, Result};

/// A progress report: `done` of `total` units (bytes, params, items...) plus a human-readable message.
#[derive(Debug, Clone, PartialEq)]
pub struct Progress {
    pub done: u64,
    pub total: u64,
    pub message: String,
}

impl Progress {
    /// Fraction complete in `0.0..=1.0` (0 when the total is unknown).
    pub fn fraction(&self) -> f32 {
        if self.total == 0 {
            0.0
        } else {
            (self.done as f64 / self.total as f64).clamp(0.0, 1.0) as f32
        }
    }
}

/// Handed to the worker closure: progress reporting + cancellation checks.
#[derive(Clone)]
pub struct TaskCtx {
    cancel: Arc<AtomicBool>,
    progress: Sender<Progress>,
}

impl TaskCtx {
    /// A context not attached to any [`Task`] (for running operations synchronously).
    pub fn detached() -> TaskCtx {
        let (tx, _rx) = crossbeam_channel::unbounded();
        TaskCtx {
            cancel: Arc::new(AtomicBool::new(false)),
            progress: tx,
        }
    }
    /// Has the caller asked to cancel?
    pub fn cancelled(&self) -> bool {
        self.cancel.load(Ordering::SeqCst)
    }
    /// `Err(Cancelled)` if cancellation was requested.
    pub fn check(&self) -> Result<()> {
        if self.cancelled() {
            Err(CoreError::Cancelled)
        } else {
            Ok(())
        }
    }
    /// Report progress (never blocks; dropped if nobody listens).
    pub fn progress(&self, done: u64, total: u64, message: impl Into<String>) {
        let _ = self.progress.send(Progress {
            done,
            total,
            message: message.into(),
        });
    }
}

/// Handle to a background operation producing a `T`.
pub struct Task<T> {
    result_rx: Receiver<Result<T>>,
    progress_rx: Receiver<Progress>,
    cancel: Arc<AtomicBool>,
    finished: Mutex<Option<Result<T>>>,
    /// The result has been received from the worker (it may already have been taken).
    done: std::sync::atomic::AtomicBool,
    last_progress: Mutex<Option<Progress>>,
}

impl<T: Send + 'static> Task<T> {
    /// Run `f` on a new thread.
    pub fn spawn<F>(name: &str, f: F) -> Task<T>
    where
        F: FnOnce(&TaskCtx) -> Result<T> + Send + 'static,
    {
        let (rtx, rrx) = crossbeam_channel::bounded(1);
        let (ptx, prx) = crossbeam_channel::unbounded();
        let cancel = Arc::new(AtomicBool::new(false));
        let ctx = TaskCtx {
            cancel: cancel.clone(),
            progress: ptx,
        };
        let spawned = std::thread::Builder::new()
            .name(format!("mp-core:{name}"))
            .spawn(move || {
                let r = f(&ctx);
                let _ = rtx.send(r);
            });
        let task = Task {
            result_rx: rrx,
            progress_rx: prx,
            cancel,
            finished: Mutex::new(None),
            done: std::sync::atomic::AtomicBool::new(false),
            last_progress: Mutex::new(None),
        };
        if let Err(e) = spawned {
            *task.finished.lock() = Some(Err(CoreError::Io(e)));
        }
        task
    }

    /// A task that is already complete (useful for argument errors).
    pub fn ready(r: Result<T>) -> Task<T> {
        let (_rtx, rrx) = crossbeam_channel::bounded(1);
        let (_ptx, prx) = crossbeam_channel::unbounded();
        Task {
            result_rx: rrx,
            progress_rx: prx,
            cancel: Arc::new(AtomicBool::new(false)),
            finished: Mutex::new(Some(r)),
            done: std::sync::atomic::AtomicBool::new(true),
            last_progress: Mutex::new(None),
        }
    }

    /// Ask the worker to stop at its next checkpoint; the result becomes `Err(Cancelled)`.
    pub fn cancel(&self) {
        self.cancel.store(true, Ordering::SeqCst);
    }

    /// Progress receiver (drain it from the UI each frame).
    pub fn progress(&self) -> &Receiver<Progress> {
        &self.progress_rx
    }

    /// Drain pending progress and return the latest seen so far.
    pub fn latest_progress(&self) -> Option<Progress> {
        let mut last = self.last_progress.lock();
        while let Ok(p) = self.progress_rx.try_recv() {
            *last = Some(p);
        }
        last.clone()
    }

    fn pull(&self, timeout: Option<Duration>) {
        let mut fin = self.finished.lock();
        if fin.is_some() || self.done.load(Ordering::SeqCst) {
            return;
        }
        let r = match timeout {
            None => match self.result_rx.try_recv() {
                Ok(r) => Some(r),
                Err(crossbeam_channel::TryRecvError::Empty) => None,
                Err(crossbeam_channel::TryRecvError::Disconnected) => {
                    Some(Err(CoreError::TaskLost))
                }
            },
            Some(d) => match self.result_rx.recv_timeout(d) {
                Ok(r) => Some(r),
                Err(crossbeam_channel::RecvTimeoutError::Disconnected) => {
                    Some(Err(CoreError::TaskLost))
                }
                Err(crossbeam_channel::RecvTimeoutError::Timeout) => None,
            },
        };
        if r.is_some() {
            self.done.store(true, Ordering::SeqCst);
        }
        *fin = r;
    }

    /// Non-blocking: has the task finished (result available or already taken)?
    pub fn is_finished(&self) -> bool {
        self.pull(None);
        self.done.load(Ordering::SeqCst)
    }

    /// Non-blocking: take the result if finished.
    pub fn poll(&self) -> Option<Result<T>> {
        self.pull(None);
        self.finished.lock().take()
    }

    /// Block until finished. Returns `Err(TaskLost)` if the result was already taken.
    pub fn wait(self) -> Result<T> {
        loop {
            if self.done.load(Ordering::SeqCst) && self.finished.lock().is_none() {
                return Err(CoreError::TaskLost);
            }
            if let Some(r) = self.wait_timeout(Duration::from_secs(3600)) {
                return r;
            }
        }
    }

    /// Block up to `d`; `None` if still running.
    pub fn wait_timeout(&self, d: Duration) -> Option<Result<T>> {
        self.pull(Some(d));
        self.finished.lock().take()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    #[test]
    fn spawn_wait_progress() {
        let t = Task::spawn("t", |ctx| {
            ctx.progress(1, 2, "half");
            ctx.progress(2, 2, "done");
            Ok(42)
        });
        assert!(t.wait_timeout(Duration::from_secs(2)).map(|r| r.unwrap()) == Some(42));
        assert_eq!(t.latest_progress().unwrap().fraction(), 1.0);
        assert!(t.poll().is_none());
    }

    #[test]
    fn cancel_and_ready() {
        let t: Task<()> = Task::spawn("c", |ctx| {
            for _ in 0..500 {
                ctx.check()?;
                std::thread::sleep(Duration::from_millis(5));
            }
            Ok(())
        });
        t.cancel();
        assert!(matches!(t.wait(), Err(CoreError::Cancelled)));
        let r = Task::ready(Ok(5));
        assert!(r.is_finished());
        assert_eq!(r.poll().unwrap().unwrap(), 5);
        let p = Progress {
            done: 0,
            total: 0,
            message: String::new(),
        };
        assert_eq!(p.fraction(), 0.0);
        let ctx = TaskCtx::detached();
        assert!(!ctx.cancelled());
        ctx.progress(1, 1, "x");
        assert!(ctx.check().is_ok());
    }

    #[test]
    fn poll_until_done() {
        let t = Task::spawn("p", |_| {
            std::thread::sleep(Duration::from_millis(30));
            Ok("x")
        });
        let _ = t.is_finished();
        let start = Instant::now();
        while !t.is_finished() {
            assert!(start.elapsed() < Duration::from_secs(2));
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(t.poll().unwrap().unwrap(), "x");
        assert!(t.is_finished());
        assert!(t.poll().is_none());
        assert!(matches!(t.wait(), Err(CoreError::TaskLost)));
    }
}
