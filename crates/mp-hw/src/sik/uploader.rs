//! SiK radio firmware upload: the SiK serial bootloader protocol (as in Mission Planner's `Radio/Uploader.cs` and
//! SiK's `uploader.py`) programming an Intel HEX `.ihx` image. Enter the bootloader with
//! [`SikSession::enter_bootloader`](super::SikSession::enter_bootloader) (`AT&UPDATE`), then reopen the port at
//! 115200 baud.

use std::io::{Read, Write};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;
use std::time::Duration;

use crossbeam_channel::Receiver;

use crate::firmware::ihex::parse_hex;
use crate::port::{drain_input, read_byte, read_exact_timeout, write_all_flush};

/// Protocol bytes.
pub mod code {
    pub const OK: u8 = 0x10;
    pub const FAILED: u8 = 0x11;
    pub const INSYNC: u8 = 0x12;
    pub const EOC: u8 = 0x20;
    pub const GET_SYNC: u8 = 0x21;
    pub const GET_DEVICE: u8 = 0x22;
    pub const CHIP_ERASE: u8 = 0x23;
    pub const LOAD_ADDRESS: u8 = 0x24;
    pub const PROG_FLASH: u8 = 0x25;
    pub const READ_FLASH: u8 = 0x26;
    pub const PROG_MULTI: u8 = 0x27;
    pub const READ_MULTI: u8 = 0x28;
    pub const REBOOT: u8 = 0x30;
}

pub const PROG_MULTI_MAX: usize = 32;
pub const READ_MULTI_MAX: usize = 255;

#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum SikUploadError {
    #[error("io: {0}")]
    Io(String),
    #[error("could not synchronise with the SiK bootloader")]
    NoSync,
    #[error("timeout ({0})")]
    Timeout(&'static str),
    #[error("bad response to {0}")]
    BadSync(&'static str),
    #[error("bootloader reported FAILED for {0}")]
    Failed(&'static str),
    #[error("unknown board id 0x{0:02X}")]
    UnknownBoard(u8),
    #[error("firmware needs a banked (24-bit address) board")]
    NeedsBanking,
    #[error("verify failed at 0x{0:06X}")]
    Verify(u32),
    #[error("image: {0}")]
    Image(String),
    #[error("cancelled")]
    Cancelled,
}

fn io_err(e: std::io::Error, what: &'static str) -> SikUploadError {
    if e.kind() == std::io::ErrorKind::TimedOut {
        SikUploadError::Timeout(what)
    } else {
        SikUploadError::Io(e.to_string())
    }
}

/// Known SiK boards (bootloader GET_DEVICE id).
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum SikBoard {
    Rf50,
    HmTrp,
    Rfd900,
    Rfd900a,
    Hb1060,
    Rfd900u,
    Rfd900p,
    Rfd900x,
    Rfd900x2,
    Rfd900ux2,
    Rfd900ux,
}

impl SikBoard {
    pub fn from_id(id: u8) -> Option<Self> {
        Some(match id {
            0x4d => Self::Rf50,
            0x4e => Self::HmTrp,
            0x42 => Self::Rfd900,
            0x43 => Self::Rfd900a,
            0x50 => Self::Hb1060,
            0x81 => Self::Rfd900u,
            0x82 => Self::Rfd900p,
            0x83 => Self::Rfd900x,
            0x84 => Self::Rfd900x2,
            0x85 => Self::Rfd900ux2,
            0x88 => Self::Rfd900ux,
            _ => return None,
        })
    }
}

/// Band from the GET_DEVICE frequency byte, in MHz.
pub fn frequency_mhz(code: u8) -> Option<u16> {
    match code {
        0x43 => Some(433),
        0x47 => Some(470),
        0x86 => Some(868),
        0x91 => Some(915),
        _ => None,
    }
}

/// A parsed `.ihx` image: contiguous blocks by address.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SikImage {
    pub blocks: Vec<(u32, Vec<u8>)>,
    /// Addresses above 16 bits are present (needs a banked board).
    pub banking: bool,
}

impl SikImage {
    pub fn parse(text: &str) -> Result<Self, SikUploadError> {
        let h = parse_hex(text).map_err(|e| SikUploadError::Image(e.to_string()))?;
        if h.segments.is_empty() {
            return Err(SikUploadError::Image("no data".into()));
        }
        let banking = h
            .segments
            .iter()
            .any(|(a, d)| u64::from(*a) + d.len() as u64 > 0x1_0000);
        Ok(Self {
            blocks: h.segments,
            banking,
        })
    }

    pub fn total_bytes(&self) -> usize {
        self.blocks.iter().map(|b| b.1.len()).sum()
    }
}

/// Timeouts.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SikUploadConfig {
    pub timeout: Duration,
    /// Flash erase takes about a second.
    pub erase_timeout: Duration,
}

impl Default for SikUploadConfig {
    fn default() -> Self {
        Self {
            timeout: Duration::from_millis(500),
            erase_timeout: Duration::from_secs(3),
        }
    }
}

/// SiK bootloader session.
pub struct SikUploader<P: Read + Write> {
    port: P,
    cfg: SikUploadConfig,
    banked: bool,
}

impl<P: Read + Write> SikUploader<P> {
    pub fn new(port: P, cfg: SikUploadConfig) -> Self {
        Self {
            port,
            cfg,
            banked: false,
        }
    }

    pub fn into_inner(self) -> P {
        self.port
    }

    fn send(&mut self, b: &[u8]) -> Result<(), SikUploadError> {
        write_all_flush(&mut self.port, b).map_err(|e| io_err(e, "write"))
    }

    fn get_sync(&mut self, timeout: Duration, what: &'static str) -> Result<(), SikUploadError> {
        let a = read_byte(&mut self.port, timeout).map_err(|e| io_err(e, what))?;
        if a != code::INSYNC {
            return Err(SikUploadError::BadSync(what));
        }
        match read_byte(&mut self.port, timeout).map_err(|e| io_err(e, what))? {
            code::OK => Ok(()),
            code::FAILED => Err(SikUploadError::Failed(what)),
            _ => Err(SikUploadError::BadSync(what)),
        }
    }

    /// GET_SYNC, three attempts.
    pub fn sync(&mut self) -> Result<(), SikUploadError> {
        for _ in 0..3 {
            let _ = drain_input(&mut self.port);
            self.send(&[code::GET_SYNC, code::EOC])?;
            if self.get_sync(self.cfg.timeout, "sync").is_ok() {
                return Ok(());
            }
        }
        Err(SikUploadError::NoSync)
    }

    /// GET_DEVICE → (board, frequency code). Remembers whether the board uses 24-bit (banked) addresses.
    pub fn get_device(&mut self) -> Result<(SikBoard, u8), SikUploadError> {
        self.send(&[code::GET_DEVICE, code::EOC])?;
        let mut b = [0u8; 2];
        read_exact_timeout(&mut self.port, &mut b, self.cfg.timeout)
            .map_err(|e| io_err(e, "get_device"))?;
        self.get_sync(self.cfg.timeout, "get_device")?;
        let board = SikBoard::from_id(b[0]).ok_or(SikUploadError::UnknownBoard(b[0]))?;
        self.banked = b[0] & 0x80 != 0;
        Ok((board, b[1]))
    }

    pub fn erase(&mut self) -> Result<(), SikUploadError> {
        self.send(&[code::CHIP_ERASE, code::EOC])?;
        self.get_sync(self.cfg.erase_timeout, "erase")
    }

    pub fn set_address(&mut self, addr: u32) -> Result<(), SikUploadError> {
        let a = addr.to_le_bytes();
        if self.banked {
            self.send(&[code::LOAD_ADDRESS, a[0], a[1], a[2], code::EOC])?;
        } else {
            self.send(&[code::LOAD_ADDRESS, a[0], a[1], code::EOC])?;
        }
        self.get_sync(self.cfg.timeout, "load_address")
    }

    fn program_block(
        &mut self,
        data: &[u8],
        done: &mut usize,
        total: usize,
        progress: &mut dyn FnMut(f32),
        cancel: &AtomicBool,
    ) -> Result<(), SikUploadError> {
        for c in data.chunks(PROG_MULTI_MAX) {
            if cancel.load(Ordering::Relaxed) {
                return Err(SikUploadError::Cancelled);
            }
            let mut cmd = vec![code::PROG_MULTI, c.len() as u8];
            cmd.extend_from_slice(c);
            cmd.push(code::EOC);
            self.send(&cmd)?;
            self.get_sync(self.cfg.timeout, "prog_multi")?;
            *done += c.len();
            progress(*done as f32 / total as f32);
        }
        Ok(())
    }

    fn verify_block(
        &mut self,
        base: u32,
        data: &[u8],
        done: &mut usize,
        total: usize,
        progress: &mut dyn FnMut(f32),
    ) -> Result<(), SikUploadError> {
        let mut off = 0usize;
        for c in data.chunks(READ_MULTI_MAX) {
            self.send(&[code::READ_MULTI, c.len() as u8, code::EOC])?;
            let mut got = vec![0u8; c.len()];
            read_exact_timeout(&mut self.port, &mut got, self.cfg.timeout)
                .map_err(|e| io_err(e, "read_multi"))?;
            if let Some(p) = got.iter().zip(c).position(|(a, b)| a != b) {
                return Err(SikUploadError::Verify(base + (off + p) as u32));
            }
            self.get_sync(self.cfg.timeout, "read_multi")?;
            off += c.len();
            *done += c.len();
            progress(*done as f32 / total as f32);
        }
        Ok(())
    }

    /// REBOOT (single byte, no EOC, no reply).
    pub fn reboot(&mut self) {
        let _ = self.send(&[code::REBOOT]);
    }

    /// Sync, identify, erase, program every block, verify, reboot. Progress 0..1 covers program + verify.
    pub fn upload(
        &mut self,
        img: &SikImage,
        progress: &mut dyn FnMut(f32),
        cancel: &AtomicBool,
    ) -> Result<(SikBoard, u8), SikUploadError> {
        self.sync()?;
        let dev = self.get_device()?;
        if img.banking && !self.banked {
            return Err(SikUploadError::NeedsBanking);
        }
        self.erase()?;
        let total = (img.total_bytes() * 2).max(1);
        let mut done = 0;
        for (addr, data) in &img.blocks {
            self.set_address(*addr)?;
            self.program_block(data, &mut done, total, progress, cancel)?;
        }
        for (addr, data) in &img.blocks {
            self.set_address(*addr)?;
            self.verify_block(*addr, data, &mut done, total, progress)?;
        }
        self.reboot();
        Ok(dev)
    }
}

/// Events from [`spawn_sik_upload`].
#[derive(Debug, Clone, PartialEq)]
pub enum SikUploadEvent {
    Progress(f32),
    Finished(Result<(SikBoard, u8), SikUploadError>),
}

/// Run [`SikUploader::upload`] on a worker thread; returns events and a cancel flag.
pub fn spawn_sik_upload<P: Read + Write + Send + 'static>(
    port: P,
    img: SikImage,
    cfg: SikUploadConfig,
) -> (
    Receiver<SikUploadEvent>,
    Arc<AtomicBool>,
    Option<JoinHandle<()>>,
) {
    let (tx, rx) = crossbeam_channel::unbounded();
    let cancel = Arc::new(AtomicBool::new(false));
    let c2 = cancel.clone();
    let h = std::thread::Builder::new()
        .name("mp-hw-sik-upload".into())
        .spawn(move || {
            let mut up = SikUploader::new(port, cfg);
            let r = up.upload(
                &img,
                &mut |f| {
                    let _ = tx.send(SikUploadEvent::Progress(f));
                },
                &c2,
            );
            let _ = tx.send(SikUploadEvent::Finished(r));
        })
        .ok();
    (rx, cancel, h)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fakes::FakeSikBootloader;

    fn rec(addr: u16, rtype: u8, data: &[u8]) -> String {
        let mut b = vec![data.len() as u8, (addr >> 8) as u8, addr as u8, rtype];
        b.extend_from_slice(data);
        let sum = b.iter().fold(0u8, |a, x| a.wrapping_add(*x));
        b.push(sum.wrapping_neg());
        format!(
            ":{}",
            b.iter().map(|x| format!("{x:02X}")).collect::<String>()
        )
    }

    fn ihx(banked: bool) -> String {
        let data: Vec<u8> = (0..100u8).collect();
        let mut lines = vec![
            rec(0x0400, 0, &data[..50]),
            rec(0x0432, 0, &data[50..]),
            rec(0x2000, 0, &[1, 2, 3]),
        ];
        if banked {
            lines.push(rec(0, 4, &[0x00, 0x01]));
            lines.push(rec(0x8000, 0, &[9, 9]));
        }
        lines.push(rec(0, 1, &[]));
        lines.join("\n")
    }

    fn cfg() -> SikUploadConfig {
        SikUploadConfig {
            timeout: Duration::from_millis(30),
            erase_timeout: Duration::from_millis(50),
        }
    }

    #[test]
    fn image_parsing() {
        let img = SikImage::parse(&ihx(false)).unwrap();
        assert_eq!(img.blocks.len(), 2);
        assert_eq!(img.total_bytes(), 103);
        assert!(!img.banking);
        assert!(SikImage::parse(&ihx(true)).unwrap().banking);
        assert!(SikImage::parse("junk").is_err());
        assert!(SikImage::parse(&rec(0, 1, &[])).is_err());
    }

    #[test]
    fn board_and_frequency_codes() {
        assert_eq!(SikBoard::from_id(0x4e), Some(SikBoard::HmTrp));
        assert_eq!(SikBoard::from_id(0x83), Some(SikBoard::Rfd900x));
        assert_eq!(SikBoard::from_id(0x00), None);
        assert_eq!(frequency_mhz(0x91), Some(915));
        assert_eq!(frequency_mhz(0x43), Some(433));
        assert_eq!(frequency_mhz(0x99), None);
    }

    #[test]
    fn upload_programs_and_verifies() {
        let img = SikImage::parse(&ihx(false)).unwrap();
        let mut up = SikUploader::new(FakeSikBootloader::new(0x4e, 0x91), cfg());
        let mut last = 0.0;
        let dev = up
            .upload(&img, &mut |f| last = f, &AtomicBool::new(false))
            .unwrap();
        assert_eq!(dev, (SikBoard::HmTrp, 0x91));
        assert_eq!(last, 1.0);
        let fake = up.into_inner();
        assert!(fake.rebooted);
        assert_eq!(fake.flash.get(&0x0400), Some(&0));
        assert_eq!(fake.flash.get(&0x0463), Some(&99));
        assert_eq!(fake.flash.get(&0x2002), Some(&3));
    }

    #[test]
    fn banked_images() {
        let img = SikImage::parse(&ihx(true)).unwrap();
        let mut up = SikUploader::new(FakeSikBootloader::new(0x4e, 0x91), cfg());
        assert_eq!(
            up.upload(&img, &mut |_| {}, &AtomicBool::new(false)),
            Err(SikUploadError::NeedsBanking)
        );
        let mut up = SikUploader::new(FakeSikBootloader::new(0x83, 0x91), cfg());
        up.upload(&img, &mut |_| {}, &AtomicBool::new(false))
            .unwrap();
        assert_eq!(up.into_inner().flash.get(&0x1_8001), Some(&9));
    }

    #[test]
    fn failures() {
        let img = SikImage::parse(&ihx(false)).unwrap();
        let mut f = FakeSikBootloader::new(0x4e, 0x91);
        f.silent = true;
        assert_eq!(
            SikUploader::new(f, cfg()).upload(&img, &mut |_| {}, &AtomicBool::new(false)),
            Err(SikUploadError::NoSync)
        );
        let f = FakeSikBootloader::new(0x01, 0x91);
        assert_eq!(
            SikUploader::new(f, cfg()).upload(&img, &mut |_| {}, &AtomicBool::new(false)),
            Err(SikUploadError::UnknownBoard(1))
        );
        let mut f = FakeSikBootloader::new(0x4e, 0x91);
        f.corrupt_reads = true;
        assert!(matches!(
            SikUploader::new(f, cfg()).upload(&img, &mut |_| {}, &AtomicBool::new(false)),
            Err(SikUploadError::Verify(0x400))
        ));
        let f = FakeSikBootloader::new(0x4e, 0x91);
        assert_eq!(
            SikUploader::new(f, cfg()).upload(&img, &mut |_| {}, &AtomicBool::new(true)),
            Err(SikUploadError::Cancelled)
        );
    }

    #[test]
    fn spawned_upload() {
        let img = SikImage::parse(&ihx(false)).unwrap();
        let (rx, _cancel, h) = spawn_sik_upload(FakeSikBootloader::new(0x4e, 0x91), img, cfg());
        let fin = loop {
            if let SikUploadEvent::Finished(r) = rx.recv_timeout(Duration::from_secs(5)).unwrap() {
                break r;
            }
        };
        assert_eq!(fin, Ok((SikBoard::HmTrp, 0x91)));
        if let Some(h) = h {
            h.join().unwrap();
        }
    }
}
