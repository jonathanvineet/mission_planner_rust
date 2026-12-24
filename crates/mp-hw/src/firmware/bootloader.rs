//! PX4 / ArduPilot (ChibiOS) serial bootloader protocol client, as used by `uploader.py` and Mission
//! Planner's `px4uploader`. Generic over any `Read + Write` port.

use std::io::{Read, Write};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, Sender};

use super::{FirmwareError, FirmwareImage};
use crate::port::{drain_input, read_byte, read_exact_timeout, write_all_flush};

/// Protocol bytes.
pub mod code {
    pub const NOP: u8 = 0x00;
    pub const OK: u8 = 0x10;
    pub const FAILED: u8 = 0x11;
    pub const INSYNC: u8 = 0x12;
    pub const INVALID: u8 = 0x13;
    pub const BAD_SILICON_REV: u8 = 0x14;
    pub const EOC: u8 = 0x20;
    pub const GET_SYNC: u8 = 0x21;
    pub const GET_DEVICE: u8 = 0x22;
    pub const CHIP_ERASE: u8 = 0x23;
    pub const CHIP_VERIFY: u8 = 0x24;
    pub const PROG_MULTI: u8 = 0x27;
    pub const READ_MULTI: u8 = 0x28;
    pub const GET_CRC: u8 = 0x29;
    pub const GET_OTP: u8 = 0x2a;
    pub const GET_SN: u8 = 0x2b;
    pub const GET_CHIP: u8 = 0x2c;
    pub const SET_DELAY: u8 = 0x2d;
    pub const GET_CHIP_DES: u8 = 0x2e;
    pub const REBOOT: u8 = 0x30;
    pub const SET_BAUD: u8 = 0x33;
    pub const EXTF_ERASE: u8 = 0x34;
    pub const EXTF_PROG_MULTI: u8 = 0x35;
    pub const EXTF_READ_MULTI: u8 = 0x36;
    pub const EXTF_GET_CRC: u8 = 0x37;
}

/// GET_DEVICE parameters.
pub mod info {
    pub const BL_REV: u8 = 1;
    pub const BOARD_ID: u8 = 2;
    pub const BOARD_REV: u8 = 3;
    pub const FLASH_SIZE: u8 = 4;
    pub const VEC_AREA: u8 = 5;
    pub const EXTF_SIZE: u8 = 6;
}

pub const BL_REV_MIN: u32 = 2;
pub const BL_REV_MAX: u32 = 20;
/// Maximum bytes per PROG_MULTI (protocol max 255, must be a multiple of 4).
pub const PROG_MULTI_MAX: usize = 252;
pub const READ_MULTI_MAX: usize = 252;

/// Timeouts. Defaults match Mission Planner / uploader.py.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BootloaderConfig {
    /// Wait for INSYNC after an ordinary command.
    pub sync_timeout: Duration,
    /// Chip erase can take tens of seconds on H7.
    pub erase_timeout: Duration,
    /// GET_CRC over the whole flash.
    pub crc_timeout: Duration,
    /// External flash erase / CRC.
    pub extf_timeout: Duration,
    /// GET_SYNC attempts in `sync`.
    pub sync_attempts: u32,
}

impl Default for BootloaderConfig {
    fn default() -> Self {
        Self {
            sync_timeout: Duration::from_millis(500),
            erase_timeout: Duration::from_secs(30),
            crc_timeout: Duration::from_secs(5),
            extf_timeout: Duration::from_secs(60),
            sync_attempts: 5,
        }
    }
}

/// What the bootloader tells us about the board.
#[derive(Debug, Clone, PartialEq, Default, serde::Serialize, serde::Deserialize)]
pub struct BoardInfo {
    pub bl_rev: u32,
    pub board_id: u32,
    pub board_rev: u32,
    pub flash_size: u32,
    /// External flash size (bootloader rev ≥ 5 with external flash), 0 if none.
    pub extf_size: u32,
    pub chip_id: Option<u32>,
    pub chip_desc: Option<String>,
    /// 12-byte MCU unique id (rev ≥ 5), hex encoded.
    pub serial: Option<String>,
}

/// Phases of an upload, for progress display.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum FlashStage {
    Identify,
    Erase,
    ExtfErase,
    ExtfProgram,
    ExtfVerify,
    Program,
    Verify,
    Reboot,
}

/// Events streamed during an upload.
#[derive(Debug, Clone, PartialEq)]
pub enum FlashEvent {
    Stage(FlashStage),
    /// Fraction 0..=1 within the current stage.
    Progress {
        stage: FlashStage,
        fraction: f32,
    },
    Identified(BoardInfo),
    Log(String),
    /// Terminal event.
    Finished(Result<(), FirmwareError>),
}

/// Upload behaviour switches.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct UploadOptions {
    /// Allow flashing an image whose board id does not match (only for custom files).
    pub force_board_mismatch: bool,
    /// Skip the upload when the board already holds an identical image.
    pub skip_if_same: bool,
}

/// Bootloader session over a port.
pub struct Bootloader<P: Read + Write> {
    port: P,
    cfg: BootloaderConfig,
    info: Option<BoardInfo>,
}

fn timeout_or(e: std::io::Error, what: &'static str) -> FirmwareError {
    if e.kind() == std::io::ErrorKind::TimedOut {
        FirmwareError::Timeout(what)
    } else {
        FirmwareError::Io(e.to_string())
    }
}

fn u32_le(b: [u8; 4]) -> u32 {
    u32::from_le_bytes(b)
}

impl<P: Read + Write> Bootloader<P> {
    pub fn new(port: P, cfg: BootloaderConfig) -> Self {
        Self {
            port,
            cfg,
            info: None,
        }
    }

    /// Board info from the last successful [`identify`](Self::identify).
    pub fn info(&self) -> Option<&BoardInfo> {
        self.info.as_ref()
    }

    /// Give the port back.
    pub fn into_inner(self) -> P {
        self.port
    }

    fn send(&mut self, bytes: &[u8]) -> Result<(), FirmwareError> {
        write_all_flush(&mut self.port, bytes).map_err(FirmwareError::from)
    }

    fn recv_u32(&mut self, timeout: Duration, what: &'static str) -> Result<u32, FirmwareError> {
        // An unsupported request answers INSYNC INVALID instead of a value: check the first two bytes first.
        let mut b = [0u8; 4];
        let (head, tail) = b.split_at_mut(2);
        read_exact_timeout(&mut self.port, head, timeout).map_err(|e| timeout_or(e, what))?;
        if head[0] == code::INSYNC && head[1] == code::INVALID {
            return Err(FirmwareError::Invalid(what));
        }
        read_exact_timeout(&mut self.port, tail, timeout).map_err(|e| timeout_or(e, what))?;
        Ok(u32_le(b))
    }

    fn get_sync(&mut self, timeout: Duration, what: &'static str) -> Result<(), FirmwareError> {
        let c = read_byte(&mut self.port, timeout).map_err(|e| timeout_or(e, what))?;
        if c != code::INSYNC {
            return Err(FirmwareError::Protocol(format!(
                "{what}: unexpected 0x{c:02X} instead of INSYNC"
            )));
        }
        let c = read_byte(&mut self.port, timeout).map_err(|e| timeout_or(e, what))?;
        match c {
            code::OK => Ok(()),
            code::INVALID => Err(FirmwareError::Invalid(what)),
            code::FAILED => Err(FirmwareError::Failed(what)),
            code::BAD_SILICON_REV => Err(FirmwareError::Protocol(format!(
                "{what}: bad silicon revision"
            ))),
            other => Err(FirmwareError::Protocol(format!(
                "{what}: unexpected 0x{other:02X} instead of OK"
            ))),
        }
    }

    /// GET_SYNC with retries; discards stale input first.
    pub fn sync(&mut self) -> Result<(), FirmwareError> {
        let mut last = FirmwareError::Timeout("sync");
        for _ in 0..self.cfg.sync_attempts.max(1) {
            let _ = drain_input(&mut self.port);
            self.send(&[code::GET_SYNC, code::EOC])?;
            match self.get_sync(self.cfg.sync_timeout, "sync") {
                Ok(()) => return Ok(()),
                Err(e) => last = e,
            }
        }
        Err(last)
    }

    /// GET_DEVICE for one [`info`] parameter.
    pub fn get_info(&mut self, param: u8) -> Result<u32, FirmwareError> {
        self.send(&[code::GET_DEVICE, param, code::EOC])?;
        let v = self.recv_u32(self.cfg.sync_timeout, "get_device")?;
        self.get_sync(self.cfg.sync_timeout, "get_device")?;
        Ok(v)
    }

    fn get_chip(&mut self) -> Result<u32, FirmwareError> {
        self.send(&[code::GET_CHIP, code::EOC])?;
        let v = self.recv_u32(self.cfg.sync_timeout, "get_chip")?;
        self.get_sync(self.cfg.sync_timeout, "get_chip")?;
        Ok(v)
    }

    fn get_chip_des(&mut self) -> Result<String, FirmwareError> {
        self.send(&[code::GET_CHIP_DES, code::EOC])?;
        let len = self.recv_u32(self.cfg.sync_timeout, "get_chip_des")? as usize;
        if len > 256 {
            return Err(FirmwareError::Protocol(format!(
                "chip description length {len}"
            )));
        }
        let mut buf = vec![0u8; len];
        read_exact_timeout(&mut self.port, &mut buf, self.cfg.sync_timeout)
            .map_err(|e| timeout_or(e, "get_chip_des"))?;
        self.get_sync(self.cfg.sync_timeout, "get_chip_des")?;
        Ok(String::from_utf8_lossy(&buf)
            .trim_end_matches('\0')
            .to_string())
    }

    fn get_sn(&mut self) -> Result<String, FirmwareError> {
        let mut sn = String::new();
        for addr in [0u32, 4, 8] {
            let mut cmd = vec![code::GET_SN];
            cmd.extend_from_slice(&addr.to_le_bytes());
            cmd.push(code::EOC);
            self.send(&cmd)?;
            let mut b = [0u8; 4];
            read_exact_timeout(&mut self.port, &mut b, self.cfg.sync_timeout)
                .map_err(|e| timeout_or(e, "get_sn"))?;
            self.get_sync(self.cfg.sync_timeout, "get_sn")?;
            for x in b {
                sn.push_str(&format!("{x:02X}"));
            }
        }
        Ok(sn)
    }

    /// Sync and read board identity. Optional rev ≥ 5 queries that fail are tolerated (resync and continue).
    pub fn identify(&mut self) -> Result<BoardInfo, FirmwareError> {
        self.sync()?;
        let bl_rev = self.get_info(info::BL_REV)?;
        if !(BL_REV_MIN..=BL_REV_MAX).contains(&bl_rev) {
            return Err(FirmwareError::BootloaderRev(bl_rev));
        }
        let mut bi = BoardInfo {
            bl_rev,
            board_id: self.get_info(info::BOARD_ID)?,
            board_rev: self.get_info(info::BOARD_REV)?,
            flash_size: self.get_info(info::FLASH_SIZE)?,
            ..Default::default()
        };
        if bl_rev >= 5 {
            match self.get_chip() {
                Ok(c) => bi.chip_id = Some(c),
                Err(_) => self.sync()?,
            }
            match self.get_chip_des() {
                Ok(d) => bi.chip_desc = Some(d),
                Err(_) => self.sync()?,
            }
            match self.get_sn() {
                Ok(s) => bi.serial = Some(s),
                Err(_) => self.sync()?,
            }
            match self.get_info(info::EXTF_SIZE) {
                Ok(s) => bi.extf_size = s,
                Err(_) => self.sync()?,
            }
        }
        self.info = Some(bi.clone());
        Ok(bi)
    }

    /// Full chip erase (sync + BL_REV first, working around an old bootloader bug).
    pub fn erase(&mut self) -> Result<(), FirmwareError> {
        self.sync()?;
        self.get_info(info::BL_REV)?;
        self.send(&[code::CHIP_ERASE, code::EOC])?;
        self.get_sync(self.cfg.erase_timeout, "erase")
    }

    /// Program `data` (multiple of 4 bytes) in PROG_MULTI chunks.
    pub fn program(
        &mut self,
        data: &[u8],
        progress: &mut dyn FnMut(f32),
        cancel: &AtomicBool,
    ) -> Result<(), FirmwareError> {
        self.program_chunks(code::PROG_MULTI, data, progress, cancel, "program")
    }

    fn program_chunks(
        &mut self,
        op: u8,
        data: &[u8],
        progress: &mut dyn FnMut(f32),
        cancel: &AtomicBool,
        what: &'static str,
    ) -> Result<(), FirmwareError> {
        let total = data.chunks(PROG_MULTI_MAX).count().max(1);
        for (i, chunk) in data.chunks(PROG_MULTI_MAX).enumerate() {
            if cancel.load(Ordering::Relaxed) {
                return Err(FirmwareError::Cancelled);
            }
            let mut cmd = Vec::with_capacity(chunk.len() + 3);
            cmd.push(op);
            cmd.push(chunk.len() as u8);
            cmd.extend_from_slice(chunk);
            cmd.push(code::EOC);
            self.send(&cmd)?;
            self.get_sync(self.cfg.sync_timeout, what)?;
            progress((i + 1) as f32 / total as f32);
        }
        Ok(())
    }

    /// GET_CRC: CRC of the whole internal flash.
    pub fn get_crc(&mut self) -> Result<u32, FirmwareError> {
        self.send(&[code::GET_CRC, code::EOC])?;
        let v = self.recv_u32(self.cfg.crc_timeout, "get_crc")?;
        self.get_sync(self.cfg.sync_timeout, "get_crc")?;
        Ok(v)
    }

    /// Compare the board's CRC against the image (requires `identify` for the flash size).
    pub fn verify(&mut self, fw: &FirmwareImage) -> Result<(), FirmwareError> {
        let flash = self.info.as_ref().map(|i| i.flash_size).unwrap_or(0);
        let expected = fw.crc(flash);
        let actual = self.get_crc()?;
        if expected != actual {
            return Err(FirmwareError::CrcMismatch { expected, actual });
        }
        Ok(())
    }

    /// Erase `size` bytes of external flash; the bootloader streams percent bytes before the final sync.
    pub fn extf_erase(
        &mut self,
        size: u32,
        progress: &mut dyn FnMut(f32),
    ) -> Result<(), FirmwareError> {
        self.sync()?;
        self.get_info(info::BL_REV)?;
        let mut cmd = vec![code::EXTF_ERASE];
        cmd.extend_from_slice(&size.to_le_bytes());
        cmd.push(code::EOC);
        self.send(&cmd)?;
        self.get_sync(self.cfg.sync_timeout, "extf_erase")?;
        let deadline = Instant::now() + self.cfg.extf_timeout;
        let mut last = 0u8;
        while last < 95 {
            let remaining = deadline.saturating_duration_since(Instant::now());
            let pct =
                read_byte(&mut self.port, remaining).map_err(|e| timeout_or(e, "extf_erase"))?;
            if pct > 100 {
                return Err(FirmwareError::Protocol(format!(
                    "extf erase progress {pct}"
                )));
            }
            if pct != last {
                last = pct;
                progress(f32::from(pct) / 100.0);
            }
        }
        let remaining = deadline.saturating_duration_since(Instant::now());
        self.get_sync(remaining, "extf_erase")?;
        progress(1.0);
        Ok(())
    }

    /// Program external flash.
    pub fn extf_program(
        &mut self,
        data: &[u8],
        progress: &mut dyn FnMut(f32),
        cancel: &AtomicBool,
    ) -> Result<(), FirmwareError> {
        self.program_chunks(
            code::EXTF_PROG_MULTI,
            data,
            progress,
            cancel,
            "extf_program",
        )
    }

    /// EXTF_GET_CRC over the first `size` bytes of external flash.
    pub fn extf_get_crc(&mut self, size: u32) -> Result<u32, FirmwareError> {
        let mut cmd = vec![code::EXTF_GET_CRC];
        cmd.extend_from_slice(&size.to_le_bytes());
        cmd.push(code::EOC);
        self.send(&cmd)?;
        let v = self.recv_u32(self.cfg.extf_timeout, "extf_get_crc")?;
        self.get_sync(self.cfg.sync_timeout, "extf_get_crc")?;
        Ok(v)
    }

    /// True if the board already holds this exact image (internal and, if present, external).
    pub fn is_same_firmware(&mut self, fw: &FirmwareImage) -> Result<bool, FirmwareError> {
        let Some(bi) = self.info.clone() else {
            return Ok(false);
        };
        if bi.bl_rev < 3 {
            return Ok(false);
        }
        self.sync()?;
        let mut same = true;
        if bi.flash_size > 0 && !fw.image.is_empty() {
            same &= self.get_crc()? == fw.crc(bi.flash_size);
        }
        if bi.extf_size > 0 && fw.extf_image_size > 0 {
            same &= self.extf_get_crc(fw.extf_image_size as u32)? == fw.extf_crc();
        }
        Ok(same)
    }

    /// Bootloader rev 2 verification: CHIP_VERIFY then read the flash back in READ_MULTI chunks and compare.
    pub fn verify_v2(
        &mut self,
        fw: &FirmwareImage,
        progress: &mut dyn FnMut(f32),
        cancel: &AtomicBool,
    ) -> Result<(), FirmwareError> {
        self.send(&[code::CHIP_VERIFY, code::EOC])?;
        self.get_sync(self.cfg.sync_timeout, "chip_verify")?;
        let total = fw.image.chunks(READ_MULTI_MAX).count().max(1);
        for (i, chunk) in fw.image.chunks(READ_MULTI_MAX).enumerate() {
            if cancel.load(Ordering::Relaxed) {
                return Err(FirmwareError::Cancelled);
            }
            self.send(&[code::READ_MULTI, chunk.len() as u8, code::EOC])?;
            let mut got = vec![0u8; chunk.len()];
            read_exact_timeout(&mut self.port, &mut got, self.cfg.sync_timeout)
                .map_err(|e| timeout_or(e, "read_multi"))?;
            if got != chunk {
                let pos = got.iter().zip(chunk).position(|(a, b)| a != b).unwrap_or(0);
                return Err(FirmwareError::VerifyMismatch {
                    offset: i * READ_MULTI_MAX + pos,
                });
            }
            self.get_sync(self.cfg.sync_timeout, "read_multi")?;
            progress((i + 1) as f32 / total as f32);
        }
        Ok(())
    }

    /// SET_BAUD: ask the bootloader to switch its UART baud rate. After `Ok`, reopen/reconfigure the port at
    /// `baud` and call [`sync`](Self::sync). (USB CDC bootloaders ignore the rate.)
    pub fn set_baud(&mut self, baud: u32) -> Result<(), FirmwareError> {
        let mut cmd = vec![code::SET_BAUD];
        cmd.extend_from_slice(&baud.to_le_bytes());
        cmd.push(code::EOC);
        self.send(&cmd)?;
        self.get_sync(self.cfg.sync_timeout, "set_baud")
    }

    /// Read the 512-byte OTP area (GET_OTP, 4 bytes at a time). Display only — see [`OtpInfo`].
    pub fn read_otp(&mut self) -> Result<Vec<u8>, FirmwareError> {
        let mut out = Vec::with_capacity(OTP_SIZE);
        for addr in (0..OTP_SIZE as u32).step_by(4) {
            let mut cmd = vec![code::GET_OTP];
            cmd.extend_from_slice(&addr.to_le_bytes());
            cmd.push(code::EOC);
            self.send(&cmd)?;
            let mut b = [0u8; 4];
            read_exact_timeout(&mut self.port, &mut b, self.cfg.sync_timeout)
                .map_err(|e| timeout_or(e, "get_otp"))?;
            self.get_sync(self.cfg.sync_timeout, "get_otp")?;
            out.extend_from_slice(&b);
        }
        Ok(out)
    }

    /// REBOOT (no reply expected). Errors are ignored like the reference implementation.
    pub fn reboot(&mut self) {
        let _ = self.send(&[code::REBOOT, code::EOC]);
        let _ = drain_input(&mut self.port);
    }

    /// Check that `fw` may be flashed onto the identified board.
    pub fn check_compatible(
        &self,
        fw: &FirmwareImage,
        opts: UploadOptions,
    ) -> Result<(), FirmwareError> {
        let Some(bi) = &self.info else {
            return Err(FirmwareError::Protocol("board not identified".into()));
        };
        if let Some(fid) = fw.board_id {
            // board 33 (Pixhawk 1M variant) accepts fmuv2 (9) images.
            let compatible = fid == bi.board_id || (bi.board_id == 33 && fid == 9);
            if !compatible && !opts.force_board_mismatch {
                return Err(FirmwareError::BoardMismatch {
                    firmware: fid,
                    board: bi.board_id,
                });
            }
        }
        if bi.flash_size != 0 && fw.image_size > bi.flash_size as usize {
            return Err(FirmwareError::DoesNotFit {
                image: fw.image_size,
                flash: bi.flash_size,
            });
        }
        if bi.extf_size != 0 && fw.extf_image_size > bi.extf_size as usize {
            return Err(FirmwareError::DoesNotFit {
                image: fw.extf_image_size,
                flash: bi.extf_size,
            });
        }
        if fw.extf_image_size > 0 && bi.extf_size == 0 {
            return Err(FirmwareError::Protocol(
                "image has external-flash data but board has no external flash".into(),
            ));
        }
        Ok(())
    }

    /// Full flow: identify, compatibility check, erase, (extf erase/program/verify), program, verify, reboot.
    pub fn upload(
        &mut self,
        fw: &FirmwareImage,
        opts: UploadOptions,
        events: &mut dyn FnMut(FlashEvent),
        cancel: &AtomicBool,
    ) -> Result<(), FirmwareError> {
        events(FlashEvent::Stage(FlashStage::Identify));
        let bi = self.identify()?;
        events(FlashEvent::Identified(bi.clone()));
        events(FlashEvent::Log(format!(
            "board {} rev {} bootloader v{} flash {} extf {}",
            bi.board_id, bi.board_rev, bi.bl_rev, bi.flash_size, bi.extf_size
        )));
        self.check_compatible(fw, opts)?;
        if opts.skip_if_same && self.is_same_firmware(fw)? {
            events(FlashEvent::Log(
                "board already has this firmware; skipping".into(),
            ));
            self.reboot();
            return Ok(());
        }
        if cancel.load(Ordering::Relaxed) {
            return Err(FirmwareError::Cancelled);
        }
        if !fw.image.is_empty() {
            events(FlashEvent::Stage(FlashStage::Erase));
            self.erase()?;
        }
        if fw.extf_image_size > 0 {
            events(FlashEvent::Stage(FlashStage::ExtfErase));
            self.extf_erase(fw.extf_image_size as u32, &mut |f| {
                events(FlashEvent::Progress {
                    stage: FlashStage::ExtfErase,
                    fraction: f,
                })
            })?;
            events(FlashEvent::Stage(FlashStage::ExtfProgram));
            self.extf_program(
                &fw.extf_image,
                &mut |f| {
                    events(FlashEvent::Progress {
                        stage: FlashStage::ExtfProgram,
                        fraction: f,
                    })
                },
                cancel,
            )?;
            events(FlashEvent::Stage(FlashStage::ExtfVerify));
            let expected = fw.extf_crc();
            let actual = self.extf_get_crc(fw.extf_image_size as u32)?;
            if expected != actual {
                return Err(FirmwareError::CrcMismatch { expected, actual });
            }
        }
        if !fw.image.is_empty() {
            events(FlashEvent::Stage(FlashStage::Program));
            self.program(
                &fw.image,
                &mut |f| {
                    events(FlashEvent::Progress {
                        stage: FlashStage::Program,
                        fraction: f,
                    })
                },
                cancel,
            )?;
            events(FlashEvent::Stage(FlashStage::Verify));
            if bi.bl_rev == 2 {
                self.verify_v2(
                    fw,
                    &mut |f| {
                        events(FlashEvent::Progress {
                            stage: FlashStage::Verify,
                            fraction: f,
                        })
                    },
                    cancel,
                )?;
            } else {
                self.verify(fw)?;
            }
        }
        events(FlashEvent::Stage(FlashStage::Reboot));
        self.reboot();
        Ok(())
    }
}

/// Size of the OTP area read by [`Bootloader::read_otp`].
pub const OTP_SIZE: usize = 512;

/// Parsed OTP block (Pixhawk/3DR layout): 4-byte header, id type, USB VID/PID, 19 reserved bytes, then a
/// 128-byte certificate-of-authenticity signature over the MCU serial. Shown to the user; not verified.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct OtpInfo {
    pub header: [u8; 4],
    pub id_type: u8,
    pub vid: u32,
    pub pid: u32,
    /// Hex of the 128-byte signature (empty when the area is blank).
    pub signature_hex: String,
    /// All bytes 0xFF (never programmed).
    pub blank: bool,
}

impl OtpInfo {
    /// Parse an OTP dump (at least 160 bytes).
    pub fn parse(otp: &[u8]) -> Option<OtpInfo> {
        let b = otp.get(..160)?;
        let blank = otp.iter().all(|x| *x == 0xff);
        let u = |o: usize| u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
        let sig = &b[32..160];
        Some(OtpInfo {
            header: [b[0], b[1], b[2], b[3]],
            id_type: b[4],
            vid: u(5),
            pid: u(9),
            signature_hex: if blank {
                String::new()
            } else {
                sig.iter().map(|x| format!("{x:02x}")).collect()
            },
            blank,
        })
    }

    /// Header reads `PX4\0`.
    pub fn has_px4_header(&self) -> bool {
        &self.header == b"PX4\0"
    }
}

/// Handle to a background upload.
pub struct FlashJob {
    pub events: Receiver<FlashEvent>,
    cancel: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
}

impl FlashJob {
    /// Request cancellation (takes effect between chunks; never mid-erase).
    pub fn cancel(&self) {
        self.cancel.store(true, Ordering::Relaxed);
    }

    /// Wait for the worker to exit.
    pub fn join(mut self) {
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

/// Run [`Bootloader::upload`] on a worker thread. The last event is always `FlashEvent::Finished`.
pub fn spawn_upload<P>(
    port: P,
    fw: FirmwareImage,
    cfg: BootloaderConfig,
    opts: UploadOptions,
) -> FlashJob
where
    P: Read + Write + Send + 'static,
{
    let (tx, rx): (Sender<FlashEvent>, Receiver<FlashEvent>) = crossbeam_channel::unbounded();
    let cancel = Arc::new(AtomicBool::new(false));
    let c2 = cancel.clone();
    let handle = std::thread::Builder::new()
        .name("mp-hw-flash".into())
        .spawn(move || {
            let mut bl = Bootloader::new(port, cfg);
            let r = bl.upload(
                &fw,
                opts,
                &mut |e| {
                    let _ = tx.send(e);
                },
                &c2,
            );
            let _ = tx.send(FlashEvent::Finished(r));
        });
    match handle {
        Ok(h) => FlashJob {
            events: rx,
            cancel,
            handle: Some(h),
        },
        Err(e) => {
            let (tx, rx) = crossbeam_channel::unbounded();
            let _ = tx.send(FlashEvent::Finished(Err(FirmwareError::Io(format!(
                "spawn: {e}"
            )))));
            FlashJob {
                events: rx,
                cancel,
                handle: None,
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fakes::FakeBootloader;
    use crate::firmware::encode_apj;
    use crate::firmware::parse_apj;

    fn cfg() -> BootloaderConfig {
        BootloaderConfig {
            sync_timeout: Duration::from_millis(30),
            erase_timeout: Duration::from_millis(100),
            crc_timeout: Duration::from_millis(100),
            extf_timeout: Duration::from_millis(200),
            sync_attempts: 2,
        }
    }

    fn image(n: usize, board: u32) -> FirmwareImage {
        let data: Vec<u8> = (0..n).map(|i| (i * 31 + 7) as u8).collect();
        parse_apj(encode_apj(board, &data, &[]).as_bytes()).unwrap()
    }

    #[test]
    fn identify_reads_all_fields() {
        let mut bl = Bootloader::new(FakeBootloader::new(140, 0x20000), cfg());
        let bi = bl.identify().unwrap();
        assert_eq!(bi.board_id, 140);
        assert_eq!(bi.flash_size, 0x20000);
        assert_eq!(bi.bl_rev, 5);
        assert_eq!(bi.chip_desc.as_deref(), Some("STM32H7x"));
        assert_eq!(bi.serial.as_ref().map(|s| s.len()), Some(24));
        assert_eq!(bi.extf_size, 0);
        assert_eq!(bl.info(), Some(&bi));
    }

    #[test]
    fn full_upload_programs_and_verifies() {
        let fw = image(5000, 140);
        let mut bl = Bootloader::new(FakeBootloader::new(140, 0x4000), cfg());
        let mut events = Vec::new();
        bl.upload(
            &fw,
            UploadOptions::default(),
            &mut |e| events.push(e),
            &AtomicBool::new(false),
        )
        .unwrap();
        let fake = bl.into_inner();
        assert!(fake.rebooted);
        assert_eq!(&fake.flash[..fw.image.len()], &fw.image[..]);
        assert!(fake.flash[fw.image.len()..].iter().all(|b| *b == 0xff));
        assert!(events.contains(&FlashEvent::Stage(FlashStage::Verify)));
        let last_prog = events
            .iter()
            .filter_map(|e| match e {
                FlashEvent::Progress {
                    stage: FlashStage::Program,
                    fraction,
                } => Some(*fraction),
                _ => None,
            })
            .next_back()
            .unwrap();
        assert_eq!(last_prog, 1.0);
    }

    #[test]
    fn upload_with_external_flash() {
        let ext: Vec<u8> = (0..700u32).map(|i| i as u8).collect();
        let fw = parse_apj(encode_apj(1013, &[1u8; 300], &ext).as_bytes()).unwrap();
        let mut fake = FakeBootloader::new(1013, 0x2000);
        fake.extf_size = 0x1000;
        fake.extf = vec![0u8; 0x1000];
        let mut bl = Bootloader::new(fake, cfg());
        let mut stages = Vec::new();
        bl.upload(
            &fw,
            UploadOptions::default(),
            &mut |e| stages.push(e),
            &AtomicBool::new(false),
        )
        .unwrap();
        assert!(stages.contains(&FlashEvent::Stage(FlashStage::ExtfVerify)));
        assert!(stages.contains(&FlashEvent::Progress {
            stage: FlashStage::ExtfErase,
            fraction: 1.0
        }));
        let fake = bl.into_inner();
        assert_eq!(&fake.extf[..700], &ext[..]);
    }

    #[test]
    fn rejects_board_mismatch_and_oversize() {
        let mut bl = Bootloader::new(FakeBootloader::new(9, 0x1000), cfg());
        let err = bl.upload(
            &image(100, 140),
            UploadOptions::default(),
            &mut |_| {},
            &AtomicBool::new(false),
        );
        assert_eq!(
            err,
            Err(FirmwareError::BoardMismatch {
                firmware: 140,
                board: 9
            })
        );
        let err = bl.upload(
            &image(0x2000, 9),
            UploadOptions::default(),
            &mut |_| {},
            &AtomicBool::new(false),
        );
        assert!(matches!(err, Err(FirmwareError::DoesNotFit { .. })));
        // forced mismatch works
        let forced = UploadOptions {
            force_board_mismatch: true,
            ..Default::default()
        };
        bl.upload(
            &image(100, 140),
            forced,
            &mut |_| {},
            &AtomicBool::new(false),
        )
        .unwrap();
        // board 33 accepts fmuv2 (9) images
        let mut bl = Bootloader::new(FakeBootloader::new(33, 0x1000), cfg());
        bl.upload(
            &image(100, 9),
            UploadOptions::default(),
            &mut |_| {},
            &AtomicBool::new(false),
        )
        .unwrap();
        // extf image on a board without external flash
        let fw = parse_apj(encode_apj(9, &[1; 8], &[2; 8]).as_bytes()).unwrap();
        let mut bl = Bootloader::new(FakeBootloader::new(9, 0x1000), cfg());
        assert!(matches!(
            bl.upload(
                &fw,
                UploadOptions::default(),
                &mut |_| {},
                &AtomicBool::new(false)
            ),
            Err(FirmwareError::Protocol(_))
        ));
        let bl = Bootloader::new(FakeBootloader::new(9, 0x1000), cfg());
        assert!(bl.check_compatible(&fw, UploadOptions::default()).is_err());
    }

    #[test]
    fn crc_mismatch_detected() {
        let mut fake = FakeBootloader::new(140, 0x1000);
        fake.corrupt_crc = true;
        let mut bl = Bootloader::new(fake, cfg());
        let r = bl.upload(
            &image(64, 140),
            UploadOptions::default(),
            &mut |_| {},
            &AtomicBool::new(false),
        );
        assert!(matches!(r, Err(FirmwareError::CrcMismatch { .. })));
    }

    #[test]
    fn silent_board_times_out_and_old_bootloader_rejected() {
        let mut fake = FakeBootloader::new(140, 0x1000);
        fake.silent = true;
        let mut bl = Bootloader::new(fake, cfg());
        assert_eq!(bl.identify(), Err(FirmwareError::Timeout("sync")));
        let mut fake = FakeBootloader::new(140, 0x1000);
        fake.bl_rev = 1;
        let mut bl = Bootloader::new(fake, cfg());
        assert_eq!(bl.identify(), Err(FirmwareError::BootloaderRev(1)));
        let mut fake = FakeBootloader::new(140, 0x1000);
        fake.bl_rev = 2;
        fake.corrupt_crc = true; // rev 2 must not rely on GET_CRC
        let mut bl = Bootloader::new(fake, cfg());
        let fw = image(600, 140);
        let mut ev = Vec::new();
        bl.upload(
            &fw,
            UploadOptions::default(),
            &mut |e| ev.push(e),
            &AtomicBool::new(false),
        )
        .unwrap();
        assert!(ev.contains(&FlashEvent::Progress {
            stage: FlashStage::Verify,
            fraction: 1.0
        }));
        assert_eq!(&bl.into_inner().flash[..600], &fw.image[..600]);
    }

    #[test]
    fn verify_v2_detects_mismatch() {
        let mut fake = FakeBootloader::new(140, 0x1000);
        fake.bl_rev = 2;
        let mut bl = Bootloader::new(fake, cfg());
        bl.identify().unwrap();
        // flash is erased, image is not → mismatch at offset 0
        let r = bl.verify_v2(&image(300, 140), &mut |_| {}, &AtomicBool::new(false));
        assert_eq!(r, Err(FirmwareError::VerifyMismatch { offset: 0 }));
        bl.sync().unwrap();
        assert_eq!(
            bl.verify_v2(&image(8, 140), &mut |_| {}, &AtomicBool::new(true)),
            Err(FirmwareError::Cancelled)
        );
    }

    #[test]
    fn set_baud_and_otp() {
        let mut fake = FakeBootloader::new(140, 0x1000);
        fake.otp[..4].copy_from_slice(b"PX4\0");
        fake.otp[4] = 1;
        fake.otp[5..9].copy_from_slice(&0x26acu32.to_le_bytes());
        fake.otp[9..13].copy_from_slice(&0x11u32.to_le_bytes());
        fake.otp[32] = 0xab;
        let mut bl = Bootloader::new(fake, cfg());
        bl.sync().unwrap();
        bl.set_baud(921_600).unwrap();
        let otp = bl.read_otp().unwrap();
        assert_eq!(otp.len(), OTP_SIZE);
        let info = OtpInfo::parse(&otp).unwrap();
        assert!(info.has_px4_header());
        assert_eq!((info.id_type, info.vid, info.pid), (1, 0x26ac, 0x11));
        assert!(info.signature_hex.starts_with("ab"));
        assert!(!info.blank);
        assert_eq!(bl.into_inner().baud, Some(921_600));
        let blank = OtpInfo::parse(&[0xff; 512]).unwrap();
        assert!(blank.blank && blank.signature_hex.is_empty() && !blank.has_px4_header());
        assert!(OtpInfo::parse(&[0; 10]).is_none());
    }

    #[test]
    fn erase_failure_and_invalid_reported() {
        let mut fake = FakeBootloader::new(140, 0x1000);
        fake.fail_erase = true;
        let mut bl = Bootloader::new(fake, cfg());
        bl.identify().unwrap();
        assert_eq!(bl.erase(), Err(FirmwareError::Failed("erase")));
        // unknown GET_DEVICE param → INVALID
        assert_eq!(bl.get_info(99), Err(FirmwareError::Invalid("get_device")));
        // non-multiple-of-4 programming → INVALID
        bl.sync().unwrap();
        assert_eq!(
            bl.program(&[1, 2, 3], &mut |_| {}, &AtomicBool::new(false)),
            Err(FirmwareError::Invalid("program"))
        );
    }

    #[test]
    fn same_firmware_detection_and_skip() {
        let fw = image(400, 140);
        let mut bl = Bootloader::new(FakeBootloader::new(140, 0x1000), cfg());
        assert!(!bl.is_same_firmware(&fw).unwrap()); // not identified yet
        bl.upload(
            &fw,
            UploadOptions::default(),
            &mut |_| {},
            &AtomicBool::new(false),
        )
        .unwrap();
        let mut fake = bl.into_inner();
        fake.rebooted = false;
        let mut bl = Bootloader::new(fake, cfg());
        bl.identify().unwrap();
        assert!(bl.is_same_firmware(&fw).unwrap());
        let opts = UploadOptions {
            skip_if_same: true,
            ..Default::default()
        };
        let mut logs = Vec::new();
        bl.upload(&fw, opts, &mut |e| logs.push(e), &AtomicBool::new(false))
            .unwrap();
        assert!(
            logs.iter()
                .any(|e| matches!(e, FlashEvent::Log(l) if l.contains("skipping")))
        );
        assert!(!logs.contains(&FlashEvent::Stage(FlashStage::Erase)));
    }

    #[test]
    fn cancel_stops_programming() {
        let mut bl = Bootloader::new(FakeBootloader::new(140, 0x4000), cfg());
        let cancel = AtomicBool::new(true);
        assert_eq!(
            bl.upload(
                &image(1000, 140),
                UploadOptions::default(),
                &mut |_| {},
                &cancel
            ),
            Err(FirmwareError::Cancelled)
        );
        bl.sync().unwrap();
        assert_eq!(
            bl.program(&[0; 8], &mut |_| {}, &cancel),
            Err(FirmwareError::Cancelled)
        );
    }

    #[test]
    fn spawned_upload_streams_events() {
        let job = spawn_upload(
            FakeBootloader::new(140, 0x2000),
            image(3000, 140),
            cfg(),
            UploadOptions::default(),
        );
        let mut finished = None;
        while let Ok(e) = job.events.recv_timeout(Duration::from_secs(5)) {
            if let FlashEvent::Finished(r) = e {
                finished = Some(r);
                break;
            }
        }
        assert_eq!(finished, Some(Ok(())));
        job.cancel();
        job.join();
    }

    #[test]
    fn reboot_ignores_errors() {
        let mut bl = Bootloader::new(FakeBootloader::new(140, 0x1000), cfg());
        bl.reboot();
        assert!(bl.into_inner().rebooted);
        let bl = Bootloader::new(FakeBootloader::new(140, 0x1000), cfg());
        assert!(
            bl.check_compatible(&image(8, 140), UploadOptions::default())
                .is_err()
        ); // not identified
    }
}
