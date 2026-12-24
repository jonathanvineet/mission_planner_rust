//! In-memory PX4/ArduPilot bootloader that implements `Read + Write`.

use std::collections::VecDeque;
use std::io::{self, ErrorKind, Read, Write};

use crate::firmware::bootloader::{code, info};
use crate::firmware::crc::crc32_update;

/// Simulated bootloader. Writes are parsed as commands; replies are queued for reads. Reads with nothing
/// queued fail with `TimedOut`, like a serial port with a read timeout.
#[derive(Debug, Clone)]
pub struct FakeBootloader {
    pub bl_rev: u32,
    pub board_id: u32,
    pub board_rev: u32,
    pub flash: Vec<u8>,
    pub extf_size: u32,
    pub extf: Vec<u8>,
    pub chip_id: u32,
    pub chip_desc: String,
    pub serial: [u8; 12],
    /// Report a wrong CRC.
    pub corrupt_crc: bool,
    /// Answer CHIP_ERASE with FAILED.
    pub fail_erase: bool,
    /// Never answer anything.
    pub silent: bool,
    /// Set once REBOOT is received.
    pub rebooted: bool,
    /// Number of commands processed.
    pub commands: usize,
    /// 512-byte OTP area returned by GET_OTP.
    pub otp: Vec<u8>,
    /// Last SET_BAUD value.
    pub baud: Option<u32>,
    read_addr: usize,
    prog_addr: usize,
    extf_addr: usize,
    input: Vec<u8>,
    output: VecDeque<u8>,
}

impl FakeBootloader {
    /// A rev-5 bootloader with `flash_size` bytes of (erased) internal flash and no external flash.
    pub fn new(board_id: u32, flash_size: u32) -> Self {
        Self {
            bl_rev: 5,
            board_id,
            board_rev: 0,
            flash: vec![0xff; flash_size as usize],
            extf_size: 0,
            extf: Vec::new(),
            chip_id: 0x2003_6450,
            chip_desc: "STM32H7x".into(),
            serial: [
                0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80, 0x90, 0xa0, 0xb0, 0xc0,
            ],
            corrupt_crc: false,
            fail_erase: false,
            silent: false,
            rebooted: false,
            commands: 0,
            otp: vec![0xff; 512],
            baud: None,
            read_addr: 0,
            prog_addr: 0,
            extf_addr: 0,
            input: Vec::new(),
            output: VecDeque::new(),
        }
    }

    fn ok(&mut self) {
        self.output.extend([code::INSYNC, code::OK]);
    }

    fn invalid(&mut self) {
        self.output.extend([code::INSYNC, code::INVALID]);
    }

    fn u32(&mut self, v: u32) {
        self.output.extend(v.to_le_bytes());
    }

    /// Number of bytes the command at the front of `input` needs, or None if unknown opcode.
    fn needed(&self) -> Option<usize> {
        let op = *self.input.first()?;
        Some(match op {
            code::GET_SYNC
            | code::CHIP_ERASE
            | code::GET_CRC
            | code::GET_CHIP
            | code::GET_CHIP_DES
            | code::REBOOT => 2,
            code::GET_DEVICE | code::READ_MULTI => 3,
            code::CHIP_VERIFY => 2,
            code::SET_BAUD | code::GET_OTP => 6,
            code::GET_SN | code::EXTF_ERASE | code::EXTF_GET_CRC => 6,
            code::PROG_MULTI | code::EXTF_PROG_MULTI => match self.input.get(1) {
                Some(n) => usize::from(*n) + 3,
                None => return Some(usize::MAX),
            },
            _ => return None,
        })
    }

    fn process(&mut self) {
        loop {
            if self.input.is_empty() {
                return;
            }
            let Some(need) = self.needed() else {
                // unknown opcode: discard through the next EOC and report INVALID
                if let Some(p) = self.input.iter().position(|b| *b == code::EOC) {
                    self.input.drain(..=p);
                    self.invalid();
                    continue;
                }
                self.input.clear();
                return;
            };
            if self.input.len() < need {
                return;
            }
            let cmd: Vec<u8> = self.input.drain(..need).collect();
            self.commands += 1;
            if cmd.last() != Some(&code::EOC) {
                self.invalid();
                continue;
            }
            self.execute(&cmd);
        }
    }

    fn le(cmd: &[u8], at: usize) -> u32 {
        let mut b = [0u8; 4];
        for (i, x) in b.iter_mut().enumerate() {
            *x = cmd.get(at + i).copied().unwrap_or(0);
        }
        u32::from_le_bytes(b)
    }

    fn execute(&mut self, cmd: &[u8]) {
        let op = cmd.first().copied().unwrap_or(0);
        match op {
            code::GET_SYNC => self.ok(),
            code::GET_DEVICE => {
                let v = match cmd.get(1).copied().unwrap_or(0) {
                    info::BL_REV => Some(self.bl_rev),
                    info::BOARD_ID => Some(self.board_id),
                    info::BOARD_REV => Some(self.board_rev),
                    info::FLASH_SIZE => Some(self.flash.len() as u32),
                    info::EXTF_SIZE if self.bl_rev >= 5 => Some(self.extf_size),
                    _ => None,
                };
                match v {
                    Some(v) => {
                        self.u32(v);
                        self.ok();
                    }
                    None => self.invalid(),
                }
            }
            code::GET_CHIP => {
                let c = self.chip_id;
                self.u32(c);
                self.ok();
            }
            code::GET_CHIP_DES => {
                let d = self.chip_desc.clone().into_bytes();
                self.u32(d.len() as u32);
                self.output.extend(d);
                self.ok();
            }
            code::GET_SN => {
                let addr = Self::le(cmd, 1) as usize;
                let mut w = [0u8; 4];
                for (i, x) in w.iter_mut().enumerate() {
                    *x = self.serial.get(addr + i).copied().unwrap_or(0);
                }
                self.output.extend(w);
                self.ok();
            }
            code::CHIP_ERASE => {
                if self.fail_erase {
                    self.output.extend([code::INSYNC, code::FAILED]);
                } else {
                    self.flash.iter_mut().for_each(|b| *b = 0xff);
                    self.prog_addr = 0;
                    self.ok();
                }
            }
            code::PROG_MULTI | code::EXTF_PROG_MULTI => {
                let n = usize::from(cmd.get(1).copied().unwrap_or(0));
                let data = cmd.get(2..2 + n).unwrap_or(&[]).to_vec();
                let (mem, addr) = if op == code::PROG_MULTI {
                    (&mut self.flash, &mut self.prog_addr)
                } else {
                    (&mut self.extf, &mut self.extf_addr)
                };
                if n % 4 != 0 || *addr + n > mem.len() {
                    self.invalid();
                    return;
                }
                if let Some(dst) = mem.get_mut(*addr..*addr + n) {
                    dst.copy_from_slice(&data);
                }
                *addr += n;
                self.ok();
            }
            code::GET_CRC => {
                let mut crc = crc32_update(0, &self.flash);
                if self.corrupt_crc {
                    crc ^= 0xdead_beef;
                }
                self.u32(crc);
                self.ok();
            }
            code::EXTF_ERASE => {
                let size = Self::le(cmd, 1) as usize;
                if size > self.extf.len() {
                    self.invalid();
                    return;
                }
                self.extf.iter_mut().take(size).for_each(|b| *b = 0xff);
                self.extf_addr = 0;
                self.ok();
                self.output.extend([0u8, 30, 60, 90, 100]);
                self.ok();
            }
            code::EXTF_GET_CRC => {
                let size = (Self::le(cmd, 1) as usize).min(self.extf.len());
                let mut crc = crc32_update(0, self.extf.get(..size).unwrap_or(&[]));
                if self.corrupt_crc {
                    crc ^= 1;
                }
                self.u32(crc);
                self.ok();
            }
            code::REBOOT => self.rebooted = true,
            code::CHIP_VERIFY => {
                self.read_addr = 0;
                self.ok();
            }
            code::READ_MULTI => {
                let n = usize::from(cmd.get(1).copied().unwrap_or(0));
                let data: Vec<u8> = (0..n)
                    .map(|i| self.flash.get(self.read_addr + i).copied().unwrap_or(0xff))
                    .collect();
                self.read_addr += n;
                self.output.extend(data);
                self.ok();
            }
            code::SET_BAUD => {
                self.baud = Some(Self::le(cmd, 1));
                self.ok();
            }
            code::GET_OTP => {
                let addr = Self::le(cmd, 1) as usize;
                let w: Vec<u8> = (0..4)
                    .map(|i| self.otp.get(addr + i).copied().unwrap_or(0xff))
                    .collect();
                self.output.extend(w);
                self.ok();
            }
            _ => self.invalid(),
        }
    }
}

impl Read for FakeBootloader {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        if self.output.is_empty() {
            return Err(io::Error::new(ErrorKind::TimedOut, "no data"));
        }
        let n = buf.len().min(self.output.len());
        for (slot, b) in buf.iter_mut().zip(self.output.drain(..n)) {
            *slot = b;
        }
        Ok(n)
    }
}

impl Write for FakeBootloader {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        if !self.silent && !self.rebooted {
            self.input.extend_from_slice(buf);
            self.process();
        }
        Ok(buf.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn xfer(f: &mut FakeBootloader, cmd: &[u8]) -> Vec<u8> {
        f.write_all(cmd).unwrap();
        let mut out = vec![0u8; 512];
        match f.read(&mut out) {
            Ok(n) => out[..n].to_vec(),
            Err(_) => vec![],
        }
    }

    #[test]
    fn responds_to_basic_commands() {
        let mut f = FakeBootloader::new(9, 64);
        assert_eq!(
            xfer(&mut f, &[code::GET_SYNC, code::EOC]),
            vec![code::INSYNC, code::OK]
        );
        assert_eq!(
            xfer(&mut f, &[code::GET_DEVICE, info::BOARD_ID, code::EOC]),
            vec![9, 0, 0, 0, code::INSYNC, code::OK]
        );
        assert_eq!(
            xfer(&mut f, &[0x77, 1, code::EOC]),
            vec![code::INSYNC, code::INVALID]
        );
        assert_eq!(
            xfer(&mut f, &[code::GET_SYNC, 0x00]),
            vec![code::INSYNC, code::INVALID]
        );
        // split writes are reassembled
        f.write_all(&[code::PROG_MULTI, 4, 1]).unwrap();
        assert_eq!(
            xfer(&mut f, &[2, 3, 4, code::EOC]),
            vec![code::INSYNC, code::OK]
        );
        assert_eq!(&f.flash[..4], &[1, 2, 3, 4]);
        assert_eq!(xfer(&mut f, &[code::PROG_MULTI]), Vec::<u8>::new());
        assert_eq!(
            xfer(&mut f, &[4, 9, 9, 9, 9, code::EOC]),
            vec![code::INSYNC, code::OK]
        );
        assert!(f.commands >= 5);
        f.write_all(&[0x77, 0x01]).unwrap(); // unknown without EOC is dropped
        assert_eq!(xfer(&mut f, &[code::REBOOT, code::EOC]), Vec::<u8>::new());
        assert!(f.rebooted);
        f.flush().unwrap();
    }

    #[test]
    fn extf_commands() {
        let mut f = FakeBootloader::new(9, 64);
        f.extf = vec![0; 16];
        let mut cmd = vec![code::EXTF_ERASE];
        cmd.extend(99u32.to_le_bytes());
        cmd.push(code::EOC);
        assert_eq!(xfer(&mut f, &cmd), vec![code::INSYNC, code::INVALID]);
        let mut cmd = vec![code::EXTF_GET_CRC];
        cmd.extend(8u32.to_le_bytes());
        cmd.push(code::EOC);
        assert_eq!(xfer(&mut f, &cmd).len(), 6);
        assert_eq!(
            xfer(&mut f, &[code::EXTF_PROG_MULTI, 4, 1, 2, 3, 4, code::EOC]),
            vec![code::INSYNC, code::OK]
        );
        assert_eq!(
            xfer(&mut f, &[code::PROG_MULTI, 3, 1, 2, 3, code::EOC]),
            vec![code::INSYNC, code::INVALID]
        );
    }
}
