//! In-memory SiK radio bootloader.

use std::collections::{HashMap, VecDeque};
use std::io::{self, ErrorKind, Read, Write};

use crate::sik::uploader::code;

/// Fake SiK bootloader; flash is a sparse byte map (erased = absent = 0xFF).
#[derive(Debug, Clone)]
pub struct FakeSikBootloader {
    pub board_id: u8,
    pub freq: u8,
    pub flash: HashMap<u32, u8>,
    pub rebooted: bool,
    pub silent: bool,
    /// Flip a bit in every READ_MULTI reply.
    pub corrupt_reads: bool,
    addr: u32,
    input: Vec<u8>,
    output: VecDeque<u8>,
}

impl FakeSikBootloader {
    pub fn new(board_id: u8, freq: u8) -> Self {
        Self {
            board_id,
            freq,
            flash: HashMap::new(),
            rebooted: false,
            silent: false,
            corrupt_reads: false,
            addr: 0,
            input: Vec::new(),
            output: VecDeque::new(),
        }
    }

    fn banked(&self) -> bool {
        self.board_id & 0x80 != 0
    }

    fn ok(&mut self) {
        self.output.extend([code::INSYNC, code::OK]);
    }

    fn needed(&self) -> Option<usize> {
        Some(match *self.input.first()? {
            code::GET_SYNC | code::GET_DEVICE | code::CHIP_ERASE => 2,
            code::LOAD_ADDRESS => {
                if self.banked() {
                    5
                } else {
                    4
                }
            }
            code::READ_MULTI => 3,
            code::PROG_MULTI => usize::from(*self.input.get(1).unwrap_or(&0)) + 3,
            code::REBOOT => 1,
            _ => return None,
        })
    }

    fn process(&mut self) {
        while !self.input.is_empty() {
            let Some(n) = self.needed() else {
                self.input.remove(0);
                continue;
            };
            if self.input.len() < n
                || (self.input.first() == Some(&code::PROG_MULTI) && self.input.len() < 2)
            {
                return;
            }
            let cmd: Vec<u8> = self.input.drain(..n).collect();
            let op = cmd.first().copied().unwrap_or(0);
            if op != code::REBOOT && cmd.last() != Some(&code::EOC) {
                continue;
            }
            match op {
                code::GET_SYNC => self.ok(),
                code::GET_DEVICE => {
                    let (b, f) = (self.board_id, self.freq);
                    self.output.extend([b, f]);
                    self.ok();
                }
                code::CHIP_ERASE => {
                    self.flash.clear();
                    self.ok();
                }
                code::LOAD_ADDRESS => {
                    let g = |i: usize| u32::from(cmd.get(i).copied().unwrap_or(0));
                    self.addr = g(1) | (g(2) << 8) | if self.banked() { g(3) << 16 } else { 0 };
                    self.ok();
                }
                code::PROG_MULTI => {
                    for b in cmd.get(2..cmd.len() - 1).unwrap_or(&[]) {
                        self.flash.insert(self.addr, *b);
                        self.addr += 1;
                    }
                    self.ok();
                }
                code::READ_MULTI => {
                    let n = u32::from(cmd.get(1).copied().unwrap_or(0));
                    for i in 0..n {
                        let mut b = self.flash.get(&(self.addr + i)).copied().unwrap_or(0xff);
                        if self.corrupt_reads {
                            b ^= 1;
                        }
                        self.output.push_back(b);
                    }
                    self.addr += n;
                    self.ok();
                }
                code::REBOOT => self.rebooted = true,
                _ => {}
            }
        }
    }
}

impl Read for FakeSikBootloader {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        if self.output.is_empty() {
            return Err(io::Error::new(ErrorKind::TimedOut, "no data"));
        }
        let n = buf.len().min(self.output.len());
        for (s, b) in buf.iter_mut().zip(self.output.drain(..n)) {
            *s = b;
        }
        Ok(n)
    }
}

impl Write for FakeSikBootloader {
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

    #[test]
    fn basic_commands() {
        let mut f = FakeSikBootloader::new(0x83, 0x91);
        f.write_all(&[
            code::GET_DEVICE,
            code::EOC,
            0x99,
            code::LOAD_ADDRESS,
            1,
            2,
            3,
            code::EOC,
        ])
        .unwrap();
        let mut b = [0u8; 16];
        let n = f.read(&mut b).unwrap();
        assert_eq!(
            &b[..n],
            &[0x83, 0x91, code::INSYNC, code::OK, code::INSYNC, code::OK]
        );
        assert!(f.read(&mut b).is_err());
        f.write_all(&[code::GET_SYNC, 0]).unwrap(); // missing EOC: ignored
        assert!(f.read(&mut b).is_err());
        f.write_all(&[code::REBOOT]).unwrap();
        assert!(f.rebooted);
        f.flush().unwrap();
    }
}
