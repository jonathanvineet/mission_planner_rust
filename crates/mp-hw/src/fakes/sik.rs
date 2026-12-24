//! In-memory SiK radio pair answering the AT command set.

use std::collections::VecDeque;
use std::io::{self, ErrorKind, Read, Write};

/// One radio's state. Params are `(reg, name, value)`.
#[derive(Debug, Clone, PartialEq)]
pub struct FakeRadio {
    pub version: String,
    pub board_type: String,
    pub frequency: String,
    pub board_version: String,
    pub params: Vec<(u8, String, i64)>,
    pub eeprom: Vec<(u8, String, i64)>,
    pub defaults: Vec<(u8, String, i64)>,
    pub reboots: usize,
    pub rssi_line: String,
    /// RFD AES key (hex) set with AT&E=; `None` = firmware without encryption (AT&E answers ERROR).
    pub aes_key: Option<String>,
    /// AT&UPDATE received (radio is now in its bootloader).
    pub in_bootloader: bool,
}

impl Default for FakeRadio {
    fn default() -> Self {
        let p: Vec<(u8, String, i64)> = [
            (0, "FORMAT", 25),
            (1, "SERIAL_SPEED", 57),
            (2, "AIR_SPEED", 64),
            (3, "NETID", 25),
            (4, "TXPOWER", 20),
            (5, "ECC", 0),
            (6, "MAVLINK", 1),
            (7, "OPPRESEND", 0),
            (8, "MIN_FREQ", 915_000),
            (9, "MAX_FREQ", 928_000),
            (10, "NUM_CHANNELS", 50),
            (11, "DUTY_CYCLE", 100),
            (12, "LBT_RSSI", 0),
            (13, "MANCHESTER", 0),
            (14, "RTSCTS", 0),
            (15, "MAX_WINDOW", 131),
        ]
        .iter()
        .map(|(r, n, v)| (*r, n.to_string(), *v))
        .collect();
        Self {
            version: "SiK 2.0 on HM-TRP".into(),
            board_type: "130".into(),
            frequency: "915".into(),
            board_version: "2".into(),
            eeprom: p.clone(),
            defaults: p.clone(),
            params: p,
            reboots: 0,
            aes_key: None,
            in_bootloader: false,
            rssi_line: "L/R RSSI: 200/154  L/R noise: 62/62 pkts: 10  txe=0 rxe=0 stx=0 srx=0 ecc=0/0 temp=21 dco=0".into(),
        }
    }
}

impl FakeRadio {
    /// Execute a command body (text after the `AT`/`RT` prefix). `None` = no reply.
    fn exec(&mut self, body: &str) -> Option<Vec<String>> {
        let ok = || Some(vec!["OK".to_string()]);
        let err = || Some(vec!["ERROR".to_string()]);
        match body {
            "" => ok(),
            "I" => Some(vec![self.version.clone()]),
            "I2" => Some(vec![self.board_type.clone()]),
            "I3" => Some(vec![self.frequency.clone()]),
            "I4" => Some(vec![self.board_version.clone()]),
            "I5" => Some(
                self.params
                    .iter()
                    .map(|(r, n, v)| format!("S{r}:{n}={v}"))
                    .collect(),
            ),
            "I7" => Some(vec![self.rssi_line.clone()]),
            "&W" => {
                self.eeprom = self.params.clone();
                ok()
            }
            "&F" => {
                self.params = self.defaults.clone();
                ok()
            }
            "&T" | "&T=RSSI" | "O" => None,
            "&UPDATE" => {
                self.in_bootloader = true;
                None
            }
            "&E?" => self.aes_key.clone().map(|k| vec![k]).or_else(err),
            _ if body.starts_with("&E=") => match self.aes_key.as_mut() {
                Some(k) => {
                    *k = body.get(3..).unwrap_or("").to_string();
                    ok()
                }
                None => err(),
            },
            "Z" => {
                self.params = self.eeprom.clone();
                self.reboots += 1;
                None
            }
            _ => {
                let rest = body.strip_prefix('S')?;
                if let Some(reg) = rest.strip_suffix('?') {
                    let reg: u8 = reg.parse().ok()?;
                    return match self.params.iter().find(|p| p.0 == reg) {
                        Some(p) => Some(vec![p.2.to_string()]),
                        None => err(),
                    };
                }
                let (reg, val) = rest.split_once('=')?;
                let (Ok(reg), Ok(val)) = (reg.parse::<u8>(), val.parse::<i64>()) else {
                    return err();
                };
                match self.params.iter_mut().find(|p| p.0 == reg) {
                    Some(p) if reg != 0 => {
                        p.2 = val;
                        ok()
                    }
                    _ => err(),
                }
            }
        }
    }
}

/// A local radio on the "serial port" and optionally a remote one reachable with `RT` commands.
#[derive(Debug, Clone)]
pub struct FakeSikModem {
    pub local: FakeRadio,
    pub remote: Option<FakeRadio>,
    pub command_mode: bool,
    /// Never answer.
    pub dead: bool,
    /// Commands received in command mode.
    pub log: Vec<String>,
    line: Vec<u8>,
    output: VecDeque<u8>,
}

impl FakeSikModem {
    pub fn new(with_remote: bool) -> Self {
        Self {
            local: FakeRadio::default(),
            remote: with_remote.then(FakeRadio::default),
            command_mode: false,
            dead: false,
            log: Vec::new(),
            line: Vec::new(),
            output: VecDeque::new(),
        }
    }

    fn reply(&mut self, s: &str) {
        self.output.extend(s.as_bytes());
        self.output.extend(b"\r\n");
    }

    fn handle_line(&mut self, line: &str) {
        let cmd = line.trim().to_string();
        if cmd.is_empty() {
            return;
        }
        self.reply(&cmd); // echo
        self.log.push(cmd.clone());
        let upper = cmd.to_ascii_uppercase();
        let (target, body) = if let Some(b) = upper.strip_prefix("AT") {
            (false, b.to_string())
        } else if let Some(b) = upper.strip_prefix("RT") {
            (true, b.to_string())
        } else {
            self.reply("ERROR");
            return;
        };
        if !target && body == "O" {
            self.command_mode = false;
            return;
        }
        if !target && (body == "Z" || body == "&UPDATE") {
            self.command_mode = false;
        }
        let resp = if target {
            match self.remote.as_mut() {
                Some(r) => r.exec(&body),
                None => None,
            }
        } else {
            match self.local.exec(&body) {
                Some(r) => Some(r),
                None if matches!(body.as_str(), "Z" | "&T" | "&T=RSSI" | "&UPDATE") => None,
                None => Some(vec!["ERROR".to_string()]),
            }
        };
        for l in resp.unwrap_or_default() {
            self.reply(&l);
        }
    }
}

impl Read for FakeSikModem {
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

impl Write for FakeSikModem {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        if self.dead {
            return Ok(buf.len());
        }
        if !self.command_mode {
            // data mode: only a bare "+++" (sent between guard times) switches to command mode
            if buf == b"+++" {
                self.command_mode = true;
                self.reply("OK");
            }
            return Ok(buf.len());
        }
        for b in buf {
            if *b == b'\r' || *b == b'\n' {
                let line = String::from_utf8_lossy(&self.line).to_string();
                self.line.clear();
                self.handle_line(&line);
                if !self.command_mode {
                    break;
                }
            } else if self.line.len() < 256 {
                self.line.push(*b);
            }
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

    fn read_all(m: &mut FakeSikModem) -> String {
        let mut b = vec![0u8; 4096];
        match m.read(&mut b) {
            Ok(n) => String::from_utf8_lossy(&b[..n]).to_string(),
            Err(_) => String::new(),
        }
    }

    #[test]
    fn modem_behaviour() {
        let mut m = FakeSikModem::new(false);
        m.write_all(b"ATI\r\n").unwrap();
        assert_eq!(read_all(&mut m), ""); // data mode
        m.write_all(b"+++").unwrap();
        assert_eq!(read_all(&mut m), "OK\r\n");
        m.write_all(b"ATI\r\n").unwrap();
        assert_eq!(read_all(&mut m), "ATI\r\nSiK 2.0 on HM-TRP\r\n");
        m.write_all(b"ATS3?\r\n").unwrap();
        assert_eq!(read_all(&mut m), "ATS3?\r\n25\r\n");
        m.write_all(b"ATS77?\r\nATS0=1\r\nATSx=1\r\nHELLO\r\nRTI\r\n")
            .unwrap();
        assert_eq!(
            read_all(&mut m),
            "ATS77?\r\nERROR\r\nATS0=1\r\nERROR\r\nATSx=1\r\nERROR\r\nHELLO\r\nERROR\r\nRTI\r\n"
        );
        m.write_all(b"AT&T\r\nAT\r\n").unwrap();
        assert_eq!(read_all(&mut m), "AT&T\r\nAT\r\nOK\r\n");
        m.write_all(b"ATO\r\n").unwrap();
        assert!(!m.command_mode);
        assert!(m.log.len() >= 8);
        m.flush().unwrap();
    }
}
