//! AT command session with a SiK radio over any `Read + Write` port.

use std::io::{Read, Write};
use std::time::{Duration, Instant};

use super::{RssiReport, Side, SikError, SikParams, parse_ati7, validate};
use crate::port::{drain_input, write_all_flush};

/// Timing. Defaults follow the SiK firmware (1 s guard time around `+++`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SikConfig {
    /// Silence required before and after `+++`.
    pub guard_time: Duration,
    /// Maximum wait for the first byte of a response.
    pub response_timeout: Duration,
    /// A response is complete once the line has been quiet this long.
    pub idle_time: Duration,
    /// `+++` attempts.
    pub connect_attempts: u32,
}

impl Default for SikConfig {
    fn default() -> Self {
        Self {
            guard_time: Duration::from_millis(1100),
            response_timeout: Duration::from_millis(1500),
            idle_time: Duration::from_millis(250),
            connect_attempts: 3,
        }
    }
}

/// `ATI`, `ATI2`, `ATI3`, `ATI4` answers.
#[derive(Debug, Clone, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub struct RadioIdentity {
    /// e.g. `SiK 2.0 on HM-TRP`.
    pub version: String,
    pub board_type: Option<String>,
    pub board_frequency: Option<String>,
    pub board_version: Option<String>,
}

impl RadioIdentity {
    /// Firmware family/version parsed from the banner: (`SiK`, `2.0`) / (`RFD SiK`, `2.65`).
    pub fn firmware_version(&self) -> Option<(String, String)> {
        let head = self.version.split(" on ").next()?.trim();
        let (name, ver) = head.rsplit_once(' ')?;
        ver.chars().next().filter(char::is_ascii_digit)?;
        Some((name.trim().to_string(), ver.to_string()))
    }
}

/// An AT-command session. Create, call [`enter_command_mode`](Self::enter_command_mode), then issue commands.
pub struct SikSession<P: Read + Write> {
    port: P,
    cfg: SikConfig,
    command_mode: bool,
}

fn is_final(line: &str) -> bool {
    let l = line.trim();
    l == "OK" || l == "ERROR"
}

impl<P: Read + Write> SikSession<P> {
    pub fn new(port: P, cfg: SikConfig) -> Self {
        Self {
            port,
            cfg,
            command_mode: false,
        }
    }

    pub fn into_inner(self) -> P {
        self.port
    }

    pub fn in_command_mode(&self) -> bool {
        self.command_mode
    }

    /// Read a response: stops at a final `OK`/`ERROR` line when `stop_on_final`, otherwise after `idle_time`
    /// of silence. Fails with `Timeout` if nothing at all arrives within `response_timeout`.
    fn read_response(&mut self, what: &str, stop_on_final: bool) -> Result<String, SikError> {
        let start = Instant::now();
        let mut last = Instant::now();
        let mut out: Vec<u8> = Vec::new();
        let mut buf = [0u8; 256];
        loop {
            match self.port.read(&mut buf) {
                Ok(n) if n > 0 => {
                    out.extend_from_slice(buf.get(..n).unwrap_or(&[]));
                    last = Instant::now();
                    if stop_on_final {
                        let text = String::from_utf8_lossy(&out);
                        if text.ends_with('\n') && text.lines().any(is_final) {
                            break;
                        }
                    }
                }
                Ok(_) => {}
                Err(e)
                    if matches!(
                        e.kind(),
                        std::io::ErrorKind::TimedOut | std::io::ErrorKind::WouldBlock
                    ) => {}
                Err(e) => return Err(e.into()),
            }
            let now = Instant::now();
            if out.is_empty() {
                if now.duration_since(start) >= self.cfg.response_timeout {
                    return Err(SikError::Timeout(what.to_string()));
                }
            } else if now.duration_since(last) >= self.cfg.idle_time {
                break;
            }
            if now.duration_since(start) >= self.cfg.response_timeout * 4 {
                break;
            }
            std::thread::sleep(Duration::from_micros(300));
        }
        Ok(String::from_utf8_lossy(&out).replace('\0', ""))
    }

    /// Enter AT command mode: guard time, `+++`, guard time, expect `OK`. If there is no `OK` the radio may
    /// already be in command mode, so probe with `AT`.
    pub fn enter_command_mode(&mut self) -> Result<(), SikError> {
        for _ in 0..self.cfg.connect_attempts.max(1) {
            std::thread::sleep(self.cfg.guard_time);
            let _ = drain_input(&mut self.port);
            write_all_flush(&mut self.port, b"+++")?;
            std::thread::sleep(self.cfg.guard_time);
            if let Ok(r) = self.read_response("+++", true) {
                if r.lines().any(|l| l.trim() == "OK") {
                    self.command_mode = true;
                    return Ok(());
                }
            }
            // maybe already in command mode
            write_all_flush(&mut self.port, b"\r\n")?;
            let _ = self.read_response("\\r\\n", false);
            if self
                .command_lines("AT")
                .is_ok_and(|l| l.iter().any(|x| x == "OK"))
            {
                self.command_mode = true;
                return Ok(());
            }
        }
        Err(SikError::NoCommandMode)
    }

    /// Send a command and return the response lines (echo and blank lines removed).
    pub fn command_lines(&mut self, cmd: &str) -> Result<Vec<String>, SikError> {
        let _ = drain_input(&mut self.port);
        write_all_flush(&mut self.port, format!("{cmd}\r\n").as_bytes())?;
        let stop = !(cmd.ends_with("I5")
            || cmd.ends_with("I6")
            || cmd.ends_with("I7")
            || cmd.ends_with("I8"));
        let text = self.read_response(cmd, stop)?;
        let mut lines: Vec<String> = text
            .lines()
            .map(|l| l.trim().to_string())
            .filter(|l| !l.is_empty())
            .collect();
        if lines.first().is_some_and(|l| l.eq_ignore_ascii_case(cmd)) {
            lines.remove(0);
        }
        Ok(lines)
    }

    /// Send a command that must answer `OK`.
    pub fn command_ok(&mut self, cmd: &str) -> Result<(), SikError> {
        let lines = self.command_lines(cmd)?;
        if lines.iter().any(|l| l == "OK") {
            Ok(())
        } else if lines.is_empty() {
            Err(SikError::Timeout(cmd.to_string()))
        } else {
            Err(SikError::CommandFailed(cmd.to_string()))
        }
    }

    fn single(&mut self, cmd: &str, side: Side) -> Result<String, SikError> {
        let lines = self.command_lines(cmd).map_err(|e| match (e, side) {
            (SikError::Timeout(_), Side::Remote) => SikError::NoRemote,
            (e, _) => e,
        })?;
        match lines.into_iter().next() {
            Some(l) if l == "ERROR" => Err(SikError::CommandFailed(cmd.to_string())),
            Some(l) => Ok(l),
            None if side == Side::Remote => Err(SikError::NoRemote),
            None => Err(SikError::Timeout(cmd.to_string())),
        }
    }

    /// ATI / ATI2 / ATI3 / ATI4 (or RT…).
    pub fn identify(&mut self, side: Side) -> Result<RadioIdentity, SikError> {
        let p = side.prefix();
        let version = self.single(&format!("{p}I"), side)?;
        let mut id = RadioIdentity {
            version,
            ..Default::default()
        };
        id.board_type = self.single(&format!("{p}I2"), side).ok();
        id.board_frequency = self.single(&format!("{p}I3"), side).ok();
        id.board_version = self.single(&format!("{p}I4"), side).ok();
        Ok(id)
    }

    /// ATI5 / RTI5.
    pub fn read_params(&mut self, side: Side) -> Result<SikParams, SikError> {
        let cmd = format!("{}I5", side.prefix());
        let lines = self.command_lines(&cmd).map_err(|e| match (e, side) {
            (SikError::Timeout(_), Side::Remote) => SikError::NoRemote,
            (e, _) => e,
        })?;
        let p = SikParams::parse(&lines.join("\n"));
        if p.params.is_empty() {
            return Err(match side {
                Side::Remote => SikError::NoRemote,
                Side::Local => SikError::CommandFailed(cmd),
            });
        }
        Ok(p)
    }

    /// ATSn=v / RTSn=v (validated against the register metadata first).
    pub fn set_param(
        &mut self,
        side: Side,
        reg: u8,
        name: &str,
        value: i64,
    ) -> Result<(), SikError> {
        validate(name, value)?;
        self.command_ok(&format!("{}S{reg}={value}", side.prefix()))
    }

    /// Write every register that differs from `current` to `desired`, then save to EEPROM (`AT&W`).
    /// Returns the number of registers changed. Takes effect after [`reboot`](Self::reboot).
    pub fn apply(
        &mut self,
        side: Side,
        current: &SikParams,
        desired: &SikParams,
    ) -> Result<usize, SikError> {
        let changes = current.changes_to(desired);
        for c in &changes {
            self.set_param(side, c.reg, &c.name, c.value)?;
        }
        if !changes.is_empty() {
            self.save(side)?;
        }
        Ok(changes.len())
    }

    /// Copy the local radio's settings to the remote (registers present on both, except read-only ones),
    /// save on the remote. Returns the number of registers changed.
    pub fn copy_local_to_remote(&mut self) -> Result<usize, SikError> {
        let local = self.read_params(Side::Local)?;
        let remote = self.read_params(Side::Remote)?;
        self.apply(Side::Remote, &remote, &local)
    }

    /// AT&W / RT&W.
    pub fn save(&mut self, side: Side) -> Result<(), SikError> {
        self.command_ok(&format!("{}&W", side.prefix()))
    }

    /// AT&F / RT&F (factory defaults; call `save` + `reboot` after).
    pub fn factory_reset(&mut self, side: Side) -> Result<(), SikError> {
        self.command_ok(&format!("{}&F", side.prefix()))
    }

    /// ATZ / RTZ. A local reboot leaves command mode.
    pub fn reboot(&mut self, side: Side) -> Result<(), SikError> {
        let _ = drain_input(&mut self.port);
        write_all_flush(&mut self.port, format!("{}Z\r\n", side.prefix()).as_bytes())?;
        if side == Side::Local {
            self.command_mode = false;
        }
        Ok(())
    }

    /// ATI7 / RTI7 RSSI report.
    pub fn rssi(&mut self, side: Side) -> Result<RssiReport, SikError> {
        let cmd = format!("{}I7", side.prefix());
        let lines = self.command_lines(&cmd)?;
        parse_ati7(&lines.join(" ")).ok_or(SikError::CommandFailed(cmd))
    }

    /// Read the RFD AES key (`AT&E?` / `RT&E?`). Returns the hex string the radio reports.
    pub fn get_aes_key(&mut self, side: Side) -> Result<String, SikError> {
        let cmd = format!("{}&E?", side.prefix());
        let lines = self.command_lines(&cmd)?;
        lines
            .into_iter()
            .map(|l| l.trim().to_string())
            .find(|l| !l.is_empty() && l != "OK")
            .filter(|l| l != "ERROR")
            .ok_or(SikError::CommandFailed(cmd))
    }

    /// Set the RFD AES key (`AT&E=<hex>`); the key is validated and zero-padded to the key length. Enable
    /// encryption with the `ENCRYPTION_LEVEL` parameter, then `save` + `reboot` (both radios need the same key).
    pub fn set_aes_key(&mut self, side: Side, key: &str, bits: AesKeyBits) -> Result<(), SikError> {
        let k = normalize_aes_key(key, bits)?;
        self.command_ok(&format!("{}&E={k}", side.prefix()))
    }

    /// `AT&UPDATE`: reboot the local radio into its SiK bootloader. Reopen the port at 115200 baud and use
    /// [`SikUploader`](super::uploader::SikUploader).
    pub fn enter_bootloader(mut self) -> Result<P, SikError> {
        let _ = drain_input(&mut self.port);
        write_all_flush(&mut self.port, b"AT&UPDATE\r\n")?;
        std::thread::sleep(self.cfg.guard_time);
        let _ = drain_input(&mut self.port);
        Ok(self.port)
    }

    /// ATO: leave command mode and resume data.
    pub fn exit_command_mode(&mut self) -> Result<(), SikError> {
        write_all_flush(&mut self.port, b"ATO\r\n")?;
        self.command_mode = false;
        Ok(())
    }
}

/// RFD AES key length.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum AesKeyBits {
    Aes128,
    Aes256,
}

impl AesKeyBits {
    pub fn hex_len(self) -> usize {
        match self {
            AesKeyBits::Aes128 => 32,
            AesKeyBits::Aes256 => 64,
        }
    }
}

/// Validate a hex key and right-pad it with `0` to the full length (as Mission Planner does). Uppercased.
pub fn normalize_aes_key(key: &str, bits: AesKeyBits) -> Result<String, SikError> {
    let k = key.trim();
    if k.is_empty() || !k.chars().all(|c| c.is_ascii_hexdigit()) {
        return Err(SikError::InvalidKey("key must be hexadecimal".into()));
    }
    if k.len() > bits.hex_len() {
        return Err(SikError::InvalidKey(format!(
            "key longer than {} hex digits",
            bits.hex_len()
        )));
    }
    let mut s = k.to_ascii_uppercase();
    while s.len() < bits.hex_len() {
        s.push('0');
    }
    Ok(s)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fakes::FakeSikModem;

    fn cfg() -> SikConfig {
        SikConfig {
            guard_time: Duration::from_millis(1),
            response_timeout: Duration::from_millis(40),
            idle_time: Duration::from_millis(5),
            connect_attempts: 2,
        }
    }

    fn session(remote: bool) -> SikSession<FakeSikModem> {
        let mut s = SikSession::new(FakeSikModem::new(remote), cfg());
        s.enter_command_mode().unwrap();
        s
    }

    #[test]
    fn enter_and_exit_command_mode() {
        let mut s = SikSession::new(FakeSikModem::new(false), cfg());
        assert!(!s.in_command_mode());
        s.enter_command_mode().unwrap();
        assert!(s.in_command_mode());
        // entering again while already in command mode works through the AT probe
        s.enter_command_mode().unwrap();
        s.exit_command_mode().unwrap();
        assert!(!s.in_command_mode());
        assert!(!s.into_inner().command_mode);
    }

    #[test]
    fn dead_port_fails_to_enter() {
        let mut m = FakeSikModem::new(false);
        m.dead = true;
        let mut s = SikSession::new(m, cfg());
        assert_eq!(s.enter_command_mode(), Err(SikError::NoCommandMode));
    }

    #[test]
    fn identify_local_and_remote() {
        let mut s = session(true);
        let id = s.identify(Side::Local).unwrap();
        assert_eq!(id.version, "SiK 2.0 on HM-TRP");
        assert_eq!(id.board_type.as_deref(), Some("130"));
        assert_eq!(
            id.firmware_version(),
            Some(("SiK".to_string(), "2.0".to_string()))
        );
        let rid = s.identify(Side::Remote).unwrap();
        assert_eq!(rid.version, "SiK 2.0 on HM-TRP");
        let mut s = session(false);
        assert_eq!(s.identify(Side::Remote), Err(SikError::NoRemote));
        assert_eq!(s.read_params(Side::Remote), Err(SikError::NoRemote));
        assert_eq!(
            RadioIdentity {
                version: "garbage".into(),
                ..Default::default()
            }
            .firmware_version(),
            None
        );
    }

    #[test]
    fn read_set_save_reboot() {
        let mut s = session(true);
        let p = s.read_params(Side::Local).unwrap();
        assert_eq!(p.value("NETID"), Some(25));
        let mut want = p.clone();
        want.set("NETID", 77).unwrap();
        want.set("AIR_SPEED", 128).unwrap();
        assert_eq!(s.apply(Side::Local, &p, &want).unwrap(), 2);
        assert_eq!(s.apply(Side::Local, &want, &want).unwrap(), 0);
        s.reboot(Side::Local).unwrap();
        assert!(!s.in_command_mode());
        s.enter_command_mode().unwrap();
        assert_eq!(s.read_params(Side::Local).unwrap().value("NETID"), Some(77));
        assert_eq!(s.into_inner().local.reboots, 1);
    }

    #[test]
    fn unsaved_changes_lost_on_reboot_and_errors() {
        let mut s = session(false);
        s.set_param(Side::Local, 3, "NETID", 99).unwrap();
        assert_eq!(s.read_params(Side::Local).unwrap().value("NETID"), Some(99));
        s.reboot(Side::Local).unwrap();
        s.enter_command_mode().unwrap();
        assert_eq!(s.read_params(Side::Local).unwrap().value("NETID"), Some(25));
        assert!(matches!(
            s.set_param(Side::Local, 3, "NETID", 1000),
            Err(SikError::InvalidValue { .. })
        ));
        assert_eq!(
            s.command_ok("ATS99=1"),
            Err(SikError::CommandFailed("ATS99=1".into()))
        );
        assert_eq!(
            s.command_ok("ATBOGUS"),
            Err(SikError::CommandFailed("ATBOGUS".into()))
        );
        s.factory_reset(Side::Local).unwrap();
    }

    #[test]
    fn copy_local_to_remote_and_rssi() {
        let mut s = session(true);
        s.set_param(Side::Local, 3, "NETID", 55).unwrap();
        s.set_param(Side::Local, 4, "TXPOWER", 11).unwrap();
        assert_eq!(s.copy_local_to_remote().unwrap(), 2);
        let r = s.read_params(Side::Remote).unwrap();
        assert_eq!(r.value("NETID"), Some(55));
        assert!(
            s.read_params(Side::Local)
                .unwrap()
                .link_mismatches(&r)
                .is_empty()
        );
        s.reboot(Side::Remote).unwrap();
        assert!(s.in_command_mode());
        let fake = s.into_inner();
        let remote = fake.remote.unwrap();
        assert_eq!(remote.reboots, 1);
        assert_eq!(
            remote.eeprom.iter().find(|p| p.1 == "NETID").map(|p| p.2),
            Some(55)
        );
        let mut s = session(true);
        let rssi = s.rssi(Side::Local).unwrap();
        assert_eq!(rssi.local_rssi, 200);
        assert_eq!(s.rssi(Side::Remote).unwrap().remote_rssi, 154);
    }

    #[test]
    fn aes_key_normalisation() {
        assert_eq!(
            normalize_aes_key("abc", AesKeyBits::Aes128).unwrap(),
            format!("ABC{}", "0".repeat(29))
        );
        assert_eq!(
            normalize_aes_key(&"f".repeat(64), AesKeyBits::Aes256)
                .unwrap()
                .len(),
            64
        );
        assert!(normalize_aes_key(&"f".repeat(33), AesKeyBits::Aes128).is_err());
        assert!(normalize_aes_key("xyz", AesKeyBits::Aes128).is_err());
        assert!(normalize_aes_key("", AesKeyBits::Aes128).is_err());
        assert_eq!(AesKeyBits::Aes256.hex_len(), 64);
    }

    #[test]
    fn aes_key_get_set() {
        let mut m = FakeSikModem::new(true);
        m.local.aes_key = Some("0".repeat(32));
        if let Some(r) = m.remote.as_mut() {
            r.aes_key = Some("0".repeat(32));
        }
        let mut s = SikSession::new(m, cfg());
        s.enter_command_mode().unwrap();
        assert_eq!(s.get_aes_key(Side::Local).unwrap(), "0".repeat(32));
        s.set_aes_key(Side::Local, "deadbeef", AesKeyBits::Aes128)
            .unwrap();
        s.set_aes_key(Side::Remote, "deadbeef", AesKeyBits::Aes128)
            .unwrap();
        let want = format!("DEADBEEF{}", "0".repeat(24));
        assert_eq!(s.get_aes_key(Side::Local).unwrap(), want);
        assert_eq!(s.get_aes_key(Side::Remote).unwrap(), want);
        assert!(matches!(
            s.set_aes_key(Side::Local, "zz", AesKeyBits::Aes128),
            Err(SikError::InvalidKey(_))
        ));
        // radio without AES support
        let mut s = SikSession::new(FakeSikModem::new(false), cfg());
        s.enter_command_mode().unwrap();
        assert!(s.get_aes_key(Side::Local).is_err());
        assert!(
            s.set_aes_key(Side::Local, "01", AesKeyBits::Aes128)
                .is_err()
        );
    }

    #[test]
    fn enter_bootloader_sends_update() {
        let mut s = SikSession::new(FakeSikModem::new(false), cfg());
        s.enter_command_mode().unwrap();
        let m = s.enter_bootloader().unwrap();
        assert!(m.local.in_bootloader);
        assert!(!m.command_mode);
    }
}
