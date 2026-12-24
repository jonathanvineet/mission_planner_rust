//! SiK S-register model: ATI5 parsing, metadata (allowed values) and validation.

use super::SikError;

/// One S-register as reported by ATI5 / RTI5.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct SikParam {
    pub reg: u8,
    pub name: String,
    pub value: i64,
}

/// All registers of one radio, in register order.
#[derive(Debug, Clone, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub struct SikParams {
    pub params: Vec<SikParam>,
}

/// Allowed values of a register.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParamKind {
    ReadOnly,
    Bool,
    Range(i64, i64),
    Options(&'static [i64]),
}

/// Static description of a known register.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ParamMeta {
    pub name: &'static str,
    pub description: &'static str,
    pub kind: ParamKind,
}

pub const AIR_SPEEDS: &[i64] = &[2, 4, 8, 16, 19, 24, 32, 48, 64, 96, 128, 192, 250];
pub const SERIAL_SPEEDS: &[i64] = &[1, 2, 4, 9, 19, 38, 57, 115, 230, 460, 1000];
pub const TX_POWERS: &[i64] = &[0, 1, 2, 5, 8, 11, 14, 17, 20, 21, 24, 27, 30];

/// Metadata for the registers of SiK / RFD900 firmware.
pub const PARAM_META: &[ParamMeta] = &[
    ParamMeta {
        name: "FORMAT",
        description: "EEPROM format version",
        kind: ParamKind::ReadOnly,
    },
    ParamMeta {
        name: "SERIAL_SPEED",
        description: "Serial baud rate / 1000 (57 = 57600)",
        kind: ParamKind::Options(SERIAL_SPEEDS),
    },
    ParamMeta {
        name: "AIR_SPEED",
        description: "Air data rate in kbps",
        kind: ParamKind::Options(AIR_SPEEDS),
    },
    ParamMeta {
        name: "NETID",
        description: "Network id; both radios must match",
        kind: ParamKind::Range(0, 499),
    },
    ParamMeta {
        name: "TXPOWER",
        description: "Transmit power in dBm",
        kind: ParamKind::Options(TX_POWERS),
    },
    ParamMeta {
        name: "ECC",
        description: "Golay error correcting code (halves throughput)",
        kind: ParamKind::Bool,
    },
    ParamMeta {
        name: "MAVLINK",
        description: "0 raw, 1 MAVLink framing, 2 low-latency MAVLink",
        kind: ParamKind::Range(0, 2),
    },
    ParamMeta {
        name: "OPPRESEND",
        description: "Opportunistic resend",
        kind: ParamKind::Bool,
    },
    ParamMeta {
        name: "MIN_FREQ",
        description: "Minimum frequency in kHz",
        kind: ParamKind::Range(400_000, 1_000_000),
    },
    ParamMeta {
        name: "MAX_FREQ",
        description: "Maximum frequency in kHz",
        kind: ParamKind::Range(400_000, 1_000_000),
    },
    ParamMeta {
        name: "NUM_CHANNELS",
        description: "Number of frequency hopping channels",
        kind: ParamKind::Range(1, 50),
    },
    ParamMeta {
        name: "DUTY_CYCLE",
        description: "Maximum transmit duty cycle %",
        kind: ParamKind::Range(10, 100),
    },
    ParamMeta {
        name: "LBT_RSSI",
        description: "Listen-before-talk RSSI threshold (0 = off)",
        kind: ParamKind::Range(0, 220),
    },
    ParamMeta {
        name: "MANCHESTER",
        description: "Manchester encoding",
        kind: ParamKind::Bool,
    },
    ParamMeta {
        name: "RTSCTS",
        description: "Hardware flow control",
        kind: ParamKind::Bool,
    },
    ParamMeta {
        name: "MAX_WINDOW",
        description: "Maximum transmit window in ms",
        kind: ParamKind::Range(20, 400),
    },
    ParamMeta {
        name: "ENCRYPTION_LEVEL",
        description: "AES encryption (0 off)",
        kind: ParamKind::Range(0, 3),
    },
    ParamMeta {
        name: "GPI1_1R/CIN",
        description: "GPIO input 1 as R/C input",
        kind: ParamKind::Bool,
    },
    ParamMeta {
        name: "GPO1_1R/COUT",
        description: "GPIO output 1 as R/C output",
        kind: ParamKind::Bool,
    },
    ParamMeta {
        name: "ANT_MODE",
        description: "Antenna diversity mode",
        kind: ParamKind::Range(0, 3),
    },
    ParamMeta {
        name: "RSSI_IN_DBM",
        description: "Report RSSI in dBm",
        kind: ParamKind::Bool,
    },
    ParamMeta {
        name: "NODEID",
        description: "Multipoint node id",
        kind: ParamKind::Range(0, 29),
    },
    ParamMeta {
        name: "NODEDESTINATION",
        description: "Multipoint destination node",
        kind: ParamKind::Range(0, 65535),
    },
    ParamMeta {
        name: "SYNCANY",
        description: "Multipoint sync to any node",
        kind: ParamKind::Bool,
    },
    ParamMeta {
        name: "NODECOUNT",
        description: "Multipoint node count",
        kind: ParamKind::Range(2, 30),
    },
];

/// Metadata for a register name, if known.
pub fn param_meta(name: &str) -> Option<&'static ParamMeta> {
    PARAM_META
        .iter()
        .find(|m| m.name.eq_ignore_ascii_case(name))
}

/// Check a value for a register; unknown registers accept any value.
pub fn validate(name: &str, value: i64) -> Result<(), SikError> {
    let bad = || SikError::InvalidValue {
        name: name.to_string(),
        value,
    };
    match param_meta(name).map(|m| m.kind) {
        None => Ok(()),
        Some(ParamKind::ReadOnly) => Err(SikError::ReadOnly(name.to_string())),
        Some(ParamKind::Bool) => (value == 0 || value == 1).then_some(()).ok_or_else(bad),
        Some(ParamKind::Range(lo, hi)) => (lo..=hi).contains(&value).then_some(()).ok_or_else(bad),
        Some(ParamKind::Options(o)) => o.contains(&value).then_some(()).ok_or_else(bad),
    }
}

/// Strip a multipoint-firmware `[n]` prefix.
fn strip_node_prefix(line: &str) -> &str {
    let t = line.trim();
    if let Some(rest) = t.strip_prefix('[') {
        if let Some((n, after)) = rest.split_once(']') {
            if !n.is_empty() && n.chars().all(|c| c.is_ascii_digit()) {
                return after.trim();
            }
        }
    }
    t
}

/// Parse one `S3:NETID=25` / `S3: NETID=25` line.
pub fn parse_param_line(line: &str) -> Option<SikParam> {
    let t = strip_node_prefix(line);
    let rest = t.strip_prefix('S').or_else(|| t.strip_prefix('s'))?;
    let (reg, rest) = rest.split_once(':')?;
    let reg: u8 = reg.trim().parse().ok()?;
    let (name, value) = rest.split_once('=')?;
    let name = name.trim();
    if name.is_empty() || name.contains(char::is_whitespace) {
        return None;
    }
    let digits: String = value
        .trim()
        .chars()
        .take_while(|c| c.is_ascii_digit() || *c == '-')
        .collect();
    let value: i64 = digits.parse().ok()?;
    Some(SikParam {
        reg,
        name: name.to_string(),
        value,
    })
}

impl SikParams {
    /// Parse the output of ATI5 / RTI5 (other lines are ignored).
    pub fn parse(text: &str) -> SikParams {
        let mut params: Vec<SikParam> = text.lines().filter_map(parse_param_line).collect();
        params.sort_by_key(|p| p.reg);
        params.dedup_by_key(|p| p.reg);
        SikParams { params }
    }

    pub fn get(&self, name: &str) -> Option<&SikParam> {
        self.params
            .iter()
            .find(|p| p.name.eq_ignore_ascii_case(name))
    }

    pub fn value(&self, name: &str) -> Option<i64> {
        self.get(name).map(|p| p.value)
    }

    pub fn by_reg(&self, reg: u8) -> Option<&SikParam> {
        self.params.iter().find(|p| p.reg == reg)
    }

    /// Set a value after validation.
    pub fn set(&mut self, name: &str, value: i64) -> Result<(), SikError> {
        validate(name, value)?;
        let p = self
            .params
            .iter_mut()
            .find(|p| p.name.eq_ignore_ascii_case(name))
            .ok_or_else(|| SikError::UnknownParam(name.to_string()))?;
        p.value = value;
        Ok(())
    }

    /// Registers whose value differs in `desired` (only registers present in both, never read-only ones).
    pub fn changes_to(&self, desired: &SikParams) -> Vec<SikParam> {
        desired
            .params
            .iter()
            .filter(|d| {
                !matches!(
                    param_meta(&d.name).map(|m| m.kind),
                    Some(ParamKind::ReadOnly)
                )
            })
            .filter(|d| self.get(&d.name).is_some_and(|cur| cur.value != d.value))
            .filter_map(|d| {
                self.get(&d.name).map(|cur| SikParam {
                    reg: cur.reg,
                    name: cur.name.clone(),
                    value: d.value,
                })
            })
            .collect()
    }

    /// Settings that must match on both ends of a link for it to work.
    pub fn link_mismatches(&self, other: &SikParams) -> Vec<String> {
        [
            "NETID",
            "AIR_SPEED",
            "MIN_FREQ",
            "MAX_FREQ",
            "NUM_CHANNELS",
            "ECC",
            "MAX_WINDOW",
            "ENCRYPTION_LEVEL",
            "MANCHESTER",
        ]
        .iter()
        .filter(|n| matches!((self.value(n), other.value(n)), (Some(a), Some(b)) if a != b))
        .map(|n| n.to_string())
        .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ATI5: &str = "S0:FORMAT=25\r\nS1:SERIAL_SPEED=57\r\nS2: AIR_SPEED=64\r\nS3:NETID=40\r\nS4:TXPOWER=20\r\nS5:ECC=1\r\n\
S6:MAVLINK=1\r\nS7:OPPRESEND=1\r\nS8:MIN_FREQ=915000\r\nS9:MAX_FREQ=928000\r\nS10:NUM_CHANNELS=50\r\nS11:DUTY_CYCLE=100\r\n\
S12:LBT_RSSI=0\r\nS13:MANCHESTER=0\r\nS14:RTSCTS=0\r\nS15:MAX_WINDOW=131\r\nOK\r\n";

    #[test]
    fn parses_ati5_output() {
        let p = SikParams::parse(ATI5);
        assert_eq!(p.params.len(), 16);
        assert_eq!(p.value("netid"), Some(40));
        assert_eq!(p.value("AIR_SPEED"), Some(64));
        assert_eq!(p.by_reg(8).map(|x| x.value), Some(915_000));
        assert!(p.get("NOPE").is_none());
    }

    #[test]
    fn line_parser_variants() {
        assert_eq!(parse_param_line("[1] S3:NETID=7").map(|p| p.value), Some(7));
        assert_eq!(
            parse_param_line("S20:GPI1_1R/CIN=0").map(|p| p.name),
            Some("GPI1_1R/CIN".to_string())
        );
        assert_eq!(
            parse_param_line("S1:SERIAL_SPEED=57[1,2,4]").map(|p| p.value),
            Some(57)
        );
        assert!(parse_param_line("SiK 2.0").is_none());
        assert!(parse_param_line("S:X=1").is_none());
        assert!(parse_param_line("S1:=1").is_none());
        assert!(parse_param_line("S1:A B=1").is_none());
        assert!(parse_param_line("S1:A=x").is_none());
        assert!(parse_param_line("[x] S1:A=1").is_none());
    }

    #[test]
    fn validation_rules() {
        assert!(validate("AIR_SPEED", 64).is_ok());
        assert!(validate("AIR_SPEED", 65).is_err());
        assert!(validate("ECC", 2).is_err());
        assert!(validate("NETID", 499).is_ok());
        assert!(validate("NETID", 500).is_err());
        assert!(matches!(validate("FORMAT", 1), Err(SikError::ReadOnly(_))));
        assert!(validate("SOMETHING_NEW", 12345).is_ok());
        assert_eq!(param_meta("txpower").map(|m| m.name), Some("TXPOWER"));
    }

    #[test]
    fn set_diff_and_mismatch() {
        let cur = SikParams::parse(ATI5);
        let mut want = cur.clone();
        want.set("NETID", 41).unwrap();
        want.set("TXPOWER", 30).unwrap();
        assert!(want.set("TXPOWER", 31).is_err());
        assert!(matches!(
            want.set("BOGUS", 1),
            Err(SikError::UnknownParam(_))
        ));
        let ch = cur.changes_to(&want);
        assert_eq!(ch.len(), 2);
        assert_eq!(ch[0].reg, 3);
        assert_eq!(cur.link_mismatches(&want), vec!["NETID".to_string()]);
        assert!(cur.link_mismatches(&cur).is_empty());
        let mut fmt = cur.clone();
        fmt.params[0].value = 99;
        assert!(cur.changes_to(&fmt).is_empty());
    }
}
