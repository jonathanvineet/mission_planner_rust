//! Intel HEX parser (record types 00–05) with flattening to a contiguous binary.

use super::FirmwareError;

/// Largest image `to_binary` will produce (guards against sparse files spanning gigabytes).
pub const MAX_BINARY_SIZE: usize = 32 * 1024 * 1024;

/// A parsed Intel HEX file.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct HexImage {
    /// Contiguous data segments sorted by address (adjacent records merged).
    pub segments: Vec<(u32, Vec<u8>)>,
    /// Start address from a type 03 (CS:IP, as `cs << 16 | ip`) or 05 record.
    pub start_address: Option<u32>,
}

fn hex_byte(s: &[u8], i: usize) -> Option<u8> {
    let hi = (*s.get(i)? as char).to_digit(16)?;
    let lo = (*s.get(i + 1)? as char).to_digit(16)?;
    Some((hi * 16 + lo) as u8)
}

/// Parse Intel HEX text. Lines that are empty are ignored; anything else must be a valid record.
pub fn parse_hex(text: &str) -> Result<HexImage, FirmwareError> {
    let mut base: u32 = 0;
    let mut chunks: Vec<(u32, Vec<u8>)> = Vec::new();
    let mut start = None;
    let mut saw_eof = false;
    for (lineno, raw) in text.lines().enumerate() {
        let line = raw.trim();
        if line.is_empty() {
            continue;
        }
        let err = |m: &str| FirmwareError::Hex(format!("line {}: {m}", lineno + 1));
        let body = line
            .strip_prefix(':')
            .ok_or_else(|| err("missing ':'"))?
            .as_bytes();
        if body.len() < 10 || body.len() % 2 != 0 {
            return Err(err("bad record length"));
        }
        let bytes: Vec<u8> = (0..body.len() / 2)
            .map(|i| hex_byte(body, i * 2))
            .collect::<Option<_>>()
            .ok_or_else(|| err("bad hex digit"))?;
        let count = usize::from(*bytes.first().ok_or_else(|| err("empty"))?);
        if bytes.len() != count + 5 {
            return Err(err("byte count mismatch"));
        }
        let sum = bytes.iter().fold(0u8, |a, b| a.wrapping_add(*b));
        if sum != 0 {
            return Err(err("checksum mismatch"));
        }
        let addr = u16::from_be_bytes([bytes[1], bytes[2]]);
        let rtype = bytes[3];
        let data = bytes.get(4..4 + count).unwrap_or(&[]);
        match rtype {
            0x00 => {
                let a = base.wrapping_add(u32::from(addr));
                chunks.push((a, data.to_vec()));
            }
            0x01 => {
                saw_eof = true;
                break;
            }
            0x02 => {
                if data.len() != 2 {
                    return Err(err("bad type 02 record"));
                }
                base = u32::from(u16::from_be_bytes([data[0], data[1]])) << 4;
            }
            0x04 => {
                if data.len() != 2 {
                    return Err(err("bad type 04 record"));
                }
                base = u32::from(u16::from_be_bytes([data[0], data[1]])) << 16;
            }
            0x03 | 0x05 => {
                if data.len() != 4 {
                    return Err(err("bad start address record"));
                }
                start = Some(u32::from_be_bytes([data[0], data[1], data[2], data[3]]));
            }
            _ => return Err(err("unknown record type")),
        }
    }
    if !saw_eof {
        return Err(FirmwareError::Hex("missing EOF record".into()));
    }
    chunks.sort_by_key(|c| c.0);
    let mut segments: Vec<(u32, Vec<u8>)> = Vec::new();
    for (addr, data) in chunks {
        if let Some((saddr, sdata)) = segments.last_mut() {
            let end = u64::from(*saddr) + sdata.len() as u64;
            if u64::from(addr) == end {
                sdata.extend_from_slice(&data);
                continue;
            }
            if u64::from(addr) < end {
                return Err(FirmwareError::Hex(format!(
                    "overlapping data at 0x{addr:08X}"
                )));
            }
        }
        segments.push((addr, data));
    }
    Ok(HexImage {
        segments,
        start_address: start,
    })
}

impl HexImage {
    /// Lowest data address, if any data.
    pub fn base_address(&self) -> Option<u32> {
        self.segments.first().map(|s| s.0)
    }

    /// Total number of data bytes.
    pub fn data_len(&self) -> usize {
        self.segments.iter().map(|s| s.1.len()).sum()
    }

    /// Flatten into one binary starting at the lowest address; gaps are filled with 0xFF.
    pub fn to_binary(&self) -> Result<(u32, Vec<u8>), FirmwareError> {
        let Some(base) = self.base_address() else {
            return Ok((0, Vec::new()));
        };
        let end = self
            .segments
            .iter()
            .map(|(a, d)| u64::from(*a) + d.len() as u64)
            .max()
            .unwrap_or(0);
        let size = end.saturating_sub(u64::from(base));
        if size > MAX_BINARY_SIZE as u64 {
            return Err(FirmwareError::TooLarge(size));
        }
        let mut out = vec![0xffu8; size as usize];
        for (addr, data) in &self.segments {
            let off = (addr - base) as usize;
            if let Some(dst) = out.get_mut(off..off + data.len()) {
                dst.copy_from_slice(data);
            }
        }
        Ok((base, out))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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

    #[test]
    fn parses_extended_linear_and_merges() {
        let text = [
            rec(0, 4, &[0x08, 0x00]),
            rec(0x4000, 0, &[1, 2, 3, 4]),
            rec(0x4004, 0, &[5, 6]),
            rec(0x4010, 0, &[9]),
            rec(0, 5, &[0x08, 0x00, 0x40, 0x01]),
            rec(0, 1, &[]),
        ]
        .join("\n");
        let h = parse_hex(&text).unwrap();
        assert_eq!(h.segments.len(), 2);
        assert_eq!(h.base_address(), Some(0x0800_4000));
        assert_eq!(h.data_len(), 7);
        assert_eq!(h.start_address, Some(0x0800_4001));
        let (base, bin) = h.to_binary().unwrap();
        assert_eq!(base, 0x0800_4000);
        assert_eq!(bin.len(), 0x11);
        assert_eq!(&bin[..6], &[1, 2, 3, 4, 5, 6]);
        assert_eq!(bin[6], 0xff);
        assert_eq!(bin[0x10], 9);
    }

    #[test]
    fn segment_address_records() {
        let text = [
            rec(0, 2, &[0x10, 0x00]),
            rec(0x0002, 0, &[0xaa]),
            rec(0, 3, &[0, 0, 0, 0]),
            rec(0, 1, &[]),
        ]
        .join("\r\n");
        let h = parse_hex(&text).unwrap();
        assert_eq!(h.base_address(), Some(0x10002));
    }

    #[test]
    fn rejects_bad_input() {
        assert!(parse_hex("garbage").is_err());
        assert!(parse_hex(":00000001FE").is_err()); // bad checksum (should be FF)
        assert!(parse_hex(&rec(0, 0, &[1])).is_err()); // missing EOF
        assert!(parse_hex(&format!("{}\n{}", rec(0, 9, &[]), rec(0, 1, &[]))).is_err());
        assert!(
            parse_hex(&format!(
                "{}\n{}\n{}",
                rec(0, 0, &[1, 2]),
                rec(1, 0, &[3]),
                rec(0, 1, &[])
            ))
            .is_err()
        );
        assert!(parse_hex(":0G000001FF").is_err());
        assert!(parse_hex(":0100000001").is_err());
        let empty = parse_hex(&rec(0, 1, &[])).unwrap();
        assert_eq!(empty.to_binary().unwrap(), (0, vec![]));
    }

    #[test]
    fn sparse_images_are_capped() {
        let text = [
            rec(0, 0, &[1]),
            rec(0, 4, &[0x7f, 0x00]),
            rec(0, 0, &[2]),
            rec(0, 1, &[]),
        ]
        .join("\n");
        let h = parse_hex(&text).unwrap();
        assert!(matches!(h.to_binary(), Err(FirmwareError::TooLarge(_))));
    }
}
