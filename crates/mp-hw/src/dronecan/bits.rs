//! Bit-level serializer matching libcanard's `canardEncodeScalar` / `canardDecodeScalar` (DroneCAN / UAVCAN v0).
//!
//! A scalar of `n` bits is taken as little-endian bytes; each byte's significant bits (the last byte may hold
//! fewer than 8) are emitted most-significant-bit first into a bit stream that fills each output byte from its
//! MSB. Byte-aligned fields therefore look like plain little-endian; sub-byte fields pack from the top.

/// Writes a DroneCAN bit stream.
#[derive(Debug, Clone, Default)]
pub struct BitWriter {
    buf: Vec<u8>,
    bits: usize,
}

impl BitWriter {
    pub fn new() -> Self {
        Self::default()
    }

    fn push_bit(&mut self, bit: bool) {
        if self.bits % 8 == 0 {
            self.buf.push(0);
        }
        if bit {
            if let Some(last) = self.buf.last_mut() {
                *last |= 0x80 >> (self.bits % 8);
            }
        }
        self.bits += 1;
    }

    /// Append the low `n` (≤ 64) bits of `v`.
    pub fn write(&mut self, v: u64, n: u32) {
        let n = n.min(64);
        let mut remaining = n;
        let mut k = 0;
        while remaining > 0 {
            let nb = remaining.min(8);
            let byte = ((v >> (8 * k)) & 0xff) as u8 & (0xffu16 >> (8 - nb)) as u8;
            for i in (0..nb).rev() {
                self.push_bit(byte & (1 << i) != 0);
            }
            remaining -= nb;
            k += 1;
        }
    }

    pub fn write_bool(&mut self, b: bool) {
        self.write(u64::from(b), 1);
    }

    /// `n` zero bits (void padding fields).
    pub fn pad(&mut self, n: u32) {
        for _ in 0..n {
            self.push_bit(false);
        }
    }

    pub fn write_bytes(&mut self, b: &[u8]) {
        for x in b {
            self.write(u64::from(*x), 8);
        }
    }

    pub fn bit_len(&self) -> usize {
        self.bits
    }

    pub fn finish(self) -> Vec<u8> {
        self.buf
    }
}

/// Reads a DroneCAN bit stream. All reads return `None` past the end.
#[derive(Debug, Clone)]
pub struct BitReader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> BitReader<'a> {
    pub fn new(buf: &'a [u8]) -> Self {
        Self { buf, pos: 0 }
    }

    fn bit(&mut self) -> Option<bool> {
        let byte = *self.buf.get(self.pos / 8)?;
        let b = byte & (0x80 >> (self.pos % 8)) != 0;
        self.pos += 1;
        Some(b)
    }

    /// Read an unsigned `n`-bit (≤ 64) scalar.
    pub fn read(&mut self, n: u32) -> Option<u64> {
        let n = n.min(64);
        if self.remaining_bits() < n as usize {
            return None;
        }
        let mut v = 0u64;
        let mut remaining = n;
        let mut k = 0;
        while remaining > 0 {
            let nb = remaining.min(8);
            let mut byte = 0u64;
            for _ in 0..nb {
                byte = (byte << 1) | u64::from(self.bit()?);
            }
            v |= byte << (8 * k);
            remaining -= nb;
            k += 1;
        }
        Some(v)
    }

    /// Read a signed `n`-bit scalar (sign-extended).
    pub fn read_signed(&mut self, n: u32) -> Option<i64> {
        let n = n.clamp(1, 64);
        let v = self.read(n)?;
        if n == 64 {
            return Some(v as i64);
        }
        let sign = 1u64 << (n - 1);
        Some(if v & sign != 0 {
            (v | !((1u64 << n) - 1)) as i64
        } else {
            v as i64
        })
    }

    pub fn read_bool(&mut self) -> Option<bool> {
        self.read(1).map(|v| v != 0)
    }

    pub fn skip(&mut self, n: u32) -> Option<()> {
        if self.remaining_bits() < n as usize {
            return None;
        }
        self.pos += n as usize;
        Some(())
    }

    pub fn read_bytes(&mut self, count: usize) -> Option<Vec<u8>> {
        if self.remaining_bits() < count.saturating_mul(8) {
            return None;
        }
        (0..count).map(|_| self.read(8).map(|v| v as u8)).collect()
    }

    /// Whole bytes left (for tail-array-optimised last fields).
    pub fn remaining_bytes(&self) -> usize {
        self.remaining_bits() / 8
    }

    pub fn remaining_bits(&self) -> usize {
        (self.buf.len() * 8).saturating_sub(self.pos)
    }
}

/// Number of bits of a dynamic array length prefix for `max` elements (ceil(log2(max+1))).
pub fn len_bits(max: usize) -> u32 {
    usize::BITS - max.leading_zeros()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn byte_aligned_is_little_endian() {
        let mut w = BitWriter::new();
        w.write(0x1234_5678, 32);
        w.write(0xAB, 8);
        assert_eq!(w.finish(), vec![0x78, 0x56, 0x34, 0x12, 0xAB]);
    }

    #[test]
    fn sub_byte_fields_pack_from_msb() {
        // NodeStatus byte 4: health(2) mode(3) sub_mode(3)
        let mut w = BitWriter::new();
        w.write(1, 2);
        w.write(2, 3);
        w.write(5, 3);
        assert_eq!(w.finish(), vec![(1 << 6) | (2 << 3) | 5]);
    }

    #[test]
    fn thirteen_bit_matches_canard() {
        // canard: storage = LE bytes of 0x1ABC = [BC, 1A]; last byte <<= 3 -> D0; copy 13 bits MSB-first
        let mut w = BitWriter::new();
        w.write(0x1ABC, 13);
        w.write(0b101, 3);
        let out = w.finish();
        assert_eq!(out, vec![0xBC, 0xD5]);
        let mut r = BitReader::new(&out);
        assert_eq!(r.read(13), Some(0x1ABC));
        assert_eq!(r.read(3), Some(0b101));
        assert_eq!(r.read(1), None);
    }

    #[test]
    fn roundtrip_signed_and_misc() {
        let mut w = BitWriter::new();
        w.write_bool(true);
        w.write((-5i64) as u64, 48);
        w.pad(5);
        w.write((-1i64) as u64, 64);
        w.write_bytes(b"hi");
        assert_eq!(w.bit_len(), 1 + 48 + 5 + 64 + 16);
        let b = w.finish();
        let mut r = BitReader::new(&b);
        assert_eq!(r.read_bool(), Some(true));
        assert_eq!(r.read_signed(48), Some(-5));
        r.skip(5).unwrap();
        assert_eq!(r.read_signed(64), Some(-1));
        assert_eq!(r.read_bytes(2), Some(b"hi".to_vec()));
        assert_eq!(r.remaining_bytes(), 0);
        assert!(r.skip(9).is_none());
        assert!(r.read_bytes(1).is_none());
        let mut r = BitReader::new(&[0x7f]);
        assert_eq!(r.read_signed(8), Some(127));
    }

    #[test]
    fn length_prefix_widths() {
        assert_eq!(len_bits(80), 7);
        assert_eq!(len_bits(255), 8);
        assert_eq!(len_bits(256), 9);
        assert_eq!(len_bits(92), 7);
        assert_eq!(len_bits(127), 7);
        assert_eq!(len_bits(200), 8);
    }
}
