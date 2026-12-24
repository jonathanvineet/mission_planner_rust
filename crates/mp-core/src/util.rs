//! Small private helpers.

use mavlink::types::CharArray;

/// String from a MAVLink char array (lossy, stops at NUL).
pub(crate) fn chars_to_string<const N: usize>(c: &CharArray<N>) -> String {
    let bytes: &[u8] = &**c;
    let end = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    String::from_utf8_lossy(bytes.get(..end).unwrap_or(&[])).into_owned()
}

/// MAVLink char array from a string (truncated to N bytes).
pub(crate) fn string_to_chars<const N: usize>(s: &str) -> CharArray<N> {
    let mut a = [0u8; N];
    for (d, s) in a.iter_mut().zip(s.bytes()) {
        *d = s;
    }
    CharArray::new(a)
}

/// `MavCmd` from its number (via the generated parser, so no direct num-traits dependency is needed).
pub(crate) fn mav_cmd_from_u16(v: u16) -> Option<mavlink::dialects::ardupilotmega::MavCmd> {
    item_with(v, 0).map(|d| d.command)
}

/// `MavFrame` from its number.
pub(crate) fn mav_frame_from_u8(v: u8) -> Option<mavlink::dialects::ardupilotmega::MavFrame> {
    item_with(16, v).map(|d| d.frame)
}

fn item_with(
    cmd: u16,
    frame: u8,
) -> Option<mavlink::dialects::ardupilotmega::MISSION_ITEM_INT_DATA> {
    use mavlink::MessageData;
    // MISSION_ITEM_INT wire layout: p1..p4 (16) x y z (12) seq (2) command (2) tsys tcomp frame current autocont mission_type
    let mut b = [0u8; 38];
    b[30..32].copy_from_slice(&cmd.to_le_bytes());
    b[34] = frame;
    mavlink::dialects::ardupilotmega::MISSION_ITEM_INT_DATA::deser(mavlink::MavlinkVersion::V2, &b)
        .ok()
}

/// Degrees → 1e7-scaled integer, saturating.
pub(crate) fn deg_to_e7(d: f64) -> i32 {
    let v = (d * 1e7).round();
    if v.is_nan() {
        0
    } else {
        v.clamp(i32::MIN as f64, i32::MAX as f64) as i32
    }
}

/// 1e7-scaled integer → degrees.
pub(crate) fn e7_to_deg(v: i32) -> f64 {
    v as f64 / 1e7
}

/// CRC-32 as used by ArduPilot's MAVLink FTP (`crc_crc32`, poly 0xEDB88320, initial value 0, no final xor).
pub(crate) fn crc32_ap(mut crc: u32, data: &[u8]) -> u32 {
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            let mask = (!(crc & 1)).wrapping_add(1);
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    crc
}

/// Deterministic xorshift64* PRNG (no external dependency; used for fault injection in tests).
#[derive(Debug, Clone)]
pub(crate) struct XorShift(u64);

impl XorShift {
    pub(crate) fn new(seed: u64) -> Self {
        XorShift(if seed == 0 {
            0x9E37_79B9_7F4A_7C15
        } else {
            seed
        })
    }
    pub(crate) fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    /// Uniform in [0,1).
    pub(crate) fn next_f32(&mut self) -> f32 {
        (self.next_u64() >> 40) as f32 / (1u64 << 24) as f32
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chars_roundtrip() {
        let c: CharArray<16> = string_to_chars("RC1_MIN");
        assert_eq!(chars_to_string(&c), "RC1_MIN");
        let c: CharArray<4> = string_to_chars("ABCDEFG");
        assert_eq!(chars_to_string(&c), "ABCD");
    }

    #[test]
    fn enum_from_numbers() {
        use mavlink::dialects::ardupilotmega::{MavCmd, MavFrame};
        assert_eq!(mav_cmd_from_u16(16), Some(MavCmd::MAV_CMD_NAV_WAYPOINT));
        assert_eq!(
            mav_cmd_from_u16(42007),
            Some(MavCmd::MAV_CMD_SET_EKF_SOURCE_SET)
        );
        assert_eq!(mav_cmd_from_u16(65000), None);
        assert_eq!(
            mav_frame_from_u8(3),
            Some(MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT)
        );
        assert_eq!(mav_frame_from_u8(250), None);
    }

    #[test]
    fn e7() {
        assert_eq!(deg_to_e7(-35.3632621), -353632621);
        assert!((e7_to_deg(149_1652374) - 149.1652374).abs() < 1e-9);
        assert_eq!(deg_to_e7(f64::NAN), 0);
        assert_eq!(deg_to_e7(1e9), i32::MAX);
    }

    #[test]
    fn crc_known_value() {
        // crc32 (zlib) of "123456789" is 0xCBF43926 with init 0xFFFFFFFF + final xor; ArduPilot's variant
        // with init 0 / no xor gives a different but stable value — check self-consistency + chaining.
        let a = crc32_ap(0, b"1234");
        let b = crc32_ap(a, b"56789");
        assert_eq!(b, crc32_ap(0, b"123456789"));
        assert_eq!(!crc32_ap(0xFFFF_FFFF, b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn rng_deterministic() {
        let mut a = XorShift::new(1);
        let mut b = XorShift::new(1);
        assert_eq!(a.next_u64(), b.next_u64());
        let f = XorShift::new(0).next_f32();
        assert!((0.0..1.0).contains(&f));
    }
}
