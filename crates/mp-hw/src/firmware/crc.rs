//! The PX4/ArduPilot bootloader CRC32: reflected polynomial 0xEDB88320, initial state 0, no final xor
//! (the same table as zlib's crc32 but without the inversions).

const fn make_table() -> [u32; 256] {
    let mut table = [0u32; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = i as u32;
        let mut k = 0;
        while k < 8 {
            c = if c & 1 != 0 {
                0xEDB8_8320 ^ (c >> 1)
            } else {
                c >> 1
            };
            k += 1;
        }
        table[i] = c;
        i += 1;
    }
    table
}

static TABLE: [u32; 256] = make_table();

/// Continue a bootloader CRC32 over `bytes` starting from `state`.
pub fn crc32_update(mut state: u32, bytes: &[u8]) -> u32 {
    for b in bytes {
        let idx = ((state ^ u32::from(*b)) & 0xff) as usize;
        state = TABLE.get(idx).copied().unwrap_or(0) ^ (state >> 8);
    }
    state
}

/// CRC the bootloader reports for GET_CRC when `image` (already padded to a 4-byte multiple) has been
/// programmed into a flash of `flash_size` bytes: the image followed by erased (0xFF) words up to the end.
/// This mirrors Mission Planner's `Firmware.crc(padlen)`.
pub fn firmware_crc(image: &[u8], flash_size: u32) -> u32 {
    let mut state = crc32_update(0, image);
    let pad = [0xffu8; 4];
    let mut i = image.len() as u64;
    let end = u64::from(flash_size).saturating_sub(1);
    while i < end {
        state = crc32_update(state, &pad);
        i += 4;
    }
    state
}

/// CRC over the first `len` bytes of an external-flash image (the bootloader's EXTF_GET_CRC).
pub fn extf_crc(image: &[u8], len: usize) -> u32 {
    crc32_update(0, image.get(..len.min(image.len())).unwrap_or(&[]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_standard_crc32_when_inverted() {
        assert_eq!(!crc32_update(!0, b"123456789"), 0xCBF4_3926);
        assert_eq!(crc32_update(0, b""), 0);
    }

    #[test]
    fn padded_crc_equals_crc_over_full_flash() {
        let image: Vec<u8> = (0..64u8).collect();
        let mut flash = vec![0xffu8; 256];
        flash[..64].copy_from_slice(&image);
        assert_eq!(firmware_crc(&image, 256), crc32_update(0, &flash));
        // flash size smaller than the image: just the image
        assert_eq!(firmware_crc(&image, 0), crc32_update(0, &image));
    }

    #[test]
    fn extf_crc_truncates() {
        let img = [1u8, 2, 3, 4, 5];
        assert_eq!(extf_crc(&img, 3), crc32_update(0, &[1, 2, 3]));
        assert_eq!(extf_crc(&img, 99), crc32_update(0, &img));
    }
}
