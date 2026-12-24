//! Firmware images: `.apj` / `.px4` (JSON with base64 + zlib "image"), Intel `.hex`, raw `.bin`.

use std::io::Read;
use std::path::Path;

use base64::Engine;
use serde_json::Value;

use super::{FirmwareError, FirmwareFormat, ihex};

/// Upper bound on a decompressed image (largest real boards are 2 MiB internal + 16 MiB external).
pub const MAX_IMAGE_SIZE: u64 = 64 * 1024 * 1024;

/// A firmware ready to program.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct FirmwareImage {
    /// Board id the image is built for (`None` for raw/hex files where the user must confirm).
    pub board_id: Option<u32>,
    pub board_revision: Option<u32>,
    /// Internal-flash image, padded with 0xFF to a multiple of 4 bytes.
    pub image: Vec<u8>,
    /// Unpadded size declared by the file.
    pub image_size: usize,
    /// External-flash image, padded with 0xFF to a multiple of 4 bytes (empty when absent).
    pub extf_image: Vec<u8>,
    pub extf_image_size: usize,
    pub description: Option<String>,
    pub summary: Option<String>,
    pub version: Option<String>,
    pub git_identity: Option<String>,
    pub usb_id: Option<String>,
    pub build_time: Option<u64>,
    pub format: FirmwareFormat,
}

fn pad4(v: &mut Vec<u8>) {
    while v.len() % 4 != 0 {
        v.push(0xff);
    }
}

fn get_u64(v: &Value, key: &str) -> Option<u64> {
    match v.get(key)? {
        Value::Number(n) => n.as_u64().or_else(|| {
            n.as_f64()
                .filter(|f| *f >= 0.0 && f.is_finite())
                .map(|f| f as u64)
        }),
        Value::String(s) => s.trim().parse().ok(),
        _ => None,
    }
}

fn get_str(v: &Value, key: &str) -> Option<String> {
    match v.get(key)? {
        Value::String(s) => Some(s.clone()),
        Value::Number(n) => Some(n.to_string()),
        _ => None,
    }
}

/// Decode the base64 + zlib payload, expecting `size` bytes (truncate if longer, error if shorter).
fn inflate(b64: &str, size: u64) -> Result<Vec<u8>, FirmwareError> {
    if size > MAX_IMAGE_SIZE {
        return Err(FirmwareError::TooLarge(size));
    }
    let cleaned: String = b64.chars().filter(|c| !c.is_whitespace()).collect();
    let compressed = base64::engine::general_purpose::STANDARD
        .decode(cleaned.as_bytes())
        .map_err(|e| FirmwareError::Apj(format!("base64: {e}")))?;
    let mut out = Vec::new();
    flate2::read::ZlibDecoder::new(compressed.as_slice())
        .take(size)
        .read_to_end(&mut out)
        .map_err(|e| FirmwareError::Apj(format!("zlib: {e}")))?;
    if (out.len() as u64) < size {
        return Err(FirmwareError::Apj(format!(
            "image decompressed to {} bytes, expected {size}",
            out.len()
        )));
    }
    Ok(out)
}

/// Parse an `.apj` / `.px4` JSON firmware.
pub fn parse_apj(bytes: &[u8]) -> Result<FirmwareImage, FirmwareError> {
    let v: Value =
        serde_json::from_slice(bytes).map_err(|e| FirmwareError::Apj(format!("json: {e}")))?;
    if !v.is_object() {
        return Err(FirmwareError::Apj("not a JSON object".into()));
    }
    let board_id = get_u64(&v, "board_id").and_then(|b| u32::try_from(b).ok());
    let board_id = board_id.ok_or_else(|| FirmwareError::Apj("missing board_id".into()))?;
    let mut fw = FirmwareImage {
        board_id: Some(board_id),
        board_revision: get_u64(&v, "board_revision").and_then(|b| u32::try_from(b).ok()),
        description: get_str(&v, "description"),
        summary: get_str(&v, "summary"),
        version: get_str(&v, "version"),
        git_identity: get_str(&v, "git_identity"),
        usb_id: get_str(&v, "USBID"),
        build_time: get_u64(&v, "build_time"),
        format: FirmwareFormat::Apj,
        ..Default::default()
    };
    if let Some(img) = v.get("image").and_then(Value::as_str) {
        let size = match get_u64(&v, "image_size") {
            Some(s) => s,
            None => return Err(FirmwareError::Apj("missing image_size".into())),
        };
        fw.image = inflate(img, size)?;
        fw.image_size = fw.image.len();
        pad4(&mut fw.image);
    }
    if let (Some(img), Some(size)) = (
        v.get("extf_image").and_then(Value::as_str),
        get_u64(&v, "extf_image_size"),
    ) {
        if size > 0 {
            fw.extf_image = inflate(img, size)?;
            fw.extf_image_size = fw.extf_image.len();
            pad4(&mut fw.extf_image);
        }
    }
    if fw.image.is_empty() && fw.extf_image.is_empty() {
        return Err(FirmwareError::Apj("file contains no image".into()));
    }
    Ok(fw)
}

/// Encode an image as an `.apj` JSON document (used by tests, fakes and "save as" in the GUI).
pub fn encode_apj(board_id: u32, image: &[u8], extf: &[u8]) -> String {
    let z = |data: &[u8]| {
        let mut e = flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::default());
        let _ = std::io::Write::write_all(&mut e, data);
        let bytes = e.finish().unwrap_or_default();
        base64::engine::general_purpose::STANDARD.encode(bytes)
    };
    let mut obj = serde_json::json!({
        "magic": "APJFWv1",
        "board_id": board_id,
        "board_revision": 0,
        "description": "Firmware for a board",
        "image": z(image),
        "image_size": image.len(),
        "summary": "mp-hw",
        "version": "0.1",
    });
    if !extf.is_empty() {
        obj["extf_image"] = Value::String(z(extf));
        obj["extf_image_size"] = Value::from(extf.len());
    }
    obj.to_string()
}

impl FirmwareImage {
    /// Image from Intel HEX text (flattened from the lowest address). `board_id` must be supplied by the caller.
    pub fn from_hex(text: &str, board_id: Option<u32>) -> Result<Self, FirmwareError> {
        let hex = ihex::parse_hex(text)?;
        let (_, bin) = hex.to_binary()?;
        if bin.is_empty() {
            return Err(FirmwareError::Hex("no data records".into()));
        }
        let mut fw = Self::from_bin(bin, board_id);
        fw.format = FirmwareFormat::Hex;
        Ok(fw)
    }

    /// Image from a raw binary.
    pub fn from_bin(mut bin: Vec<u8>, board_id: Option<u32>) -> Self {
        let size = bin.len();
        pad4(&mut bin);
        Self {
            board_id,
            image: bin,
            image_size: size,
            format: FirmwareFormat::Bin,
            ..Default::default()
        }
    }

    /// Bootloader CRC for this image programmed into a flash of `flash_size` bytes.
    pub fn crc(&self, flash_size: u32) -> u32 {
        super::crc::firmware_crc(&self.image, flash_size)
    }

    /// CRC of the external-flash image as the bootloader computes it.
    pub fn extf_crc(&self) -> u32 {
        super::crc::extf_crc(&self.extf_image, self.extf_image_size)
    }
}

/// Load a custom firmware from bytes, choosing the parser by file extension (`.apj`, `.px4`, `.hex`/`.ihex`,
/// `.bin`). Unknown extensions are sniffed: `{` → apj, `:` → hex.
pub fn load_firmware_bytes(
    file_name: &str,
    bytes: &[u8],
    board_id: Option<u32>,
) -> Result<FirmwareImage, FirmwareError> {
    let ext = Path::new(file_name)
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    let as_text =
        || std::str::from_utf8(bytes).map_err(|_| FirmwareError::Hex("not UTF-8 text".into()));
    match ext.as_str() {
        "apj" => parse_apj(bytes),
        "px4" => parse_apj(bytes).map(|mut f| {
            f.format = FirmwareFormat::Px4;
            f
        }),
        "hex" | "ihex" => FirmwareImage::from_hex(as_text()?, board_id),
        "bin" => Ok(FirmwareImage::from_bin(bytes.to_vec(), board_id)),
        _ => match bytes.iter().find(|b| !b.is_ascii_whitespace()) {
            Some(b'{') => parse_apj(bytes),
            Some(b':') => FirmwareImage::from_hex(as_text()?, board_id),
            _ => Err(FirmwareError::UnknownFormat(file_name.to_string())),
        },
    }
}

/// Load a custom firmware file from disk (see [`load_firmware_bytes`]).
pub fn load_firmware_file(
    path: &Path,
    board_id: Option<u32>,
) -> Result<FirmwareImage, FirmwareError> {
    let bytes = std::fs::read(path).map_err(|e| FirmwareError::Io(e.to_string()))?;
    let name = path.file_name().and_then(|n| n.to_str()).unwrap_or("");
    load_firmware_bytes(name, &bytes, board_id)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn apj_roundtrip_with_padding_and_extf() {
        let img: Vec<u8> = (0..1001u32).map(|i| (i * 7) as u8).collect();
        let ext = vec![0x55u8; 10];
        let json = encode_apj(9, &img, &ext);
        let fw = parse_apj(json.as_bytes()).unwrap();
        assert_eq!(fw.board_id, Some(9));
        assert_eq!(fw.image_size, 1001);
        assert_eq!(fw.image.len(), 1004);
        assert_eq!(&fw.image[..1001], &img[..]);
        assert_eq!(&fw.image[1001..], &[0xff; 3]);
        assert_eq!(fw.extf_image_size, 10);
        assert_eq!(fw.extf_image.len(), 12);
        assert_eq!(fw.format, FirmwareFormat::Apj);
        assert_eq!(fw.extf_crc(), super::super::crc::extf_crc(&ext, 10));
        assert_eq!(
            fw.crc(2048),
            super::super::crc::firmware_crc(&fw.image, 2048)
        );
    }

    #[test]
    fn apj_errors() {
        assert!(parse_apj(b"not json").is_err());
        assert!(parse_apj(b"[1,2]").is_err());
        assert!(parse_apj(br#"{"image":"AAAA","image_size":4}"#).is_err()); // no board id
        assert!(parse_apj(br#"{"board_id":9}"#).is_err()); // no image
        assert!(parse_apj(br#"{"board_id":9,"image":"!!!","image_size":4}"#).is_err());
        assert!(parse_apj(br#"{"board_id":9,"image":"AAAA","image_size":4}"#).is_err()); // not zlib
        assert!(
            parse_apj(br#"{"board_id":9,"image":"eJwDAAAAAAE=","image_size":99999999999}"#)
                .is_err()
        );
        // declared size larger than data
        let json =
            encode_apj(9, &[1, 2, 3, 4], &[]).replace("\"image_size\":4", "\"image_size\":40");
        assert!(parse_apj(json.as_bytes()).is_err());
        // missing image_size
        let json = encode_apj(9, &[1, 2, 3, 4], &[]).replace("\"image_size\":4", "\"x\":4");
        assert!(parse_apj(json.as_bytes()).is_err());
    }

    #[test]
    fn apj_string_numbers_are_accepted() {
        let json =
            encode_apj(140, &[1, 2, 3, 4], &[]).replace("\"board_id\":140", "\"board_id\":\"140\"");
        assert_eq!(parse_apj(json.as_bytes()).unwrap().board_id, Some(140));
    }

    #[test]
    fn load_by_extension_and_sniff() {
        let apj = encode_apj(9, &[1, 2, 3, 4, 5], &[]);
        assert_eq!(
            load_firmware_bytes("a.apj", apj.as_bytes(), None)
                .unwrap()
                .board_id,
            Some(9)
        );
        assert_eq!(
            load_firmware_bytes("a.px4", apj.as_bytes(), None)
                .unwrap()
                .format,
            FirmwareFormat::Px4
        );
        assert_eq!(
            load_firmware_bytes("a.json", apj.as_bytes(), None)
                .unwrap()
                .format,
            FirmwareFormat::Apj
        );
        let hex = ":0400000001020304F2\n:00000001FF\n";
        let fw = load_firmware_bytes("x.HEX", hex.as_bytes(), Some(50)).unwrap();
        assert_eq!(fw.image, vec![1, 2, 3, 4]);
        assert_eq!(fw.board_id, Some(50));
        assert_eq!(fw.format, FirmwareFormat::Hex);
        assert_eq!(
            load_firmware_bytes("x.dat", hex.as_bytes(), None)
                .unwrap()
                .image_size,
            4
        );
        let bin = load_firmware_bytes("x.bin", &[9, 9, 9], None).unwrap();
        assert_eq!(bin.image, vec![9, 9, 9, 0xff]);
        assert!(load_firmware_bytes("x.zip", &[0, 1], None).is_err());
        assert!(load_firmware_bytes("x.hex", &[0xff, 0xfe], None).is_err());
        assert!(FirmwareImage::from_hex(":00000001FF", None).is_err());
    }

    #[test]
    fn load_file_from_disk() {
        let dir = std::env::temp_dir().join(format!("mp-hw-fw-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join("t.apj");
        std::fs::write(&p, encode_apj(3, &[1, 2, 3, 4], &[])).unwrap();
        assert_eq!(load_firmware_file(&p, None).unwrap().board_id, Some(3));
        assert!(load_firmware_file(&dir.join("missing.apj"), None).is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
