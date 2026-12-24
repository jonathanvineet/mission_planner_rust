//! `uavcan.protocol.file.BeginFirmwareUpdate` (service 40) and `uavcan.protocol.file.Read` (service 48), plus a
//! tiny in-memory file server answering Read requests.

use std::collections::HashMap;

use super::CanError;
use super::bits::{BitReader, BitWriter, len_bits};

pub const BEGIN_FIRMWARE_UPDATE_ID: u8 = 40;
pub const BEGIN_FIRMWARE_UPDATE_SIGNATURE: u64 = 0xB7D7_25DF_7272_4126;
pub const FILE_READ_ID: u8 = 48;
pub const FILE_READ_SIGNATURE: u64 = 0x8DCD_CA93_9F33_F678;

const PATH_MAX: usize = 200;
const ERRMSG_MAX: usize = 127;
/// Maximum data bytes per Read response.
pub const READ_CHUNK: usize = 256;

/// `uavcan.protocol.file.Error` values.
pub mod file_error {
    pub const OK: i16 = 0;
    pub const NOT_FOUND: i16 = 2;
    pub const IO_ERROR: i16 = 5;
    pub const INVALID_VALUE: i16 = 22;
    pub const UNKNOWN_ERROR: i16 = 32767;
}

/// BeginFirmwareUpdate response error codes.
pub mod begin_error {
    pub const OK: u8 = 0;
    pub const INVALID_MODE: u8 = 1;
    pub const IN_PROGRESS: u8 = 2;
    pub const UNKNOWN: u8 = 255;
}

fn err() -> CanError {
    CanError::TooShort("file")
}

fn write_path(w: &mut BitWriter, path: &str, tao: bool) {
    let b = &path.as_bytes()[..path.len().min(PATH_MAX)];
    if !tao {
        w.write(b.len() as u64, len_bits(PATH_MAX));
    }
    w.write_bytes(b);
}

fn read_path(r: &mut BitReader, tao: bool) -> Result<String, CanError> {
    let n = if tao {
        r.remaining_bytes().min(PATH_MAX)
    } else {
        (r.read(len_bits(PATH_MAX)).ok_or_else(err)? as usize).min(PATH_MAX)
    };
    Ok(crate::c_string(&r.read_bytes(n).ok_or_else(err)?))
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BeginFirmwareUpdateRequest {
    /// Node serving the file (us).
    pub source_node_id: u8,
    pub image_file_remote_path: String,
}

impl BeginFirmwareUpdateRequest {
    pub fn encode(&self, fd: bool) -> Vec<u8> {
        let mut w = BitWriter::new();
        w.write(u64::from(self.source_node_id), 8);
        write_path(&mut w, &self.image_file_remote_path, !fd);
        w.finish()
    }
    pub fn decode(p: &[u8], fd: bool) -> Result<Self, CanError> {
        let mut r = BitReader::new(p);
        let source_node_id = r.read(8).ok_or_else(err)? as u8;
        Ok(Self {
            source_node_id,
            image_file_remote_path: read_path(&mut r, !fd)?,
        })
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BeginFirmwareUpdateResponse {
    pub error: u8,
    pub message: String,
}

impl BeginFirmwareUpdateResponse {
    pub fn encode(&self, fd: bool) -> Vec<u8> {
        let mut w = BitWriter::new();
        w.write(u64::from(self.error), 8);
        let m = &self.message.as_bytes()[..self.message.len().min(ERRMSG_MAX)];
        if fd {
            w.write(m.len() as u64, len_bits(ERRMSG_MAX));
        }
        w.write_bytes(m);
        w.finish()
    }
    pub fn decode(p: &[u8], fd: bool) -> Result<Self, CanError> {
        let mut r = BitReader::new(p);
        let error = r.read(8).ok_or_else(err)? as u8;
        let n = if fd {
            (r.read(len_bits(ERRMSG_MAX)).ok_or_else(err)? as usize).min(ERRMSG_MAX)
        } else {
            r.remaining_bytes().min(ERRMSG_MAX)
        };
        Ok(Self {
            error,
            message: crate::c_string(&r.read_bytes(n).ok_or_else(err)?),
        })
    }
    /// OK or IN_PROGRESS both mean the node accepted the update.
    pub fn accepted(&self) -> bool {
        self.error == begin_error::OK || self.error == begin_error::IN_PROGRESS
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReadRequest {
    /// 40-bit offset.
    pub offset: u64,
    pub path: String,
}

impl ReadRequest {
    pub fn encode(&self, fd: bool) -> Vec<u8> {
        let mut w = BitWriter::new();
        w.write(self.offset & 0xFF_FFFF_FFFF, 40);
        write_path(&mut w, &self.path, !fd);
        w.finish()
    }
    pub fn decode(p: &[u8], fd: bool) -> Result<Self, CanError> {
        let mut r = BitReader::new(p);
        let offset = r.read(40).ok_or_else(err)?;
        Ok(Self {
            offset,
            path: read_path(&mut r, !fd)?,
        })
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReadResponse {
    pub error: i16,
    pub data: Vec<u8>,
}

impl ReadResponse {
    pub fn encode(&self, fd: bool) -> Vec<u8> {
        let mut w = BitWriter::new();
        w.write(self.error as u16 as u64, 16);
        let d = &self.data[..self.data.len().min(READ_CHUNK)];
        if fd {
            w.write(d.len() as u64, len_bits(READ_CHUNK));
        }
        w.write_bytes(d);
        w.finish()
    }
    pub fn decode(p: &[u8], fd: bool) -> Result<Self, CanError> {
        let mut r = BitReader::new(p);
        let error = r.read_signed(16).ok_or_else(err)? as i16;
        let n = if fd {
            (r.read(len_bits(READ_CHUNK)).ok_or_else(err)? as usize).min(READ_CHUNK)
        } else {
            r.remaining_bytes().min(READ_CHUNK)
        };
        Ok(Self {
            error,
            data: r.read_bytes(n).ok_or_else(err)?,
        })
    }
}

/// Files served to nodes, keyed by remote path (case-insensitive, like Mission Planner's `fw.bin`).
#[derive(Debug, Clone, Default)]
pub struct FileServer {
    files: HashMap<String, Vec<u8>>,
}

impl FileServer {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn serve(&mut self, path: &str, data: Vec<u8>) {
        self.files.insert(path.to_ascii_lowercase(), data);
    }

    pub fn size(&self, path: &str) -> Option<usize> {
        self.files.get(&path.to_ascii_lowercase()).map(Vec::len)
    }

    /// Answer a Read: up to 256 bytes at `offset`; a short (possibly empty) chunk signals end of file.
    pub fn read(&self, req: &ReadRequest) -> ReadResponse {
        match self.files.get(&req.path.to_ascii_lowercase()) {
            None => ReadResponse {
                error: file_error::NOT_FOUND,
                data: Vec::new(),
            },
            Some(f) => {
                let start = usize::try_from(req.offset)
                    .unwrap_or(usize::MAX)
                    .min(f.len());
                let end = start.saturating_add(READ_CHUNK).min(f.len());
                ReadResponse {
                    error: file_error::OK,
                    data: f.get(start..end).unwrap_or(&[]).to_vec(),
                }
            }
        }
    }
}

/// Image CRC from an ArduPilot AP_Periph app descriptor (`<8sQI` after one of two signatures), used to skip
/// flashing a node that already runs the same image.
pub fn app_descriptor_crc(image: &[u8]) -> Option<u64> {
    const SIGS: [[u8; 8]; 2] = [
        [0xd7, 0xe4, 0xf7, 0xba, 0xd0, 0x0f, 0x9b, 0xee],
        [0x40, 0xa2, 0xe4, 0xf1, 0x64, 0x68, 0x91, 0x06],
    ];
    for sig in SIGS {
        if let Some(pos) = image.windows(8).position(|w| w == sig) {
            let b = image.get(pos + 8..pos + 16)?;
            let mut a = [0u8; 8];
            a.copy_from_slice(b);
            return Some(u64::from_le_bytes(a));
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn begin_update_roundtrip() {
        let q = BeginFirmwareUpdateRequest {
            source_node_id: 127,
            image_file_remote_path: "fw.bin".into(),
        };
        let b = q.encode(false);
        assert_eq!(b, vec![127, b'f', b'w', b'.', b'b', b'i', b'n']);
        assert_eq!(BeginFirmwareUpdateRequest::decode(&b, false).unwrap(), q);
        assert_eq!(
            BeginFirmwareUpdateRequest::decode(&q.encode(true), true).unwrap(),
            q
        );
        let r = BeginFirmwareUpdateResponse {
            error: begin_error::IN_PROGRESS,
            message: "busy".into(),
        };
        assert_eq!(
            BeginFirmwareUpdateResponse::decode(&r.encode(false), false).unwrap(),
            r
        );
        assert_eq!(
            BeginFirmwareUpdateResponse::decode(&r.encode(true), true).unwrap(),
            r
        );
        assert!(r.accepted());
        assert!(
            !BeginFirmwareUpdateResponse {
                error: begin_error::INVALID_MODE,
                message: String::new()
            }
            .accepted()
        );
        assert!(BeginFirmwareUpdateRequest::decode(&[], false).is_err());
        assert!(BeginFirmwareUpdateResponse::decode(&[], false).is_err());
    }

    #[test]
    fn read_roundtrip() {
        let q = ReadRequest {
            offset: 0x12_3456_789A,
            path: "fw.bin".into(),
        };
        let b = q.encode(false);
        assert_eq!(&b[..5], &[0x9A, 0x78, 0x56, 0x34, 0x12]);
        assert_eq!(ReadRequest::decode(&b, false).unwrap(), q);
        assert_eq!(ReadRequest::decode(&q.encode(true), true).unwrap(), q);
        let r = ReadResponse {
            error: file_error::NOT_FOUND,
            data: vec![1, 2, 3],
        };
        assert_eq!(ReadResponse::decode(&r.encode(false), false).unwrap(), r);
        let mut fdb = r.encode(true);
        fdb.extend([0; 4]);
        assert_eq!(ReadResponse::decode(&fdb, true).unwrap(), r);
        assert_eq!(
            ReadResponse {
                error: -1,
                data: vec![]
            }
            .encode(false),
            vec![0xff, 0xff]
        );
        assert!(ReadRequest::decode(&[1, 2], false).is_err());
        assert!(ReadResponse::decode(&[1], false).is_err());
    }

    #[test]
    fn file_server_chunks() {
        let mut s = FileServer::new();
        s.serve("FW.bin", (0..600u32).map(|i| i as u8).collect());
        assert_eq!(s.size("fw.BIN"), Some(600));
        let r = s.read(&ReadRequest {
            offset: 0,
            path: "fw.bin".into(),
        });
        assert_eq!(r.data.len(), 256);
        let r = s.read(&ReadRequest {
            offset: 512,
            path: "fw.bin".into(),
        });
        assert_eq!(r.data.len(), 88);
        assert_eq!(r.data[0], 0);
        let r = s.read(&ReadRequest {
            offset: 10_000,
            path: "fw.bin".into(),
        });
        assert!(r.data.is_empty() && r.error == file_error::OK);
        assert_eq!(
            s.read(&ReadRequest {
                offset: 0,
                path: "x".into()
            })
            .error,
            file_error::NOT_FOUND
        );
    }

    #[test]
    fn app_descriptor() {
        let mut img = vec![0u8; 100];
        img.extend([0x40, 0xa2, 0xe4, 0xf1, 0x64, 0x68, 0x91, 0x06]);
        img.extend(0x1122_3344_5566_7788u64.to_le_bytes());
        img.extend([0; 4]);
        assert_eq!(app_descriptor_crc(&img), Some(0x1122_3344_5566_7788));
        assert_eq!(app_descriptor_crc(&[0; 20]), None);
        let truncated = [0xd7, 0xe4, 0xf7, 0xba, 0xd0, 0x0f, 0x9b, 0xee, 1];
        assert_eq!(app_descriptor_crc(&truncated), None);
    }
}
