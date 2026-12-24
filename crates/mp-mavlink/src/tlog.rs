//! Mission Planner telemetry logs (`.tlog`): each record is an 8-byte big-endian timestamp in microseconds
//! since the Unix epoch followed by the raw MAVLink frame bytes exactly as sent/received.

use std::fs::File;
use std::io::{self, BufReader, BufWriter, Read, Write};
use std::path::Path;
use std::time::{SystemTime, UNIX_EPOCH};

use crate::framing::{DecodeOne, DecodedFrame, decode_one};

/// Current wall-clock time as µs since the Unix epoch.
pub fn now_unix_us() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_micros() as u64)
        .unwrap_or(0)
}

/// Timestamps outside [2000-01-01, 2100-01-01) are treated as garbage while resyncing.
const MIN_TS_US: u64 = 946_684_800_000_000;
const MAX_TS_US: u64 = 4_102_444_800_000_000;

/// One record of a tlog.
#[derive(Debug, Clone)]
pub struct TlogEntry {
    /// µs since the Unix epoch.
    pub timestamp_us: u64,
    pub frame: DecodedFrame,
}

/// Writes Mission Planner format tlogs.
pub struct TlogWriter<W: Write> {
    out: W,
    records: u64,
}

impl TlogWriter<BufWriter<File>> {
    /// Create (truncate) a tlog file.
    pub fn create(path: impl AsRef<Path>) -> io::Result<Self> {
        Ok(Self::new(BufWriter::new(File::create(path)?)))
    }
}

impl<W: Write> TlogWriter<W> {
    /// Wrap any writer.
    pub fn new(out: W) -> Self {
        Self { out, records: 0 }
    }
    /// Append one record with an explicit timestamp.
    pub fn write_raw(&mut self, timestamp_us: u64, frame: &[u8]) -> io::Result<()> {
        self.out.write_all(&timestamp_us.to_be_bytes())?;
        self.out.write_all(frame)?;
        self.records += 1;
        Ok(())
    }
    /// Append one record stamped with the current time.
    pub fn write_now(&mut self, frame: &[u8]) -> io::Result<()> {
        self.write_raw(now_unix_us(), frame)
    }
    /// Records written so far.
    pub fn records(&self) -> u64 {
        self.records
    }
    /// Flush buffered data.
    pub fn flush(&mut self) -> io::Result<()> {
        self.out.flush()
    }
    /// Flush and return the inner writer.
    pub fn into_inner(mut self) -> io::Result<W> {
        self.out.flush()?;
        Ok(self.out)
    }
}

/// Streaming tlog reader with resynchronisation over corrupt regions. Iterates [`TlogEntry`]s.
pub struct TlogReader<R: Read> {
    src: R,
    buf: Vec<u8>,
    pos: usize,
    eof: bool,
    skipped: u64,
    io_error: Option<io::Error>,
}

impl TlogReader<BufReader<File>> {
    /// Open a tlog file.
    pub fn open(path: impl AsRef<Path>) -> io::Result<Self> {
        Ok(Self::new(BufReader::new(File::open(path)?)))
    }
}

impl<R: Read> TlogReader<R> {
    /// Wrap any reader.
    pub fn new(src: R) -> Self {
        Self {
            src,
            buf: Vec::with_capacity(64 * 1024),
            pos: 0,
            eof: false,
            skipped: 0,
            io_error: None,
        }
    }
    /// Bytes skipped while resynchronising.
    pub fn skipped_bytes(&self) -> u64 {
        self.skipped
    }
    /// Read error that ended iteration early, if any.
    pub fn take_error(&mut self) -> Option<io::Error> {
        self.io_error.take()
    }

    fn fill(&mut self, need: usize) -> bool {
        while self.buf.len() - self.pos < need && !self.eof {
            if self.pos > 32 * 1024 {
                self.buf.drain(..self.pos);
                self.pos = 0;
            }
            let mut chunk = [0u8; 16 * 1024];
            match self.src.read(&mut chunk) {
                Ok(0) => self.eof = true,
                Ok(n) => self.buf.extend_from_slice(chunk.get(..n).unwrap_or(&[])),
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => {
                    self.io_error = Some(e);
                    self.eof = true;
                }
            }
        }
        self.buf.len() - self.pos >= need
    }
}

impl<R: Read> Iterator for TlogReader<R> {
    type Item = TlogEntry;

    fn next(&mut self) -> Option<TlogEntry> {
        loop {
            if !self.fill(8 + 8) {
                // fewer than a timestamp + minimal frame left
                let rest = self.buf.len() - self.pos;
                self.skipped += rest as u64;
                self.pos = self.buf.len();
                return None;
            }
            let avail = self.buf.get(self.pos..).unwrap_or(&[]);
            let ts = avail
                .get(..8)
                .map(|b| u64::from_be_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]));
            let ts_ok = ts.is_some_and(|t| (MIN_TS_US..MAX_TS_US).contains(&t));
            if ts_ok {
                match decode_one(avail.get(8..).unwrap_or(&[])) {
                    DecodeOne::Frame(frame, len) => {
                        self.pos += 8 + len;
                        return Some(TlogEntry {
                            timestamp_us: ts.unwrap_or(0),
                            frame: *frame,
                        });
                    }
                    DecodeOne::NeedMore if !self.eof => {
                        let have = avail.len();
                        if self.fill(have + 1) {
                            continue;
                        }
                    }
                    _ => {}
                }
            }
            self.pos += 1;
            self.skipped += 1;
        }
    }
}

/// Parse a whole in-memory tlog.
pub fn parse_tlog(bytes: &[u8]) -> Vec<TlogEntry> {
    TlogReader::new(bytes).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::framing::encode_frame;
    use mavlink::dialects::ardupilotmega::*;
    use mavlink::{MavHeader, MavlinkVersion};
    use proptest::prelude::*;

    fn frame(seq: u8) -> Vec<u8> {
        encode_frame(
            MavHeader {
                system_id: 1,
                component_id: 1,
                sequence: seq,
            },
            &MavMessage::HEARTBEAT(HEARTBEAT_DATA::default()),
            MavlinkVersion::V2,
            None,
        )
    }

    #[test]
    fn write_then_read() {
        let mut w = TlogWriter::new(Vec::new());
        let t0 = 1_700_000_000_000_000u64;
        for i in 0..10u8 {
            w.write_raw(t0 + u64::from(i) * 1000, &frame(i)).unwrap();
        }
        w.write_now(&frame(10)).unwrap();
        assert_eq!(w.records(), 11);
        w.flush().unwrap();
        let bytes = w.into_inner().unwrap();
        let entries = parse_tlog(&bytes);
        assert_eq!(entries.len(), 11);
        assert_eq!(entries[3].timestamp_us, t0 + 3000);
        assert_eq!(entries[3].frame.header.sequence, 3);
        assert!(now_unix_us() > t0);
    }

    #[test]
    fn resyncs_over_corruption() {
        let mut w = TlogWriter::new(Vec::new());
        let t0 = 1_700_000_000_000_000u64;
        w.write_raw(t0, &frame(0)).unwrap();
        let mut bytes = w.into_inner().unwrap();
        bytes.extend_from_slice(&[0xFD, 0x00, 0x13, 0x37, 0xFE]);
        let mut w = TlogWriter::new(bytes);
        w.write_raw(t0 + 5, &frame(1)).unwrap();
        let mut bytes = w.into_inner().unwrap();
        bytes.extend_from_slice(&[1, 2, 3]); // truncated tail
        let mut r = TlogReader::new(&bytes[..]);
        let e: Vec<_> = r.by_ref().collect();
        assert_eq!(e.len(), 2);
        assert_eq!(e[1].frame.header.sequence, 1);
        assert!(r.skipped_bytes() >= 8);
        assert!(r.take_error().is_none());
    }

    #[test]
    fn file_roundtrip() {
        let dir = std::env::temp_dir().join(format!("mpm-tlog-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join("a.tlog");
        let mut w = TlogWriter::create(&p).unwrap();
        w.write_now(&frame(5)).unwrap();
        drop(w.into_inner().unwrap());
        let e: Vec<_> = TlogReader::open(&p).unwrap().collect();
        assert_eq!(e.len(), 1);
        let _ = std::fs::remove_dir_all(dir);
    }

    proptest! {
        #[test]
        fn random_bytes_never_panic(data in proptest::collection::vec(any::<u8>(), 0..4096)) {
            let _ = parse_tlog(&data);
        }
    }
}
