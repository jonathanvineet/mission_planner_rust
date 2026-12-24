//! Byte-port helpers shared by the bootloader and SiK code.
//!
//! A "port" is anything `Read + Write`. Reads are expected to return either data, `Ok(0)`, or an
//! `ErrorKind::TimedOut` / `WouldBlock` error when no data is available (serialport behaviour); all helpers
//! here enforce their own deadlines on top of that.

use std::io::{self, ErrorKind, Read, Write};
use std::time::{Duration, Instant};

/// Marker for types usable as a device port.
pub trait BytePort: Read + Write + Send {}
impl<T: Read + Write + Send + ?Sized> BytePort for T {}

fn is_transient(e: &io::Error) -> bool {
    matches!(
        e.kind(),
        ErrorKind::TimedOut | ErrorKind::WouldBlock | ErrorKind::Interrupted
    )
}

/// Read exactly `buf.len()` bytes or fail with `TimedOut` once `timeout` elapses.
pub fn read_exact_timeout<P: Read + ?Sized>(
    p: &mut P,
    buf: &mut [u8],
    timeout: Duration,
) -> io::Result<()> {
    let deadline = Instant::now() + timeout;
    let mut pos = 0;
    while pos < buf.len() {
        let slot = buf.get_mut(pos..).unwrap_or(&mut []);
        match p.read(slot) {
            Ok(n) if n > 0 => pos += n,
            Ok(_) => idle_wait(deadline)?,
            Err(e) if is_transient(&e) => idle_wait(deadline)?,
            Err(e) => return Err(e),
        }
    }
    Ok(())
}

fn idle_wait(deadline: Instant) -> io::Result<()> {
    if Instant::now() >= deadline {
        return Err(io::Error::new(
            ErrorKind::TimedOut,
            "timeout waiting for device",
        ));
    }
    std::thread::sleep(Duration::from_micros(200));
    Ok(())
}

/// Read one byte with a timeout.
pub fn read_byte<P: Read + ?Sized>(p: &mut P, timeout: Duration) -> io::Result<u8> {
    let mut b = [0u8; 1];
    read_exact_timeout(p, &mut b, timeout)?;
    Ok(b[0])
}

/// Read whatever arrives until the port has been quiet for `idle`, or `max` total time elapsed.
pub fn read_until_idle<P: Read + ?Sized>(
    p: &mut P,
    idle: Duration,
    max: Duration,
) -> io::Result<Vec<u8>> {
    let start = Instant::now();
    let mut last_data = Instant::now();
    let mut out = Vec::new();
    let mut buf = [0u8; 256];
    loop {
        match p.read(&mut buf) {
            Ok(n) if n > 0 => {
                out.extend_from_slice(buf.get(..n).unwrap_or(&[]));
                last_data = Instant::now();
            }
            Ok(_) => {}
            Err(e) if is_transient(&e) => {}
            Err(e) => return Err(e),
        }
        let now = Instant::now();
        if now.duration_since(last_data) >= idle || now.duration_since(start) >= max {
            return Ok(out);
        }
        std::thread::sleep(Duration::from_micros(200));
    }
}

/// Discard pending input: read until the first empty read / timeout (bounded to 64 KiB).
pub fn drain_input<P: Read + ?Sized>(p: &mut P) -> io::Result<usize> {
    let mut total = 0;
    let mut buf = [0u8; 256];
    while total < 64 * 1024 {
        match p.read(&mut buf) {
            Ok(n) if n > 0 => total += n,
            Ok(_) => break,
            Err(e) if is_transient(&e) => break,
            Err(e) => return Err(e),
        }
    }
    Ok(total)
}

/// Write all bytes and flush.
pub fn write_all_flush<P: Write + ?Sized>(p: &mut P, data: &[u8]) -> io::Result<()> {
    p.write_all(data)?;
    p.flush()
}

/// Open a serial port with a short read timeout, suitable for the helpers above.
pub fn open_serial(
    name: &str,
    baud: u32,
    timeout: Duration,
) -> io::Result<Box<dyn serialport::SerialPort>> {
    serialport::new(name, baud)
        .timeout(timeout)
        .open()
        .map_err(|e| io::Error::other(format!("open {name}: {e}")))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;

    /// Reader that returns scripted chunks then TimedOut.
    struct Script(VecDeque<io::Result<Vec<u8>>>);
    impl Read for Script {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            match self.0.pop_front() {
                Some(Ok(v)) => {
                    let n = v.len().min(buf.len());
                    buf[..n].copy_from_slice(&v[..n]);
                    Ok(n)
                }
                Some(Err(e)) => Err(e),
                None => Err(io::Error::new(ErrorKind::TimedOut, "t")),
            }
        }
    }
    impl Write for Script {
        fn write(&mut self, b: &[u8]) -> io::Result<usize> {
            Ok(b.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn exact_read_across_chunks_and_timeout() {
        let mut s = Script(VecDeque::from(vec![
            Ok(vec![1, 2]),
            Ok(vec![]),
            Ok(vec![3]),
        ]));
        let mut b = [0u8; 3];
        read_exact_timeout(&mut s, &mut b, Duration::from_millis(100)).unwrap();
        assert_eq!(b, [1, 2, 3]);
        let e = read_byte(&mut s, Duration::from_millis(5)).unwrap_err();
        assert_eq!(e.kind(), ErrorKind::TimedOut);
    }

    #[test]
    fn hard_errors_propagate() {
        let mut s = Script(VecDeque::from(vec![Err(io::Error::new(
            ErrorKind::BrokenPipe,
            "x",
        ))]));
        assert_eq!(
            read_byte(&mut s, Duration::from_millis(5))
                .unwrap_err()
                .kind(),
            ErrorKind::BrokenPipe
        );
        let mut s = Script(VecDeque::from(vec![Err(io::Error::new(
            ErrorKind::BrokenPipe,
            "x",
        ))]));
        assert!(drain_input(&mut s).is_err());
        let mut s = Script(VecDeque::from(vec![Err(io::Error::new(
            ErrorKind::BrokenPipe,
            "x",
        ))]));
        assert!(
            read_until_idle(&mut s, Duration::from_millis(5), Duration::from_millis(50)).is_err()
        );
    }

    #[test]
    fn idle_and_drain() {
        let mut s = Script(VecDeque::from(vec![Ok(b"ab".to_vec()), Ok(b"c".to_vec())]));
        let v = read_until_idle(&mut s, Duration::from_millis(5), Duration::from_secs(1)).unwrap();
        assert_eq!(v, b"abc");
        let mut s = Script(VecDeque::from(vec![Ok(b"xyz".to_vec()), Ok(b"1".to_vec())]));
        assert_eq!(drain_input(&mut s).unwrap(), 4);
        write_all_flush(&mut s, b"hi").unwrap();
    }

    #[test]
    fn open_missing_serial_errors() {
        assert!(open_serial("/definitely/not/a/port", 115200, Duration::from_millis(10)).is_err());
    }
}
