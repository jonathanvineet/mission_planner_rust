//! Connection specifications and parsing of Mission Planner / MAVProxy style connection strings.

use std::fmt;
use std::net::{SocketAddr, ToSocketAddrs};
use std::path::PathBuf;
use std::str::FromStr;

use crate::LinkError;

/// Baud rates tried by serial autodetect, in Mission Planner's order of likelihood.
pub const AUTO_BAUDS: [u32; 8] = [57600, 115200, 921600, 500000, 1500000, 38400, 19200, 9600];

/// Where a link connects to.
#[derive(Debug, Clone, PartialEq)]
pub enum ConnectionSpec {
    /// Serial port at a fixed baud.
    Serial { port: String, baud: u32 },
    /// Serial port; baud found by waiting for a valid heartbeat at each of [`AUTO_BAUDS`].
    SerialAuto { port: String },
    /// Listen for UDP on `bind`; replies go to every peer heard from (`udp:` / `udpin:`).
    UdpServer { bind: SocketAddr },
    /// Send UDP to `remote` from an ephemeral port (`udpout:`).
    UdpClient { remote: SocketAddr },
    /// Connect to a TCP server, reconnecting on loss (`tcp:`).
    TcpClient { remote: SocketAddr },
    /// Accept TCP clients on `bind` (`tcpin:`).
    TcpServer { bind: SocketAddr },
    /// Replay a Mission Planner `.tlog` at `speed`× real time.
    TlogPlayback { path: PathBuf, speed: f32 },
}

fn resolve(s: &str) -> Result<SocketAddr, LinkError> {
    if let Ok(a) = s.parse::<SocketAddr>() {
        return Ok(a);
    }
    s.to_socket_addrs()
        .map_err(|e| LinkError::InvalidSpec(format!("cannot resolve '{s}': {e}")))?
        .find(|a| a.is_ipv4())
        .or_else(|| s.to_socket_addrs().ok().and_then(|mut i| i.next()))
        .ok_or_else(|| LinkError::InvalidSpec(format!("cannot resolve '{s}'")))
}

/// Parse `"host:port"` or a bare `"port"` (meaning `0.0.0.0:port`) for listening sockets.
fn bind_addr(s: &str) -> Result<SocketAddr, LinkError> {
    if let Ok(port) = s.parse::<u16>() {
        return Ok(SocketAddr::from(([0, 0, 0, 0], port)));
    }
    resolve(s)
}

impl FromStr for ConnectionSpec {
    type Err = LinkError;

    fn from_str(input: &str) -> Result<Self, Self::Err> {
        let s = input.trim();
        if s.is_empty() {
            return Err(LinkError::InvalidSpec("empty connection string".into()));
        }
        let lower = s.to_ascii_lowercase();
        let after = |p: &str| s.get(p.len()..).unwrap_or("").trim();
        if lower.starts_with("udpin:") {
            return Ok(Self::UdpServer {
                bind: bind_addr(after("udpin:"))?,
            });
        }
        if lower.starts_with("udpout:") {
            return Ok(Self::UdpClient {
                remote: resolve(after("udpout:"))?,
            });
        }
        if lower.starts_with("udp:") {
            return Ok(Self::UdpServer {
                bind: bind_addr(after("udp:"))?,
            });
        }
        if lower.starts_with("tcpin:") {
            return Ok(Self::TcpServer {
                bind: bind_addr(after("tcpin:"))?,
            });
        }
        if lower.starts_with("tcp:") {
            return Ok(Self::TcpClient {
                remote: resolve(after("tcp:"))?,
            });
        }
        if lower.starts_with("tlog:") || lower.ends_with(".tlog") || lower.contains(".tlog@") {
            let body = if lower.starts_with("tlog:") {
                after("tlog:")
            } else {
                s
            };
            let (path, speed) = match body.rsplit_once('@') {
                Some((p, sp)) => {
                    let speed: f32 = sp.parse().map_err(|_| {
                        LinkError::InvalidSpec(format!("bad playback speed '{sp}'"))
                    })?;
                    (p, speed)
                }
                None => (body, 1.0),
            };
            if path.is_empty() || !speed.is_finite() || speed <= 0.0 {
                return Err(LinkError::InvalidSpec(format!("bad tlog spec '{input}'")));
            }
            return Ok(Self::TlogPlayback {
                path: PathBuf::from(path),
                speed,
            });
        }
        let body = if lower.starts_with("serial:") {
            after("serial:")
        } else {
            s
        };
        if let Some((port, tail)) = body.rsplit_once([':', ',', '@']) {
            if tail.eq_ignore_ascii_case("auto") {
                return non_empty_port(port).map(|port| Self::SerialAuto { port });
            }
            if let Ok(baud) = tail.parse::<u32>() {
                if baud == 0 {
                    return Err(LinkError::InvalidSpec("baud must be > 0".into()));
                }
                return non_empty_port(port).map(|port| Self::Serial { port, baud });
            }
        }
        if looks_like_serial(body) {
            return Ok(Self::SerialAuto {
                port: body.to_string(),
            });
        }
        Err(LinkError::InvalidSpec(format!(
            "unrecognised connection string '{input}'"
        )))
    }
}

fn non_empty_port(p: &str) -> Result<String, LinkError> {
    let p = p.trim();
    if p.is_empty() {
        Err(LinkError::InvalidSpec("missing serial port".into()))
    } else {
        Ok(p.to_string())
    }
}

fn looks_like_serial(s: &str) -> bool {
    let l = s.to_ascii_lowercase();
    l.starts_with("com") || l.starts_with("/dev/") || l.starts_with("\\\\.\\")
}

impl fmt::Display for ConnectionSpec {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Serial { port, baud } => write!(f, "{port}:{baud}"),
            Self::SerialAuto { port } => write!(f, "{port}:auto"),
            Self::UdpServer { bind } => write!(f, "udp:{bind}"),
            Self::UdpClient { remote } => write!(f, "udpout:{remote}"),
            Self::TcpClient { remote } => write!(f, "tcp:{remote}"),
            Self::TcpServer { bind } => write!(f, "tcpin:{bind}"),
            Self::TlogPlayback { path, speed } => write!(f, "tlog:{}@{speed}", path.display()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(s: &str) -> ConnectionSpec {
        s.parse().unwrap()
    }

    #[test]
    fn parses_network_strings() {
        assert_eq!(
            p("udp:0.0.0.0:14550"),
            ConnectionSpec::UdpServer {
                bind: "0.0.0.0:14550".parse().unwrap()
            }
        );
        assert_eq!(
            p("udpin:14551"),
            ConnectionSpec::UdpServer {
                bind: "0.0.0.0:14551".parse().unwrap()
            }
        );
        assert_eq!(
            p("udpout:127.0.0.1:14550"),
            ConnectionSpec::UdpClient {
                remote: "127.0.0.1:14550".parse().unwrap()
            }
        );
        assert_eq!(
            p("tcp:127.0.0.1:5760"),
            ConnectionSpec::TcpClient {
                remote: "127.0.0.1:5760".parse().unwrap()
            }
        );
        assert_eq!(
            p("TCPIN:0.0.0.0:5760"),
            ConnectionSpec::TcpServer {
                bind: "0.0.0.0:5760".parse().unwrap()
            }
        );
        assert!(
            matches!(p("tcp:localhost:5760"), ConnectionSpec::TcpClient { remote } if remote.port() == 5760)
        );
    }

    #[test]
    fn parses_serial_strings() {
        assert_eq!(
            p("COM3:57600"),
            ConnectionSpec::Serial {
                port: "COM3".into(),
                baud: 57600
            }
        );
        assert_eq!(
            p("/dev/ttyUSB0:115200"),
            ConnectionSpec::Serial {
                port: "/dev/ttyUSB0".into(),
                baud: 115200
            }
        );
        assert_eq!(
            p("/dev/ttyACM0,921600"),
            ConnectionSpec::Serial {
                port: "/dev/ttyACM0".into(),
                baud: 921600
            }
        );
        assert_eq!(
            p("serial:/dev/ttyS1:9600"),
            ConnectionSpec::Serial {
                port: "/dev/ttyS1".into(),
                baud: 9600
            }
        );
        assert_eq!(
            p("COM7"),
            ConnectionSpec::SerialAuto {
                port: "COM7".into()
            }
        );
        assert_eq!(
            p("/dev/ttyUSB1:auto"),
            ConnectionSpec::SerialAuto {
                port: "/dev/ttyUSB1".into()
            }
        );
    }

    #[test]
    fn parses_tlog() {
        assert_eq!(
            p("flight.tlog"),
            ConnectionSpec::TlogPlayback {
                path: "flight.tlog".into(),
                speed: 1.0
            }
        );
        assert_eq!(
            p("tlog:/x/y.tlog@4"),
            ConnectionSpec::TlogPlayback {
                path: "/x/y.tlog".into(),
                speed: 4.0
            }
        );
        assert!("tlog:a.tlog@0".parse::<ConnectionSpec>().is_err());
        assert!("tlog:a.tlog@x".parse::<ConnectionSpec>().is_err());
    }

    #[test]
    fn rejects_garbage() {
        for bad in [
            "",
            "   ",
            "foo",
            "udp:notanaddr",
            "tcp:",
            "COM3:0",
            ":57600",
            "udpout:nohostport",
        ] {
            assert!(bad.parse::<ConnectionSpec>().is_err(), "{bad}");
        }
    }

    #[test]
    fn display_roundtrips() {
        for s in [
            "udp:0.0.0.0:14550",
            "udpout:10.0.0.1:14550",
            "tcp:127.0.0.1:5760",
            "tcpin:0.0.0.0:5760",
            "COM3:57600",
            "COM3:auto",
            "tlog:a.tlog@2",
        ] {
            let spec = p(s);
            assert_eq!(p(&spec.to_string()), spec);
        }
    }
}
