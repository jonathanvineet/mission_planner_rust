# mp-mavlink

Transport and link layer: framing, connections, multi-link routing, signing, tlogs, test helpers.
Everything here is I/O on worker threads; nothing blocks the caller except `Link::open` for a TCP client
(waits up to `connect_timeout`) and `detect_baud` (call from a worker).

## Modules

| Module | What it provides |
|---|---|
| `lib.rs` | Shared contract: `MavTransport`, `Frame`, `MavMsg`, `Broadcaster`, `MemoryLink` / `memory_pair()`, `LinkError` |
| `framing` | `encode_frame`, streaming `Decoder` (v1+v2, resync on garbage, CRC/CRC_EXTRA check, early header/length validation), `decode_one`, `SigningConfig` / `Signer` (MAVLink 2 signing, replay protection, accept-unsigned, RADIO_STATUS exemption) |
| `sha256` | Dependency-free SHA-256 (signing, `SigningConfig::from_passphrase` = MP's `SHA256(passphrase)`) |
| `spec` | `ConnectionSpec` + `FromStr`/`Display` for MP/MAVProxy strings, `AUTO_BAUDS` |
| `link` | `Link` (serial, serial autobaud, UDP server/client, TCP client with reconnect, TCP server, tlog playback), `LinkConfig`, `PlaybackControl`, `RawPacket`, `link_pair()`, `detect_baud()` |
| `stats` | `LinkStats` (rx/tx bytes & packets per second, totals, CRC/garbage counts, signature rejects, per-sysid loss from sequence gaps, last heartbeat, peers, baud, reconnects), `RateMeter`, `SequenceTracker` |
| `manager` | `LinkManager`: many links, sysid/compid routing, dedupe across redundant links, forward/mirror outputs |
| `heartbeat` | `HeartbeatEmitter` (1 Hz GCS heartbeat on any transport), `gcs_heartbeat()` |
| `tlog` | `TlogWriter` / `TlogReader` / `parse_tlog` (MP format: 8-byte BE µs since epoch + raw frame) |
| `serial_ports` | `list_serial_ports()` with USB VID/PID, descriptor strings, `DeviceHint` (autopilot / bootloader / SiK radio), board names |
| `fault` | `FaultInjector<T: MavTransport>`: drop / duplicate / reorder / latency+jitter, deterministic seed |

## Connection strings

| String | Spec |
|---|---|
| `udp:0.0.0.0:14550`, `udpin:14550` | `UdpServer` (learns peers, replies to all heard in the last `udp_peer_timeout`) |
| `udpout:host:port` | `UdpClient` |
| `tcp:host:port` | `TcpClient` (reconnects every `reconnect_interval`) |
| `tcpin:0.0.0.0:5760` | `TcpServer` (multiple clients, broadcast writes) |
| `COM3:57600`, `/dev/ttyUSB0:115200`, `/dev/ttyACM0,921600`, `serial:/dev/ttyS1:9600` | `Serial` |
| `COM3`, `/dev/ttyUSB0:auto` | `SerialAuto` (tries 57600, 115200, 921600, 500000, 1500000, 38400, 19200, 9600 until a valid HEARTBEAT) |
| `flight.tlog`, `tlog:path@4` | `TlogPlayback { speed }` |

## Typical use (GUI / mp-core)

```rust
use mp_mavlink::*;
let link = std::sync::Arc::new(Link::open("udp:0.0.0.0:14550".parse()?, LinkConfig::default())?);
let rx = link.subscribe();                       // crossbeam Receiver<Frame>
let _hb = HeartbeatEmitter::start(link.clone(), MavHeader { system_id: 255, component_id: 190, sequence: 0 },
                                  std::time::Duration::from_secs(1))?;
link.send(&msg)?;                                // from gcs_sysid/compid; sequence assigned by link
link.start_tlog("2026-12-24.tlog")?;            // records both directions
let s: LinkStats = link.stats();                 // snapshot for the connection bar
link.set_signing(Some(SigningConfig::from_passphrase("key", 0).with_allow_unsigned(true)));
```

Tlog playback: `Link::open(ConnectionSpec::TlogPlayback{..})`, then `link.playback()` gives
`pause/resume/set_speed/seek_index/seek_fraction/seek_time_us/position/time_range/is_finished`.
Writes to a playback link are accepted and discarded.

Multiple links: `LinkManager::new()`, `open(spec, cfg)` / `add_link(Arc<Link>, LinkRole::Vehicle)` /
`add_transport(..)`, `open_forward(spec, cfg)` for mirrors, `subscribe()` (deduplicated), `send_routed(header, msg)`
(target_system → link it was heard on, else all), `routes()`, `systems()`, `stats(id)`. `LinkManager` is itself
a `MavTransport` (link id 0), so `mp-core` can drive it like a single link.

Tests in other crates: `FaultInjector::new(Arc::new(transport), FaultConfig::lossy(0.1, 0.05, 0.05))` wraps
any transport (e.g. a `memory_pair()` end) and implements `MavTransport`. `link_pair(cfg_a, cfg_b)` gives two
full-stack `Link`s over an in-memory byte pipe (framing, signing and stats are exercised).

## Notes / limits

* `MavHeader::system_id` is `u32` in mavlink 0.21; values > 255 are sent with the mavlink-rs SYSID32 flag.
* `Link::send*` always assigns the link's own sequence number; `send_raw` forwards bytes untouched.
* Latency measurement (TIMESYNC round-trip) is left to `mp-core`, which owns the request/response logic.
* `TlogPlayback` loads the record index (timestamp + raw bytes) into memory; very large tlogs cost RAM.
