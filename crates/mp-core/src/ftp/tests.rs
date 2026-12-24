use super::*;
use crate::testing::{FakeConfig, Faults, conn_pair};
use proptest::prelude::*;

const T: Duration = Duration::from_secs(30);

fn cfg(burst: bool) -> FtpConfig {
    FtpConfig {
        timeout: Duration::from_millis(120),
        retries: 10,
        burst,
        ..Default::default()
    }
}

fn blob(n: usize) -> Vec<u8> {
    (0..n).map(|i| (i * 31 % 251) as u8).collect()
}

#[test]
fn payload_roundtrip() {
    let p = FtpPayload {
        seq: 513,
        session: 2,
        opcode: op::ACK,
        req_opcode: op::READ_FILE,
        burst_complete: true,
        offset: 70000,
        data: vec![1, 2, 3],
    };
    let b = p.encode();
    assert_eq!(FtpPayload::decode(&b).unwrap(), p);
    let mut bad = b;
    bad[4] = 240;
    assert!(FtpPayload::decode(&bad).is_none());
    assert!(FtpPayload::decode(&[0u8; 5]).is_none());
    let nak = FtpPayload {
        opcode: op::NAK,
        data: vec![err::EOF],
        ..Default::default()
    };
    assert_eq!(nak.nak_code(), Some(err::EOF));
    assert_eq!(p.nak_code(), None);
    for c in 0..12 {
        assert!(!nak_name(c).is_empty());
    }
}

#[test]
fn dir_listing_parse() {
    let (e, n) = parse_dir_listing(b"Ffoo.bin\t1234\0Dlogs\0S\0D.\0Fnosize\0");
    assert_eq!(n, 5);
    assert_eq!(e.len(), 3);
    assert_eq!(
        e[0],
        DirEntry {
            name: "foo.bin".into(),
            kind: EntryKind::File,
            size: 1234
        }
    );
    assert_eq!(e[1].kind, EntryKind::Directory);
    assert_eq!(e[2].size, 0);
}

#[test]
fn write_read_list_crc_rename_remove() {
    let (conn, fake) = conn_pair(FakeConfig::default());
    let ftp = FtpClient::with_config(conn, cfg(true));
    let data = blob(5000);
    ftp.write_file("/APM/test.bin", data.clone())
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(fake.state().files["/APM/test.bin"], data);
    assert_eq!(
        ftp.read_file("/APM/test.bin")
            .wait_timeout(T)
            .unwrap()
            .unwrap(),
        data
    );
    let list = ftp.list("/APM").wait_timeout(T).unwrap().unwrap();
    assert!(list.iter().any(|e| e.name == "test.bin" && e.size == 5000));
    assert_eq!(
        ftp.crc32("/APM/test.bin").wait_timeout(T).unwrap().unwrap(),
        crc32_of(&data)
    );
    ftp.mkdir("/APM/sub").wait_timeout(T).unwrap().unwrap();
    assert!(ftp.mkdir("/APM/sub").wait_timeout(T).unwrap().is_err());
    let list = ftp.list("/APM").wait_timeout(T).unwrap().unwrap();
    assert!(
        list.iter()
            .any(|e| e.name == "sub" && e.kind == EntryKind::Directory)
    );
    ftp.rename("/APM/test.bin", "/APM/t2.bin")
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert!(
        ftp.read_file("/APM/test.bin")
            .wait_timeout(T)
            .unwrap()
            .is_err()
    );
    ftp.remove("/APM/t2.bin").wait_timeout(T).unwrap().unwrap();
    assert!(matches!(
        ftp.remove("/APM/t2.bin").wait_timeout(T).unwrap(),
        Err(CoreError::Ftp(_))
    ));
    ftp.rmdir("/APM/sub").wait_timeout(T).unwrap().unwrap();
    ftp.reset_sessions().wait_timeout(T).unwrap().unwrap();
    assert!(ftp.list("/nope").wait_timeout(T).unwrap().is_err());
    let dest = std::env::temp_dir().join(format!("mpcore-ftp-{}.bin", std::process::id()));
    ftp.write_file("/APM/d.bin", data.clone())
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(
        ftp.download("/APM/d.bin", dest.clone())
            .wait_timeout(T)
            .unwrap()
            .unwrap(),
        5000
    );
    assert_eq!(std::fs::read(&dest).unwrap(), data);
    let _ = std::fs::remove_file(dest);
    // empty file
    ftp.write_file("/APM/empty", Vec::new())
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert!(
        ftp.read_file("/APM/empty")
            .wait_timeout(T)
            .unwrap()
            .unwrap()
            .is_empty()
    );
    assert!(ftp.read_file("").wait_timeout(T).unwrap().is_err());
    assert!(
        ftp.rename("/a", &"x".repeat(300))
            .wait_timeout(T)
            .unwrap()
            .is_err()
    );
}

#[test]
fn plain_read_mode() {
    let (conn, fake) = conn_pair(FakeConfig::default());
    let data = blob(1000);
    fake.with_state(|s| s.files.insert("/f".into(), data.clone()));
    let ftp = FtpClient::with_config(conn, cfg(false));
    assert_eq!(ftp.read_file("/f").wait_timeout(T).unwrap().unwrap(), data);
}

#[test]
fn burst_read_lossy_fills_gaps() {
    let fcfg = FakeConfig {
        faults: Faults {
            drop: 0.2,
            reorder: 0.1,
            duplicate: 0.1,
            seed: 9,
            ..Default::default()
        },
        burst_len: 8,
        ..Default::default()
    };
    let (conn, fake) = conn_pair(fcfg);
    let data = blob(20_000);
    fake.with_state(|s| s.files.insert("/big".into(), data.clone()));
    let ftp = FtpClient::with_config(conn, cfg(true));
    let got = ftp.read_file("/big").wait_timeout(T).unwrap().unwrap();
    assert_eq!(got.len(), data.len());
    assert_eq!(got, data);
}

#[test]
fn lossy_write_and_list() {
    let fcfg = FakeConfig {
        faults: Faults {
            drop: 0.25,
            seed: 21,
            ..Default::default()
        },
        ..Default::default()
    };
    let (conn, fake) = conn_pair(fcfg);
    let ftp = FtpClient::with_config(conn, cfg(true));
    let data = blob(3000);
    ftp.write_file("/APM/w.bin", data.clone())
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(fake.state().files["/APM/w.bin"], data);
    for i in 0..30 {
        fake.with_state(|s| s.files.insert(format!("/APM/file_{i:02}.txt"), vec![0; i]));
    }
    let list = ftp.list("/APM").wait_timeout(T).unwrap().unwrap();
    assert_eq!(list.len(), 31);
}

#[test]
fn disabled_and_silent() {
    let (conn, fake) = conn_pair(FakeConfig {
        ftp_enabled: false,
        ..Default::default()
    });
    let ftp = FtpClient::with_config(conn.clone(), cfg(true));
    assert!(matches!(
        ftp.read_file("/x").wait_timeout(T).unwrap(),
        Err(CoreError::Ftp(_))
    ));
    fake.set_silent(true);
    let ftp = FtpClient::with_config(
        conn,
        FtpConfig {
            timeout: Duration::from_millis(30),
            retries: 1,
            burst: true,
            ..Default::default()
        },
    );
    assert!(matches!(
        ftp.list("/").wait_timeout(T).unwrap(),
        Err(CoreError::Timeout(_))
    ));
    let (a, _b) = mp_mavlink::memory_pair();
    let none = FtpClient::new(Conn::new(std::sync::Arc::new(a), 255, 190, None));
    assert!(matches!(
        none.list("/").wait_timeout(T).unwrap(),
        Err(CoreError::NoTarget)
    ));
}

proptest! {
    #[test]
    fn decode_never_panics(b in proptest::collection::vec(any::<u8>(), 0..260)) {
        let _ = FtpPayload::decode(&b);
        let _ = parse_dir_listing(&b);
    }
}

#[test]
fn open_wo_write_at_and_truncate() {
    let (conn, fake) = conn_pair(FakeConfig::default());
    let ftp = FtpClient::with_config(conn, cfg(true));
    let data = blob(1000);
    ftp.write_file("/APM/a.bin", data.clone())
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    ftp.write_at("/APM/a.bin", 500, vec![0xAA; 600])
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    let f = fake.state().files["/APM/a.bin"].clone();
    assert_eq!(f.len(), 1100);
    assert_eq!(&f[..500], &data[..500]);
    assert!(f[500..].iter().all(|b| *b == 0xAA));
    ftp.truncate("/APM/a.bin", 300)
        .wait_timeout(T)
        .unwrap()
        .unwrap();
    assert_eq!(fake.state().files["/APM/a.bin"], data[..300].to_vec());
    assert!(
        ftp.write_at("/APM/missing.bin", 0, vec![1])
            .wait_timeout(T)
            .unwrap()
            .is_err()
    );
    assert!(
        ftp.truncate("/APM/missing.bin", 0)
            .wait_timeout(T)
            .unwrap()
            .is_err()
    );
}

#[test]
fn burst_write_lossy_and_stop_and_wait() {
    for window in [1usize, 8] {
        let (conn, fake) = conn_pair(FakeConfig {
            faults: Faults {
                drop: 0.15,
                duplicate: 0.1,
                reorder: 0.1,
                drop_incoming: 0.1,
                seed: 7 + window as u64,
            },
            ..Default::default()
        });
        let ftp = FtpClient::with_config(
            conn,
            FtpConfig {
                write_window: window,
                ..cfg(true)
            },
        );
        let data = blob(239 * 20 + 17);
        ftp.write_file("/APM/big.bin", data.clone())
            .wait_timeout(T)
            .unwrap()
            .unwrap();
        let mut tries = 0;
        while fake.state().files.get("/APM/big.bin") != Some(&data) && tries < 50 {
            std::thread::sleep(Duration::from_millis(20));
            tries += 1;
        }
        assert_eq!(fake.state().files["/APM/big.bin"], data, "window {window}");
    }
}
