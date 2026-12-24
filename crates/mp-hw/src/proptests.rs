//! Property tests: malformed external input never panics.

use std::io::{Read, Write};
use std::time::Instant;

use proptest::prelude::*;

use crate::adsb::{parse_sbs_line, AdsbFeed, SbsFeed};
use crate::dronecan::{CanFrame, GetNodeInfoResponse, NodeStatus, Reassembler, signature_for};
use crate::fakes::{FakeBootloader, FakeSikModem};
use crate::firmware::{ihex::parse_hex, load_firmware_bytes, parse_apj, parse_manifest};
use crate::sik::{SikParams, parse_ati7};

proptest! {
    #![proptest_config(ProptestConfig { cases: 256, .. ProptestConfig::default() })]

    #[test]
    fn manifest_random_bytes(data in proptest::collection::vec(any::<u8>(), 0..512)) {
        let _ = parse_manifest(&data);
    }

    #[test]
    fn manifest_random_json(s in r#"\{"firmware":\[(\{("[a-z_-]{1,12}":("[ -~]{0,10}"|[0-9]{1,12}|null|\[\]|true),?){0,8}\},?){0,4}\]\}"#) {
        if let Ok(m) = parse_manifest(s.as_bytes()) {
            let b = crate::firmware::BoardQuery { board_id: Some(1), ..Default::default() };
            let q = crate::firmware::FirmwareQuery { vehicle_type: "Copter".into(), release: crate::firmware::ReleaseType::Official, frame: None };
            let _ = crate::firmware::select_candidates(&m, &b, &q);
        }
    }

    #[test]
    fn apj_random(data in proptest::collection::vec(any::<u8>(), 0..512)) {
        let _ = parse_apj(&data);
        let _ = load_firmware_bytes("x.apj", &data, None);
    }

    #[test]
    fn apj_random_fields(board in any::<i64>(), size in any::<i64>(), img in "[A-Za-z0-9+/=]{0,64}") {
        let json = format!(r#"{{"board_id":{board},"image":"{img}","image_size":{size},"extf_image":"{img}","extf_image_size":{size}}}"#);
        let _ = parse_apj(json.as_bytes());
    }

    #[test]
    fn hex_random_text(s in "(:[0-9A-F]{0,40}\n){0,10}") {
        if let Ok(h) = parse_hex(&s) {
            let _ = h.to_binary();
        }
    }

    #[test]
    fn hex_random_bytes(data in proptest::collection::vec(any::<u8>(), 0..256)) {
        let _ = load_firmware_bytes("x.hex", &data, Some(1));
        let _ = load_firmware_bytes("x.unknown", &data, None);
    }

    #[test]
    fn sbs_random(s in "[ -~]{0,200}") {
        let _ = parse_sbs_line(&s);
    }

    #[test]
    fn sbs_structured(fields in proptest::collection::vec("[-0-9A-Fa-f.~ ]{0,10}", 0..25)) {
        let line = format!("MSG,{}", fields.join(","));
        let _ = parse_sbs_line(&line);
    }

    #[test]
    fn sbs_feed_random_bytes(data in proptest::collection::vec(any::<u8>(), 0..2048)) {
        let mut f = SbsFeed::new(std::io::Cursor::new(data));
        let _ = f.poll(std::time::Duration::from_millis(50));
    }

    #[test]
    fn sik_parsers(s in "[ -~\r\n]{0,300}") {
        let _ = SikParams::parse(&s);
        let _ = parse_ati7(&s);
    }

    #[test]
    fn dronecan_random_frames(frames in proptest::collection::vec((any::<u32>(), proptest::collection::vec(any::<u8>(), 0..9)), 0..40)) {
        let mut r = Reassembler::new();
        let now = Instant::now();
        for (id, data) in frames {
            if let Some(t) = r.push(&CanFrame { id, data, bus: 0, fd: false }, now, &signature_for) {
                let _ = NodeStatus::decode(&t.payload);
                let _ = GetNodeInfoResponse::decode(&t.payload, t.fd);
            }
        }
    }

    #[test]
    fn dronecan_messages_random(data in proptest::collection::vec(any::<u8>(), 0..400)) {
        let _ = NodeStatus::decode(&data);
        let _ = GetNodeInfoResponse::decode(&data, false);
        let _ = GetNodeInfoResponse::decode(&data, true);
        for fd in [false, true] {
            let _ = crate::dronecan::GetSetRequest::decode(&data, fd);
            let _ = crate::dronecan::GetSetResponse::decode(&data, fd);
            let _ = crate::dronecan::BeginFirmwareUpdateRequest::decode(&data, fd);
            let _ = crate::dronecan::BeginFirmwareUpdateResponse::decode(&data, fd);
            let _ = crate::dronecan::ReadRequest::decode(&data, fd);
            let _ = crate::dronecan::ReadResponse::decode(&data, fd);
        }
        let _ = crate::dronecan::ExecuteOpcodeRequest::decode(&data);
        let _ = crate::dronecan::ExecuteOpcodeResponse::decode(&data);
        let _ = crate::dronecan::app_descriptor_crc(&data);
        let mut r = crate::dronecan::bits::BitReader::new(&data);
        while r.read(13).is_some() {}
    }

    #[test]
    fn fake_devices_random_writes(data in proptest::collection::vec(any::<u8>(), 0..600)) {
        let mut b = FakeBootloader::new(9, 1024);
        let _ = b.write(&data);
        let mut buf = [0u8; 64];
        let _ = b.read(&mut buf);
        let mut m = FakeSikModem::new(true);
        let _ = m.write(b"+++");
        let _ = m.write(&data);
        let _ = m.read(&mut buf);
    }

    #[test]
    fn param_roundtrip(name in "[A-Z_]{0,92}", v in any::<i64>(), idx in 0u16..8192, fd in any::<bool>()) {
        use crate::dronecan::{GetSetRequest, GetSetResponse, ParamValue, NumericValue};
        let q = GetSetRequest { index: idx, value: ParamValue::Integer(v), name: name.clone() };
        prop_assert_eq!(GetSetRequest::decode(&q.encode(fd), fd).unwrap(), q);
        let r = GetSetResponse { value: ParamValue::Integer(v), default_value: ParamValue::Empty, max_value: NumericValue::Integer(v), min_value: NumericValue::Empty, name };
        prop_assert_eq!(GetSetResponse::decode(&r.encode(fd), fd).unwrap(), r);
    }

    #[test]
    fn sik_bootloader_and_image_random(data in proptest::collection::vec(any::<u8>(), 0..300), text in ".{0,300}") {
        let mut f = crate::fakes::FakeSikBootloader::new(0x83, 0x91);
        let _ = f.write(&data);
        let mut buf = [0u8; 512];
        let _ = f.read(&mut buf);
        let _ = crate::sik::SikImage::parse(&text);
        let _ = crate::firmware::OtpInfo::parse(&data);
    }
}
