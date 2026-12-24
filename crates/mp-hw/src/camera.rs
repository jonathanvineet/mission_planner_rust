//! Camera / video stream models from `CAMERA_INFORMATION` and `VIDEO_STREAM_INFORMATION` (no decoding).

use std::collections::BTreeMap;

use mavlink::dialects::ardupilotmega::{
    CAMERA_INFORMATION_DATA, COMMAND_LONG_DATA, CameraCapFlags, MavCmd, MavMessage,
    VIDEO_STREAM_INFORMATION_DATA, VideoStreamEncoding, VideoStreamStatusFlags, VideoStreamType,
};
use mp_mavlink::{Frame, MavMsg};

use crate::c_string;

/// MAVLink message ids used with MAV_CMD_REQUEST_MESSAGE.
pub const MSG_ID_CAMERA_INFORMATION: u32 = 259;
pub const MSG_ID_VIDEO_STREAM_INFORMATION: u32 = 269;

/// Camera capabilities summary.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CameraInfo {
    pub sysid: u8,
    pub compid: u8,
    pub vendor: String,
    pub model: String,
    /// `major.minor.patch.dev` decoded from the packed u32.
    pub firmware_version: String,
    pub focal_length_mm: f32,
    pub sensor_size_mm: (f32, f32),
    pub resolution: (u16, u16),
    pub lens_id: u8,
    pub definition_uri: String,
    pub definition_version: u16,
    pub can_capture_video: bool,
    pub can_capture_image: bool,
    pub has_modes: bool,
    pub has_video_stream: bool,
    pub has_tracking: bool,
    pub gimbal_device_id: u8,
}

/// Decode the packed firmware version (`(dev<<24)|(patch<<16)|(minor<<8)|major`).
pub fn decode_firmware_version(v: u32) -> String {
    format!(
        "{}.{}.{}.{}",
        v & 0xff,
        (v >> 8) & 0xff,
        (v >> 16) & 0xff,
        (v >> 24) & 0xff
    )
}

impl CameraInfo {
    pub fn from_mavlink(d: &CAMERA_INFORMATION_DATA, sysid: u8, compid: u8) -> Self {
        let f = d.flags;
        Self {
            sysid,
            compid,
            vendor: c_string(&d.vendor_name),
            model: c_string(&d.model_name),
            firmware_version: decode_firmware_version(d.firmware_version),
            focal_length_mm: d.focal_length,
            sensor_size_mm: (d.sensor_size_h, d.sensor_size_v),
            resolution: (d.resolution_h, d.resolution_v),
            lens_id: d.lens_id,
            definition_uri: c_string(&d.cam_definition_uri[..]),
            definition_version: d.cam_definition_version,
            can_capture_video: f.contains(CameraCapFlags::CAMERA_CAP_FLAGS_CAPTURE_VIDEO),
            can_capture_image: f.contains(CameraCapFlags::CAMERA_CAP_FLAGS_CAPTURE_IMAGE),
            has_modes: f.contains(CameraCapFlags::CAMERA_CAP_FLAGS_HAS_MODES),
            has_video_stream: f.contains(CameraCapFlags::CAMERA_CAP_FLAGS_HAS_VIDEO_STREAM),
            has_tracking: f.intersects(
                CameraCapFlags::CAMERA_CAP_FLAGS_HAS_TRACKING_POINT
                    | CameraCapFlags::CAMERA_CAP_FLAGS_HAS_TRACKING_RECTANGLE,
            ),
            gimbal_device_id: d.gimbal_device_id,
        }
    }

    /// Horizontal field of view from focal length and sensor width (degrees), when known.
    pub fn hfov_deg(&self) -> Option<f32> {
        (self.focal_length_mm > 0.0 && self.sensor_size_mm.0 > 0.0).then(|| {
            2.0 * (self.sensor_size_mm.0 / (2.0 * self.focal_length_mm))
                .atan()
                .to_degrees()
        })
    }
}

/// Stream transport.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum StreamKind {
    Rtsp,
    RtpUdp,
    TcpMpeg,
    MpegTs,
    Whep,
}

/// Stream encoding.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum StreamEncoding {
    Unknown,
    H264,
    H265,
}

/// One advertised video stream.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct VideoStream {
    pub sysid: u8,
    pub compid: u8,
    pub stream_id: u8,
    pub count: u8,
    pub kind: StreamKind,
    pub encoding: StreamEncoding,
    pub name: String,
    pub uri: String,
    pub resolution: (u16, u16),
    pub framerate: f32,
    pub bitrate_bps: u32,
    pub rotation_deg: u16,
    pub hfov_deg: u16,
    pub running: bool,
    pub thermal: bool,
}

impl VideoStream {
    pub fn from_mavlink(d: &VIDEO_STREAM_INFORMATION_DATA, sysid: u8, compid: u8) -> Self {
        Self {
            sysid,
            compid,
            stream_id: d.stream_id,
            count: d.count,
            kind: match d.mavtype {
                VideoStreamType::VIDEO_STREAM_TYPE_RTSP => StreamKind::Rtsp,
                VideoStreamType::VIDEO_STREAM_TYPE_RTPUDP => StreamKind::RtpUdp,
                VideoStreamType::VIDEO_STREAM_TYPE_TCP_MPEG => StreamKind::TcpMpeg,
                VideoStreamType::VIDEO_STREAM_TYPE_MPEG_TS => StreamKind::MpegTs,
                VideoStreamType::VIDEO_STREAM_TYPE_WHEP => StreamKind::Whep,
            },
            encoding: match d.encoding {
                VideoStreamEncoding::VIDEO_STREAM_ENCODING_H264 => StreamEncoding::H264,
                VideoStreamEncoding::VIDEO_STREAM_ENCODING_H265 => StreamEncoding::H265,
                VideoStreamEncoding::VIDEO_STREAM_ENCODING_UNKNOWN => StreamEncoding::Unknown,
            },
            name: c_string(&d.name[..]),
            uri: c_string(&d.uri[..]),
            resolution: (d.resolution_h, d.resolution_v),
            framerate: d.framerate,
            bitrate_bps: d.bitrate,
            rotation_deg: d.rotation,
            hfov_deg: d.hfov,
            running: d
                .flags
                .contains(VideoStreamStatusFlags::VIDEO_STREAM_STATUS_FLAGS_RUNNING),
            thermal: d
                .flags
                .contains(VideoStreamStatusFlags::VIDEO_STREAM_STATUS_FLAGS_THERMAL),
        }
    }

    /// A URL a player (GStreamer/ffmpeg) can open. For UDP/MPEG-TS streams the URI carries just the port.
    pub fn playback_url(&self) -> Option<String> {
        let uri = self.uri.trim();
        if uri.is_empty() {
            return None;
        }
        match self.kind {
            StreamKind::RtpUdp | StreamKind::MpegTs => {
                if uri.contains("://") {
                    Some(uri.to_string())
                } else {
                    let port = uri.rsplit(':').next()?.trim().parse::<u16>().ok()?;
                    Some(if self.kind == StreamKind::RtpUdp {
                        format!("udp://0.0.0.0:{port}")
                    } else {
                        format!("udp://@:{port}")
                    })
                }
            }
            StreamKind::TcpMpeg if !uri.contains("://") => Some(format!("tcp://{uri}")),
            _ => Some(uri.to_string()),
        }
    }
}

/// `MAV_CMD_REQUEST_MESSAGE` for a message id (param2 = stream id for video stream info, 0 = all).
pub fn request_message(
    target_system: u8,
    target_component: u8,
    message_id: u32,
    param2: f32,
) -> MavMsg {
    MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_REQUEST_MESSAGE,
        param1: message_id as f32,
        param2,
        target_system,
        target_component,
        ..Default::default()
    })
}

/// Request CAMERA_INFORMATION.
pub fn request_camera_information(target_system: u8, target_component: u8) -> MavMsg {
    request_message(
        target_system,
        target_component,
        MSG_ID_CAMERA_INFORMATION,
        0.0,
    )
}

/// Request VIDEO_STREAM_INFORMATION (stream 0 = all streams).
pub fn request_video_streams(target_system: u8, target_component: u8, stream_id: u8) -> MavMsg {
    request_message(
        target_system,
        target_component,
        MSG_ID_VIDEO_STREAM_INFORMATION,
        f32::from(stream_id),
    )
}

/// All cameras and streams seen on a link.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CameraRegistry {
    pub cameras: BTreeMap<(u8, u8), CameraInfo>,
    pub streams: BTreeMap<(u8, u8, u8), VideoStream>,
}

impl CameraRegistry {
    pub fn new() -> Self {
        Self::default()
    }

    /// Feed a frame; returns true if it updated the registry.
    pub fn handle_frame(&mut self, f: &Frame) -> bool {
        let (s, c) = (
            u8::try_from(f.header.system_id).unwrap_or(u8::MAX),
            f.header.component_id,
        );
        match &f.msg {
            MavMessage::CAMERA_INFORMATION(d) => {
                self.cameras
                    .insert((s, c), CameraInfo::from_mavlink(d, s, c));
                true
            }
            MavMessage::VIDEO_STREAM_INFORMATION(d) => {
                self.streams
                    .insert((s, c, d.stream_id), VideoStream::from_mavlink(d, s, c));
                true
            }
            _ => false,
        }
    }

    /// Streams belonging to one camera component, by stream id.
    pub fn streams_for(&self, sysid: u8, compid: u8) -> Vec<&VideoStream> {
        self.streams
            .values()
            .filter(|v| v.sysid == sysid && v.compid == compid)
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mp_mavlink::MavHeader;
    use std::time::Instant;

    fn frame(msg: MavMsg) -> Frame {
        Frame {
            header: MavHeader {
                system_id: 1,
                component_id: 100,
                sequence: 0,
            },
            msg,
            link_id: 0,
            rx_time: Instant::now(),
        }
    }

    fn cam() -> CAMERA_INFORMATION_DATA {
        let mut vendor = [0u8; 32];
        vendor[..4].copy_from_slice(b"Sony");
        let mut model = [0u8; 32];
        model[..4].copy_from_slice(b"A7R4");
        CAMERA_INFORMATION_DATA {
            firmware_version: 0x0403_0201,
            focal_length: 35.0,
            sensor_size_h: 35.7,
            sensor_size_v: 23.8,
            flags: CameraCapFlags::CAMERA_CAP_FLAGS_CAPTURE_IMAGE
                | CameraCapFlags::CAMERA_CAP_FLAGS_HAS_VIDEO_STREAM,
            resolution_h: 9504,
            resolution_v: 6336,
            vendor_name: vendor,
            model_name: model,
            cam_definition_uri: "http://cam/def.xml".into(),
            ..Default::default()
        }
    }

    #[test]
    fn camera_information_model() {
        let c = CameraInfo::from_mavlink(&cam(), 1, 100);
        assert_eq!(c.vendor, "Sony");
        assert_eq!(c.model, "A7R4");
        assert_eq!(c.firmware_version, "1.2.3.4");
        assert!(
            c.can_capture_image
                && c.has_video_stream
                && !c.can_capture_video
                && !c.has_tracking
                && !c.has_modes
        );
        assert_eq!(c.definition_uri, "http://cam/def.xml");
        assert!((c.hfov_deg().unwrap() - 54.0).abs() < 1.0);
        let no_lens = CameraInfo {
            focal_length_mm: 0.0,
            ..c
        };
        assert!(no_lens.hfov_deg().is_none());
        assert_eq!(decode_firmware_version(0), "0.0.0.0");
    }

    fn stream(kind: VideoStreamType, uri: &str) -> VIDEO_STREAM_INFORMATION_DATA {
        VIDEO_STREAM_INFORMATION_DATA {
            framerate: 30.0,
            bitrate: 4_000_000,
            flags: VideoStreamStatusFlags::VIDEO_STREAM_STATUS_FLAGS_RUNNING,
            resolution_h: 1920,
            resolution_v: 1080,
            stream_id: 1,
            count: 1,
            mavtype: kind,
            name: "main".into(),
            uri: uri.into(),
            encoding: VideoStreamEncoding::VIDEO_STREAM_ENCODING_H264,
            ..Default::default()
        }
    }

    #[test]
    fn video_stream_urls() {
        let v = VideoStream::from_mavlink(
            &stream(
                VideoStreamType::VIDEO_STREAM_TYPE_RTSP,
                "rtsp://192.168.1.10:8554/main",
            ),
            1,
            100,
        );
        assert_eq!(v.kind, StreamKind::Rtsp);
        assert_eq!(v.encoding, StreamEncoding::H264);
        assert!(v.running && !v.thermal);
        assert_eq!(v.resolution, (1920, 1080));
        assert_eq!(
            v.playback_url().as_deref(),
            Some("rtsp://192.168.1.10:8554/main")
        );
        let u = VideoStream::from_mavlink(
            &stream(VideoStreamType::VIDEO_STREAM_TYPE_RTPUDP, "5600"),
            1,
            100,
        );
        assert_eq!(u.playback_url().as_deref(), Some("udp://0.0.0.0:5600"));
        let ts = VideoStream::from_mavlink(
            &stream(VideoStreamType::VIDEO_STREAM_TYPE_MPEG_TS, "0.0.0.0:5601"),
            1,
            100,
        );
        assert_eq!(ts.playback_url().as_deref(), Some("udp://@:5601"));
        let tcp = VideoStream::from_mavlink(
            &stream(VideoStreamType::VIDEO_STREAM_TYPE_TCP_MPEG, "10.0.0.1:5000"),
            1,
            100,
        );
        assert_eq!(tcp.playback_url().as_deref(), Some("tcp://10.0.0.1:5000"));
        let bad = VideoStream::from_mavlink(
            &stream(VideoStreamType::VIDEO_STREAM_TYPE_RTPUDP, "port"),
            1,
            100,
        );
        assert_eq!(bad.playback_url(), None);
        let empty =
            VideoStream::from_mavlink(&stream(VideoStreamType::VIDEO_STREAM_TYPE_WHEP, ""), 1, 100);
        assert_eq!(empty.kind, StreamKind::Whep);
        assert_eq!(empty.playback_url(), None);
        let full = VideoStream::from_mavlink(
            &stream(VideoStreamType::VIDEO_STREAM_TYPE_RTPUDP, "udp://1.2.3.4:5"),
            1,
            100,
        );
        assert_eq!(full.playback_url().as_deref(), Some("udp://1.2.3.4:5"));
    }

    #[test]
    fn registry_and_requests() {
        let mut r = CameraRegistry::new();
        assert!(r.handle_frame(&frame(MavMessage::CAMERA_INFORMATION(cam()))));
        assert!(
            r.handle_frame(&frame(MavMessage::VIDEO_STREAM_INFORMATION(stream(
                VideoStreamType::VIDEO_STREAM_TYPE_RTSP,
                "rtsp://x"
            ))))
        );
        assert!(!r.handle_frame(&frame(MavMessage::HEARTBEAT(Default::default()))));
        assert_eq!(r.cameras.len(), 1);
        assert_eq!(r.streams_for(1, 100).len(), 1);
        assert!(r.streams_for(2, 100).is_empty());
        match request_camera_information(1, 100) {
            MavMessage::COMMAND_LONG(c) => {
                assert_eq!(c.command, MavCmd::MAV_CMD_REQUEST_MESSAGE);
                assert_eq!(c.param1, 259.0);
            }
            _ => unreachable!(),
        }
        match request_video_streams(1, 100, 0) {
            MavMessage::COMMAND_LONG(c) => assert_eq!(c.param1, 269.0),
            _ => unreachable!(),
        }
    }
}
