//! Camera model: footprint, ground sample distance, overlap → lane spacing / trigger distance.
//! Formulas match Mission Planner's `GridUI.doCalc` / `getFOV`.

use crate::waypoint_file::FileError;
use quick_xml::Reader;
use quick_xml::events::Event;
use serde::{Deserialize, Serialize};

/// A camera definition (units as in Mission Planner's `cameras.xml`: mm and pixels).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Camera {
    pub name: String,
    pub focal_length_mm: f64,
    pub sensor_width_mm: f64,
    pub sensor_height_mm: f64,
    pub image_width_px: u32,
    pub image_height_px: u32,
}

/// Ground footprint of one image (m).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Footprint {
    /// Along the sensor width.
    pub width: f64,
    /// Along the sensor height.
    pub height: f64,
}

impl Camera {
    pub fn new(
        name: &str,
        focal_length_mm: f64,
        sensor_width_mm: f64,
        sensor_height_mm: f64,
        image_width_px: u32,
        image_height_px: u32,
    ) -> Self {
        Camera {
            name: name.to_string(),
            focal_length_mm,
            sensor_width_mm,
            sensor_height_mm,
            image_width_px,
            image_height_px,
        }
    }

    /// True when all dimensions are positive and finite.
    pub fn is_valid(&self) -> bool {
        [
            self.focal_length_mm,
            self.sensor_width_mm,
            self.sensor_height_mm,
        ]
        .iter()
        .all(|v| v.is_finite() && *v > 0.0)
            && self.image_width_px > 0
            && self.image_height_px > 0
    }

    /// Image footprint at height above ground `alt` (m).
    pub fn footprint(&self, alt: f64) -> Footprint {
        let scale = alt / self.focal_length_mm;
        Footprint {
            width: self.sensor_width_mm * scale,
            height: self.sensor_height_mm * scale,
        }
    }

    /// Horizontal / vertical field of view (radians).
    pub fn fov(&self) -> (f64, f64) {
        (
            2.0 * (self.sensor_width_mm / (2.0 * self.focal_length_mm)).atan(),
            2.0 * (self.sensor_height_mm / (2.0 * self.focal_length_mm)).atan(),
        )
    }

    /// Ground sample distance (m/pixel) at `alt`, computed from the image height as MP does.
    pub fn gsd(&self, alt: f64) -> f64 {
        self.footprint(alt).height / self.image_height_px.max(1) as f64
    }

    /// Altitude (m) that yields the requested GSD (m/pixel).
    pub fn altitude_for_gsd(&self, gsd: f64) -> f64 {
        gsd * self.image_height_px as f64 * self.focal_length_mm / self.sensor_height_mm
    }

    /// (trigger distance along track, lane spacing across track) in metres for the given
    /// overlap/sidelap percentages. `landscape` = MP's "camera direction" checkbox (image width
    /// across the track, the default).
    pub fn spacing(
        &self,
        alt: f64,
        overlap_pct: f64,
        sidelap_pct: f64,
        landscape: bool,
    ) -> (f64, f64) {
        let fp = self.footprint(alt);
        let (along, across) = if landscape {
            (fp.height, fp.width)
        } else {
            (fp.width, fp.height)
        };
        (
            (1.0 - overlap_pct / 100.0) * along,
            (1.0 - sidelap_pct / 100.0) * across,
        )
    }

    /// Minimum shutter speed denominator (1/x s) to keep motion blur under half a pixel at `speed` m/s.
    pub fn min_shutter(&self, alt: f64, speed: f64) -> f64 {
        let half = self.gsd(alt) / 2.0;
        if half <= 0.0 {
            0.0
        } else {
            (speed / half).floor()
        }
    }
}

/// Mission Planner's built-in camera list (`camerasBuiltin.xml`).
pub fn builtin_cameras() -> Vec<Camera> {
    const C: &[(&str, f64, f64, f64, u32, u32)] = &[
        ("Nikon aw100", 5.0, 6.16, 4.62, 4608, 3456),
        ("Canon SX230 HS", 5.0, 6.16, 4.62, 4000, 3000),
        ("Samsung s860", 6.3, 5.76, 4.29, 3264, 2448),
        ("Canon SX260-SX280", 4.5, 6.17, 4.55, 4000, 3000),
        ("Nex5 25mm", 25.0, 23.4, 15.6, 4592, 3056),
        ("Nex5 16mm", 16.0, 23.4, 15.6, 4592, 3056),
        ("Nex7 16mm", 16.0, 23.5, 15.6, 6000, 4000),
        ("Canon S110-S120", 5.2, 7.6, 5.7, 4000, 3000),
        ("Canon ELPH 520HS", 4.0, 6.17, 4.55, 3648, 2736),
        ("Canon ELPH 330HS", 4.3, 6.17, 4.55, 3648, 2736),
        ("Canon ELPH 115-130 IS", 5.0, 6.17, 4.55, 4608, 3072),
        ("Canon A2300-A2400", 5.0, 6.17, 4.55, 4608, 3456),
        ("Canon 5D Mk2", 5.0, 36.0, 24.0, 5616, 3744),
        ("NX1000", 20.0, 23.5, 15.7, 5472, 3648),
        ("FIREFLY 6S", 3.0, 6.2372, 4.7058, 4000, 3000),
        ("Sony A6000", 20.0, 23.5, 15.6, 6000, 4000),
        ("Sony A7R", 28.0, 35.9, 24.0, 7360, 4912),
        ("Parrot Sequoia Monochrome", 3.98, 4.8, 3.6, 1280, 960),
        ("Parrot Sequoia RGB", 4.88, 6.17, 4.63, 4608, 3456),
        ("Canon S120", 5.2, 7.6, 5.7, 4000, 3000),
        ("WX 500", 4.1, 6.17, 4.55, 4896, 3264),
        ("RedEdge", 5.5, 4.8, 3.6, 1280, 960),
        ("FLIR Vue 336 6,8mm", 6.8, 5.712, 4.352, 336, 256),
        ("FLIR Vue 336 9mm", 9.0, 5.712, 4.352, 336, 256),
        ("FLIR Vue 336 13mm", 13.0, 5.712, 4.352, 336, 256),
        ("FLIR Vue 640 9mm", 9.0, 10.88, 8.704, 640, 512),
        ("FLIR Vue 640 13mm", 13.0, 10.88, 8.704, 640, 512),
        ("FLIR Vue 640 19mm", 19.0, 10.88, 8.704, 640, 512),
        ("GoPro Hero 4 Black Wide", 2.46, 6.17, 4.56, 4000, 3000),
        ("Sony a7R2", 5.0, 6.16, 4.62, 4608, 3456),
        ("AeroHawk_8MP", 3.039, 3.674, 2.76, 3280, 2464),
    ];
    C.iter()
        .map(|(n, f, sw, sh, iw, ih)| Camera::new(n, *f, *sw, *sh, *iw, *ih))
        .collect()
}

/// Find a built-in camera by (case-insensitive) name.
pub fn find_camera(name: &str) -> Option<Camera> {
    builtin_cameras()
        .into_iter()
        .find(|c| c.name.eq_ignore_ascii_case(name))
}

/// Parse Mission Planner's `cameras.xml` (`<Camera><name/><flen/><imgh/><imgw/><senh/><senw/></Camera>`).
/// Incomplete or invalid entries are skipped.
pub fn parse_camera_xml(text: &str) -> Result<Vec<Camera>, FileError> {
    let mut r = Reader::from_str(text);
    r.config_mut().trim_text(true);
    let mut out = Vec::new();
    let mut cur: Option<Camera> = None;
    let mut buf = String::new();
    loop {
        match r.read_event().map_err(|e| FileError::Xml(e.to_string()))? {
            Event::Start(e) => {
                buf.clear();
                if e.local_name().as_ref() == b"Camera" {
                    cur = Some(Camera::new("", 0.0, 0.0, 0.0, 0, 0));
                }
            }
            Event::Text(t) => buf.push_str(&t.decode().map_err(|e| FileError::Xml(e.to_string()))?),
            Event::End(e) => {
                let name = String::from_utf8_lossy(e.local_name().as_ref()).into_owned();
                if name == "Camera" {
                    if let Some(c) = cur.take().filter(Camera::is_valid) {
                        out.push(c);
                    }
                } else if let Some(c) = cur.as_mut() {
                    let f = buf.trim().parse::<f64>().ok();
                    let u = || {
                        f.filter(|v| *v >= 0.0 && *v < u32::MAX as f64)
                            .map(|v| v as u32)
                            .unwrap_or(0)
                    };
                    match name.as_str() {
                        "name" => c.name = buf.trim().to_string(),
                        "flen" => c.focal_length_mm = f.unwrap_or(0.0),
                        "senw" => c.sensor_width_mm = f.unwrap_or(0.0),
                        "senh" => c.sensor_height_mm = f.unwrap_or(0.0),
                        "imgw" => c.image_width_px = u(),
                        "imgh" => c.image_height_px = u(),
                        _ => {}
                    }
                }
                buf.clear();
            }
            Event::Eof => break,
            _ => {}
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;
    use proptest::prelude::*;

    #[test]
    fn footprint_gsd_spacing() {
        let c = find_camera("Sony A6000").unwrap();
        assert!(c.is_valid());
        // 100 m, 20 mm lens, 23.5 x 15.6 sensor -> 117.5 x 78 m
        let fp = c.footprint(100.0);
        assert_abs_diff_eq!(fp.width, 117.5, epsilon = 1e-9);
        assert_abs_diff_eq!(fp.height, 78.0, epsilon = 1e-9);
        assert_abs_diff_eq!(c.gsd(100.0), 78.0 / 4000.0, epsilon = 1e-12); // 1.95 cm/px
        assert_abs_diff_eq!(c.altitude_for_gsd(0.0195), 100.0, epsilon = 1e-9);
        let (trig, lane) = c.spacing(100.0, 50.0, 60.0, true);
        assert_abs_diff_eq!(trig, 39.0, epsilon = 1e-9);
        assert_abs_diff_eq!(lane, 47.0, epsilon = 1e-9);
        let (trig, lane) = c.spacing(100.0, 50.0, 60.0, false);
        assert_abs_diff_eq!(trig, 58.75, epsilon = 1e-9);
        assert_abs_diff_eq!(lane, 31.2, epsilon = 1e-9);
        let (h, v) = c.fov();
        assert_abs_diff_eq!(h, 2.0 * (23.5f64 / 40.0).atan(), epsilon = 1e-12);
        assert!(v < h);
        assert_eq!(
            c.min_shutter(100.0, 10.0),
            (10.0 / (0.0195 / 2.0f64)).floor()
        );
        assert!(builtin_cameras().len() >= 30);
        assert!(find_camera("nope").is_none());
        assert!(!Camera::new("x", 0.0, 1.0, 1.0, 1, 1).is_valid());
    }

    #[test]
    fn camera_xml() {
        let x = r#"<?xml version="1.0"?><Cameras><Camera><name>Test</name><flen>5</flen><imgh>3000</imgh><imgw>4000</imgw><senh>4.62</senh><senw>6.16</senw></Camera><Camera><name>Bad</name></Camera></Cameras>"#;
        let c = parse_camera_xml(x).unwrap();
        assert_eq!(c.len(), 1);
        assert_eq!(c[0], Camera::new("Test", 5.0, 6.16, 4.62, 4000, 3000));
        assert!(
            parse_camera_xml("<a></b>").is_err() || parse_camera_xml("<a></b>").unwrap().is_empty()
        );
    }

    proptest! {
        #[test]
        fn xml_never_panics(s in "\\PC{0,200}") {
            let _ = parse_camera_xml(&s);
        }

        #[test]
        fn gsd_alt_inverse(alt in 1.0f64..1000.0) {
            let c = find_camera("Nex7 16mm").unwrap();
            prop_assert!((c.altitude_for_gsd(c.gsd(alt)) - alt).abs() < 1e-9);
        }
    }
}
