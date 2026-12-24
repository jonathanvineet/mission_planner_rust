//! Map loaders: ROS `map_server` maps (YAML metadata + PGM image) and plain PNG floor plans.
//!
//! ROS maps live in an ENU-style frame (x = east, y = north, REP-103); `origin` is the pose of the
//! lower-left pixel. We convert to the NED-aligned [`OccupancyGrid`]: north = y, east = x. Map yaw must be
//! zero (map_server's default); rotated maps are rejected with a clear error.

use serde::{Deserialize, Serialize};

use super::PlanError;
use super::grid::{Cell, OccupancyGrid};
use crate::frames::Ned;

/// Parsed ROS map YAML.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RosMapMeta {
    pub image: String,
    pub resolution: f64,
    /// [x (east), y (north), yaw] of the lower-left pixel.
    pub origin: [f64; 3],
    pub negate: bool,
    pub occupied_thresh: f64,
    pub free_thresh: f64,
}

fn parse_f64(key: &str, v: &str) -> Result<f64, PlanError> {
    v.trim()
        .parse::<f64>()
        .map_err(|_| PlanError::MapFormat(format!("{key}: '{v}' is not a number")))
}

/// Parse the small YAML subset used by ROS map files (`key: value`, `origin: [x, y, yaw]`, comments).
pub fn parse_ros_yaml(text: &str) -> Result<RosMapMeta, PlanError> {
    let mut image = None;
    let mut resolution = None;
    let mut origin = None;
    let mut negate = false;
    let mut occ = 0.65;
    let mut free = 0.196;
    for raw in text.lines() {
        let line = raw.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        let Some((k, v)) = line.split_once(':') else {
            continue;
        };
        let k = k.trim();
        let v = v.trim();
        match k {
            "image" => image = Some(v.trim_matches(|c| c == '"' || c == '\'').to_string()),
            "resolution" => resolution = Some(parse_f64(k, v)?),
            "origin" => {
                let inner = v.trim_start_matches('[').trim_end_matches(']');
                let vals: Result<Vec<f64>, _> = inner.split(',').map(|s| parse_f64(k, s)).collect();
                let vals = vals?;
                if vals.len() != 3 {
                    return Err(PlanError::MapFormat("origin must have 3 values".into()));
                }
                origin = Some([vals[0], vals[1], vals[2]]);
            }
            "negate" => negate = matches!(v, "1" | "true" | "True"),
            "occupied_thresh" => occ = parse_f64(k, v)?,
            "free_thresh" => free = parse_f64(k, v)?,
            _ => {}
        }
    }
    let resolution = resolution.ok_or_else(|| PlanError::MapFormat("missing resolution".into()))?;
    if !(resolution.is_finite() && resolution > 0.0) {
        return Err(PlanError::MapFormat("resolution must be > 0".into()));
    }
    Ok(RosMapMeta {
        image: image.ok_or_else(|| PlanError::MapFormat("missing image".into()))?,
        resolution,
        origin: origin.ok_or_else(|| PlanError::MapFormat("missing origin".into()))?,
        negate,
        occupied_thresh: occ,
        free_thresh: free,
    })
}

/// Greyscale image decoded from PGM: row 0 = top.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GrayImage {
    pub width: usize,
    pub height: usize,
    pub maxval: u16,
    pub pixels: Vec<u16>,
}

fn pgm_tokens(data: &[u8], count: usize) -> Result<(Vec<String>, usize), PlanError> {
    let mut toks = Vec::new();
    let mut i = 0;
    while toks.len() < count {
        while i < data.len() && data.get(i).is_some_and(|b| b.is_ascii_whitespace()) {
            i += 1;
        }
        if data.get(i) == Some(&b'#') {
            while i < data.len() && data.get(i) != Some(&b'\n') {
                i += 1;
            }
            continue;
        }
        let start = i;
        while i < data.len()
            && data
                .get(i)
                .is_some_and(|b| !b.is_ascii_whitespace() && *b != b'#')
        {
            i += 1;
        }
        if start == i {
            return Err(PlanError::MapFormat("truncated PGM header".into()));
        }
        toks.push(String::from_utf8_lossy(data.get(start..i).unwrap_or_default()).into_owned());
    }
    Ok((toks, i))
}

/// Decode binary (P5) or ASCII (P2) PGM.
pub fn parse_pgm(data: &[u8]) -> Result<GrayImage, PlanError> {
    let (h, pos) = pgm_tokens(data, 4)?;
    let magic = h.first().map(String::as_str).unwrap_or("");
    let num = |s: &String| {
        s.parse::<usize>()
            .map_err(|_| PlanError::MapFormat(format!("bad PGM number '{s}'")))
    };
    let width = num(&h[1])?;
    let height = num(&h[2])?;
    let maxval = num(&h[3])?;
    if width == 0 || height == 0 || maxval == 0 || maxval > 65535 {
        return Err(PlanError::MapFormat("bad PGM dimensions".into()));
    }
    let n = width
        .checked_mul(height)
        .filter(|n| *n <= super::grid::MAX_CELLS)
        .ok_or_else(|| PlanError::MapFormat("PGM too large".into()))?;
    let pixels: Vec<u16> = match magic {
        "P5" => {
            let body = data.get(pos + 1..).unwrap_or_default();
            let bpp = if maxval > 255 { 2 } else { 1 };
            if body.len() < n * bpp {
                return Err(PlanError::MapFormat("PGM pixel data truncated".into()));
            }
            if bpp == 1 {
                body.iter().take(n).map(|b| u16::from(*b)).collect()
            } else {
                body.chunks_exact(2)
                    .take(n)
                    .map(|c| u16::from_be_bytes([c[0], c[1]]))
                    .collect()
            }
        }
        "P2" => {
            let (toks, _) = pgm_tokens(data, 4 + n)?;
            toks[4..]
                .iter()
                .map(|t| {
                    t.parse::<u16>()
                        .map_err(|_| PlanError::MapFormat(format!("bad PGM pixel '{t}'")))
                })
                .collect::<Result<_, _>>()?
        }
        _ => {
            return Err(PlanError::MapFormat(format!(
                "unsupported PGM magic '{magic}'"
            )));
        }
    };
    Ok(GrayImage {
        width,
        height,
        maxval: maxval as u16,
        pixels,
    })
}

/// Build an occupancy grid from a ROS map.
pub fn grid_from_ros(meta: &RosMapMeta, img: &GrayImage) -> Result<OccupancyGrid, PlanError> {
    if meta.origin[2].abs() > 1e-6 {
        return Err(PlanError::MapFormat(
            "rotated ROS maps (origin yaw != 0) are not supported".into(),
        ));
    }
    let origin = Ned::new(meta.origin[1], meta.origin[0], 0.0);
    let mut g = OccupancyGrid::new(
        img.height,
        img.width,
        meta.resolution,
        origin,
        Cell::Unknown,
    )?;
    let maxv = f64::from(img.maxval);
    for row in 0..img.height {
        for col in 0..img.width {
            let v = f64::from(img.pixels.get(row * img.width + col).copied().unwrap_or(0));
            let p = if meta.negate {
                v / maxv
            } else {
                (maxv - v) / maxv
            };
            let c = if p > meta.occupied_thresh {
                Cell::Occupied
            } else if p < meta.free_thresh {
                Cell::Free
            } else {
                Cell::Unknown
            };
            g.set(img.height - 1 - row, col, c);
        }
    }
    Ok(g)
}

/// Convenience: YAML text + PGM bytes → grid.
pub fn load_ros_map(yaml: &str, pgm: &[u8]) -> Result<OccupancyGrid, PlanError> {
    let meta = parse_ros_yaml(yaml)?;
    let img = parse_pgm(pgm)?;
    grid_from_ros(&meta, &img)
}

/// Load a PNG (or JPEG) floor plan: dark pixels (< `dark_threshold`, 0..255) are walls, transparent
/// pixels are unknown, the rest free. `origin` = NED of the bottom-left corner; `resolution` m/pixel.
pub fn load_image_map(
    bytes: &[u8],
    resolution: f64,
    origin: Ned,
    dark_threshold: u8,
) -> Result<OccupancyGrid, PlanError> {
    let img = image::load_from_memory(bytes)
        .map_err(|e| PlanError::MapFormat(format!("image: {e}")))?
        .to_luma_alpha8();
    let (w, h) = (img.width() as usize, img.height() as usize);
    let mut g = OccupancyGrid::new(h, w, resolution, origin, Cell::Unknown)?;
    for (x, y, px) in img.enumerate_pixels() {
        let [l, a] = px.0;
        let c = if a < 128 {
            Cell::Unknown
        } else if l < dark_threshold {
            Cell::Occupied
        } else {
            Cell::Free
        };
        g.set(h - 1 - y as usize, x as usize, c);
    }
    Ok(g)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    const YAML: &str = "image: map.pgm # comment\nresolution: 0.5\norigin: [-1.0, 2.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";

    #[test]
    fn yaml_parse() {
        let m = parse_ros_yaml(YAML).unwrap();
        assert_eq!(m.image, "map.pgm");
        assert_eq!(m.resolution, 0.5);
        assert_eq!(m.origin, [-1.0, 2.0, 0.0]);
        assert!(!m.negate);
        assert!(parse_ros_yaml("resolution: 1\norigin: [0,0,0]").is_err());
        assert!(parse_ros_yaml("image: a\norigin: [0,0,0]").is_err());
        assert!(parse_ros_yaml("image: a\nresolution: x").is_err());
        assert!(parse_ros_yaml("image: a\nresolution: 1\norigin: [0,0]").is_err());
        assert!(parse_ros_yaml("image: a\nresolution: -1\norigin: [0,0,0]").is_err());
        assert!(
            parse_ros_yaml("image: 'a'\nresolution: 1\norigin: [0,0,0]\nnegate: 1")
                .unwrap()
                .negate
        );
    }

    fn p5(w: usize, h: usize, px: &[u8]) -> Vec<u8> {
        let mut v = format!("P5\n# made by test\n{w} {h}\n255\n").into_bytes();
        v.extend_from_slice(px);
        v
    }

    #[test]
    fn pgm_p5_p2_and_grid() {
        // 3 wide x 2 tall: top row: black, white, grey; bottom row: white white white
        let img = parse_pgm(&p5(3, 2, &[0, 254, 205, 254, 254, 254])).unwrap();
        assert_eq!((img.width, img.height, img.maxval), (3, 2, 255));
        let ascii = parse_pgm(b"P2\n3 2\n255\n0 254 205\n254 254 254\n").unwrap();
        assert_eq!(ascii, img);
        let g = load_ros_map(YAML, &p5(3, 2, &[0, 254, 205, 254, 254, 254])).unwrap();
        assert_eq!(g.rows, 2);
        assert_eq!(g.cols, 3);
        assert_eq!(g.origin, Ned::new(2.0, -1.0, 0.0));
        // top row (row 0) is northmost (i = 1)
        assert_eq!(g.get(1, 0), Some(Cell::Occupied));
        assert_eq!(g.get(1, 1), Some(Cell::Free));
        assert_eq!(g.get(1, 2), Some(Cell::Unknown));
        assert_eq!(g.get(0, 0), Some(Cell::Free));
        // 16-bit
        let mut v = b"P5 1 1 65535\n".to_vec();
        v.extend_from_slice(&[0xff, 0xff]);
        assert_eq!(parse_pgm(&v).unwrap().pixels, vec![65535]);
    }

    #[test]
    fn pgm_errors_and_rotation() {
        assert!(parse_pgm(b"P6\n1 1\n255\n\0").is_err());
        assert!(parse_pgm(b"P5\n2 2\n255\n\0").is_err());
        assert!(parse_pgm(b"P5\n0 2\n255\n").is_err());
        assert!(parse_pgm(b"P5\n").is_err());
        assert!(parse_pgm(b"P2\n2 1\n255\n1 x").is_err());
        assert!(parse_pgm(b"P5 a 1 255 ").is_err());
        let mut meta = parse_ros_yaml(YAML).unwrap();
        meta.origin[2] = 0.5;
        let img = parse_pgm(&p5(1, 1, &[0])).unwrap();
        assert!(grid_from_ros(&meta, &img).is_err());
        meta.origin[2] = 0.0;
        meta.negate = true;
        assert_eq!(
            grid_from_ros(&meta, &img).unwrap().get(0, 0),
            Some(Cell::Free)
        );
    }

    #[test]
    fn png_map() {
        let mut img = image::RgbaImage::new(4, 2);
        for p in img.pixels_mut() {
            *p = image::Rgba([255, 255, 255, 255]);
        }
        img.put_pixel(0, 0, image::Rgba([0, 0, 0, 255]));
        img.put_pixel(3, 1, image::Rgba([0, 0, 0, 0]));
        let mut bytes = Vec::new();
        img.write_to(
            &mut std::io::Cursor::new(&mut bytes),
            image::ImageFormat::Png,
        )
        .unwrap();
        let g = load_image_map(&bytes, 0.1, Ned::ZERO, 128).unwrap();
        assert_eq!((g.rows, g.cols), (2, 4));
        assert_eq!(g.get(1, 0), Some(Cell::Occupied));
        assert_eq!(g.get(0, 3), Some(Cell::Unknown));
        assert_eq!(g.get(0, 0), Some(Cell::Free));
        assert!(load_image_map(b"not an image", 0.1, Ned::ZERO, 128).is_err());
    }

    proptest! {
        #[test]
        fn pgm_never_panics(data in proptest::collection::vec(any::<u8>(), 0..200)) {
            let _ = parse_pgm(&data);
        }
        #[test]
        fn yaml_never_panics(s in ".{0,200}") {
            let _ = parse_ros_yaml(&s);
        }
    }
}
