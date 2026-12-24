//! ArduPilot packed parameter file (`@PARAM/param.pck`) as served over MAVLink FTP.
//!
//! ```text
//! header: u16 magic (0x671b, or 0x671c with defaults), u16 num_params, u16 total_params
//! per param: u8 type:4 | flags:4 ; u8 common_len:4 | name_len-1:4 ; name bytes ; value ; [default value]
//! leading zero bytes before an entry are padding.
//! ```

use crate::error::{CoreError, Result};
use crate::params::ParamValue;

const MAGIC: u16 = 0x671b;
const MAGIC_WITH_DEFAULTS: u16 = 0x671c;

/// One unpacked parameter.
#[derive(Debug, Clone, PartialEq)]
pub struct PckParam {
    pub name: String,
    pub value: ParamValue,
    /// Default value when the file was requested `?withdefaults=1`.
    pub default: Option<ParamValue>,
}

fn read_value(ptype: u8, data: &[u8], at: usize) -> Result<(ParamValue, usize)> {
    let err = || CoreError::Parse("param.pck truncated".into());
    let b = |n: usize| data.get(at..at + n).ok_or_else(err);
    Ok(match ptype {
        1 => (ParamValue::I8(*b(1)?.first().ok_or_else(err)? as i8), 1),
        2 => {
            let s = b(2)?;
            (ParamValue::I16(i16::from_le_bytes([s[0], s[1]])), 2)
        }
        3 => {
            let s = b(4)?;
            (
                ParamValue::I32(i32::from_le_bytes([s[0], s[1], s[2], s[3]])),
                4,
            )
        }
        4 => {
            let s = b(4)?;
            (
                ParamValue::F32(f32::from_le_bytes([s[0], s[1], s[2], s[3]])),
                4,
            )
        }
        other => return Err(CoreError::Parse(format!("param.pck: bad type {other}"))),
    })
}

/// Parse a param.pck blob. Returns `(params, total_params)`.
pub fn parse_param_pck(data: &[u8]) -> Result<(Vec<PckParam>, u16)> {
    let hdr = data
        .get(0..6)
        .ok_or_else(|| CoreError::Parse("param.pck too short".into()))?;
    let magic = u16::from_le_bytes([hdr[0], hdr[1]]);
    let num = u16::from_le_bytes([hdr[2], hdr[3]]);
    let total = u16::from_le_bytes([hdr[4], hdr[5]]);
    if magic != MAGIC && magic != MAGIC_WITH_DEFAULTS {
        return Err(CoreError::Parse(format!("param.pck: bad magic {magic:#x}")));
    }
    let with_defaults = magic == MAGIC_WITH_DEFAULTS;
    let mut out = Vec::with_capacity(num as usize);
    let mut p = 6usize;
    let mut last_name: Vec<u8> = Vec::new();
    loop {
        while data.get(p) == Some(&0) {
            p += 1;
        }
        if p >= data.len() {
            break;
        }
        let (Some(&t), Some(&l)) = (data.get(p), data.get(p + 1)) else {
            return Err(CoreError::Parse("param.pck truncated header".into()));
        };
        p += 2;
        let ptype = t & 0x0f;
        let flags = t >> 4;
        let name_len = ((l >> 4) & 0x0f) as usize + 1;
        let common_len = (l & 0x0f) as usize;
        let common = last_name
            .get(..common_len)
            .ok_or_else(|| CoreError::Parse("param.pck bad common_len".into()))?;
        let mut name = common.to_vec();
        name.extend_from_slice(
            data.get(p..p + name_len)
                .ok_or_else(|| CoreError::Parse("param.pck truncated name".into()))?,
        );
        p += name_len;
        let (value, n) = read_value(ptype, data, p)?;
        p += n;
        let default = if with_defaults {
            if flags & 1 != 0 {
                let (d, n) = read_value(ptype, data, p)?;
                p += n;
                Some(d)
            } else {
                Some(value)
            }
        } else {
            None
        };
        out.push(PckParam {
            name: String::from_utf8_lossy(&name).into_owned(),
            value,
            default,
        });
        last_name = name;
    }
    if out.len() != num as usize || out.len() > total as usize {
        return Err(CoreError::Parse(format!(
            "param.pck count mismatch: got {}, header {num}/{total}",
            out.len()
        )));
    }
    Ok((out, total))
}

/// Build a param.pck blob (used by the fake autopilot and tests). Values are stored as their pck type
/// (u8/u16/u32 are widened to the next signed type).
pub fn build_param_pck(
    params: &[(String, ParamValue, Option<ParamValue>)],
    with_defaults: bool,
) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(
        &(if with_defaults {
            MAGIC_WITH_DEFAULTS
        } else {
            MAGIC
        })
        .to_le_bytes(),
    );
    out.extend_from_slice(&(params.len() as u16).to_le_bytes());
    out.extend_from_slice(&(params.len() as u16).to_le_bytes());
    let mut last: &[u8] = &[];
    for (name, v, def) in params {
        let nb = name.as_bytes();
        let nb = &nb[..nb.len().min(16)];
        let common = nb
            .iter()
            .zip(last.iter())
            .take(15)
            .take_while(|(a, b)| a == b)
            .count()
            .min(nb.len().saturating_sub(1));
        let rest = &nb[common..];
        let (ptype, bytes) = encode(v);
        let def_bytes = def
            .filter(|d| with_defaults && !d.approx_eq(v))
            .map(|d| encode(&d).1);
        let flags = if def_bytes.is_some() { 1u8 } else { 0 };
        out.push(ptype | (flags << 4));
        out.push((((rest.len().max(1) - 1) as u8) << 4) | common as u8);
        out.extend_from_slice(rest);
        out.extend_from_slice(&bytes);
        if let Some(d) = def_bytes {
            out.extend_from_slice(&d);
        }
        last = nb;
    }
    out
}

fn encode(v: &ParamValue) -> (u8, Vec<u8>) {
    match *v {
        ParamValue::I8(x) => (1, vec![x as u8]),
        ParamValue::U8(x) => (2, (x as i16).to_le_bytes().to_vec()),
        ParamValue::I16(x) => (2, x.to_le_bytes().to_vec()),
        ParamValue::U16(x) => (3, (x as i32).to_le_bytes().to_vec()),
        ParamValue::I32(x) => (3, x.to_le_bytes().to_vec()),
        ParamValue::U32(x) => (4, (x as f32).to_le_bytes().to_vec()),
        ParamValue::F32(x) => (4, x.to_le_bytes().to_vec()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn roundtrip_with_common_prefix() {
        let params = vec![
            (
                "RC1_MAX".to_string(),
                ParamValue::I16(1900),
                Some(ParamValue::I16(2000)),
            ),
            (
                "RC1_MIN".to_string(),
                ParamValue::I16(1100),
                Some(ParamValue::I16(1100)),
            ),
            ("RC1_TRIM".to_string(), ParamValue::I16(1500), None),
            ("SYSID_THISMAV".to_string(), ParamValue::I8(1), None),
            ("WPNAV_SPEED".to_string(), ParamValue::F32(500.0), None),
            ("LOG_BITMASK".to_string(), ParamValue::I32(176126), None),
        ];
        let blob = build_param_pck(&params, true);
        let (out, total) = parse_param_pck(&blob).unwrap();
        assert_eq!(total, 6);
        assert_eq!(out.len(), 6);
        assert_eq!(out[1].name, "RC1_MIN");
        assert_eq!(out[0].default, Some(ParamValue::I16(2000)));
        assert_eq!(out[1].default, Some(ParamValue::I16(1100)));
        assert_eq!(out[2].default, Some(ParamValue::I16(1500)));
        assert_eq!(out[4].value, ParamValue::F32(500.0));
        let blob = build_param_pck(&params, false);
        let (out, _) = parse_param_pck(&blob).unwrap();
        assert_eq!(out[5].value, ParamValue::I32(176126));
        assert!(out[0].default.is_none());
    }

    #[test]
    fn padding_and_errors() {
        let params = vec![("A".to_string(), ParamValue::F32(1.0), None)];
        let mut blob = build_param_pck(&params, false);
        blob.splice(6..6, [0u8, 0, 0]);
        assert_eq!(parse_param_pck(&blob).unwrap().0[0].name, "A");
        assert!(parse_param_pck(&[1, 2]).is_err());
        assert!(parse_param_pck(&[0, 0, 0, 0, 0, 0]).is_err());
        let mut bad = build_param_pck(&params, false);
        bad.truncate(bad.len() - 1);
        assert!(parse_param_pck(&bad).is_err());
    }

    proptest! {
        #[test]
        fn never_panics(data in proptest::collection::vec(any::<u8>(), 0..300)) {
            let _ = parse_param_pck(&data);
            let mut d = vec![0x1b, 0x67, 3, 0, 3, 0];
            d.extend_from_slice(&data);
            let _ = parse_param_pck(&d);
        }
    }
}
