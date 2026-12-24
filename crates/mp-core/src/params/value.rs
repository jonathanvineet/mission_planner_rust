//! Typed parameter values and their MAVLink wire encoding.

use mavlink::dialects::ardupilotmega::MavParamType;
use serde::{Deserialize, Serialize};

use crate::error::{CoreError, Result};

/// How integer parameters are packed into PARAM_VALUE/PARAM_SET's `float` field.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum ParamEncoding {
    /// ArduPilot: the integer is numerically cast to float (MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST).
    #[default]
    Cast,
    /// PX4 / spec default: the integer's bytes are copied into the float (MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_BYTEWISE).
    Bytewise,
}

/// A typed parameter value.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum ParamValue {
    U8(u8),
    I8(i8),
    U16(u16),
    I16(i16),
    U32(u32),
    I32(i32),
    F32(f32),
}

impl Default for ParamValue {
    fn default() -> Self {
        ParamValue::F32(0.0)
    }
}

impl ParamValue {
    /// Decode from the wire representation.
    pub fn from_wire(v: f32, t: MavParamType, enc: ParamEncoding) -> Result<ParamValue> {
        use MavParamType::*;
        let bits = v.to_bits();
        Ok(match (t, enc) {
            (MAV_PARAM_TYPE_REAL32, _) => ParamValue::F32(v),
            (MAV_PARAM_TYPE_UINT8, ParamEncoding::Cast) => ParamValue::U8(v as u8),
            (MAV_PARAM_TYPE_INT8, ParamEncoding::Cast) => ParamValue::I8(v as i8),
            (MAV_PARAM_TYPE_UINT16, ParamEncoding::Cast) => ParamValue::U16(v as u16),
            (MAV_PARAM_TYPE_INT16, ParamEncoding::Cast) => ParamValue::I16(v as i16),
            (MAV_PARAM_TYPE_UINT32, ParamEncoding::Cast) => ParamValue::U32(v as u32),
            (MAV_PARAM_TYPE_INT32, ParamEncoding::Cast) => ParamValue::I32(v as i32),
            (MAV_PARAM_TYPE_UINT8, ParamEncoding::Bytewise) => ParamValue::U8(bits as u8),
            (MAV_PARAM_TYPE_INT8, ParamEncoding::Bytewise) => ParamValue::I8(bits as u8 as i8),
            (MAV_PARAM_TYPE_UINT16, ParamEncoding::Bytewise) => ParamValue::U16(bits as u16),
            (MAV_PARAM_TYPE_INT16, ParamEncoding::Bytewise) => ParamValue::I16(bits as u16 as i16),
            (MAV_PARAM_TYPE_UINT32, ParamEncoding::Bytewise) => ParamValue::U32(bits),
            (MAV_PARAM_TYPE_INT32, ParamEncoding::Bytewise) => ParamValue::I32(bits as i32),
            (other, _) => {
                return Err(CoreError::Protocol(format!(
                    "unsupported param type {other:?}"
                )));
            }
        })
    }

    /// Encode for PARAM_SET.
    pub fn to_wire(&self, enc: ParamEncoding) -> (f32, MavParamType) {
        let t = self.param_type();
        let v = match (self, enc) {
            (ParamValue::F32(f), _) => *f,
            (_, ParamEncoding::Cast) => self.as_f64() as f32,
            (ParamValue::U8(x), ParamEncoding::Bytewise) => f32::from_bits(*x as u32),
            (ParamValue::I8(x), ParamEncoding::Bytewise) => f32::from_bits(*x as u8 as u32),
            (ParamValue::U16(x), ParamEncoding::Bytewise) => f32::from_bits(*x as u32),
            (ParamValue::I16(x), ParamEncoding::Bytewise) => f32::from_bits(*x as u16 as u32),
            (ParamValue::U32(x), ParamEncoding::Bytewise) => f32::from_bits(*x),
            (ParamValue::I32(x), ParamEncoding::Bytewise) => f32::from_bits(*x as u32),
        };
        (v, t)
    }

    /// MAV_PARAM_TYPE of this value.
    pub fn param_type(&self) -> MavParamType {
        use MavParamType::*;
        match self {
            ParamValue::U8(_) => MAV_PARAM_TYPE_UINT8,
            ParamValue::I8(_) => MAV_PARAM_TYPE_INT8,
            ParamValue::U16(_) => MAV_PARAM_TYPE_UINT16,
            ParamValue::I16(_) => MAV_PARAM_TYPE_INT16,
            ParamValue::U32(_) => MAV_PARAM_TYPE_UINT32,
            ParamValue::I32(_) => MAV_PARAM_TYPE_INT32,
            ParamValue::F32(_) => MAV_PARAM_TYPE_REAL32,
        }
    }

    /// Value as f64.
    pub fn as_f64(&self) -> f64 {
        match *self {
            ParamValue::U8(x) => x as f64,
            ParamValue::I8(x) => x as f64,
            ParamValue::U16(x) => x as f64,
            ParamValue::I16(x) => x as f64,
            ParamValue::U32(x) => x as f64,
            ParamValue::I32(x) => x as f64,
            ParamValue::F32(x) => x as f64,
        }
    }

    /// Is this an integer type?
    pub fn is_integer(&self) -> bool {
        !matches!(self, ParamValue::F32(_))
    }

    /// A value of the same type holding `v` (integers are rounded and saturated).
    pub fn with_value(&self, v: f64) -> ParamValue {
        let r = if v.is_nan() { 0.0 } else { v.round() };
        match self {
            ParamValue::U8(_) => ParamValue::U8(r.clamp(0.0, u8::MAX as f64) as u8),
            ParamValue::I8(_) => ParamValue::I8(r.clamp(i8::MIN as f64, i8::MAX as f64) as i8),
            ParamValue::U16(_) => ParamValue::U16(r.clamp(0.0, u16::MAX as f64) as u16),
            ParamValue::I16(_) => ParamValue::I16(r.clamp(i16::MIN as f64, i16::MAX as f64) as i16),
            ParamValue::U32(_) => ParamValue::U32(r.clamp(0.0, u32::MAX as f64) as u32),
            ParamValue::I32(_) => ParamValue::I32(r.clamp(i32::MIN as f64, i32::MAX as f64) as i32),
            ParamValue::F32(_) => ParamValue::F32(v as f32),
        }
    }

    /// Equal for practical purposes (floats compared with relative tolerance, as the wire is f32).
    pub fn approx_eq(&self, other: &ParamValue) -> bool {
        values_match(self.as_f64(), other.as_f64())
    }
}

/// Compare two parameter values the way MP does: float precision tolerance.
pub fn values_match(a: f64, b: f64) -> bool {
    if a == b {
        return true;
    }
    let diff = (a - b).abs();
    diff <= 1e-6_f64.max(a.abs().max(b.abs()) * 1e-6)
}

impl std::fmt::Display for ParamValue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ParamValue::F32(x) => write!(f, "{x}"),
            _ => write!(f, "{}", self.as_f64() as i64),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn cast_and_bytewise() {
        let v = ParamValue::from_wire(3.0, MavParamType::MAV_PARAM_TYPE_INT8, ParamEncoding::Cast)
            .unwrap();
        assert_eq!(v, ParamValue::I8(3));
        assert_eq!(
            v.to_wire(ParamEncoding::Cast),
            (3.0, MavParamType::MAV_PARAM_TYPE_INT8)
        );
        let (w, t) = ParamValue::I32(-5).to_wire(ParamEncoding::Bytewise);
        assert_eq!(t, MavParamType::MAV_PARAM_TYPE_INT32);
        assert_eq!(
            ParamValue::from_wire(w, t, ParamEncoding::Bytewise).unwrap(),
            ParamValue::I32(-5)
        );
        assert!(
            ParamValue::from_wire(
                1.0,
                MavParamType::MAV_PARAM_TYPE_REAL64,
                ParamEncoding::Cast
            )
            .is_err()
        );
        assert_eq!(ParamValue::default(), ParamValue::F32(0.0));
    }

    #[test]
    fn conversions() {
        assert_eq!(ParamValue::U8(0).with_value(300.0), ParamValue::U8(255));
        assert_eq!(ParamValue::I16(0).with_value(-2.6), ParamValue::I16(-3));
        assert_eq!(ParamValue::F32(0.0).with_value(0.25), ParamValue::F32(0.25));
        assert_eq!(ParamValue::I32(0).with_value(f64::NAN), ParamValue::I32(0));
        assert!(ParamValue::U16(1).is_integer());
        assert!(!ParamValue::F32(1.0).is_integer());
        assert!(ParamValue::F32(0.1).approx_eq(&ParamValue::F32(0.1000001)));
        assert!(!ParamValue::F32(0.1).approx_eq(&ParamValue::F32(0.2)));
        assert_eq!(ParamValue::I32(-7).to_string(), "-7");
        assert_eq!(ParamValue::F32(0.5).to_string(), "0.5");
        assert!(values_match(0.0, 0.0));
        for v in [
            ParamValue::U8(1),
            ParamValue::I8(-1),
            ParamValue::U16(1),
            ParamValue::I16(-1),
            ParamValue::U32(1),
        ] {
            let (w, t) = v.to_wire(ParamEncoding::Bytewise);
            assert_eq!(
                ParamValue::from_wire(w, t, ParamEncoding::Bytewise).unwrap(),
                v
            );
            let (w, t) = v.to_wire(ParamEncoding::Cast);
            assert_eq!(ParamValue::from_wire(w, t, ParamEncoding::Cast).unwrap(), v);
        }
    }

    proptest! {
        #[test]
        fn wire_never_panics(v in any::<f32>(), t in 1u8..=10, bytewise in any::<bool>()) {
            let ty: MavParamType = num_traits_from(t);
            let enc = if bytewise { ParamEncoding::Bytewise } else { ParamEncoding::Cast };
            if let Ok(p) = ParamValue::from_wire(v, ty, enc) {
                let _ = p.to_wire(enc);
                let _ = p.with_value(v as f64);
            }
        }
    }

    fn num_traits_from(t: u8) -> MavParamType {
        use MavParamType::*;
        match t {
            1 => MAV_PARAM_TYPE_UINT8,
            2 => MAV_PARAM_TYPE_INT8,
            3 => MAV_PARAM_TYPE_UINT16,
            4 => MAV_PARAM_TYPE_INT16,
            5 => MAV_PARAM_TYPE_UINT32,
            6 => MAV_PARAM_TYPE_INT32,
            7 => MAV_PARAM_TYPE_UINT64,
            8 => MAV_PARAM_TYPE_INT64,
            9 => MAV_PARAM_TYPE_REAL32,
            _ => MAV_PARAM_TYPE_REAL64,
        }
    }
}
