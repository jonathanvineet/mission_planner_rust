//! `uavcan.protocol.param.GetSet` (service 11) and `uavcan.protocol.param.ExecuteOpcode` (service 10).
//! Field layouts follow the generated code in Mission Planner's ExtLibs/DroneCAN.

use super::CanError;
use super::bits::{BitReader, BitWriter, len_bits};

pub const GET_SET_ID: u8 = 11;
pub const GET_SET_SIGNATURE: u64 = 0xA7B6_22F9_39D1_A4D5;
pub const EXECUTE_OPCODE_ID: u8 = 10;
pub const EXECUTE_OPCODE_SIGNATURE: u64 = 0x3B13_1AC5_EB69_D2CD;

const NAME_MAX: usize = 92;
const STRING_MAX: usize = 128;

/// `uavcan.protocol.param.Value` (3-bit union tag).
#[derive(Debug, Clone, PartialEq, Default, serde::Serialize, serde::Deserialize)]
pub enum ParamValue {
    #[default]
    Empty,
    Integer(i64),
    Real(f32),
    Boolean(bool),
    String(String),
}

/// `uavcan.protocol.param.NumericValue` (2-bit union tag).
#[derive(Debug, Clone, Copy, PartialEq, Default, serde::Serialize, serde::Deserialize)]
pub enum NumericValue {
    #[default]
    Empty,
    Integer(i64),
    Real(f32),
}

fn err() -> CanError {
    CanError::TooShort("param")
}

impl ParamValue {
    pub fn write(&self, w: &mut BitWriter) {
        match self {
            ParamValue::Empty => w.write(0, 3),
            ParamValue::Integer(v) => {
                w.write(1, 3);
                w.write(*v as u64, 64);
            }
            ParamValue::Real(v) => {
                w.write(2, 3);
                w.write(u64::from(v.to_bits()), 32);
            }
            ParamValue::Boolean(b) => {
                w.write(3, 3);
                w.write(u64::from(*b), 8);
            }
            ParamValue::String(s) => {
                w.write(4, 3);
                let b = &s.as_bytes()[..s.len().min(STRING_MAX)];
                w.write(b.len() as u64, 8);
                w.write_bytes(b);
            }
        }
    }

    pub fn read(r: &mut BitReader) -> Result<Self, CanError> {
        Ok(match r.read(3).ok_or_else(err)? {
            0 => ParamValue::Empty,
            1 => ParamValue::Integer(r.read_signed(64).ok_or_else(err)?),
            2 => ParamValue::Real(f32::from_bits(r.read(32).ok_or_else(err)? as u32)),
            3 => ParamValue::Boolean(r.read(8).ok_or_else(err)? != 0),
            4 => {
                let n = (r.read(8).ok_or_else(err)? as usize).min(STRING_MAX);
                ParamValue::String(
                    String::from_utf8_lossy(&r.read_bytes(n).ok_or_else(err)?).to_string(),
                )
            }
            _ => return Err(CanError::TooShort("param value tag")),
        })
    }

    /// Value as f64 for display/editing (None for empty/string).
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            ParamValue::Integer(v) => Some(*v as f64),
            ParamValue::Real(v) => Some(f64::from(*v)),
            ParamValue::Boolean(b) => Some(f64::from(u8::from(*b))),
            _ => None,
        }
    }
}

impl NumericValue {
    pub fn write(&self, w: &mut BitWriter) {
        match self {
            NumericValue::Empty => w.write(0, 2),
            NumericValue::Integer(v) => {
                w.write(1, 2);
                w.write(*v as u64, 64);
            }
            NumericValue::Real(v) => {
                w.write(2, 2);
                w.write(u64::from(v.to_bits()), 32);
            }
        }
    }

    pub fn read(r: &mut BitReader) -> Result<Self, CanError> {
        Ok(match r.read(2).ok_or_else(err)? {
            0 => NumericValue::Empty,
            1 => NumericValue::Integer(r.read_signed(64).ok_or_else(err)?),
            2 => NumericValue::Real(f32::from_bits(r.read(32).ok_or_else(err)? as u32)),
            _ => return Err(CanError::TooShort("numeric value tag")),
        })
    }
}

fn write_name(w: &mut BitWriter, name: &str, fd: bool) {
    let b = &name.as_bytes()[..name.len().min(NAME_MAX)];
    if fd {
        w.write(b.len() as u64, len_bits(NAME_MAX));
    }
    w.write_bytes(b);
}

fn read_name(r: &mut BitReader, fd: bool) -> Result<String, CanError> {
    let n = if fd {
        (r.read(len_bits(NAME_MAX)).ok_or_else(err)? as usize).min(NAME_MAX)
    } else {
        r.remaining_bytes().min(NAME_MAX)
    };
    Ok(crate::c_string(&r.read_bytes(n).ok_or_else(err)?))
}

/// GetSet request: get by `index` (when `name` is empty) or by name; a non-empty `value` sets it.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct GetSetRequest {
    /// 13 bits.
    pub index: u16,
    pub value: ParamValue,
    pub name: String,
}

impl GetSetRequest {
    pub fn get_index(index: u16) -> Self {
        Self {
            index,
            ..Default::default()
        }
    }
    pub fn get_name(name: &str) -> Self {
        Self {
            name: name.to_string(),
            ..Default::default()
        }
    }
    pub fn set(name: &str, value: ParamValue) -> Self {
        Self {
            name: name.to_string(),
            value,
            index: 0,
        }
    }

    pub fn encode(&self, fd: bool) -> Vec<u8> {
        let mut w = BitWriter::new();
        w.write(u64::from(self.index & 0x1fff), 13);
        self.value.write(&mut w);
        write_name(&mut w, &self.name, fd);
        w.finish()
    }

    pub fn decode(p: &[u8], fd: bool) -> Result<Self, CanError> {
        let mut r = BitReader::new(p);
        let index = r.read(13).ok_or_else(err)? as u16;
        let value = ParamValue::read(&mut r)?;
        Ok(Self {
            index,
            value,
            name: read_name(&mut r, fd)?,
        })
    }
}

/// GetSet response. An empty `name` means the index does not exist (end of parameter list).
#[derive(Debug, Clone, PartialEq, Default, serde::Serialize, serde::Deserialize)]
pub struct GetSetResponse {
    pub value: ParamValue,
    pub default_value: ParamValue,
    pub max_value: NumericValue,
    pub min_value: NumericValue,
    pub name: String,
}

impl GetSetResponse {
    pub fn encode(&self, fd: bool) -> Vec<u8> {
        let mut w = BitWriter::new();
        w.pad(5);
        self.value.write(&mut w);
        w.pad(5);
        self.default_value.write(&mut w);
        w.pad(6);
        self.max_value.write(&mut w);
        w.pad(6);
        self.min_value.write(&mut w);
        write_name(&mut w, &self.name, fd);
        w.finish()
    }

    pub fn decode(p: &[u8], fd: bool) -> Result<Self, CanError> {
        let mut r = BitReader::new(p);
        r.skip(5).ok_or_else(err)?;
        let value = ParamValue::read(&mut r)?;
        r.skip(5).ok_or_else(err)?;
        let default_value = ParamValue::read(&mut r)?;
        r.skip(6).ok_or_else(err)?;
        let max_value = NumericValue::read(&mut r)?;
        r.skip(6).ok_or_else(err)?;
        let min_value = NumericValue::read(&mut r)?;
        Ok(Self {
            value,
            default_value,
            max_value,
            min_value,
            name: read_name(&mut r, fd)?,
        })
    }
}

/// ExecuteOpcode opcodes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Opcode {
    /// Save parameters to non-volatile storage.
    Save,
    /// Erase stored parameters (factory reset on next boot).
    Erase,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExecuteOpcodeRequest {
    pub opcode: Opcode,
    /// 48-bit signed.
    pub argument: i64,
}

impl ExecuteOpcodeRequest {
    pub fn encode(&self) -> Vec<u8> {
        let mut w = BitWriter::new();
        w.write(
            match self.opcode {
                Opcode::Save => 0,
                Opcode::Erase => 1,
            },
            8,
        );
        w.write(self.argument as u64, 48);
        w.finish()
    }

    pub fn decode(p: &[u8]) -> Result<Self, CanError> {
        let mut r = BitReader::new(p);
        let opcode = match r.read(8).ok_or_else(err)? {
            0 => Opcode::Save,
            1 => Opcode::Erase,
            _ => return Err(CanError::TooShort("opcode")),
        };
        Ok(Self {
            opcode,
            argument: r.read_signed(48).ok_or_else(err)?,
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExecuteOpcodeResponse {
    pub argument: i64,
    pub ok: bool,
}

impl ExecuteOpcodeResponse {
    pub fn encode(&self) -> Vec<u8> {
        let mut w = BitWriter::new();
        w.write(self.argument as u64, 48);
        w.write_bool(self.ok);
        w.finish()
    }

    pub fn decode(p: &[u8]) -> Result<Self, CanError> {
        let mut r = BitReader::new(p);
        Ok(Self {
            argument: r.read_signed(48).ok_or_else(err)?,
            ok: r.read_bool().ok_or_else(err)?,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn getset_request_layout_and_roundtrip() {
        let r = GetSetRequest::get_index(5);
        let b = r.encode(false);
        // 13-bit index 5, 3-bit tag 0 → [0x05, 0x00]
        assert_eq!(b, vec![0x05, 0x00]);
        assert_eq!(GetSetRequest::decode(&b, false).unwrap(), r);
        for v in [
            ParamValue::Integer(-42),
            ParamValue::Real(1.5),
            ParamValue::Boolean(true),
            ParamValue::String("abc".into()),
        ] {
            let r = GetSetRequest::set("GPS_TYPE", v);
            assert_eq!(GetSetRequest::decode(&r.encode(false), false).unwrap(), r);
            let mut fd = r.encode(true);
            fd.extend([0; 3]);
            assert_eq!(GetSetRequest::decode(&fd, true).unwrap(), r);
        }
        assert_eq!(GetSetRequest::get_name("X").name, "X");
    }

    #[test]
    fn getset_response_roundtrip() {
        let r = GetSetResponse {
            value: ParamValue::Integer(3),
            default_value: ParamValue::Integer(1),
            max_value: NumericValue::Integer(10),
            min_value: NumericValue::Real(-1.0),
            name: "CAN_NODE".into(),
        };
        assert_eq!(GetSetResponse::decode(&r.encode(false), false).unwrap(), r);
        assert_eq!(GetSetResponse::decode(&r.encode(true), true).unwrap(), r);
        let empty = GetSetResponse::default();
        let b = empty.encode(false);
        assert_eq!(b, vec![0, 0, 0, 0]); // 5+3+5+3+6+2+6+2 = 32 zero bits
        assert!(GetSetResponse::decode(&b[..1], false).is_err());
        assert_eq!(ParamValue::Real(2.5).as_f64(), Some(2.5));
        assert_eq!(ParamValue::Boolean(true).as_f64(), Some(1.0));
        assert_eq!(ParamValue::Integer(7).as_f64(), Some(7.0));
        assert_eq!(ParamValue::String("x".into()).as_f64(), None);
    }

    #[test]
    fn bad_tags_rejected() {
        // tag 7 in a request
        let mut w = BitWriter::new();
        w.write(0, 13);
        w.write(7, 3);
        assert!(GetSetRequest::decode(&w.finish(), false).is_err());
        let mut w = BitWriter::new();
        w.pad(5);
        w.write(0, 3);
        w.pad(5);
        w.write(0, 3);
        w.pad(6);
        w.write(3, 2);
        assert!(GetSetResponse::decode(&w.finish(), false).is_err());
    }

    #[test]
    fn execute_opcode_roundtrip() {
        let q = ExecuteOpcodeRequest {
            opcode: Opcode::Erase,
            argument: -3,
        };
        let b = q.encode();
        assert_eq!(b.len(), 7);
        assert_eq!(ExecuteOpcodeRequest::decode(&b).unwrap(), q);
        let s = ExecuteOpcodeRequest {
            opcode: Opcode::Save,
            argument: 0,
        };
        assert_eq!(ExecuteOpcodeRequest::decode(&s.encode()).unwrap(), s);
        assert!(ExecuteOpcodeRequest::decode(&[9, 0, 0, 0, 0, 0, 0]).is_err());
        let r = ExecuteOpcodeResponse {
            argument: 0,
            ok: true,
        };
        let b = r.encode();
        assert_eq!(b.len(), 7);
        assert_eq!(ExecuteOpcodeResponse::decode(&b).unwrap(), r);
        assert!(ExecuteOpcodeResponse::decode(&b[..3]).is_err());
    }
}
