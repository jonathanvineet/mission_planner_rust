//! Parameter map helpers. Parameters are kept as `f32` exactly like the MAVLink parameter protocol.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

/// Vehicle parameters by name (upper-case ArduPilot names).
pub type ParamMap = BTreeMap<String, f32>;

/// A suggested parameter change, shown to the operator with its reason before it is written.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParamFix {
    pub name: String,
    pub value: f32,
    pub reason: String,
}

impl ParamFix {
    pub fn new(name: impl Into<String>, value: f32, reason: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            value,
            reason: reason.into(),
        }
    }
}

/// Read a parameter; `None` if absent or not finite.
pub fn get(params: &ParamMap, name: &str) -> Option<f32> {
    params.get(name).copied().filter(|v| v.is_finite())
}

/// Read a parameter rounded to an integer (enum/bitmask parameters).
pub fn get_int(params: &ParamMap, name: &str) -> Option<i64> {
    get(params, name).map(|v| v.round() as i64)
}

/// Read a parameter with a default.
pub fn get_or(params: &ParamMap, name: &str, default: f32) -> f32 {
    get(params, name).unwrap_or(default)
}

/// Build a map from `(name, value)` pairs (convenience for tests and callers).
pub fn from_pairs(pairs: &[(&str, f32)]) -> ParamMap {
    pairs.iter().map(|(k, v)| ((*k).to_string(), *v)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn helpers() {
        let p = from_pairs(&[("A", 1.6), ("B", f32::NAN)]);
        assert_eq!(get(&p, "A"), Some(1.6));
        assert_eq!(get(&p, "B"), None);
        assert_eq!(get(&p, "C"), None);
        assert_eq!(get_int(&p, "A"), Some(2));
        assert_eq!(get_or(&p, "C", 3.0), 3.0);
        let f = ParamFix::new("X", 1.0, "why");
        assert_eq!(f.name, "X");
        assert_eq!(f.reason, "why");
    }
}
