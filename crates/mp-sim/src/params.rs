//! ArduCopter-like parameter store. Names, defaults and units follow ArduPilot (cm, cm/s, centidegrees
//! where ArduPilot uses them) so that a real GCS sees familiar values.

use serde::{Deserialize, Serialize};

/// MAVLink parameter type of a parameter (values are always carried as f32, C-cast encoding).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ParamType {
    Int8,
    Int16,
    Int32,
    Real32,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Param {
    pub name: String,
    pub value: f32,
    pub ptype: ParamType,
}

/// Ordered parameter list (index order = PARAM_VALUE param_index).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParamStore {
    params: Vec<Param>,
}

#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum ParamError {
    #[error("unknown parameter {0}")]
    Unknown(String),
    #[error("value {1} is not valid for {0}")]
    Invalid(String, f32),
}

use ParamType::{Int8 as I8, Int16 as I16, Int32 as I32, Real32 as F};

/// Default parameter table: (name, value, type).
const DEFAULTS: &[(&str, f32, ParamType)] = &[
    ("FORMAT_VERSION", 120.0, I16),
    ("SYSID_THISMAV", 1.0, I16),
    ("SYSID_MYGCS", 255.0, I16),
    ("FRAME_CLASS", 1.0, I8),
    ("FRAME_TYPE", 1.0, I8),
    ("AHRS_EKF_TYPE", 3.0, I8),
    ("EK2_ENABLE", 0.0, I8),
    ("EK3_ENABLE", 1.0, I8),
    ("EK3_SRC1_POSXY", 3.0, I8),
    ("EK3_SRC1_VELXY", 3.0, I8),
    ("EK3_SRC1_POSZ", 1.0, I8),
    ("EK3_SRC1_VELZ", 3.0, I8),
    ("EK3_SRC1_YAW", 1.0, I8),
    ("EK3_SRC2_POSXY", 6.0, I8),
    ("EK3_SRC2_VELXY", 6.0, I8),
    ("EK3_SRC2_POSZ", 1.0, I8),
    ("EK3_SRC2_VELZ", 6.0, I8),
    ("EK3_SRC2_YAW", 6.0, I8),
    ("EK3_SRC3_POSXY", 0.0, I8),
    ("EK3_SRC3_VELXY", 5.0, I8),
    ("EK3_SRC3_POSZ", 1.0, I8),
    ("EK3_SRC3_VELZ", 0.0, I8),
    ("EK3_SRC3_YAW", 1.0, I8),
    ("EK3_SRC_OPTIONS", 0.0, I16),
    ("EK3_POSNE_M_NSE", 0.5, F),
    ("EK3_VELNE_M_NSE", 0.3, F),
    ("EK3_POS_I_GATE", 500.0, I16),
    ("EK3_VEL_I_GATE", 500.0, I16),
    ("EK3_GLITCH_RAD", 25.0, I8),
    ("VISO_TYPE", 1.0, I8),
    ("VISO_POS_X", 0.0, F),
    ("VISO_POS_Y", 0.0, F),
    ("VISO_POS_Z", 0.0, F),
    ("VISO_ORIENT", 0.0, I8),
    ("VISO_SCALE", 1.0, F),
    ("VISO_DELAY_MS", 50.0, I16),
    ("VISO_VEL_M_NSE", 0.1, F),
    ("VISO_POS_M_NSE", 0.2, F),
    ("VISO_YAW_M_NSE", 0.2, F),
    ("VISO_QUAL_MIN", 0.0, I8),
    ("FLOW_TYPE", 0.0, I8),
    ("RNGFND1_TYPE", 10.0, I8),
    ("RNGFND1_ORIENT", 25.0, I8),
    ("RNGFND1_MIN_CM", 20.0, I16),
    ("RNGFND1_MAX_CM", 4000.0, I16),
    ("RNGFND1_POS_X", 0.0, F),
    ("RNGFND1_POS_Y", 0.0, F),
    ("RNGFND1_POS_Z", 0.0, F),
    ("GPS1_TYPE", 1.0, I8),
    ("GPS_AUTO_SWITCH", 1.0, I8),
    ("COMPASS_USE", 1.0, I8),
    ("COMPASS_OFS_X", 0.0, F),
    ("COMPASS_OFS_Y", 0.0, F),
    ("COMPASS_OFS_Z", 0.0, F),
    ("COMPASS_DIA_X", 1.0, F),
    ("COMPASS_DIA_Y", 1.0, F),
    ("COMPASS_DIA_Z", 1.0, F),
    ("COMPASS_ORIENT", 0.0, I8),
    ("INS_ACCOFFS_X", 0.0, F),
    ("INS_ACCOFFS_Y", 0.0, F),
    ("INS_ACCOFFS_Z", 0.0, F),
    ("INS_ACCSCAL_X", 1.0, F),
    ("INS_ACCSCAL_Y", 1.0, F),
    ("INS_ACCSCAL_Z", 1.0, F),
    ("INS_GYROFFS_X", 0.0, F),
    ("INS_GYROFFS_Y", 0.0, F),
    ("INS_GYROFFS_Z", 0.0, F),
    ("AHRS_TRIM_X", 0.0, F),
    ("AHRS_TRIM_Y", 0.0, F),
    ("LOG_BITMASK", 176126.0, I32),
    ("LOG_DISARMED", 0.0, I8),
    ("LOG_BACKEND_TYPE", 1.0, I8),
    ("TERRAIN_ENABLE", 1.0, I8),
    ("TERRAIN_SPACING", 100.0, I16),
    ("TERRAIN_FOLLOW", 0.0, I8),
    ("CAM_TRIGG_TYPE", 0.0, I8),
    ("CAM_TRIGG_DIST", 0.0, F),
    ("MOT_PWM_MIN", 1000.0, I16),
    ("MOT_PWM_MAX", 2000.0, I16),
    ("COMPASS_ENABLE", 1.0, I8),
    ("ARMING_CHECK", 1.0, I32),
    ("ARMING_RUDDER", 2.0, I8),
    ("DISARM_DELAY", 10.0, I8),
    ("ANGLE_MAX", 3000.0, I16),
    ("PILOT_SPEED_UP", 250.0, I16),
    ("PILOT_SPEED_DN", 0.0, I16),
    ("PILOT_ACCEL_Z", 250.0, I16),
    ("LOIT_SPEED", 1250.0, F),
    ("LOIT_ACC_MAX", 500.0, F),
    ("WPNAV_SPEED", 500.0, F),
    ("WPNAV_SPEED_UP", 250.0, F),
    ("WPNAV_SPEED_DN", 150.0, F),
    ("WPNAV_RADIUS", 200.0, F),
    ("WPNAV_ACCEL", 250.0, F),
    ("RTL_ALT", 1500.0, I16),
    ("RTL_ALT_FINAL", 0.0, I16),
    ("RTL_SPEED", 0.0, I16),
    ("RTL_LOIT_TIME", 2000.0, I32),
    ("RTL_CLIMB_MIN", 0.0, I16),
    ("LAND_SPEED", 50.0, I16),
    ("LAND_SPEED_HIGH", 0.0, I16),
    ("LAND_ALT_LOW", 1000.0, I16),
    ("FENCE_ENABLE", 0.0, I8),
    ("FENCE_TYPE", 7.0, I8),
    ("FENCE_ACTION", 1.0, I8),
    ("FENCE_ALT_MAX", 100.0, F),
    ("FENCE_ALT_MIN", -10.0, F),
    ("FENCE_RADIUS", 300.0, F),
    ("FENCE_MARGIN", 2.0, F),
    ("FENCE_TOTAL", 0.0, I8),
    ("FS_GCS_ENABLE", 0.0, I8),
    ("FS_GCS_TIMEOUT", 5.0, F),
    ("FS_EKF_ACTION", 1.0, I8),
    ("FS_EKF_THRESH", 0.8, F),
    ("FS_THR_ENABLE", 0.0, I8),
    ("FS_OPTIONS", 0.0, I32),
    ("BATT_MONITOR", 4.0, I8),
    ("BATT_CAPACITY", 5000.0, I32),
    ("BATT_LOW_VOLT", 14.0, F),
    ("BATT_CRT_VOLT", 13.2, F),
    ("BATT_LOW_MAH", 0.0, I32),
    ("BATT_CRT_MAH", 0.0, I32),
    ("BATT_FS_LOW_ACT", 2.0, I8),
    ("BATT_FS_CRT_ACT", 1.0, I8),
    ("BATT_ARM_VOLT", 0.0, F),
    ("MOT_THST_HOVER", 0.35, F),
    ("MOT_THST_EXPO", 0.65, F),
    ("MOT_SPIN_ARM", 0.1, F),
    ("MOT_SPIN_MIN", 0.15, F),
    ("FLTMODE_CH", 5.0, I8),
    ("FLTMODE1", 0.0, I8),
    ("FLTMODE2", 2.0, I8),
    ("FLTMODE3", 5.0, I8),
    ("FLTMODE4", 4.0, I8),
    ("FLTMODE5", 3.0, I8),
    ("FLTMODE6", 6.0, I8),
    ("SR0_RAW_SENS", 2.0, I16),
    ("SR0_EXT_STAT", 2.0, I16),
    ("SR0_RC_CHAN", 2.0, I16),
    ("SR0_RAW_CTRL", 0.0, I16),
    ("SR0_POSITION", 4.0, I16),
    ("SR0_EXTRA1", 10.0, I16),
    ("SR0_EXTRA2", 4.0, I16),
    ("SR0_EXTRA3", 2.0, I16),
    ("SR0_PARAMS", 10.0, I16),
    ("SR0_ADSB", 0.0, I16),
    ("SR1_RAW_SENS", 2.0, I16),
    ("SR1_EXT_STAT", 2.0, I16),
    ("SR1_RC_CHAN", 2.0, I16),
    ("SR1_POSITION", 4.0, I16),
    ("SR1_EXTRA1", 10.0, I16),
    ("SR1_EXTRA2", 4.0, I16),
    ("SR1_EXTRA3", 2.0, I16),
    ("SIM_SPEEDUP", 1.0, F),
    ("SIM_WIND_SPD", 0.0, F),
    ("SIM_WIND_DIR", 180.0, F),
    ("SIM_WIND_TURB", 0.0, F),
    ("SIM_GPS_DISABLE", 0.0, I8),
    ("SIM_EKF_TYPE", 1.0, I8),
    ("EK3_ACC_P_NSE", 0.35, F),
    ("EK3_ABIAS_P_NSE", 0.003, F),
    ("EK3_ALT_M_NSE", 2.0, F),
    ("EK3_VELD_M_NSE", 0.5, F),
    ("SIM_GPS_NUMSATS", 16.0, I8),
    ("SIM_GPS_NOISE", 0.3, F),
    ("SIM_BATT_VOLTAGE", 16.8, F),
    ("SIM_VIO_ENABLE", 1.0, I8),
    ("SIM_VIO_RATE", 30.0, F),
    ("SIM_VIO_DRIFT", 0.01, F),
    ("SIM_VIO_SCALE", 1.0, F),
    ("SIM_VIO_LATENCY", 0.05, F),
    ("SIM_SLAM_ENABLE", 0.0, I8),
    ("SIM_FLOW_ENABLE", 1.0, I8),
    ("SIM_MAG_ERR", 0.0, F),
];

impl Default for ParamStore {
    fn default() -> Self {
        let mut params: Vec<Param> = DEFAULTS
            .iter()
            .map(|(n, v, t)| Param {
                name: (*n).to_string(),
                value: *v,
                ptype: *t,
            })
            .collect();
        for ch in 1..=16 {
            for (suffix, v) in [
                ("MIN", 1000.0),
                ("MAX", 2000.0),
                ("TRIM", 1500.0),
                ("OPTION", if ch == 7 { 90.0 } else { 0.0 }),
            ] {
                params.push(Param {
                    name: format!("RC{ch}_{suffix}"),
                    value: v,
                    ptype: I16,
                });
            }
        }
        for ch in 1..=4 {
            params.push(Param {
                name: format!("SERVO{ch}_FUNCTION"),
                value: (32 + ch) as f32,
                ptype: I16,
            });
        }
        params.push(Param {
            name: "RC3_TRIM".into(),
            value: 1000.0,
            ptype: I16,
        });
        // de-duplicate (keep the last definition), keep order of first appearance
        let mut out: Vec<Param> = Vec::new();
        for p in params {
            if let Some(existing) = out.iter_mut().find(|e| e.name == p.name) {
                *existing = p;
            } else {
                out.push(p);
            }
        }
        Self { params: out }
    }
}

impl ParamStore {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn len(&self) -> usize {
        self.params.len()
    }
    pub fn is_empty(&self) -> bool {
        self.params.is_empty()
    }
    pub fn get(&self, name: &str) -> Option<f32> {
        self.params.iter().find(|p| p.name == name).map(|p| p.value)
    }
    /// Value or `default` if missing.
    pub fn get_or(&self, name: &str, default: f32) -> f32 {
        self.get(name).unwrap_or(default)
    }
    /// Value as f64.
    pub fn f(&self, name: &str, default: f64) -> f64 {
        self.get(name).map(f64::from).unwrap_or(default)
    }
    /// Value rounded to integer.
    pub fn i(&self, name: &str, default: i64) -> i64 {
        self.get(name).map(|v| v.round() as i64).unwrap_or(default)
    }
    pub fn index_of(&self, name: &str) -> Option<usize> {
        self.params.iter().position(|p| p.name == name)
    }
    pub fn by_index(&self, idx: usize) -> Option<&Param> {
        self.params.get(idx)
    }
    pub fn by_name(&self, name: &str) -> Option<&Param> {
        self.params.iter().find(|p| p.name == name)
    }
    pub fn iter(&self) -> impl Iterator<Item = &Param> {
        self.params.iter()
    }
    /// Set an existing parameter. Integer parameters are rounded. Returns the stored value.
    pub fn set(&mut self, name: &str, value: f32) -> Result<f32, ParamError> {
        if !value.is_finite() {
            return Err(ParamError::Invalid(name.to_string(), value));
        }
        let p = self
            .params
            .iter_mut()
            .find(|p| p.name == name)
            .ok_or_else(|| ParamError::Unknown(name.to_string()))?;
        let v = match p.ptype {
            ParamType::Int8 => value.round().clamp(-128.0, 127.0),
            ParamType::Int16 => value.round().clamp(-32768.0, 32767.0),
            ParamType::Int32 => value.round(),
            ParamType::Real32 => value,
        };
        p.value = v;
        Ok(v)
    }
    /// Add or replace a parameter (used by scenarios / tests).
    pub fn insert(&mut self, name: &str, value: f32, ptype: ParamType) {
        match self.params.iter_mut().find(|p| p.name == name) {
            Some(p) => {
                p.value = value;
                p.ptype = ptype;
            }
            None => self.params.push(Param {
                name: name.to_string(),
                value,
                ptype,
            }),
        }
    }
    /// Snapshot as a name → value map.
    pub fn to_map(&self) -> std::collections::BTreeMap<String, f32> {
        self.params
            .iter()
            .map(|p| (p.name.clone(), p.value))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_and_lookup() {
        let p = ParamStore::new();
        assert!(p.len() > 150);
        assert!(!p.is_empty());
        assert_eq!(p.get("EK3_SRC1_POSXY"), Some(3.0));
        assert_eq!(p.get("RC7_OPTION"), Some(90.0));
        assert_eq!(p.get("RC3_TRIM"), Some(1000.0));
        assert_eq!(p.get("NOPE"), None);
        assert_eq!(p.get_or("NOPE", 2.0), 2.0);
        assert_eq!(p.i("RTL_ALT", 0), 1500);
        assert!((p.f("WPNAV_SPEED", 0.0) - 500.0).abs() < 1e-9);
        let idx = p.index_of("RTL_ALT").unwrap();
        assert_eq!(p.by_index(idx).unwrap().name, "RTL_ALT");
        assert_eq!(p.by_name("RTL_ALT").unwrap().ptype, ParamType::Int16);
        assert_eq!(p.iter().filter(|x| x.name == "RC3_TRIM").count(), 1);
        assert_eq!(p.to_map().len(), p.len());
    }

    #[test]
    fn set_and_insert() {
        let mut p = ParamStore::new();
        assert_eq!(p.set("RTL_ALT", 2000.4), Ok(2000.0));
        assert_eq!(p.set("FRAME_CLASS", 500.0), Ok(127.0));
        assert_eq!(p.set("WPNAV_SPEED", 123.5), Ok(123.5));
        assert_eq!(p.set("ARMING_CHECK", 3.4), Ok(3.0));
        assert!(matches!(p.set("NOPE", 1.0), Err(ParamError::Unknown(_))));
        assert!(matches!(
            p.set("RTL_ALT", f32::NAN),
            Err(ParamError::Invalid(..))
        ));
        p.insert("NEW_P", 1.0, ParamType::Real32);
        assert_eq!(p.get("NEW_P"), Some(1.0));
        p.insert("NEW_P", 2.0, ParamType::Int8);
        assert_eq!(p.by_name("NEW_P").unwrap().ptype, ParamType::Int8);
        assert!(ParamError::Unknown("X".into()).to_string().contains('X'));
    }
}
