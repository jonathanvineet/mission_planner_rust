//! ArduPilot parameter metadata from `apm.pdef.xml` (as published at autotest.ardupilot.org/Parameters/<Vehicle>/).
//!
//! ```xml
//! <paramfile><vehicles><parameters name="ArduCopter">
//!   <param humanName="Flight Mode 1" name="ArduCopter:FLTMODE1" documentation="..." user="Standard">
//!     <field name="Range">0 100</field><values><value code="0">Stabilize</value></values>
//!   </param></parameters></vehicles>
//! <libraries><parameters name="ADSB_"><param name="ADSB_TYPE" ...>...</param></parameters></libraries></paramfile>
//! ```

use std::collections::{BTreeMap, HashMap};

use quick_xml::Reader;
use quick_xml::events::{BytesStart, Event};
use serde::{Deserialize, Serialize};

use crate::error::{CoreError, Result};
use crate::modes::Firmware;

/// Documentation for one parameter.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ParamMeta {
    pub name: String,
    pub display_name: String,
    pub description: String,
    pub units: Option<String>,
    pub unit_text: Option<String>,
    pub range: Option<(f64, f64)>,
    pub increment: Option<f64>,
    /// Enumerated values `(code, label)`.
    pub values: Vec<(f64, String)>,
    /// Bitmask bits `(bit index, label)`.
    pub bitmask: Vec<(u32, String)>,
    pub reboot_required: bool,
    pub read_only: bool,
    /// "Standard" / "Advanced" (empty when unspecified).
    pub user: String,
    /// Other fields not modelled above.
    pub extra: BTreeMap<String, String>,
}

impl ParamMeta {
    /// Label for an enumerated value.
    pub fn value_label(&self, v: f64) -> Option<&str> {
        self.values
            .iter()
            .find(|(c, _)| (*c - v).abs() < 1e-6)
            .map(|(_, s)| s.as_str())
    }
    /// Labels of the bits set in `v`.
    pub fn bits_set(&self, v: f64) -> Vec<&str> {
        let n = if v.is_finite() && v >= 0.0 {
            v as u64
        } else {
            0
        };
        self.bitmask
            .iter()
            .filter(|(b, _)| *b < 64 && n & (1u64 << b) != 0)
            .map(|(_, s)| s.as_str())
            .collect()
    }
    /// Is `v` within the documented range (true when no range is documented)?
    pub fn in_range(&self, v: f64) -> bool {
        self.range.is_none_or(|(lo, hi)| v >= lo && v <= hi)
    }
    /// Is this an advanced (non-Standard) parameter?
    pub fn is_advanced(&self) -> bool {
        self.user.eq_ignore_ascii_case("advanced")
    }
}

/// Parsed metadata: per-vehicle sections plus shared library parameters.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ParamMetadata {
    pub vehicles: HashMap<String, BTreeMap<String, ParamMeta>>,
    pub libraries: BTreeMap<String, ParamMeta>,
}

/// Section name used in pdef files for a firmware.
pub fn vehicle_section(fw: Firmware) -> &'static str {
    match fw {
        Firmware::ArduCopter => "ArduCopter",
        Firmware::ArduPlane => "ArduPlane",
        Firmware::ArduRover => "Rover",
        Firmware::ArduSub => "ArduSub",
        Firmware::AntennaTracker => "AntennaTracker",
        Firmware::Blimp => "Blimp",
        _ => "",
    }
}

fn attr(e: &BytesStart<'_>, key: &[u8]) -> Option<String> {
    e.attributes()
        .flatten()
        .find(|a| a.key.as_ref() == key)
        .and_then(|a| a.unescape_value().ok().map(|c| c.into_owned()))
}

fn parse_range(s: &str) -> Option<(f64, f64)> {
    let mut it = s.split_whitespace().filter_map(|x| x.parse::<f64>().ok());
    Some((it.next()?, it.next()?))
}

fn parse_pairs(s: &str) -> Vec<(String, String)> {
    s.split(',')
        .filter_map(|kv| {
            let (k, v) = kv.split_once(':')?;
            Some((k.trim().to_string(), v.trim().to_string()))
        })
        .collect()
}

fn truthy(s: &str) -> bool {
    matches!(s.trim().to_ascii_lowercase().as_str(), "true" | "1" | "yes")
}

#[derive(PartialEq)]
enum TextTarget {
    None,
    Field(String),
    Value(f64),
    Bit(u32),
}

impl ParamMetadata {
    /// Parse `apm.pdef.xml` text. Malformed entries are skipped; malformed XML is an error.
    pub fn parse_pdef_xml(xml: &str) -> Result<ParamMetadata> {
        let mut md = ParamMetadata::default();
        let mut reader = Reader::from_str(xml);
        let mut in_vehicles = false;
        let mut section = String::new();
        let mut cur: Option<ParamMeta> = None;
        let mut target = TextTarget::None;
        let mut text = String::new();

        loop {
            let ev = reader
                .read_event()
                .map_err(|e| CoreError::Parse(format!("pdef xml: {e}")))?;
            match ev {
                Event::Start(ref e) | Event::Empty(ref e) => {
                    let is_empty = matches!(ev, Event::Empty(_));
                    match e.name().as_ref() {
                        b"vehicles" => in_vehicles = true,
                        b"libraries" => in_vehicles = false,
                        b"parameters" => section = attr(e, b"name").unwrap_or_default(),
                        b"param" => {
                            let full = attr(e, b"name").unwrap_or_default();
                            let name = full.rsplit(':').next().unwrap_or("").to_string();
                            let p = ParamMeta {
                                name,
                                display_name: attr(e, b"humanName").unwrap_or_default(),
                                description: attr(e, b"documentation").unwrap_or_default(),
                                user: attr(e, b"user").unwrap_or_default(),
                                ..Default::default()
                            };
                            if is_empty {
                                md.insert(in_vehicles, &section, p);
                            } else {
                                cur = Some(p);
                            }
                        }
                        b"field" => {
                            target = TextTarget::Field(attr(e, b"name").unwrap_or_default());
                            text.clear();
                        }
                        b"value" => {
                            target = attr(e, b"code")
                                .and_then(|c| c.trim().parse().ok())
                                .map(TextTarget::Value)
                                .unwrap_or(TextTarget::None);
                            text.clear();
                        }
                        b"bit" => {
                            target = attr(e, b"code")
                                .and_then(|c| c.trim().parse().ok())
                                .map(TextTarget::Bit)
                                .unwrap_or(TextTarget::None);
                            text.clear();
                        }
                        _ => {}
                    }
                }
                Event::Text(t) => {
                    if target != TextTarget::None {
                        text.push_str(
                            &t.decode()
                                .map_err(|e| CoreError::Parse(format!("pdef xml: {e}")))?,
                        );
                    }
                }
                Event::CData(t) => {
                    if target != TextTarget::None {
                        text.push_str(&String::from_utf8_lossy(&t));
                    }
                }
                Event::GeneralRef(r) => {
                    if target != TextTarget::None {
                        if let Ok(Some(c)) = r.resolve_char_ref() {
                            text.push(c);
                        } else {
                            let name = r
                                .decode()
                                .map_err(|e| CoreError::Parse(format!("pdef xml: {e}")))?;
                            text.push_str(match name.as_ref() {
                                "amp" => "&",
                                "lt" => "<",
                                "gt" => ">",
                                "quot" => "\"",
                                "apos" => "'",
                                _ => "",
                            });
                        }
                    }
                }
                Event::End(e) => match e.name().as_ref() {
                    b"field" | b"value" | b"bit" => {
                        if let Some(p) = cur.as_mut() {
                            apply_text(
                                p,
                                std::mem::replace(&mut target, TextTarget::None),
                                text.trim(),
                            );
                        }
                        target = TextTarget::None;
                        text.clear();
                    }
                    b"param" => {
                        if let Some(p) = cur.take() {
                            md.insert(in_vehicles, &section, p);
                        }
                    }
                    _ => {}
                },
                Event::Eof => break,
                _ => {}
            }
        }
        Ok(md)
    }

    fn insert(&mut self, in_vehicles: bool, section: &str, p: ParamMeta) {
        if p.name.is_empty() {
            return;
        }
        if in_vehicles {
            self.vehicles
                .entry(section.to_string())
                .or_default()
                .insert(p.name.clone(), p);
        } else {
            self.libraries.insert(p.name.clone(), p);
        }
    }

    /// Look up a parameter: vehicle section first, then libraries.
    pub fn get(&self, fw: Firmware, name: &str) -> Option<&ParamMeta> {
        self.vehicles
            .get(vehicle_section(fw))
            .and_then(|m| m.get(name))
            .or_else(|| self.libraries.get(name))
            .or_else(|| {
                // metadata loaded for a single vehicle: accept its section whatever the firmware
                if self.vehicles.len() == 1 {
                    self.vehicles.values().next().and_then(|m| m.get(name))
                } else {
                    None
                }
            })
    }

    /// Number of documented parameters.
    pub fn len(&self) -> usize {
        self.libraries.len() + self.vehicles.values().map(|m| m.len()).sum::<usize>()
    }

    /// Is the metadata empty?
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

fn apply_text(p: &mut ParamMeta, target: TextTarget, text: &str) {
    match target {
        TextTarget::Value(code) => p.values.push((code, text.to_string())),
        TextTarget::Bit(b) => p.bitmask.push((b, text.to_string())),
        TextTarget::Field(f) => match f.as_str() {
            "Range" => p.range = parse_range(text),
            "Units" => p.units = Some(text.to_string()),
            "UnitText" => p.unit_text = Some(text.to_string()),
            "Increment" => p.increment = text.parse().ok(),
            "RebootRequired" => p.reboot_required = truthy(text),
            "ReadOnly" => p.read_only = truthy(text),
            "Values" => {
                for (k, v) in parse_pairs(text) {
                    if let Ok(c) = k.parse() {
                        p.values.push((c, v));
                    }
                }
            }
            "Bitmask" => {
                for (k, v) in parse_pairs(text) {
                    if let Ok(b) = k.parse() {
                        p.bitmask.push((b, v));
                    }
                }
            }
            _ => {
                p.extra.insert(f, text.to_string());
            }
        },
        TextTarget::None => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    const XML: &str = r#"<?xml version="1.0" encoding="utf-8"?>
<paramfile>
  <vehicles>
    <parameters name="ArduCopter">
      <param humanName="Eeprom format version number" name="ArduCopter:FORMAT_VERSION" documentation="Incremented" user="Advanced">
        <field name="ReadOnly">True</field>
      </param>
      <param humanName="Flight Mode 1" name="ArduCopter:FLTMODE1" documentation="Mode when &lt;1230" user="Standard">
        <values>
          <value code="0">Stabilize</value>
          <value code="5">Loiter</value>
        </values>
      </param>
      <param humanName="Empty" name="ArduCopter:EMPTY_P" documentation="" />
    </parameters>
  </vehicles>
  <libraries>
    <parameters name="ADSB_">
      <param humanName="ADSB Type" name="ADSB_TYPE" documentation="Type &amp; more" user="Standard">
        <field name="RebootRequired">True</field>
        <field name="Range">0 10</field>
        <field name="Units">m/s</field>
        <field name="Increment">0.5</field>
        <field name="Bitmask">0:Roll,1:Pitch, 3:Yaw</field>
        <field name="Calibration">1</field>
      </param>
      <param humanName="Bits" name="ADSB_BITS" documentation="x">
        <bitmask><bit code="0">A</bit><bit code="2">C</bit></bitmask>
        <field name="Values">0:Off,1:On</field>
      </param>
    </parameters>
  </libraries>
</paramfile>"#;

    #[test]
    fn parses_pdef() {
        let md = ParamMetadata::parse_pdef_xml(XML).unwrap();
        assert_eq!(md.len(), 5);
        assert!(!md.is_empty());
        let fv = md.get(Firmware::ArduCopter, "FORMAT_VERSION").unwrap();
        assert!(fv.read_only);
        assert!(fv.is_advanced());
        let fm = md.get(Firmware::ArduCopter, "FLTMODE1").unwrap();
        assert_eq!(fm.value_label(5.0), Some("Loiter"));
        assert_eq!(fm.description, "Mode when <1230");
        assert!(md.get(Firmware::ArduCopter, "EMPTY_P").is_some());
        let a = md.get(Firmware::ArduPlane, "ADSB_TYPE").unwrap();
        assert!(a.reboot_required);
        assert_eq!(a.range, Some((0.0, 10.0)));
        assert!(a.in_range(5.0));
        assert!(!a.in_range(11.0));
        assert_eq!(a.units.as_deref(), Some("m/s"));
        assert_eq!(a.increment, Some(0.5));
        assert_eq!(a.bits_set(9.0), vec!["Roll", "Yaw"]);
        assert_eq!(a.description, "Type & more");
        assert_eq!(a.extra.get("Calibration").map(String::as_str), Some("1"));
        let b = md.get(Firmware::ArduCopter, "ADSB_BITS").unwrap();
        assert_eq!(b.bitmask, vec![(0, "A".to_string()), (2, "C".to_string())]);
        assert_eq!(b.value_label(1.0), Some("On"));
        // single vehicle section accepted for unknown firmware
        assert!(md.get(Firmware::Unknown, "FLTMODE1").is_some());
        assert_eq!(vehicle_section(Firmware::ArduRover), "Rover");
        assert_eq!(vehicle_section(Firmware::Px4), "");
        for fw in [
            Firmware::ArduPlane,
            Firmware::ArduSub,
            Firmware::AntennaTracker,
            Firmware::Blimp,
        ] {
            assert!(!vehicle_section(fw).is_empty());
        }
    }

    #[test]
    fn malformed() {
        assert!(ParamMetadata::parse_pdef_xml("<paramfile><a></b></paramfile>").is_err());
        let md = ParamMetadata::parse_pdef_xml("").unwrap();
        assert!(md.is_empty());
        assert_eq!(parse_range("abc"), None);
        assert!(truthy("yes") && !truthy("no"));
    }

    proptest! {
        #[test]
        fn never_panics(s in ".{0,300}") {
            let _ = ParamMetadata::parse_pdef_xml(&s);
            let _ = ParamMetadata::parse_pdef_xml(&format!("<paramfile><libraries><parameters name=\"X\"><param name=\"P\">{s}</param></parameters></libraries></paramfile>"));
        }
    }
}
