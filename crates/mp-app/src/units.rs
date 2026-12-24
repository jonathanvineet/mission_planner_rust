//! Display units. Everything is SI internally; conversion happens only when formatting.

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum DistanceUnit {
    #[default]
    Meters,
    Feet,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum SpeedUnit {
    #[default]
    MetersPerSecond,
    KilometersPerHour,
    Knots,
    MilesPerHour,
    FeetPerSecond,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub struct Units {
    pub distance: DistanceUnit,
    pub speed: SpeedUnit,
}

impl DistanceUnit {
    pub const ALL: [DistanceUnit; 2] = [DistanceUnit::Meters, DistanceUnit::Feet];
    pub fn suffix(self) -> &'static str {
        match self {
            DistanceUnit::Meters => "m",
            DistanceUnit::Feet => "ft",
        }
    }
    pub fn from_m(self, m: f64) -> f64 {
        match self {
            DistanceUnit::Meters => m,
            DistanceUnit::Feet => m / 0.3048,
        }
    }
    pub fn to_m(self, v: f64) -> f64 {
        match self {
            DistanceUnit::Meters => v,
            DistanceUnit::Feet => v * 0.3048,
        }
    }
}

impl SpeedUnit {
    pub const ALL: [SpeedUnit; 5] = [
        SpeedUnit::MetersPerSecond,
        SpeedUnit::KilometersPerHour,
        SpeedUnit::Knots,
        SpeedUnit::MilesPerHour,
        SpeedUnit::FeetPerSecond,
    ];
    pub fn suffix(self) -> &'static str {
        match self {
            SpeedUnit::MetersPerSecond => "m/s",
            SpeedUnit::KilometersPerHour => "km/h",
            SpeedUnit::Knots => "kn",
            SpeedUnit::MilesPerHour => "mph",
            SpeedUnit::FeetPerSecond => "ft/s",
        }
    }
    fn factor(self) -> f64 {
        match self {
            SpeedUnit::MetersPerSecond => 1.0,
            SpeedUnit::KilometersPerHour => 3.6,
            SpeedUnit::Knots => 1.943_844_5,
            SpeedUnit::MilesPerHour => 2.236_936_3,
            SpeedUnit::FeetPerSecond => 3.280_839_9,
        }
    }
    pub fn from_mps(self, v: f64) -> f64 {
        v * self.factor()
    }
    pub fn to_mps(self, v: f64) -> f64 {
        v / self.factor()
    }
}

impl Units {
    pub fn dist(&self, m: f64) -> String {
        format!("{:.1} {}", self.distance.from_m(m), self.distance.suffix())
    }
    /// Distances that may be long: switch to km / mi above 1000 units.
    pub fn long_dist(&self, m: f64) -> String {
        match self.distance {
            DistanceUnit::Meters if m >= 1000.0 => format!("{:.2} km", m / 1000.0),
            DistanceUnit::Feet if m >= 1609.344 => format!("{:.2} mi", m / 1609.344),
            _ => self.dist(m),
        }
    }
    pub fn speed(&self, mps: f64) -> String {
        format!("{:.1} {}", self.speed.from_mps(mps), self.speed.suffix())
    }
}

/// Format seconds as `H:MM:SS` or `M:SS`.
pub fn format_duration(seconds: f64) -> String {
    if !seconds.is_finite() || seconds < 0.0 {
        return "--:--".to_owned();
    }
    let s = seconds.round() as u64;
    let (h, m, s) = (s / 3600, (s % 3600) / 60, s % 60);
    if h > 0 {
        format!("{h}:{m:02}:{s:02}")
    } else {
        format!("{m}:{s:02}")
    }
}

/// Format a byte count as KB/MB.
pub fn format_bytes(b: u64) -> String {
    if b >= 1024 * 1024 {
        format!("{:.1} MB", b as f64 / (1024.0 * 1024.0))
    } else if b >= 1024 {
        format!("{:.1} KB", b as f64 / 1024.0)
    } else {
        format!("{b} B")
    }
}

/// Wrap an angle in degrees into 0..360.
pub fn wrap_360(deg: f64) -> f64 {
    let r = deg % 360.0;
    if r < 0.0 { r + 360.0 } else { r }
}

/// Wrap an angle in degrees into -180..180.
pub fn wrap_180(deg: f64) -> f64 {
    let r = wrap_360(deg);
    if r > 180.0 { r - 360.0 } else { r }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distance_roundtrip() {
        for u in DistanceUnit::ALL {
            assert!((u.to_m(u.from_m(123.4)) - 123.4).abs() < 1e-9);
        }
        assert!((DistanceUnit::Feet.from_m(0.3048) - 1.0).abs() < 1e-12);
    }

    #[test]
    fn speed_roundtrip() {
        for u in SpeedUnit::ALL {
            assert!((u.to_mps(u.from_mps(7.5)) - 7.5).abs() < 1e-9);
        }
        assert!((SpeedUnit::KilometersPerHour.from_mps(10.0) - 36.0).abs() < 1e-9);
    }

    #[test]
    fn formatting() {
        let u = Units::default();
        assert_eq!(u.dist(12.34), "12.3 m");
        assert_eq!(u.long_dist(2500.0), "2.50 km");
        assert_eq!(u.speed(3.0), "3.0 m/s");
        let f = Units { distance: DistanceUnit::Feet, speed: SpeedUnit::Knots };
        assert_eq!(f.long_dist(1609.344 * 2.0), "2.00 mi");
        assert_eq!(format_duration(59.6), "1:00");
        assert_eq!(format_duration(3725.0), "1:02:05");
        assert_eq!(format_duration(f64::NAN), "--:--");
        assert_eq!(format_bytes(512), "512 B");
        assert_eq!(format_bytes(2048), "2.0 KB");
        assert_eq!(format_bytes(3 * 1024 * 1024), "3.0 MB");
    }

    #[test]
    fn wrapping() {
        assert_eq!(wrap_360(-90.0), 270.0);
        assert_eq!(wrap_360(725.0), 5.0);
        assert_eq!(wrap_180(270.0), -90.0);
        assert_eq!(wrap_180(90.0), 90.0);
    }
}
