//! Quick-tab derived values as Mission Planner's `CurrentState` computes them: distance to home / waypoint,
//! time in air (seconds counted while armed and throttle > 12 % or ground speed > 3 m/s), distance travelled
//! (accumulated once per second while armed with a 3D fix), consumed mAh (BATTERY_STATUS, else integrated
//! current), efficiency mAh/km, km left, battery time remaining, ground/air speed and climb rate.

use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

use crate::state::VehicleState;

/// Snapshot of derived values (SI units).
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct QuickValues {
    pub dist_to_home_m: Option<f64>,
    pub dist_to_wp_m: f32,
    pub time_in_air_s: f64,
    pub distance_traveled_m: f64,
    pub ground_speed: f32,
    pub air_speed: f32,
    /// m/s, + up
    pub climb_rate: f32,
    pub alt_rel_m: Option<f32>,
    pub battery_voltage: f32,
    pub battery_current: Option<f32>,
    pub battery_remaining_pct: Option<u8>,
    pub battery_used_mah: f64,
    /// MP `battery_mahperkm`.
    pub efficiency_mah_per_km: Option<f64>,
    /// MP `battery_kmleft`.
    pub km_left: Option<f64>,
    /// BATTERY_STATUS time_remaining, else (remaining mAh) / current.
    pub battery_time_remaining_s: Option<f64>,
}

/// Accumulates the time-dependent values; call [`update`](Self::update) with each state snapshot.
#[derive(Debug, Clone, Default)]
pub struct QuickTracker {
    last_second: Option<Instant>,
    last_pos: Option<(f64, f64)>,
    last_current: Option<Instant>,
    integrated_mah: f64,
    pub time_in_air_s: f64,
    pub distance_traveled_m: f64,
}

impl QuickTracker {
    pub fn new() -> Self {
        Self::default()
    }

    /// Reset counters (MP does so on connect).
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Update from a snapshot at `now` and return the derived values.
    pub fn update(&mut self, s: &VehicleState, now: Instant) -> QuickValues {
        let bat = s.battery.first();
        let current = bat.and_then(|b| b.current).or(s.sys_status.current);
        // integrate current (used when BATTERY_STATUS has no consumed mAh)
        if let (Some(a), Some(t)) = (current, self.last_current) {
            let dt = now.saturating_duration_since(t).as_secs_f64();
            if dt < 10.0 {
                self.integrated_mah += a.max(0.0) as f64 * 1000.0 * dt / 3600.0;
            }
        }
        self.last_current = Some(now);

        let gs = s.vfr.groundspeed;
        let due = self
            .last_second
            .is_none_or(|t| now.saturating_duration_since(t) >= Duration::from_secs(1));
        if due {
            let secs = self
                .last_second
                .map(|t| {
                    now.saturating_duration_since(t)
                        .as_secs_f64()
                        .round()
                        .max(1.0)
                })
                .unwrap_or(0.0);
            self.last_second = Some(now);
            let pos = s
                .position
                .map(|p| (p.lat, p.lon))
                .filter(|p| p.0 != 0.0 && p.1 != 0.0);
            if let (Some(a), Some(b)) = (self.last_pos, pos) {
                if s.armed && s.has_3d_fix() {
                    self.distance_traveled_m += mp_geo::geodesy::haversine_distance(
                        mp_geo::Lla {
                            lat: a.0,
                            lon: a.1,
                            alt: 0.0,
                        },
                        mp_geo::Lla {
                            lat: b.0,
                            lon: b.1,
                            alt: 0.0,
                        },
                    );
                }
            }
            self.last_pos = pos;
            if s.armed && (s.vfr.throttle > 12 || gs > 3.0) {
                self.time_in_air_s += secs;
            }
        }

        let used = bat
            .and_then(|b| b.consumed_mah)
            .map(|m| m as f64)
            .unwrap_or(self.integrated_mah);
        let remaining = bat.and_then(|b| b.remaining).or(s
            .sys_status
            .battery_remaining
            .and_then(|r| u8::try_from(r).ok()));
        let eff =
            (self.distance_traveled_m > 0.0).then_some(used / (self.distance_traveled_m / 1000.0));
        let km_left = match (eff, remaining) {
            (Some(e), Some(r)) if e > 0.0 && r < 100 => {
                Some((100.0 / (100.0 - r as f64) * used - used) / e)
            }
            _ => None,
        };
        let time_left = bat
            .and_then(|b| b.time_remaining)
            .filter(|t| *t > 0)
            .map(|t| t as f64)
            .or_else(|| match (remaining, current) {
                (Some(r), Some(a)) if r < 100 && a > 0.1 && used > 0.0 => {
                    let left_mah = 100.0 / (100.0 - r as f64) * used - used;
                    Some(left_mah / (a as f64 * 1000.0) * 3600.0)
                }
                _ => None,
            });
        QuickValues {
            dist_to_home_m: s.distance_to_home(),
            dist_to_wp_m: s.nav_controller.wp_dist,
            time_in_air_s: self.time_in_air_s,
            distance_traveled_m: self.distance_traveled_m,
            ground_speed: gs,
            air_speed: s.vfr.airspeed,
            climb_rate: s.vfr.climb,
            alt_rel_m: s.position.map(|p| p.alt_rel),
            battery_voltage: bat.map(|b| b.voltage).unwrap_or(s.sys_status.voltage),
            battery_current: current,
            battery_remaining_pct: remaining,
            battery_used_mah: used,
            efficiency_mah_per_km: eff,
            km_left,
            battery_time_remaining_s: time_left,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::{BatteryInfo, GlobalPosition};

    fn state(lat: f64, armed: bool) -> VehicleState {
        let mut s = VehicleState::new(1, 1);
        s.armed = armed;
        s.gps[0].fix_type = 3;
        s.position = Some(GlobalPosition {
            lat,
            lon: 149.0,
            alt_rel: 10.0,
            ..Default::default()
        });
        s.home = Some(GlobalPosition {
            lat: -35.0,
            lon: 149.0,
            ..Default::default()
        });
        s.vfr.groundspeed = 5.0;
        s.vfr.airspeed = 6.0;
        s.vfr.climb = 1.5;
        s.nav_controller.wp_dist = 42.0;
        s.battery = vec![BatteryInfo {
            voltage: 12.0,
            current: Some(10.0),
            consumed_mah: Some(500.0),
            remaining: Some(75),
            ..Default::default()
        }];
        s
    }

    #[test]
    fn derived_values() {
        let mut q = QuickTracker::new();
        let t0 = Instant::now();
        let step = 0.0001; // ~11.1 m per second
        let mut v = QuickValues::default();
        for i in 0..11 {
            v = q.update(
                &state(-35.0 - step * i as f64, true),
                t0 + Duration::from_secs(i),
            );
        }
        assert_eq!(v.time_in_air_s, 10.0);
        assert!(
            (v.distance_traveled_m - 111.2).abs() < 1.0,
            "{}",
            v.distance_traveled_m
        );
        assert!((v.dist_to_home_m.unwrap() - 111.2).abs() < 1.0);
        assert_eq!(
            (v.dist_to_wp_m, v.ground_speed, v.air_speed, v.climb_rate),
            (42.0, 5.0, 6.0, 1.5)
        );
        assert_eq!(v.alt_rel_m, Some(10.0));
        let eff = v.efficiency_mah_per_km.unwrap();
        assert!((eff - 500.0 / 0.1112).abs() < 50.0);
        // 75 % left after 500 mAh => 1500 mAh left; at 10 A => 540 s
        assert!((v.battery_time_remaining_s.unwrap() - 540.0).abs() < 1e-6);
        assert!((v.km_left.unwrap() - 1500.0 / eff).abs() < 1e-9);
        // disarmed: no time / distance accumulation
        let v2 = q.update(&state(-35.01, false), t0 + Duration::from_secs(12));
        assert_eq!(v2.time_in_air_s, 10.0);
        assert!((v2.distance_traveled_m - v.distance_traveled_m).abs() < 1e-9);
        q.reset();
        assert_eq!(q.time_in_air_s, 0.0);
    }

    #[test]
    fn integrates_current_and_uses_battery_status_time() {
        let mut q = QuickTracker::new();
        let t0 = Instant::now();
        let mut s = state(-35.0, false);
        s.battery[0].consumed_mah = None;
        let mut v = q.update(&s, t0);
        for i in 1..=36 {
            v = q.update(&s, t0 + Duration::from_secs(i));
        }
        assert!((v.battery_used_mah - 100.0).abs() < 1e-6);
        assert!(v.efficiency_mah_per_km.is_none());
        s.battery[0].time_remaining = Some(900);
        assert_eq!(
            q.update(&s, t0 + Duration::from_secs(37))
                .battery_time_remaining_s,
            Some(900.0)
        );
        let empty = QuickTracker::new().update(&VehicleState::new(1, 1), t0);
        assert!(empty.dist_to_home_m.is_none() && empty.battery_time_remaining_s.is_none());
    }
}
