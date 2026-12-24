//! Explicit local-frame vector types. NED = North, East, Down (ArduPilot / MAVLink local frame);
//! ENU = East, North, Up (ROS REP-103). Never pass raw tuples across crate boundaries.

use serde::{Deserialize, Serialize};

/// A vector in the local North-East-Down frame, metres (or m/s for velocities).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Ned {
    pub n: f64,
    pub e: f64,
    pub d: f64,
}

/// A vector in the local East-North-Up frame, metres (or m/s).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Enu {
    pub e: f64,
    pub n: f64,
    pub u: f64,
}

impl Ned {
    pub const ZERO: Ned = Ned {
        n: 0.0,
        e: 0.0,
        d: 0.0,
    };

    pub const fn new(n: f64, e: f64, d: f64) -> Self {
        Self { n, e, d }
    }
    /// Euclidean norm (3D).
    pub fn norm(&self) -> f64 {
        (self.n * self.n + self.e * self.e + self.d * self.d).sqrt()
    }
    /// Horizontal norm.
    pub fn norm_xy(&self) -> f64 {
        (self.n * self.n + self.e * self.e).sqrt()
    }
    pub fn add(&self, o: &Ned) -> Ned {
        Ned::new(self.n + o.n, self.e + o.e, self.d + o.d)
    }
    pub fn sub(&self, o: &Ned) -> Ned {
        Ned::new(self.n - o.n, self.e - o.e, self.d - o.d)
    }
    pub fn scale(&self, k: f64) -> Ned {
        Ned::new(self.n * k, self.e * k, self.d * k)
    }
    pub fn dot(&self, o: &Ned) -> f64 {
        self.n * o.n + self.e * o.e + self.d * o.d
    }
    /// 3D distance to another point.
    pub fn distance(&self, o: &Ned) -> f64 {
        self.sub(o).norm()
    }
    /// Horizontal distance to another point.
    pub fn distance_xy(&self, o: &Ned) -> f64 {
        self.sub(o).norm_xy()
    }
    /// True when every component is finite.
    pub fn is_finite(&self) -> bool {
        self.n.is_finite() && self.e.is_finite() && self.d.is_finite()
    }
}

impl Enu {
    pub const fn new(e: f64, n: f64, u: f64) -> Self {
        Self { e, n, u }
    }
}

impl From<Ned> for Enu {
    fn from(v: Ned) -> Self {
        Enu {
            e: v.e,
            n: v.n,
            u: -v.d,
        }
    }
}

impl From<Enu> for Ned {
    fn from(v: Enu) -> Self {
        Ned {
            n: v.n,
            e: v.e,
            d: -v.u,
        }
    }
}

/// Wrap an angle to (-pi, pi].
pub fn wrap_pi(a: f64) -> f64 {
    if !a.is_finite() {
        return 0.0;
    }
    let two_pi = std::f64::consts::TAU;
    let mut x = a % two_pi;
    if x <= -std::f64::consts::PI {
        x += two_pi;
    } else if x > std::f64::consts::PI {
        x -= two_pi;
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn ned_enu_roundtrip() {
        let n = Ned::new(1.0, 2.0, 3.0);
        let e: Enu = n.into();
        assert_eq!(e, Enu::new(2.0, 1.0, -3.0));
        let back: Ned = e.into();
        assert_eq!(back, n);
    }

    #[test]
    fn vector_ops() {
        let a = Ned::new(3.0, 4.0, 0.0);
        assert_relative_eq!(a.norm(), 5.0);
        assert_relative_eq!(a.norm_xy(), 5.0);
        let b = Ned::new(0.0, 0.0, 12.0);
        assert_relative_eq!(a.add(&b).norm(), 13.0);
        assert_eq!(a.sub(&a), Ned::ZERO);
        assert_eq!(a.scale(2.0), Ned::new(6.0, 8.0, 0.0));
        assert_relative_eq!(a.dot(&Ned::new(1.0, 1.0, 1.0)), 7.0);
        assert_relative_eq!(a.distance(&Ned::ZERO), 5.0);
        assert_relative_eq!(a.add(&b).distance_xy(&Ned::ZERO), 5.0);
        assert!(a.is_finite());
        assert!(!Ned::new(f64::NAN, 0.0, 0.0).is_finite());
    }

    #[test]
    fn wrap() {
        assert_relative_eq!(
            wrap_pi(3.0 * std::f64::consts::PI),
            std::f64::consts::PI,
            epsilon = 1e-9
        );
        assert_relative_eq!(wrap_pi(-0.5), -0.5);
        assert_relative_eq!(wrap_pi(7.0), 7.0 - std::f64::consts::TAU, epsilon = 1e-9);
        assert_eq!(wrap_pi(f64::NAN), 0.0);
    }
}
