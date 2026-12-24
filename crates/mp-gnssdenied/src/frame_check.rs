//! Frame-mistake detection for external navigation: compares what the operator physically did (moved the
//! vehicle by hand, in NED) with what the VIO / SLAM pose reported (as fused by ArduPilot, i.e. treated as
//! NED). Detects the classic mistakes:
//! - ENU sent as NED (x/y swapped, z up): moving north shows as +y / east,
//! - "moving north gives -x" (180° yaw offset),
//! - 90° yaw offsets (camera mounted sideways, VISO_ORIENT wrong),
//! - z sign flipped (companion sends z-up),
//! - scale error (monocular VIO without proper scale, wrong depth units).

use serde::{Deserialize, Serialize};

use crate::frames::{Ned, wrap_pi};
use crate::params::{self, ParamFix, ParamMap};

/// One controlled motion: what the operator did vs the reported displacement over the same interval.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MotionPair {
    pub actual: Ned,
    pub reported: Ned,
}

/// Identified mistake.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum FrameIssue {
    /// Horizontal axes mirrored: the companion is sending ENU (or another left-handed mapping) as NED.
    EnuSentAsNed,
    /// Reported motion is rotated by this many degrees (positive = clockwise seen from above).
    YawOffset { degrees: f64 },
    /// Vertical motion has the wrong sign (z-up sent as z-down).
    ZFlipped,
    /// Reported distance / actual distance.
    ScaleError { ratio: f64 },
    /// Not enough motion or results inconsistent; repeat the test.
    Inconclusive { reason: String },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FrameDiagnosis {
    pub ok: bool,
    pub issues: Vec<FrameIssue>,
    /// Best-fit horizontal rotation (deg) from actual to reported (after un-mirroring if mirrored).
    pub yaw_offset_deg: f64,
    pub mirrored: bool,
    pub z_flipped: bool,
    pub scale: f64,
    /// RMS residual of the fit (m).
    pub residual_m: f64,
    pub fixes: Vec<ParamFix>,
    /// Fixes that must be made in the companion computer software.
    pub companion_fixes: Vec<String>,
    pub explanation: String,
}

/// Minimum total motion (m) for a conclusive test.
pub const MIN_MOTION_M: f64 = 0.3;
/// Allowed yaw error (deg) before flagging an offset.
pub const YAW_TOLERANCE_DEG: f64 = 20.0;
/// Allowed scale error.
pub const SCALE_TOLERANCE: f64 = 0.25;

/// VISO_ORIENT values mapped to camera yaw (deg) relative to the vehicle.
pub fn viso_orient_yaw_deg(orient: i64) -> Option<f64> {
    match orient {
        0 => Some(0.0),
        2 => Some(90.0),
        4 => Some(180.0),
        6 => Some(270.0),
        _ => None,
    }
}

/// Inverse of [`viso_orient_yaw_deg`] for multiples of 90°.
pub fn yaw_deg_to_viso_orient(yaw_deg: f64) -> Option<i64> {
    if !yaw_deg.is_finite() {
        return None;
    }
    let y = yaw_deg.rem_euclid(360.0);
    let q = (y / 90.0).round();
    if (y - q * 90.0).abs() > 10.0 {
        return None;
    }
    match q as i64 % 4 {
        0 => Some(0),
        1 => Some(2),
        2 => Some(4),
        _ => Some(6),
    }
}

/// Fit rotation (clockwise-positive in N/E) and scale mapping a -> b; returns (theta, rms residual).
/// Each tuple is (a_n, a_e, b_n, b_e).
fn fit_rotation(pairs: &[(f64, f64, f64, f64)]) -> (f64, f64) {
    let mut s_dot = 0.0;
    let mut s_cross = 0.0;
    let mut a2 = 0.0;
    let mut b2 = 0.0;
    for (an, ae, bn, be) in pairs {
        s_dot += an * bn + ae * be;
        s_cross += an * be - ae * bn;
        a2 += an * an + ae * ae;
        b2 += bn * bn + be * be;
    }
    let theta = s_cross.atan2(s_dot);
    let (s, c) = theta.sin_cos();
    let scale = if a2 > 0.0 { (b2 / a2).sqrt() } else { 1.0 };
    let mut res = 0.0;
    for (an, ae, bn, be) in pairs {
        let rn = (c * an - s * ae) * scale;
        let re = (s * an + c * ae) * scale;
        res += (rn - bn).powi(2) + (re - be).powi(2);
    }
    (theta, (res / pairs.len().max(1) as f64).sqrt())
}

/// Diagnose frame mistakes from one or more controlled motions. `params` is used to suggest the
/// right `VISO_ORIENT` when a yaw offset is found.
pub fn diagnose(pairs: &[MotionPair], params: &ParamMap) -> FrameDiagnosis {
    let mut d = FrameDiagnosis {
        ok: false,
        issues: Vec::new(),
        yaw_offset_deg: 0.0,
        mirrored: false,
        z_flipped: false,
        scale: 1.0,
        residual_m: 0.0,
        fixes: Vec::new(),
        companion_fixes: Vec::new(),
        explanation: String::new(),
    };
    let valid: Vec<&MotionPair> = pairs
        .iter()
        .filter(|p| p.actual.is_finite() && p.reported.is_finite())
        .collect();
    let total_h: f64 = valid.iter().map(|p| p.actual.norm_xy()).sum();
    let total_v: f64 = valid.iter().map(|p| p.actual.d.abs()).sum();
    if total_h < MIN_MOTION_M && total_v < MIN_MOTION_M {
        d.issues.push(FrameIssue::Inconclusive {
            reason: format!("only {total_h:.2} m of motion; move at least {MIN_MOTION_M} m"),
        });
        d.explanation =
            "Not enough motion to judge the frame. Move the vehicle further and repeat.".into();
        return d;
    }

    if total_h >= MIN_MOTION_M {
        let normal: Vec<(f64, f64, f64, f64)> = valid
            .iter()
            .map(|p| (p.actual.n, p.actual.e, p.reported.n, p.reported.e))
            .collect();
        // Mirrored hypothesis: ENU (x=east, y=north) read as NED (x=north, y=east).
        let mirrored: Vec<(f64, f64, f64, f64)> = valid
            .iter()
            .map(|p| (p.actual.e, p.actual.n, p.reported.n, p.reported.e))
            .collect();
        let (th_n, res_n) = fit_rotation(&normal);
        let (th_m, res_m) = fit_rotation(&mirrored);
        // A mirror is only distinguishable with motion along two non-parallel axes.
        let mut cross = 0.0f64;
        for (i, a) in valid.iter().enumerate() {
            for b in valid.iter().skip(i + 1) {
                cross = cross.max((a.actual.n * b.actual.e - a.actual.e * b.actual.n).abs());
            }
        }
        let use_mirror = cross > 0.05 && res_m + 0.05 < res_n;
        let (theta, res) = if use_mirror {
            (th_m, res_m)
        } else {
            (th_n, res_n)
        };
        d.mirrored = use_mirror;
        d.yaw_offset_deg = wrap_pi(theta).to_degrees();
        d.residual_m = res;
        let a2: f64 = valid.iter().map(|p| p.actual.norm_xy().powi(2)).sum();
        let b2: f64 = valid.iter().map(|p| p.reported.norm_xy().powi(2)).sum();
        d.scale = if a2 > 0.0 { (b2 / a2).sqrt() } else { 1.0 };

        if use_mirror {
            d.issues.push(FrameIssue::EnuSentAsNed);
            d.companion_fixes.push(
                "The companion is sending ENU (x=east, y=north, z=up). Convert to NED before sending: x_ned = y_enu, y_ned = x_enu, z_ned = -z_enu (and yaw_ned = 90° - yaw_enu).".into(),
            );
        }
        if d.yaw_offset_deg.abs() > YAW_TOLERANCE_DEG {
            d.issues.push(FrameIssue::YawOffset {
                degrees: d.yaw_offset_deg,
            });
            let current = params::get_int(params, "VISO_ORIENT").unwrap_or(0);
            let suggestion = viso_orient_yaw_deg(current)
                .and_then(|cur| yaw_deg_to_viso_orient(cur - d.yaw_offset_deg));
            match suggestion {
                Some(new) if new != current && !use_mirror => d.fixes.push(ParamFix::new(
                    "VISO_ORIENT",
                    new as f32,
                    format!("reported motion is rotated {:.0}° from actual motion", d.yaw_offset_deg),
                )),
                _ => d.companion_fixes.push(format!(
                    "Rotate the external-nav frame by {:.0}° about the vertical axis on the companion (or fix the camera mounting yaw).",
                    -d.yaw_offset_deg
                )),
            }
        }
        if (d.scale - 1.0).abs() > SCALE_TOLERANCE {
            d.issues.push(FrameIssue::ScaleError { ratio: d.scale });
            d.companion_fixes.push(format!(
                "Reported distances are {:.2}× the real ones: check VIO scale (monocular?), camera calibration and units (mm vs m).",
                d.scale
            ));
        }
        let mean_len = total_h / valid.len().max(1) as f64;
        if d.residual_m > 0.3 * mean_len.max(0.1) {
            d.issues.push(FrameIssue::Inconclusive {
                reason: format!(
                    "fit residual {:.2} m is large; motions disagree",
                    d.residual_m
                ),
            });
        }
    }

    let s: f64 = valid
        .iter()
        .filter(|p| p.actual.d.abs() > 0.1)
        .map(|p| p.actual.d * p.reported.d)
        .sum();
    if s < 0.0 {
        d.z_flipped = true;
        d.issues.push(FrameIssue::ZFlipped);
        d.companion_fixes.push("Lifting the vehicle made z increase: the companion sends z-up. Negate z (NED z is down).".into());
    }

    d.ok = d.issues.is_empty();
    d.explanation = if d.ok {
        "Reported motion matches the real motion: frame, yaw and scale look right.".into()
    } else {
        let parts: Vec<String> = d
            .issues
            .iter()
            .map(|i| match i {
                FrameIssue::EnuSentAsNed => {
                    "moving north shows up as east (ENU sent as NED)".to_string()
                }
                FrameIssue::YawOffset { degrees } if degrees.abs() > 150.0 => {
                    "moving north gives -x (180° yaw offset)".to_string()
                }
                FrameIssue::YawOffset { degrees } => {
                    format!("reported motion is rotated {degrees:.0}°")
                }
                FrameIssue::ZFlipped => "the z sign is flipped".to_string(),
                FrameIssue::ScaleError { ratio } => format!("distances are scaled by {ratio:.2}"),
                FrameIssue::Inconclusive { reason } => format!("inconclusive: {reason}"),
            })
            .collect();
        format!("Problem: {}.", parts.join("; "))
    };
    d
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::from_pairs;

    fn rot(v: Ned, deg: f64) -> Ned {
        let (s, c) = deg.to_radians().sin_cos();
        Ned::new(c * v.n - s * v.e, s * v.n + c * v.e, v.d)
    }

    fn moves() -> Vec<Ned> {
        vec![
            Ned::new(1.0, 0.0, 0.0),
            Ned::new(0.0, 1.0, 0.0),
            Ned::new(0.0, 0.0, -0.5),
        ]
    }

    #[test]
    fn orient_mapping() {
        assert_eq!(viso_orient_yaw_deg(2), Some(90.0));
        assert_eq!(viso_orient_yaw_deg(25), None);
        assert_eq!(yaw_deg_to_viso_orient(-90.0), Some(6));
        assert_eq!(yaw_deg_to_viso_orient(180.0), Some(4));
        assert_eq!(yaw_deg_to_viso_orient(45.0), None);
        assert_eq!(yaw_deg_to_viso_orient(360.0), Some(0));
        assert_eq!(yaw_deg_to_viso_orient(f64::NAN), None);
    }

    #[test]
    fn correct_frame_passes() {
        let pairs: Vec<MotionPair> = moves()
            .into_iter()
            .map(|a| MotionPair {
                actual: a,
                reported: a.scale(1.05),
            })
            .collect();
        let d = diagnose(&pairs, &ParamMap::new());
        assert!(d.ok, "{d:?}");
        assert!(d.explanation.contains("matches"));
    }

    #[test]
    fn enu_as_ned_detected() {
        let pairs: Vec<MotionPair> = moves()
            .into_iter()
            .map(|a| MotionPair {
                actual: a,
                reported: Ned::new(a.e, a.n, -a.d),
            })
            .collect();
        let d = diagnose(&pairs, &ParamMap::new());
        assert!(d.mirrored, "{d:?}");
        assert!(d.z_flipped);
        assert!(d.issues.contains(&FrameIssue::EnuSentAsNed));
        assert!(d.companion_fixes.iter().any(|f| f.contains("ENU")));
        assert!(!d.ok);
        assert!(d.explanation.contains("ENU"));
    }

    #[test]
    fn north_gives_minus_x() {
        let pairs: Vec<MotionPair> = moves()
            .into_iter()
            .map(|a| MotionPair {
                actual: a,
                reported: rot(a, 180.0),
            })
            .collect();
        let d = diagnose(&pairs, &ParamMap::new());
        assert!(
            d.issues
                .iter()
                .any(|i| matches!(i, FrameIssue::YawOffset { degrees } if degrees.abs() > 170.0)),
            "{d:?}"
        );
        assert!(
            d.fixes
                .iter()
                .any(|f| f.name == "VISO_ORIENT" && f.value == 4.0)
        );
        assert!(d.explanation.contains("-x"));
    }

    #[test]
    fn ninety_degree_offset_suggests_orient() {
        let pairs: Vec<MotionPair> = moves()
            .into_iter()
            .map(|a| MotionPair {
                actual: a,
                reported: rot(a, -90.0),
            })
            .collect();
        let d = diagnose(&pairs, &from_pairs(&[("VISO_ORIENT", 0.0)]));
        assert!((d.yaw_offset_deg + 90.0).abs() < 1.0, "{d:?}");
        assert!(
            d.fixes
                .iter()
                .any(|f| f.name == "VISO_ORIENT" && f.value == 2.0),
            "{:?}",
            d.fixes
        );
        let d2 = diagnose(&pairs, &from_pairs(&[("VISO_ORIENT", 25.0)]));
        assert!(d2.fixes.is_empty());
        assert!(!d2.companion_fixes.is_empty());
    }

    #[test]
    fn z_flip_and_scale() {
        let pairs: Vec<MotionPair> = moves()
            .into_iter()
            .map(|a| MotionPair {
                actual: a,
                reported: Ned::new(a.n * 2.0, a.e * 2.0, -a.d),
            })
            .collect();
        let d = diagnose(&pairs, &ParamMap::new());
        assert!(d.z_flipped);
        assert!(
            d.issues.iter().any(
                |i| matches!(i, FrameIssue::ScaleError { ratio } if (*ratio - 2.0).abs() < 0.1)
            )
        );
        assert!(d.explanation.contains("scaled"));
    }

    #[test]
    fn inconclusive_when_no_motion_or_inconsistent() {
        let d = diagnose(
            &[MotionPair {
                actual: Ned::new(0.1, 0.0, 0.0),
                reported: Ned::ZERO,
            }],
            &ParamMap::new(),
        );
        assert!(matches!(d.issues[0], FrameIssue::Inconclusive { .. }));
        assert!(!d.ok);
        assert!(!diagnose(&[], &ParamMap::new()).ok);
        let pairs = vec![
            MotionPair {
                actual: Ned::new(1.0, 0.0, 0.0),
                reported: Ned::new(1.0, 0.0, 0.0),
            },
            MotionPair {
                actual: Ned::new(1.0, 0.0, 0.0),
                reported: Ned::new(-1.0, 0.1, 0.0),
            },
        ];
        assert!(!diagnose(&pairs, &ParamMap::new()).ok);
    }
}
