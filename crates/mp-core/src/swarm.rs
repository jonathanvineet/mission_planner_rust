//! Swarm / multi-vehicle helpers (MP `Swarm`): formation offsets, leader-follower guided targets and
//! group commands (arm / mode / takeoff broadcast to every member, run in parallel).
//!
//! Formation maths follow MP `Formation`: each follower has an offset `(right, forward, up)` in metres in the
//! leader's heading frame; the target is the leader position moved by the rotated offset (east =
//! x·cos(−ψ) − y·sin(−ψ), north = x·sin(−ψ) + y·cos(−ψ)) with altitude + up, and is sent as
//! SET_POSITION_TARGET_GLOBAL_INT (relative alt) with the leader's NED velocity as feed-forward.

use std::collections::BTreeMap;
use std::sync::Arc;
use std::time::Duration;

use mavlink::dialects::ardupilotmega::{
    MavFrame, MavMessage, PositionTargetTypemask, SET_POSITION_TARGET_GLOBAL_INT_DATA,
};
use mp_mavlink::MavTransport;
use serde::{Deserialize, Serialize};

use crate::commands::{CommandOutcome, Commands};
use crate::conn::{Conn, Target};
use crate::error::{CoreError, Result};
use crate::state::VehicleState;
use crate::task::Task;
use crate::terrain::gps_offset;
use crate::util::deg_to_e7;

/// Type mask: position + velocity (ignore acceleration, yaw, yaw rate).
pub const TYPEMASK_POS_VEL: u16 = 64 | 128 | 256 | 1024 | 2048;

/// Offset of a follower in the leader's frame (m).
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct FormationOffset {
    pub right_m: f64,
    pub forward_m: f64,
    pub up_m: f64,
}

/// Preset formation shapes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum FormationShape {
    /// Side by side, alternating right/left of the leader.
    LineAbreast,
    /// One behind the other.
    Column,
    /// V behind the leader.
    Vee,
    /// Evenly on a circle around the leader (radius = spacing).
    Ring,
}

/// Offsets for `n` followers.
pub fn formation_offsets(shape: FormationShape, n: usize, spacing_m: f64) -> Vec<FormationOffset> {
    (0..n)
        .map(|i| {
            let k = (i / 2 + 1) as f64;
            let side = if i % 2 == 0 { 1.0 } else { -1.0 };
            match shape {
                FormationShape::LineAbreast => FormationOffset {
                    right_m: side * k * spacing_m,
                    ..Default::default()
                },
                FormationShape::Column => FormationOffset {
                    forward_m: -((i + 1) as f64) * spacing_m,
                    ..Default::default()
                },
                FormationShape::Vee => FormationOffset {
                    right_m: side * k * spacing_m,
                    forward_m: -k * spacing_m,
                    ..Default::default()
                },
                FormationShape::Ring => {
                    let a = std::f64::consts::TAU * i as f64 / n.max(1) as f64;
                    FormationOffset {
                        right_m: spacing_m * a.sin(),
                        forward_m: spacing_m * a.cos(),
                        ..Default::default()
                    }
                }
            }
        })
        .collect()
}

/// Target `(lat, lon, alt_rel)` for a follower of a leader at `(lat, lon, alt_rel)` heading `yaw_deg`.
pub fn formation_target(
    lat: f64,
    lon: f64,
    alt_rel: f64,
    yaw_deg: f64,
    off: FormationOffset,
) -> (f64, f64, f64) {
    let h = (-yaw_deg).to_radians();
    let east = off.right_m * h.cos() - off.forward_m * h.sin();
    let north = off.right_m * h.sin() + off.forward_m * h.cos();
    let (la, lo) = if east == 0.0 && north == 0.0 {
        (lat, lon)
    } else {
        gps_offset(lat, lon, east, north)
    };
    (la, lo, alt_rel + off.up_m)
}

/// A guided target sent to one follower.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct FollowerTarget {
    pub sysid: u8,
    pub lat: f64,
    pub lon: f64,
    pub alt_rel: f64,
    /// NED velocity feed-forward (m/s).
    pub vel: [f32; 3],
}

/// A group of vehicles sharing one link.
pub struct Swarm {
    members: BTreeMap<u8, Commands>,
}

impl Swarm {
    /// One `Commands` per member target over `link`.
    pub fn new(
        link: Arc<dyn MavTransport>,
        gcs_sysid: u8,
        gcs_compid: u8,
        members: &[Target],
    ) -> Self {
        let members = members
            .iter()
            .map(|t| {
                (
                    t.sysid,
                    Commands::new(
                        Conn::new(link.clone(), gcs_sysid, gcs_compid, Some(*t)),
                        None,
                    ),
                )
            })
            .collect();
        Swarm { members }
    }

    /// Build from existing per-vehicle command handles.
    pub fn from_commands(members: impl IntoIterator<Item = (u8, Commands)>) -> Self {
        Swarm {
            members: members.into_iter().collect(),
        }
    }

    /// Member system ids.
    pub fn sysids(&self) -> Vec<u8> {
        self.members.keys().copied().collect()
    }

    /// Commands handle of one member.
    pub fn member(&self, sysid: u8) -> Option<&Commands> {
        self.members.get(&sysid)
    }

    fn all(
        &self,
        timeout: Duration,
        f: impl Fn(&Commands) -> Task<CommandOutcome>,
    ) -> Vec<(u8, Result<CommandOutcome>)> {
        let tasks: Vec<(u8, Task<CommandOutcome>)> =
            self.members.iter().map(|(s, c)| (*s, f(c))).collect();
        tasks
            .into_iter()
            .map(|(s, t)| {
                (
                    s,
                    t.wait_timeout(timeout)
                        .unwrap_or_else(|| Err(CoreError::Timeout("swarm command".into()))),
                )
            })
            .collect()
    }

    /// Arm every member (in parallel); per-member result.
    pub fn arm_all(&self, force: bool, timeout: Duration) -> Vec<(u8, Result<CommandOutcome>)> {
        self.all(timeout, |c| c.arm(force))
    }

    /// Disarm every member.
    pub fn disarm_all(&self, force: bool, timeout: Duration) -> Vec<(u8, Result<CommandOutcome>)> {
        self.all(timeout, |c| c.disarm(force))
    }

    /// Set a custom mode number on every member.
    pub fn set_mode_all(
        &self,
        custom_mode: u32,
        timeout: Duration,
    ) -> Vec<(u8, Result<CommandOutcome>)> {
        self.all(timeout, |c| c.set_mode_number(custom_mode))
    }

    /// Take off every member to `alt_m`.
    pub fn takeoff_all(&self, alt_m: f32, timeout: Duration) -> Vec<(u8, Result<CommandOutcome>)> {
        self.all(timeout, |c| c.takeoff(alt_m))
    }

    /// One leader-follower step: compute and send each follower's formation target from the leader's state.
    pub fn follow_leader_step(
        &self,
        leader: &VehicleState,
        offsets: &BTreeMap<u8, FormationOffset>,
    ) -> Result<Vec<FollowerTarget>> {
        let p = leader
            .position
            .ok_or_else(|| CoreError::InvalidArgument("leader has no position".into()))?;
        let yaw = (leader.attitude.yaw as f64).to_degrees();
        let mut out = Vec::new();
        for (sysid, off) in offsets {
            if *sysid == leader.sysid {
                continue;
            }
            let Some(c) = self.members.get(sysid) else {
                continue;
            };
            let (lat, lon, alt) = formation_target(p.lat, p.lon, p.alt_rel as f64, yaw, *off);
            let t = FollowerTarget {
                sysid: *sysid,
                lat,
                lon,
                alt_rel: alt,
                vel: [p.vn, p.ve, p.vd],
            };
            send_pos_vel(c.conn(), &t)?;
            out.push(t);
        }
        Ok(out)
    }
}

/// SET_POSITION_TARGET_GLOBAL_INT with position + velocity (MP `setPositionTargetGlobalInt`).
pub fn send_pos_vel(conn: &Conn, t: &FollowerTarget) -> Result<()> {
    let tg = conn.require_target()?;
    conn.send(&MavMessage::SET_POSITION_TARGET_GLOBAL_INT(
        SET_POSITION_TARGET_GLOBAL_INT_DATA {
            lat_int: deg_to_e7(t.lat),
            lon_int: deg_to_e7(t.lon),
            alt: t.alt_rel as f32,
            vx: t.vel[0],
            vy: t.vel[1],
            vz: t.vel[2],
            type_mask: PositionTargetTypemask::from_bits_truncate(TYPEMASK_POS_VEL),
            target_system: tg.sysid,
            target_component: tg.compid,
            coordinate_frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            ..Default::default()
        },
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::GlobalPosition;
    use crate::testing::{FakeAutopilot, FakeConfig};

    const T: Duration = Duration::from_secs(10);

    #[test]
    fn offsets_and_rotation() {
        let o = formation_offsets(FormationShape::LineAbreast, 3, 10.0);
        assert_eq!(o[0].right_m, 10.0);
        assert_eq!(o[1].right_m, -10.0);
        assert_eq!(o[2].right_m, 20.0);
        assert_eq!(
            formation_offsets(FormationShape::Column, 2, 5.0)[1].forward_m,
            -10.0
        );
        let v = formation_offsets(FormationShape::Vee, 2, 5.0);
        assert!(v[0].forward_m < 0.0 && v[0].right_m > 0.0 && v[1].right_m < 0.0);
        let r = formation_offsets(FormationShape::Ring, 4, 10.0);
        assert!((r[1].right_m - 10.0).abs() < 1e-9 && r[1].forward_m.abs() < 1e-9);
        // leader heading east: "right" points south, "forward" east
        let (la, lo, alt) = formation_target(
            -35.0,
            149.0,
            20.0,
            90.0,
            FormationOffset {
                right_m: 100.0,
                forward_m: 0.0,
                up_m: 5.0,
            },
        );
        assert!(la < -35.0 && (lo - 149.0).abs() < 1e-7 && alt == 25.0);
        let (la, lo, _) = formation_target(
            -35.0,
            149.0,
            20.0,
            90.0,
            FormationOffset {
                forward_m: 100.0,
                ..Default::default()
            },
        );
        assert!((la + 35.0).abs() < 1e-7 && lo > 149.0);
        let (la, lo, _) = formation_target(-35.0, 149.0, 20.0, 0.0, FormationOffset::default());
        assert_eq!((la, lo), (-35.0, 149.0));
    }

    #[test]
    fn group_commands_and_leader_follower() {
        let (gcs, veh) = mp_mavlink::memory_pair();
        let veh: Arc<dyn MavTransport> = Arc::new(veh);
        let f1 = FakeAutopilot::spawn(
            veh.clone(),
            FakeConfig {
                sysid: 1,
                telemetry: false,
                ..Default::default()
            },
        );
        let f2 = FakeAutopilot::spawn(
            veh.clone(),
            FakeConfig {
                sysid: 2,
                telemetry: false,
                ..Default::default()
            },
        );
        let f3 = FakeAutopilot::spawn(
            veh,
            FakeConfig {
                sysid: 3,
                telemetry: false,
                ..Default::default()
            },
        );
        let targets = [
            Target {
                sysid: 1,
                compid: 1,
            },
            Target {
                sysid: 2,
                compid: 1,
            },
            Target {
                sysid: 3,
                compid: 1,
            },
        ];
        let swarm = Swarm::new(Arc::new(gcs), 255, 190, &targets);
        assert_eq!(swarm.sysids(), vec![1, 2, 3]);
        assert!(swarm.arm_all(false, T).iter().all(|(_, r)| r.is_ok()));
        assert!(f1.state().armed && f2.state().armed && f3.state().armed);
        assert!(swarm.set_mode_all(4, T).iter().all(|(_, r)| r.is_ok()));
        assert_eq!(f3.state().custom_mode, 4);
        assert!(swarm.takeoff_all(10.0, T).iter().all(|(_, r)| r.is_ok()));
        assert!(f2.state().commands.iter().any(|c| c.command == mavlink::dialects::ardupilotmega::MavCmd::MAV_CMD_NAV_TAKEOFF));
        assert!(swarm.disarm_all(false, T).iter().all(|(_, r)| r.is_ok()));
        assert!(!f1.state().armed);

        let mut leader = VehicleState::new(1, 1);
        assert!(swarm.follow_leader_step(&leader, &BTreeMap::new()).is_err());
        leader.position = Some(GlobalPosition {
            lat: -35.0,
            lon: 149.0,
            alt_rel: 30.0,
            vn: 2.0,
            ..Default::default()
        });
        let offs: BTreeMap<u8, FormationOffset> =
            formation_offsets(FormationShape::LineAbreast, 3, 15.0)
                .into_iter()
                .zip([1u8, 2, 3])
                .map(|(o, s)| (s, o))
                .collect();
        let sent = swarm.follow_leader_step(&leader, &offs).unwrap();
        assert_eq!(sent.len(), 2); // leader itself skipped
        let mut n = 0;
        while f2.state().last_global_target.is_none() && n < 100 {
            std::thread::sleep(Duration::from_millis(10));
            n += 1;
        }
        let t2 = f2.state().last_global_target.unwrap();
        assert_eq!(t2.vx, 2.0);
        assert_eq!(t2.alt, 30.0);
        assert_eq!(t2.type_mask.bits(), TYPEMASK_POS_VEL);
        assert!(f1.state().last_global_target.is_none());
        assert!(swarm.member(2).is_some() && swarm.member(9).is_none());
        let _ = Swarm::from_commands(Vec::new());
    }
}
