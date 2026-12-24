//! Mission / fence / rally item storage (plain structs mirroring MISSION_ITEM_INT).

use mavlink::dialects::ardupilotmega::{
    MISSION_ITEM_DATA, MISSION_ITEM_INT_DATA, MavCmd, MavFrame, MavMissionType,
};

use crate::geo::{Lla, deg_to_e7, e7_to_deg};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MissionItem {
    pub seq: u16,
    pub frame: MavFrame,
    pub command: MavCmd,
    pub current: u8,
    pub autocontinue: u8,
    pub param1: f32,
    pub param2: f32,
    pub param3: f32,
    pub param4: f32,
    /// Latitude 1e7 (or local x).
    pub x: i32,
    /// Longitude 1e7 (or local y).
    pub y: i32,
    pub z: f32,
    pub mission_type: MavMissionType,
}

impl Default for MissionItem {
    fn default() -> Self {
        Self {
            seq: 0,
            frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
            command: MavCmd::MAV_CMD_NAV_WAYPOINT,
            current: 0,
            autocontinue: 1,
            param1: 0.0,
            param2: 0.0,
            param3: 0.0,
            param4: 0.0,
            x: 0,
            y: 0,
            z: 0.0,
            mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
        }
    }
}

impl MissionItem {
    /// Convenience constructor for a global relative-altitude item.
    pub fn nav(seq: u16, command: MavCmd, lat: f64, lon: f64, alt: f32) -> Self {
        Self {
            seq,
            command,
            x: deg_to_e7(lat),
            y: deg_to_e7(lon),
            z: alt,
            ..Default::default()
        }
    }

    pub fn from_int(d: &MISSION_ITEM_INT_DATA) -> Self {
        Self {
            seq: d.seq,
            frame: d.frame,
            command: d.command,
            current: d.current,
            autocontinue: d.autocontinue,
            param1: d.param1,
            param2: d.param2,
            param3: d.param3,
            param4: d.param4,
            x: d.x,
            y: d.y,
            z: d.z,
            mission_type: d.mission_type,
        }
    }

    /// From the deprecated float MISSION_ITEM (lat/lon in degrees for global frames).
    pub fn from_float(d: &MISSION_ITEM_DATA) -> Self {
        let local = matches!(
            d.frame,
            MavFrame::MAV_FRAME_LOCAL_NED
                | MavFrame::MAV_FRAME_LOCAL_ENU
                | MavFrame::MAV_FRAME_MISSION
        );
        let conv = |v: f32| {
            if local {
                v.round() as i32
            } else {
                deg_to_e7(f64::from(v))
            }
        };
        Self {
            seq: d.seq,
            frame: d.frame,
            command: d.command,
            current: d.current,
            autocontinue: d.autocontinue,
            param1: d.param1,
            param2: d.param2,
            param3: d.param3,
            param4: d.param4,
            x: conv(d.x),
            y: conv(d.y),
            z: d.z,
            mission_type: d.mission_type,
        }
    }

    pub fn to_int(&self, target_system: u8, target_component: u8) -> MISSION_ITEM_INT_DATA {
        MISSION_ITEM_INT_DATA {
            param1: self.param1,
            param2: self.param2,
            param3: self.param3,
            param4: self.param4,
            x: self.x,
            y: self.y,
            z: self.z,
            seq: self.seq,
            command: self.command,
            target_system,
            target_component,
            frame: self.frame,
            current: self.current,
            autocontinue: self.autocontinue,
            mission_type: self.mission_type,
        }
    }

    pub fn to_float(&self, target_system: u8, target_component: u8) -> MISSION_ITEM_DATA {
        MISSION_ITEM_DATA {
            param1: self.param1,
            param2: self.param2,
            param3: self.param3,
            param4: self.param4,
            x: e7_to_deg(self.x) as f32,
            y: e7_to_deg(self.y) as f32,
            z: self.z,
            seq: self.seq,
            command: self.command,
            target_system,
            target_component,
            frame: self.frame,
            current: self.current,
            autocontinue: self.autocontinue,
            mission_type: self.mission_type,
        }
    }

    /// True if lat/lon are zero (ArduPilot: "use current position").
    pub fn has_no_location(&self) -> bool {
        self.x == 0 && self.y == 0
    }

    /// Absolute location for global frames; `home` gives the reference altitude for relative frames.
    pub fn location(&self, home: &Lla) -> Option<Lla> {
        let alt = f64::from(self.z);
        let (lat, lon) = (e7_to_deg(self.x), e7_to_deg(self.y));
        match self.frame {
            MavFrame::MAV_FRAME_GLOBAL | MavFrame::MAV_FRAME_GLOBAL_INT => {
                Some(Lla::new(lat, lon, alt))
            }
            MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT
            | MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
            | MavFrame::MAV_FRAME_GLOBAL_TERRAIN_ALT
            | MavFrame::MAV_FRAME_GLOBAL_TERRAIN_ALT_INT => {
                Some(Lla::new(lat, lon, home.alt + alt))
            }
            _ => None,
        }
    }
}

/// Mission, fence and rally lists.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MissionStore {
    pub mission: Vec<MissionItem>,
    pub fence: Vec<MissionItem>,
    pub rally: Vec<MissionItem>,
}

impl MissionStore {
    pub fn get(&self, t: MavMissionType) -> &[MissionItem] {
        match t {
            MavMissionType::MAV_MISSION_TYPE_FENCE => &self.fence,
            MavMissionType::MAV_MISSION_TYPE_RALLY => &self.rally,
            _ => &self.mission,
        }
    }
    /// Replace a list; items are renumbered in order.
    pub fn set(&mut self, t: MavMissionType, mut items: Vec<MissionItem>) {
        for (i, it) in items.iter_mut().enumerate() {
            it.seq = u16::try_from(i).unwrap_or(u16::MAX);
            it.mission_type = t;
        }
        match t {
            MavMissionType::MAV_MISSION_TYPE_FENCE => self.fence = items,
            MavMissionType::MAV_MISSION_TYPE_RALLY => self.rally = items,
            _ => self.mission = items,
        }
    }
    pub fn clear(&mut self, t: MavMissionType) {
        if t == MavMissionType::MAV_MISSION_TYPE_ALL {
            *self = Self::default();
        } else {
            self.set(t, Vec::new());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn conversions_roundtrip() {
        let it = MissionItem::nav(3, MavCmd::MAV_CMD_NAV_WAYPOINT, -35.1, 149.2, 20.0);
        let back = MissionItem::from_int(&it.to_int(1, 1));
        assert_eq!(back, it);
        let f = it.to_float(1, 1);
        assert!((f.x + 35.1).abs() < 1e-4);
        let back2 = MissionItem::from_float(&f);
        assert!((back2.x - it.x).abs() < 100);
        let mut local = f;
        local.frame = MavFrame::MAV_FRAME_LOCAL_NED;
        local.x = 12.4;
        assert_eq!(MissionItem::from_float(&local).x, 12);
        assert!(!it.has_no_location());
        assert!(MissionItem::default().has_no_location());
    }

    #[test]
    fn locations_by_frame() {
        let home = Lla::new(0.0, 0.0, 100.0);
        let mut it = MissionItem::nav(1, MavCmd::MAV_CMD_NAV_WAYPOINT, 1.0, 2.0, 20.0);
        assert_eq!(it.location(&home).unwrap().alt, 120.0);
        it.frame = MavFrame::MAV_FRAME_GLOBAL_INT;
        assert_eq!(it.location(&home).unwrap().alt, 20.0);
        it.frame = MavFrame::MAV_FRAME_LOCAL_NED;
        assert!(it.location(&home).is_none());
    }

    #[test]
    fn store() {
        let mut s = MissionStore::default();
        s.set(
            MavMissionType::MAV_MISSION_TYPE_FENCE,
            vec![MissionItem::default(), MissionItem::default()],
        );
        assert_eq!(s.get(MavMissionType::MAV_MISSION_TYPE_FENCE)[1].seq, 1);
        assert_eq!(
            s.get(MavMissionType::MAV_MISSION_TYPE_FENCE)[1].mission_type,
            MavMissionType::MAV_MISSION_TYPE_FENCE
        );
        s.set(
            MavMissionType::MAV_MISSION_TYPE_RALLY,
            vec![MissionItem::default()],
        );
        s.set(
            MavMissionType::MAV_MISSION_TYPE_MISSION,
            vec![MissionItem::default()],
        );
        assert_eq!(s.get(MavMissionType::MAV_MISSION_TYPE_RALLY).len(), 1);
        s.clear(MavMissionType::MAV_MISSION_TYPE_FENCE);
        assert!(s.fence.is_empty());
        assert_eq!(s.mission.len(), 1);
        s.clear(MavMissionType::MAV_MISSION_TYPE_ALL);
        assert!(s.mission.is_empty() && s.rally.is_empty());
    }
}
