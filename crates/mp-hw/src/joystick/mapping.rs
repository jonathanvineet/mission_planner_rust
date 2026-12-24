//! Pure joystick → RC mapping: axes to channels 1..18 with deadzone/expo/reverse/trim, button actions, and
//! RC_CHANNELS_OVERRIDE / MANUAL_CONTROL generation. Persisted as JSON.

use std::path::Path;

use mavlink::dialects::ardupilotmega::{
    COMMAND_LONG_DATA, MANUAL_CONTROL_DATA, MavCmd, MavMessage, RC_CHANNELS_OVERRIDE_DATA,
};
use mp_mavlink::MavMsg;
use serde::{Deserialize, Serialize};

use super::{JoystickError, JoystickInput};

pub const NUM_CHANNELS: usize = 18;

/// What drives a channel.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
#[serde(tag = "type")]
pub enum InputSource {
    /// Channel not overridden (0 is sent → released).
    #[default]
    None,
    /// Analog axis by index (-1..1).
    Axis { index: usize },
    /// Button: high PWM while pressed, low otherwise.
    Button { index: usize },
    /// Two buttons step the channel up/down (state kept by [`Mapper`]).
    ButtonStep {
        up: usize,
        down: usize,
        step_pwm: u16,
    },
    /// Fixed PWM.
    Fixed { pwm: u16 },
}

/// Per-channel configuration.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ChannelMapping {
    pub source: InputSource,
    pub reverse: bool,
    /// 0..1 fraction of travel ignored around centre.
    pub deadzone: f32,
    /// -1..1: positive softens the centre (`(1-e)x + e x³`), negative sharpens it.
    pub expo: f32,
    /// PWM offset added after scaling.
    pub trim: i16,
    pub min_pwm: u16,
    pub max_pwm: u16,
    /// Map the axis 0..1 instead of -1..1 (throttle on a self-centring stick).
    pub half_range: bool,
}

impl Default for ChannelMapping {
    fn default() -> Self {
        Self {
            source: InputSource::None,
            reverse: false,
            deadzone: 0.05,
            expo: 0.0,
            trim: 0,
            min_pwm: 1100,
            max_pwm: 1900,
            half_range: false,
        }
    }
}

/// Actions bound to buttons (fired on press).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(tag = "type")]
pub enum ButtonAction {
    #[default]
    None,
    Arm,
    Disarm,
    /// ArduPilot custom mode number for the connected vehicle type.
    ChangeMode {
        custom_mode: u32,
    },
    SetServo {
        servo: u8,
        pwm: u16,
    },
    SetRelay {
        relay: u8,
        on: bool,
    },
    /// Trigger the camera shutter (MAV_CMD_DO_DIGICAM_CONTROL).
    Digicam,
    /// Arbitrary COMMAND_LONG.
    Command {
        command: MavCmd,
        params: [f32; 7],
    },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ButtonMapping {
    pub button: usize,
    pub action: ButtonAction,
}

/// Which message carries stick input.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum OutputMode {
    #[default]
    RcOverride,
    ManualControl,
}

/// Full persisted joystick configuration.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JoystickConfig {
    /// Device name to auto-select.
    pub device_name: Option<String>,
    pub channels: Vec<ChannelMapping>,
    pub buttons: Vec<ButtonMapping>,
    /// Message rate (Hz).
    pub rate_hz: f32,
    pub output: OutputMode,
    pub target_system: u8,
    pub target_component: u8,
}

impl Default for JoystickConfig {
    fn default() -> Self {
        // Mode 2: roll = right X, pitch = right Y (reversed), throttle = left Y (reversed), yaw = left X.
        let axis = |index, reverse| ChannelMapping {
            source: InputSource::Axis { index },
            reverse,
            ..Default::default()
        };
        let mut channels = vec![ChannelMapping::default(); NUM_CHANNELS];
        channels[0] = axis(3, false);
        channels[1] = axis(4, true);
        channels[2] = ChannelMapping {
            deadzone: 0.0,
            ..axis(1, false)
        };
        channels[3] = axis(0, false);
        Self {
            device_name: None,
            channels,
            buttons: Vec::new(),
            rate_hz: 25.0,
            output: OutputMode::RcOverride,
            target_system: 1,
            target_component: 1,
        }
    }
}

impl JoystickConfig {
    pub fn to_json(&self) -> Result<String, JoystickError> {
        serde_json::to_string_pretty(self).map_err(|e| JoystickError::Config(e.to_string()))
    }

    /// Parse and sanitise (channel list padded/truncated to 18, rate clamped to 1..100 Hz).
    pub fn from_json(s: &str) -> Result<Self, JoystickError> {
        let mut c: JoystickConfig =
            serde_json::from_str(s).map_err(|e| JoystickError::Config(e.to_string()))?;
        c.channels.resize(NUM_CHANNELS, ChannelMapping::default());
        c.rate_hz = if c.rate_hz.is_finite() {
            c.rate_hz.clamp(1.0, 100.0)
        } else {
            25.0
        };
        Ok(c)
    }

    pub fn save(&self, path: &Path) -> Result<(), JoystickError> {
        std::fs::write(path, self.to_json()?).map_err(|e| JoystickError::Config(e.to_string()))
    }

    pub fn load(path: &Path) -> Result<Self, JoystickError> {
        let s = std::fs::read_to_string(path).map_err(|e| JoystickError::Config(e.to_string()))?;
        Self::from_json(&s)
    }

    pub fn period(&self) -> std::time::Duration {
        std::time::Duration::from_secs_f32(1.0 / self.rate_hz.clamp(1.0, 100.0))
    }
}

/// Deadzone (rescaled so output still reaches ±1) followed by expo. Input clamped to -1..1; NaN → 0.
pub fn shape_axis(x: f32, deadzone: f32, expo: f32) -> f32 {
    if !x.is_finite() {
        return 0.0;
    }
    let x = x.clamp(-1.0, 1.0);
    let dz = if deadzone.is_finite() {
        deadzone.clamp(0.0, 0.99)
    } else {
        0.0
    };
    let a = x.abs();
    if a <= dz {
        return 0.0;
    }
    let y = (a - dz) / (1.0 - dz);
    let e = if expo.is_finite() {
        expo.clamp(-1.0, 1.0)
    } else {
        0.0
    };
    let shaped = if e >= 0.0 {
        (1.0 - e) * y + e * y * y * y
    } else {
        let e = -e;
        (1.0 - e) * y + e * y.cbrt()
    };
    shaped.copysign(x)
}

/// Map a -1..1 value onto a channel's PWM range (centre = midpoint) plus trim, clamped to 800..2200.
pub fn value_to_pwm(v: f32, m: &ChannelMapping) -> u16 {
    let v = if m.reverse { -v } else { v };
    let (lo, hi) = (
        f32::from(m.min_pwm.min(m.max_pwm)),
        f32::from(m.max_pwm.max(m.min_pwm)),
    );
    let pwm = if m.half_range {
        lo + (v.clamp(0.0, 1.0)) * (hi - lo)
    } else {
        (lo + hi) / 2.0 + v.clamp(-1.0, 1.0) * (hi - lo) / 2.0
    };
    (pwm + f32::from(m.trim)).round().clamp(800.0, 2200.0) as u16
}

/// Stateful mapper (button edges, step channels).
#[derive(Debug, Clone, Default)]
pub struct Mapper {
    prev_buttons: Vec<bool>,
    step_state: Vec<Option<u16>>,
}

impl Mapper {
    pub fn new() -> Self {
        Self::default()
    }

    /// Compute 18 channel values (0 = not overridden).
    pub fn channels(&mut self, cfg: &JoystickConfig, input: &JoystickInput) -> [u16; NUM_CHANNELS] {
        self.step_state.resize(NUM_CHANNELS, None);
        let pressed = |i: usize| input.buttons.get(i).copied().unwrap_or(false);
        let was = |i: usize, prev: &Vec<bool>| prev.get(i).copied().unwrap_or(false);
        let mut out = [0u16; NUM_CHANNELS];
        for (ch, m) in cfg.channels.iter().take(NUM_CHANNELS).enumerate() {
            out[ch] = match m.source {
                InputSource::None => 0,
                InputSource::Axis { index } => {
                    let raw = input.axes.get(index).copied().unwrap_or(0.0);
                    let v = if m.half_range {
                        (raw.clamp(-1.0, 1.0) + 1.0) / 2.0
                    } else {
                        shape_axis(raw, m.deadzone, m.expo)
                    };
                    value_to_pwm(v, m)
                }
                InputSource::Button { index } => value_to_pwm(
                    if pressed(index) { 1.0 } else { -1.0 },
                    &ChannelMapping {
                        half_range: false,
                        ..*m
                    },
                ),
                InputSource::Fixed { pwm } => pwm,
                InputSource::ButtonStep { up, down, step_pwm } => {
                    let centre = ((u32::from(m.min_pwm) + u32::from(m.max_pwm)) / 2) as u16;
                    let mut cur = self.step_state.get(ch).copied().flatten().unwrap_or(centre);
                    if pressed(up) && !was(up, &self.prev_buttons) {
                        cur = cur.saturating_add(step_pwm).min(m.max_pwm.max(m.min_pwm));
                    }
                    if pressed(down) && !was(down, &self.prev_buttons) {
                        cur = cur.saturating_sub(step_pwm).max(m.min_pwm.min(m.max_pwm));
                    }
                    if let Some(s) = self.step_state.get_mut(ch) {
                        *s = Some(cur);
                    }
                    cur
                }
            };
        }
        out
    }

    /// Actions for buttons that went down since the previous call. Also updates the edge state, so call it
    /// after [`channels`](Self::channels) each cycle.
    pub fn button_actions(
        &mut self,
        cfg: &JoystickConfig,
        input: &JoystickInput,
    ) -> Vec<ButtonAction> {
        let mut acts = Vec::new();
        for b in &cfg.buttons {
            let now = input.buttons.get(b.button).copied().unwrap_or(false);
            let before = self.prev_buttons.get(b.button).copied().unwrap_or(false);
            if now && !before && b.action != ButtonAction::None {
                acts.push(b.action.clone());
            }
        }
        self.prev_buttons = input.buttons.clone();
        acts
    }
}

/// RC_CHANNELS_OVERRIDE carrying 18 channels.
pub fn rc_override_msg(
    target_system: u8,
    target_component: u8,
    ch: &[u16; NUM_CHANNELS],
) -> MavMsg {
    MavMessage::RC_CHANNELS_OVERRIDE(RC_CHANNELS_OVERRIDE_DATA {
        chan1_raw: ch[0],
        chan2_raw: ch[1],
        chan3_raw: ch[2],
        chan4_raw: ch[3],
        chan5_raw: ch[4],
        chan6_raw: ch[5],
        chan7_raw: ch[6],
        chan8_raw: ch[7],
        target_system,
        target_component,
        chan9_raw: ch[8],
        chan10_raw: ch[9],
        chan11_raw: ch[10],
        chan12_raw: ch[11],
        chan13_raw: ch[12],
        chan14_raw: ch[13],
        chan15_raw: ch[14],
        chan16_raw: ch[15],
        chan17_raw: ch[16],
        chan18_raw: ch[17],
    })
}

fn pwm_to_norm(pwm: u16, m: &ChannelMapping) -> f32 {
    let (lo, hi) = (
        f32::from(m.min_pwm.min(m.max_pwm)),
        f32::from(m.max_pwm.max(m.min_pwm)),
    );
    if pwm == 0 || hi - lo < 1.0 {
        return 0.0;
    }
    ((f32::from(pwm) - (lo + hi) / 2.0) / ((hi - lo) / 2.0)).clamp(-1.0, 1.0)
}

/// MANUAL_CONTROL from channels 1-4 (roll → y, pitch → x, throttle → z 0..1000, yaw → r) and the first 16
/// buttons. Pitch is negated so stick forward (low PWM on a reversed channel 2) gives +x.
pub fn manual_control_msg(
    cfg: &JoystickConfig,
    ch: &[u16; NUM_CHANNELS],
    input: &JoystickInput,
) -> MavMsg {
    let m = |i: usize| cfg.channels.get(i).copied().unwrap_or_default();
    let s = |v: f32| (v * 1000.0).round() as i16;
    let mut buttons = 0u16;
    let mut buttons2 = 0u16;
    for (i, b) in input.buttons.iter().enumerate().take(32) {
        if *b {
            if i < 16 {
                buttons |= 1 << i;
            } else {
                buttons2 |= 1 << (i - 16);
            }
        }
    }
    MavMessage::MANUAL_CONTROL(MANUAL_CONTROL_DATA {
        x: s(-pwm_to_norm(ch[1], &m(1))),
        y: s(pwm_to_norm(ch[0], &m(0))),
        z: s((pwm_to_norm(ch[2], &m(2)) + 1.0) / 2.0),
        r: s(pwm_to_norm(ch[3], &m(3))),
        buttons,
        target: cfg.target_system,
        buttons2,
        ..Default::default()
    })
}

impl ButtonAction {
    /// The MAVLink message implementing this action, if any.
    pub fn to_message(&self, target_system: u8, target_component: u8) -> Option<MavMsg> {
        let cmd = |command: MavCmd, p: [f32; 7]| {
            MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
                param1: p[0],
                param2: p[1],
                param3: p[2],
                param4: p[3],
                param5: p[4],
                param6: p[5],
                param7: p[6],
                command,
                target_system,
                target_component,
                confirmation: 0,
            })
        };
        Some(match self {
            ButtonAction::None => return None,
            ButtonAction::Arm => cmd(
                MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            ),
            ButtonAction::Disarm => cmd(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, [0.0; 7]),
            ButtonAction::ChangeMode { custom_mode } => cmd(
                MavCmd::MAV_CMD_DO_SET_MODE,
                [1.0, *custom_mode as f32, 0.0, 0.0, 0.0, 0.0, 0.0],
            ),
            ButtonAction::SetServo { servo, pwm } => cmd(
                MavCmd::MAV_CMD_DO_SET_SERVO,
                [f32::from(*servo), f32::from(*pwm), 0.0, 0.0, 0.0, 0.0, 0.0],
            ),
            ButtonAction::SetRelay { relay, on } => cmd(
                MavCmd::MAV_CMD_DO_SET_RELAY,
                [
                    f32::from(*relay),
                    if *on { 1.0 } else { 0.0 },
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                ],
            ),
            ButtonAction::Digicam => cmd(
                MavCmd::MAV_CMD_DO_DIGICAM_CONTROL,
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            ),
            ButtonAction::Command { command, params } => cmd(*command, *params),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn input(axes: Vec<f32>, buttons: Vec<bool>) -> JoystickInput {
        JoystickInput { axes, buttons }
    }

    #[test]
    fn axis_shaping() {
        assert_eq!(shape_axis(0.03, 0.05, 0.0), 0.0);
        assert_eq!(shape_axis(1.0, 0.05, 0.0), 1.0);
        assert_eq!(shape_axis(-1.0, 0.05, 0.5), -1.0);
        assert!((shape_axis(0.5, 0.0, 0.0) - 0.5).abs() < 1e-6);
        assert!(shape_axis(0.5, 0.0, 0.8) < 0.5); // softer centre
        assert!(shape_axis(0.5, 0.0, -0.8) > 0.5); // sharper centre
        assert_eq!(shape_axis(f32::NAN, 0.0, 0.0), 0.0);
        assert_eq!(shape_axis(5.0, f32::NAN, f32::NAN), 1.0);
    }

    #[test]
    fn pwm_mapping() {
        let m = ChannelMapping::default();
        assert_eq!(value_to_pwm(0.0, &m), 1500);
        assert_eq!(value_to_pwm(1.0, &m), 1900);
        assert_eq!(
            value_to_pwm(-1.0, &ChannelMapping { reverse: true, ..m }),
            1900
        );
        assert_eq!(value_to_pwm(0.0, &ChannelMapping { trim: 25, ..m }), 1525);
        assert_eq!(
            value_to_pwm(
                0.5,
                &ChannelMapping {
                    half_range: true,
                    ..m
                }
            ),
            1500
        );
        assert_eq!(value_to_pwm(1.0, &ChannelMapping { trim: 1000, ..m }), 2200);
    }

    #[test]
    fn mapper_channels_and_buttons() {
        let mut cfg = JoystickConfig::default();
        cfg.channels[4] = ChannelMapping {
            source: InputSource::Button { index: 0 },
            ..Default::default()
        };
        cfg.channels[5] = ChannelMapping {
            source: InputSource::Fixed { pwm: 1234 },
            ..Default::default()
        };
        cfg.channels[6] = ChannelMapping {
            source: InputSource::ButtonStep {
                up: 1,
                down: 2,
                step_pwm: 100,
            },
            ..Default::default()
        };
        cfg.channels[7] = ChannelMapping {
            source: InputSource::Axis { index: 2 },
            half_range: true,
            ..Default::default()
        };
        cfg.buttons = vec![
            ButtonMapping {
                button: 0,
                action: ButtonAction::Arm,
            },
            ButtonMapping {
                button: 3,
                action: ButtonAction::None,
            },
        ];
        let mut m = Mapper::new();
        let i = input(
            vec![0.0, -1.0, -1.0, 1.0, 1.0],
            vec![true, true, false, true],
        );
        let ch = m.channels(&cfg, &i);
        assert_eq!(ch[0], 1900); // roll right
        assert_eq!(ch[1], 1100); // pitch reversed
        assert_eq!(ch[2], 1100); // throttle low
        assert_eq!(ch[3], 1500);
        assert_eq!(ch[4], 1900);
        assert_eq!(ch[5], 1234);
        assert_eq!(ch[6], 1600);
        assert_eq!(ch[7], 1100);
        assert_eq!(ch[8], 0);
        assert_eq!(m.button_actions(&cfg, &i), vec![ButtonAction::Arm]);
        // held buttons do not repeat; step needs a new press
        assert_eq!(m.channels(&cfg, &i)[6], 1600);
        assert!(m.button_actions(&cfg, &i).is_empty());
        let down = input(vec![], vec![false, false, true]);
        assert_eq!(m.channels(&cfg, &down)[6], 1500);
        m.button_actions(&cfg, &down);
        // missing axes/buttons are treated as centred/released
        assert_eq!(m.channels(&cfg, &input(vec![], vec![]))[0], 1500);
    }

    #[test]
    fn messages() {
        let cfg = JoystickConfig::default();
        let mut ch = [0u16; NUM_CHANNELS];
        ch[0] = 1900;
        ch[1] = 1100;
        ch[2] = 1500;
        ch[3] = 1500;
        ch[17] = 1700;
        match rc_override_msg(1, 1, &ch) {
            MavMessage::RC_CHANNELS_OVERRIDE(d) => {
                assert_eq!(d.chan1_raw, 1900);
                assert_eq!(d.chan18_raw, 1700);
                assert_eq!(d.target_system, 1);
            }
            _ => unreachable!(),
        }
        let mut b = vec![false; 20];
        b[0] = true;
        b[17] = true;
        match manual_control_msg(&cfg, &ch, &input(vec![], b)) {
            MavMessage::MANUAL_CONTROL(d) => {
                assert_eq!(d.y, 1000);
                assert_eq!(d.x, 1000);
                assert_eq!(d.z, 500);
                assert_eq!(d.r, 0);
                assert_eq!(d.buttons, 1);
                assert_eq!(d.buttons2, 2);
            }
            _ => unreachable!(),
        }
        assert_eq!(pwm_to_norm(0, &ChannelMapping::default()), 0.0);
    }

    #[test]
    fn actions_to_messages() {
        let get = |a: ButtonAction| match a.to_message(1, 1) {
            Some(MavMessage::COMMAND_LONG(c)) => (c.command, c.param1, c.param2),
            other => panic!("{other:?}"),
        };
        assert_eq!(
            get(ButtonAction::Arm),
            (MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0)
        );
        assert_eq!(get(ButtonAction::Disarm).1, 0.0);
        assert_eq!(
            get(ButtonAction::ChangeMode { custom_mode: 5 }),
            (MavCmd::MAV_CMD_DO_SET_MODE, 1.0, 5.0)
        );
        assert_eq!(
            get(ButtonAction::SetServo {
                servo: 9,
                pwm: 1800
            }),
            (MavCmd::MAV_CMD_DO_SET_SERVO, 9.0, 1800.0)
        );
        assert_eq!(
            get(ButtonAction::SetRelay { relay: 0, on: true }),
            (MavCmd::MAV_CMD_DO_SET_RELAY, 0.0, 1.0)
        );
        assert_eq!(
            get(ButtonAction::Digicam).0,
            MavCmd::MAV_CMD_DO_DIGICAM_CONTROL
        );
        assert_eq!(
            get(ButtonAction::Command {
                command: MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH,
                params: [0.0; 7]
            })
            .0,
            MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH
        );
        assert!(ButtonAction::None.to_message(1, 1).is_none());
    }

    #[test]
    fn json_persistence() {
        let mut cfg = JoystickConfig {
            device_name: Some("Xbox".into()),
            ..Default::default()
        };
        cfg.buttons.push(ButtonMapping {
            button: 2,
            action: ButtonAction::Command {
                command: MavCmd::MAV_CMD_NAV_LAND,
                params: [0.0; 7],
            },
        });
        let j = cfg.to_json().unwrap();
        assert_eq!(JoystickConfig::from_json(&j).unwrap(), cfg);
        let short = r#"{"device_name":null,"channels":[],"buttons":[],"rate_hz":1000,"output":"ManualControl","target_system":1,"target_component":1}"#;
        let c = JoystickConfig::from_json(short).unwrap();
        assert_eq!(c.channels.len(), NUM_CHANNELS);
        assert_eq!(c.rate_hz, 100.0);
        assert_eq!(c.period(), std::time::Duration::from_millis(10));
        assert!(JoystickConfig::from_json("{").is_err());
        let dir = std::env::temp_dir().join(format!("mp-hw-joy-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join("joy.json");
        cfg.save(&p).unwrap();
        assert_eq!(JoystickConfig::load(&p).unwrap(), cfg);
        assert!(JoystickConfig::load(&dir.join("missing.json")).is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
