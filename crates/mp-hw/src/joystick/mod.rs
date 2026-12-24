//! Joystick / gamepad control: device layer behind [`JoystickBackend`] (gilrs implementation provided),
//! pure mapping logic in [`mapping`], and a [`JoystickWorker`] that sends RC_CHANNELS_OVERRIDE or
//! MANUAL_CONTROL at the configured rate plus button-action commands.

pub mod mapping;

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;
#[cfg(test)]
use std::time::Duration;
use std::time::Instant;

use mp_mavlink::{MavHeader, MavTransport};
use parking_lot::Mutex;

pub use mapping::{
    ButtonAction, ButtonMapping, ChannelMapping, InputSource, JoystickConfig, Mapper, NUM_CHANNELS,
    OutputMode, manual_control_msg, rc_override_msg, shape_axis, value_to_pwm,
};

#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum JoystickError {
    #[error("joystick backend unavailable: {0}")]
    Backend(String),
    #[error("joystick config: {0}")]
    Config(String),
    #[error("device not found")]
    NotFound,
}

/// Instantaneous device state: axes in -1..1, buttons pressed.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct JoystickInput {
    pub axes: Vec<f32>,
    pub buttons: Vec<bool>,
}

/// An attached device.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct JoystickInfo {
    pub id: usize,
    pub name: String,
    pub vendor_id: Option<u16>,
    pub product_id: Option<u16>,
}

/// Device layer. Implementations need not be `Send`: the worker constructs them on its own thread.
pub trait JoystickBackend {
    /// Process pending OS events and list connected devices.
    fn devices(&mut self) -> Vec<JoystickInfo>;
    /// Current state of device `id` (None if disconnected).
    fn read(&mut self, id: usize) -> Option<JoystickInput>;
}

/// Axis order used for indices in [`InputSource::Axis`] with the gilrs backend.
pub const GILRS_AXES: [gilrs::Axis; 8] = [
    gilrs::Axis::LeftStickX,
    gilrs::Axis::LeftStickY,
    gilrs::Axis::LeftZ,
    gilrs::Axis::RightStickX,
    gilrs::Axis::RightStickY,
    gilrs::Axis::RightZ,
    gilrs::Axis::DPadX,
    gilrs::Axis::DPadY,
];

/// Button order used for indices with the gilrs backend.
pub const GILRS_BUTTONS: [gilrs::Button; 19] = [
    gilrs::Button::South,
    gilrs::Button::East,
    gilrs::Button::North,
    gilrs::Button::West,
    gilrs::Button::C,
    gilrs::Button::Z,
    gilrs::Button::LeftTrigger,
    gilrs::Button::LeftTrigger2,
    gilrs::Button::RightTrigger,
    gilrs::Button::RightTrigger2,
    gilrs::Button::Select,
    gilrs::Button::Start,
    gilrs::Button::Mode,
    gilrs::Button::LeftThumb,
    gilrs::Button::RightThumb,
    gilrs::Button::DPadUp,
    gilrs::Button::DPadDown,
    gilrs::Button::DPadLeft,
    gilrs::Button::DPadRight,
];

/// Human-readable names for the gilrs axis indices (for the setup screen).
pub fn axis_name(index: usize) -> Option<String> {
    GILRS_AXES.get(index).map(|a| format!("{a:?}"))
}

/// Human-readable names for the gilrs button indices.
pub fn button_name(index: usize) -> Option<String> {
    GILRS_BUTTONS.get(index).map(|b| format!("{b:?}"))
}

/// gilrs-based backend (SDL mappings, works on Windows/macOS/Linux).
pub struct GilrsBackend {
    gilrs: gilrs::Gilrs,
}

impl GilrsBackend {
    /// Initialise gilrs; failure (e.g. no udev in a container) is an error, never a panic.
    pub fn new() -> Result<Self, JoystickError> {
        match std::panic::catch_unwind(gilrs::Gilrs::new) {
            Ok(Ok(g)) => Ok(Self { gilrs: g }),
            Ok(Err(gilrs::Error::NotImplemented(g))) => Ok(Self { gilrs: g }),
            Ok(Err(e)) => Err(JoystickError::Backend(e.to_string())),
            Err(_) => Err(JoystickError::Backend(
                "gilrs initialisation panicked".into(),
            )),
        }
    }

    fn pump(&mut self) {
        let mut n = 0;
        while self.gilrs.next_event().is_some() && n < 10_000 {
            n += 1;
        }
    }
}

impl JoystickBackend for GilrsBackend {
    fn devices(&mut self) -> Vec<JoystickInfo> {
        self.pump();
        self.gilrs
            .gamepads()
            .map(|(id, g)| JoystickInfo {
                id: usize::from(id),
                name: g.name().to_string(),
                vendor_id: g.vendor_id(),
                product_id: g.product_id(),
            })
            .collect()
    }

    fn read(&mut self, id: usize) -> Option<JoystickInput> {
        self.pump();
        let (_, g) = self
            .gilrs
            .gamepads()
            .find(|(gid, _)| usize::from(*gid) == id)?;
        Some(JoystickInput {
            axes: GILRS_AXES.iter().map(|a| g.value(*a)).collect(),
            buttons: GILRS_BUTTONS.iter().map(|b| g.is_pressed(*b)).collect(),
        })
    }
}

/// Pick a device: the configured name if connected, else the first one.
pub fn select_device(devices: &[JoystickInfo], preferred: Option<&str>) -> Option<usize> {
    preferred
        .and_then(|p| devices.iter().find(|d| d.name == p))
        .or_else(|| devices.first())
        .map(|d| d.id)
}

/// Live status published by the worker.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct JoystickStatus {
    pub device: Option<JoystickInfo>,
    pub channels: [u16; NUM_CHANNELS],
    pub input: JoystickInput,
    pub messages_sent: u64,
    pub last_error: Option<String>,
}

/// Background joystick → MAVLink sender.
pub struct JoystickWorker {
    status: Arc<Mutex<JoystickStatus>>,
    config: Arc<Mutex<JoystickConfig>>,
    stop: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
}

impl JoystickWorker {
    /// `make_backend` runs on the worker thread (gilrs is not `Send` on every platform). If it fails the
    /// error lands in `status().last_error` and the worker exits.
    pub fn spawn<B, F>(
        make_backend: F,
        config: JoystickConfig,
        transport: Arc<dyn MavTransport>,
        header: MavHeader,
    ) -> JoystickWorker
    where
        B: JoystickBackend,
        F: FnOnce() -> Result<B, JoystickError> + Send + 'static,
    {
        let status = Arc::new(Mutex::new(JoystickStatus::default()));
        let config = Arc::new(Mutex::new(config));
        let stop = Arc::new(AtomicBool::new(false));
        let (st, cf, sp) = (status.clone(), config.clone(), stop.clone());
        let handle = std::thread::Builder::new()
            .name("mp-hw-joystick".into())
            .spawn(move || {
                let mut backend = match make_backend() {
                    Ok(b) => b,
                    Err(e) => {
                        st.lock().last_error = Some(e.to_string());
                        return;
                    }
                };
                let mut mapper = Mapper::new();
                while !sp.load(Ordering::Relaxed) {
                    let start = Instant::now();
                    let cfg = cf.lock().clone();
                    let devs = backend.devices();
                    let dev = select_device(&devs, cfg.device_name.as_deref())
                        .and_then(|id| devs.iter().find(|d| d.id == id).cloned());
                    let input = dev.as_ref().and_then(|d| backend.read(d.id));
                    match (dev, input) {
                        (Some(d), Some(input)) => {
                            let ch = mapper.channels(&cfg, &input);
                            let acts = mapper.button_actions(&cfg, &input);
                            let msg = match cfg.output {
                                OutputMode::RcOverride => {
                                    rc_override_msg(cfg.target_system, cfg.target_component, &ch)
                                }
                                OutputMode::ManualControl => manual_control_msg(&cfg, &ch, &input),
                            };
                            let mut sent = 0;
                            let mut err = None;
                            for m in
                                std::iter::once(Some(msg))
                                    .chain(acts.iter().map(|a| {
                                        a.to_message(cfg.target_system, cfg.target_component)
                                    }))
                                    .flatten()
                            {
                                match transport.send(header, &m) {
                                    Ok(()) => sent += 1,
                                    Err(e) => err = Some(e.to_string()),
                                }
                            }
                            let mut s = st.lock();
                            s.device = Some(d);
                            s.channels = ch;
                            s.input = input;
                            s.messages_sent += sent;
                            s.last_error = err;
                        }
                        _ => {
                            let mut s = st.lock();
                            s.device = None;
                            s.last_error = Some(JoystickError::NotFound.to_string());
                        }
                    }
                    let period = cfg.period();
                    let el = start.elapsed();
                    if el < period {
                        std::thread::sleep(period - el);
                    }
                }
            })
            .ok();
        JoystickWorker {
            status,
            config,
            stop,
            handle,
        }
    }

    pub fn status(&self) -> JoystickStatus {
        self.status.lock().clone()
    }

    /// Replace the mapping while running.
    pub fn set_config(&self, cfg: JoystickConfig) {
        *self.config.lock() = cfg;
    }

    pub fn is_running(&self) -> bool {
        self.handle.as_ref().is_some_and(|h| !h.is_finished())
    }

    pub fn stop(mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

impl Drop for JoystickWorker {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::dialects::ardupilotmega::{MavCmd, MavMessage};

    struct FakePad {
        input: Arc<Mutex<JoystickInput>>,
        connected: bool,
    }
    impl JoystickBackend for FakePad {
        fn devices(&mut self) -> Vec<JoystickInfo> {
            if self.connected {
                vec![JoystickInfo {
                    id: 7,
                    name: "Fake Pad".into(),
                    vendor_id: Some(1),
                    product_id: Some(2),
                }]
            } else {
                vec![]
            }
        }
        fn read(&mut self, id: usize) -> Option<JoystickInput> {
            (id == 7).then(|| self.input.lock().clone())
        }
    }

    #[test]
    fn names_and_selection() {
        assert_eq!(axis_name(0).as_deref(), Some("LeftStickX"));
        assert_eq!(button_name(0).as_deref(), Some("South"));
        assert!(axis_name(99).is_none() && button_name(99).is_none());
        let d = vec![
            JoystickInfo {
                id: 1,
                name: "A".into(),
                vendor_id: None,
                product_id: None,
            },
            JoystickInfo {
                id: 2,
                name: "B".into(),
                vendor_id: None,
                product_id: None,
            },
        ];
        assert_eq!(select_device(&d, Some("B")), Some(2));
        assert_eq!(select_device(&d, Some("Z")), Some(1));
        assert_eq!(select_device(&[], None), None);
    }

    #[test]
    fn gilrs_init_never_panics() {
        // On CI without input subsystems this may be an error; either way it must not panic.
        match GilrsBackend::new() {
            Ok(mut b) => {
                let devs = b.devices();
                for d in devs {
                    let _ = b.read(d.id);
                }
                assert!(b.read(usize::MAX).is_none());
            }
            Err(e) => assert!(matches!(e, JoystickError::Backend(_))),
        }
    }

    #[test]
    fn worker_sends_overrides_and_actions() {
        let (gcs, veh) = mp_mavlink::memory_pair();
        let rx = veh.subscribe();
        let input = Arc::new(Mutex::new(JoystickInput {
            axes: vec![0.0, 1.0, 0.0, 1.0, 0.0],
            buttons: vec![false],
        }));
        let i2 = input.clone();
        let mut cfg = JoystickConfig {
            rate_hz: 100.0,
            ..Default::default()
        };
        cfg.buttons.push(ButtonMapping {
            button: 0,
            action: ButtonAction::Arm,
        });
        let w = JoystickWorker::spawn(
            move || {
                Ok(FakePad {
                    input: i2,
                    connected: true,
                })
            },
            cfg.clone(),
            Arc::new(gcs),
            crate::GCS_HEADER,
        );
        let f = rx.recv_timeout(Duration::from_secs(2)).unwrap();
        match f.msg {
            MavMessage::RC_CHANNELS_OVERRIDE(d) => {
                assert_eq!(d.chan1_raw, 1900);
                assert_eq!(d.chan3_raw, 1900);
            }
            other => panic!("{other:?}"),
        }
        input.lock().buttons = vec![true];
        let deadline = Instant::now() + Duration::from_secs(2);
        let mut armed = false;
        while Instant::now() < deadline && !armed {
            if let Ok(f) = rx.recv_timeout(Duration::from_millis(100)) {
                if let MavMessage::COMMAND_LONG(c) = f.msg {
                    armed = c.command == MavCmd::MAV_CMD_COMPONENT_ARM_DISARM && c.param1 == 1.0;
                }
            }
        }
        assert!(armed);
        w.set_config(JoystickConfig {
            output: OutputMode::ManualControl,
            ..cfg
        });
        let deadline = Instant::now() + Duration::from_secs(2);
        let mut manual = false;
        while Instant::now() < deadline && !manual {
            if let Ok(f) = rx.recv_timeout(Duration::from_millis(100)) {
                manual = matches!(f.msg, MavMessage::MANUAL_CONTROL(_));
            }
        }
        assert!(manual);
        let s = w.status();
        assert_eq!(s.device.map(|d| d.name), Some("Fake Pad".to_string()));
        assert!(s.messages_sent > 0);
        assert!(w.is_running());
        w.stop();
    }

    #[test]
    fn worker_reports_missing_device_and_backend_errors() {
        let (gcs, _veh) = mp_mavlink::memory_pair();
        let t: Arc<dyn MavTransport> = Arc::new(gcs);
        let input = Arc::new(Mutex::new(JoystickInput::default()));
        let w = JoystickWorker::spawn(
            move || {
                Ok(FakePad {
                    input,
                    connected: false,
                })
            },
            JoystickConfig::default(),
            t.clone(),
            crate::GCS_HEADER,
        );
        std::thread::sleep(Duration::from_millis(100));
        assert_eq!(
            w.status().last_error,
            Some(JoystickError::NotFound.to_string())
        );
        w.stop();
        let w = JoystickWorker::spawn(
            || Err::<FakePad, _>(JoystickError::Backend("no udev".into())),
            JoystickConfig::default(),
            t,
            crate::GCS_HEADER,
        );
        for _ in 0..100 {
            if !w.is_running() {
                break;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(w.status().last_error.unwrap().contains("no udev"));
        w.stop();
    }
}
