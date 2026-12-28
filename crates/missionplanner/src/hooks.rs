//! Adapter hooks for subsystems that live in other crates (mp-sim, mp-gnssdenied, mp-hw).
//!
//! The live backend owns the MAVLink link and the vehicle session; anything else plugs in through
//! [`BackendHook`]. A hook claims the [`Command`]s it understands, is ticked from the worker
//! thread (~100 Hz, never the UI thread) and writes its part of the [`BackendSnapshot`].
//!
//! Slots (see [`HookSet`]):
//! * **sim** — `Sim*` commands; may attach its own transport (an in-process SITL) as the vehicle link
//!   through [`HookContext::attach_transport`].
//! * **gnss** — GNSS-denied assistant: `SetSourceSet`, `ApplyFix`, `RerunChecklist`, `HandTest*`,
//!   `GuidedLocalTargets`, `Set*Policy`, alerts; fills `gnss`, `estimator`, `alerts`, `checklist`, `wizard`.
//! * **hw** — hardware peripherals: `InstallFirmware`, `Joystick*`, `Sik*`, `Can*`, `Tracker*`, scripts;
//!   fills `firmware`, `joystick`, `sik`, `dronecan`, `adsb`, `tracker`, `scripts`.
//!
//! Without a hook the backend still answers sensibly: built-in fallbacks for the basic GNSS
//! commands, and a warning toast for everything else.

use std::sync::Arc;

use mp_app::backend::{BackendEvent, BackendSnapshot, Command, ToastLevel};
use mp_core::{MavTransport, Vehicle};

/// What a hook can see and do during a call.
pub struct HookContext<'a> {
    /// Currently selected vehicle session (None while disconnected / before the first heartbeat).
    pub vehicle: Option<Arc<Vehicle>>,
    /// Every vehicle seen on the link (swarm, multi-vehicle tools).
    pub vehicles: Vec<Arc<Vehicle>>,
    /// The vehicle-side transport (the link manager), for raw MAVLink.
    pub transport: Option<Arc<dyn MavTransport>>,
    /// Seconds since the backend started.
    pub time_s: f64,
    pub(crate) events: &'a mut Vec<BackendEvent>,
    pub(crate) attach: &'a mut Option<(Arc<dyn MavTransport>, String)>,
    pub(crate) disconnect: &'a mut bool,
}

impl HookContext<'_> {
    /// Queue a GUI event.
    pub fn event(&mut self, e: BackendEvent) {
        self.events.push(e);
    }

    /// Queue a toast.
    pub fn toast(&mut self, level: ToastLevel, text: impl Into<String>) {
        self.events.push(BackendEvent::Toast {
            level,
            text: text.into(),
        });
    }

    /// Report the outcome of a command.
    pub fn result(&mut self, what: impl Into<String>, ok: bool, text: impl Into<String>) {
        self.events.push(BackendEvent::CommandResult {
            what: what.into(),
            ok,
            text: text.into(),
        });
    }

    /// Replace the current link with `transport` (e.g. a simulator's MAVLink endpoint).
    pub fn attach_transport(
        &mut self,
        transport: Arc<dyn MavTransport>,
        description: impl Into<String>,
    ) {
        *self.attach = Some((transport, description.into()));
    }

    /// Close the current link after this call.
    pub fn request_disconnect(&mut self) {
        *self.disconnect = true;
    }
}

/// A subsystem plugged into the live backend.
pub trait BackendHook: Send {
    /// Short name for logs.
    fn name(&self) -> &str;

    /// Sees every GUI command before dispatch (e.g. to remember the serial port in use).
    fn observe(&mut self, _cmd: &Command) {}

    /// Does this hook handle `cmd`? Called before [`BackendHook::handle`].
    fn handles(&self, cmd: &Command) -> bool;

    /// Execute a claimed command. Must not block for long (spawn work, poll it in `tick`).
    fn handle(&mut self, cmd: Command, ctx: &mut HookContext<'_>);

    /// Periodic work (~100 Hz).
    fn tick(&mut self, _ctx: &mut HookContext<'_>) {}

    /// Write this hook's fields into the snapshot being built (~15 Hz).
    fn fill_snapshot(&self, _snap: &mut BackendSnapshot) {}

    /// Called when a vehicle link is established or dropped.
    fn on_link_changed(&mut self, _connected: bool) {}

    /// The backend is shutting down (stop threads, close files).
    fn shutdown(&mut self) {}
}

/// Hook slots handed to [`LiveBackend`](crate::LiveBackend).
#[derive(Default)]
pub struct HookSet {
    pub sim: Option<Box<dyn BackendHook>>,
    pub gnss: Option<Box<dyn BackendHook>>,
    pub hw: Option<Box<dyn BackendHook>>,
    /// Further hooks, consulted after the named slots.
    pub extra: Vec<Box<dyn BackendHook>>,
}

impl HookSet {
    pub fn is_empty(&self) -> bool {
        self.sim.is_none() && self.gnss.is_none() && self.hw.is_none() && self.extra.is_empty()
    }

    /// All hooks in dispatch order.
    pub fn iter_mut(&mut self) -> impl Iterator<Item = &mut Box<dyn BackendHook>> {
        self.sim
            .iter_mut()
            .chain(self.gnss.iter_mut())
            .chain(self.hw.iter_mut())
            .chain(self.extra.iter_mut())
    }

    pub fn iter(&self) -> impl Iterator<Item = &Box<dyn BackendHook>> {
        self.sim
            .iter()
            .chain(self.gnss.iter())
            .chain(self.hw.iter())
            .chain(self.extra.iter())
    }
}

/// Which slot normally owns a command (used for the "not available" message).
pub fn owner_of(cmd: &Command) -> Option<&'static str> {
    use Command as C;
    Some(match cmd {
        C::SimStart(_) | C::SimStop | C::SimScenario(_) | C::SimInject(_) | C::SimSpeed(_) => {
            "simulator"
        }
        C::ApplyFix(_)
        | C::RerunChecklist
        | C::HandTestStart
        | C::HandTestNext
        | C::SetFallbackPolicy(_)
        | C::SetArmPolicy(_)
        | C::AcknowledgeAlert(_)
        | C::ClearAlerts => "GNSS-denied assistant",
        C::RosStart { .. } | C::RosStop => "ROS 2 bridge",
        C::InstallFirmware(_) => "firmware installer",
        C::JoystickRefresh
        | C::JoystickSelect(_)
        | C::JoystickEnable(_)
        | C::JoystickSetMapping(_) => "joystick",
        C::SikLoad | C::SikSave { .. } | C::SikResetDefaults | C::SikUploadFirmware(_) => {
            "SiK radio"
        }
        C::CanStartBus(_)
        | C::CanRefreshNodes
        | C::CanRestartNode(_)
        | C::CanReadNodeParams(_)
        | C::CanSetNodeParam { .. }
        | C::CanUpdateFirmware { .. } => "DroneCAN",
        C::TrackerConnect(_)
        | C::TrackerDisconnect
        | C::TrackerSetMode(_)
        | C::TrackerSetHomeHere
        | C::TrackerServoTest { .. }
        | C::TrackerSetParam { .. } => "antenna tracker",
        C::RefreshScripts | C::RunScript(_) | C::StopScript(_) => "scripting",
        C::FollowMeStart(_) | C::FollowMeStop => "Follow-Me tool",
        C::SwarmSetLeader(_)
        | C::SwarmSetFormation { .. }
        | C::SwarmFollow(_)
        | C::SwarmArmAll(_)
        | C::SwarmSetModeAll(_)
        | C::SwarmTakeoffAll(_) => "swarm tool",
        C::GeotagLoad { .. }
        | C::GeotagEstimateOffset
        | C::GeotagSetOffset(_)
        | C::GeotagSetMode(_)
        | C::GeotagExport(_) => "geotag tool",
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Echo {
        seen: usize,
    }
    impl BackendHook for Echo {
        fn name(&self) -> &str {
            "echo"
        }
        fn handles(&self, cmd: &Command) -> bool {
            matches!(cmd, Command::SimStop)
        }
        fn handle(&mut self, _cmd: Command, ctx: &mut HookContext<'_>) {
            self.seen += 1;
            ctx.toast(ToastLevel::Info, "stopped");
            ctx.result("sim", true, "ok");
            ctx.request_disconnect();
        }
        fn fill_snapshot(&self, snap: &mut BackendSnapshot) {
            snap.sim.running = self.seen > 0;
        }
    }

    #[test]
    fn hook_dispatch_and_context() {
        let mut set = HookSet {
            sim: Some(Box::new(Echo { seen: 0 })),
            ..Default::default()
        };
        assert!(!set.is_empty());
        let (mut events, mut attach, mut disc) = (Vec::new(), None, false);
        for h in set.iter_mut() {
            assert_eq!(h.name(), "echo");
            assert!(!h.handles(&Command::Land));
            assert!(h.handles(&Command::SimStop));
            let mut ctx = HookContext {
                vehicle: None,
                vehicles: Vec::new(),
                transport: None,
                time_s: 0.0,
                events: &mut events,
                attach: &mut attach,
                disconnect: &mut disc,
            };
            h.handle(Command::SimStop, &mut ctx);
        }
        assert_eq!(events.len(), 2);
        assert!(disc && attach.is_none());
        let mut snap = BackendSnapshot::default();
        set.iter().for_each(|h| h.fill_snapshot(&mut snap));
        assert!(snap.sim.running);
        assert_eq!(owner_of(&Command::SikLoad), Some("SiK radio"));
        assert_eq!(owner_of(&Command::Land), None);
        assert!(HookSet::default().is_empty());
    }
}
