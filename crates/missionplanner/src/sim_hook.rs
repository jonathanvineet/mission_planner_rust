//! Built-in simulator: the Simulation screen's commands drive an in-process `mp_sim::SimServer`
//! whose MAVLink end is attached as the vehicle link, so everything else (params, missions,
//! commands, GNSS-denied assistant) runs exactly as against a real vehicle.

use std::sync::Arc;

use mp_app::backend::{BackendSnapshot, Command, Injection, ToastLevel, VehicleType};
use mp_sim::scenario::ScenarioEvent;
use mp_sim::{ServerHandle, Sim, SimConfig, SimControl, SimServer, VehicleKind};

use crate::hooks::{BackendHook, HookContext};

/// Simulator kind for a GUI vehicle type.
pub fn sim_kind(vt: VehicleType) -> VehicleKind {
    match vt {
        VehicleType::Plane | VehicleType::QuadPlane => VehicleKind::Plane,
        VehicleType::Rover => VehicleKind::Rover,
        VehicleType::Sub => VehicleKind::Sub,
        VehicleType::Copter | VehicleType::Heli => VehicleKind::Copter,
    }
}

/// Scenario events for a one-click injection.
pub fn injection_events(inj: Injection) -> Vec<ScenarioEvent> {
    match inj {
        Injection::JamGps => vec![ScenarioEvent::GpsJamStart { strength: 1.0 }],
        Injection::SpoofGps => vec![ScenarioEvent::SpoofStart {
            offset_n: 0.0,
            offset_e: 0.0,
            offset_d: 0.0,
            drift_n: 0.0,
            drift_e: 0.5,
        }],
        Injection::VioLoss => vec![ScenarioEvent::VioLossStart { duration_s: 0.0 }],
        Injection::Wind => vec![ScenarioEvent::WindGust {
            speed_m_s: 12.0,
            direction_deg: 270.0,
            duration_s: 10.0,
        }],
        Injection::ClearAll => vec![
            ScenarioEvent::GpsJamStop,
            ScenarioEvent::SpoofStop,
            ScenarioEvent::VioLossStop,
            ScenarioEvent::MultipathStop,
            ScenarioEvent::UrbanCanyonStop,
        ],
    }
}

/// The simulator hook (slot `sim`).
pub struct SimHook {
    handle: Option<ServerHandle>,
    vehicle_type: VehicleType,
    scenario: Option<String>,
    speed: f32,
    wind_until: f64,
    /// Our transport is the current link.
    linked: bool,
    expect_attach: bool,
    /// Simulator config template (home, seed, ...).
    pub config: SimConfig,
}

impl Default for SimHook {
    fn default() -> Self {
        Self::new()
    }
}

impl SimHook {
    pub fn new() -> SimHook {
        SimHook {
            handle: None,
            vehicle_type: VehicleType::Copter,
            scenario: None,
            speed: 1.0,
            wind_until: 0.0,
            linked: false,
            expect_attach: false,
            config: SimConfig::default(),
        }
    }

    pub fn is_running(&self) -> bool {
        self.handle.as_ref().is_some_and(ServerHandle::is_running)
    }

    fn stop(&mut self) {
        if let Some(h) = self.handle.take() {
            h.stop();
        }
        self.scenario = None;
    }

    fn control(&mut self, c: SimControl, what: &str, ctx: &mut HookContext<'_>) -> bool {
        match &self.handle {
            Some(h) if h.control(c) => true,
            _ => {
                ctx.result(what, false, "simulator is not running");
                false
            }
        }
    }
}

impl BackendHook for SimHook {
    fn name(&self) -> &str {
        "sim"
    }

    fn handles(&self, cmd: &Command) -> bool {
        matches!(
            cmd,
            Command::SimStart(_)
                | Command::SimStop
                | Command::SimScenario(_)
                | Command::SimInject(_)
                | Command::SimSpeed(_)
        )
    }

    fn handle(&mut self, cmd: Command, ctx: &mut HookContext<'_>) {
        match cmd {
            Command::SimStart(vt) => {
                self.stop();
                let cfg = SimConfig {
                    kind: sim_kind(vt),
                    ..self.config.clone()
                };
                let (sim_end, gcs_end) = mp_mavlink::memory_pair();
                let server = SimServer::new(Sim::new(cfg), Arc::new(sim_end));
                let handle = server.spawn();
                if (self.speed - 1.0).abs() > f32::EPSILON {
                    handle.control(SimControl::SetSpeedup(f64::from(self.speed)));
                }
                self.handle = Some(handle);
                self.vehicle_type = vt;
                self.expect_attach = true;
                ctx.attach_transport(Arc::new(gcs_end), format!("Simulator ({vt:?})"));
                ctx.toast(ToastLevel::Success, format!("Simulator started ({vt:?})"));
                ctx.result("Start simulator", true, format!("{vt:?}"));
            }
            Command::SimStop => {
                let was = self.handle.is_some();
                self.stop();
                if self.linked {
                    ctx.request_disconnect();
                }
                ctx.result(
                    "Stop simulator",
                    was,
                    if was { "stopped" } else { "not running" },
                );
            }
            Command::SimScenario(name) => match mp_sim::scenario::builtin(&name) {
                Ok(sc) => {
                    if self.control(SimControl::LoadScenario(sc), "Load scenario", ctx) {
                        ctx.toast(ToastLevel::Info, format!("Scenario '{name}' loaded"));
                        ctx.result("Load scenario", true, name.clone());
                        self.scenario = Some(name);
                    }
                }
                Err(e) => ctx.result("Load scenario", false, format!("{name}: {e}")),
            },
            Command::SimInject(inj) => {
                let mut ok = true;
                for ev in injection_events(inj) {
                    ok &= self.control(SimControl::Event(ev), "Inject", ctx);
                    if !ok {
                        return;
                    }
                }
                if inj == Injection::Wind {
                    self.wind_until = ctx.time_s + 10.0 / f64::from(self.speed.max(0.1));
                }
                ctx.result("Inject", true, inj.label());
            }
            Command::SimSpeed(x) => {
                let x = if x.is_finite() {
                    x.clamp(0.1, 100.0)
                } else {
                    1.0
                };
                self.speed = x;
                if self.handle.is_some() {
                    self.control(
                        SimControl::SetSpeedup(f64::from(x)),
                        "Simulation speed",
                        ctx,
                    );
                }
            }
            _ => {}
        }
    }

    fn tick(&mut self, ctx: &mut HookContext<'_>) {
        if self.handle.is_some() && !self.is_running() {
            self.handle = None;
            ctx.toast(ToastLevel::Error, "Simulator stopped unexpectedly");
        }
        if ctx.time_s > self.wind_until {
            self.wind_until = 0.0;
        }
    }

    fn fill_snapshot(&self, snap: &mut BackendSnapshot) {
        let Some(h) = &self.handle else { return };
        let s = h.snapshot();
        let sim = &mut snap.sim;
        sim.running = true;
        sim.vehicle_type = self.vehicle_type;
        sim.scenario = self.scenario.clone();
        sim.speed = s.speedup as f32;
        sim.sim_time_s = s.t;
        let mut inj = Vec::new();
        if s.gps_jam > 0.0 {
            inj.push(Injection::JamGps.label().to_string());
        }
        if s.spoofing {
            inj.push(Injection::SpoofGps.label().to_string());
        }
        if s.vio_lost {
            inj.push(Injection::VioLoss.label().to_string());
        }
        if self.wind_until > 0.0 {
            inj.push(Injection::Wind.label().to_string());
        }
        sim.active_injections = inj;
    }

    fn on_link_changed(&mut self, connected: bool) {
        self.linked = connected && self.expect_attach;
        if connected {
            self.expect_attach = false;
        }
    }

    fn shutdown(&mut self) {
        self.stop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mappings() {
        assert_eq!(sim_kind(VehicleType::QuadPlane), VehicleKind::Plane);
        assert_eq!(sim_kind(VehicleType::Heli), VehicleKind::Copter);
        assert_eq!(injection_events(Injection::ClearAll).len(), 5);
        assert!(matches!(
            injection_events(Injection::JamGps)[0],
            ScenarioEvent::GpsJamStart { .. }
        ));
    }

    #[test]
    fn commands_without_running_sim_fail_cleanly() {
        let mut h = SimHook::new();
        assert!(h.handles(&Command::SimStop));
        assert!(!h.handles(&Command::Land));
        let (mut ev, mut at, mut dc) = (Vec::new(), None, false);
        let mut ctx = HookContext {
            vehicle: None,
            vehicles: Vec::new(),
            transport: None,
            time_s: 0.0,
            events: &mut ev,
            attach: &mut at,
            disconnect: &mut dc,
        };
        h.handle(Command::SimScenario("gps-jam-mid-mission".into()), &mut ctx);
        h.handle(Command::SimScenario("nope".into()), &mut ctx);
        h.handle(Command::SimInject(Injection::JamGps), &mut ctx);
        h.handle(Command::SimSpeed(f32::NAN), &mut ctx);
        h.handle(Command::SimStop, &mut ctx);
        assert!(!dc && at.is_none());
        let fails = ev
            .iter()
            .filter(|e| {
                matches!(
                    e,
                    mp_app::backend::BackendEvent::CommandResult { ok: false, .. }
                )
            })
            .count();
        assert_eq!(fails, 4);
        let mut snap = BackendSnapshot::default();
        h.fill_snapshot(&mut snap);
        assert!(!snap.sim.running);
    }

    #[test]
    fn start_attaches_a_transport_and_stop_detaches() {
        let mut h = SimHook::new();
        let (mut ev, mut at, mut dc) = (Vec::new(), None, false);
        {
            let mut ctx = HookContext {
                vehicle: None,
                vehicles: Vec::new(),
                transport: None,
                time_s: 0.0,
                events: &mut ev,
                attach: &mut at,
                disconnect: &mut dc,
            };
            h.handle(Command::SimStart(VehicleType::Copter), &mut ctx);
        }
        assert!(at.is_some());
        h.on_link_changed(true);
        assert!(h.is_running());
        let mut snap = BackendSnapshot::default();
        h.fill_snapshot(&mut snap);
        assert!(snap.sim.running);
        let mut at2 = None;
        let mut ctx = HookContext {
            vehicle: None,
            vehicles: Vec::new(),
            transport: None,
            time_s: 1.0,
            events: &mut ev,
            attach: &mut at2,
            disconnect: &mut dc,
        };
        h.handle(Command::SimStop, &mut ctx);
        assert!(dc);
        assert!(!h.is_running());
    }
}
