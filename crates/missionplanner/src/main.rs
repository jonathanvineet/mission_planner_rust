//! `missionplanner-rs`: Mission Planner RS with the live backend (`--demo` for the demo backend).
#![cfg_attr(windows, windows_subsystem = "windows")]

use mp_app::app::MpApp;
use mp_app::backend::Backend;
use mp_app::backend::demo::DemoBackend;
use mp_app::settings::SettingsStore;

fn main() -> eframe::Result<()> {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info")).init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.iter().any(|a| a == "-h" || a == "--help") {
        println!(
            "usage: missionplanner-rs [--demo]\n  --demo   run against the built-in demo backend instead of real vehicles"
        );
        return Ok(());
    }
    let demo = args.iter().any(|a| a == "--demo");
    let store = SettingsStore::default_location();
    let settings = store.load();
    let size = settings.window_size;
    let viewport = egui::ViewportBuilder::default()
        .with_title("Mission Planner RS")
        .with_inner_size([size[0].max(800.0), size[1].max(600.0)])
        .with_min_inner_size([800.0, 600.0])
        .with_icon(std::sync::Arc::new(mp_app::icon::app_icon()));
    let options = eframe::NativeOptions {
        viewport,
        ..Default::default()
    };
    eframe::run_native(
        "Mission Planner RS",
        options,
        Box::new(move |cc| {
            mp_app::ui::map::install_renderer(cc.wgpu_render_state.as_ref());
            let backend: Box<dyn Backend> = if demo {
                Box::new(DemoBackend::spawn())
            } else {
                Box::new(missionplanner::LiveBackend::new())
            };
            let mut app = MpApp::new(backend, store, true);
            app.set_speech(mp_app::speech::platform_default());
            Ok(Box::new(app))
        }),
    )
}
