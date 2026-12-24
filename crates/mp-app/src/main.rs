//! Mission Planner RS desktop entry point.

use mp_app::app::MpApp;
use mp_app::backend::demo::DemoBackend;
use mp_app::settings::SettingsStore;

fn main() -> eframe::Result<()> {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info")).init();
    let store = SettingsStore::default_location();
    let settings = store.load();
    let size = settings.window_size;
    let viewport = egui::ViewportBuilder::default()
        .with_title("Mission Planner RS")
        .with_inner_size([size[0].max(800.0), size[1].max(600.0)])
        .with_min_inner_size([800.0, 600.0]);
    let options = eframe::NativeOptions { viewport, ..Default::default() };
    eframe::run_native(
        "Mission Planner RS",
        options,
        Box::new(move |_cc| Ok(Box::new(MpApp::new(Box::new(DemoBackend::spawn()), store, true)))),
    )
}
