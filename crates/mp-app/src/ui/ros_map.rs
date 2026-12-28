//! Read-only ROS occupancy map in its TF reference frame.
use std::sync::Arc;

use egui::{
    Color32, Mesh, Pos2, Rect, Sense, Shape, Stroke, TextureHandle, TextureOptions, Ui, Vec2, pos2,
    vec2,
};

use crate::app::{MpApp, Tab};
use crate::backend::{RosMap, RosMapPose};
use crate::i18n::tr;
use crate::ui::common::{self, INFO, MUTED};

pub struct MapView {
    texture: Option<(Arc<RosMap>, TextureHandle)>,
    zoom: f32,
    pan: Vec2,
}

impl Default for MapView {
    fn default() -> Self {
        Self {
            texture: None,
            zoom: 1.0,
            pan: Vec2::ZERO,
        }
    }
}

struct Projection {
    screen_center: Pos2,
    world_center: [f64; 2],
    pixels_per_metre: f64,
}

fn rotate([x, y]: [f64; 2], yaw: f64) -> [f64; 2] {
    let (sin, cos) = yaw.sin_cos();
    [cos * x - sin * y, sin * x + cos * y]
}

impl Projection {
    fn fit(rect: Rect, [width, height]: [f64; 2], yaw: f64) -> Self {
        let (sin, cos) = yaw.sin_cos();
        let bounds_width = cos.abs() * width + sin.abs() * height;
        let bounds_height = sin.abs() * width + cos.abs() * height;
        Self {
            screen_center: rect.center(),
            world_center: rotate([width / 2.0, height / 2.0], yaw),
            pixels_per_metre: (f64::from(rect.width().max(1.0)) / bounds_width)
                .min(f64::from(rect.height().max(1.0)) / bounds_height),
        }
    }

    /// Position relative to the map origin, expressed in the parent ROS frame.
    fn screen(&self, [x, y]: [f64; 2]) -> Pos2 {
        self.screen_center
            + vec2(
                ((x - self.world_center[0]) * self.pixels_per_metre) as f32,
                ((self.world_center[1] - y) * self.pixels_per_metre) as f32,
            )
    }
}

pub fn show(ui: &mut Ui, app: &mut MpApp) {
    ui.horizontal_wrapped(|ui| {
        ui.strong(tr("Live ROS map"));
        if ui.button(tr("ROS 2 settings")).clicked() {
            app.tab = Tab::Simulation;
        }
    });
    let ros = &app.snap.ros;
    let Some((map, age)) = &ros.map else {
        app.gnss.ros_map = MapView::default();
        if !ros.connected {
            ui.label(tr(
                "Connect the ROS 2 bridge in Simulation to view a live map.",
            ));
        } else {
            ui.label(format!(
                "{} {}",
                tr("Waiting for an occupancy grid on"),
                app.settings.ros_map_topic.trim()
            ));
        }
        return;
    };

    let width = map.image.resolution()[0] as f64 * map.resolution_m;
    let height = map.image.resolution()[1] as f64 * map.resolution_m;
    ui.horizontal_wrapped(|ui| {
        ui.monospace(&map.frame);
        ui.label(format!(
            "{width:.1} × {height:.1} m  ·  {:.3} m/px",
            map.resolution_m
        ));
        ui.label(format!("{} {age:.1} s", tr("Last map update")));
        if ui.button(tr("Fit map")).clicked() {
            app.gnss.ros_map.zoom = 1.0;
            app.gnss.ros_map.pan = Vec2::ZERO;
        }
    });
    let pose = match &ros.map_pose {
        Some((pose, age)) if *age <= 2.0 && pose.frame == map.frame => Some(pose),
        Some(_) => {
            ui.colored_label(MUTED, tr("Vehicle transform is stale"));
            None
        }
        None => {
            ui.colored_label(
                MUTED,
                format!(
                    "{} {}",
                    tr("Waiting for TF to"),
                    app.settings.ros_base_frame.trim()
                ),
            );
            None
        }
    };
    let view = &mut app.gnss.ros_map;
    if view
        .texture
        .as_ref()
        .is_none_or(|(previous, _)| !Arc::ptr_eq(previous, map))
    {
        if view
            .texture
            .as_ref()
            .is_some_and(|(previous, _)| previous.frame != map.frame)
        {
            view.zoom = 1.0;
            view.pan = Vec2::ZERO;
        }
        view.texture = Some((
            map.clone(),
            ui.ctx().load_texture(
                "ros-occupancy-grid",
                egui::ImageData::Color(map.image.clone()),
                TextureOptions::NEAREST,
            ),
        ));
    }
    let Some((_, texture)) = &view.texture else {
        return;
    };
    let (response, painter) = ui.allocate_painter(
        vec2(
            ui.available_width().max(1.0),
            ui.available_height().max(250.0),
        ),
        Sense::drag(),
    );
    let rect = response.rect;
    view.pan += response.drag_delta();
    if let Some(pointer) = response.hover_pos() {
        let factor = ui.input(|i| i.zoom_delta() * (0.003 * i.smooth_scroll_delta.y).exp());
        let zoom = (view.zoom * factor).clamp(1.0, 24.0);
        let anchor = pointer - rect.center();
        view.pan = anchor + (view.pan - anchor) * (zoom / view.zoom);
        view.zoom = zoom;
    }
    painter.rect_filled(rect, 4.0, common::DARKER);
    let mut projection = Projection::fit(rect.shrink(12.0), [width, height], map.yaw);
    projection.screen_center += view.pan;
    projection.pixels_per_metre *= f64::from(view.zoom);
    let mut mesh = Mesh::with_texture(texture.id());
    for (corner, uv) in [
        ([0.0, height], pos2(0.0, 0.0)),
        ([width, height], pos2(1.0, 0.0)),
        ([width, 0.0], pos2(1.0, 1.0)),
        ([0.0, 0.0], pos2(0.0, 1.0)),
    ] {
        mesh.vertices.push(egui::epaint::Vertex {
            pos: projection.screen(rotate(corner, map.yaw)),
            uv,
            color: Color32::WHITE,
        });
    }
    mesh.indices.extend([0, 1, 2, 0, 2, 3]);
    painter.add(Shape::mesh(mesh));
    if let Some(pose) = pose {
        draw_vehicle(&painter, &projection, map, pose);
    }
    painter.text(
        rect.left_top() + vec2(9.0, 9.0),
        egui::Align2::LEFT_TOP,
        "+Y ↑  +X →",
        egui::FontId::monospace(12.0),
        Color32::WHITE,
    );
}

fn draw_vehicle(painter: &egui::Painter, projection: &Projection, map: &RosMap, pose: &RosMapPose) {
    let center = projection.screen([
        pose.position[0] - map.origin[0],
        pose.position[1] - map.origin[1],
    ]);
    if !painter.clip_rect().contains(center) {
        return;
    }
    let direction = vec2(pose.yaw.cos() as f32, -pose.yaw.sin() as f32);
    let cross = vec2(-direction.y, direction.x);
    painter.add(Shape::convex_polygon(
        vec![
            center + 13.0 * direction,
            center - 7.0 * direction + 6.0 * cross,
            center - 7.0 * direction - 6.0 * cross,
        ],
        INFO,
        Stroke::new(1.0, Color32::BLACK),
    ));
}

#[test]
fn fit_keeps_ros_axes_and_rotated_grid_aligned() {
    let yaw = std::f64::consts::FRAC_PI_2;
    let projection = Projection::fit(
        Rect::from_min_size(pos2(0.0, 0.0), vec2(120.0, 120.0)),
        [4.0, 2.0],
        yaw,
    );
    let origin = projection.screen([0.0, 0.0]);
    let grid_x = projection.screen(rotate([4.0, 0.0], yaw));
    let grid_y = projection.screen(rotate([0.0, 2.0], yaw));
    assert!((origin.x - grid_x.x).abs() < 0.001 && grid_x.y < origin.y);
    assert!((origin.y - grid_y.y).abs() < 0.001 && grid_y.x < origin.x);
    assert_eq!(projection.screen(rotate([2.0, 1.0], yaw)), pos2(60.0, 60.0));
}

#[test]
fn live_map_panel_renders_a_grid_and_current_vehicle_pose() {
    use crate::backend::{BackendSnapshot, RosStatus, demo::DemoBackend};
    use crate::settings::SettingsStore;

    let mut app = MpApp::new(
        Box::new(DemoBackend::manual()),
        SettingsStore::memory(),
        false,
    );
    let map = Arc::new(RosMap {
        frame: "map".into(),
        resolution_m: 0.5,
        origin: [5.0, 1.0],
        yaw: std::f64::consts::FRAC_PI_2,
        image: Arc::new(egui::ColorImage::filled([8, 6], Color32::GRAY)),
    });
    app.snap = Arc::new(BackendSnapshot {
        ros: RosStatus {
            connected: true,
            map: Some((map.clone(), 1.0)),
            map_pose: Some((
                RosMapPose {
                    frame: "map".into(),
                    position: [4.5, 2.0],
                    yaw: 0.0,
                },
                0.1,
            )),
            ..RosStatus::default()
        },
        ..BackendSnapshot::default()
    });
    common::frame(&egui::Context::default(), |ui| show(ui, &mut app));
    let (rendered, _) = app.gnss.ros_map.texture.as_ref().unwrap();
    assert!(Arc::ptr_eq(rendered, &map));
}
