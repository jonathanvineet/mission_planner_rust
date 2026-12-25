//! Slippy-map helpers on top of `walkers` (OSM tiles, works offline with a plain background).

use super::common::DARKER;
use crate::i18n::tr;
use egui::{Align2, Color32, FontId, Pos2, Response, Shape, Stroke, Ui, pos2, vec2};
use walkers::{HttpTiles, Map, MapMemory, Projector, TileId, Tiles, lat_lon};

pub struct MapView {
    pub memory: MapMemory,
    pub follow: bool,
}

impl Default for MapView {
    fn default() -> Self {
        let mut memory = MapMemory::default();
        let _ = memory.set_zoom(17.0);
        MapView {
            memory,
            follow: true,
        }
    }
}

pub use walkers::install_renderer;

fn english_style() -> walkers::Style {
    let mut style = walkers::Waymark::new(walkers::Palette::light()).build();
    for layer in &mut style.layers {
        if let walkers::StyleLayer::Symbol { layout, .. } = layer {
            // Leave house numbers and elevations untouched. Never fall back
            // to the multilingual local name when English is unavailable.
            if layout.text_field == Some(walkers::json!(["get", "name"])) {
                layout.text_field = Some(walkers::json!([
                    "coalesce",
                    ["get", "name:en"],
                    ["get", "name_en"],
                    ["get", "name:latin"]
                ]));
            }
        }
    }
    style
}

/// Cache vector tiles independently from the old raster layer.
pub fn make_tiles(ctx: &egui::Context) -> HttpTiles {
    let opts = walkers::HttpOptions {
        cache: crate::settings::cache_dir().map(|d| d.join("openfreemap")),
        user_agent: Some(walkers::HeaderValue::from_static(
            "MissionPlannerRS/0.1 (ground control station)",
        )),
        ..Default::default()
    };
    HttpTiles::with_options_and_style(
        walkers::sources::OpenFreeMap,
        opts,
        english_style(),
        ctx.clone(),
    )
}

// Walkers can draw a parent tile while a more detailed one loads. Collect
// only the visible area's parents, then warm its cache after this frame's
// visible requests have had priority. Don't recurse through our own adapter.
struct ViewportTiles<'a> {
    inner: &'a mut HttpTiles,
    parents: Vec<TileId>,
}

fn remember_parents(parents: &mut Vec<TileId>, tile: TileId) {
    for step in 1..=tile.zoom.min(2) {
        let parent = TileId {
            x: tile.x >> step,
            y: tile.y >> step,
            zoom: tile.zoom - step,
        };
        if parents.len() < 12 && !parents.contains(&parent) {
            parents.push(parent);
        }
    }
}

impl Tiles for ViewportTiles<'_> {
    fn at(&mut self, tile: TileId) -> Option<walkers::TilePiece> {
        remember_parents(&mut self.parents, tile);
        self.inner.at(tile)
    }

    fn attribution(&self) -> walkers::sources::Attribution {
        self.inner.attribution()
    }

    fn tile_size(&self) -> u32 {
        self.inner.tile_size()
    }

    fn stats(&self) -> walkers::Stats {
        self.inner.stats()
    }
}

#[test]
fn zoom_fallback_is_bounded_and_shared() {
    let mut ids = Vec::new();
    remember_parents(
        &mut ids,
        TileId {
            x: 0,
            y: 0,
            zoom: 0,
        },
    );
    assert!(ids.is_empty());
    for x in 4..6 {
        remember_parents(&mut ids, TileId { x, y: 6, zoom: 3 });
    }
    assert_eq!(
        ids,
        [
            TileId {
                x: 2,
                y: 3,
                zoom: 2
            },
            TileId {
                x: 1,
                y: 1,
                zoom: 1
            }
        ]
    );
    for x in 0..100 {
        remember_parents(&mut ids, TileId { x, y: 0, zoom: 8 });
    }
    assert_eq!(ids.len(), 12);
}

/// Shows the map filling the available space and lets `add` draw overlays / handle input.
/// `my_pos` is what the map follows when `view.follow` is on (usually the vehicle).
pub fn show<R>(
    ui: &mut Ui,
    tiles: Option<&mut HttpTiles>,
    view: &mut MapView,
    my_pos: (f64, f64),
    add: impl FnOnce(&mut Ui, &Response, &Projector) -> R,
) -> (Response, R) {
    let rect = ui.available_rect_before_wrap();
    ui.painter().rect_filled(
        rect,
        0.0,
        if tiles.is_some() {
            Color32::from_rgb(225, 231, 221)
        } else {
            Color32::from_rgb(0x20, 0x24, 0x2A)
        },
    );
    if view.follow {
        view.memory.follow_my_position();
    } else if view.memory.detached().is_none() {
        view.memory.center_at(lat_lon(my_pos.0, my_pos.1));
    }
    let mut viewport = tiles.map(|inner| ViewportTiles {
        inner,
        parents: Vec::with_capacity(12),
    });
    let tiles_dyn = viewport.as_mut().map(|v| v as &mut dyn Tiles);
    let online = tiles_dyn.is_some();
    let inner = Map::new(tiles_dyn, &mut view.memory, lat_lon(my_pos.0, my_pos.1))
        .zoom_with_ctrl(false)
        .double_click_to_zoom(true)
        .show(ui, |ui, resp, proj, _mem| {
            draw_grid(ui, proj, resp.rect);
            add(ui, resp, proj)
        });
    if let Some(mut v) = viewport {
        v.parents
            .sort_unstable_by_key(|id| std::cmp::Reverse(id.zoom));
        for id in v.parents {
            if v.inner.stats().in_progress >= 2 {
                break;
            }
            let _ = v.inner.at(id);
        }
    }
    // dragging the map detaches it from the vehicle
    if inner.response.dragged() {
        view.follow = false;
    }
    let r = inner.response.rect;
    // zoom buttons & attribution
    let p = ui.painter_at(r);
    let attrib = if online {
        "OpenFreeMap · © OpenMapTiles · © OpenStreetMap contributors"
    } else {
        tr("offline – no tiles")
    };
    p.text(
        r.right_bottom() - vec2(6.0, 4.0),
        Align2::RIGHT_BOTTOM,
        attrib,
        FontId::proportional(10.0),
        if online {
            Color32::BLACK
        } else {
            Color32::LIGHT_GRAY
        },
    );
    let zoom = view.memory.zoom();
    p.text(
        r.left_bottom() + vec2(6.0, -4.0),
        Align2::LEFT_BOTTOM,
        format!("z{zoom:.1}"),
        FontId::proportional(10.0),
        if online {
            Color32::BLACK
        } else {
            Color32::LIGHT_GRAY
        },
    );
    let mut btn = |label: &str, off: f32| {
        let br =
            egui::Rect::from_min_size(r.right_top() + vec2(-34.0, 8.0 + off), vec2(26.0, 26.0));
        ui.put(br, egui::Button::new(label)).clicked()
    };
    if btn("+", 0.0) {
        let _ = view.memory.zoom_in();
    }
    if btn("−", 30.0) {
        let _ = view.memory.zoom_out();
    }
    if btn(if view.follow { "◉" } else { "○" }, 60.0) {
        view.follow = !view.follow;
    }
    (inner.response, inner.inner)
}

/// Faint lat/lon grid so the map is usable without tiles.
fn draw_grid(ui: &Ui, proj: &Projector, rect: egui::Rect) {
    let p = ui.painter_at(rect);
    let tl = proj.unproject(rect.left_top().to_vec2());
    let br = proj.unproject(rect.right_bottom().to_vec2());
    let span = (tl.x() - br.x()).abs().max(1e-9);
    let step = [
        0.0001, 0.0002, 0.0005, 0.001, 0.002, 0.005, 0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0, 2.0,
        5.0, 10.0,
    ]
    .into_iter()
    .find(|s| span / s < 12.0)
    .unwrap_or(10.0);
    let stroke = Stroke::new(1.0, Color32::from_white_alpha(14));
    let (lon0, lon1) = (tl.x().min(br.x()), tl.x().max(br.x()));
    let (lat0, lat1) = (br.y().min(tl.y()), br.y().max(tl.y()));
    let mut lon = (lon0 / step).floor() * step;
    let mut n = 0;
    while lon <= lon1 && n < 40 {
        let x = proj.project(lat_lon(lat0, lon)).x;
        p.line_segment([pos2(x, rect.top()), pos2(x, rect.bottom())], stroke);
        lon += step;
        n += 1;
    }
    let mut lat = (lat0 / step).floor() * step;
    n = 0;
    while lat <= lat1 && n < 40 {
        let y = proj.project(lat_lon(lat, lon0)).y;
        p.line_segment([pos2(rect.left(), y), pos2(rect.right(), y)], stroke);
        lat += step;
        n += 1;
    }
}

pub fn to_screen(proj: &Projector, lat: f64, lon: f64) -> Pos2 {
    proj.project(lat_lon(lat, lon)).to_pos2()
}

pub fn to_latlon(proj: &Projector, p: Pos2) -> (f64, f64) {
    let pos = proj.unproject(p.to_vec2());
    (pos.y(), pos.x())
}

/// Metres → pixels at a location.
pub fn m_to_px(proj: &Projector, lat: f64, lon: f64, m: f64) -> f32 {
    proj.scale_pixel_per_meter(lat_lon(lat, lon)) * m as f32
}

/// Arrow-shaped vehicle icon pointing along `heading_deg`.
pub fn draw_vehicle(p: &egui::Painter, at: Pos2, heading_deg: f32, color: Color32) {
    let a = heading_deg.to_radians();
    let dir = vec2(a.sin(), -a.cos());
    let perp = vec2(-dir.y, dir.x);
    let tip = at + dir * 16.0;
    let back = at - dir * 10.0;
    let pts = [tip, back + perp * 10.0, at - dir * 4.0, back - perp * 10.0];
    p.add(Shape::convex_polygon(
        vec![pts[0], pts[1], pts[2]],
        color,
        Stroke::new(1.0, Color32::BLACK),
    ));
    p.add(Shape::convex_polygon(
        vec![pts[0], pts[2], pts[3]],
        color,
        Stroke::new(1.0, Color32::BLACK),
    ));
    // heading line
    p.line_segment([at, at + dir * 60.0], Stroke::new(1.5, Color32::RED));
}

/// Colour for an ADS-B threat level.
pub fn threat_color(t: crate::backend::ThreatLevel) -> Color32 {
    match t {
        crate::backend::ThreatLevel::None => Color32::from_rgb(0x40, 0xC0, 0xF0),
        crate::backend::ThreatLevel::Low => Color32::from_rgb(0xF0, 0xB0, 0x30),
        crate::backend::ThreatLevel::High => Color32::from_rgb(0xF0, 0x40, 0x40),
    }
}

/// Label for an ADS-B target: callsign, relative altitude (+/-) in user units, climb arrow.
pub fn adsb_label(
    t: &crate::backend::AdsbTarget,
    own_alt_amsl: f64,
    units: &crate::units::Units,
) -> String {
    let rel = t.alt_m - own_alt_amsl;
    let arrow = if t.vert_speed_mps > 0.5 {
        "↑"
    } else if t.vert_speed_mps < -0.5 {
        "↓"
    } else {
        ""
    };
    let cs = if t.callsign.trim().is_empty() {
        format!("{:06X}", t.icao)
    } else {
        t.callsign.trim().to_owned()
    };
    format!(
        "{cs} {}{}{arrow}",
        if rel >= 0.0 { "+" } else { "-" },
        units.fmt(crate::units::Quantity::Altitude, rel.abs(), 0)
    )
}

/// Draw ADS-B traffic: aircraft glyph pointing along track, threat colour, label.
pub fn draw_adsb(
    p: &egui::Painter,
    proj: &Projector,
    targets: &[crate::backend::AdsbTarget],
    own_alt_amsl: f64,
    units: &crate::units::Units,
) {
    for t in targets {
        let at = to_screen(proj, t.lat, t.lon);
        if !p.clip_rect().expand(40.0).contains(at) {
            continue;
        }
        let col = threat_color(t.threat);
        let a = t.heading_deg.to_radians();
        let dir = vec2(a.sin(), -a.cos());
        let perp = vec2(-dir.y, dir.x);
        // fuselage, wings, tail
        p.line_segment([at - dir * 9.0, at + dir * 10.0], Stroke::new(2.5, col));
        p.line_segment(
            [at - perp * 9.0 + dir * 1.0, at + perp * 9.0 + dir * 1.0],
            Stroke::new(2.5, col),
        );
        p.line_segment(
            [at - dir * 8.0 - perp * 4.0, at - dir * 8.0 + perp * 4.0],
            Stroke::new(2.0, col),
        );
        // predicted track 60 s ahead
        let ahead = proj.scale_pixel_per_meter(lat_lon(t.lat, t.lon)) * t.speed_mps * 60.0;
        p.line_segment(
            [at, at + dir * ahead.min(400.0)],
            Stroke::new(1.0, col.gamma_multiply(0.5)),
        );
        if t.threat == crate::backend::ThreatLevel::High {
            p.circle_stroke(at, 16.0, Stroke::new(2.0, col));
        }
        p.text(
            at + vec2(12.0, -12.0),
            Align2::LEFT_BOTTOM,
            adsb_label(t, own_alt_amsl, units),
            FontId::proportional(11.0),
            col,
        );
    }
}

pub fn draw_home(p: &egui::Painter, at: Pos2) {
    p.circle_filled(at, 9.0, Color32::from_rgb(0xE0, 0x30, 0x30));
    p.text(
        at,
        Align2::CENTER_CENTER,
        "H",
        FontId::proportional(12.0),
        Color32::WHITE,
    );
}

pub fn draw_wp(p: &egui::Painter, at: Pos2, label: &str, color: Color32, selected: bool) {
    p.circle_filled(at, 10.0, color);
    p.circle_stroke(
        at,
        10.0,
        Stroke::new(
            if selected { 3.0 } else { 1.5 },
            if selected {
                Color32::YELLOW
            } else {
                Color32::BLACK
            },
        ),
    );
    p.text(
        at,
        Align2::CENTER_CENTER,
        label,
        FontId::proportional(11.0),
        Color32::BLACK,
    );
}

pub fn draw_path(p: &egui::Painter, pts: Vec<Pos2>, color: Color32, width: f32) {
    if pts.len() >= 2 {
        p.add(Shape::line(pts, Stroke::new(width, color)));
    }
}

pub fn draw_polygon(p: &egui::Painter, pts: &[Pos2], stroke: Color32, fill: Color32) {
    if pts.len() >= 3 {
        // non-convex safe: draw outline + light fill via triangle fan from centroid is wrong for
        // concave polygons, so only outline + translucent per-edge band.
        let mut closed = pts.to_vec();
        closed.push(pts[0]);
        p.add(Shape::line(closed, Stroke::new(2.0, stroke)));
        let c = pts.iter().fold(vec2(0.0, 0.0), |a, b| a + b.to_vec2()) / pts.len() as f32;
        p.circle_filled(c.to_pos2(), 2.0, fill);
    } else if pts.len() == 2 {
        p.line_segment([pts[0], pts[1]], Stroke::new(2.0, stroke));
    }
}

pub fn legend(ui: &mut Ui, at: Pos2, lines: &[(&str, Color32)]) {
    let p = ui.painter();
    let h = lines.len() as f32 * 14.0 + 8.0;
    let r = egui::Rect::from_min_size(at, vec2(170.0, h));
    p.rect_filled(r, 4.0, DARKER.gamma_multiply(0.85));
    for (i, (t, c)) in lines.iter().enumerate() {
        let y = at.y + 10.0 + i as f32 * 14.0;
        p.circle_filled(pos2(at.x + 10.0, y), 4.0, *c);
        p.text(
            pos2(at.x + 20.0, y),
            Align2::LEFT_CENTER,
            *t,
            FontId::proportional(11.0),
            Color32::WHITE,
        );
    }
}

#[test]
fn map_names_prefer_english() {
    let context = walkers::Context::new(
        "Point".into(),
        [
            ("name".into(), walkers::json!("München")),
            ("name:en".into(), walkers::json!("Munich")),
        ]
        .into(),
        10,
    );
    let mut count = 0;
    for layer in english_style().layers {
        if let walkers::StyleLayer::Symbol { layout, .. } = layer {
            assert_ne!(layout.text_field, Some(walkers::json!(["get", "name"])));
            if layout.text(&context).as_deref() == Some("Munich") {
                count += 1;
            }
        }
    }
    assert!(count > 0);
}

/// Exercise the actual HTTP, vector decoding and styling path without a GPU.
#[test]
#[ignore = "requires public OpenFreeMap access"]
fn openfreemap_serves_vector_geometry() {
    let mut tiles = make_tiles(&egui::Context::default());
    let id = TileId {
        x: 0,
        y: 0,
        zoom: 0,
    };
    let start = std::time::Instant::now();
    loop {
        if let Some(piece) = tiles.at(id) {
            assert!(
                matches!(piece.tile, walkers::Tile::Vector { drawables, .. } if !drawables.is_empty())
            );
            break;
        }
        assert!(
            start.elapsed().as_secs() < 30,
            "no styled world tile after 30 seconds"
        );
        std::thread::sleep(std::time::Duration::from_millis(40));
    }
}
