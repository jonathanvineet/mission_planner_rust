//! Head-up display drawn with the egui painter (port of the look of Mission Planner's HUD.cs).

use super::common::{BAD, OK, WARN};
use crate::backend::VehicleSnapshot;
use crate::i18n::tr;
use crate::units::{Units, wrap_360};
use egui::{Align2, Color32, FontId, Pos2, Rect, Sense, Shape, Stroke, Ui, Vec2, pos2, vec2};

const SKY: Color32 = Color32::from_rgb(0x1F, 0x6F, 0xC4);
const SKY_TOP: Color32 = Color32::from_rgb(0x0A, 0x3A, 0x7A);
const GROUND: Color32 = Color32::from_rgb(0x8B, 0x5A, 0x2B);
const GROUND_BOT: Color32 = Color32::from_rgb(0x4A, 0x2E, 0x12);
const TAPE_BG: Color32 = Color32::from_rgba_premultiplied(0, 0, 0, 140);

/// Pixel offset of the horizon from the HUD centre for a given pitch (deg) and pixel-per-degree.
pub fn horizon_offset(pitch_deg: f32, px_per_deg: f32) -> f32 {
    pitch_deg * px_per_deg
}

/// Rotate `p` around `c` by `ang` radians (screen coordinates, y down).
pub fn rotate(p: Pos2, c: Pos2, ang: f32) -> Pos2 {
    let (s, co) = ang.sin_cos();
    let d = p - c;
    pos2(c.x + d.x * co - d.y * s, c.y + d.x * s + d.y * co)
}

/// Tick values visible on a linear tape centred on `value` with `span` total range.
pub fn tape_ticks(value: f32, span: f32, step: f32) -> Vec<f32> {
    if step.is_nan() || step <= 0.0 || !value.is_finite() || !span.is_finite() {
        return Vec::new();
    }
    let lo = ((value - span / 2.0) / step).floor() as i64;
    let hi = ((value + span / 2.0) / step).ceil() as i64;
    (lo..=hi).take(200).map(|i| i as f32 * step).collect()
}

pub fn show(ui: &mut Ui, v: &VehicleSnapshot, units: &Units, badges: bool, now_s: f64) {
    let avail = ui.available_size();
    let h = (avail.x * 0.72).min(avail.y).max(120.0);
    let (rect, _resp) = ui.allocate_exact_size(vec2(avail.x.max(160.0), h), Sense::hover());
    let painter = ui.painter_at(rect);
    let c = rect.center();
    let ppd = rect.height() / 50.0; // 50 degrees of pitch visible
    let roll = v.roll;
    let pitch_deg = v.pitch.to_degrees();

    // --- sky / ground: big rotated quads
    let big = rect.width().max(rect.height()) * 3.0;
    let hy = c.y + horizon_offset(pitch_deg, ppd);
    let sky = [
        pos2(c.x - big, hy - big),
        pos2(c.x + big, hy - big),
        pos2(c.x + big, hy),
        pos2(c.x - big, hy),
    ];
    let gnd = [
        pos2(c.x - big, hy),
        pos2(c.x + big, hy),
        pos2(c.x + big, hy + big),
        pos2(c.x - big, hy + big),
    ];
    let rot = |p: Pos2| rotate(p, c, -roll);
    painter.rect_filled(rect, 0.0, SKY_TOP);
    painter.add(Shape::convex_polygon(
        sky.iter().map(|p| rot(*p)).collect(),
        SKY,
        Stroke::NONE,
    ));
    painter.add(Shape::convex_polygon(
        gnd.iter().map(|p| rot(*p)).collect(),
        GROUND,
        Stroke::NONE,
    ));
    // subtle gradient bands for depth
    let band = [
        pos2(c.x - big, hy + big * 0.1),
        pos2(c.x + big, hy + big * 0.1),
        pos2(c.x + big, hy + big),
        pos2(c.x - big, hy + big),
    ];
    painter.add(Shape::convex_polygon(
        band.iter().map(|p| rot(*p)).collect(),
        GROUND_BOT.gamma_multiply(0.6),
        Stroke::NONE,
    ));
    painter.line_segment(
        [rot(pos2(c.x - big, hy)), rot(pos2(c.x + big, hy))],
        Stroke::new(2.0, Color32::WHITE),
    );

    // --- pitch ladder
    let font = FontId::proportional(11.0);
    for deg in (-90..=90).step_by(5) {
        if deg == 0 {
            continue;
        }
        let y = hy - deg as f32 * ppd;
        if (y - c.y).abs() > rect.height() * 0.42 {
            continue;
        }
        let w = if deg % 10 == 0 {
            rect.width() * 0.12
        } else {
            rect.width() * 0.05
        };
        let a = rot(pos2(c.x - w, y));
        let b = rot(pos2(c.x + w, y));
        painter.line_segment([a, b], Stroke::new(1.5, Color32::WHITE));
        if deg % 10 == 0 {
            painter.text(
                rot(pos2(c.x - w - 14.0, y)),
                Align2::CENTER_CENTER,
                format!("{deg}"),
                font.clone(),
                Color32::WHITE,
            );
            painter.text(
                rot(pos2(c.x + w + 14.0, y)),
                Align2::CENTER_CENTER,
                format!("{deg}"),
                font.clone(),
                Color32::WHITE,
            );
        }
    }

    // --- roll arc and pointer
    let r = rect.height() * 0.40;
    let arc_c = c;
    let mut pts = Vec::new();
    for i in -60..=60 {
        let a = (i as f32).to_radians() - std::f32::consts::FRAC_PI_2;
        pts.push(arc_c + vec2(a.cos(), a.sin()) * r);
    }
    painter.add(Shape::line(pts, Stroke::new(1.5, Color32::WHITE)));
    for t in [-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60] {
        let a = (t as f32).to_radians() - std::f32::consts::FRAC_PI_2;
        let len = if t % 30 == 0 { 10.0 } else { 6.0 };
        painter.line_segment(
            [
                arc_c + vec2(a.cos(), a.sin()) * r,
                arc_c + vec2(a.cos(), a.sin()) * (r - len),
            ],
            Stroke::new(1.5, Color32::WHITE),
        );
    }
    let pa = -roll - std::f32::consts::FRAC_PI_2;
    let tip = arc_c + vec2(pa.cos(), pa.sin()) * (r - 2.0);
    let perp = vec2(-pa.sin(), pa.cos());
    let base = arc_c + vec2(pa.cos(), pa.sin()) * (r - 14.0);
    painter.add(Shape::convex_polygon(
        vec![tip, base + perp * 7.0, base - perp * 7.0],
        Color32::YELLOW,
        Stroke::NONE,
    ));

    // --- fixed aircraft symbol
    let wing = rect.width() * 0.10;
    let ys = Stroke::new(3.0, Color32::YELLOW);
    painter.line_segment([pos2(c.x - wing * 2.0, c.y), pos2(c.x - wing, c.y)], ys);
    painter.line_segment(
        [pos2(c.x - wing, c.y), pos2(c.x - wing * 0.5, c.y + 10.0)],
        ys,
    );
    painter.line_segment([pos2(c.x + wing * 2.0, c.y), pos2(c.x + wing, c.y)], ys);
    painter.line_segment(
        [pos2(c.x + wing, c.y), pos2(c.x + wing * 0.5, c.y + 10.0)],
        ys,
    );
    painter.circle_filled(c, 3.0, Color32::YELLOW);

    // --- heading tape (top)
    let ht = Rect::from_min_size(
        pos2(rect.left() + rect.width() * 0.2, rect.top()),
        vec2(rect.width() * 0.6, 22.0),
    );
    painter.rect_filled(ht, 0.0, TAPE_BG);
    let hdg = v.heading_deg;
    let px_per_hdeg = ht.width() / 90.0;
    for tick in tape_ticks(hdg, 90.0, 5.0) {
        let x = ht.center().x + (tick - hdg) * px_per_hdeg;
        if x < ht.left() || x > ht.right() {
            continue;
        }
        let t = wrap_360(tick as f64) as i32;
        let major = t % 15 == 0;
        painter.line_segment(
            [
                pos2(x, ht.bottom()),
                pos2(x, ht.bottom() - if major { 8.0 } else { 4.0 }),
            ],
            Stroke::new(1.0, Color32::WHITE),
        );
        if major {
            let label = match t {
                0 => "N".to_owned(),
                90 => "E".to_owned(),
                180 => "S".to_owned(),
                270 => "W".to_owned(),
                _ => format!("{t}"),
            };
            painter.text(
                pos2(x, ht.top() + 7.0),
                Align2::CENTER_CENTER,
                label,
                font.clone(),
                Color32::WHITE,
            );
        }
    }
    // target bearing marker
    let tb = crate::units::wrap_180((v.target_bearing_deg - hdg) as f64) as f32;
    if tb.abs() < 45.0 && v.wp_dist > 0.0 {
        let x = ht.center().x + tb * px_per_hdeg;
        painter.add(Shape::convex_polygon(
            vec![
                pos2(x, ht.bottom()),
                pos2(x - 5.0, ht.bottom() + 7.0),
                pos2(x + 5.0, ht.bottom() + 7.0),
            ],
            Color32::from_rgb(255, 0, 255),
            Stroke::NONE,
        ));
    }
    let hb = Rect::from_center_size(pos2(ht.center().x, ht.bottom() + 12.0), vec2(44.0, 18.0));
    painter.rect_filled(hb, 2.0, Color32::BLACK);
    painter.rect_stroke(
        hb,
        2.0,
        Stroke::new(1.0, Color32::WHITE),
        egui::StrokeKind::Inside,
    );
    painter.text(
        hb.center(),
        Align2::CENTER_CENTER,
        format!("{:03.0}", wrap_360(hdg as f64)),
        FontId::monospace(13.0),
        Color32::WHITE,
    );

    // --- speed tape (left) and altitude tape (right)
    let tape_h = rect.height() * 0.62;
    let tape_w = 58.0f32.min(rect.width() * 0.14);
    let spd = units.speed.from_mps(v.groundspeed as f64) as f32;
    let alt = units.altitude.from_m(v.alt_rel as f64) as f32;
    let sl = Rect::from_center_size(
        pos2(rect.left() + tape_w / 2.0 + 4.0, c.y),
        vec2(tape_w, tape_h),
    );
    let al = Rect::from_center_size(
        pos2(rect.right() - tape_w / 2.0 - 16.0, c.y),
        vec2(tape_w, tape_h),
    );
    draw_tape(
        &painter,
        sl,
        spd,
        20.0,
        1.0,
        5.0,
        true,
        &format!("GS {}", units.speed.suffix()),
    );
    draw_tape(
        &painter,
        al,
        alt,
        50.0,
        2.0,
        10.0,
        false,
        &format!("Alt {}", units.altitude.suffix()),
    );
    // airspeed under speed tape
    painter.text(
        pos2(sl.center().x, sl.bottom() + 10.0),
        Align2::CENTER_CENTER,
        format!("AS {:.1}", units.speed.from_mps(v.airspeed as f64)),
        font.clone(),
        Color32::WHITE,
    );

    // --- vertical speed indicator (far right)
    let vsi = Rect::from_min_max(
        pos2(rect.right() - 12.0, c.y - tape_h / 2.0),
        pos2(rect.right() - 2.0, c.y + tape_h / 2.0),
    );
    painter.rect_filled(vsi, 0.0, TAPE_BG);
    let vs = v.climb_rate.clamp(-5.0, 5.0);
    let vy = c.y - vs / 5.0 * tape_h / 2.0;
    painter.line_segment(
        [pos2(vsi.left(), c.y), pos2(vsi.right(), c.y)],
        Stroke::new(1.0, Color32::WHITE),
    );
    painter.rect_filled(
        Rect::from_two_pos(pos2(vsi.left() + 2.0, c.y), pos2(vsi.right() - 2.0, vy)),
        0.0,
        if vs >= 0.0 { OK } else { WARN },
    );
    painter.text(
        pos2(al.center().x, al.bottom() + 10.0),
        Align2::CENTER_CENTER,
        format!("VS {:+.1}", v.climb_rate),
        font.clone(),
        Color32::WHITE,
    );

    // --- bottom info
    let big_font = FontId::proportional(16.0);
    let (armed_txt, armed_col) = if v.armed {
        (tr("ARMED"), BAD)
    } else {
        (tr("DISARMED"), OK)
    };
    painter.text(
        pos2(c.x, rect.bottom() - 52.0),
        Align2::CENTER_CENTER,
        armed_txt,
        big_font.clone(),
        armed_col,
    );
    painter.text(
        pos2(rect.left() + tape_w + 14.0, rect.bottom() - 30.0),
        Align2::LEFT_CENTER,
        v.mode.to_string(),
        big_font.clone(),
        Color32::WHITE,
    );
    let batt = format!(
        "Bat {:.2}V {:.1}A {}",
        v.battery.voltage,
        v.battery.current,
        v.battery
            .remaining_pct
            .map(|p| format!("{p}%"))
            .unwrap_or_default()
    );
    let bcol = match v.battery.remaining_pct {
        Some(p) if p < 20 => BAD,
        Some(p) if p < 35 => WARN,
        _ => Color32::WHITE,
    };
    painter.text(
        pos2(rect.left() + tape_w + 14.0, rect.bottom() - 12.0),
        Align2::LEFT_CENTER,
        batt,
        font.clone(),
        bcol,
    );
    let gps = &v.gps[0];
    let gcol = if gps.fix_type >= 3 {
        Color32::WHITE
    } else {
        BAD
    };
    painter.text(
        pos2(rect.right() - tape_w - 26.0, rect.bottom() - 12.0),
        Align2::RIGHT_CENTER,
        format!(
            "GPS: {} ({} sats, hdop {:.1})",
            gps.fix_label(),
            gps.satellites,
            gps.hdop
        ),
        font.clone(),
        gcol,
    );
    painter.text(
        pos2(rect.right() - tape_w - 26.0, rect.bottom() - 30.0),
        Align2::RIGHT_CENTER,
        format!("WP {} {}  ", v.wp_index, units.dist(v.wp_dist as f64)),
        font.clone(),
        Color32::WHITE,
    );
    painter.text(
        pos2(c.x, rect.bottom() - 30.0),
        Align2::CENTER_CENTER,
        crate::units::format_duration(v.time_in_air_s as f64),
        font.clone(),
        Color32::WHITE,
    );

    // --- badges: EKF / Vibe / GPS
    if badges {
        let mut x = rect.left() + tape_w + 14.0;
        let y = rect.top() + 34.0;
        let ekf = v.ekf.worst();
        let ekf_col = if ekf >= 0.8 {
            BAD
        } else if ekf >= 0.5 {
            WARN
        } else {
            OK
        };
        let vib = v.vibration.x.max(v.vibration.y).max(v.vibration.z);
        let vib_col = if vib >= 60.0 {
            BAD
        } else if vib >= 30.0 {
            WARN
        } else {
            OK
        };
        for (label, col) in [
            ("EKF", ekf_col),
            ("Vibe", vib_col),
            ("GPS", if gps.fix_type >= 3 { OK } else { BAD }),
        ] {
            let r = Rect::from_min_size(pos2(x, y), vec2(40.0, 16.0));
            painter.rect_filled(r, 3.0, col.gamma_multiply(0.85));
            painter.text(
                r.center(),
                Align2::CENTER_CENTER,
                label,
                FontId::proportional(11.0),
                Color32::BLACK,
            );
            x += 44.0;
        }
        if !v.prearm_ok && !v.armed {
            painter.text(
                pos2(c.x, c.y + rect.height() * 0.22),
                Align2::CENTER_CENTER,
                tr("PREARM CHECKS FAILING"),
                big_font.clone(),
                BAD,
            );
        }
    }

    // --- last status message, fades after 10 s
    if let Some(m) = &v.last_message {
        let age = (now_s - m.time_s).max(0.0);
        if age < 10.0 {
            let alpha = (1.0 - age / 10.0) as f32;
            painter.text(
                pos2(c.x, rect.top() + 52.0),
                Align2::CENTER_CENTER,
                &m.text,
                FontId::proportional(13.0),
                super::common::severity_color(m.severity).gamma_multiply(alpha.max(0.3)),
            );
        }
    }
    if !v.connected {
        painter.rect_filled(rect, 0.0, Color32::from_black_alpha(120));
        painter.text(
            c,
            Align2::CENTER_CENTER,
            tr("NO VEHICLE"),
            FontId::proportional(24.0),
            Color32::from_gray(220),
        );
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_tape(
    p: &egui::Painter,
    r: Rect,
    value: f32,
    span: f32,
    minor: f32,
    major: f32,
    left: bool,
    title: &str,
) {
    p.rect_filled(r, 0.0, TAPE_BG);
    let ppu = r.height() / span;
    let font = FontId::proportional(11.0);
    for t in tape_ticks(value, span, minor) {
        let y = r.center().y - (t - value) * ppu;
        if y < r.top() || y > r.bottom() {
            continue;
        }
        let is_major = (t / major).round() * major == t;
        let len = if is_major { 10.0 } else { 5.0 };
        let (x0, x1) = if left {
            (r.right() - len, r.right())
        } else {
            (r.left(), r.left() + len)
        };
        p.line_segment([pos2(x0, y), pos2(x1, y)], Stroke::new(1.0, Color32::WHITE));
        if is_major {
            let tx = if left {
                r.right() - 14.0
            } else {
                r.left() + 14.0
            };
            p.text(
                pos2(tx, y),
                if left {
                    Align2::RIGHT_CENTER
                } else {
                    Align2::LEFT_CENTER
                },
                format!("{t:.0}"),
                font.clone(),
                Color32::WHITE,
            );
        }
    }
    let b = Rect::from_center_size(r.center(), Vec2::new(r.width() + 6.0, 20.0));
    p.rect_filled(b, 2.0, Color32::BLACK);
    p.rect_stroke(
        b,
        2.0,
        Stroke::new(1.0, Color32::WHITE),
        egui::StrokeKind::Inside,
    );
    p.text(
        b.center(),
        Align2::CENTER_CENTER,
        format!("{value:.1}"),
        FontId::monospace(13.0),
        Color32::WHITE,
    );
    p.text(
        pos2(r.center().x, r.top() - 8.0),
        Align2::CENTER_CENTER,
        title,
        font,
        Color32::WHITE,
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotation_and_horizon() {
        let c = pos2(0.0, 0.0);
        let p = rotate(pos2(1.0, 0.0), c, std::f32::consts::FRAC_PI_2);
        assert!((p.x).abs() < 1e-6 && (p.y - 1.0).abs() < 1e-6);
        assert_eq!(horizon_offset(10.0, 4.0), 40.0);
    }

    #[test]
    fn ticks() {
        let t = tape_ticks(12.0, 10.0, 1.0);
        assert_eq!(t.first(), Some(&7.0));
        assert_eq!(t.last(), Some(&17.0));
        assert!(tape_ticks(0.0, 10.0, 0.0).is_empty());
        assert!(tape_ticks(f32::NAN, 10.0, 1.0).is_empty());
        assert!(tape_ticks(0.0, 1e9, 1.0).len() <= 200);
    }
}
