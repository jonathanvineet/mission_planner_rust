//! Painter-drawn frame diagrams from [`crate::frames::FrameLayout`].

use super::common::{DARKER, MP_GREEN, MP_GREEN_DARK, MUTED};
use crate::frames::{FrameLayout, MotorRole, Rotation};
use crate::i18n::tr;
use egui::{Align2, Color32, FontId, Pos2, Rect, Response, Sense, Shape, Stroke, Ui, pos2, vec2};

pub const CW_COLOR: Color32 = Color32::from_rgb(0x50, 0x9A, 0xE6);
pub const CCW_COLOR: Color32 = Color32::from_rgb(0x6C, 0xD0, 0x50);

/// Scale that fits every output of the layout into `rect`.
pub fn fit_scale(layout: &FrameLayout, rect: Rect) -> f32 {
    let ext = layout
        .motors
        .iter()
        .map(|m| m.x.abs().max(m.y.abs()))
        .fold(0.3f32, f32::max);
    (rect.width().min(rect.height()) * 0.5 - 22.0).max(10.0) / ext
}

/// Screen position of a body-frame point (x right, y forward).
pub fn body_to_screen(center: Pos2, scale: f32, x: f32, y: f32) -> Pos2 {
    pos2(center.x + x * scale, center.y - y * scale)
}

/// Draw a layout. `highlight` is an output number to emphasise (motor under test / hovered).
pub fn draw_layout(
    painter: &egui::Painter,
    rect: Rect,
    layout: &FrameLayout,
    highlight: Option<u8>,
) {
    let c = rect.center();
    let scale = fit_scale(layout, rect);
    let small = rect.width() < 180.0;
    let r = if small {
        9.0
    } else {
        (scale * 0.22).clamp(10.0, 24.0)
    };
    // body + nose arrow
    painter.circle_filled(c, if small { 5.0 } else { 9.0 }, Color32::from_gray(120));
    let nose = c + vec2(0.0, -(rect.height() * 0.5 - 6.0).min(scale * 0.4 + 14.0));
    painter.add(Shape::convex_polygon(
        vec![nose, nose + vec2(6.0, 10.0), nose + vec2(-6.0, 10.0)],
        MP_GREEN,
        Stroke::NONE,
    ));
    for m in &layout.motors {
        let p = body_to_screen(c, scale, m.x, m.y);
        let hl = highlight == Some(m.number);
        if (p - c).length() > 2.0 && m.role != MotorRole::Servo {
            painter.line_segment(
                [c, p],
                Stroke::new(if small { 2.0 } else { 3.0 }, Color32::from_gray(90)),
            );
        }
        match m.role {
            MotorRole::Servo | MotorRole::Steering => {
                let rr = Rect::from_center_size(p, vec2(r * 1.4, r * 1.0));
                painter.rect_filled(
                    rr,
                    3.0,
                    if hl {
                        MP_GREEN_DARK
                    } else {
                        Color32::from_gray(60)
                    },
                );
                painter.rect_stroke(
                    rr,
                    3.0,
                    Stroke::new(1.0, Color32::LIGHT_GRAY),
                    egui::StrokeKind::Inside,
                );
                painter.text(
                    p,
                    Align2::CENTER_CENTER,
                    if m.role == MotorRole::Steering {
                        "S".to_owned()
                    } else {
                        format!("S{}", m.number)
                    },
                    FontId::proportional(if small { 8.0 } else { 11.0 }),
                    Color32::WHITE,
                );
            }
            MotorRole::Throttle => {
                let rr = Rect::from_center_size(p, vec2(r * 1.6, r * 1.2));
                painter.rect_filled(rr, 3.0, if hl { MP_GREEN } else { Color32::from_gray(70) });
                painter.text(
                    p,
                    Align2::CENTER_CENTER,
                    format!("{}", m.letter()),
                    FontId::proportional(if small { 9.0 } else { 13.0 }),
                    Color32::WHITE,
                );
            }
            _ => {
                let col = match m.rotation {
                    Rotation::Cw => CW_COLOR,
                    Rotation::Ccw => CCW_COLOR,
                    Rotation::None => Color32::GRAY,
                };
                let rr = match m.role {
                    MotorRole::MainRotor => r * 1.8,
                    MotorRole::ThrusterVertical => r * 0.8,
                    _ => r,
                };
                if hl {
                    painter.circle_filled(p, rr + 4.0, MP_GREEN.gamma_multiply(0.5));
                }
                painter.circle_filled(p, rr, DARKER);
                painter.circle_stroke(p, rr, Stroke::new(if small { 1.5 } else { 2.5 }, col));
                if m.role == MotorRole::ThrusterHorizontal {
                    painter.line_segment(
                        [p + vec2(-rr * 0.6, 0.0), p + vec2(rr * 0.6, 0.0)],
                        Stroke::new(1.0, col),
                    );
                }
                // spin direction arrowhead on the rim
                if m.rotation != Rotation::None && !small {
                    let a: f32 = if m.rotation == Rotation::Cw {
                        -0.6
                    } else {
                        0.6
                    };
                    let tip = p + vec2(a.sin(), -a.cos()) * rr;
                    let dir = if m.rotation == Rotation::Cw {
                        vec2(1.0, 0.0)
                    } else {
                        vec2(-1.0, 0.0)
                    };
                    painter.add(Shape::convex_polygon(
                        vec![tip + dir * 6.0, tip + vec2(0.0, -4.0), tip + vec2(0.0, 4.0)],
                        col,
                        Stroke::NONE,
                    ));
                }
                if small {
                    painter.text(
                        p,
                        Align2::CENTER_CENTER,
                        format!("{}", m.number),
                        FontId::proportional(9.0),
                        Color32::WHITE,
                    );
                } else {
                    painter.text(
                        p - vec2(0.0, 5.0),
                        Align2::CENTER_CENTER,
                        format!("{}", m.number),
                        FontId::proportional(14.0),
                        Color32::WHITE,
                    );
                    painter.text(
                        p + vec2(0.0, 8.0),
                        Align2::CENTER_CENTER,
                        format!("{}", m.letter()),
                        FontId::proportional(10.0),
                        MUTED,
                    );
                }
            }
        }
    }
}

/// A clickable thumbnail card with title.
pub fn layout_card(ui: &mut Ui, layout: &FrameLayout, selected: bool, size: f32) -> Response {
    let (rect, resp) = ui.allocate_exact_size(vec2(size, size + 22.0), Sense::click());
    let p = ui.painter_at(rect);
    let bg = if selected {
        MP_GREEN_DARK
    } else if resp.hovered() {
        Color32::from_gray(50)
    } else {
        DARKER
    };
    p.rect_filled(rect, 6.0, bg);
    let diag = Rect::from_min_size(rect.min, vec2(size, size));
    draw_layout(&p, diag.shrink(6.0), layout, None);
    p.text(
        pos2(rect.center().x, rect.bottom() - 11.0),
        Align2::CENTER_CENTER,
        layout.title(),
        FontId::proportional(11.0),
        Color32::WHITE,
    );
    resp.on_hover_text(format!(
        "{} — {} outputs{}",
        layout.title(),
        layout.motors.len(),
        if layout.note.is_empty() {
            String::new()
        } else {
            format!("\n{}", layout.note)
        }
    ))
}

/// Legend for spin colours.
pub fn legend(ui: &mut Ui) {
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new("● CCW").color(CCW_COLOR));
        ui.label(egui::RichText::new("● CW").color(CW_COLOR));
        ui.label(egui::RichText::new(tr("Number = output, letter = test order")).color(MUTED));
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scale_and_transform() {
        let l = crate::frames::copter_layout(1, 1).unwrap();
        let rect = Rect::from_min_size(Pos2::ZERO, vec2(200.0, 200.0));
        let s = fit_scale(l, rect);
        assert!(s > 50.0 && s < 200.0);
        let p = body_to_screen(pos2(100.0, 100.0), 10.0, 1.0, 1.0);
        assert_eq!(p, pos2(110.0, 90.0));
        // every motor ends up inside the rect
        for m in &l.motors {
            assert!(rect.contains(body_to_screen(rect.center(), s, m.x, m.y)));
        }
    }
}
