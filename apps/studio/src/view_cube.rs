//! Orientation control in the same camera basis as the scanner mesh.
use super::{MINT, geometry_tools::V};
use eframe::egui::*;
use nalgebra::Rotation3;
use std::f32::consts::{FRAC_PI_2 as Q, PI};
const FACES: [(&str, f32, f32); 6] = [
    ("Front", 0., 0.),
    ("Back", 0., PI),
    ("Top", -Q, 0.),
    ("Bottom", Q, 0.),
    ("Left", 0., Q),
    ("Right", 0., -Q),
];

fn axis(p: f32, y: f32) -> V {
    V::new(p.cos() * y.sin(), -p.sin(), -p.cos() * y.cos())
}
fn inside(q: [Pos2; 4], p: Pos2) -> bool {
    let cross = |i: usize| {
        let a = q[(i + 1) % 4] - q[i];
        let b = p - q[i];
        a.x * b.y - a.y * b.x
    };
    (0..4).all(|i| cross(i) >= 0.) || (0..4).all(|i| cross(i) <= 0.)
}
pub fn area(canvas: Rect) -> Rect {
    if canvas.width() < 250. || canvas.height() < 180. {
        return Rect::NOTHING;
    }
    Rect::from_center_size(canvas.right_top() + vec2(-78., 79.), vec2(144., 144.))
}
pub fn draw(ui: &mut Ui, canvas: Rect, rot: Rotation3<f32>) -> Option<(f32, f32)> {
    let area = area(canvas);
    if !area.is_positive() {
        return None;
    }
    let c = area.center();
    let painter = ui.painter_at(area);
    let response = ui
        .interact(
            area,
            ui.scope_id().with("view cube"),
            Sense::click_and_drag(),
        )
        .on_hover_cursor(CursorIcon::PointingHand);
    let pointer = response
        .hover_pos()
        .or_else(|| response.interact_pointer_pos());
    let mut choice = None;
    painter.circle_filled(c, 65., Color32::from_rgba_unmultiplied(8, 18, 26, 175));
    painter.circle_stroke(c, 64., Stroke::new(1., Color32::from_rgb(56, 78, 93)));
    for (label, p, y) in FACES {
        let normal = axis(p, y);
        let light = -(rot * normal).z;
        if light < 0.002 {
            continue;
        }
        let u = V::new(y.cos(), 0., y.sin());
        let v = normal.cross(&u);
        let screen = |point: V| {
            let s = rot * point;
            c - vec2(s.x, s.y) * 29.
        };
        let quad = [
            normal - u - v,
            normal + u - v,
            normal + u + v,
            normal - u + v,
        ]
        .map(screen);
        let hovered = pointer.is_some_and(|m| inside(quad, m));
        if hovered {
            choice = Some((p, y, label));
        }
        let fill = Color32::from_rgb(61, 94, 115).gamma_multiply(0.58 + 0.42 * light);
        painter.add(Shape::convex_polygon(
            quad.to_vec(),
            if hovered { MINT } else { fill },
            Stroke::new(1.2, Color32::from_rgb(175, 204, 216)),
        ));
        if light > 0.47 {
            painter.text(
                screen(normal),
                Align2::CENTER_CENTER,
                label,
                FontId::proportional(if light > 0.8 { 14. } else { 11. }),
                if hovered {
                    Color32::BLACK
                } else {
                    Color32::WHITE
                },
            );
        }
    }
    // Snap to the next orthogonal view even when exactly one face is visible.
    let forward = rot.inverse() * (-V::z());
    let yaw = forward.x.atan2(-forward.z);
    let pitch = (-forward.y).clamp(-1., 1.).asin();
    for (d, p, y, name) in [
        (Vec2::UP, (pitch - Q).max(-Q), yaw, "Tilt up"),
        (Vec2::DOWN, (pitch + Q).min(Q), yaw, "Tilt down"),
        (Vec2::LEFT, 0., yaw + Q, "Left"),
        (Vec2::RIGHT, 0., yaw - Q, "Right"),
    ] {
        let center = c + d * 56.;
        let hit = pointer.is_some_and(|m| m.distance(center) < 11.);
        if hit {
            choice = Some((p, y, name));
        }
        let t = d.rot90() * 5.;
        painter.add(Shape::convex_polygon(
            vec![center + d * 4., center - d * 3. + t, center - d * 3. - t],
            if hit {
                MINT
            } else {
                Color32::from_rgb(184, 210, 222)
            },
            Stroke::NONE,
        ));
    }
    let iso = c + vec2(51., -51.);
    let hit = pointer.is_some_and(|m| m.distance(iso) < 15.);
    if hit {
        choice = Some((-0.6154797, -PI / 4., "Isometric"));
    }
    painter.circle_filled(
        iso,
        14.,
        if hit {
            MINT
        } else {
            Color32::from_rgb(32, 57, 68)
        },
    );
    painter.text(
        iso,
        Align2::CENTER_CENTER,
        "ISO",
        FontId::proportional(10.),
        if hit { Color32::BLACK } else { MINT },
    );
    if response.clicked() {
        return choice.map(|(p, y, _)| (p, y));
    }
    response.on_hover_text(format!(
        "{}  /  Drag to orbit",
        choice.map_or("View cube", |v| v.2)
    ));
    None
}
#[test]
fn snap_facing_and_hit() {
    for (_, p, y) in FACES {
        let rot = Rotation3::from_axis_angle(&V::x_axis(), p)
            * Rotation3::from_axis_angle(&V::y_axis(), y);
        assert!((rot * axis(p, y) + V::z()).norm() < 1e-5);
    }
    let q = Rect::from_min_max(pos2(0., 0.), pos2(10., 10.));
    let shape = [
        q.left_top(),
        q.left_bottom(),
        q.right_bottom(),
        q.right_top(),
    ];
    assert!(inside(shape, q.center()));
    assert!(!inside(shape, pos2(20., 20.)));
}
