use super::*;
pub const ACTIVE: Color32 = Color32::from_rgb(77, 223, 210);
pub fn paint(ui: &mut Ui, a: &App) {
    let size = ui.available_size();
    let scale = (size.x / 960.).min(size.y / 600.);
    let (full, _) = ui.allocate_exact_size(size, Sense::hover());
    let rect = Rect::from_center_size(full.center(), vec2(960., 600.) * scale);
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 4., Color32::from_rgb(13, 22, 32));
    if let Some(t) = &a.texture {
        p.image(
            t.id(),
            rect,
            Rect::from_min_max(Pos2::ZERO, pos2(1., 1.)),
            Color32::WHITE,
        );
    }
    if (a.feed.is_none() && !a.replay) || a.ending || a.index == 15 {
        return;
    }
    let c = rect.center();
    let font = FontId::proportional(16. * scale);
    let radius = |z: f64| scale * (a.rig.lenses[2][0] * 51. / z) as f32;
    let slot = a.coverage.nearest(
        a.last
            .as_ref()
            .and_then(|r| r.range(&a.rig))
            .unwrap_or(375.),
    );
    for i in a.coverage.remaining() {
        let z = DEPTH[i];
        let r = radius(z);
        let inner = radius(z + BAND);
        let outer = radius(z - BAND);
        p.circle_stroke(
            c,
            (inner + outer) * 0.5,
            (
                outer - inner,
                Color32::from_rgba_unmultiplied(10, 215, 192, 65),
            ),
        );
        let color = if i == slot {
            ACTIVE
        } else {
            Color32::from_rgb(55, 196, 184)
        };
        p.circle_stroke(c, r, (if i == slot { 5. } else { 3. }, color));
        let theta = (i as f32 - 1.) * 0.40;
        let pos = c + vec2(theta.cos(), theta.sin()) * r;
        p.rect_filled(
            Rect::from_center_size(pos, vec2(38., 21.) * scale),
            3.,
            Color32::from_black_alpha(212),
        );
        p.text(
            pos,
            Align2::CENTER_CENTER,
            format!("{z:.0}"),
            font.clone(),
            color,
        );
    }
    let mut status = format!(
        "{}   /   Nearest ≈ {:.0} mm",
        PASSES[a.index / 3],
        DEPTH[slot]
    );
    if let Some(read) = &a.last {
        for &[u, v] in &read.views[2] {
            let mark = rect.min + vec2((1919. - u) as f32, (1199. - v) as f32) * (scale * 0.5);
            p.circle_filled(mark, 3. * scale, Color32::YELLOW);
        }
        if let Some(pose) = read.pose {
            let [x, y] = relative_tilt(pose);
            let [a0, b0] = a.coverage.reference();
            let (x, y) = (x - a0, y - b0);
            let pass = a.index / 3;
            let [dx, dy] = angles(pass);
            let origin = rect.min + vec2(91., 126.) * scale;
            let unit = 3.1 * scale;
            p.rect_filled(
                Rect::from_center_size(origin, vec2(145., 160.) * scale),
                8.,
                Color32::from_black_alpha(205),
            );
            let half = |d: f64| {
                if pass == 0 {
                    12.
                } else if d == 0. {
                    8.
                } else {
                    5.
                }
            };
            let target = origin + vec2(dy.signum() as f32, dx.signum() as f32) * 11. * unit;
            let target = if pass == 0 {
                origin
            } else if dx == 0. {
                pos2(target.x, origin.y)
            } else {
                pos2(origin.x, target.y)
            };
            let zone = Rect::from_center_size(target, vec2(half(dy), half(dx)) * unit * 2.);
            p.rect_stroke(zone, 2., (2., ACTIVE), StrokeKind::Inside);
            p.circle_filled(origin, 2., Color32::WHITE);
            p.circle_filled(
                origin + vec2(y as f32, x as f32).clamp(Vec2::splat(-18.), Vec2::splat(18.)) * unit,
                5. * scale,
                Color32::YELLOW,
            );
            p.text(
                origin + vec2(0., 66.) * scale,
                Align2::CENTER_CENTER,
                "Tilt",
                font.clone(),
                Color32::WHITE,
            );
            status.push_str(&format!(
                "    •    Now ≈ {:.0} mm    •    Pitch {x:+.1}°    Yaw {y:+.1}°",
                pose[5]
            ));
        } else if let Some(z) = read.range(&a.rig) {
            status.push_str(&format!(
                "    •    Estimated ≈ {z:.0} mm    •    Align all cameras"
            ));
        }
        if let Some(z) = read.range(&a.rig) {
            p.circle_stroke(
                c,
                radius(z).min(rect.height() * 0.48),
                (3.5, Color32::YELLOW),
            );
        }
    }
    let bar = Rect::from_min_size(rect.min, vec2(rect.width(), 36. * scale));
    p.rect_filled(bar, 0., Color32::from_black_alpha(212));
    p.text(
        bar.center(),
        Align2::CENTER_CENTER,
        status,
        font.clone(),
        Color32::WHITE,
    );
    let base = Rect::from_min_size(
        rect.left_bottom() - vec2(0., 38. * scale),
        vec2(rect.width(), 38. * scale),
    );
    p.rect_filled(base, 0., Color32::from_black_alpha(214));
    p.text(base.center(),Align2::CENTER_CENTER,"Any teal ring works    •    Yellow tracks distance    •    Keep the whole board visible    •    Ambient",font,Color32::WHITE);
}
