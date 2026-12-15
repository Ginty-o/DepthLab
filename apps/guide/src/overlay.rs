use super::*;
pub const ACTIVE: Color32 = Color32::from_rgb(77, 223, 210);
pub fn paint(ui: &mut Ui, a: &App) {
    let size = ui.available_size();
    let scale = (size.x / 960.).min(size.y / 600.).max(0.01);
    let (full, _) = ui.allocate_exact_size(size, Sense::hover());
    let rect = Rect::from_center_size(full.center(), vec2(960., 600.) * scale);
    let p = ui.painter_at(rect);
    let dark = Color32::from_black_alpha(210);
    p.rect_filled(rect, 5., Color32::from_rgb(13, 22, 32));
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
    let font = FontId::proportional(17. * scale);
    let c = rect.center();
    let radius = |z: f64| scale * (a.rig.lenses[2][0] * 48. / z) as f32;
    let fresh = a.last.as_ref().and_then(|v| v.pose).is_some();
    let last = a
        .tracked
        .filter(|(t, _)| a.replay || t.elapsed().as_secs_f32() < 0.45);
    let yellow = if fresh {
        Color32::YELLOW
    } else {
        Color32::from_rgba_unmultiplied(255, 230, 60, 110)
    };
    let current = last.map_or(0, |(_, p)| a.coverage.sector(p));
    let k = if a.index < 3 {
        0
    } else if current > 0 && a.coverage.counts()[current] < 3 {
        current
    } else {
        a.coverage.next()
    };
    let badge = rect.center_top() + vec2(0., 24.) * scale;
    p.rect_filled(
        Rect::from_center_size(badge, vec2(295., 34.) * scale),
        6.,
        dark,
    );
    let label = if a.index >= 3 && current != k {
        "Next"
    } else {
        "Tracking"
    };
    p.text(
        badge,
        Align2::CENTER_CENTER,
        format!("{label}   ·   {}   {}/3", PASSES[k], a.coverage.counts()[k]),
        font.clone(),
        ACTIVE,
    );
    {
        for i in a.coverage.remaining(k) {
            let (lo, hi) = Progress::bands(k)[i];
            let (r, s) = (radius(lo), radius(hi));
            p.circle_stroke(
                c,
                (r + s) * 0.5,
                (r - s, Color32::from_rgba_unmultiplied(30, 230, 202, 42)),
            );
            let r = radius(DEPTH[i]);
            p.circle_stroke(c, r, (3., ACTIVE));
            let angle = (i as f32 - 1.) * 0.45;
            let at = c + vec2(angle.cos(), angle.sin()) * r;
            p.rect_filled(Rect::from_center_size(at, vec2(76., 26.) * scale), 5., dark);
            p.text(
                at,
                Align2::CENTER_CENTER,
                ["Middle", "Far", "Near"][i],
                font.clone(),
                ACTIVE,
            );
        }
        if let Some(z) = a
            .last
            .as_ref()
            .and_then(|r| r.range(&a.rig))
            .or_else(|| last.map(|(_, p)| p[5]))
        {
            p.circle_stroke(c, radius(z).min(rect.height() * 0.47), (5., yellow));
        }
    }
    if a.index >= 3 {
        let origin = rect.min + vec2(120., 143.) * scale;
        p.rect_filled(
            Rect::from_center_size(origin, vec2(218., 218.) * scale),
            16.,
            dark,
        );
        let counts = a.coverage.counts();
        for (k, dir) in [
            (1, vec2(0., -1.)),
            (2, vec2(0., 1.)),
            (3, vec2(-1., 0.)),
            (4, vec2(1., 0.)),
        ] {
            let along = dir * scale;
            let cross = vec2(dir.y, -dir.x) * scale;
            let color = if counts[k] == 3 {
                Color32::from_rgb(81, 107, 115)
            } else {
                ACTIVE
            };
            let vertices = [
                origin + along * 24.,
                origin + along * 67. + cross * 43.,
                origin + along * 78.,
                origin + along * 67. - cross * 43.,
            ];
            p.add(Shape::convex_polygon(
                vertices.to_vec(),
                color.gamma_multiply(0.27),
                Stroke::new(1.5, color),
            ));
            for j in 0..3 {
                let pos = origin + along * 91. + cross * ((j as f32 - 1.) * 14.);
                p.circle_stroke(pos, 4. * scale, (1.5, color));
                if j < counts[k] {
                    p.circle_filled(pos, 4. * scale, Color32::LIGHT_GREEN);
                }
            }
        }
        p.circle_filled(origin, 3. * scale, Color32::WHITE);
        if let Some((_, pose)) = last {
            let [x, y] = a.coverage.offset(pose);
            let v = vec2(-y as f32, x as f32) * 4.;
            let point = origin + v.normalized() * v.length().min(81.) * scale;
            p.circle_filled(point, 9. * scale, Color32::BLACK);
            p.circle_filled(point, 7. * scale, yellow);
        }
    }
    let bar = Rect::from_min_size(
        rect.left_bottom() - vec2(0., 40. * scale),
        vec2(rect.width(), 40. * scale),
    );
    p.rect_filled(bar, 0., dark);
    let tip = if a.index < 3 {
        "Sweep once from near to far   •   Keep the board roughly square"
    } else {
        "Tilt toward any teal arm   •   Sweep through its rings   •   Switch arms anytime"
    };
    p.text(
        bar.center(),
        Align2::CENTER_CENTER,
        tip,
        font,
        Color32::WHITE,
    );
    if let Some(r) = &a.last {
        for (i, name) in ["Left", "Right", "Color"].iter().enumerate() {
            let at = rect.right_top() + vec2(-68., 75. + i as f32 * 30.) * scale;
            let count = r.hints[i].count;
            let color = if count < 40 {
                Color32::LIGHT_RED
            } else if r.errors[i] <= 1.8 {
                ACTIVE
            } else {
                Color32::YELLOW
            };
            p.rect_filled(
                Rect::from_center_size(at, vec2(116., 28.) * scale),
                4.,
                dark,
            );
            p.text(
                at,
                Align2::CENTER_CENTER,
                format!("{name} {count}/40"),
                FontId::monospace(15. * scale),
                color,
            );
        }
    }
    let at = rect.right_top() + vec2(-68., 31.) * scale;
    p.rect_filled(
        Rect::from_center_size(at, vec2(116., 40.) * scale),
        9.,
        dark,
    );
    let elapsed = a.first.map_or(0., |t| t.elapsed().as_secs_f32());
    p.text(
        at,
        Align2::CENTER_CENTER,
        format!("{elapsed:.1} s"),
        FontId::monospace(22. * scale),
        Color32::WHITE,
    );
}
