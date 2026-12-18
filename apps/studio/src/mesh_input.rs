//! A dense mesh can take longer to draw than a short drag. Consume all
//! ordered pointer samples, including down and up in the same repaint.
use eframe::egui::*;

#[derive(Clone, Copy, PartialEq)]
enum Mode {
    Select,
    Orbit,
    Pan,
}
struct Drag {
    mode: Mode,
    button: PointerButton,
    start: Pos2,
    last: Pos2,
    moved: bool,
}
#[derive(Default)]
pub struct Gesture(Option<Drag>);
#[derive(Default)]
pub struct Motion {
    pub orbit: Vec2,
    pub pan: Vec2,
    pub selection: Option<(Pos2, Pos2)>,
}
impl Gesture {
    pub fn pending(&self) -> Option<Pos2> {
        self.0
            .as_ref()
            .filter(|d| d.mode == Mode::Select && d.moved)
            .map(|d| d.start)
    }
    pub fn read(&mut self, ui: &Ui, area: Rect, trim: bool) -> Motion {
        if !ui.is_enabled() {
            self.0 = None;
            return Motion::default();
        }
        let clip = area.intersect(ui.clip_rect());
        let events = ui.input(|i| {
            i.events
                .iter()
                .filter(|e| {
                    matches!(
                        e,
                        Event::PointerMoved(_)
                            | Event::PointerButton { .. }
                            | Event::PointerGone
                            | Event::WindowFocused(false)
                    )
                })
                .cloned()
                .collect::<Vec<_>>()
        });
        self.update(trim, area, &events, |p| {
            clip.contains(p) && ui.ctx().layer_id_at(p) == Some(ui.layer_id())
        })
    }
    fn update(
        &mut self,
        trim: bool,
        area: Rect,
        events: &[Event],
        can_begin: impl Fn(Pos2) -> bool,
    ) -> Motion {
        let mut out = Motion::default();
        for e in events {
            match *e {
                Event::PointerButton {
                    pos,
                    button,
                    pressed: true,
                    ..
                } if self.0.is_none() && can_begin(pos) => {
                    let cube = super::view_cube::area(area).contains(pos);
                    let mode = match button {
                        PointerButton::Middle => Mode::Pan,
                        PointerButton::Secondary if !trim && !cube => Mode::Pan,
                        PointerButton::Primary if trim && !cube => Mode::Select,
                        PointerButton::Primary | PointerButton::Secondary => Mode::Orbit,
                        _ => continue,
                    };
                    self.0 = Some(Drag {
                        mode,
                        button,
                        start: pos,
                        last: pos,
                        moved: false,
                    });
                }
                Event::PointerButton {
                    pos,
                    button,
                    pressed: false,
                    ..
                } if self.0.as_ref().is_some_and(|d| d.button == button) => {
                    self.advance(pos, &mut out);
                    if let Some(d) = self.0.take()
                        && d.moved
                        && d.mode == Mode::Select
                    {
                        out.selection = Some((d.start, pos));
                    }
                }
                Event::PointerMoved(p) => self.advance(p, &mut out),
                Event::PointerGone | Event::WindowFocused(false) => self.0 = None,
                _ => (),
            }
        }
        out
    }
    fn advance(&mut self, p: Pos2, out: &mut Motion) {
        let Some(d) = &mut self.0 else { return };
        if !d.moved && p.distance(d.start) < 5. {
            return;
        }
        d.moved = true;
        let delta = p - d.last;
        d.last = p;
        match d.mode {
            Mode::Pan => out.pan += delta,
            Mode::Orbit => out.orbit += delta,
            Mode::Select => (),
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn button(pos: Pos2, button: PointerButton, pressed: bool) -> Event {
        Event::PointerButton {
            pos,
            button,
            pressed,
            modifiers: Modifiers::NONE,
        }
    }
    #[test]
    fn fast_drag_routes_independently_of_render_rate() {
        let r = Rect::from_min_size(Pos2::ZERO, vec2(800., 600.));
        let p = pos2(205., 110.);
        let d = vec2(31., 54.);
        let drag = |p: Pos2, b, trim| {
            Gesture::default().update(
                trim,
                r,
                &[
                    button(p, b, true),
                    Event::PointerMoved(p + d * 0.5),
                    button(p + d, b, false),
                ],
                |_| true,
            )
        };
        let orbit = drag(p, PointerButton::Secondary, true);
        assert_eq!(orbit.orbit, d);
        assert!(orbit.selection.is_none());
        assert_eq!(
            drag(p, PointerButton::Primary, true).selection,
            Some((p, p + d))
        );
        assert_eq!(drag(p, PointerButton::Middle, true).pan, d);
        assert_eq!(drag(p, PointerButton::Secondary, false).pan, d);
        let cube = drag(
            super::super::view_cube::area(r).center(),
            PointerButton::Primary,
            true,
        );
        assert_eq!(cube.orbit, d);
        assert!(cube.selection.is_none());
    }
    #[test]
    fn focus_loss_cancels_and_small_moves_are_clicks() {
        let r = Rect::from_min_size(Pos2::ZERO, vec2(800., 600.));
        let p = r.center();
        let mut g = Gesture::default();
        let b = PointerButton::Primary;
        g.update(
            true,
            r,
            &[button(p, b, true), Event::PointerMoved(p + vec2(18., 0.))],
            |_| true,
        );
        assert_eq!(g.pending(), Some(p));
        assert!(
            g.update(
                true,
                r,
                &[Event::WindowFocused(false), button(p, b, false)],
                |_| true
            )
            .selection
            .is_none()
        );
        assert!(g.pending().is_none());
        assert!(
            g.update(
                true,
                r,
                &[button(p, b, true), button(p + Vec2::X, b, false)],
                |_| true
            )
            .selection
            .is_none()
        );
    }
}
