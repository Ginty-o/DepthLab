//! Geometry operations in the original mesh coordinates. Display shading never enters a measurement.
use super::workbench::Geometry;
use eframe::egui::{Pos2, Rect, pos2};
use nalgebra::{Matrix4, Point3, Vector3};
use std::sync::Arc;
pub type V = Vector3<f32>;
pub const SELECTED: u8 = 1;
pub const REMOVED: u8 = 2;
pub fn project(m: &Matrix4<f32>, p: V, rect: Rect) -> Pos2 {
    let q = m.transform_point(&Point3::from(p));
    pos2(
        rect.center().x + q.x * rect.width() * 0.5,
        rect.center().y - q.y * rect.height() * 0.5,
    )
}
/// A double-sided ray cast with nearest positive hit.
pub fn pick(
    g: &Geometry,
    states: &[u8],
    m: &Matrix4<f32>,
    rect: Rect,
    mouse: Pos2,
    cut: [f32; 4],
) -> Option<(usize, V)> {
    let inv = m.try_inverse()?;
    let d = (mouse - rect.center()) / rect.size() * 2.;
    let ray = |z| inv.transform_point(&Point3::new(d.x, -d.y, z)).coords;
    let origin = ray(-1.);
    let dir = ray(1.) - origin;
    let mut closest = 1.;
    let mut hit = None;
    for (i, face) in g.faces.iter().enumerate() {
        if states[i] == REMOVED {
            continue;
        }
        let [a, b, c] = face.map(|k| g.at(k));
        let (e, f) = (b - a, c - a);
        let h = dir.cross(&f);
        let det = e.dot(&h);
        if det.abs() < 1e-8 {
            continue;
        }
        let r = origin - a;
        let u = r.dot(&h) / det;
        if !(0.0..=1.0).contains(&u) {
            continue;
        }
        let q = r.cross(&e);
        let v = dir.dot(&q) / det;
        if v < 0. || u + v > 1. {
            continue;
        }
        let t = f.dot(&q) / det;
        if t >= 0. && t < closest {
            let p = a + e * u + f * v;
            if p.dot(&V::from_column_slice(&cut[..3])) <= cut[3] {
                hit = Some((i, p));
                closest = t;
            }
        }
    }
    hit
}
pub fn component(g: &Geometry, flags: &[u8], seed: usize) -> Vec<bool> {
    let mut roots: Vec<u32> = (0..g.vertices.len() as u32).collect();
    fn root(p: &mut [u32], mut i: u32) -> u32 {
        while p[i as usize] != i {
            let r = p[p[i as usize] as usize];
            p[i as usize] = r;
            i = r;
        }
        i
    }
    for (f, &flag) in g.faces.iter().zip(flags) {
        if flag != REMOVED {
            let [a, b, c] = f.map(|i| root(&mut roots, i));
            roots[b as usize] = a;
            roots[c as usize] = a;
        }
    }
    let group = root(&mut roots, g.faces[seed][0]);
    g.faces
        .iter()
        .zip(flags)
        .map(|(f, &s)| s != REMOVED && root(&mut roots, f[0]) == group)
        .collect()
}
#[derive(Default)]
pub struct History {
    pub states: Arc<Vec<u8>>,
    before: Vec<Arc<Vec<u8>>>,
    after: Vec<Arc<Vec<u8>>>,
}
impl History {
    pub fn new(n: usize) -> Self {
        Self {
            states: Arc::new(vec![0; n]),
            ..Default::default()
        }
    }
    pub fn undoable(&self) -> bool {
        !self.before.is_empty()
    }
    pub fn redoable(&self) -> bool {
        !self.after.is_empty()
    }
    pub fn apply(&mut self, mut f: impl FnMut(usize, u8) -> u8) -> bool {
        let next: Vec<_> = self
            .states
            .iter()
            .enumerate()
            .map(|(i, &v)| if v == REMOVED { REMOVED } else { f(i, v) })
            .collect();
        if next == *self.states || next.iter().all(|&t| t == REMOVED) {
            return false;
        }
        let count = (80_000_000 / next.len().max(1)).clamp(2, 24);
        if self.before.len() >= count {
            self.before.remove(0);
        }
        self.before
            .push(std::mem::replace(&mut self.states, Arc::new(next)));
        self.after.clear();
        true
    }
    pub fn step(&mut self, redo: bool) -> bool {
        let (from, to) = if redo {
            (&mut self.after, &mut self.before)
        } else {
            (&mut self.before, &mut self.after)
        };
        if let Some(v) = from.pop() {
            to.push(std::mem::replace(&mut self.states, v));
            true
        } else {
            false
        }
    }
}
pub fn section(g: &Geometry, flags: &[u8], axis: usize, level: f32) -> Vec<[V; 2]> {
    let mut lines = Vec::new();
    for (face, &s) in g.faces.iter().zip(flags) {
        if s == REMOVED {
            continue;
        }
        let t = face.map(|k| g.at(k));
        let mut pair = [V::zeros(); 2];
        let mut count = 0;
        for i in 0..3 {
            let (a, b) = (t[i], t[(i + 1) % 3]);
            if (a[axis] < level) != (b[axis] < level) {
                pair[count] = a + (b - a) * ((level - a[axis]) / (b[axis] - a[axis]));
                count += 1;
            }
        }
        if count == 2 && (pair[0] - pair[1]).norm_squared() > 1e-10 {
            lines.push(pair);
        }
    }
    lines
}
#[derive(Copy, Clone, PartialEq, Eq, Default)]
pub enum Measure {
    #[default]
    Distance,
    Diameter,
    Angle,
    Plane,
}
impl Measure {
    pub fn count(self) -> usize {
        match self {
            Self::Distance => 2,
            Self::Plane => 4,
            _ => 3,
        }
    }
    pub fn title(self) -> &'static str {
        match self {
            Self::Distance => "Distance",
            Self::Plane => "Plane offset",
            Self::Angle => "Angle",
            Self::Diameter => "Diameter",
        }
    }
    pub fn hint(self) -> &'static str {
        match self {
            Self::Distance => "Pick two endpoints",
            Self::Diameter => "Pick three points around a circle",
            Self::Angle => "Pick an endpoint, the corner, then the other endpoint",
            Self::Plane => "Pick three points on a plane, then a point above it",
        }
    }
    pub fn value(self, p: &[V]) -> Option<f32> {
        if p.len() != self.count() {
            return None;
        }
        if self == Self::Distance {
            return Some((p[1] - p[0]).norm());
        }
        let a = p[0] - p[1];
        let b = p[2] - p[1];
        let normal = a.cross(&b);
        let length = normal.norm();
        if a.norm() < 1e-5 || b.norm() < 1e-5 {
            return None;
        }
        if self == Self::Angle {
            return Some(length.atan2(a.dot(&b)).to_degrees());
        }
        if length < 1e-5 * a.norm() * b.norm() {
            return None;
        }
        if self == Self::Diameter {
            return Some(a.norm() * b.norm() * (a - b).norm() / length);
        }
        Some((p[3] - p[1]).dot(&normal).abs() / length)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn physical_units_and_singular_points() {
        let p = [
            V::new(3., 0., 0.),
            V::zeros(),
            V::new(0., 4., 0.),
            V::new(1., 1., -2.),
        ];
        assert_eq!(Measure::Distance.value(&p[..2]), Some(3.));
        assert_eq!(Measure::Diameter.value(&p[..3]), Some(5.));
        assert_eq!(Measure::Angle.value(&p[..3]), Some(90.));
        assert_eq!(Measure::Plane.value(&p), Some(2.));
        assert!(Measure::Diameter.value(&[V::zeros(); 3]).is_none());
    }
    #[test]
    fn edit_undo_branch_and_empty_protection() {
        let mut h = History::new(3);
        assert!(h.apply(|i, _| u8::from(i == 0)));
        assert!(h.apply(|_, v| v * 2));
        assert!(!h.apply(|_, _| REMOVED));
        assert!(h.step(false));
        assert!(h.step(true));
        assert_eq!(h.states[0], REMOVED);
        h.step(false);
        h.apply(|_, _| 0);
        assert!(!h.step(true));
    }
    #[test]
    fn picking_and_sections_respect_trimming() {
        let g = Geometry::fixture();
        let r = Rect::from_min_max(pos2(0., 0.), pos2(100., 100.));
        let hit =
            |flags: &[u8]| pick(&g, flags, &Matrix4::identity(), r, r.center(), [0.; 4]).unwrap();
        assert_eq!(hit(&[0, 0]).0, 0);
        assert_eq!(hit(&[REMOVED, 0]).0, 1);
        assert_eq!(component(&g, &[0, 0], 1), vec![false, true]);
        let cut = section(&g, &[REMOVED, 0], 1, 0.);
        assert_eq!(cut.len(), 1);
        assert!((cut[0][1] - cut[0][0]).norm() > 0.5);
    }
}
