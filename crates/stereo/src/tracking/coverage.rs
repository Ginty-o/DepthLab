//! Adaptive, disposable point preview. Never feeds tracking or the reconstruction.
use super::{Model, Point, Pose, V};
use std::collections::HashMap;
type Key = [i32; 3];
const COARSE: f32 = 2.;
const DETAIL: f32 = 0.60;
const DISPLAY: usize = 200_000;

#[derive(Clone, Copy, Default)]
struct Cell {
    mean: V,
    weight: f32,
    // Weighted trace of the within-cell position covariance in squared mm.
    variance: f32,
    confidence: f32,
    intensity: f32,
    last: u64,
    hits: u16,
    misses: u16,
    refined: u64,
}
impl Cell {
    fn add(&mut self, world: V, p: Point, w: f32, frame: u64) {
        if self.last == frame {
            return;
        }
        let alpha = w / (self.weight + w);
        let d = world - self.mean;
        self.mean += d * alpha;
        self.variance = (1. - alpha) * (self.variance + alpha * d.norm_squared());
        self.confidence += alpha * (p.confidence - self.confidence);
        self.intensity += alpha * (p.intensity as f32 - self.intensity);
        self.weight = (self.weight + w).min(125.);
        self.hits = self.hits.saturating_add(1);
        self.last = frame;
    }
    fn strong(&self, fine: bool) -> bool {
        let min = if fine || self.confidence < 0.85 { 4 } else { 3 };
        self.hits >= min
            && self.misses <= self.hits / 3
            && self.variance < if fine { 0.21 } else { 1.9 }
    }
    fn check(&mut self, z: f32, s: &Ray) {
        // A foreground occluder cannot disprove the hidden surface.
        if s.n >= 3 && s.max - s.min < 4. && s.min - z > 14. {
            self.misses = self.misses.saturating_add(1)
        }
    }
    fn point(&self, m: &Model) -> Point {
        Point {
            xyz: (m.axes.cast::<f32>() * self.mean).into(),
            confidence: self.confidence,
            intensity: self.intensity.round() as u8,
        }
    }
}
#[derive(Clone, Default)]
struct Layer {
    index: HashMap<Key, usize>,
    slots: Vec<(Key, Cell)>,
    hand: usize,
}
impl Layer {
    fn insert(&mut self, key: Key, frame: u64, limit: usize) -> Option<&mut Cell> {
        let i = if let Some(&i) = self.index.get(&key) {
            i
        } else {
            let i = if self.slots.len() < limit {
                self.slots.push((key, Cell::default()));
                self.slots.len() - 1
            } else {
                // A bounded clock pass protects the current view and stable history.
                let i = (0..5).find_map(|_| {
                    let pos = self.hand;
                    self.hand = (self.hand + 1) % limit;
                    let c = &self.slots[pos].1;
                    let age = frame - c.last;
                    (age > if c.strong(false) { 420 } else { 10 }).then_some(pos)
                })?;
                self.index.remove(&self.slots[i].0);
                self.slots[i] = (key, Cell::default());
                i
            };
            self.index.insert(key, i);
            i
        };
        Some(&mut self.slots[i].1)
    }
}
#[derive(Default, Clone, Copy)]
struct Ray {
    min: f32,
    max: f32,
    n: u16,
}
impl Ray {
    fn add(&mut self, z: f32) {
        if self.n == 0 || self.min > z {
            self.min = z;
        }
        self.max = self.max.max(z);
        self.n = self.n.saturating_add(1)
    }
}
fn bin(p: V) -> Option<usize> {
    if p.z <= 0. {
        return None;
    }
    let x = (165. * p.x / p.z + 96.).floor() as i32;
    let y = (165. * p.y / p.z + 79.).floor() as i32;
    ((0..192).contains(&x) && (0..158).contains(&y)).then_some((x + y * 192) as usize)
}
fn key(p: V, pitch: f32) -> Key {
    p.map(|x| (x / pitch).round() as i32).into()
}
#[derive(Default, Clone)]
pub struct Coverage {
    coarse: Layer,
    detail: Layer,
    frame: u64,
}
impl Coverage {
    /// Reproduce the E151 audit before temporal support and display thinning.
    pub fn samples(m: &Model, pose: Pose, cloud: &[V], far: f32) -> impl Iterator<Item = [f32; 3]> {
        let r = m.axes.cast::<f32>();
        cloud
            .iter()
            .step_by(4)
            .filter(move |p| p.z <= far)
            .map(move |&p| (r * (pose * p + pose.translation.vector)).into())
    }
    pub fn sizes(&self) -> [usize; 2] {
        [self.coarse.slots.len(), self.detail.slots.len()]
    }
    pub fn observe(&mut self, m: &Model, pose: Pose, points: &[Point], far: f32) -> Vec<Point> {
        self.frame += 1;
        let now = self.frame;
        let axes = m.axes.transpose().cast::<f32>();
        let mut depth = vec![Ray::default(); 192 * 158];
        let mut fresh = Vec::new();
        for (i, &p) in points.iter().enumerate() {
            let local = axes * V::from(p.xyz);
            if !(local.z > 0. && local.z <= far && p.confidence >= 0.72 && p.confidence <= 1.) {
                continue;
            }
            if let Some(h) = bin(local) {
                depth[h].add(local.z)
            }
            if !(i + now as usize).is_multiple_of(2) {
                continue;
            }
            let world = pose * local + pose.translation.vector;
            let sigma =
                local.z.powi(2) / (660. * m.baseline as f32) * (0.12 + 0.9 * (1. - p.confidence));
            let risk = if p.intensity <= 5 || p.intensity >= 249 {
                0.25
            } else {
                1.
            };
            let w = risk / (sigma * sigma + 0.04);
            let Some(cell) = self.coarse.insert(key(world, COARSE), now, 210_000) else {
                continue;
            };
            cell.add(world, p, w, now);
            if now < 4 && i % 4 < 2 {
                fresh.push(cell.point(m));
            }
            if cell.hits >= 3
                && local.z < 410.
                && risk == 1.
                && p.confidence >= 0.80
                && (local.z < 340. || cell.variance > 0.32)
                && let Some(detail) = self.detail.insert(key(world, DETAIL), now, 290_000)
            {
                detail.add(world, p, w, now);
                if detail.strong(true) {
                    cell.refined = now;
                }
            }
        }
        if now < 4 {
            return fresh;
        }
        let inv = pose.inverse();
        let mut out = Vec::with_capacity(DISPLAY);
        for (layer, fine, cap) in [
            (&mut self.detail, true, 130_000),
            (&mut self.coarse, false, DISPLAY),
        ] {
            // Test one eighth of the cache per update. Storage and rendering are separate.
            let from = out.len();
            let mut eligible = 0u64;
            for (i, (_, cell)) in layer.slots.iter_mut().enumerate() {
                if cell.last != now && (i + now as usize).is_multiple_of(8) {
                    let q = inv * cell.mean + inv.translation.vector;
                    if let Some(h) = bin(q) {
                        cell.check(q.z, &depth[h]);
                    }
                }
                if !cell.strong(fine) || (!fine && cell.refined > 0 && now - cell.refined < 10) {
                    continue;
                }
                eligible += 1;
                if out.len() < cap {
                    out.push(cell.point(m));
                } else {
                    // Deterministic reservoir, independent of frame number.
                    let h = (eligible.wrapping_mul(0x9e3779b97f4a7c15) >> 32) % eligible;
                    if h < ((cap - from) as u64) {
                        out[from + h as usize] = cell.point(m);
                    }
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn point(confidence: f32) -> Point {
        Point {
            xyz: [0., 0., 300.],
            confidence,
            intensity: 75,
        }
    }
    #[test]
    fn provisional_and_confidence() {
        let mut c = Cell::default();
        for _ in 0..50 {
            c.add(V::zeros(), point(0.81), 1., 1);
        }
        assert_eq!(c.hits, 1);
        assert!(!c.strong(false));
        for i in 2..=5 {
            c.add(V::x() * 0.4, point(0.97), 4., i);
        }
        assert!(c.strong(true) && c.mean.x > 0.36 && c.mean.x < 0.4);
        assert!(c.confidence > 0.9 && c.confidence < 0.97 && c.variance > 0.);
    }
    #[test]
    fn visibility_is_directional() {
        let mut c = Cell::default();
        for i in 1..=5 {
            c.add(V::zeros(), point(0.95), 1., i);
        }
        for d in [260., 300., 330.] {
            let mut ray = Ray::default();
            for _ in 0..3 {
                ray.add(d);
            }
            for _ in 0..5 {
                c.check(300., &ray);
            }
            assert_eq!(c.strong(false), d <= 300.);
        }
    }
    #[test]
    fn clock_replaces_stale_cells_without_coarsening() {
        let mut layer = Layer::default();
        for i in 0..4 {
            layer.insert([i, 0, 0], 1, 4).unwrap().last = 1;
        }
        assert!(layer.insert([4, 0, 0], 5, 4).is_none());
        assert!(layer.insert([4, 0, 0], 40, 4).is_some());
        assert_eq!(layer.index.len(), 4);
        assert_eq!(layer.slots.len(), 4);
    }
}
