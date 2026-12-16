//! Sparse local signed-distance reconstruction from oriented measurements.
//! Distances within the field are expressed in pitch units. No device access.
use nalgebra::Vector3;
use std::collections::HashMap;
mod dual;
#[cfg(test)]
mod tests;
mod topology;
type V = Vector3<f32>;
type Key = [i32; 3];

#[derive(Clone, Copy)]
pub struct Surfel {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub confidence: f32,
}
impl Surfel {
    /// A missing normal carries weaker line-of-sight evidence only.
    pub fn from_ray(
        eye: [f32; 3],
        position: [f32; 3],
        normal: Option<[f32; 3]>,
        confidence: f32,
    ) -> Option<Self> {
        let ray = (V::from(eye) - V::from(position)).try_normalize(1e-6)?;
        let (n, c) = match normal {
            Some(measured) => {
                let n = V::from(measured);
                ((n * 0.4 + ray * 0.6).try_normalize(1e-6)?, confidence)
            }
            None => (ray, confidence * 0.45),
        };
        Some(Self {
            position,
            normal: n.into(),
            confidence: c,
        })
    }
}
#[derive(Default, Clone, Copy)]
struct Layer {
    n: V,
    sum: f32,
    sq: f32,
    weight: f32,
    count: u32,
    last: u32,
}
impl Layer {
    fn distance(&self) -> f32 {
        self.sum / self.weight.max(1e-9)
    }
    fn accepts(&self, n: V, d: f32) -> bool {
        self.weight > 0.
            && self.n.dot(&n) > 0.45 * self.n.norm()
            && (self.distance() - d).abs() < 1.2
    }
    fn add(&mut self, n: V, d: f32, w: f32, frame: u32) {
        if self.last == frame {
            return;
        }
        self.n += w * n;
        self.sum += w * d;
        self.sq += w * d * d;
        self.weight += w;
        self.count += 1;
        self.last = frame;
    }
}
#[derive(Default)]
struct Node {
    layers: [Layer; 2],
    free: u32,
}
impl Node {
    fn value(&self) -> Option<(f32, V, f32)> {
        let [a, b] = self.layers;
        let (a, b) = if a.weight >= b.weight { (a, b) } else { (b, a) };
        if a.count < 3
            || a.weight < 0.7
            || self.free > 4 + 2 * a.count
            || b.weight > a.weight * 0.85
        {
            return None;
        }
        let d = a.distance();
        let scatter = (a.sq / a.weight - d * d).max(0.);
        if scatter > 0.55 {
            return None;
        }
        let n = a.n.try_normalize(1e-6)?;
        let q = (a.weight / (a.weight + 2. + b.weight)) / (1. + scatter);
        Some((d, n, q))
    }
}
pub struct Field {
    pitch: f32,
    nodes: HashMap<Key, Node>,
    limit: usize,
    frame: u32,
}
pub struct Output {
    pub vertices: Vec<V>,
    pub faces: Vec<[usize; 3]>,
    pub confidence: Vec<f32>,
    pub nodes: usize,
    pub competing: usize,
    pub coarsened: usize,
}
impl Field {
    pub fn new(pitch: f32, mib: u32) -> Result<Self, &'static str> {
        if !(0.05..=4.).contains(&pitch) || !(1..=1024).contains(&mib) {
            return Err("invalid pitch or memory budget");
        }
        Ok(Self {
            pitch,
            nodes: HashMap::new(),
            limit: mib as usize * 1048576 / 256,
            frame: 0,
        })
    }
    pub fn integrate(&mut self, eye: [f32; 3], samples: &mut [Surfel]) -> Result<(), &'static str> {
        self.frame = self.frame.checked_add(1).ok_or("too many frames")?;
        let eye = V::from(eye);
        if !eye.iter().all(|x| x.is_finite()) {
            return Err("invalid eye");
        }
        // One vote per layer per frame. High confidence rays have priority.
        samples.sort_unstable_by(|a, b| b.confidence.total_cmp(&a.confidence));
        for s in samples.iter() {
            if !(0.1..=1.).contains(&s.confidence) {
                continue;
            }
            let p = V::from(s.position) / self.pitch;
            let n = V::from(s.normal);
            if !p.iter().all(|x| x.abs() < 1e6) || !(0.99..=1.01).contains(&n.norm()) {
                continue;
            }
            let Some(ray) = (eye / self.pitch - p).try_normalize(1e-6) else {
                continue;
            };
            if n.dot(&ray) < 0.15 {
                continue;
            }
            let base = p.map(|x| x.round() as i32);
            for z in -1..=1 {
                for y in -1..=1 {
                    for x in -1..=1 {
                        let k = base + Vector3::new(x, y, z);
                        let offset = k.cast::<f32>() - p;
                        let d = offset.dot(&n);
                        let radius = offset.norm_squared() - d * d;
                        if radius > 1.35 || d.abs() > 1.4 {
                            continue;
                        }
                        let w = s.confidence / (1. + radius + 0.4 * d * d);
                        if self.nodes.len() >= self.limit {
                            return Err(
                                "sparse node budget reached, increase pitch or reduce crop",
                            );
                        }
                        let cell = self.nodes.entry(k.into()).or_default();
                        let index = cell
                            .layers
                            .iter()
                            .position(|l| l.accepts(n, d))
                            .or_else(|| cell.layers.iter().position(|l| l.count == 0));
                        if let Some(j) = index {
                            cell.layers[j].add(n, d, w, self.frame);
                        }
                    }
                }
            }
        }
        // Vote only along measured sight lines in front of returns, once per view.
        let mut seen = std::collections::HashSet::new();
        for s in samples.iter().filter(|s| {
            (0.75..=1.).contains(&s.confidence) && s.normal.iter().all(|x| x.is_finite())
        }) {
            let p = V::from(s.position) / self.pitch;
            if !p.iter().all(|x| x.abs() < 1e6) {
                continue;
            }
            let Some(ray) = (eye / self.pitch - p).try_normalize(1e-6) else {
                continue;
            };
            for step in [3., 5., 7.] {
                let key: Key = (p + ray * step).map(|x| x.round() as i32).into();
                if let Some(node) = self.nodes.get_mut(&key)
                    && seen.insert(key)
                {
                    node.free += 1;
                }
            }
        }
        Ok(())
    }
    pub fn extract(self, adaptive: bool) -> Result<Output, &'static str> {
        dual::extract(self, adaptive)
    }
}
