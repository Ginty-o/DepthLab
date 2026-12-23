//! Fit finite patches, preserving oblique walls. No Manhattan prior.
use nalgebra::{Matrix3, Vector3};
mod floor;
pub type V = Vector3<f32>;
#[derive(Clone, Debug)]
pub struct Plane {
    pub n: V,
    pub d: f32,
    pub horizontal: bool,
    pub spread: f32,
    pub occupied: f32,
    pub extent: [f32; 2],
    pub center: V,
}
impl Plane {
    pub fn signed(&self, p: V) -> f32 {
        p.dot(&self.n) - self.d
    }
}
pub struct Survey {
    pub up: V,
    pub right: V,
    pub forward: V,
    pub planes: Vec<Plane>,
    pub level: Option<f32>,
    pub local_floor: Option<floor::Patch>,
    pub ceiling: Option<f32>,
    pub spans: Vec<f32>,
}
fn percentile(a: &mut [f32], n: usize) -> f32 {
    let k = n * (a.len() - 1) / 100;
    *a.select_nth_unstable_by(k, f32::total_cmp).1
}
fn sample(cloud: &[V], n: V, d: f32, t: f32) -> Vec<V> {
    cloud
        .iter()
        .copied()
        .filter(|p| (n.dot(p) - d).abs() < t)
        .collect()
}
fn next(cloud: &[V], up: V) -> Option<Plane> {
    if cloud.len() < 100 {
        return None;
    }
    let mut seed = 137u64;
    let mut point = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
        cloud[((seed >> 32) as usize) % cloud.len()]
    };
    let mut best = 0;
    let mut n = V::zeros();
    let mut d = 0.;
    let stride = cloud.len().div_ceil(2500);
    // Gravity axes give cheaper hypotheses for small patches that rarely
    // win a three-point draw. Refine with the actual measured plane below.
    for trial in 0..950 {
        let p = point();
        let u = point() - p;
        let v = point() - p;
        let axis = match trial {
            0..600 => u.cross(&v).try_normalize(40000.),
            600..850 => u.cross(&up).try_normalize(300.),
            _ => Some(up),
        };
        let Some(a) = axis else {
            continue;
        };
        if (0.14..0.99).contains(&a.dot(&up).abs()) {
            continue;
        }
        let b = a.dot(&p);
        let hits = cloud
            .iter()
            .step_by(stride)
            .filter(|p| (a.dot(*p) - b).abs() < 22.)
            .count();
        if hits > best {
            best = hits;
            n = a;
            d = b;
        }
    }
    if best < 30 || n.norm() < 0.9 {
        return None;
    }
    let mut center = V::zeros();
    for width in [32., 24., 20.] {
        let pts = sample(cloud, n, d, width);
        if pts.len() < 90 {
            return None;
        }
        center = pts.iter().copied().sum::<V>() / pts.len() as f32;
        let mut cov = Matrix3::zeros();
        for p in pts {
            let v = p - center;
            cov += v * v.transpose();
        }
        let eig = cov.symmetric_eigen();
        n = eig.eigenvectors.column(eig.eigenvalues.imin()).into_owned();
        if n.dot(&center) < 0. {
            n = -n;
        }
        d = n.dot(&center);
    }
    let horizontal = n.dot(&up).abs() > 0.99;
    let pts = sample(cloud, n, d, 20.);
    if pts.is_empty() {
        return None;
    }
    let x = if horizontal {
        n.cross(&V::x())
            .try_normalize(0.3)
            .unwrap_or_else(|| n.cross(&V::z()).normalize())
    } else {
        n.cross(&up).try_normalize(0.01)?
    };
    let span = |axis: V| {
        let mut v: Vec<_> = pts.iter().map(|p| axis.dot(p)).collect();
        percentile(&mut v, 97) - percentile(&mut v, 3)
    };
    let mut r: Vec<_> = pts.iter().map(|p| (n.dot(p) - d).abs()).collect();
    // A line crossing disconnected objects can score well against point
    // counts. Require support across the 2-D footprint of the candidate.
    let mut counts = std::collections::HashMap::<[i32; 2], usize>::new();
    let y = n.cross(&x);
    for p in &pts {
        let k = [
            (p.dot(&x) / 120.).floor() as i32,
            (p.dot(&y) / 120.).floor() as i32,
        ];
        *counts.entry(k).or_default() += 1;
    }
    let occupied = counts.values().filter(|&&c| c >= 3).count() as f32 * 14400.;
    Some(Plane {
        occupied,
        n,
        d,
        horizontal,
        spread: percentile(&mut r, 50),
        extent: [span(x), span(n.cross(&x))],
        center,
    })
}
impl Survey {
    pub fn measured(mesh: &[V], recovered: &[V], up: V) -> Self {
        let mut points: Vec<_> = mesh
            .iter()
            .step_by(mesh.len().div_ceil(40000).max(1))
            .copied()
            .collect();
        // Balance by source. A dense chair must not swamp sparse wall returns.
        points.extend(
            recovered
                .iter()
                .step_by(recovered.len().div_ceil(40000).max(1))
                .copied(),
        );
        let mut survey = Self::fit(points, up);
        if survey.level.is_none()
            && let Some(patch) = floor::candidate(recovered, up)
        {
            survey.level = Some(patch.height);
            survey.local_floor = Some(patch);
        }
        survey
    }

    pub fn fit(mut points: Vec<V>, up: V) -> Self {
        let mut heights: Vec<_> = points.iter().map(|v| up.dot(v)).collect();
        let (low, high) = if heights.is_empty() {
            (0., 0.)
        } else {
            (percentile(&mut heights, 3), percentile(&mut heights, 97))
        };
        let mut planes = Vec::new();
        for _ in 0..14 {
            let Some(p) = next(&points, up) else { break };
            points.retain(|&v| p.signed(v).abs() > 37.);
            let [w, h] = p.extent;
            if w < 460.
                || h < 460.
                || w * h < 460000.
                || p.spread > 12.
                || p.occupied < w * h * 0.21
                || (!p.horizontal && p.n.dot(&up).abs() > 0.10)
            {
                continue;
            }
            if planes
                .iter()
                .any(|q: &Plane| p.n.dot(&q.n) > 0.995 && q.signed(p.center).abs() < 75.)
            {
                continue;
            }
            planes.push(p);
        }
        let forward = planes
            .iter()
            .find(|p| !p.horizontal)
            .map_or(V::z(), |p| p.n);
        let right = forward
            .cross(&up)
            .try_normalize(0.1)
            .unwrap_or_else(|| V::x().cross(&up).normalize());
        let forward = up.cross(&right);
        let height = |p: &&Plane| up.dot(&p.center);
        let horizontal = planes
            .iter()
            .filter(|p| p.horizontal && p.extent[0] * p.extent[1] > 1_000_000.);
        let level = horizontal
            .clone()
            .filter(|p| height(p) < -450. && height(p) < low + 140.)
            .map(|p| up.dot(&p.center))
            .min_by(f32::total_cmp);
        let ceiling = horizontal
            .filter(|p| height(p) > 450. && height(p) > high - 140.)
            .map(|p| up.dot(&p.center))
            .max_by(f32::total_cmp);
        let mut spans = vec![];
        for (i, p) in planes.iter().enumerate() {
            if p.horizontal {
                continue;
            }
            for q in &planes[..i] {
                if !q.horizontal && p.n.dot(&q.n) < -0.999 {
                    let v = p.center - q.center;
                    if v.dot(&up).abs() + 200. < (p.extent[1] + q.extent[1]) * 0.5
                        && v.dot(&up.cross(&p.n)).abs() + 200. < (p.extent[0] + q.extent[0]) * 0.5
                    {
                        spans.push(v.dot(&(p.n - q.n).normalize()).abs());
                    }
                }
            }
        }
        Self {
            up,
            right,
            forward,
            planes,
            level,
            local_floor: None,
            ceiling,
            spans,
        }
    }
    pub fn flat(&self, p: V) -> [f32; 2] {
        [p.dot(&self.right), -p.dot(&self.forward)]
    }
    pub fn walls(&self, z: f32, points: &[V]) -> Vec<[[f32; 2]; 2]> {
        let mut lines = vec![];
        for plane in self.planes.iter().filter(|p| !p.horizontal) {
            let n = plane.n;
            let t = self.up.cross(&n).normalize();
            let h = n - self.up * n.dot(&self.up);
            let base = self.up * z + h * ((plane.d - z * self.up.dot(&n)) / h.norm_squared());
            let mut x: Vec<_> = points
                .iter()
                .filter(|&&p| (p.dot(&self.up) - z).abs() < 125. && plane.signed(p).abs() < 27.)
                .map(|p| p.dot(&t))
                .collect();
            x.sort_by(f32::total_cmp);
            for chunk in x.chunk_by(|a, b| b - a < 115.) {
                if chunk.len() >= 8 && chunk[chunk.len() - 1] - chunk[0] > 250. {
                    lines.push([
                        self.flat(base + t * chunk[0]),
                        self.flat(base + t * chunk[chunk.len() - 1]),
                    ]);
                }
            }
        }
        lines
    }
}
#[test]
fn rotated_room_preserves_clear_spans_and_door() {
    let q = nalgebra::UnitQuaternion::from_scaled_axis(V::new(0.2, 0.5, -0.4));
    let mut points = vec![];
    for i in -40..=40 {
        for j in -30..=30 {
            let (x, y) = (i as f32 * 50., j as f32 * 40.);
            let noise = ((i * 11 + j * 31) % 7) as f32;
            for s in [-1., 1.] {
                points.push(q * V::new(x, 1200. * s + noise, y));
                if s < 0. || x.abs() > 400. {
                    points.push(q * V::new(x, y, s * 1500. + noise));
                }
            }
        }
    }
    let survey = Survey::fit(points.clone(), q * V::y());
    assert_eq!(survey.planes.len(), 4);
    assert!((survey.spans[0] - 3000.).abs() < 4.);
    assert!((survey.ceiling.unwrap() - survey.level.unwrap() - 2400.).abs() < 4.);
    assert_eq!(survey.walls(0., &points).len(), 3);
}

#[test]
#[ignore = "Private Room mesh with saved support and gravity"]
fn room_survey_replay() -> depthlab_usb::Result<()> {
    let path = std::path::PathBuf::from(std::env::var_os("DEPTHLAB_SURVEY").unwrap());
    let mesh = crate::fair::read_viewer(&path)?;
    let meta = super::finish::metadata::Data::read(&path, mesh.vertices.len())
        .ok_or("room data missing")?;
    let up = meta.up.ok_or("no gravity")?;
    let v: Vec<_> = mesh
        .vertices
        .iter()
        .zip(&meta.support)
        .filter_map(|(&p, &n)| (n >= 2).then_some(p))
        .collect();
    println!(
        "mesh {} supported {} points {}",
        mesh.vertices.len(),
        v.len(),
        meta.recovered.len()
    );
    for s in [
        Survey::measured(&v, &[], up),
        Survey::measured(&v, &meta.recovered, up),
    ] {
        println!(
            "height {:?} ceiling {:?} spans {:?}",
            s.level, s.ceiling, s.spans
        );
        println!("local floor {:?}", s.local_floor);
        for p in &s.planes {
            println!(
                "{} {:?} center height {:.1} occupied {:.2} m2 spread {:.1} normal {:?}",
                if p.horizontal { "H" } else { "V" },
                p.extent,
                p.center.dot(&up),
                p.occupied * 1e-6,
                p.spread,
                p.n
            );
        }
    }
    Ok(())
}
