//! Bounded scan-to-map recovery. Coarse depth views are for retrieval only.
//! Generate a fresh depth reference in the proposed camera frame from
//! overlapping registered clouds, including surfaces seen in different views.
use super::*;

const LIMIT: usize = 96;
const RECENT: usize = 12;
const STEP: usize = 6;
const WIDTH: usize = W.div_ceil(STEP);
const HEIGHT: usize = (H / 2).div_ceil(STEP);
pub(super) struct Sketch {
    depth: Vec<f32>,
    mean: V,
}
fn cell(i: usize) -> usize {
    i % W / STEP + (i / W / STEP) * WIDTH
}
impl Sketch {
    pub(super) fn build(points: &[V]) -> Self {
        let mut depth = vec![0.; WIDTH * HEIGHT];
        for &v in points {
            if let Some(i) = project(v) {
                let z = &mut depth[cell(i)];
                if *z == 0. || v.z < *z {
                    *z = v.z;
                }
            }
        }
        Self {
            depth,
            mean: center(points),
        }
    }
    fn score(&self, points: &[V], pose: Pose) -> usize {
        points
            .iter()
            .step_by(points.len().div_ceil(128).max(1))
            .filter(|&&v| {
                let q = transform(pose, v);
                project(q).is_some_and(|i| (self.depth[cell(i)] - q.z).abs() < 5.)
            })
            .count()
    }
}

fn distance(a: Pose, b: Pose) -> f32 {
    (a.translation.vector - b.translation.vector).norm_squared()
        + (a.rotation.angle_to(&b.rotation) * 220.).powi(2)
}
pub(super) fn make_room(keys: &mut VecDeque<Arc<Key>>) {
    if keys.len() < LIMIT {
        return;
    }
    // Keep the start, a recent window and geometrically distinct older views.
    let mut best = (f32::MAX, 1);
    for i in 1..keys.len() - RECENT {
        for j in 0..keys.len() {
            if i == j {
                continue;
            }
            let d = distance(keys[i].pose, keys[j].pose);
            if d < best.0 {
                best = (d, i);
            }
        }
    }
    keys.remove(best.1);
}

#[path = "retrieval.rs"]
mod retrieval;
pub(super) use retrieval::Pyramid;
fn registered_view(a: &Atlas, points: &[V], seed: Pose) -> Option<Reference> {
    let mut ranked = Vec::new();
    for k in &a.keys {
        let relative = k.pose.inverse() * seed;
        if relative.rotation.angle() > 1.25 {
            continue;
        }
        let score = k.sketch.as_ref()?.score(points, relative);
        if score >= 20 {
            ranked.push((score, k, relative.inverse()));
        }
    }
    if ranked.len() < 2 {
        return None;
    }
    ranked.sort_by_key(|&(n, _, _)| std::cmp::Reverse(n));
    let mut grid = vec![V::zeros(); N];
    // Average reobservations on the same layer without merging occlusions.
    let mut counts = vec![0_u8; N];
    for (_, key, delta) in ranked.into_iter().take(4) {
        for &p in &key.cloud {
            let q = transform(delta, p);
            if let Some(i) = project(q) {
                if counts[i] == 0 || q.z < grid[i].z - 3. {
                    grid[i] = q;
                    counts[i] = 1;
                } else if (grid[i].z - q.z).abs() <= 3. && counts[i] < 6 {
                    counts[i] += 1;
                    let d = (q - grid[i]) / counts[i] as f32;
                    grid[i] += d;
                }
            }
        }
    }
    grid.retain(|v| v.z > 0.);
    let view = Reference::build(&grid, seed, true);
    (view.constraint.0 > 0.01).then_some(view)
}

fn refine(t: &Tracker, points: &[V], seed: Pose, spin: Option<[f32; 3]>) -> Option<Fix> {
    let view = registered_view(&t.atlas, points, seed)?;
    let (local, support, rms) = view.fit(points, Pose::identity(), true, true, true)?;
    let pose = seed * local;
    if rms > 1.0
        || local.rotation.angle() > 0.035
        || local.translation.vector.norm() > 10.
        || !view.corroborates(points, local)
        || t.heading_conflict(pose)
    {
        return None;
    }
    // A new take has no one-frame motion bound relative to the old camera.
    if !t.restarting && t.failures == 1 {
        let delta = t.last.inverse() * pose;
        if delta.translation.vector.norm() > 14.
            || spin.is_some_and(|v| (delta.rotation.scaled_axis() - V::from(v)).norm() > 0.035)
        {
            return None;
        }
    }
    Some(Fix { pose, support, rms })
}

pub(super) fn recover(t: &Tracker, points: &[V], spin: Option<[f32; 3]>) -> Option<Fix> {
    let a = &t.atlas;
    if a.keys.len() < 2 {
        return None;
    }
    let grid = a.occupancy.get_or_init(|| Arc::new(Pyramid::build(a)));
    let seeds = grid.search(t, points);
    let &(score, seed) = seeds.first()?;
    if score < 145 {
        return None;
    }
    let best = refine(t, points, seed, spin);
    // A similar score at a distinct location may indicate repeated geometry.
    if let Some(&(_, other)) = seeds
        .iter()
        .find(|&&(n, p)| n * 4 >= score * 3 && distance(p, seed) > 15. * 15.)
        && let Some(b) = refine(t, points, other, spin)
    {
        if let Some(ref f) = best
            && distance(f.pose, b.pose) > 8. * 8.
        {
            return None;
        }
        return Some(b);
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    fn key(points: &[V], pose: Pose) -> Arc<Key> {
        let cloud: Vec<_> = points
            .iter()
            .map(|&v| transform(pose.inverse(), v))
            .collect();
        Arc::new(Key {
            pose,
            sketch: Some(Sketch::build(&cloud)),
            cloud,
            features: vec![],
            normalized: vec![],
            templates: vec![],
        })
    }
    fn scene() -> Vec<V> {
        super::super::super::markerless_tests::terrain()
            .into_iter()
            .map(|v| v + V::new(32., 0., 0.))
            .collect()
    }
    fn atlas(points: &[V]) -> Tracker {
        let mut t = Tracker {
            recovery: Recovery::Map,
            failures: 40,
            lost: 40,
            accepted: 50,
            ..Default::default()
        };
        for x in [-10., 0., 10.] {
            t.atlas
                .keys
                .push_back(key(points, Pose::translation(x, 0., 0.)));
        }
        t
    }
    #[test]
    fn aligned_depth_recovers_without_image_features_or_motion_history() {
        let surface = scene();
        let mut t = atlas(&surface);
        let truth = Pose::new(V::new(2., -1., 1.), V::new(0.002, 0., 0.003));
        let query: Vec<_> = surface
            .iter()
            .enumerate()
            .filter(|(i, _)| i % 5 != 0)
            .map(|(_, v)| transform(truth.inverse(), *v))
            .collect();
        t.last = Pose::translation(150., 0., 0.);
        t.reference = Some(Reference::new(&[], t.last));
        let blank = Rectified(vec![0.; W * H], vec![0.; W * H]);
        let fix = t.natural(&query, &blank, 96., None).unwrap();
        assert_eq!(t.return_stats(), (0, 1));
        assert_eq!((t.accepted, t.failures), (51, 0));
        let error = truth.inverse() * fix.pose;
        assert!(
            error.translation.vector.norm() < 0.5 && error.rotation.angle() < 0.003,
            "{error:?}"
        );
    }
    #[test]
    fn recovered_take_resets_motion_but_retains_overlapping_map() {
        let surface = scene();
        let mut t = atlas(&surface);
        t.atlas.heading = Some(nalgebra::UnitQuaternion::from_scaled_axis(V::new(
            0., 0., 0.2,
        )));
        t.last = Pose::translation(150., 0., 0.);
        t.reference = Some(Reference::new(&[], t.last));
        t.new_take();
        assert!(t.atlas.heading.is_none());
        assert!(recover(&t, &[], None).is_none());
        let blank = Rectified(vec![0.; W * H], vec![0.; W * H]);
        let fix = t.natural(&surface, &blank, 96., None).unwrap();
        assert_eq!(t.return_stats(), (0, 1));
        assert!(fix.pose.translation.vector.norm() < 0.5);
    }
    #[test]
    fn rotation_conflict_blocks_return_until_the_gyro_chain_expires() {
        let surface = scene();
        let mut t = atlas(&surface);
        t.atlas.heading = Some(nalgebra::UnitQuaternion::from_scaled_axis(V::new(
            0., 0., 0.08,
        )));
        assert!(t.heading_conflict(Pose::identity()));
        assert!(recover(&t, &surface, None).is_none());
        t.failures = 161;
        assert!(!t.heading_conflict(Pose::identity()));
        assert!(recover(&t, &surface, None).is_some());
        assert_eq!(t.accepted, 50);
    }

    #[test]
    fn held_out_depth_can_veto_a_convincing_cloud() {
        let mut surface = scene();
        let t = atlas(&surface);
        for q in surface.iter_mut().skip(8).step_by(17) {
            *q *= 1.08;
        }
        assert!(recover(&t, &surface, None).is_none());
        assert_eq!(t.accepted, 50);
    }

    #[test]
    fn ambiguous_copies_and_single_planes_are_not_locations() {
        let surface = scene();
        let mut t = atlas(&surface);
        let mut other = atlas(&surface);
        for k in &mut other.atlas.keys {
            Arc::get_mut(k).unwrap().pose.translation.vector.x += 450.;
        }
        t.atlas.keys.extend(other.atlas.keys);
        assert!(recover(&t, &surface, None).is_none());
        let plane: Vec<_> = surface.iter().map(|v| v * (300. / v.z)).collect();
        assert!(recover(&atlas(&plane), &plane, None).is_none());
        assert!(recover(&atlas(&surface), &plane, None).is_none());
    }
    #[test]
    fn eviction_protects_unique_older_locations_and_recent_views() {
        let mut keys = VecDeque::new();
        for i in 0..LIMIT + 32 {
            make_room(&mut keys);
            let x = if i == 1 { 500. } else { i as f32 };
            keys.push_back(key(&[], Pose::translation(x, 0., 0.)));
        }
        assert_eq!(keys.len(), LIMIT);
        assert_eq!(keys[0].pose, Pose::identity());
        assert_eq!(keys[1].pose.translation.vector.x, 500.);
        assert!(
            keys.iter()
                .rev()
                .take(RECENT)
                .enumerate()
                .all(|(i, k)| k.pose.translation.vector.x == (LIMIT + 31 - i) as f32)
        );
    }
}
