//! Color features propose a second placement. Independent depth rays must
//! also agree at that placement before it can affect a published pose.
use super::choices::{Choices, Decision, Vote};
use super::*;
use crate::tracking::landmarks::View;
#[derive(Clone)]
struct Key {
    view: Arc<View>,
    pose: Pose,
    depth: Arc<Vec<f32>>,
}
struct Previous {
    tick: u32,
    pose: Pose,
    points: Vec<Point>,
    cloud: Vec<V>,
}

#[derive(Clone, Default)]
pub(super) struct Archive {
    keys: VecDeque<Key>,
    choices: Choices,
    previous: Option<Arc<Previous>>,
    pending: Option<(Key, bool)>,
}
fn supports(depth: &[f32], cloud: &[V], rel: Pose) -> bool {
    let mut hit = 0;
    let mut known = 0;
    let mut tiles = 0u16;
    for &p in cloud.iter().skip(8).step_by(17) {
        let q = transform(rel, p);
        let Some(j) = project(q) else { continue };
        let d = depth[j];
        if d <= 0. {
            continue;
        }
        known += 1;
        if (d - q.z).abs() < 2.5 {
            hit += 1;
            tiles |= 1 << ((j % W) * 4 / W + (j / W) * 4 / (H / 2) * 4);
        }
    }
    hit >= 36 && hit * 100 >= known * 60 && tiles.count_ones() >= 3
}
impl Archive {
    pub fn established(&self) -> bool {
        self.keys.len() >= 2
    }
    pub fn reset(&mut self) {
        self.previous = None;
        self.pending = None;
        self.choices = Choices::default();
    }
    pub fn check(
        &mut self,
        o: &Observation<'_>,
        pose: Pose,
        report: &mut Assessment,
        blind: bool,
        clock: super::FrameClock,
    ) -> Option<Decision> {
        self.pending = None;
        let (ct, y) = o.color?;
        let current = o.tick.abs_diff(ct) <= 25;
        if blind && !current {
            return None;
        }
        let (placed, points, cloud) = if current {
            (pose, o.points, o.cloud)
        } else {
            let old = self.previous.as_ref()?;
            if old.tick.abs_diff(ct) > 25 || !clock.consecutive(o.tick, old.tick) {
                return None;
            }
            (old.pose, old.points.as_slice(), old.cloud.as_slice())
        };
        let eye = o.model.view(Pose::identity());
        let view = View::extract(
            y,
            points.iter().zip(cloud).filter_map(|(q, v)| {
                let [x, y, _] = o.model.texture_pixel(&eye, q.xyz)?;
                Some([x, y, v.x, v.y, v.z, q.confidence])
            }),
        )?;
        if view.len() < 15 || view.coverage < 3 {
            return None;
        }
        let mut ranked: Vec<_> = self
            .keys
            .iter()
            .enumerate()
            .map(|(i, k)| {
                (
                    i,
                    (k.pose.translation.vector - placed.translation.vector).norm()
                        + 200. * k.pose.rotation.angle_to(&placed.rotation),
                )
            })
            .collect();
        ranked.sort_by(|a, b| a.1.total_cmp(&b.1));
        let mut votes = vec![];
        let pivot = transform(placed, center(cloud));
        for (i, k) in self.keys.iter().enumerate() {
            if !blind
                && i >= 6
                && i + 3 < self.keys.len()
                && !ranked.iter().take(12).any(|(j, _)| *j == i)
            {
                continue;
            }
            let Some(link) = view.retrieve(&k.view) else {
                continue;
            };
            let candidate = k.pose * link.transform;
            let d = candidate * placed.inverse();
            if !blind && ((transform(d, pivot) - pivot).norm() > 160. || d.rotation.angle() > 0.23)
            {
                continue;
            }
            if !supports(&k.depth, cloud, k.pose.inverse() * candidate) {
                continue;
            }
            votes.push(Vote {
                delta: d,
                count: link.pairs.len(),
                rms: link.rms,
            });
        }
        let mut depth = vec![0.; N];
        for &p in cloud {
            if let Some(j) = project(p) {
                depth[j] = p.z;
            }
        }
        self.pending = Some((
            Key {
                view: Arc::new(view),
                pose: placed,
                depth: Arc::new(depth),
            },
            current,
        ));
        report.color_links = votes.len();
        // A blind query proposes absolute poses. Never mix these with the
        // odometry-relative hypotheses retained between ordinary frames.
        // Delayed wireless RGB describes the previous, already decided pose.
        // Keep its measured links as evidence, never a veto on a newer frame.
        if !current && clock.wireless() {
            return Some(Decision::Unknown);
        }
        if blind {
            Some(Choices::default().choose(ct, pivot, &votes, true))
        } else {
            Some(self.choices.choose(ct, pivot, &votes, false))
        }
    }
    pub fn remember(&mut self, o: &Observation<'_>, pose: Pose, valid: bool, correction: Pose) {
        if let Some((mut k, current)) = self.pending.take()
            && valid
        {
            if current {
                k.pose = pose;
            } else {
                k.pose = correction * k.pose;
            }
            if self.keys.len() >= 112 {
                self.keys.remove(6);
            }
            self.keys.push_back(k);
        }
        self.previous = Some(Arc::new(Previous {
            tick: o.tick,
            pose,
            points: o.points.to_vec(),
            cloud: o.cloud.to_vec(),
        }));
    }
}

#[test]
fn depth_grid_rejects_a_false_camera_match() {
    let cloud: Vec<_> = (0..3000)
        .map(|i| {
            V::new(
                (i % 60) as f32 * 4. - 120.,
                (i / 60) as f32 * 4. - 100.,
                300.,
            )
        })
        .collect();
    let mut depth = vec![0.; N];
    for &p in &cloud {
        depth[project(p).unwrap()] = p.z;
    }
    assert!(supports(&depth, &cloud, Pose::identity()));
    assert!(!supports(&depth, &cloud, Pose::translation(0., 0., 20.)));
    assert!(!supports(&depth, &cloud[..128], Pose::identity()));
}
