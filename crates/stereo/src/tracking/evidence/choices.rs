//! Competing corrections live in the odometry coordinate frame so that
//! evidence can accumulate across different camera positions.
use super::*;

#[derive(Clone, Copy)]
pub(super) struct Vote {
    pub delta: Pose,
    pub count: usize,
    pub rms: f32,
}
#[derive(Default, Clone)]
pub(super) struct Choices(Vec<(u32, Pose)>);
#[derive(Default)]
pub(super) enum Decision {
    #[default]
    Unknown,
    Unresolved,
    Verified(Vote),
}

fn compatible(a: Pose, b: Pose, p: V) -> bool {
    a.rotation.angle_to(&b.rotation) < 0.035 && (transform(a, p) - transform(b, p)).norm() < 4.
}
impl Choices {
    pub fn choose(&mut self, tick: u32, pivot: V, votes: &[Vote], blind: bool) -> Decision {
        self.0.retain(|(old, _)| tick.wrapping_sub(*old) <= 30000);
        if votes.is_empty() {
            return Decision::Unknown;
        }
        let mut groups: Vec<(Vote, usize, bool)> = vec![];
        for vote in votes {
            if let Some(g) = groups
                .iter_mut()
                .find(|(v, _, _)| compatible(v.delta, vote.delta, pivot))
            {
                g.1 += 1;
                continue;
            }
            let seen = self
                .0
                .iter()
                .any(|&(old, p)| old != tick && compatible(p, vote.delta, pivot));
            groups.push((*vote, 1, seen));
        }
        groups.sort_by_key(|(_, n, seen)| std::cmp::Reverse(n + usize::from(*seen)));
        let (best, n, seen) = groups[0];
        let distance = (transform(best.delta, pivot) - pivot).norm();
        let big = distance > 18. || best.delta.rotation.angle() > 0.075;
        let split = groups.get(1).is_some_and(|(_, other, confirmed)| {
            other + usize::from(*confirmed) >= n + usize::from(seen)
        });
        if (split
            && groups.iter().any(|(v, _, _)| {
                (transform(v.delta, pivot) - transform(best.delta, pivot)).norm() > 9.
                    || v.delta.rotation.angle_to(&best.delta.rotation) > 0.055
            }))
            || (n == 1 && (blind || (!seen && big && best.count < 16)))
        {
            // Only fresh observations can resolve an ambiguity. Never install
            // alternatives as new reference geometry.
            self.0 = groups
                .iter()
                .take(4)
                .map(|(v, _, _)| (tick, v.delta))
                .collect();
            return Decision::Unresolved;
        }
        self.0.clear();
        Decision::Verified(best)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn at(x: f32) -> Vote {
        Vote {
            delta: Pose::translation(x, 0., 0.),
            count: 12,
            rms: 0.4,
        }
    }
    #[test]
    fn repeated_surface_waits_for_distinct_evidence() {
        let mut votes = Choices::default();
        let p = V::new(12., 8., 300.);
        let a = at(15.);
        let b = at(-40.);
        assert!(matches!(
            votes.choose(1, p, &[a, b], false),
            Decision::Unresolved
        ));
        assert!(matches!(
            votes.choose(300, p, &[a, b], false),
            Decision::Unresolved
        ));
        assert!(matches!(
            votes.choose(600, p, &[], false),
            Decision::Unknown
        ));
        let Decision::Verified(chosen) = votes.choose(7100, p, &[b], false) else {
            panic!("no resolution")
        };
        assert_eq!(chosen.delta, b.delta);
        assert!(votes.0.is_empty());
    }
    #[test]
    fn big_corrections_expire_and_blind_returns_need_two_anchors() {
        let mut votes = Choices::default();
        let p = V::new(1., 1., 320.);
        let a = at(140.);
        for t in [10, 10, 40000] {
            assert!(matches!(
                votes.choose(t, p, &[a], false),
                Decision::Unresolved
            ));
        }
        assert!(matches!(
            votes.choose(45000, p, &[a], true),
            Decision::Unresolved
        ));
        assert!(matches!(
            votes.choose(46000, p, &[a, at(141.)], true),
            Decision::Verified(_)
        ));
    }
    #[test]
    fn orientation_alias_cannot_win_on_position_alone() {
        let p = V::new(0., 0., 300.);
        let mut b = at(0.);
        b.delta = Pose::new(V::zeros(), V::z() * 0.08);
        assert!(matches!(
            Choices::default().choose(250, p, &[at(0.), b], false),
            Decision::Unresolved
        ));
    }
}
