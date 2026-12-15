//! Causal model-to-frame refinement for offline Rapid keyframes.
use super::{Pose, Reference, V, graph::Key};
use crate::{Result, volume::Volume};

// Reserve every fifth ray for testing and charge for missing geometry.
fn cost(map: &Volume, p: Pose, test: &[V]) -> f32 {
    let mut total = 0.;
    for &v in test {
        let prior = map.predict(p, &[v]);
        total += prior.first().map_or(1.5, |q| (q.z - v.z).abs().min(1.5));
    }
    total / test.len().max(1) as f32
}
pub(super) fn refine(keys: &mut [Key], poses: &mut [Pose]) -> Result<String> {
    let mut map = Volume::new(1.)?;
    let mut updates = 0;
    let mut tried = 0;
    let mut gain = 0.;
    let mut previous = Pose::identity();
    let mut start = 0;
    for (i, k) in keys.iter_mut().enumerate() {
        let base = k.pose;
        let mut correction = Pose::identity();
        if i > 1 {
            let mut test = Vec::new();
            let mut train = Vec::new();
            for (j, &p) in k.points.iter().enumerate() {
                if j % 5 == 2 {
                    test.push(p)
                } else {
                    train.push(p)
                }
            }
            let predicted = map.predict(base, &train);
            if predicted.len() >= 4000 && predicted.len() * 3 >= train.len() {
                tried += 1;
                let reference = Reference::build(&predicted, Pose::identity(), true);
                if let Some((delta, _, e)) = reference.align(&train, Pose::identity())
                    && delta.translation.vector.norm() < 1.5
                    && delta.rotation.angle() < 0.006
                    && e < 0.8
                {
                    let proposal = base * delta;
                    let reduction = cost(&map, base, &test) - cost(&map, proposal, &test);
                    if reduction > 0.001 {
                        updates += 1;
                        gain += reduction;
                        k.pose = proposal;
                        correction = proposal * base.inverse();
                    }
                }
            }
        }
        if i > 0 {
            for (j, p) in poses[start + 1..=k.index].iter_mut().enumerate() {
                *p = previous.lerp_slerp(&correction, (j + 1) as f32 / (k.index - start) as f32)
                    * *p;
                p.rotation.renormalize();
            }
        }
        previous = correction;
        start = k.index;
        map.integrate(k.pose, &k.points)?;
    }
    Ok(format!(
        "model accepted {updates}/{tried}, summed held-out cost reduction {gain:.6}"
    ))
}
