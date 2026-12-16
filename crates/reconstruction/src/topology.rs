//! Prefer supported consistently oriented sheets to contradictory triangles.
use super::*;
use std::collections::HashSet;

fn root(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    i
}
pub(super) fn filter(faces: &mut Vec<[usize; 3]>, q: &[f32], vertices: &[V], fits: &[V]) {
    let quality = |&[a, b, c]: &[usize; 3]| {
        let n = (vertices[b] - vertices[a])
            .cross(&(vertices[c] - vertices[a]))
            .normalize();
        let agreement = n.dot(
            &(fits[a] + fits[b] + fits[c])
                .try_normalize(1e-9)
                .unwrap_or_default(),
        );
        (q[a] + q[b] + q[c]) * (1. + agreement).max(0.)
    };
    faces.sort_by_cached_key(|f| std::cmp::Reverse(quality(f).to_bits()));
    let mut used = HashSet::new();
    let mut parent: Vec<_> = (0..q.len()).collect();
    faces.retain(|&[a, b, c]| {
        let edges = [(a, b), (b, c), (c, a)];
        if edges.iter().any(|k| used.contains(k)) {
            return false;
        }
        for e in edges {
            used.insert(e);
        }
        let r = root(&mut parent, a);
        for i in [b, c] {
            let j = root(&mut parent, i);
            parent[j] = r;
        }
        true
    });
    // Exclude isolated specks. Keep genuinely small synthetic or cropped fixtures.
    if faces.len() > 1000 {
        let mut counts = vec![0usize; q.len()];
        for &[i, _, _] in faces.iter() {
            counts[root(&mut parent, i)] += 1;
        }
        faces.retain(|&[i, _, _]| counts[root(&mut parent, i)] >= 24);
    }
}
#[test]
fn keeps_best_two_opposed_edges() {
    let p = [V::zeros(), V::x(), V::y(), -V::y(), V::y() * 1.3];
    let mut f = vec![[0, 1, 4], [1, 0, 3], [0, 1, 2], [0, 1, 2]];
    filter(&mut f, &[1., 1., 1., 1., 0.1], &p, &[V::z(); 5]);
    assert_eq!(f.len(), 2);
    assert!(f.contains(&[0, 1, 2]) && f.contains(&[1, 0, 3]));
}
