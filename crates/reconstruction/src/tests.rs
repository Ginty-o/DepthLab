use super::*;

fn slab(adaptive: bool) -> Output {
    let mut field = Field::new(0.2, 16).unwrap();
    for side in [-1., 1.] {
        for _ in 0..12 {
            let mut points = vec![];
            for i in -15..=15 {
                for j in -15..=15 {
                    if (-3..=3).contains(&i) {
                        continue;
                    }
                    points.push(Surfel {
                        position: [i as f32 * 0.2, j as f32 * 0.2, side * 1.05],
                        normal: [0., 0., side],
                        confidence: 1.,
                    });
                }
            }
            field.integrate([0., 0., side * 300.], &mut points).unwrap();
        }
    }
    field.extract(adaptive).unwrap()
}
#[test]
fn adaptive_slab_holes_and_winding() {
    let fixed = slab(false);
    let out = slab(true);
    assert!(out.coarsened > 0 && out.faces.len() < fixed.faces.len());
    for side in [-1., 1.] {
        assert!(out.vertices.iter().filter(|p| p.z * side > 1.).count() > 100);
    }
    for v in &out.vertices {
        assert!((v.z.abs() - 1.05).abs() < 0.01 && v.x.abs() > 0.4);
    }
    let mut edges = HashMap::new();
    for &face in &out.faces {
        let [a, b, c] = face.map(|i| out.vertices[i]);
        assert!((b - a).cross(&(c - a)).z * a.z > 0.);
        assert!(a.x * b.x > 0. && a.x * c.x > 0.);
        for i in 0..3 {
            let mut key = [face[i], face[(i + 1) % 3]];
            key.sort();
            *edges.entry(key).or_insert(0) += 1;
        }
    }
    assert!(edges.values().all(|&n| n <= 2));
}
#[test]
fn repeated_rays_do_not_vote_twice() {
    let mut f = Field::new(0.25, 1).unwrap();
    let s = Surfel {
        position: [0., 0., 1.],
        normal: [0., 0., -1.],
        confidence: 1.,
    };
    f.integrate([0.; 3], &mut [s; 200]).unwrap();
    assert!(f.nodes.values().all(|n| n.layers[0].count == 1));
    assert!(f.extract(true).is_err());
    assert!(Field::new(f32::NAN, 1).is_err());
}
#[test]
fn ambiguous_and_unsupported_surfaces_abstain() {
    let mut cell = Node::default();
    for i in 1..=8 {
        cell.layers[0].add(V::z(), 0., 1., i);
    }
    assert!(cell.value().is_some());
    cell.free = 40;
    assert!(cell.value().is_none());
    cell.free = 0;
    for i in 1..=8 {
        cell.layers[1].add(-V::z(), 0., 1., i);
    }
    assert!(cell.value().is_none());
}
