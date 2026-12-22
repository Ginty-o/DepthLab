//! Static-only comparison. Keep this analysis separate from the live map.
use super::{Model, Point, Preview, Rectified, Result, load_stack, tracking};
use depthlab_stereo::{H, W};
use std::{
    io::{BufWriter, Write},
    path::Path,
};

#[derive(Clone, Copy)]
struct Hit {
    point: Point,
    z: f32,
    d: f32,
}
type Field = Vec<Option<Hit>>;

fn checked(m: &Model, gpu: &mut [Preview; 2], pair: &Rectified) -> Result<Field> {
    let mut field = vec![None; W * H];
    for pass in gpu {
        let pts = pass.borrowed(m, pair)?;
        for (point, xyz) in pts.iter().zip(tracking::rectified(m, &pts)) {
            let i = m.ray_index(point).ok_or("Missing ray")?;
            assert!(field[i].is_none());
            field[i] = Some(Hit {
                point: *point,
                z: xyz.z,
                d: 660. * m.baseline as f32 / xyz.z,
            });
        }
    }
    Ok(field)
}

// Combine two stationary stereo hypotheses only on the same ray.
// A conflict vetoes both. Neither source is an independent ground truth.
fn combine(a: &Field, b: &Field) -> Field {
    assert_eq!(a.len(), b.len());
    a.iter()
        .zip(b)
        .map(|(&x, &y)| match (x, y) {
            (Some(x), Some(y)) if (x.d - y.d).abs() > 0.5 => None,
            (Some(x), Some(y)) => Some(if x.point.confidence >= y.point.confidence {
                x
            } else {
                y
            }),
            _ => x.or(y),
        })
        .collect()
}

// The disparity threshold alone permits hundreds of millimeters at range.
// Use the widest separation including the mean, without changing the live map.
fn bounded(z: f32, a: f32, b: f32) -> bool {
    (z - a).abs() <= 50. && (z - b).abs() <= 50. && (a - b).abs() <= 50.
}

#[test]
fn reject_inconsistent_ranges() {
    assert!(bounded(1500., 1490., 1510.));
    assert!(!bounded(7000., 6965., 7040.));
    assert!(!bounded(7000., 7100., 7110.));
    let hit = |d, confidence| {
        Some(Hit {
            point: Point {
                xyz: [0., 0., 1000.],
                intensity: 1,
                confidence,
            },
            d,
            z: 1000.,
        })
    };
    let a = vec![hit(10., 0.9), hit(10., 0.9), None];
    let b = vec![hit(10.6, 0.95), hit(10.2, 0.95), hit(11., 0.8)];
    let c = combine(&a, &b);
    assert!(c[0].is_none());
    assert_eq!(c[1].unwrap().d, 10.2);
    assert_eq!(c[2].unwrap().d, 11.);
}

fn trial(m: &Model, gpu: &mut [Preview; 2], input: &Path, first: usize, dir: &Path) -> Result<()> {
    let before = load_stack(m, input, first - 10)?;
    let lit = load_stack(m, input, first)?;
    let after = load_stack(m, input, first + 10)?;
    let mut runs = Vec::new();
    for r in [0..7, 0..3, 3..7] {
        let off = Rectified::stationary_mean(&before[r.clone()])?;
        let on = Rectified::stationary_mean(&lit[r.clone()])?;
        let post = Rectified::stationary_mean(&after[r])?;
        let pattern = on.clone().illuminated_difference(&off);
        let blank = post.clone().illuminated_difference(&off);
        let a = checked(m, gpu, &off)?;
        let b = checked(m, gpu, &on)?;
        let c = checked(m, gpu, &pattern)?;
        let e = checked(m, gpu, &post)?;
        let f = checked(m, gpu, &blank)?;
        let hybrid = combine(&a, &b);
        let control = combine(&a, &e);
        runs.push([a, b, c, e, f, hybrid, control]);
    }
    std::fs::create_dir(dir)?;
    let mut table = BufWriter::new(std::fs::File::create_new(dir.join("samples.csv"))?);
    writeln!(table, "source,ray,z_mm,d_px,first3_mm,last4_mm,repeat")?;
    for (j, name) in [
        "before",
        "lit",
        "difference",
        "after",
        "off_difference",
        "hybrid",
        "off_union",
    ]
    .into_iter()
    .enumerate()
    {
        let mut stable = 0;
        let mut bins = [0; 4];
        let mut limited = Vec::new();
        let mut far = 0;
        let mut central = Vec::new();
        let mut checked = 0;
        for (i, item) in runs[0][j].iter().enumerate() {
            let Some(h) = item else { continue };
            checked += 1;
            let a = runs[1][j][i];
            let b = runs[2][j][i];
            let repeat = matches!((a,b),(Some(l),Some(r)) if super::repeatable(h.d,l.d,r.d));
            writeln!(
                table,
                "{name},{i},{},{},{},{},{}",
                h.z,
                h.d,
                a.map_or(f32::NAN, |p| p.z),
                b.map_or(f32::NAN, |p| p.z),
                u8::from(repeat)
            )?;
            if repeat {
                stable += 1;
                if let (Some(l), Some(r)) = (a, b)
                    && bounded(h.z, l.z, r.z)
                {
                    limited.push(h.point);
                    far += usize::from(h.z >= 6000.);
                }
                bins[[1400., 3000., 6000.].partition_point(|v| *v <= h.z)] += 1;
                let x = (i % W) as f32 - 384.;
                let y = (i / W) as f32 - 316.;
                if x.hypot(y) < 33. {
                    central.push(h.z);
                }
            }
        }
        central.sort_unstable_by(f32::total_cmp);
        let median = central.get(central.len() / 2).copied().unwrap_or(f32::NAN);
        println!(
            "{name} checked {checked} stable {} bins {bins:?} central {} median {median:.1} mm",
            stable,
            central.len()
        );
        println!(
            "{name} within 50 mm {} incl {far} beyond 6 m",
            limited.len()
        );
        if !limited.is_empty() && matches!(name, "lit" | "hybrid" | "difference" | "before") {
            depthlab_stereo::export(&dir.join(format!("{name}.ply")), &limited)?;
        }
    }
    table.flush()?;
    Ok(())
}

#[test]
#[ignore = "private stationary flash data and GPU"]
fn compare_stationary_ir() -> Result<()> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let m = crate::depth::model(&root)?;
    let out = std::env::var_os("DEPTHLAB_IR_COMPARISON")
        .ok_or("Set DEPTHLAB_IR_COMPARISON to a fresh directory")?;
    let out = Path::new(&out);
    std::fs::create_dir(out)?;
    let mut gpu = [Preview::hallway()?, Preview::hallway_interleaved()?];
    for (name, first) in [("hall176", 19), ("room176a", 18), ("room176b", 18)] {
        println!("{name}");
        trial(
            &m,
            &mut gpu,
            &root.join("local").join(name).join("ep83.bin"),
            first,
            &out.join(name),
        )?;
    }
    Ok(())
}
