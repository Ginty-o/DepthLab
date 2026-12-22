//! Offline end-to-end range fixture. Use the local lenses, both eyes,
//! independent sensor noise, and a textured target without near anchors.
use depthlab_calibration::{Rig, rotation, translation};
use depthlab_usb::{Result, recording};
use nalgebra::Vector3;
use std::path::Path;

fn field(r: &Rig, eye: usize, depth: f64, irregular: bool) -> Vec<u8> {
    let right = rotation(r.extrinsics[0]).inverse();
    let origin = right * -translation(r.extrinsics[0]);
    let x = origin.normalize();
    let y = (Vector3::z() + right * Vector3::z()).cross(&x).normalize();
    let z = x.cross(&y);
    let [fx, fy, cx, cy, k1, k2, p1, p2, k3] = r.lenses[eye];
    let mut image = vec![64u8; 1536 * 1263];
    for row in 200..1060 {
        for col in 250..1290 {
            let a = (col as f64 - cx) / fx;
            let b = (row as f64 + 1. - cy) / fy;
            let (mut u, mut v) = (a, b);
            for _ in 0..6 {
                let t = u * u + v * v;
                let radial = 1. + t * (k1 + t * (k2 + k3 * t));
                (u, v) = (
                    (a - 2. * p1 * u * v - p2 * (t + 2. * u * u)) / radial,
                    (b - p1 * (t + 2. * v * v) - 2. * p2 * u * v) / radial,
                );
            }
            let mut ray = Vector3::new(u, v, 1.);
            if eye == 1 {
                ray = right * ray;
            }
            let scale = 660. / ray.dot(&z);
            let u = scale * ray.dot(&x) + eye as f64 * 660. * origin.norm() / depth;
            let v = scale * ray.dot(&y);
            // Sum angled waves with unrelated spatial frequencies. Fade
            // to a flat surround before either cropped image boundary.
            let edge = ((175. - u.abs().max(v.abs())) / 15.).clamp(0., 1.);
            let u = if irregular {
                u + 3. * (0.09 * v + 0.07 * u).sin() + 1.5 * (0.23 * v - 0.11 * u).cos()
            } else {
                u
            };
            let signal = (0.48 * u + 0.25 * v).sin()
                + (0.77 * u - 0.47 * v).cos()
                + (0.29 * u - 0.61 * v).sin()
                + (0.91 * u + 0.04 * v).sin()
                + (0.14 * u + 0.13 * v).cos();
            image[row * 1536 + col] = (64. + edge * signal * 10.).round() as u8;
        }
    }
    image
}

#[test]
#[ignore = "Needs GPU and the local FAST calibration, no hardware"]
fn untracked_twenty_meter_recording() -> Result<()> {
    simulate(false)?;
    simulate(true)
}
fn simulate(irregular: bool) -> Result<()> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let rig = Rig::from_ccf(&root.join("local/e49/after/FAST"))?;
    let images = [
        field(&rig, 0, 20000., irregular),
        field(&rig, 1, 20000., irregular),
    ];
    let mut bytes = Vec::new();
    let mut seed = 143u32;
    for id in 1..=7u32 {
        for (eye, img) in images.iter().enumerate() {
            let mut packet = vec![0; 1941504 + eye];
            packet[..2].copy_from_slice(b"=@");
            packet[3] = 16 * eye as u8;
            packet[4..8].copy_from_slice(&id.to_be_bytes());
            packet[8..12].copy_from_slice(&(1941441u32 - eye as u32).to_be_bytes());
            packet[12..16].copy_from_slice(&(500 * id).to_be_bytes());
            packet[56..64].copy_from_slice(&[254, 1].repeat(4));
            for (dst, &src) in packet[1536..].iter_mut().zip(img) {
                seed = 1664525u32.wrapping_mul(seed).wrapping_add(1013904223);
                *dst = src + (seed >> 30) as u8 - 2;
            }
            bytes.extend(packet);
        }
    }
    let dir = root
        .join("local")
        .join(format!("range-test-{}", crate::layers::stamp()));
    std::fs::create_dir(&dir)?;
    let input = dir.join("target.dlfr");
    let out = dir.join("range.ply");
    let result = recording::import(&bytes[..], &input)?;
    assert_eq!(result.frames, [7, 7, 0]);
    let mut project = crate::project::Project::room();
    project.far = super::EXTENDED;
    project.add(&input)?;
    let (msg, scene, _) = crate::scan::build_project(&root, &project, &out, |_, _, _| Ok(()))?;
    assert!(scene.is_station() && scene.faces.is_empty());
    let reopened = crate::meshes::cloud(&out)?.unwrap();
    assert!(reopened.is_station());
    let m = crate::depth::model(&root)?;
    let (n, center) = super::aiming(&m, &reopened.points);
    let mut zs: Vec<_> = depthlab_stereo::tracking::rectified(&m, &reopened.points)
        .iter()
        .map(|p| p.z)
        .collect();
    let count = zs.len();
    zs.sort_unstable_by(f32::total_cmp);
    assert!(n > 5000 && n * 100 >= count * 98);
    println!(
        "{msg} / center {center:?} / p10 {:.1}, median {:.1}, p90 {:.1} mm",
        zs[count / 10],
        zs[count / 2],
        zs[count * 9 / 10]
    );
    assert!(zs[count / 10] > 19_000. && zs[count * 9 / 10] < 21_000.);
    // Repeated stripes can be ambiguous on the center ray.
    if irregular {
        assert!(center.is_some_and(|z| (z - 20_000.).abs() < 1000.));
    }
    for file in [input, out.with_extension("health.txt"), out] {
        std::fs::remove_file(file)?;
    }
    std::fs::remove_dir(dir)?;
    Ok(())
}
