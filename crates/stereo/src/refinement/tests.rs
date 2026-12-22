use super::*;

fn sheet(n: usize) -> Vec<Camera> {
    (0..n)
        .map(|k| Camera {
            id: (k * 6) as u32,
            tick: (k * 1500) as u32,
            pose: Pose::translation(k as f64 * 0.16, 0., 0.),
        })
        .collect()
}
fn square(cams: &[Camera]) -> Graph<'_> {
    let mut links = vec![];
    for j in 1..cams.len() {
        for i in 0..j {
            let points = (0..24)
                .map(|k| {
                    let p = X::new((k % 6) as f64 * 32. - 92., (k / 6) as f64 * 25. - 36., 300.);
                    (transform(cams[i].pose, p), transform(cams[j].pose, p))
                })
                .collect();
            links.push(Link { i, j, points });
        }
    }
    Graph {
        cameras: cams,
        links,
    }
}

#[test]
fn joint_adjustment_recovers_known_slide_with_gyro_and_rejects_missing_evidence() {
    let cams = sheet(17);
    let rates = (0..=2 * 120 * 16)
        .map(|i| Rate {
            tick: i * 25 / 2,
            raw: [0; 3],
        })
        .collect::<Vec<_>>();
    let mut depth = vec![vec![300f32; crate::dense::HALF]; cams.len()];
    let solve = |z: &[Vec<f32>], rates: &[Rate]| {
        align(
            square(&cams),
            square(&cams),
            z,
            rates,
            &|| Ok(()),
            &mut |_| {},
        )
    };
    let solution = solve(&depth, &rates).unwrap();
    assert!(solution.color_metrics[1] < 0.01 && solution.ir_metrics[3] < 0.02);
    for p in &solution.corrected {
        assert!(p.translation.vector.norm() < 0.025);
    }
    assert!(solve(&depth, &[]).is_err());
    for z in &mut depth {
        z.fill(0.);
    }
    assert!(solve(&depth, &rates).is_err());
}

#[test]
fn perfect_input_is_never_claimed_as_improved() {
    let mut cams = sheet(8);
    for c in &mut cams {
        c.pose = Pose::identity();
    }
    let ids = (0..cams.len()).collect::<Vec<_>>();
    let p = vec![Pose::identity(); cams.len()];
    assert!(quality(&cams, &square(&cams).links, &ids, &p).is_err());
    assert!(
        align(
            square(&cams),
            square(&cams),
            &[],
            &[],
            &|| Err("cancelled".into()),
            &mut |_| {}
        )
        .is_err()
    );
}

#[test]
fn feature_positions_follow_a_translated_image_and_ignore_flat_light() {
    let w = 192;
    let mut img = vec![15u8; w * w];
    let mut next = img.clone();
    assert!(sift::detect(&img, w, false).is_empty());
    let mut seed = 43u32;
    for j in 12..w - 12 {
        for i in 12..w - 12 {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            img[j * w + i] = (seed >> 24) as u8;
            next[j * w + i + 4] = img[j * w + i];
        }
    }
    let keys = sift::detect(&img, w, false);
    let moved = sift::detect(&next, w, false);
    let n = keys
        .iter()
        .filter(|k| {
            moved
                .iter()
                .any(|v| (v.uv[0] - k.uv[0] - 4.).abs() < 0.1 && (v.uv[1] - k.uv[1]).abs() < 0.1)
        })
        .count();
    assert!(n > 12);
    assert!(
        keys.iter()
            .flat_map(|p| p.hist)
            .all(|d| (0.0..=255.).contains(&d))
    );
}

#[test]
#[ignore = "Release detector and GPU correspondence exercise"]
fn synthetic_camera_images_to_verified_corrections() -> Result<()> {
    let texture = |w: usize, h: usize, step: usize| {
        let mut img = vec![0; w * h];
        let mut seed = 1024u32;
        for y in (0..h).step_by(step) {
            for x in (0..w).step_by(step) {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                for j in y..(y + step).min(h) {
                    img[j * w + x..j * w + (x + step).min(w)].fill(10 + ((seed >> 24) % 190) as u8);
                }
            }
        }
        img
    };
    let cams = sheet(17);
    let rates = (0..=2 * 120 * 16)
        .map(|i| Rate {
            tick: i * 25 / 2,
            raw: [0; 3],
        })
        .collect::<Vec<_>>();
    let depth = vec![vec![300f32; crate::dense::HALF]; cams.len()];
    let image = texture(1920, 1200, 12);
    let mut rays = vec![];
    for y in (0..1200).step_by(3) {
        for x in (0..1920).step_by(3) {
            rays.push([
                x as f32,
                y as f32,
                (x as f32 - 960.) * 0.16,
                (y as f32 - 600.) * 0.16,
                300.,
                0.9,
            ]);
        }
    }
    // A stationary, textured plane with injected errors in the tracked poses only.
    let graph = |base: Features, ir: bool| -> Result<Graph<'_>> {
        let features = cams
            .iter()
            .map(|c| Features {
                xyz: base.xyz.iter().map(|v| transform(c.pose, *v)).collect(),
                desc: base.desc.clone(),
            })
            .collect::<Vec<_>>();
        let links = associate(&features, ir, &|| Ok(()))?;
        println!(
            "IR={ir}, {} features, {} links",
            base.desc.len(),
            links.len()
        );
        Ok(Graph {
            cameras: &cams,
            links,
        })
    };
    let rgb = graph(color(cams[0], &image, &rays)?, false)?;
    let ir = graph(infrared(cams[0], &texture(768, 632, 14), &depth[0])?, true)?;
    let solution = align(rgb, ir, &depth, &rates, &|| Ok(()), &mut |v| {
        println!("{v}")
    })?;
    println!(
        "synthetic color/IR median and p90 before and after {:?} {:?}",
        solution.color_metrics, solution.ir_metrics
    );
    for p in solution.corrected {
        assert!(p.translation.vector.norm() < 0.025);
    }
    Ok(())
}
