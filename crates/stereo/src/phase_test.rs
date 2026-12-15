//! Isolate the fusion stage from correspondence errors using exact disparity samples.
use crate::{
    Model,
    fine_volume::{Fine, Region},
    gpu::Preview,
    native::buffer,
    tracking::Pose,
};
fn relief(x: f32) -> f32 {
    264. + 0.065 * (std::f32::consts::TAU * x / 0.32).sin()
}
#[test]
#[ignore = "explicit GPU phase recovery"]
fn phase_recovery() {
    let mut rig = depthlab_calibration::synthetic::reference();
    rig.lenses[..2].fill([1320., 1320., 768., 632., 0., 0., 0., 0., 0.]);
    rig.extrinsics[0] = [0., 0., 0., -96., 0., 0.];
    let m = Model::new(&rig).unwrap();
    let gpu = Preview::new().unwrap();
    let d = &gpu.device;
    let q = &gpu.queue;
    const N: usize = 1536 * 1264;
    let field = buffer(
        d,
        32 * N as u64,
        wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
    );
    let run = |adaptive: bool, moving: bool| {
        let volume = Fine::new(
            d,
            &field,
            Region {
                min: [-4., -2., 263.6],
                max: [4., 2., 264.4],
                pitch: 0.05,
                budget_mib: 32,
                adaptive,
            },
        )
        .unwrap();
        let mut row = vec![[0f32; 4]; 1536];
        for k in 0..16 {
            let dx = if moving { (k % 4) as f32 * 0.05 } else { 0. };
            let dy = if moving { (k / 4) as f32 * 0.05 } else { 0. };
            for (i, a) in row.iter_mut().enumerate().take(801).skip(736) {
                let mut z = 264.;
                for _ in 0..3 {
                    z = relief((i as f32 - 768.) * z / 1320. + dx);
                }
                *a = [1320. * 96. / z, 1., 0.01, 1.];
            }
            let bytes = bytemuck::cast_slice(&row);
            for y in 612..652 {
                q.write_buffer(&field, y * 1536 * 16, bytes);
                q.write_buffer(&field, (N as u64 + y * 1536 - 480) * 16, bytes);
            }
            let mut enc = d.create_command_encoder(&Default::default());
            volume.integrate(q, &mut enc, &m, Pose::translation(dx, dy, 0.));
            q.submit([enc.finish()]);
        }
        let (mesh, stats) = volume.finish(d, q, 16, false).unwrap();
        let mut sum = 0.;
        let mut bins = [false; 150];
        for p in &mesh.vertices {
            sum += (p.z - relief(p.x)).powi(2);
            if p.x >= -3.75 && p.x < 3.75 {
                bins[((p.x + 3.75) / 0.05) as usize] = true;
            }
        }
        let error = (sum / mesh.vertices.len() as f32).sqrt();
        let coverage = bins.iter().filter(|&&b| b).count();
        println!(
            "adaptive {adaptive} moving {moving} rms {error:.5} coverage {coverage}/150 {stats}"
        );
        assert!(coverage > 140);
        error
    };
    let ordinary = run(false, true);
    let shifted = run(true, true);
    let stationary = run(true, false);
    assert!(shifted < ordinary * 0.85 && shifted < stationary * 0.85);
}
