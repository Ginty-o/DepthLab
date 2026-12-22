//! Single-frame appearance for a shallow relief. No new depth samples.
use depthlab_stereo::{
    Model,
    tracking::{Mesh, Pose},
};
use depthlab_usb::Result;
use std::{
    fs::File,
    io::{BufWriter, Write},
    path::Path,
};
const W: usize = 1920;
const H: usize = 1200;
const N: usize = W * H;
#[derive(Default)]
pub struct Frame {
    image: Option<(u32, Vec<u8>)>,
    pose: Option<(u32, Pose)>,
}
pub(super) fn color(data: &[u8], i: usize) -> [u8; 3] {
    let y = data[i] as f32;
    let uv = N + i / W / 2 * W + ((i % W) & !1);
    let u = data[uv] as f32 - 128.;
    let v = data[uv + 1] as f32 - 128.;
    [y + 1.402 * v, y - 0.344 * u - 0.714 * v, y + 1.772 * u].map(|s| s.round() as u8)
}
impl Frame {
    pub fn capture(&mut self, tick: u32, packet: &[u8]) -> Result<()> {
        if self.image.is_some() {
            return Err("duplicate texture ID".into());
        }
        self.image = Some((
            tick,
            packet
                .get(64..64 + N * 3 / 2)
                .ok_or("short NV12 packet")?
                .to_vec(),
        ));
        Ok(())
    }
    pub fn match_pose(&mut self, tick: u32, p: Pose) -> Result<()> {
        if self.pose.replace((tick, p)).is_some() {
            return Err("ambiguous texture pose".into());
        }
        Ok(())
    }
    pub(super) fn checked(&self) -> Result<(&[u8], Pose)> {
        let (tick, data) = self.image.as_ref().ok_or("missing texture packet")?;
        let (t, p) = self.pose.ok_or("no accepted texture pose")?;
        if (tick.wrapping_sub(t) as i32).unsigned_abs() > 25 {
            return Err("texture exceeds 2.5 ms separation".into());
        }
        Ok((data, p))
    }
    /// Block smoothing at image boundaries. Color is never a source of depth.
    pub fn boundaries(&self, m: &Model, mesh: &Mesh) -> Result<Vec<bool>> {
        let (data, p) = self.checked()?;
        let view = m.view(p);
        Ok(mesh
            .vertices
            .iter()
            .map(|v| {
                let Some([x, y, _]) = m.texture_pixel(&view, (*v).into()) else {
                    return true;
                };
                let (x, y) = (x.round() as usize, y.round() as usize);
                if !(2..W - 2).contains(&x) || !(2..H - 2).contains(&y) {
                    return true;
                }
                let i = y * W + x;
                // Pin clipped highlights and high local gradients, including chroma.
                data[i] >= 248
                    || [1, W, 2, 2 * W].iter().any(|&d| {
                        let a = color(data, i - d);
                        let b = color(data, i + d);
                        (0..3).any(|k| a[k].abs_diff(b[k]) >= 48)
                    })
            })
            .collect())
    }
    pub fn save(&self, m: &Model, mesh: &Mesh, path: &Path) -> Result<usize> {
        let (data, p) = self.checked()?;
        let view = m.view(p);
        let mut front = vec![f32::INFINITY; N];
        let pixels: Vec<_> = mesh
            .vertices
            .iter()
            .map(|v| {
                let [x, y, z] = m.texture_pixel(&view, (*v).into())?;
                if !(0.0..W as f32).contains(&x.round()) || !(0.0..H as f32).contains(&y.round()) {
                    return None;
                }
                let i = y.round() as usize * W + x.round() as usize;
                front[i] = front[i].min(z);
                Some((i, z))
            })
            .collect();
        let visible = |&(i, z): &(usize, f32)| z <= front[i] + 0.6;
        let count = pixels.iter().flatten().copied().filter(visible).count();
        if count == 0 {
            return Err("crop outside camera".into());
        }
        let mut w = BufWriter::new(File::create_new(path)?);
        writeln!(
            w,
            "ply\nformat ascii 1.0\ncomment Approximate texture only. Gray 128 for unavailable color.\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nelement face {}\nproperty list uchar int vertex_indices\nend_header",
            mesh.vertices.len(),
            mesh.faces.len()
        )?;
        for (v, s) in mesh.vertices.iter().zip(pixels) {
            let [r, g, b] = s.filter(visible).map_or([128; 3], |(i, _)| color(data, i));
            writeln!(w, "{:.5} {:.5} {:.5} {r} {g} {b}", v.x, v.y, v.z)?;
        }
        for [a, b, c] in &mesh.faces {
            writeln!(w, "3 {a} {b} {c}")?;
        }
        w.flush()?;
        Ok(count)
    }
}
#[test]
fn association_and_chroma() {
    let mut f = Frame::default();
    let mut packet = vec![128; 64 + N * 3 / 2];
    packet[64 + N + 1] = 255;
    assert!(f.capture(0, &packet[..100]).is_err());
    f.capture(4, &packet).unwrap();
    assert!(f.checked().is_err());
    f.match_pose(u32::MAX - 2, Pose::identity()).unwrap();
    let (data, _) = f.checked().unwrap();
    assert_eq!(color(data, W + 1), [255, 37, 128]);
    assert_eq!(color(data, N - 1), [128; 3]);
    assert!(f.capture(4, &packet).is_err());
    f.pose.as_mut().unwrap().0 = 100;
    assert!(f.checked().is_err());
}
