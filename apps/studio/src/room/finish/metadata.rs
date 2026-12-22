//! Optional review layer. Bind both count and geometry. Reject stale files.
use super::{Finish, V};
use depthlab_stereo::{Model, tracking::Pose};
use depthlab_usb::Result;
use std::{
    collections::BTreeMap,
    fs::{self, File},
    io::Write,
    path::Path,
};
pub struct Data {
    pub up: Option<V>,
    pub support: Vec<u8>,
    pub far: Vec<V>,
    pub summary: String,
}
impl Finish {
    fn distant(&self, m: &Model) -> Vec<V> {
        let mut cells = BTreeMap::<[i32; 3], (V, usize, usize)>::new();
        for (k, f) in self.frames.iter().enumerate() {
            for &v in &f.far {
                let p = V::from(m.native_eye(f.fix.pose * Pose::translation(v.x, v.y, v.z)));
                let key = p.map(|x| (x / 75.).round() as i32).into();
                let e = cells.entry(key).or_insert((V::zeros(), 0, usize::MAX));
                if e.2 != k {
                    e.0 += p;
                    e.1 += 1;
                    e.2 = k;
                }
            }
        }
        cells
            .into_values()
            .filter(|s| s.1 >= 2)
            .map(|s| s.0 / s.1 as f32)
            .collect()
    }
    pub fn save(&self, path: &Path, m: &Model, support: &[u8]) -> Result<()> {
        let r = &self.report;
        let summary = if self.streamed > 0 {
            String::from("Memory limit   /   Original poses retained")
        } else if r.applied {
            format!(
                "{} revisit links   /   {:.1} to {:.1} mm patch error",
                r.loops, r.before_mm, r.after_mm
            )
        } else {
            String::from("Original poses retained")
        };
        let up = self
            .up
            .map(|p| V::from(m.native_eye(Pose::translation(p.x, p.y, p.z))));
        let data = Data {
            up,
            support: support.to_vec(),
            far: self.distant(m),
            summary,
        };
        crate::console::report!(
            "Room context {} repeated distant cells, up {:?}",
            data.far.len(),
            data.up
        );
        data.save(path)
    }
}
impl Data {
    fn save(&self, path: &Path) -> Result<()> {
        let mut buf = Vec::<u8>::new();
        let u = self.up.unwrap_or_default();
        writeln!(buf, "{} {} {} {}", u.x, u.y, u.z, self.support.len())?;
        writeln!(buf, "{}", self.summary)?;
        buf.extend_from_slice(&self.support);
        for p in &self.far {
            for &v in p.iter() {
                buf.extend(v.to_le_bytes());
            }
        }
        let key = crate::checkpoint::digest(path, || Ok(()))?;
        let mut f = File::create_new(path.with_extension("room"))?;
        writeln!(f, "DLROOM1 {key} {}", crc32fast::hash(&buf))?;
        f.write_all(&buf)?;
        Ok(())
    }
    pub fn read(path: &Path, n: usize) -> Option<Self> {
        let file = path.with_extension("room");
        let meta = file.symlink_metadata().ok()?;
        if !meta.is_file() || meta.len() > 64 << 20 {
            return None;
        }
        let raw = fs::read(file).ok()?;
        let (head, body) = line(&raw)?;
        let key = crate::checkpoint::digest(path, || Ok(())).ok()?;
        if head != format!("DLROOM1 {key} {}", crc32fast::hash(body)) {
            return None;
        }
        let (axes, body) = line(body)?;
        let (summary, body) = line(body)?;
        let mut fields = axes.split_whitespace();
        let mut f = || fields.next()?.parse::<f32>().ok().filter(|v| v.is_finite());
        let u = V::new(f()?, f()?, f()?);
        let count = fields.next()?.parse::<usize>().ok()?;
        if count != n || count > body.len() || !(body.len() - count).is_multiple_of(12) {
            return None;
        }
        let mut far = vec![];
        for xyz in body[count..].chunks_exact(12) {
            let v =
                V::from_fn(|i, _| f32::from_le_bytes(xyz[i * 4..i * 4 + 4].try_into().unwrap()));
            if !v.norm().is_finite() {
                return None;
            }
            far.push(v);
        }
        Some(Self {
            up: u.try_normalize(0.5),
            support: body[..n].to_vec(),
            far,
            summary: summary.to_owned(),
        })
    }
}
#[test]
fn stale_and_corrupt_room_data_rejected() {
    let dir = std::env::temp_dir().join(format!("dl-room-check-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    let path = dir.join("sample.ply");
    fs::write(&path, b"one").unwrap();
    let data = Data {
        up: Some(V::y()),
        support: vec![3, 4, 8],
        far: vec![V::z() * 5000.],
        summary: "fixture".into(),
    };
    data.save(&path).unwrap();
    assert_eq!(Data::read(&path, 3).unwrap().far, data.far);
    assert!(Data::read(&path, 4).is_none());
    fs::write(&path, b"two").unwrap();
    assert!(Data::read(&path, 3).is_none());
    fs::write(&path, b"one").unwrap();
    let file = path.with_extension("room");
    let mut b = fs::read(&file).unwrap();
    b.pop();
    fs::write(&file, b).unwrap();
    assert!(Data::read(&path, 3).is_none());
    fs::remove_file(file).unwrap();
    fs::remove_file(path).unwrap();
    fs::remove_dir(dir).unwrap();
}
fn line(b: &[u8]) -> Option<(&str, &[u8])> {
    let i = b.iter().position(|&c| c == b'\n')?;
    Some((std::str::from_utf8(&b[..i]).ok()?, &b[i + 1..]))
}
