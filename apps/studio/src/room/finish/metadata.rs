//! Optional review layer. Bind both count and geometry. Reject stale files.
use super::{Finish, V};
use depthlab_stereo::{Model, Point, tracking::Pose};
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
    pub recovered: Vec<V>,
    pub station: Option<Vec<Point>>,
    pub summary: String,
}
impl Finish {
    fn distant(&self, m: &Model) -> Vec<V> {
        let mut cells = BTreeMap::<[i32; 3], (V, usize, usize)>::new();
        let mut moving = crate::room::moving::Grid::default();
        for (k, f) in self.frames.iter().enumerate() {
            for &p in &f.moving {
                moving.observe(k, f.fix.pose, p);
            }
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
        let added = moving.confirmed();
        crate::console::report!("Room moving context {} repeated cells", added.len());
        cells
            .into_values()
            .filter(|s| s.1 >= 2)
            .map(|s| s.0 / s.1 as f32)
            .chain(
                added
                    .into_iter()
                    .map(|v| V::from(m.native_eye(Pose::translation(v.x, v.y, v.z)))),
            )
            .collect()
    }
    pub fn save(
        &self,
        path: &Path,
        m: &Model,
        support: &[u8],
        station: Option<Vec<Point>>,
    ) -> Result<()> {
        let r = &self.report;
        let mut summary = if self.streamed > 0 {
            String::from("Memory limit   /   Original poses retained")
        } else if r.applied {
            format!(
                "{} revisit links   /   {:.1} to {:.1} mm patch error",
                r.loops, r.before_mm, r.after_mm
            )
        } else {
            String::from("Original poses retained")
        };
        if let Some(v) = &self.visual {
            summary = if r.applied {
                format!("{} visual links   /   {} depth links", v.links, r.links)
            } else {
                format!("{} visual links   /   Path refined", v.links)
            };
        }
        let up = self
            .up
            .map(|p| V::from(m.native_eye(Pose::translation(p.x, p.y, p.z))));
        let data = Data {
            up,
            support: support.to_vec(),
            far: self.distant(m),
            recovered: self.recover(m),
            station,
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
        if !self.recovered.is_empty() {
            writeln!(
                buf,
                "{} {}",
                self.recovered.len(),
                u8::from(self.station.is_some())
            )?;
        }
        if let Some(points) = &self.station {
            writeln!(buf, "{}", points.len())?;
            for p in points {
                for v in p.xyz {
                    buf.extend(v.to_le_bytes());
                }
                buf.extend(p.confidence.to_le_bytes());
                buf.push(p.intensity);
            }
        }
        buf.extend_from_slice(&self.support);
        for p in self.recovered.iter().chain(&self.far) {
            for &v in p.iter() {
                buf.extend(v.to_le_bytes());
            }
        }
        let key = crate::checkpoint::digest(path, || Ok(()))?;
        let mut f = File::create_new(path.with_extension("room"))?;
        let version = if !self.recovered.is_empty() {
            3
        } else if self.station.is_some() {
            2
        } else {
            1
        };
        writeln!(f, "DLROOM{version} {key} {}", crc32fast::hash(&buf))?;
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
        let hash = crc32fast::hash(body);
        let v3 = head == format!("DLROOM3 {key} {hash}");
        let extended = head == format!("DLROOM2 {key} {hash}");
        if !v3 && !extended && head != format!("DLROOM1 {key} {hash}") {
            return None;
        }
        let (axes, body) = line(body)?;
        let (summary, body) = line(body)?;
        let (recovered_len, extended, body) = if v3 {
            let (row, tail) = line(body)?;
            let (count, flag) = row.split_once(' ')?;
            let len = count.parse::<usize>().ok()?;
            if len > 1_200_000 || !matches!(flag, "0" | "1") {
                return None;
            }
            (len, flag == "1", tail)
        } else {
            (0, extended, body)
        };
        let (station, body) = if extended {
            let (len, rest) = line(body)?;
            let len: usize = len.parse().ok()?;
            if len > depthlab_stereo::W * depthlab_stereo::H / 2 {
                return None;
            }
            let (data, tail) = rest.split_at_checked(17 * len)?;
            let mut points = Vec::with_capacity(len);
            for b in data.chunks_exact(17) {
                let f = |i: usize| f32::from_le_bytes(b[i..i + 4].try_into().unwrap());
                let xyz = [f(0), f(4), f(8)];
                let confidence = f(12);
                if !xyz.iter().all(|v| v.is_finite() && v.abs() < 30_000.)
                    || xyz[2] <= 0.
                    || !(0. ..=1.).contains(&confidence)
                {
                    return None;
                }
                points.push(Point {
                    xyz,
                    confidence,
                    intensity: b[16],
                });
            }
            (Some(points), tail)
        } else {
            (None, body)
        };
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
        if far.len() < recovered_len {
            return None;
        }
        let mut recovered = far;
        let far = recovered.split_off(recovered_len);
        Some(Self {
            recovered,
            up: u.try_normalize(0.5),
            support: body[..n].to_vec(),
            far,
            station,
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
        recovered: vec![],
        far: vec![V::z() * 5000.],
        summary: "fixture".into(),
        station: None,
    };
    data.save(&path).unwrap();
    assert_eq!(Data::read(&path, 3).unwrap().far, data.far);
    assert!(Data::read(&path, 4).is_none());
    assert!(Data::read(&path, 3).unwrap().station.is_none());
    fs::remove_file(path.with_extension("room")).unwrap();
    let data = Data {
        station: Some(vec![Point {
            xyz: [0., 0., 20_123.],
            confidence: 0.9,
            intensity: 15,
        }]),
        ..data
    };
    data.save(&path).unwrap();
    let loaded = Data::read(&path, 3).unwrap();
    assert_eq!(loaded.station.unwrap()[0].xyz[2], 20123.);
    assert_eq!(loaded.far, data.far);
    fs::remove_file(path.with_extension("room")).unwrap();
    let mut data = data;
    data.recovered = vec![V::x() * 800., V::z() * 700.];
    data.save(&path).unwrap();
    let loaded = Data::read(&path, 3).unwrap();
    assert_eq!(loaded.recovered, data.recovered);
    assert_eq!(loaded.far, data.far);
    assert_eq!(loaded.station.unwrap().len(), 1);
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
