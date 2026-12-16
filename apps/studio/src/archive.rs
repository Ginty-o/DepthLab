//! Offline only. Binary PLY keeps each observation independently addressable.
use depthlab_stereo::{
    native::{Native, Region},
    oriented::{Grid, Observation},
};
use depthlab_usb::{
    Result,
    session::{self, Event},
};
use std::{
    fs::File,
    io::{BufWriter, Seek, SeekFrom, Write},
    path::Path,
};

fn write_point(w: &mut impl Write, p: Observation, id: u32, tick: u32) -> std::io::Result<()> {
    for v in p
        .xyz
        .into_iter()
        .chain(p.normal.unwrap_or_default())
        .chain([p.confidence])
    {
        w.write_all(&v.to_le_bytes())?;
    }
    for v in [id, tick, p.ray] {
        w.write_all(&v.to_le_bytes())?;
    }
    w.write_all(&[u8::from(p.normal.is_some())])
}

pub fn run(root: &Path, args: &[String], mode: &str) -> Result<()> {
    let [take, poses, out, stride, x0, x1, y0, y1, z0, z1] = args else {
        return Err("expected --oriented TAKE POSES NEW.ply STRIDE X0 X1 Y0 Y1 Z0 Z1".into());
    };
    let stride: usize = stride.parse()?;
    let min: [f32; 3] = [x0.parse()?, y0.parse()?, z0.parse()?];
    let max: [f32; 3] = [x1.parse()?, y1.parse()?, z1.parse()?];
    let out = Path::new(out);
    if stride == 0
        || !(0..3).all(|k| min[k] >= -5000. && min[k] < max[k] && max[k] <= 5000.)
        || out.extension().is_none_or(|s| s != "ply")
        || out.exists()
    {
        return Err("need fresh PLY, ordered bounds and positive stride".into());
    }
    let table = std::fs::read_to_string(poses)?;
    let mut rows = table.lines();
    if !rows.next().is_some_and(|s| {
        s.starts_with(
            "id,tick,points,status,support,rms,tx,ty,tz,qx,qy,qz,qw,imu_before,imu_after,take",
        )
    }) {
        return Err("expected Finish poses".into());
    }
    let m = super::depth::model(root)?;
    // Native currently also binds a volume. Use the smallest valid scratch box.
    let mut native = Native::new(
        &m,
        Region {
            min: [0.; 3],
            max: [4.; 3],
            pitch: 1.,
            budget_mib: 1,
            adaptive: false,
        },
    )?;
    if mode == "--oriented-rescue" {
        native.use_rescue()?;
    } else if mode == "--oriented-detail" {
        native.use_detail()?;
    }
    let mut grid = Grid::default();
    let mut pairs = super::live::Pairer::default();
    let tmp = out.with_extension("ply.partial");
    let mut f = BufWriter::new(File::create_new(&tmp)?);
    let result = (|| -> Result<()> {
        write!(
            f,
            "ply\nformat binary_little_endian 1.0\ncomment DepthLab observations v1 mm native left\nelement vertex "
        )?;
        let offset = f.stream_position()?;
        writeln!(f, "{:10}", 0)?;
        for k in ["x", "y", "z", "nx", "ny", "nz", "confidence"] {
            writeln!(f, "property float {k}")?;
        }
        for k in ["frame", "tick", "ray"] {
            writeln!(f, "property uint {k}")?;
        }
        writeln!(f, "property uchar normal_valid\nend_header")?;
        let mut eligible = 0usize;
        let mut count = 0usize;
        let mut valid = 0usize;
        let report = session::replay(File::open(take)?, |_, e| {
            if let Event::Usb(frame) = e
                && let Some(p) = pairs.accept(frame)?
            {
                let id = p.left.id;
                let tick = p.left.tick;
                let Some(pose) = super::fine::row(rows.next().ok_or("missing frame")?, id, tick)?
                else {
                    return Ok(());
                };
                eligible += 1;
                if !(eligible - 1).is_multiple_of(stride) {
                    return Ok(());
                }
                native.add(&m, &p.left.data, &p.right.data, pose)?;
                let cloud = native.inspect(&m)?.0;
                let observations = grid.observations(&m, pose, &cloud, min, max);
                count += observations.len();
                if count > 50_000_000 {
                    return Err("reduce ROI or increase stride".into());
                }
                for o in observations {
                    valid += usize::from(o.normal.is_some());
                    write_point(&mut f, o, id, tick)?;
                }
            }
            Ok(())
        })?;
        report.verify()?;
        if !report.link.is_some_and(session::Link::rapid) || rows.next().is_some() || count == 0 {
            return Err("require matching Rapid poses and nonempty crop".into());
        }
        f.seek(SeekFrom::Start(offset))?;
        write!(f, "{count:10}")?;
        f.flush()?;
        f.get_ref().sync_all()?;
        println!(
            "{} sampled poses of {eligible}, {count} observations, {valid} normals",
            native.frames
        );
        Ok(())
    })();
    drop(f);
    let published = result.and_then(|()| Ok(std::fs::hard_link(&tmp, out)?));
    std::fs::remove_file(tmp)?;
    published
}

#[test]
fn missing_normal_keeps_provenance() {
    let mut bytes = vec![];
    write_point(
        &mut bytes,
        Observation {
            xyz: [1., 2., 3.],
            confidence: 0.7,
            normal: None,
            ray: 21,
        },
        12,
        42,
    )
    .unwrap();
    assert_eq!(bytes.len(), 41);
    assert_eq!(&bytes[12..24], &[0; 12]);
    assert_eq!(&bytes[28..], &[12, 0, 0, 0, 42, 0, 0, 0, 21, 0, 0, 0, 0]);
}
