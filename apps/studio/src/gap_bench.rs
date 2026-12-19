//! Single-fixture recovery check. Never accept a partial as a verified take.
//! Only paired images with matching live poses enter this diagnostic mesh.
use depthlab_stereo::{gpu::Rectifier, tracking::Pose, volume::Volume};
use depthlab_usb::{
    Result,
    session::{self, Event},
};
use nalgebra::{Quaternion, Translation3, UnitQuaternion};
use std::{
    fs,
    io::ErrorKind,
    path::{Path, PathBuf},
};

#[test]
#[ignore = "requires private E165 USB prefix, corresponding pose log and GPU"]
fn interrupted_pair_mesh() -> Result<()> {
    let input = PathBuf::from(std::env::var("DEPTHLAB_GAP_PREFIX")?);
    let folder = PathBuf::from(std::env::var("DEPTHLAB_GAP_DIR")?);
    assert_eq!(input.extension().unwrap(), "partial");
    assert_eq!(input.metadata()?.len(), 12_742_061_729);
    assert!(!folder.exists());
    let table = fs::read_to_string(input.with_extension("csv"))?;
    let mut rows = table.lines().skip(1);
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let model = crate::depth::model(&root)?;
    let mut rect = Rectifier::default();
    let mut volume = Volume::new(1.)?;
    volume.continuous_replay();
    let mut worker = crate::rebuild::Worker::start(&root, volume, 550.);
    let mut pairs = crate::live::Pairer::default();
    let mut images = [0; 3];
    let mut tracked = 0;
    let mut last = None;
    let mut gaps = vec![];
    let result = session::indexed(
        fs::File::open(&input)?,
        |_, ev| {
            if let Event::Usb(f) = ev {
                images[f.channel] += 1;
                if f.channel == 0 {
                    if let Some((prev, tick)) = last
                        && f.id != prev + 1
                    {
                        gaps.push((prev, f.id, f.ticks - tick));
                    }
                    last = Some((f.id, f.ticks));
                }
                if let Some(pair) = pairs.accept(f)? {
                    let cols: Vec<_> = rows.next().ok_or("missing live row")?.split(',').collect();
                    assert_eq!(cols.len(), 18);
                    assert_eq!(cols[0].parse::<u32>()?, pair.left.id);
                    assert_eq!(cols[1].parse::<u32>()?, pair.left.tick);
                    if cols[10].is_empty() {
                        return Ok(());
                    }
                    assert_eq!(cols[5], "true");
                    let v = cols[10..17]
                        .iter()
                        .map(|x| x.parse::<f32>())
                        .collect::<std::result::Result<Vec<_>, _>>()?;
                    assert!(v.iter().all(|n| n.is_finite()));
                    let q = Quaternion::new(v[6], v[3], v[4], v[5]);
                    assert!((q.norm() - 1.).abs() < 0.001);
                    let p = Pose::from_parts(
                        Translation3::new(v[0], v[1], v[2]),
                        UnitQuaternion::new_normalize(q),
                    );
                    let planes = rect.prepare(&model, &pair.left.data, &pair.right.data)?;
                    worker.send(p, planes)?;
                    tracked += 1;
                }
            }
            Ok(())
        },
        |_| Ok(()),
    );
    let err = result.unwrap_err();
    assert_eq!(
        err.downcast_ref::<std::io::Error>().map(|e| e.kind()),
        Some(ErrorKind::UnexpectedEof),
        "{err}"
    );
    assert_eq!(gaps, [(18627, 18629, 500), (19321, 19323, 500)]);
    assert_eq!(&images[..2], &[3177, 3176]);
    assert!(rows.next().is_none());
    assert_eq!(tracked, 3094);
    let volume = worker.finish()?;
    let mesh = volume.mesh(&model).without_collapsed_faces();
    assert!(!mesh.faces.is_empty());
    println!(
        "unverified prefix {images:?}, {tracked} matched poses, {} faces",
        mesh.faces.len()
    );
    fs::create_dir(&folder)?;
    mesh.save(&folder.join("Recovered-prefix.ply"))?;
    let mut scene = crate::scan::render(mesh);
    scene.scanner_view(model.view(Pose::identity()));
    crate::depth::save_image(&mut scene, &folder.join("Recovered-prefix.png"))?;
    Ok(())
}
