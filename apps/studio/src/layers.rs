//! Portable processed layers. Import never opens a device or edits a source file.
use super::fair;
use depthlab_stereo::tracking::Mesh;
use depthlab_usb::Result;
use std::{
    collections::HashMap,
    fs::{self, File},
    io::{BufReader, Read},
    path::{Path, PathBuf},
    time::SystemTime,
};

pub fn stamp() -> u128 {
    SystemTime::now()
        .duration_since(SystemTime::UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis()
}
pub fn name(p: &Path) -> String {
    if p.file_name().is_some_and(|x| x == "scene.ply") {
        return format!(
            "{} / Detail",
            p.parent()
                .and_then(Path::file_stem)
                .unwrap_or_default()
                .to_string_lossy()
        );
    }
    p.file_stem()
        .unwrap_or_default()
        .to_string_lossy()
        .into_owned()
}
pub fn save_title(p: &Path, title: &str) {
    use std::io::Write;
    if let Ok(mut file) = File::create_new(p.with_extension("title.txt")) {
        let _ = file.write_all(title.as_bytes());
    }
}
pub fn title(p: &Path) -> String {
    let base = if p.file_name().is_some_and(|s| s == "scene.ply")
        && p.parent()
            .and_then(Path::extension)
            .is_some_and(|s| s == "detail")
    {
        p.parent().unwrap()
    } else {
        p
    };
    let file = base.with_extension("title.txt");
    if file.metadata().is_ok_and(|m| m.is_file() && m.len() <= 256)
        && let Ok(title) = fs::read_to_string(file)
        && !title.trim().is_empty()
        && !title.chars().any(char::is_control)
    {
        return title;
    }
    let stem = base.file_stem().unwrap_or_default().to_string_lossy();
    if let Some((prefix, n)) = stem.split_once('-')
        && let Ok(epoch) = n.parse::<u64>()
        && (1_000_000_000_000..4_100_000_000_000).contains(&epoch)
    {
        let label = match prefix {
            "Laser" => "Laser scan",
            "IR" | "preview" => "IR scan",
            "Assembly" => "Assembly",
            _ => return stem.into_owned(),
        };
        let secs = epoch / 1000;
        let mut days = secs / 86400;
        for year in 1970..2100 {
            let feb = if year % 4 == 0 { 29 } else { 28 };
            for (month, n) in [31, feb, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31]
                .into_iter()
                .enumerate()
            {
                if days < n {
                    return format!(
                        "{label}   /   {year}-{:02}-{:02}   {:02}:{:02}:{:02} UTC",
                        month + 1,
                        days + 1,
                        secs / 3600 % 24,
                        secs / 60 % 60,
                        secs % 60
                    );
                }
                days -= n;
            }
        }
    }
    stem.into_owned()
}
pub fn next_name(dir: &Path) -> String {
    let used: std::collections::HashSet<_> = fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .filter(|e| e.path().extension().is_some_and(|x| x == "dlproj"))
        .map(|e| title(&e.path()))
        .collect();
    (1..)
        .map(|i| format!("Scan {i:02}"))
        .find(|s| !used.contains(s))
        .unwrap()
}
pub fn surface(p: &Path) -> bool {
    let stem = name(p);
    ![
        ".largest",
        ".consistent",
        ".smooth",
        ".object",
        ".corrected",
    ]
    .iter()
    .any(|s| stem.ends_with(s))
}
pub fn choices(dir: &Path) -> Vec<PathBuf> {
    let mut list: Vec<_> = fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .filter_map(|e| {
            let p = e.path();
            let k = e.file_type().ok()?;
            if super::trash::deleted(&p) {
                return None;
            }
            if k.is_dir() && p.extension()? == "detail" {
                let q = p.join("scene.ply");
                return q.is_file().then_some(q);
            }
            (k.is_file() && p.extension()? == "ply" && surface(&p)).then_some(p)
        })
        .collect();
    list.sort_by_key(|p| std::cmp::Reverse(p.metadata().and_then(|m| m.modified()).ok()));
    list
}
pub fn new_folder(root: &Path, label: &str) -> Result<PathBuf> {
    let label = label.trim();
    if label.is_empty()
        || label.len() > 80
        || label.ends_with('.')
        || label.starts_with('.')
        || !label
            .chars()
            .all(|x| x.is_alphanumeric() || " _-.".contains(x))
    {
        return Err("Use a short project name with letters, numbers, spaces or dashes.".into());
    }
    let path = root.join(label);
    fs::create_dir(&path)?;
    File::create_new(path.join(".dlspace"))?.sync_all()?;
    Ok(path)
}
pub fn write(mesh: &Mesh, dest: &Path) -> Result<()> {
    if !fair::fits(mesh.vertices.len(), mesh.faces.len()) {
        return Err(
            "Combined mesh exceeds the viewer limit. Use a smaller selection or standard mesh."
                .into(),
        );
    }
    publish(mesh, dest)
}
/// Preserve the primary output even when the viewer has a lower memory budget.
pub fn publish(mesh: &Mesh, dest: &Path) -> Result<()> {
    // Only publish fully written copies. No existing output may be replaced.
    let temp = dest.with_extension("ply.partial");
    mesh.save(&temp)?;
    let result = (|| -> Result<()> {
        File::options().write(true).open(&temp)?.sync_all()?;
        if dest.exists() {
            return Err("Output already exists".into());
        }
        fs::hard_link(&temp, dest)?;
        Ok(())
    })();
    let _ = fs::remove_file(temp);
    result
}
fn stl(input: &Path) -> Result<Mesh> {
    let mut f = BufReader::new(File::open(input)?);
    let mut header = [0; 84];
    f.read_exact(&mut header)?;
    let n = u32::from_le_bytes(header[80..84].try_into()?) as usize;
    if n == 0 || !fair::fits(0, n) || f.get_ref().metadata()?.len() != 84 + 50 * n as u64 {
        return Err("Choose a binary STL triangle mesh in millimeters.".into());
    }
    let mut map = HashMap::new();
    let mut mesh = Mesh {
        vertices: vec![],
        faces: Vec::with_capacity(n),
    };
    for _ in 0..n {
        let mut bytes = [0; 50];
        f.read_exact(&mut bytes)?;
        let mut face = [0; 3];
        for (xyz, i) in bytes[12..48].chunks_exact(12).zip(&mut face) {
            let p: [f32; 3] = std::array::from_fn(|k| {
                f32::from_le_bytes(xyz[4 * k..4 * k + 4].try_into().unwrap())
            });
            if p.iter().any(|x| !x.is_finite() || x.abs() > 1e6) {
                return Err("Invalid STL coordinates".into());
            }
            *i = *map
                .entry(p.map(|x| if x == 0. { 0 } else { x.to_bits() }))
                .or_insert_with(|| {
                    mesh.vertices.push(p.into());
                    mesh.vertices.len() - 1
                });
        }
        if mesh.vertices.len() > 8_000_000
            || (mesh.vertices.len().is_multiple_of(65536) && !fair::fits(mesh.vertices.len(), n))
        {
            return Err("STL exceeds available viewer memory".into());
        }
        let [a, b, c] = face.map(|i| mesh.vertices[i]);
        if (b - a).cross(&(c - a)).norm_squared() > 1e-16 {
            mesh.faces.push(face)
        }
    }
    if mesh.faces.is_empty() {
        return Err("No usable triangles in STL".into());
    }
    Ok(mesh)
}
pub fn import(input: &Path, dir: &Path, laser: bool) -> Result<PathBuf> {
    let mut colors = Vec::new();
    let mesh = if input
        .extension()
        .is_some_and(|e| e.eq_ignore_ascii_case("stl"))
    {
        stl(input)?
    } else {
        fair::read_import(input, &mut colors)?
    };
    let path = dir.join(format!(
        "{}-{}.ply",
        if laser { "Laser" } else { "IR" },
        stamp()
    ));
    write(&mesh, &path)?;
    if !colors.is_empty() {
        crate::tint::imported(&path, &colors)?;
    }
    save_title(&path, &name(input));
    thumbnail(mesh, &path);
    Ok(path)
}
pub fn thumbnail(mesh: Mesh, path: &Path) {
    // A failed thumbnail must not invalidate an intact mesh.
    let _ = super::depth::save_image(&mut super::scan::render(mesh), &path.with_extension("png"));
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn import_and_reopen() {
        let root = std::env::temp_dir().join(format!("depthlab-layers-{}", stamp()));
        fs::create_dir(&root).unwrap();
        assert!(new_folder(&root, "../outside").is_err());
        let folder = new_folder(&root, "Part 24").unwrap();
        assert!(new_folder(&root, "Part 24").is_err());
        let stl = root.join("part.stl");
        let mut b = vec![0; 134];
        b[80] = 1;
        b[108..112].copy_from_slice(&1f32.to_le_bytes());
        b[124..128].copy_from_slice(&2f32.to_le_bytes());
        fs::write(&stl, &b).unwrap();
        let a = import(&stl, &folder, true).unwrap();
        let copy = import(&a, &folder, false).unwrap();
        assert_eq!(choices(&folder).len(), 2);
        assert_eq!(fs::read(&copy).unwrap(), fs::read(&a).unwrap());
        assert!(write(&fair::read_viewer(&a).unwrap(), &a).is_err());
        fs::write(&stl, &b[..129]).unwrap();
        assert!(import(&stl, &folder, true).is_err());
        for f in [
            a.with_extension("title.txt"),
            copy.with_extension("title.txt"),
            a.with_extension("png"),
            copy.with_extension("png"),
            a,
            copy,
            stl,
            folder.join(".dlspace"),
        ] {
            fs::remove_file(f).unwrap()
        }
        fs::remove_dir(folder).unwrap();
        fs::remove_dir(root).unwrap();
    }
}
