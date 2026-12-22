use depthlab_stereo::{Model, Point};
use depthlab_usb::{
    Result,
    recording::{self, Frame},
    session::{self, Event},
};
use std::{
    fs::File,
    io::{Read, Seek},
    path::Path,
};
pub fn model(root: &Path) -> Result<Model> {
    Model::new(&depthlab_calibration::Rig::from_ccf(
        &root.join("local/e49/after/FAST"),
    )?)
}
pub fn cloud(root: &Path, path: &Path, index: usize) -> Result<Vec<Point>> {
    let (l, r) = planes(path, index)?;
    model(root)?.reconstruct(&l, &r)
}
pub fn planes(path: &Path, index: usize) -> Result<(Vec<u8>, Vec<u8>)> {
    let mut file = File::open(path)?;
    let mut magic = [0; 8];
    file.read_exact(&mut magic)?;
    file.rewind()?;
    let mut n = [0; 2];
    let mut pair = [None, None];
    let mut accept = |f: Frame<'_>| -> Result<()> {
        if f.channel < 2 {
            if n[f.channel] == index {
                pair[f.channel] = Some((f.id, f.ticks, f.packet[1536..1536 * 1264].to_vec()));
            }
            n[f.channel] += 1;
        }
        Ok(())
    };
    match &magic {
        b"DLFR0002" => {
            let r = session::replay(file, |_, e| match e {
                Event::Usb(f) => accept(f),
                Event::Jpeg { .. } => Err("Use native USB stereo".into()),
                _ => Ok(()),
            })?;
            r.verify()?;
        }
        b"DLFR0001" => {
            recording::replay(file, accept)?;
        }
        _ if path.file_name().is_some_and(|x| x == "ep83.bin") => {
            let mut dec = recording::Decoder::default();
            let mut buf = vec![0; 262144];
            loop {
                let size = file.read(&mut buf)?;
                if size == 0 {
                    break;
                }
                dec.push(&buf[..size], &mut accept)?;
            }
        }
        _ => return Err("Unknown input".into()),
    }
    let [Some((i, t, l)), Some((j, u, r))] = pair else {
        return Err("No complete pair at that position".into());
    };
    if (i, t) != (j, u) {
        return Err("Stereo timestamps or IDs differ".into());
    }
    Ok((l, r))
}
pub fn cli(root: &Path, args: &[String]) -> Result<()> {
    match args {
 [arg,input,first,out] if arg=="--color-burst"=>crate::burst::run(root,Path::new(input),first.parse()?,Path::new(out))?,
 [arg,input,first,out] if arg=="--hallway"=>crate::room::hallway(root,Path::new(input),first.parse()?,Path::new(out))?,
 [arg,path] if arg=="--rgb-review"=>crate::tint::review(Path::new(path))?,
 [arg,input,out] if arg=="--room-mesh"=>{
    let mut project=crate::project::Project::room();
    project.add(Path::new(input))?;
    let (msg,_,_)=crate::scan::build_prepared(root,&project,Path::new(out),None,|_,_,_|Ok(()))?;
    crate::console::report!("{msg}");
 },
 [arg,input,out] if arg=="--room-probe"=>crate::room::probe(root,Path::new(input),Path::new(out))?,
 [arg,path] if arg=="--ir-landmarks"=>depthlab_stereo::pairs::landmarks(std::io::stdin().lock(),std::io::BufWriter::new(std::io::stdout().lock()),Path::new(path))?,
 [arg] if arg=="--pose-graph"=>depthlab_stereo::trajectory::run(std::io::stdin().lock(),std::io::BufWriter::new(std::io::stdout().lock()))?,
 [arg] if arg=="--feature-pairs"=>depthlab_stereo::pairs::run(std::io::stdin().lock(),std::io::BufWriter::new(std::io::stdout().lock()))?,
 [arg,take,trace,out,pitch,rest @ ..] if arg=="--finish-detail" && rest.len()<=1=>{
    let mesh=if matches!(pitch.as_str(),"auto"|"adaptive"|"high"){
        let quality=match pitch.as_str() {
            "adaptive"=>crate::quality::Quality::Adaptive,
            "high"=>crate::quality::Quality::High,
            _=>crate::quality::Quality::Standard,
        };
        if !rest.is_empty(){return Err("Depth scale needs a fixed pitch".into());}
        crate::detail::controlled(root,Path::new(take),Path::new(trace),Path::new(out),crate::detail::Job{quality,limit:None,source:None,standard_pitch:1.},&std::sync::atomic::AtomicBool::new(false),Default::default())?
    }else{
        let spacing=pitch.parse()?;
        let scale=rest.first().map(|s|s.parse()).transpose()?.unwrap_or(spacing);
        crate::detail::finish(root,Path::new(take),Path::new(trace),Path::new(out),spacing,scale)?
    };
    crate::console::report!("{} triangles",mesh.faces.len());
 },
 [arg,take,trace,out,rays] if arg=="--detail-inputs"=>crate::observations::detail_inputs(root,Path::new(take),Path::new(trace),Path::new(out),Path::new(rays),None,&std::sync::atomic::AtomicBool::new(false))?,
 [arg,take,trace,out,rays,maps] if arg=="--detail-stream"=>crate::observations::detail_inputs(root,Path::new(take),Path::new(trace),Path::new(out),Path::new(rays),Some((Path::new(maps),Default::default())),&std::sync::atomic::AtomicBool::new(false))?,
 [arg,source,out] if arg=="--stereo-depth"=>crate::dense::run(Path::new(source),Path::new(out))?,
 [arg,source,out,pitch,backend] if arg=="--refine-volume"=>{
    use depthlab_stereo::volume::detail::{reconstruct_refined,Refinement};
    let out=Path::new(out);
    if out.exists() || out.extension().is_none_or(|s|s!="ply") || out.with_extension("support").exists(){return Err("Choose a fresh .ply path".into());}
    let (gpu,adaptive)=match backend.as_str(){"cpu"=>(false,true),"gpu"=>(true,true),"full"=>(true,false),_=>return Err("Use cpu, gpu or full".into())};
    let start=std::time::Instant::now();
    let (mesh,support)=reconstruct_refined(&mut File::open(source)?,pitch.parse()?,Refinement{available:super::fair::detail_memory(),gpu,adaptive},||Ok(()))?;
    mesh.save(out)?;
    super::support::save(out,&support)?;
    crate::console::report!("{} triangles in {:?}",mesh.faces.len(),start.elapsed());
 },
 [arg,source,out,pitch,rest @ ..] if arg=="--detail-volume" && rest.len()<=1=>{
    let mut f=File::open(source)?;
    let out=Path::new(out);
    if out.extension().is_none_or(|s|s!="ply") || out.with_extension("support").exists() {
        return Err("Choose a fresh .ply and confidence path".into());
    }
    let spacing=pitch.parse()?;
    let scale=rest.first().map(|s|s.parse()).transpose()?.unwrap_or(spacing);
    let (mesh, support)=depthlab_stereo::volume::detail::reconstruct_tiled(&mut f,spacing,scale,super::fair::detail_memory(),||Ok(()))?;
    mesh.save(out)?;
    super::support::save(out,&support)?;
    crate::console::report!("{} triangles",mesh.faces.len());
 },
 [arg,take,out] if arg=="--motion-csv"=>crate::observations::motion(Path::new(take),Path::new(out))?,
 [arg,take,poses,out,far] if arg=="--point-replay"=>crate::samples::points(root,Path::new(take),Path::new(poses),Path::new(out),far.parse()?)?,
 [arg,take,poses,out,far] if arg=="--coverage-audit"=>crate::samples::coverage(root,Path::new(take),Path::new(poses),Path::new(out),far.parse()?)?,
 [arg,take,poses,path,stride] if arg=="--rays"=>crate::rays::export(root,take,poses,path,stride.parse()?)?,
 [arg,tail @ ..] if matches!(arg.as_str(),"--oriented"|"--oriented-detail"|"--oriented-rescue")=>crate::archive::run(root,tail,arg)?,
 [arg,take,out] if matches!(arg.as_str(),"--pressure"|"--pressure-burst"|"--pressure-recorded")=>crate::live::pressure::pressure(root,Path::new(take),Path::new(out),arg)?,
 [arg,take,trace,links,out] if arg=="--close-inertial"=>crate::closure::run(Some(Path::new(take)),Path::new(trace),Path::new(links),Path::new(out))?,
 [arg,trace,links,out] if arg=="--close-loops"=>crate::closure::run(None,Path::new(trace),Path::new(links),Path::new(out))?,
 [arg,dir,out] if arg=="--landmarks"=>crate::observations::landmarks(Path::new(dir),Path::new(out))?,
 [arg,take,poses,dir] if matches!(arg.as_str(),"--rgbd"|"--rgbd-motion")=>crate::observations::run(root,Path::new(take),Path::new(poses),Path::new(dir),arg=="--rgbd-motion")?,
 [arg,take,csv,out] if arg=="--recover"=>crate::recover::run(root,Path::new(take),Path::new(csv),Path::new(out))?,
 [arg,take,csv,out] if arg=="--optimize"||arg=="--optimize-model"||arg=="--optimize-anchored"=>crate::optimize::run(root,Path::new(take),Path::new(csv),Path::new(out),arg=="--optimize-anchored",arg=="--optimize-model")?,
 [arg,take,stride,out] if arg=="--marker-track"||arg=="--marker-windows"=>crate::marker_track::run(root,Path::new(take),stride.parse()?,Path::new(out),arg=="--marker-windows")?,
 [arg,dir] if arg=="--board-motion"=>depthlab_stereo::markers::board_motion(&model(root)?,Path::new(dir))?,
 [arg,take,src,out] if arg=="--hybrid"=>crate::hybrid::run(root,Path::new(take),(src!="-").then(||Path::new(src)),Path::new(out),true,false)?,
 [arg,take,src,out,params @ ..] if arg=="--plane-mesh"||arg=="--marker-mesh"||arg=="--mesh-poses"||arg=="--shadow-mesh"||arg=="--consistent-mesh"||arg=="--quality-mesh"||arg=="--adaptive-mesh"=>crate::scan::pose_mesh(root,Path::new(take),Path::new(src),Path::new(out),arg,params)?,
 [arg,take,first] if arg=="--repeatability"=>crate::samples::repeat(root,Path::new(take),first.parse()?)?,
 [arg,take,poses,mesh,dst] if arg=="--evidence"=>crate::samples::audit(root,Path::new(take),Path::new(poses),Path::new(mesh),Path::new(dst))?,
 [arg,tail @ ..] if arg=="--samples"=>crate::samples::run(root,tail)?,
 [arg,tail @ ..] if arg=="--photo-stack"=>crate::photo_stack::run(root,tail)?,
 [arg] if arg=="--local-bench"=>depthlab_stereo::detail_bench::run_mode(true)?,
 [arg] if arg=="--detail-bench"=>depthlab_stereo::detail_bench::run()?,
 [arg,tail @ ..] if matches!(arg.as_str(),"--fine"|"--refine"|"--relief"|"--hq"|"--dual"|"--dual-fixed")=>crate::fine::run(root,tail,arg)?,
 [arg,path,index,out] if arg=="--texture-view"=>{
     let take = crate::review::Take::read(Path::new(path),Some(index.parse::<usize>()?))?;
     let frame=&take.cameras[2][0];
     let [w,h]=frame.size;
     let mut enc=png::Encoder::new(File::create_new(out)?,w as u32,h as u32);
     enc.set_color(png::ColorType::Grayscale);
     enc.set_depth(png::BitDepth::Eight);
     let mut writer=enc.write_header()?;
     writer.write_image_data(&frame.pixels)?;
     writer.finish()?;
     println!("texture tick {} nearest cached stereo pair {:?}", frame.tick, take.cameras[0].iter().enumerate().min_by_key(|(_,f)| (f.tick.wrapping_sub(frame.tick) as i32).unsigned_abs()).map(|(_,f)|(f.ordinal,f.tick)));
 }
 [arg,path,out] if arg=="--illumination"=>crate::evidence::compare(Path::new(path),Path::new(out))?,
 [arg,path,out] if arg=="--mesh-including-preview"=>{let mut p=crate::project::Project::default();p.add(Path::new(path))?;let (msg,_)=crate::scan::reconstruct(root,&p,Path::new(out),true)?;crate::console::report!("{msg}");}
 [arg,path,out,pitch] if arg=="--smooth-mesh"=>crate::fair::run(root,Path::new(path),Path::new(out),pitch.parse()?)?,
[arg,recipe,out,times @ ..] if arg=="--mesh-stages"=>crate::scan::stages(root,Path::new(recipe),Path::new(out),times)?,
[arg,path,out] if arg=="--mesh"=>{let (msg,_)=crate::scan::build(root,Path::new(path),Path::new(out))?;crate::console::report!("{msg}");}
        [arg,path,start] if arg=="--rate-test"=> crate::live::rate_test(root,Path::new(path),start.parse()?)?,
        [arg,path] if arg=="--stress-scan"||arg=="--stress-detail"=>crate::live::stress(root, Path::new(path),arg=="--stress-detail")?,
        [arg, path] if arg == "--replay-depth" => crate::live::audit(root, Path::new(path),false,None)?,
[arg,path] if arg=="--replay-hybrid"=>crate::live::audit(root,Path::new(path),true,None)?,
[arg,path,out,start,end] if arg=="--score-gap"=>crate::live::audit_range(root,Path::new(path),false,Some(Path::new(out)),Some(start.parse()?..end.parse()?),false,(false,false,false))?,
[arg,path,out] if arg=="--score-auto"=>crate::live::audit_range(root,Path::new(path),true,Some(Path::new(out)),None,true,(false,false,false))?,
[arg,path,out] if arg=="--score-detail-default-paced"=>crate::live::audit_range(root,Path::new(path),false,Some(Path::new(out)),None,false,(false,false,true))?,
[arg,path,out] if matches!(arg.as_str(),"--score-complete"|"--score-recovery"|"--score-recovery-paced"|"--score-detail-recovery"|"--score-detail-paced")=>crate::live::audit_range(root,Path::new(path),false,Some(Path::new(out)),None,false,(!arg.ends_with("-paced"),arg!="--score-complete",arg.starts_with("--score-detail-")))?,
        [arg,path,out] if arg=="--score-markerless"=>crate::live::audit(root,Path::new(path),false,Some(Path::new(out)))?,
[arg,path,out] if arg=="--score"=>crate::live::audit(root,Path::new(path),true,Some(Path::new(out)))?,
        [arg, path, index] if arg == "--benchmark" => {
            let m = model(root)?;
            let mut g = depthlab_stereo::gpu::Preview::new()?;
            println!("{}", g.name);
            let (l, r) = planes(Path::new(path), index.parse()?)?;
            let dense=m.grid(&l,&r)?;
            let mut errors=Vec::new();
            for i in 0..10 {
                let t = std::time::Instant::now();
                let pts = g.compute(&m, &l, &r)?;
                println!("{} {:?} near {}", pts.len(), t.elapsed(),pts.iter().filter(|p|p.xyz[2]<220.).count());
                if i==0{
                    errors.extend(pts.iter().filter_map(|p|{
                        let q=dense[m.ray_index(p)?]?;
                        Some((p.xyz[2]-q.xyz[2]).abs())
                    }));
                }
            }
            if errors.is_empty(){return Err("No shared rays".into())}
            errors.sort_unstable_by(f32::total_cmp);
            println!("{} shared rays, absolute Z delta median {:.4} p90 {:.4}",errors.len(),errors[errors.len()/2],errors[errors.len()*9/10]);
        }
        [arg, path, start, dest] if arg == "--stationary" => {
            let m = model(root)?;
            let first = start.parse::<usize>()?;
            let mut grids = vec![];
            for index in first..first.checked_add(7).ok_or("index overflow")? {
                let (l, r) = planes(Path::new(path), index)?;
                let grid = m.grid(&l, &r)?;
                let count = grid.iter().flatten().count();
                println!(
                    "pair {} points {count} near {}",
                    index + 1,
                    grid.iter().flatten().filter(|p| p.xyz[2] < 220.).count()
                );
                if count < 200 {
                    return Err("insufficient texture in stationary sequence".into());
                }
                grids.push(grid);
            }
            let points = depthlab_stereo::stationary(&grids)?;
            depthlab_stereo::export(Path::new(dest), &points)?;
            preview(points, &format!("{dest}.png"))?;
        }
        [arg, files @ ..] if arg == "--board-check" => {
            let m = model(root)?;
            for p in files {
                let (rms, max, width) = m.board(Path::new(p))?;
                println!("{p} vertical RMS {rms:.3} peak {max:.3} width {width:.3}");
            }
        }
        [arg, path, index, dest] if arg == "--preview" => {
            preview(cloud(root, Path::new(path), index.parse()?)?, dest)?;
        }
        [arg, path, index, dest] if arg == "--cloud" => {
            let mut p = cloud(root, Path::new(path), index.parse()?)?;
            p.sort_by(|a, b| a.xyz[2].total_cmp(&b.xyz[2]));
            println!(
                "{} points depth 10/50/90 {:?}",
                p.len(),
                [1, 5, 9].map(|i| p[i * p.len() / 10].xyz[2])
            );
            depthlab_stereo::export(Path::new(dest), &p)?;
        }
        _ => return Err("Use --rgb-review MESH.ply, --color-burst EP83 FIRST_LIT NEW_DIR, --hallway EP83 FIRST_LIT NEW_DIR, --room-probe EP83 NEW.ply, --room-mesh DLFR NEW.ply, --refine-volume MAPS NEW.ply PITCH cpu|gpu|full, --stereo-depth INPUT.rays NEW.bin, --detail-inputs TAKE POSES NEW_DIR NEW.rays, --finish-detail TAKE POSES NEW_DIR PITCH [DEPTH_SCALE]|auto|adaptive|high, --detail-volume MAPS NEW.ply PITCH [DEPTH_SCALE], --motion-csv TAKE NEW.csv, --point-replay TAKE POSES NEW.ply FAR, --coverage-audit TAKE POSES NEW.bin FAR, --close-inertial TAKE TRACE LANDMARKS NEW.csv, --close-loops TRACE LANDMARKS NEW.csv, --score-detail-paced or --score-detail-recovery TAKE NEW.csv, --landmarks RGBD NEW.csv, --score-recovery[-paced] TAKE NEW.csv, --score-complete TAKE NEW.csv, --rgbd[-motion] TAKE POSES NEW_DIR, --adaptive-mesh TAKE POSES NEW.ply, --repeatability TAKE FIRST, --samples TAKE POSES NEW.bin STRIDE base|local CX CY CZ NX NY NZ, --local-bench, --evidence TAKE POSES MESH NEW.ply, --plane-mesh TAKE POSES NEW.ply CX CY CZ NX NY NZ UX UY UZ HX HY HZ, --smooth-mesh INPUT.ply NEW.ply PITCH, --score-auto TAKE NEW.csv, --score-gap TAKE NEW.csv FIRST END, --optimize-model TAKE POSES NEW.csv, --photo-stack TAKE POSES NEW_DIR CX CY CZ NX NY NZ, --score-markerless TAKE NEW.csv, --score TAKE NEW.csv, --recover TAKE BASE.poses.csv NEW.csv, --optimize-anchored TAKE POSES NEW.csv, --quality-mesh TAKE POSES NEW.ply, --consistent-mesh TAKE POSES NEW.ply, --shadow-mesh TAKE POSES NEW.ply, --mesh-poses TAKE POSES NEW.ply, --marker-mesh TAKE GEOMETRY NEW.ply, --hybrid TAKE POSES_OR_DASH NEW.csv, --replay-hybrid TAKE, --optimize TAKE POSES NEW.csv, --marker-track TAKE STRIDE NEW.csv, --marker-windows TAKE STRIDE NEW.csv, --board-motion DIR, --hq, --relief or --refine TAKE POSES NEW.ply PITCH MIB STRIDE X0 X1 Y0 Y1 Z0 Z1, --stress-detail FILE, --stress-scan FILE, --mesh-stages PROJECT NEW.ply 15 30 60, --mesh FILE NEW.ply, --rate-test FILE FIRST, --cloud FILE INDEX NEW.ply, --stationary FILE FIRST NEW.ply, --preview FILE INDEX NEW.png, --benchmark FILE INDEX, --replay-depth FILE or --board-check CSV...".into()),
    }
    Ok(())
}

fn preview(points: Vec<Point>, dest: &str) -> Result<()> {
    let mut scene = crate::viewport::Scene::new(points);
    save_image(&mut scene, Path::new(dest))
}
pub fn save_image(scene: &mut crate::viewport::Scene, dest: &Path) -> Result<()> {
    let image = scene.render(1000, 720);
    let mut encoder =
        png::Encoder::new(std::io::BufWriter::new(File::create_new(dest)?), 1000, 720);
    encoder.set_color(png::ColorType::Rgb);
    encoder.set_depth(png::BitDepth::Eight);
    let mut writer = encoder.write_header()?;
    writer.write_image_data(
        &image
            .pixels
            .iter()
            .flat_map(|c| [c.r(), c.g(), c.b()])
            .collect::<Vec<_>>(),
    )?;
    writer.finish()?;
    Ok(())
}
