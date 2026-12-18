mod alignment;
mod anchors;
mod archive;
mod capture;
mod catalog;
mod closure;
mod dense;
mod depth;
mod detail;
mod evidence;
mod fair;
mod fine;
mod fine_panel;
mod fusion;
mod geometry_tools;
mod home;
mod hybrid;
mod layers;
mod live;
mod marker_track;
mod mesh_export;
mod mesh_gpu;
mod mesh_input;
mod mesh_target;
mod meshes;
mod navigation;
mod observations;
mod optimize;
mod photo;
mod photo_stack;
mod precompute;
mod processing;
mod project;
mod rays;
mod rebuild;
mod recover;
mod registration;
mod retention;
mod review;
mod revisit;
mod samples;
mod scan;
mod sensors;
mod shelf;
mod station;
mod trajectory;
mod view_cube;
mod viewport;
mod workbench;
mod workspace;
mod zero;
use eframe::egui::*;
use review::Take;
use std::path::PathBuf;
// Explorer starts a new console for console-subsystem binaries. Keep the
// existing CLI and inherited terminal intact, release only an unshared GUI console.
#[cfg(windows)]
fn detach_own_console() {
    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn GetConsoleProcessList(ids: *mut u32, len: u32) -> u32;
        fn FreeConsole() -> i32;
    }
    let mut ids = [0u32; 2];
    // SAFETY: kernel32 writes at most two process IDs into the provided buffer.
    unsafe {
        if GetConsoleProcessList(ids.as_mut_ptr(), 2) == 1 && ids[0] == std::process::id() {
            FreeConsole();
        }
    }
}
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .ancestors()
        .nth(2)
        .unwrap()
        .to_owned();
    let mut args = std::env::args_os().skip(1).peekable();
    let mut local = root.join("local");
    if args.peek().is_some_and(|arg| arg == "--audit") {
        args.next();
        if let Some(dir) = args.next() {
            local = dir.into();
        }
        if args.next().is_some() || !local.is_dir() {
            return Err("Use --audit [EXISTING_DIRECTORY]".into());
        }
        for path in library(&local) {
            let t = Take::open(&path)?;
            println!(
                "{} {} {:?} IMU {} CPU {:?} timing {} tail {} first ids {:?}",
                path.display(),
                t.source,
                t.counts,
                t.imu,
                t.cpu,
                t.timing,
                t.tail,
                t.cameras.each_ref().map(|v| v.first().map(|f| f.id))
            )
        }
        return Ok(());
    }
    // Offline shortcuts never acquire hardware.
    let offline = if args
        .peek()
        .is_some_and(|a| a == "--rebuild-project" || a == "--playback")
    {
        let rebuild = args.next().unwrap() == "--rebuild-project";
        let p = std::path::absolute(args.next().ok_or("Expected a local project or recording")?)?;
        if args.next().is_some() || !p.is_file() {
            return Err("Expected one existing project or recording".into());
        }
        local = p.parent().ok_or("No parent directory")?.to_owned();
        Some(if rebuild && p.extension().is_some_and(|e| e == "dlproj") {
            workspace::Offline::Build(project::Project::load(&p)?)
        } else if !rebuild && p.extension().is_some_and(|e| e == "dlproj") {
            let project = project::Project::load(&p)?;
            if project.takes.len() != 1 {
                return Err("Choose a single recording for playback.".into());
            }
            workspace::Offline::Recorded(project)
        } else if !rebuild && p.extension().is_some_and(|e| e == "dlfr") {
            workspace::Offline::Replay(p)
        } else {
            return Err("Use --rebuild-project PROJECT.dlproj, --playback PROJECT.dlproj or --playback TAKE.dlfr".into());
        })
    } else {
        None
    };
    let mesh = if args.peek().is_some_and(|arg| arg == "--view") {
        args.next();
        Some(PathBuf::from(args.next().ok_or("Use --view MESH.ply")?))
    } else {
        None
    };
    if args.peek().is_some_and(|arg| arg == "--library") {
        args.next();
        local = args
            .next()
            .ok_or("Use --library ABSOLUTE_DIRECTORY")?
            .into();
        if !local.is_absolute() {
            return Err("Use --library ABSOLUTE_DIRECTORY".into());
        }
    } else if args.peek().is_some_and(|arg| arg != "--continuous") {
        return depth::cli(&root, &std::env::args().skip(1).collect::<Vec<_>>());
    }
    // Legacy shortcut is harmless. Timing and validation presets have been retired.
    if let Some(arg) = args.next()
        && (arg != "--continuous" || args.next().is_some())
    {
        return Err(
            "Studio scans continuously. Use --library DIRECTORY without a duration.".into(),
        );
    }
    std::fs::create_dir_all(&local)?;
    #[cfg(windows)]
    if std::env::args_os().len() == 1 {
        detach_own_console();
    }
    let options = eframe::NativeOptions {
        depth_buffer: 24,
        viewport: ViewportBuilder::default()
            .with_inner_size([1240., 824.])
            .with_min_inner_size([870., 620.]),
        ..Default::default()
    };
    eframe::run_native(
        "DepthLab Studio",
        options,
        Box::new(move |cc| {
            cc.egui_ctx.set_visuals(Visuals::dark());
            if let Some(win) = std::env::var_os("WINDIR")
                && let Ok(bytes) = std::fs::read(PathBuf::from(win).join("Fonts/segoeui.ttf"))
            {
                let mut fonts = FontDefinitions::default();
                fonts
                    .font_data
                    .insert("Segoe UI".into(), FontData::from_owned(bytes).into());
                fonts
                    .families
                    .entry(FontFamily::Proportional)
                    .or_default()
                    .insert(0, "Segoe UI".into());
                cc.egui_ctx.set_fonts(fonts);
            }
            let gpu = mesh_gpu::Device::default();
            if cc.gl.is_some() {
                gpu.install(&cc.egui_ctx);
            }
            cc.egui_ctx.all_styles_mut(|style| {
                for (key, size) in [
                    (TextStyle::Body, 15.),
                    (TextStyle::Button, 15.),
                    (TextStyle::Small, 13.),
                    (TextStyle::Heading, 22.),
                ] {
                    style.text_styles.insert(key, FontId::proportional(size));
                }
            });
            let mut app = Studio {
                gpu,
                root,
                home: home::Home::new(&local, offline.is_none() && mesh.is_none()),
                sounds: true,
                ..Default::default()
            };
            if let Some(action) = offline {
                app.offline(action);
            }
            if let Some(p) = mesh {
                app.open_mesh(p);
            }
            Ok(Box::new(app))
        }),
    )?;
    Ok(())
}
fn library(local: &std::path::Path) -> Vec<PathBuf> {
    let mut list: Vec<_> = std::fs::read_dir(local)
        .into_iter()
        .flatten()
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|e| e == "dlfr"))
        .collect();
    list.sort();
    list.reverse();
    list
}

#[derive(Default)]
struct Studio {
    home: home::Home,
    gpu: mesh_gpu::Device,
    meshes: meshes::Viewer,
    live: Option<live::Live>,
    root: PathBuf,
    ready: bool,
    sounds: bool,
    setup: workspace::Setup,
    leaving: Option<workspace::Leave>,
}
const MINT: Color32 = Color32::from_rgb(97, 225, 191);
const MUTED: Color32 = Color32::from_rgb(159, 179, 197);
const PANEL: Color32 = Color32::from_rgb(26, 35, 46);
impl eframe::App for Studio {
    fn on_exit(&mut self, gl: Option<&eframe::glow::Context>) {
        if let Some(gl) = gl {
            self.gpu.release(gl);
        }
    }
    fn ui(&mut self, ui: &mut Ui, _: &mut eframe::Frame) {
        *ui.visuals_mut() = Visuals::dark();
        ui.visuals_mut().override_text_color = Some(Color32::from_rgb(230, 238, 246));
        ui.spacing_mut().item_spacing = vec2(9., 8.);
        ui.visuals_mut().selection.bg_fill = Color32::from_rgb(24, 97, 89);
        ui.spacing_mut().button_padding = vec2(10., 6.);
        ui.visuals_mut().extreme_bg_color = Color32::from_rgb(11, 18, 26);
        ui.visuals_mut().widgets.inactive.bg_fill = Color32::from_rgb(50, 67, 83);
        ui.visuals_mut().widgets.hovered.bg_fill = Color32::from_rgb(45, 96, 104);
        ui.visuals_mut().widgets.hovered.bg_stroke = Stroke::new(1., MINT);
        ui.visuals_mut().selection.stroke = Stroke::new(2., MINT);
        ui.visuals_mut().widgets.inactive.weak_bg_fill = Color32::from_rgb(40, 53, 66);
        ui.visuals_mut().widgets.hovered.weak_bg_fill = Color32::from_rgb(47, 70, 84);
        Frame::NONE
            .fill(Color32::from_rgb(16, 23, 32))
            .inner_margin(13.)
            .show(ui, |ui| {
                ui.set_min_size(ui.available_size());
                self.workspace(ui);
            });
    }
}
