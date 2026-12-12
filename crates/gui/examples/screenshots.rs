//! Headless screenshots of all views without a GPU: egui tessellates, a
//! small software rasterizer (triangles, texture, premultiplied alpha,
//! blending in gamma space like egui) writes PNGs.
//!
//!     cargo run --release -p mulabit-gui --example screenshots [target_dir]
//!     cargo run --release -p mulabit-gui --example screenshots -- [target_dir] \
//!         --deck <file.dat> [--ref <listing.L>] [--config <parameters.toml>]
//!
//! Default target: ../.scratch/gui (relative to the workspace). With
//! `--deck` only the views of that deck (light theme, file name
//! `<stem>_<nr>_<view>.png`, stem = lower-case file name); `--ref` loads a
//! listing for the comparison view, `--config` parameters (e.g.
//! `original_params.toml` for comparing with an reference listing).
//!
//!     cargo run --release -p mulabit-gui --example screenshots -- [target_dir] \
//!         --project <project.json>
//!
//! With `--project` the aircraft three-view, the project V-n diagram and
//! the normal modes and the stick-model views (model, picking tooltip, 3D,
//! distributions; light and dark) and the views of the generated component decks
//! (`<stem>_<view>.png`).
//!
//! `--selection-only` (with `--project`) renders only the design-variable
//! selection of the optimizer page (`<stem>_00gs_entwurfsvariablen_*.png`),
//! without running the optimizer.
//!
//! `--skip-optimizer` (with `--project`) leaves out the optimizer result
//! page, which needs a full lay-up optimization (several minutes).
//!
//! `--relative-paths` keeps the project path as given (relative to the
//! working directory) instead of making it absolute, so the path shown in
//! the header and status bar contains no user directory (README images).
//!
//! `--lang en` renders the English GUI; the file names get the suffix
//! `_en` (German is the default, without suffix).
//!
//! The PNG file names (German view names) are output names and stay as
//! they are.

use egui::{Color32, Pos2, TextureId};
use mulabit_gui::app::{CalcStatus, MulabitApp, Nav};
use mulabit_gui::i18n::Lang;
use mulabit_gui::views::aero_panels::Selection;
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::OnceLock;
use std::time::{Duration, Instant};

/// GUI language of the screenshots (`--lang`).
static LANG: OnceLock<Lang> = OnceLock::new();

/// Only the design-variable selection of the project (`--selection-only`).
static SELECTION_ONLY: OnceLock<bool> = OnceLock::new();

/// Leave out the optimizer result page (`--skip-optimizer`).
static SKIP_OPTIMIZER: OnceLock<bool> = OnceLock::new();

/// Keep the project path relative (`--relative-paths`).
static RELATIVE_PATHS: OnceLock<bool> = OnceLock::new();

fn lang() -> Lang {
    LANG.get().copied().unwrap_or_default()
}

/// Screenshot width [px].
const WIDTH: usize = 1440;
/// Screenshot height [px].
const HEIGHT: usize = 900;

/// Triangles with |2·area| below this are skipped as degenerate [px²]
/// (avoids dividing by ~0 in the barycentric weights; such triangles cover
/// no pixel centre anyway).
const DEGENERATE_AREA_PX2: f32 = 1e-8;

/// Barycentric tolerance for "pixel centre inside the triangle" [-]:
/// slightly negative so that pixel centres on a shared edge are not missed
/// by both neighbours (no hairline gaps); a larger magnitude would bleed
/// over edges.
const INSIDE_TOLERANCE: f32 = -1e-4;

/// Frames run before a screenshot (layout settles, textures upload).
const FRAMES_PER_SHOT: usize = 4;

/// Maximum wait for a background computation.
const COMPUTE_TIMEOUT: Duration = Duration::from_secs(20);

/// Poll interval while waiting for a computation.
const POLL_INTERVAL: Duration = Duration::from_millis(10);

/// Minimum wait after loading parameters (the recomputation is debounced).
const DEBOUNCE_WAIT: Duration = Duration::from_millis(300);

/// A texture as plain RGBA pixels.
struct Texture {
    width: usize,
    height: usize,
    pixels: Vec<Color32>,
}

/// Software rasterizer: frame buffer and the egui textures.
struct Raster {
    pixels: Vec<Color32>,
    textures: HashMap<TextureId, Texture>,
}

impl Raster {
    /// Applies egui's texture updates (full images and patches).
    fn apply(&mut self, textures_delta: &egui::TexturesDelta) {
        for (id, deltas) in &textures_delta.set {
            for delta in deltas {
                let egui::ImageData::Color(image) = &delta.image;
                let [width, height] = image.resolution();
                match delta.pos {
                    None => {
                        self.textures.insert(
                            *id,
                            Texture {
                                width,
                                height,
                                pixels: image.pixels().to_vec(),
                            },
                        );
                    }
                    Some([x0, y0]) => {
                        if let Some(texture) = self.textures.get_mut(id) {
                            for y in 0..height {
                                for x in 0..width {
                                    texture.pixels[(y0 + y) * texture.width + x0 + x] =
                                        image.pixels()[y * width + x];
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    /// Nearest-neighbour texture lookup, RGBA in [0, 1] (white without a
    /// texture).
    fn sample(&self, id: TextureId, u: f32, v: f32) -> [f32; 4] {
        let Some(texture) = self.textures.get(&id) else {
            return [1.0; 4];
        };
        let x = ((u * texture.width as f32) as isize).clamp(0, texture.width as isize - 1) as usize;
        let y =
            ((v * texture.height as f32) as isize).clamp(0, texture.height as isize - 1) as usize;
        let color = texture.pixels[y * texture.width + x];
        [
            color.r() as f32 / 255.0,
            color.g() as f32 / 255.0,
            color.b() as f32 / 255.0,
            color.a() as f32 / 255.0,
        ]
    }

    /// Rasterizes the meshes: barycentric interpolation of vertex color and
    /// uv, "source over" blending with premultiplied alpha:
    /// out = src + dst·(1 - src_alpha).
    fn draw(&mut self, primitives: &[egui::ClippedPrimitive], pixels_per_point: f32) {
        for primitive in primitives {
            let egui::epaint::Primitive::Mesh(mesh) = &primitive.primitive else {
                continue;
            };
            let clip = primitive.clip_rect;
            let (clip_x0, clip_y0) = (
                (clip.min.x * pixels_per_point).max(0.0) as usize,
                (clip.min.y * pixels_per_point).max(0.0) as usize,
            );
            let (clip_x1, clip_y1) = (
                ((clip.max.x * pixels_per_point).ceil() as usize).min(WIDTH),
                ((clip.max.y * pixels_per_point).ceil() as usize).min(HEIGHT),
            );
            for triangle in mesh.indices.chunks(3) {
                let vertices = [
                    &mesh.vertices[triangle[0] as usize],
                    &mesh.vertices[triangle[1] as usize],
                    &mesh.vertices[triangle[2] as usize],
                ];
                let corners: Vec<Pos2> = vertices
                    .iter()
                    .map(|v| Pos2::new(v.pos.x * pixels_per_point, v.pos.y * pixels_per_point))
                    .collect();
                // twice the signed triangle area
                let area = (corners[1].x - corners[0].x) * (corners[2].y - corners[0].y)
                    - (corners[2].x - corners[0].x) * (corners[1].y - corners[0].y);
                if area.abs() < DEGENERATE_AREA_PX2 {
                    continue;
                }
                let x_min = (corners
                    .iter()
                    .map(|p| p.x)
                    .fold(f32::INFINITY, f32::min)
                    .floor()
                    .max(clip_x0 as f32)) as usize;
                let x_max = (corners
                    .iter()
                    .map(|p| p.x)
                    .fold(f32::NEG_INFINITY, f32::max)
                    .ceil()
                    .min(clip_x1 as f32)) as usize;
                let y_min = (corners
                    .iter()
                    .map(|p| p.y)
                    .fold(f32::INFINITY, f32::min)
                    .floor()
                    .max(clip_y0 as f32)) as usize;
                let y_max = (corners
                    .iter()
                    .map(|p| p.y)
                    .fold(f32::NEG_INFINITY, f32::max)
                    .ceil()
                    .min(clip_y1 as f32)) as usize;
                for y in y_min..y_max {
                    for x in x_min..x_max {
                        let (centre_x, centre_y) = (x as f32 + 0.5, y as f32 + 0.5);
                        // barycentric weights w0, w1, w2 of the pixel centre
                        let w0 = ((corners[1].x - centre_x) * (corners[2].y - centre_y)
                            - (corners[2].x - centre_x) * (corners[1].y - centre_y))
                            / area;
                        let w1 = ((corners[2].x - centre_x) * (corners[0].y - centre_y)
                            - (corners[0].x - centre_x) * (corners[2].y - centre_y))
                            / area;
                        let w2 = 1.0 - w0 - w1;
                        if w0 < INSIDE_TOLERANCE || w1 < INSIDE_TOLERANCE || w2 < INSIDE_TOLERANCE {
                            continue;
                        }
                        let u =
                            w0 * vertices[0].uv.x + w1 * vertices[1].uv.x + w2 * vertices[2].uv.x;
                        let v =
                            w0 * vertices[0].uv.y + w1 * vertices[1].uv.y + w2 * vertices[2].uv.y;
                        let texel = self.sample(mesh.texture_id, u, v);
                        let mut source = [0f32; 4];
                        for k in 0..4 {
                            let channel = |i: usize| vertices[i].color.to_array()[k] as f32 / 255.0;
                            source[k] =
                                (w0 * channel(0) + w1 * channel(1) + w2 * channel(2)) * texel[k];
                        }
                        let destination = &mut self.pixels[y * WIDTH + x];
                        let destination_rgba = destination.to_array();
                        let mut blended = [0u8; 4];
                        for k in 0..4 {
                            blended[k] = ((source[k]
                                + destination_rgba[k] as f32 / 255.0 * (1.0 - source[3]))
                                .clamp(0.0, 1.0)
                                * 255.0
                                + 0.5) as u8;
                        }
                        *destination = Color32::from_rgba_premultiplied(
                            blended[0], blended[1], blended[2], blended[3],
                        );
                    }
                }
            }
        }
    }
}

/// Writes the frame buffer as an opaque RGBA PNG.
fn save(pixels: &[Color32], path: &Path) {
    let file = std::fs::File::create(path).expect("PNG anlegen");
    let mut encoder = png::Encoder::new(std::io::BufWriter::new(file), WIDTH as u32, HEIGHT as u32);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    let data: Vec<u8> = pixels
        .iter()
        .flat_map(|c| [c.r(), c.g(), c.b(), 255])
        .collect();
    encoder
        .write_header()
        .unwrap()
        .write_image_data(&data)
        .unwrap();
}

/// Runs one egui frame and returns the tessellated primitives.
fn run_frame(
    ctx: &egui::Context,
    app: &mut MulabitApp,
    raster: &mut Raster,
    pointer: Option<Pos2>,
) -> Vec<egui::ClippedPrimitive> {
    let mut events = Vec::new();
    if let Some(pos) = pointer {
        events.push(egui::Event::PointerMoved(pos));
    }
    let input = egui::RawInput {
        screen_rect: Some(egui::Rect::from_min_size(
            Pos2::ZERO,
            egui::vec2(WIDTH as f32, HEIGHT as f32),
        )),
        events,
        ..Default::default()
    };
    let output = ctx.run_ui(input, |ui| app.draw(ui));
    raster.apply(&output.textures_delta);
    ctx.tessellate(output.shapes, output.pixels_per_point)
}

/// Renders the current view to `<dir>/<name>.png`.
fn shot(
    ctx: &egui::Context,
    app: &mut MulabitApp,
    raster: &mut Raster,
    dir: &Path,
    name: &str,
    pointer: Option<Pos2>,
) {
    let mut primitives = Vec::new();
    // the headless frames carry no time: tooltips without delay and
    // fade-in
    ctx.all_styles_mut(|style| {
        style.interaction.tooltip_delay = 0.0;
        style.animation_time = 0.0;
    });
    for _ in 0..FRAMES_PER_SHOT {
        primitives = run_frame(ctx, app, raster, pointer);
    }
    let background = ctx.global_style().visuals.window_fill;
    raster.pixels = vec![background; WIDTH * HEIGHT];
    raster.draw(&primitives, 1.0);
    let suffix = match lang() {
        Lang::De => "",
        Lang::En => "_en",
    };
    let path = dir.join(format!("{name}{suffix}.png"));
    save(&raster.pixels, &path);
    println!("{}", path.display());
}

/// Opens a deck and waits for the background computation.
fn open(ctx: &egui::Context, raster: &mut Raster, root: &Path, file: &str) -> MulabitApp {
    let mut app = MulabitApp::default();
    app.persistent.lang = lang();
    mulabit_gui::i18n::set_lang(lang());
    app.open_path(&root.join(file));
    let start = Instant::now();
    loop {
        run_frame(ctx, &mut app, raster, None);
        if matches!(
            app.calc_status,
            CalcStatus::Ok { .. } | CalcStatus::Error(_)
        ) || start.elapsed() > COMPUTE_TIMEOUT
        {
            break;
        }
        std::thread::sleep(POLL_INTERVAL);
    }
    app
}

fn main() {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mut dir: Option<PathBuf> = None;
    let (mut deck, mut reference, mut config): (Option<PathBuf>, Option<PathBuf>, Option<PathBuf>) =
        (None, None, None);
    let mut project: Option<PathBuf> = None;
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--deck" => deck = args.next().map(PathBuf::from),
            "--ref" => reference = args.next().map(PathBuf::from),
            "--config" => config = args.next().map(PathBuf::from),
            "--project" => project = args.next().map(PathBuf::from),
            "--selection-only" => SELECTION_ONLY.set(true).unwrap(),
            "--skip-optimizer" => SKIP_OPTIMIZER.set(true).unwrap(),
            "--relative-paths" => RELATIVE_PATHS.set(true).unwrap(),
            "--lang" => {
                let lang = match args.next().as_deref() {
                    Some("en") => Lang::En,
                    Some("de") => Lang::De,
                    other => panic!("--lang de|en expected, got {other:?}"),
                };
                LANG.set(lang).unwrap();
            }
            _ => dir = Some(PathBuf::from(arg)),
        }
    }
    let dir = dir.unwrap_or_else(|| root.join("../.scratch/gui"));
    std::fs::create_dir_all(&dir).unwrap();
    if let Some(project) = project {
        project_shots(&project, &dir);
        return;
    }
    if let Some(deck) = deck {
        deck_shots(&deck, reference.as_deref(), config.as_deref(), &dir);
        return;
    }
    for dark in [false, true] {
        let ctx = egui::Context::default();
        ctx.set_fonts(mulabit_gui::views::fonts());
        ctx.set_visuals(if dark {
            egui::Visuals::dark()
        } else {
            egui::Visuals::light()
        });
        let mut raster = Raster {
            pixels: vec![],
            textures: HashMap::new(),
        };
        let theme = if dark { "dunkel" } else { "hell" };
        // public example (wing with structure): all input pages
        let mut app = open(&ctx, &mut raster, &root, "examples/legacy/LEGACY.DAT");
        for (nav, name) in [
            (Nav::Planform, "01_grundriss"),
            (Nav::CrossSection, "02_querschnitt"),
            (Nav::Materials, "03_werkstoffe"),
            (Nav::Aerodynamics, "04_aerodynamik"),
            (Nav::Masses, "05_massen"),
        ] {
            app.persistent.nav = nav;
            shot(
                &ctx,
                &mut app,
                &mut raster,
                &dir,
                &format!("legacy_{name}_{theme}"),
                None,
            );
        }
        if !dark {
            use mulabit_gui::section::{Overlay, StressUnit};
            use mulabit_gui::views::cross_section::SectionKey;
            app.persistent.nav = Nav::CrossSection;
            // core segment stream, laminates, thickness x6, segment selected
            app.view_state.section_thickness_exaggeration = 6.0;
            app.view_state.section_overlay = Overlay::Laminate;
            app.view_state.section_selection = Some(SectionKey::Segment(3));
            shot(
                &ctx,
                &mut app,
                &mut raster,
                &dir,
                "legacy_02b_querschnitt_laminat_dicke6_hell",
                None,
            );
            app.view_state.section_selection = None;
            app.view_state.section_thickness_exaggeration = 4.0;
            for (overlay, unit, name) in [
                (
                    Overlay::TauT,
                    StressUnit::MPa,
                    "02d_querschnitt_tau_torsion_mpa",
                ),
                (
                    Overlay::Tau,
                    StressUnit::NPerCm2,
                    "02e_querschnitt_tau_gesamt",
                ),
                (Overlay::Margin, StressUnit::NPerCm2, "02f_querschnitt_rf"),
            ] {
                app.view_state.section_overlay = overlay;
                app.view_state.section_stress_unit = unit;
                shot(
                    &ctx,
                    &mut app,
                    &mut raster,
                    &dir,
                    &format!("legacy_{name}_hell"),
                    None,
                );
            }
            // computed station y = 1.201 (`*T` output)
            app.view_state.section_y_m = 1.201;
            app.view_state.section_overlay = Overlay::Sigma;
            shot(
                &ctx,
                &mut app,
                &mut raster,
                &dir,
                "legacy_02g_querschnitt_y1201_sigma_hell",
                None,
            );
            // arbitrary position: marked preview + raw text
            app.view_state.section_y_m = 2.0;
            app.view_state.show_raw_text_panel = true;
            app.jump_to_line(app.input.structure.strt_cards[0].line);
            shot(
                &ctx,
                &mut app,
                &mut raster,
                &dir,
                "legacy_02c_querschnitt_y2_vorschau_rohtext_hell",
                None,
            );
            app.view_state.show_raw_text_panel = false;
            app.persistent.nav = Nav::Planform;
            app.view_state.planform_selection =
                Some(mulabit_gui::views::planform::PlanformKey::StrtStation(0));
            shot(
                &ctx,
                &mut app,
                &mut raster,
                &dir,
                "legacy_01b_grundriss_station_hell",
                None,
            );
        }
        // the example with its reference listing (if present, it is not
        // public): V-n and output
        let mut app = open(&ctx, &mut raster, &root, "examples/legacy/LEGACY.DAT");
        let reference = root.join("examples/legacy/LEGACY.L");
        if reference.exists() {
            app.load_reference(&reference);
        }
        for (nav, name) in [
            (Nav::Planform, "01_grundriss"),
            (Nav::CrossSection, "02_querschnitt"),
            (Nav::VnDiagram, "06_vn"),
            (Nav::SectionLoads, "07_schnittlasten"),
            (Nav::Comparison, "08_vergleich"),
        ] {
            app.persistent.nav = nav;
            shot(
                &ctx,
                &mut app,
                &mut raster,
                &dir,
                &format!("legacy_lastfaelle_{name}_{theme}"),
                None,
            );
        }
        if !dark {
            let mut app = open(&ctx, &mut raster, &root, "examples/legacy/LEGACY_HLW.DAT");
            for (nav, name) in [
                (Nav::Planform, "01_grundriss"),
                (Nav::Masses, "05_massen"),
                (Nav::Aerodynamics, "04_aerodynamik"),
            ] {
                app.persistent.nav = nav;
                shot(
                    &ctx,
                    &mut app,
                    &mut raster,
                    &dir,
                    &format!("legacy_hlw_{name}_{theme}"),
                    None,
                );
            }
        }
    }
}

/// All views of one deck (light theme).
/// Waits until the computation of the current document is done.
fn wait_for_computation(ctx: &egui::Context, app: &mut MulabitApp, raster: &mut Raster) {
    let start = Instant::now();
    while start.elapsed() < DEBOUNCE_WAIT
        || !matches!(
            app.calc_status,
            CalcStatus::Ok { .. } | CalcStatus::Error(_)
        ) && start.elapsed() < COMPUTE_TIMEOUT
    {
        run_frame(ctx, app, raster, None);
        std::thread::sleep(POLL_INTERVAL);
    }
}

/// Pointer over a node of the right wing in the top view of the model
/// (three orthographic views, 1440 x 900 window) for the picking tooltip.
const MODEL_PICK_POINTER: Pos2 = Pos2::new(998.0, 185.0);

/// The stick model views of the modes page: model (three views, picking
/// tooltip, 3D), mode shape in 3D, distributions of wing and fuselage.
fn modes_shots(
    ctx: &egui::Context,
    app: &mut MulabitApp,
    raster: &mut Raster,
    dir: &Path,
    stem: &str,
    theme: &str,
) {
    use mulabit_core::project::modes::StickComponent;
    use mulabit_gui::views::modes::Page;
    let vs = &mut app.view_state;
    vs.modes_page = Page::Model;
    vs.modes_3d = false;
    shot(
        ctx,
        app,
        raster,
        dir,
        &format!("{stem}_00h_stabmodell_{theme}"),
        None,
    );
    shot(
        ctx,
        app,
        raster,
        dir,
        &format!("{stem}_00i_stabmodell_auswahl_{theme}"),
        Some(MODEL_PICK_POINTER),
    );
    app.view_state.modes_3d = true;
    shot(
        ctx,
        app,
        raster,
        dir,
        &format!("{stem}_00j_stabmodell_3d_{theme}"),
        None,
    );
    app.view_state.modes_page = Page::Shape;
    app.view_state.modes_selection = 15;
    shot(
        ctx,
        app,
        raster,
        dir,
        &format!("{stem}_00k_eigenform_3d_{theme}"),
        None,
    );
    // mode 15 of the Legacy: rudder rotation on its actuator spring
    app.view_state.modes_selection = 14;
    shot(
        ctx,
        app,
        raster,
        dir,
        &format!("{stem}_00o_ruderdrehung_3d_{theme}"),
        None,
    );
    app.view_state.modes_page = Page::Distributions;
    for (component, name) in [
        (StickComponent::Wing, "00l_verteilungen_fluegel"),
        (StickComponent::Fuselage, "00m_verteilungen_rumpf"),
        (StickComponent::VerticalTail, "00n_verteilungen_slw"),
        (StickComponent::HorizontalTail, "00p_verteilungen_hlw"),
    ] {
        let present = app
            .project
            .as_ref()
            .and_then(|p| p.run.modes.as_ref())
            .is_some_and(|r| r.nodes.iter().any(|n| n.component == component));
        if !present {
            continue;
        }
        app.view_state.modes_plot_component = component;
        shot(
            ctx,
            app,
            raster,
            dir,
            &format!("{stem}_{name}_{theme}"),
            None,
        );
    }
    let vs = &mut app.view_state;
    vs.modes_page = Page::Shape;
    vs.modes_3d = false;
    vs.modes_selection = 6;
}

fn project_shots(project: &Path, dir: &Path) {
    let project = if RELATIVE_PATHS.get().copied().unwrap_or(false) {
        project.to_path_buf()
    } else {
        std::path::absolute(project).unwrap()
    };
    let stem = project
        .file_stem()
        .map_or("project".into(), |s| s.to_string_lossy().to_lowercase());
    // lay-up optimizer result, computed once for both themes
    let mut optimization = None;
    for dark in [false, true] {
        let ctx = egui::Context::default();
        ctx.set_fonts(mulabit_gui::views::fonts());
        ctx.set_visuals(if dark {
            egui::Visuals::dark()
        } else {
            egui::Visuals::light()
        });
        let mut raster = Raster {
            pixels: vec![],
            textures: HashMap::new(),
        };
        let theme = if dark { "dunkel" } else { "hell" };
        let mut app = open(&ctx, &mut raster, Path::new(""), &project.to_string_lossy());
        // design-variable selection of the optimizer page: wing, its spar
        // cap and the aileron (hinge spar) opened, the rear web position
        // deselected
        app.persistent.nav = Nav::Optimizer;
        app.optimizer.result = None;
        for (component, zone) in [
            ("wing", None),
            ("wing", Some("spar_cap")),
            ("wing/aileron", None),
            ("wing/aileron", Some("hinge_spar")),
        ] {
            let id = mulabit_gui::views::optimizer::selection_id(component, zone);
            let mut state =
                egui::collapsing_header::CollapsingState::load_with_default_open(&ctx, id, false);
            state.set_open(true);
            state.store(&ctx);
        }
        let state = app.project.as_mut().unwrap();
        let saved = state.built.project.clone();
        mulabit_gui::views::optimizer::set_active(
            &mut state.built.project,
            &[
                "wing/web/2".to_string(),
                "wing/spar_cap/plies/1".to_string(),
            ],
            false,
        );
        state.dirty = true;
        shot(
            &ctx,
            &mut app,
            &mut raster,
            dir,
            &format!("{stem}_00gs_entwurfsvariablen_{theme}"),
            None,
        );
        let state = app.project.as_mut().unwrap();
        state.built.project = saved;
        state.dirty = false;
        if SELECTION_ONLY.get().copied().unwrap_or(false) {
            continue;
        }
        app.persistent.nav = Nav::Aircraft;
        shot(
            &ctx,
            &mut app,
            &mut raster,
            dir,
            &format!("{stem}_00_flugzeug_{theme}"),
            None,
        );
        // airfoils with their polars, flap deflected
        app.persistent.nav = Nav::Airfoils;
        app.airfoils.station = 0;
        // three polars computed and drawn: without, 5° and 10° flap
        for deflection_deg in [0.0, 5.0, 10.0] {
            app.airfoils.deflection_deg = deflection_deg;
            app.airfoils.compute = true;
            for _ in 0..FRAMES_PER_SHOT {
                run_frame(&ctx, &mut app, &mut raster, None);
            }
        }
        shot(
            &ctx,
            &mut app,
            &mut raster,
            dir,
            &format!("{stem}_00p_profile_{theme}"),
            None,
        );
        // panels of the lattice: angle of attack; light theme also the last
        // control surface with a selected strip
        app.persistent.nav = Nav::AeroPanels;
        app.aero_panels.load = 0;
        app.aero_panels.selected = None;
        shot(
            &ctx,
            &mut app,
            &mut raster,
            dir,
            &format!("{stem}_00a_aero_panels_{theme}"),
            None,
        );
        if theme == "hell" {
            app.aero_panels.load = 2;
            app.aero_panels.selected = Some(Selection::Strip(20));
            shot(
                &ctx,
                &mut app,
                &mut raster,
                dir,
                &format!("{stem}_00aa_aero_panels_auswahl_{theme}"),
                None,
            );
            // angle of attack with a selected element of the fuselage
            app.aero_panels.load = 0;
            app.aero_panels.selected = Some(Selection::Body(12));
            shot(
                &ctx,
                &mut app,
                &mut raster,
                dir,
                &format!("{stem}_00ab_aero_panels_rumpf_{theme}"),
                None,
            );
        }
        // project V-n diagram (first mass case; light theme also the second)
        app.persistent.nav = Nav::ProjectVn;
        app.view_state.project_vn_mass = 0;
        shot(
            &ctx,
            &mut app,
            &mut raster,
            dir,
            &format!("{stem}_00b_vn_{theme}"),
            None,
        );
        // mass breakdown, mass case A
        app.persistent.nav = Nav::ProjectMasses;
        app.view_state.project_masses_case = 0;
        shot(
            &ctx,
            &mut app,
            &mut raster,
            dir,
            &format!("{stem}_00bm_massen_{theme}"),
            None,
        );
        // performance of the heaviest mass case, computed at once
        app.persistent.nav = Nav::Performance;
        if let Some(project) = app
            .project
            .as_ref()
            .map(|s| s.built.input_project().clone())
        {
            let case = (0..project.mass_cases.len())
                .max_by(|a, b| {
                    let mass = |k: usize| project.mass_cases[k].mass_kg;
                    mass(*a).total_cmp(&mass(*b))
                })
                .unwrap_or(0);
            if project.performance.is_some() {
                app.performance.mass_case = case;
                app.performance.start(project, case, None);
            }
        }
        shot(
            &ctx,
            &mut app,
            &mut raster,
            dir,
            &format!("{stem}_00gp_flugleistungen_{theme}"),
            None,
        );
        // normal modes: first elastic mode (after the six rigid-body modes)
        app.persistent.nav = Nav::Modes;
        app.view_state.modes_selection = 6;
        shot(
            &ctx,
            &mut app,
            &mut raster,
            dir,
            &format!("{stem}_00g_eigenformen_{theme}"),
            None,
        );
        modes_shots(&ctx, &mut app, &mut raster, dir, &stem, theme);
        // lay-up zones, stiffness targets, ribs and frames (wing box skin)
        app.persistent.nav = Nav::Layup;
        app.view_state.layup_zone = 0;
        shot(
            &ctx,
            &mut app,
            &mut raster,
            dir,
            &format!("{stem}_00e_lagenaufbau_{theme}"),
            None,
        );
        // lay-up optimizer: result of the default settings
        if !SKIP_OPTIMIZER.get().copied().unwrap_or(false) {
            app.persistent.nav = Nav::Optimizer;
            if optimization.is_none() {
                let state = app.project.as_ref().unwrap();
                optimization = Some(mulabit_core::project::optimizer::optimize(
                    &state.built.project,
                    &project.file_name().unwrap().to_string_lossy(),
                    &mut |_| true,
                ));
            }
            app.optimizer.result = optimization.clone();
            shot(
                &ctx,
                &mut app,
                &mut raster,
                dir,
                &format!("{stem}_00g_optimierer_{theme}"),
                None,
            );
        }
        // material library browser: the D-nose glass sandwich selected
        app.persistent.nav = Nav::Library;
        app.library.ensure_loaded(&[]);
        app.library.selected = Some((
            0,
            mulabit_core::project::library::EntryKind::Stack,
            "d_nose_glass_sandwich".to_string(),
        ));
        app.library
            .checked
            .insert(app.library.selected.clone().unwrap());
        shot(
            &ctx,
            &mut app,
            &mut raster,
            dir,
            &format!("{stem}_00f_bibliothek_{theme}"),
            None,
        );
        app.library.checked.clear();
        if !dark {
            // buckling panels of the zone (table opened); back from the
            // library browser to the lay-up page of the first zone
            app.persistent.nav = Nav::Layup;
            app.view_state.layup_zone = 0;
            app.view_state.layup_show_panels = true;
            shot(
                &ctx,
                &mut app,
                &mut raster,
                dir,
                &format!("{stem}_00g_lagenaufbau_beulen_{theme}"),
                None,
            );
            app.view_state.layup_show_panels = false;
        }
        // control surfaces: every surface in the light theme, the aileron
        // (with structure) in both
        let surfaces = app.project.as_ref().map_or(0, |p| p.built.surfaces.len());
        for index in 0..surfaces {
            let name = app.project.as_ref().unwrap().built.surfaces[index]
                .name
                .clone();
            if dark && name != "aileron" {
                continue;
            }
            app.persistent.nav = Nav::ControlSurface(index);
            app.view_state.control_surface_case = 0;
            if let Some(case) = app.project.as_ref().and_then(|p| {
                let surface = &p.built.surfaces[index];
                surface
                    .max_hinge_reaction(0)
                    .and_then(|(_, title)| surface.cases.iter().position(|c| c.case.title == title))
            }) {
                app.view_state.control_surface_case = case;
            }
            shot(
                &ctx,
                &mut app,
                &mut raster,
                dir,
                &format!("{stem}_00d_ruder_{name}_{theme}"),
                None,
            );
        }
        if dark {
            continue;
        }
        {
            // editor of the first zone with a change
            use mulabit_core::project::layup_edit::StackEdit;
            let zone = app
                .project
                .as_ref()
                .and_then(|p| p.built.layup.first())
                .map(|z| (z.component.clone(), z.zone.clone()));
            if let Some((component, zone)) = zone {
                let nav = app.persistent.nav;
                app.persistent.nav = Nav::Layup;
                app.view_state.layup_zone = 0;
                app.view_state.layup_edit = true;
                app.edit_stack(&component, &zone, &StackEdit::Count { layer: 0, count: 4 });
                shot(
                    &ctx,
                    &mut app,
                    &mut raster,
                    dir,
                    &format!("{stem}_00eb_lagenaufbau_bearbeiten_{theme}"),
                    None,
                );
                app.recompute_project();
                shot(
                    &ctx,
                    &mut app,
                    &mut raster,
                    dir,
                    &format!("{stem}_00ec_lagenaufbau_gerechnet_{theme}"),
                    None,
                );
                app.reload_project(None);
                app.view_state.layup_edit = false;
                app.persistent.nav = nav;
            }
        }
        app.view_state.project_vn_mass = 1;
        shot(
            &ctx,
            &mut app,
            &mut raster,
            dir,
            &format!("{stem}_00c_vn_massenfall2_{theme}"),
            None,
        );
        let decks = app.project.as_ref().map_or(0, |p| p.built.decks.len());
        for index in 0..decks {
            app.open_project_deck(index);
            wait_for_computation(&ctx, &mut app, &mut raster);
            let nav = app.persistent.nav;
            let view = if nav == Nav::Fuselage {
                "rumpf"
            } else {
                "grundriss"
            };
            shot(
                &ctx,
                &mut app,
                &mut raster,
                dir,
                &format!("{stem}_{:02}_{view}_hell", index + 1),
                None,
            );
            if nav == Nav::Fuselage {
                let name = format!("{stem}_{:02}a_rumpf_ausschnitt_bearbeiten_hell", index + 1);
                cutout_shot(&ctx, &mut app, &mut raster, dir, &name);
            } else {
                // a planform station with its dimensions and the open table
                use mulabit_gui::views::planform::PlanformKey;
                app.view_state.planform_selection = Some(PlanformKey::Station(1));
                for key in ["wing", "horizontal_tail", "vertical_tail"] {
                    open_table(&ctx, key);
                }
                shot(
                    &ctx,
                    &mut app,
                    &mut raster,
                    dir,
                    &format!("{stem}_{:02}a_grundriss_station_masse_hell", index + 1),
                    None,
                );
                app.view_state.planform_selection = None;
            }
            // section at a canopy or window row
            use mulabit_gui::views::fuselage::{open_cross_section, SectionType};
            if let Some(open) = app
                .rump_results
                .iter()
                .position(|r| nav == Nav::Fuselage && SectionType::of(r) != SectionType::Closed)
            {
                open_cross_section(&mut app, open);
                shot(
                    &ctx,
                    &mut app,
                    &mut raster,
                    dir,
                    &format!("{stem}_{:02}b_querschnitt_ausschnitt_hell", index + 1),
                    None,
                );
            }
            if index == 0 {
                // geometry: selected rib, moved planform tip, moved web
                {
                    use mulabit_core::project::geometry_edit::{GeometryField, GeometryItem};
                    use mulabit_gui::views::planform::PlanformKey;
                    let component = || "wing".to_string();
                    app.persistent.nav = Nav::Planform;
                    app.view_state.planform_selection = None;
                    for (key, change, name) in [
                        (None, None, "auswahl_leer"),
                        (Some(PlanformKey::Rib(2)), None, "rippe"),
                        (
                            Some(PlanformKey::Web(1)),
                            Some((
                                GeometryItem::Web {
                                    component: component(),
                                    number: 1,
                                },
                                GeometryField::WebChordPct,
                                36.0,
                            )),
                            "steg",
                        ),
                        (
                            Some(PlanformKey::Surface(0)),
                            Some((
                                GeometryItem::ControlSurface {
                                    component: component(),
                                    index: 0,
                                },
                                GeometryField::SurfaceChordPct,
                                30.0,
                            )),
                            "ruder",
                        ),
                        (Some(PlanformKey::Support(0, 1)), None, "lager"),
                        (
                            Some(PlanformKey::Station(1)),
                            Some((
                                GeometryItem::Station {
                                    component: component(),
                                    index: 1,
                                },
                                GeometryField::Chord,
                                0.9,
                            )),
                            "spitze",
                        ),
                    ] {
                        app.view_state.planform_selection = key;
                        if let Some((item, field, value)) = change {
                            app.edit_geometry(&item, field, value);
                        }
                        shot(
                            &ctx,
                            &mut app,
                            &mut raster,
                            dir,
                            &format!("{stem}_01g_grundriss_{name}_hell"),
                            None,
                        );
                    }
                    while app.project_editor.outdated {
                        app.undo_project(true);
                    }
                    app.view_state.planform_selection = None;
                }
                // lay-up of the spar cap beside the section
                let cap = app.sections.first().and_then(|s| {
                    let segments = &s.result.as_ref().ok()?.stress.segments;
                    segments.iter().position(|g| {
                        let shell = i64::from(g.laminate.abs());
                        let zone = mulabit_gui::views::layup_editor::zone_of_shell(&app, shell);
                        !g.connector && zone.is_some_and(|(_, zone)| zone.contains("cap"))
                    })
                });
                if let Some(cap) = cap {
                    app.persistent.nav = Nav::CrossSection;
                    app.view_state.section_y_m = app.sections[0].card_value_m;
                    app.view_state.section_selection =
                        Some(mulabit_gui::views::cross_section::SectionKey::Segment(cap));
                    shot(
                        &ctx,
                        &mut app,
                        &mut raster,
                        dir,
                        &format!("{stem}_01a_querschnitt_lagenaufbau_hell"),
                        None,
                    );
                    app.view_state.section_selection = None;
                }
                // wing root section coloured by the buckling margin
                use mulabit_gui::section::Overlay;
                app.persistent.nav = Nav::CrossSection;
                app.view_state.section_thickness_exaggeration = 4.0;
                app.view_state.section_overlay = Overlay::Buckling;
                shot(
                    &ctx,
                    &mut app,
                    &mut raster,
                    dir,
                    &format!("{stem}_01b_querschnitt_beulen_hell"),
                    None,
                );
                app.view_state.section_overlay = Overlay::Laminate;
                // true wall thickness (skins inside the contour)
                app.view_state.section_thickness_exaggeration = 1.0;
                shot(
                    &ctx,
                    &mut app,
                    &mut raster,
                    dir,
                    &format!("{stem}_01c_querschnitt_dicke1_hell"),
                    None,
                );
                app.view_state.section_thickness_exaggeration = 4.0;
            }
            let fin = app.project.as_ref().is_some_and(|p| {
                p.built.decks[index].kind
                    == mulabit_core::project::build::ComponentKind::VerticalTail
            });
            if fin {
                // fin root section coloured by the buckling margin
                use mulabit_gui::section::Overlay;
                app.persistent.nav = Nav::CrossSection;
                app.view_state.section_overlay = Overlay::Buckling;
                shot(
                    &ctx,
                    &mut app,
                    &mut raster,
                    dir,
                    &format!("{stem}_{:02}b_querschnitt_beulen_hell", index + 1),
                    None,
                );
                app.view_state.section_overlay = Overlay::Laminate;
            }
        }
    }
}

fn deck_shots(deck: &Path, reference: Option<&Path>, config: Option<&Path>, dir: &Path) {
    use mulabit_gui::section::{Overlay, StressUnit};
    let ctx = egui::Context::default();
    ctx.set_fonts(mulabit_gui::views::fonts());
    ctx.set_visuals(egui::Visuals::light());
    let mut raster = Raster {
        pixels: vec![],
        textures: HashMap::new(),
    };
    let deck = std::path::absolute(deck).unwrap();
    let stem = deck
        .file_stem()
        .map_or("deck".into(), |s| s.to_string_lossy().to_lowercase());
    let mut app = open(&ctx, &mut raster, Path::new("/"), &deck.to_string_lossy());
    if let Some(config) = config {
        app.load_params(&std::path::absolute(config).unwrap());
        // let it recompute (debounce bypassed, computation in the background)
        let start = Instant::now();
        while start.elapsed() < DEBOUNCE_WAIT
            || !matches!(
                app.calc_status,
                CalcStatus::Ok { .. } | CalcStatus::Error(_)
            ) && start.elapsed() < COMPUTE_TIMEOUT
        {
            run_frame(&ctx, &mut app, &mut raster, None);
            std::thread::sleep(POLL_INTERVAL);
        }
    }
    if let Some(listing) = reference {
        app.load_reference(&std::path::absolute(listing).unwrap());
    }
    let mut views = vec![
        (Nav::Overview, "00_uebersicht"),
        (Nav::Planform, "01_grundriss"),
        (Nav::CrossSection, "02_querschnitt"),
        (Nav::Materials, "03_werkstoffe"),
        (Nav::Aerodynamics, "04_aerodynamik"),
        (Nav::Masses, "05_massen"),
        (Nav::Distributions, "06_verteilung"),
        (Nav::SectionLoads, "07_schnittlasten"),
        (Nav::LoadCaseTables, "08_lastfaelle"),
    ];
    if reference.is_some() {
        views.push((Nav::Comparison, "09_vergleich"));
    }
    for (nav, name) in views {
        app.persistent.nav = nav;
        shot(
            &ctx,
            &mut app,
            &mut raster,
            dir,
            &format!("{stem}_{name}"),
            None,
        );
    }
    app.persistent.nav = Nav::CrossSection;
    app.view_state.section_thickness_exaggeration = 4.0;
    app.view_state.section_overlay = Overlay::Margin;
    app.view_state.section_stress_unit = StressUnit::NPerCm2;
    shot(
        &ctx,
        &mut app,
        &mut raster,
        dir,
        &format!("{stem}_02b_querschnitt_rf"),
        None,
    );
    app.view_state.section_thickness_exaggeration = 1.0;
    shot(
        &ctx,
        &mut app,
        &mut raster,
        dir,
        &format!("{stem}_02h_querschnitt_rf_dicke1"),
        None,
    );
    app.view_state.section_thickness_exaggeration = 4.0;
    if app.has_fuselage_cards() {
        fuselage_shots(&ctx, &mut app, &mut raster, dir, &stem);
    }
}

/// Opens a table of the geometry editor (key: see
/// `geometry_tables::header_id`).
fn open_table(ctx: &egui::Context, key: &str) {
    let id = mulabit_gui::views::geometry_tables::header_id(key);
    let mut state = egui::collapsing_header::CollapsingState::load_with_default_open(ctx, id, true);
    state.set_open(true);
    state.store(ctx);
}

/// Fuselage page of a project: the first cutout selected, with a changed
/// sill.
fn cutout_shot(
    ctx: &egui::Context,
    app: &mut MulabitApp,
    raster: &mut Raster,
    dir: &Path,
    name: &str,
) {
    use mulabit_gui::views::fuselage::FuselageKey;
    // selected cutout with a changed sill
    let cutouts = app
        .project
        .as_ref()
        .and_then(|p| p.active_cutouts(p.built.input_project()))
        .map(|(_, list)| list.iter().map(|(i, c)| (*i, c.z_above_m)).collect());
    if let Some((index, sill_m)) = cutouts.and_then(|list: Vec<(usize, f64)>| list.first().copied())
    {
        use mulabit_core::project::geometry_edit::{GeometryField, GeometryItem};
        app.view_state.fuselage_selection = Some(FuselageKey::Cutout(index));
        app.edit_geometry(
            &GeometryItem::Cutout { index },
            GeometryField::Sill,
            sill_m + 0.05,
        );
        shot(ctx, app, raster, dir, name, None);
        app.undo_project(true);
        let points = app.project.as_ref().and_then(|p| {
            let (fuselage, segment) = p.active_segment(p.built.input_project())?;
            let inside = |x: f64| x > segment.x_start_m && x < segment.x_end_m;
            let index = fuselage.height.iter().position(|h| inside(h.x_m))?;
            Some((index, fuselage.height[index].upper_m))
        });
        if let Some((index, upper_m)) = points {
            app.view_state.fuselage_selection = Some(FuselageKey::Height(index));
            open_table(ctx, "side");
            app.edit_geometry(
                &GeometryItem::Height { index },
                GeometryField::Upper,
                upper_m + 0.08,
            );
            shot(
                ctx,
                app,
                raster,
                dir,
                &name.replace("ausschnitt", "umriss"),
                None,
            );
            app.undo_project(true);
        }
        app.view_state.fuselage_selection = None;
    }
}

/// Fuselage decks (RULA/RUMP): fuselage page with the first card and the
/// card with the largest side force, a RUMP station selected, the vertical
/// run of a RUMP cross-section, the fuselage section loads (sub-tab).
fn fuselage_shots(
    ctx: &egui::Context,
    app: &mut MulabitApp,
    raster: &mut Raster,
    dir: &Path,
    stem: &str,
) {
    use mulabit_gui::section::Overlay;
    use mulabit_gui::views::fuselage::{self, FuselageKey};
    app.persistent.nav = Nav::Fuselage;
    app.view_state.fuselage_case = 0;
    shot(ctx, app, raster, dir, &format!("{stem}_10_rumpf"), None);
    let side_card = app
        .rula_cards
        .iter()
        .enumerate()
        .max_by(|a, b| {
            a.1.force_horizontal_n
                .abs()
                .total_cmp(&b.1.force_horizontal_n.abs())
        })
        .map_or(0, |(k, _)| k);
    app.view_state.fuselage_case = side_card;
    app.view_state.fuselage_selection = Some(FuselageKey::Rump(0));
    shot(
        ctx,
        app,
        raster,
        dir,
        &format!("{stem}_10b_rumpf_seitenlast_rump1"),
        None,
    );
    app.view_state.fuselage_selection = Some(FuselageKey::Station(1));
    shot(
        ctx,
        app,
        raster,
        dir,
        &format!("{stem}_10c_rumpf_schnitt1_lasten"),
        None,
    );
    app.view_state.fuselage_selection = None;
    // last RUMP card: vertical run, sigma
    let last = app.rump_results.len().saturating_sub(1);
    fuselage::open_cross_section(app, last);
    app.view_state.section_fuselage_vertical = true;
    app.view_state.section_overlay = Overlay::Sigma;
    shot(
        ctx,
        app,
        raster,
        dir,
        &format!("{stem}_02c_querschnitt_letzter_rump_vertikal_sigma"),
        None,
    );
    app.view_state.section_fuselage_vertical = false;
    if app.cases.is_empty() {
        // 07_schnittlasten already shows the fuselage loads
        return;
    }
    app.persistent.nav = Nav::SectionLoads;
    app.view_state.section_loads_fuselage = true;
    shot(
        ctx,
        app,
        raster,
        dir,
        &format!("{stem}_07b_rumpf_lasten"),
        None,
    );
}
