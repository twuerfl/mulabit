//! Wood as a material class (library/wood.json, `mulabit_core::wood`,
//! library/README.md "Wood"):
//!
//! * the public wood library is valid and canonical; every wood ply
//!   material has a catalogue record, and its MPa values are the record's
//!   kg/cm^2 values times g_n/100 (or marked derived values);
//! * the standard wood stacks preview and state their symmetry;
//! * wood stacks import into a project; catalogue-only records refuse;
//! * a simple wooden box spar (spruce caps, diagonal plywood webs) through
//!   the section analysis: EI, GJ and the stresses against hand values.
//!
//! Regenerate the canonical wood library after an intended change:
//! `MULABIT_UPDATE_SCHEMA=1 cargo test --release -p mulabit-core --test wood`.

use mulabit_core::input::dlff::DlffReader;
use mulabit_core::input::json as input_json;
use mulabit_core::laminate;
use mulabit_core::params::Params;
use mulabit_core::project::library::{self, ClashPolicy, EntryKind, WoodProduct};
use mulabit_core::project::{self, layup, ForceUnit, Laminates, PlyForm, Project};
use mulabit_core::section::cards::SectionReader;
use mulabit_core::section::station_input::{SectionMode, StationInput};
use mulabit_core::section::{solve_station, SectionSolution};
use mulabit_core::tolerance::{FLOAT_EXACT, ROUNDING_NOISE, SAME_POINT_CM};
use mulabit_core::wood::{self, KGF_PER_CM2_TO_MPA};
use std::path::PathBuf;

fn workspace() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn update() -> bool {
    std::env::var_os("MULABIT_UPDATE_SCHEMA").is_some()
}

fn legacy() -> Project {
    let path = workspace().join("examples/legacy/LEGACY_PROJECT.json");
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

/// Rounding of the library MPa values (3 decimals) relative to the value
/// [-]: 0.0005 MPa on the smallest strength (1.96 MPa) is 2.6e-4.
const LIBRARY_ROUNDING: f64 = 3e-4;

/// Rounding of the library Poisson's ratios nu12 (4 decimals) against the
/// value recomputed from Winter's G_diagonal [-]: half a unit of the 4th
/// decimal is 5e-5; 1e-4 allows the rounding of the moduli in the formula
/// as well and still catches a wrong formula (differences ~1e-2).
const POISSON_ROUNDING: f64 = 1e-4;

/// Centroid of the symmetric box section from the contour walk [cm]:
/// E-weighted sums over the contour pieces (EA ~ 1e7 N, coordinates ~ 10
/// cm) cancel to rounding noise of ~1e-8 cm; 1e-6 cm is still far below
/// any real asymmetry (a 0.1 mm thicker cap shifts it by ~0.05 cm).
const SYMMETRIC_CENTROID_CM: f64 = 1e-6;

/// Coupling ratios below this count as zero [-]: summation rounding only.
const NOISE: f64 = 1e-9;

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs().max(1e-30)
}

#[test]
fn wood_library_is_valid_and_canonical() {
    let file = workspace()
        .join("library")
        .join(library::SHIPPED_WOOD_FILE_NAME);
    let text = std::fs::read_to_string(&file).unwrap();
    let parsed = library::from_json(&text).unwrap_or_else(|e| panic!("{e}"));
    let canonical = library::to_json(&parsed);
    if update() {
        std::fs::write(&file, &canonical).unwrap();
    }
    assert!(
        std::fs::read_to_string(&file).unwrap() == canonical,
        "library/wood.json is not in canonical form; regenerate with \
         MULABIT_UPDATE_SCHEMA=1 cargo test --release -p mulabit-core --test wood"
    );
    assert_eq!(library::shipped_wood().library, parsed);
    // both public libraries are loaded by default
    let (all, problems) = library::load_all(&[]);
    assert!(problems.is_empty());
    let names: Vec<&str> = all.iter().map(|l| l.file_name.as_str()).collect();
    assert_eq!(names, ["composites.json", "wood.json"]);
}

#[test]
fn wood_plies_are_converted_from_the_transcribed_values() {
    let lib = library::shipped_wood().library;
    assert!(!lib.laminates.ply_materials.is_empty());
    for ply in &lib.laminates.ply_materials {
        let record = lib.wood_data(&ply.name).expect("record");
        assert!(record.reference.starts_with("Winter, Richtlinien"));
        assert!(ply
            .source
            .as_deref()
            .is_some_and(|s| s.starts_with("Winter, Richtlinien")));
        assert_eq!(lib.fibre(&ply.name), Some(library::Fibre::Wood));
        let si = |key: &str| record.value_si(key).unwrap_or_else(|| panic!("{key}"));
        let s = &ply.strength;
        assert!(close(
            s.tension_1_mpa,
            si("tension_parallel"),
            LIBRARY_ROUNDING
        ));
        assert!(close(
            s.compression_1_mpa,
            si("compression_parallel"),
            LIBRARY_ROUNDING
        ));
        assert!(close(
            s.tension_2_mpa,
            si("tension_perpendicular"),
            LIBRARY_ROUNDING
        ));
        assert!(close(
            ply.e1_mpa,
            si("e_tension_parallel"),
            LIBRARY_ROUNDING
        ));
        assert!(close(ply.density_g_per_cm3, si("density"), 0.0));
        match record.product {
            WoodProduct::SolidWood => {
                assert_eq!(ply.form, PlyForm::SolidWood);
                assert_eq!(record.reference_moisture_pct, 12.0);
                // Yc, S: the smaller of radial / tangential
                let yc = si("compression_perpendicular_radial")
                    .min(si("compression_perpendicular_tangential"));
                assert!(close(s.compression_2_mpa, yc, LIBRARY_ROUNDING));
                let shear = si("shear_radial").min(si("shear_tangential"));
                assert!(close(s.shear_12_mpa, shear, LIBRARY_ROUNDING));
                // lamina of 1 mm: the count is the thickness in mm
                assert_eq!(ply.ply_thickness_mm, 1.0);
                // E2, G12: Winter's value, else derived (and said so)
                let derived = record.notes.iter().any(|n| n.contains("DERIVED"));
                match (
                    record.value_si("e_tension_perpendicular"),
                    record.value_si("g_torsion"),
                ) {
                    (Some(e2), Some(g)) => {
                        assert!(close(ply.e2_mpa, e2, LIBRARY_ROUNDING));
                        assert!(close(ply.g12_mpa, g, LIBRARY_ROUNDING));
                    }
                    _ => {
                        assert!(derived, "{}", ply.name);
                        let (et, glt, _) = wood::carrington_spruce_ratios();
                        assert!(close(ply.e2_mpa, ply.e1_mpa * et, LIBRARY_ROUNDING));
                        assert!(close(ply.g12_mpa, ply.e1_mpa * glt, LIBRARY_ROUNDING));
                    }
                }
            }
            WoodProduct::Plywood => {
                assert_eq!(ply.form, PlyForm::Plywood);
                assert_eq!(record.reference_moisture_pct, 7.0);
                assert!(close(
                    s.compression_2_mpa,
                    si("compression_perpendicular"),
                    LIBRARY_ROUNDING
                ));
                assert!(close(
                    s.shear_12_mpa,
                    si("shear_parallel"),
                    LIBRARY_ROUNDING
                ));
                assert!(close(
                    ply.e2_mpa,
                    si("e_tension_perpendicular"),
                    LIBRARY_ROUNDING
                ));
                assert!(close(ply.g12_mpa, si("g_parallel"), LIBRARY_ROUNDING));
                // nu12 from G_diagonal (Winter's Gl. (7))
                let nu = wood::poisson_from_diagonal_shear(
                    record.values["e_tension_parallel"],
                    record.values["e_tension_perpendicular"],
                    record.values["g_diagonal"],
                );
                assert!((ply.nu12 - nu).abs() < POISSON_ROUNDING, "{}", ply.name);
            }
        }
    }
    // the transcription of two tables, spot-checked in Winter's units
    let pine = lib.wood_data("wd_pine_4001").unwrap();
    assert_eq!(pine.values["tension_parallel"], 700.0);
    assert_eq!(pine.values["compression_parallel"], 400.0);
    assert_eq!(pine.values["g_torsion"], 8000.0);
    let plywood = lib.wood_data("pw_birch_beech_2_0").unwrap();
    assert_eq!(plywood.values["e_tension_diagonal"], 30_000.0);
    assert_eq!(plywood.values["g_diagonal"], 35_000.0);
    // 700 kg/cm^2 = 68.6466 MPa
    assert!(close(
        pine.value_si("tension_parallel").unwrap(),
        700.0 * KGF_PER_CM2_TO_MPA,
        1e-15
    ));
    // catalogue-only records: no ply material, kind WoodData
    let beech = lib.wood_data("wd_beech_solid").unwrap();
    assert!(lib.ply("wd_beech_solid").is_none());
    assert_eq!(lib.kind_of("wd_beech_solid"), Some(EntryKind::WoodData));
    assert_eq!(beech.values["tension_parallel"], 1000.0);
}

#[test]
fn wood_stacks_preview_and_state_their_symmetry() {
    let lib = library::shipped_wood().library;
    let l = &lib.laminates;
    assert_eq!(lib.standard_stacks.len(), l.stacks.len());
    for stack in &l.stacks {
        let standard = lib.standard(&stack.name).unwrap();
        assert_eq!(standard.stack, stack.name);
        assert!(stack.layers.iter().any(|l| l.fixed), "{}", stack.name);
        let preview = library::stack_preview(l, stack).unwrap();
        assert!(preview.thickness_mm > 0.0 && preview.areal_mass_kg_per_m2 > 0.0);
        let label = stack.label.as_deref().unwrap_or_default();
        assert!(label.contains("symmetric"), "{}", stack.name);
        assert!(preview.abd.coupling_ratio < NOISE, "{}", stack.name);
    }
    // spruce cap: 20 x 1 mm, 20 mm * 0.52 g/cm^3 = 10.4 kg/m^2
    let cap = library::stack_preview(l, lib.stack("spar_cap_spruce_4011").unwrap()).unwrap();
    assert!((cap.thickness_mm - 20.0).abs() < FLOAT_EXACT);
    assert!((cap.areal_mass_kg_per_m2 - 10.4).abs() < ROUNDING_NOISE);
}

#[test]
fn wood_stacks_import_and_catalogue_records_refuse() {
    let libraries = library::shipped_all();
    let mut project = legacy();
    let report = library::import(
        &mut project,
        &libraries,
        &[
            "wood.json#spar_cap_spruce_4011",
            "spar_web_plywood_diagonal",
        ],
        ClashPolicy::Rename,
    )
    .unwrap();
    assert_eq!(report.changed(), 4);
    let laminates = project.laminates.as_ref().unwrap();
    let ply = laminates
        .ply_materials
        .iter()
        .find(|p| p.name == "wd_spruce_4011")
        .unwrap();
    assert_eq!(
        ply.source.as_deref(),
        Some("library:wood.json#wd_spruce_4011")
    );
    assert!(project::validate(&project).is_empty());
    let error = library::import(
        &mut project,
        &libraries,
        &["wd_beech_solid"],
        ClashPolicy::Rename,
    )
    .unwrap_err();
    assert!(error.contains("nur Holz-Kenndaten"), "{error}");
}

// ---------------------------------------------------------------------
// Wooden box spar through the section analysis
// ---------------------------------------------------------------------

/// Chord of the test section [m]: 1 % of the chord = 0.5 cm.
const CHORD_M: f64 = 0.5;
/// Half height of the hexagonal contour [% chord] (10 cm total height).
const HALF_HEIGHT_PCT: f64 = 10.0;
/// Front and rear web [% chord]: box width 40 % = 20 cm.
const FRONT_WEB_PCT: f64 = 30.0;
const REAR_WEB_PCT: f64 = 70.0;
/// Ends of the caps [% chord]: 1 % (0.5 cm) beyond the webs, so the web
/// ends lie inside the caps (a web exactly on a partition boundary would
/// attach to the neighbouring skin).
const CAP_FRONT_PCT: f64 = 29.0;
const CAP_REAR_PCT: f64 = 71.0;
/// Cap thickness (10 spruce laminae of 1 mm) and web thickness (one
/// 2 mm plywood sheet) [mm].
const CAP_MM: f64 = 10.0;
const WEB_MM: f64 = 2.0;
/// Thickness of the non-structural skin outside the box [mm].
const SKIN_MM: f64 = 1.0;
/// Loads of the test station: bending moment and torsion [N m].
const MOMENT_N_M: f64 = 1000.0;
const TORSION_N_M: f64 = 100.0;
/// Agreement of the section analysis with the thin-walled hand values
/// [-]: measured 5e-6, the share of the non-structural skin (E = G =
/// 1 N/cm^2) and of the 4-decimal normal angles; both models are
/// thin-walled (no own bending of the caps). 2e-5 keeps a margin of 4; a
/// wrong cap depth, web height or cell area shows at the percent level.
const HAND_TOLERANCE: f64 = 2e-5;

/// Contour points [% chord]: a flat hexagon, trailing edge (100, 0), upper
/// side, nose (0, 0), lower side, back to the trailing edge; the upper and
/// lower faces carry the box between the webs. Normal angles given
/// (format 3): atan2(dx, -dy) of the travel direction, the corners average
/// the neighbouring faces.
fn contour() -> Vec<(f64, f64, f64)> {
    use std::f64::consts::PI;
    let h = HALF_HEIGHT_PCT;
    let slope_upper_rear = (-10.0f64).atan2(-h); // (100,0) -> (90,h)
    let top = -PI / 2.0; // travel towards the nose
    let slope_upper_front = (-10.0f64).atan2(h); // (10,h) -> (0,0)
    let slope_lower_front = (10.0f64).atan2(h); // (0,0) -> (10,-h)
    let bottom = PI / 2.0;
    let slope_lower_rear = (10.0f64).atan2(-h); // (90,-h) -> (100,0)
                                                // trailing edge: between the two rear faces (continuous through -pi)
    let te = 0.5 * (slope_upper_rear + slope_lower_rear - 2.0 * PI);
    let mut points = vec![(100.0, 0.0, te), (90.0, h, 0.5 * (slope_upper_rear + top))];
    for x in [80.0, 70.0, 60.0, 50.0, 40.0, 30.0, 20.0] {
        points.push((x, h, top));
    }
    points.push((10.0, h, 0.5 * (top + slope_upper_front)));
    points.push((0.0, 0.0, 0.5 * (slope_upper_front + slope_lower_front)));
    points.push((10.0, -h, 0.5 * (slope_lower_front + bottom)));
    for x in [20.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0] {
        points.push((x, -h, bottom));
    }
    points.push((90.0, -h, 0.5 * (bottom + slope_lower_rear)));
    points.push((100.0, 0.0, te));
    points
}

/// Material steps of the wood stacks (generated SCHI: spruce 0 deg = 1,
/// plywood +-45 = 2) through the project path, plus a non-structural
/// material 3.
fn material_steps() -> (Vec<input_json::Step>, Project) {
    let mut project = legacy();
    project.laminates = Some(Laminates::default());
    project.materials.items.clear();
    project.materials.force_unit = ForceUnit::Newton;
    library::import(
        &mut project,
        &library::shipped_all(),
        &["spar_cap_spruce_4011", "spar_web_plywood_diagonal"],
        ClashPolicy::Rename,
    )
    .unwrap();
    let mut steps = layup::material_steps(&project);
    assert_eq!(steps.len(), 2);
    steps.push(
        serde_json::from_value(serde_json::json!({
            "type": "material", "name": "non-structural skin",
            "e_spanwise_per_cm2": 1.0, "e_chordwise_per_cm2": 1.0,
            "shear_modulus_per_cm2": 1.0, "density_g_per_cm3": 0.001,
            "sigma_allowable_per_cm2": 1.0e5, "tau_allowable_per_cm2": 1.0e5
        }))
        .unwrap(),
    );
    (steps, project)
}

/// Solve the box spar station.
fn box_spar() -> (SectionSolution, Project) {
    let (materials, project) = material_steps();
    let points: Vec<serde_json::Value> = contour()
        .iter()
        // the card field holds 4 decimals of the angle
        .map(|&(x, y, a)| {
            let a = (a * 1e4).round() / 1e4;
            serde_json::json!({"x_pct": x, "y_pct": y, "normal_angle_rad": a})
        })
        .collect();
    let section = |n: i64, shell: i64, mode: i64, x: f64| serde_json::json!({"number": n, "shell": shell, "search_mode": mode, "chord_pct": x, "offset_cm": 0.0});
    let mut steps = vec![serde_json::json!({
        "type": "profile", "name": "WOODEN BOX SPAR", "line_label": "BOX", "number": 1,
        "normal_angles": "given", "points": points
    })];
    steps.extend(materials.iter().map(|m| serde_json::to_value(m).unwrap()));
    steps.extend([
        serde_json::json!({"type": "shell", "number": 1, "layers": [{"material": 1, "thickness_mm": CAP_MM}]}),
        serde_json::json!({"type": "shell", "number": 2, "layers": [{"material": 2, "thickness_mm": WEB_MM}]}),
        serde_json::json!({"type": "shell", "number": 3, "layers": [{"material": 3, "thickness_mm": SKIN_MM}]}),
        serde_json::json!({"type": "webs", "webs": [
            {"number": 1, "shell": 2, "upper_chord_pct": FRONT_WEB_PCT, "upper_offset_cm": 0.0,
             "lower_chord_pct": FRONT_WEB_PCT, "lower_offset_cm": 0.0},
            {"number": 2, "shell": 2, "upper_chord_pct": REAR_WEB_PCT, "upper_offset_cm": 0.0,
             "lower_chord_pct": REAR_WEB_PCT, "lower_offset_cm": 0.0, "last": true}]}),
        serde_json::json!({"type": "partition", "sections": [
            section(1, 3, 1, CAP_REAR_PCT), section(2, 1, 1, CAP_FRONT_PCT),
            section(3, 3, 3, 0.0), section(4, 3, 2, CAP_FRONT_PCT),
            section(5, 1, 2, CAP_REAR_PCT), section(6, 3, 2, 100.0)]}),
        serde_json::json!({"type": "end"}),
    ]);
    let document = serde_json::json!({
        "format": "mulabit-input", "schema_version": "1.0.0", "steps": steps
    });
    let doc = input_json::from_json(&document.to_string()).unwrap_or_else(|e| panic!("{e}"));
    let dat = input_json::to_dat(&doc).unwrap_or_else(|e| panic!("{e}"));
    let params = Params::default();
    let mut reader = DlffReader::from_bytes(dat);
    let mut cards = SectionReader::new(&params);
    while let Some(name) = reader.next_card() {
        match &name {
            b"PROF" => cards.card_prof(&mut reader, &params),
            b"SCHI" => cards.card_schi(&mut reader, &params),
            b"SCHA" => {
                cards.card_scha(&mut reader, &params);
            }
            b"STEG" => cards.card_steg(&mut reader),
            b"EINT" => cards.card_eint(&mut reader),
            b"ENDE" => break,
            _ => {}
        }
    }
    let input = StationInput {
        station: 1,
        mode: SectionMode::Wing,
        y_m: 0.0,
        chord_m: CHORD_M,
        leading_edge_x_m: 0.0,
        x_factor: 1.0,
        moment_x_n_m: MOMENT_N_M,
        moment_z_n_m: 0.0,
        shear_force_n: 0.0,
        horizontal_shear_force_n: 0.0,
        torsion_moment_n_m: TORSION_N_M,
        moment_x_ref_n_m: MOMENT_N_M,
        shear_force_ref_n: 0.0,
        env_lc_moment_x: 1,
        env_lc_shear_force: 1,
        env_lc_torsion: 1,
        lc_shear_force_n: vec![0.0, 0.0],
        lc_moment_x_n_m: vec![0.0, MOMENT_N_M],
        lc_torsion_moment_n_m: vec![0.0, TORSION_N_M],
        cutout_bay: None,
        window_bay: None,
    };
    let station = solve_station(&cards.tables, input, 0, 0.0, &params, &[]);
    let solution = station.result.unwrap_or_else(|e| panic!("{e:?}"));
    (solution, project)
}

#[test]
fn wooden_box_spar_matches_hand_values() {
    let (solution, project) = box_spar();
    let generated = layup::generated_materials(&project);
    // SCHI 1: spruce 0 deg = E1, G12 of the ply (balanced pair at 0 deg)
    let spruce = &generated[0];
    let plywood = &generated[1];
    let lib = library::shipped_wood().library;
    let ply = lib.ply("wd_spruce_4011").unwrap();
    assert!(close(spruce.e_x_mpa, ply.e1_mpa, 1e-12));
    assert!(close(spruce.g_xy_mpa, ply.g12_mpa, 1e-12));
    // SCHI 2: plywood +-45, the CLT pair by hand from the lamina constants
    let sheet = lib.ply("pw_birch_beech_2_0").unwrap();
    let pair = [
        layup::ply_lamina(sheet, 45.0, 1.0),
        layup::ply_lamina(sheet, -45.0, 1.0),
    ];
    let pair_constants = laminate::abd(&pair).membrane_constants().unwrap();
    assert!(close(plywood.e_x_mpa, pair_constants.e_x_mpa, 1e-12));
    // section values in N and cm (1 MPa = 100 N/cm^2)
    let e_cap = spruce.e_x_mpa * 100.0;
    let g_cap = spruce.g_xy_mpa * 100.0;
    let e_web = plywood.e_x_mpa * 100.0;
    let g_web = plywood.g_xy_mpa * 100.0;
    let pct = CHORD_M; // cm per % chord
    let width = (REAR_WEB_PCT - FRONT_WEB_PCT) * pct;
    let cap_width = (CAP_REAR_PCT - CAP_FRONT_PCT) * pct;
    let height = 2.0 * HALF_HEIGHT_PCT * pct;
    let t_cap = CAP_MM / 10.0;
    let t_web = WEB_MM / 10.0;
    // thin-walled box on the mid-planes of the caps: the webs run between
    // the cap mid-planes (the section analysis links the inner surface to
    // the reference line with the web laminate)
    let d = 0.5 * (height - t_cap);
    let web_height = height - t_cap;
    let ei =
        2.0 * e_cap * cap_width * t_cap * d * d + 2.0 * e_web * t_web * web_height.powi(3) / 12.0;
    let props = &solution.props;
    assert!(
        close(props.bending_stiffness_yy_n_cm2, ei, HAND_TOLERANCE),
        "EI {} vs hand {ei}",
        props.bending_stiffness_yy_n_cm2
    );
    assert!(props.centroid_y_cm.abs() < SYMMETRIC_CENTROID_CM);
    // Bredt: GJ = 4 A^2 / sum(s / (G t)), A on the mid-planes, the box
    // cell between the webs (the cap overhangs lie in the outer cells)
    let area = width * web_height;
    let compliance = 2.0 * width / (g_cap * t_cap) + 2.0 * web_height / (g_web * t_web);
    let gj = 4.0 * area * area / compliance;
    let stress = &solution.stress;
    assert!(
        close(stress.torsion.torsional_stiffness_n_cm2, gj, HAND_TOLERANCE),
        "GJ {} vs hand {gj}",
        stress.torsion.torsional_stiffness_n_cm2
    );
    // cap stress at the segment points (outer surface, y = h/2):
    // sigma = M (h/2) / EI * E_cap (the cap is the reference modulus);
    // torsion flow q = MT / (2 A) in the box walls
    let sigma = MOMENT_N_M * 100.0 * (0.5 * height) / ei * e_cap;
    let q = TORSION_N_M * 100.0 / (2.0 * area);
    let cap_segments: Vec<_> = stress
        .segments
        .iter()
        .filter(|s| s.laminate == 1 && !s.connector)
        .collect();
    // the cap pieces between the webs (not the overhangs into the outer
    // cells): upper and lower
    let box_caps: Vec<_> = cap_segments
        .iter()
        .filter(|s| (s.arc_length_cm - width).abs() < SAME_POINT_CM)
        .collect();
    assert_eq!(box_caps.len(), 2);
    for s in &box_caps {
        for value in [s.sigma_start_n_per_cm2, s.sigma_end_n_per_cm2] {
            assert!(
                close(value.abs(), sigma, HAND_TOLERANCE),
                "sigma {value} vs hand {sigma}"
            );
        }
        assert!(
            close(s.torsion_flow_n_per_cm.abs(), q, HAND_TOLERANCE),
            "q {} vs hand {q}",
            s.torsion_flow_n_per_cm
        );
    }
    // mass per length: caps + webs + skin [kg/m]: rho [g/cm^3] * A [cm^2] / 10
    assert!(stress.torsion.mass_kg_per_m > 2.0 * cap_width * t_cap * ply.density_g_per_cm3 / 10.0);
}
