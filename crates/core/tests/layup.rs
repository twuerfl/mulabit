//! Lay-up zones, minimum lay-up, ribs and frames, stiffness targets of the
//! Legacy project (`project::layup`, `project::frames`,
//! `project::stiffness`; docs/PROJECT.md "Lay-up").

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::input::json::Step;
use mulabit_core::output::json::{Output, PointCm, SectionRun};
use mulabit_core::project::buckling::{BucklingMode, NarrowZone, PanelResult, UncheckedBay};
use mulabit_core::project::checks::CheckSeverity;
use mulabit_core::project::frames::{self, PanelAxis};
use mulabit_core::project::layup::{self, Construction};
use mulabit_core::project::model::Rib;
use mulabit_core::project::{self, summary, Built, Project};
use mulabit_core::tolerance::{FLOAT_EXACT, ROUNDING_NOISE};
use std::path::PathBuf;

/// Relative tolerance of the smeared SCHI values against the hand values
/// [-]: the generated cards are rounded to whole N/cm^2.
const CARD_ROUNDING: f64 = 1e-6;

fn legacy() -> Project {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/base_projects/legacy/LEGACY_PROJECT.json");
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn built(project: &Project) -> Built {
    project::build(project, "LEGACY_PROJECT.json").unwrap()
}

fn diagnostics(built: &Built, check: &str) -> Vec<(CheckSeverity, String)> {
    built
        .diagnostics
        .iter()
        .filter(|d| d.check == check)
        .map(|d| (d.severity, d.message.clone()))
        .collect()
}

fn invalid(project: &Project) -> String {
    let errors = project::validate(project);
    assert!(!errors.is_empty(), "project should be invalid");
    errors
        .iter()
        .map(|e| e.to_string())
        .collect::<Vec<_>>()
        .join("\n")
}

#[test]
fn generated_materials_reproduce_the_smeared_library() {
    // glass fabric at 0 deg and carbon UD at 0 deg reproduce the former
    // library materials exactly; the +-45 group is the CLT rotation of the
    // fabric (E_x 12.74 GPa, G 10.42 GPa; hand estimate 12.7 / 10.4 GPa)
    let project = legacy();
    let generated = layup::generated_materials(&project);
    let find = |name: &str| generated.iter().find(|m| m.name == name).unwrap();
    let close = |a: f64, b: f64| (a - b).abs() <= CARD_ROUNDING * b.abs();
    let g0 = find("glass_fabric 0");
    assert!(close(g0.e_x_mpa, 25_000.0) && close(g0.g_xy_mpa, 4_000.0));
    assert!(close(g0.sigma_allowable_mpa.unwrap(), 296.0));
    assert!(close(g0.tau_allowable_mpa.unwrap(), 27.8));
    let ud = find("carbon_ud 0");
    assert!(close(ud.e_x_mpa, 135_000.0) && close(ud.e_y_mpa, 10_000.0));
    assert!(close(ud.sigma_allowable_mpa.unwrap(), 835.0));
    let g45 = find("glass_fabric +-45");
    // Q11 = Q22 = 25000/0.96, Q12 = 0.2 Q22, Q66 = 4000:
    // Qbar11(45) = (Q11 + Q22 + 2 Q12 + 4 Q66)/4, Qbar12(45) =
    // (Q11 + Q22 - 4 Q66)/4 + Q12/2, E_x = Qbar11 - Qbar12^2/Qbar11
    let q = 25_000.0 / 0.96;
    let b11 = (2.0 * q + 0.4 * q + 16_000.0) / 4.0;
    let b12 = (2.0 * q - 16_000.0) / 4.0 + 0.1 * q;
    assert!(close(g45.e_x_mpa, b11 - b12 * b12 / b11), "{}", g45.e_x_mpa);
    assert!(close(g45.g_xy_mpa, (2.0 * q - 0.4 * q) / 4.0));
    // Tsai-Hill in shear: 1/sqrt(2/X_c^2 + 1/Y_t^2)
    let tau = 1.0 / (2.0_f64 / (296.0 * 296.0) + 1.0 / (306.0 * 306.0)).sqrt();
    assert!(close(g45.tau_allowable_mpa.unwrap(), tau));
    let core = find("pvc_h80");
    assert!(close(core.density_g_per_cm3, 0.08));
}

#[test]
fn zones_become_shells_of_the_decks() {
    let built = built(&legacy());
    let wing = &built.decks[0].document;
    let shells: Vec<i64> = wing
        .steps
        .iter()
        .filter_map(|s| match s {
            Step::Shell(shell) => Some(shell.number),
            _ => None,
        })
        .collect();
    assert_eq!(shells, vec![1, 2, 3, 4, 5, 6]);
    // the library cover comes after the generated materials
    let generated = layup::generated_materials(&built.project).len() as i64;
    let cover = wing.steps.iter().find_map(|s| match s {
        Step::Shell(shell) if shell.number == 1 => Some(shell.layers[0].material),
        _ => None,
    });
    assert_eq!(cover, Some(generated + 1));
    // the spar cap keeps the LIVT thickness of the UD group
    let cap = wing
        .steps
        .iter()
        .find_map(|s| match s {
            Step::Shell(shell) if shell.number == 3 => Some(shell.layers.clone()),
            _ => None,
        })
        .unwrap();
    assert_eq!(cap[2].thickness_distribution, Some(1));
    // zone reports: construction, thickness
    let box_skin = built
        .layup
        .iter()
        .find(|z| z.component == "wing" && z.zone == "box_skin")
        .unwrap();
    assert_eq!(box_skin.construction, Construction::Sandwich);
    assert!((box_skin.thickness_mm - 7.85).abs() < ROUNDING_NOISE);
    let cap = built
        .layup
        .iter()
        .find(|z| z.component == "wing" && z.zone == "spar_cap")
        .unwrap();
    assert_eq!(cap.construction, Construction::SolidLaminate);
    // root value of LIVT 1: 9 mm UD = 36 plies
    assert!((cap.plies[2].plies.unwrap() - 36.0).abs() < ROUNDING_NOISE);
    // the box skin is unsymmetric (0/90 only outside): B != 0
    assert!(box_skin.abd.coupling_ratio > 0.0);
}

#[test]
fn zone_input_errors_name_the_field() {
    let mut project = legacy();
    project.components.wing.layup_zones[0].stack = "nothing".into();
    assert!(invalid(&project).contains("components.wing.layup_zones[0].stack"));
    let mut project = legacy();
    project.components.wing.layup_zones[0].shell = 1; // explicit shell step
    assert!(invalid(&project).contains("shell 1 is given twice"));
    let mut project = legacy();
    let laminates = project.laminates.as_mut().unwrap();
    laminates.stacks[0].layers[0].angle_deg = None;
    assert!(invalid(&project).contains("laminates.stacks[0].layers[0].angle_deg"));
    // a thickness distribution in a fuselage stack
    let mut project = legacy();
    let fuselage = project.components.fuselage.as_mut().unwrap();
    let range = &mut fuselage.structure.as_mut().unwrap().ranges[1];
    range.layup_zones[0].stack = "spar_cap".into();
    let message = invalid(&project);
    assert!(message.contains("no linear distributions"));
    assert!(message.contains("components.fuselage.structure.ranges[1]"));
}

#[test]
fn frames_and_ribs() {
    let project = legacy();
    let built = built(&project);
    assert!(diagnostics(&built, "load_introduction_on_frame")
        .iter()
        .all(|(s, _)| *s == CheckSeverity::Info));
    // panel boundaries: wing ribs, fuselage frames inside the segment
    let wing = frames::zone_panel_boundaries(&project, &built.derived, "wing").unwrap();
    assert_eq!(wing.axis, PanelAxis::Span);
    // no rib at the symmetry plane: the skin runs through from the first rib
    // at 0.6 m to that of the other wing, one bay of 1.2 m around y = 0
    assert_eq!(wing.stations_m[..2], [-0.6, 0.6]);
    assert_eq!(
        wing.stations_m.len(),
        2 + project.components.wing.ribs.len()
    );
    let rear = frames::zone_panel_boundaries(&project, &built.derived, "fuselage/rear").unwrap();
    assert_eq!(rear.axis, PanelAxis::Fuselage);
    // derived rear segment: rear spar frame to the fuselage end
    assert_eq!(
        rear.stations_m,
        vec![2.985, 3.581, 6.053, 6.183, 6.246, 6.563, 7.1]
    );
    let aileron = frames::zone_panel_boundaries(&project, &built.derived, "wing/aileron").unwrap();
    // its ends and its hinges; the wing rib at 3.0 m does not hold its skin
    assert_eq!(aileron.stations_m, vec![2.3, 2.57, 3.38, 3.65]);
    // attached to the fuselage at its root
    let fin = frames::zone_panel_boundaries(&project, &built.derived, "vertical_tail").unwrap();
    assert_eq!(fin.stations_m, vec![0.0, 0.18, 0.71, 0.89]);
    let mut more_ribs = project.clone();
    let rib = |y_m: f64| Rib { y_m, label: None };
    more_ribs.components.wing.ribs.push(rib(0.0));
    more_ribs.components.wing.control_surfaces[1].ribs = vec![rib(3.0)];
    let of = |owner: &str| {
        frames::zone_panel_boundaries(&more_ribs, &built.derived, owner)
            .unwrap()
            .stations_m
    };
    assert_eq!(of("wing")[..2], [0.0, 0.6], "rib at the symmetry plane");
    assert_eq!(of("wing/aileron"), vec![2.3, 2.57, 3.0, 3.38, 3.65]);
    // a segment that starts between two frames: its first bay starts at the
    // frame of the segment ahead
    let mut no_frame = built.project.clone();
    let fuselage = no_frame.components.fuselage.as_mut().unwrap();
    fuselage.frames.retain(|f| f.x_m != 2.985);
    let rear = frames::zone_panel_boundaries(&no_frame, &built.derived, "fuselage/rear").unwrap();
    assert_eq!(rear.stations_m[..2], [2.447, 3.581]);
    // a spar attachment off its frame
    let mut moved = project.clone();
    let fuselage = moved.components.fuselage.as_mut().unwrap();
    fuselage.frames.retain(|f| f.name != "main_spar");
    let found = diagnostics(&built_of(&moved), "load_introduction_on_frame");
    assert!(
        found
            .iter()
            .any(|(s, m)| *s == CheckSeverity::Warning && m.contains("Holmanschluss Steg 1")),
        "{found:?}"
    );
    // without frames: info only (manual segments: the derivation needs
    // the spar frames)
    let mut none = project.clone();
    let fuselage = none.components.fuselage.as_mut().unwrap();
    fuselage.structure = None;
    for segment in &mut fuselage.segments {
        segment.derived = None;
    }
    fuselage.frames.clear();
    assert_eq!(
        diagnostics(&built_of(&none), "frames"),
        vec![(
            CheckSeverity::Info,
            "keine Spante angegeben: Lasteinleitung nicht geprüft, Rumpfschalen als lange Felder"
                .into()
        )]
    );
    // a hinge off the ribs
    let mut hinge = project.clone();
    hinge.components.wing.ribs.retain(|r| r.y_m != 0.94);
    let found = diagnostics(&built_of(&hinge), "load_introduction_on_rib");
    assert!(
        found.iter().any(|(s, _)| *s == CheckSeverity::Warning),
        "{found:?}"
    );
    // a rib outside the span
    let mut outside = project;
    outside.components.wing.ribs.push(project::Rib {
        y_m: 5.0,
        label: None,
    });
    assert!(diagnostics(&built_of(&outside), "rib_range")
        .iter()
        .any(|(s, _)| *s == CheckSeverity::Error));
}

fn built_of(project: &Project) -> Built {
    built(project)
}

#[test]
fn stiffness_targets_are_evaluated() {
    let mut project = legacy();
    project.stiffness_targets.push(project::StiffnessTarget {
        name: "unknown_case".into(),
        component: "wing".into(),
        kind: project::StiffnessKind::TipDeflection,
        load_case: Some("no such case".into()),
        max_deflection_m: Some(0.1),
        station_m: None,
        min_torsional_stiffness_n_m2: None,
        reason: None,
    });
    let built = built(&project);
    let options = RunOptions {
        params: project::params(&project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    let run = summary::summarize(&built, &runs, "LEGACY_PROJECT.json");
    let target = |name: &str| {
        run.stiffness_targets
            .iter()
            .find(|t| t.name == name)
            .unwrap()
    };
    let tip = target("wing_tip_deflection");
    let w = tip.value.unwrap();
    assert!(w > 0.05 && w < 0.15, "{w}");
    assert!((tip.ratio.unwrap() - 0.15 / w).abs() < FLOAT_EXACT);
    // the target names no case: the largest deflection of the design cases,
    // the gust at altitude (before 2026-12-16: A Manoever VA +4.4)
    assert_eq!(tip.load_case.as_deref(), Some("A Boe VC +15.2 m/s"));
    let gj = target("wing_torsion");
    assert!(gj.ratio.unwrap() > 1.0);
    let missing = target("unknown_case");
    assert!(missing.value.is_none() && missing.margin.is_none());
    assert!(run.diagnostics.iter().any(|d| d.check == "stiffness_target"
        && d.severity == CheckSeverity::Warning
        && d.message.contains("unknown_case")));
    // invalid targets name the field
    let mut bad = legacy();
    bad.stiffness_targets[1].station_m = None;
    assert!(invalid(&bad).contains("stiffness_targets[1].station_m"));
    let mut bad = legacy();
    bad.stiffness_targets[0].component = "fin".into();
    assert!(invalid(&bad).contains("stiffness_targets[0].component"));
}

/// Relative tolerance of the tip deflection against the integral over the
/// span [-]: the deck integrates twice with the trapezoidal rule over 20
/// stations, the test once with Simpson's rule and M and 1/EI linear
/// between them; the two differ by the square of the station spacing.
/// The reference is the integral of |M|/EI, which is the deflection itself
/// where M keeps its sign; in a ground case M changes sign over the span
/// and the parts cancel, but not the error of the rule.
const DEFLECTION_INTEGRAL: f64 = 0.02;

/// Tip deflection [m] of a wing clamped at the root in one load case, by
/// the unit-load integral w = INT M/EI (y_tip - y) dy over the sections of
/// the deck output. 1/EI for a moment about the chord axis of an
/// unsymmetrical section: EI_y/(EI_x EI_y - EI_xy^2). Second value: the
/// same integral with |M|, the reference of [`DEFLECTION_INTEGRAL`].
fn tip_deflection_by_hand(output: &Output, load_case: usize) -> (f64, f64) {
    // N cm^2 per N m^2
    const CM2_PER_M2: f64 = 1e4;
    let mut points: Vec<(f64, f64, f64)> = output
        .sections
        .iter()
        .map(|s| {
            let solution = s.solution.as_ref().unwrap();
            let (x, y, xy) = (
                solution.bending_stiffness_chord_axis_n_cm2,
                solution.bending_stiffness_vertical_axis_n_cm2,
                solution.bending_stiffness_product_n_cm2,
            );
            let moment = s
                .load_case_loads
                .iter()
                .find(|l| l.load_case == load_case)
                .unwrap()
                .bending_moment_n_m;
            (s.position_m, moment, CM2_PER_M2 * y / (x * y - xy * xy))
        })
        .collect();
    points.sort_by(|a, b| a.0.total_cmp(&b.0));
    assert!(points[0].0.abs() < ROUNDING_NOISE, "sections from the root");
    let tip = points.last().unwrap().0;
    let integral = |moment: fn(f64) -> f64| -> f64 {
        points
            .windows(2)
            .map(|w| {
                let ((y0, m0, c0), (y1, m1, c1)) = (w[0], w[1]);
                let at = |f: f64| {
                    let y = y0 + f * (y1 - y0);
                    moment(m0 + f * (m1 - m0)) * (c0 + f * (c1 - c0)) * (tip - y)
                };
                (y1 - y0) / 6.0 * (at(0.0) + 4.0 * at(0.5) + at(1.0))
            })
            .sum()
    };
    (integral(|m| m).abs(), integral(f64::abs))
}

/// The tip deflection of a stiffness target against the integral of M/EI:
/// without a load case the largest over all cases of the deck, with one
/// the value of that case.
#[test]
fn tip_deflection_is_the_integral_of_the_curvature() {
    let target = |name: String, load_case: Option<String>| project::StiffnessTarget {
        name,
        component: "wing".into(),
        kind: project::StiffnessKind::TipDeflection,
        load_case,
        max_deflection_m: Some(0.15),
        station_m: None,
        min_torsional_stiffness_n_m2: None,
        reason: None,
    };
    let mut project = legacy();
    project.stiffness_targets = vec![target("largest".into(), None)];
    let plain = built(&project);
    let options = RunOptions {
        params: project::params(&project),
        ..Default::default()
    };
    let runs = summary::run_decks(&plain, &options);
    let wing = &runs.iter().find(|r| r.deck.name == "wing").unwrap().output;
    let by_hand: Vec<(String, (f64, f64))> = wing
        .load_cases
        .iter()
        .map(|c| {
            let w = tip_deflection_by_hand(wing, c.number);
            (c.title.trim().to_string(), w)
        })
        .collect();
    // a target for every case with a computed deflection
    let titles: Vec<String> = wing
        .deflections
        .last()
        .unwrap()
        .load_cases
        .iter()
        .map(|d| {
            let case = wing.load_cases.iter().find(|c| c.number == d.load_case);
            case.unwrap().title.trim().to_string()
        })
        .collect();
    assert!(titles.len() > 1, "{titles:?}");
    for title in &titles {
        project
            .stiffness_targets
            .push(target(title.clone(), Some(title.clone())));
    }
    let run = summary::summarize(&built(&project), &runs, "LEGACY_PROJECT.json");
    let hand = |title: &str| by_hand.iter().find(|(t, _)| t == title).unwrap().1;
    let close = |w: f64, (expected, reference): (f64, f64)| {
        (w - expected).abs() < DEFLECTION_INTEGRAL * reference
    };
    for result in &run.stiffness_targets[1..] {
        let (w, expected) = (result.value.unwrap(), hand(&result.name));
        assert_eq!(result.load_case.as_deref(), Some(result.name.as_str()));
        assert!(close(w, expected), "{}: {w} {expected:?}", result.name);
    }
    // the largest over every load case of the deck, by the hand values
    let largest = &run.stiffness_targets[0];
    let (title, expected) = by_hand
        .iter()
        .max_by(|a, b| a.1 .0.total_cmp(&b.1 .0))
        .unwrap();
    assert_eq!(largest.load_case.as_ref(), Some(title));
    let w = largest.value.unwrap();
    assert!(close(w, *expected), "{w} {expected:?}");
}

/// Spar-cap crippling (optional, `buckling.cap_crippling_zones`): the
/// Legacy wing and HT caps as columns on the web foundation. Every result
/// follows the closed forms of `buckling::foundation` with its reported
/// EI, k and bay length; without the option nothing is checked; an
/// unknown zone name is an input error.
#[test]
fn cap_crippling_on_the_web_foundation() {
    use mulabit_core::buckling::foundation;
    use mulabit_core::project::buckling::Criterion;
    let mut project = legacy();
    let run_buckling = |project: &Project| {
        let built = built(project);
        let options = RunOptions {
            params: project::params(&built.project),
            ..Default::default()
        };
        let runs = summary::run_decks(&built, &options);
        summary::summarize(&built, &runs, "LEGACY_PROJECT.json").buckling
    };
    let plain = run_buckling(&project);
    // only the sill caps at the canopy cutout are checked without the
    // option (docs/BUCKLING.md "Sill longerons")
    assert!(plain
        .panels
        .iter()
        .all(|p| p.cap.is_none() || p.zone == "sill_longeron"));
    project.buckling = Some(project::BucklingSettings {
        cap_crippling_zones: vec!["spar_cap".into()],
        ..Default::default()
    });
    let report = run_buckling(&project);
    let caps: Vec<_> = report
        .panels
        .iter()
        .filter(|p| p.cap.is_some() && p.zone != "sill_longeron")
        .collect();
    assert!(caps.len() > 20, "{}", caps.len());
    for component in ["wing", "horizontal_tail"] {
        assert!(caps.iter().any(|p| p.component == component), "{component}");
    }
    for panel in &caps {
        let cap = panel.cap.as_ref().unwrap();
        assert_eq!(panel.zone, "spar_cap");
        assert_eq!(panel.criterion, Criterion::Ultimate);
        let k = cap.foundation_modulus_n_per_mm2.unwrap();
        assert!(k > 0.0 && cap.web_height_mm > 0.0, "{cap:?}");
        let (p_cr, wave) = match panel.length_mm {
            Some(length) => foundation::pinned(cap.bending_stiffness_n_mm2, k, length),
            None => foundation::infinite(cap.bending_stiffness_n_mm2, k),
        }
        .unwrap();
        assert_eq!(cap.critical_force_n, Some(p_cr));
        if let (Some(lambda), Some(force)) = (panel.load_factor, cap.compressive_force_n) {
            assert_eq!(panel.mode, Some(BucklingMode::ColumnBuckling));
            assert!((lambda * force / p_cr - 1.0).abs() < FLOAT_EXACT);
            assert_eq!(panel.half_wavelength_mm, Some(wave));
            // RF against ultimate
            assert!((panel.margin.unwrap() * 1.5 / lambda - 1.0).abs() < FLOAT_EXACT);
        }
    }
    // the root cap of the wing: bedded, the bay (0.6 m rib) holds several
    // half-waves (the rib spacing hardly matters)
    let root = caps
        .iter()
        .filter(|p| p.component == "wing" && p.station_m == 0.0 && p.load_factor.is_some())
        .min_by(|a, b| a.load_factor.unwrap().total_cmp(&b.load_factor.unwrap()))
        .unwrap();
    let cap = root.cap.as_ref().unwrap();
    let (infinite, _) = foundation::infinite(
        cap.bending_stiffness_n_mm2,
        cap.foundation_modulus_n_per_mm2.unwrap(),
    )
    .unwrap();
    let finite = cap.critical_force_n.unwrap();
    assert!(root.length_mm.unwrap() / root.half_wavelength_mm.unwrap() >= 3.0);
    assert!(
        finite >= infinite && finite / infinite - 1.0 < 0.05,
        "{finite} vs {infinite}"
    );
    // unknown zone name
    project.buckling.as_mut().unwrap().cap_crippling_zones = vec!["no_such_zone".into()];
    assert!(invalid(&project).contains("buckling.cap_crippling_zones[0]"));
}

/// SP-8007 knock-down of curved panels (docs/BUCKLING.md): governing
/// cases with axial compression carry the axial gamma, cases loading a
/// curved panel only in shear the torsion factor 0.67; the knocked plate
/// factor lies between the flat twin and the classical value.
#[test]
fn curved_panels_are_knocked_down_in_compression_and_shear() {
    use mulabit_core::buckling::imperfection::SP8007_TORSION_FACTOR;
    let project = legacy();
    let built = built(&project);
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    let report = summary::summarize(&built, &runs, "LEGACY_PROJECT.json").buckling;
    let mut shear = 0;
    for panel in report.panels.iter().filter(|p| p.knock_down.is_some()) {
        let gamma = panel.knock_down.unwrap();
        let classical = panel.classical_panel_factor.unwrap();
        let knocked = panel.panel_factor.unwrap();
        assert!(panel.radius_mm.is_some(), "{panel:?}");
        assert!(knocked <= classical, "{panel:?}");
        if panel.nx_min_n_per_mm.unwrap() >= 0.0 {
            assert_eq!(gamma, SP8007_TORSION_FACTOR, "{panel:?}");
            assert!(panel.nxy_max_n_per_mm.unwrap() > 0.0);
            shear += 1;
        } else {
            assert!(gamma > 0.0 && gamma < 1.0, "{panel:?}");
        }
    }
    // Legacy: the outer wing box skin is governed by shear cases
    assert!(shear > 0);
    // the webs are flat, although their wall runs on to the wall lines of the
    // skins at both ends
    let webs = report.panels.iter().filter(|p| p.zone.ends_with("_web"));
    let webs: Vec<_> = webs.collect();
    assert!(webs.len() > 30, "{}", webs.len());
    assert!(webs.iter().all(|p| p.radius_mm.is_none()));
    // the bay at the symmetry plane: 2 * 0.6 m
    let root = |p: &&&PanelResult| p.component == "wing" && p.station_m == 0.0;
    let root = webs.iter().find(root).unwrap();
    assert_eq!(root.zone, "spar_web");
    assert_eq!(root.length_mm, None, "1.2 m over a height of 0.18 m: long");
    let skin = |p: &&PanelResult| {
        p.component == "wing" && p.station_m == 0.0 && p.zone == "box_skin" && p.width_mm > 400.0
    };
    let skin = report.panels.iter().find(skin).unwrap();
    assert!((skin.length_mm.unwrap() - 1200.0).abs() < 1e-6, "{skin:?}");
}

/// Equilibrium of a wall element between the segment ends: with N_x = M
/// f(y) the shear force V = dM/dx gives |dq/ds| = |dN_x/dx| = V/M |N_x|, so the
/// shear flow at every contour point is that at the segment start plus V/M
/// times the resultant of N_x up to there: one factor for all points of a
/// section, whatever the cells and webs are.
#[test]
fn shear_flow_between_the_segment_ends_is_in_equilibrium() {
    let built = built(&legacy());
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let mut checked = 0;
    for run in summary::run_decks(&built, &options) {
        for section in &run.output.sections {
            let loads = &section.loads;
            let ratio = match section.run {
                SectionRun::FuselageHorizontal => {
                    loads.horizontal_shear_force_n / loads.bending_moment_z_n_m
                }
                _ => loads.shear_force_n / loads.bending_moment_x_n_m,
            } / 100.0;
            let Some(solution) = section.solution.as_ref().filter(|_| ratio.is_finite()) else {
                continue;
            };
            // (difference of the shear flow, resultant of N_x) [N/cm], [N]
            let mut rows: Vec<(f64, f64)> = Vec::new();
            let mut largest = 0.0_f64;
            for (s, path) in solution.segments.iter().zip(&solution.segment_paths) {
                let window = s.sigma_shear_n_per_cm2.is_some();
                if s.connector || path.points.is_empty() || window {
                    continue;
                }
                let start = (0.0, s.sigma_start_n_per_cm2);
                let (mut before, mut resultant) = (start, 0.0);
                for p in &path.points {
                    let here = (p.arc_length_cm, p.sigma_n_per_cm2);
                    let mean = 0.5 * (before.1 + here.1);
                    resultant += mean * s.thickness_cm * (here.0 - before.0);
                    before = here;
                    let flow = p.shear_flow_n_per_cm - s.shear_flow_start_n_per_cm;
                    rows.push((flow, resultant));
                    largest = largest.max(p.shear_flow_n_per_cm.abs());
                }
            }
            // the stress is that on the outer contour, the static moment that of
            // the wall line half a thickness inside: thickness/extent of the
            // section, twice for the resultant of both; 1 % for the steps
            let walls = solution.segments.iter().filter(|s| !s.connector);
            let thickest = walls.map(|s| s.thickness_cm).fold(0.0, f64::max);
            let extent = |of: fn(&PointCm) -> f64| {
                let values = || solution.outline.iter().map(of);
                values().fold(f64::MIN, f64::max) - values().fold(f64::MAX, f64::min)
            };
            let smallest = extent(|p| p.x_cm).min(extent(|p| p.y_cm));
            let tolerance = 0.01 + 2.0 * thickest / smallest;
            // the positive horizontal force bends the other way
            let sign = match section.run {
                SectionRun::FuselageHorizontal => -1.0,
                _ => 1.0,
            };
            let error = |(q, n): &(f64, f64)| (q - sign * ratio * n).abs();
            let error = rows.iter().map(error).fold(0.0, f64::max) / largest;
            let place = (&run.deck.name, section.run, section.position_m);
            assert!(error < tolerance, "{place:?}: {error} {tolerance}");
            checked += rows.len();
        }
    }
    assert!(checked > 1000, "{checked}");
}

/// Strips too narrow for a plate, and bays without a station: each appears
/// once per zone or once in all, and the faces of a sandwich strip are checked.
/// Two ribs more, at 2.05 and 2.15 m, make a bay between the wing stations at
/// 2.0 and 2.2 m.
#[test]
fn what_the_panel_check_leaves_out_is_named() {
    let mut project = legacy();
    let ribs = &mut project.components.wing.ribs;
    ribs.extend([2.05, 2.15].map(|y_m| Rib { y_m, label: None }));
    ribs.sort_by(|a, b| a.y_m.total_cmp(&b.y_m));
    let built = built(&project);
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    let run = summary::summarize(&built, &runs, "LEGACY_PROJECT.json");
    let report = &run.buckling;
    let messages = |check: &str| -> Vec<&str> {
        let found = run.diagnostics.iter().filter(|d| d.check == check);
        found.map(|d| d.message.as_str()).collect()
    };
    // one message per zone, one for all bays
    assert_eq!(messages("buckling_narrow").len(), report.narrow_zones.len());
    assert_eq!(messages("buckling_bays").len(), 1);
    // sandwich strips have a result of a face mode, solid ones none
    for zone in &report.narrow_zones {
        let of_zone = |p: &&PanelResult| p.component == zone.component && p.zone == zone.zone;
        let strips = report.panels.iter().filter(of_zone);
        let strips = strips.filter(|p| p.notes.iter().any(|n| n.starts_with("schmaler")));
        let strips: Vec<_> = strips.collect();
        let expected = if zone.faces_checked { zone.strips } else { 0 };
        assert_eq!(strips.len(), expected, "{zone:?}");
        for strip in strips {
            assert!(strip.panel_factor.is_none(), "{strip:?}");
            assert!(strip.mode != Some(BucklingMode::Panel), "{strip:?}");
            assert!(strip.nx_min_n_per_mm.is_none() || strip.load_factor.is_some());
        }
    }
    let skin = |z: &&NarrowZone| z.component == "wing" && z.zone == "box_skin";
    let skin = report.narrow_zones.iter().find(skin).unwrap();
    assert!(skin.faces_checked && skin.strips > 0);
    // crimping of these strips by hand: faces of 0.25 + 2 * 0.15 = 0.55 mm and
    // 0.30 mm on a 7 mm foam core with G = 27 MPa, d = 7 + 0.275 + 0.15 =
    // 7.425 mm, S = 27 * 7.425^2 / 7 = 212.6 N/mm; N_x is uniform over 13 mm
    // and the shear flow below 1 % of it, so lambda |N_x| = S
    let strip = |p: &&PanelResult| {
        p.component == "wing" && p.zone == "box_skin" && p.width_mm < 14.0 && p.station_m < 1.1
    };
    let strips: Vec<_> = report.panels.iter().filter(strip).collect();
    assert_eq!(strips.len(), 12, "two at each of six stations");
    for strip in strips {
        let crimping = strip.crimping.as_ref().unwrap();
        assert_eq!(Some(crimping.load_case), strip.load_case);
        let critical = crimping.load_factor * strip.nx_min_n_per_mm.unwrap().abs();
        assert!((critical / 212.6 - 1.0).abs() < 0.005, "{strip:?}");
    }
    let wing = |b: &&UncheckedBay| b.component == "wing";
    let bays: Vec<_> = report.bays_without_station.iter().filter(wing).collect();
    assert_eq!(bays.len(), 1);
    assert_eq!((bays[0].start_m, bays[0].end_m), (2.05, 2.15));
    // the inner end of the aileron at 2.3 m: its bay has the station at the
    // hinge at 2.57 m
    let aileron = |b: &UncheckedBay| b.component == "wing/aileron";
    assert!(!report.bays_without_station.iter().any(aileron));
    // every other bay has a panel station inside or at one of its ribs
    for bay in &report.bays_without_station {
        let inside = |p: &&PanelResult| {
            let from = bay.start_m - 1e-6;
            let to = bay.end_m + 1e-6;
            p.component == bay.component && p.station_m >= from && p.station_m <= to
        };
        assert!(report.panels.iter().find(inside).is_none(), "{bay:?}");
    }
}

/// A station on a rib between a bay of 0.4 m and one of 0.1 m: every panel gets
/// the worse of the results with both bays 0.4 m and both 0.1 m long. The ribs
/// change nothing but the panel lengths.
#[test]
fn station_on_a_rib_takes_the_worse_of_both_bays() {
    const STATION_M: f64 = 2.0;
    let factors = |ribs: [f64; 3]| -> Vec<([usize; 2], Option<f64>)> {
        let mut project = legacy();
        project.components.wing.ribs = ribs.map(|y_m| Rib { y_m, label: None }).to_vec();
        let built = built(&project);
        let options = RunOptions {
            params: project::params(&built.project),
            ..Default::default()
        };
        let runs = summary::run_decks(&built, &options);
        let report = mulabit_core::project::buckling::evaluate(&built, &runs);
        let here =
            |p: &&PanelResult| p.component == "wing" && (p.station_m - STATION_M).abs() < 1e-9;
        let panels = report.panels.iter().filter(here);
        panels.map(|p| (p.segments, p.load_factor)).collect()
    };
    let long = factors([1.6, STATION_M, 2.4]);
    let short = factors([1.9, STATION_M, 2.1]);
    assert_ne!(long, short, "the length counts at this station");
    // the long bay inboard and outboard of the station
    for ribs in [[1.6, STATION_M, 2.1], [1.9, STATION_M, 2.4]] {
        let mixed = factors(ribs);
        assert_eq!((mixed.len(), mixed.len()), (long.len(), short.len()));
        for ((mixed, long), short) in mixed.iter().zip(&long).zip(&short) {
            assert_eq!((mixed.0, mixed.0), (long.0, short.0));
            let least = [long.1, short.1].into_iter().flatten().reduce(f64::min);
            assert_eq!(mixed.1, least, "{ribs:?} {long:?} {short:?}");
        }
    }
}

/// A foam that carries load in its plane but has no strengths: its allowable
/// 0 would take the whole wall out of the section check, so the strengths are
/// asked for, with the names of the core and its stacks. Without in-plane
/// stiffness (honeycomb), or in no stack, they may be left out.
#[test]
fn core_with_in_plane_stiffness_needs_strengths() {
    let mut project = legacy();
    let laminates = project.laminates.as_mut().unwrap();
    let stack = laminates
        .stacks
        .iter()
        .find(|s| s.layers.iter().any(|l| l.core.is_some()));
    let stack = stack.unwrap().clone();
    let name = stack.layers.iter().find_map(|l| l.core.clone()).unwrap();
    let core = laminates.core_materials.iter_mut();
    let core = core.into_iter().find(|c| c.name == name).unwrap();
    assert!(core.e_in_plane_mpa > 0.0);
    core.shear_strength_xz_mpa = None;
    core.shear_strength_yz_mpa = None;
    core.compressive_strength_mpa = None;
    core.conditions.clear();
    let mut unused = core.clone();
    unused.name = "unused".into();
    let message = invalid(&project);
    assert!(
        message.contains(&name) && message.contains(&stack.name),
        "{message}"
    );
    assert!(message.contains("compressive_strength_mpa"), "{message}");
    let laminates = project.laminates.as_mut().unwrap();
    for core in laminates
        .core_materials
        .iter_mut()
        .filter(|c| c.name == name)
    {
        core.e_in_plane_mpa = 0.0;
        core.g_in_plane_mpa = 0.0;
    }
    laminates.core_materials.push(unused);
    assert!(project::validate(&project).is_empty());
}

/// Core and adhesive of a sandwich by hand: 0.15 kg/m^2 on both sides of the
/// core add 0.30 kg/m^2 and nothing else.
#[test]
fn adhesive_adds_mass_only() {
    let mut project = legacy();
    let zone = |p: &Project| {
        let mut zones = built(p).layup.into_iter();
        let zone = zones.find(|z| z.component == "wing" && z.zone == "box_skin");
        zone.unwrap()
    };
    let without = zone(&project);
    for core in &mut project.laminates.as_mut().unwrap().core_materials {
        core.adhesive_kg_per_m2 = Some(0.15);
    }
    let with = zone(&project);
    let added = with.areal_mass_kg_per_m2 - without.areal_mass_kg_per_m2;
    assert!((added - 0.30).abs() < ROUNDING_NOISE, "{added}");
    assert_eq!(with.thickness_mm, without.thickness_mm);
    assert_eq!(with.abd.a_n_per_mm, without.abd.a_n_per_mm);
    project.laminates.as_mut().unwrap().core_materials[0].adhesive_kg_per_m2 = Some(-0.1);
    assert!(invalid(&project).contains("adhesive_kg_per_m2"));
}

/// A cap table that ends at 2 m with 8 - 2 y mm: at the last station (y = 3.8 m)
/// the section goes straight on to 8 - 2 * 3.8 = 0.4 mm, the lay-up keeps the
/// 4 mm of the end. The run names it as an error; a table whose last interval
/// is constant (4 mm on to 2.5 m) has no second value.
#[test]
fn a_thickness_table_that_ends_before_the_last_station_is_named() {
    let with_table = |points: &[(f64, f64)]| {
        let mut project = legacy();
        let tables = project.components.wing.structure.iter_mut();
        let first = tables
            .filter_map(|s| match s {
                Step::LinearDistributions(d) => Some(&mut d.distributions[0]),
                _ => None,
            })
            .next()
            .unwrap();
        *first = points
            .iter()
            .map(|&(y_m, value)| mulabit_core::input::json::SpanValue { y_m, value })
            .collect();
        let built = built(&project);
        let options = RunOptions {
            params: project::params(&built.project),
            ..Default::default()
        };
        let runs = summary::run_decks(&built, &options);
        let run = summary::summarize(&built, &runs, "LEGACY_PROJECT.json");
        let named: Vec<(CheckSeverity, String, String)> = run
            .diagnostics
            .into_iter()
            .filter(|d| d.check == "distribution_range")
            .map(|d| (d.severity, d.component, d.message))
            .collect();
        (project, runs, named)
    };
    let short = [(0.0, 8.0), (2.0, 4.0)];
    let (project, runs, named) = with_table(&short);
    // the thickness the section works with, from its own output
    let cap_shell = project.components.wing.layup_zones.iter();
    let cap_shell = cap_shell
        .filter(|z| z.name == "spar_cap")
        .map(|z| z.shell as usize)
        .next()
        .unwrap();
    let wing = runs.iter().find(|r| r.deck.kind.key() == "wing").unwrap();
    let last = wing.output.sections.last().unwrap();
    assert!((last.position_m - 3.8).abs() < ROUNDING_NOISE);
    let shell = last.shells.iter().find(|s| s.shell == cap_shell).unwrap();
    // third layer of the cap, under two glass plies
    let unidirectional_mm = shell.layers[2].thickness_mm;
    assert!((unidirectional_mm - 0.4).abs() < ROUNDING_NOISE);
    assert_eq!(named.len(), 1, "{named:?}");
    let (severity, component, message) = &named[0];
    assert_eq!(
        (*severity, component.as_str()),
        (CheckSeverity::Error, "wing")
    );
    for part in ["LIVT 1", "spar_cap", "3.800 m", "0.400 mm", "4.000 mm"] {
        assert!(message.contains(part), "{part}: {message}");
    }
    let level = [(0.0, 8.0), (2.0, 4.0), (2.5, 4.0)];
    assert_eq!(with_table(&level).2, []);
    let whole = [(0.0, 8.0), (3.9, 4.0)];
    assert_eq!(with_table(&whole).2, []);
}

/// A thickness table entered from the tip to the root: 8 - 2 y mm between
/// y = 0 and 2 m gives 8 - 2 * 0.5 = 7 mm at 0.5 m in both evaluations, and the
/// end values stay at their ends.
#[test]
fn a_thickness_table_in_falling_order_has_the_same_values() {
    let point = |y_m, value| mulabit_core::input::json::SpanValue { y_m, value };
    let falling = [point(2.0, 4.0), point(1.0, 6.0), point(0.0, 8.0)];
    let value = |y| project::layup::distribution_value(&falling, y).unwrap();
    assert!((value(0.5) - 7.0).abs() < ROUNDING_NOISE);
    assert!((value(1.5) - 5.0).abs() < ROUNDING_NOISE);
    assert_eq!((value(-1.0), value(3.0)), (8.0, 4.0));
    let pairs: Vec<f64> = falling.iter().flat_map(|p| [p.y_m, p.value]).collect();
    let section = mulabit_core::section::tables::interpolate_pairs(&pairs, 0.5);
    assert!((section - 7.0).abs() < ROUNDING_NOISE);
}
