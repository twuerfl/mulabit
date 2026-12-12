//! Lay-up zones, minimum lay-up, ribs and frames, stiffness targets of the
//! Legacy project (`project::layup`, `project::frames`,
//! `project::stiffness`; docs/PROJECT.md "Lay-up").

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::input::json::Step;
use mulabit_core::project::checks::CheckSeverity;
use mulabit_core::project::frames::{self, PanelAxis};
use mulabit_core::project::layup::{self, Construction};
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
    assert!((box_skin.thickness_mm - 6.85).abs() < ROUNDING_NOISE);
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
    assert_eq!(wing.stations_m.first(), Some(&0.0));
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
    assert_eq!(aileron.stations_m, vec![2.3, 2.57, 3.0, 3.38, 3.65]);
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

/// Spar-cap crippling (optional, `buckling.cap_crippling_zones`): the
/// Legacy wing and HT caps as columns on the web foundation. Every result
/// follows the closed forms of `buckling::foundation` with its reported
/// EI, k and bay length; without the option nothing is checked; an
/// unknown zone name is an input error.
#[test]
fn cap_crippling_on_the_web_foundation() {
    use mulabit_core::buckling::foundation;
    use mulabit_core::project::buckling::{BucklingMode, Criterion};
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
