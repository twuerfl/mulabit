//! Non-structural exterior finish (`mass_breakdown.finish`, docs/PROJECT.md
//! "Mass breakdown"): it adds mass without stiffness or strength. On the
//! Legacy project: the decks (and with them every strength result) are the
//! same with and without it, the stick-model sections keep their
//! stiffness and gain mass, the component masses of wing and tails stay
//! (only the shape changes), the fuselage finish is a modelled part that
//! reduces the derived fuselage structure, and the sums stay exact.

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::project::checks::CheckSeverity;
use mulabit_core::project::masses::{self, MassRowKind};
use mulabit_core::project::modes::{self, ModesOptions, StickComponent};
use mulabit_core::project::{self, summary, Finish, MassAttachment, Project};
use std::path::PathBuf;

/// Exact sums (float rounding only) [kg].
const EXACT_KG: f64 = 1e-9;
/// Model mass against the mass case [kg] (rounding only).
const MASS_TOLERANCE_KG: f64 = 1e-6;
/// Centre of gravity of shell and finish: the same distribution, so the
/// empty CG does not move (float rounding only) [m].
const SAME_DISTRIBUTION_M: f64 = 1e-9;
/// Areal mass of the test finish [kg/m^2] (a typical paint system).
const AREAL_KG_PER_M2: f64 = 0.3;

fn legacy() -> Project {
    let path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/legacy/LEGACY_PROJECT.json");
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

/// The project without a finish and with one on the given components
/// (empty: all).
fn with_and_without(components: Vec<MassAttachment>) -> (Project, Project) {
    let mut without = legacy();
    // without an entered empty CG: shell and finish share one distribution
    without.mass_breakdown.as_mut().unwrap().finish = None;
    without.mass_breakdown.as_mut().unwrap().empty_cg = None;
    let mut with = without.clone();
    with.mass_breakdown.as_mut().unwrap().finish = Some(Finish {
        label: None,
        areal_mass_kg_per_m2: AREAL_KG_PER_M2,
        components,
        source: None,
        note: None,
    });
    (without, with)
}

#[test]
fn finish_reduces_the_derived_fuselage_structure_only() {
    let (without, with) = with_and_without(Vec::new());
    let a = project::build(&without, "x").unwrap();
    let b = project::build(&with, "x").unwrap();
    let (ra, rb) = (
        a.derived.mass_breakdown.as_ref().unwrap(),
        b.derived.mass_breakdown.as_ref().unwrap(),
    );
    let finish = rb.finish.as_ref().unwrap();
    assert_eq!(finish.components.len(), 4, "{finish:?}");
    let fuselage = finish
        .components
        .iter()
        .find(|c| c.component == "fuselage")
        .unwrap();
    assert!(!fuselage.in_component_mass);
    assert!(fuselage.area_m2 > 0.0);
    assert!((fuselage.mass_kg - AREAL_KG_PER_M2 * fuselage.area_m2).abs() < EXACT_KG);
    // the fuselage area is the shell of the structure distribution
    let shell = masses::fuselage_finish_area_m2(&with);
    assert!((shell.unwrap() - fuselage.area_m2).abs() < EXACT_KG);
    // wing and tails: inside their component masses
    for c in finish
        .components
        .iter()
        .filter(|c| c.component != "fuselage")
    {
        assert!(c.in_component_mass, "{c:?}");
        assert!(c.mass_kg > 0.0);
    }
    let sum: f64 = finish.components.iter().map(|c| c.mass_kg).sum();
    assert!((finish.total_kg - sum).abs() < EXACT_KG);
    // only the fuselage share is a new row; the structure shrinks by it
    assert!(
        (rb.fuselage_structure_kg - (ra.fuselage_structure_kg - fuselage.mass_kg)).abs() < EXACT_KG
    );
    assert!((rb.modelled_empty_kg - (ra.modelled_empty_kg + fuselage.mass_kg)).abs() < EXACT_KG);
    for (case_a, case_b) in ra.cases.iter().zip(&rb.cases) {
        assert!(case_b.sum_ok);
        assert!((case_a.total_kg - case_b.total_kg).abs() < EXACT_KG);
        let rows = case_b.rows.iter().filter(|r| r.kind == MassRowKind::Finish);
        assert_eq!(rows.count(), 1);
        // shell and finish have the same distribution: no CG change
        let (ca, cb) = (case_a.cg_m.unwrap(), case_b.cg_m.unwrap());
        assert!((ca[0] - cb[0]).abs() < SAME_DISTRIBUTION_M, "{ca:?} {cb:?}");
    }
    // diagnostics: one info per component, no error
    let finish_diagnostics: Vec<_> = b
        .diagnostics
        .iter()
        .filter(|d| d.check == "finish")
        .collect();
    assert_eq!(finish_diagnostics.len(), 4);
    assert!(finish_diagnostics
        .iter()
        .all(|d| d.severity == CheckSeverity::Info));
}

#[test]
fn finish_changes_no_deck_and_no_stiffness() {
    // on the lifting surfaces only: the fuselage line mass is unchanged
    // (the finish there is a part of the former structure)
    let (without, with) = with_and_without(vec![
        MassAttachment::Wing,
        MassAttachment::HorizontalTail,
        MassAttachment::VerticalTail,
    ]);
    let a = project::build(&without, "x").unwrap();
    let b = project::build(&with, "x").unwrap();
    // the finish never enters a deck: every strength, buckling and
    // per-ply result is computed from the same decks
    assert_eq!(a.decks.len(), b.decks.len());
    for (da, db) in a.decks.iter().zip(&b.decks) {
        assert_eq!(da.document, db.document, "deck {}", da.deck_name);
    }
    let options = RunOptions {
        params: project::params(&a.project),
        ..Default::default()
    };
    let runs_a = summary::run_decks(&a, &options);
    let runs_b = summary::run_decks(&b, &options);
    let model = |built, runs| {
        modes::build_model(built, runs, &ModesOptions::default()).expect("stick model")
    };
    let (ma, mb) = (model(&a, &runs_a), model(&b, &runs_b));
    assert_eq!(ma.model.beams.len(), mb.model.beams.len());
    let mut shape_changed = false;
    for (ba, bb) in ma.model.beams.iter().zip(&mb.model.beams) {
        for (sa, sb) in [
            (&ba.section_a, &bb.section_a),
            (&ba.section_b, &bb.section_b),
        ] {
            // stiffness identical: the finish carries nothing
            assert_eq!(sa.ea_n, sb.ea_n);
            assert_eq!(sa.ei_w_n_m2, sb.ei_w_n_m2);
            assert_eq!(sa.ei_v_n_m2, sb.ei_v_n_m2);
            assert_eq!(sa.gj_n_m2, sb.gj_n_m2);
            shape_changed |= (sa.mass_kg_per_m - sb.mass_kg_per_m).abs() > EXACT_KG;
        }
    }
    // the mass shape of the surfaces changes, their total does not
    assert!(shape_changed);
    let (mass_a, _) = ma.model.mass_properties().unwrap();
    let (mass_b, _) = mb.model.mass_properties().unwrap();
    assert!(
        (mass_a - mass_b).abs() < MASS_TOLERANCE_KG,
        "{mass_a} {mass_b}"
    );
    // fuselage beam masses are unchanged without a fuselage finish
    for (k, (ba, bb)) in ma.model.beams.iter().zip(&mb.model.beams).enumerate() {
        if ma.components[ba.node_a] == StickComponent::Fuselage {
            assert_eq!(
                ba.section_a.mass_kg_per_m, bb.section_a.mass_kg_per_m,
                "beam {k}"
            );
        }
    }
}

#[test]
fn fuselage_finish_in_the_stick_model_and_line_mass() {
    let (without, with) = with_and_without(vec![MassAttachment::Fuselage]);
    let a = project::build(&without, "x").unwrap();
    let b = project::build(&with, "x").unwrap();
    let options = RunOptions {
        params: project::params(&a.project),
        ..Default::default()
    };
    let runs_a = summary::run_decks(&a, &options);
    let runs_b = summary::run_decks(&b, &options);
    let ma = modes::build_model(&a, &runs_a, &ModesOptions::default()).unwrap();
    let mb = modes::build_model(&b, &runs_b, &ModesOptions::default()).unwrap();
    // the distributed fuselage mass = structure + finish = the structure
    // without finish (same distribution)
    assert!(
        (ma.fuselage_mass_kg.unwrap() - mb.fuselage_mass_kg.unwrap()).abs() < MASS_TOLERANCE_KG
    );
    let (mass_a, cg_a) = ma.model.mass_properties().unwrap();
    let (mass_b, cg_b) = mb.model.mass_properties().unwrap();
    assert!((mass_a - mass_b).abs() < MASS_TOLERANCE_KG);
    assert!((cg_a[0] - cg_b[0]).abs() < MASS_TOLERANCE_KG);
    // the line mass sums to the fuselage rows with the finish row
    let report = b.derived.mass_breakdown.as_ref().unwrap();
    let line = project::fuselage_mass::line_mass(
        &b.project,
        &b.derived,
        project::fuselage_mass::Loading::Case(0),
        false,
    )
    .unwrap();
    assert!(line
        .parts
        .iter()
        .any(|p| p.name == masses::FUSELAGE_FINISH_ROW));
    let rows: f64 = report.cases[0]
        .rows
        .iter()
        .filter(|r| r.attached_to == "fuselage" || r.attached_to == "vertical_tail")
        .map(|r| r.mass_kg)
        .sum();
    let parts: f64 = line.parts.iter().map(|p| p.mass_kg).sum();
    assert!((rows - parts).abs() < MASS_TOLERANCE_KG, "{rows} {parts}");
}

#[test]
fn finish_input_errors() {
    let (_, mut with) = with_and_without(vec![MassAttachment::Wing, MassAttachment::Wing]);
    with.mass_breakdown
        .as_mut()
        .unwrap()
        .finish
        .as_mut()
        .unwrap()
        .areal_mass_kg_per_m2 = -1.0;
    let message = format!("{:?}", project::validate(&with));
    assert!(
        message.contains("mass_breakdown.finish.areal_mass_kg_per_m2"),
        "{message}"
    );
    assert!(
        message.contains("mass_breakdown.finish.components[1]"),
        "{message}"
    );
    // a finish heavier than the component mass it is part of: error
    let (_, mut heavy) = with_and_without(vec![MassAttachment::HorizontalTail]);
    heavy
        .mass_breakdown
        .as_mut()
        .unwrap()
        .finish
        .as_mut()
        .unwrap()
        .areal_mass_kg_per_m2 = 10.0;
    let built = project::build(&heavy, "x").unwrap();
    let d: Vec<_> = built
        .diagnostics
        .iter()
        .filter(|d| d.check == "finish")
        .collect();
    assert_eq!(d.len(), 1);
    assert_eq!(d[0].severity, CheckSeverity::Error, "{d:?}");
}
