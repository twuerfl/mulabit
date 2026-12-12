//! Damage tolerance of the principal structural elements
//! (`project::damage_tolerance`, docs/PROJECT.md "Damage tolerance").

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::laminate::{Lamina, PlyCheck, PlyElastic};
use mulabit_core::project::critical::MarginCheck;
use mulabit_core::project::summary::{self, ProjectRun};
use mulabit_core::project::{self, NoGrowthStrain, Project};
use mulabit_core::tolerance::FLOAT_EXACT;
use std::path::PathBuf;

/// Relative agreement of a margin with the recomputation from the reported
/// strain [-]: the same formula on the same numbers.
const SAME_FORMULA: f64 = 1e-9;

fn legacy() -> Project {
    let path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/legacy/LEGACY_PROJECT.json");
    let text = std::fs::read_to_string(path).unwrap();
    project::from_json(&text).expect("Legacy project parses")
}

fn run(project: &Project) -> ProjectRun {
    let built = project::build(project, "test").expect("builds");
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    summary::summarize(&built, &runs, "LEGACY_PROJECT.json")
}

/// Marks the zones `pse` of the wing (and of nothing else).
fn mark_wing(project: &mut Project, pse: &[&str]) {
    let c = &mut project.components;
    for zone in &mut c.wing.layup_zones {
        zone.pse = pse.contains(&zone.name.as_str());
    }
    for tail in [&mut c.horizontal_tail] {
        for zone in tail.iter_mut().flat_map(|t| &mut t.layup_zones) {
            zone.pse = false;
        }
    }
    for zone in c.vertical_tail.iter_mut().flat_map(|t| &mut t.layup_zones) {
        zone.pse = false;
    }
    let ranges = c
        .fuselage
        .iter_mut()
        .filter_map(|f| f.structure.as_mut())
        .flat_map(|s| &mut s.ranges);
    for zone in ranges.flat_map(|r| &mut r.layup_zones) {
        zone.pse = false;
    }
}

/// Different in tension and compression, small enough to fail.
const TENSION: f64 = 100.0;
const COMPRESSION: f64 = 80.0;

fn set_limit(project: &mut Project, material: &str) {
    for ply in &mut project.laminates.as_mut().unwrap().ply_materials {
        ply.no_growth_strain = (ply.name == material).then_some(NoGrowthStrain {
            tension_microstrain: TENSION,
            compression_microstrain: COMPRESSION,
        });
    }
}

/// Only marked zones are checked, at limit load without safety factor, and
/// strength, stability and the critical margin do not change.
#[test]
fn only_the_marked_zones_are_checked_and_strength_is_untouched() {
    let mut project = legacy();
    mark_wing(&mut project, &[]);
    set_limit(&mut project, "carbon_ud");
    let without = run(&project);
    assert!(without.damage_tolerance.is_empty());

    mark_wing(&mut project, &["spar_cap"]);
    let with = run(&project);
    let [zone] = with.damage_tolerance.as_slice() else {
        panic!("{:?}", with.damage_tolerance);
    };
    assert_eq!(
        (zone.component.as_str(), zone.zone.as_str()),
        ("wing", "spar_cap")
    );
    assert_eq!(zone.ply_material.as_deref(), Some("carbon_ud"));
    let strain = zone.strain_microstrain.unwrap();
    let allowable = if strain >= 0.0 { TENSION } else { COMPRESSION };
    let rf = allowable / strain.abs();
    assert!((zone.allowable_microstrain.unwrap() - allowable).abs() < SAME_FORMULA * allowable);
    assert!((zone.margin.unwrap() - rf).abs() <= SAME_FORMULA * rf);
    assert_eq!(zone.sufficient, Some(false));

    for (a, b) in without.critical_margins.iter().zip(&with.critical_margins) {
        assert_eq!(
            (&a.critical, &a.strength, &a.stability),
            (&b.critical, &b.strength, &b.stability)
        );
        assert!(a.damage_tolerance.is_none());
        assert_eq!(b.damage_tolerance.is_some(), b.component == "wing");
    }
    let wing = &with.critical_margins[0];
    assert_eq!(
        wing.damage_tolerance.as_ref().unwrap().check,
        MarginCheck::DamageTolerance
    );
    assert!(summary::to_listing(&with).contains("Damage tolerance of the principal"));
}

/// A marked zone without a material with a no-growth strain is a warning,
/// not a silent pass.
#[test]
fn a_marked_zone_without_allowable_is_a_warning() {
    let mut project = legacy();
    mark_wing(&mut project, &["spar_web"]);
    set_limit(&mut project, "carbon_ud");
    let run = run(&project);
    assert_eq!(run.damage_tolerance.len(), 1);
    assert_eq!(run.damage_tolerance[0].margin, None);
    let notes: Vec<_> = run
        .diagnostics
        .iter()
        .filter(|d| d.check == "damage_tolerance")
        .collect();
    assert_eq!(notes.len(), 1);
    assert!(notes[0].message.contains("nicht nachgewiesen"));
}

/// Strains in the fibre directions by hand: one ply at 0 and at 90 degrees.
#[test]
fn axis_strains_of_a_single_ply() {
    let ply = |angle_deg: f64| Lamina {
        elastic: PlyElastic {
            e1_mpa: 100_000.0,
            e2_mpa: 10_000.0,
            g12_mpa: 5_000.0,
            nu12: 0.3,
        },
        strength: None,
        angle_deg,
        thickness_mm: 0.5,
    };
    // 50 N/mm on 0.5 mm: 100 MPa
    let load = [50.0, 0.0, 0.0];
    let along = PlyCheck::new(&[ply(0.0)]).unwrap().axis_strains(load)[0];
    assert!((along[0] - 1e-3).abs() < FLOAT_EXACT && (along[1] + 0.3e-3).abs() < FLOAT_EXACT);
    // transverse 100/10000, along the fibre -nu12 sigma/E1
    let across = PlyCheck::new(&[ply(90.0)]).unwrap().axis_strains(load)[0];
    assert!((across[1] - 10e-3).abs() < FLOAT_EXACT && (across[0] + 0.3e-3).abs() < FLOAT_EXACT);
}
