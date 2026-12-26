//! Per-ply strength check of the project (`project::ply_strength`,
//! docs/PROJECT.md "Lay-up"): first-ply failure of every lamina in its
//! material axes, on the Legacy project.

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::laminate::PlyCheck;
use mulabit_core::project::layup::{self, SCHI_FAILURE_CRITERION};
use mulabit_core::project::{self, summary};
use mulabit_core::tolerance::FLOAT_EXACT;
use std::path::PathBuf;

/// Relative agreement of the reported margin with the recomputation from
/// the reported membrane load [-]: the same formula on the same numbers.
const SAME_FORMULA: f64 = 1e-9;

/// The same margin of a ply and of the section [-]: in pure shear both are
/// equal but for the rounding of the smeared values.
const EQUAL_IN_PURE_SHEAR: f64 = 1e-6;

#[test]
fn legacy_plies_are_checked_at_every_station() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/base_projects/legacy/LEGACY_PROJECT.json");
    let built = project::load(&path).expect("Legacy project loads");
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    let run = summary::summarize(&built, &runs, "LEGACY_PROJECT.json");
    let report = &run.ply_strength;
    assert_eq!(report.criterion, "tsai_hill");
    // every wing station of the deck with a solution has a governing ply
    let wing = runs.iter().find(|r| r.deck.name == "wing").unwrap();
    let computed = wing
        .output
        .sections
        .iter()
        .filter(|s| s.solution.is_some())
        .count();
    let wing_stations: Vec<_> = report
        .stations
        .iter()
        .filter(|s| s.component == "wing")
        .collect();
    assert_eq!(wing_stations.len(), computed);
    let j = built.project.strength.safety_factor;
    let laminates = built.project.laminates.as_ref().unwrap();
    let owners = layup::zone_owners(&built.project);
    for station in &report.stations {
        let margin = station.margin.expect("every Legacy station is loaded");
        assert!(station.section_margin.is_some(), "{station:?}");
        // the reported margin follows from the reported load and ply
        let owner = owners.iter().find(|o| o.key == station.component).unwrap();
        let zone = owner
            .zones
            .iter()
            .find(|z| Some(&z.name) == station.zone.as_ref())
            .unwrap();
        let stack = layup::stack(laminates, &zone.stack).unwrap();
        let distributions = layup::linear_distributions(owner.structure);
        let laminas: Vec<_> =
            layup::stack_laminas(laminates, stack, &distributions, station.station_m)
                .unwrap()
                .into_iter()
                .map(|(l, _)| l)
                .collect();
        let check = PlyCheck::new(&laminas).unwrap();
        let load = [
            station.nx_n_per_mm.unwrap(),
            0.0,
            station.nxy_n_per_mm.unwrap(),
        ];
        let (layer, index) = check.governing(load, SCHI_FAILURE_CRITERION).unwrap();
        assert_eq!(Some(layer + 1), station.layer, "{station:?}");
        let rf = 1.0 / index / j;
        assert!(
            (rf - margin).abs() <= SAME_FORMULA * rf,
            "{rf} vs {station:?}"
        );
        assert!((station.load_factor.unwrap() / j - margin).abs() < FLOAT_EXACT * margin.max(1.0));
    }
    // the smeared check of the section analysis does not see the ply
    // interaction but combines its normal and shear utilization
    // conservatively (sqrt(JN^2 + JT^2)): on the Legacy every ply margin
    // is at least the section margin of its station
    for s in &report.stations {
        assert!(
            s.margin.unwrap() >= s.section_margin.unwrap() * (1.0 - EQUAL_IN_PURE_SHEAR),
            "{s:?}"
        );
    }
    // governing zone of the wing: root box skin
    let wing_zone = report
        .zones
        .iter()
        .filter(|z| z.component == "wing" && z.margin.is_some())
        .min_by(|a, b| a.margin.unwrap().total_cmp(&b.margin.unwrap()))
        .unwrap();
    assert_eq!(wing_zone.zone, "box_skin");
    // diagnostics: one per owner
    let checks = run
        .diagnostics
        .iter()
        .filter(|d| d.check == "ply_strength")
        .count();
    let mut owners_seen: Vec<&str> = report
        .stations
        .iter()
        .map(|s| s.component.as_str())
        .collect();
    owners_seen.dedup();
    assert_eq!(checks, owners_seen.len());
    // the listing block
    let text = summary::to_listing(&run);
    assert!(text.contains("Per-ply strength"), "{text}");
}
