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

/// The margin of a zone comes from all its stations, also where another zone
/// governs. The rear web of the wing governs at no station; its margin
/// recomputed from the section output: N_x and N_xy [N/mm] of every load case
/// at both ends of its segments, from the stresses and flows under the envelope
/// loads times the ratios of the loads (the section takes MD with the opposite
/// sign of MT).
#[test]
fn zone_that_never_governs_a_station_has_its_margin() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/base_projects/legacy/LEGACY_PROJECT.json");
    let built = project::load(&path).expect("Legacy project loads");
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    let report = mulabit_core::project::ply_strength::evaluate(&built, &runs);
    let of_wing = |zone: &str| {
        let mut zones = report.zones.iter();
        let zone = zones.find(|z| z.component == "wing" && z.zone == zone);
        zone.unwrap().clone()
    };
    let governs = |zone: &str| {
        let mut stations = report.stations.iter().filter(|s| s.component == "wing");
        stations.any(|s| s.zone.as_deref() == Some(zone))
    };
    let web = of_wing("rear_web");
    assert!(!governs("rear_web") && governs("box_skin"));

    let laminates = built.project.laminates.as_ref().unwrap();
    let owners = layup::zone_owners(&built.project);
    let owner = owners.iter().find(|o| o.key == "wing").unwrap();
    let zone = owner.zones.iter().find(|z| z.name == "rear_web").unwrap();
    let stack = layup::stack(laminates, &zone.stack).unwrap();
    let distributions = layup::linear_distributions(owner.structure);
    let wing = runs.iter().find(|r| r.deck.name == "wing").unwrap();
    let (mut largest, mut station) = (0.0_f64, 0.0);
    for section in &wing.output.sections {
        let Some(solution) = &section.solution else {
            continue;
        };
        let laminas = layup::stack_laminas(laminates, stack, &distributions, section.position_m);
        let layers: Vec<_> = laminas.unwrap().into_iter().map(|(l, _)| l).collect();
        let check = PlyCheck::new(&layers).unwrap();
        let env = &section.loads;
        for s in &solution.segments {
            if s.connector || i64::from(s.laminate) != zone.shell {
                continue;
            }
            for case in &section.load_case_loads {
                let bending = case.bending_moment_n_m / env.bending_moment_x_n_m;
                let shear = case.shear_force_n / env.shear_force_n;
                let torsion = -case.torsion_moment_n_m / env.torsion_moment_n_m;
                for (sigma, flow) in [
                    (s.sigma_start_n_per_cm2, s.shear_flow_start_n_per_cm),
                    (s.sigma_end_n_per_cm2, s.shear_flow_end_n_per_cm),
                ] {
                    let nx = bending * sigma * s.thickness_cm / 10.0;
                    let nxy = (shear * flow + torsion * s.torsion_flow_n_per_cm) / 10.0;
                    for sign in [1.0, -1.0] {
                        let load = [nx, 0.0, sign * nxy];
                        let index = check.governing(load, SCHI_FAILURE_CRITERION);
                        if index.is_some_and(|(_, index)| index > largest) {
                            (largest, station) = (index.unwrap().1, section.position_m);
                        }
                    }
                }
            }
        }
    }
    let rf = 1.0 / largest / built.project.strength.safety_factor;
    assert!(
        (web.margin.unwrap() / rf - 1.0).abs() < SAME_FORMULA,
        "{rf} {web:?}"
    );
    assert_eq!(web.station_m, Some(station));
    // the smallest zone margin is the smallest station margin
    let least = |margins: Vec<Option<f64>>| margins.into_iter().flatten().reduce(f64::min);
    let zones = report.zones.iter().filter(|z| z.component == "wing");
    let stations = report.stations.iter().filter(|s| s.component == "wing");
    assert_eq!(
        least(zones.map(|z| z.margin).collect()),
        least(stations.map(|s| s.margin).collect())
    );
}
