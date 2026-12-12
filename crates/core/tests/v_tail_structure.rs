//! Structure checks and optimizer on a project with a V-tail: buckling,
//! ply strength, stiffness targets, lay-up optimization of the
//! ruddervator. Synthetic project (tests/common/v_tail_project.rs).

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::project::modes::StickComponent;
use mulabit_core::project::{
    self, optimizer, summary, HorizontalSurfaceRole, OptimizerSettings, Project,
};
use serde_json::json;

#[path = "common/v_tail_project.rs"]
mod v_tail_project;
use v_tail_project::v_tail_json;

const DIHEDRAL_DEG: f64 = 35.0;
/// Two ways to the same number [-]: round-off.
const EXACT: f64 = 1e-9;
/// Station of the GJ target [m] and the required value [N m^2].
const GJ_STATION_M: f64 = 0.6;
const GJ_MIN: f64 = 8_000.0;
/// Tip deflection allowed [m].
const DEFLECTION_MAX_M: f64 = 0.02;

fn v_tail_project() -> Project {
    let mut p = v_tail_json(DIHEDRAL_DEG);
    p["stiffness_targets"] = json!([
        {"name": "tip", "component": "horizontal_tail", "kind": "tip_deflection",
         "max_deflection_m": DEFLECTION_MAX_M},
        {"name": "gj", "component": "horizontal_tail", "kind": "torsional_stiffness",
         "station_m": GJ_STATION_M, "min_torsional_stiffness_n_m2": GJ_MIN}
    ]);
    project::from_json(&p.to_string()).unwrap()
}

fn evaluate(project: &Project) -> summary::ProjectRun {
    let built = project::build(project, "v_tail_structure.json").unwrap();
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    summary::summarize(&built, &runs, "v_tail_structure.json")
}

#[test]
fn buckling_ply_strength_and_stiffness_targets() {
    let run = evaluate(&v_tail_project());
    for component in ["horizontal_tail", "horizontal_tail/ruddervator"] {
        // smallest margin of each check: the combined pitch and yaw
        // control of AC 23-9 5f
        let buckling: Vec<_> = run
            .buckling
            .zones
            .iter()
            .filter(|z| z.component == component && z.margin.is_some())
            .collect();
        let plies: Vec<_> = run
            .ply_strength
            .zones
            .iter()
            .filter(|z| z.component == component && z.margin.is_some())
            .collect();
        assert!(!buckling.is_empty() && !plies.is_empty(), "{component}");
        let buckling = buckling
            .iter()
            .map(|z| (z.margin.unwrap(), z.load_case_title.as_deref().unwrap()))
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .unwrap();
        let plies = plies
            .iter()
            .map(|z| (z.margin.unwrap(), z.load_case_title.as_deref().unwrap()))
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .unwrap();
        for (margin, title) in [buckling, plies] {
            assert!(margin.is_finite() && margin > 0.0);
            assert!(title.starts_with("5f"), "{component}: {title}");
        }
    }

    // GJ of the target = GJ of the stick model (both linear between the
    // computed sections)
    let target = |name: &str| run.stiffness_targets.iter().find(|t| t.name == name);
    let gj = target("gj").unwrap().value.unwrap();
    let modes = run.modes.as_ref().unwrap();
    assert_eq!(modes.horizontal_surface_role, HorizontalSurfaceRole::VTail);
    let from_modes = modes
        .beam_sections
        .iter()
        .find_map(|beam| {
            let [a, b] = beam.nodes.map(|n| &modes.nodes[n]);
            let (ya, yb) = (a.station_m, b.station_m);
            let inside = a.component == StickComponent::HorizontalTail
                && b.component == StickComponent::HorizontalTail
                && a.position_m[1] >= 0.0
                && b.position_m[1] >= 0.0
                && ya.min(yb) <= GJ_STATION_M
                && GJ_STATION_M <= ya.max(yb)
                && ya != yb;
            inside.then(|| {
                let t = (GJ_STATION_M - ya) / (yb - ya);
                (1.0 - t) * beam.sections[0].gj_n_m2 + t * beam.sections[1].gj_n_m2
            })
        })
        .unwrap();
    assert!((gj / from_modes - 1.0).abs() < EXACT, "{gj} {from_modes}");
    assert!((target("gj").unwrap().ratio.unwrap() - gj / GJ_MIN).abs() < EXACT);
    let tip = target("tip").unwrap();
    assert!((tip.ratio.unwrap() - DEFLECTION_MAX_M / tip.value.unwrap()).abs() < EXACT);
    assert!(tip.load_case.as_deref().unwrap().starts_with("5f"));
    assert!(summary::to_listing(&run).contains(" V-tail: F_H = "));
}

#[test]
fn optimizer_on_the_ruddervator() {
    let mut project = v_tail_project();
    let keep = "horizontal_tail/ruddervator/";
    let mut fixed: Vec<String> = Vec::new();
    for entry in optimizer::selection::catalog(&project) {
        for key in ["/plies/", "/taper/", "/core_thickness/", "/topology"] {
            if let Some((zone, _)) = entry.id.split_once(key) {
                if !entry.id.starts_with(keep) && !fixed.iter().any(|z| z == zone) {
                    fixed.push(zone.to_string());
                }
            }
        }
    }
    project.optimizer = Some(OptimizerSettings {
        fixed_zones: fixed,
        move_webs: false,
        ..Default::default()
    });
    let result = optimizer::optimize(&project, "v_tail_structure.json", &mut |_| true).unwrap();
    let component = result
        .report
        .components
        .iter()
        .find(|c| c.component == "horizontal_tail/ruddervator")
        .unwrap();
    assert!(component.mass_optimized_kg < component.mass_initial_kg);
    assert!(component.constraint_margin_optimized.unwrap() >= 1.0);
    // the verification run is a full run of the V-tail project
    assert_eq!(
        result.project.horizontal_surface_role(),
        HorizontalSurfaceRole::VTail
    );
    for zone in &result.verification.buckling.zones {
        if zone.component == "horizontal_tail/ruddervator" {
            assert!(zone.margin.is_none_or(|m| m >= 1.0), "{}", zone.zone);
        }
    }
}
