//! Lay-up optimizer (`project::optimizer`, docs/OPTIMIZER.md): a synthetic
//! strength-governed zone with a hand-checkable ply count, synthetic known
//! optima of a web position and of a tapered spar cap, the core-material
//! choice, fixed plies, solid or sandwich, activation of a stiffness target,
//! determinism, and the optimization of the Legacy example with all
//! constraints met in the verification run and the user decisions kept
//! (no core in a solid laminate, fixed plies, only project materials, angles 0/±45/90,
//! hinge spars fixed, web ranges).

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::input::json::{ProfilePoint, Step};
use mulabit_core::project::critical::MarginCheck;
use mulabit_core::project::optimizer::{self, Governing, Optimization, ZoneOptimization};
use mulabit_core::project::{
    self, layup, summary, CoreMaterial, MarginSetting, OptimizerSettings, PlyMaterial, Project,
    Stack, StackLayer,
};
use mulabit_core::tolerance::ROUNDING_NOISE;
use std::path::PathBuf;

/// Allowed difference between the optimized ply count and the hand
/// estimate n0/RF0 [plies]: the estimate assumes RF proportional to the
/// ply count, but the fixed longerons share the bending (one ply) and the
/// count is rounded up to whole plies (half a ply). Larger values would
/// accept a wrong sizing, smaller ones fail on the rounding.
const HAND_ESTIMATE_PLY_SLACK: f64 = 1.5;

/// The Legacy base project (tests/base_projects/README.md) with its canopy
/// cutout: the carry-through and the sill caps are constraints of the forward
/// fuselage, below 1 in the initial design; every other component holds.
fn legacy_with_cutout() -> Project {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/base_projects/legacy/LEGACY_PROJECT.json");
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

/// The same without the canopy cutout: every component holds. For the tests of
/// the optimizer mechanics that fix every zone but a few: with the cutout the
/// fixed carry-through and sill caps violate their constraints whatever
/// the free zones do, which those tests are not about (the complete
/// optimization runs with the cutout).
fn legacy() -> Project {
    let mut project = legacy_with_cutout();
    project
        .components
        .fuselage
        .as_mut()
        .unwrap()
        .cutouts
        .clear();
    project
}

/// All zone keys "<component>/<zone>" of a project.
fn zone_keys(project: &Project) -> Vec<String> {
    layup::zone_owners(project)
        .iter()
        .flat_map(|o| o.zones.iter().map(move |z| format!("{}/{}", o.key, z.name)))
        .collect()
}

/// Settings that keep every zone except `free` fixed.
fn only(project: &Project, free: &[&str], mut settings: OptimizerSettings) -> OptimizerSettings {
    settings.fixed_zones = zone_keys(project)
        .into_iter()
        .filter(|k| !free.contains(&k.as_str()))
        .collect();
    settings
}

/// One optimization at a time: the optimizer evaluates its designs and
/// buckling cuts on every core, so concurrent test threads only
/// oversubscribe the machine (serial is several times faster in wall
/// time than all tests at once).
static OPTIMIZER: std::sync::Mutex<()> = std::sync::Mutex::new(());

fn run(project: &Project) -> Optimization {
    // a failed test poisons the lock; the next optimization may still run
    let _serial = OPTIMIZER.lock().unwrap_or_else(|e| e.into_inner());
    assert!(
        project::validate(project).is_empty(),
        "{:?}",
        project::validate(project)
    );
    optimizer::optimize(project, "test.json", &mut |_| true).unwrap()
}

fn zone<'a>(o: &'a Optimization, key: &str) -> &'a ZoneOptimization {
    o.report
        .zones
        .iter()
        .find(|z| format!("{}/{}", z.component, z.zone) == key)
        .unwrap_or_else(|| panic!("zone {key}"))
}

fn ply(name: &str, angle: f64, count: u32) -> StackLayer {
    StackLayer {
        ply: Some(name.into()),
        angle_deg: Some(angle),
        count: Some(count),
        thickness_distribution: None,
        core: None,
        thickness_mm: None,
        fixed: false,
        relaxed_count: None,
    }
}

fn core(name: &str, thickness: f64) -> StackLayer {
    StackLayer {
        ply: None,
        angle_deg: None,
        count: None,
        thickness_distribution: None,
        core: Some(name.into()),
        thickness_mm: Some(thickness),
        fixed: false,
        relaxed_count: None,
    }
}

/// Ply count of the first layer of a stack.
fn first_count(project: &Project, stack: &str) -> u32 {
    layup::stack(project.laminates.as_ref().unwrap(), stack)
        .unwrap()
        .layers[0]
        .count
        .unwrap()
}

/// Synthetic case: the forward fuselage skin becomes a sandwich of a weak
/// UD (carbon UD with 1/20 of the strengths) n0 = 6 plies per face around a
/// 10 mm core, the faces linked by the symmetry rule, the core pinned
/// (min = max = 10 mm), every other zone fixed. The skin carries the
/// fuselage bending in its faces, so RF grows about linearly with the ply
/// count: the hand estimate is n = n0 / RF0.
/// Strength reduction of the synthetic ply [-]: weak enough for an
/// initial skin RF below 1 in the forward fuselage and its carry-through
/// companion, strong enough to be sized within the ply count limit.
const WEAK_STRENGTH_DIVISOR: f64 = 10.0;

fn synthetic(n0: u32) -> Project {
    let mut p = legacy();
    let laminates = p.laminates.as_mut().unwrap();
    let carbon = laminates
        .ply_materials
        .iter()
        .find(|m| m.name == "carbon_ud")
        .unwrap()
        .clone();
    let mut weak: PlyMaterial = carbon;
    weak.name = "weak_ud".into();
    weak.label = Some(format!(
        "synthetisch: carbon_ud mit 1/{WEAK_STRENGTH_DIVISOR} der Festigkeiten"
    ));
    let s = &mut weak.strength;
    for v in [
        &mut s.tension_1_mpa,
        &mut s.compression_1_mpa,
        &mut s.tension_2_mpa,
        &mut s.compression_2_mpa,
        &mut s.shear_12_mpa,
    ] {
        *v /= WEAK_STRENGTH_DIVISOR;
    }
    laminates.ply_materials.push(weak);
    laminates.stacks.push(Stack {
        name: "synthetic_skin".into(),
        label: None,
        source: None,
        layers: vec![
            ply("weak_ud", 0.0, n0),
            core("pvc_h80", 10.0),
            ply("weak_ud", 0.0, n0),
        ],
    });
    // the forward segment is derived from the first structure range
    let range = &mut p
        .components
        .fuselage
        .as_mut()
        .unwrap()
        .structure
        .as_mut()
        .unwrap()
        .ranges[0];
    let skin = &mut range.layup_zones[0];
    assert_eq!(skin.name, "skin");
    skin.stack = "synthetic_skin".into();
    let mut settings = OptimizerSettings {
        core_thickness_min_mm: 10.0,
        core_thickness_max_mm: 10.0,
        change_topology: false,
        // default 20; the shear peak between the segment ends needs more
        max_plies_per_group: 30,
        ..Default::default()
    };
    settings.rules.symmetric = true;
    p.optimizer = Some(only(&p, &["fuselage/forward/skin"], settings));
    p
}

/// Strength RF of the synthetic skin zone in a full project run.
fn skin_strength_rf(project: &Project) -> f64 {
    let built = project::build(project, "test.json").unwrap();
    let options = RunOptions {
        params: project::params(project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    // the skin zone of the forward range: the forward segment and the
    // carry-through (its companion deck, same zones and shells)
    let j = project.strength.safety_factor;
    let utilization = runs
        .iter()
        .filter(|r| r.deck.name == "forward" || r.deck.name == "carry_through")
        .flat_map(|r| r.output.sections.iter())
        .filter_map(|s| s.solution.as_ref())
        .flat_map(|s| s.segments.iter())
        .filter(|s| s.laminate == 1 && !s.connector)
        .flat_map(|s| s.utilizations().map(|(utilization, _)| utilization))
        .fold(0.0, f64::max);
    1.0 / (j * utilization)
}

#[test]
fn strength_governed_zone_gets_the_hand_checked_ply_count() {
    let n0 = 6;
    let project = synthetic(n0);
    let rf0 = skin_strength_rf(&project);
    assert!(rf0 < 1.0, "the synthetic skin is too weak at first: {rf0}");
    let result = run(&project);
    let skin = zone(&result, "fuselage/forward/skin");
    assert_eq!(skin.governing, Governing::Strength, "{skin:?}");
    assert!(skin.feasible, "{skin:?}");
    let n = first_count(&result.project, &skin.stack_optimized);
    // the faces stay symmetric (one variable)
    let stack = layup::stack(
        result.project.laminates.as_ref().unwrap(),
        &skin.stack_optimized,
    )
    .unwrap();
    assert_eq!(stack.layers[2].count, Some(n));
    assert_eq!(stack.layers[1].thickness_mm, Some(10.0));
    // hand estimate: RF proportional to the ply count (the fixed longerons
    // share the bending, hence one ply of slack)
    let estimate = f64::from(n0) / rf0;
    assert!(
        (f64::from(n) - estimate).abs() <= HAND_ESTIMATE_PLY_SLACK,
        "n = {n}, hand estimate n0/RF0 = {estimate:.2}"
    );
    // n is the smallest count with RF >= 1: independent runs at n and n-1
    let rf_n = skin_strength_rf(&result.project);
    assert!(rf_n >= 1.0, "RF({n}) = {rf_n}");
    let mut fewer = result.project.clone();
    let laminates = fewer.laminates.as_mut().unwrap();
    let s = laminates
        .stacks
        .iter_mut()
        .find(|s| s.name == skin.stack_optimized)
        .unwrap();
    s.layers[0].count = Some(n - 1);
    s.layers[2].count = Some(n - 1);
    let rf_fewer = skin_strength_rf(&fewer);
    assert!(rf_fewer < 1.0, "RF({}) = {rf_fewer}", n - 1);
    // the report shows the verified margin
    let reported = skin.strength_margin_optimized.unwrap();
    assert!(
        (reported - rf_n).abs() < ROUNDING_NOISE,
        "{reported} vs {rf_n}"
    );
    assert!(result.report.feasible == (result.report.zones.iter().all(|z| z.feasible)));
}

#[test]
fn evaluation_limit_still_reports_the_design() {
    // the limit is used up before the discrete stage: the reported design
    // is still evaluated (was: optimized mass 0.000 kg)
    let mut project = synthetic(6);
    project.optimizer.as_mut().unwrap().max_evaluations = 1;
    let result = run(&project);
    let component = result
        .report
        .components
        .iter()
        .find(|c| c.component == "fuselage/forward")
        .unwrap();
    assert!(component.mass_optimized_kg > 0.0, "{component:?}");
    let skin = zone(&result, "fuselage/forward/skin");
    assert!(skin.mass_optimized_kg > 0.0, "{skin:?}");
    assert!(result.report.mass_optimized_kg > 0.0);
    // the document fits its committed schema, also with every list that is
    // omitted when empty left out
    let schema_path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../docs/schema/mulabit-project-optimization.schema.json"
    );
    let schema: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(schema_path).unwrap()).unwrap();
    let document = serde_json::from_str(&optimizer::to_json(&result.report)).unwrap();
    let errors: Vec<String> = jsonschema::validator_for(&schema)
        .unwrap()
        .iter_errors(&document)
        .map(|e| format!("{}: {e}", e.instance_path()))
        .collect();
    assert!(errors.is_empty(), "{errors:?}");
}

/// The component of the synthetic case in a result.
fn forward(result: &Optimization) -> &optimizer::ComponentOptimization {
    let components = &result.report.components;
    let found = components
        .iter()
        .find(|c| c.component == "fuselage/forward");
    found.unwrap()
}

/// A search that ends at a limit says so; going on with it, as often as
/// needed, ends at the design of the search without that limit.
#[test]
fn limited_search_goes_on_to_the_same_design() {
    /// More calls than the synthetic case needs with one iteration each.
    const MAX_CALLS: usize = 40;
    let project = synthetic(6);
    let full = run(&project);
    assert!(full.report.converged, "{:?}", full.report.notes);
    assert!(full.report.limited_components().is_empty());
    let mut limited = project.clone();
    limited.optimizer.as_mut().unwrap().max_iterations = 1;
    let mut result = run(&limited);
    assert!(!result.report.converged);
    assert!(!forward(&result).converged);
    let (component, limits) = result.report.limited_components().remove(0);
    assert_eq!(component, "fuselage/forward");
    assert_eq!(limits, ["max_iterations = 1"]);
    let note = |n: &String| n.contains("max_iterations = 1");
    assert!(result.report.notes.iter().any(note));
    let mut calls = 0;
    while !result.report.converged {
        calls += 1;
        assert!(calls < MAX_CALLS, "{:?}", forward(&result));
        let next = optimizer::resume(&result, &mut |_| true).unwrap();
        assert!(forward(&next).evaluations > forward(&result).evaluations);
        assert_eq!(
            next.report.mass_initial_kg, result.report.mass_initial_kg,
            "the report compares with the first input"
        );
        result = next;
    }
    assert!(calls > 0);
    assert!(result.report.feasible);
    assert_eq!(
        result.report.mass_optimized_kg,
        full.report.mass_optimized_kg
    );
}

#[test]
fn analytic_and_finite_difference_sensitivities_reach_the_same_ply_count() {
    // the verification mode of the continuous stage gives the same
    // discrete design on the hand-checked strength case
    let mut project = synthetic(6);
    project.optimizer.as_mut().unwrap().sensitivities = project::SensitivityMethod::Analytic;
    let mut fd = project.clone();
    fd.optimizer.as_mut().unwrap().sensitivities = project::SensitivityMethod::FiniteDifference;
    let a = run(&project);
    let b = run(&fd);
    let count = |o: &Optimization| {
        let skin = zone(o, "fuselage/forward/skin");
        first_count(&o.project, &skin.stack_optimized)
    };
    assert_eq!(count(&a), count(&b));
    assert!(a.report.evaluations > 0 && b.report.evaluations > 0);
}

/// The dual solver of the subproblem sizes the hand-checked case like the
/// default one (interior point).
#[test]
fn dual_subproblem_reaches_the_same_ply_count() {
    let project = synthetic(6);
    let mut dual = project.clone();
    dual.optimizer.as_mut().unwrap().subproblem = project::SubproblemMethod::Dual;
    let count = |o: &Optimization| {
        let skin = zone(o, "fuselage/forward/skin");
        first_count(&o.project, &skin.stack_optimized)
    };
    let (a, b) = (run(&project), run(&dual));
    assert!(
        b.report.feasible && b.report.converged,
        "{:?}",
        b.report.notes
    );
    assert_eq!(count(&a), count(&b));
}

/// The generic start does not depend on the entered ply counts: from a far too
/// thin and a far too thick skin it ends at the design of the normal search.
#[test]
fn generic_start_is_independent_of_the_entered_plies() {
    let count = |o: &Optimization| {
        let skin = zone(o, "fuselage/forward/skin");
        first_count(&o.project, &skin.stack_optimized)
    };
    let expected = count(&run(&synthetic(6)));
    for plies in [1, 18] {
        let mut project = synthetic(plies);
        project.optimizer.as_mut().unwrap().start = project::StartDesign::Generic;
        let result = run(&project);
        assert!(result.report.feasible, "{:?}", result.report.notes);
        assert_eq!(count(&result), expected, "{plies} plies entered");
    }
}

#[test]
fn optimization_is_deterministic() {
    let project = synthetic(6);
    let a = run(&project);
    let b = run(&project);
    let strip = |o: &Optimization| {
        let mut report = o.report.clone();
        report.runtime_s = 0.0;
        for component in &mut report.components {
            component.runtime_s = 0.0;
        }
        optimizer::to_json(&report)
    };
    assert_eq!(strip(&a), strip(&b));
    assert_eq!(project::to_json(&a.project), project::to_json(&b.project));
}

/// The wing rear web alone as [2 fixed plies / 6 mm core / 2 fixed plies].
fn rear_web_with_fixed_plies(core_min_mm: f64) -> Project {
    let mut project = legacy();
    let stacks = &mut project.laminates.as_mut().unwrap().stacks;
    let rear = stacks
        .iter_mut()
        .find(|s| s.name == "wing_rear_web")
        .unwrap();
    rear.layers[0].fixed = true;
    rear.layers[2].fixed = true;
    let settings = OptimizerSettings {
        move_webs: false,
        core_thickness_min_mm: core_min_mm,
        ..Default::default()
    };
    project.optimizer = Some(only(&project, &["wing/rear_web"], settings));
    project
}

/// The rear web has margins > 2: the fixed plies stay all the same.
#[test]
fn fixed_plies_are_never_removed() {
    let result = run(&rear_web_with_fixed_plies(5.0));
    let web = zone(&result, "wing/rear_web");
    let laminates = result.project.laminates.as_ref().unwrap();
    let stack = layup::stack(laminates, &web.stack_optimized).unwrap();
    let fixed: Vec<_> = stack.layers.iter().filter(|l| l.fixed).collect();
    assert_eq!(fixed.len(), 2, "{stack:?}");
    assert!(fixed.iter().all(|l| l.count == Some(2)), "{stack:?}");
    assert!(stack.layers.first().unwrap().fixed && stack.layers.last().unwrap().fixed);
    assert!(web.mass_optimized_kg < web.mass_initial_kg);
    assert!(result.report.feasible);
}

/// Core and adhesive of the lightly loaded hinge spar weigh more than the
/// plies a solid one needs: the core goes. Without a change of the topology
/// it stays at its smallest thickness.
#[test]
fn a_sandwich_becomes_solid_where_that_is_lighter() {
    const SPAR: &str = "vertical_tail/rudder/hinge_spar";
    let mut project = legacy();
    let settings = OptimizerSettings {
        core_thickness_min_mm: 3.0,
        ..Default::default()
    };
    project.optimizer = Some(only(&project, &[SPAR], settings));
    for core in &mut project.laminates.as_mut().unwrap().core_materials {
        core.adhesive_kg_per_m2 = Some(0.5);
    }
    let core_mm = |project: &Project| {
        let result = run(project);
        assert!(result.report.feasible);
        let spar = zone(&result, SPAR);
        let laminates = result.project.laminates.as_ref().unwrap();
        let stack = layup::stack(laminates, &spar.stack_optimized).unwrap();
        (
            stack.layers.iter().find_map(|l| l.thickness_mm),
            spar.mass_optimized_kg,
        )
    };
    let (solid, solid_mass) = core_mm(&project);
    project.optimizer.as_mut().unwrap().change_topology = false;
    let (sandwich, sandwich_mass) = core_mm(&project);
    assert_eq!(solid, None);
    assert_eq!(sandwich, Some(3.0));
    assert!(solid_mass < sandwich_mass, "{solid_mass} {sandwich_mass}");
    // the construction of this zone alone held
    let settings = project.optimizer.as_mut().unwrap();
    settings.change_topology = true;
    settings.inactive_variables = vec![format!("{SPAR}/construction")];
    assert!(core_mm(&project).0.is_some());
}

/// A solid hinge spar that may get a core: the proposal and both reports name
/// it, the applied project has the core, loads and lists the zone no more.
/// Wrong entries are told.
#[test]
fn a_new_core_is_reported_and_applied() {
    const SPAR: &str = "vertical_tail/rudder/hinge_spar";
    let mut project = legacy();
    let laminates = project.laminates.as_mut().unwrap();
    let mut thin = laminates
        .ply_materials
        .iter()
        .find(|p| p.name == "glass_fabric")
        .unwrap()
        .clone();
    // two plies of 0.1 mm buckle far below RF 1
    thin.name = "thin_fabric".into();
    thin.ply_thickness_mm = 0.1;
    laminates.ply_materials.push(thin);
    laminates.stacks.push(Stack {
        name: "thin_spar".into(),
        label: None,
        source: None,
        layers: vec![ply("thin_fabric", 45.0, 2)],
    });
    let rudder = project.components.vertical_tail.as_mut().unwrap();
    let rudder = rudder.control_surfaces.iter_mut();
    let mut spars = rudder.flat_map(|c| &mut c.layup_zones);
    spars.find(|z| z.name == "hinge_spar").unwrap().stack = "thin_spar".into();
    project.optimizer = Some(only(&project, &[SPAR], OptimizerSettings::default()));
    optimizer::allow_cores(&mut project, &[SPAR.to_string()]);
    let result = run(&project);
    let [added] = &result.report.added_cores[..] else {
        panic!("{:?}", result.report.added_cores)
    };
    assert_eq!(
        (added.component.as_str(), added.zone.as_str()),
        ("vertical_tail/rudder", "hinge_spar")
    );
    let line = format!("{SPAR}: {} {} mm", added.core, added.thickness_mm);
    assert!(optimizer::report::to_listing(&result.report).contains(&line));
    assert!(optimizer::to_json(&result.report).contains("\"added_cores\""));
    let applied = project::from_json(&project::to_json(&result.project)).unwrap();
    assert!(applied.optimizer.unwrap().core_allowed_zones.is_empty());
    let stack = layup::stack(applied.laminates.as_ref().unwrap(), "thin_spar").unwrap();
    assert!(stack.layers.iter().any(|l| l.core.is_some()));

    let settings = project.optimizer.as_mut().unwrap();
    settings.core_allowed_zones = vec!["wing/nowhere".into(), "wing/box_skin".into(), SPAR.into()];
    settings.fixed_zones.push(SPAR.into());
    let errors: Vec<String> = project::validate(&project)
        .iter()
        .map(|e| e.to_string())
        .collect();
    assert_eq!(errors.len(), 3, "{errors:?}");
    for (error, text) in errors.iter().zip([
        "unbekannte Zone",
        "hat schon einen Kern",
        "ist mit fixed_zones",
    ]) {
        assert!(error.contains(text), "{error}");
    }
}

/// A component in `fixed_zones` stands for all its zones, not for its
/// control surfaces.
#[test]
fn a_component_is_fixed_as_a_whole() {
    use optimizer::selection;
    let mut project = legacy();
    project.optimizer = Some(OptimizerSettings {
        fixed_zones: vec!["wing".into(), "fuselage/rear".into()],
        ..Default::default()
    });
    assert!(project::validate(&project).is_empty());
    let catalog = selection::catalog(&project);
    let active = |component: &str| selection::component_counts(&catalog, component).0;
    assert_eq!((active("wing"), active("fuselage/rear")), (0, 0));
    assert!(active("wing/aileron") > 0 && active("fuselage/forward") > 0);
}

#[test]
fn stiffness_target_is_activated() {
    // GJ at 2 m raised above the initial 159.5 kN m^2: the nose skin must
    // stay stiff enough, one step less of a variable violates the target
    let mut project = legacy();
    let target = project
        .stiffness_targets
        .iter_mut()
        .find(|t| t.name == "wing_torsion")
        .unwrap();
    target.min_torsional_stiffness_n_m2 = Some(165_000.0);
    let settings = OptimizerSettings {
        max_iterations: 10,
        move_webs: false,
        change_topology: false,
        ..Default::default()
    };
    project.optimizer = Some(only(&project, &["wing/nose_skin"], settings));
    let result = run(&project);
    let target = result
        .report
        .stiffness_targets
        .iter()
        .find(|t| t.name == "wing_torsion")
        .unwrap();
    assert!(target.ratio_initial.unwrap() < 1.0);
    assert!(target.ratio_optimized.unwrap() >= 1.0, "{target:?}");
    let nose = zone(&result, "wing/nose_skin");
    let details = &nose.governing_detail;
    let label = Governing::Stiffness.label();
    assert!(details.iter().any(|d| d.contains(label)), "{details:?}");
    assert!(result.report.feasible);
}

/// The complete optimization of the Legacy example (every zone free,
/// webs and topology included): ~ 8 min, opt-in (docs/TESTING.md);
/// the default run checks the same properties on
/// `legacy_forward_fuselage_optimization_meets_every_constraint`.
#[test]
#[ignore = "slow: full Legacy optimize (~ 8 min), run with --include-ignored before push"]
fn legacy_optimization_meets_every_constraint() {
    meets_every_constraint(&legacy_with_cutout());
}

/// The Legacy example with its canopy cutout and only the forward
/// fuselage free (skin, longeron, sill longeron; topology included): the
/// owner whose carry-through and sill caps make the initial design
/// infeasible, and the last owner of the optimization, so the checks of
/// the complete run apply unchanged (~ 40 s instead of ~ 8 min).
#[test]
fn legacy_forward_fuselage_optimization_meets_every_constraint() {
    let mut project = legacy_with_cutout();
    let free: Vec<String> = zone_keys(&project)
        .into_iter()
        .filter(|k| k.starts_with("fuselage/forward/"))
        .collect();
    assert_eq!(free.len(), 3, "{free:?}");
    let stacks = &mut project.laminates.as_mut().unwrap().stacks;
    let skin = stacks
        .iter_mut()
        .find(|s| s.name == "fuselage_front_skin")
        .unwrap();
    skin.layers.first_mut().unwrap().fixed = true;
    skin.layers.last_mut().unwrap().fixed = true;
    let free: Vec<&str> = free.iter().map(String::as_str).collect();
    project.optimizer = Some(only(&project, &free, OptimizerSettings::default()));
    meets_every_constraint(&project);
}

/// The checks of a complete optimization of the Legacy example with its
/// canopy cutout: feasible from an infeasible start, every constraint of
/// the verification run met, the reported margins those of an
/// independent run, the user decisions kept.
fn meets_every_constraint(project: &Project) {
    let result = run(project);
    let report = &result.report;
    // the initial design is not feasible (carry-through, sill caps): the
    // optimizer must reach every constraint, adding mass where needed
    assert!(report.feasible, "{:?}", report.notes);
    // the verification run is a complete `project run` of the proposal
    // (the carry-through included: its margins are constraints of the
    // forward fuselage)
    let run = &result.verification;
    for component in &run.components {
        if let Some(g) = &component.governing {
            assert!(g.sufficient, "{} RF {:?}", component.name, g.margin);
        }
    }
    for zone in &run.buckling.zones {
        assert_ne!(
            zone.sufficient,
            Some(false),
            "{}/{}",
            zone.component,
            zone.zone
        );
    }
    for target in &run.stiffness_targets {
        assert!(target.ratio.unwrap() >= 1.0, "{}", target.name);
    }
    for surface in &run.control_surfaces {
        if let Some(rf) = surface.min_reserve_factor() {
            assert!(rf >= 1.0, "{}", surface.name);
        }
    }
    // every zone is feasible and says what governs it; the components
    // whose initial strength is sufficient get lighter (a moved web shifts
    // wall length between zones, so only per component); the others
    // (carry-through, sill caps) may need mass
    for zone in &report.zones {
        assert!(zone.feasible, "{}/{}", zone.component, zone.zone);
    }
    for component in report.components.iter().filter(|c| {
        // every zone of the component sufficient initially (the wing
        // box skin carries the carry-through floor: below 1)
        report
            .zones
            .iter()
            .filter(|z| z.component == c.component)
            .all(|z| {
                z.strength_margin_initial.is_none_or(|rf| rf >= 1.0)
                    && z.buckling_margin_initial.is_none_or(|rf| rf >= 1.0)
            })
    }) {
        assert!(
            component.mass_optimized_kg <= component.mass_initial_kg + 1e-9,
            "{}",
            component.component
        );
    }
    assert_eq!(report.margin_kind, "rf");
    constraints_match_the_evaluation(&result);
    // the proposal is a valid project
    assert!(project::validate(&result.project).is_empty());
    assert_eq!(project.strength.margin, MarginSetting::Rf);
    user_decisions_are_kept(project, &result);
}

/// Allowed difference between a margin of the optimizer and the same
/// margin of an independent run of the proposal [-]: both come from the
/// same deterministic analysis, only the summation order may differ.
const MARGIN_MATCH: f64 = 1e-9;

/// Every margin the run evaluates is a constraint of the optimizer
/// (docs/OPTIMIZER.md "Constraints"): an independent `project run` of the
/// proposal has the same smallest margin as the report (section RF of
/// every deck incl. the carry-through and its floor, buckling and per-ply
/// zones, control surfaces); the last owner (the forward fuselage with
/// the carry-through, evaluated with every other final design) saw
/// exactly its margins of that run.
fn constraints_match_the_evaluation(result: &Optimization) {
    let project = &result.project;
    let evaluated = |project: &Project| {
        let built = project::build(project, "test.json").unwrap();
        let options = RunOptions {
            params: project::params(project),
            ..Default::default()
        };
        let runs = summary::run_decks(&built, &options);
        summary::summarize(&built, &runs, "test.json")
    };
    let run = evaluated(project);
    let component_rf = |run: &summary::ProjectRun, name: &str| {
        run.components
            .iter()
            .find(|c| c.name == name)
            .and_then(|c| c.governing.as_ref())
            .and_then(|g| g.margin)
    };
    let zone_rfs = |run: &summary::ProjectRun, owners: &[&str]| -> Vec<f64> {
        let buckling = run
            .buckling
            .zones
            .iter()
            .filter(|z| owners.contains(&z.component.as_str()))
            .filter_map(|z| z.margin);
        let plies = run
            .ply_strength
            .zones
            .iter()
            .filter(|z| owners.contains(&z.component.as_str()))
            .filter_map(|z| z.margin);
        buckling.chain(plies).collect()
    };
    // the zones of the carry-through deck belong to the forward owner
    // (companion deck; the report names them after the forward zones)
    let all_owners: Vec<&str> = result
        .report
        .components
        .iter()
        .map(|c| c.component.as_str())
        .chain(["fuselage/carry_through"])
        .collect();
    let rerun_min = run
        .components
        .iter()
        .filter_map(|c| c.governing.as_ref().and_then(|g| g.margin))
        .chain(
            run.control_surfaces
                .iter()
                .filter_map(|s| s.min_reserve_factor()),
        )
        .chain(zone_rfs(&run, &all_owners))
        .fold(f64::INFINITY, f64::min);
    let report_min = result
        .report
        .components
        .iter()
        .filter_map(|c| c.strength_margin_optimized)
        .chain(result.report.zones.iter().flat_map(|z| {
            [z.strength_margin_optimized, z.buckling_margin_optimized]
                .into_iter()
                .flatten()
        }))
        .fold(f64::INFINITY, f64::min);
    assert!(
        (rerun_min - report_min).abs() <= MARGIN_MATCH,
        "re-evaluated {rerun_min} reported {report_min}"
    );
    assert_eq!(result.report.feasible, rerun_min >= 1.0, "{rerun_min}");
    // the last owner: its constraints are the re-evaluated margins, as the last
    // check of the load update saw them (loads and neighbours of the proposal)
    let forward = result
        .report
        .components
        .iter()
        .find(|c| c.component == "fuselage/forward")
        .unwrap();
    let mut decks = vec![component_rf(&run, "forward")];
    decks.push(component_rf(&run, "carry_through"));
    let forward_min = decks
        .into_iter()
        .flatten()
        .chain(zone_rfs(
            &run,
            &["fuselage/forward", "fuselage/carry_through"],
        ))
        .fold(f64::INFINITY, f64::min);
    let constraint = forward.constraint_margin_optimized.unwrap();
    assert!(
        (forward_min - constraint).abs() <= MARGIN_MATCH,
        "forward: re-evaluated {forward_min}, optimizer {constraint}"
    );
}

/// The user decisions of docs/OPTIMIZER.md on a whole optimization: no
/// core in a solid laminate, fixed plies kept, only the project's ply and
/// core materials (the material lists are unchanged), added angles only
/// 0/±45/90°, control-surface hinge spars (their structure) unchanged,
/// every web within its range and the main spar within ± the spar range.
fn user_decisions_are_kept(project: &Project, result: &Optimization) {
    let before = project.laminates.as_ref().unwrap();
    let after = result.project.laminates.as_ref().unwrap();
    assert_eq!(before.ply_materials, after.ply_materials);
    assert_eq!(before.core_materials, after.core_materials);
    let has_core = |s: &Stack| s.layers.iter().any(|l| l.core.is_some());
    for zone in &result.report.zones {
        let s0 = layup::stack(before, &zone.stack_initial).unwrap();
        let s1 = layup::stack(after, &zone.stack_optimized).unwrap();
        let fixed = |s: &Stack| -> Vec<StackLayer> {
            s.layers.iter().filter(|l| l.fixed).cloned().collect()
        };
        let text = format!(
            "{}/{}: {} -> {}",
            zone.component, zone.zone, zone.layup_initial, zone.layup_optimized
        );
        assert!(has_core(s0) || !has_core(s1), "{text}");
        assert_eq!(fixed(s0), fixed(s1), "{text}");
        for layer in &s1.layers {
            if let Some(ply) = &layer.ply {
                assert!(before.ply_materials.iter().any(|m| &m.name == ply));
                let angle = layer.angle_deg.unwrap_or(0.0);
                let original = s0
                    .layers
                    .iter()
                    .any(|l| l.ply.as_ref() == Some(ply) && l.angle_deg.unwrap_or(0.0) == angle);
                assert!(
                    original || [0.0, 45.0, -45.0, 90.0].contains(&angle),
                    "{}/{}: {ply} {angle}°",
                    zone.component,
                    zone.zone
                );
            }
            if let Some(core) = &layer.core {
                assert!(before.core_materials.iter().any(|m| &m.name == core));
            }
        }
    }
    let surfaces = |p: &Project| -> Vec<Vec<Step>> {
        p.components
            .control_surface_lists()
            .into_iter()
            .flat_map(|(_, list)| list.iter().map(|s| s.structure.clone()))
            .collect()
    };
    assert_eq!(surfaces(project), surfaces(&result.project));
    let range = OptimizerSettings::default().spar_position_range_pct;
    for web in &result.report.webs {
        assert!(!web.component.contains('/'), "control surface web moved");
        assert!(
            web.position_optimized_pct >= web.lower_pct - 1e-9
                && web.position_optimized_pct <= web.upper_pct + 1e-9,
            "{web:?}"
        );
        if web.main_spar {
            assert!((web.position_optimized_pct - web.position_initial_pct).abs() <= range + 1e-9);
        }
    }
}

#[test]
fn settings_are_validated() {
    let mut project = legacy();
    project.optimizer = Some(OptimizerSettings {
        core_thickness_step_mm: 0.0,
        core_thickness_min_mm: 5.0,
        core_thickness_max_mm: 4.0,
        fixed_zones: vec!["wing/nowhere".into()],
        ..Default::default()
    });
    let errors: Vec<String> = project::validate(&project)
        .iter()
        .map(|e| e.to_string())
        .collect();
    let text = errors.join("\n");
    assert!(text.contains("optimizer.core_thickness_step_mm"), "{text}");
    assert!(text.contains("optimizer.core_thickness_max_mm"), "{text}");
    assert!(text.contains("optimizer.fixed_zones[0]"), "{text}");
}

#[test]
fn optimizer_settings_round_trip_through_the_project_json() {
    let mut project = legacy();
    let mut settings = OptimizerSettings::default();
    settings.rules.balanced = true;
    settings.rules.max_ply_drop = Some(3);
    // off unless given, and then not written
    assert!(!settings.confirm_all_neighbours);
    project.optimizer = Some(settings.clone());
    assert!(!project::to_json(&project).contains("confirm_all_neighbours"));
    settings.confirm_all_neighbours = true;
    project.optimizer = Some(settings);
    let text = project::to_json(&project);
    let back = project::from_json(&text).unwrap();
    assert_eq!(back.optimizer, project.optimizer);
    // the relaxed count of the continuous stage is never written
    assert!(!text.contains("relaxed_count"));
}

/// Symmetric NACA four-digit contour (closed trailing edge), relative
/// thickness `thickness`, `n` cosine-spaced intervals per side, from the
/// trailing edge over the upper side to the nose and back [% chord].
fn naca_symmetric(thickness: f64, n: usize) -> Vec<ProfilePoint> {
    let half = |x: f64| {
        5.0 * thickness
            * (0.2969 * x.sqrt() - 0.1260 * x - 0.3516 * x * x + 0.2843 * x.powi(3)
                - 0.1036 * x.powi(4))
    };
    // rounded to the card format (6 implied decimals)
    let round = |v: f64| (v * 1e4).round() / 1e4 + 0.0;
    let point = |x: f64, y: f64| ProfilePoint {
        x_pct: round(100.0 * x),
        y_pct: round(100.0 * y),
        normal_angle_rad: None,
    };
    let mut points = Vec::new();
    for i in 0..=n {
        let x = 0.5 * (1.0 + (std::f64::consts::PI * i as f64 / n as f64).cos());
        points.push(point(x, half(x)));
    }
    for i in 1..=n {
        let x = 0.5 * (1.0 - (std::f64::consts::PI * i as f64 / n as f64).cos());
        points.push(point(x, -half(x)));
    }
    points
}

/// Upper position of web `number` of the wing [% chord].
fn wing_web_pct(project: &Project, number: i64) -> f64 {
    project
        .components
        .wing
        .structure
        .iter()
        .find_map(|s| match s {
            Step::Webs(w) => w
                .webs
                .iter()
                .find(|w| w.number == number)
                .map(|w| w.upper_chord_pct),
            _ => None,
        })
        .unwrap()
}

/// Strength factor of the synthetic thin UD ply across the fibres and in
/// shear [-]: large, so that only the fibre stress (bending) sizes the
/// cap and the cap count follows 1/h at the spar position.
const MATRIX_STRENGTH_FACTOR: f64 = 20.0;

/// A thin UD ply (carbon UD with 0.05 mm plies, half the fibre strengths,
/// matrix and shear strengths × [`MATRIX_STRENGTH_FACTOR`]): the count
/// resolves the cap thickness finely, and only bending sizes it.
fn thin_ud(project: &Project) -> PlyMaterial {
    let mut ply = project
        .laminates
        .as_ref()
        .unwrap()
        .ply_materials
        .iter()
        .find(|m| m.name == "carbon_ud")
        .unwrap()
        .clone();
    ply.name = "thin_ud".into();
    ply.label = Some("synthetisch: carbon_ud, 0.05 mm, nur Faserbruch maßgebend".into());
    ply.ply_thickness_mm = 0.05;
    let s = &mut ply.strength;
    s.tension_1_mpa /= 2.0;
    s.compression_1_mpa /= 2.0;
    for v in [
        &mut s.tension_2_mpa,
        &mut s.compression_2_mpa,
        &mut s.shear_12_mpa,
    ] {
        *v *= MATRIX_STRENGTH_FACTOR;
    }
    ply
}

/// The synthetic web-position wing: a symmetric NACA 0015 profile, the
/// main spar (and the cap strip boundaries) at `spar_pct`, a cap of `n0`
/// thin UD plies (strength governed by the fibre stress), the nose skin
/// with the box-skin stack (the chordwise split of the skin does not
/// change the mass), no stiffness targets; only the cap and the spar web
/// free.
fn web_position_project(spar_pct: f64, n0: u32, move_webs: bool) -> Project {
    let mut p = legacy();
    for step in &mut p.components.wing.structure {
        match step {
            Step::Profile(profile) => profile.points = naca_symmetric(0.15, 30),
            Step::Webs(w) => {
                for web in &mut w.webs {
                    if web.number == 1 {
                        web.upper_chord_pct = spar_pct;
                        web.lower_chord_pct = spar_pct;
                    }
                }
            }
            Step::Partition(partition) => {
                for section in &mut partition.sections {
                    if section.chord_pct == 30.0 {
                        section.chord_pct = spar_pct;
                    }
                }
            }
            _ => {}
        }
    }
    let ply = thin_ud(&p);
    let laminates = p.laminates.as_mut().unwrap();
    laminates.ply_materials.push(ply);
    laminates.stacks.push(Stack {
        name: "test_cap".into(),
        label: None,
        source: None,
        layers: vec![ply_layer("thin_ud", 0.0, n0)],
    });
    for zone in &mut p.components.wing.layup_zones {
        match zone.name.as_str() {
            "spar_cap" => {
                zone.stack = "test_cap".into();
            }
            "nose_skin" => {
                zone.stack = "wing_box_skin".into();
            }
            _ => {}
        }
    }
    p.stiffness_targets.clear();
    p.optimizer = Some(only(
        &p,
        &["wing/spar_cap", "wing/spar_web"],
        OptimizerSettings {
            taper: false,
            change_topology: false,
            move_webs,
            max_plies_per_group: 1000,
            ..Default::default()
        },
    ));
    p
}

/// Spar positions of the enumeration [% chord] (input 34 % ± 5 %).
const ENUMERATED_SPAR_PCT: [f64; 6] = [29.0, 31.0, 33.0, 35.0, 37.0, 39.0];
/// Mass tolerance against the enumerated optimum [-]. The mass is flat
/// between 35 and 39 % chord (0.5 %), and the discrete search does not leave
/// such a branch (known limit, docs/ROADMAP.md).
const FLAT_BRANCH_MASS_RATIO: f64 = 0.006;

/// Synthetic known optimum of a web position: the wing optimized with
/// fixed spar positions over the spar range (enumeration) gives the
/// lightest position; the optimizer with the spar position free, started
/// beside the optimum, reaches that mass to the flatness of the optimum (its
/// position is not determined any better). The geometry follows the proposal
/// (web and cap strip boundaries).
#[test]
fn main_spar_reaches_the_enumerated_optimum() {
    let start_pct = 33.0;
    let n0 = 200;
    let wing_mass = |o: &Optimization| {
        o.report
            .components
            .iter()
            .find(|c| c.component == "wing")
            .unwrap()
            .mass_optimized_kg
    };
    let (best_pct, best_kg) = ENUMERATED_SPAR_PCT
        .iter()
        .map(|&pct| {
            let o = run(&web_position_project(pct, n0, false));
            assert!(o.report.feasible, "{pct} %: {:?}", o.report.notes);
            (pct, wing_mass(&o))
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap();
    let result = run(&web_position_project(start_pct, n0, true));
    assert!(result.report.feasible, "{:?}", result.report.notes);
    let web = result
        .report
        .webs
        .iter()
        .find(|w| w.component == "wing" && w.main_spar)
        .expect("main spar variable");
    assert_eq!(web.position_initial_pct, start_pct);
    assert_eq!(web.lower_pct, start_pct - 5.0);
    assert_eq!(web.upper_pct, start_pct + 5.0);
    let mass = wing_mass(&result);
    assert!(
        mass <= best_kg * (1.0 + FLAT_BRANCH_MASS_RATIO),
        "{mass} kg at {} %, enumeration {best_kg} kg at {best_pct} %: {:?}",
        web.position_optimized_pct,
        web.governing_detail
    );
}

fn ply_layer(name: &str, angle: f64, count: u32) -> StackLayer {
    ply(name, angle, count)
}

/// Per computed wing station the smallest RF over the strength points of
/// every wing zone and the buckling panels (full project run).
fn station_rf(project: &Project) -> Vec<(f64, f64)> {
    let built = project::build(project, "test.json").unwrap();
    let options = RunOptions {
        params: project::params(project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    let j = project.strength.safety_factor;
    let wing = runs.iter().find(|r| r.deck.name == "wing").unwrap();
    let mut stations: Vec<(f64, f64)> = Vec::new();
    let mut add = |y: f64, rf: f64| match stations
        .iter_mut()
        .find(|(s, _)| (s - y).abs() < STATION_MATCH_M)
    {
        Some(entry) => entry.1 = entry.1.min(rf),
        None => stations.push((y, rf)),
    };
    for section in &wing.output.sections {
        let Some(solution) = &section.solution else {
            continue;
        };
        for segment in solution.segments.iter().filter(|s| !s.connector) {
            // the check sees the ends and the largest value between them
            for u in [
                segment.utilization_start,
                segment.utilization_end,
                segment.utilization_between,
            ]
            .into_iter()
            .flatten()
            .filter(|u| *u > 0.0)
            {
                add(section.position_m, 1.0 / (j * u));
            }
        }
    }
    let run = summary::summarize(&built, &runs, "test.json");
    for panel in run.buckling.panels.iter().filter(|p| p.component == "wing") {
        let Some(lambda) = panel.load_factor.filter(|l| *l > 0.0) else {
            continue;
        };
        let rf = match panel.criterion {
            project::buckling::Criterion::Ultimate => lambda / j,
            project::buckling::Criterion::Limit => lambda,
        };
        add(panel.station_m, rf);
    }
    stations.sort_by(|a, b| a.0.total_cmp(&b.0));
    stations
}

/// Two station positions closer than this are the same station [m]
/// (station positions are copied, not computed).
const STATION_MATCH_M: f64 = 1e-6;

/// Synthetic known optimum of a tapered spar cap: the Legacy wing with
/// only the cap free (no webs, no topology, no stiffness targets). The
/// sections of the statically determinate wing are independent, so the
/// optimum is the smallest ply count per station with RF >= 1 at that
/// station, unless a taper rule (thinner outboard, at most 4 plies per
/// station) or the smallest cap (1 ply) holds it.
#[test]
fn tapered_cap_reaches_the_station_minimum() {
    let mut p = legacy();
    p.stiffness_targets.clear();
    p.optimizer = Some(only(
        &p,
        &["wing/spar_cap"],
        OptimizerSettings {
            move_webs: false,
            change_topology: false,
            ..Default::default()
        },
    ));
    let result = run(&p);
    assert!(result.report.feasible, "{:?}", result.report.notes);
    let taper = result
        .report
        .tapers
        .iter()
        .find(|t| t.component == "wing" && t.zone == "spar_cap")
        .expect("cap taper");
    assert_eq!(taper.distribution, 1);
    let n = &taper.plies_optimized;
    let max_drop = OptimizerSettings::default().max_plies_dropped_per_station;
    let minimum = 1;
    for s in 1..n.len() {
        assert!(n[s] <= n[s - 1], "thicker outboard at {s}: {n:?}");
        assert!(n[s - 1] - n[s] <= max_drop, "drop at {s}: {n:?}");
    }
    assert!(n.iter().all(|c| *c >= minimum), "{n:?}");
    let cap = zone(&result, "wing/spar_cap");
    assert!(cap.mass_optimized_kg < cap.mass_initial_kg);
    // every station holds with n, and one ply less violates a constraint
    // at that station unless a rule forbids it
    let with = station_rf(&result.project);
    for (y, rf) in &with {
        assert!(*rf >= 1.0, "RF {rf} at y = {y}");
    }
    let t = taper.ply_thickness_mm;
    // beyond the tip: the value of the last station
    let half_span = OUTSIDE_SPAN_M;
    // RF per station with one ply less at the stations `drop`
    let station_rf_without = |drop: &dyn Fn(usize) -> bool| {
        let value = |y_m: f64, value: f64| mulabit_core::input::json::SpanValue { y_m, value };
        let mut points: Vec<mulabit_core::input::json::SpanValue> = taper
            .stations_m
            .iter()
            .zip(n)
            .enumerate()
            .map(|(s, (y, c))| {
                let plies = f64::from(*c) - if drop(s) { 1.0 } else { 0.0 };
                value(*y, plies.max(0.0) * t)
            })
            .collect();
        points.insert(0, value(0.0, points[0].value));
        points.push(value(half_span, points.last().unwrap().value));
        let mut fewer = result.project.clone();
        for step in &mut fewer.components.wing.structure {
            if let Step::LinearDistributions(d) = step {
                d.distributions[0] = points;
                break;
            }
        }
        station_rf(&fewer)
    };
    // all at once first; a station that holds then is tried alone: less cap
    // everywhere else moves the shear centre and with it the torsion
    let without = station_rf_without(&|_| true);
    let mut held = 0;
    for (s, y) in taper.stations_m.iter().enumerate() {
        let allowed = n[s] > minimum
            && (s + 1 == n.len() || n[s] > n[s + 1])
            && (s == 0 || n[s - 1] - (n[s] - 1) <= max_drop);
        if !allowed {
            continue;
        }
        let at = |stations: &[(f64, f64)]| {
            stations
                .iter()
                .find(|(p, _)| (p - y).abs() < STATION_MATCH_M)
                .map(|(_, rf)| *rf)
                .unwrap()
        };
        let mut rf = at(&without);
        if rf >= 1.0 {
            rf = at(&station_rf_without(&|k| k == s));
        }
        assert!(
            rf < 1.0,
            "y = {y}: {} plies hold with RF {rf}: {n:?}; {:?}; {:?}",
            n[s] - 1,
            taper.governing_detail,
            result
                .report
                .components
                .iter()
                .find(|c| c.component == "wing")
        );
        held += 1;
    }
    assert!(
        held > 0,
        "no station is strength- or buckling-governed: {n:?}"
    );
}

/// A lighter core of the project replaces the input core where the
/// margins allow; a fixed core stays.
#[test]
fn core_material_changes_only_within_the_project_cores() {
    let mut p = legacy();
    let laminates = p.laminates.as_mut().unwrap();
    let mut h60: CoreMaterial = laminates
        .core_materials
        .iter()
        .find(|c| c.name == "pvc_h80")
        .unwrap()
        .clone();
    h60.name = "pvc_h60".into();
    h60.label = Some("synthetisch: PVC 60 kg/m³ (Werte ~ 0,7 × H80)".into());
    h60.density_kg_per_m3 = 60.0;
    for v in [
        &mut h60.shear_modulus_xz_mpa,
        &mut h60.shear_modulus_yz_mpa,
        &mut h60.e_in_plane_mpa,
        &mut h60.g_in_plane_mpa,
    ] {
        *v *= 0.7;
    }
    h60.shear_strength_xz_mpa = h60.shear_strength_xz_mpa.map(|v| 0.7 * v);
    h60.shear_strength_yz_mpa = h60.shear_strength_yz_mpa.map(|v| 0.7 * v);
    h60.compressive_strength_mpa = h60.compressive_strength_mpa.map(|v| 0.7 * v);
    h60.e_through_thickness_mpa = h60.e_through_thickness_mpa.map(|v| 0.7 * v);
    laminates.core_materials.push(h60);
    let settings = OptimizerSettings {
        move_webs: false,
        ..Default::default()
    };
    let stacks = &mut p.laminates.as_mut().unwrap().stacks;
    let rear = stacks
        .iter_mut()
        .find(|s| s.name == "wing_rear_web")
        .unwrap();
    rear.layers[0].fixed = true;
    rear.layers[2].fixed = true;
    p.optimizer = Some(only(&p, &["wing/rear_web"], settings.clone()));
    let result = run(&p);
    let web = zone(&result, "wing/rear_web");
    let stack = layup::stack(
        result.project.laminates.as_ref().unwrap(),
        &web.stack_optimized,
    )
    .unwrap();
    let core = stack.layers.iter().find_map(|l| l.core.clone()).unwrap();
    assert_eq!(core, "pvc_h60", "{}", web.layup_optimized);
    assert!(web.mass_optimized_kg < web.mass_initial_kg);
    assert!(result.report.feasible, "{:?}", result.report.notes);
    // a fixed core stays as it is
    let mut q = p.clone();
    let stacks = &mut q.laminates.as_mut().unwrap().stacks;
    let rear = stacks
        .iter_mut()
        .find(|s| s.name == "wing_rear_web")
        .unwrap();
    rear.layers[1].fixed = true;
    let result = run(&q);
    let web = zone(&result, "wing/rear_web");
    assert!(
        web.layup_optimized.contains("pvc_h80"),
        "{}",
        web.layup_optimized
    );
    assert!(!web.layup_optimized.contains("pvc_h60"));
}

/// A span position beyond every wing station [m] (the last LIVT point of
/// the test distribution).
const OUTSIDE_SPAN_M: f64 = 100.0;

#[test]
fn selection_ids_are_listed_validated_and_round_trip() {
    use optimizer::selection::{self, SelectionKind};
    let mut project = legacy();
    let catalog = selection::catalog(&project);
    let entry = |id: &str| {
        catalog
            .iter()
            .find(|e| e.id == id)
            .unwrap_or_else(|| panic!("{id} not in the catalog"))
    };
    assert_eq!(entry("wing/spar_cap/plies/1").kind, SelectionKind::Plies);
    assert_eq!(entry("wing/spar_cap/taper/3").kind, SelectionKind::Taper);
    assert!(entry("wing/box_skin/core_thickness/3").active());
    // a single core material in the project: no material choice
    assert!(!entry("wing/box_skin/core_material/3").active());
    assert!(entry("wing/box_skin/topology").active());
    assert!(entry("wing/web/1").main_spar && entry("wing/web/1").active());
    assert!(!entry("wing/web/2").main_spar);
    // hinge spar: the position never, its lay-up like any zone
    let hinge = entry("wing/aileron/web/1");
    assert!(hinge.hinge_spar() && !hinge.active());
    assert!(entry("wing/aileron/hinge_spar/core_thickness/2").active());
    // the flap zones are design variables like the aileron's
    assert!(entry("wing/flap/web/1").hinge_spar());
    for id in [
        "wing/flap/skin/plies/1",
        "wing/flap/skin/core_thickness/3",
        "wing/flap/skin/topology",
        "wing/flap/hinge_spar/plies/1",
        "wing/flap/hinge_spar/core_thickness/2",
    ] {
        assert!(entry(id).active(), "{id}");
    }
    assert_eq!(
        selection::component_counts(&catalog, "wing/aileron"),
        (
            catalog
                .iter()
                .filter(|e| e.component == "wing/aileron" && e.active())
                .count(),
            catalog
                .iter()
                .filter(|e| e.component == "wing/aileron" && !e.hinge_spar())
                .count()
        )
    );
    // every id of the catalog is accepted; unknown ids and hinge-spar
    // positions are errors
    project.optimizer = Some(OptimizerSettings {
        inactive_variables: catalog
            .iter()
            .filter(|e| !e.hinge_spar())
            .map(|e| e.id.clone())
            .collect(),
        ..Default::default()
    });
    assert!(project::validate(&project).is_empty());
    assert!(selection::catalog(&project).iter().all(|e| !e.active()));
    project.optimizer = Some(OptimizerSettings {
        inactive_variables: vec![
            "wing/spar_cap/plies/9".into(),
            "wing/aileron/web/1".into(),
            "wing/spar_cap/plies/1".into(),
        ],
        ..Default::default()
    });
    let text = project::validate(&project)
        .iter()
        .map(|e| e.to_string())
        .collect::<Vec<_>>()
        .join("\n");
    assert!(text.contains("optimizer.inactive_variables[0]"), "{text}");
    assert!(text.contains("unbekannte Entwurfsvariable"), "{text}");
    assert!(text.contains("optimizer.inactive_variables[1]"), "{text}");
    assert!(text.contains("Scharnierholm"), "{text}");
    assert!(!text.contains("inactive_variables[2]"), "{text}");
    // round trip; an empty list is not written (absent = all active)
    project.optimizer = Some(OptimizerSettings {
        inactive_variables: vec!["wing/web/2".into(), "wing/spar_cap/plies/1".into()],
        ..Default::default()
    });
    let back = project::from_json(&project::to_json(&project)).unwrap();
    assert_eq!(back.optimizer, project.optimizer);
    project.optimizer = Some(OptimizerSettings::default());
    assert!(!project::to_json(&project).contains("inactive_variables"));
    let absent = project::from_json(&project::to_json(&project)).unwrap();
    assert!(absent.optimizer.unwrap().inactive_variables.is_empty());
}

#[test]
fn inactive_variables_keep_their_input_value() {
    // the rear web alone drops to its minimum lay-up (core 6 -> 2 mm,
    // fixed_plies_are_never_removed); with its core thickness and
    // its outer ply group deselected both keep their input value, and the
    // deselected rear-web position stays
    let mut project = legacy();
    let mut settings = only(&project, &["wing/rear_web"], OptimizerSettings::default());
    settings.inactive_variables = vec![
        "wing/rear_web/plies/1".into(),
        "wing/rear_web/core_thickness/2".into(),
        "wing/web/2".into(),
    ];
    project.optimizer = Some(settings);
    let result = run(&project);
    let web = zone(&result, "wing/rear_web");
    let stack = layup::stack(
        result.project.laminates.as_ref().unwrap(),
        &web.stack_optimized,
    )
    .unwrap();
    assert_eq!(stack.layers[0].ply.as_deref(), Some("glass_fabric_light"));
    assert_eq!(stack.layers[0].count, Some(2), "{stack:?}");
    assert_eq!(stack.layers[1].thickness_mm, Some(6.0), "{stack:?}");
    assert!(result.report.webs.is_empty(), "{:?}", result.report.webs);
    assert_eq!(wing_web_pct(&result.project, 2), wing_web_pct(&project, 2));
    let wing = result
        .report
        .components
        .iter()
        .find(|c| c.component == "wing")
        .unwrap();
    assert!(wing.selection_active > 0 && wing.selection_active < wing.selection_total);
    // a component without an active variable is only recomputed
    let tail = result
        .report
        .components
        .iter()
        .find(|c| c.component == "horizontal_tail")
        .unwrap();
    assert_eq!((tail.selection_active, tail.variables), (0, 0));
    assert!(result
        .report
        .notes
        .iter()
        .any(|n| n.starts_with("horizontal_tail: keine aktiven Entwurfsvariablen")));
    assert_eq!(tail.mass_optimized_kg, tail.mass_initial_kg);
    assert!(result.report.feasible);
}

/// Strength of the synthetic second data set relative to the base values
/// [-]: low enough that the weak skin needs more plies in it.
const SECOND_SET_STRENGTH: f64 = 0.7;

fn scaled(s: &project::PlyStrengths, factor: f64) -> project::PlyStrengths {
    project::PlyStrengths {
        tension_1_mpa: s.tension_1_mpa * factor,
        compression_1_mpa: s.compression_1_mpa * factor,
        tension_2_mpa: s.tension_2_mpa * factor,
        compression_2_mpa: s.compression_2_mpa * factor,
        shear_12_mpa: s.shear_12_mpa * factor,
    }
}

#[test]
fn constraints_hold_in_every_environment() {
    // base values and a weaker set: the result is that of a project with
    // the weaker values as its only ones
    let mut base = synthetic(6);
    // the base set alone needs 20 plies, the default limit
    base.optimizer.as_mut().unwrap().max_plies_per_group = 40;
    let mut weaker = base.clone();
    for p in &mut weaker.laminates.as_mut().unwrap().ply_materials {
        p.strength = scaled(&p.strength, SECOND_SET_STRENGTH);
    }
    let mut both = base.clone();
    let laminates = both.laminates.as_mut().unwrap();
    for p in &mut laminates.ply_materials {
        p.conditions.push(project::PlyCondition {
            condition: "second".into(),
            temperature_c: 70.0,
            moisture: project::MoistureState::Wet,
            source: "synthetic".into(),
            e1_mpa: p.e1_mpa,
            e2_mpa: p.e2_mpa,
            g12_mpa: p.g12_mpa,
            nu12: p.nu12,
            strength: scaled(&p.strength, SECOND_SET_STRENGTH),
        });
    }
    for c in &mut laminates.core_materials {
        c.conditions.push(project::CoreCondition {
            condition: "second".into(),
            temperature_c: 70.0,
            moisture: project::MoistureState::Wet,
            source: "synthetic".into(),
            shear_modulus_xz_mpa: c.shear_modulus_xz_mpa,
            shear_modulus_yz_mpa: c.shear_modulus_yz_mpa,
            e_in_plane_mpa: c.e_in_plane_mpa,
            g_in_plane_mpa: c.g_in_plane_mpa,
            shear_strength_xz_mpa: c.shear_strength_xz_mpa,
            shear_strength_yz_mpa: c.shear_strength_yz_mpa,
            compressive_strength_mpa: c.compressive_strength_mpa,
            e_through_thickness_mpa: c.e_through_thickness_mpa,
        });
    }
    for (name, condition) in [("base", "rt_dry"), ("weak", "second")] {
        both.environments.push(project::Environment {
            name: name.into(),
            condition: condition.into(),
            zones: Vec::new(),
            load_cases: None,
        });
    }
    let count = |o: &Optimization| {
        let skin = zone(o, "fuselage/forward/skin");
        first_count(&o.project, &skin.stack_optimized)
    };
    let (a, b, c) = (run(&base), run(&weaker), run(&both));
    // (the fixed zones do not all hold with the weaker values)
    for result in [&a, &b, &c] {
        let rf = zone(result, "fuselage/forward/skin").strength_margin_optimized;
        assert!(rf.unwrap() >= 1.0, "{rf:?}");
    }
    assert!(count(&a) < count(&b), "{} {}", count(&a), count(&b));
    assert_eq!(count(&c), count(&b));
    let rf = zone(&c, "fuselage/forward/skin").strength_margin_optimized;
    assert_eq!(
        rf,
        zone(&b, "fuselage/forward/skin").strength_margin_optimized
    );
    // the applied project keeps its environments and data sets
    assert_eq!(c.project.environments.len(), 2);
    let plies = &c.project.laminates.as_ref().unwrap().ply_materials;
    assert!(plies.iter().all(|p| p.conditions.len() == 1));
}

/// A check left out is no constraint: without the strength checks the
/// strength-governed skin gets lighter than with them; the report names the
/// margins left out, and they are the ones of the zone.
#[test]
fn a_check_left_out_is_reported_but_no_constraint() {
    let project = synthetic(6);
    let with = run(&project);
    assert!(with.report.excluded_checks.is_empty());
    let mut reduced = project.clone();
    reduced.optimizer.as_mut().unwrap().excluded_checks =
        vec![MarginCheck::SectionStrength, MarginCheck::PlyStrength];
    let without = run(&reduced);
    let key = "fuselage/forward/skin";
    let (a, b) = (zone(&with, key), zone(&without, key));
    assert!(b.mass_optimized_kg < a.mass_optimized_kg);
    let left_out: Vec<_> = without
        .report
        .excluded_checks
        .iter()
        .filter(|e| e.component == "fuselage/forward" && e.zone.as_deref() == Some("skin"))
        .collect();
    let smallest = left_out
        .iter()
        .filter_map(|e| e.margin_optimized)
        .reduce(f64::min);
    assert_eq!(smallest, b.strength_margin_optimized);
    assert!(left_out.iter().any(|e| !e.sufficient), "{left_out:?}");
}
