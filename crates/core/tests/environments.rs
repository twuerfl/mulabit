//! Material data sets per environment (docs/PROJECT.md "Material data per
//! condition"). The data sets are synthetic: factors on the base values of
//! the example, no material data.

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::project::{
    self, environment, layup, summary, Built, CoreCondition, Environment, MoistureState,
    PlyCondition, PlyStrengths, Project, ZoneCondition,
};

/// Factors of the synthetic sets on moduli and strengths.
const HOT_WET: (f64, f64) = (0.7, 0.6);
const HOT_DRY: (f64, f64) = (0.9, 0.8);

fn example() -> Project {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/base_projects/legacy/LEGACY_PROJECT.json"
    );
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn with_sets() -> Project {
    let mut project = example();
    let laminates = project.laminates.as_mut().unwrap();
    for (name, (stiffness, strength)) in [("hot_wet", HOT_WET), ("hot_dry", HOT_DRY)] {
        let moisture = if name == "hot_wet" {
            MoistureState::Wet
        } else {
            MoistureState::Dry
        };
        for p in &mut laminates.ply_materials {
            let s = p.strength;
            p.conditions.push(PlyCondition {
                condition: name.into(),
                temperature_c: 70.0,
                moisture,
                source: "synthetic".into(),
                e1_mpa: p.e1_mpa * stiffness,
                e2_mpa: p.e2_mpa * stiffness,
                g12_mpa: p.g12_mpa * stiffness,
                nu12: p.nu12,
                strength: PlyStrengths {
                    tension_1_mpa: s.tension_1_mpa * strength,
                    compression_1_mpa: s.compression_1_mpa * strength,
                    tension_2_mpa: s.tension_2_mpa * strength,
                    compression_2_mpa: s.compression_2_mpa * strength,
                    shear_12_mpa: s.shear_12_mpa * strength,
                },
            });
        }
        for c in &mut laminates.core_materials {
            c.conditions.push(CoreCondition {
                condition: name.into(),
                temperature_c: 70.0,
                moisture,
                source: "synthetic".into(),
                shear_modulus_xz_mpa: c.shear_modulus_xz_mpa * stiffness,
                shear_modulus_yz_mpa: c.shear_modulus_yz_mpa * stiffness,
                e_in_plane_mpa: c.e_in_plane_mpa * stiffness,
                g_in_plane_mpa: c.g_in_plane_mpa * stiffness,
                shear_strength_mpa: c.shear_strength_mpa.map(|v| v * strength),
                compressive_strength_mpa: c.compressive_strength_mpa.map(|v| v * strength),
                e_through_thickness_mpa: c.e_through_thickness_mpa.map(|v| v * stiffness),
            });
        }
    }
    project
}

fn environment(name: &str, condition: &str) -> Environment {
    Environment {
        name: name.into(),
        condition: condition.into(),
        zones: Vec::new(),
        load_cases: None,
    }
}

fn run(project: &Project) -> (Built, summary::ProjectRun) {
    let errors = project::validate(project);
    assert!(errors.is_empty(), "{errors:?}");
    let built = project::build(project, "t").unwrap();
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    let document = summary::summarize(&built, &runs, "t");
    (built, document)
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-3 * b.abs()
}

/// Two wing zones that share a ply material.
fn two_wing_zones(project: &Project) -> (String, String) {
    let laminates = project.laminates.as_ref().unwrap();
    let plies = |stack: &str| -> Vec<String> {
        layup::stack(laminates, stack)
            .unwrap()
            .layers
            .iter()
            .filter_map(|l| l.ply.clone())
            .collect()
    };
    let zones = &project.components.wing.layup_zones;
    for a in zones {
        for b in zones {
            if a.name != b.name && plies(&a.stack).iter().any(|p| plies(&b.stack).contains(p)) {
                return (a.name.clone(), b.name.clone());
            }
        }
    }
    panic!("the example has wing zones with a common ply material");
}

#[test]
fn sets_without_environments_change_nothing() {
    let (_, plain) = run(&example());
    let (_, with) = run(&with_sets());
    assert_eq!(summary::to_json(&plain), summary::to_json(&with));
    assert!(plain.environments.is_empty());
    let info: Vec<_> = plain
        .diagnostics
        .iter()
        .filter(|d| d.check == "environments")
        .collect();
    assert_eq!(info.len(), 1);
    assert!(info[0].message.contains("rt_dry"));
    let json = summary::to_json(&plain);
    assert!(!json.contains("\"environment\":") && !json.contains("\"environments\":"));
}

#[test]
fn one_rt_dry_environment_gives_the_margins_of_the_plain_run() {
    let (_, plain) = run(&example());
    let mut project = with_sets();
    project.environments = vec![environment("RT", "rt_dry")];
    let (built, rt) = run(&project);
    assert_eq!(plain.components.len(), rt.components.len());
    for (a, b) in plain.critical_margins.iter().zip(&rt.critical_margins) {
        assert_eq!(a.component, b.component);
        let value = |m: &mulabit_core::project::critical::ComponentMargins| {
            m.critical.as_ref().map(|m| m.margin)
        };
        assert_eq!(value(a), value(b));
        assert!(b
            .critical
            .iter()
            .all(|m| m.environment.as_deref() == Some("RT")));
    }
    // the project as entered keeps its data sets
    assert_eq!(built.input_project().environments.len(), 1);
    assert!(built
        .input_project()
        .laminates
        .as_ref()
        .unwrap()
        .ply_materials
        .iter()
        .all(|p| p.conditions.len() == 2));
}

#[test]
fn the_zone_decides_the_set() {
    let mut project = with_sets();
    let (a, b) = two_wing_zones(&project);
    let env = Environment {
        zones: vec![ZoneCondition {
            component: "wing".into(),
            zone: a.clone(),
            condition: "hot_dry".into(),
        }],
        ..environment("mixed", "hot_wet")
    };
    project.environments = vec![env.clone()];
    assert!(project::validate(&project).is_empty());
    let at = environment::at_environment(&project, &env, "environments[0]").unwrap();
    let base = layup::zone_reports(&project);
    let mixed = layup::zone_reports(&at);
    assert_eq!(base.len(), mixed.len());
    for (x, y) in base.iter().zip(&mixed) {
        assert_eq!((&x.component, &x.zone), (&y.component, &y.zone));
        let hot_dry = x.component == "wing" && x.zone == a;
        let factor = if hot_dry { HOT_DRY.0 } else { HOT_WET.0 };
        // every modulus scales, so A scales
        assert!(
            close(y.abd.a_n_per_mm[0][0], factor * x.abd.a_n_per_mm[0][0]),
            "{} {}",
            x.component,
            x.zone
        );
        assert_eq!(x.thickness_mm, y.thickness_mm);
        assert_eq!(x.areal_mass_kg_per_m2, y.areal_mass_kg_per_m2);
        assert_eq!(
            x.minimum.as_ref().map(|m| m.fulfilled),
            y.minimum.as_ref().map(|m| m.fulfilled),
            "the minimum lay-up follows the names of the copies"
        );
    }
    let name = |zone: &str| {
        let zones = &at.components.wing.layup_zones;
        let zone = zones.iter().find(|z| z.name == zone).unwrap();
        zone.stack.clone()
    };
    assert_ne!(name(&a), name(&b));
}

#[test]
fn a_missing_set_is_an_error_with_material_set_and_zone() {
    let mut project = with_sets();
    let zone = project.components.wing.layup_zones[0].clone();
    let laminates = project.laminates.as_mut().unwrap();
    let stack = layup::stack(laminates, &zone.stack).unwrap();
    let name = stack.layers.iter().find_map(|l| l.ply.clone()).unwrap();
    let index = layup::ply_index(laminates, &name).unwrap();
    laminates.ply_materials[index]
        .conditions
        .retain(|c| c.condition != "hot_wet");
    project.environments = vec![environment("HW", "hot_wet")];
    for text in [
        mulabit_core::input::json::InputErrors(project::validate(&project)).to_string(),
        project::build(&project, "t").unwrap_err().to_string(),
    ] {
        assert!(text.contains(&name), "{text}");
        assert!(text.contains("hot_wet"), "{text}");
        assert!(
            text.contains(&format!("„{}“ von wing", zone.name)),
            "{text}"
        );
    }
    // the set that exists is fine
    project.environments = vec![environment("HD", "hot_dry")];
    assert!(project::validate(&project).is_empty());
}

#[test]
fn margins_are_the_envelope_and_buckling_uses_the_moduli_of_the_set() {
    let mut project = with_sets();
    project.environments = vec![environment("RT", "rt_dry"), environment("HW", "hot_wet")];
    let (built, both) = run(&project);
    assert_eq!(both.environments.len(), 2);
    for (k, c) in both.critical_margins.iter().enumerate() {
        let of = |e: usize| {
            both.environments[e].critical_margins[k]
                .critical
                .as_ref()
                .map(|m| m.margin)
        };
        let Some(m) = &c.critical else { continue };
        let smallest = of(0).unwrap().min(of(1).unwrap());
        assert_eq!(m.margin, smallest, "{}", c.component);
        let name = m.environment.as_deref().unwrap();
        assert_eq!(name, if of(1) < of(0) { "HW" } else { "RT" });
    }
    assert!(both.critical_margins.iter().any(|c| c
        .critical
        .as_ref()
        .and_then(|m| m.environment.as_deref())
        == Some("HW")));
    // every modulus x 0.7 at the same loads: the stresses stay, so the
    // buckling factor of a panel scales with the moduli
    let others = environment::run_others(&built);
    let hot = summary::summarize(others[0].0, &others[0].1, "t");
    let mut compared = 0;
    for z in both
        .buckling
        .zones
        .iter()
        .filter(|z| z.component == "wing/aileron" || z.component == "wing")
    {
        let h = hot
            .buckling
            .zones
            .iter()
            .find(|h| h.component == z.component && h.zone == z.zone)
            .unwrap();
        if let (Some(a), Some(b)) = (z.load_factor, h.load_factor) {
            assert!(
                close(b, HOT_WET.0 * a),
                "{} {}: {a} {b}",
                z.component,
                z.zone
            );
            compared += 1;
        }
    }
    assert!(compared > 0);
    // listing and stiffness
    let text = summary::to_listing(&both);
    assert!(text.contains("environment HW"), "{text}");
    let gj = |r: &summary::EnvironmentResult| {
        r.stiffness_targets
            .iter()
            .filter_map(|t| t.ratio)
            .reduce(f64::min)
    };
    if let (Some(rt), Some(hw)) = (gj(&both.environments[0]), gj(&both.environments[1])) {
        assert!(hw < rt);
    }
}

#[test]
fn load_cases_restrict_an_environment() {
    let mut project = with_sets();
    let title = project.load_cases.wing.first().map(|c| c.title.clone());
    let (_, plain) = run(&project);
    let generated = plain.generated_load_cases.as_ref();
    let wanted = title.unwrap_or_else(|| {
        let cases = &generated.expect("generated cases").cases;
        cases[0].title.clone()
    });
    project.environments = vec![
        environment("RT", "rt_dry"),
        Environment {
            load_cases: Some(vec![wanted.clone()]),
            ..environment("HW", "hot_wet")
        },
    ];
    let (built, document) = run(&project);
    let hot = &built.environments.as_ref().unwrap().others[0];
    assert!(hot.loads.wing.iter().all(|c| c.title == wanted));
    assert!(hot.loads.wing.len() < built.loads.wing.len());
    // a component without a case is not evaluated, its deck still runs
    let result = &document.environments[1];
    assert!(!result.not_evaluated.is_empty());
    for c in &result.critical_margins {
        assert!(!result.not_evaluated.contains(&c.component) || c.critical.is_none());
    }
    assert_eq!(hot.decks.len(), built.decks.len());
    let wing = result
        .critical_margins
        .iter()
        .find(|c| c.component == "wing")
        .unwrap();
    assert_eq!(
        wing.critical
            .as_ref()
            .unwrap()
            .load_case_title
            .as_deref()
            .map(str::trim),
        Some(wanted.trim())
    );
    // cases no environment covers are reported
    let mut open = project.clone();
    open.environments.remove(0);
    let built = project::build(&open, "t").unwrap();
    assert!(built
        .diagnostics
        .iter()
        .any(|d| d.check == "environments" && d.message.contains("in keiner Umgebung")));
    // an unknown case is an error
    open.environments[0].load_cases = Some(vec!["99.999".into()]);
    let error = project::build(&open, "t").unwrap_err().to_string();
    assert!(error.contains("99.999"), "{error}");
}

#[test]
fn invalid_environments_and_sets_are_rejected() {
    let text = |p: &Project| -> String {
        project::validate(p)
            .iter()
            .map(|e| format!("{e}\n"))
            .collect()
    };
    let mut twice = with_sets();
    twice.environments = vec![environment("A", "rt_dry"), environment("A", "hot_wet")];
    assert!(text(&twice).contains("environments[1].name"));
    let mut zone = with_sets();
    zone.environments = vec![Environment {
        zones: vec![ZoneCondition {
            component: "wing".into(),
            zone: "no such zone".into(),
            condition: "hot_wet".into(),
        }],
        ..environment("A", "rt_dry")
    }];
    assert!(text(&zone).contains("no such zone"));
    let mut incomplete = with_sets();
    let laminates = incomplete.laminates.as_mut().unwrap();
    laminates.ply_materials[0].conditions[0].e1_mpa = 0.0;
    laminates.ply_materials[0].conditions[1].condition = "rt_dry".into();
    let errors = text(&incomplete);
    assert!(
        errors.contains("ply_materials[0].conditions[0].e1_mpa"),
        "{errors}"
    );
    assert!(
        errors.contains("ply_materials[0].conditions[1].condition"),
        "{errors}"
    );
}

#[test]
fn json_round_trip_keeps_the_sets() {
    let mut project = with_sets();
    project.environments = vec![environment("HW", "hot_wet")];
    let again = project::from_json(&project::to_json(&project)).unwrap();
    assert_eq!(project.laminates, again.laminates);
    assert_eq!(project.environments, again.environments);
}

#[test]
fn run_documents_with_environments_fit_the_committed_schema() {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../docs/schema/mulabit-project-run.schema.json"
    );
    let schema: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    let validator = jsonschema::validator_for(&schema).unwrap();
    // optional fields once absent, once given
    let mut project = with_sets();
    project.environments = vec![
        environment("RT", "rt_dry"),
        Environment {
            load_cases: Some(vec!["23.349".into()]),
            zones: vec![ZoneCondition {
                component: "wing".into(),
                zone: "rear_web".into(),
                condition: "hot_dry".into(),
            }],
            ..environment("HW", "hot_wet")
        },
    ];
    let (_, document) = run(&project);
    let value = serde_json::from_str(&summary::to_json(&document)).unwrap();
    // only the parts that depend on the environments: the document itself,
    // the envelope and the results per environment
    let errors: Vec<String> = validator
        .iter_errors(&value)
        .filter(|e| {
            let path = e.instance_path().to_string();
            path.is_empty()
                || path.starts_with("/environments")
                || path.starts_with("/critical_margins")
        })
        .map(|e| e.to_string())
        .collect();
    assert!(errors.is_empty(), "{errors:?}");
}
