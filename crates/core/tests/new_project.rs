//! A new project from a scaled template (`project::new_project`).

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::input::json::Step;
use mulabit_core::project::checks::{CheckDiagnostic, CheckSeverity};
use mulabit_core::project::masses::mass_case_sum_kg;
use mulabit_core::project::new_project::{
    create, scaled_note, EnteredValues, Quantity, StartValues, Template, OCCUPANT_ITEMS,
};
use mulabit_core::project::{
    self, new_project, summary, Built, LiftingSurface, MassCategory, Project,
};
use serde_json::Value;
use std::collections::BTreeSet;

fn start(template: Template, span_ratio: f64, mass_ratio: f64) -> StartValues {
    let (span, mass) = (template.span_m(), template.take_off_mass_kg());
    let (span, mass) = if (span_ratio, mass_ratio) == (1.0, 1.0) {
        (span, mass)
    } else {
        (
            (span * span_ratio * 100.0).round() / 100.0,
            (mass * mass_ratio).round(),
        )
    };
    let mut values = StartValues::preset(template, span, mass);
    values.name = "Neues Flugzeug".into();
    values.file_stem = "neu 1".into();
    values
}

fn created(values: &StartValues) -> Project {
    create(values).unwrap_or_else(|e| panic!("{values:?}: {:#?}", e.0))
}

fn built(project: &Project) -> Built {
    project::build(project, "new.json").unwrap_or_else(|e| panic!("{:#?}", e.0))
}

/// Step types the `structure` lists of the project take.
const STRUCTURE_STEPS: [&str; 7] = [
    "profile",
    "linear_distributions",
    "shell",
    "webs",
    "partition",
    "wing_sections",
    "deflection",
];

/// The keys whose value can be a number.
struct NumericKeys<'a> {
    types: &'a Value,
    seen: BTreeSet<(String, String)>,
    keys: BTreeSet<String>,
}

impl NumericKeys<'_> {
    fn walk(&mut self, schema: &Value, key: &str) {
        let step = schema.pointer("/properties/type/const");
        if step.is_some_and(|s| !STRUCTURE_STEPS.contains(&s.as_str().unwrap())) {
            return;
        }
        let is_number = |t: &Value| t == "number" || t == "integer";
        let number = match &schema["type"] {
            Value::Array(types) => types.iter().any(is_number),
            one => is_number(one),
        };
        if number {
            self.keys.insert(key.to_string());
        }
        if let Some(reference) = schema["$ref"].as_str() {
            let name = reference.rsplit('/').next().unwrap();
            if self.seen.insert((name.to_string(), key.to_string())) {
                let types = self.types;
                self.walk(&types[name], key);
            }
        }
        for list in ["anyOf", "oneOf", "allOf", "prefixItems"] {
            for part in schema[list].as_array().into_iter().flatten() {
                self.walk(part, key);
            }
        }
        for inner in ["items", "additionalProperties"] {
            if schema[inner].is_object() {
                self.walk(&schema[inner], key);
            }
        }
        for (name, property) in schema["properties"].as_object().into_iter().flatten() {
            // the kept polars are dropped, not scaled
            if name != "polar_cache" {
                self.walk(property, name);
            }
        }
    }
}

/// A new number of the model fails this test until it is said how it scales.
#[test]
fn every_number_has_a_quantity() {
    let schema = project::schema_value();
    let mut numeric = NumericKeys {
        types: &schema["$defs"],
        seen: BTreeSet::new(),
        keys: BTreeSet::new(),
    };
    numeric.walk(&schema, "");
    let listed: Vec<String> = (new_project::QUANTITIES.iter())
        .flat_map(|(_, keys)| keys.split_whitespace().map(str::to_string))
        .collect();
    let set: BTreeSet<String> = listed.iter().cloned().collect();
    assert_eq!(listed.len(), set.len(), "a key is listed twice");
    assert_eq!(set, numeric.keys);
    assert_eq!(new_project::quantity("power_kw"), Some(Quantity::Power));
}

/// Removes titles, comments and descriptions of a deck.
fn without_texts(value: &mut Value) {
    match value {
        Value::Array(items) => items.iter_mut().for_each(without_texts),
        Value::Object(fields) => {
            fields.retain(|key, _| key != "title" && key != "comment");
            fields.values_mut().for_each(without_texts);
        }
        _ => {}
    }
}

#[test]
fn at_the_size_of_the_template_the_decks_are_those_of_the_example() {
    for template in Template::ALL {
        let values = start(template, 1.0, 1.0);
        let new = built(&created(&values));
        let old = built(template.project());
        assert_eq!(new.decks.len(), old.decks.len(), "{template:?}");
        let old_stem = &template.project().components.wing.deck_name;
        for (new, old) in new.decks.iter().zip(&old.decks) {
            assert_eq!(
                new.deck_name,
                old.deck_name.replace(old_stem.as_str(), "NEU_1")
            );
            let mut documents = [&new.document, &old.document]
                .map(|document| serde_json::to_value(document).unwrap());
            documents.iter_mut().for_each(without_texts);
            assert!(documents[0] == documents[1], "{}", old.deck_name);
        }
    }
}

/// Codes of the errors and warnings.
fn findings(built: &Built) -> BTreeSet<(String, String)> {
    (built.diagnostics.iter())
        .filter(|d| d.severity != CheckSeverity::Info)
        .map(|d| (d.component.clone(), d.check.clone()))
        .collect()
}

/// Messages of the decks that say a result is missing or wrong.
fn deck_messages(built: &Built) -> BTreeSet<String> {
    (summary::run_decks(built, &RunOptions::default()).iter())
        .flat_map(|run| {
            let output = serde_json::to_value(&run.output).unwrap();
            let list = output["diagnostics"].as_array().unwrap().clone();
            let deck = run.deck.deck_name.clone();
            list.into_iter()
                .filter(|d| d["severity"] != "info")
                .map(move |d| format!("{deck}: {d}"))
        })
        .collect()
}

/// Ratios of span and mass; most give no round lengths.
const RATIOS: [(f64, f64); 5] = [
    (1.2, 1.5),
    (0.85, 0.7),
    (1.137, 1.21),
    (0.763, 0.6),
    (1.519, 2.9),
];

#[test]
fn scaled_templates_build_without_errors() {
    for template in Template::ALL {
        let before = findings(&built(template.project()));
        for (span, mass) in RATIOS {
            let values = start(template, span, mass);
            let project = created(&values);
            assert_eq!(
                project.components.wing.planform.chord.last().unwrap().y_m * 2.0,
                values.span_m,
                "{template:?}"
            );
            let built = built(&project);
            let errors: Vec<_> = (built.diagnostics.iter())
                .filter(|d| d.severity == CheckSeverity::Error)
                .collect();
            assert!(errors.is_empty(), "{values:?}: {errors:#?}");
            let new: Vec<_> = findings(&built).difference(&before).cloned().collect();
            assert!(new.is_empty(), "{values:?}: {new:?}");
            let messages = deck_messages(&built);
            assert!(messages.is_empty(), "{values:?}: {messages:#?}");
        }
    }
}

/// Every output station of a deck keeps its cross-section just behind it,
/// also when the step is rounded.
#[test]
fn cross_sections_follow_the_output_stations() {
    for template in Template::ALL {
        for (span, mass) in RATIOS {
            let project = created(&start(template, span, mass));
            let (new, old) = (&project.components, &template.project().components);
            let surfaces = [
                (&new.wing, &old.wing),
                (
                    new.horizontal_tail.as_ref().unwrap(),
                    old.horizontal_tail.as_ref().unwrap(),
                ),
            ];
            for (new, old) in surfaces {
                let count = |s: &LiftingSurface| {
                    let half_span = s.planform.chord.last().unwrap().y_m;
                    (half_span / s.output_station_step_m).floor() as usize
                };
                let stations = |s: &LiftingSurface| -> Vec<f64> {
                    (s.structure.iter())
                        .filter_map(|step| match step {
                            Step::WingSections(s) => Some(s.stations_m.clone()),
                            _ => None,
                        })
                        .flatten()
                        .collect()
                };
                assert_eq!(count(new), count(old));
                assert_eq!(stations(new).len(), stations(old).len());
                for (k, y) in stations(new).iter().enumerate() {
                    let behind = y - k as f64 * new.output_station_step_m;
                    assert!(behind > 0.0 && behind < 0.01, "{template:?} {span}: {y}");
                }
            }
        }
    }
}

#[test]
fn quantities_scale_with_their_powers_of_length_and_mass() {
    // s = 2, m = 8: speed sqrt(2), power 8 sqrt(2)
    let template = Template::Legacy;
    let old = template.project();
    let span = 2.0 * template.span_m();
    let mass = 8.0 * template.take_off_mass_kg();
    let mut values = StartValues::preset(template, span, mass);
    values.name = "Groß".into();
    values.file_stem = "gross".into();
    let speed = 2f64.sqrt();
    let near = |a: f64, b: f64, step: f64| assert!((a - b).abs() <= step, "{a} {b}");
    near(values.vc_kmh, old.speeds_kmh["VC"] * speed, 0.051);
    near(values.vd_kmh, old.speeds_kmh["VD"] * speed, 0.051);
    let engine = |p: &Project| p.load_cases.regulation.clone().unwrap().engine.unwrap();
    near(values.power_kw, engine(old).power_kw * 8.0 * speed, 0.051);

    let new = created(&values);
    assert_eq!(engine(&new).power_kw, values.power_kw);
    near(
        engine(&new).propeller_rpm,
        engine(old).propeller_rpm * speed / 2.0,
        0.51,
    );
    let runway = |p: &Project| p.performance.clone().unwrap().runway.unwrap();
    near(
        runway(&new).extended_drag_area_m2,
        4.0 * runway(old).extended_drag_area_m2,
        1e-9,
    );
    assert_eq!(runway(&new).altitude_m, runway(old).altitude_m);
    let inertia = |p: &Project| {
        let items = p.mass_breakdown.clone().unwrap().items;
        items.iter().find_map(|i| i.inertia_kg_m2).unwrap().xx
    };
    // the parts take over what the two occupants (2 x 77 kg) do not grow
    let empty_mass = |p: &Project| p.mass_breakdown.as_ref().unwrap().empty_mass_kg;
    let parts = (8.0 * 998.0 - 154.0) / (998.0 - 154.0);
    near(empty_mass(&new), parts * empty_mass(old), 0.003);
    near(inertia(&new), 4.0 * parts * inertia(old), 1e-3);
    let actuator = |p: &Project| {
        let surface = &p.components.wing.control_surfaces[0];
        surface.actuator_stiffness_n_m_per_rad.unwrap()
    };
    near(actuator(&new), 16.0 * actuator(old), 0.51);
    let (a, b) = (new.laminates.unwrap(), old.laminates.clone().unwrap());
    for (new, old) in a.stacks.iter().zip(&b.stacks) {
        assert_eq!(new.layers, old.layers);
    }
    assert_eq!(new.airfoils, old.airfoils);
    assert_eq!(new.materials, old.materials);
}

/// Texts with their keys.
fn texts(value: &Value, key: &str, list: &mut Vec<(String, String)>) {
    match value {
        Value::String(text) => list.push((key.to_string(), text.clone())),
        Value::Array(items) => items.iter().for_each(|v| texts(v, key, list)),
        Value::Object(fields) => {
            for (name, field) in fields {
                // these describe the data, not the airplane
                let own_source = ["airfoils", "materials", "laminates"].contains(&name.as_str());
                if !own_source {
                    texts(field, name, list);
                }
            }
        }
        _ => {}
    }
}

#[test]
fn nothing_says_the_values_come_from_the_original() {
    let forbidden = [
        "POH",
        "FAA",
        "TCDS",
        "SOURCES",
        "examples/",
        "Beechcraft",
        "Lancair",
        "Rutan",
        "Wikipedia",
        " lb",
        " FS ",
        "(optimiert)",
    ];
    for template in Template::ALL {
        for ratios in [(1.0, 1.0), (1.2, 1.5)] {
            let project = created(&start(template, ratios.0, ratios.1));
            assert!(project.aerodynamics.drag_measurements.is_none());
            let mut list = Vec::new();
            texts(&serde_json::to_value(&project).unwrap(), "", &mut list);
            for (key, text) in &list {
                for word in forbidden {
                    assert!(!text.contains(word), "{key}: {text}");
                }
            }
            let note = Some(scaled_note(template));
            let breakdown = project.mass_breakdown.as_ref().unwrap();
            assert_eq!((&breakdown.note, &breakdown.source), (&note, &None));
            assert!(breakdown.items.iter().all(|i| i.source.is_none()));
            let laminates = project.laminates.unwrap();
            assert!(laminates
                .stacks
                .iter()
                .all(|s| !format!("{:?}", s.label).contains("optimiert")));
            assert!(!laminates.crippling_curves[0].source.is_empty());
        }
    }
}

#[test]
fn va_and_the_flap_limit_follow_a_higher_load_factor() {
    let mut values = start(Template::Legacy, 1.2, 1.5);
    let before = created(&values);
    values.n_positive = 6.0;
    assert_eq!(values.problems()[0].path, "n_negative");
    values.n_negative = values.least_n_negative();
    assert_eq!(values.n_negative, -2.4);
    let project = created(&values);
    let va = |p: &Project, i: usize| p.mass_cases[i].speeds_kmh["VA"];
    let ratio = va(&project, 1) / va(&before, 1);
    assert!((ratio - (6.0f64 / 4.4).sqrt()).abs() < 1e-3, "{ratio}");
    let regulation = project.load_cases.regulation.as_ref().unwrap();
    let flap = regulation.wing.high_speed_flap.as_ref().unwrap();
    assert_eq!(flap.above_speed_kmh, va(&project, 1));
    let built = built(&project);
    let error = |d: &&_| -> bool {
        matches!(
            d,
            CheckDiagnostic {
                severity: CheckSeverity::Error,
                ..
            }
        )
    };
    assert_eq!(built.diagnostics.iter().find(error), None);
}

#[test]
fn entries_replace_the_preset() {
    let mut values = start(Template::Vtail4, 1.1, 1.2);
    values.vc_kmh = 300.0;
    values.vd_kmh = 400.0;
    values.vf_kmh = Some(210.0);
    values.power_kw = 250.0;
    let project = created(&values);
    assert_eq!(project.name, "Neues Flugzeug");
    assert_eq!(project.components.wing.deck_name, "NEU_1");
    let speeds = ["VC", "VD", "VF"].map(|name| project.speeds_kmh[name]);
    assert_eq!(speeds, [300.0, 400.0, 210.0]);
    let regulation = project.load_cases.regulation.as_ref().unwrap();
    assert_eq!(regulation.engine.as_ref().unwrap().power_kw, 250.0);
    let largest = project
        .mass_cases
        .iter()
        .map(|c| c.mass_kg)
        .fold(0.0, f64::max);
    assert_eq!(largest, values.take_off_mass_kg);
    // no flaps, no flap speed
    let canard = StartValues::preset(Template::Varieze, 7.0, 500.0);
    assert_eq!(canard.vf_kmh, None);
}

#[test]
fn values_not_entered_stay_those_of_the_preset() {
    let preset = start(Template::Vtail4, 1.1, 1.2);
    let none = EnteredValues::default();
    assert_eq!(preset.clone().with_entered(&none), preset);
    let entered = EnteredValues {
        vc_kmh: Some(290.0),
        n_positive: Some(6.0),
        ..none
    };
    let values = preset.clone().with_entered(&entered);
    assert_eq!((values.vc_kmh, values.vd_kmh), (290.0, preset.vd_kmh));
    // the negative factor follows the entered positive one (CS 23.337(b))
    assert_eq!(values.n_positive, 6.0);
    assert_eq!(values.n_negative, values.least_n_negative());
    assert_eq!(values.problems(), []);
    // an entered one is kept, also if it is too small
    let entered = EnteredValues {
        n_negative: Some(-1.0),
        ..entered
    };
    let values = preset.with_entered(&entered);
    assert_eq!(values.n_negative, -1.0);
    assert_eq!(values.problems()[0].path, "n_negative");
    // a flap speed needs flaps
    let mut canard = start(Template::Varieze, 1.0, 1.0);
    assert_eq!(canard.problems(), []);
    canard.vf_kmh = Some(150.0);
    assert_eq!(canard.problems()[0].path, "vf_kmh");
}

type Change = fn(&mut StartValues);

#[test]
fn wrong_entries_are_named_by_field() {
    let good = start(Template::Legacy, 1.0, 1.0);
    assert_eq!(good.problems(), []);
    let wrong: [(&str, Change); 8] = [
        ("name", |v| v.name = " ".into()),
        ("name", |v| v.name = "Δ1".into()),
        ("file_stem", |v| v.file_stem = "".into()),
        ("span_m", |v| v.span_m = 0.0),
        ("power_kw", |v| v.power_kw = f64::NAN),
        ("vd_kmh", |v| v.vd_kmh = v.vc_kmh),
        ("n_positive", |v| v.n_positive = 3.8),
        ("n_negative", |v| v.n_negative = 1.76),
    ];
    for (field, change) in wrong {
        let mut values = good.clone();
        change(&mut values);
        let errors = create(&values).unwrap_err().0;
        assert_eq!(errors[0].path, field, "{errors:?}");
    }
}

/// Every payload item of the templates is a person or baggage.
#[test]
fn occupants_are_known_by_name() {
    for template in Template::ALL {
        let breakdown = template.project().mass_breakdown.as_ref().unwrap();
        for item in &breakdown.items {
            let person = OCCUPANT_ITEMS.contains(&item.name.as_str());
            let payload = item.category == MassCategory::Payload;
            assert_eq!(payload, person || item.name == "baggage", "{}", item.name);
        }
    }
}

/// People keep their masses, everything else shares one ratio, and every mass
/// case is again the sum of its parts.
#[test]
fn occupants_keep_their_masses() {
    for template in Template::ALL {
        let old = template.project();
        for (span, mass) in RATIOS {
            let values = start(template, span, mass);
            let project = created(&values);
            let items = |p: &Project| p.mass_breakdown.clone().unwrap().items;
            let empty_mass = |p: &Project| p.mass_breakdown.as_ref().unwrap().empty_mass_kg;
            let ratio = empty_mass(&project) / empty_mass(old);
            assert!((empty_mass(&project) - values.empty_mass_kg()).abs() < 0.01);
            let check = |name: &str, new: f64, old: f64| {
                if OCCUPANT_ITEMS.contains(&name) {
                    assert_eq!(new, old, "{template:?} {name}");
                } else {
                    assert!(
                        (new - ratio * old).abs() < 0.01,
                        "{template:?} {name}: {new}"
                    );
                }
            };
            for (new, old) in items(&project).iter().zip(&items(old)) {
                check(&new.name, new.mass_kg, old.mass_kg);
            }
            let mut largest: f64 = 0.0;
            for (new, old) in project.mass_cases.iter().zip(&old.mass_cases) {
                assert_eq!(new.loading_kg.len(), old.loading_kg.len());
                for (name, mass) in &new.loading_kg {
                    check(name, *mass, old.loading_kg[name]);
                }
                check("fuel", new.fuel_kg, old.fuel_kg);
                let sum = mass_case_sum_kg(&project, new).unwrap();
                assert!((sum - new.mass_kg).abs() < 1e-3, "{sum} {}", new.mass_kg);
                largest = largest.max(new.mass_kg);
                // the stalling speed follows the mass of the case
                let (va, old_va) = (new.speeds_kmh["VA"], old.speeds_kmh["VA"]);
                let load_factor = |p: &Project| p.load_factors["maneuver_positive"];
                let expected = old_va
                    * (new.mass_kg / old.mass_kg * load_factor(&project)
                        / load_factor(template.project()))
                    .sqrt()
                    / (values.span_m / template.span_m());
                assert!((va - expected).abs() < 0.101, "{va} {expected}");
            }
            assert_eq!(largest, values.take_off_mass_kg);
        }
    }
}

/// Too little is left beside the occupants: a problem at the take-off mass.
#[test]
fn a_mass_too_small_for_the_occupants_is_refused() {
    assert_eq!(Template::Vtail4.occupants_kg(), 383.7);
    for template in Template::ALL {
        let mut values = start(template, 1.0, 1.0);
        values.take_off_mass_kg = template.occupants_kg();
        let problems = values.problems();
        assert_eq!(problems.len(), 1, "{problems:?}");
        assert_eq!(problems[0].path, "take_off_mass_kg");
        assert!(problems[0].message.contains("Insassen"));
        // more than the occupants, but less than finish and parts need
        values.take_off_mass_kg += 1.0;
        assert_eq!(values.problems(), []);
        let errors = create(&values).unwrap_err().0;
        assert_eq!(errors[0].path, "take_off_mass_kg", "{errors:?}");
        assert!(errors[0].message.contains("Leermasse"), "{errors:?}");
    }
}
