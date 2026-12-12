//! Mass breakdown (docs/PROJECT.md "Mass breakdown") on the Legacy
//! project: the example sums exactly to its mass cases, the fuselage
//! structure is the only derived quantity, the centre of gravity follows
//! from the items, a wrong sum is an error (nothing filled in), entered
//! CGs are only checked, input errors name the field, and the load
//! generator takes the empty fuselage items as concentrated masses.

use mulabit_core::project::checks::{CheckDiagnostic, CheckSeverity};
use mulabit_core::project::{self, masses, CgPosition, MassCategory, Project};
use mulabit_core::tolerance::FLOAT_EXACT;
use std::path::PathBuf;

/// Exact sums (the example is entered to 0.01 kg; float rounding only).
const EXACT_KG: f64 = 1e-9;
/// Standard gravity [m/s^2] of the load generator (CS-23 / ISA g0).
const G0: f64 = 9.80665;
/// Generated fuselage force against n g m [N]: the RULA cut loads are
/// written to whole newtons (rounding up to 0.5 N).
const CARD_FORCE_ROUNDING_N: f64 = 0.5;
/// LADA masses and a 0.1 m BALL block against the entered mass [kg]: both
/// are written to 0.1 kg (kg/m), so they round by up to 0.05 kg.
const CARD_MASS_ROUNDING_KG: f64 = 0.05;
/// The fuel BALL blocks (rounded per block to 0.1 kg/m over the tank
/// length) against gear + fuel mass [kg]: the rounding adds up over the
/// blocks to a few tenths of a kilogram.
const FUEL_BLOCKS_ROUNDING_KG: f64 = 0.5;

fn legacy() -> Project {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/base_projects/legacy/LEGACY_PROJECT.json");
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn diagnostics(project: &Project, check: &str) -> Vec<CheckDiagnostic> {
    let built = project::build(project, "test.json").unwrap();
    built
        .diagnostics
        .into_iter()
        .filter(|d| d.check == check)
        .collect()
}

#[test]
fn legacy_sums_exactly_to_its_mass_cases() {
    let project = legacy();
    let built = project::build(&project, "LEGACY_PROJECT.json").unwrap();
    let report = built.derived.mass_breakdown.as_ref().unwrap();
    assert_eq!(report.empty_mass_kg, 657.7);
    // wing 90 + HT 7 + mass balances 2 x 0.4 + 2 x 0.5 + engine group 227
    // + propeller 25 + nose gear 12 + main gear 2 x 17.5 + tail rest 10
    // (incl. rudder) + equipment: firewall 6, battery 12, panel 22, seats
    // 2 x 4, controls 10; larger fuselage items: canopy 12, interior 9,
    // wiring 7, fuel system 5, gear hydraulics 7; the fuselage paint
    // (areal mass x shell area aft of the firewall); the sill longerons
    // (2 x 0.04 m of the 8.6 kg/m^2 stack from x = 1.641 to 3.581 m, the
    // 0.025 m return flange of the same stack: x (1 + 0.025/0.04))
    let paint = report
        .finish
        .as_ref()
        .and_then(|f| f.components.iter().find(|c| c.component == "fuselage"))
        .unwrap()
        .mass_kg;
    let sill = 2.0 * 0.04 * (3.581 - 1.641) * 8.6 * (1.0 + 0.025 / 0.04);
    let modelled =
        90.0 + 7.0 + 0.8 + 1.0 + 227.0 + 25.0 + 12.0 + 35.0 + 10.0 + 58.0 + 40.0 + paint + sill;
    assert!((report.modelled_empty_kg - modelled).abs() < EXACT_KG);
    assert!((report.fuselage_structure_kg - (657.7 - modelled)).abs() < EXACT_KG);
    for (case, table) in project.mass_cases.iter().zip(&report.cases) {
        assert!(table.sum_ok, "{}", case.name);
        assert!(table.difference_kg.abs() < EXACT_KG, "{}", case.name);
        assert!((table.empty_kg - 657.7).abs() < EXACT_KG);
    }
    // A: 2 x 85.05 + 34 kg; B: 2 x 77 + 11.9 kg + 174.4 kg fuel
    assert!((report.cases[0].payload_kg - 204.1).abs() < EXACT_KG);
    assert!((report.cases[1].payload_kg - 165.9).abs() < EXACT_KG);
    assert!((report.cases[1].fuel_kg - 174.4).abs() < EXACT_KG);
    assert!(diagnostics(&project, "mass_sum").is_empty());
}

#[test]
fn centre_of_gravity_follows_from_the_items() {
    let project = legacy();
    let built = project::build(&project, "x").unwrap();
    let report = built.derived.mass_breakdown.as_ref().unwrap();
    for (m, table) in report.cases.iter().enumerate() {
        // the moment sum of the rows
        let moment: f64 = table
            .rows
            .iter()
            .map(|r| r.mass_kg * r.cg_m.unwrap()[0])
            .sum();
        let cg = table.cg_m.unwrap()[0];
        assert!((cg - moment / table.total_kg).abs() < FLOAT_EXACT);
        // the mass case uses it
        assert!((built.derived.mass_cases[m].cg_x_m - cg).abs() < FLOAT_EXACT);
    }
    // moving the baggage 1 m aft moves the CG of case A by 34/861.8 m
    let mut moved = project.clone();
    let breakdown = moved.mass_breakdown.as_mut().unwrap();
    let baggage = breakdown
        .items
        .iter_mut()
        .find(|i| i.name == "baggage")
        .unwrap();
    baggage.position.as_mut().unwrap().x_m += 1.0;
    let shifted = project::build(&moved, "x").unwrap();
    let delta = shifted.derived.mass_cases[0].cg_x_m - built.derived.mass_cases[0].cg_x_m;
    assert!((delta - 34.0 / 861.8).abs() < FLOAT_EXACT, "{delta}");
}

#[test]
fn fuselage_structure_is_the_only_derived_quantity() {
    let project = legacy();
    let base = project::build(&project, "x").unwrap();
    let base_structure = base
        .derived
        .mass_breakdown
        .as_ref()
        .unwrap()
        .fuselage_structure_kg;
    // a mirrored 5 kg empty item takes 10 kg off the fuselage structure;
    // the case sums stay
    let mut more = project.clone();
    let breakdown = more.mass_breakdown.as_mut().unwrap();
    let mut item = breakdown
        .items
        .iter()
        .find(|i| i.name == "main_gear")
        .unwrap()
        .clone();
    item.name = "wing_lights".into();
    item.mass_kg = 5.0;
    breakdown.items.push(item);
    let built = project::build(&more, "x").unwrap();
    let report = built.derived.mass_breakdown.as_ref().unwrap();
    assert!((report.fuselage_structure_kg - (base_structure - 10.0)).abs() < EXACT_KG);
    assert!(report.cases.iter().all(|c| c.sum_ok));
    // structure negative: error; below 10 % of the empty mass: warning
    let mut heavy = project.clone();
    heavy.mass_breakdown.as_mut().unwrap().items[0].mass_kg = 600.0;
    let d = diagnostics(&heavy, "fuselage_structure");
    assert_eq!(d[0].severity, CheckSeverity::Error, "{d:?}");
    let mut light = project.clone();
    light.mass_breakdown.as_mut().unwrap().items[0].mass_kg = 227.0 + 110.0;
    let d = diagnostics(&light, "fuselage_structure");
    assert_eq!(d[0].severity, CheckSeverity::Warning, "{d:?}");
}

#[test]
fn a_wrong_sum_is_an_error_not_filled_in() {
    let mut project = legacy();
    project.mass_cases[1].mass_kg += 1.0;
    let d = diagnostics(&project, "mass_sum");
    assert_eq!(d.len(), 1);
    assert_eq!(d[0].severity, CheckSeverity::Error);
    assert!(d[0].message.contains("Massenfall B"), "{}", d[0].message);
    let built = project::build(&project, "x").unwrap();
    let table = &built.derived.mass_breakdown.as_ref().unwrap().cases[1];
    assert!(!table.sum_ok);
    assert!((table.difference_kg + 1.0).abs() < EXACT_KG);
    // within the tolerance: no error
    let mut project = legacy();
    project.mass_cases[1].mass_kg += 0.04;
    assert!(diagnostics(&project, "mass_sum").is_empty());
}

#[test]
fn an_entered_cg_is_only_checked() {
    let project = legacy();
    let built = project::build(&project, "x").unwrap();
    let derived_pct = built.derived.mass_cases[1].cg_mac_pct;
    let mut checked = project.clone();
    checked.mass_cases[1].cg = Some(CgPosition::MacPct(derived_pct + 0.2));
    let d = diagnostics(&checked, "cg_check");
    assert_eq!(d.len(), 1);
    assert_eq!(d[0].severity, CheckSeverity::Info);
    checked.mass_cases[1].cg = Some(CgPosition::MacPct(derived_pct - 3.0));
    let built_checked = project::build(&checked, "x").unwrap();
    // the derived CG is used regardless
    assert!((built_checked.derived.mass_cases[1].cg_mac_pct - derived_pct).abs() < FLOAT_EXACT);
    let d = diagnostics(&checked, "cg_check");
    assert_eq!(d[0].severity, CheckSeverity::Warning);
}

#[test]
fn input_errors_name_the_field() {
    let errors = |p: &Project| -> Vec<String> {
        project::validate(p)
            .into_iter()
            .map(|e| e.to_string())
            .collect()
    };
    let mut p = legacy();
    p.mass_cases[0].loading_kg.insert("pilot".into(), 80.0);
    assert!(errors(&p)
        .iter()
        .any(|e| e.contains("mass_cases[0].loading_kg.pilot")));
    let mut p = legacy();
    p.mass_cases[0]
        .loading_kg
        .insert("engine_group".into(), 1.0);
    assert!(errors(&p).iter().any(|e| e.contains("always present")));
    let mut p = legacy();
    p.mass_breakdown = None;
    let e = errors(&p);
    assert!(e.iter().any(|e| e.contains("mass_cases[0].cg")), "{e:?}");
    assert!(e.iter().any(|e| e.contains("loading_kg")), "{e:?}");
    let mut p = legacy();
    let regulation = p.load_cases.regulation.as_mut().unwrap();
    regulation
        .concentrated_masses
        .push(project::ConcentratedMass {
            name: "x".into(),
            mass_kg: 1.0,
            at: project::ValueRef::Value(1.0),
        });
    assert!(errors(&p)
        .iter()
        .any(|e| e.contains("load_cases.regulation.concentrated_masses")));
    let mut p = legacy();
    p.mass_breakdown.as_mut().unwrap().items[1].category = MassCategory::Payload;
    p.mass_breakdown.as_mut().unwrap().items[1].at = Some("nowhere".into());
    assert!(errors(&p).iter().any(|e| e.contains("unknown point")));
}

#[test]
fn concentrated_masses_are_the_empty_fuselage_items() {
    let project = legacy();
    let built = project::build(&project, "x").unwrap();
    // forward segment (free end at the firewall x = 1.641 m): engine group
    // 227 kg, propeller 25 kg, the retracted nose gear 12 kg (x = 1.50 m)
    // and the firewall 6 kg (x = 1.641 m); battery (x = 1.70 m), panel,
    // seats and controls (cockpit) are behind it
    let forward = built
        .loads
        .fuselage
        .iter()
        .find(|c| c.title.starts_with("333/361 n=+4.4"))
        .unwrap();
    let expected = -4.4 * (227.0 + 25.0 + 12.0 + 6.0) * G0;
    assert!(
        (forward.vertical_force_n - expected).abs() < CARD_FORCE_ROUNDING_N,
        "{} vs {expected}",
        forward.vertical_force_n
    );
}

/// Relative tolerance of the main-gear inertia relief at the wing root
/// against n g m [-]: the BALL block is rounded to 0.1 kg/m and carries
/// 1 mm ramps (0.1 %); 1 % leaves room for the Multhopp/strip integration.
const GEAR_RELIEF_TOLERANCE: f64 = 0.01;

#[test]
fn wing_items_relieve_the_wing_deck() {
    use mulabit_core::aero::cards::RunOptions;
    use mulabit_core::input::json::Step;
    use mulabit_core::project::{build::ballast_mass_kg, summary, MassAttachment};
    let project = legacy();
    let built = project::build(&project, "x").unwrap();
    let wing = &built
        .decks
        .iter()
        .find(|d| d.name == "wing")
        .unwrap()
        .document;
    // the retracted main gear (2 x 17.5 kg) is ballast of every mass case:
    // off the LADA masses, in the BALL card, ballast switched on (the
    // flight cases; the ground cases carry the extended gear as PKTL)
    let ground = |comment: &[String]| comment.iter().any(|c| c.starts_with("Ground cases"));
    let lada: Vec<f64> = wing
        .steps
        .iter()
        .filter_map(|s| match s {
            Step::MassCase(m) if !ground(&m.comment) => Some(m.total_mass_kg),
            _ => None,
        })
        .collect();
    let expected_lada = [861.8 - 35.0, 998.0 - 174.4 - 35.0];
    assert_eq!(lada.len(), expected_lada.len());
    for (got, want) in lada.iter().zip(expected_lada) {
        // LADA masses are written to 0.1 kg
        assert!(
            (got - want).abs() < CARD_MASS_ROUNDING_KG + EXACT_KG,
            "{lada:?}"
        );
    }
    let ballast: Vec<f64> = wing
        .steps
        .iter()
        .filter_map(|s| match s {
            Step::Ballast(b) if !b.comment[0].starts_with("BALL (ground") => {
                Some(ballast_mass_kg(&b.mass_per_length_kg_per_m))
            }
            _ => None,
        })
        .collect();
    assert_eq!(ballast.len(), 2, "{ballast:?}");
    assert!(
        (ballast[0] - 35.0).abs() < CARD_MASS_ROUNDING_KG,
        "{ballast:?}"
    );
    assert!(
        (ballast[1] - 35.0 - 174.4).abs() < FUEL_BLOCKS_ROUNDING_KG,
        "{ballast:?}"
    );
    assert!(wing.steps.iter().all(|s| match s {
        Step::LoadCase(c) => {
            c.ballast_marker == 1
                || built
                    .loads
                    .wing
                    .iter()
                    .any(|w| w.landing_lift_fraction.is_some() && w.title == c.title.trim())
        }
        _ => true,
    }));
    // the same gear carried by the fuselage: no relief; the root shear of
    // the governing case differs by n g m per side
    let mut on_fuselage = project.clone();
    on_fuselage
        .mass_breakdown
        .as_mut()
        .unwrap()
        .items
        .iter_mut()
        .find(|i| i.name == "main_gear")
        .unwrap()
        .attached_to = MassAttachment::Fuselage;
    let root_shear = |built: &project::Built| {
        let options = RunOptions {
            params: project::params(&built.project),
            ..Default::default()
        };
        let runs = summary::run_decks(built, &options);
        let run = summary::summarize(built, &runs, "x");
        let wing = run.components.iter().find(|c| c.name == "wing").unwrap();
        wing.root_loads.as_ref().unwrap().shear_force_n.clone()
    };
    let relieved = root_shear(&built);
    let unrelieved = root_shear(&project::build(&on_fuselage, "x").unwrap());
    assert_eq!(relieved.load_case_title, unrelieved.load_case_title);
    let title = relieved.load_case_title.unwrap();
    let n = built
        .loads
        .wing
        .iter()
        .find(|c| title.starts_with(c.title.trim()) || c.title.starts_with(title.trim()))
        .unwrap()
        .load_factor;
    let expected = n * G0 * 17.5;
    let relief = unrelieved.value - relieved.value;
    assert!(
        ((relief - expected) / expected).abs() < GEAR_RELIEF_TOLERANCE,
        "{title}: relief {relief} N vs n g m = {expected} N"
    );
}

/// Moment F_V x_FV of a generated fuselage case [N m] against the hand
/// value: x_FV is written to 1 mm (0.5 mm x 485 N = 0.24 N m).
const CASE_MOMENT_TOLERANCE_N_M: f64 = 1.0;

#[test]
fn ground_cases_use_the_extended_gear() {
    use mulabit_core::project::regulation::cs23::NOSE_GEAR_VERTICAL_FACTOR;
    // 23.499(c) is a ground case: the nose gear (forward segment mass)
    // acts at its extended position, the flight cases at the retracted one
    let project = legacy();
    let moment = |project: &Project, title: &str| {
        let built = project::build(project, "x").unwrap();
        let case = built
            .loads
            .fuselage
            .iter()
            .find(|c| c.title.starts_with(title))
            .unwrap()
            .clone();
        case.vertical_force_n * case.vertical_force_x_m
    };
    let mut moved = project.clone();
    moved
        .mass_breakdown
        .as_mut()
        .unwrap()
        .items
        .iter_mut()
        .find(|i| i.name == "nose_gear")
        .unwrap()
        .extended_position
        .as_mut()
        .unwrap()
        .x_m += 0.1;
    // nose-gear case: inertia -2.25 m g of the 12 kg moves 0.1 m aft
    let shift = moment(&moved, "499") - moment(&project, "499");
    let expected = -NOSE_GEAR_VERTICAL_FACTOR * 12.0 * G0 * 0.1;
    assert!(
        (shift - expected).abs() < CASE_MOMENT_TOLERANCE_N_M,
        "{shift} vs {expected}"
    );
    // flight case: unchanged
    let flight = moment(&moved, "333/361 n=+4.4") - moment(&project, "333/361 n=+4.4");
    assert_eq!(flight, 0.0);
}

/// The Legacy empty CG is correlated to the POH p. VI-11 sample (IO-550,
/// empty aircraft at FS 87.94 = 2.2337 m): the derived fuselage structure
/// is weighted to it, reached, and its CG stays on the shell between the
/// firewall and the tail (no item moved).
#[test]
fn legacy_empty_cg_correlated_to_the_poh_sample() {
    /// POH p. VI-11: empty aircraft arm FS 87.94 [m].
    const POH_SAMPLE_EMPTY_CG_M: f64 = 87.94 * 0.0254;
    let project = legacy();
    let built = project::build(&project, "x").unwrap();
    let report = built.derived.mass_breakdown.as_ref().unwrap();
    assert!(report.empty_cg_reached);
    let empty = report.empty_cg_m.unwrap()[0];
    assert!(
        (empty - POH_SAMPLE_EMPTY_CG_M).abs() < masses::EMPTY_CG_REACHED_M,
        "{empty}"
    );
    let structure = report.fuselage_structure_cg_m.unwrap()[0];
    let fuselage = project.components.fuselage.as_ref().unwrap();
    let start = masses::fuselage_structure_range(&project).unwrap().start_m;
    let (_, tail) = fuselage.x_range_m().unwrap();
    assert!(structure > start && structure < tail, "{structure}");
    let d = diagnostics(&project, "empty_cg");
    assert_eq!(d[0].severity, CheckSeverity::Info, "{d:?}");
}

/// A fuselage item laterally outside the local fuselage half width is a
/// warning; the Legacy items are all inside.
#[test]
fn fuselage_item_outside_the_half_width_warns() {
    assert!(diagnostics(&legacy(), "item_outside_fuselage").is_empty());
    let mut project = legacy();
    let item = project
        .mass_breakdown
        .as_mut()
        .unwrap()
        .items
        .iter_mut()
        .find(|i| i.name == "battery")
        .unwrap();
    let position = item.position.as_mut().unwrap();
    let half_width = project
        .components
        .fuselage
        .as_ref()
        .unwrap()
        .half_width_at(position.x_m)
        .unwrap();
    position.y_m = half_width + 0.1;
    let d = diagnostics(&project, "item_outside_fuselage");
    assert_eq!(d.len(), 1, "{d:?}");
    assert_eq!(d[0].severity, CheckSeverity::Warning);
    assert!(d[0].message.contains("battery"), "{d:?}");
}
