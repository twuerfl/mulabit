//! Vertical tail (fin) of the Legacy project (docs/PROJECT.md "Vertical
//! tail"): the generated fin deck, its load totals against the fin loads
//! of the rear fuselage, the rudder on two hinges with its reactions on the
//! fin, the fin zones in buckling, the fin beam of the stick model and the
//! validation of the fin structure fields.

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::output::json::LoadCaseKind;
use mulabit_core::project::build::{ComponentKind, FIN_UNIT_LOAD_N, TAIL_UNIT_LOAD_N};
use mulabit_core::project::modes::{self, ModesOptions, StickComponent};
use mulabit_core::project::regulation::cs23_controls::flap_effectiveness;
use mulabit_core::project::{self, summary, Built, Project};
use mulabit_core::tolerance::{FLOAT_EXACT, ROUNDING_NOISE};
use std::path::PathBuf;

/// Root shear of the fin deck against the fin load [-]: the deck
/// integrates the Multhopp lift distribution over its output stations,
/// which loses about 0.15 % of the lift (the horizontal-tail deck shows
/// the same: 2543 N for a half load of 2546 N).
const DECK_TOTAL_TOLERANCE: f64 = 5e-3;
/// Fuselage torsion of a fin case against F_H times the deck's centre of
/// pressure [-]: only the rounding of F_H and M_D in the generated case.
const FIN_TORSION_TOLERANCE: f64 = 1e-3;
/// Card resolution of the fin load (4 decimals of kN on the LAST card)
/// plus the 0.1 N rounding of the generated load [N].
const CARD_ROUNDING_N: f64 = 0.1;
/// Equilibrium of the rudder beam [N] (sums of strip resultants).
const EQUILIBRIUM_TOLERANCE_N: f64 = 1e-6;
/// Mass of the stick model against the mass case [kg] (rounding only).
const MASS_TOLERANCE_KG: f64 = 1e-6;
/// Half of the last digit of the effective rudder angle in the generated
/// case [deg] (two decimals).
const RUDDER_ANGLE_ROUNDING_DEG: f64 = 0.005;
/// Ratio of two fin loads against that of their angles [-]: the loads use
/// the unrounded angle but are rounded to 0.1 N, 0.05 N in each of two
/// loads of about 2 kN are 5e-5.
const LOAD_RATIO: f64 = 1e-4;
/// Half of the last digit of the non-lifting mass on the fin deck's LADA
/// card [kg] (three decimals).
const FIN_CARD_MASS_ROUNDING_KG: f64 = 5e-4;
/// Half of the last digit of the fuselage load F_H in the generated case
/// [N] (whole newtons).
const FUSELAGE_FORCE_ROUNDING_N: f64 = 0.5;

fn legacy() -> Project {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/base_projects/legacy/LEGACY_PROJECT.json");
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn built_and_runs() -> (Built, Vec<summary::DeckRun>) {
    let built = project::build(&legacy(), "LEGACY_PROJECT.json").unwrap();
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    (built, runs)
}

#[test]
fn legacy_fin_deck_is_generated() {
    let project = legacy();
    let built = project::build(&project, "LEGACY_PROJECT.json").unwrap();
    let deck = built
        .decks
        .iter()
        .find(|d| d.kind == ComponentKind::VerticalTail)
        .expect("fin deck");
    assert_eq!(deck.deck_name, "LEGACY_SLW");
    assert_eq!(deck.name, "vertical_tail");
    // 23.443 gust, 23.441(a)(3) sideslip (rudder neutral), 23.441(a)(1) full
    // rudder, 23.441(a)(2) full rudder with the overswing sideslip
    let fin = &built.loads.vertical_tail;
    let titles: Vec<&str> = fin.iter().map(|c| c.title.as_str()).collect();
    assert_eq!(
        titles,
        [
            "443 SLW-Boe VC 15.2 m/s",
            "441 SLW 15 Grad Schieben VA",
            "441 SLW Ruder voll VA",
            "441 SLW Ruder+Schieben VA"
        ]
    );
    // full rudder: tau(35 %) x 25 deg; the load scales with the sideslip case
    let vt = project.components.vertical_tail.as_ref().unwrap();
    let tau_delta = flap_effectiveness(0.35) * 25.0;
    assert!(
        (fin[2].rudder_effective_deg - tau_delta).abs()
            <= RUDDER_ANGLE_ROUNDING_DEG + ROUNDING_NOISE
    );
    assert_eq!(fin[0].rudder_effective_deg, 0.0);
    assert_eq!(fin[1].rudder_effective_deg, 0.0);
    let ratio = fin[2].side_force_n / fin[1].side_force_n;
    assert!((ratio - tau_delta / 15.0).abs() < LOAD_RATIO, "{ratio}");
    // overswing 1.5 x 15 deg against the rudder: tau delta - 22.5 deg
    assert_eq!(fin[3].rudder_effective_deg, fin[2].rudder_effective_deg);
    let ratio = fin[3].side_force_n / fin[1].side_force_n;
    assert!(
        (ratio - (tau_delta - 22.5) / 15.0).abs() < LOAD_RATIO,
        "{ratio}"
    );
    assert!(vt.has_deck());
    // the deck: unit mass 2 kN / g, N = fin load in kN
    let text = String::from_utf8_lossy(&mulabit_core::input::json::to_dat(&deck.document).unwrap())
        .into_owned();
    assert!(text.contains("UMR Legacy SLW"), "{text}");
    assert_eq!(FIN_UNIT_LOAD_N, 2.0 * TAIL_UNIT_LOAD_N);
    let lasts: Vec<&str> = text.lines().filter(|l| l.starts_with("LAST")).collect();
    assert_eq!(lasts.len(), 4);
    // fin inertia relief: one LADA per mass case, G_ntr = G (1 - m_fin / M)
    for step in &deck.document.steps {
        if let mulabit_core::input::json::Step::MassCase(lada) = step {
            let m = fin[0].mass_case;
            let relief = project::masses::fin_mass_kg(&project, &built.derived, m)
                / project.mass_cases[m].mass_kg;
            assert!(relief > 0.0);
            assert!(
                (lada.non_lifting_mass_kg - lada.total_mass_kg * (1.0 - relief)).abs()
                    <= FIN_CARD_MASS_ROUNDING_KG + ROUNDING_NOISE,
                "{lada:?}"
            );
        }
    }
    assert!(lasts[2].contains(&format!("{:.4}", fin[2].side_force_n / 1000.0)));
    // the fin zones are lay-up owners and appear in the zone report
    assert!(built
        .layup
        .iter()
        .any(|z| z.component == "vertical_tail" && z.zone == "box_skin"));
}

#[test]
fn fin_deck_totals_equal_the_fuselage_fin_loads() {
    let (built, runs) = built_and_runs();
    let run = runs
        .iter()
        .find(|r| r.deck.kind == ComponentKind::VerticalTail)
        .unwrap();
    let computed: Vec<_> = run
        .output
        .load_cases
        .iter()
        .filter(|c| matches!(c.kind, LoadCaseKind::Last))
        .collect();
    assert_eq!(computed.len(), built.loads.vertical_tail.len());
    let height = built
        .project
        .components
        .vertical_tail
        .as_ref()
        .unwrap()
        .height_m;
    for (case, out) in built.loads.vertical_tail.iter().zip(computed) {
        // the fuselage receives the same side force (rear segment, F_H)
        let fuselage = built
            .loads
            .fuselage
            .iter()
            .find(|f| f.title == case.title)
            .unwrap_or_else(|| panic!("fuselage case {}", case.title));
        assert!(
            (fuselage.horizontal_force_n - case.side_force_n).abs()
                <= FUSELAGE_FORCE_ROUNDING_N + CARD_ROUNDING_N,
            "{}: F_H {} vs fin {}",
            case.title,
            fuselage.horizontal_force_n,
            case.side_force_n
        );
        // root shear of the fin deck = fin load (one half of the mirrored
        // deck) less the fin's own inertia, m_fin/M of it
        let root = &out.stations[0];
        assert!(root.y_m.abs() < ROUNDING_NOISE);
        let relief = project::masses::fin_mass_kg(&built.project, &built.derived, case.mass_case)
            / built.project.mass_cases[case.mass_case].mass_kg;
        let expected = case.side_force_n * (1.0 - relief);
        assert!(
            (root.shear_force_n - expected).abs()
                <= DECK_TOTAL_TOLERANCE * expected.abs() + CARD_ROUNDING_N,
            "{}: root Q {} vs {}",
            case.title,
            root.shear_force_n,
            case.side_force_n
        );
        // centre of pressure height of the deck distribution within the fin:
        // plausible around that of an elliptical load, 4/(3 pi) = 0.42
        let z_cp = root.bending_moment_n_m / root.shear_force_n;
        assert!(z_cp > 0.3 * height && z_cp < 0.6 * height, "{z_cp}");
        // the fuselage torsion uses that centre: M_D = F_H (z_root + z_cp
        // - fuselage axis z at the geometric centre of pressure)
        let vt = built.project.components.vertical_tail.as_ref().unwrap();
        let geometry = built.derived.vertical_tail.unwrap();
        let axis_z = built
            .project
            .components
            .fuselage
            .as_ref()
            .unwrap()
            .height_at(geometry.center_of_pressure_x_m)
            .unwrap()
            .axis_z_m;
        let lever = vt.placement.unwrap().root_leading_edge_z_m + z_cp - axis_z;
        assert!(
            (fuselage.torsion_moment_n_m - fuselage.horizontal_force_n * lever).abs()
                <= FIN_TORSION_TOLERANCE * fuselage.torsion_moment_n_m.abs(),
            "{}: M_D {} vs F_H {} x {lever}",
            case.title,
            fuselage.torsion_moment_n_m,
            fuselage.horizontal_force_n
        );
    }
}

#[test]
fn rudder_on_two_hinges_feeds_the_fin() {
    let built = project::build(&legacy(), "LEGACY_PROJECT.json").unwrap();
    let rudder = built.surfaces.iter().find(|s| s.name == "rudder").unwrap();
    assert_eq!(rudder.hinge_y_m, [0.18, 0.71]);
    // actuator at the inner hinge (default)
    assert_eq!(rudder.actuator_y_m, 0.18);
    for case in &rudder.cases {
        let sum = case.air_load_n + case.inertia_n + case.hinge_reactions_n.iter().sum::<f64>();
        assert!(
            sum.abs() < EQUILIBRIUM_TOLERANCE_N,
            "{}: {sum}",
            case.case.title
        );
    }
    // the fin has a shear-centre line now: torsion of the hinge loads
    assert!(rudder
        .feedback
        .iter()
        .all(|f| f.parent_torsion_n_m.is_some()));
    // strength of the rudder box is evaluated
    let rf = rudder.min_reserve_factor().expect("rudder RF");
    assert!(rf > 1.0, "{rf}");
    // the hinge line lies aft of the fin's rear web: no error diagnostic
    assert!(!built
        .diagnostics
        .iter()
        .any(|d| d.check == "hinge_behind_web"));
}

#[test]
fn fin_zones_are_checked_for_buckling() {
    let (built, runs) = built_and_runs();
    let report = project::buckling::evaluate(&built, &runs);
    for zone in ["box_skin", "nose_skin", "spar_web"] {
        let z = report
            .zones
            .iter()
            .find(|z| z.component == "vertical_tail" && z.zone == zone)
            .unwrap_or_else(|| panic!("{zone}"));
        assert!(z.panel_count > 0, "{zone}");
        assert!(z.margin.is_some(), "{zone}");
    }
}

#[test]
fn stick_model_has_the_fin_beam() {
    let (built, runs) = built_and_runs();
    let stick = modes::build_model(&built, &runs, &ModesOptions::default()).unwrap();
    let fin_nodes: Vec<usize> = (0..stick.components.len())
        .filter(|&n| stick.components[n] == StickComponent::VerticalTail)
        .collect();
    assert!(fin_nodes.len() >= 5);
    // in the plane of symmetry, from the root up to the tip
    let fin = built.project.components.vertical_tail.as_ref().unwrap();
    let z: Vec<f64> = fin_nodes
        .iter()
        .map(|&n| stick.model.nodes[n].position_m[2])
        .collect();
    assert!((z[0] - fin.placement.unwrap().root_leading_edge_z_m).abs() < ROUNDING_NOISE);
    assert!(
        (z[z.len() - 1] - fin.placement.unwrap().root_leading_edge_z_m - fin.height_m).abs()
            < ROUNDING_NOISE
    );
    assert!(fin_nodes
        .iter()
        .all(|&n| stick.model.nodes[n].position_m[1] == 0.0));
    // root joined rigidly to the fuselage
    assert!(stick
        .model
        .rigid_links
        .iter()
        .any(|l| l.dependent == fin_nodes[0]
            && stick.components[l.independent] == StickComponent::Fuselage));
    // the rudder hangs on the fin: hinged surface beam, both hinges on
    // fin nodes
    let rudder = stick
        .control_surfaces
        .iter()
        .find(|s| s.name == "rudder")
        .unwrap();
    assert!(rudder.hinged && rudder.nodes.len() >= 2);
    let hinges: Vec<_> = stick
        .hinges
        .iter()
        .filter(|h| rudder.nodes.contains(&h.surface_node))
        .collect();
    assert_eq!(hinges.len(), 2);
    assert!(hinges.iter().all(|h| fin_nodes.contains(&h.parent_node)));
    // with the rigid option the rudder masses ride on the fin nodes
    let rigid = modes::build_model(
        &built,
        &runs,
        &ModesOptions {
            control_surfaces: Some(mulabit_core::project::model::ControlSurfaceModel::Rigid),
            ..Default::default()
        },
    )
    .unwrap();
    let pieces: Vec<_> = rigid.masses.iter().filter(|m| m.name == "rudder").collect();
    assert!(!pieces.is_empty());
    assert!(pieces
        .iter()
        .all(|m| rigid.components[m.node] == StickComponent::VerticalTail));
    // the mass case is closed
    let (mass, _) = stick.model.mass_properties().unwrap();
    assert!((mass - built.project.mass_cases[0].mass_kg).abs() < MASS_TOLERANCE_KG);
    // the fin appears in the spectrum (fin torsion among the first 40)
    let report = modes::evaluate(
        &built,
        &runs,
        &ModesOptions {
            elastic_modes: 40,
            ..Default::default()
        },
    );
    assert!(report.modes.iter().any(|m| m
        .classification
        .as_ref()
        .is_some_and(|c| c.component == StickComponent::VerticalTail)));
}

#[test]
fn fin_mass_replaces_part_of_the_concentrated_tail_mass() {
    let project = legacy();
    let fin_mass = project
        .components
        .vertical_tail
        .as_ref()
        .unwrap()
        .mass_kg
        .unwrap();
    // the tail rest is an empty item of the mass breakdown (tail cone,
    // attachments) and must not contain the fin any more
    let tail_rest = project
        .mass_breakdown
        .as_ref()
        .unwrap()
        .items
        .iter()
        .find(|i| i.name == "tail_rest")
        .unwrap();
    assert_ne!(
        tail_rest.attached_to,
        mulabit_core::project::model::MassAttachment::VerticalTail
    );
    let tail_rest = tail_rest.mass_kg;
    assert!((fin_mass + tail_rest - 10.0).abs() < FLOAT_EXACT);
}

#[test]
fn incomplete_fin_model_is_rejected() {
    let mut value: serde_json::Value = serde_json::from_str(
        &std::fs::read_to_string(
            PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                .join("../../examples/legacy/LEGACY_PROJECT.json"),
        )
        .unwrap(),
    )
    .unwrap();
    value["components"]["vertical_tail"]
        .as_object_mut()
        .unwrap()
        .remove("output_station_step_m");
    let error = project::from_json(&value.to_string())
        .unwrap_err()
        .to_string();
    assert!(error.contains("output_station_step_m"), "{error}");
    // without any structure field the fin is geometry only: no deck
    let fin = value["components"]["vertical_tail"]
        .as_object_mut()
        .unwrap();
    for key in [
        "deck_name",
        "title",
        "lift_slope_fraction_of_2pi",
        "neutral_point_chord_fraction",
        "output_station_step_m",
        "structure",
        "layup_zones",
        "mass_kg",
    ] {
        fin.remove(key);
    }
    let project = project::from_json(&value.to_string()).unwrap();
    let built = project::build(&project, "x.json").unwrap();
    assert!(!built
        .decks
        .iter()
        .any(|d| d.kind == ComponentKind::VerticalTail));
    assert!(built.loads.vertical_tail.is_empty());
}
