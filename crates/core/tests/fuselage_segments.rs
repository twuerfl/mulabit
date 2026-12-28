//! Fuselage entered as one structure: the forward and rear cantilever
//! segments and the carry-through between them derived from the
//! spar-attachment frames
//! (`project::fuselage_segments`; docs/PROJECT.md "Fuselage: one
//! structure, derived segments").

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::project::{self, summary, CantileverEnd, FramePurpose, FuselageSegment, Project};
use mulabit_core::tolerance::{FLOAT_EXACT, ROUNDING_NOISE};
use std::path::PathBuf;

/// RF tolerance of the Legacy fuselage results (printed to 3 decimals).
const RF_TOLERANCE: f64 = 5e-4;

fn legacy_text() -> String {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/base_projects/legacy/LEGACY_PROJECT.json");
    std::fs::read_to_string(path).unwrap()
}

fn legacy() -> Project {
    project::from_json(&legacy_text()).unwrap()
}

fn segments(project: &Project) -> &[FuselageSegment] {
    &project.components.fuselage.as_ref().unwrap().segments
}

fn segment<'a>(project: &'a Project, name: &str) -> &'a FuselageSegment {
    segments(project).iter().find(|s| s.name == name).unwrap()
}

fn xs(segment: &FuselageSegment) -> Vec<f64> {
    segment.sections.iter().map(|s| s.x_m).collect()
}

fn errors(project: &Project) -> String {
    project::validate(project)
        .iter()
        .map(|e| e.to_string())
        .collect::<Vec<_>>()
        .join("\n")
}

#[test]
fn legacy_two_spar_frames() {
    let project = legacy();
    // rear, forward, carry-through (tests/carry_through.rs)
    assert_eq!(segments(&project).len(), 3);
    let rear = segment(&project, "rear");
    let forward = segment(&project, "forward");
    assert_eq!(rear.deck_name, "LEGACY_RUMPF");
    assert_eq!(forward.deck_name, "LEGACY_RUMPF_VORN");
    let (r, f) = (
        rear.derived.as_ref().unwrap(),
        forward.derived.as_ref().unwrap(),
    );
    assert_eq!(
        (r.end, r.clamp_frame.as_str()),
        (CantileverEnd::Rear, "rear_spar")
    );
    assert_eq!(
        (f.end, f.clamp_frame.as_str()),
        (CantileverEnd::Forward, "main_spar")
    );
    // forward: firewall .. main spar, clamp section included
    assert_eq!(xs(forward), vec![1.641, 1.91, 2.178, 2.447]);
    assert_eq!((forward.x_start_m, forward.x_end_m), (1.641, 2.447));
    // rear: rear spar .. HT spar frame, the baggage frame a section
    let rear_x = xs(rear);
    assert_eq!(rear_x.first(), Some(&2.985));
    assert_eq!(rear_x.last(), Some(&6.053));
    assert!(rear_x.contains(&3.581));
    assert!(rear_x.windows(2).all(|w| w[1] - w[0] <= 0.4 + FLOAT_EXACT));
    assert_eq!((rear.x_start_m, rear.x_end_m), (2.985, 7.1));
    // the clamps print the torsion detail, the generated stations not
    assert_eq!(forward.sections.last().unwrap().torsion_detail, Some(true));
    assert_eq!(rear.sections[0].torsion_detail, Some(true));
    assert_eq!(rear.sections[1].torsion_detail, Some(false));
    assert_eq!(rear.sections[2].torsion_detail, None);
    // shells from the ranges
    assert_eq!(forward.upper_shape_factor, 1.03);
    assert_eq!(rear.layup_zones[0].stack, "fuselage_rear_skin");
}

#[test]
fn derived_segments_are_not_written() {
    let text = legacy_text();
    let project = project::from_json(&text).unwrap();
    assert_eq!(project::to_json(&project), text);
}

#[test]
fn one_spar_frame_clamps_both() {
    let mut project = legacy();
    let fuselage = project.components.fuselage.as_mut().unwrap();
    fuselage.frames.retain(|f| f.name != "rear_spar");
    let ranges = &mut fuselage.structure.as_mut().unwrap().ranges;
    ranges[0].x_end_m = 2.447;
    ranges[1].x_start_m = 2.447;
    project::fuselage_segments::resolve(&mut project);
    let rear = segment(&project, "rear");
    let forward = segment(&project, "forward");
    assert_eq!(forward.sections.last().unwrap().x_m, 2.447);
    assert_eq!(rear.sections[0].x_m, 2.447);
    assert_eq!(rear.derived.as_ref().unwrap().clamp_frame, "main_spar");
}

#[test]
fn spar_frames_missing_or_too_many() {
    let mut none = legacy();
    let fuselage = none.components.fuselage.as_mut().unwrap();
    fuselage
        .frames
        .retain(|f| f.purpose != FramePurpose::SparAttachment);
    let message = errors(&none);
    assert!(message.contains("spar_attachment"), "{message}");
    assert!(message.contains("Einspannungen"), "{message}");
    assert!(project::build(&none, "t").is_err());

    let mut three = legacy();
    let fuselage = three.components.fuselage.as_mut().unwrap();
    let mut extra = fuselage.frames[1].clone();
    extra.name = "third_spar".into();
    extra.x_m = 3.2;
    fuselage.frames.push(extra);
    let message = errors(&three);
    assert!(message.contains("genau zwei"), "{message}");
    assert!(message.contains("third_spar"), "{message}");
}

#[test]
fn segments_and_structure_exclude_each_other() {
    let mut project = legacy();
    let mut manual = segment(&project, "rear").clone();
    manual.derived = None;
    manual.name = "manual".into();
    manual.deck_name = "MANUAL".into();
    project
        .components
        .fuselage
        .as_mut()
        .unwrap()
        .segments
        .push(manual);
    assert!(errors(&project).contains("nicht beides"));
}

#[test]
fn range_must_contain_the_segment() {
    let mut project = legacy();
    let fuselage = project.components.fuselage.as_mut().unwrap();
    fuselage.structure.as_mut().unwrap().ranges[1].x_end_m = 5.0;
    assert!(errors(&project).contains("keinem Strukturbereich"));
}

/// The derived segments carry the same RULA loads as manual segments
/// with the former sections (forward 1.66 .. 1.90 m, rear 3.50 ..
/// 5.50 m): the masses on the free side and the tail loads do not
/// depend on the sections.
#[test]
fn loads_unchanged_against_manual_segments() {
    let derived = legacy();
    let mut manual = derived.clone();
    let fuselage = manual.components.fuselage.as_mut().unwrap();
    fuselage.structure = None;
    for segment in &mut fuselage.segments {
        segment.derived = None;
        let stations: &[f64] = if segment.name == "rear" {
            &[3.5, 4.0, 4.5, 5.0, 5.5]
        } else {
            &[1.66, 1.8, 1.9]
        };
        let template = segment.sections[1];
        segment.sections = stations
            .iter()
            .map(|&x| project::FuselageStation { x_m: x, ..template })
            .collect();
        if segment.name == "rear" {
            segment.x_start_m = 3.48;
            segment.x_end_m = 6.1;
        } else {
            segment.x_start_m = 1.5;
            segment.x_end_m = 2.2;
        }
    }
    // the manual model has no carry-through segment
    manual
        .components
        .fuselage
        .as_mut()
        .unwrap()
        .segments
        .retain(|s| s.name != "carry_through");
    let a = project::build(&derived, "t").unwrap();
    let b = project::build(&manual, "t").unwrap();
    let cantilevers: Vec<_> = a.loads.fuselage.iter().filter(|c| c.segment < 2).collect();
    // of the alternatives (mass cases, tail cases) those stay that are
    // extreme at a section, and the sections of the two models differ: the
    // loads of the cases in both are compared, every case without
    // alternatives must be in both
    let always = ["333/361", "363", "371", "441", "443", "473", "499"];
    let single = |cases: &[&project::loads::ResolvedFuselageCase]| -> Vec<(usize, String)> {
        cases
            .iter()
            .filter(|c| always.iter().any(|t| c.title.starts_with(t)))
            .map(|c| (c.segment, c.title.clone()))
            .collect()
    };
    let manual_cases: Vec<_> = b.loads.fuselage.iter().collect();
    assert!(!single(&cantilevers).is_empty());
    assert_eq!(single(&cantilevers), single(&manual_cases));
    let pairs: Vec<_> = cantilevers
        .iter()
        .filter_map(|x| {
            let same = |y: &&&project::loads::ResolvedFuselageCase| {
                y.segment == x.segment && y.title == x.title
            };
            manual_cases.iter().find(same).map(|y| (*x, *y))
        })
        .collect();
    assert!(pairs.iter().any(|(x, _)| x.title.starts_with("HLW")));
    for (x, y) in pairs {
        // the nose-wheel share follows the height of the centre of gravity,
        // which depends a little on the shell of the segments: 1 N, the
        // rounding of the card
        let tolerance = if x.title.starts_with("479") {
            1.0 + ROUNDING_NOISE
        } else {
            ROUNDING_NOISE
        };
        assert!((x.vertical_force_n - y.vertical_force_n).abs() < tolerance);
        assert!((x.horizontal_force_n - y.horizontal_force_n).abs() < ROUNDING_NOISE);
        assert!((x.torsion_moment_n_m - y.torsion_moment_n_m).abs() < ROUNDING_NOISE);
        assert!((x.vertical_force_x_m - y.vertical_force_x_m).abs() < ROUNDING_NOISE);
    }
}

/// Legacy results with the derived segments: the free ends govern (the
/// smallest sections), the clamps are checked.
#[test]
fn legacy_fuselage_results() {
    let built = project::build(&legacy(), "LEGACY_PROJECT.json").unwrap();
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    let run = summary::summarize(&built, &runs, "LEGACY_PROJECT.json");
    let component = |name: &str| {
        run.components
            .iter()
            .find(|c| c.name == name)
            .unwrap_or_else(|| panic!("component {name}"))
    };
    let rear = component("rear");
    let forward = component("forward");
    let rf = |c: &summary::ComponentSummary| c.governing.as_ref().unwrap().margin.unwrap();
    let station = |c: &summary::ComponentSummary| c.governing.as_ref().unwrap().position_m;
    // closed sections (before the canopy cutout opened the cantilevers,
    // 2026-12-14): rear 1.724 at 6.053, forward 6.562 at 1.641. The
    // cantilever stations inside the cutout are an open U (sill 0.07 m),
    // their torsion carried by the side-wall couple of the cutout bay
    // (docs/PROJECT.md "Canopy cutout"; Saint-Venant torsion gave 0.104 /
    // 0.078): the stations next to the carry-through govern; with the
    // sill profile's flange in the sections (2026-12-15; before: rear
    // 1.494, forward 2.375, carry-through 0.2985); gusts at 5486 m
    // instead of sea level (2026-12-16): rear 1.5527 -> 1.4601;
    // loads from the vortex lattice (2026-12-19): 1.4601 -> 1.4228, with
    // the fuselage in it (higher tail gust loads): 1.4228 -> 1.2982; the tail case of the largest
    // load factor (2026-12-26: 421 VD n+4.4 with the fuselage masses): 1.2418;
    // tail cases chosen with the masses of their own loading (mass case A,
    // 34 kg of baggage): 1.2344; the gust load factor of mass case A (4.95
    // instead of n+ = 4.4) on the forward cantilever: forward 2.8671 ->
    // 2.7813, carry-through 0.3070 -> 0.2768
    // elevator balances (1 kg) in the inertia of the tail: 1.2344 -> 1.2255
    assert!((rf(rear) - 1.2255).abs() < RF_TOLERANCE, "{}", rf(rear));
    assert!((station(rear) - 2.985).abs() < FLOAT_EXACT);
    // utilization also at the contour points between the segment ends
    // (2026-12-27): forward 2.7813 -> 2.7314
    assert!(
        (rf(forward) - 2.7314).abs() < RF_TOLERANCE,
        "{}",
        rf(forward)
    );
    assert!((station(forward) - 2.447).abs() < FLOAT_EXACT);
    // the carry-through under the canopy cutout: the clipped, open section
    // at the main spar frame under the engine-moment couple (0.524 with
    // the estimated sill 0.30 m, without sill longerons)
    let middle = component("carry_through");
    assert!((rf(middle) - 0.2768).abs() < RF_TOLERANCE, "{}", rf(middle));
    assert!((station(middle) - 2.447).abs() < FLOAT_EXACT);
    for check in ["derived_segment", "wing_carry_through", "canopy_cutout"] {
        assert!(run.diagnostics.iter().any(|d| d.check == check), "{check}");
    }
}

/// Legacy fuselage line mass: per mass case it sums to the fuselage and
/// fin rows of the mass breakdown; the RUPL lumps of each cantilever plus
/// the concentrated masses of its RULA resultant are exactly the masses up
/// to (forward) / from (rear) the clamp section.
#[test]
fn legacy_line_mass_sums() {
    use mulabit_core::project::fuselage_mass::{line_mass, Loading};
    let built = project::build(&legacy(), "LEGACY_PROJECT.json").unwrap();
    let (project, derived) = (&built.project, &built.derived);
    let report = derived.mass_breakdown.as_ref().unwrap();
    let forward = segment(project, "forward");
    let rear = segment(project, "rear");
    for (m, case) in report.cases.iter().enumerate() {
        let mass = line_mass(project, derived, Loading::Case(m), false).unwrap();
        let rows: f64 = case
            .rows
            .iter()
            .filter(|r| r.attached_to == "fuselage" || r.attached_to == "vertical_tail")
            .map(|r| r.mass_kg)
            .sum();
        assert!((mass.total_kg() - rows).abs() < 1e-9, "{}", case.mass_case);
        let [ahead, middle, behind] = mass.split_kg(2.447, 2.985);
        assert!(middle > 0.0 && (ahead + middle + behind - rows).abs() < 1e-9);
        // resultant masses of the free ends (as the generator takes them)
        let concentrated = |keep: &dyn Fn(f64) -> bool| -> f64 {
            mass.parts
                .iter()
                .filter(|p| p.concentrated && keep(p.x_m))
                .map(|p| p.mass_kg)
                .sum()
        };
        let first = xs(forward)[0];
        let last = *xs(rear).last().unwrap();
        let lumped = |lumps: Vec<project::fuselage_mass::MassLump>| -> f64 {
            lumps.iter().map(|l| l.mass_kg).sum()
        };
        let forward_total = lumped(mass.lumps(&xs(forward), true)) + concentrated(&|x| x <= first);
        let rear_total = lumped(mass.lumps(&xs(rear), false)) + concentrated(&|x| x >= last);
        assert!(
            (forward_total - ahead).abs() < 1e-9,
            "{forward_total} {ahead}"
        );
        assert!((rear_total - behind).abs() < 1e-9, "{rear_total} {behind}");
    }
    let checks = project::checks::check(project, derived, None);
    assert_eq!(
        checks
            .iter()
            .filter(|d| d.check == "fuselage_line_mass"
                && d.severity == project::checks::CheckSeverity::Info)
            .count(),
        report.cases.len()
    );
}

/// Legacy generated fuselage cases carry the RUPL inertia of the line mass:
/// per case the forces are -n g times the lumped masses, every load lies on
/// the free side of the clamp, the instrument panel (22 kg at 2.0 m)
/// loads the forward clamp but not the free end, the clamp RFs drop.
#[test]
fn legacy_rupl_loads() {
    let built = project::build(&legacy(), "LEGACY_PROJECT.json").unwrap();
    let forward_index = segments(&built.project)
        .iter()
        .position(|s| s.name == "forward")
        .unwrap();
    let carry_through = segments(&built.project)
        .iter()
        .position(|s| s.name == "carry_through")
        .unwrap();
    let mut seen = 0;
    for case in built
        .loads
        .fuselage
        .iter()
        .filter(|c| c.segment != carry_through)
    {
        let forward = case.segment == forward_index;
        assert!(!case.point_loads.is_empty(), "{}", case.title);
        for load in &case.point_loads {
            if forward {
                assert!(load.x_m < load.clamp_x_m && (load.clamp_x_m - 2.447).abs() < FLOAT_EXACT);
            } else {
                assert!(load.x_m > load.clamp_x_m && (load.clamp_x_m - 2.985).abs() < FLOAT_EXACT);
            }
        }
        if case.title.starts_with("333/361 n=+4.4") {
            // the panel lump (1.910 .. 2.178 m) holds the 22 kg panel
            let panel = case
                .point_loads
                .iter()
                .find(|l| l.x_m > 1.910 && l.x_m <= 2.178)
                .unwrap();
            assert!(-panel.vertical_force_n > 4.4 * 9.80665 * 22.0);
            seen += 1;
        }
    }
    assert_eq!(seen, 1);
}
