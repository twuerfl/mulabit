//! Wing carry-through of the Legacy project (docs/PROJECT.md "Wing
//! carry-through", "Canopy cutout"; docs/MODES.md): the derived segment
//! between the spar frames, its clipped and opened sections, the box skin
//! counted once, the loads supported on the two frames, the fittings of
//! the stick model.

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::output::json::SectionRun;
use mulabit_core::project::modes::{self, HalfModel, ModesOptions};
use mulabit_core::project::{self, summary, Built, CantileverEnd, Project};
use mulabit_core::tolerance::FLOAT_EXACT;
use std::path::PathBuf;

/// Deck name of the carry-through segment.
const DECK: &str = "LEGACY_RUMPF_MITTE";
/// Spar frames of the Legacy [m].
const MAIN_SPAR_X_M: f64 = 2.447;
const REAR_SPAR_X_M: f64 = 2.985;
/// Residual moment of a carry-through case about its clamp frame [N m]:
/// the reaction is rounded to 0.1 N on a 0.538 m lever, the loads to 1 N
/// and 0.1 N at 1 mm positions.
const MOMENT_RESIDUAL_N_M: f64 = 1.0;
/// Relative agreement of the section masses with different floor stacks
/// [-]: the floor has no mass, only the rounding of the cards differs.
const SAME_MASS: f64 = 1e-9;

fn legacy() -> Project {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/base_projects/legacy/LEGACY_PROJECT.json");
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn run(project: &Project) -> (Built, Vec<summary::DeckRun>) {
    let built = project::build(project, "LEGACY_PROJECT.json").unwrap();
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    (built, runs)
}

/// The vertical runs of the carry-through deck: (x, solution).
fn sections(runs: &[summary::DeckRun]) -> Vec<(f64, mulabit_core::output::json::SolutionOut)> {
    let run = runs.iter().find(|r| r.deck.deck_name == DECK).unwrap();
    run.output
        .sections
        .iter()
        .filter(|s| matches!(s.run, SectionRun::FuselageVertical))
        .map(|s| {
            assert!(s.computed, "x = {}: {:?}", s.position_m, s.error);
            (s.position_m, s.solution.clone().unwrap())
        })
        .collect()
}

#[test]
fn derived_segment_between_the_spar_frames() {
    let built = project::build(&legacy(), "t").unwrap();
    let fuselage = built.project.components.fuselage.as_ref().unwrap();
    assert_eq!(fuselage.segments.len(), 3);
    let segment = &fuselage.segments[2];
    assert_eq!(segment.name, "carry_through");
    assert_eq!(segment.deck_name, DECK);
    assert_eq!(
        segment.derived.as_ref().unwrap().end,
        CantileverEnd::CarryThrough
    );
    let xs: Vec<f64> = segment.sections.iter().map(|s| s.x_m).collect();
    assert_eq!(xs, vec![MAIN_SPAR_X_M, 2.716, REAR_SPAR_X_M]);
    assert!(built.decks.iter().any(|d| d.deck_name == DECK));
}

/// Clipped at the box top, open under the canopy: every section
/// computed; the floor is the lowest contour line; with the cutout the
/// torsion stiffness is the side-wall couple's GJ_eq (below the closed).
#[test]
fn sections_valid_with_and_without_the_cutout() {
    let with = legacy();
    let mut without = with.clone();
    without
        .components
        .fuselage
        .as_mut()
        .unwrap()
        .cutouts
        .clear();
    let (_, runs_with) = run(&with);
    let (_, runs_without) = run(&without);
    let open = sections(&runs_with);
    let closed = sections(&runs_without);
    assert_eq!(open.len(), 3);
    assert_eq!(closed.len(), 3);
    for ((x, o), (_, c)) in open.iter().zip(&closed) {
        // the clipped outline: a flat floor below the axis, the same in
        // both
        let lowest = |s: &mulabit_core::output::json::SolutionOut| {
            s.outline
                .iter()
                .map(|p| p.y_cm)
                .fold(f64::INFINITY, f64::min)
        };
        assert!((lowest(o) - lowest(c)).abs() < FLOAT_EXACT, "x = {x}");
        let floor = o
            .outline
            .iter()
            .filter(|p| (p.y_cm - lowest(o)).abs() < FLOAT_EXACT)
            .count();
        assert!(floor >= 2, "x = {x}: floor points {floor}");
        assert!(o.cells.len() == 1 && c.cells.len() == 1);
        // open: the equivalent stiffness of the side-wall couple of the
        // cutout bay (docs/PROJECT.md "Torsion in the cutout bay"), below
        // the closed cell
        let walls = o.cutout_walls.as_ref().expect("cutout bay");
        assert!(c.cutout_walls.is_none());
        assert!(
            (o.torsional_stiffness_n_cm2 / 1e4 / walls.torsional_stiffness_n_m2 - 1.0).abs()
                < 1e-12
        );
        assert!(
            o.torsional_stiffness_n_cm2 < c.torsional_stiffness_n_cm2,
            "x = {x}: open {} closed {}",
            o.torsional_stiffness_n_cm2,
            c.torsional_stiffness_n_cm2
        );
        // the bending stiffness drops with the removed top, the neutral
        // axis moves down
        assert!(o.bending_stiffness_chord_axis_n_cm2 < c.bending_stiffness_chord_axis_n_cm2);
        assert!(o.centroid_y_cm < c.centroid_y_cm);
    }
}

/// The box upper skin counts once: the floor carries stiffness along the
/// fuselage but no mass (its mass is in the wing). A thicker floor stack
/// changes the stiffness of the carry-through sections, not their mass;
/// the wing deck has no floor materials.
#[test]
fn box_skin_counted_once() {
    let base = legacy();
    let mut thick = base.clone();
    thick.components.wing.carry_through = Some(project::CarryThrough {
        floor_stack: Some("fuselage_front_skin".into()),
        ..Default::default()
    });
    let (built, runs_base) = run(&base);
    let (_, runs_thick) = run(&thick);
    for ((x, a), (_, b)) in sections(&runs_base).iter().zip(&sections(&runs_thick)) {
        assert!(
            (a.mass_kg_per_m / b.mass_kg_per_m - 1.0).abs() < SAME_MASS,
            "x = {x}: {} {}",
            a.mass_kg_per_m,
            b.mass_kg_per_m
        );
        assert!(b.axial_stiffness_n > a.axial_stiffness_n, "x = {x}");
    }
    // floor materials (density 0) only in the carry-through deck
    for deck in &built.decks {
        let bytes = mulabit_core::input::json::to_dat(&deck.document).unwrap();
        let text = String::from_utf8_lossy(&bytes);
        let floor: Vec<&str> = text
            .lines()
            .filter(|l| l.starts_with("SCHI") && l.contains("(floor)"))
            .collect();
        if deck.deck_name == DECK {
            assert!(!floor.is_empty());
            for line in floor {
                let density: f64 = line[40..]
                    .split_whitespace()
                    .nth(3)
                    .unwrap()
                    .parse()
                    .unwrap();
                assert_eq!(density, 0.0, "{line}");
            }
        } else {
            assert!(floor.is_empty(), "{}", deck.deck_name);
        }
    }
}

/// Every carry-through case is supported on the two spar frames: the
/// moment about the clamp frame vanishes (the reaction on the other frame
/// takes it), forward cases carry no side force; the torsion is the input
/// share of the torque passing the bay (zero shares: none; the Legacy
/// shares: some).
#[test]
fn loads_supported_on_the_spar_frames() {
    let torsion_of = |project: &mulabit_core::project::Project| -> Vec<f64> {
        let built = project::build(project, "t").unwrap();
        built
            .loads
            .fuselage
            .iter()
            .filter(|c| c.title.ends_with("[v]") || c.title.ends_with("[h]"))
            .map(|c| c.torsion_moment_n_m)
            .collect()
    };
    assert!(torsion_of(&legacy()).iter().any(|t| *t != 0.0));
    let mut project = legacy();
    let carry = project.components.wing.carry_through.as_mut().unwrap();
    carry.bay_torque_fraction_main = Some(0.0);
    carry.bay_torque_fraction_rear = Some(0.0);
    let built = project::build(&project, "t").unwrap();
    let index = built
        .project
        .components
        .fuselage
        .as_ref()
        .unwrap()
        .segments
        .iter()
        .position(|s| s.name == "carry_through")
        .unwrap();
    let cases: Vec<_> = built
        .loads
        .fuselage
        .iter()
        .filter(|c| c.segment == index)
        .collect();
    // from the rear 14: tail cases 5, unsymmetrical 4 (the extremes of all
    // mass cases at the sections), fin 4, landing 1; from the front 15: engine
    // 5, flight load factors 3, nose wheel 23.479 3 and 23.499 3, landing 1
    assert_eq!(cases.len(), 29);
    for case in cases {
        let reaction = case.point_loads.last().unwrap();
        let forward = case.title.ends_with("[v]");
        let (support, clamp) = if forward {
            (MAIN_SPAR_X_M, REAR_SPAR_X_M)
        } else {
            (REAR_SPAR_X_M, MAIN_SPAR_X_M)
        };
        assert!(
            (reaction.x_m - support).abs() < FLOAT_EXACT,
            "{}",
            case.title
        );
        let moment: f64 = case.vertical_force_n * (case.vertical_force_x_m - clamp)
            + case
                .point_loads
                .iter()
                .map(|p| {
                    assert!((p.clamp_x_m - clamp).abs() < FLOAT_EXACT);
                    p.vertical_force_n * (p.x_m - clamp)
                })
                .sum::<f64>();
        assert!(
            moment.abs() < MOMENT_RESIDUAL_N_M,
            "{}: {moment}",
            case.title
        );
        assert_eq!(case.torsion_moment_n_m, 0.0);
        if forward {
            assert_eq!(case.horizontal_force_n, 0.0);
        } else if case.horizontal_force_n != 0.0 {
            assert_eq!(case.horizontal_force_x_m, Some(REAR_SPAR_X_M));
        }
    }
}

/// The stick model hangs the box on four fittings (two in a half model),
/// the wing root is no longer a rigid link; six (three) rigid-body modes.
#[test]
fn stick_model_on_the_fittings() {
    let (built, runs) = run(&legacy());
    for (half, fittings, rigid) in [
        (HalfModel::Full, 4, 6),
        (HalfModel::Symmetric, 2, 3),
        (HalfModel::Antisymmetric, 2, 3),
    ] {
        let report = modes::evaluate(
            &built,
            &runs,
            &ModesOptions {
                half,
                ..Default::default()
            },
        );
        assert_eq!(
            report.rigid_body_modes, rigid,
            "{half:?} {:?}",
            report.notes
        );
        assert_eq!(report.fittings.len(), fittings, "{half:?}");
        let main: Vec<_> = report
            .fittings
            .iter()
            .filter(|f| f.directions == "xyz")
            .collect();
        assert_eq!(main.len(), fittings / 2);
        for f in &report.fittings {
            let x = if f.directions == "xyz" {
                MAIN_SPAR_X_M
            } else {
                REAR_SPAR_X_M
            };
            assert!((f.point_m[0] - x).abs() < FLOAT_EXACT);
            assert!((report.nodes[f.fuselage_node].position_m[0] - x).abs() < FLOAT_EXACT);
            // the box ends at the main fitting (a node of the wing grid)
            if f.directions == "xyz" {
                assert!(
                    (report.nodes[f.box_node].position_m[1].abs() - f.point_m[1].abs()).abs()
                        < FLOAT_EXACT
                );
            }
            // the wing root does not ride on the fuselage any more
            assert!(report.rigid_links.iter().all(|l| l[1] != f.box_node));
        }
    }
}

/// Agreement of the stick-model bay torque split with the one-term
/// formula (docs/PROJECT.md "Torque between the spar frames") [-]: the
/// formula takes the bay stations in series and the box as one root
/// section; the stick model has the clamp sections at the frames and the
/// arms of the fittings.
const SPLIT_AGREEMENT: f64 = 0.1;

/// The carry-through cases' torsion moments.
fn bay_torsion(built: &Built) -> Vec<(String, f64)> {
    built
        .loads
        .fuselage
        .iter()
        .filter(|c| c.title.ends_with("[v]") || c.title.ends_with("[h]"))
        .map(|c| (c.title.clone(), c.torsion_moment_n_m))
        .collect()
}

/// Without input shares the build computes the split on the stick model
/// (static unit torque); it agrees with the formula, the loads use it
/// (clamped to 0..1, three decimals); an input overrides it with a note.
#[test]
fn bay_torque_split_computed_on_the_stick_model() {
    let (built, runs) = run(&legacy());
    let split = built.derived.bay_torque.clone().expect("computed");
    let computed = split
        .computed
        .unwrap_or_else(|| panic!("{:?}", split.reason));
    let (f_main, f_rear, ..) = summary::bay_torque_split(&built, &runs).unwrap();
    assert!(
        (computed[0] - f_main).abs() < SPLIT_AGREEMENT,
        "{computed:?}"
    );
    assert!(
        (computed[1] - f_rear).abs() < SPLIT_AGREEMENT,
        "{computed:?}"
    );
    // the main frame lies at the box axis: almost nothing passes the bay;
    // a torque at the rear frame passes mostly
    assert!(computed[0].abs() < 0.1 && computed[1] > 0.5, "{computed:?}");
    let used = project::carry_through::bay_torque_fractions(&built.project, &built.derived);
    for k in 0..2 {
        assert!((used[k] - computed[k].clamp(0.0, 1.0)).abs() < 1e-3 + FLOAT_EXACT);
    }
    let torsion = bay_torsion(&built);
    assert!(torsion.iter().any(|(t, m)| t.ends_with("[h]") && *m != 0.0));
    // input overrides: the loads take it, the run notes it
    let mut project = legacy();
    let carry = project.components.wing.carry_through.as_mut().unwrap();
    carry.bay_torque_fraction_main = Some(1.0);
    carry.bay_torque_fraction_rear = Some(1.0);
    let (forced, forced_runs) = run(&project);
    assert!(forced.derived.bay_torque.is_none());
    let full = bay_torsion(&forced);
    for ((title, share), (_, whole)) in torsion.iter().zip(&full) {
        let k = usize::from(title.ends_with("[h]"));
        assert!(
            (share - used[k] * whole).abs() <= 1.0,
            "{title}: {share} {whole}"
        );
    }
    let document = summary::summarize(&forced, &forced_runs, "t");
    let notes: Vec<_> = document
        .diagnostics
        .iter()
        .filter(|d| d.check == "bay_torque")
        .map(|d| d.message.clone())
        .collect();
    assert!(
        notes.iter().any(|m| m.contains("überschreibt")),
        "{notes:?}"
    );
}

/// The implicit assumptions as inputs: the side load at the rear spar
/// frame routes the forward cases' side load through the bay (and swaps
/// the default fitting directions); the outer wings holding the box
/// change the split; spar frames that do not bound the cutout bays merge
/// the bays around them.
#[test]
fn carry_through_assumptions_as_inputs() {
    use mulabit_core::project::{FittingDirection, SparFrame};
    let mut project = legacy();
    let carry = project.components.wing.carry_through.as_mut().unwrap();
    carry.main_fitting_directions = None;
    carry.rear_fitting_directions = None;
    carry.side_load_frame = Some(SparFrame::Rear);
    assert_eq!(
        carry.fitting_directions()[1],
        vec![
            FittingDirection::X,
            FittingDirection::Y,
            FittingDirection::Z
        ]
    );
    let built = project::build(&project, "t").unwrap();
    assert!(!built
        .diagnostics
        .iter()
        .any(|d| d.check == "wing_carry_through"
            && d.severity == project::checks::CheckSeverity::Error));
    let mut side = 0;
    for case in built
        .loads
        .fuselage
        .iter()
        .filter(|c| c.title.ends_with("[v]") || c.title.ends_with("[h]"))
    {
        if case.title.ends_with("[h]") {
            assert_eq!(case.horizontal_force_n, 0.0, "{}", case.title);
        } else if case.horizontal_force_n != 0.0 {
            assert_eq!(case.horizontal_force_x_m, Some(MAIN_SPAR_X_M));
            side += 1;
        }
    }
    assert!(side > 0);
    // explicit directions against the side-load frame: an error
    let carry = project.components.wing.carry_through.as_mut().unwrap();
    carry.main_fitting_directions = Some(vec![
        FittingDirection::X,
        FittingDirection::Y,
        FittingDirection::Z,
    ]);
    let checks = project::checks::check(&project, &built.derived, None);
    assert!(checks
        .iter()
        .any(|d| d.check == "wing_carry_through"
            && d.severity == project::checks::CheckSeverity::Error));
    // the outer wings take fitting torque
    let mut project = legacy();
    let carry = project.components.wing.carry_through.as_mut().unwrap();
    carry.outer_wings_take_fitting_torque = Some(true);
    let built_outer = project::build(&project, "t").unwrap();
    let base = project::build(&legacy(), "t").unwrap();
    let (a, b) = (
        base.derived.bay_torque.unwrap().computed.unwrap(),
        built_outer.derived.bay_torque.unwrap().computed.unwrap(),
    );
    assert!(a != b && b[1] > 0.0 && b[1] < 1.0, "{a:?} {b:?}");
    // spar frames not bounding the cutout bays
    let mut project = legacy();
    let fuselage = project.components.fuselage.as_mut().unwrap();
    let bays = |f: &project::Fuselage| {
        let c = &f.cutouts[0];
        project::carry_through::cutout_bays(f, c.x_start_m, c.x_end_m)
    };
    assert_eq!(bays(fuselage).len(), 3);
    for frame in fuselage
        .frames
        .iter_mut()
        .filter(|f| f.purpose == project::FramePurpose::SparAttachment)
    {
        frame.bounds_cutout_bays = Some(false);
    }
    assert_eq!(bays(fuselage), vec![(1.641, 3.581)]);
}

/// The sill cap profile in the sections and the mass row (docs/PROJECT.md
/// "Sill longerons"): the Legacy L (40 mm in the wall, 25 mm flange of
/// the same stack) smears 25/40 of the run's axial stiffness and mass
/// into the cap shell of every fuselage deck; a rectangle keeps the zone's
/// shell and the run's mass.
#[test]
fn sill_profile_in_the_sections_and_the_mass_row() {
    use mulabit_core::input::json::{self as input_json, Step};
    use mulabit_core::project::{layup, masses, ProfileShape};
    let project = legacy();
    let fuselage = project.components.fuselage.as_ref().unwrap();
    let sill = fuselage.cutouts[0].sill_longeron.as_ref().unwrap();
    let stack = "fuselage_sill_longeron";
    let factors = layup::sill_profile_factors(&project, &sill.zone, stack).unwrap();
    let ratio = 1.0 + 0.025 / sill.width_m;
    assert!(
        (factors.stiffness - ratio).abs() < FLOAT_EXACT,
        "{factors:?}"
    );
    assert!((factors.mass - ratio).abs() < FLOAT_EXACT, "{factors:?}");
    let mut flat = legacy();
    let flat_sill = flat.components.fuselage.as_mut().unwrap().cutouts[0]
        .sill_longeron
        .as_mut()
        .unwrap();
    flat_sill.profile.as_mut().unwrap().shape = ProfileShape::Rectangle;
    assert!(layup::sill_profile_factors(&flat, &sill.zone, stack).is_none());
    let mass = |p: &Project| -> f64 {
        masses::sill_longeron_pieces(p)
            .iter()
            .map(|p| p.mass_kg)
            .sum()
    };
    assert!((mass(&project) / mass(&flat) - ratio).abs() < 1e-9);
    // the cap shell of the fuselage decks: the profile materials
    let profile_materials = |p: &Project| -> usize {
        let built = project::build(p, "t").unwrap();
        built
            .decks
            .iter()
            .filter(|d| d.kind == project::build::ComponentKind::FuselageSegment)
            .map(|d| {
                assert!(input_json::to_dat(&d.document).is_ok());
                d.document
                    .steps
                    .iter()
                    .filter(
                        |s| matches!(s, Step::Material(m) if m.name.ends_with("(sill profile)")),
                    )
                    .count()
            })
            .sum()
    };
    // three ply groups in the stack, three fuselage decks
    assert_eq!(profile_materials(&project), 9);
    assert_eq!(profile_materials(&flat), 0);
}

/// Column buckling and crippling of the sill caps are reported as
/// separate modes: per cap zone both with their own margin, station and
/// load case (run JSON, diagnostics, listing); each is the smallest
/// margin of its panels.
#[test]
fn cap_modes_reported_separately() {
    use mulabit_core::project::buckling::BucklingMode;
    let (built, runs) = run(&legacy());
    let document = summary::summarize(&built, &runs, "t");
    let caps: Vec<_> = document
        .buckling
        .zones
        .iter()
        .filter(|z| z.zone == "sill_longeron")
        .collect();
    assert_eq!(caps.len(), 3);
    for zone in caps {
        let modes: Vec<_> = zone.modes.iter().map(|m| m.mode).collect();
        assert_eq!(
            modes,
            vec![BucklingMode::ColumnBuckling, BucklingMode::Crippling],
            "{}",
            zone.component
        );
        for m in &zone.modes {
            let smallest = document
                .buckling
                .panels
                .iter()
                .filter(|p| p.component == zone.component && p.zone == zone.zone)
                .filter(|p| p.mode == Some(m.mode))
                .filter_map(|p| p.margin)
                .fold(f64::INFINITY, f64::min);
            assert_eq!(m.margin, Some(smallest));
            assert!(m.load_case_title.is_some());
        }
        // the zone's governing margin is the smaller one
        let governing = zone
            .modes
            .iter()
            .filter_map(|m| m.margin)
            .fold(f64::INFINITY, f64::min);
        assert_eq!(zone.margin, Some(governing));
        let messages = document
            .diagnostics
            .iter()
            .filter(|d| {
                d.check == "buckling"
                    && d.component == zone.component
                    && d.message.starts_with("Zone sill_longeron")
            })
            .count();
        assert_eq!(messages, 2, "{}", zone.component);
    }
    let listing = summary::to_listing(&document);
    assert!(listing.contains("column_buckling") && listing.contains(" crippling "));
}

/// A sill cap with a free edge at the opening stays a column however thin
/// it is: below a tenth of its width it must not change to the milder
/// plate check, which would count the free edge as supported.
#[test]
fn thin_cap_at_the_opening_stays_a_column() {
    use mulabit_core::project::buckling::BucklingMode;
    let mut project = legacy();
    let stack = project
        .laminates
        .as_mut()
        .unwrap()
        .stacks
        .iter_mut()
        .find(|s| s.name == "fuselage_sill_longeron")
        .unwrap();
    // one ply group only: 40 mm wide, 0.5 mm thick
    stack.layers.truncate(1);
    let (built, runs) = run(&project);
    let document = summary::summarize(&built, &runs, "t");
    let forward = document
        .buckling
        .zones
        .iter()
        .find(|z| z.zone == "sill_longeron" && z.component == "fuselage/forward")
        .unwrap();
    for mode in [BucklingMode::ColumnBuckling, BucklingMode::Crippling] {
        assert!(forward.modes.iter().any(|m| m.mode == mode), "{mode:?}");
    }
    assert!(document
        .buckling
        .panels
        .iter()
        .filter(|p| p.zone == "sill_longeron")
        .all(|p| !p
            .notes
            .iter()
            .any(|n| n.starts_with("freier Rand am Ausschnitt"))));
}

/// A hat smears two legs and the crown (absent: the cap height); a
/// profiled cap on a zone that also lies in the partition of the range
/// would put the flange into the whole wall: an input error.
#[test]
fn sill_profile_hat_and_zone_of_its_own() {
    use mulabit_core::project::{layup, ProfileShape, SillLongeron};
    fn sill(project: &mut Project) -> &mut SillLongeron {
        project.components.fuselage.as_mut().unwrap().cutouts[0]
            .sill_longeron
            .as_mut()
            .unwrap()
    }
    let mut hat = legacy();
    let cap = sill(&mut hat);
    cap.profile.as_mut().unwrap().shape = ProfileShape::Hat;
    let ratio = 1.0 + (2.0 * 0.025 + cap.width_m) / cap.width_m;
    let zone = cap.zone.clone();
    let factors = layup::sill_profile_factors(&hat, &zone, "fuselage_sill_longeron").unwrap();
    assert!((factors.stiffness - ratio).abs() < FLOAT_EXACT);
    assert!((factors.mass - ratio).abs() < FLOAT_EXACT);
    let mut shared = legacy();
    sill(&mut shared).zone = "skin".into();
    let errors = project::build(&shared, "t").unwrap_err().to_string();
    assert!(errors.contains("eigene Zone"), "{errors}");
}
