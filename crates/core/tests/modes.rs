//! Stick model and normal modes of the Legacy project (docs/MODES.md):
//! mass and centre of gravity of the mass case, six rigid-body modes, the
//! half models (symmetric + antisymmetric) reproduce the full spectrum,
//! classification of the first modes, lumped against consistent mass,
//! BDF export. The beam element itself is validated against closed-form
//! solutions in `src/modal/validation.rs`.

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::modal::{bdf, HingeTranslation, MassFormulation};
use mulabit_core::project::modes::{
    self, Deformation, HalfModel, ModesOptions, ModesReport, SectionSourceKind, StickComponent,
    Symmetry,
};
use mulabit_core::project::{self, summary, Built};
use mulabit_core::tolerance::FLOAT_EXACT;
use std::path::PathBuf;

/// Relative agreement of the half-model frequencies with the full model
/// [-]: the same discretization, only the plane of symmetry is constrained,
/// so they agree to the solver precision.
const HALF_MODEL_TOLERANCE: f64 = 1e-6;
/// Lumped against consistent mass, first ten elastic modes [-]: the
/// lumped mass converges with O(h^2); 0.25 m elements put them within 1 %.
const LUMPED_TOLERANCE: f64 = 1e-2;
/// Mass of the model against the mass case (rounding only).
const MASS_TOLERANCE_KG: f64 = 1e-6;
/// Lateral CG of the symmetric model (rounding only).
const CG_TOLERANCE_M: f64 = 1e-6;
/// CG x of the model against the mass breakdown [m]: the model distributes
/// the surface structures by the computed sections and the fuselage
/// structure on the element grid, the breakdown by chord^2 at
/// `mass_cg_chord_fraction` and on a 1 cm grid (Legacy: 1.7 mm).
const BREAKDOWN_CG_TOLERANCE_M: f64 = 5e-3;
/// Frequency of a rigid-body mode [Hz]: zero up to the eigen solver's
/// precision (the elastic modes start above 10 Hz).
const RIGID_BODY_HZ: f64 = 1e-2;
/// Plausible range of the first elastic mode of a light aircraft (the
/// symmetric wing bending) [Hz]: a sanity bound, not a design value.
const FIRST_MODE_RANGE_HZ: (f64, f64) = (5.0, 30.0);
/// Engine inertia against the cuboid formula [kg m^2] (values of order
/// 20 kg m^2, a short formula chain: rounding only).
const INERTIA_ROUNDING_KG_M2: f64 = 1e-9;

fn built() -> (Built, Vec<summary::DeckRun>) {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/base_projects/legacy/LEGACY_PROJECT.json");
    let built = project::load(&path).expect("Legacy project loads");
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    (built, runs)
}

fn evaluate(built: &Built, runs: &[summary::DeckRun], options: ModesOptions) -> ModesReport {
    modes::evaluate(built, runs, &options)
}

fn elastic(report: &ModesReport) -> Vec<f64> {
    report
        .modes
        .iter()
        .filter(|m| !m.rigid_body)
        .map(|m| m.frequency_hz)
        .collect()
}

#[test]
fn legacy_full_model() {
    let (built, runs) = built();
    let report = evaluate(&built, &runs, ModesOptions::default());
    assert_eq!(report.rigid_body_modes, 6, "{:?}", report.notes);
    for m in report.modes.iter().filter(|m| m.rigid_body) {
        assert!(m.frequency_hz < RIGID_BODY_HZ, "rigid {}", m.frequency_hz);
    }
    assert_eq!(elastic(&report).len(), modes::DEFAULT_ELASTIC_MODES);
    // mass and CG of mass case A
    let case = &built.project.mass_cases[0];
    assert!((report.model_mass_kg - case.mass_kg).abs() < MASS_TOLERANCE_KG);
    let cg_x = built.derived.mass_cases[0].cg_x_m;
    assert!((report.model_cg_m[0] - cg_x).abs() < BREAKDOWN_CG_TOLERANCE_M);
    assert!(report.model_cg_m[1].abs() < CG_TOLERANCE_M);
    // the distributed fuselage mass is the derived fuselage structure and
    // the fuselage paint
    let breakdown = built.derived.mass_breakdown.as_ref().unwrap();
    let paint = breakdown
        .finish
        .as_ref()
        .and_then(|f| f.components.iter().find(|c| c.component == "fuselage"))
        .map_or(0.0, |c| c.mass_kg);
    assert!(paint > 0.0);
    assert!(
        (report.fuselage_mass_kg.unwrap() - breakdown.fuselage_structure_kg - paint).abs()
            < MASS_TOLERANCE_KG
    );
    // retracted main gear on the wing beam, both sides; engine group with
    // its inertia on the fuselage
    let gear: Vec<_> = report
        .point_masses
        .iter()
        .filter(|m| m.name == "Hauptfahrwerk")
        .collect();
    assert_eq!(gear.len(), 2);
    for m in &gear {
        assert_eq!(report.nodes[m.node].component, StickComponent::Wing);
        assert!((m.mass_kg - 17.5).abs() < FLOAT_EXACT);
    }
    assert!((gear[0].position_m[1] + gear[1].position_m[1]).abs() < FLOAT_EXACT);
    let engine = report
        .point_masses
        .iter()
        .find(|m| m.name == "Triebwerksgruppe")
        .unwrap();
    assert_eq!(
        report.nodes[engine.node].component,
        StickComponent::Fuselage
    );
    // cuboid 0.90 x 0.85 x 0.60 m, 227 kg: I_xx = 227 (0.85^2 + 0.6^2)/12
    assert!(
        (engine.inertia_kg_m2[0][0] - 227.0 * (0.85f64.powi(2) + 0.36) / 12.0).abs()
            < INERTIA_ROUNDING_KG_M2
    );
    // the propeller: an item of its own with its polar moment
    let propeller = report
        .point_masses
        .iter()
        .find(|m| m.name == "Propeller")
        .unwrap();
    assert!((propeller.mass_kg - 25.0).abs() < FLOAT_EXACT);
    assert!((propeller.inertia_kg_m2[0][0] - 3.49).abs() < INERTIA_ROUNDING_KG_M2);
    // the first wing mode is the symmetric wing bending, between 5 and 30
    // Hz for a light aircraft (in the Legacy example the fuselage vertical
    // bending lies just below it, docs/MODES.md)
    let first = report
        .modes
        .iter()
        .find(|m| {
            !m.rigid_body
                && m.classification
                    .as_ref()
                    .is_some_and(|c| c.component == StickComponent::Wing)
        })
        .unwrap();
    let class = first.classification.as_ref().unwrap();
    assert_eq!(class.component, StickComponent::Wing);
    assert_eq!(class.deformation, Deformation::VerticalBending);
    assert_eq!(class.symmetry, Symmetry::Symmetric);
    assert!(
        first.frequency_hz > FIRST_MODE_RANGE_HZ.0 && first.frequency_hz < FIRST_MODE_RANGE_HZ.1
    );
    // torsion above bending
    let ratio = report.wing_torsion_bending_ratio_symmetric.unwrap();
    assert!(ratio > 1.0, "{ratio}");
    // the antisymmetric ratio does not depend on the reported count: with
    // five reported elastic modes its torsion mode lies beyond them
    let fewer = evaluate(
        &built,
        &runs,
        ModesOptions {
            elastic_modes: 5,
            ..Default::default()
        },
    );
    let pair = fewer.wing_mode_pair_antisymmetric.as_ref().unwrap();
    assert!(pair.torsion_mode > fewer.modes.len(), "{pair:?}");
    assert_eq!(
        fewer.wing_torsion_bending_ratio_antisymmetric,
        report.wing_torsion_bending_ratio_antisymmetric
    );
    assert!(report.wing_torsion_bending_ratio_antisymmetric.unwrap() > 1.0);
    // model metadata: one section pair per beam, a source per node,
    // computed sections among them, point masses with their offsets
    assert_eq!(report.beam_sections.len(), report.beams.len());
    for (b, beam) in report.beam_sections.iter().enumerate() {
        assert_eq!(beam.nodes, report.beams[b]);
        assert!(beam
            .sections
            .iter()
            .all(|s| s.ei_vertical_bending_n_m2 > 0.0));
    }
    assert!(report.nodes.iter().all(|n| n.source.is_some()));
    for kind in [
        SectionSourceKind::Computed,
        SectionSourceKind::Interpolated,
        SectionSourceKind::Extrapolated,
    ] {
        assert!(report
            .nodes
            .iter()
            .any(|n| n.source.as_ref().unwrap().kind == kind));
    }
    for m in &report.point_masses {
        let node = report.nodes[m.node].position_m;
        for ((n, o), p) in node.iter().zip(m.offset_m).zip(m.position_m) {
            assert!((n + o - p).abs() < FLOAT_EXACT);
        }
    }
    // shapes: one entry per node, largest translation 1
    for m in &report.modes {
        assert_eq!(m.shape.len(), report.nodes.len());
        let largest = m
            .shape
            .iter()
            .flat_map(|u| u[..3].iter().map(|v| v.abs()))
            .fold(0.0, f64::max);
        assert!((largest - 1.0).abs() < FLOAT_EXACT);
    }
    // the run document carries the same modes
    let run = summary::summarize(&built, &runs, "LEGACY_PROJECT.json");
    assert_eq!(run.modes.as_ref(), Some(&report));
}

#[test]
fn half_models_reproduce_the_full_spectrum() {
    let (built, runs) = built();
    let count = 8;
    let options = |half| ModesOptions {
        elastic_modes: count,
        half,
        ..Default::default()
    };
    let full = evaluate(&built, &runs, options(HalfModel::Full));
    let symmetric = evaluate(&built, &runs, options(HalfModel::Symmetric));
    let antisymmetric = evaluate(&built, &runs, options(HalfModel::Antisymmetric));
    assert_eq!(symmetric.rigid_body_modes, 3);
    assert_eq!(antisymmetric.rigid_body_modes, 3);
    assert!((2.0 * symmetric.model_mass_kg - full.model_mass_kg).abs() < MASS_TOLERANCE_KG);
    let mut halves: Vec<f64> = elastic(&symmetric)
        .into_iter()
        .chain(elastic(&antisymmetric))
        .collect();
    halves.sort_by(f64::total_cmp);
    for (f, h) in elastic(&full).iter().zip(&halves) {
        assert!(((f - h) / f).abs() < HALF_MODEL_TOLERANCE, "{f} vs {h}");
    }
    // and the full model classifies them alike
    for m in full.modes.iter().filter(|m| !m.rigid_body) {
        let class = m.classification.as_ref().unwrap();
        let half = match class.symmetry {
            Symmetry::Symmetric => &symmetric,
            Symmetry::Antisymmetric => &antisymmetric,
        };
        assert!(
            elastic(half)
                .iter()
                .any(|h| ((h - m.frequency_hz) / h).abs() < HALF_MODEL_TOLERANCE),
            "{} {:?} not in the half model",
            m.frequency_hz,
            class.symmetry
        );
    }
}

#[test]
fn lumped_mass_close_to_consistent() {
    let (built, runs) = built();
    let consistent = evaluate(&built, &runs, ModesOptions::default());
    let lumped = evaluate(
        &built,
        &runs,
        ModesOptions {
            mass_formulation: MassFormulation::Lumped,
            ..Default::default()
        },
    );
    assert_eq!(lumped.rigid_body_modes, 6, "{:?}", lumped.notes);
    assert!((lumped.model_mass_kg - consistent.model_mass_kg).abs() < MASS_TOLERANCE_KG);
    for (a, b) in elastic(&consistent).iter().zip(&elastic(&lumped)) {
        assert!(((a - b) / a).abs() < LUMPED_TOLERANCE, "{a} vs {b}");
    }
}

/// Relative rounding of a BDF real (10 significant digits, `{:.9E}`).
const BDF_REAL_REL: f64 = 1e-9;

#[test]
fn bdf_export_cards() {
    let (built, runs) = built();
    let options = ModesOptions::default();
    let stick = modes::build_model(&built, &runs, &options).unwrap();
    let deck = bdf::write(&stick.model, "Legacy", 16).unwrap();
    let count = |card: &str| deck.lines().filter(|l| l.starts_with(card)).count();
    // auxiliary grids of the actuator springs, each the dependent of one
    // RBE2 (123456)
    let auxiliary = count("GRID,") - stick.model.nodes.len();
    assert!(auxiliary >= stick.model.springs.len());
    assert_eq!(count("CBEAM,"), stick.model.beams.len());
    assert_eq!(count("PBEAM,"), stick.model.beams.len());
    assert_eq!(
        count("RBE2,"),
        stick.model.rigid_links.len() + stick.model.hinge_links.len() + auxiliary
    );
    // spherical hinges: RBE2 on the translations only (CM 123 locating,
    // 23 sliding in the hinge system), one axis system each; the hinge
    // reactions carry no moments
    let rbe2 = |cm: &str| {
        deck.lines()
            .filter(|l| l.starts_with("RBE2,") && l.split(',').nth(3) == Some(cm))
            .count()
    };
    let sliding = stick
        .model
        .hinge_links
        .iter()
        .filter(|h| h.translation == HingeTranslation::Sliding)
        .count();
    assert!(sliding > 0);
    assert!(stick
        .model
        .hinge_links
        .iter()
        .all(|h| !h.axis_rotation_locked));
    assert_eq!(rbe2("123"), stick.model.hinge_links.len() - sliding);
    assert_eq!(rbe2("23"), sliding);
    assert_eq!(
        rbe2("123456"),
        stick.model.rigid_links.len() + auxiliary,
        "only the rigid links and the spring grids tie rotations"
    );
    assert_eq!(count("CELAS2,"), stick.model.springs.len());
    // the wing on four rigid fittings (carry-through): one MPC equation per
    // transmitted direction, main spar x y z, rear spar x z
    assert_eq!(stick.model.fittings.len(), 4);
    assert_eq!(count("MPC,"), 2 * (3 + 2));
    assert!(deck.contains("MPC = 2"));
    assert_eq!(
        count("CORD2R,"),
        stick.model.hinge_links.len() + stick.model.springs.len()
    );
    assert!(count("CONM2,") >= stick.model.point_masses.len());
    // I12 = EI_12 on the first, the shear factors K = k G A / EA on the third
    // PBEAM line (E = G = 1, A = EA); 0 = rigid in shear, never blank (1.0)
    let lines: Vec<&str> = deck.lines().collect();
    let mut checked = 0;
    for (index, beam) in stick.model.beams.iter().enumerate() {
        let mean = mulabit_core::modal::BeamSection::lerp(&beam.section_a, &beam.section_b, 0.5);
        let at = lines
            .iter()
            .position(|l| l.starts_with(&format!("PBEAM,{},", index + 1)))
            .unwrap();
        let numbers = |line: &str, skip: usize| -> Vec<f64> {
            let fields = line.split(',').skip(skip);
            fields.map(|f| f.parse().unwrap()).collect()
        };
        let i12 = numbers(lines[at], 3)[3];
        assert!((i12 - mean.ei_12_n_m2).abs() <= BDF_REAL_REL * mean.ei_12_n_m2.abs());
        let fields = numbers(lines[at + 2], 1);
        assert_eq!(fields.len(), 2);
        let (Some(kv), Some(kw)) = (mean.shear_stiffness_v_n, mean.shear_stiffness_w_n) else {
            continue;
        };
        let rel = |a: f64, b: f64| ((a - b) / b).abs();
        assert!(
            rel(fields[0], kv / mean.ea_n) < BDF_REAL_REL,
            "{}",
            lines[at + 2]
        );
        assert!(
            rel(fields[1], kw / mean.ea_n) < BDF_REAL_REL,
            "{}",
            lines[at + 2]
        );
        checked += 1;
    }
    assert!(
        checked > stick.model.beams.len() / 2,
        "{checked} shear-flexible elements"
    );
    assert!(deck.starts_with("$") && deck.trim_end().ends_with("ENDDATA"));
    assert!(deck.contains("SOL 103") && deck.contains("EIGRL,1,,,16"));
}

/// Position agreement of the fuselage beam with the neutral axis of a
/// computed section [m] (rounding only).
const NEUTRAL_AXIS_TOLERANCE_M: f64 = 1e-9;

#[test]
fn fuselage_beam_on_the_neutral_axis() {
    use mulabit_core::consts::CM_PER_M;
    use mulabit_core::output::json::SectionRun;
    let (built, runs) = built();
    let stick = modes::build_model(&built, &runs, &ModesOptions::default()).unwrap();
    let fuselage = built.project.components.fuselage.as_ref().unwrap();
    let nodes: Vec<[f64; 3]> = stick
        .model
        .nodes
        .iter()
        .zip(&stick.components)
        .filter(|(_, c)| **c == StickComponent::Fuselage)
        .map(|(n, _)| n.position_m)
        .collect();
    let node_z = |x: f64| {
        nodes
            .iter()
            .find(|p| (p[0] - x).abs() < NEUTRAL_AXIS_TOLERANCE_M)
            .unwrap_or_else(|| panic!("no fuselage node at x = {x}"))[2]
    };
    // at every computed section: fuselage axis + E-weighted centroid; at
    // the spar frames the clamp sections of the cantilevers (the
    // carry-through deck's end sections are not stations)
    let frames = [2.447, 2.985];
    let mut neutral = Vec::new();
    for run in &runs {
        for s in &run.output.sections {
            if !matches!(s.run, SectionRun::FuselageVertical) {
                continue;
            }
            if run.deck.name == "carry_through"
                && frames
                    .iter()
                    .any(|x| (x - s.position_m).abs() < NEUTRAL_AXIS_TOLERANCE_M)
            {
                continue;
            }
            let Some(solution) = &s.solution else {
                continue;
            };
            let z = fuselage.height_at(s.position_m).unwrap().axis_z_m
                + solution.centroid_y_cm / CM_PER_M;
            assert!(
                (node_z(s.position_m) - z).abs() < NEUTRAL_AXIS_TOLERANCE_M,
                "x = {}: node z {} vs neutral axis {z}",
                s.position_m,
                node_z(s.position_m)
            );
            neutral.push((s.position_m, z));
        }
    }
    neutral.sort_by(|a, b| a.0.total_cmp(&b.0));
    neutral.dedup_by(|a, b| (a.0 - b.0).abs() < NEUTRAL_AXIS_TOLERANCE_M);
    // between two computed sections the beam is the straight line between
    // their neutral axes (no kink at the cockpit outline); between the
    // spar frames it dips to the clipped carry-through section
    for w in neutral.windows(2) {
        let (front, rear) = (w[0], w[1]);
        for p in nodes.iter().filter(|p| p[0] > front.0 && p[0] < rear.0) {
            let t = (p[0] - front.0) / (rear.0 - front.0);
            let z = front.1 + t * (rear.1 - front.1);
            assert!((p[2] - z).abs() < NEUTRAL_AXIS_TOLERANCE_M, "{p:?} vs {z}");
        }
    }
    // the carry-through section is a station; with the cantilever
    // clamp sections open under the canopy too (sill 0.07 m) it no longer
    // lies below them
    assert!(neutral
        .iter()
        .any(|(x, _)| (x - 2.716).abs() < NEUTRAL_AXIS_TOLERANCE_M));
}

/// Hinge inertia of a hinged surface against the rigid point masses [-]:
/// the beam integrates the mass linearly between its nodes, the rigid
/// model lumps it at the element midpoints (O(h^2)).
const HINGE_INERTIA_TOLERANCE: f64 = 1e-2;
/// Model CG of the hinged against the rigid control surfaces [m]: the same
/// masses, distributed along the surface beam instead of lumped at the
/// midpoints.
const SURFACE_CG_TOLERANCE_M: f64 = 1e-4;
/// The rigid control-surface model (docs/MODES.md, Legacy, fuselage
/// shell aft of the firewall, propeller item, paint, larger fuselage
/// items, structure correlated to the POH empty CG, transverse shear
/// flexibility and EI_12 from the sections, wing on the carry-through
/// fittings with the canopy cutout measured from the POH, open sections
/// inside it with the side-wall-couple torsion GJ_eq, sill longerons
/// with their profile flange in the sections, stations in the planform
/// axes of a swept beam axis, 2026-12-15; before 13.567, 15.203, 12.925,
/// 15.004, 15.443, ...): modes 7..16 [Hz], printed to 3 decimals. Since
/// 2026-12-27 with the lay-ups that hold (box skin core 7 mm, control skins
/// 4 mm, rear longeron solid); before 13.566, 15.192, 15.788, ...
const RIGID_MODEL_HZ: [f64; 10] = [
    13.559, 15.191, 15.781, 17.969, 19.410, 21.283, 23.706, 24.441, 35.601, 37.240,
];
const PRINTED_HZ: f64 = 5e-4;
/// Wing in-plane bending with hinged surfaces against the rigid masses
/// [-]: with the outer hinge sliding along the hinge axis the surfaces no
/// longer act as a flange behind the elastic axis (both hinges locating:
/// +10 %); what remains is the surface's own bending between the hinges
/// and the changed mass coupling (Legacy: +0.6 % / -0.8 %).
const IN_PLANE_TOLERANCE: f64 = 2e-2;

/// Elastic modes of the hinged-surface test: with spherical hinges the
/// surfaces bend freely between their hinges, the elevator rotation mode
/// lies above the coupled elevator bending-rotation modes (Legacy: the
/// 48th elastic mode, 113 Hz).
const HINGED_ELASTIC_MODES: usize = 50;

#[test]
fn hinged_control_surfaces() {
    use mulabit_core::project::model::ControlSurfaceModel;
    let (model, runs) = built();
    let with = |model| ModesOptions {
        control_surfaces: Some(model),
        elastic_modes: HINGED_ELASTIC_MODES,
        ..Default::default()
    };
    let rigid = evaluate(&model, &runs, with(ControlSurfaceModel::Rigid));
    let hinged = evaluate(&model, &runs, with(ControlSurfaceModel::Hinged));
    assert_eq!(hinged.control_surface_model, ControlSurfaceModel::Hinged);
    assert_eq!(hinged.rigid_body_modes, 6, "{:?}", hinged.notes);
    // the rigid option keeps the model before the hinges (the example
    // with its canopy cutout)
    let (full, full_runs) = built();
    let rigid_full = evaluate(
        &full,
        &full_runs,
        ModesOptions {
            control_surfaces: Some(ControlSurfaceModel::Rigid),
            elastic_modes: RIGID_MODEL_HZ.len(),
            ..Default::default()
        },
    );
    for (f, reference) in elastic(&rigid_full).iter().zip(RIGID_MODEL_HZ) {
        assert!((f - reference).abs() < PRINTED_HZ, "{f} vs {reference}");
    }
    // same masses, CG and hinge inertias
    assert!((rigid.model_mass_kg - hinged.model_mass_kg).abs() < MASS_TOLERANCE_KG);
    for k in 0..3 {
        assert!((rigid.model_cg_m[k] - hinged.model_cg_m[k]).abs() < SURFACE_CG_TOLERANCE_M);
    }
    assert_eq!(rigid.control_surfaces.len(), hinged.control_surfaces.len());
    for (r, h) in rigid.control_surfaces.iter().zip(&hinged.control_surfaces) {
        assert!(!r.hinged && h.hinged, "{}", h.name);
        assert!((r.mass_kg - h.mass_kg).abs() < MASS_TOLERANCE_KG);
        let relative = (r.hinge_inertia_kg_m2 - h.hinge_inertia_kg_m2) / r.hinge_inertia_kg_m2;
        assert!(
            relative.abs() < HINGE_INERTIA_TOLERANCE,
            "{} {relative}",
            h.name
        );
        assert!(
            (r.static_moment_kg_m - h.static_moment_kg_m).abs()
                < HINGE_INERTIA_TOLERANCE * r.static_moment_kg_m.abs()
        );
        // Legacy: every surface with its actuator spring, f0 = sqrt(k/I)/2pi
        let k = h
            .actuator_stiffness_n_m_per_rad
            .expect("Legacy actuator stiffness");
        let f0 = h.uncoupled_rotation_frequency_hz.unwrap();
        let expected = (k / h.hinge_inertia_kg_m2).sqrt() / (2.0 * std::f64::consts::PI);
        assert!((f0 - expected).abs() < FLOAT_EXACT);
    }
    // aileron: underbalanced despite its mass balance (S = m e - m_b d)
    let aileron = hinged
        .control_surfaces
        .iter()
        .find(|s| s.name == "aileron")
        .unwrap();
    assert!(aileron.mass_balance_kg > 0.0);
    assert_eq!(aileron.static_balance, modes::StaticBalance::Underbalanced);
    // the sliding outer hinge: no flange effect on the wing in-plane bending
    for symmetry in [Symmetry::Symmetric, Symmetry::Antisymmetric] {
        let in_plane = |report: &ModesReport| {
            report
                .modes
                .iter()
                .find(|m| {
                    m.classification.as_ref().is_some_and(|c| {
                        c.component == StickComponent::Wing
                            && c.deformation == Deformation::InPlaneBending
                            && c.symmetry == symmetry
                    })
                })
                .unwrap()
                .frequency_hz
        };
        let (r, h) = (in_plane(&rigid), in_plane(&hinged));
        assert!(
            ((h - r) / r).abs() < IN_PLANE_TOLERANCE,
            "{symmetry:?} {r} {h}"
        );
    }
    assert_eq!(hinged.hinges.iter().filter(|h| h.axial_released).count(), 7);
    // two hinges per surface (7 surfaces), one spring each
    assert_eq!(hinged.hinges.len(), 14);
    assert_eq!(hinged.actuator_springs.len(), 7);
    // surface rotation modes are found and labelled
    let rotation = |component: StickComponent| {
        hinged.modes.iter().find(|m| {
            m.classification
                .as_ref()
                .is_some_and(|c| c.component == component && c.deformation == Deformation::Rotation)
        })
    };
    for component in [
        StickComponent::Aileron,
        StickComponent::Elevator,
        StickComponent::Rudder,
    ] {
        let mode = rotation(component).unwrap_or_else(|| panic!("{component:?}"));
        assert!(mode.label.contains("Drehschwingung"), "{}", mode.label);
    }
    let aileron_mode = rotation(StickComponent::Aileron).unwrap();
    assert!(aileron_mode.label.contains("Querruder-Drehschwingung"));
}

#[test]
fn spherical_hinges_no_spurious_mechanisms() {
    let (mut built, runs) = built();
    // the hinge RBE2 tie translations only, with a locked actuator also
    // the rotation 4 about the hinge axis (hinge system): never a
    // transverse moment
    let hinge_cards = |built: &Built| -> Vec<String> {
        let stick = modes::build_model(built, &runs, &ModesOptions::default()).unwrap();
        let deck = bdf::write(&stick.model, "Legacy", 16).unwrap();
        deck.lines()
            .filter(|l| l.starts_with("RBE2,"))
            .filter_map(|l| l.split(',').nth(3).map(str::to_string))
            .filter(|cm| cm != "123456")
            .collect()
    };
    let spring = hinge_cards(&built);
    assert!(!spring.is_empty());
    assert!(
        spring.iter().all(|cm| cm == "123" || cm == "23"),
        "{spring:?}"
    );
    // locked actuators (no stiffness given): still exactly the rigid-body
    // modes at zero, full and half models
    let c = &mut built.project.components;
    let lists = std::iter::once(&mut c.wing.control_surfaces)
        .chain(c.horizontal_tail.as_mut().map(|t| &mut t.control_surfaces))
        .chain(c.vertical_tail.as_mut().map(|f| &mut f.control_surfaces));
    for list in lists {
        for surface in list.iter_mut() {
            surface.actuator_stiffness_n_m_per_rad = None;
        }
    }
    let locked = hinge_cards(&built);
    assert!(locked
        .iter()
        .all(|cm| ["123", "23", "1234", "234", "4"].contains(&cm.as_str())));
    assert!(locked.iter().any(|cm| cm.contains('4')), "{locked:?}");
    for (half, rigid) in [
        (HalfModel::Full, 6),
        (HalfModel::Symmetric, 3),
        (HalfModel::Antisymmetric, 3),
    ] {
        let report = evaluate(
            &built,
            &runs,
            ModesOptions {
                half,
                ..Default::default()
            },
        );
        assert_eq!(
            report.rigid_body_modes, rigid,
            "{half:?} {:?}",
            report.notes
        );
    }
}

/// Firewall of the Legacy fuselage [m] (frame `firewall`, FS 64.6).
const LEGACY_FIREWALL_X_M: f64 = 1.641;

#[test]
fn fuselage_structure_only_aft_of_the_firewall() {
    use mulabit_core::project::masses::{self, StructureBound};
    let (mut built, runs) = built();
    let range = masses::fuselage_structure_range(&built.project).unwrap();
    assert_eq!(range.start_m, LEGACY_FIREWALL_X_M);
    assert_eq!(range.bound, StructureBound::FromFirewall);
    // line mass of the breakdown: from the firewall, the whole structure
    let table = masses::fuselage_structure_line_mass(&built.project, 188.9, None);
    assert!((table[0].0 - LEGACY_FIREWALL_X_M).abs() < FLOAT_EXACT);
    // stick model: no shell mass on the elements ahead of the firewall
    let stick = modes::build_model(&built, &runs, &ModesOptions::default()).unwrap();
    for beam in stick.model.beams.iter().filter(|b| {
        stick.components[b.node_a] == StickComponent::Fuselage
            && stick.model.nodes[b.node_b].position_m[0] <= LEGACY_FIREWALL_X_M + FLOAT_EXACT
    }) {
        assert_eq!(beam.section_a.mass_kg_per_m, 0.0);
        assert_eq!(beam.section_b.mass_kg_per_m, 0.0);
    }
    let fuselage = built.project.components.fuselage.clone().unwrap();
    let (nose, tail) = fuselage.x_range_m().unwrap();
    // engine CG aft of the firewall (pusher): the compartment is
    // firewall … tail, the structure nose … firewall
    let pusher =
        masses::fuselage_structure_range_m(&fuselage, Some(LEGACY_FIREWALL_X_M + 0.3)).unwrap();
    assert_eq!(
        (pusher.start_m, pusher.end_m, pusher.bound),
        (nose, LEGACY_FIREWALL_X_M, StructureBound::ToFirewall)
    );
    // an entered compartment overrides the firewall rule
    let mut entered = fuselage.clone();
    entered.engine_compartment = Some(project::model::EngineCompartment {
        x_start_m: 4.0,
        x_end_m: tail + 1.0,
    });
    let range = masses::fuselage_structure_range_m(&entered, None).unwrap();
    assert_eq!(
        (range.start_m, range.end_m, range.bound),
        (nose, 4.0, StructureBound::Entered)
    );
    // ... and must reach an end of the outline
    entered.engine_compartment = Some(project::model::EngineCompartment {
        x_start_m: 2.0,
        x_end_m: 3.0,
    });
    let mut invalid = built.project.clone();
    invalid.components.fuselage = Some(entered);
    assert!(project::validate(&invalid)
        .iter()
        .any(|e| e.to_string().contains("engine_compartment")));
    // without a firewall frame: the whole length from the nose
    let fuselage = built.project.components.fuselage.as_mut().unwrap();
    fuselage
        .frames
        .retain(|f| f.purpose != project::model::FramePurpose::Firewall);
    let range = masses::fuselage_structure_range(&built.project).unwrap();
    assert_eq!(
        (range.start_m, range.end_m, range.bound),
        (nose, tail, StructureBound::Whole)
    );
}
