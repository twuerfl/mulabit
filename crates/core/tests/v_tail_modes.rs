//! V-tail in the stick model (docs/MODES.md "Surfaces with dihedral"):
//! stiffness of an inclined beam by hand, panel bending against the
//! cantilever frequency, mass, centre of gravity and inertia against a
//! closed form, half models against the full model, mode names. Synthetic
//! project: the public Legacy example with its tails replaced.

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::modal::{BeamElement, BeamSection, Model, DOFS_PER_NODE};
use mulabit_core::project::derive::SurfaceGeometry;
use mulabit_core::project::modes::{
    self, Deformation, HalfModel, ModeClass, ModesOptions, ModesReport, StickComponent, StickModel,
    Symmetry,
};
use mulabit_core::project::{self, summary, Built, ControlSurfaceModel, HorizontalSurfaceRole};
use serde_json::{json, Value};
use std::f64::consts::PI;

#[path = "common/v_tail_project.rs"]
mod v_tail_project;
use v_tail_project::v_tail_json;

const DIHEDRAL_DEG: f64 = 35.0;
/// Closed forms against the model [-]: round-off of short formula chains.
const EXACT: f64 = 1e-9;
/// Half models against the full model [-] (as tests/modes.rs).
const HALF_MODEL_TOLERANCE: f64 = 1e-6;
/// Cantilever frequency of 6 or more cubic elements on a held, stiff
/// fuselage against the continuum [-].
const CANTILEVER_TOLERANCE: f64 = 1e-3;
/// First clamped-free root beta L (Blevins, table 8-1).
const CANTILEVER_ROOT: f64 = 1.875_104_07;
/// Panel length of the synthetic tail [m] (true length).
const PANEL_M: f64 = 1.279;

fn run(value: &Value) -> (Built, Vec<summary::DeckRun>) {
    let project = project::from_json(&value.to_string()).unwrap();
    let built = project::build(&project, "v_tail_modes.json").unwrap();
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    (built, runs)
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|k| a[k] * b[k]).sum()
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn geometry(dihedral_deg: f64) -> SurfaceGeometry {
    let project = project::from_json(&v_tail_json(dihedral_deg).to_string()).unwrap();
    SurfaceGeometry::new(project.components.horizontal_tail.as_ref().unwrap(), 0.25)
}

/// Tip compliance of a cantilever with dihedral and sweep in the panel:
/// C = L^3/3 (n n^T / EI_w + t t^T / EI_v) + L/EA d d^T with d along the
/// beam, n the panel normal and t = d x n in the panel.
#[test]
fn inclined_beam_stiffness_by_hand() {
    let (sin_g, cos_g) = DIHEDRAL_DEG.to_radians().sin_cos();
    let (sin_s, cos_s) = 12.0f64.to_radians().sin_cos();
    let (length, ei_w, ei_v, ea) = (1.3, 2.0e4, 1.5e5, 4.0e7);
    let section = BeamSection {
        ea_n: ea,
        ei_w_n_m2: ei_w,
        ei_v_n_m2: ei_v,
        gj_n_m2: 1.0e4,
        ..Default::default()
    };
    for side in [1.0, -1.0] {
        let d = [sin_s, side * cos_s * cos_g, cos_s * sin_g];
        let n = [0.0, -side * sin_g, cos_g];
        let t = cross(d, n);
        let normal = geometry(DIHEDRAL_DEG).panel_normal(side);
        assert!((0..3).all(|k| (normal[k] - n[k]).abs() < EXACT));
        let mut model = Model::default();
        for i in 0..=4 {
            let s = length * i as f64 / 4.0;
            model.add_node(d.map(|v| v * s), 0);
        }
        for i in 0..4 {
            model.beams.push(BeamElement {
                node_a: i,
                node_b: i + 1,
                up: normal,
                section_a: section,
                section_b: section,
            });
        }
        model.constraints.extend((0..DOFS_PER_NODE).map(|k| (0, k)));
        let bending = length * length * length / 3.0;
        for column in 0..3 {
            let mut force = vec![0.0; model.dof_count()];
            force[4 * DOFS_PER_NODE + column] = 1.0;
            let u = model.static_displacements(&force).unwrap();
            for row in 0..3 {
                let hand = bending * (n[row] * n[column] / ei_w + t[row] * t[column] / ei_v)
                    + length / ea * d[row] * d[column];
                let value = u[4 * DOFS_PER_NODE + row];
                assert!(
                    (value - hand).abs() < EXACT * bending / ei_w,
                    "C[{row}][{column}] {value:e} vs {hand:e}"
                );
            }
        }
    }
}

/// Uniform section of the closed-form tests.
const PANEL_SECTION: BeamSection = BeamSection {
    ea_n: 1.0e9,
    ei_w_n_m2: 6.0e3,
    ei_v_n_m2: 2.0e5,
    ei_12_n_m2: 0.0,
    gj_n_m2: 5.0e6,
    shear_stiffness_w_n: None,
    shear_stiffness_v_n: None,
    mass_kg_per_m: 4.0,
    torsional_inertia_kg_m: 0.05,
    mass_offset_y_m: 0.0,
    mass_offset_z_m: 0.0,
};

/// The stick model of a V-tail with constant chord, the panels with
/// [`PANEL_SECTION`] and no point masses. The shear centre moves along the
/// chord with the lay-up steps; its nodes are put on the straight line of
/// the panel they are checked to lie on otherwise.
fn uniform_panels(dihedral_deg: f64) -> StickModel {
    let mut p = v_tail_json(dihedral_deg);
    let tail = &mut p["components"]["horizontal_tail"];
    tail["planform"] = json!({
        "chord": [{"y_m": 0.0, "chord_m": 0.75}, {"y_m": PANEL_M, "chord_m": 0.75}],
        "leading_edge": [{"y_m": 0.0, "x_m": 0.0}, {"y_m": PANEL_M, "x_m": 0.0}],
        "tip_ellipse_length_m": 0.0,
        "tip_ellipse_leading_edge_offset_m": 0.0,
        "profile_cm_half": 0.0
    });
    let (built, runs) = run(&p);
    let options = ModesOptions {
        control_surfaces: Some(ControlSurfaceModel::Rigid),
        ..Default::default()
    };
    let mut stick = modes::build_model(&built, &runs, &options).unwrap();
    for beam in &mut stick.model.beams {
        if stick.components[beam.node_a] == StickComponent::HorizontalTail {
            beam.section_a = PANEL_SECTION;
            beam.section_b = PANEL_SECTION;
        }
    }
    stick.model.point_masses.clear();
    let (sin_g, cos_g) = dihedral_deg.to_radians().sin_cos();
    let tail = tail_nodes(&stick);
    let root = stick.model.nodes[tail[0]].position_m;
    assert_eq!(root[1], 0.0);
    for &node in &tail {
        let p = &mut stick.model.nodes[node].position_m;
        let side = if p[1] < 0.0 { -1.0 } else { 1.0 };
        let arm = [0.0, p[1], p[2] - root[2]];
        let height = dot(arm, [0.0, -side * sin_g, cos_g]);
        let along = dot(arm, [0.0, side * cos_g, sin_g]);
        assert!(height.abs() < 1e-3, "{height} m off the panel plane");
        assert!((along - stick.node_info[node].0).abs() < 2e-2);
        *p = [root[0], side * along * cos_g, root[2] + along * sin_g];
    }
    stick
}

/// Length of the (right) panel axis of [`uniform_panels`] [m].
fn panel_length(stick: &StickModel) -> f64 {
    let tail = tail_nodes(stick);
    let at = |n: usize| stick.model.nodes[n].position_m;
    let root = at(tail[0]);
    tail.iter()
        .map(|&n| at(n)[1].hypot(at(n)[2] - root[2]))
        .fold(0.0, f64::max)
}

fn tail_nodes(stick: &StickModel) -> Vec<usize> {
    (0..stick.components.len())
        .filter(|&n| stick.components[n] == StickComponent::HorizontalTail)
        .collect()
}

#[test]
fn panel_bending_on_a_held_fuselage_is_the_cantilever() {
    for dihedral_deg in [20.0, DIHEDRAL_DEG, 45.0] {
        let mut stick = uniform_panels(dihedral_deg);
        let tail = tail_nodes(&stick);
        let length = panel_length(&stick);
        // everything but the panels: held
        let held: Vec<usize> = (0..stick.components.len())
            .filter(|n| !tail.contains(n))
            .collect();
        let model = &mut stick.model;
        model
            .beams
            .retain(|b| stick.components[b.node_a] == StickComponent::HorizontalTail);
        model.fittings.clear();
        model.hinge_links.clear();
        let dependent: Vec<usize> = model.rigid_links.iter().map(|l| l.dependent).collect();
        for &node in held.iter().filter(|n| !dependent.contains(n)) {
            for dof in 0..DOFS_PER_NODE {
                model.constraints.push((node, dof));
            }
        }
        let modes = model.modes(Some(2)).unwrap();
        let hand = CANTILEVER_ROOT.powi(2)
            * (PANEL_SECTION.ei_w_n_m2 / (PANEL_SECTION.mass_kg_per_m * length.powi(4))).sqrt()
            / (2.0 * PI);
        let (sin_g, cos_g) = dihedral_deg.to_radians().sin_cos();
        for (f, shape) in modes.frequencies_hz.iter().zip(&modes.shapes) {
            assert!(
                (f / hand - 1.0).abs() < CANTILEVER_TOLERANCE,
                "{dihedral_deg} deg: {f} Hz vs {hand} Hz"
            );
            // both tips move normal to their panels
            for side in [1.0, -1.0] {
                let tip = *tail
                    .iter()
                    .max_by(|&&a, &&b| {
                        let y = |n: usize| side * model.nodes[n].position_m[1];
                        y(a).total_cmp(&y(b))
                    })
                    .unwrap();
                let u: [f64; 3] = std::array::from_fn(|k| shape[DOFS_PER_NODE * tip + k]);
                let along = [0.0, side * cos_g, sin_g];
                let normal = [0.0, -side * sin_g, cos_g];
                assert!(dot(u, along).abs() < 1e-5 * dot(u, normal).abs().max(1e-3));
            }
        }
        assert!((modes.frequencies_hz[1] / modes.frequencies_hz[0] - 1.0).abs() < 1e-9);
    }
}

#[test]
fn mass_cg_and_inertia_of_the_panels_by_hand() {
    let mut stick = uniform_panels(DIHEDRAL_DEG);
    let tail = tail_nodes(&stick);
    let b = panel_length(&stick);
    let model = &mut stick.model;
    model
        .beams
        .retain(|b| stick.components[b.node_a] == StickComponent::HorizontalTail);
    let root = model.nodes[tail[0]].position_m;
    let (sin_g, cos_g) = DIHEDRAL_DEG.to_radians().sin_cos();
    // two thin bars of the length b from the common root
    let (mass, cg) = model.mass_properties().unwrap();
    let m = 2.0 * PANEL_SECTION.mass_kg_per_m * b;
    assert!((mass / m - 1.0).abs() < EXACT);
    assert!((cg[0] - root[0]).abs() < EXACT && cg[1].abs() < EXACT);
    assert!((cg[2] - (root[2] + 0.5 * b * sin_g)).abs() < EXACT);
    let i = model.inertia_about_cg().unwrap();
    let own = 2.0 * PANEL_SECTION.torsional_inertia_kg_m * b;
    let (y2, z2) = (
        m * b * b / 3.0 * cos_g * cos_g,
        m * b * b / 12.0 * sin_g * sin_g,
    );
    for (value, hand) in [
        (i[0][0], y2 + z2),
        (i[1][1], z2 + own * cos_g * cos_g),
        (i[2][2], y2 + own * sin_g * sin_g),
    ] {
        assert!((value / hand - 1.0).abs() < EXACT, "{value} vs {hand}");
    }
    assert!(i[0][1].abs() < EXACT && i[0][2].abs() < EXACT && i[1][2].abs() < EXACT);
}

/// The whole aircraft: mass, centre of gravity and inertia of the model
/// against the sum over the reported beams and masses, and the mass
/// matrix under rigid-body rotations.
#[test]
fn mass_properties_of_the_aircraft() {
    let (built, runs) = run(&v_tail_json(DIHEDRAL_DEG));
    let report = modes::evaluate(&built, &runs, &ModesOptions::default());
    let case = &built.project.mass_cases[0];
    assert!((report.model_mass_kg - case.mass_kg).abs() < 1e-6);
    assert!(report.model_cg_m[1].abs() < 1e-9);
    let stick = modes::build_model(&built, &runs, &ModesOptions::default()).unwrap();
    let (_, m) = stick.model.assemble().unwrap();
    let n = stick.model.dof_count();
    let cg = report.model_cg_m;
    let inertia = report.model_inertia_kg_m2.unwrap();
    let rotation = |axis: usize| -> Vec<f64> {
        let w: [f64; 3] = std::array::from_fn(|k| f64::from(u8::from(k == axis)));
        stick
            .model
            .nodes
            .iter()
            .flat_map(|node| {
                let r = std::array::from_fn(|k| node.position_m[k] - cg[k]);
                let u = cross(w, r);
                [u[0], u[1], u[2], w[0], w[1], w[2]]
            })
            .collect()
    };
    for i in 0..3 {
        for j in 0..3 {
            let (a, b) = (rotation(i), rotation(j));
            let value: f64 = (0..n)
                .map(|r| a[r] * (0..n).map(|c| m[r * n + c] * b[c]).sum::<f64>())
                .sum();
            assert!(
                (value - inertia[i][j]).abs() < 1e-6 * inertia[2][2],
                "I[{i}][{j}] {value} vs {}",
                inertia[i][j]
            );
        }
    }
    // the tail rows of the breakdown by hand: structure mass 12 - 2.4 kg
    // at 32 % chord, along the panel with chord^2 (0.9 -> 0.6 m; the
    // elliptic tip of 5 cm moves it inboard by millimetres)
    let breakdown = built.derived.mass_breakdown.as_ref().unwrap();
    let row = breakdown.cases[0]
        .rows
        .iter()
        .find(|r| r.name == "horizontal_tail")
        .unwrap();
    assert!((row.mass_kg - 9.6).abs() < EXACT);
    assert!(row.label.starts_with("V-Leitwerk"), "{}", row.label);
    let (c0, c1) = (0.9, 0.6);
    let moment = PANEL_M.powi(2) * (c0 * c0 + 2.0 * c0 * c1 + 3.0 * c1 * c1) / 12.0;
    let y = moment / (PANEL_M * (c0 * c0 + c0 * c1 + c1 * c1) / 3.0);
    let chord = c0 + (c1 - c0) * y / PANEL_M;
    let (sin_g, cos_g) = DIHEDRAL_DEG.to_radians().sin_cos();
    // incidence -3.52 deg: the chord line rises aft
    let z = 0.23 + y * sin_g + 0.32 * chord * 3.52f64.to_radians().sin() * cos_g;
    let cg = row.cg_m.unwrap();
    assert_eq!(cg[1], 0.0);
    assert!((cg[2] - z).abs() < 0.01, "{} vs {z}", cg[2]);
}

#[test]
fn half_models_and_names() {
    // a control circuit of twice the stiffness: with 1000 N m/rad the panel
    // bending (36 Hz) shares its energy evenly with the ruddervator rotation
    // and its name depends on the lay-up of the skins
    let mut value = v_tail_json(DIHEDRAL_DEG);
    value["components"]["horizontal_tail"]["control_surfaces"][0]
        ["actuator_stiffness_n_m_per_rad"] = json!(2000.0);
    let (built, runs) = run(&value);
    let count = 30;
    let evaluate = |half| -> ModesReport {
        modes::evaluate(
            &built,
            &runs,
            &ModesOptions {
                elastic_modes: count,
                half,
                ..Default::default()
            },
        )
    };
    let full = evaluate(HalfModel::Full);
    assert_eq!(full.rigid_body_modes, 6);
    assert_eq!(full.horizontal_surface_role, HorizontalSurfaceRole::VTail);
    assert!(!full.notes.iter().any(|n| n.contains("ohne V-Stellung")));
    let halves = [
        (Symmetry::Symmetric, evaluate(HalfModel::Symmetric)),
        (Symmetry::Antisymmetric, evaluate(HalfModel::Antisymmetric)),
    ];
    for (symmetry, half) in &halves {
        assert_eq!(half.rigid_body_modes, 3);
        let of_full: Vec<_> = full
            .modes
            .iter()
            .filter(|m| {
                m.classification
                    .as_ref()
                    .is_some_and(|c| c.symmetry == *symmetry)
            })
            .collect();
        let of_half: Vec<_> = half.modes.iter().filter(|m| !m.rigid_body).collect();
        assert!(of_full.len() > 10);
        for (a, b) in of_full.iter().zip(&of_half) {
            assert!(
                (a.frequency_hz / b.frequency_hz - 1.0).abs() < HALF_MODEL_TOLERANCE,
                "{} {} vs {} {}",
                a.label,
                a.frequency_hz,
                b.label,
                b.frequency_hz
            );
            assert_eq!(a.label, b.label);
        }
    }
    // the symmetric panel bending is found and named (the antisymmetric
    // one couples with the soft rear fuselage here)
    let mode = full
        .modes
        .iter()
        .find(|m| m.label == "1. VLW-Flächenbiegung symmetrisch")
        .unwrap();
    let class = mode.classification.clone().unwrap();
    assert_eq!(class.component, StickComponent::HorizontalTail);
    assert_eq!(class.deformation, Deformation::VerticalBending);
    let listing = modes::to_listing(&full);
    assert!(listing.contains("1st V-tail panel bending, symmetric"));
    assert!(listing.contains("ruddervator rotation"));
    // names by role
    let name = |component, symmetry, role| {
        modes::label(
            &ModeClass {
                component,
                symmetry,
                ..class.clone()
            },
            role,
        )
    };
    use HorizontalSurfaceRole::{Canard, Tail, VTail};
    let (tail, elevator) = (StickComponent::HorizontalTail, StickComponent::Elevator);
    for (component, role, hand) in [
        (tail, VTail, "1. VLW-Flächenbiegung antisymmetrisch"),
        (tail, Tail, "1. HLW-Biegung antisymmetrisch"),
        (tail, Canard, "1. Canard-Biegung antisymmetrisch"),
        (
            elevator,
            VTail,
            "1. V-Leitwerksruder-Biegung antisymmetrisch",
        ),
        (elevator, Tail, "1. Höhenruder-Biegung antisymmetrisch"),
    ] {
        assert_eq!(name(component, Symmetry::Antisymmetric, role), hand);
    }
}

/// A conventional tail with dihedral: the planform is the projected one,
/// the beam lies in the inclined panel; zero dihedral leaves the former
/// model (nodes at the span stations, global z as section height).
#[test]
fn horizontal_tail_with_dihedral() {
    let conventional = |dihedral_deg: f64| {
        let path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("tests/base_projects/legacy/LEGACY_PROJECT.json");
        let mut p: Value = serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
        p["components"]["horizontal_tail"]["placement"]["dihedral_deg"] = json!(dihedral_deg);
        run(&p)
    };
    let (built, runs) = conventional(8.0);
    let evaluate = |half| {
        modes::evaluate(
            &built,
            &runs,
            &ModesOptions {
                half,
                ..Default::default()
            },
        )
    };
    let full = evaluate(HalfModel::Full);
    assert!((full.model_mass_kg - built.project.mass_cases[0].mass_kg).abs() < 1e-6);
    let mut halves: Vec<f64> = [HalfModel::Symmetric, HalfModel::Antisymmetric]
        .into_iter()
        .flat_map(|h| evaluate(h).modes)
        .filter(|m| !m.rigid_body)
        .map(|m| m.frequency_hz)
        .collect();
    halves.sort_by(f64::total_cmp);
    for (m, h) in full.modes.iter().filter(|m| !m.rigid_body).zip(&halves) {
        assert!((m.frequency_hz / h - 1.0).abs() < HALF_MODEL_TOLERANCE);
    }
    let stick = modes::build_model(&built, &runs, &ModesOptions::default()).unwrap();
    let (sin_g, cos_g) = 8.0f64.to_radians().sin_cos();
    for beam in &stick.model.beams {
        if stick.components[beam.node_a] == StickComponent::HorizontalTail {
            let side = stick.model.nodes[beam.node_b].position_m[1].signum();
            let hand = [0.0, -side * sin_g, cos_g];
            assert!((0..3).all(|k| (beam.up[k] - hand[k]).abs() < EXACT));
        }
    }
    let (flat, flat_runs) = conventional(0.0);
    let stick = modes::build_model(&flat, &flat_runs, &ModesOptions::default()).unwrap();
    for (node, position) in stick.model.nodes.iter().enumerate() {
        if stick.components[node] == StickComponent::HorizontalTail {
            let y = position.position_m[1].abs();
            assert_eq!(y, stick.node_info[node].0);
        }
    }
    for beam in &stick.model.beams {
        if stick.components[beam.node_a] == StickComponent::HorizontalTail {
            assert_eq!(beam.up, [0.0, 0.0, 1.0]);
        }
    }
}
