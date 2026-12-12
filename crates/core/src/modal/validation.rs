//! Validation of the stick model against closed-form beam frequencies
//! (docs/MODES.md, "Validation"). Euler-Bernoulli beam: omega_n =
//! (beta_n L)^2 sqrt(EI/(m L^4)); uniform torsion bar: omega_n =
//! (2n-1) pi/2 sqrt(GJ/I_p)/L. Roots beta_n L from R. D. Blevins,
//! *Formulas for Natural Frequency and Mode Shape*, Van Nostrand 1979,
//! table 8-1.

use super::*;
use crate::project::modes::RIGID_BODY_FREQUENCY_HZ;
use crate::tolerance::FLOAT_EXACT;
use std::f64::consts::PI;

/// Elements of the test beams [-]: 20 cubic elements put the first three
/// bending roots within 1e-5 (consistent mass) of the continuum.
const ELEMENTS: usize = 20;
/// Relative tolerance of the consistent-mass frequencies against the
/// continuum solution [-] (discretization error of 20 elements, 3rd mode).
const CONSISTENT_TOLERANCE: f64 = 1e-4;
/// Relative tolerance of the lumped-mass (HRZ) frequencies [-]: the lumped
/// mass converges with O(h^2), 0.5 % below the exact value at the 2nd
/// cantilever mode of 20 elements.
const LUMPED_TOLERANCE: f64 = 1e-2;
/// Frequency below which a root counts as a rigid-body mode in the tests
/// [Hz] (the elastic roots of the test beams are above 1 Hz).
const RIGID_TEST_HZ: f64 = 1e-3;
/// Relative agreement of two solutions of the same discrete problem [-]
/// (the exact discrete dispersion of the torsion chain, a rigid link
/// against the equivalent mass offset): eigen-solver precision only.
const SAME_DISCRETE_PROBLEM: f64 = 1e-9;
/// Rayleigh estimate of the tip-mass cantilever against the exact root
/// [-]: the static deflection shape is an approximation, within 1 % for
/// a tip mass of half the beam mass (Blevins).
const RAYLEIGH_TOLERANCE: f64 = 1e-2;
/// Twist of a mode [rad per unit translation] that counts as uncoupled
/// (solver noise) and as coupled (a real bending-torsion coupling of the
/// 5 cm mass offset, ~1e-2).
const UNCOUPLED_TWIST: f64 = 1e-9;
const COUPLED_TWIST: f64 = 1e-4;
/// The coupled bending frequency of a small mass offset stays within 5 %
/// of the uncoupled one [-] (5 cm offset on a 2 m beam).
const SMALL_OFFSET_SHIFT: f64 = 5e-2;
/// Rotational inertia of the tip mass [kg m^2]: small but positive, so
/// the point-mass matrix is not singular; does not change the bending
/// frequency.
const TIP_MASS_INERTIA_KG_M2: f64 = 1e-6;
/// Margin on the leading O(h^2) error term (kh)^2/24 of the linear torsion
/// elements [-]: the higher-order terms add a few per cent at kh <= 0.4.
const DISPERSION_ERROR_MARGIN: f64 = 1.1;
/// A mode with a vertical translation above this value somewhere (shapes
/// normalized to a largest translation of 1) is a w-bending candidate
/// [-].
const W_SHAPE_THRESHOLD: f64 = 0.5;
/// Effective tip mass of a cantilever in Rayleigh's static deflection
/// shape, 33/140 of the beam mass [-] (Blevins).
const RAYLEIGH_EFFECTIVE_MASS: f64 = 33.0 / 140.0;

/// Cantilever roots beta_n L (Blevins table 8-1, clamped-free).
const CANTILEVER_ROOTS: [f64; 3] = [1.875_104_07, 4.694_091_13, 7.854_757_44];
/// Free-free roots beta_n L (Blevins table 8-1).
const FREE_FREE_ROOTS: [f64; 3] = [4.730_040_74, 7.853_204_62, 10.995_607_8];

const LENGTH_M: f64 = 2.0;
const EI_N_M2: f64 = 5.0e4;
const GJ_N_M2: f64 = 2.0e4;
const MASS_KG_PER_M: f64 = 3.0;
const TORSIONAL_INERTIA_KG_M: f64 = 0.02;

fn uniform() -> BeamSection {
    BeamSection {
        ea_n: 1.0e9,
        ei_w_n_m2: EI_N_M2,
        ei_v_n_m2: 4.0 * EI_N_M2,
        gj_n_m2: GJ_N_M2,
        mass_kg_per_m: MASS_KG_PER_M,
        torsional_inertia_kg_m: TORSIONAL_INERTIA_KG_M,
        ..Default::default()
    }
}

/// Straight beam along global x, local z = global z.
fn beam_model(section: BeamSection, mass: MassFormulation) -> Model {
    let mut model = Model {
        mass_formulation: mass,
        ..Default::default()
    };
    for i in 0..=ELEMENTS {
        model.add_node([LENGTH_M * i as f64 / ELEMENTS as f64, 0.0, 0.0], 0);
    }
    for i in 0..ELEMENTS {
        model.beams.push(BeamElement {
            node_a: i,
            node_b: i + 1,
            up: [0.0, 0.0, 1.0],
            section_a: section,
            section_b: section,
        });
    }
    model
}

fn clamp_root(model: &mut Model) {
    for dof in 0..DOFS_PER_NODE {
        model.constraints.push((0, dof));
    }
}

fn bending_hz(root: f64, ei: f64) -> f64 {
    root * root * (ei / (MASS_KG_PER_M * LENGTH_M.powi(4))).sqrt() / (2.0 * PI)
}

fn close(value: f64, reference: f64, tolerance: f64) -> bool {
    ((value - reference) / reference).abs() <= tolerance
}

/// The frequencies of the modes whose largest motion is a translation
/// along global z (w bending) or a rotation about x (torsion).
fn modes_of_kind(model: &Model, modes: &Modes, dof: usize) -> Vec<f64> {
    modes
        .shapes
        .iter()
        .zip(&modes.frequencies_hz)
        .filter(|(shape, _)| {
            let energy = |d: usize| -> f64 {
                (0..model.nodes.len())
                    .map(|n| shape[DOFS_PER_NODE * n + d].powi(2))
                    .sum()
            };
            let all: Vec<f64> = (0..6).map(energy).collect();
            let dominant = if dof >= 3 {
                // rotation: compare against rotations only
                (3..6).max_by(|&a, &b| all[a].total_cmp(&all[b]))
            } else {
                (0..3).max_by(|&a, &b| all[a].total_cmp(&all[b]))
            };
            dominant == Some(dof) && (dof >= 3) == (all[3] > 10.0 * (all[1] + all[2]))
        })
        .map(|(_, &f)| f)
        .collect()
}

#[test]
fn cantilever_bending() {
    for (mass, tolerance) in [
        (MassFormulation::Consistent, CONSISTENT_TOLERANCE),
        (MassFormulation::Lumped, LUMPED_TOLERANCE),
    ] {
        let mut model = beam_model(uniform(), mass);
        clamp_root(&mut model);
        let modes = model.modes(Some(20)).unwrap();
        let w_modes = modes_of_kind(&model, &modes, 2);
        let roots = if mass == MassFormulation::Consistent {
            &CANTILEVER_ROOTS[..]
        } else {
            &CANTILEVER_ROOTS[..2]
        };
        for (n, &root) in roots.iter().enumerate() {
            let exact = bending_hz(root, EI_N_M2);
            assert!(
                close(w_modes[n], exact, tolerance),
                "{mass:?} mode {n}: {} vs {exact}",
                w_modes[n]
            );
        }
        // the other plane with 4 EI
        let v_modes = modes_of_kind(&model, &modes, 1);
        let exact = bending_hz(CANTILEVER_ROOTS[0], 4.0 * EI_N_M2);
        assert!(close(v_modes[0], exact, tolerance), "{}", v_modes[0]);
    }
}

#[test]
fn cantilever_torsion() {
    let mut model = beam_model(uniform(), MassFormulation::Consistent);
    clamp_root(&mut model);
    let modes = model.modes(Some(30)).unwrap();
    let torsion = modes_of_kind(&model, &modes, 3);
    let h = LENGTH_M / ELEMENTS as f64;
    let c2 = GJ_N_M2 / TORSIONAL_INERTIA_KG_M;
    for n in 1..=3 {
        let k = (2 * n - 1) as f64 * PI / (2.0 * LENGTH_M);
        let exact = k * c2.sqrt() / (2.0 * PI);
        // linear elements with consistent mass: the discrete fixed-free chain
        // has exactly the continuum wave numbers, with the dispersion
        // omega_h^2 = 6 c^2/h^2 (1 - cos kh)/(2 + cos kh) (Cook et al.,
        // Concepts and Applications of FEA, 4th ed., §11.4)
        let discrete = (6.0 * c2 / (h * h) * (1.0 - (k * h).cos()) / (2.0 + (k * h).cos())).sqrt()
            / (2.0 * PI);
        assert!(
            close(torsion[n - 1], discrete, SAME_DISCRETE_PROBLEM),
            "torsion {n}: {} vs discrete {discrete}",
            torsion[n - 1]
        );
        // and the continuum within the O(h^2) error (kh)^2/24
        assert!(
            close(
                torsion[n - 1],
                exact,
                DISPERSION_ERROR_MARGIN * (k * h).powi(2) / 24.0
            ),
            "torsion {n}: {} vs {exact}",
            torsion[n - 1]
        );
    }
}

#[test]
fn free_free_beam_and_rigid_body_modes() {
    let model = beam_model(uniform(), MassFormulation::Consistent);
    let modes = model.modes(Some(12)).unwrap();
    let rigid = modes
        .frequencies_hz
        .iter()
        .filter(|&&f| f < RIGID_TEST_HZ)
        .count();
    assert_eq!(rigid, 6, "{:?}", &modes.frequencies_hz[..8]);
    let w_modes: Vec<f64> = modes_of_kind(&model, &modes, 2)
        .into_iter()
        .filter(|&f| f > RIGID_TEST_HZ)
        .collect();
    for (n, &root) in FREE_FREE_ROOTS[..2].iter().enumerate() {
        let exact = bending_hz(root, EI_N_M2);
        assert!(
            close(w_modes[n], exact, CONSISTENT_TOLERANCE),
            "free-free {n}: {} vs {exact}",
            w_modes[n]
        );
    }
    // rigid-body modes carry the full mass: generalized mass of a pure
    // translation (scaled to 1 m) = total mass
    let total = MASS_KG_PER_M * LENGTH_M;
    let (mass, cg) = model.mass_properties().unwrap();
    assert!(close(mass, total, FLOAT_EXACT));
    assert!((cg[0] - LENGTH_M / 2.0).abs() < FLOAT_EXACT);
}

/// Strain energy of a shape against its root in the near-zero group test
/// [-]: round-off of the short element's large stiffness terms.
const SHORT_ELEMENT_ENERGY_TOLERANCE: f64 = 1e-6;
/// Length of the short end element of the near-zero group test [m]: its
/// root EI/(m l^4) is so high that the solver's relative zero limit covers
/// several elastic modes of the beam (much shorter: the round-off of the
/// stiffness terms lifts the rigid-body roots above
/// [`RIGID_BODY_FREQUENCY_HZ`]; here they reach 1e-3 Hz, the first elastic
/// mode has 114 Hz).
const SHORT_ELEMENT_M: f64 = 1e-2;

/// Fraction of the largest root [-] below which an earlier version of the
/// eigen solver library mixed all shapes; the test needs elastic roots there.
const NEAR_ZERO: f64 = 1e-9;

/// Elastic modes stay separated from the rigid-body motions when a short
/// stiff element raises the largest root of the model.
#[test]
fn short_element_does_not_mix_elastic_and_rigid_body_modes() {
    let mut model = beam_model(uniform(), MassFormulation::Consistent);
    let last = model.nodes.len() - 1;
    let mut position = model.nodes[last].position_m;
    position[0] += SHORT_ELEMENT_M;
    let end = model.add_node(position, 0);
    let mut element = model.beams.last().unwrap().clone();
    (element.node_a, element.node_b) = (last, end);
    model.beams.push(element);

    let modes = model.modes(None).unwrap();
    let largest = modes.eigenvalues.iter().fold(0.0_f64, |a, &b| a.max(b));
    let grouped = modes
        .eigenvalues
        .iter()
        .filter(|&&v| v <= NEAR_ZERO * largest)
        .count();
    assert!(grouped > 7, "the case must exercise the group: {grouped}");
    // each shape belongs to its root: phi^T K phi = omega^2 phi^T M phi;
    // the six rigid-body motions come first
    for mode in 0..grouped {
        let energy: f64 = model
            .element_energies(&modes.shapes[mode])
            .unwrap()
            .iter()
            .flatten()
            .sum();
        let expected = 0.5 * modes.eigenvalues[mode] * modes.generalized_mass_kg[mode];
        if mode < 6 {
            assert!(modes.frequencies_hz[mode] < RIGID_BODY_FREQUENCY_HZ);
        } else {
            assert!(modes.frequencies_hz[mode] > RIGID_BODY_FREQUENCY_HZ);
            assert!(
                close(energy, expected, SHORT_ELEMENT_ENERGY_TOLERANCE),
                "mode {mode}: {energy} vs {expected}"
            );
        }
    }
}

/// Cantilever with a tip mass M: root of
/// 1 + cos(b) cosh(b) + r b (cos(b) sinh(b) - sin(b) cosh(b)) = 0, r = M/(m L)
/// (Blevins table 8-8, case 4), first root by bisection.
fn tip_mass_root(ratio: f64) -> f64 {
    let f =
        |b: f64| 1.0 + b.cos() * b.cosh() + ratio * b * (b.cos() * b.sinh() - b.sin() * b.cosh());
    let (mut low, mut high) = (0.1, CANTILEVER_ROOTS[0]);
    for _ in 0..200 {
        let mid = 0.5 * (low + high);
        if f(low) * f(mid) <= 0.0 {
            high = mid;
        } else {
            low = mid;
        }
    }
    0.5 * (low + high)
}

#[test]
fn cantilever_with_tip_mass() {
    let ratio = 0.5;
    let mut model = beam_model(uniform(), MassFormulation::Consistent);
    clamp_root(&mut model);
    model.point_masses.push(PointMass {
        node: ELEMENTS,
        name: "tip".into(),
        mass_kg: ratio * MASS_KG_PER_M * LENGTH_M,
        offset_m: [0.0; 3],
        inertia_kg_m2: [[TIP_MASS_INERTIA_KG_M2, 0.0, 0.0], [0.0; 3], [0.0; 3]],
    });
    let modes = model.modes(Some(6)).unwrap();
    let w_modes = modes_of_kind(&model, &modes, 2);
    let exact = bending_hz(tip_mass_root(ratio), EI_N_M2);
    assert!(
        close(w_modes[0], exact, CONSISTENT_TOLERANCE),
        "{} vs {exact}",
        w_modes[0]
    );
    // Rayleigh (static deflection shape, 33/140 m L effective mass)
    let rayleigh = (3.0 * EI_N_M2
        / LENGTH_M.powi(3)
        / (ratio * MASS_KG_PER_M * LENGTH_M + RAYLEIGH_EFFECTIVE_MASS * MASS_KG_PER_M * LENGTH_M))
        .sqrt()
        / (2.0 * PI);
    assert!(
        close(w_modes[0], rayleigh, RAYLEIGH_TOLERANCE),
        "{} vs {rayleigh}",
        w_modes[0]
    );
}

#[test]
fn offset_mass_couples_bending_and_torsion() {
    let base = uniform();
    let mut offset = base;
    offset.mass_offset_y_m = 0.05;
    let frequencies = |section: BeamSection| {
        let mut model = beam_model(section, MassFormulation::Consistent);
        clamp_root(&mut model);
        model.modes(Some(40)).unwrap()
    };
    let plain = frequencies(base);
    let coupled = frequencies(offset);
    // the offset in y couples v-free w bending with torsion: the first
    // bending frequency drops (mass centre moves with theta_x), and every
    // coupled mode has w and theta_x motion
    let model = beam_model(offset, MassFormulation::Consistent);
    let first_w = |modes: &Modes| -> (f64, f64) {
        let (shape, f) = modes
            .shapes
            .iter()
            .zip(&modes.frequencies_hz)
            .find(|(s, _)| {
                (0..=ELEMENTS).any(|n| s[DOFS_PER_NODE * n + 2].abs() > W_SHAPE_THRESHOLD)
            })
            .unwrap();
        let twist: f64 = (0..=ELEMENTS)
            .map(|n| shape[DOFS_PER_NODE * n + 3].abs())
            .fold(0.0, f64::max);
        (*f, twist)
    };
    let (f_plain, twist_plain) = first_w(&plain);
    let (f_coupled, twist_coupled) = first_w(&coupled);
    assert!(f_coupled < f_plain, "{f_coupled} {f_plain}");
    assert!(
        twist_plain < UNCOUPLED_TWIST && twist_coupled > COUPLED_TWIST,
        "{twist_plain} {twist_coupled}"
    );
    // the uncoupled problem bounds: f_coupled within 5 % of f_plain for a small offset
    assert!(close(f_coupled, f_plain, SMALL_OFFSET_SHIFT));
    let _ = model;
}

#[test]
fn rigid_link_equals_point_mass_offset() {
    // a point mass with offset r on the tip node == the same mass on an
    // extra node at the offset, rigidly linked to the tip
    let r = [0.0, 0.3, 0.1];
    let mass = 2.0;
    let mut a = beam_model(uniform(), MassFormulation::Consistent);
    clamp_root(&mut a);
    let mut b = a.clone();
    a.point_masses.push(PointMass {
        node: ELEMENTS,
        name: "m".into(),
        mass_kg: mass,
        offset_m: r,
        inertia_kg_m2: [[0.0; 3]; 3],
    });
    let extra = b.add_node([LENGTH_M + r[0], r[1], r[2]], 0);
    b.rigid_links.push(RigidLink {
        independent: ELEMENTS,
        dependent: extra,
    });
    b.point_masses.push(PointMass {
        node: extra,
        name: "m".into(),
        mass_kg: mass,
        offset_m: [0.0; 3],
        inertia_kg_m2: [[0.0; 3]; 3],
    });
    let (fa, fb) = (a.modes(Some(8)).unwrap(), b.modes(Some(8)).unwrap());
    for (x, y) in fa.frequencies_hz.iter().zip(&fb.frequencies_hz) {
        assert!(close(*x, *y, SAME_DISCRETE_PROBLEM), "{x} {y}");
    }
    // the dependent node follows the rigid body: u = u_tip + theta x r
    let shape = &fb.shapes[0];
    let tip = &shape[DOFS_PER_NODE * ELEMENTS..][..6];
    let dep = &shape[DOFS_PER_NODE * extra..][..6];
    let expected_z = tip[2] + tip[3] * r[1] - tip[4] * r[0];
    assert!((dep[2] - expected_z).abs() < FLOAT_EXACT);
}

/// Torsional stiffness of the hinge-test surface relative to the actuator
/// spring (GJ/L over k) [-]: the surface twists by about 1e-3 of the hinge
/// rotation, so the first root is close to the rigid surface rotating on
/// the spring ([`RIGID_SURFACE_TOLERANCE`]) while the eigenproblem stays
/// well conditioned for the exact discrete comparison.
const STIFF_SURFACE_FACTOR: f64 = 1e3;
/// First root of the hinge test against the rigid surface on the spring,
/// sqrt(k / I_hinge) / (2 pi) [-]: the surface twist of
/// [`STIFF_SURFACE_FACTOR`] lowers it by about k L / GJ / 2.
const RIGID_SURFACE_TOLERANCE: f64 = 1e-3;

/// First root of the hinge test against the torsion-only two-DOF solution
/// [-]: the bending slopes, free at the spherical hinges, couple with the
/// twist through the mass offset of the consistent mass; with the stiff
/// bending of the test surface (EI 1e9 N m^2) the shift is about 2e-7.
const FREE_SLOPE_COUPLING: f64 = 1e-6;

/// A control surface (2-node beam, mass centre aft of the hinge line, a
/// mass balance ahead of it) hinged at both ends to a clamped parent node
/// on an oblique hinge axis, held by the actuator spring alone: the first
/// root is f = sqrt(k / I_hinge) / (2 pi), I_hinge = INT (I_c + m e^2) ds
/// + m_b d_b^2.
/// Returns the model, the hinge inertia I_hinge [kg m^2] and the exact
/// first root of its two hinge rotations [Hz]: K = [[k + g, -g], [-g, g]]
/// (g = GJ/L), M = J L/6 [[2, 1], [1, 2]] + diag(0, m_b d_b^2) (linear
/// torsion element, J = I_c + m e^2; the spherical hinges hold the
/// translations, the stiff bending slopes are nearly at rest).
fn hinged_surface(stiffness: f64) -> (Model, f64, f64) {
    let (a, b) = ([1.0, 0.2, 0.1], [1.3, 2.0, 0.15]);
    let d = beam::sub(b, a);
    let length = beam::dot(d, d).sqrt();
    let axis = d.map(|v| v / length);
    let mut model = Model::default();
    let parent = model.add_node([0.8, 1.0, 0.0], 0);
    clamp_root(&mut model);
    let na = model.add_node(a, 1);
    let nb = model.add_node(b, 1);
    let (mass, offset, ic) = (1.5, 0.12, 2e-4);
    let section = BeamSection {
        ea_n: 1.0e9,
        ei_w_n_m2: 1.0e9,
        ei_v_n_m2: 1.0e9,
        gj_n_m2: STIFF_SURFACE_FACTOR * stiffness * length,
        mass_kg_per_m: mass,
        torsional_inertia_kg_m: ic,
        mass_offset_y_m: -offset,
        mass_offset_z_m: 0.02,
        ..Default::default()
    };
    model.beams.push(BeamElement {
        node_a: na,
        node_b: nb,
        up: [0.0, 0.0, 1.0],
        section_a: section,
        section_b: section,
    });
    // hinge a locates the surface axially, hinge b slides along the axis
    for (node, translation) in [
        (na, HingeTranslation::Located),
        (nb, HingeTranslation::Sliding),
    ] {
        model.hinge_links.push(HingeLink {
            independent: parent,
            dependent: node,
            axis,
            translation,
            axis_rotation_locked: false,
        });
    }
    model.springs.push(RotationalSpring {
        node_a: na,
        node_b: parent,
        axis,
        stiffness_n_m_per_rad: stiffness,
    });
    // mass balance 5 cm ahead, normal to the hinge axis
    let ahead = beam::cross(axis, [0.0, 0.0, 1.0]);
    let n = beam::dot(ahead, ahead).sqrt();
    let balance_r = ahead.map(|v| 0.05 * v / n);
    let balance = 0.4;
    model.point_masses.push(PointMass {
        node: nb,
        name: "Massenausgleich".into(),
        mass_kg: balance,
        offset_m: balance_r,
        inertia_kg_m2: [[0.0; 3]; 3],
    });
    let j = ic + mass * (offset * offset + 0.02 * 0.02);
    let inertia = j * length + balance * 0.05 * 0.05;
    // det(K - lambda M) = a lambda^2 + b lambda + c = 0
    let g = section.gj_n_m2 / length;
    let (m11, m12, m22) = (
        j * length / 3.0,
        j * length / 6.0,
        j * length / 3.0 + balance * 0.05 * 0.05,
    );
    let (k11, k12, k22) = (stiffness + g, -g, g);
    let a = m11 * m22 - m12 * m12;
    let b = -(k11 * m22 + k22 * m11 - 2.0 * k12 * m12);
    let c = k11 * k22 - k12 * k12;
    let lambda = (-b - (b * b - 4.0 * a * c).sqrt()) / (2.0 * a);
    (model, inertia, lambda.sqrt() / (2.0 * PI))
}

#[test]
fn hinged_surface_on_the_actuator_spring() {
    let k = 150.0;
    let (model, inertia, exact) = hinged_surface(k);
    let (_, reduced) = model.reduction().unwrap();
    // spherical hinges: three rotations per hinge, the axial slide of
    // hinge b (an axial mode of its own, uncoupled from the rotations)
    assert_eq!(reduced, 7);
    let modes = model.modes(None).unwrap();
    // no mechanism: the hinge points hold the transverse rotations, the
    // spring the one about the axis
    assert!(modes.frequencies_hz.iter().all(|&f| f > RIGID_TEST_HZ));
    let f = modes.frequencies_hz[0];
    assert!(close(f, exact, FREE_SLOPE_COUPLING), "{f} {exact}");
    let rigid = (k / inertia).sqrt() / (2.0 * PI);
    assert!(close(f, rigid, RIGID_SURFACE_TOLERANCE), "{f} {rigid}");
    // the spring carries nearly all the strain energy of the first mode
    let springs: f64 = model.spring_energies(&modes.shapes[0]).iter().sum();
    let beams: f64 = model
        .element_energies(&modes.shapes[0])
        .unwrap()
        .iter()
        .flatten()
        .sum();
    assert!(beams < RIGID_SURFACE_TOLERANCE * springs);
    // without the spring: exactly one mechanism, the rotation about the
    // hinge axis
    let mut free = model.clone();
    free.springs.clear();
    let roots = free.modes(None).unwrap().frequencies_hz;
    assert_eq!(roots.iter().filter(|&&f| f < RIGID_TEST_HZ).count(), 1);
    // a locked actuator at hinge a instead of the spring: no mechanism,
    // one DOF less
    let mut locked = free.clone();
    locked.hinge_links[0].axis_rotation_locked = true;
    assert_eq!(locked.reduction().unwrap().1, 6);
    let roots = locked.modes(None).unwrap().frequencies_hz;
    assert!(roots.iter().all(|&f| f > RIGID_TEST_HZ));
}

#[test]
fn hinged_surface_bdf_cards() {
    let (model, _, _) = hinged_surface(150.0);
    let deck = bdf::write(&model, "hinge", 4).unwrap();
    let count = |card: &str| {
        deck.lines()
            .filter(|l| l.split(',').next() == Some(card))
            .count()
    };
    // two hinges + one spring: three axis systems
    assert_eq!(count("CORD2R"), 3);
    assert_eq!(count("CELAS2"), 1);
    // spherical hinges: translations only (rotations 456 free), the
    // spring's parent-side grid
    let rbe2 = |cm: &str| {
        deck.lines()
            .filter(|l| l.starts_with("RBE2") && l.contains(&format!(",{cm},")))
            .count()
    };
    assert_eq!(rbe2("123"), 1, "locating hinge");
    assert_eq!(rbe2("23"), 1, "sliding hinge");
    // no hinge RBE2 ties a rotation: the hinges carry no moments
    let hinge_cm: Vec<&str> = deck
        .lines()
        .filter(|l| l.starts_with("RBE2"))
        .filter_map(|l| l.split(',').nth(3))
        .filter(|cm| *cm != "123456")
        .collect();
    assert!(
        hinge_cm.iter().all(|cm| !cm.contains(['4', '5', '6'])),
        "{hinge_cm:?}"
    );
    // the spring at the hinged node uses it directly: one auxiliary grid
    assert_eq!(count("GRID"), 3 + 1);
    // hinged grids carry their axis system as CD (7th field)
    let with_cd = deck
        .lines()
        .filter(|l| l.starts_with("GRID,"))
        .filter(|l| l.split(',').nth(6).is_some_and(|f| !f.is_empty()))
        .count();
    assert_eq!(with_cd, 3);
}

/// Shear stiffness of the simply supported shear beam [N]: the shear
/// correction (n pi/L)^2 EI/(k G A) is 0.1 for the first mode.
const SHEAR_BEAM_KGA_N: f64 = 10.0 * PI * PI / 4.0 * EI_N_M2;
/// Relative tolerance of the shear-beam frequencies [-]: the consistent
/// mass keeps the cubic Euler-Bernoulli functions with shear flexibility
/// (exact element stiffness, mass not consistent with the shear
/// deformation); measured 5.6e-5, 6.9e-4, 2.5e-3 for the first three
/// modes of 20 elements (Euler-Bernoulli: 4e-7 .. 3.4e-5). 5e-3 leaves a
/// margin of 2 on the 3rd mode; a wrong shear term shifts mode 1 by 5 %.
const SHEAR_BEAM_TOLERANCE: f64 = 5e-3;

/// Simply supported beam with transverse shear flexibility, rotary inertia
/// neglected as in the stick model ("shear beam"): omega_n = omega_EB,n /
/// sqrt(1 + (n pi/L)^2 EI/(k G A)), omega_EB,n = (n pi)^2 sqrt(EI/(m
/// L^4)) (S. M. Han, H. Benaroya, T. Wei, J. Sound Vib. 225 (1999)
/// 935-988, shear model). Without shear flexibility the same model gives
/// the Euler-Bernoulli frequencies.
#[test]
fn simply_supported_shear_beam() {
    for shear in [None, Some(SHEAR_BEAM_KGA_N)] {
        let section = BeamSection {
            shear_stiffness_w_n: shear,
            shear_stiffness_v_n: shear,
            ..uniform()
        };
        let mut model = beam_model(section, MassFormulation::Consistent);
        for node in [0, ELEMENTS] {
            for dof in 0..3 {
                model.constraints.push((node, dof));
            }
        }
        model.constraints.push((0, 3));
        let modes = model.modes(None).unwrap();
        let w_modes = modes_of_kind(&model, &modes, 2);
        for (i, f) in w_modes.iter().take(3).enumerate() {
            let n = (i + 1) as f64;
            let euler = bending_hz(n * PI, EI_N_M2);
            let correction = shear.map_or(0.0, |kga| (n * PI / LENGTH_M).powi(2) * EI_N_M2 / kga);
            let expected = euler / (1.0 + correction).sqrt();
            assert!(
                close(*f, expected, SHEAR_BEAM_TOLERANCE),
                "{shear:?} mode {n}: {f} Hz, expected {expected} Hz (rel {:e})",
                (f - expected) / expected
            );
        }
    }
}

/// Spring stiffness of the sprung test fittings [N/m]: far above the beam
/// stiffness at the fitting (EI/L^3 ~ 1e4 N/m), so the sprung model is
/// close to the rigid one.
const STIFF_FITTING_N_PER_M: f64 = 1e12;
/// Sprung against rigid fittings, first five elastic modes [-].
const STIFF_FITTING_TOLERANCE: f64 = 1e-4;
/// Equilibrium of the static fitting forces against the applied load [-]
/// (direct solve: rounding only).
const STATIC_EQUILIBRIUM: f64 = 1e-6;
/// Box half width, spar distance, fitting height above the box axis and
/// fuselage axis below it [m] of the carry-through test model.
const BOX_HALF_WIDTH_M: f64 = 0.5;
const SPAR_DISTANCE_M: f64 = 0.6;
const FITTING_HEIGHT_M: f64 = 0.1;
const FUSELAGE_AXIS_M: f64 = 0.3;

/// A wing carry-through test model: a "fuselage" beam along x (clamped at
/// its forward end in `held`), a box beam along y at x = 0 from -2 to 2 m
/// (nodes at y = +-0.5 m), fittings at both sides: main spar at x = 0
/// (x, y, z), rear spar at x = 0.6 m (x, z), at the height 0.1 m above
/// the box axis; the fuselage axis 0.3 m below the box (rigid arms).
fn carry_through(stiffness: Option<f64>, held: bool) -> (Model, [usize; 2]) {
    let mut model = Model::default();
    let fuselage: Vec<usize> = (0..=10)
        .map(|i| model.add_node([-2.0 + 0.4 * i as f64, 0.0, -FUSELAGE_AXIS_M], 0))
        .collect();
    let main = fuselage[5]; // x = 0
    let rear = fuselage
        .iter()
        .copied()
        .min_by(|&a, &b| {
            let d = |n: usize| (model.nodes[n].position_m[0] - SPAR_DISTANCE_M).abs();
            d(a).total_cmp(&d(b))
        })
        .unwrap();
    // move the rear node onto the rear spar
    model.nodes[rear].position_m[0] = SPAR_DISTANCE_M;
    let ys = [
        -2.0,
        -1.0,
        -BOX_HALF_WIDTH_M,
        0.0,
        BOX_HALF_WIDTH_M,
        1.0,
        2.0,
    ];
    let wing: Vec<usize> = ys
        .iter()
        .map(|&y| model.add_node([0.0, y, 0.0], 1))
        .collect();
    for chain in [&fuselage, &wing] {
        for w in chain.windows(2) {
            model.beams.push(BeamElement {
                node_a: w[0],
                node_b: w[1],
                up: [0.0, 0.0, 1.0],
                section_a: uniform(),
                section_b: uniform(),
            });
        }
    }
    let sides = [wing[2], wing[4]];
    for &side in &sides {
        let y = model.nodes[side].position_m[1];
        for (node, x, directions) in [
            (
                main,
                0.0,
                vec![[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            ),
            (
                rear,
                SPAR_DISTANCE_M,
                vec![[1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
            ),
        ] {
            model.fittings.push(Fitting {
                node_a: side,
                node_b: node,
                point_m: [x, y, FITTING_HEIGHT_M],
                directions,
                stiffness_n_per_m: stiffness,
            });
        }
    }
    if held {
        model.constraints.extend((0..6).map(|d| (fuselage[0], d)));
    }
    (model, [wing[0], wing[6]])
}

#[test]
fn rigid_fittings_six_rigid_body_modes_and_stiff_springs() {
    let (rigid, _) = carry_through(None, false);
    let (_, count, pivots) = rigid.reduction_with_pivots().unwrap();
    // 4 fittings with 3 + 2 directions, none redundant
    assert_eq!(pivots.len(), 10);
    assert!(pivots.iter().all(Option::is_some));
    assert_eq!(count, rigid.dof_count() - 10);
    let modes = rigid.modes(Some(12)).unwrap();
    let rigid_body = modes
        .frequencies_hz
        .iter()
        .filter(|&&f| f < RIGID_TEST_HZ)
        .count();
    assert_eq!(rigid_body, 6, "{:?}", &modes.frequencies_hz[..8]);
    let (sprung, _) = carry_through(Some(STIFF_FITTING_N_PER_M), false);
    let soft = sprung.modes(Some(12)).unwrap();
    for k in 6..11 {
        let (a, b) = (modes.frequencies_hz[k], soft.frequencies_hz[k]);
        assert!(
            (b / a - 1.0).abs() < STIFF_FITTING_TOLERANCE,
            "{k}: {a} {b}"
        );
    }
}

#[test]
fn fitting_forces_balance_a_tip_load_and_a_pitch_moment() {
    let (model, tips) = carry_through(Some(STIFF_FITTING_N_PER_M), true);
    let force = 1000.0;
    // both tips up: the four z forces carry 2 F; the box axis lies at the
    // main spar (x = 0): no pitch moment, the rear fittings carry nothing
    // in z
    let mut loads = vec![0.0; model.dof_count()];
    for tip in tips {
        loads[DOFS_PER_NODE * tip + 2] = force;
    }
    let u = model.static_displacements(&loads).unwrap();
    let forces = model.fitting_forces(&u).unwrap();
    let z = |f: &Option<Vec<f64>>| *f.as_ref().unwrap().last().unwrap();
    let total: f64 = forces.iter().map(z).sum();
    assert!(
        (total / (2.0 * force) - 1.0).abs() < STATIC_EQUILIBRIUM,
        "{total}"
    );
    // main spar (fittings 0, 2) against rear (1, 3)
    let main: f64 = [0, 2].iter().map(|&i| z(&forces[i])).sum();
    assert!(
        (main / (2.0 * force) - 1.0).abs() < STATIC_EQUILIBRIUM,
        "main {main}"
    );
    // a unit pitch moment on the box: a z couple over the spar distance
    let mut loads = vec![0.0; model.dof_count()];
    for tip in tips {
        loads[DOFS_PER_NODE * tip + 4] = 0.5;
    }
    let u = model.static_displacements(&loads).unwrap();
    let forces = model.fitting_forces(&u).unwrap();
    let rear: f64 = [1, 3].iter().map(|&i| z(&forces[i])).sum();
    let main: f64 = [0, 2].iter().map(|&i| z(&forces[i])).sum();
    assert!((main + rear).abs() < STATIC_EQUILIBRIUM, "{main} {rear}");
    // the unit moment (2 x 0.5 N m) is the couple of the rear z forces
    // about the main spar line (the main fittings lie on it)
    assert!(
        (rear.abs() * SPAR_DISTANCE_M - 1.0).abs() < STATIC_EQUILIBRIUM,
        "couple {} N m",
        rear * SPAR_DISTANCE_M
    );
}

#[test]
fn rigid_fittings_as_mpc_cards() {
    let (model, _) = carry_through(None, false);
    let deck = bdf::write(&model, "carry-through", 12).unwrap();
    assert!(deck.contains("MPC = 2"));
    assert_eq!(deck.lines().filter(|l| l.starts_with("MPC,")).count(), 10);
    let (sprung, _) = carry_through(Some(1e6), false);
    let deck = bdf::write(&sprung, "carry-through", 12).unwrap();
    assert!(!deck.contains("MPC"));
    assert_eq!(
        deck.lines().filter(|l| l.starts_with("CELAS2,")).count(),
        10
    );
}
