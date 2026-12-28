//! Local instabilities of the sandwich faces: wrinkling, intracell dimpling
//! and shear crimping (closed form, [`crate::buckling::sandwich`]).

use super::super::model::CoreKind;
use super::{
    thickness, transverse_shear_of, BucklingModes, Cut, PanelModel, PanelOutcome, ZoneLayup,
};
use crate::buckling::sandwich::{self, FaceStability};
use crate::laminate;

/// One face of a sandwich with its own allowable stresses.
pub(super) struct Face {
    /// A matrix [N/mm] and thickness [mm].
    a: laminate::Matrix3,
    thickness_mm: f64,
    stability: FaceStability,
}

/// Local face checks of a sandwich.
pub(super) struct FaceCheck {
    pub(super) faces: Vec<Face>,
    /// Transverse shear stiffness for the crimping check [N/mm].
    pub(super) crimping_stiffness: Option<[f64; 3]>,
    /// Inverse of the A matrix of the whole stack.
    a_inverse: laminate::Matrix3,
}

/// The face checks of a sandwich with the closed-form modes of `modes`;
/// `honeycomb_coefficient`: `buckling.honeycomb_wrinkling_coefficient`.
pub(super) fn face_check(
    layup: &ZoneLayup,
    modes: BucklingModes,
    honeycomb_coefficient: f64,
    notes: &mut Vec<String>,
) -> Option<FaceCheck> {
    let (outer, inner, core_mm, core) = layup.sandwich.as_ref()?;
    let a_inverse = laminate::invert3(&laminate::abd(&layup.layers).a)?;
    let support = core.face_support(layup.core_shear_mpa, *core_mm, honeycomb_coefficient);
    let mut faces = Vec::new();
    for face in [outer, inner] {
        if face.is_empty() {
            continue;
        }
        let stack = laminate::abd(face);
        let mut stability = FaceStability::new(&stack)?;
        if let Some(support) = support.as_ref().filter(|_| modes.wrinkling) {
            stability = stability.with_wrinkling(support);
        }
        let cell = core
            .cell_size_mm
            .filter(|_| modes.dimpling && core.kind == CoreKind::Honeycomb);
        if let Some(cell) = cell {
            stability = stability.with_dimpling(cell);
        }
        faces.push(Face {
            stability,
            a: stack.a,
            thickness_mm: thickness(face),
        });
    }
    if faces.is_empty() {
        return None;
    }
    if support.is_none() {
        notes.push(format!(
            "Knittern nicht bewertet: Wabenkern {} ohne e_through_thickness_mpa",
            core.name
        ));
    }
    if core.kind == CoreKind::Honeycomb && core.cell_size_mm.is_none() {
        notes.push(format!(
            "Dimpling nicht bewertet: Wabenkern {} ohne cell_size_mm",
            core.name
        ));
    }
    Some(FaceCheck {
        faces,
        crimping_stiffness: transverse_shear_of(layup).filter(|_| modes.crimping),
        a_inverse,
    })
}

/// The smaller ones of `factors` [wrinkling, dimpling] and those of the faces
/// under the membrane load n [N/mm]: every face with its own stress (strains
/// from the whole stack, face share A_f eps) and its own allowable. None: no
/// compression or not evaluated.
fn face_factors(check: &FaceCheck, n: [f64; 3], factors: [Option<f64>; 2]) -> [Option<f64>; 2] {
    let eps: [f64; 3] =
        [0, 1, 2].map(|i| (0..3).map(|j| check.a_inverse[i][j] * n[j]).sum::<f64>());
    let [mut wrinkling, mut dimpling] = factors;
    for face in &check.faces {
        let stress: [f64; 3] = [0, 1, 2]
            .map(|i| (0..3).map(|j| face.a[i][j] * eps[j]).sum::<f64>() / face.thickness_mm);
        let limit = wrinkling.unwrap_or(f64::INFINITY);
        wrinkling = face.stability.wrinkling_factor(stress, limit).or(wrinkling);
        dimpling = smaller(dimpling, face.stability.dimpling_factor(stress));
    }
    [wrinkling, dimpling]
}

/// The smaller of two factors that may be missing.
fn smaller(a: Option<f64>, b: Option<f64>) -> Option<f64> {
    a.into_iter().chain(b).min_by(f64::total_cmp)
}

/// The load extremes and the face checks (wrinkling, dimpling) of a load
/// case; the plate factor is not set.
pub(super) fn closed_form_outcome(
    model: &PanelModel,
    cut: &Cut,
    case: usize,
    face: Option<&FaceCheck>,
) -> PanelOutcome {
    let mut outcome = PanelOutcome {
        case,
        shear_sign: 1.0,
        ..Default::default()
    };
    let c = model.coefficients(cut, case, 1.0);
    let points = model.point_loads(&c);
    outcome.nx_min = points.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
    outcome.nxy_max = points.iter().map(|p| p[2].abs()).fold(0.0, f64::max);
    if let Some(face) = face {
        [outcome.wrinkling, outcome.dimpling] = points
            .iter()
            .fold([None, None], |factors, &n| face_factors(face, n, factors));
        outcome.crimping = face.crimping_stiffness.and_then(|s| {
            points
                .iter()
                .filter_map(|&n| sandwich::crimping_factor(s, n))
                .reduce(f64::min)
        });
    }
    outcome
}

/// Load case (index) and factor of the smallest crimping factor of a panel.
pub(super) fn smallest_crimping(
    model: &PanelModel,
    cut: &Cut,
    face: Option<&FaceCheck>,
) -> Option<(usize, f64)> {
    face?.crimping_stiffness?;
    (0..cut.cases.len())
        .filter_map(|case| Some((case, closed_form_outcome(model, cut, case, face).crimping?)))
        .min_by(|a, b| a.1.total_cmp(&b.1))
}

#[cfg(test)]
mod tests {
    use super::super::super::model::Laminates;
    use super::super::{zone_layup, CutCase, RunBasis};
    use super::*;
    use crate::buckling::ritz::{Edges, LoadDistribution, Panel, PanelPiece, PieceLoad};
    use crate::buckling::sandwich::FaceSupport;
    use crate::buckling::stiffness_from_abd;
    use crate::laminate::{Lamina, PlyElastic};
    use crate::output::json::{SectionOut, SectionRun};

    /// Faces and core of the hand-calculated sandwich.
    const FACE_E_MPA: f64 = 6.0e4;
    const FACE_NU: f64 = 0.3;
    const INNER_MM: f64 = 0.2;
    const OUTER_PLIES: u32 = 2;
    const CORE_MM: f64 = 10.0;
    /// Coefficient of the honeycomb wrinkling form [-].
    const K: f64 = 0.60;

    /// Isotropic faces of 0.4 mm (outside) and 0.2 mm on a core without
    /// in-plane stiffness; the ribbon along x (G_xz = 40, G_yz = 24 MPa).
    fn sandwich_layup(core: serde_json::Value) -> ZoneLayup {
        let strength = serde_json::json!({
            "tension_1_mpa": 500.0, "compression_1_mpa": 500.0,
            "tension_2_mpa": 500.0, "compression_2_mpa": 500.0, "shear_12_mpa": 300.0
        });
        let laminates: Laminates = serde_json::from_value(serde_json::json!({
            "ply_materials": [{
                "name": "face", "form": "fabric",
                "e1_mpa": FACE_E_MPA, "e2_mpa": FACE_E_MPA,
                "g12_mpa": FACE_E_MPA / (2.0 * (1.0 + FACE_NU)), "nu12": FACE_NU,
                "density_g_per_cm3": 1.5, "ply_thickness_mm": INNER_MM, "strength": strength
            }],
            "core_materials": [core],
            "stacks": [{"name": "panel", "layers": [
                {"ply": "face", "angle_deg": 0.0, "count": OUTER_PLIES},
                {"core": "core", "thickness_mm": CORE_MM},
                {"ply": "face", "angle_deg": 0.0, "count": 1}
            ]}]
        }))
        .unwrap();
        zone_layup(&laminates, &laminates.stacks[0], &[], 0.0).unwrap()
    }

    fn honeycomb() -> serde_json::Value {
        serde_json::json!({
            "name": "core", "kind": "honeycomb", "density_kg_per_m3": 48.0,
            "shear_modulus_xz_mpa": 40.0, "shear_modulus_yz_mpa": 24.0,
            "e_through_thickness_mpa": 138.0, "cell_size_mm": 4.8
        })
    }

    /// The same core as a foam: the solid form of wrinkling alone.
    fn as_foam() -> serde_json::Value {
        let mut core = honeycomb();
        core["kind"] = "foam".into();
        core
    }

    /// The closed-form modes of a panel of this lay-up under a uniform load
    /// (N_x, N_xy) [N/mm]. The panel carries half of it as reference load;
    /// the load case is twice the reference load.
    fn closed_form(lay: &ZoneLayup, nx: f64, nxy: f64) -> PanelOutcome {
        let zero = crate::output::json::SectionLoadInput {
            bending_moment_x_n_m: 0.0,
            bending_moment_z_n_m: 0.0,
            shear_force_n: 0.0,
            horizontal_shear_force_n: 0.0,
            torsion_moment_n_m: 0.0,
            bending_moment_load_case: None,
            shear_force_load_case: None,
            torsion_moment_load_case: None,
        };
        let section = SectionOut {
            index: 0,
            card_line: 1,
            card_value_m: 0.0,
            run: SectionRun::Wing,
            axis: crate::output::json::Axis::Span,
            position_m: 0.0,
            station: 1,
            chord_m: 1.0,
            leading_edge_x_m: 0.0,
            x_factor: 0.0,
            loads: zero,
            load_case_loads: Vec::new(),
            shells: Vec::new(),
            computed: false,
            error: None,
            solution: None,
        };
        let cut = Cut {
            section_index: 0,
            position_m: 0.0,
            runs: vec![RunBasis {
                section: &section,
                factors: vec![[2.0; 3]],
            }],
            cases: vec![CutCase {
                number: 1,
                title: None,
            }],
        };
        let uniform = |nx: f64, nxy: f64| LoadDistribution {
            pieces: vec![PieceLoad {
                nx: [nx; 2],
                nxy: [nxy; 2],
                ..Default::default()
            }],
        };
        let model = PanelModel {
            panel: Panel {
                pieces: vec![PanelPiece {
                    width_mm: 200.0,
                    stiffness: stiffness_from_abd(
                        &laminate::abd(&lay.layers),
                        transverse_shear_of(lay),
                    ),
                    curvature_per_mm: 0.0,
                }],
                edges: Edges::SimplySupported,
            },
            // from the normal force, the shear force and the torsion
            loads: vec![
                uniform(0.5 * nx, 0.0),
                uniform(0.0, 0.3 * nxy),
                uniform(0.0, 0.2 * nxy),
            ],
        };
        let face = face_check(lay, BucklingModes::ALL, K, &mut Vec::new()).unwrap();
        closed_form_outcome(&model, &cut, 0, Some(&face))
    }

    fn assert_factor(factor: Option<f64>, expected: f64) {
        let factor = factor.unwrap();
        assert!(
            (factor / expected - 1.0).abs() < 1e-6,
            "{factor} {expected}"
        );
    }

    /// Faces of different moduli (120 GPa, 0.2 mm; 50 GPa, 0.4 mm): every
    /// face against its own stress. N_x = -60 N/mm gives the strain
    /// 60/(24000 + 20000) (equal Poisson's ratio), the stresses 163.6 and
    /// 68.2 MPa.
    #[test]
    fn faces_of_different_moduli_are_checked_separately() {
        let mut check = face_check(
            &sandwich_layup(honeycomb()),
            BucklingModes::ALL,
            K,
            &mut Vec::new(),
        )
        .unwrap();
        let data = [(120e3, 0.2), (50e3, 0.4)];
        for (face, (e, t)) in check.faces.iter_mut().zip(data) {
            let stack = laminate::abd(&[Lamina {
                elastic: PlyElastic {
                    e1_mpa: e,
                    e2_mpa: e,
                    g12_mpa: e / (2.0 * (1.0 + FACE_NU)),
                    nu12: FACE_NU,
                },
                strength: None,
                angle_deg: 0.0,
                thickness_mm: t,
            }]);
            face.a = stack.a;
            face.thickness_mm = t;
            face.stability = FaceStability::new(&stack)
                .unwrap()
                .with_wrinkling(&FaceSupport {
                    modulus_mpa: 138.0,
                    shear_mpa: [24.0, 24.0, 0.0],
                    honeycomb: None,
                })
                .with_dimpling(4.8);
        }
        let total: laminate::Matrix3 =
            [0, 1, 2].map(|i| [0, 1, 2].map(|j| check.faces[0].a[i][j] + check.faces[1].a[i][j]));
        check.a_inverse = laminate::invert3(&total).unwrap();
        let strain = 60.0 / 44e3;
        let none = [None, None];
        let [wrinkling, dimpling] = face_factors(&check, [-60.0, 0.0, 0.0], none);
        let least = |allowable: fn(f64, f64) -> f64| {
            data.map(|(e, t)| allowable(e, t) / (e * strain))
                .into_iter()
                .fold(f64::INFINITY, f64::min)
        };
        assert_factor(wrinkling, least(|e, _| 0.5 * (e * 138.0 * 24.0_f64).cbrt()));
        assert_factor(dimpling, least(|e, t| 2.0 * e / 0.91 * (t / 4.8).powi(2)));
        assert_eq!(face_factors(&check, [60.0, 18.0, 0.0], none), none);
    }

    /// Compression N_x = -60 N/mm: with equal moduli both faces carry
    /// 60/(0.4 + 0.2) = 100 MPa.
    /// * wrinkling as a foam: 0.5 (E_f E_c G_c)^(1/3) = 346 MPa with G_xz = 40
    ///   MPa of the load direction (the wave along it, isotropic faces),
    /// * as a honeycomb the lower 0.60 (E_f E_c t_f/t_c)^(1/2) of the thinner
    ///   face, t_f/t_c = 0.2/10: 244.2 MPa,
    /// * dimpling of the thinner face: 2 E_f/(1 - nu^2) (0.2/4.8)^2, where
    ///   (0.2/4.8)^2 = 1/576,
    /// * crimping in the load direction: G_xz d^2/c with d = 10 + 0.3 mm:
    ///   40 * 106.09/10 = 424.36 N/mm.
    #[test]
    fn sandwich_with_unequal_faces_in_compression_by_hand() {
        let lay = sandwich_layup(honeycomb());
        let foam = closed_form(&sandwich_layup(as_foam()), -60.0, 0.0);
        let wrinkling = 0.5 * (6.0e4 * 138.0 * 40.0_f64).cbrt();
        assert_factor(foam.wrinkling, wrinkling / 100.0);
        let outcome = closed_form(&lay, -60.0, 0.0);
        let wrinkling = 0.60 * (6.0e4 * 138.0 * 0.02_f64).sqrt();
        assert_factor(outcome.wrinkling, wrinkling / 100.0);
        assert_factor(outcome.dimpling, 2.0 * 6.0e4 / 0.91 / 576.0 / 100.0);
        assert_factor(outcome.crimping, 424.36 / 60.0);
        // tension: no local instability
        let outcome = closed_form(&lay, 60.0, 0.0);
        assert_eq!(
            (outcome.wrinkling, outcome.dimpling, outcome.crimping),
            (None, None, None)
        );
    }

    /// Pure shear N_xy = 60 N/mm: tau = 100 MPa in both faces, principal
    /// compression = tau at 45 deg, so the dimpling factor is that of the
    /// compression. Wrinkling of the honeycomb form, the same in every direction:
    /// at 45 deg too. As a foam along phi: 100 sin(2 phi) MPa against G_c = 40
    /// cos^2 phi + 24 sin^2 phi; the softer core beyond 45 deg moves the
    /// smallest factor to about 45 + 2.4 deg (from the derivative; 48 deg is
    /// the next direction checked, 0.3 % below 45 deg). Crimping: (S_x S_y)^(1/2) = d^2/c (40 * 24)^(1/2).
    #[test]
    fn sandwich_with_unequal_faces_in_shear_by_hand() {
        let lay = sandwich_layup(honeycomb());
        for nxy in [60.0, -60.0] {
            let foam = closed_form(&sandwich_layup(as_foam()), 0.0, nxy);
            let outcome = closed_form(&lay, 0.0, nxy);
            let (s, c) = 48.0_f64.to_radians().sin_cos();
            let core_shear = 40.0 * c * c + 24.0 * s * s;
            let wrinkling = 0.5 * (6.0e4 * 138.0 * core_shear).cbrt();
            assert_factor(foam.wrinkling, wrinkling / (200.0 * s * c));
            let honeycomb = 0.60 * (6.0e4 * 138.0 * 0.02_f64).sqrt();
            assert_factor(outcome.wrinkling, honeycomb / 100.0);
            assert_factor(outcome.dimpling, 2.0 * 6.0e4 / 0.91 / 576.0 / 100.0);
            assert_factor(outcome.crimping, 10.609 * 960.0_f64.sqrt() / 60.0);
        }
    }

    /// Foam without E_c: E_c = 2 (1 + 1/3) G_c = 8/3 * 24 = 64 MPa, and no
    /// cells, so no dimpling (G_xz = 40 MPa in the load direction). An entered E_c is used instead. A honeycomb
    /// without E_c is not evaluated.
    #[test]
    fn through_thickness_modulus_of_the_core() {
        let mut core = honeycomb();
        core["kind"] = "foam".into();
        let fields = core.as_object_mut().unwrap();
        fields.remove("cell_size_mm");
        fields.remove("e_through_thickness_mpa");
        let outcome = closed_form(&sandwich_layup(core.clone()), -60.0, 0.0);
        let stress = 0.5 * (6.0e4 * 64.0 * 40.0_f64).cbrt();
        assert_factor(outcome.wrinkling, stress / 100.0);
        assert_eq!(outcome.dimpling, None);
        core["e_through_thickness_mpa"] = 90.0.into();
        let outcome = closed_form(&sandwich_layup(core.clone()), -60.0, 0.0);
        let stress = 0.5 * (6.0e4 * 90.0 * 40.0_f64).cbrt();
        assert_factor(outcome.wrinkling, stress / 100.0);
        let mut core = honeycomb();
        core.as_object_mut()
            .unwrap()
            .remove("e_through_thickness_mpa");
        let outcome = closed_form(&sandwich_layup(core), -60.0, 0.0);
        assert_eq!(outcome.wrinkling, None);
        assert!(outcome.dimpling.is_some());
    }
}
