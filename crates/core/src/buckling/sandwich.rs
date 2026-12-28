//! Sandwich: transverse shear stiffness of the core and the local face
//! instabilities (closed forms).
//!
//! * Shear stiffness per unit width (Allen): S = G_c d^2 / c, d = distance
//!   between the face centroids, c = core thickness (H. G. Allen,
//!   *Analysis and Design of Structural Sandwich Panels*, Pergamon 1969,
//!   ch. 2). It enters the Ritz energy as A55 = G_xz d^2/c,
//!   A44 = G_yz d^2/c; for short waves the plate load tends to S (shear
//!   crimping).
//! * Face wrinkling (Hoff & Mautner, J. Aero. Sci. 12, 1945):
//!   sigma_wr = Q (E_f E_c G_c)^(1/3) with the design coefficient Q = 0.5
//!   ([`WRINKLING_COEFFICIENT`]). The face bends in the wrinkles, so E_f of a
//!   laminate is not its membrane modulus but 12 (1 - nu^2) D_f/t_f^3 with
//!   the bending stiffness D_f in the direction of the load (R. P. Ley, W.
//!   Lin, U. Mbanefo, *Facesheet Wrinkling in Sandwich Structures*,
//!   NASA/CR-1999-208994, eq. 18), and G_c is the shear modulus in the plane
//!   of the load and the normal (C. J. Camarda, NASA TP-1785, 1980, eq. B7).
//!   [`FaceStability`] compares every direction with the compression in it.
//! * Face wrinkling on a honeycomb: also sigma_wr = k (E_f E_c t_f/t_c)^(1/2)
//!   with k = 0.60 ([`HONEYCOMB_WRINKLING_COEFFICIENT`]; form for anti-plane
//!   cores, NASA/CR-1999-208994, eq. 17), the lower of the two counts. The
//!   cells carry the wrinkle as springs over the whole depth of the core, so a
//!   thicker core supports the faces less. This is the symmetric mode; the
//!   antisymmetric one lies 1.732 times higher on such a core (Hemp, quoted
//!   there on p. 11) and needs no check of its own.
//! * Intracell dimpling of honeycomb faces (Norris/Kuenzi, FPL report 1817,
//!   1950; Hexcel AGU 075b): sigma_d = 2 E_f/(1 - nu_f^2) (t_f/s)^2, s =
//!   cell size (diameter of the inscribed circle). The cell is a small plate
//!   bent in both directions, so a laminate enters with
//!   2 (D11 D22)^(1/2) + 2 D12 + 4 D66 (the form of eq. B3 of TP-1785)
//!   instead of 4 D of the isotropic face.
//!
//! * Shear crimping (Allen 1969, ch. 2 and 5; CMH-17 vol. 6): the limit of
//!   short waves, in which the faces shift against each other and only the
//!   core resists. A wave along n carries the load -n N n against the shear
//!   stiffness n S n ([`crimping_factor`]); uniaxial: N_cr = S = G_c d^2/c,
//!   pure shear: N_xy,cr = (S_x S_y)^(1/2).
//!
//! Both use the membrane stress of the face (its share from its A matrix) in
//! every direction, so shear and biaxial loads are included.

use crate::laminate::{invert3, Abd, Matrix3};

/// Design coefficient Q of the Hoff-Mautner wrinkling formula [-]
/// (theoretical 0.91, design 0.5; Hoff & Mautner 1945, Hexcel AGU 075b).
/// Larger values are unconservative against the test scatter. The tests had
/// solid cores; tests of honeycomb sandwiches (NASA TP-1785, table VII) lie
/// below it, so a honeycomb is checked with
/// [`HONEYCOMB_WRINKLING_COEFFICIENT`] as well.
pub const WRINKLING_COEFFICIENT: f64 = 0.5;

/// Default coefficient k of the wrinkling stress on a honeycomb, sigma = k (E_f
/// E_c t_f/t_c)^(1/2) [-]: a reasonable lower bound of the tests of Norris et
/// al. with imperfect faces (NASA/CR-1999-208994, p. 19 and table 3; theory and
/// the honeycomb struts of Norris, Boller and Voss: 0.82). A design value, no
/// guaranteed lower bound: those tests had SOLID cores, and tests of honeycomb
/// panels in the same table lie below it (0.41 and less; the report doubts that
/// they meet the assumptions of the theory). 0.33 is the conservative handbook
/// value (docs/BUCKLING.md "Sandwich"). Input
/// `buckling.honeycomb_wrinkling_coefficient`; the wrinkling margins of
/// honeycomb sandwiches are proportional to it wherever this form governs.
pub const HONEYCOMB_WRINKLING_COEFFICIENT: f64 = 0.60;

/// Factor of the dimpling formula sigma_d = K E_f/(1 - nu^2) (t_f/s)^2 [-]
/// (K = 2, Norris/Kuenzi FPL 1817 and Hexcel AGU 075b).
pub const DIMPLING_COEFFICIENT: f64 = 2.0;

/// Poisson's ratio of a foam core for E_c = 2 (1 + nu) G_c when no
/// through-thickness modulus is given [-]: 1/3 for open and closed cell
/// foams (L. J. Gibson, M. F. Ashby, *Cellular Solids*, 2nd ed., Cambridge
/// 1997, §5.3). Honeycombs need the entered E_z.
pub const FOAM_POISSON: f64 = 1.0 / 3.0;

/// Number of directions from 0 to 180 deg in which the faces are checked [-],
/// a step of 3 deg with 0, 45 and 90 deg among them. Chosen by the port: the
/// largest compression lies at most 1.5 deg beside a direction of the scan,
/// where a uniaxial stress is 0.07 % smaller. More directions cost run time.
const DIRECTIONS: usize = 60;

/// Transverse shear stiffness S = G d^2 / c [N/mm] (G [MPa], d and c [mm]).
pub fn shear_stiffness(shear_modulus_mpa: f64, face_distance_mm: f64, core_mm: f64) -> f64 {
    if core_mm <= 0.0 {
        return 0.0;
    }
    shear_modulus_mpa * face_distance_mm * face_distance_mm / core_mm
}

/// Transverse shear moduli [G_xz, G_yz, G_xz,yz] [MPa] in the laminate axes
/// of a core whose ribbon runs at `angle_deg` against the laminate x axis
/// (`along`: modulus with the ribbon, `across`: across it). The third value
/// couples the two directions; 0 at 0 and 90 deg.
pub fn turned_shear_moduli(along: f64, across: f64, angle_deg: f64) -> [f64; 3] {
    if angle_deg == 0.0 {
        return [along, across, 0.0];
    }
    if angle_deg.abs() == 90.0 {
        return [across, along, 0.0];
    }
    let (s, c) = angle_deg.to_radians().sin_cos();
    [
        along * c * c + across * s * s,
        along * s * s + across * c * c,
        (along - across) * s * c,
    ]
}

/// Load factor of shear crimping under the membrane load `n` = [N_x, N_y,
/// N_xy] [N/mm] (tension positive) for the transverse shear stiffness `s` =
/// [S_x, S_y, S_xy] [N/mm]: the smallest lambda with
/// lambda (-n N n) = n S n over all wave directions n, 1/lambda = largest
/// eigenvalue of S^-1 (-N). Both signs of N_xy are covered (they differ only
/// with S_xy). None: no direction is compressed.
pub fn crimping_factor(s: [f64; 3], n: [f64; 3]) -> Option<f64> {
    let a = s[0] * s[1] - s[2] * s[2];
    if a <= 0.0 {
        return None;
    }
    let c = n[0] * n[1] - n[2] * n[2];
    let largest = [n[2], -n[2]]
        .map(|shear| {
            let b = -n[0] * s[1] - n[1] * s[0] + 2.0 * shear * s[2];
            (b + (b * b - 4.0 * a * c).max(0.0).sqrt()) / (2.0 * a)
        })
        .into_iter()
        .fold(0.0, f64::max);
    (largest > 0.0).then(|| 1.0 / largest)
}

/// Directional derivative of [`shear_stiffness`] for the changes `dd` of
/// the face distance and `dc` of the core thickness [mm per unit of the
/// parameter]: dS = G (2 d dd / c - d^2 dc / c^2).
pub fn shear_stiffness_derivative(
    shear_modulus_mpa: f64,
    face_distance_mm: f64,
    core_mm: f64,
    dd: f64,
    dc: f64,
) -> f64 {
    if core_mm <= 0.0 {
        return 0.0;
    }
    let d = face_distance_mm;
    shear_modulus_mpa * (2.0 * d * dd / core_mm - d * d * dc / (core_mm * core_mm))
}

/// Hoff-Mautner wrinkling stress [MPa].
pub fn wrinkling_stress(face_modulus_mpa: f64, core_modulus_mpa: f64, core_shear_mpa: f64) -> f64 {
    WRINKLING_COEFFICIENT * (face_modulus_mpa * core_modulus_mpa * core_shear_mpa).cbrt()
}

/// Depth of a honeycomb core under a face, for its wrinkling stress.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HoneycombDepth {
    /// Coefficient k ([`HONEYCOMB_WRINKLING_COEFFICIENT`]) [-].
    pub coefficient: f64,
    /// Thickness of the core between the two faces it supports [mm].
    pub thickness_mm: f64,
}

/// The core as the elastic support of a face in wrinkling.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceSupport {
    /// Through-thickness modulus E_c [MPa].
    pub modulus_mpa: f64,
    /// Shear moduli [G_xz, G_yz, coupling] in the laminate axes [MPa]
    /// ([`turned_shear_moduli`]).
    pub shear_mpa: [f64; 3],
    /// Honeycomb: its depth; None: a solid core (foam).
    pub honeycomb: Option<HoneycombDepth>,
}

impl FaceSupport {
    /// Wrinkling stress [MPa] of a face with the bending modulus
    /// `face_modulus_mpa` and the thickness `face_mm`, for the core shear
    /// modulus `core_shear_mpa` in the direction of the wave. Honeycomb: the
    /// lower of both forms.
    fn wrinkling_stress(&self, face_modulus_mpa: f64, face_mm: f64, core_shear_mpa: f64) -> f64 {
        let solid = wrinkling_stress(face_modulus_mpa, self.modulus_mpa, core_shear_mpa);
        self.honeycomb.map_or(solid, |core| {
            solid.min(honeycomb_wrinkling_stress(
                core.coefficient,
                face_modulus_mpa,
                self.modulus_mpa,
                face_mm / core.thickness_mm,
            ))
        })
    }
}

/// Wrinkling stress of a face on a honeycomb [MPa]: k (E_f E_c t_f/t_c)^(1/2)
/// with the ratio `face_to_core` = t_f/t_c of the thicknesses.
pub fn honeycomb_wrinkling_stress(
    coefficient: f64,
    face_modulus_mpa: f64,
    core_modulus_mpa: f64,
    face_to_core: f64,
) -> f64 {
    coefficient * (face_modulus_mpa * core_modulus_mpa * face_to_core).sqrt()
}

/// Bending stiffness (D11, D12, D22, D66) in the axes turned by the angle with
/// the sine `s` and the cosine `c` against the laminate axes (D is a tensor of
/// fourth order like the stiffness of a ply, here with D16 and D26).
fn turned_bending_stiffness(d: &Matrix3, s: f64, c: f64) -> [f64; 4] {
    let (c2, s2, cs) = (c * c, s * s, c * s);
    let [d11, d12, d16] = d[0];
    let (d22, d26, d66) = (d[1][1], d[1][2], d[2][2]);
    let mixed = d12 + 2.0 * d66;
    // change of D12 and D66 against the laminate axes
    let turned = (d11 + d22 - 2.0 * d12 - 4.0 * d66) * cs * cs + 2.0 * (d26 - d16) * cs * (c2 - s2);
    [
        d11 * c2 * c2 + 2.0 * mixed * cs * cs + d22 * s2 * s2 + 4.0 * cs * (d16 * c2 + d26 * s2),
        d12 + turned,
        d11 * s2 * s2 + 2.0 * mixed * cs * cs + d22 * c2 * c2 - 4.0 * cs * (d16 * s2 + d26 * c2),
        d66 + turned,
    ]
}

/// Allowable stresses of one face of a sandwich against its local
/// instabilities, in every direction of the laminate.
#[derive(Clone, Debug)]
pub struct FaceStability {
    /// Bending stiffness of the face about its middle, free to strain in its
    /// plane: D - B A^-1 B [N mm].
    bending: Matrix3,
    thickness_mm: f64,
    /// Wrinkling stress for the compression along every direction [MPa] and
    /// the smallest of them; empty: not evaluated.
    wrinkling_mpa: Vec<f64>,
    smallest_wrinkling_mpa: f64,
    /// Dimpling stress, the same in every direction [MPa].
    dimpling_mpa: Option<f64>,
}

/// Sine and cosine of the direction `k` of [`DIRECTIONS`].
fn direction(k: usize) -> (f64, f64) {
    // exact at 90 deg, so a face without stiffness across is not blurred
    if 2 * k == DIRECTIONS {
        return (1.0, 0.0);
    }
    (std::f64::consts::PI * k as f64 / DIRECTIONS as f64).sin_cos()
}

impl FaceStability {
    /// The face with the stiffness `face`; None: no stiffness in its plane.
    pub fn new(face: &Abd) -> Option<Self> {
        let a_inverse = invert3(&face.a)?;
        let mut bending = face.d;
        for (i, row) in bending.iter_mut().enumerate() {
            for (j, value) in row.iter_mut().enumerate() {
                for k in 0..3 {
                    for l in 0..3 {
                        *value -= face.b[i][k] * a_inverse[k][l] * face.b[l][j];
                    }
                }
            }
        }
        Some(FaceStability {
            bending,
            thickness_mm: face.thickness_mm,
            wrinkling_mpa: Vec::new(),
            smallest_wrinkling_mpa: f64::INFINITY,
            dimpling_mpa: None,
        })
    }

    /// With the wrinkling stresses on the core `support`.
    ///
    /// A wrinkle whose wave runs along the direction phi bends the face as a
    /// cylinder, so its stiffness is D11 turned to phi, and shears the core in
    /// the plane of phi and the normal. E_f = 12 (1 - nu^2) D11(phi)/t^3; nu^2
    /// = D12^2/(D11 D22) is taken in the direction where it is smallest (the
    /// main axes of the laminate; for an isotropic face every direction).
    pub fn with_wrinkling(mut self, support: &FaceSupport) -> Self {
        let turned: Vec<[f64; 4]> = (0..DIRECTIONS)
            .map(|k| {
                let (s, c) = direction(k);
                turned_bending_stiffness(&self.bending, s, c)
            })
            .collect();
        let poisson_squared = turned
            .iter()
            .map(|[d11, d12, d22, _]| d12 * d12 / (d11 * d22))
            .fold(1.0, f64::min);
        let to_modulus = 12.0 * (1.0 - poisson_squared) / self.thickness_mm.powi(3);
        self.wrinkling_mpa = turned
            .iter()
            .enumerate()
            .map(|(k, [d11, ..])| {
                let (s, c) = direction(k);
                let [xz, yz, coupling] = support.shear_mpa;
                let shear = xz * c * c + yz * s * s + 2.0 * coupling * s * c;
                support.wrinkling_stress(to_modulus * d11, self.thickness_mm, shear)
            })
            .collect();
        self.smallest_wrinkling_mpa = self.smallest_wrinkling();
        self
    }

    /// With the dimpling stress over the cells of the size `cell_size_mm`:
    /// sigma_d = 3 K/(s^2 t) (2 (D11 D22)^(1/2) + 2 D12 + 4 D66), for an
    /// isotropic face K E/(1 - nu^2) (t/s)^2 with K =
    /// [`DIMPLING_COEFFICIENT`]. The bracket depends on the axes in which the
    /// buckle is thought (a cell has none of its own); the smallest one counts.
    pub fn with_dimpling(mut self, cell_size_mm: f64) -> Self {
        let bracket = (0..DIRECTIONS)
            .map(|k| {
                let (s, c) = direction(k);
                let [d11, d12, d22, d66] = turned_bending_stiffness(&self.bending, s, c);
                2.0 * (d11 * d22).max(0.0).sqrt() + 2.0 * d12 + 4.0 * d66
            })
            .fold(f64::INFINITY, f64::min);
        self.dimpling_mpa = Some(
            3.0 * DIMPLING_COEFFICIENT * bracket
                / (cell_size_mm * cell_size_mm)
                / self.thickness_mm,
        );
        self
    }

    /// The smallest wrinkling stress of all directions [MPa] (compression in
    /// every direction); infinite: not evaluated.
    pub fn smallest_wrinkling(&self) -> f64 {
        self.wrinkling_mpa
            .iter()
            .copied()
            .fold(f64::INFINITY, f64::min)
    }

    /// The dimpling stress [MPa]; None: not evaluated.
    pub fn dimpling_mpa(&self) -> Option<f64> {
        self.dimpling_mpa
    }

    /// Load factor of dimpling under the stress (x, y, xy) [MPa]: against the
    /// largest principal compression. None: no compression, not evaluated.
    pub fn dimpling_factor(&self, [sx, sy, txy]: [f64; 3]) -> Option<f64> {
        let compression = principal_compression(sx, sy, txy);
        self.dimpling_mpa
            .filter(|_| compression > 0.0)
            .map(|allowable| allowable / compression)
    }

    /// Load factor of wrinkling under the stress (x, y, xy) [MPa]: the
    /// smallest ratio of the wrinkling stress to the compression over all
    /// directions, for both signs of the shear stress (which side of the wall
    /// is outside is not known, as for the plies). None: no compression, not
    /// evaluated, or not below `limit`.
    pub fn wrinkling_factor(&self, [sx, sy, txy]: [f64; 3], limit: f64) -> Option<f64> {
        let compression = principal_compression(sx, sy, txy);
        if compression <= 0.0 || self.smallest_wrinkling_mpa >= limit * compression {
            return None;
        }
        self.wrinkling_mpa
            .iter()
            .enumerate()
            .filter_map(|(k, allowable)| {
                let (s, c) = direction(k);
                let along = -(sx * c * c + sy * s * s) + 2.0 * (txy * s * c).abs();
                (along > 0.0).then(|| allowable / along)
            })
            .reduce(f64::min)
            .filter(|factor| *factor < limit)
    }
}

/// Largest principal compressive stress (as a positive number) of a plane
/// stress state [MPa]; 0 if both principal stresses are tensile.
pub fn principal_compression(sx: f64, sy: f64, txy: f64) -> f64 {
    let mean = 0.5 * (sx + sy);
    let radius = (0.25 * (sx - sy) * (sx - sy) + txy * txy).sqrt();
    (-(mean - radius)).max(0.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::laminate::{abd, Lamina, PlyElastic};
    use crate::tolerance::{FLOAT_EXACT, ROUNDING_NOISE};

    /// Unidirectional ply without Poisson's ratio: 120 GPa along and 8 GPa
    /// across the fibres, shear modulus 4 GPa.
    const UD: PlyElastic = PlyElastic {
        e1_mpa: 120e3,
        e2_mpa: 8e3,
        g12_mpa: 4e3,
        nu12: 0.0,
    };

    /// A face of (ply, angle [deg], thickness [mm]).
    fn face(plies: &[(PlyElastic, f64, f64)]) -> FaceStability {
        let layers: Vec<Lamina> = plies
            .iter()
            .map(|&(elastic, angle_deg, thickness_mm)| Lamina {
                elastic,
                strength: None,
                angle_deg,
                thickness_mm,
            })
            .collect();
        FaceStability::new(&abd(&layers)).unwrap()
    }

    /// A solid core with the through-thickness modulus and the shear moduli.
    fn solid_core(modulus_mpa: f64, shear_mpa: [f64; 3]) -> FaceSupport {
        FaceSupport {
            modulus_mpa,
            shear_mpa,
            honeycomb: None,
        }
    }

    /// The nine wrinkling tests of NASA TP-1785 (table VII): faces [0, 45, -45,
    /// 90]s with E1 = 133, E2 = 9.1, G12 = 5.58 GPa, nu12 = 0.37 on a glass
    /// honeycomb with E_c = 345, G_xz = 200, G_yz = 83 MPa (table IX), loaded
    /// along the ribbon. Thicknesses of the core and of the thinner face as
    /// measured (table II, panels BT-4 to BT-12). The solid form alone lies far
    /// above every test; the honeycomb form with the conservative handbook value
    /// 0.33 lies below every one. With the nominal ply of 0.0762 mm instead of
    /// the measured 0.071 mm it would be 277.5 MPa at 25.4 mm, 0.4 % above the
    /// weakest test. No proof of the default 0.60, which lies above these tests.
    #[test]
    fn the_conservative_coefficient_lies_below_the_honeycomb_tests() {
        const CONSERVATIVE: f64 = 0.33;
        let ply = PlyElastic {
            e1_mpa: 133e3,
            e2_mpa: 9.1e3,
            g12_mpa: 5.58e3,
            nu12: 0.37,
        };
        let angles = [0.0, 45.0, -45.0, 90.0, 90.0, -45.0, 45.0, 0.0];
        let allowable = |face_mm: f64, honeycomb: Option<HoneycombDepth>| {
            let support = FaceSupport {
                honeycomb,
                ..solid_core(345.0, [200.0, 83.0, 0.0])
            };
            let plies = angles.map(|angle| (ply, angle, face_mm / 8.0));
            let face = face(&plies).with_wrinkling(&support);
            face.wrinkling_factor([-1.0, 0.0, 0.0], 9e9).unwrap()
        };
        // core and face [mm], failure stress [MPa]
        let tests = [
            (12.92, 0.5249, 454.7),
            (12.97, 0.5475, 447.5),
            (12.97, 0.5390, 455.1),
            (19.21, 0.5786, 356.1),
            (19.17, 0.5926, 374.6),
            (19.17, 0.5644, 332.2),
            (25.72, 0.5814, 365.8),
            (25.69, 0.5729, 276.5),
            (26.84, 0.5786, 289.9),
        ];
        for (thickness_mm, face_mm, test_mpa) in tests {
            let depth = HoneycombDepth {
                coefficient: CONSERVATIVE,
                thickness_mm,
            };
            let value = allowable(face_mm, Some(depth));
            assert!(value < test_mpa, "{value} {test_mpa}");
            assert!(value > 0.7 * test_mpa, "{value} {test_mpa}");
            assert!(allowable(face_mm, None) > 1.5 * test_mpa);
        }
        // by hand with the bending modulus 78.6 GPa (11.405 Msi) that
        // NASA/CR-1999-208994 gives for this face:
        // 0.33 (78600 * 345 * 0.6096/25.4)^(1/2) = 266.2 MPa
        let by_hand = honeycomb_wrinkling_stress(CONSERVATIVE, 78.6e3, 345.0, 0.6096 / 25.4);
        assert!((by_hand - 266.2).abs() < 0.1, "{by_hand}");
    }

    /// E_f = 60 GPa, t_f = 0.3 mm on a honeycomb with E_c = 138, G = 40 MPa. By
    /// hand: solid form 0.5 (3.312e11)^(1/3) = 345.9 MPa; honeycomb form with
    /// the default 0.60 (8.28e6 * 0.3/t_c)^(1/2) = 299.0 MPa at 10 mm, 669 MPa at
    /// 2 mm (the solid one governs), 211.5 MPa at 20 mm.
    #[test]
    fn the_lower_form_counts_on_a_honeycomb() {
        let fabric = PlyElastic {
            e1_mpa: 60e3,
            e2_mpa: 60e3,
            g12_mpa: 30e3,
            nu12: 0.0,
        };
        for (thickness_mm, expected) in [(2.0, 345.92), (10.0, 299.04), (20.0, 211.45)] {
            let support = FaceSupport {
                honeycomb: Some(HoneycombDepth {
                    coefficient: HONEYCOMB_WRINKLING_COEFFICIENT,
                    thickness_mm,
                }),
                ..solid_core(138.0, [40.0, 40.0, 0.0])
            };
            let stress = face(&[(fabric, 0.0, 0.3)])
                .with_wrinkling(&support)
                .smallest_wrinkling();
            assert!(
                (stress / expected - 1.0).abs() < 1e-4,
                "{stress} {expected}"
            );
        }
    }

    fn assert_close(value: f64, expected: f64) {
        assert!((value / expected - 1.0).abs() < 1e-9, "{value} {expected}");
    }

    /// One unidirectional ply on a honeycomb (E_c = 138, G_L = 40, G_W = 24
    /// MPa), by hand:
    /// * compression of 100 MPa along the fibres: E_f = 120 GPa, G_L,
    /// * across the fibres: E_f = 8 GPa, G_W,
    /// * 100 MPa along and 50 MPa across: the wave across the fibres has
    ///   0.5 (8000 * 138 * 24)^(1/3) = 149.1 MPa against 50 MPa, the one along
    ///   them 0.5 (120000 * 138 * 40)^(1/3) = 435.8 MPa against 100 MPa: the
    ///   weak direction governs with the smaller stress,
    /// * a ribbon across the fibres: G_W for the wave along them.
    #[test]
    fn a_unidirectional_face_has_the_modulus_of_the_load_direction() {
        let core = [40.0, 24.0, 0.0];
        let ply = face(&[(UD, 0.0, 0.3)]).with_wrinkling(&solid_core(138.0, core));
        let factor = |stress| ply.wrinkling_factor(stress, f64::INFINITY).unwrap();
        let along = 0.5 * (120e3 * 138.0 * 40.0_f64).cbrt();
        let across = 0.5 * (8e3 * 138.0 * 24.0_f64).cbrt();
        assert_close(factor([-100.0, 0.0, 0.0]), along / 100.0);
        assert_close(factor([0.0, -100.0, 0.0]), across / 100.0);
        // beside 90 deg the stress of the face grows faster than its modulus
        let combined = factor([-100.0, -50.0, 0.0]);
        assert!(combined <= across / 50.0 && combined > 0.9 * across / 50.0);
        assert!(combined < along / 100.0);
        let turned = face(&[(UD, 0.0, 0.3)])
            .with_wrinkling(&solid_core(138.0, turned_shear_moduli(40.0, 24.0, 90.0)));
        let expected = 0.5 * (120e3 * 138.0 * 24.0_f64).cbrt() / 100.0;
        assert_close(
            turned.wrinkling_factor([-100.0, 0.0, 0.0], 9e9).unwrap(),
            expected,
        );
        // tension, and a factor that is not below the limit
        assert_eq!(ply.wrinkling_factor([10.0, 5.0, 0.0], f64::INFINITY), None);
        assert_eq!(ply.wrinkling_factor([-100.0, 0.0, 0.0], 0.5), None);
    }

    /// The bending modulus of plies counts, not the membrane modulus: 90/0/90
    /// with 0.1 mm each; the middle third of the thickness has 1/27 of its
    /// cube, so E_f along x = 120/27 + 8 * 26/27 = 12.148 GPa
    /// (membrane: 45.3 GPa); along y 8/27 + 120 * 26/27 = 115.85 GPa. For the
    /// unsymmetric face 0/90 with 0.1 mm each, free to strain: the beam of two
    /// materials with the neutral axis e = 0.05 (120 - 8)/128 = 0.04375 mm from
    /// the middle, EI = 128 * 0.1^3/12 + 128 * 0.1 (0.05^2 - 0.04375^2) GPa mm^3.
    #[test]
    fn the_bending_modulus_counts() {
        let core = [40.0, 40.0, 0.0];
        let expected = |e_gpa: f64| 0.5 * (e_gpa * 1e3 * 138.0 * 40.0).cbrt() / 100.0;
        let ply = face(&[(UD, 90.0, 0.1), (UD, 0.0, 0.1), (UD, 90.0, 0.1)])
            .with_wrinkling(&solid_core(138.0, core));
        let factor = |f: &FaceStability, stress| f.wrinkling_factor(stress, 9e9).unwrap();
        assert_close(factor(&ply, [-100.0, 0.0, 0.0]), expected(328.0 / 27.0));
        assert_close(factor(&ply, [0.0, -100.0, 0.0]), expected(3128.0 / 27.0));
        let pair =
            face(&[(UD, 0.0, 0.1), (UD, 90.0, 0.1)]).with_wrinkling(&solid_core(138.0, core));
        let ei = 128.0 * 0.001 / 12.0 + 12.8 * (0.05 * 0.05 - 0.04375 * 0.04375);
        assert_close(
            factor(&pair, [-100.0, 0.0, 0.0]),
            expected(12.0 * ei / 0.008),
        );
    }

    /// Pure shear on a fabric at 0/90 deg (E = 60 GPa, G = 4 GPa, nu = 0): the
    /// compression runs at 45 deg, between the fibres, where the bending
    /// modulus is (60 + 60)/4 + 4 = 34 GPa and not 60 GPa.
    #[test]
    fn shear_on_a_fabric_compresses_it_between_the_fibres() {
        let fabric = PlyElastic {
            e1_mpa: 60e3,
            e2_mpa: 60e3,
            g12_mpa: 4e3,
            nu12: 0.0,
        };
        let ply = face(&[(fabric, 0.0, 0.2)]).with_wrinkling(&solid_core(138.0, [32.0, 32.0, 0.0]));
        let expected = 0.5 * (34e3 * 138.0 * 32.0_f64).cbrt() / 100.0;
        for shear in [100.0, -100.0] {
            let factor = ply.wrinkling_factor([0.0, 0.0, shear], 9e9).unwrap();
            assert_close(factor, expected);
        }
        // dimpling: 6 t^2/(12 s^2) (2 * 60 + 4 * 4) GPa = 68 GPa (t/s)^2
        let cell = ply.with_dimpling(4.0).dimpling_mpa().unwrap();
        assert_close(cell, 68e3 * 0.05 * 0.05);
    }

    /// The turned bending stiffness is that of the plies turned the other way.
    #[test]
    fn turned_stiffness_is_that_of_turned_plies() {
        let plies = |turn: f64| {
            let angles = [(10.0, 0.1), (55.0, 0.2), (-30.0, 0.15)];
            face(&angles.map(|(angle, t)| (UD, angle - turn, t))).bending
        };
        let (s, c) = 25.0_f64.to_radians().sin_cos();
        let turned = turned_bending_stiffness(&plies(0.0), s, c);
        let expected = plies(25.0);
        for (value, (i, j)) in turned.iter().zip([(0, 0), (0, 1), (1, 1), (2, 2)]) {
            assert_close(*value, expected[i][j]);
        }
    }

    #[test]
    fn closed_forms() {
        // Hoff-Mautner: 0.5 (70000 * 100 * 40)^(1/3) = 0.5 * 3036.6
        let s = wrinkling_stress(70_000.0, 100.0, 40.0);
        assert!((s - 0.5 * (2.8e8_f64).cbrt()).abs() < ROUNDING_NOISE);
        // dimpling: 2 * 70000/(1 - 0.09) * (0.5/4.8)^2
        let isotropic = PlyElastic {
            e1_mpa: 70_000.0,
            e2_mpa: 70_000.0,
            g12_mpa: 70_000.0 / 2.6,
            nu12: 0.3,
        };
        let face = face(&[(isotropic, 0.0, 0.5)])
            .with_dimpling(4.8)
            .with_wrinkling(&solid_core(100.0, [40.0, 40.0, 0.0]));
        let d = face.dimpling_mpa().unwrap();
        assert!((d - 2.0 * 70_000.0 / 0.91 * (0.5_f64 / 4.8).powi(2)).abs() < ROUNDING_NOISE);
        // the isotropic face has the closed form in every direction
        for stress in face.wrinkling_mpa {
            assert!((stress - s).abs() < ROUNDING_NOISE);
        }
        // pure shear tau: principal compression = tau
        assert!((principal_compression(0.0, 0.0, 30.0) - 30.0).abs() < FLOAT_EXACT);
        assert_eq!(principal_compression(10.0, 5.0, 0.0), 0.0);
        assert!((principal_compression(-40.0, 0.0, 0.0) - 40.0).abs() < FLOAT_EXACT);
        assert!((shear_stiffness(30.0, 10.0, 9.0) - 30.0 * 100.0 / 9.0).abs() < FLOAT_EXACT);
    }

    #[test]
    fn crimping_by_hand() {
        let s = [400.0, 225.0, 0.0];
        let close = |a: Option<f64>, b: f64| assert!((a.unwrap() - b).abs() < ROUNDING_NOISE);
        close(crimping_factor(s, [-100.0, 0.0, 0.0]), 4.0);
        close(crimping_factor(s, [0.0, -100.0, 0.0]), 2.25);
        // tension along x does not help the waves across it
        close(crimping_factor(s, [50.0, -100.0, 0.0]), 2.25);
        // pure shear: (400 * 225)^(1/2) = 300
        close(crimping_factor(s, [0.0, 0.0, 100.0]), 3.0);
        assert_eq!(crimping_factor(s, [10.0, 5.0, 0.0]), None);
    }

    /// The closed form is the minimum over the wave directions.
    #[test]
    fn crimping_is_the_smallest_factor_of_all_wave_directions() {
        let s = turned_shear_moduli(41.4, 24.1, 30.0);
        for n in [[-3.0, 1.0, 2.0], [-1.0, -2.0, -0.5], [2.0, 0.5, 4.0]] {
            let scan = (0..36_000)
                .filter_map(|i| {
                    let (b, a) = (f64::from(i) * 0.005).to_radians().sin_cos();
                    let form = |m: [f64; 3]| m[0] * a * a + m[1] * b * b + 2.0 * m[2] * a * b;
                    let load = [n[2], -n[2]]
                        .map(|shear| -form([n[0], n[1], shear]))
                        .into_iter()
                        .fold(0.0, f64::max);
                    (load > 0.0).then(|| form(s) / load)
                })
                .fold(f64::INFINITY, f64::min);
            let exact = crimping_factor(s, n).unwrap();
            assert!((scan / exact - 1.0).abs() < 1e-6, "{scan} {exact}");
        }
    }

    #[test]
    fn a_turned_ribbon_swaps_the_moduli() {
        assert_eq!(turned_shear_moduli(40.0, 24.0, 0.0), [40.0, 24.0, 0.0]);
        assert_eq!(turned_shear_moduli(40.0, 24.0, -90.0), [24.0, 40.0, 0.0]);
        let [x, y, xy] = turned_shear_moduli(40.0, 24.0, 45.0);
        assert!((x - 32.0).abs() < FLOAT_EXACT && (y - 32.0).abs() < FLOAT_EXACT);
        assert!((xy - 8.0).abs() < FLOAT_EXACT);
    }
}

#[cfg(test)]
mod derivative_tests {
    #[test]
    fn shear_stiffness_derivative_matches_central_differences() {
        let (g, d, c, dd, dc) = (40.0, 9.0, 8.0, 0.6, 1.0);
        let h = 1e-5;
        let at = |s: f64| super::shear_stiffness(g, d + s * dd, c + s * dc);
        let fd = (at(h) - at(-h)) / (2.0 * h);
        let analytic = super::shear_stiffness_derivative(g, d, c, dd, dc);
        assert!(
            (analytic - fd).abs() <= 1e-8 * fd.abs(),
            "{analytic} vs {fd}"
        );
    }
}
