//! Classical lamination theory (CLT): ply stiffness, the ABD matrices of a
//! stack and the smeared (homogenized) membrane properties.
//!
//! Units: moduli and strengths in MPa (N/mm^2), thicknesses and z in mm,
//! so A is in N/mm, B in N and D in N mm. Angles in degrees, measured from
//! the laminate x axis (spanwise for wings and tails, along the fuselage
//! axis for fuselage shells) towards y.
//!
//! Stack order: the first layer is the outside (top) layer; z runs from
//! +h/2 (outside) to -h/2 (inside). B changes sign with this convention,
//! A and D do not.
//!
//! Reference: R. M. Jones, *Mechanics of Composite Materials*, 2nd ed.,
//! Taylor & Francis 1999, ch. 2 and 4; A. K. Kaw, *Mechanics of Composite
//! Materials*, 2nd ed., CRC 2006, ch. 2 and 4 (the unit tests use their
//! worked examples and the closed forms of cross-ply, angle-ply and
//! quasi-isotropic lay-ups).

use crate::consts::DEG_TO_RAD;

/// 3 x 3 matrix (row major) of the in-plane quantities (x, y, xy).
pub type Matrix3 = [[f64; 3]; 3];

/// Determinant below this fraction of the product of the diagonal terms
/// counts as singular [-] (a stack without in-plane stiffness in some
/// direction, e.g. a honeycomb core alone). Chosen by the port: real
/// laminates are many orders of magnitude above it; smaller values would
/// invert matrices that are singular up to rounding.
pub const SINGULAR_RELATIVE_DETERMINANT: f64 = 1e-12;

/// Elastic constants of an orthotropic ply in its material axes (1 =
/// fibre / warp direction, 2 = transverse / weft) [MPa, -].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlyElastic {
    pub e1_mpa: f64,
    pub e2_mpa: f64,
    pub g12_mpa: f64,
    /// Major Poisson's ratio nu12 (strain in 2 per strain in 1 under a
    /// stress in 1).
    pub nu12: f64,
}

impl PlyElastic {
    /// In-plane isotropic layer without Poisson coupling (a core: its
    /// in-plane modulus and shear modulus, usually small).
    pub fn isotropic_without_poisson(e_mpa: f64, g_mpa: f64) -> Self {
        PlyElastic {
            e1_mpa: e_mpa,
            e2_mpa: e_mpa,
            g12_mpa: g_mpa,
            nu12: 0.0,
        }
    }

    /// Reduced stiffness matrix Q in the material axes [MPa] (plane
    /// stress): Q11 = E1/(1 - nu12 nu21), Q22 = E2/(..), Q12 = nu12 Q22,
    /// Q66 = G12, nu21 = nu12 E2/E1.
    pub fn reduced_stiffness(&self) -> Matrix3 {
        let nu21 = if self.e1_mpa > 0.0 {
            self.nu12 * self.e2_mpa / self.e1_mpa
        } else {
            0.0
        };
        let denominator = 1.0 - self.nu12 * nu21;
        let q11 = self.e1_mpa / denominator;
        let q22 = self.e2_mpa / denominator;
        let q12 = self.nu12 * q22;
        [[q11, q12, 0.0], [q12, q22, 0.0], [0.0, 0.0, self.g12_mpa]]
    }
}

/// Strengths of a ply in its material axes (magnitudes) [MPa].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlyStrength {
    /// Tension along 1 (X_t).
    pub tension_1_mpa: f64,
    /// Compression along 1 (X_c).
    pub compression_1_mpa: f64,
    /// Tension along 2 (Y_t).
    pub tension_2_mpa: f64,
    /// Compression along 2 (Y_c).
    pub compression_2_mpa: f64,
    /// In-plane shear (S).
    pub shear_12_mpa: f64,
}

/// One layer of a stack.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lamina {
    pub elastic: PlyElastic,
    /// Strengths; None: the layer does not fail in-plane (a core), it is
    /// skipped by [`first_ply_failure`].
    pub strength: Option<PlyStrength>,
    /// Orientation of axis 1 against the laminate x axis [deg].
    pub angle_deg: f64,
    pub thickness_mm: f64,
}

/// Q-bar: the reduced stiffness rotated by `angle_deg` into the laminate
/// axes [MPa] (Jones eq. 2.85).
pub fn transformed_stiffness(q: &Matrix3, angle_deg: f64) -> Matrix3 {
    let (s, c) = (angle_deg * DEG_TO_RAD).sin_cos();
    let (c2, s2) = (c * c, s * s);
    let (c4, s4, c2s2) = (c2 * c2, s2 * s2, c2 * s2);
    let (q11, q12, q22, q66) = (q[0][0], q[0][1], q[1][1], q[2][2]);
    let b11 = q11 * c4 + 2.0 * (q12 + 2.0 * q66) * c2s2 + q22 * s4;
    let b12 = (q11 + q22 - 4.0 * q66) * c2s2 + q12 * (c4 + s4);
    let b22 = q11 * s4 + 2.0 * (q12 + 2.0 * q66) * c2s2 + q22 * c4;
    let b16 = (q11 - q12 - 2.0 * q66) * c2 * c * s + (q12 - q22 + 2.0 * q66) * s2 * s * c;
    let b26 = (q11 - q12 - 2.0 * q66) * s2 * s * c + (q12 - q22 + 2.0 * q66) * c2 * c * s;
    let b66 = (q11 + q22 - 2.0 * q12 - 2.0 * q66) * c2s2 + q66 * (c4 + s4);
    [[b11, b12, b16], [b12, b22, b26], [b16, b26, b66]]
}

/// The ABD matrices of a stack.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Abd {
    /// Extensional stiffness A [N/mm].
    pub a: Matrix3,
    /// Coupling stiffness B [N] (first layer outside, z up).
    pub b: Matrix3,
    /// Bending stiffness D [N mm].
    pub d: Matrix3,
    /// Total thickness h [mm].
    pub thickness_mm: f64,
}

/// Smeared membrane engineering constants of a stack, from a = A^-1:
/// E_x = 1/(h a11), E_y = 1/(h a22), G_xy = 1/(h a66), nu_xy = -a12/a11.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MembraneConstants {
    pub e_x_mpa: f64,
    pub e_y_mpa: f64,
    pub g_xy_mpa: f64,
    pub nu_xy: f64,
}

/// ABD matrices of the layers (first layer outside).
pub fn abd(layers: &[Lamina]) -> Abd {
    let h: f64 = layers.iter().map(|l| l.thickness_mm).sum();
    let mut a = [[0.0; 3]; 3];
    let mut b = [[0.0; 3]; 3];
    let mut d = [[0.0; 3]; 3];
    let mut z_top = h / 2.0;
    for layer in layers {
        let z_bottom = z_top - layer.thickness_mm;
        let q = transformed_stiffness(&layer.elastic.reduced_stiffness(), layer.angle_deg);
        let dz1 = z_top - z_bottom;
        let dz2 = (z_top * z_top - z_bottom * z_bottom) / 2.0;
        let dz3 = (z_top.powi(3) - z_bottom.powi(3)) / 3.0;
        for i in 0..3 {
            for j in 0..3 {
                a[i][j] += q[i][j] * dz1;
                b[i][j] += q[i][j] * dz2;
                d[i][j] += q[i][j] * dz3;
            }
        }
        z_top = z_bottom;
    }
    Abd {
        a,
        b,
        d,
        thickness_mm: h,
    }
}

/// Directional derivative of the ABD matrices of `layers` for the layer
/// thickness changes `dt` [mm per unit of the parameter] (one per layer;
/// `thickness_mm` of the result is sum dt).
///
/// With h = sum t_j the layer k spans z_top,k = h/2 - sum_(j<k) t_j to
/// z_bot,k = z_top,k - t_k, so a thicker layer i moves every interface:
/// dz_top,k/dt_i = 1/2 - [i < k], dz_bot,k/dt_i = 1/2 - [i <= k]
/// (the stack stays centred on its mid-plane). With
/// A = sum Q_k (z_top - z_bot), B = sum Q_k (z_top^2 - z_bot^2)/2,
/// D = sum Q_k (z_top^3 - z_bot^3)/3 (first layer outside, as [`abd`]):
///
/// ```text
/// dA = sum_k Q_k (dz_top - dz_bot)
/// dB = sum_k Q_k (z_top dz_top - z_bot dz_bot)
/// dD = sum_k Q_k (z_top^2 dz_top - z_bot^2 dz_bot)
/// ```
///
/// A is linear, B quadratic and D cubic in the thicknesses.
pub fn abd_derivative(layers: &[Lamina], dt: &[f64]) -> Abd {
    let h: f64 = layers.iter().map(|l| l.thickness_mm).sum();
    let dh: f64 = dt.iter().take(layers.len()).sum();
    let mut a = [[0.0; 3]; 3];
    let mut b = [[0.0; 3]; 3];
    let mut d = [[0.0; 3]; 3];
    let mut z_top = h / 2.0;
    let mut dz_top = dh / 2.0;
    for (layer, &dt_k) in layers.iter().zip(dt) {
        let z_bottom = z_top - layer.thickness_mm;
        let dz_bottom = dz_top - dt_k;
        let q = transformed_stiffness(&layer.elastic.reduced_stiffness(), layer.angle_deg);
        let d1 = dz_top - dz_bottom;
        let d2 = z_top * dz_top - z_bottom * dz_bottom;
        let d3 = z_top * z_top * dz_top - z_bottom * z_bottom * dz_bottom;
        for i in 0..3 {
            for j in 0..3 {
                a[i][j] += q[i][j] * d1;
                b[i][j] += q[i][j] * d2;
                d[i][j] += q[i][j] * d3;
            }
        }
        z_top = z_bottom;
        dz_top = dz_bottom;
    }
    Abd {
        a,
        b,
        d,
        thickness_mm: dh,
    }
}

/// Inverse of a 3 x 3 matrix; None if it is singular
/// ([`SINGULAR_RELATIVE_DETERMINANT`]).
pub fn invert3(m: &Matrix3) -> Option<Matrix3> {
    let cofactor =
        |r0: usize, r1: usize, c0: usize, c1: usize| m[r0][c0] * m[r1][c1] - m[r0][c1] * m[r1][c0];
    let c00 = cofactor(1, 2, 1, 2);
    let c01 = -cofactor(1, 2, 0, 2);
    let c02 = cofactor(1, 2, 0, 1);
    let det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
    let scale = (m[0][0] * m[1][1] * m[2][2]).abs();
    if !det.is_finite() || scale == 0.0 || det.abs() <= SINGULAR_RELATIVE_DETERMINANT * scale {
        return None;
    }
    let inv = [
        [c00, -cofactor(0, 2, 1, 2), cofactor(0, 1, 1, 2)],
        [c01, cofactor(0, 2, 0, 2), -cofactor(0, 1, 0, 2)],
        [c02, -cofactor(0, 2, 0, 1), cofactor(0, 1, 0, 1)],
    ];
    Some(inv.map(|row| row.map(|v| v / det)))
}

fn multiply(m: &Matrix3, v: [f64; 3]) -> [f64; 3] {
    [0, 1, 2].map(|i| m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2])
}

impl Abd {
    /// Smeared membrane constants; None if A is singular or h = 0 (not
    /// evaluated).
    pub fn membrane_constants(&self) -> Option<MembraneConstants> {
        let h = self.thickness_mm;
        let a = invert3(&self.a)?;
        if h <= 0.0 {
            return None;
        }
        Some(MembraneConstants {
            e_x_mpa: 1.0 / (h * a[0][0]),
            e_y_mpa: 1.0 / (h * a[1][1]),
            g_xy_mpa: 1.0 / (h * a[2][2]),
            nu_xy: -a[0][1] / a[0][0],
        })
    }

    /// Largest |B_ij| relative to the largest |A_ij| times h [-]: 0 for a
    /// symmetric stack.
    pub fn coupling_ratio(&self) -> f64 {
        let max = |m: &Matrix3| m.iter().flatten().fold(0.0_f64, |acc, v| acc.max(v.abs()));
        let reference = max(&self.a) * self.thickness_mm;
        if reference > 0.0 {
            max(&self.b) / reference
        } else {
            0.0
        }
    }

    /// |A16| and |A26| relative to A11 [-]: 0 for a balanced stack.
    pub fn shear_extension_ratio(&self) -> f64 {
        if self.a[0][0] > 0.0 {
            self.a[0][2].abs().max(self.a[1][2].abs()) / self.a[0][0]
        } else {
            0.0
        }
    }
}

/// Ply failure criterion in the material axes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FailureCriterion {
    /// Each stress against its strength (no interaction):
    /// index = max(|s1|/X, |s2|/Y, |t12|/S).
    MaxStress,
    /// Tsai-Hill (Jones eq. 2.150, tension or compression strengths by
    /// the sign of the stress): index^2 = (s1/X)^2 - s1 s2/X^2 + (s2/Y)^2
    /// + (t12/S)^2. Interactive, so biaxial ply stresses (a +-45 group in
    /// shear) fail earlier than with [`FailureCriterion::MaxStress`].
    TsaiHill,
}

/// First-ply failure of a membrane load: the factor lambda by which
/// `load` [N/mm] (Nx, Ny, Nxy) can be multiplied until the first ply
/// reaches the failure criterion (both criteria are homogeneous of degree
/// one in the stresses, so lambda = 1/index). The mid-plane strains are
/// eps = A^-1 N (bending-extension coupling neglected: the smeared groups
/// this is used for are balanced and thin). None: A singular or no layer
/// with strengths is loaded.
pub fn first_ply_failure(
    layers: &[Lamina],
    load: [f64; 3],
    criterion: FailureCriterion,
) -> Option<f64> {
    PlyCheck::new(layers)?
        .governing(load, criterion)
        .map(|(_, index)| 1.0 / index)
}

/// A stack prepared for repeated ply checks: A^-1 and the layers (the
/// per-ply strength check evaluates one stack under many loads).
#[derive(Clone, Debug)]
pub struct PlyCheck {
    a_inverse: Matrix3,
    layers: Vec<Lamina>,
    /// Transverse strain of every layer relative to the laminate's
    /// ([`Self::with_hoop_factors`]); None: the same in all layers.
    hoop_factors: Option<Vec<f64>>,
}

impl PlyCheck {
    /// None if A is singular.
    pub fn new(layers: &[Lamina]) -> Option<Self> {
        Some(PlyCheck {
            a_inverse: invert3(&abd(layers).a)?,
            layers: layers.to_vec(),
            hoop_factors: None,
        })
    }

    /// A curved wall: the transverse (hoop) strain of layer k is
    /// `factors[k]` times that of the laminate. The layers together still
    /// carry the whole load: N = sum t_k Q_k (eps_x, f_k eps_y, gamma_xy).
    /// None if the stiffness is singular.
    pub fn with_hoop_factors(layers: &[Lamina], factors: Vec<f64>) -> Option<Self> {
        let mut a = [[0.0; 3]; 3];
        for (layer, f) in layers.iter().zip(&factors) {
            let q = transformed_stiffness(&layer.elastic.reduced_stiffness(), layer.angle_deg);
            for i in 0..3 {
                for j in 0..3 {
                    a[i][j] += layer.thickness_mm * q[i][j] * if j == 1 { *f } else { 1.0 };
                }
            }
        }
        Some(PlyCheck {
            a_inverse: invert3(&a)?,
            layers: layers.to_vec(),
            hoop_factors: Some(factors),
        })
    }

    /// The layer with the largest failure index in the middle of its
    /// thickness, and the index, under the moments `moment` [N mm/mm]
    /// without membrane load: A eps + B kappa = 0, B eps + D kappa = M.
    /// None if the stiffness is singular or no layer with strengths is
    /// loaded.
    pub fn bending(
        layers: &[Lamina],
        moment: [f64; 3],
        criterion: FailureCriterion,
    ) -> Option<(usize, f64)> {
        let Abd {
            a,
            b,
            d,
            thickness_mm,
        } = abd(layers);
        let a_inverse = invert3(&a)?;
        let strain_of = |kappa: [f64; 3]| multiply(&a_inverse, multiply(&b, kappa)).map(|e| -e);
        // D - B A^-1 B, column by column
        let mut reduced = d;
        for j in 0..3 {
            let mut unit = [0.0; 3];
            unit[j] = 1.0;
            let column = multiply(&b, strain_of(unit));
            for i in 0..3 {
                reduced[i][j] += column[i];
            }
        }
        let kappa = multiply(&invert3(&reduced)?, moment);
        let strain = strain_of(kappa);
        let mut z = 0.5 * thickness_mm;
        let mut largest: Option<(usize, f64)> = None;
        for (i, layer) in layers.iter().enumerate() {
            z -= 0.5 * layer.thickness_mm;
            let at = [0, 1, 2].map(|k| strain[k] + z * kappa[k]);
            z -= 0.5 * layer.thickness_mm;
            if let Some(index) = ply_index(layer, at, criterion) {
                if index > largest.map_or(0.0, |l| l.1) {
                    largest = Some((i, index));
                }
            }
        }
        largest
    }

    /// Strains (eps_x, eps_y, gamma_xy) of every layer under `load`.
    fn layer_strains(&self, load: [f64; 3]) -> impl Iterator<Item = (&Lamina, [f64; 3])> {
        let [x, y, xy] = multiply(&self.a_inverse, load);
        self.layers.iter().enumerate().map(move |(k, layer)| {
            let f = self.hoop_factors.as_ref().map_or(1.0, |f| f[k]);
            (layer, [x, f * y, xy])
        })
    }

    /// Failure index of every layer under the membrane load `load` [N/mm]
    /// (strains eps = A^-1 N, ply stresses in the material axes); None for
    /// a layer without strengths (core), with a non-positive strength or
    /// without thickness.
    pub fn indices(&self, load: [f64; 3], criterion: FailureCriterion) -> Vec<Option<f64>> {
        self.layer_strains(load)
            .map(|(layer, strains)| ply_index(layer, strains, criterion))
            .collect()
    }

    /// Strains along the material axes 1 and 2 of every layer under the
    /// membrane load `load` [N/mm] [-].
    pub fn axis_strains(&self, load: [f64; 3]) -> Vec<[f64; 2]> {
        self.layer_strains(load)
            .map(|(layer, strains)| {
                let local = local_strains(layer.angle_deg, strains);
                [local[0], local[1]]
            })
            .collect()
    }

    /// The layer with the largest failure index (first one of equal
    /// indices) and the index; None if no layer with strengths is loaded.
    pub fn governing(&self, load: [f64; 3], criterion: FailureCriterion) -> Option<(usize, f64)> {
        let mut largest: Option<(usize, f64)> = None;
        for (i, index) in self.indices(load, criterion).into_iter().enumerate() {
            if let Some(index) = index {
                if index > largest.map_or(0.0, |l| l.1) {
                    largest = Some((i, index));
                }
            }
        }
        largest
    }
}

/// Strains (eps_1, eps_2, gamma_12) in the material axes of a ply at
/// `angle_deg` from the laminate strains (eps_x, eps_y, gamma_xy).
fn local_strains(angle_deg: f64, strains: [f64; 3]) -> [f64; 3] {
    let (s, c) = (angle_deg * DEG_TO_RAD).sin_cos();
    let (ex, ey, gxy) = (strains[0], strains[1], strains[2]);
    [
        c * c * ex + s * s * ey + c * s * gxy,
        s * s * ex + c * c * ey - c * s * gxy,
        2.0 * c * s * (ey - ex) + (c * c - s * s) * gxy,
    ]
}

/// Failure index of one layer under the mid-plane strains (eps_x, eps_y,
/// gamma_xy); None without strengths, or for a layer without thickness (a ply
/// group whose thickness table has run out): no ply is there.
fn ply_index(layer: &Lamina, strains: [f64; 3], criterion: FailureCriterion) -> Option<f64> {
    let strength = layer.strength.filter(|_| layer.thickness_mm > 0.0)?;
    let local = local_strains(layer.angle_deg, strains);
    let stress = multiply(&layer.elastic.reduced_stiffness(), local);
    let pick = |value: f64, tension: f64, compression: f64| {
        if value >= 0.0 {
            tension
        } else {
            compression
        }
    };
    let x = pick(
        stress[0],
        strength.tension_1_mpa,
        strength.compression_1_mpa,
    );
    let y = pick(
        stress[1],
        strength.tension_2_mpa,
        strength.compression_2_mpa,
    );
    let shear = strength.shear_12_mpa;
    if x <= 0.0 || y <= 0.0 || shear <= 0.0 {
        return None;
    }
    let (r1, r2, r6) = (stress[0] / x, stress[1] / y, stress[2] / shear);
    Some(match criterion {
        FailureCriterion::MaxStress => r1.abs().max(r2.abs()).max(r6.abs()),
        FailureCriterion::TsaiHill => {
            (r1 * r1 - stress[0] * stress[1] / (x * x) + r2 * r2 + r6 * r6)
                .max(0.0)
                .sqrt()
        }
    })
}

#[cfg(test)]
mod tests {
    #[test]
    fn abd_derivative_matches_central_differences() {
        let ply = |angle_deg: f64, thickness_mm: f64, e1_mpa: f64| super::Lamina {
            elastic: super::PlyElastic {
                e1_mpa,
                e2_mpa: 9_000.0,
                g12_mpa: 5_000.0,
                nu12: 0.3,
            },
            strength: None,
            angle_deg,
            thickness_mm,
        };
        let layers = [
            ply(45.0, 0.3, 135_000.0),
            ply(0.0, 0.5, 135_000.0),
            ply(0.0, 6.0, 80.0), // a core
            ply(-30.0, 0.25, 60_000.0),
        ];
        let dt = [0.7, -0.2, 1.3, 0.4];
        let analytic = super::abd_derivative(&layers, &dt);
        let h = 1e-4;
        let at = |s: f64| {
            let shifted: Vec<super::Lamina> = layers
                .iter()
                .zip(&dt)
                .map(|(l, d)| super::Lamina {
                    thickness_mm: l.thickness_mm + s * d,
                    ..*l
                })
                .collect();
            super::abd(&shifted)
        };
        let (up, down) = (at(h), at(-h));
        let close = |x: f64, y: f64, scale: f64| (x - y).abs() <= 1e-7 * scale;
        for (m, (u, w)) in [
            (&analytic.a, (&up.a, &down.a)),
            (&analytic.b, (&up.b, &down.b)),
            (&analytic.d, (&up.d, &down.d)),
        ] {
            let scale = m.iter().flatten().fold(0.0_f64, |s, v| s.max(v.abs()));
            for i in 0..3 {
                for j in 0..3 {
                    let fd = (u[i][j] - w[i][j]) / (2.0 * h);
                    assert!(close(m[i][j], fd, scale), "{} vs {fd}", m[i][j]);
                }
            }
        }
        assert!((analytic.thickness_mm - 2.2).abs() < 1e-12);
    }

    use super::*;

    /// Relative tolerance of the hand-formula comparisons [-]: the closed
    /// forms are exact, only rounding separates them from the summation.
    const EXACT: f64 = 1e-12;

    /// T300/5208 carbon/epoxy (Kaw, Example 2.6 / Table 2.1).
    const T300: PlyElastic = PlyElastic {
        e1_mpa: 181_000.0,
        e2_mpa: 10_300.0,
        g12_mpa: 7_170.0,
        nu12: 0.28,
    };

    fn close(a: f64, b: f64, rel: f64) -> bool {
        (a - b).abs() <= rel * a.abs().max(b.abs()).max(1e-30)
    }

    fn layers(angles: &[f64], t: f64) -> Vec<Lamina> {
        angles
            .iter()
            .map(|&angle_deg| Lamina {
                elastic: T300,
                strength: None,
                angle_deg,
                thickness_mm: t,
            })
            .collect()
    }

    #[test]
    fn reduced_stiffness_matches_kaw_example() {
        // Kaw, Example 2.6: Q11 = 181.8, Q12 = 2.897, Q22 = 10.35,
        // Q66 = 7.17 GPa (4 digits)
        let q = T300.reduced_stiffness();
        assert!(close(q[0][0], 181_811.0, 1e-4), "{}", q[0][0]);
        assert!(close(q[0][1], 2_897.0, 1e-3), "{}", q[0][1]);
        assert!(close(q[1][1], 10_347.0, 1e-3), "{}", q[1][1]);
        assert_eq!(q[2][2], 7_170.0);
        // rotated by 60 deg (Kaw, Example 2.7): Qbar11 = 23.65, Qbar12 =
        // 32.46, Qbar16 = 20.05, Qbar22 = 109.4, Qbar26 = 54.19, Qbar66 =
        // 36.74 GPa
        let qb = transformed_stiffness(&q, 60.0);
        for (value, expected) in [
            (qb[0][0], 23_650.0),
            (qb[0][1], 32_460.0),
            (qb[0][2], 20_050.0),
            (qb[1][1], 109_400.0),
            (qb[1][2], 54_190.0),
            (qb[2][2], 36_740.0),
        ] {
            assert!(close(value, expected, 2e-3), "{value} vs {expected}");
        }
    }

    #[test]
    fn cross_ply_symmetric() {
        // [0/90]s, ply t: A11 = A22 = (Q11 + Q22) 2t, A12 = 4t Q12,
        // A66 = 4t Q66, B = 0, D11 = (14 Q11 + 2 Q22) t^3/3,
        // D22 = (14 Q22 + 2 Q11) t^3/3, D16 = D26 = 0
        let t = 0.125;
        let s = abd(&layers(&[0.0, 90.0, 90.0, 0.0], t));
        let q = T300.reduced_stiffness();
        let (q11, q12, q22, q66) = (q[0][0], q[0][1], q[1][1], q[2][2]);
        assert!(close(s.a[0][0], (q11 + q22) * 2.0 * t, EXACT));
        assert!(close(s.a[1][1], (q11 + q22) * 2.0 * t, EXACT));
        assert!(close(s.a[0][1], 4.0 * t * q12, EXACT));
        assert!(close(s.a[2][2], 4.0 * t * q66, EXACT));
        assert!(s.coupling_ratio() < EXACT);
        assert!(s.shear_extension_ratio() < EXACT);
        let t3 = t * t * t;
        assert!(close(s.d[0][0], (14.0 * q11 + 2.0 * q22) * t3 / 3.0, EXACT));
        assert!(close(s.d[1][1], (14.0 * q22 + 2.0 * q11) * t3 / 3.0, EXACT));
        assert!(s.d[0][2].abs() < EXACT * s.d[0][0]);
        // smeared: E_x = (A11 - A12^2/A22)/h
        let c = s.membrane_constants().unwrap();
        let h = 4.0 * t;
        let a11 = s.a[0][0];
        let a12 = s.a[0][1];
        assert!(close(c.e_x_mpa, (a11 - a12 * a12 / a11) / h, 1e-12));
        assert!(close(c.g_xy_mpa, q66, 1e-12));
    }

    #[test]
    fn angle_ply_symmetric() {
        // [+45/-45]s: A11 = A22 = h (Q11 + Q22 + 2 Q12 + 4 Q66)/4,
        // A66 = h (Q11 + Q22 - 2 Q12)/4, A16 = 0 (balanced), B = 0, but
        // D16 = D26 = 4 Qbar16(45) t^3 with Qbar16(45) = (Q11 - Q22)/4
        let t = 0.125;
        let h = 4.0 * t;
        let s = abd(&layers(&[45.0, -45.0, -45.0, 45.0], t));
        let q = T300.reduced_stiffness();
        let (q11, q12, q22, q66) = (q[0][0], q[0][1], q[1][1], q[2][2]);
        assert!(close(
            s.a[0][0],
            h * (q11 + q22 + 2.0 * q12 + 4.0 * q66) / 4.0,
            1e-12
        ));
        assert!(close(s.a[2][2], h * (q11 + q22 - 2.0 * q12) / 4.0, 1e-12));
        assert!(s.shear_extension_ratio() < 1e-12);
        assert!(s.coupling_ratio() < 1e-12);
        let d16 = 4.0 * (q11 - q22) / 4.0 * t * t * t;
        assert!(close(s.d[0][2], d16, 1e-12), "{} vs {d16}", s.d[0][2]);
        assert!(close(s.d[1][2], d16, 1e-12));
    }

    #[test]
    fn quasi_isotropic() {
        // [0/45/-45/90]s: A = h (U1, U4, U5) with the invariants
        // U1 = (3Q11 + 3Q22 + 2Q12 + 4Q66)/8, U4 = (Q11 + Q22 + 6Q12 - 4Q66)/8,
        // U5 = (Q11 + Q22 - 2Q12 + 4Q66)/8 = (U1 - U4)/2; in-plane isotropic:
        // E = U1 (1 - (U4/U1)^2), nu = U4/U1, G = U5 = E / (2 (1 + nu))
        let t = 0.125;
        let h = 8.0 * t;
        let s = abd(&layers(
            &[0.0, 45.0, -45.0, 90.0, 90.0, -45.0, 45.0, 0.0],
            t,
        ));
        let q = T300.reduced_stiffness();
        let (q11, q12, q22, q66) = (q[0][0], q[0][1], q[1][1], q[2][2]);
        let u1 = (3.0 * q11 + 3.0 * q22 + 2.0 * q12 + 4.0 * q66) / 8.0;
        let u4 = (q11 + q22 + 6.0 * q12 - 4.0 * q66) / 8.0;
        let u5 = (q11 + q22 - 2.0 * q12 + 4.0 * q66) / 8.0;
        assert!(close(s.a[0][0], h * u1, 1e-12));
        assert!(close(s.a[1][1], h * u1, 1e-12));
        assert!(close(s.a[0][1], h * u4, 1e-12));
        assert!(close(s.a[2][2], h * u5, 1e-12));
        let c = s.membrane_constants().unwrap();
        let e = u1 * (1.0 - (u4 / u1).powi(2));
        assert!(close(c.e_x_mpa, e, 1e-12));
        assert!(close(c.e_y_mpa, e, 1e-12));
        assert!(close(c.nu_xy, u4 / u1, 1e-12));
        assert!(close(c.g_xy_mpa, e / (2.0 * (1.0 + c.nu_xy)), 1e-12));
        // T300/5208 quasi-isotropic: E about 69.7 GPa (Kaw, Example 4.4
        // order of magnitude; exact value from the invariants above)
        assert!(
            c.e_x_mpa > 65_000.0 && c.e_x_mpa < 75_000.0,
            "{}",
            c.e_x_mpa
        );
    }

    #[test]
    fn unsymmetric_has_coupling() {
        // [0/90] with the 0 ply outside (z in [0, t]) and the 90 ply in
        // [-t, 0]: B11 = (Q11 - Q22) t^2/2
        let t = 0.125;
        let s = abd(&layers(&[0.0, 90.0], t));
        let q = T300.reduced_stiffness();
        assert!(close(s.b[0][0], (q[0][0] - q[1][1]) * t * t / 2.0, 1e-12));
        assert!(s.coupling_ratio() > 0.1);
    }

    #[test]
    fn first_ply_failure_of_a_unidirectional_ply() {
        use FailureCriterion::*;
        let strength = PlyStrength {
            tension_1_mpa: 1500.0,
            compression_1_mpa: 1200.0,
            tension_2_mpa: 40.0,
            compression_2_mpa: 200.0,
            shear_12_mpa: 70.0,
        };
        let ply = |angle_deg| Lamina {
            elastic: T300,
            strength: Some(strength),
            angle_deg,
            thickness_mm: 1.0,
        };
        // 0 deg, Nx: sigma_1 = Nx / h, the fibre strength governs
        let tension = first_ply_failure(&[ply(0.0)], [1.0, 0.0, 0.0], MaxStress).unwrap();
        assert!(close(tension, 1500.0, 1e-9), "{tension}");
        let compression = first_ply_failure(&[ply(0.0)], [-1.0, 0.0, 0.0], MaxStress).unwrap();
        assert!(close(compression, 1200.0, 1e-9), "{compression}");
        // shear: tau_12 = Nxy / h
        let shear = first_ply_failure(&[ply(0.0)], [0.0, 0.0, 1.0], MaxStress).unwrap();
        assert!(close(shear, 70.0, 1e-9), "{shear}");
        // no strength: not evaluated
        let mut core = ply(0.0);
        core.strength = None;
        assert!(first_ply_failure(&[core], [1.0, 0.0, 0.0], TsaiHill).is_none());
    }

    #[test]
    fn tsai_hill_of_a_fabric_pair_in_shear() {
        // +-45 fabric (E1 = E2, X = Y) under Nxy: the plies see
        // s1 = -s2 = tau (one in tension along 1, the other along 2).
        // Max stress: tau = X_c. Tsai-Hill: the -45 ply has s1 = -tau
        // (X_c), s2 = +tau (Y_t): (tau/X_c)^2 + tau^2/X_c^2 + (tau/Y_t)^2 = 1
        // governs over the +45 ply (X_t, Y_c)
        let fabric = PlyElastic {
            e1_mpa: 25_000.0,
            e2_mpa: 25_000.0,
            g12_mpa: 4_000.0,
            nu12: 0.2,
        };
        let strength = PlyStrength {
            tension_1_mpa: 306.0,
            compression_1_mpa: 296.0,
            tension_2_mpa: 306.0,
            compression_2_mpa: 296.0,
            shear_12_mpa: 27.8,
        };
        let pair = [45.0, -45.0].map(|angle_deg| Lamina {
            elastic: fabric,
            strength: Some(strength),
            angle_deg,
            thickness_mm: 0.25,
        });
        let h = 0.5;
        let max_stress =
            first_ply_failure(&pair, [0.0, 0.0, 1.0], FailureCriterion::MaxStress).unwrap() / h;
        assert!(close(max_stress, 296.0, 1e-9), "{max_stress}");
        let tsai_hill =
            first_ply_failure(&pair, [0.0, 0.0, 1.0], FailureCriterion::TsaiHill).unwrap() / h;
        let expected = 1.0 / (2.0_f64 / (296.0 * 296.0) + 1.0 / (306.0 * 306.0)).sqrt();
        assert!(
            close(tsai_hill, expected, 1e-9),
            "{tsai_hill} vs {expected}"
        );
    }

    /// Relative tolerance of the closed-form failure stresses [-]: exact up
    /// to the rounding of the A^-1 and stress chain.
    const FAILURE_FORMULA: f64 = 1e-9;

    #[test]
    fn governing_ply_of_a_fabric_pair_in_shear() {
        // as above: under +Nxy the -45 ply (s1 = -tau against X_c, s2 =
        // +tau against Y_t) governs; under -Nxy the +45 ply, with the same
        // index (a balanced pair)
        let fabric = PlyElastic {
            e1_mpa: 25_000.0,
            e2_mpa: 25_000.0,
            g12_mpa: 4_000.0,
            nu12: 0.2,
        };
        let strength = PlyStrength {
            tension_1_mpa: 306.0,
            compression_1_mpa: 296.0,
            tension_2_mpa: 306.0,
            compression_2_mpa: 296.0,
            shear_12_mpa: 27.8,
        };
        let core = Lamina {
            elastic: PlyElastic::isotropic_without_poisson(50.0, 20.0),
            strength: None,
            angle_deg: 0.0,
            thickness_mm: 3.0,
        };
        let ply = |angle_deg| Lamina {
            elastic: fabric,
            strength: Some(strength),
            angle_deg,
            thickness_mm: 0.25,
        };
        // a core in between carries (a little) load but no ply allowables
        let stack = [ply(45.0), core, ply(-45.0)];
        let check = PlyCheck::new(&stack).unwrap();
        let positive = check
            .governing([0.0, 0.0, 1.0], FailureCriterion::TsaiHill)
            .unwrap();
        let negative = check
            .governing([0.0, 0.0, -1.0], FailureCriterion::TsaiHill)
            .unwrap();
        assert_eq!(positive.0, 2);
        assert_eq!(negative.0, 0);
        assert!(close(positive.1, negative.1, FAILURE_FORMULA));
        let indices = check.indices([0.0, 0.0, 1.0], FailureCriterion::TsaiHill);
        assert_eq!(indices[1], None);
        assert!(indices[0].unwrap() < indices[2].unwrap());
        // the same factor as first_ply_failure
        let lambda =
            first_ply_failure(&stack, [0.0, 0.0, 1.0], FailureCriterion::TsaiHill).unwrap();
        assert!(close(lambda, 1.0 / positive.1, EXACT));
        // unloaded: no governing ply
        assert_eq!(check.governing([0.0; 3], FailureCriterion::TsaiHill), None);
    }

    /// A ply group that has run out (thickness 0) cannot fail. Fabric of
    /// 1 mm (E = 50 GPa, nu = 0, X = 400 MPa) under 100 N/mm: 100 MPa, index
    /// 0.25, strain 0.2 %. The strain would load a UD ply of 150 GPa and
    /// X = 300 MPa to 300 MPa, index 1.
    #[test]
    fn ply_without_thickness_does_not_govern() {
        let layer = |e_mpa: f64, strength_mpa: f64, thickness_mm: f64| Lamina {
            elastic: PlyElastic::isotropic_without_poisson(e_mpa, 0.5 * e_mpa),
            strength: Some(PlyStrength {
                tension_1_mpa: strength_mpa,
                compression_1_mpa: strength_mpa,
                tension_2_mpa: strength_mpa,
                compression_2_mpa: strength_mpa,
                shear_12_mpa: strength_mpa,
            }),
            angle_deg: 0.0,
            thickness_mm,
        };
        let stack = [layer(50_000.0, 400.0, 1.0), layer(150_000.0, 300.0, 0.0)];
        for criterion in [FailureCriterion::MaxStress, FailureCriterion::TsaiHill] {
            let check = PlyCheck::new(&stack).unwrap();
            let (governing, index) = check.governing([100.0, 0.0, 0.0], criterion).unwrap();
            assert_eq!(governing, 0);
            assert!((index - 0.25).abs() < 1e-12, "{index}");
            assert_eq!(check.indices([100.0, 0.0, 0.0], criterion)[1], None);
        }
    }

    #[test]
    fn singular_stack_is_not_evaluated() {
        let core = Lamina {
            elastic: PlyElastic::isotropic_without_poisson(0.0, 0.0),
            strength: None,
            angle_deg: 0.0,
            thickness_mm: 10.0,
        };
        assert!(abd(&[core]).membrane_constants().is_none());
    }
}
