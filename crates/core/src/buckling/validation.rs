//! Validation of the Ritz buckling model against literature values and
//! closed forms (table in docs/BUCKLING.md). Plate buckling coefficient
//! k: N_cr = k pi^2 D / b^2 (b = loaded width, D = E t^3/(12 (1 - nu^2))).
//!
//! References:
//! * [TG] S. P. Timoshenko, J. M. Gere, *Theory of Elastic Stability*,
//!   2nd ed., McGraw-Hill 1961, ch. 9 (k = 4, 6.97, 10.07, 23.9, 5.35,
//!   8.98, 9.34).
//! * [SS] R. V. Southwell, S. W. Skan, Proc. R. Soc. A 105, 1924 (long
//!   plate in shear, k = 5.35).
//! * [SN] M. Stein, J. Neff, NACA TN 1222, 1947 (square plate in shear,
//!   k = 9.34).
//! * [J]  R. M. Jones, *Mechanics of Composite Materials*, 2nd ed., 1999,
//!   §6.3: specially orthotropic and antisymmetric cross-ply plates
//!   (Navier solutions).
//! * [W]  J. M. Whitney, *Structural Analysis of Laminated Anisotropic
//!   Plates*, Technomic 1987 (long orthotropic plate
//!   N = 2 pi^2/b^2 (sqrt(D11 D22) + D12 + 2 D66)).
//! * [Se] E. Seydel, Luftfahrtforschung 10, 1933 (long orthotropic plate
//!   in shear), in the curve fit N_xy = 4/b^2 (D11 D22^3)^(1/4)
//!   (8.125 + 5.045/B) for B = sqrt(D11 D22)/(D12 + 2 D66) >= 1 and
//!   4/b^2 sqrt(D22 (D12 + 2 D66)) (11.71 + 1.46 B^2) for B <= 1 (the
//!   curve fit of Seydel's values used in composite design handbooks;
//!   accuracy about 1-2 %).
//! * [B]  S. B. Batdorf, NACA Report 874, 1947 (curved panels, Donnell):
//!   long curved panel in axial compression, k = (1 + phi^2)^2/phi^2 +
//!   12 Z^2 phi^2/(pi^4 (1 + phi^2)^2), Z = b^2 sqrt(1 - nu^2)/(R t),
//!   minimized over phi = b/l.
//! * [A]  H. G. Allen, *Analysis and Design of Structural Sandwich
//!   Panels*, Pergamon 1969; F. J. Plantema, *Sandwich Construction*,
//!   Wiley 1961: plate with shear-flexible core, Navier mode:
//!   N = N_b/(1 + N_b alpha^2/((alpha^2 + beta^2) S)) with N_b the
//!   bending-only value; short waves: N -> S (shear crimping).

use super::ritz::*;
use super::{reduced_bending_stiffness, stiffness_from_abd};
use crate::consts::PI;
use crate::laminate::{abd, Lamina, Matrix3, PlyElastic};

/// Relative tolerance against exact closed forms that the sine series
/// represents exactly (Navier solutions) [-]: only quadrature and
/// eigen-solver rounding.
const EXACT: f64 = 1e-6;
/// Relative tolerance against tabulated literature coefficients given to
/// three digits, or against Ritz solutions converging from above [-].
const TABLE: f64 = 0.01;
/// Relative tolerance against the Seydel curve fit [-] (the fit itself is
/// quoted with 1-2 % accuracy).
const CURVE_FIT: f64 = 0.03;
/// Relative tolerance of the knock-down check [-]: the SP-8007 divisors
/// 29.8 (orthotropic) and 16 (isotropic) agree to 8e-4, and the curved
/// long-panel value matches Batdorf to 1e-3.
const KNOCK_DOWN: f64 = 1e-3;

const E: f64 = 70_000.0;
const NU: f64 = 0.3;
const T: f64 = 2.0;
const B: f64 = 500.0;

fn isotropic(e: f64, nu: f64, t: f64) -> PanelStiffness {
    let c = e / (1.0 - nu * nu);
    let base: Matrix3 = [[1.0, nu, 0.0], [nu, 1.0, 0.0], [0.0, 0.0, (1.0 - nu) / 2.0]];
    PanelStiffness {
        a: base.map(|r| r.map(|v| v * c * t)),
        b: [[0.0; 3]; 3],
        d: base.map(|r| r.map(|v| v * c * t.powi(3) / 12.0)),
        transverse_shear: None,
    }
}

fn plate_d() -> f64 {
    E * T.powi(3) / (12.0 * (1.0 - NU * NU))
}

fn panel(stiffness: PanelStiffness, edges: Edges, curvature: f64) -> Panel {
    Panel {
        pieces: vec![PanelPiece {
            width_mm: B,
            stiffness,
            curvature_per_mm: curvature,
        }],
        edges,
    }
}

fn k_of(lambda: f64) -> f64 {
    lambda * B * B / (PI * PI * plate_d())
}

fn close(value: f64, reference: f64, tolerance: f64) -> bool {
    (value - reference).abs() <= tolerance * reference.abs()
}

fn finite(panel: &Panel, length: f64, load: LoadDistribution, terms: Terms) -> f64 {
    let prepared = prepare(panel, &[load], Along::Finite { length_mm: length }, terms).unwrap();
    critical_factor(&prepared, &[1.0]).unwrap()
}

fn long(panel: &Panel, load: LoadDistribution, across: usize) -> (f64, f64) {
    long_refined(panel, &[load], &[1.0], Terms { along: 1, across }).unwrap()
}

fn compression() -> LoadDistribution {
    LoadDistribution::uniform(1, -1.0, 0.0, 0.0)
}

fn shear() -> LoadDistribution {
    LoadDistribution::uniform(1, 0.0, 0.0, 1.0)
}

#[test]
fn isotropic_simply_supported_compression() {
    let p = panel(isotropic(E, NU, T), Edges::SimplySupported, 0.0);
    // square [TG]: k = 4 (m = 1)
    let k = k_of(finite(
        &p,
        B,
        compression(),
        Terms {
            along: 4,
            across: 4,
        },
    ));
    assert!(close(k, 4.0, EXACT), "square k = {k}");
    // a/b = 1.5: k = (m b/a + a/(m b))^2 minimized, m = 2 -> 4.340 [TG]
    let k = k_of(finite(
        &p,
        1.5 * B,
        compression(),
        Terms {
            along: 5,
            across: 3,
        },
    ));
    let exact = (2.0 / 1.5 + 1.5 / 2.0_f64).powi(2);
    assert!(close(k, exact, EXACT), "a/b = 1.5 k = {k} vs {exact}");
    // long panel: k = 4 at l = b
    let (lambda, l) = long(&p, compression(), 6);
    assert!(
        close(k_of(lambda), 4.0, 1e-4) && close(l, B, 1e-3),
        "{} {l}",
        k_of(lambda)
    );
}

#[test]
fn isotropic_shear_and_bending() {
    let p = panel(isotropic(E, NU, T), Edges::SimplySupported, 0.0);
    // long plate in shear [SS], [TG]: k = 5.35
    let (lambda, _) = long(&p, shear(), 14);
    assert!(
        close(k_of(lambda), 5.35, TABLE),
        "long shear k = {}",
        k_of(lambda)
    );
    // the sign of the shear does not matter for an orthotropic plate
    let (negative, _) = long(&p, LoadDistribution::uniform(1, 0.0, 0.0, -1.0), 14);
    assert!(close(negative, lambda, 1e-9));
    // square plate in shear [SN], [TG]: k = 9.34
    let k = k_of(finite(
        &p,
        B,
        shear(),
        Terms {
            along: 10,
            across: 10,
        },
    ));
    assert!(close(k, 9.34, TABLE), "square shear k = {k}");
    // long plate, in-plane bending N_x = -1 .. +1 over the width [TG]: 23.9
    let bending = LoadDistribution {
        pieces: vec![PieceLoad {
            nx: [-1.0, 1.0],
            ..Default::default()
        }],
    };
    let (lambda, _) = long(&p, bending, 14);
    assert!(
        close(k_of(lambda), 23.9, TABLE),
        "bending k = {}",
        k_of(lambda)
    );
}

#[test]
fn isotropic_clamped() {
    let p = panel(isotropic(E, NU, T), Edges::Clamped, 0.0);
    // long plate, long edges clamped [TG]: compression 6.97, shear 8.98
    let (lambda, _) = long(&p, compression(), 8);
    assert!(close(k_of(lambda), 6.97, TABLE), "k = {}", k_of(lambda));
    let (lambda, _) = long(&p, shear(), 12);
    assert!(close(k_of(lambda), 8.98, TABLE), "k = {}", k_of(lambda));
    // square plate, all edges clamped, compression [TG]: 10.07
    let k = k_of(finite(
        &p,
        B,
        compression(),
        Terms {
            along: 8,
            across: 8,
        },
    ));
    assert!(close(k, 10.07, TABLE), "square clamped k = {k}");
}

fn orthotropic(d11: f64, d22: f64, d12: f64, d66: f64) -> PanelStiffness {
    PanelStiffness {
        a: [[1e5, 0.0, 0.0], [0.0, 1e5, 0.0], [0.0, 0.0, 3e4]],
        b: [[0.0; 3]; 3],
        d: [[d11, d12, 0.0], [d12, d22, 0.0], [0.0, 0.0, d66]],
        transverse_shear: None,
    }
}

#[test]
fn specially_orthotropic_closed_forms() {
    let (d11, d22, d12, d66) = (120_000.0, 30_000.0, 9_000.0, 15_000.0);
    let p = panel(orthotropic(d11, d22, d12, d66), Edges::SimplySupported, 0.0);
    // finite a/b = 1.5 [J]: N = pi^2/a^2 min_m (D11 m^2 + 2 (D12 + 2 D66)
    // (a/b)^2 + D22 (a/b)^4/m^2)
    let a = 1.5 * B;
    let r = a / B;
    let exact = (1..6)
        .map(|m| {
            let m = m as f64;
            PI * PI / (a * a)
                * (d11 * m * m + 2.0 * (d12 + 2.0 * d66) * r * r + d22 * r.powi(4) / (m * m))
        })
        .fold(f64::INFINITY, f64::min);
    let lambda = finite(
        &p,
        a,
        compression(),
        Terms {
            along: 6,
            across: 3,
        },
    );
    assert!(close(lambda, exact, EXACT), "{lambda} vs {exact}");
    // long plate [W]
    let exact = 2.0 * PI * PI / (B * B) * ((d11 * d22).sqrt() + d12 + 2.0 * d66);
    let (lambda, _) = long(&p, compression(), 4);
    assert!(close(lambda, exact, 1e-4), "{lambda} vs {exact}");
}

fn seydel(d11: f64, d22: f64, d12: f64, d66: f64) -> f64 {
    let h = d12 + 2.0 * d66;
    let ratio = (d11 * d22).sqrt() / h;
    if ratio >= 1.0 {
        4.0 / (B * B) * (d11 * d22.powi(3)).powf(0.25) * (8.125 + 5.045 / ratio)
    } else {
        4.0 / (B * B) * (d22 * h).sqrt() * (11.71 + 1.46 * ratio * ratio)
    }
}

#[test]
fn orthotropic_long_plate_in_shear() {
    // [Se]: B = 2.45 (stiff along the panel) and B = 0.5 (+-45 dominated)
    for (d11, d22, d12, d66) in [
        (120_000.0, 30_000.0, 9_000.0, 8_000.0),
        (30_000.0, 30_000.0, 15_000.0, 22_500.0),
    ] {
        let p = panel(orthotropic(d11, d22, d12, d66), Edges::SimplySupported, 0.0);
        let (lambda, _) = long(&p, shear(), 14);
        let reference = seydel(d11, d22, d12, d66);
        assert!(
            close(lambda, reference, CURVE_FIT),
            "{lambda} vs {reference}"
        );
    }
}

#[test]
fn bending_twisting_coupling_makes_shear_direction_matter() {
    // D16 = D26 != 0 (e.g. a +45 dominated skin): the two shear directions
    // differ, compression alone stays symmetric
    let mut s = orthotropic(40_000.0, 40_000.0, 25_000.0, 27_000.0);
    s.d[0][2] = 15_000.0;
    s.d[2][0] = 15_000.0;
    s.d[1][2] = 15_000.0;
    s.d[2][1] = 15_000.0;
    let p = panel(s, Edges::SimplySupported, 0.0);
    let (positive, _) = long(&p, shear(), 14);
    let (negative, _) = long(&p, LoadDistribution::uniform(1, 0.0, 0.0, -1.0), 14);
    assert!(
        (positive - negative).abs() > 0.2 * positive.min(negative),
        "{positive} {negative}"
    );
}

#[test]
fn curved_panel_axial_compression() {
    // [B]: Z = 10 and 30; the Navier mode is exact for Donnell's equations
    for z in [10.0, 30.0] {
        let radius = B * B * (1.0 - NU * NU).sqrt() / (z * T);
        let p = panel(isotropic(E, NU, T), Edges::SimplySupported, 1.0 / radius);
        let exact = (1..4000)
            .map(|i| {
                let phi = 0.01 * i as f64;
                let s = 1.0 + phi * phi;
                s * s / (phi * phi) + 12.0 * z * z * phi * phi / (PI.powi(4) * s * s)
            })
            .fold(f64::INFINITY, f64::min);
        let (lambda, _) = long(&p, compression(), 6);
        assert!(
            close(k_of(lambda), exact, 1e-3),
            "Z = {z}: {} vs {exact}",
            k_of(lambda)
        );
        assert!(k_of(lambda) > 4.0);
    }
}

#[test]
fn curved_panel_knock_down() {
    // SP-8007 on the Batdorf panel Z = 30: gamma from R/t (isotropic
    // form 1 - 0.901 (1 - exp(-sqrt(R/t)/16)) to the rounding of the
    // source's divisor), the knocked value lies between the flat k = 4
    // and the classical curved one: k = 4 + gamma (k_curved - 4)
    let z = 30.0;
    let radius = B * B * (1.0 - NU * NU).sqrt() / (z * T);
    let stiffness = isotropic(E, NU, T);
    let gamma = super::imperfection::knock_down_factor(
        radius,
        stiffness.a[0][0],
        stiffness.a[1][1],
        stiffness.d[0][0],
        stiffness.d[1][1],
    )
    .unwrap();
    let isotropic_gamma = 1.0 - 0.901 * (1.0 - (-(radius / T).sqrt() / 16.0).exp());
    assert!(
        close(gamma, isotropic_gamma, 1e-3),
        "{gamma} vs {isotropic_gamma}"
    );
    let curved = k_of(
        long(
            &panel(stiffness, Edges::SimplySupported, 1.0 / radius),
            compression(),
            6,
        )
        .0,
    );
    let flat = k_of(
        long(
            &panel(stiffness, Edges::SimplySupported, 0.0),
            compression(),
            6,
        )
        .0,
    );
    assert!(close(flat, 4.0, KNOCK_DOWN), "{flat}");
    let knocked = super::imperfection::knocked_down(flat, curved, gamma);
    assert!(
        close(knocked, 4.0 + gamma * (21.059 - 4.0), 1e-3),
        "{knocked}"
    );
    assert!(flat < knocked && knocked < curved);
}

fn sandwich(shear: f64) -> PanelStiffness {
    let mut s = isotropic(E, NU, T);
    s.transverse_shear = Some([shear, shear, 0.0]);
    s
}

#[test]
fn sandwich_shear_flexibility() {
    // [A] square, simply supported, Navier mode (m = 1, n = 1 governs for
    // these values): N = N_b/(1 + N_b/(2 S)) with N_b = 4 pi^2 D/b^2
    let n_b = 4.0 * PI * PI * plate_d() / (B * B);
    let s = 2.0 * n_b;
    let p = panel(sandwich(s), Edges::SimplySupported, 0.0);
    let lambda = finite(
        &p,
        B,
        compression(),
        Terms {
            along: 3,
            across: 3,
        },
    );
    let exact = n_b / (1.0 + n_b / (2.0 * s));
    assert!(close(lambda, exact, EXACT), "{lambda} vs {exact}");
    // shear crimping: very soft core -> lambda -> S
    let s = 0.01 * n_b;
    let p = panel(sandwich(s), Edges::SimplySupported, 0.0);
    let (lambda, _) = long(&p, compression(), 6);
    assert!(close(lambda, s, TABLE) && lambda >= s, "{lambda} vs {s}");
}

/// A ribbon at 90 deg is the same core with the moduli exchanged, the panel
/// under shear turned by 90 deg gives the same factor with the ribbon turned
/// along, and a ribbon at an angle makes the shear direction matter.
#[test]
fn sandwich_with_a_turned_ribbon() {
    use super::sandwich::turned_shear_moduli;
    let n_b = 4.0 * PI * PI * plate_d() / (B * B);
    let terms = Terms {
        along: 8,
        across: 8,
    };
    let square = |angle: f64, sign: f64| {
        let mut s = isotropic(E, NU, T);
        s.transverse_shear = Some(turned_shear_moduli(3.0 * n_b, 1.0 * n_b, angle));
        let p = panel(s, Edges::SimplySupported, 0.0);
        finite(&p, B, LoadDistribution::uniform(1, 0.0, 0.0, sign), terms)
    };
    assert!(close(square(0.0, 1.0), square(90.0, 1.0), EXACT));
    // mirror image: -30 deg with -N_xy
    assert!(close(square(30.0, 1.0), square(-30.0, -1.0), EXACT));
    assert!(!close(square(45.0, 1.0), square(45.0, -1.0), TABLE));
}

#[test]
fn unsymmetric_antisymmetric_cross_ply() {
    // [J] antisymmetric cross-ply [0/90] (B11 = -B22), simply supported
    // (S2), Navier mode: N a^2/(m pi)^2... with the T matrix condensed:
    // N alpha^2 = T33 + (2 T12 T23 T13 - T22 T13^2 - T11 T23^2)/(T11 T22 - T12^2)
    let ply = PlyElastic {
        e1_mpa: 181_000.0,
        e2_mpa: 10_300.0,
        g12_mpa: 7_170.0,
        nu12: 0.28,
    };
    let layers: Vec<Lamina> = [0.0, 90.0]
        .iter()
        .map(|&angle_deg| Lamina {
            elastic: ply,
            strength: None,
            angle_deg,
            thickness_mm: 1.0,
        })
        .collect();
    let stack = abd(&layers);
    assert!(stack.b[0][0].abs() > 1000.0 && (stack.b[0][0] + stack.b[1][1]).abs() < 1e-6);
    let p = panel(
        stiffness_from_abd(&stack, None),
        Edges::SimplySupported,
        0.0,
    );
    let (a, d, b) = (&stack.a, &stack.d, &stack.b);
    let beta = PI / B;
    let exact = (1..6)
        .map(|m| {
            let alpha = m as f64 * PI / B;
            let t11 = a[0][0] * alpha * alpha + a[2][2] * beta * beta;
            let t12 = (a[0][1] + a[2][2]) * alpha * beta;
            let t22 = a[2][2] * alpha * alpha + a[1][1] * beta * beta;
            let t13 = -b[0][0] * alpha.powi(3);
            let t23 = -b[1][1] * beta.powi(3);
            let t33 = d[0][0] * alpha.powi(4)
                + 2.0 * (d[0][1] + 2.0 * d[2][2]) * (alpha * beta).powi(2)
                + d[1][1] * beta.powi(4);
            (t33 + (2.0 * t12 * t23 * t13 - t22 * t13 * t13 - t11 * t23 * t23)
                / (t11 * t22 - t12 * t12))
                / (alpha * alpha)
        })
        .fold(f64::INFINITY, f64::min);
    let lambda = finite(
        &p,
        B,
        compression(),
        Terms {
            along: 4,
            across: 4,
        },
    );
    assert!(close(lambda, exact, EXACT), "{lambda} vs {exact}");
    // the coupling lowers the load; the reduced bending stiffness D* is a
    // lower bound
    let symmetric = PanelStiffness {
        b: [[0.0; 3]; 3],
        ..stiffness_from_abd(&stack, None)
    };
    let uncoupled = finite(
        &panel(symmetric, Edges::SimplySupported, 0.0),
        B,
        compression(),
        Terms {
            along: 4,
            across: 4,
        },
    );
    let reduced = PanelStiffness {
        b: [[0.0; 3]; 3],
        d: reduced_bending_stiffness(&stack).unwrap(),
        ..stiffness_from_abd(&stack, None)
    };
    let lower = finite(
        &panel(reduced, Edges::SimplySupported, 0.0),
        B,
        compression(),
        Terms {
            along: 4,
            across: 4,
        },
    );
    assert!(
        lambda < uncoupled && lower <= lambda * (1.0 + EXACT),
        "{lower} {lambda} {uncoupled}"
    );
}

#[test]
fn no_compression_no_buckling() {
    let p = panel(isotropic(E, NU, T), Edges::SimplySupported, 0.0);
    let prepared = prepare(
        &p,
        &[LoadDistribution::uniform(1, 1.0, 0.0, 0.0)],
        Along::Finite { length_mm: B },
        Terms {
            along: 3,
            across: 3,
        },
    )
    .unwrap();
    assert!(critical_factor(&prepared, &[1.0]).is_none());
}
