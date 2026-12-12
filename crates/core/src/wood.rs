//! Wood as a structural material: unit conversion, the value keys of the
//! wood catalogue of a library ([`crate::project::library::WoodData`]) and
//! the correction rules for moisture, temperature and grain angle.
//!
//! **Sole source**: H. Winter, "Richtlinien für den Holzflugzeugbau"
//! (Kriegsversion / Ringbuch, TU Braunschweig). Every rule below names the
//! section ("Abschnitt"), the page of that section ("S.") and the page of
//! the scanned copy ("PDF S."). The copy is not part of the repository.
//!
//! Winter gives his values in kg/cm^2 (kilogram-force per cm^2); the
//! library stores MPa: 1 kg/cm^2 = g_n / 100 MPa ([`KGF_PER_CM2_TO_MPA`]).
//! The functions here work in any consistent stress unit unless stated.
//!
//! Not given by Winter in the available copy (documented, no function):
//! a load-duration factor (B I, S. 21, PDF S. 26 describes creep only
//! qualitatively; B IIa2, S. 6, PDF S. 42: long-term loading lowers E),
//! and the size effect of the bending strength of solid sections
//! (B IIa2, S. 3, PDF S. 39 refers to chapter F III, which is not in the
//! copy).

use crate::consts::{G0, PI};

/// kg/cm^2 (kilogram-force per square centimetre, Winter's unit) -> MPa:
/// 1 kgf/cm^2 = 9.80665 N / 100 mm^2 = g_n / 100 MPa. Exact definition.
pub const KGF_PER_CM2_TO_MPA: f64 = G0 / 100.0;

/// Reference moisture of solid wood [%]: the strength values ("Festig-
/// keitsrechenwerte") of solid wood apply at u = 12 % (equilibrium at
/// 20 °C, 65 % relative humidity). Winter, B IIa2, S. 3 and S. 8
/// (PDF S. 39, 44).
pub const SOLID_WOOD_REFERENCE_MOISTURE_PCT: f64 = 12.0;

/// Reference moisture of plywood [%]: the values of the aircraft plywood
/// apply at u = 7 %. Winter, B IIIa, S. 14 and S. 16 (PDF S. 86, 88).
pub const PLYWOOD_REFERENCE_MOISTURE_PCT: f64 = 7.0;

/// Moisture range [%] in which the solid-wood conversion of compression
/// and bending strength holds, and in which tension needs no conversion:
/// 9 % <= u <= 15 %. Winter, B IIa2, S. 9-10 (PDF S. 45-46); B IIb, S. 6
/// (PDF S. 53); B IId, S. 5 (PDF S. 70).
pub const SOLID_WOOD_MOISTURE_RANGE_PCT: (f64, f64) = (9.0, 15.0);

/// Numerator and constant of the solid-wood moisture conversion
/// sigma_12 = sigma_u * 20 / (32 - u) (u in %). Winter, B IIa2, S. 10
/// (PDF S. 46).
const SOLID_WOOD_MOISTURE_NUMERATOR: f64 = 20.0;
const SOLID_WOOD_MOISTURE_CONSTANT: f64 = 32.0;

/// Moisture range [%] of the plywood conversion of the compression
/// strength: 6 % <= u <= 14 %. Winter, B IIIa, S. 17 (PDF S. 89).
pub const PLYWOOD_MOISTURE_RANGE_PCT: (f64, f64) = (6.0, 14.0);

/// Numerator and constant of the plywood moisture conversion
/// sigma_7 = sigma_u * 25 / (32 - u). Winter, B IIIa, S. 17 (PDF S. 89).
const PLYWOOD_MOISTURE_NUMERATOR: f64 = 25.0;
const PLYWOOD_MOISTURE_CONSTANT: f64 = 32.0;

/// Slope of the compression strength over temperature per unit dry
/// density: n = 4.76 * gamma_0 [kg/cm^2 per °C, gamma_0 in g/cm^3]
/// (after Kollmann, oven-dry wood). Winter, B I, S. 21 (PDF S. 26).
pub const COMPRESSION_TEMPERATURE_SLOPE_PER_DENSITY: f64 = 4.76;

/// Kind of load for the moisture and grain-angle rules.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WoodLoad {
    Tension,
    Compression,
    Bending,
}

impl WoodLoad {
    /// Exponent n of the grain-angle formula of solid wood: tension 2,
    /// compression 2.5, bending 2. Winter, B IIa2, S. 8 (PDF S. 44) and
    /// Bild 10 (S. 9, PDF S. 45); B IId, Bild 7 (S. 5, PDF S. 70).
    pub fn grain_angle_exponent(self) -> f64 {
        match self {
            WoodLoad::Tension => 2.0,
            WoodLoad::Compression => 2.5,
            WoodLoad::Bending => 2.0,
        }
    }
}

/// Strength of solid wood at the moisture `u_pct` from the value at 12 %
/// (`sigma_12`). Compression and bending: sigma_u = sigma_12 (32 - u) / 20
/// (inverse of Winter's sigma_12 = sigma_u 20 / (32 - u)); tension: no
/// conversion. None outside 9 % <= u <= 15 % (Winter gives no rule there).
/// Winter, B IIa2, S. 9-10 (PDF S. 45-46).
pub fn solid_wood_strength_at_moisture(sigma_12: f64, u_pct: f64, load: WoodLoad) -> Option<f64> {
    let (lo, hi) = SOLID_WOOD_MOISTURE_RANGE_PCT;
    if !(lo..=hi).contains(&u_pct) {
        return None;
    }
    Some(match load {
        WoodLoad::Tension => sigma_12,
        WoodLoad::Compression | WoodLoad::Bending => {
            sigma_12 * (SOLID_WOOD_MOISTURE_CONSTANT - u_pct) / SOLID_WOOD_MOISTURE_NUMERATOR
        }
    })
}

/// Compression strength of plywood at the moisture `u_pct` from the value
/// at 7 % (`sigma_7`): sigma_u = sigma_7 (32 - u) / 25 (inverse of
/// Winter's sigma_7 = sigma_u 25 / (32 - u)). None outside
/// 6 % <= u <= 14 %. Winter, B IIIa, S. 17 (PDF S. 89).
pub fn plywood_compression_at_moisture(sigma_7: f64, u_pct: f64) -> Option<f64> {
    let (lo, hi) = PLYWOOD_MOISTURE_RANGE_PCT;
    if !(lo..=hi).contains(&u_pct) {
        return None;
    }
    Some(sigma_7 * (PLYWOOD_MOISTURE_CONSTANT - u_pct) / PLYWOOD_MOISTURE_NUMERATOR)
}

/// Strength of solid wood at the angle `angle_deg` between load and grain
/// (Kollmann's formula as used by Winter):
/// sigma = sigma_l sigma_q / (sigma_l sin^n + sigma_q cos^n), n from
/// [`WoodLoad::grain_angle_exponent`]. Winter, B IIa2, S. 8 (PDF S. 44).
pub fn solid_wood_strength_at_grain_angle(
    sigma_parallel: f64,
    sigma_perpendicular: f64,
    angle_deg: f64,
    load: WoodLoad,
) -> f64 {
    let n = load.grain_angle_exponent();
    let gamma = angle_deg.to_radians();
    let (s, c) = (gamma.sin().abs(), gamma.cos().abs());
    sigma_parallel * sigma_perpendicular
        / (sigma_parallel * s.powf(n) + sigma_perpendicular * c.powf(n))
}

/// Value of plywood (tension strength or E modulus) at the angle
/// `angle_deg` between load and face grain from the values along, across
/// and at 45° (Winter's empirical formulas):
/// 0..30°: (v_l + v_d)/2 + (v_l - v_d)/2 cos 6 gamma; 30..60°: v_d;
/// 60..90°: (v_q + v_d)/2 + (v_q - v_d)/2 cos 6 (90° - gamma).
/// Winter, B IIIa, S. 16-17 (PDF S. 88-89, tension) and S. 20-21 (PDF
/// S. 92-93, E modulus, Bild 39). Discrepancy in the source: the printed
/// 60..90° formula has cos 6 gamma, which gives v_q at 60° and v_d at 90°,
/// contrary to Winter's own curves (Bild 31, Bild 39: v_d at 60°, v_q at
/// 90°); the curves are followed (angle measured from the cross grain).
pub fn plywood_value_at_grain_angle(along: f64, across: f64, diagonal: f64, angle_deg: f64) -> f64 {
    // fold into 0..90 deg (the sheet is orthotropic)
    let mut gamma = angle_deg.rem_euclid(180.0);
    if gamma > 90.0 {
        gamma = 180.0 - gamma;
    }
    if gamma <= 30.0 {
        let cos6 = (6.0 * gamma).to_radians().cos();
        0.5 * (along + diagonal) + 0.5 * (along - diagonal) * cos6
    } else if gamma < 60.0 {
        diagonal
    } else {
        let cos6_cross = (6.0 * (90.0 - gamma)).to_radians().cos();
        0.5 * (across + diagonal) + 0.5 * (across - diagonal) * cos6_cross
    }
}

/// Change of the compression strength with temperature:
/// sigma(t_to) = sigma(t_from) - n (t_to - t_from), n = 4.76 gamma_0
/// [kg/cm^2 per °C]; `sigma_kgf_per_cm2` in kg/cm^2, `dry_density` =
/// gamma_0 [g/cm^3], temperatures in °C. Winter (after Kollmann, measured
/// on oven-dry wood; air-dry wood loses more), B I, S. 21 (PDF S. 26).
pub fn compression_strength_at_temperature(
    sigma_kgf_per_cm2: f64,
    dry_density_g_per_cm3: f64,
    t_from_c: f64,
    t_to_c: f64,
) -> f64 {
    let n = COMPRESSION_TEMPERATURE_SLOPE_PER_DENSITY * dry_density_g_per_cm3;
    sigma_kgf_per_cm2 - n * (t_to_c - t_from_c)
}

/// Column buckling stress after Natalis (used by Winter for the elastic and
/// the plastic range): sigma_K = sigma_dB (1 + A) / (1 + A + A^2),
/// A = sigma_dB lambda^2 / (pi^2 E). Winter, B IIa2, S. 6-7 (PDF S. 42-43);
/// plywood B IIIa, S. 18 (PDF S. 90).
pub fn natalis_buckling_stress(compression_strength: f64, modulus: f64, slenderness: f64) -> f64 {
    let a = compression_strength * slenderness * slenderness / (PI * PI * modulus);
    compression_strength * (1.0 + a) / (1.0 + a + a * a)
}

/// Modulus of a cross-veneered sheet in one direction from the veneer
/// moduli along (e_0) and across (e_90) the grain and the total veneer
/// thickness with the grain along (d_along) and across (d_across) that
/// direction: E = (E_0 d_1 + E_90 d_2) / (d_1 + d_2). Winter, B IIIa,
/// S. 13 (PDF S. 85).
pub fn plywood_modulus_from_veneers(e_0: f64, e_90: f64, d_along: f64, d_across: f64) -> f64 {
    (e_0 * d_along + e_90 * d_across) / (d_along + d_across)
}

/// Shear modulus under shear at 45° to the axes (diagonal shear) of an
/// orthotropic sheet, Winter's Gl. (7) with the Poisson numbers
/// m = 1/nu: 1/G = 1/E_1 + 1/E_2 + nu_12/E_1 + nu_21/E_2 = 1/E_1 + 1/E_2
/// + 2 nu_12/E_1. Winter, B IIIa, S. 13 (PDF S. 85).
pub fn diagonal_shear_modulus(e_1: f64, e_2: f64, nu_12: f64) -> f64 {
    1.0 / (1.0 / e_1 + 1.0 / e_2 + 2.0 * nu_12 / e_1)
}

/// Major Poisson ratio nu_12 of a sheet from E_1, E_2 and the diagonal
/// shear modulus G_d (Winter's Gl. (7) solved for nu_12). Used for the
/// plywood ply materials: Winter gives E along/across and G_d but no
/// Poisson ratio. Winter, B IIIa, S. 13 (PDF S. 85).
pub fn poisson_from_diagonal_shear(e_1: f64, e_2: f64, g_d: f64) -> f64 {
    0.5 * e_1 * (1.0 / g_d - 1.0 / e_1 - 1.0 / e_2)
}

/// Compliance numbers of spruce ("Fichte (Spruce)") measured by
/// H. Carrington, as listed by Winter [10^-6 cm^2/kg]: alpha_11 (tangential),
/// alpha_22 (longitudinal), alpha_33 (radial), alpha_12, alpha_23,
/// alpha_13, alpha_44, alpha_55, alpha_66 (shear about the tangential,
/// longitudinal, radial axis). Winter, B IIa2, Zahlentafel 2, S. 3
/// (PDF S. 39). Winter: similar ratios apply to all grown woods.
pub const CARRINGTON_SPRUCE_COMPLIANCE: [f64; 9] = [
    155.0, 5.87, 121.0, -3.33, -2.16, -51.7, 157.0, 2790.0, 115.0,
];

/// Ratios of spruce after Carrington used where Winter's tables leave a
/// value open (derived, marked in the library): (E_T/E_L, G_LT/E_L,
/// nu_LT) = (alpha_22/alpha_11, alpha_22/alpha_66, -alpha_12/alpha_22).
pub fn carrington_spruce_ratios() -> (f64, f64, f64) {
    let a = CARRINGTON_SPRUCE_COMPLIANCE;
    (a[1] / a[0], a[1] / a[8], -a[3] / a[1])
}

/// One value key of the wood catalogue: key, unit of the transcribed value
/// (Winter's unit), German label.
pub type WoodValueKey = (&'static str, &'static str, &'static str);

/// Unit of the transcribed stresses and moduli.
const KGF: &str = "kg/cm²";
/// Unit of the densities.
const DENSITY: &str = "g/cm³";

/// Keys of the transcribed values of a wood catalogue entry (`values` of
/// [`crate::project::library::WoodData`]), in display order. Solid wood:
/// "längs/quer" = along/across the grain; plywood: along/across the face
/// grain, "diagonal" = at 45°.
pub const WOOD_VALUE_KEYS: &[WoodValueKey] = &[
    (
        "density",
        DENSITY,
        "Wichte, Rechenwert für Gewichtsrechnungen",
    ),
    (
        "density_quality_comparison",
        DENSITY,
        "Wichte für Gütevergleich",
    ),
    ("density_acceptance", DENSITY, "Wichte für Abnahmeprüfung"),
    ("density_max", DENSITY, "Wichte, zulässiger Höchstwert"),
    ("tension_parallel", KGF, "Zugfestigkeit längs"),
    ("tension_perpendicular", KGF, "Zugfestigkeit quer"),
    ("tension_diagonal", KGF, "Zugfestigkeit diagonal (45°)"),
    ("compression_parallel", KGF, "Druckfestigkeit längs"),
    ("compression_perpendicular", KGF, "Druckfestigkeit quer"),
    (
        "compression_perpendicular_radial",
        KGF,
        "Druckfestigkeit quer (radial)",
    ),
    (
        "compression_perpendicular_tangential",
        KGF,
        "Druckfestigkeit quer (tangential)",
    ),
    (
        "compression_diagonal",
        KGF,
        "Druckfestigkeit diagonal (45°)",
    ),
    ("bending", KGF, "Biegefestigkeit (längs)"),
    ("torsion", KGF, "Verdrehfestigkeit"),
    (
        "shear_radial",
        KGF,
        "Abscherfestigkeit, Scherfläche Radialschnitt",
    ),
    (
        "shear_tangential",
        KGF,
        "Abscherfestigkeit, Scherfläche Tangentialschnitt",
    ),
    (
        "shear_end_grain",
        KGF,
        "Abscherfestigkeit, Scherfläche Hirnschnitt",
    ),
    (
        "shear_parallel",
        KGF,
        "Schubfestigkeit parallel (Plattenebene)",
    ),
    (
        "shear_diagonal",
        KGF,
        "Schubfestigkeit diagonal (Plattenebene)",
    ),
    ("shear_glue_line", KGF, "Leimfestigkeit der Leimschicht"),
    (
        "shear_parallel_to_layers",
        KGF,
        "Abscherfestigkeit, Scherfläche parallel Schicht",
    ),
    (
        "shear_across_layers",
        KGF,
        "Abscherfestigkeit, Scherfläche senkrecht Schicht",
    ),
    ("bearing_parallel", KGF, "Lochleibungsfestigkeit längs"),
    ("bearing_perpendicular", KGF, "Lochleibungsfestigkeit quer"),
    (
        "bearing_bolt_normal_to_sheet",
        KGF,
        "Lochleibungsfestigkeit, Bolzenachse senkrecht Schicht",
    ),
    (
        "bearing_bolt_in_sheet_plane",
        KGF,
        "Lochleibungsfestigkeit, Bolzenachse parallel Schicht",
    ),
    ("e_tension_parallel", KGF, "E-Modul Zug längs"),
    ("e_tension_perpendicular", KGF, "E-Modul Zug quer"),
    ("e_tension_diagonal", KGF, "E-Modul Zug diagonal"),
    ("e_compression_parallel", KGF, "E-Modul Druck längs"),
    ("e_compression_perpendicular", KGF, "E-Modul Druck quer"),
    ("e_compression_diagonal", KGF, "E-Modul Druck diagonal"),
    ("e_bending", KGF, "E-Modul Biegung längs"),
    ("e_modulus", KGF, "E-Modul (Belastungsart nicht angegeben)"),
    ("g_torsion", KGF, "Drillungsmodul"),
    ("g_parallel", KGF, "Schubmodul parallel"),
    ("g_diagonal", KGF, "Schubmodul diagonal"),
    ("fatigue_bending", KGF, "Biegewechselfestigkeit"),
];

/// The key entry of `key`, or None.
pub fn value_key(key: &str) -> Option<&'static WoodValueKey> {
    WOOD_VALUE_KEYS.iter().find(|(k, _, _)| *k == key)
}

/// Is the key a stress or modulus in kg/cm^2 (converted to MPa for the
/// ply materials), as opposed to a density?
pub fn is_stress_key(key: &str) -> bool {
    value_key(key).is_some_and(|(_, unit, _)| *unit == KGF)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tolerance::{FLOAT_EXACT, ROUNDING_NOISE};

    #[test]
    fn unit_conversion() {
        assert!((KGF_PER_CM2_TO_MPA - 0.0980665).abs() < FLOAT_EXACT);
        // 100 000 kg/cm^2 = 9806.65 MPa
        assert!((100_000.0 * KGF_PER_CM2_TO_MPA - 9806.65).abs() < ROUNDING_NOISE);
    }

    #[test]
    fn moisture_rules() {
        // reference moisture: unchanged
        let s = solid_wood_strength_at_moisture(400.0, 12.0, WoodLoad::Compression).unwrap();
        assert!((s - 400.0).abs() < FLOAT_EXACT);
        // u = 15 %: 400 * 17/20 = 340
        let s = solid_wood_strength_at_moisture(400.0, 15.0, WoodLoad::Bending).unwrap();
        assert!((s - 340.0).abs() < ROUNDING_NOISE);
        // tension: no conversion in 9..15 %
        let s = solid_wood_strength_at_moisture(700.0, 9.0, WoodLoad::Tension).unwrap();
        assert!((s - 700.0).abs() < FLOAT_EXACT);
        assert!(solid_wood_strength_at_moisture(400.0, 18.0, WoodLoad::Compression).is_none());
        // plywood: 7 % unchanged; Winter's example Bild 32 (650 at 7 %)
        assert!((plywood_compression_at_moisture(480.0, 7.0).unwrap() - 480.0).abs() < FLOAT_EXACT);
        let s = plywood_compression_at_moisture(480.0, 12.0).unwrap();
        assert!((s - 480.0 * 20.0 / 25.0).abs() < ROUNDING_NOISE);
        assert!(plywood_compression_at_moisture(480.0, 5.0).is_none());
    }

    #[test]
    fn grain_angle_rules() {
        // Kiefer 4001 tension (Bild 10): 0 deg -> 700, 90 deg -> 30
        let t = |a| solid_wood_strength_at_grain_angle(700.0, 30.0, a, WoodLoad::Tension);
        assert!((t(0.0) - 700.0).abs() < ROUNDING_NOISE);
        assert!((t(90.0) - 30.0).abs() < ROUNDING_NOISE);
        // 45 deg, n = 2: 2 sl sq / (sl + sq)
        assert!((t(45.0) - 2.0 * 700.0 * 30.0 / 730.0).abs() < ROUNDING_NOISE);
        // plywood E (Bild 39): 100000 / 70000 / 30000
        let e = |a| plywood_value_at_grain_angle(100_000.0, 70_000.0, 30_000.0, a);
        assert!((e(0.0) / 100_000.0 - 1.0).abs() < FLOAT_EXACT);
        assert!((e(90.0) / 70_000.0 - 1.0).abs() < FLOAT_EXACT);
        assert!((e(45.0) / 30_000.0 - 1.0).abs() < FLOAT_EXACT);
        // continuous at 30 and 60 deg (cos 180 deg = -1)
        assert!((e(30.0) / 30_000.0 - 1.0).abs() < FLOAT_EXACT);
        assert!((e(60.0) / 30_000.0 - 1.0).abs() < FLOAT_EXACT);
        assert!(
            (e(-30.0) - e(30.0)).abs() < ROUNDING_NOISE
                && (e(120.0) - e(60.0)).abs() < ROUNDING_NOISE
        );
    }

    #[test]
    fn temperature_buckling_and_plywood_formulas() {
        // gamma_0 = 0.5: n = 2.38 kg/cm^2 per deg; +20 deg -> -47.6
        let s = compression_strength_at_temperature(400.0, 0.5, 0.0, 20.0);
        assert!((s - (400.0 - 47.6)).abs() < ROUNDING_NOISE);
        // Natalis: lambda = 0 -> sigma_dB; long columns -> Euler
        assert!((natalis_buckling_stress(400.0, 100_000.0, 0.0) - 400.0).abs() < FLOAT_EXACT);
        let euler = PI * PI * 100_000.0 / (150.0 * 150.0);
        let natalis = natalis_buckling_stress(400.0, 100_000.0, 150.0);
        assert!(natalis < euler && natalis > 0.85 * euler);
        // veneer rule: 3 equal veneers 1:1:1 -> along 2/3 E0 + 1/3 E90
        let e = plywood_modulus_from_veneers(150_000.0, 6_000.0, 2.0, 1.0);
        assert!((e - 102_000.0).abs() < ROUNDING_NOISE);
        // nu from G_d inverts Gl. (7)
        let nu = poisson_from_diagonal_shear(100_000.0, 70_000.0, 35_000.0);
        assert!(
            (nu - 0.5 * 100_000.0 * (1.0 / 35_000.0 - 1e-5 - 1.0 / 70_000.0)).abs() < FLOAT_EXACT
        );
        let g = diagonal_shear_modulus(100_000.0, 70_000.0, nu);
        assert!((g / 35_000.0 - 1.0).abs() < FLOAT_EXACT);
        let (et, glt, nult) = carrington_spruce_ratios();
        assert!((et - 5.87 / 155.0).abs() < FLOAT_EXACT);
        assert!((glt - 5.87 / 115.0).abs() < FLOAT_EXACT);
        assert!((nult - 3.33 / 5.87).abs() < FLOAT_EXACT);
    }

    #[test]
    fn keys_are_unique_and_known() {
        let mut keys: Vec<&str> = WOOD_VALUE_KEYS.iter().map(|k| k.0).collect();
        keys.sort_unstable();
        let n = keys.len();
        keys.dedup();
        assert_eq!(keys.len(), n);
        assert!(is_stress_key("tension_parallel") && !is_stress_key("density"));
        assert!(value_key("unknown").is_none());
    }
}
