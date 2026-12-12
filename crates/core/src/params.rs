//! Model and numerical parameters of a run ([`Params`]), with `Default` =
//! values of the original program (clean decimal values, see
//! `docs/PARAMETERS.md`) -- except the air density: the default is ISA sea
//! level (1.225 kg/m^3); the density of the original is provided by
//! `tests/fixtures/original_params.toml`.
//!
//! Optionally read from a TOML file (`mulabit --config file.toml`); missing
//! keys keep their default. The TOML keys are the serde names given with
//! `#[serde(rename = ...)]` (documented in `docs/PARAMETERS.md`).

use crate::consts::{isa_density, G0};
use serde::{Deserialize, Serialize};

/// Number of manoeuvre load factors per LFS table [-]: load-case codes
/// c = 1..12 of the LFS/LAKO collective (codes 13..20 are the gusts). Table
/// layout of the original (12 values per table T / T2, manual Wilser
/// p. 12-14); a LAKO card with more values overflows into the next table
/// (see `aero::lfs::LoadFactorTables`). Not a tuning value.
pub const LFS_LOAD_FACTOR_COUNT: usize = 12;

/// Air density of the original program [kg/m^3]: 0.127 kp s^2/m^4 * g
/// (the technical-unit density 0.127 kp s^2/m^4 converted with g =
/// 9.80665; the original stores the single-precision 1.2454445362091064).
/// It corresponds to ISA sea level at about 10.5 degC. Used by the
/// regression configuration `tests/fixtures/original_params.toml`
/// (`[model] rho_override`) and by tests that compare with reference
/// listings or prototypes; NOT the default (that is ISA, see
/// [`ModelParams::altitude_m`]).
pub const ORIGINAL_AIR_DENSITY_KG_PER_M3: f64 = 1.24544455;

/// Physical model parameters (TOML `[model]`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ModelParams {
    /// Flight altitude for the ISA air density [m]. Default 0 = ISA sea
    /// level, 1.225 kg/m^3 (ISO 2533; chosen by the port, the original has
    /// no altitude but the fixed density [`ORIGINAL_AIR_DENSITY_KG_PER_M3`]).
    /// Effect: the density enters q at a given V (q ~ rho), hence CA at
    /// given n and V (CA ~ 1/rho), V_S, V_F (~ 1/sqrt(rho)) and the gust
    /// mass ratio; docs/PARAMETERS.md section 5 lists the measured effect
    /// of 1.225 vs. 1.24544455 (-1.64 % density: MD up to 10 % of the
    /// column maximum in aileron cases). Ignored when `rho_override` is set.
    pub altitude_m: f64,
    /// Fixed air density [kg/m^3] instead of ISA. Default None (ISA from
    /// `altitude_m`). The original computes with 1.24544455
    /// ([`ORIGINAL_AIR_DENSITY_KG_PER_M3`]); set it to reproduce reference
    /// listings (regression file `original_params.toml`). Effect as for
    /// `altitude_m`.
    #[serde(rename = "rho_override")]
    pub air_density_override_kg_per_m3: Option<f64>,
    /// Gravitational acceleration g [m/s^2]: masses -> weights (aircraft,
    /// ballast, mass relief), kp -> N, and the gust mass ratio mu. Default
    /// = standard gravity [`G0`] = 9.80665 (exact definition; the original
    /// stores it in single precision and uses 9.81 in the gust formula,
    /// effect -0.034 % on mu). Effect: weights and all loads scale
    /// linearly with g at given n; only change it for a different unit
    /// convention, not as a tuning value.
    #[serde(rename = "g")]
    pub gravity_m_per_s2: f64,
    /// Chordwise position of the profile neutral point xi_NP [-] (fraction
    /// of the local chord from the leading edge). Default 0.26 = value of
    /// the original (default when the MLTH card has no word 2; see
    /// docs/PARAMETERS.md). Word 2 of an MLTH card overrides it. Effect:
    /// lever of the lift in the torsion term A = (xi - xi_NP)(E - E_b) ...
    /// and of the ballast moment, hence MD, the MB correction coupled to
    /// it and the neutral point x_NP of the neutral-point case (tail
    /// correction N1, LSTB neutral points). Thin-aerofoil theory gives
    /// 0.25.
    #[serde(rename = "xi_np")]
    pub neutral_point_chord_fraction: f64,
    /// Profile pitching-moment coefficient cm [-] used instead of UMR
    /// set 3 in the neutral-point load case (ballast marker < 0). Default
    /// -0.10 = value of the original (constant of the original program, see
    /// docs/PARAMETERS.md). Effect: only the MD column (and MB correction)
    /// of the neutral-point case; x_NP itself is computed from Q and does
    /// not depend on it.
    #[serde(rename = "cm_np")]
    pub neutral_point_case_cm: f64,
    /// Rigid connector (laminate 21) of the cross-section part.
    pub connector: ConnectorParams,
}

impl Default for ModelParams {
    fn default() -> Self {
        ModelParams {
            altitude_m: 0.0,
            air_density_override_kg_per_m3: None,
            gravity_m_per_s2: G0,
            neutral_point_chord_fraction: 0.26,
            neutral_point_case_cm: -0.10,
            connector: ConnectorParams::default(),
        }
    }
}

impl ModelParams {
    /// Effective air density [kg/m^3].
    pub fn air_density_kg_per_m3(&self) -> f64 {
        self.air_density_override_kg_per_m3
            .unwrap_or_else(|| isa_density(self.altitude_m))
    }
}

/// Laminate 21 of the cross-section part: rigid connector at thickness
/// jumps and web attachments (set up at program start). It carries no
/// bending (small E), is shear stiff (large G) and massless. All defaults
/// are the values the original sets at program start (constants of the original program,
/// docs/PARAMETERS.md "Rigid connector"). They are modelling values, not
/// material data: E must stay orders of magnitude below the real laminates
/// (~1e6..1e7 N/cm^2) and G orders of magnitude above them, otherwise the
/// connector starts to carry bending (too large E) or becomes
/// shear-flexible (too small G) and the section properties change.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ConnectorParams {
    /// Thickness D of the connector [mm]. Default 1.0 (original). Enters
    /// the connector's EA/GA with the moduli below.
    #[serde(rename = "d_mm")]
    pub thickness_mm: f64,
    /// Depth of the reference line DN = DS [mm]. Default 0.5 (original:
    /// mid-thickness of the 1 mm connector).
    #[serde(rename = "ds_mm")]
    pub reference_depth_mm: f64,
    /// Shear modulus G [N/cm^2]. Default 1e8 (original): orders of
    /// magnitude above a real laminate, i.e. practically rigid in shear. Too small -> the
    /// connector adds shear flexibility to the Bredt cell (twist rate,
    /// shear flow distribution change).
    #[serde(rename = "g")]
    pub shear_modulus_n_per_cm2: f64,
    /// Membrane Young's modulus E [N/cm^2]. Default 1000 (original):
    /// orders of magnitude below a real laminate, i.e. no bending
    /// contribution. Too large ->
    /// the connector carries normal stress and shifts the neutral axis.
    #[serde(rename = "e")]
    pub membrane_modulus_n_per_cm2: f64,
    /// Allowable normal stress [N/cm^2]. Default 1000 (original): equal to
    /// E, so the ratio allowable/modulus of the connector is 1 and it never
    /// becomes the critical shell in the homogenisation.
    #[serde(rename = "sigma_adm")]
    pub sigma_allowable_n_per_cm2: f64,
    /// Allowable shear stress [N/cm^2]. Default 1e8 (original): equal to G,
    /// so the connector's shear utilisation stays negligible.
    #[serde(rename = "tau_adm")]
    pub tau_allowable_n_per_cm2: f64,
}

impl Default for ConnectorParams {
    fn default() -> Self {
        ConnectorParams {
            thickness_mm: 1.0,
            reference_depth_mm: 0.5,
            shear_modulus_n_per_cm2: 1.0e8,
            membrane_modulus_n_per_cm2: 1000.0,
            sigma_allowable_n_per_cm2: 1000.0,
            tau_allowable_n_per_cm2: 1.0e8,
        }
    }
}

/// Numerical parameters (discretisation, tolerances; TOML `[num]`).
///
/// Defaults: the values of the original (constants of the original program, listed with
/// their origin in docs/PARAMETERS.md section 3), except `station_eps`.
/// "Sweep" below = audit experiment 2026-12-12 that set each value to 0
/// and to a larger value and reran all regression decks.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct NumParams {
    /// Maximum step width h0 of the strip integration of Q/MB/MD [m].
    /// Default 0.02 (original). Steps are additionally cut at every knot of
    /// the centre-of-gravity line and every output station. Effect: the
    /// trapezoidal sums carry an O(h^2) discretisation error, so the
    /// listing comparison with the original needs exactly its step;
    /// smaller -> slightly different (more accurate) loads and longer run
    /// time, larger -> coarser loads near the tip and at knots. Not part of
    /// the sweep.
    #[serde(rename = "strip_step")]
    pub strip_step_m: f64,
    /// Lower bound for the first y of the centre-of-gravity /
    /// shear-centre line [m]: the LADA loader moves a first node at or
    /// below y_min to y_min (as the original's loader). Default
    /// 1e-6 (original). Sweep: 0 -> a station value differs from the reference value
    /// of the original by 1e-9 (the original's constant matters); 1e-4 -> the
    /// listing comparisons fail (the root segment of the axis shifts).
    #[serde(rename = "smp_y_min")]
    pub shear_center_y_min_m: f64,
    /// Tolerance of the Multhopp alpha-jump correction (SPRUK) [-]: for
    /// |sin theta_n - sin theta*| < eps the singular logarithms are
    /// replaced by their limit (jump exactly on a Multhopp station).
    /// Default 1e-6 (original). Sweep: 0 and 1e-4 -> no effect on any deck
    /// (no deck has a jump that close to a station); 0 would let a jump
    /// exactly on a station produce ln(0) = -inf.
    #[serde(rename = "spruk_eps")]
    pub alpha_jump_eps: f64,
    /// Tolerance when generating the LADA stations y += dy [m]: a generated
    /// station closer than eps below the next given station is dropped.
    /// Default 1e-9, chosen by the port against the floating-point drift of
    /// the repeated addition (the original instead skips a station within
    /// 1e-5 m above the previous one). Sweep: 0 -> a section
    /// regression deck gets one station more (a drift duplicate); 1e-6 -> no
    /// change. Too large would drop real stations closer than eps.
    #[serde(rename = "station_eps")]
    pub station_eps_m: f64,
    /// Cross section: a contour piece shorter than eps [cm] (|dx|+|dy|) is
    /// not integrated (avoids 0/0 in its direction). Default 1e-8
    /// (original). Sweep: 0 and 1e-6 -> no effect.
    #[serde(rename = "sec_degenerate_eps")]
    pub section_degenerate_piece_eps_cm: f64,
    /// Cross section: minimum jump of the reference line [cm] for which a
    /// connector (laminate 21) is inserted between two shells. Default 1e-4
    /// (original). Sweep: 0 and 1e-2 -> the section topology changes
    /// (connectors appear / disappear, extra listing lines): it must stay
    /// above rounding noise of the reference depths and below real
    /// thickness steps.
    #[serde(rename = "sec_jump_eps")]
    pub section_connector_jump_eps_cm: f64,
    /// PROF: the profile counts as closed when |x-x1|+|y-y1| < eps
    /// [% chord]. Default 1e-5 (original). Sweep: 0 -> the profiles are no
    /// longer recognised as closed and the decks fail; too large would
    /// close a profile at a point that merely comes near the start point.
    #[serde(rename = "sec_prof_close_eps")]
    pub profile_close_eps_percent: f64,
    /// PROF format 2, normal angles: the iteration stops when the largest
    /// correction of the local slopes w is <= tol [-] (at most 16 passes). Default 1e-6
    /// (original). Sweep: 1e-12 -> a ~0.009 value in the HLW listing flips
    /// its sign (the original stopped at 1e-6, so the listing depends on
    /// it); larger -> less converged normal angles.
    #[serde(rename = "sec_prof_angle_tol")]
    pub profile_angle_tolerance: f64,
    /// PROF format 2: the denominator of the normal-angle iteration uses
    /// the slope terms only from w_i^2 + w_r^2 >= switch [-], otherwise the
    /// arc length. Default 0.09 (original). Not part of the sweep; it
    /// selects the formula near flat contour parts, a change alters the
    /// converged angles there.
    #[serde(rename = "sec_prof_angle_switch")]
    pub profile_angle_switch: f64,
    /// Stress formula: the curvature is evaluated via cos(neutral-axis
    /// angle) if |cos| > upper [-] ... Default 0.7 (original). Both
    /// branches are mathematically equal; the switch only avoids dividing
    /// by a small cos/sin. Sweep: 0 and 0.999 -> no effect. Must be smaller
    /// than `sec_cos_lo` ([`NumParams::validate`]).
    #[serde(rename = "sec_cos_hi")]
    pub stress_cos_upper: f64,
    /// ... and via sin if |cos| < lower [-] (the sin branch wins in the
    /// overlap). Default 0.71 (original).
    #[serde(rename = "sec_cos_lo")]
    pub stress_cos_lower: f64,
    /// Start value of the minimum search allowable stress / modulus per
    /// shell [-] in the homogenisation; acts as upper bound of the ratio.
    /// Default 100 (original). Not part of the sweep: real ratios are
    /// ~1e-2, so it has no effect unless it is set below them, which would
    /// cap the ratio and pick a wrong critical layer.
    #[serde(rename = "sec_ratio_start")]
    pub allowable_ratio_start: f64,
    /// Extreme fibres of the summary: parabolic refinement only if the
    /// normal angle jumps by at least tol [rad] towards both neighbouring
    /// points. Default 1e-6 (original). Sweep: 0 and 1e-4 -> no effect.
    #[serde(rename = "sec_fibre_kink_tol")]
    pub fibre_kink_tolerance_rad: f64,
}

impl NumParams {
    /// Check the parameters: the cos and sin branches of the stress formula
    /// must overlap (`sec_cos_hi < sec_cos_lo`), otherwise neutral-axis
    /// angles between them would get no curvature at all (silently 0).
    pub fn validate(&self) -> Result<(), String> {
        if self.stress_cos_upper < self.stress_cos_lower {
            Ok(())
        } else {
            Err(format!(
                "[num] sec_cos_hi = {} must be smaller than sec_cos_lo = {} (overlapping branches)",
                self.stress_cos_upper, self.stress_cos_lower
            ))
        }
    }
}

impl Default for NumParams {
    fn default() -> Self {
        NumParams {
            strip_step_m: 0.02,
            shear_center_y_min_m: 1e-6,
            alpha_jump_eps: 1e-6,
            station_eps_m: 1e-9,
            section_degenerate_piece_eps_cm: 1e-8,
            section_connector_jump_eps_cm: 1e-4,
            profile_close_eps_percent: 1e-5,
            profile_angle_tolerance: 1e-6,
            profile_angle_switch: 0.09,
            stress_cos_upper: 0.7,
            stress_cos_lower: 0.71,
            allowable_ratio_start: 100.0,
            fibre_kink_tolerance_rad: 1e-6,
        }
    }
}

/// All parameters of a run.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Params {
    pub model: ModelParams,
    pub num: NumParams,
    /// Airworthiness regulation of the LFS envelope
    /// (`[regulation] profile = ...`)
    pub regulation: crate::aero::regulation::RegulationConfig,
    /// Strength evaluation: safety factor j and reported margin
    /// (`[strength] j = 1.5`, `margin = "rf" | "mos"`)
    pub strength: crate::strength::StrengthParams,
}

impl Params {
    /// From TOML text (missing keys = default).
    pub fn from_toml(text: &str) -> Result<Params, String> {
        let params: Params = toml::from_str(text).map_err(|e| e.to_string())?;
        params.strength.validate()?;
        params.num.validate()?;
        Ok(params)
    }

    /// From a TOML file.
    pub fn from_file(path: &std::path::Path) -> Result<Params, String> {
        let text = std::fs::read_to_string(path)
            .map_err(|e| format!("Konfiguration {}: {e}", path.display()))?;
        Self::from_toml(&text).map_err(|e| format!("Konfiguration {}: {e}", path.display()))
    }

    /// As TOML text (e.g. for display or as a template).
    pub fn to_toml(&self) -> String {
        toml::to_string_pretty(self).unwrap_or_default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Tolerance of the default density against ISO 2533 sea level
    /// 1.2250 kg/m^3 [kg/m^3]: half a unit of the tabulated last digit.
    const ISA_SEA_LEVEL_TOL: f64 = 5e-5;

    #[test]
    fn toml_roundtrip_and_partial() {
        let defaults = Params::default();
        assert_eq!(Params::from_toml(&defaults.to_toml()).unwrap(), defaults);
        let original = Params::from_toml(&format!(
            "[model]\nrho_override = {ORIGINAL_AIR_DENSITY_KG_PER_M3}\n"
        ))
        .unwrap();
        assert_eq!(
            original.model.air_density_kg_per_m3(),
            ORIGINAL_AIR_DENSITY_KG_PER_M3
        );
        assert_eq!(original.num, NumParams::default());
        assert!(Params::from_toml("[model]\nrhoo = 1\n").is_err());
        // ISA sea level 1.2250 kg/m^3 to half a unit of the 4th decimal
        assert!((defaults.model.air_density_kg_per_m3() - 1.225).abs() < ISA_SEA_LEVEL_TOL);
        let strength = Params::from_toml("[strength]\nj = 2.0\nmargin = \"mos\"\n").unwrap();
        assert_eq!(strength.strength.safety_factor, 2.0);
        assert_eq!(strength.strength.margin, crate::strength::MarginKind::Mos);
        assert!(Params::from_toml("[strength]\nj = 0\n").is_err());
        assert!(Params::from_toml("[strength]\nmargin = \"both\"\n").is_err());
        assert!(Params::from_toml("[num]\nsec_cos_hi = 0.8\nsec_cos_lo = 0.71\n").is_err());
    }

    /// The serialized TOML keeps the documented keys (config compatibility).
    #[test]
    fn toml_keys_unchanged() {
        let text = Params::default().to_toml();
        for key in [
            "altitude_m",
            "g =",
            "xi_np",
            "cm_np",
            "d_mm",
            "ds_mm",
            "e =",
            "sigma_adm",
            "tau_adm",
            "strip_step",
            "smp_y_min",
            "spruk_eps",
            "station_eps",
            "sec_degenerate_eps",
            "sec_jump_eps",
            "sec_prof_close_eps",
            "sec_prof_angle_tol",
            "sec_prof_angle_switch",
            "sec_cos_hi",
            "sec_cos_lo",
            "sec_ratio_start",
            "sec_fibre_kink_tol",
            "j =",
            "margin",
        ] {
            assert!(text.contains(key), "{key} missing in\n{text}");
        }
    }
}
