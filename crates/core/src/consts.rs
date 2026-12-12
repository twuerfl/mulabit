//! Mathematical and physical constants (exact definition values).
//!
//! The original MULABIT program (single precision) stores many of these values
//! as single-precision literals widened to double precision (e.g.
//! g = 9.806650161743164, pi = 3.1415927410125732). Here the clean values
//! are used; the deviation and its effect on the output are documented in
//! `docs/PARAMETERS.md`. Quantities the user may change (air density, step
//! widths) are NOT here but in [`crate::params`]; the load assumptions of
//! the LFS envelope are in [`crate::aero::regulation`].

/// Circle constant pi [-], exact double precision. Exact definition, not a
/// tuning value.
pub const PI: f64 = std::f64::consts::PI;

/// Degrees -> radians (pi/180) [rad/deg]. Exact definition (the original
/// stores the single-precision value 0.01745329238474369).
pub const DEG_TO_RAD: f64 = PI / 180.0;

/// Radians -> degrees (180/pi) [deg/rad]. Exact definition (the original
/// stores the single-precision value 57.29578).
pub const RAD_TO_DEG: f64 = 180.0 / PI;

/// Standard gravity g_n [m/s^2] (CGPM 1901, ISO 80000-3); also the
/// conversion factor kp -> N and kgf/cm^2 -> N/cm^2. Exact definition; it
/// is the default of the configurable `ModelParams::gravity_m_per_s2`.
pub const G0: f64 = 9.80665;

/// Speed conversion [(km/h)/(m/s)]: 1 m/s = 3.6 km/h. Exact definition,
/// not a tuning value. All card speeds of the original are in km/h.
pub const KMH_PER_MS: f64 = 3.6;

/// Dynamic-pressure divisor for V in km/h: q = rho V^2 / K_Q with
/// K_Q = 2 * 3.6^2 = 25.92 [(km/h)^2 / (m/s)^2] (the 1/2 of q = rho v^2/2
/// and the km/h conversion combined, as in the original). Exact definition.
pub const K_Q: f64 = 2.0 * KMH_PER_MS * KMH_PER_MS;

/// ISA (ISO 2533) sea level: temperature T0 [K]. Exact definition of the
/// standard atmosphere, not a tuning value.
pub const ISA_T0: f64 = 288.15;
/// ISA sea level: pressure p0 [Pa] (ISO 2533). Exact definition.
pub const ISA_P0: f64 = 101_325.0;
/// Specific gas constant of dry air R [J/(kg K)] (ISO 2533). Exact
/// definition of the standard atmosphere.
pub const ISA_R: f64 = 287.052_87;
/// Temperature lapse rate of the troposphere L [K/m] (ISO 2533, 0..11 km).
/// Exact definition.
pub const ISA_LAPSE: f64 = 0.0065;
/// Upper limit of the ISA troposphere [m] (ISO 2533): above it the
/// temperature is constant and the formula of [`isa_density`] no longer
/// holds, so the altitude is clamped here.
pub const ISA_TROPOPAUSE: f64 = 11_000.0;
/// Lower altitude limit of [`isa_density`] [m]. Chosen by the port: the
/// troposphere formula is valid below sea level too (ISO 2533 tabulates
/// down to -2 km); -1 km covers every real airfield and catches input
/// errors (e.g. a sign slip) without producing absurd densities.
pub const ISA_MIN_ALTITUDE_M: f64 = -1_000.0;

/// Number of Multhopp support points of the lifting line M = 31,
/// theta_n = n pi/(M+1) = n pi/32 [-]. Structural constant of the method as
/// in the original (the listing prints the 16 stations of the half wing);
/// array sizes `[f64; 31]`, `[f64; 16]` of the aero part depend on it, so
/// it is not a tuning value.
pub const MULTHOPP_M: usize = 31;

/// Divisor M + 1 = 32 of the Multhopp angles theta_n = n pi/32 [-] (as a
/// float, for theta formulas and the Fourier coefficient of CADIST).
/// Derived from [`MULTHOPP_M`].
pub const MULTHOPP_THETA_DIVISOR: f64 = (MULTHOPP_M + 1) as f64;

/// Millimetres per centimetre [mm/cm]: laminate thicknesses D/DS/DN [mm]
/// -> wall thickness H [cm] (cross-section part). Exact definition.
pub const MM_PER_CM: f64 = 10.0;

/// One microstrain [-/(1e-6)]: no-growth strains of the materials are entered
/// and reported in 1e-6 (µm/m). Exact definition.
pub const MICROSTRAIN: f64 = 1e-6;

/// Centimetres per metre [cm/m]: moments N m -> N cm in the stress
/// printout. Exact definition.
pub const CM_PER_M: f64 = 100.0;

/// Mass per length g/cm -> kg/m [(kg/m)/(g/cm)] (1 g/cm = 0.1 kg/m). Exact
/// definition.
pub const KG_PER_M_PER_G_PER_CM: f64 = 0.1;

/// Fraction -> percent [%/1] (e.g. centre of gravity and neutral point in
/// % of the reference chord). Exact definition.
pub const PERCENT_PER_UNIT: f64 = 100.0;

/// 1 ft [m]: international foot; exact definition, not a tuning value.
/// Converts the ft/s gust velocities of 14 CFR 23.333(c).
pub const M_PER_FT: f64 = 0.3048;
/// 1 kt [m/s] (1852 m per hour): exact definition, not a tuning value.
/// Needed because the CS 23.423(b) pitch acceleration formula takes V in
/// knots.
pub const M_PER_S_PER_KT: f64 = 1852.0 / 3600.0;
/// 1 lb [kg]: international avoirdupois pound; exact definition, not a
/// tuning value. Needed because the CS 23.337(a)(1) formula takes W in lb.
pub const KG_PER_LB: f64 = 0.453_592_37;
/// Watt per kilowatt [W/kW]: exact SI prefix (engine power is entered in
/// kW, the torque is computed in N m).
pub const W_PER_KW: f64 = 1000.0;
/// Seconds per minute [s/min]: exact definition (propeller speed is
/// entered in 1/min).
pub const S_PER_MIN: f64 = 60.0;
/// Square millimetres per square centimetre [mm^2/cm^2]: exact
/// definition. Converts stresses and moduli N/cm^2 -> N/mm^2 = MPa (and
/// kgf/cm^2 -> N/mm^2 together with [`G0`]).
pub const MM2_PER_CM2: f64 = 100.0;
/// kN m^2 per N cm^2 [-]: 1e-3 kN/N * 1e-4 m^2/cm^2, exact definition
/// (torsional stiffness GJ display).
pub const KN_M2_PER_N_CM2: f64 = 1e-7;
/// Milliseconds per second [ms/s]: exact definition (run-time display).
pub const MS_PER_S: f64 = 1e3;
/// 1 in [m]: international inch, exact definition (reference values of
/// imperial drawings in the tests).
pub const M_PER_IN: f64 = 0.0254;

/// Air density of the ISA troposphere [kg/m^3] at altitude h [m]:
/// T = T0 - L h, p = p0 (T/T0)^(g0/(R L)), rho = p/(R T).
/// h = 0 -> 1.2250 kg/m^3. The altitude is clamped to -1..11 km.
pub fn isa_density(altitude_m: f64) -> f64 {
    let h = altitude_m.clamp(ISA_MIN_ALTITUDE_M, ISA_TROPOPAUSE);
    let t = ISA_T0 - ISA_LAPSE * h;
    let p = ISA_P0 * (t / ISA_T0).powf(G0 / (ISA_R * ISA_LAPSE));
    p / (ISA_R * t)
}

/// Ratio of the specific heats of air [-] (ISA; speed of sound).
pub const AIR_HEAT_CAPACITY_RATIO: f64 = 1.4;

/// Speed of sound of the ISA troposphere [m/s] at altitude h [m],
/// sqrt(kappa R T); h = 0 -> 340.294 m/s. The altitude is clamped as in
/// [`isa_density`].
pub fn isa_speed_of_sound(altitude_m: f64) -> f64 {
    let h = altitude_m.clamp(ISA_MIN_ALTITUDE_M, ISA_TROPOPAUSE);
    (AIR_HEAT_CAPACITY_RATIO * ISA_R * (ISA_T0 - ISA_LAPSE * h)).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Tolerance against the ISO 2533 sea-level density 1.2250 [kg/m^3]:
    /// half a unit of the last tabulated digit (5e-5). The formula gives
    /// 1.22500 to 1e-5, so a smaller value would fail on the rounding of
    /// the table, a much larger one would let a wrong constant (e.g. R)
    /// pass.
    const SEA_LEVEL_DENSITY_TOL: f64 = 5e-5;
    /// Tolerance against the ISO 2533 table at altitude [kg/m^3]: the
    /// tabulated values (4-5 significant digits) differ by up to ~5e-5 from
    /// the formula; 1e-4 still detects a wrong lapse rate or exponent
    /// (which change the 5 km value by > 1e-3).
    const TABLE_DENSITY_TOL: f64 = 1e-4;

    #[test]
    fn isa() {
        assert!((isa_density(0.0) - 1.225).abs() < SEA_LEVEL_DENSITY_TOL);
        // ISO 2533 table: 1000 m -> 1.1117, 5000 m -> 0.73612
        assert!((isa_density(1000.0) - 1.1117).abs() < TABLE_DENSITY_TOL);
        assert!((isa_density(5000.0) - 0.73612).abs() < TABLE_DENSITY_TOL);
        assert_eq!(MULTHOPP_THETA_DIVISOR, 32.0);
        assert_eq!(K_Q, 25.92);
    }
}
