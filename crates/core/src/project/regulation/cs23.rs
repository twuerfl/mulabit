//! CS-23 / 14 CFR Part 23 (before Amdt. 23-64) LIMIT loads of the wing,
//! the horizontal and vertical tail and the fuselage.
//!
//! Pure functions of plain numbers ([`Aircraft`]): the project adapter
//! (`super`) fills [`Aircraft`] from the project and the computed wing;
//! the tests fill it with the numbers of the former hand calculation
//! (`loads.py`). Formulas and paragraph references: docs/PROJECT.md,
//! section "Load generation".
//!
//! Sources: [CFR16] 14 CFR Part 23, 2016 edition (before Amdt. 23-64),
//! §§ 23.333, 23.337, 23.341, 23.345, 23.349, 23.361, 23.363, 23.421,
//! 23.423, 23.425, 23.427, 23.441, 23.443, 23.473, 23.499, 23.455; CS-23
//! Amdt. 4 has the same paragraphs and gives the gust formulas in SI
//! units (CS 23.341(c), 23.425(d), 23.443(c)). Sign conventions: tail
//! load up positive, side force to starboard positive, all loads LIMIT
//! loads.

use super::super::model::{AirplaneCategory, HorizontalSurfaceRole};
use crate::aero::regulation::gust_alleviation;
use crate::consts::{
    isa_density, isa_speed_of_sound, DEG_TO_RAD, G0, KG_PER_LB, KMH_PER_MS, M_PER_FT,
    M_PER_S_PER_KT, PERCENT_PER_UNIT, PI, S_PER_MIN, W_PER_KW,
};
use crate::project::canard::CanardWashCoefficients;
use crate::tolerance::ROUNDING_NOISE;

// ---------------------------------------------------------------------------
// Unit conversions (exact definitions)
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Constants of the code. Each value is the number printed in the cited
// paragraph of CS-23 Amdt. 4 / 14 CFR Part 23 (2016); they are
// requirements, not tuning values: changing one generates loads that no
// longer show compliance with that paragraph.
// ---------------------------------------------------------------------------

/// CS 23.333(c)(1)(i): derived gust velocity U_de at VC, 50 ft/s [m/s].
/// Drives the wing (CS 23.341), tail (CS 23.425(a)(1)) and fin
/// (CS 23.443(c)) gust cases at VC.
pub const GUST_VC_M_PER_S: f64 = 50.0 * M_PER_FT;
/// CS 23.333(c)(1)(ii): derived gust velocity U_de at VD, 25 ft/s [m/s]
/// (wing and tail gust cases at VD).
pub const GUST_VD_M_PER_S: f64 = 25.0 * M_PER_FT;
/// CS 23.345(a)(2): gust with flaps extended at VF, 25 ft/s [m/s]
/// (wing, flap and tail gust cases with flaps).
pub const GUST_VF_M_PER_S: f64 = 25.0 * M_PER_FT;

/// CS 23.337(a)(2): minimum positive limit manoeuvring load factor of the
/// utility category [-]; the entered `maneuver_positive` is rejected below
/// it.
pub const UTILITY_MIN_POSITIVE_LOAD_FACTOR: f64 = 4.4;
/// CS 23.337(a)(3): minimum positive limit manoeuvring load factor of the
/// acrobatic category [-].
pub const ACROBATIC_MIN_POSITIVE_LOAD_FACTOR: f64 = 6.0;
/// CS 23.337(a)(1): normal category n = 2.1 + 24000/(W + 10000), W in lb:
/// constant term [-].
pub const NORMAL_POSITIVE_LOAD_FACTOR_BASE: f64 = 2.1;
/// CS 23.337(a)(1): numerator of the weight term [lb].
pub const NORMAL_POSITIVE_LOAD_FACTOR_NUMERATOR_LB: f64 = 24_000.0;
/// CS 23.337(a)(1): weight offset of the weight term [lb].
pub const NORMAL_POSITIVE_LOAD_FACTOR_OFFSET_LB: f64 = 10_000.0;
/// CS 23.337(a)(1): the normal-category value need not exceed 3.8 [-]
/// (cap of the formula, reached below about 2300 lb).
pub const NORMAL_POSITIVE_LOAD_FACTOR_MAX: f64 = 3.8;
/// CS 23.337(b)(1): negative limit manoeuvring load factor at least
/// 0.4 n+ (normal, utility) [-].
pub const NEGATIVE_LOAD_FACTOR_FRACTION_NORMAL_UTILITY: f64 = 0.4;
/// CS 23.337(b)(2): negative limit manoeuvring load factor at least
/// 0.5 n+ (acrobatic) [-].
pub const NEGATIVE_LOAD_FACTOR_FRACTION_ACROBATIC: f64 = 0.5;
/// CS 23.333(d) manoeuvring envelope: the negative branch ends at VD with
/// n = 0 (point E) [-]; one of the CS 23.421 balancing corners.
pub const LOAD_FACTOR_AT_VD_NEGATIVE_BRANCH: f64 = 0.0;
/// Load factor of unaccelerated level flight [-] (definition n = L/W = 1):
/// the gust cases start from it (CS 23.341, 23.425), the CS 23.423 checked
/// manoeuvre pulls up from it, the trim and fin cases are evaluated at it.
pub const LEVEL_FLIGHT_LOAD_FACTOR: f64 = 1.0;
/// CS 23.345(b)(1): positive limit load factor with flaps extended,
/// minimum [-]; the entered `flaps_positive` is rejected below it.
pub const FLAPS_MIN_POSITIVE_LOAD_FACTOR: f64 = 2.0;
/// CS 23.349(a): rolling conditions at two thirds of the positive
/// manoeuvring load factor [-] (with the aileron deflections of
/// CS 23.455(a)).
pub const ROLLING_LOAD_FACTOR_FRACTION: f64 = 2.0 / 3.0;

/// CS 23.345(b)(1): VF must not be less than 1.4 VS (flaps retracted,
/// design weight) [-]; checked as a diagnostic when the stall speeds are
/// known (`aerodynamics.cl_max_clean`).
pub const FLAP_SPEED_MIN_FACTOR_CLEAN: f64 = 1.4;
/// CS 23.345(b)(2): VF must not be less than 1.8 VSF (flaps fully
/// extended, design weight) [-].
pub const FLAP_SPEED_MIN_FACTOR_FLAPS: f64 = 1.8;

/// CS 23.423(b): checked manoeuvre pitching acceleration
/// theta'' = 39 n_m (n_m - 1.5) / V [rad/s^2, V in kt EAS]: factor
/// [kt/s^2].
pub const CHECKED_MANEUVER_FACTOR_KT_PER_S2: f64 = 39.0;
/// CS 23.423(b): load-factor offset of the checked manoeuvre [-].
pub const CHECKED_MANEUVER_LOAD_FACTOR_OFFSET: f64 = 1.5;

/// CS 23.427(b)(2): load on the other side of the horizontal tail
/// 100 - 10 (n - 1) percent [%] ...
pub const UNSYMMETRIC_TAIL_PERCENT_BASE: f64 = 100.0;
/// ... per g of the positive manoeuvring load factor [%/g] ...
pub const UNSYMMETRIC_TAIL_PERCENT_PER_G: f64 = 10.0;
/// ... but not more than 80 percent [%].
pub const UNSYMMETRIC_TAIL_PERCENT_MAX: f64 = 80.0;

/// CS 23.441(a)(3): yaw angle of the vertical-tail manoeuvre with the
/// rudder control neutral, up to VA [deg]; it may be reduced under
/// 23.441(c) (steady slips, uncoordinated rolls, engine failure), which
/// the generator does not do.
pub const FIN_SIDESLIP_DEG: f64 = 15.0;
/// CS 23.441(a)(2): overswing sideslip angle with the rudder deflected
/// as in 23.441(a)(1), as a multiple of the static sideslip angle of
/// 23.441(a)(3) [-]: "in lieu of a rational analysis, an overswing angle
/// equal to 1.5 times the static sideslip angle" (CS 23.441(a)(2), 14 CFR
/// 23.441(a)(2) up to amendment 23-63). With [`FIN_SIDESLIP_DEG`] the
/// overswing angle is 22.5 degrees.
pub const FIN_OVERSWING_FACTOR: f64 = 1.5;

/// CS 23.361(c)(1): torque factor on the mean engine torque for a
/// turbo-propeller [-] (limit engine torque of CS 23.361(a)(2)).
pub const TORQUE_FACTOR_TURBOPROP: f64 = 1.25;
/// CS 23.361(c)(2)(i): torque factor, reciprocating engine with 5 or more
/// cylinders [-].
pub const TORQUE_FACTOR_5_OR_MORE_CYLINDERS: f64 = 1.33;
/// CS 23.361(c)(2)(ii): torque factor, 4 cylinders [-].
pub const TORQUE_FACTOR_4_CYLINDERS: f64 = 2.0;
/// CS 23.361(c)(2)(iii): torque factor, 3 cylinders [-].
pub const TORQUE_FACTOR_3_CYLINDERS: f64 = 3.0;
/// CS 23.361(c)(2)(iv): torque factor, 2 cylinders [-].
pub const TORQUE_FACTOR_2_CYLINDERS: f64 = 4.0;
/// 14 CFR 23.361(a)(1): the limit engine torque of the take-off power and
/// propeller speed acts together with 75 % of the limit loads of flight
/// condition A of 23.333(d) [-] (applied to the load factor of the
/// manoeuvre corner).
pub const TAKEOFF_TORQUE_FLIGHT_LOAD_FRACTION: f64 = 0.75;
/// CS 23.363(a)(1): lateral limit load factor of the engine mount [-], at
/// least this value ([`super::engine::side_load_factor`]).
pub const ENGINE_SIDE_LOAD_FACTOR: f64 = 1.33;
/// CS 23.363(a)(2): and at least this fraction of the limit load factor of
/// flight condition A [-]; above 1.33 for n > 4 (utility, acrobatic).
pub const ENGINE_SIDE_LOAD_FACTOR_FRACTION: f64 = 1.0 / 3.0;
/// Vertical load factor acting together with the CS 23.363 side load [-].
/// CS 23.363 prescribes only the side load; the port adds 1 g level flight
/// because the engine weight is always present (conservative for the
/// fuselage bending). 0 would give the pure side load of the paragraph.
pub const ENGINE_SIDE_LOAD_VERTICAL_FACTOR: f64 = 1.0;

/// CS 23.473(g): landing inertia load factor, at least 2.67 [-]: the
/// minimum and default of `landing_inertia_load_factor` (wing landing
/// cases, tail masses of the rear fuselage).
pub const LANDING_INERTIA_LOAD_FACTOR: f64 = 2.67;
/// CS 23.499(c): nose gear side load: vertical load 2.25 x the static
/// load [-].
pub const NOSE_GEAR_VERTICAL_FACTOR: f64 = 2.25;
/// CS 23.499(c): side component 0.7 x the vertical load [-].
pub const NOSE_GEAR_SIDE_FRACTION: f64 = 0.7;
/// CS 23.499(a): aft (drag) component on the nose wheel, x the vertical
/// load of 2.25 x the static load [-]. From memory of the paragraph, not
/// checked against its text.
pub const NOSE_GEAR_AFT_FRACTION: f64 = 0.8;
/// CS 23.499(b): forward component on the nose wheel, x the vertical load
/// of 2.25 x the static load [-]. From memory of the paragraph, not checked
/// against its text.
pub const NOSE_GEAR_FORWARD_FRACTION: f64 = 0.4;

/// Spanwise centre of pressure of an elliptic half-span load,
/// y = 4/(3 pi) b/2 [-, fraction of the half span]: geometric property of
/// the ellipse (assumed load shape for the moment of the unsymmetric tail
/// load of CS 23.427), not a tuning value.
pub const ELLIPTIC_HALF_SPAN_CENTROID: f64 = 4.0 / (3.0 * PI);

// ---------------------------------------------------------------------------
// Formulas
// ---------------------------------------------------------------------------

/// Lift-curve slope after Helmbold, a = 2 pi A / (2 + sqrt(A^2 + 4))
/// [1/rad].
pub fn helmbold_lift_slope_per_rad(aspect_ratio: f64) -> f64 {
    2.0 * PI * aspect_ratio / (2.0 + (aspect_ratio * aspect_ratio + 4.0).sqrt())
}

/// 1-g stall speed V = sqrt(2 m g / (rho0 S CL)) [km/h EAS] of a mass
/// [kg] with the lift coefficient `cl` (CL_max for VS, |CL_min| for the
/// negative stall speed); the stall curves of the V-n diagram
/// (CS 23.333(d)) are n = (V / VS)^2.
pub fn stall_speed_kmh(mass_kg: f64, rho0: f64, wing_area_m2: f64, cl: f64) -> f64 {
    (2.0 * mass_kg * G0 / (rho0 * wing_area_m2 * cl.abs())).sqrt() * KMH_PER_MS
}

/// Dynamic pressure q = rho0/2 V^2 [Pa] at the equivalent air speed V
/// [km/h].
pub fn dynamic_pressure_pa(rho0: f64, speed_kmh: f64) -> f64 {
    let v = speed_kmh / KMH_PER_MS;
    0.5 * rho0 * v * v
}

/// Minimum positive limit manoeuvring load factor of the category
/// (23.337(a)) at the mass [kg].
pub fn minimum_positive_load_factor(category: AirplaneCategory, mass_kg: f64) -> f64 {
    match category {
        AirplaneCategory::Normal => {
            let weight_lb = mass_kg / KG_PER_LB;
            (NORMAL_POSITIVE_LOAD_FACTOR_BASE
                + NORMAL_POSITIVE_LOAD_FACTOR_NUMERATOR_LB
                    / (weight_lb + NORMAL_POSITIVE_LOAD_FACTOR_OFFSET_LB))
                .min(NORMAL_POSITIVE_LOAD_FACTOR_MAX)
        }
        AirplaneCategory::Utility => UTILITY_MIN_POSITIVE_LOAD_FACTOR,
        AirplaneCategory::Acrobatic => ACROBATIC_MIN_POSITIVE_LOAD_FACTOR,
    }
}

/// Minimum magnitude of the negative limit manoeuvring load factor
/// (23.337(b)) for the positive factor `n_positive`.
pub fn minimum_negative_load_factor_magnitude(category: AirplaneCategory, n_positive: f64) -> f64 {
    match category {
        AirplaneCategory::Acrobatic => NEGATIVE_LOAD_FACTOR_FRACTION_ACROBATIC * n_positive,
        _ => NEGATIVE_LOAD_FACTOR_FRACTION_NORMAL_UTILITY * n_positive,
    }
}

/// Gust mass ratio mu_g = 2 (W/S) / (rho c a g) (23.341(c)), W/S [N/m^2],
/// c = mean geometric chord [m].
pub fn gust_mass_ratio(
    wing_loading_n_per_m2: f64,
    rho0: f64,
    chord_m: f64,
    lift_slope: f64,
) -> f64 {
    2.0 * wing_loading_n_per_m2 / (rho0 * chord_m * lift_slope * G0)
}

/// Gust load-factor increment Delta n = K_g rho0 U V a / (2 W/S)
/// (23.341(c), SI form), U [m/s], V [km/h EAS].
pub fn gust_load_factor_increment(
    k_g: f64,
    rho0: f64,
    gust_m_per_s: f64,
    speed_kmh: f64,
    lift_slope: f64,
    wing_loading_n_per_m2: f64,
) -> f64 {
    k_g * rho0 * gust_m_per_s * (speed_kmh / KMH_PER_MS) * lift_slope
        / (2.0 * wing_loading_n_per_m2)
}

/// Balancing tail load (23.421): moments about the CG without pitch
/// acceleration,
/// L_H = (n W (x_cg - x_ac) + q S c cm0) / (x_H - x_ac) [N].
/// Exact for wing lift n W - L_H acting at the wing-body aerodynamic
/// centre x_ac and the tail load at x_H, for either side of the wing:
/// an aft tail (x_H > x_ac) with the CG ahead of x_ac carries a download,
/// a canard (x_H < x_ac, negative arm) with the CG ahead of x_ac an
/// upload (both signs follow from the formula, no case distinction).
#[allow(clippy::too_many_arguments)]
pub fn balancing_tail_load_n(
    load_factor: f64,
    weight_n: f64,
    cg_x_m: f64,
    aerodynamic_center_x_m: f64,
    tail_x_m: f64,
    dynamic_pressure_pa: f64,
    wing_area_m2: f64,
    mac_m: f64,
    cm0: f64,
) -> f64 {
    (load_factor * weight_n * (cg_x_m - aerodynamic_center_x_m)
        + dynamic_pressure_pa * wing_area_m2 * mac_m * cm0)
        / (tail_x_m - aerodynamic_center_x_m)
}

/// Checked manoeuvre pitching acceleration (23.423(b)) [rad/s^2],
/// V [km/h EAS] converted to kt.
pub fn checked_pitch_acceleration(maneuver_load_factor: f64, speed_kmh: f64) -> f64 {
    let speed_kt = speed_kmh / KMH_PER_MS / M_PER_S_PER_KT;
    CHECKED_MANEUVER_FACTOR_KT_PER_S2 * maneuver_load_factor / speed_kt
        * (maneuver_load_factor - CHECKED_MANEUVER_LOAD_FACTOR_OFFSET)
}

/// Horizontal-tail gust increment (23.425(d), SI form)
/// Delta L = rho0/2 K_g U V a_ht S_ht (1 - d eps/d alpha) [N]; for a
/// canard the wash factor is the upwash factor 1 + d eps_u/d alpha.
pub fn tail_gust_increment_n(
    k_g: f64,
    rho0: f64,
    gust_m_per_s: f64,
    speed_kmh: f64,
    tail_lift_slope: f64,
    tail_area_m2: f64,
    wash_factor: f64,
) -> f64 {
    0.5 * rho0
        * k_g
        * gust_m_per_s
        * (speed_kmh / KMH_PER_MS)
        * tail_lift_slope
        * tail_area_m2
        * wash_factor
}

/// Fraction of the symmetric tail load on the other side (23.427(b)(2)).
pub fn unsymmetric_tail_fraction(n_positive: f64) -> f64 {
    (UNSYMMETRIC_TAIL_PERCENT_BASE - UNSYMMETRIC_TAIL_PERCENT_PER_G * (n_positive - 1.0))
        .min(UNSYMMETRIC_TAIL_PERCENT_MAX)
        / PERCENT_PER_UNIT
}

/// Fin gust mass ratio (23.443(c)):
/// mu_gt = 2 m / (rho c_t a_vt S_vt) (K / l_vt)^2, m [kg].
pub fn fin_gust_mass_ratio(
    mass_kg: f64,
    rho0: f64,
    fin_mean_chord_m: f64,
    fin_lift_slope: f64,
    fin_area_m2: f64,
    yaw_radius_m: f64,
    fin_arm_m: f64,
) -> f64 {
    2.0 * mass_kg / (rho0 * fin_mean_chord_m * fin_lift_slope * fin_area_m2)
        * (yaw_radius_m / fin_arm_m).powi(2)
}

/// Fin gust load (23.443(c), SI form) L_vt = rho0/2 K_gt U V a_vt S_vt [N].
pub fn fin_gust_load_n(
    k_gt: f64,
    rho0: f64,
    gust_m_per_s: f64,
    speed_kmh: f64,
    fin_lift_slope: f64,
    fin_area_m2: f64,
) -> f64 {
    0.5 * rho0 * k_gt * gust_m_per_s * (speed_kmh / KMH_PER_MS) * fin_lift_slope * fin_area_m2
}

/// Torque factor of 23.361(c) by the number of cylinders (0 =
/// turbo-propeller); None for a single cylinder (not covered).
pub fn engine_torque_factor(cylinders: u32) -> Option<f64> {
    match cylinders {
        0 => Some(TORQUE_FACTOR_TURBOPROP),
        2 => Some(TORQUE_FACTOR_2_CYLINDERS),
        3 => Some(TORQUE_FACTOR_3_CYLINDERS),
        4 => Some(TORQUE_FACTOR_4_CYLINDERS),
        c if c >= 5 => Some(TORQUE_FACTOR_5_OR_MORE_CYLINDERS),
        _ => None,
    }
}

/// Mean engine torque P / omega [N m], P [kW], propeller speed [1/min].
pub fn mean_engine_torque_n_m(power_kw: f64, rpm: f64) -> f64 {
    power_kw * W_PER_KW / (rpm * 2.0 * PI / S_PER_MIN)
}

// ---------------------------------------------------------------------------
// Aircraft data (numbers only)
// ---------------------------------------------------------------------------

/// Aerodynamic coefficients: from the computed wing (LSTB, neutral point,
/// profile moments) or, in the tests, from the hand calculation.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AeroCoefficients {
    /// Wing lift slope dCA/dalpha [1/rad].
    pub wing_lift_slope_per_rad: f64,
    /// Horizontal-tail lift slope a_H [1/rad].
    pub tail_lift_slope_per_rad: f64,
    /// Wash factor at the horizontal surface: d alpha_H / d alpha of the
    /// wing, from the vortex lattice. Aft tail: the downwash factor
    /// 1 - d eps/d alpha; canard: the upwash factor 1 + d eps_u/d alpha
    /// (`aerodynamics.canard_upwash_factor` has precedence).
    pub wash_factor: f64,
    /// Wing-body aerodynamic centre, global x [m].
    pub wing_body_aerodynamic_center_x_m: f64,
    /// Zero-lift pitching moment coefficient of the wing, flaps retracted
    /// (referred to S and the MAC).
    pub cm0_clean: f64,
    /// Same with the flaps extended.
    pub cm0_flaps: f64,
    /// Flap turned up in fast flight; None: not used.
    pub high_speed_flap: Option<HighSpeedMoment>,
    /// Vertical-tail lift slope a_vt [1/rad].
    pub fin_lift_slope_per_rad: f64,
}

/// Zero-lift moment with the flap turned up in fast flight.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HighSpeedMoment {
    /// Used above this speed [km/h EAS].
    pub above_speed_kmh: f64,
    /// Zero-lift pitching moment coefficient of the wing.
    pub cm0: f64,
}

impl AeroCoefficients {
    /// Zero-lift moment coefficient of the wing with retracted flaps at a
    /// speed [km/h EAS].
    pub fn cm0_retracted(&self, speed_kmh: f64) -> f64 {
        self.high_speed_flap
            .filter(|f| speed_kmh > f.above_speed_kmh)
            .map_or(self.cm0_clean, |f| f.cm0)
    }
}

/// Lift-coefficient limits of the aircraft (project `aerodynamics`); the
/// stall speeds of each mass case follow with [`stall_speed_kmh`]. Absent
/// values: the envelope falls back to VS = VA / sqrt(n_max)
/// ([`super::envelope`]).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LiftLimits {
    /// Maximum lift coefficient, flaps retracted.
    pub cl_max_clean: Option<f64>,
    /// Maximum lift coefficient, flaps fully extended.
    pub cl_max_flaps: Option<f64>,
    /// Minimum (negative) lift coefficient, flaps retracted.
    pub cl_min: Option<f64>,
}

/// A mass case of the generator.
#[derive(Clone, Debug, PartialEq)]
pub struct MassPoint {
    /// Name (title of the cases).
    pub name: String,
    /// Mass [kg].
    pub mass_kg: f64,
    /// Design manoeuvring speed VA of this mass [km/h EAS].
    pub va_kmh: f64,
}

/// A centre-of-gravity position of the tail cases.
#[derive(Clone, Debug, PartialEq)]
pub struct CgPoint {
    /// Label in the titles ("vorn", "hinten").
    pub label: String,
    /// x [m], for every mass unless `x_by_mass_m` is given.
    pub x_m: f64,
    /// x [m] per entry of [`Aircraft::masses`] (a limit that depends on the
    /// mass); empty: `x_m` for every mass.
    pub x_by_mass_m: Vec<f64>,
}

impl CgPoint {
    /// x [m] at a mass (index into [`Aircraft::masses`]).
    pub fn at_mass(&self, mass: usize) -> f64 {
        self.x_by_mass_m.get(mass).copied().unwrap_or(self.x_m)
    }
}

/// Vertical tail data.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fin {
    /// Area S_vt [m^2].
    pub area_m2: f64,
    /// Mean geometric chord c_t = S_vt / h [m].
    pub mean_chord_m: f64,
    /// Centre of pressure, x [m].
    pub center_of_pressure_x_m: f64,
    /// Height of the centre of pressure above the fuselage axis [m]
    /// (lever of the fuselage torsion).
    pub center_of_pressure_height_m: f64,
    /// Effective rudder angle tau delta at full deflection [deg] (the
    /// larger side); None: no rudder, no 23.441(a)(1) case.
    pub rudder_full_effective_deg: Option<f64>,
}

/// Altitude up to which 23.333(c)(1) demands the full gust velocities [m]
/// (20 000 ft). Above it the velocities fall linearly to one half at
/// 50 000 ft, by 1.7 % per 1000 ft, faster than the alleviation factor and
/// the lift slope grow at a constant equivalent air speed: the gusts at this
/// altitude, or at the operating altitude if that is lower, are critical.
pub const GUST_FULL_VELOCITY_ALTITUDE_M: f64 = 20_000.0 * M_PER_FT;

/// Largest Mach number of the compressibility correction [-]: the linear
/// subsonic rule does not hold in transonic flow.
pub const MAX_LINEAR_MACH: f64 = 0.8;

/// Planform data of a lifting surface for the effect of compressibility on
/// its lift slope.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SlopePlanform {
    /// (Effective) aspect ratio [-].
    pub aspect_ratio: f64,
    /// Tangent of the sweep angle of the half-chord line [-].
    pub half_chord_sweep_tan: f64,
}

impl SlopePlanform {
    /// Ratio of the lift slope at the Mach number to the incompressible one
    /// [-], a = 2 pi A / (2 + sqrt(4 + A^2 (beta^2 + tan^2 L))) with
    /// beta^2 = 1 - M^2 (Lowry and Polhamus, NACA TN 3911; section slope
    /// 2 pi). 1 without planform data.
    pub fn compressibility_ratio(&self, mach: f64) -> f64 {
        let m = mach.min(MAX_LINEAR_MACH);
        let denominator = |beta2: f64| {
            2.0 + (4.0 + self.aspect_ratio.powi(2) * (beta2 + self.half_chord_sweep_tan.powi(2)))
                .sqrt()
        };
        denominator(1.0) / denominator(1.0 - m * m)
    }
}

/// Altitude of the gusts (23.321(b)(1), (c), 23.333(c)(1)).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GustAltitude {
    /// Altitude [m], at most [`GUST_FULL_VELOCITY_ALTITUDE_M`].
    pub altitude_m: f64,
    pub wing: SlopePlanform,
    pub tail: SlopePlanform,
    pub fin: SlopePlanform,
}

/// Air density and lift slopes of a gust at one speed, as ratios to the
/// slopes of the incompressible flow.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GustAir {
    /// Density of the mass ratio mu [kg/m^3].
    pub density: f64,
    pub mach: f64,
    pub wing: f64,
    pub tail: f64,
    pub fin: f64,
}

/// Everything the code needs, in numbers.
#[derive(Clone, Debug, PartialEq)]
pub struct Aircraft {
    pub category: AirplaneCategory,
    /// Sea-level air density (equivalent air speeds) [kg/m^3].
    pub rho0: f64,
    pub wing_area_m2: f64,
    pub wing_span_m: f64,
    /// Wing mean aerodynamic chord [m].
    pub wing_mac_m: f64,
    /// Role of the horizontal surface (aft tail, canard or V-tail; for a
    /// V-tail the fields below describe the equivalent horizontal tail,
    /// [`super::v_tail`]).
    pub pitch_surface_role: HorizontalSurfaceRole,
    /// Load point of the horizontal-tail load (tail neutral point) [m].
    pub tail_x_m: f64,
    pub tail_area_m2: f64,
    pub tail_half_span_m: f64,
    /// Mass of the horizontal tail with its mass balances and items [kg]
    /// (inertia in the tail deck and on the fuselage).
    pub tail_mass_kg: f64,
    /// Zero-lift angle wing minus tail Delta alpha_H [deg].
    pub delta_alpha_h_deg: f64,
    /// Effective elevator angle at full deflection [deg].
    pub elevator_full_effective_deg: f64,
    /// Vertical tail; None: no fin loads.
    pub fin: Option<Fin>,
    /// Fuselage length L [m] (radii of gyration).
    pub fuselage_length_m: f64,
    /// k_y / (L/2).
    pub pitch_gyration_ratio: f64,
    /// k_z / ((b + L)/4).
    pub yaw_gyration_ratio: f64,
    /// Limit load factors: positive, negative, flaps extended.
    pub n_positive: f64,
    pub n_negative: f64,
    pub n_flaps: Option<f64>,
    pub vc_kmh: f64,
    pub vd_kmh: f64,
    pub vf_kmh: Option<f64>,
    pub masses: Vec<MassPoint>,
    /// CG positions of the tail cases (forward and aft limit).
    pub cgs: Vec<CgPoint>,
    pub aero: AeroCoefficients,
    /// Lift-coefficient limits (stall speeds of the V-n diagram).
    pub lift_limits: LiftLimits,
    /// Yawing conditions computed elsewhere (fins on the wing tips: side
    /// force of both, [`crate::project::tip_fins`]); None: [`fin_loads`]
    /// computes them from `fin`.
    pub yawing_loads: Option<Vec<FinLoad>>,
    /// Failure of one of two engines on the wing (23.367); None: no such
    /// engines.
    pub engine_failure: Option<super::engine::EngineFailure>,
    /// Wash of a canard on the wing; zero for an aft tail.
    pub canard_wash: CanardWashCoefficients,
    /// Altitude of the gusts with flaps retracted; None: sea level and
    /// incompressible flow.
    pub gust_altitude: Option<GustAltitude>,
    /// Design landing mass [kg] (23.473(a)); None: every mass case lands.
    pub landing_mass_kg: Option<f64>,
}

impl Aircraft {
    /// Do the landing conditions 23.479, 23.481 and 23.483 apply to a mass
    /// case (index into [`Aircraft::masses`])?
    pub fn lands_with(&self, mass: usize) -> bool {
        self.landing_mass_kg
            .is_none_or(|limit| self.masses[mass].mass_kg <= limit + ROUNDING_NOISE)
    }

    /// Air of the gusts with flaps extended and without an operating
    /// altitude: sea level, incompressible.
    pub fn sea_level_air(&self) -> GustAir {
        GustAir {
            density: self.rho0,
            mach: 0.0,
            wing: 1.0,
            tail: 1.0,
            fin: 1.0,
        }
    }

    /// Air of the gusts with flaps retracted at V [km/h EAS].
    pub fn gust_air(&self, speed_kmh: f64) -> GustAir {
        let Some(g) = self.gust_altitude else {
            return self.sea_level_air();
        };
        let density = isa_density(g.altitude_m);
        let mach = speed_kmh / KMH_PER_MS * (self.rho0 / density).sqrt()
            / isa_speed_of_sound(g.altitude_m);
        GustAir {
            density,
            mach,
            wing: g.wing.compressibility_ratio(mach),
            tail: g.tail.compressibility_ratio(mach),
            fin: g.fin.compressibility_ratio(mach),
        }
    }

    /// Pitch radius of gyration k_y [m].
    pub fn pitch_radius_m(&self) -> f64 {
        self.pitch_gyration_ratio * self.fuselage_length_m / 2.0
    }

    /// Yaw radius of gyration k_z [m].
    pub fn yaw_radius_m(&self) -> f64 {
        self.yaw_gyration_ratio * (self.wing_span_m + self.fuselage_length_m) / 4.0
    }

    /// Mean geometric chord S/b of the gust formula [m].
    pub fn mean_geometric_chord_m(&self) -> f64 {
        self.wing_area_m2 / self.wing_span_m
    }

    /// Wing loading W/S [N/m^2].
    pub fn wing_loading(&self, mass: usize) -> f64 {
        self.masses[mass].mass_kg * G0 / self.wing_area_m2
    }

    /// Slope of the airplane normal-force coefficient curve a [1/rad]
    /// (23.341(c)), referred to the wing area:
    /// a = a_w + a_c (S_c/S) (1 + d eps_u/d alpha) with a canard (the
    /// canard is a lifting surface ahead of the wing and lifts with the
    /// gust as the wing does, in its upwash). An aft tail is not included,
    /// a = a_w: the usual practice for the wing gust case (its share
    /// a_H (S_H/S) (1 - d eps/d alpha) is small, and the tail gust load
    /// has its own case 23.425). The downwash of the canard takes the part
    /// `lift_loss` of its lift from the wing again (23.331(c)).
    pub fn airplane_lift_slope_per_rad(&self) -> f64 {
        self.airplane_lift_slope_in(&self.sea_level_air())
    }

    /// [`Self::airplane_lift_slope_per_rad`] in the air of a gust.
    pub fn airplane_lift_slope_in(&self, air: &GustAir) -> f64 {
        let wing = self.aero.wing_lift_slope_per_rad * air.wing;
        match self.pitch_surface_role {
            HorizontalSurfaceRole::Tail | HorizontalSurfaceRole::VTail => wing,
            HorizontalSurfaceRole::Canard => {
                wing + self.canard_lift_slope_in(air) * (1.0 - self.canard_wash.lift_loss)
            }
        }
    }

    /// Lift slope of the canard in the upwash of the wing, referred to the
    /// wing area [1/rad].
    fn canard_lift_slope_in(&self, air: &GustAir) -> f64 {
        self.aero.tail_lift_slope_per_rad * air.tail * self.tail_area_m2 / self.wing_area_m2
            * self.aero.wash_factor
    }

    /// Lift of the horizontal surface [N] (up positive) in a wing case and
    /// the index of its CG: the wing carries n W less this lift (23.331(a)).
    ///
    /// Manoeuvre, flap and rolling cases: the balancing load at n. Gusts:
    /// the balancing load of level flight; of the increment Delta n W a
    /// canard takes its share of the airplane lift slope, an aft tail
    /// nothing (its gust load is the separate condition 23.425). Of the CG
    /// limits the one with the larger wing load.
    pub fn wing_case_balance(
        &self,
        load_factor: f64,
        mass: usize,
        speed_kmh: f64,
        flaps: bool,
        gust: bool,
    ) -> (f64, usize) {
        let weight = self.masses[mass].mass_kg * G0;
        let cm0 = if flaps {
            self.aero.cm0_flaps
        } else {
            self.aero.cm0_retracted(speed_kmh)
        };
        let steady = if gust {
            LEVEL_FLIGHT_LOAD_FACTOR
        } else {
            load_factor
        };
        let gust_share = match self.pitch_surface_role {
            HorizontalSurfaceRole::Canard => {
                let air = self.gust_air(speed_kmh);
                self.canard_lift_slope_in(&air) / self.airplane_lift_slope_in(&air)
            }
            HorizontalSurfaceRole::Tail | HorizontalSurfaceRole::VTail => 0.0,
        };
        let increment = (load_factor - steady) * weight * gust_share;
        self.cgs
            .iter()
            .enumerate()
            .map(|(k, cg)| {
                let lift = self.balance(steady, mass, cg.at_mass(mass), speed_kmh, cm0) + increment;
                (lift, k)
            })
            .max_by(|a, b| {
                let wing = |lift: f64| (load_factor * weight - lift).abs();
                wing(a.0).total_cmp(&wing(b.0))
            })
            .unwrap_or((0.0, 0))
    }

    /// Gust mass ratio and alleviation factor (23.341) of a mass case,
    /// with the airplane lift slope [`Self::airplane_lift_slope_per_rad`], at
    /// sea level.
    pub fn gust_factor(&self, mass: usize) -> (f64, f64) {
        self.gust_factor_in(mass, &self.sea_level_air())
    }

    /// [`Self::gust_factor`] in the air of a gust.
    pub fn gust_factor_in(&self, mass: usize, air: &GustAir) -> (f64, f64) {
        let mu = gust_mass_ratio(
            self.wing_loading(mass),
            air.density,
            self.mean_geometric_chord_m(),
            self.airplane_lift_slope_in(air),
        );
        (mu, gust_alleviation(mu))
    }

    /// Gust load-factor increment Delta n (23.341(c)) of a mass case at
    /// V [km/h EAS] and U [m/s], with the airplane lift slope.
    pub fn gust_increment(&self, mass: usize, gust_m_per_s: f64, speed_kmh: f64) -> f64 {
        self.gust_increment_in(mass, gust_m_per_s, speed_kmh, &self.gust_air(speed_kmh))
    }

    /// Speed of the landing [km/h EAS]: the stalling speed with the flaps
    /// (else clean) at the mass of the mass case; without a lift limit
    /// VA / sqrt(n+), as the V-n diagram assumes it.
    pub fn landing_speed_kmh(&self, mass: usize) -> f64 {
        let limits = &self.lift_limits;
        match limits.cl_max_flaps.or(limits.cl_max_clean) {
            Some(cl) => {
                stall_speed_kmh(self.masses[mass].mass_kg, self.rho0, self.wing_area_m2, cl)
            }
            None => self.masses[mass].va_kmh / self.n_positive.sqrt(),
        }
    }

    /// [`Aircraft::gust_increment`] with the flaps extended at VF: at sea
    /// level.
    pub fn flap_gust_increment(&self, mass: usize, vf_kmh: f64) -> f64 {
        self.gust_increment_in(mass, GUST_VF_M_PER_S, vf_kmh, &self.sea_level_air())
    }

    fn gust_increment_in(
        &self,
        mass: usize,
        gust_m_per_s: f64,
        speed_kmh: f64,
        air: &GustAir,
    ) -> f64 {
        let (_, k_g) = self.gust_factor_in(mass, air);
        gust_load_factor_increment(
            k_g,
            self.rho0,
            gust_m_per_s,
            speed_kmh,
            self.airplane_lift_slope_in(air),
            self.wing_loading(mass),
        )
    }

    /// Wing-body aerodynamic centre to tail load point [m].
    pub fn tail_arm_m(&self) -> f64 {
        self.tail_x_m - self.aero.wing_body_aerodynamic_center_x_m
    }

    pub(super) fn q(&self, speed_kmh: f64) -> f64 {
        dynamic_pressure_pa(self.rho0, speed_kmh)
    }

    /// Balancing tail load of a mass case at a CG (23.421) [N].
    pub fn balance(&self, n: f64, mass: usize, cg_x_m: f64, speed_kmh: f64, cm0: f64) -> f64 {
        balancing_tail_load_n(
            n,
            self.masses[mass].mass_kg * G0,
            cg_x_m,
            self.aero.wing_body_aerodynamic_center_x_m,
            // the wash of a canard shifts the wing lift: a couple in
            // proportion to the canard lift, as a change of its arm
            self.tail_x_m - self.canard_wash.moment_arm_m,
            self.q(speed_kmh),
            self.wing_area_m2,
            self.wing_mac_m,
            cm0,
        )
    }

    /// Effective elevator angle tau*delta [deg] for the tail lift L_H:
    /// alpha_H = w alpha_wing - Delta alpha_H with the wash factor w
    /// ([`AeroCoefficients::wash_factor`]: 1 - d eps/d alpha behind the
    /// wing, 1 + d eps_u/d alpha for a canard in the wing upwash),
    /// alpha_wing = (L_wing + lift lost in the wash of a canard) / (q S a),
    /// tau delta = L_H/(q S_H a_H) - alpha_H. Loads of a state without gust:
    /// a gust changes alpha_H, not the elevator.
    pub fn elevator_effective_deg(
        &self,
        tail_lift_n: f64,
        wing_lift_n: f64,
        speed_kmh: f64,
    ) -> f64 {
        let q = self.q(speed_kmh);
        let a = &self.aero;
        let alpha_wing = (wing_lift_n + self.canard_wash.lift_loss * tail_lift_n)
            / (q * self.wing_area_m2 * a.wing_lift_slope_per_rad);
        let alpha_tail = a.wash_factor * alpha_wing - self.delta_alpha_h_deg * DEG_TO_RAD;
        (tail_lift_n / (q * self.tail_area_m2 * a.tail_lift_slope_per_rad) - alpha_tail)
            / DEG_TO_RAD
    }
}

// ---------------------------------------------------------------------------
// Wing (23.333, 23.337, 23.341, 23.345, 23.349)
// ---------------------------------------------------------------------------

/// Configuration of a wing case (selects the alpha distributions).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WingConfiguration {
    /// Flaps and ailerons neutral.
    Clean,
    /// Flaps extended.
    Flaps,
    /// Full aileron deflection (VA).
    AileronVa,
    /// One third aileron deflection (VD).
    AileronVd,
}

/// A generated wing case.
#[derive(Clone, Debug, PartialEq)]
pub struct WingCase {
    pub mass: usize,
    pub title: String,
    pub paragraph: &'static str,
    pub load_factor: f64,
    pub speed_kmh: f64,
    pub configuration: WingConfiguration,
    /// n = 1 trim case with tail correction (LSTB elevator angles).
    pub tail_correction: bool,
    /// A gust case (needs the computed wing lift slope).
    pub gust: bool,
}

/// What the wing cases include.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WingCaseOptions {
    pub flaps: bool,
    pub roll_va: bool,
    pub roll_vd: bool,
    /// Gust cases (false for the first stage, before the wing slope is
    /// known).
    pub gusts: bool,
}

/// Format a gust velocity [m/s] for titles ("+15.2 m/s").
fn gust_label(sign: f64, gust_m_per_s: f64) -> String {
    format!("{}{:.1}", if sign > 0.0 { "+" } else { "-" }, gust_m_per_s)
}

/// Wing cases per mass case (manoeuvre corners, gusts, flaps, rolling)
/// and two n = 1 trim cases with tail correction for the heaviest mass
/// case.
pub fn wing_cases(ac: &Aircraft, options: WingCaseOptions) -> Vec<WingCase> {
    let mut cases = Vec::new();
    let heaviest = (0..ac.masses.len())
        .max_by(|&a, &b| ac.masses[a].mass_kg.total_cmp(&ac.masses[b].mass_kg))
        .unwrap_or(0);
    for (m, mass) in ac.masses.iter().enumerate() {
        let mut add = |title: String,
                       paragraph: &'static str,
                       n: f64,
                       v: f64,
                       configuration: WingConfiguration,
                       gust: bool| {
            cases.push(WingCase {
                mass: m,
                title,
                paragraph,
                load_factor: n,
                speed_kmh: v,
                configuration,
                tail_correction: false,
                gust,
            });
        };
        let name = &mass.name;
        for (n, v, speed) in [
            (ac.n_positive, mass.va_kmh, "VA"),
            (ac.n_positive, ac.vd_kmh, "VD"),
            (ac.n_negative, ac.vc_kmh, "VC"),
        ] {
            add(
                format!("{name} Manoever {speed} {n:+.1}"),
                "23.333(d), 23.337",
                n,
                v,
                WingConfiguration::Clean,
                false,
            );
        }
        if options.gusts {
            for (v, u, speed) in [
                (ac.vc_kmh, GUST_VC_M_PER_S, "VC"),
                (ac.vd_kmh, GUST_VD_M_PER_S, "VD"),
            ] {
                let dn = ac.gust_increment(m, u, v);
                for sign in [1.0, -1.0] {
                    add(
                        format!("{name} Boe {speed} {} m/s", gust_label(sign, u)),
                        "23.333(c), 23.341",
                        LEVEL_FLIGHT_LOAD_FACTOR + sign * dn,
                        v,
                        WingConfiguration::Clean,
                        true,
                    );
                }
            }
        }
        if let (true, Some(n), Some(v)) = (options.flaps, ac.n_flaps, ac.vf_kmh) {
            add(
                format!("{name} Klappen VF {n:+.1}"),
                "23.345",
                n,
                v,
                WingConfiguration::Flaps,
                false,
            );
            if options.gusts {
                let dn = ac.flap_gust_increment(m, v);
                for sign in [1.0, -1.0] {
                    add(
                        format!(
                            "{name} Klappen VF Boe {} m/s",
                            gust_label(sign, GUST_VF_M_PER_S)
                        ),
                        "23.345(a)(2), 23.341",
                        LEVEL_FLIGHT_LOAD_FACTOR + sign * dn,
                        v,
                        WingConfiguration::Flaps,
                        true,
                    );
                }
            }
        }
        let n_roll = ROLLING_LOAD_FACTOR_FRACTION * ac.n_positive;
        if options.roll_va {
            add(
                format!("{name} Rollen VA voll"),
                "23.349, 23.455(a)(1)",
                n_roll,
                mass.va_kmh,
                WingConfiguration::AileronVa,
                false,
            );
        }
        if options.roll_vd {
            add(
                format!("{name} Rollen VD 1/3"),
                "23.349, 23.455(a)(3)",
                n_roll,
                ac.vd_kmh,
                WingConfiguration::AileronVd,
                false,
            );
        }
        if m == heaviest {
            for (v, speed) in [(ac.vc_kmh, "VC"), (mass.va_kmh, "VA")] {
                cases.push(WingCase {
                    mass: m,
                    title: format!("{name} Reiseflug {speed} n=1"),
                    paragraph: "23.421 (Trimm, LSTB)",
                    load_factor: LEVEL_FLIGHT_LOAD_FACTOR,
                    speed_kmh: v,
                    configuration: WingConfiguration::Clean,
                    // the tail correction of the deck is that of an aft tail
                    tail_correction: ac.pitch_surface_role != HorizontalSurfaceRole::Canard,
                    gust: false,
                });
            }
        }
    }
    cases
}

// ---------------------------------------------------------------------------
// Wing landing cases (23.473-23.493), tricycle gear, main gear on the wing
// ---------------------------------------------------------------------------

/// CS 23.473: the wing lift in the landing conditions may not exceed two
/// thirds of the weight [-] (the cases use 2/3 and 0).
pub const LANDING_WING_LIFT_FRACTION: f64 = 2.0 / 3.0;
/// CS-23 App. C: drag factor K of the level landing for W <= 3000 lb [-].
pub const LANDING_DRAG_FACTOR_LIGHT: f64 = 0.25;
/// CS-23 App. C: drag factor K for W >= 6000 lb [-].
pub const LANDING_DRAG_FACTOR_HEAVY: f64 = 0.33;
/// CS-23 App. C: weight up to which K = 0.25 [lb].
pub const LANDING_DRAG_LIGHT_WEIGHT_LB: f64 = 3000.0;
/// CS-23 App. C: weight from which K = 0.33 [lb].
pub const LANDING_DRAG_HEAVY_WEIGHT_LB: f64 = 6000.0;
/// CS 23.485(b) and 23.493(b): vertical limit load factor of the side
/// load and braked roll conditions [-].
pub const GROUND_ROLL_LOAD_FACTOR: f64 = 1.33;
/// CS 23.485(c)(1): side ground reaction acting inboard on one side, as a
/// fraction of the weight [-].
pub const SIDE_LOAD_INBOARD_FRACTION: f64 = 0.5;
/// CS 23.485(c)(2): side ground reaction acting outboard on the other
/// side, as a fraction of the weight [-].
pub const SIDE_LOAD_OUTBOARD_FRACTION: f64 = 0.33;
/// CS 23.493(b): coefficient of friction of the braked main wheels [-].
pub const BRAKED_ROLL_FRICTION: f64 = 0.8;

/// Level-landing drag factor K of App. C for a weight [kg] (linear
/// between 3000 and 6000 lb).
pub fn landing_drag_factor(mass_kg: f64) -> f64 {
    let w = mass_kg / KG_PER_LB;
    let t = ((w - LANDING_DRAG_LIGHT_WEIGHT_LB)
        / (LANDING_DRAG_HEAVY_WEIGHT_LB - LANDING_DRAG_LIGHT_WEIGHT_LB))
        .clamp(0.0, 1.0);
    LANDING_DRAG_FACTOR_LIGHT + t * (LANDING_DRAG_FACTOR_HEAVY - LANDING_DRAG_FACTOR_LIGHT)
}

/// A wing ground case: the per-side ground reaction at the main wheel.
#[derive(Clone, Debug, PartialEq)]
pub struct LandingCase {
    pub mass: usize,
    pub title: String,
    pub paragraph: &'static str,
    /// Inertia load factor n [-].
    pub load_factor: f64,
    /// Wing lift as a fraction of the weight, lambda [-].
    pub lift_fraction: f64,
    /// Vertical ground reaction per side, up [N].
    pub vertical_n: f64,
    /// Drag ground reaction per side, aft [N].
    pub drag_n: f64,
    /// Side ground reaction per side, outboard positive [N].
    pub side_n: f64,
}

/// The wing ground cases of every mass case with the landing inertia
/// load factor `n_landing` (>= 2.67); 23.479 and 23.481 only up to the design
/// landing mass ([`Aircraft::lands_with`]).
pub fn landing_cases(ac: &Aircraft, n_landing: f64) -> Vec<LandingCase> {
    let mut cases = Vec::new();
    for (m, mass) in ac.masses.iter().enumerate() {
        let weight = mass.mass_kg * G0;
        let name = &mass.name;
        let k = landing_drag_factor(mass.mass_kg);
        let landings = [(LANDING_WING_LIFT_FRACTION, "2/3"), (0.0, "0")];
        for (lambda, label) in landings.into_iter().filter(|_| ac.lands_with(m)) {
            let vertical = 0.5 * (n_landing - lambda) * weight;
            cases.push(LandingCase {
                mass: m,
                title: format!("{name} 479 eben L={label}"),
                paragraph: "23.479(a)(2)(ii), App. C",
                load_factor: n_landing,
                lift_fraction: lambda,
                vertical_n: vertical,
                drag_n: 0.5 * k * n_landing * weight,
                side_n: 0.0,
            });
            cases.push(LandingCase {
                mass: m,
                title: format!("{name} 481 Heck L={label}"),
                paragraph: "23.481",
                load_factor: n_landing,
                lift_fraction: lambda,
                vertical_n: vertical,
                drag_n: 0.0,
                side_n: 0.0,
            });
        }
        let vertical = 0.5 * GROUND_ROLL_LOAD_FACTOR * weight;
        for (side, label) in [
            (-SIDE_LOAD_INBOARD_FRACTION, "innen"),
            (SIDE_LOAD_OUTBOARD_FRACTION, "aussen"),
        ] {
            cases.push(LandingCase {
                mass: m,
                title: format!("{name} 485 Seite {label}"),
                paragraph: "23.485",
                load_factor: GROUND_ROLL_LOAD_FACTOR,
                lift_fraction: 0.0,
                vertical_n: vertical,
                drag_n: 0.0,
                side_n: side * weight,
            });
        }
        cases.push(LandingCase {
            mass: m,
            title: format!("{name} 493 Bremsen"),
            paragraph: "23.493(b)",
            load_factor: GROUND_ROLL_LOAD_FACTOR,
            lift_fraction: 0.0,
            vertical_n: vertical,
            drag_n: BRAKED_ROLL_FRICTION * vertical,
            side_n: 0.0,
        });
    }
    cases
}

// ---------------------------------------------------------------------------
// Horizontal tail (23.421-23.427)
// ---------------------------------------------------------------------------

/// Tail load of one condition for one mass case and CG.
#[derive(Clone, Debug, PartialEq)]
pub struct TailValue {
    pub mass: usize,
    pub cg: usize,
    /// Aircraft load factor n (inertia of the tail masses).
    pub load_factor: f64,
    pub speed_kmh: f64,
    /// Aerodynamic tail load [N] (up positive).
    pub lift_n: f64,
    /// Net tail load L_H - n m_H g [N] (load of the tail deck).
    pub net_n: f64,
    /// Effective elevator angle [deg].
    pub elevator_effective_deg: f64,
    /// Angle-of-attack change of the tail by a gust [rad] (elevator
    /// fixed).
    pub gust_alpha_rad: f64,
}

/// A tail load condition evaluated for every mass case and CG.
#[derive(Clone, Debug, PartialEq)]
pub struct TailCondition {
    /// Title stem, e.g. "421 VA n+4.4".
    pub label: String,
    pub paragraph: &'static str,
    pub values: Vec<TailValue>,
}

impl TailCondition {
    /// The critical values: the largest download (if any value is
    /// negative) and the largest upload (if any is positive).
    pub fn extremes(&self) -> Vec<&TailValue> {
        let min = self
            .values
            .iter()
            .min_by(|a, b| a.net_n.total_cmp(&b.net_n));
        let max = self
            .values
            .iter()
            .max_by(|a, b| a.net_n.total_cmp(&b.net_n));
        let mut out = Vec::new();
        if let Some(v) = min.filter(|v| v.net_n < 0.0) {
            out.push(v);
        }
        if let Some(v) = max.filter(|v| v.net_n > 0.0) {
            out.push(v);
        }
        out
    }
}

/// Speed of a tail condition: the VA of the mass case or a fixed speed.
#[derive(Clone, Copy)]
enum Speed {
    Va,
    Fixed(f64),
}

/// All tail conditions of 23.421, 23.423 and 23.425 for every mass case
/// and CG position.
pub fn tail_conditions(ac: &Aircraft) -> Vec<TailCondition> {
    let a = ac.aero;
    let tail_weight = ac.tail_mass_kg * G0;
    let speed = |s: Speed, m: usize| match s {
        Speed::Va => ac.masses[m].va_kmh,
        Speed::Fixed(v) => v,
    };
    // value of one case without a gust: n, V, aerodynamic tail load
    let value = |m: usize, cg: usize, n: f64, v: f64, lift: f64| {
        let wing_lift = n * ac.masses[m].mass_kg * G0 - lift;
        TailValue {
            mass: m,
            cg,
            load_factor: n,
            speed_kmh: v,
            lift_n: lift,
            net_n: lift - n * tail_weight,
            elevator_effective_deg: ac.elevator_effective_deg(lift, wing_lift, v),
            gust_alpha_rad: 0.0,
        }
    };
    let combos: Vec<(usize, usize)> = (0..ac.masses.len())
        .flat_map(|m| (0..ac.cgs.len()).map(move |c| (m, c)))
        .collect();
    let evaluate = |label: String,
                    paragraph: &'static str,
                    f: &dyn Fn(usize, usize) -> TailValue| TailCondition {
        label,
        paragraph,
        values: combos.iter().map(|&(m, c)| f(m, c)).collect(),
    };
    let mut conditions = Vec::new();
    // 23.421: balancing at the corners of the manoeuvring envelope
    let mut corners = vec![
        (ac.n_positive, Speed::Va, "VA", None, ""),
        (ac.n_positive, Speed::Fixed(ac.vd_kmh), "VD", None, ""),
        (ac.n_negative, Speed::Fixed(ac.vc_kmh), "VC", None, ""),
        (
            LOAD_FACTOR_AT_VD_NEGATIVE_BRANCH,
            Speed::Fixed(ac.vd_kmh),
            "VD",
            None,
            "",
        ),
    ];
    if let (Some(n), Some(v)) = (ac.n_flaps, ac.vf_kmh) {
        corners.push((n, Speed::Fixed(v), "VF", Some(a.cm0_flaps), " Kl"));
    }
    for (n, s, name, cm0, suffix) in corners {
        conditions.push(evaluate(
            format!("421 {name} n{n:+.1}{suffix}"),
            "23.421",
            &|m, c| {
                let v = speed(s, m);
                value(
                    m,
                    c,
                    n,
                    v,
                    ac.balance(
                        n,
                        m,
                        ac.cgs[c].at_mass(m),
                        v,
                        cm0.unwrap_or_else(|| a.cm0_retracted(v)),
                    ),
                )
            },
        ));
    }
    // 23.423(a): sudden full elevator deflection at VA from n = 1
    for (sign, name) in [(-1.0, "hoch"), (1.0, "tief")] {
        conditions.push(evaluate(format!("423a VA {name}"), "23.423(a)", &|m, c| {
            let v = speed(Speed::Va, m);
            let delta = ac.q(v)
                * ac.tail_area_m2
                * a.tail_lift_slope_per_rad
                * ac.elevator_full_effective_deg
                * DEG_TO_RAD;
            let lift = ac.balance(
                LEVEL_FLIGHT_LOAD_FACTOR,
                m,
                ac.cgs[c].at_mass(m),
                v,
                a.cm0_retracted(v),
            ) + sign * delta;
            value(m, c, LEVEL_FLIGHT_LOAD_FACTOR, v, lift)
        }));
    }
    // 23.423(b): checked manoeuvre, nose up at n = 1, nose down at n_m
    let n_m = ac.n_positive;
    for (s, name) in [(Speed::Va, "VA"), (Speed::Fixed(ac.vd_kmh), "VD")] {
        for (n, sign, what) in [
            (LEVEL_FLIGHT_LOAD_FACTOR, -1.0, "auf n1".to_string()),
            (n_m, 1.0, format!("ab n{n_m:.1}")),
        ] {
            conditions.push(evaluate(
                format!("423b {name} {what}"),
                "23.423(b)",
                &|m, c| {
                    let v = speed(s, m);
                    let pitch_inertia = ac.masses[m].mass_kg * ac.pitch_radius_m().powi(2);
                    let delta =
                        pitch_inertia * checked_pitch_acceleration(n_m, v) / ac.tail_arm_m();
                    let lift = ac.balance(n, m, ac.cgs[c].at_mass(m), v, a.cm0_retracted(v))
                        + sign * delta;
                    value(m, c, n, v, lift)
                },
            ));
        }
    }
    // 23.425: gusts from level flight (n = 1 balance), elevator fixed
    let mut gusts = vec![
        (
            ac.vc_kmh,
            GUST_VC_M_PER_S,
            "VC",
            a.cm0_retracted(ac.vc_kmh),
            "23.425(a)(1)",
        ),
        (
            ac.vd_kmh,
            GUST_VD_M_PER_S,
            "VD",
            a.cm0_retracted(ac.vd_kmh),
            "23.425(a)(2)",
        ),
    ];
    if let Some(v) = ac.vf_kmh.filter(|_| ac.n_flaps.is_some()) {
        gusts.push((
            v,
            GUST_VF_M_PER_S,
            "VF",
            a.cm0_flaps,
            "23.425, 23.345(a)(2)",
        ));
    }
    for (v, u, name, cm0, paragraph) in gusts {
        for sign in [1.0, -1.0] {
            conditions.push(evaluate(
                format!("425 {name} {}m/s", gust_label(sign, u)),
                paragraph,
                &|m, c| {
                    let air = if name == "VF" {
                        ac.sea_level_air()
                    } else {
                        ac.gust_air(v)
                    };
                    let (_, k_g) = ac.gust_factor_in(m, &air);
                    let delta = sign
                        * tail_gust_increment_n(
                            k_g,
                            ac.rho0,
                            u,
                            v,
                            a.tail_lift_slope_per_rad * air.tail,
                            ac.tail_area_m2,
                            a.wash_factor,
                        );
                    let gust_alpha =
                        delta / (ac.q(v) * ac.tail_area_m2 * a.tail_lift_slope_per_rad);
                    let balance =
                        ac.balance(LEVEL_FLIGHT_LOAD_FACTOR, m, ac.cgs[c].at_mass(m), v, cm0);
                    // the elevator angle is that of the level flight before
                    // the gust; the masses feel the load factor of the gust
                    let mut value = value(m, c, LEVEL_FLIGHT_LOAD_FACTOR, v, balance);
                    let lift = balance + delta;
                    value.lift_n = lift;
                    value.gust_alpha_rad = gust_alpha;
                    let dn = if name == "VF" {
                        ac.flap_gust_increment(m, v)
                    } else {
                        ac.gust_increment(m, u, v)
                    };
                    value.load_factor = LEVEL_FLIGHT_LOAD_FACTOR + sign * dn;
                    value.net_n = lift - value.load_factor * tail_weight;
                    value
                },
            ));
        }
    }
    conditions
}

// ---------------------------------------------------------------------------
// Vertical tail (23.441, 23.443)
// ---------------------------------------------------------------------------

/// A vertical-tail load.
#[derive(Clone, Debug, PartialEq)]
pub struct FinLoad {
    pub title: String,
    pub paragraph: &'static str,
    pub mass: usize,
    pub cg: usize,
    pub speed_kmh: f64,
    /// Side force [N].
    pub side_force_n: f64,
    /// Fin gust: mass ratio and alleviation factor.
    pub mass_ratio: Option<f64>,
    pub alleviation: Option<f64>,
    /// Effective rudder angle tau delta of the case [deg] (0: rudder
    /// neutral).
    pub rudder_effective_deg: f64,
    /// Effective sideslip of the fin beside the rudder [rad], positive: loads
    /// the fin in the direction of a positive rudder angle. From the side
    /// force and the lift slope without compressibility.
    pub sideslip_rad: f64,
}

/// All fin loads: 23.443 gust, 23.441(a)(3) sideslip with the rudder
/// neutral, 23.441(a)(1) full rudder and 23.441(a)(2) full rudder with the
/// overswing sideslip (the last two with a rudder), 23.367 engine failure
/// (engines on the wing), in this order.
pub fn fin_loads(ac: &Aircraft) -> Vec<FinLoad> {
    if let Some(loads) = &ac.yawing_loads {
        return loads.clone();
    }
    [
        fin_gust(ac),
        fin_maneuver(ac),
        fin_rudder(ac),
        fin_overswing(ac),
        super::engine::failure_load(ac),
    ]
    .into_iter()
    .flatten()
    .collect()
}

/// Mass case of the largest VA and the CG of the largest n = 1 tail
/// download at it (the fin manoeuvre cases).
fn fin_maneuver_point(ac: &Aircraft) -> Option<(usize, usize)> {
    let m = (0..ac.masses.len())
        .max_by(|&a, &b| ac.masses[a].va_kmh.total_cmp(&ac.masses[b].va_kmh))?;
    let v = ac.masses[m].va_kmh;
    let balance = |c: usize| {
        ac.balance(
            LEVEL_FLIGHT_LOAD_FACTOR,
            m,
            ac.cgs[c].at_mass(m),
            v,
            ac.aero.cm0_retracted(v),
        )
    };
    let c = (0..ac.cgs.len()).min_by(|&a, &b| balance(a).total_cmp(&balance(b)))?;
    Some((m, c))
}

/// 23.441(a)(1) full rudder deflection at VA with zero sideslip: fin load
/// L = q_A S_vt a_vt tau delta_max (thin-airfoil effectiveness of the
/// rudder chord, as the rudder cases), at the mass case and CG of the
/// sideslip case.
pub fn fin_rudder(ac: &Aircraft) -> Option<FinLoad> {
    let fin = ac.fin?;
    let effective = fin.rudder_full_effective_deg?;
    let (m, c) = fin_maneuver_point(ac)?;
    let v = ac.masses[m].va_kmh;
    Some(FinLoad {
        title: "441 SLW Ruder voll VA".into(),
        paragraph: "23.441(a)(1)",
        mass: m,
        cg: c,
        speed_kmh: v,
        side_force_n: ac.q(v)
            * fin.area_m2
            * ac.aero.fin_lift_slope_per_rad
            * effective
            * DEG_TO_RAD,
        mass_ratio: None,
        alleviation: None,
        rudder_effective_deg: effective,
        sideslip_rad: 0.0,
    })
}

/// 23.441(a)(2) overswing: rudder deflected as in 23.441(a)(1) and the
/// airplane yawed to the overswing angle 1.5 x 15 degrees. The yaw the
/// rudder produces loads the fin against the rudder load, so the side
/// force is L = q_A S_vt a_vt (tau delta_max - beta_os) (positive: in the
/// direction of the rudder load); same VA, mass case and CG.
pub fn fin_overswing(ac: &Aircraft) -> Option<FinLoad> {
    let fin = ac.fin?;
    let effective = fin.rudder_full_effective_deg?;
    let (m, c) = fin_maneuver_point(ac)?;
    let v = ac.masses[m].va_kmh;
    let overswing_deg = FIN_OVERSWING_FACTOR * FIN_SIDESLIP_DEG;
    Some(FinLoad {
        title: "441 SLW Ruder+Schieben VA".into(),
        paragraph: "23.441(a)(2)",
        mass: m,
        cg: c,
        speed_kmh: v,
        side_force_n: ac.q(v)
            * fin.area_m2
            * ac.aero.fin_lift_slope_per_rad
            * (effective - overswing_deg)
            * DEG_TO_RAD,
        mass_ratio: None,
        alleviation: None,
        rudder_effective_deg: effective,
        sideslip_rad: -overswing_deg * DEG_TO_RAD,
    })
}

/// 23.443(c) fin gust at VC: the largest load over mass cases and CGs.
pub fn fin_gust(ac: &Aircraft) -> Option<FinLoad> {
    let fin = ac.fin?;
    let air = ac.gust_air(ac.vc_kmh);
    let a_v = ac.aero.fin_lift_slope_per_rad * air.fin;
    let mut best: Option<FinLoad> = None;
    for m in 0..ac.masses.len() {
        for (c, cg) in ac.cgs.iter().enumerate() {
            let arm = fin.center_of_pressure_x_m - cg.at_mass(m);
            let mu = fin_gust_mass_ratio(
                ac.masses[m].mass_kg,
                air.density,
                fin.mean_chord_m,
                a_v,
                fin.area_m2,
                ac.yaw_radius_m(),
                arm,
            );
            let k = gust_alleviation(mu);
            let load = fin_gust_load_n(k, ac.rho0, GUST_VC_M_PER_S, ac.vc_kmh, a_v, fin.area_m2);
            if best.as_ref().is_none_or(|b| load > b.side_force_n) {
                best = Some(FinLoad {
                    title: format!("443 SLW-Boe VC {:.1} m/s", GUST_VC_M_PER_S),
                    paragraph: "23.443(c)",
                    mass: m,
                    cg: c,
                    speed_kmh: ac.vc_kmh,
                    side_force_n: load,
                    mass_ratio: Some(mu),
                    alleviation: Some(k),
                    rudder_effective_deg: 0.0,
                    sideslip_rad: load
                        / (ac.q(ac.vc_kmh) * fin.area_m2 * ac.aero.fin_lift_slope_per_rad),
                });
            }
        }
    }
    best
}

/// 23.441 fin manoeuvre: sideslip at the largest VA, rudder neutral,
/// with the CG of the largest tail download at n = 1.
pub fn fin_maneuver(ac: &Aircraft) -> Option<FinLoad> {
    let fin = ac.fin?;
    let (m, c) = fin_maneuver_point(ac)?;
    let v = ac.masses[m].va_kmh;
    Some(FinLoad {
        title: format!("441 SLW {FIN_SIDESLIP_DEG:.0} Grad Schieben VA"),
        paragraph: "23.441(a)(3)",
        mass: m,
        cg: c,
        speed_kmh: v,
        side_force_n: ac.q(v)
            * fin.area_m2
            * ac.aero.fin_lift_slope_per_rad
            * FIN_SIDESLIP_DEG
            * DEG_TO_RAD,
        mass_ratio: None,
        alleviation: None,
        rudder_effective_deg: 0.0,
        sideslip_rad: FIN_SIDESLIP_DEG * DEG_TO_RAD,
    })
}

// ---------------------------------------------------------------------------
// Fuselage (RULA)
// ---------------------------------------------------------------------------

/// A fuselage load case in numbers.
#[derive(Clone, Debug, PartialEq)]
pub struct FuselageLoad {
    pub title: String,
    pub paragraph: &'static str,
    /// Vertical force F_V [N] (up positive).
    pub vertical_force_n: f64,
    /// Side force F_H [N].
    pub horizontal_force_n: f64,
    /// Torsion moment M_D [N m].
    pub torsion_moment_n_m: f64,
    pub vertical_force_x_m: f64,
    pub horizontal_force_x_m: Option<f64>,
    /// Vertical load factor of the fuselage masses [-]: the factor n of
    /// the masses in the resultant, applied to the other fuselage masses
    /// on the free side as inertia -n m g (RUPL loads of the line mass).
    pub inertia_load_factor: f64,
    /// Mass case of the payload and fuel loading (index into
    /// `Aircraft::masses`); None: per item the largest loading.
    pub mass_case: Option<usize>,
    /// A ground case: the masses with the landing gear extended.
    pub ground: bool,
    /// The parts of the case acting at load points (net tail load and its
    /// torsion, the ground reaction of a wheel), without the masses beyond
    /// the free end: a point inside the cantilever (a canard or, without a
    /// firewall, the nose wheel on the forward one) must load only the cuts
    /// between it and the clamp.
    pub surface_points: Vec<SurfacePoint>,
    /// Free moments (thrust of an engine above or below the fuselage axis,
    /// gyroscopic loads, drag of a wheel below the axis); each enters the
    /// deck as a couple of forces.
    pub free_moments: Vec<FreeMoments>,
    /// Loads with the same key are alternatives (mass cases, centres of
    /// gravity, conditions): of them only those that are extreme at a cut
    /// enter the deck, with the line mass of their own loading. None: the
    /// load always enters.
    pub alternatives: Option<String>,
}

/// Free moments on the fuselage at the point where they are introduced
/// (engine centre of gravity, station of a wheel).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FreeMoments {
    /// x of the point [m].
    pub x_m: f64,
    /// Pitching moment [N m], nose up positive.
    pub nose_up_n_m: f64,
    /// Yawing moment [N m].
    pub yawing_n_m: f64,
}

/// The load of a lifting surface or of a wheel at its point (see
/// [`FuselageLoad::surface_points`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfacePoint {
    /// x of the load point [m].
    pub x_m: f64,
    /// Vertical force [N] (up positive).
    pub vertical_force_n: f64,
    /// Side force [N] (V-tail, else 0).
    pub horizontal_force_n: f64,
    /// Torsion moment [N m].
    pub torsion_moment_n_m: f64,
}

/// A concentrated mass in numbers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointMass {
    pub mass_kg: f64,
    pub x_m: f64,
}

/// Sum of masses and their centre of gravity x.
pub(super) fn mass_sum(masses: &[PointMass]) -> (f64, f64) {
    let total: f64 = masses.iter().map(|p| p.mass_kg).sum();
    let x = if total > 0.0 {
        masses.iter().map(|p| p.mass_kg * p.x_m).sum::<f64>() / total
    } else {
        0.0
    };
    (total, x)
}

/// Resultant of two parallel forces (point of action keeps the moment).
pub(super) fn resultant(f1: f64, x1: f64, f2: f64, x2: f64) -> (f64, f64) {
    let f = f1 + f2;
    if f.abs() < ROUNDING_NOISE {
        (f, x1)
    } else {
        (f, (f1 * x1 + f2 * x2) / f)
    }
}

/// An engine on the fuselage.
#[derive(Clone, Debug, PartialEq)]
pub struct InstalledEngine {
    pub engine: super::engine::Engine,
    /// x of the engine centre of gravity [m].
    pub x_m: f64,
    /// Mass of the engine group when it lies inside the cantilever, so it
    /// is not among the masses beyond the free end [kg] (a pusher engine);
    /// else 0. It adds to the side load 23.363.
    pub inside_mass_kg: f64,
    /// Fuselage axis z there [m]: reference line of the thrust moment.
    pub axis_z_m: f64,
}

/// What acts on the free side of one fuselage cantilever (the routing of
/// the regulation loads, docs/PROJECT.md "Regulation loads"): each load
/// goes to the cantilever whose free side (from its clamp frame to its
/// free end and beyond) contains its point of action, so an aft tail and
/// a pusher engine load the rear cantilever, a canard and a tractor
/// engine the forward one.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CantileverContent {
    /// The horizontal-surface load point (`Aircraft::tail_x_m`) lies on
    /// the free side: the tail cases 23.421-23.427.
    pub horizontal_surface: bool,
    /// The fin is carried by the fuselage and its centre of pressure lies
    /// on the free side: the fin cases
    /// 23.441/23.443 (with the n = 1 balancing load of the horizontal
    /// surface when that is on the same cantilever).
    pub fin: bool,
    /// The landing case 23.473(g): inertia of the masses on the free side,
    /// gear extended, without a ground reaction there.
    pub landing_inertia: bool,
    /// The engine lies on the free side: 23.361, 23.363.
    pub engine: Option<InstalledEngine>,
    /// The nose wheel lies on the free side: 23.499 and its share of the
    /// level landing 23.479(a)(2)(i).
    pub nose_gear: Option<NoseGear>,
    /// The main gear is attached to the fuselage on the free side: the
    /// landing cases 23.479-23.493.
    pub main_gear: Option<FuselageMainGear>,
}

/// Rear fuselage cases of a conventional aft-tail aircraft: the tail and
/// fin loads and 23.473(g) on the cantilever, see
/// [`cantilever_fuselage_loads`].
pub fn rear_fuselage_loads(
    ac: &Aircraft,
    tail_cases: &[(String, TailValue)],
    aft_masses: &[PointMass],
    ground_aft_masses: &[PointMass],
    fin_center_heights_m: Option<&[f64]>,
    landing_load_factor: f64,
) -> Vec<FuselageLoad> {
    cantilever_fuselage_loads(
        ac,
        CantileverContent {
            horizontal_surface: true,
            fin: true,
            landing_inertia: true,
            ..Default::default()
        },
        tail_cases,
        aft_masses,
        ground_aft_masses,
        fin_center_heights_m,
        landing_load_factor,
    )
}

/// Forward fuselage cases of a tractor aircraft: engine and nose gear,
/// see [`cantilever_fuselage_loads`].
pub fn forward_fuselage_loads(
    ac: &Aircraft,
    fwd_masses: &[PointMass],
    ground_fwd_masses: &[PointMass],
    engine: Option<InstalledEngine>,
    nose_gear: Option<NoseGear>,
    landing_load_factor: f64,
) -> Vec<FuselageLoad> {
    cantilever_fuselage_loads(
        ac,
        CantileverContent {
            engine,
            nose_gear,
            ..Default::default()
        },
        &[],
        fwd_masses,
        ground_fwd_masses,
        None,
        landing_load_factor,
    )
}

/// Key of the tail cases among [`FuselageLoad::alternatives`].
const ALTERNATIVES_TAIL: &str = "23.421-23.425";
/// Key of the unsymmetrical tail cases.
const ALTERNATIVES_UNSYMMETRICAL: &str = "23.427";
/// Key of the flight cases without a surface load on the cantilever.
const ALTERNATIVES_FLIGHT_INERTIA: &str = "23.333-23.341";
/// Key of the nose-wheel share of the level landing.
const ALTERNATIVES_NOSE_LANDING: &str = "23.479(a)(2)(i)";
/// Key of the symmetrical ground cases of a main gear on the fuselage.
const ALTERNATIVES_MAIN_GEAR: &str = "main gear, symmetrical";

/// The cases of one fuselage cantilever: the loads of `content` plus, in
/// each case, the inertia of the masses beyond the free end
/// (`free_masses`, the horizontal surface excluded: it is in its net
/// load; `ground_free_masses` with the gear extended). In this order:
/// surface cases ([`surface_fuselage_loads`]), engine
/// ([`super::engine::fuselage_cases`]), the flight cases of a cantilever
/// without the horizontal surface ([`flight_inertia_loads`]), wheels
/// ([`nose_gear_fuselage_loads`], [`main_gear_fuselage_loads`]) and the
/// landing inertia 23.473(g). Loads with the same
/// [`FuselageLoad::alternatives`] are candidates; the caller, who knows the
/// line mass and the cuts, keeps the critical ones.
pub fn cantilever_fuselage_loads(
    ac: &Aircraft,
    content: CantileverContent,
    tail_cases: &[(String, TailValue)],
    free_masses: &[PointMass],
    ground_free_masses: &[PointMass],
    fin_center_heights_m: Option<&[f64]>,
    landing_load_factor: f64,
) -> Vec<FuselageLoad> {
    let mut loads =
        surface_fuselage_loads(ac, &content, tail_cases, free_masses, fin_center_heights_m);
    if let Some(installed) = &content.engine {
        loads.extend(super::engine::fuselage_cases(
            ac,
            &installed.engine,
            mass_sum(free_masses),
            (installed.inside_mass_kg, installed.x_m, installed.axis_z_m),
        ));
    }
    if !content.horizontal_surface {
        loads.extend(flight_inertia_loads(ac, free_masses));
    }
    let ground = GroundCases {
        ac,
        free_masses: mass_sum(ground_free_masses),
        horizontal_surface: content.horizontal_surface,
        landing_load_factor,
    };
    if let Some(gear) = &content.nose_gear {
        loads.extend(nose_gear_fuselage_loads(
            &ground,
            gear,
            content.main_gear.as_ref(),
        ));
    }
    if let Some(gear) = &content.main_gear {
        loads.extend(main_gear_fuselage_loads(&ground, gear));
    }
    if content.landing_inertia {
        loads.push(ground.load(GroundCase {
            title: format!("473 Landung n={landing_load_factor:.2} Massen"),
            paragraph: "23.473(g)",
            load_factor: landing_load_factor,
            ..Default::default()
        }));
    }
    loads
}

/// Flight cases of a cantilever that carries no horizontal surface: no
/// surface case brings the flight load factor there, so its masses get it
/// here. Per mass case the largest and the smallest of n+ and n- (23.337)
/// and of the gust factors 1 +- Delta n at VC and VD (23.341), with the
/// loading of that mass case. The lift of the fuselage is left out.
pub fn flight_inertia_loads(ac: &Aircraft, free_masses: &[PointMass]) -> Vec<FuselageLoad> {
    let (mass_kg, x_m) = mass_sum(free_masses);
    let mut loads = Vec::new();
    for (m, mass) in ac.masses.iter().enumerate() {
        let gust = ac
            .gust_increment(m, GUST_VC_M_PER_S, ac.vc_kmh)
            .max(ac.gust_increment(m, GUST_VD_M_PER_S, ac.vd_kmh));
        for (maneuver, sign) in [(ac.n_positive, 1.0), (ac.n_negative, -1.0)] {
            let gust_factor = LEVEL_FLIGHT_LOAD_FACTOR + sign * gust;
            let (n, what, paragraph) = if sign * gust_factor > sign * maneuver {
                (gust_factor, "341 Boe", "23.333, 23.341")
            } else {
                (maneuver, "337 Abfang", "23.333, 23.337")
            };
            loads.push(FuselageLoad {
                title: format!("{what} n={n:+.2} Massen {}", mass.name),
                paragraph,
                vertical_force_n: -n * mass_kg * G0,
                horizontal_force_n: 0.0,
                torsion_moment_n_m: 0.0,
                vertical_force_x_m: x_m,
                horizontal_force_x_m: None,
                inertia_load_factor: n,
                mass_case: Some(m),
                ground: false,
                surface_points: Vec::new(),
                free_moments: Vec::new(),
                alternatives: Some(ALTERNATIVES_FLIGHT_INERTIA.into()),
            });
        }
    }
    loads
}

/// Surface cases of a cantilever: horizontal-surface loads plus the
/// inertia of the masses beyond the free end (`aft_masses`, the
/// horizontal surface excluded: it is in the net tail load). Only what
/// `content` routes here:
///
/// * all tail cases 23.421-23.425, alternatives of each other,
/// * 23.427 unsymmetrical: 100 % on one side, the 23.427(b)(2) fraction on
///   the other side, of every tail case, again alternatives; the inertia of
///   the tail is symmetric,
/// * 23.443 fin gust, 23.441 fin manoeuvre (sideslip, rudder neutral) and
///   23.441(a)(1) full rudder with the n = 1 balancing tail load of the
///   same mass case and CG; the torsion lever per fin case from
///   `fin_center_heights_m` (order of [`fin_loads`], the fin deck's
///   centres of pressure), else the geometric `Fin::center_of_pressure_height_m`.
fn surface_fuselage_loads(
    ac: &Aircraft,
    content: &CantileverContent,
    tail_cases: &[(String, TailValue)],
    aft_masses: &[PointMass],
    fin_center_heights_m: Option<&[f64]>,
) -> Vec<FuselageLoad> {
    let (aft_mass, aft_x) = mass_sum(aft_masses);
    // title prefix of the surface cases ("HLW", "Canard")
    let surface = ac.pitch_surface_role.short_label();
    // the horizontal surface (its weight and balancing load) only on its
    // own cantilever
    let tail_cases = if content.horizontal_surface {
        tail_cases
    } else {
        &[]
    };
    let tail_weight = if content.horizontal_surface {
        ac.tail_mass_kg * G0
    } else {
        0.0
    };
    let with_masses =
        |tail_force: f64, n: f64| resultant(tail_force, ac.tail_x_m, -n * aft_mass * G0, aft_x);
    let mut loads = Vec::new();
    let flight = |title: String, paragraph, v: &TailValue| {
        let (f, x) = with_masses(v.net_n, v.load_factor);
        FuselageLoad {
            title,
            paragraph,
            vertical_force_n: f,
            horizontal_force_n: 0.0,
            torsion_moment_n_m: 0.0,
            vertical_force_x_m: x,
            horizontal_force_x_m: None,
            inertia_load_factor: v.load_factor,
            mass_case: Some(v.mass),
            ground: false,
            surface_points: vec![SurfacePoint {
                x_m: ac.tail_x_m,
                vertical_force_n: v.net_n,
                horizontal_force_n: 0.0,
                torsion_moment_n_m: 0.0,
            }],
            free_moments: Vec::new(),
            alternatives: Some(ALTERNATIVES_TAIL.into()),
        }
    };
    // which case is critical depends on the masses of its own loading: the
    // caller keeps those that are extreme at a cut
    for (title, v) in tail_cases {
        loads.push(flight(format!("{surface} {title}"), "23.421-23.425", v));
    }
    // 23.427: unsymmetrical tail load (the split of 23.427(b) is for
    // conventional tails; a V-tail gets its lateral conditions,
    // `super::v_tail`)
    for (title, v) in tail_cases
        .iter()
        .filter(|_| !ac.pitch_surface_role.is_v_tail())
    {
        let fraction = unsymmetric_tail_fraction(ac.n_positive);
        let lift = v.lift_n;
        let tail_force = (1.0 + fraction) / 2.0 * lift - v.load_factor * tail_weight;
        let (f, x) = with_masses(tail_force, v.load_factor);
        let torsion =
            (1.0 - fraction) / 2.0 * lift.abs() * ELLIPTIC_HALF_SPAN_CENTROID * ac.tail_half_span_m;
        loads.push(FuselageLoad {
            title: format!("427(b) {title}"),
            paragraph: "23.427(b)",
            vertical_force_n: f,
            horizontal_force_n: 0.0,
            torsion_moment_n_m: torsion,
            vertical_force_x_m: x,
            horizontal_force_x_m: None,
            inertia_load_factor: v.load_factor,
            mass_case: Some(v.mass),
            ground: false,
            surface_points: vec![SurfacePoint {
                x_m: ac.tail_x_m,
                vertical_force_n: tail_force,
                horizontal_force_n: 0.0,
                torsion_moment_n_m: torsion,
            }],
            free_moments: Vec::new(),
            alternatives: Some(ALTERNATIVES_UNSYMMETRICAL.into()),
        });
    }
    // 23.441/23.443 with the n = 1 balancing tail load
    if let Some(fin) = ac.fin.filter(|_| content.fin) {
        for (k, load) in fin_loads(ac).into_iter().enumerate() {
            let height = fin_center_heights_m
                .and_then(|h| h.get(k).copied())
                .unwrap_or(fin.center_of_pressure_height_m);
            let lift = if content.horizontal_surface {
                ac.balance(
                    LEVEL_FLIGHT_LOAD_FACTOR,
                    load.mass,
                    ac.cgs[load.cg].at_mass(load.mass),
                    load.speed_kmh,
                    ac.aero.cm0_retracted(load.speed_kmh),
                )
            } else {
                0.0
            };
            let (f, x) = with_masses(lift - tail_weight, LEVEL_FLIGHT_LOAD_FACTOR);
            loads.push(FuselageLoad {
                title: load.title.clone(),
                paragraph: load.paragraph,
                vertical_force_n: f,
                horizontal_force_n: load.side_force_n,
                torsion_moment_n_m: load.side_force_n * height,
                vertical_force_x_m: x,
                horizontal_force_x_m: Some(fin.center_of_pressure_x_m),
                inertia_load_factor: LEVEL_FLIGHT_LOAD_FACTOR,
                mass_case: Some(load.mass),
                ground: false,
                surface_points: Vec::new(),
                free_moments: Vec::new(),
                alternatives: None,
            });
        }
    }
    loads
}

/// What the ground cases of a cantilever have in common.
struct GroundCases<'a> {
    ac: &'a Aircraft,
    /// Masses beyond the free end with the gear extended: sum [kg] and x [m].
    free_masses: (f64, f64),
    /// The horizontal surface is on this cantilever (its weight, and its
    /// lift where the case has one).
    horizontal_surface: bool,
    landing_load_factor: f64,
}

/// The reaction of the ground on a wheel.
#[derive(Clone, Copy, Debug)]
struct WheelReaction {
    force: SurfacePoint,
    /// Moments of the reaction about the fuselage axis at the point of
    /// `force`: nose up and yawing [N m].
    moments_n_m: [f64; 2],
}

/// A ground case of a cantilever: load factor of the masses, reactions of
/// the wheels and lift of the horizontal surface.
#[derive(Clone, Debug, Default)]
struct GroundCase {
    title: String,
    paragraph: &'static str,
    load_factor: f64,
    /// None: per item the largest loading.
    mass_case: Option<usize>,
    /// Reactions of the ground on the wheels of this cantilever.
    reactions: Vec<WheelReaction>,
    /// Lift of the horizontal surface [N].
    surface_lift_n: f64,
    alternatives: Option<String>,
}

impl GroundCases<'_> {
    /// The case with the inertia of the horizontal surface and of the masses
    /// beyond the free end.
    fn load(&self, case: GroundCase) -> FuselageLoad {
        let n = case.load_factor;
        let mut points: Vec<SurfacePoint> = case.reactions.iter().map(|r| r.force).collect();
        if self.horizontal_surface {
            points.push(SurfacePoint {
                x_m: self.ac.tail_x_m,
                vertical_force_n: case.surface_lift_n - n * self.ac.tail_mass_kg * G0,
                horizontal_force_n: 0.0,
                torsion_moment_n_m: 0.0,
            });
        }
        let (mass_kg, mass_x_m) = self.free_masses;
        let (vertical_force_n, vertical_force_x_m) = points
            .iter()
            .fold((-n * mass_kg * G0, mass_x_m), |(f, x), p| {
                resultant(p.vertical_force_n, p.x_m, f, x)
            });
        // at most one wheel has a side load
        let side = points.iter().find(|p| p.horizontal_force_n != 0.0);
        FuselageLoad {
            title: case.title,
            paragraph: case.paragraph,
            vertical_force_n,
            horizontal_force_n: side.map_or(0.0, |p| p.horizontal_force_n),
            torsion_moment_n_m: points.iter().map(|p| p.torsion_moment_n_m).sum(),
            vertical_force_x_m,
            horizontal_force_x_m: side.map(|p| p.x_m),
            inertia_load_factor: n,
            mass_case: case.mass_case,
            ground: true,
            free_moments: case
                .reactions
                .iter()
                .filter(|r| r.moments_n_m != [0.0; 2])
                .map(|r| FreeMoments {
                    x_m: r.force.x_m,
                    nose_up_n_m: r.moments_n_m[0],
                    yawing_n_m: r.moments_n_m[1],
                })
                .collect(),
            surface_points: points,
            alternatives: case.alternatives,
        }
    }
}

/// Nose gear of 23.499 and 23.479(a)(2)(i).
#[derive(Clone, Debug, PartialEq)]
pub struct NoseGear {
    pub wheel_x_m: f64,
    /// Ground contact below the fuselage axis at the wheel [m].
    pub ground_below_axis_m: f64,
    pub main_gear_x_m: f64,
    /// Height of the centre of gravity above the ground contact per mass
    /// case (index of `Aircraft::masses`) [m].
    pub cg_above_ground_m: Vec<f64>,
}

/// Reaction of the nose wheel in the level landing with inclined reactions
/// (23.479(a)(2)(i), App. C): vertical force up and drag aft [N].
///
/// The resultant of all wheel reactions, (n - lambda) W up and K n W aft,
/// passes through the centre of gravity (no pitching acceleration; the lift
/// acts at the centre of gravity). With both contacts at the same height,
/// `cg_height_m` below the centre of gravity, the nose wheel gets the share
/// s = (x_main - x_cg + h K n/(n - lambda)) / (x_main - x_nose) of both
/// components, within 0 and 1.
pub fn nose_landing_reaction_n(
    mass_kg: f64,
    load_factor: f64,
    lift_fraction: f64,
    [nose_x_m, main_x_m, cg_x_m]: [f64; 3],
    cg_height_m: f64,
) -> (f64, f64) {
    let weight = mass_kg * G0;
    let vertical = (load_factor - lift_fraction) * weight;
    let drag = landing_drag_factor(mass_kg) * load_factor * weight;
    let share = ((main_x_m - cg_x_m + cg_height_m * drag / vertical) / (main_x_m - nose_x_m))
        .clamp(0.0, 1.0);
    (share * vertical, share * drag)
}

/// Nose-wheel cases of a cantilever, with the inertia of the masses beyond
/// the free end and of a horizontal surface on it (gear extended):
///
/// * level landing with inclined reactions 23.479(a)(2)(i) for every mass
///   case up to the design landing mass, at its forward centre of gravity, wing lift 2/3 W and 0
///   (alternatives). The lift of a horizontal surface on the cantilever is
///   its balancing load at that lift and the stalling speed: a canard bends
///   the fuselage the same way as the wheel.
/// * 23.499(a) aft, (b) forward and (c) side load, for the mass case with the
///   largest static reaction. The horizontal components act at the ground
///   contact; (a) and (b) name the axle, whose height is not an input: the
///   lever is too long. That is on the safe side for (b) and for the downward
///   bending of (a); the upward bending of (a) is covered by (b).
///
/// A main gear attached to the same cantilever (`main_gear`) carries the rest
/// of the reactions there: ahead of the clamp its vertical load bends the
/// fuselage the same way as the nose wheel. In 23.499 that is the static main
/// reaction with the same factor as the nose wheel and the masses.
///
/// The axial force itself is not in the deck, only its moment.
fn nose_gear_fuselage_loads(
    ground: &GroundCases,
    gear: &NoseGear,
    main_gear: Option<&FuselageMainGear>,
) -> Vec<FuselageLoad> {
    let ac = ground.ac;
    let n_landing = ground.landing_load_factor;
    let forward_cg = |m: usize| {
        ac.cgs
            .iter()
            .map(|c| c.at_mass(m))
            .fold(f64::INFINITY, f64::min)
    };
    let mut loads = Vec::new();
    let landing = ac.masses.iter().enumerate();
    for (m, mass) in landing.filter(|(m, _)| ac.lands_with(*m)) {
        for (lift_fraction, label) in [(LANDING_WING_LIFT_FRACTION, "2/3"), (0.0, "0")] {
            let (vertical, drag) = nose_landing_reaction_n(
                mass.mass_kg,
                n_landing,
                lift_fraction,
                [gear.wheel_x_m, gear.main_gear_x_m, forward_cg(m)],
                gear.cg_above_ground_m[m],
            );
            let surface_lift_n = if lift_fraction > 0.0 {
                let speed = ac.landing_speed_kmh(m);
                let cm0 = if ac.n_flaps.is_some() {
                    ac.aero.cm0_flaps
                } else {
                    ac.aero.cm0_retracted(speed)
                };
                ac.balance(lift_fraction, m, forward_cg(m), speed, cm0)
            } else {
                0.0
            };
            let weight = mass.mass_kg * G0;
            let main_vertical = (n_landing - lift_fraction) * weight - vertical;
            let main_drag = landing_drag_factor(mass.mass_kg) * n_landing * weight - drag;
            let mut reactions = vec![WheelReaction {
                force: SurfacePoint {
                    x_m: gear.wheel_x_m,
                    vertical_force_n: vertical,
                    horizontal_force_n: 0.0,
                    torsion_moment_n_m: 0.0,
                },
                moments_n_m: [-drag * gear.ground_below_axis_m, 0.0],
            }];
            reactions.extend(main_gear.map(|g| g.reaction(main_vertical, main_drag)));
            loads.push(ground.load(GroundCase {
                title: format!("479 Bugrad L={label} {}", mass.name),
                paragraph: "23.479(a)(2)(i), App. C",
                load_factor: n_landing,
                mass_case: Some(m),
                reactions,
                surface_lift_n,
                alternatives: Some(ALTERNATIVES_NOSE_LANDING.into()),
            }));
        }
    }
    // static nose-wheel reaction at the forward limit: largest m (x_main -
    // x_cg) over the mass cases (the heaviest one unless its forward limit
    // lies further aft)
    let moment_arm = |m: usize| ac.masses[m].mass_kg * G0 * (gear.main_gear_x_m - forward_cg(m));
    let critical_case =
        (0..ac.masses.len()).max_by(|&a, &b| moment_arm(a).total_cmp(&moment_arm(b)));
    let static_reaction =
        critical_case.map_or(0.0, moment_arm) / (gear.main_gear_x_m - gear.wheel_x_m);
    let vertical = NOSE_GEAR_VERTICAL_FACTOR * static_reaction;
    let main_vertical = critical_case.map_or(0.0, |m| {
        NOSE_GEAR_VERTICAL_FACTOR * ac.masses[m].mass_kg * G0 - vertical
    });
    let side = NOSE_GEAR_SIDE_FRACTION * vertical;
    let height = gear.ground_below_axis_m;
    for (what, paragraph, side_n, nose_up_n_m) in [
        (
            "hinten",
            "23.499(a)",
            0.0,
            -NOSE_GEAR_AFT_FRACTION * vertical * height,
        ),
        (
            "vorn",
            "23.499(b)",
            0.0,
            NOSE_GEAR_FORWARD_FRACTION * vertical * height,
        ),
        ("seitl.", "23.499(c)", side, 0.0),
    ] {
        let mut reactions = vec![WheelReaction {
            force: SurfacePoint {
                x_m: gear.wheel_x_m,
                vertical_force_n: vertical,
                horizontal_force_n: side_n,
                torsion_moment_n_m: side_n * height,
            },
            moments_n_m: [nose_up_n_m, 0.0],
        }];
        reactions.extend(main_gear.map(|g| g.reaction(main_vertical, 0.0)));
        loads.push(ground.load(GroundCase {
            title: format!("499 Bugrad {NOSE_GEAR_VERTICAL_FACTOR}-fach + {what}"),
            paragraph,
            load_factor: NOSE_GEAR_VERTICAL_FACTOR,
            mass_case: critical_case,
            reactions,
            ..Default::default()
        }));
    }
    loads
}

/// A main gear attached to the fuselage.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FuselageMainGear {
    /// x of the attachment (position of the mass item) [m].
    pub attachment_x_m: f64,
    /// x of the ground contact [m].
    pub contact_x_m: f64,
    /// Half track: |y| of the mass item [m].
    pub half_track_m: f64,
    /// Ground contact below the fuselage axis at the attachment [m].
    pub ground_below_axis_m: f64,
}

impl FuselageMainGear {
    /// The reaction of vertical load up and drag aft at the attachment.
    fn reaction(&self, vertical_n: f64, drag_n: f64) -> WheelReaction {
        WheelReaction {
            force: SurfacePoint {
                x_m: self.attachment_x_m,
                vertical_force_n: vertical_n,
                horizontal_force_n: 0.0,
                torsion_moment_n_m: 0.0,
            },
            moments_n_m: [
                -vertical_n * (self.contact_x_m - self.attachment_x_m)
                    - drag_n * self.ground_below_axis_m,
                0.0,
            ],
        }
    }
}

/// Ground cases of a main gear attached to the fuselage: the conditions of
/// [`landing_cases`] with the reactions of both wheels at the attachment,
/// and the one-wheel landing 23.483 (its reaction on one side only; the
/// torsion is not relieved by the rolling inertia, conservative). The drag
/// acts through its moment about the fuselage axis, the axial force is left
/// out; so is the lift of a horizontal surface on the cantilever.
fn main_gear_fuselage_loads(ground: &GroundCases, gear: &FuselageMainGear) -> Vec<FuselageLoad> {
    let ac = ground.ac;
    let mut loads = Vec::new();
    for case in landing_cases(ac, ground.landing_load_factor) {
        let (vertical, drag) = (2.0 * case.vertical_n, 2.0 * case.drag_n);
        // 23.485: inboard at one wheel and outboard at the other push to the
        // same side: one case with both
        if case.side_n > 0.0 {
            continue;
        }
        let side = if case.side_n < 0.0 {
            (SIDE_LOAD_INBOARD_FRACTION + SIDE_LOAD_OUTBOARD_FRACTION)
                * ac.masses[case.mass].mass_kg
                * G0
        } else {
            0.0
        };
        let mut both = gear.reaction(vertical, drag);
        both.force.horizontal_force_n = side;
        both.force.torsion_moment_n_m = side * gear.ground_below_axis_m;
        loads.push(ground.load(GroundCase {
            title: if side > 0.0 {
                format!("485 Hauptfwk Seite {}", ac.masses[case.mass].name)
            } else {
                format!("Hauptfwk {}", case.title)
            },
            paragraph: case.paragraph,
            load_factor: case.load_factor,
            mass_case: Some(case.mass),
            reactions: vec![both],
            surface_lift_n: 0.0,
            alternatives: Some(if side > 0.0 {
                case.paragraph.into()
            } else {
                ALTERNATIVES_MAIN_GEAR.into()
            }),
        }));
        // one-wheel landing: one side of the level landing without lift
        if case.drag_n > 0.0
            && case.lift_fraction == 0.0
            && case.load_factor == ground.landing_load_factor
        {
            let mut one = gear.reaction(case.vertical_n, case.drag_n);
            one.force.torsion_moment_n_m = case.vertical_n * gear.half_track_m;
            one.moments_n_m[1] = case.drag_n * gear.half_track_m;
            loads.push(ground.load(GroundCase {
                title: format!("483 Hauptrad einseitig {}", ac.masses[case.mass].name),
                paragraph: "23.483",
                load_factor: 0.5 * case.load_factor,
                mass_case: Some(case.mass),
                reactions: vec![one],
                surface_lift_n: 0.0,
                alternatives: Some("23.483".into()),
            }));
        }
    }
    loads
}
