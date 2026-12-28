//! CS-23 / 14 CFR Part 23 (before Amdt. 23-64) LIMIT loads of the control
//! surfaces (§§ 23.391-23.459): air load on the surface, its chordwise and
//! spanwise distribution, inertia, loads parallel to the hinge line and
//! the control-system loads. Pure functions of numbers; the project
//! adapter is [`crate::project::control`].
//!
//! Method (docs/PROJECT.md, "Control surfaces"):
//!
//! * § 23.391: the control-surface loads occur in the flight conditions of
//!   §§ 23.331-23.351; the generator evaluates the surface in the
//!   conditions of its parent (wing manoeuvre/rolling/flap cases, every
//!   generated horizontal-tail case, the fin cases) plus the deflection
//!   conditions of §§ 23.441, 23.455 and 23.457.
//! * Magnitude: normal-force coefficient of the surface from thin-airfoil
//!   theory for a plate with a deflected flap ([`flap_normal_force_coefficient`]):
//!   angle of attack at the parent and surface deflection; no viscous
//!   reduction (conservative).
//! * Chordwise: the distribution of CS-23 Appendix A, A23.11(c)(1)(v):
//!   parabolic from three times the mean pressure at the hinge line to
//!   zero at the trailing edge, p(xi) = 3 w (1 - xi)^2; centre of pressure
//!   a quarter of the surface chord behind the hinge
//!   ([`PRESSURE_CENTER_CHORD_FRACTION`]). Appendix A itself is not used
//!   (its applicability A23.1 excludes, e.g., wing aspect ratios above 7).
//! * Spanwise: proportional to the surface chord (A23.11(c)(1)(i)).
//!
//! Sources: [CFR16] 14 CFR Part 23 (2016), §§ 23.391, 23.393, 23.395,
//! 23.397, 23.399, 23.345, 23.441, 23.455, 23.457, Appendix A (A23.11); CS-23
//! Amdt. 4 has the same paragraphs.

use crate::consts::{G0, PI};

// ---------------------------------------------------------------------------
// Constants of the code (requirements, not tuning values)
// ---------------------------------------------------------------------------

/// CS 23.393(b): loads parallel to the hinge line K W, K = 24 for vertical
/// surfaces [-] (W: weight of the movable surface).
pub const HINGE_PARALLEL_FACTOR_VERTICAL: f64 = 24.0;
/// CS 23.393(b): K = 12 for horizontal surfaces [-].
pub const HINGE_PARALLEL_FACTOR_HORIZONTAL: f64 = 12.0;
/// CS 23.395(a): the control system is designed for at least 125 % of the
/// computed hinge moments [-].
pub const CONTROL_SYSTEM_HINGE_MOMENT_FACTOR: f64 = 1.25;
/// CS 23.455(a)(2)(iii): at VD the aileron deflection produces at least
/// one third of the rate of roll of the full deflection at VA [-]. Applied
/// as one third of the deflection, as the wing rolling case (conservative
/// against the rate-of-roll scaling VA/(3 VD)).
pub const AILERON_VD_DEFLECTION_FRACTION: f64 = 1.0 / 3.0;
/// CS 23.441(a)(3) (2016 text): yaw angle of 15 degrees with the rudder
/// neutral [deg] (same value as [`super::cs23::FIN_SIDESLIP_DEG`]).
pub const RUDDER_SIDESLIP_DEG: f64 = super::cs23::FIN_SIDESLIP_DEG;
/// CS 23.345(d)(1): head-on gust of 25 ft/s EAS with the flaps fully
/// extended at VF [m/s]; combined with the slipstream of 75 % of the
/// maximum continuous power when a propeller is given
/// ([`crate::project::control::slipstream`]).
pub const FLAP_HEAD_ON_GUST_M_PER_S: f64 = 25.0 * crate::consts::M_PER_FT;

/// 14 CFR 23.399(a)(1) and (b) (= CS 23.399): with dual controls each
/// pilot force is at least 0.75 times the force obtained under 23.395,
/// for the pilots acting in opposition ((a), together with the 23.397(b)
/// minimum) and in the same direction ((b)) [-].
pub const DUAL_CONTROL_PILOT_FORCE_FRACTION: f64 = 0.75;
/// Number of pilots of a dual control system (23.399(b): their forces
/// add in the part of the system common to both) [-].
pub const DUAL_CONTROL_PILOTS: f64 = 2.0;

/// Pound-force [N] (exact definition 0.45359237 kg x g0).
pub const N_PER_LBF: f64 = 0.453_592_37 * G0;
/// CS 23.397(b): aileron, stick: maximum limit pilot force 67 lbf [N].
pub const PILOT_FORCE_AILERON_STICK_MAX_N: f64 = 67.0 * N_PER_LBF;
/// CS 23.397(b): aileron, stick: minimum 40 lbf [N].
pub const PILOT_FORCE_AILERON_STICK_MIN_N: f64 = 40.0 * N_PER_LBF;
/// CS 23.397(b): aileron, wheel: couple 50 D in-lbf, i.e. a rim force pair
/// of 50 lbf [N] (D = wheel diameter).
pub const PILOT_FORCE_AILERON_WHEEL_MAX_N: f64 = 50.0 * N_PER_LBF;
/// CS 23.397(b): aileron, wheel: minimum couple 40 D in-lbf (rim force
/// 40 lbf) [N].
pub const PILOT_FORCE_AILERON_WHEEL_MIN_N: f64 = 40.0 * N_PER_LBF;
/// CS 23.397(b): elevator, stick: maximum 167 lbf [N].
pub const PILOT_FORCE_ELEVATOR_STICK_MAX_N: f64 = 167.0 * N_PER_LBF;
/// CS 23.397(b): elevator, wheel (symmetrical): maximum 200 lbf [N].
pub const PILOT_FORCE_ELEVATOR_WHEEL_MAX_N: f64 = 200.0 * N_PER_LBF;
/// CS 23.397(b): elevator (stick and wheel): minimum 100 lbf [N].
pub const PILOT_FORCE_ELEVATOR_MIN_N: f64 = 100.0 * N_PER_LBF;
/// CS 23.397(b): rudder: maximum 200 lbf [N].
pub const PILOT_FORCE_RUDDER_MAX_N: f64 = 200.0 * N_PER_LBF;
/// CS 23.397(b): rudder: minimum 150 lbf [N].
pub const PILOT_FORCE_RUDDER_MIN_N: f64 = 150.0 * N_PER_LBF;

/// CS-23 Appendix A, A23.11(c)(1)(v): peak of the parabolic chordwise
/// distribution at the hinge line, in multiples of the mean surface
/// pressure [-] (p = 3 w (1 - xi)^2 has the mean w).
pub const PRESSURE_PEAK_FACTOR: f64 = 3.0;
/// Centre of pressure of the A23.11(c)(1)(v) distribution behind the
/// hinge line [fraction of the surface chord]: INT 3 (1 - xi)^2 xi dxi =
/// 1/4. Follows from [`PRESSURE_PEAK_FACTOR`]; it sets the hinge moments.
pub const PRESSURE_CENTER_CHORD_FRACTION: f64 = 0.25;

/// Terms of the Fourier series of the thin-airfoil flap load [-]. The
/// terms fall off as 1/n^2; 4000 terms leave a relative error below 1e-4
/// of the normal-force coefficient (unit test against the closed forms).
pub const THIN_AIRFOIL_SERIES_TERMS: usize = 4000;

// ---------------------------------------------------------------------------
// Formulas
// ---------------------------------------------------------------------------

/// Normal-force coefficient of the flap part of a thin plate (referred to
/// the flap chord) with the flap chord ratio `chord_ratio` E = c_f / c,
/// angle of attack `alpha_rad` and flap deflection `delta_rad` (trailing
/// edge down positive); positive = load towards the upper side.
///
/// Thin-airfoil theory (Glauert): camber slope -delta behind the hinge
/// x_h = 1 - E, cos(theta_h) = 2E - 1; A0 = alpha + delta (pi - theta_h)/pi,
/// An = 2 delta sin(n theta_h)/(n pi). Load on x > x_h per q c:
/// 2 A0 [(pi - theta_h) - sin theta_h] + A1 [(pi - theta_h) + sin(2 theta_h)/2]
/// + SUM_{n>=2} An [sin((n+1) theta_h)/(n+1) - sin((n-1) theta_h)/(n-1)].
/// Checks: E = 1 gives 2 pi (alpha + delta); E = 1/2, alpha = 0 gives
/// pi delta.
pub fn flap_normal_force_coefficient(chord_ratio: f64, alpha_rad: f64, delta_rad: f64) -> f64 {
    let e = chord_ratio.clamp(0.0, 1.0);
    if e <= 0.0 {
        return 0.0;
    }
    let theta = (2.0 * e - 1.0).acos();
    let rest = PI - theta;
    let a0 = alpha_rad + delta_rad * rest / PI;
    let a = |n: usize| 2.0 * delta_rad * (n as f64 * theta).sin() / (n as f64 * PI);
    let mut load = 2.0 * a0 * (rest - theta.sin()) + a(1) * (rest + 0.5 * (2.0 * theta).sin());
    for n in 2..=THIN_AIRFOIL_SERIES_TERMS {
        let nf = n as f64;
        load += a(n)
            * (((nf + 1.0) * theta).sin() / (nf + 1.0) - ((nf - 1.0) * theta).sin() / (nf - 1.0));
    }
    load / e
}

/// Flap effectiveness tau = d alpha_0 / d delta of thin-airfoil theory,
/// tau = 1 - (theta_h - sin theta_h)/pi [-]; converts an effective angle
/// tau delta (horizontal-tail cases) back to the deflection.
pub fn flap_effectiveness(chord_ratio: f64) -> f64 {
    let theta = (2.0 * chord_ratio.clamp(0.0, 1.0) - 1.0).acos();
    1.0 - (theta - theta.sin()) / PI
}

/// Aileron deflection at VC with the rate of roll of the full deflection
/// at VA (CS 23.455(a)(2)(ii)); steady roll p b/(2V) proportional to delta:
/// delta_C = delta_max VA / VC [deg]. None when VC <= VA (no case).
pub fn aileron_vc_deflection_deg(full_deg: f64, va_kmh: f64, vc_kmh: f64) -> Option<f64> {
    (vc_kmh > va_kmh).then(|| full_deg * va_kmh / vc_kmh)
}

/// Loads parallel to the hinge line K W (CS 23.393(b)) [N] of a surface
/// mass [kg].
pub fn hinge_parallel_load_n(mass_kg: f64, vertical: bool) -> f64 {
    let k = if vertical {
        HINGE_PARALLEL_FACTOR_VERTICAL
    } else {
        HINGE_PARALLEL_FACTOR_HORIZONTAL
    };
    k * mass_kg * G0
}

/// Limit pilot forces (maximum, minimum) of CS 23.397(b) [N] for a surface
/// kind and control; None where the table has no entry (flaps).
pub fn pilot_forces_n(
    kind: SurfaceKindCode,
    control: crate::project::model::PilotControlKind,
) -> Option<(f64, f64)> {
    use crate::project::model::PilotControlKind::*;
    match (kind, control) {
        (SurfaceKindCode::Aileron, Stick | Pedals) => Some((
            PILOT_FORCE_AILERON_STICK_MAX_N,
            PILOT_FORCE_AILERON_STICK_MIN_N,
        )),
        (SurfaceKindCode::Aileron, Wheel) => Some((
            PILOT_FORCE_AILERON_WHEEL_MAX_N,
            PILOT_FORCE_AILERON_WHEEL_MIN_N,
        )),
        (SurfaceKindCode::Elevator, Wheel) => {
            Some((PILOT_FORCE_ELEVATOR_WHEEL_MAX_N, PILOT_FORCE_ELEVATOR_MIN_N))
        }
        (SurfaceKindCode::Elevator, _) => {
            Some((PILOT_FORCE_ELEVATOR_STICK_MAX_N, PILOT_FORCE_ELEVATOR_MIN_N))
        }
        // ruddervator: the pedals are the rudder axis, stick and wheel the
        // elevator axis
        (SurfaceKindCode::Ruddervator, Pedals) => {
            Some((PILOT_FORCE_RUDDER_MAX_N, PILOT_FORCE_RUDDER_MIN_N))
        }
        (SurfaceKindCode::Ruddervator, Wheel) => {
            Some((PILOT_FORCE_ELEVATOR_WHEEL_MAX_N, PILOT_FORCE_ELEVATOR_MIN_N))
        }
        (SurfaceKindCode::Ruddervator, Stick) => {
            Some((PILOT_FORCE_ELEVATOR_STICK_MAX_N, PILOT_FORCE_ELEVATOR_MIN_N))
        }
        (SurfaceKindCode::Rudder, _) => Some((PILOT_FORCE_RUDDER_MAX_N, PILOT_FORCE_RUDDER_MIN_N)),
        (SurfaceKindCode::Flap, _) => None,
    }
}

/// Kind of a control surface (selects the paragraphs).
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, schemars::JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum SurfaceKindCode {
    /// Wing flap (§§ 23.345, 23.457).
    Flap,
    /// Aileron (§ 23.455).
    Aileron,
    /// Elevator (§§ 23.421-23.425 conditions).
    Elevator,
    /// Rudder (§§ 23.441, 23.443 conditions).
    Rudder,
    /// Ruddervator: control surface of a V-tail panel (elevator and
    /// rudder conditions, 23.427(c)).
    Ruddervator,
}

impl SurfaceKindCode {
    /// German label (GUI, listing).
    pub fn label(self) -> &'static str {
        match self {
            SurfaceKindCode::Flap => "Klappe",
            SurfaceKindCode::Aileron => "Querruder",
            SurfaceKindCode::Elevator => "Höhenruder",
            SurfaceKindCode::Rudder => "Seitenruder",
            SurfaceKindCode::Ruddervator => "V-Leitwerksruder",
        }
    }
}

/// Limit hinge moment of the control system (CS 23.395(a), 23.397(b))
/// [N m], from the largest computed hinge moment |H| and, with a pilot
/// control, the pilot forces (max, min) [N] times the gearing [m]:
/// 1.25 |H|, but not more than the maximum pilot force can produce and not
/// less than the minimum pilot force. Returns the design moment and which
/// rule governs.
pub fn control_system_hinge_moment(
    max_hinge_moment_n_m: f64,
    pilot: Option<((f64, f64), f64)>,
) -> (f64, ControlSystemRule) {
    let factored = CONTROL_SYSTEM_HINGE_MOMENT_FACTOR * max_hinge_moment_n_m.abs();
    match pilot {
        None => (factored, ControlSystemRule::HingeMoment125),
        Some(((max_n, min_n), gearing_m)) => {
            let (upper, lower) = (max_n * gearing_m.abs(), min_n * gearing_m.abs());
            if factored > upper {
                (upper, ControlSystemRule::PilotMaximum)
            } else if factored < lower {
                (lower, ControlSystemRule::PilotMinimum)
            } else {
                (factored, ControlSystemRule::HingeMoment125)
            }
        }
    }
}

/// Loads of a dual control system (14 CFR 23.399, pre-Amdt. 64 = CS
/// 23.399), from the 23.395 design hinge moment and the pilot control.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, schemars::JsonSchema)]
pub struct DualControlLoad {
    /// 23.399(a): force of each pilot, the pilots acting against each
    /// other [N]: the greater of 0.75 x the 23.395 force and the 23.397(b)
    /// minimum. It loads each pilot's control and the interconnection;
    /// the surface and the common part of the system carry nothing.
    pub opposing_pilot_force_n: f64,
    /// True when the 23.397(b) minimum sets the opposing force (23.399(a)(2)).
    pub opposing_minimum_governs: bool,
    /// The opposing force as a moment at the surface gearing [N m] (the
    /// load of each pilot's branch, expressed like the hinge moments).
    pub opposing_hinge_moment_n_m: f64,
    /// 23.399(b): force of each pilot, both acting in the same direction
    /// [N] (0.75 x the 23.395 force).
    pub same_direction_pilot_force_n: f64,
    /// 23.399(b): hinge moment of both pilots together on the common
    /// part of the system and the surface drive [N m] (2 x 0.75 = 1.5 x
    /// the 23.395 design moment).
    pub same_direction_hinge_moment_n_m: f64,
}

/// Dual control loads (23.399) for the 23.395 design hinge moment
/// `design_hinge_moment_n_m` [N m], the 23.397(b) minimum pilot force
/// `minimum_pilot_force_n` [N] and the gearing [m] (hinge moment per pilot
/// force). None for a zero gearing (no pilot force defined).
pub fn dual_control_loads(
    design_hinge_moment_n_m: f64,
    minimum_pilot_force_n: f64,
    gearing_m: f64,
) -> Option<DualControlLoad> {
    let gearing = gearing_m.abs();
    if gearing <= 0.0 || !gearing.is_finite() {
        return None;
    }
    let force_395 = design_hinge_moment_n_m.abs() / gearing;
    let fraction = DUAL_CONTROL_PILOT_FORCE_FRACTION * force_395;
    let opposing = fraction.max(minimum_pilot_force_n);
    Some(DualControlLoad {
        opposing_pilot_force_n: opposing,
        opposing_minimum_governs: minimum_pilot_force_n > fraction,
        opposing_hinge_moment_n_m: opposing * gearing,
        same_direction_pilot_force_n: fraction,
        same_direction_hinge_moment_n_m: DUAL_CONTROL_PILOTS * fraction * gearing,
    })
}

/// The rule that sets the control-system hinge moment.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, schemars::JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ControlSystemRule {
    /// 125 % of the computed hinge moment (CS 23.395(a)).
    HingeMoment125,
    /// Limited to the maximum pilot force (CS 23.395(a)(1), 23.397(b)).
    PilotMaximum,
    /// Raised to the minimum pilot force (CS 23.397(b)).
    PilotMinimum,
}

impl ControlSystemRule {
    /// Paragraph text (German report).
    pub fn label(self) -> &'static str {
        match self {
            ControlSystemRule::HingeMoment125 => "1.25 × Rudermoment (23.395(a))",
            ControlSystemRule::PilotMaximum => "max. Pilotenkraft (23.395(a)(1), 23.397(b))",
            ControlSystemRule::PilotMinimum => "min. Pilotenkraft (23.397(b))",
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tolerance::FLOAT_EXACT;

    /// Half of the last digit of 200 lbf written as 889.6443 N.
    const PRINTED_FORCE_N: f64 = 5e-5;

    #[test]
    fn thin_airfoil_closed_forms() {
        // whole chord: plate at alpha + delta, c_n = 2 pi (alpha + delta)
        let c = flap_normal_force_coefficient(1.0, 0.05, 0.03);
        assert!((c - 2.0 * PI * 0.08).abs() < FLOAT_EXACT);
        // E = 1/2, alpha = 0: c_nf = pi delta (A_n terms vanish)
        let c = flap_normal_force_coefficient(0.5, 0.0, 0.1);
        assert!((c / (PI * 0.1) - 1.0).abs() < FLOAT_EXACT, "{c}");
        // alpha only, E = 1/4: 2 [(pi - theta) - sin theta] / E,
        // theta = 120 deg -> 2 (pi/3 - sqrt(3)/2) / 0.25 = 1.449652
        let c = flap_normal_force_coefficient(0.25, 0.1, 0.0);
        let hand = 2.0 * (PI / 3.0 - 3f64.sqrt() / 2.0) / 0.25 * 0.1;
        assert!((c - hand).abs() < FLOAT_EXACT);
        // effectiveness: E = 1/2 -> 1 - (pi/2 - 1)/pi = 0.5 + 1/pi
        assert!((flap_effectiveness(0.5) - (0.5 + 1.0 / PI)).abs() < FLOAT_EXACT);
        assert!((flap_effectiveness(1.0) - 1.0).abs() < FLOAT_EXACT);
    }

    #[test]
    fn control_system_rules() {
        // 1.25 H inside the pilot range
        let pilot = Some(((300.0, 200.0), 0.5));
        assert_eq!(control_system_hinge_moment(100.0, pilot).0, 125.0);
        // above 300 * 0.5 = 150: pilot maximum
        assert_eq!(
            control_system_hinge_moment(-200.0, pilot),
            (150.0, ControlSystemRule::PilotMaximum)
        );
        // below 200 * 0.5 = 100: pilot minimum
        assert_eq!(
            control_system_hinge_moment(10.0, pilot),
            (100.0, ControlSystemRule::PilotMinimum)
        );
        assert_eq!(control_system_hinge_moment(10.0, None).0, 12.5);
        // 23.393: K W
        assert!((hinge_parallel_load_n(2.0, true) - 24.0 * 2.0 * G0).abs() < FLOAT_EXACT);
        // 23.455(a)(2)(ii)
        assert_eq!(aileron_vc_deflection_deg(15.0, 300.0, 400.0), Some(11.25));
        assert_eq!(aileron_vc_deflection_deg(15.0, 400.0, 400.0), None);
        assert!((PILOT_FORCE_RUDDER_MAX_N - 889.6443).abs() < PRINTED_FORCE_N);
    }

    #[test]
    fn dual_controls_23_399() {
        // design moment 150 N m at 0.5 m: 23.395 force 300 N
        let d = dual_control_loads(150.0, 200.0, 0.5).unwrap();
        // (a): max(0.75 * 300, 200) = 225 N, moment 112.5 N m
        assert_eq!(d.opposing_pilot_force_n, 225.0);
        assert!(!d.opposing_minimum_governs);
        assert_eq!(d.opposing_hinge_moment_n_m, 112.5);
        // (b): 225 N each, together 1.5 x 150 N m
        assert_eq!(d.same_direction_pilot_force_n, 225.0);
        assert_eq!(d.same_direction_hinge_moment_n_m, 225.0);
        // the 23.397(b) minimum governs (a) when 0.75 F is smaller
        let d = dual_control_loads(100.0, 200.0, 0.5).unwrap();
        assert_eq!(d.opposing_pilot_force_n, 200.0);
        assert!(d.opposing_minimum_governs);
        assert_eq!(d.same_direction_pilot_force_n, 150.0);
        assert!(dual_control_loads(100.0, 200.0, 0.0).is_none());
    }
}
