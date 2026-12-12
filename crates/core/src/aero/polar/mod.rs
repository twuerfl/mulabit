//! Section characteristics from the profile contour. They tune the vortex
//! lattice ([`super::lattice`]) with the viscous section.
//!
//! **Exchangeable solver:** everything the rest of the program sees is
//! made here from one question to a [`SectionSolver`]: lift, moment and
//! pressures of a contour, with or without a deflected control surface, at
//! angles of attack, Reynolds and Mach number. [`solver`] is the only switch
//! point; a new solver implements the trait in its own file and has to pass
//! the tests of this module, which hold it against wind-tunnel data.
//!
//! **Mach number:** the solver answers for the real flow at the Mach number.
//! The lattice applies the Prandtl-Glauert rule itself and gets the slope
//! freed from it, [`SectionPolar::lattice_lift_slope_per_rad`]; so the
//! influence of the section solver counts, and counts once. The influence of
//! the fuselage is not a matter of the section.
//!
//! **Accuracy** of the present solver, [`panel`]: lift slope 4 to 6 % high,
//! zero-lift angle within 0.6 deg, moment within 0.015, neutral point within
//! 0.007 c, plain flap: lift 14 % high, hinge moment by the deflection within
//! 5 %, by the angle of attack only a third of the measured (small) value.
//! From about 20 deg of deflection on the result is marked not reliable. The
//! maximum lift is not offered here.

pub mod cache;
pub mod fowler;
pub mod panel;

use crate::consts::{DEG_TO_RAD, PI};

/// Range of the angle of attack for the straight lines [deg]: the linear
/// part of the usual sections, steps of one degree.
const FIT_ANGLES_DEG: std::ops::RangeInclusive<i32> = -4..=8;
/// Fewest reliable angles for the lines [-]: more than half of them.
const MIN_FIT_ANGLES: usize = 7;

/// Range of the angle of attack for the lines of a section with an extended
/// flap [deg]: its linear part ends earlier than that of the clean section.
const SPLIT_ANGLES_DEG: std::ops::RangeInclusive<i32> = -4..=4;
/// Fewest reliable angles for the lines of a section with an extended flap
/// [-]: more than half of them.
const MIN_SPLIT_ANGLES: usize = 5;

/// Angles of attack at which the hinge moment of the angle of attack is
/// taken [deg]: +- this value.
const HINGE_MOMENT_ANGLE_DEG: f64 = 3.0;

/// The results are rounded to this step [-]: a solver that iterates turns
/// last bits that differ between computers into differences up to about 6e-5
/// of a lift coefficient (seen with the contour disturbed by 1e-14).
const RESULT_STEP: f64 = 1e-4;

/// Fewest points of a contour [-].
const MIN_POINTS: usize = 10;

/// Pressure coefficients of one side: (x [chord], c_p), x rising.
pub type Side = Vec<(f64, f64)>;

/// Profile contour with the chord 1: from the trailing edge over the upper
/// side to the leading edge and back along the lower side.
#[derive(Clone, Debug, PartialEq)]
pub struct Contour(Vec<[f64; 2]>);

impl Contour {
    pub fn new(points: Vec<[f64; 2]>) -> Result<Contour, PolarError> {
        if points.len() < MIN_POINTS {
            return Err(PolarError("contour with too few points".into()));
        }
        if points.iter().flatten().any(|v| !v.is_finite()) {
            return Err(PolarError("contour with a value that is no number".into()));
        }
        Ok(Contour(points))
    }

    /// The contour upside down, in the same order of the points round it.
    pub fn inverted(&self) -> Option<Contour> {
        let points = self.0.iter().rev().map(|p| [p[0], -p[1]]);
        Contour::new(points.collect()).ok()
    }

    pub fn points(&self) -> &[[f64; 2]] {
        &self.0
    }
}

/// State of the flow.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Flow {
    /// With the chord of the section [-].
    pub reynolds: f64,
    /// Free stream [-], 0 to below 1.
    pub mach: f64,
}

impl Flow {
    /// Prandtl-Glauert factor sqrt(1 - M^2).
    pub fn beta(&self) -> f64 {
        (1.0 - self.mach * self.mach).sqrt()
    }

    fn check(&self) -> Result<(), PolarError> {
        if self.reynolds.is_finite() && self.reynolds > 0.0 && (0.0..1.0).contains(&self.mach) {
            return Ok(());
        }
        Err(PolarError("Reynolds or Mach number out of range".into()))
    }
}

/// A deflected plain control surface or flap, gap sealed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Flap {
    /// Hinge line [chord fraction].
    pub hinge: f64,
    /// Trailing edge down positive [rad].
    pub deflection_rad: f64,
}

/// A section at one angle of attack, viscous, in the flow asked for.
#[derive(Clone, Debug, PartialEq)]
pub struct SectionState {
    pub lift_coefficient: f64,
    /// About the point at a quarter of the chord, nose up positive.
    pub moment_coefficient: f64,
    /// Friction and pressure drag, free transition [-]. For display: not held
    /// against wind-tunnel data here and not used in the loads.
    pub drag_coefficient: f64,
    pub upper: Side,
    pub lower: Side,
    /// False: not converged or outside the validity of the solver.
    pub reliable: bool,
}

/// What a section solver has to answer.
pub trait SectionSolver: Send + Sync {
    /// Name and version for the reports.
    fn name(&self) -> &'static str;

    /// The section at every angle of attack `alpha_deg` (against the x axis
    /// of the undeflected contour), in their order. The coefficients belong
    /// to the compressible flow at `flow.mach` and to the chord of the
    /// undeflected contour.
    fn analyze(
        &self,
        contour: &Contour,
        flap: Option<Flap>,
        alpha_deg: &[f64],
        flow: Flow,
    ) -> Result<Vec<SectionState>, PolarError>;

    /// A section of several elements (main element and flap, each closed
    /// like a [`Contour`], in the frame of the retracted section with the
    /// chord 1) at every angle `alpha_deg`. The coefficients belong to the
    /// retracted chord and its quarter point; every angle is solved on its
    /// own, as in [`SectionSolver::analyze`]. The pressures are those of the
    /// first element.
    fn analyze_elements(
        &self,
        elements: &[Contour],
        alpha_deg: &[f64],
        flow: Flow,
    ) -> Result<Vec<SectionState>, PolarError>;
}

/// The solver of the program (the switch point).
pub fn solver() -> &'static dyn SectionSolver {
    &panel::PanelMethod
}

/// Linear characteristics of a section.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SectionPolar {
    /// dc_l/dalpha at the Mach number [1/rad].
    pub lift_slope_per_rad: f64,
    /// The slope without the Prandtl-Glauert rule, the value of a strip of
    /// the lattice [1/rad].
    pub lattice_lift_slope_per_rad: f64,
    /// Angle of attack without lift [rad], against the chord line of the
    /// contour as entered.
    pub zero_lift_angle_rad: f64,
    /// Pitching moment coefficient without lift, nose up positive [-].
    pub moment_coefficient: f64,
    /// Point of action of the added lift [chord fraction].
    pub neutral_point_fraction: f64,
    /// All angles used for the lines are reliable.
    pub reliable: bool,
}

/// Characteristics of a plain control surface without gap and balance, per
/// radian; the mean of both directions at the deflection asked for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FlapPolar {
    /// dc_l/ddelta [1/rad].
    pub lift_slope_per_rad: f64,
    /// dc_m/ddelta about the quarter chord [1/rad].
    pub moment_slope_per_rad: f64,
    /// Hinge-moment coefficient per deflection and per angle of attack
    /// [1/rad], based on the chord of the surface, trailing edge down
    /// positive.
    pub hinge_moment_slope_per_rad: f64,
    pub hinge_moment_incidence_slope_per_rad: f64,
    /// All states used are reliable.
    pub reliable: bool,
}

/// Why there is no polar.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PolarError(pub String);

impl std::fmt::Display for PolarError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

fn rounded(value: f64) -> f64 {
    (value / RESULT_STEP).round() * RESULT_STEP
}

/// Slope and value at zero of the least-squares line through the points.
fn line(points: &[(f64, f64)]) -> (f64, f64) {
    let n = points.len() as f64;
    let mean = |f: &dyn Fn(&(f64, f64)) -> f64| points.iter().map(f).sum::<f64>() / n;
    let (x, y) = (mean(&|p| p.0), mean(&|p| p.1));
    let slope = mean(&|p| (p.0 - x) * (p.1 - y)) / mean(&|p| (p.0 - x).powi(2));
    (slope, y - slope * x)
}

/// Characteristics of a section.
pub fn section_polar(
    solver: &dyn SectionSolver,
    contour: &Contour,
    flow: Flow,
) -> Result<SectionPolar, PolarError> {
    flow.check()?;
    let angles: Vec<f64> = FIT_ANGLES_DEG.map(f64::from).collect();
    let states = cache::coefficients(solver, contour, None, &angles, flow)?;
    // an angle without a reliable state would bend the line; without enough
    // others it counts and the result is marked
    let reliable = states.iter().filter(|s| s.reliable).count() >= MIN_FIT_ANGLES;
    let used: Vec<_> = angles
        .iter()
        .zip(&states)
        .filter(|(_, s)| s.reliable || !reliable)
        .collect();
    let lift: Vec<_> = used
        .iter()
        .map(|(a, s)| (*a * DEG_TO_RAD, s.lift_coefficient))
        .collect();
    let moment: Vec<_> = used
        .iter()
        .map(|(_, s)| (s.lift_coefficient, s.moment_coefficient))
        .collect();
    let (slope, lift_at_zero) = line(&lift);
    let (arm, moment_coefficient) = line(&moment);
    if !(slope.is_finite() && slope > 0.0 && arm.is_finite()) {
        return Err(PolarError("no lift curve".into()));
    }
    Ok(SectionPolar {
        lift_slope_per_rad: rounded(slope),
        lattice_lift_slope_per_rad: rounded(slope * flow.beta()),
        zero_lift_angle_rad: rounded(-lift_at_zero / slope),
        moment_coefficient: rounded(moment_coefficient),
        neutral_point_fraction: rounded(0.25 - arm),
        reliable,
    })
}

/// Lift and moment of a section of several elements (main element and
/// extended flap) at zero angle of attack, against the retracted chord.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SplitPolar {
    /// dc_l/dalpha at the Mach number [1/rad].
    pub lift_slope_per_rad: f64,
    /// c_l at zero angle of attack [-].
    pub lift_coefficient: f64,
    /// c_m about the quarter of the retracted chord at zero angle of attack,
    /// nose up positive [-].
    pub moment_coefficient: f64,
    /// False: too few reliable states (they are used all the same).
    pub reliable: bool,
}

/// Lines through lift and moment of a section of several elements over the
/// angles [`SPLIT_ANGLES_DEG`].
pub fn split_polar(
    solver: &dyn SectionSolver,
    elements: &[Contour],
    flow: Flow,
) -> Result<SplitPolar, PolarError> {
    flow.check()?;
    let angles: Vec<f64> = SPLIT_ANGLES_DEG.map(f64::from).collect();
    let states = cache::element_coefficients(solver, elements, &angles, flow)?;
    let reliable = states.iter().filter(|s| s.reliable).count() >= MIN_SPLIT_ANGLES;
    let used: Vec<_> = angles
        .iter()
        .zip(&states)
        .filter(|(_, s)| s.reliable || !reliable)
        .filter(|(_, s)| s.lift_coefficient.is_finite() && s.moment_coefficient.is_finite())
        .collect();
    if used.len() < 2 {
        return Err(PolarError("no converged angle of attack".into()));
    }
    let of = |f: &dyn Fn(&cache::Coefficients) -> f64| -> Vec<(f64, f64)> {
        used.iter().map(|(a, s)| (*a * DEG_TO_RAD, f(s))).collect()
    };
    let (slope, lift) = line(&of(&|s| s.lift_coefficient));
    let (_, moment) = line(&of(&|s| s.moment_coefficient));
    if !(slope.is_finite() && slope > 0.0 && moment.is_finite()) {
        return Err(PolarError("no lift curve".into()));
    }
    Ok(SplitPolar {
        lift_slope_per_rad: rounded(slope),
        lift_coefficient: rounded(lift),
        moment_coefficient: rounded(moment),
        reliable,
    })
}

/// Hinge-moment coefficient of the pressures behind the hinge line, based on
/// the chord behind it; linear between the points, equal pressures at the
/// trailing edge.
fn hinge_moment(state: &SectionState, hinge: f64) -> f64 {
    let moment = |side: &Side| -> f64 {
        let last = state.upper.last().zip(state.lower.last());
        let end = last.map_or(0.0, |(u, l)| 0.5 * (u.1 + l.1));
        let mut points: Side = side.iter().copied().filter(|p| p.0 < 1.0).collect();
        points.push((1.0, end));
        let around = points
            .windows(2)
            .find(|w| w[0].0 <= hinge && hinge < w[1].0);
        let Some((a, b)) = around.map(|w| (w[0], w[1])) else {
            return 0.0;
        };
        let at_hinge = a.1 + (b.1 - a.1) * (hinge - a.0) / (b.0 - a.0);
        points.retain(|p| p.0 > hinge);
        points.insert(0, (hinge, at_hinge));
        points
            .windows(2)
            .map(|w| {
                let f = |p: (f64, f64)| p.1 * (p.0 - hinge);
                0.5 * (f(w[0]) + f(w[1])) * (w[1].0 - w[0].0)
            })
            .sum()
    };
    (moment(&state.upper) - moment(&state.lower)) / (1.0 - hinge).powi(2)
}

/// Characteristics of the control surface `flap` at its deflection (> 0).
pub fn flap_polar(
    solver: &dyn SectionSolver,
    contour: &Contour,
    flap: Flap,
    flow: Flow,
) -> Result<FlapPolar, PolarError> {
    flow.check()?;
    let Flap {
        hinge,
        deflection_rad,
    } = flap;
    if !(hinge > 0.0 && hinge < 1.0 && deflection_rad > 0.0 && deflection_rad < 0.5 * PI) {
        return Err(PolarError("hinge line or deflection out of range".into()));
    }
    let at = |deflection_rad: f64, alpha_deg: f64| -> Result<SectionState, PolarError> {
        let flap = (deflection_rad != 0.0).then_some(Flap {
            hinge,
            deflection_rad,
        });
        solver
            .analyze(contour, flap, &[alpha_deg], flow)?
            .pop()
            .ok_or_else(|| PolarError("no result of the solver".into()))
    };
    let (down, up) = (at(deflection_rad, 0.0)?, at(-deflection_rad, 0.0)?);
    let (high, low) = (
        at(0.0, HINGE_MOMENT_ANGLE_DEG)?,
        at(0.0, -HINGE_MOMENT_ANGLE_DEG)?,
    );
    let slope = |f: &dyn Fn(&SectionState) -> f64,
                 a: &SectionState,
                 b: &SectionState,
                 step: f64| { rounded((f(a) - f(b)) / (2.0 * step)) };
    let moment = |s: &SectionState| hinge_moment(s, hinge);
    Ok(FlapPolar {
        lift_slope_per_rad: slope(&|s| s.lift_coefficient, &down, &up, deflection_rad),
        moment_slope_per_rad: slope(&|s| s.moment_coefficient, &down, &up, deflection_rad),
        hinge_moment_slope_per_rad: slope(&moment, &down, &up, deflection_rad),
        hinge_moment_incidence_slope_per_rad: slope(
            &moment,
            &high,
            &low,
            HINGE_MOMENT_ANGLE_DEG * DEG_TO_RAD,
        ),
        reliable: [&down, &up, &high, &low].iter().all(|s| s.reliable),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flow(reynolds: f64, mach: f64) -> Flow {
        Flow { reynolds, mach }
    }

    fn flap(hinge: f64, degrees: f64) -> Flap {
        Flap {
            hinge,
            deflection_rad: degrees * DEG_TO_RAD,
        }
    }

    /// Section with the thickness `t` of the 4-digit series on a camber
    /// line (ordinate, slope).
    fn contour(t: f64, camber: impl Fn(f64) -> (f64, f64)) -> Contour {
        const N: usize = 100;
        let point = |x: f64, side: f64| {
            let half = 5.0
                * t
                * (0.2969 * x.sqrt() - 0.126 * x - 0.3516 * x * x + 0.2843 * x.powi(3)
                    - 0.1015 * x.powi(4));
            let (y, slope) = camber(x);
            let angle = slope.atan();
            [x - side * half * angle.sin(), y + side * half * angle.cos()]
        };
        let x = |k: usize| 0.5 * (1.0 - (PI * k as f64 / N as f64).cos());
        let points = (0..=N)
            .rev()
            .map(|k| point(x(k), 1.0))
            .chain((1..=N).map(|k| point(x(k), -1.0)))
            .collect();
        Contour::new(points).unwrap()
    }

    /// Camber m at 0.4 c (4-digit series).
    fn four_digit(m: f64) -> impl Fn(f64) -> (f64, f64) {
        move |x| {
            let p = 0.4;
            let d: f64 = if x < p { p } else { 1.0 - p };
            let y = if x < p {
                2.0 * p * x - x * x
            } else {
                1.0 - 2.0 * p + 2.0 * p * x - x * x
            };
            (m / (d * d) * y, 2.0 * m / (d * d) * (p - x))
        }
    }

    /// Mean line 230.
    fn line_230(x: f64) -> (f64, f64) {
        let (r, k) = (0.2025f64, 15.957);
        if x < r {
            let y = x.powi(3) - 3.0 * r * x * x + r * r * (3.0 - r) * x;
            (
                k / 6.0 * y,
                k / 6.0 * (3.0 * x * x - 6.0 * r * x + r * r * (3.0 - r)),
            )
        } else {
            (k * r.powi(3) / 6.0 * (1.0 - x), -k * r.powi(3) / 6.0)
        }
    }

    /// NACA Report 824 (Abbott, von Doenhoff, Stivers 1945), pp. 136, 141
    /// and 147, Re = 5.7 to 6 million, smooth: read off the charts (slope to
    /// +-0.003/deg, angle to +-0.2 deg, moment to +-0.005), the position of
    /// the aerodynamic centre as printed.
    #[test]
    fn sections_of_naca_report_824() {
        let cases = [
            (
                "2412",
                contour(0.12, four_digit(0.02)),
                0.104,
                -2.1,
                -0.050,
                0.243,
            ),
            (
                "4412",
                contour(0.12, four_digit(0.04)),
                0.104,
                -3.9,
                -0.093,
                0.246,
            ),
            ("23015", contour(0.15, line_230), 0.105, -1.1, -0.006, 0.239),
        ];
        for (name, contour, slope, zero, moment, center) in cases {
            let p = section_polar(solver(), &contour, flow(6e6, 0.0)).unwrap();
            let per_degree = p.lift_slope_per_rad * DEG_TO_RAD;
            let ratio = per_degree / slope;
            assert!((1.0..1.09).contains(&ratio), "{name} {per_degree}");
            let angle = p.zero_lift_angle_rad / DEG_TO_RAD;
            assert!((angle - zero).abs() < 0.65, "{name} {angle}");
            assert!(
                (p.moment_coefficient - moment).abs() < 0.015,
                "{name} {p:?}"
            );
            assert!(
                (p.neutral_point_fraction - center).abs() < 0.013,
                "{name} {p:?}"
            );
            assert!(p.reliable, "{name} {p:?}");
        }
    }

    /// NACA ARR L5F06, table IV: 0.20 c plain flap with sealed gap on the
    /// NACA 0009, slopes per degree at zero: c_l,delta 0.052, c_h,delta
    /// -0.0122, c_h,alpha -0.0050, dc_m/dc_l of the flap -0.206. The
    /// Reynolds number of that tunnel is taken as 2.76 million.
    #[test]
    fn plain_flap_of_naca_arr_l5f06() {
        let contour = contour(0.09, |_| (0.0, 0.0));
        let f = flap_polar(solver(), &contour, flap(0.8, 5.0), flow(2.76e6, 0.0)).unwrap();
        let per_degree = |v: f64| v * DEG_TO_RAD;
        let lift = per_degree(f.lift_slope_per_rad) / 0.052;
        assert!((1.0..1.15).contains(&lift), "{lift}");
        let hinge = per_degree(f.hinge_moment_slope_per_rad) / -0.0122;
        assert!((hinge - 1.0).abs() < 0.05, "{hinge}");
        let incidence = per_degree(f.hinge_moment_incidence_slope_per_rad);
        assert!((-0.0050..-0.0010).contains(&incidence), "{incidence}");
        let arm = f.moment_slope_per_rad / f.lift_slope_per_rad;
        assert!((arm + 0.206).abs() < 0.03, "{arm}");
        // large deflections separate: less lift per angle
        let large = flap_polar(solver(), &contour, flap(0.8, 25.0), flow(2.76e6, 0.0)).unwrap();
        assert!(large.lift_slope_per_rad < 0.9 * f.lift_slope_per_rad);
        assert!(f.reliable && !large.reliable);
    }

    #[test]
    fn wrong_input_is_an_error() {
        assert!(Contour::new(Vec::new()).is_err());
        assert!(Contour::new(vec![[0.0, f64::NAN]; 30]).is_err());
        let c = contour(0.12, |_| (0.0, 0.0));
        assert!(flap_polar(solver(), &c, flap(1.2, 5.0), flow(1e6, 0.0)).is_err());
        assert!(flap_polar(solver(), &c, flap(0.8, 0.0), flow(1e6, 0.0)).is_err());
        for wrong in [flow(0.0, 0.0), flow(1e6, 1.0), flow(1e6, f64::NAN)] {
            assert!(section_polar(solver(), &c, wrong).is_err());
            assert!(flap_polar(solver(), &c, flap(0.8, 5.0), wrong).is_err());
        }
    }

    /// Thin airfoil without viscosity: shows what a solver has to provide
    /// and checks polar, flap and hinge moment apart from any solver.
    struct ThinAirfoil;

    impl SectionSolver for ThinAirfoil {
        fn name(&self) -> &'static str {
            "flat plate"
        }

        fn analyze(
            &self,
            _: &Contour,
            _: Option<Flap>,
            alpha_deg: &[f64],
            _: Flow,
        ) -> Result<Vec<SectionState>, PolarError> {
            let state = |alpha: f64| {
                // dc_p = 4 alpha sqrt((1 - x)/x), half on each side
                let side = |sign: f64| -> Side {
                    (0..400)
                        .map(|k| (k as f64 + 0.5) / 400.0)
                        .map(|x| (x, -sign * 2.0 * alpha * ((1.0 - x) / x).sqrt()))
                        .collect()
                };
                SectionState {
                    lift_coefficient: 2.0 * PI * alpha,
                    moment_coefficient: 0.0,
                    drag_coefficient: 0.0,
                    upper: side(1.0),
                    lower: side(-1.0),
                    reliable: true,
                }
            };
            Ok(alpha_deg.iter().map(|a| state(a * DEG_TO_RAD)).collect())
        }

        fn analyze_elements(
            &self,
            _: &[Contour],
            _: &[f64],
            _: Flow,
        ) -> Result<Vec<SectionState>, PolarError> {
            Err(PolarError("a flat plate has one element".into()))
        }
    }

    /// Flat plate: c_h = -4 alpha / E^2 times the integral of
    /// sqrt((1 - x)/x) (x - h) from h to 1 (E = 1 - h).
    #[test]
    fn any_solver_can_take_the_place() {
        let plate = contour(0.1, |_| (0.0, 0.0));
        let p = section_polar(&ThinAirfoil, &plate, flow(1e6, 0.0)).unwrap();
        assert!((p.lift_slope_per_rad - 2.0 * PI).abs() < RESULT_STEP);
        assert!((p.neutral_point_fraction - 0.25).abs() < RESULT_STEP);
        let f = flap_polar(&ThinAirfoil, &plate, flap(0.8, 5.0), flow(1e6, 0.0)).unwrap();
        let steps = 200_000;
        let exact: f64 = (0..steps)
            .map(|k| 0.8 + 0.2 * (k as f64 + 0.5) / steps as f64)
            .map(|x| -4.0 * ((1.0 - x) / x).sqrt() * (x - 0.8))
            .sum::<f64>()
            * 0.2
            / steps as f64
            / 0.04;
        assert!((f.hinge_moment_incidence_slope_per_rad / exact - 1.0).abs() < 0.01);
    }

    /// The present solver follows the Prandtl-Glauert rule: every coefficient
    /// grows by 1/beta, and the lattice gets the slope of M = 0.
    #[test]
    fn mach_number_counts_once() {
        let c = contour(0.12, four_digit(0.02));
        let (still, fast) = (flow(6e6, 0.0), flow(6e6, 0.5));
        let near = |a: f64, b: f64| assert!((a - b).abs() < 2.0 * RESULT_STEP, "{a} {b}");
        let [a, b] = [still, fast].map(|f| section_polar(solver(), &c, f).unwrap());
        near(b.lift_slope_per_rad * fast.beta(), a.lift_slope_per_rad);
        near(b.lattice_lift_slope_per_rad, a.lift_slope_per_rad);
        near(b.moment_coefficient * fast.beta(), a.moment_coefficient);
        near(b.zero_lift_angle_rad, a.zero_lift_angle_rad);
        let [a, b] = [still, fast].map(|f| flap_polar(solver(), &c, flap(0.75, 10.0), f).unwrap());
        near(b.lift_slope_per_rad * fast.beta(), a.lift_slope_per_rad);
        near(
            b.hinge_moment_slope_per_rad * fast.beta(),
            a.hinge_moment_slope_per_rad,
        );
        let limit = section_polar(solver(), &c, flow(6e6, 0.75)).unwrap();
        assert!(a.reliable && b.reliable && !limit.reliable);
    }
}
