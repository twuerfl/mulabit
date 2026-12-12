//! Propeller by blade elements and momentum theory (docs/PROJECT.md
//! "Propeller"): thrust, power and blade angle over the speed for a fixed
//! or a constant-speed propeller.
//!
//! Every blade element at the inflow angle phi balances the momentum of its
//! annulus (Glauert; one unknown per element as by Ning 2021, valid down to
//! V = 0): with the solidity s = B c / (2 pi r) and Prandtl's tip factor F
//!
//!   W sin phi = V + W s c_n / (4 F sin phi),
//!   W cos phi = Omega r - W s c_t / (4 F sin phi).
//!
//! Section: straight lift curve up to the largest lift, beyond it the
//! continuation of Viterna and Corrigan, on the inner blade raised by the
//! rotation (Snel). Incompressible; checked against the propeller tests of
//! NACA Report 640.

use crate::project::model::{BladeStation, PitchControl, PropellerModelInput};
use std::f64::consts::{FRAC_PI_2, PI};

/// Blade 5868-9 of NACA Report 640, figure 2 (read from the curves), pitch
/// at the setting of 15 deg: the form used without `blade_stations`.
const STANDARD_BLADE: [BladeStation; 10] = [
    station(0.20, 0.0377, 1.000, 0.450),
    station(0.30, 0.0548, 0.370, 0.570),
    station(0.35, 0.0620, 0.245, 0.620),
    station(0.40, 0.0697, 0.185, 0.640),
    station(0.50, 0.0760, 0.119, 0.638),
    station(0.60, 0.0740, 0.101, 0.632),
    station(0.70, 0.0655, 0.093, 0.631),
    station(0.80, 0.0556, 0.087, 0.632),
    station(0.90, 0.0450, 0.083, 0.638),
    station(0.95, 0.0367, 0.082, 0.640),
];

const fn station(radius: f64, chord: f64, thickness: f64, pitch: f64) -> BladeStation {
    BladeStation {
        radius_ratio: radius,
        chord_diameter_ratio: chord,
        thickness_ratio: thickness,
        pitch_diameter_ratio: pitch,
    }
}

/// Radius of the blade angle and of the chord that name a blade [r/R].
pub const REFERENCE_RADIUS: f64 = 0.75;
/// Zero-lift angle of a Clark Y section against its flat lower side [deg]
/// at the thickness [`CLARK_Y_THICKNESS`]; proportional to the thickness,
/// as the camber of a flat-bottomed section is.
const ZERO_LIFT_DEG: f64 = -5.5;
const CLARK_Y_THICKNESS: f64 = 0.117;
/// Thickest section with a camber of its own (thicker: shank) [-].
const THICKEST_CAMBERED: f64 = 0.15;
/// Lift slope of the section [1/rad].
const LIFT_SLOPE: f64 = 5.7;
/// Largest lift of the section [-], and that of the lower side.
const LARGEST_LIFT: f64 = 1.4;
const LARGEST_NEGATIVE_LIFT: f64 = 0.8;
/// Section drag c_d = c_d0 + k (c_l - c_l0)^2 of a Clark Y section [-].
const LEAST_DRAG: f64 = 0.008;
const DRAG_RISE: f64 = 0.010;
const LEAST_DRAG_LIFT: f64 = 0.4;
/// Drag at the largest lift [-], reached over the last [`SOFT_STALL_DEG`].
const STALL_DRAG: f64 = 0.05;
const SOFT_STALL_DEG: f64 = 4.0;
/// Normal force of the blade across the flow [-] (Viterna and Corrigan:
/// 1.11 + 0.018 aspect ratio, for an aspect ratio of about 10).
const BROADSIDE_DRAG: f64 = 1.3;
/// Snel's rise of the lift of a rotating stalled section: this times
/// (c/r)^2 of the way to the unstalled lift [-].
const ROTATION: f64 = 3.0;
/// Blade elements [-]; twice as many change thrust and power by less than
/// 1 %.
const ELEMENTS: usize = 24;
/// Bisections of the inflow angle, the blade angle and the speed [-].
const BISECTIONS: usize = 40;
/// Steps of the table over the blade angle [deg] and the advance ratio.
const ANGLE_STEP_DEG: f64 = 1.0;
const ADVANCE_STEP: f64 = 0.05;

/// Thrust and power coefficients C_T = T/(rho n^2 D^4), C_P = P/(rho n^3 D^5).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Coefficients {
    pub thrust: f64,
    pub power: f64,
}

/// Lift and drag of a section at the angle `alpha` against its lower side
/// [rad]; `chord_radius`: c/r.
fn section(alpha: f64, thickness: f64, chord_radius: f64) -> (f64, f64) {
    let zero = ZERO_LIFT_DEG.to_radians() * thickness.min(THICKEST_CAMBERED) / CLARK_Y_THICKNESS;
    let stall = zero + LARGEST_LIFT / LIFT_SLOPE;
    let negative_stall = zero - LARGEST_NEGATIVE_LIFT / LIFT_SLOPE;
    // continuation from (lift, STALL_DRAG) at `at` to the plate across the
    // flow
    let separated = |angle: f64, lift: f64, at: f64| {
        let a = 0.5 * BROADSIDE_DRAG;
        let b = (lift - a * (2.0 * at).sin()) * at.sin() / at.cos().powi(2);
        let c = (STALL_DRAG - BROADSIDE_DRAG * at.sin().powi(2)) / at.cos();
        (
            a * (2.0 * angle).sin() + b * angle.cos().powi(2) / angle.sin(),
            BROADSIDE_DRAG * angle.sin().powi(2) + c * angle.cos(),
        )
    };
    if alpha > stall {
        let (lift, drag) = separated(alpha, LARGEST_LIFT, stall);
        let unstalled = 2.0 * PI * (alpha - zero).sin();
        let rise = (ROTATION * chord_radius * chord_radius).min(1.0)
            * alpha.cos().powi(2)
            * (unstalled - lift).max(0.0);
        // the added force stands on the chord
        (lift + rise, drag + rise * alpha.tan())
    } else if alpha < negative_stall && alpha < 0.0 {
        let at = (-negative_stall).max(0.02);
        let (lift, drag) = separated((-alpha).max(at), LARGEST_NEGATIVE_LIFT, at);
        (-lift, drag)
    } else {
        let lift = LIFT_SLOPE * (alpha - zero);
        let form = 1.0 + 2.0 * thickness.min(0.3) + 60.0 * thickness.min(0.3).powi(4);
        let reference = 1.0 + 2.0 * CLARK_Y_THICKNESS;
        let drag = LEAST_DRAG * form / reference + DRAG_RISE * (lift - LEAST_DRAG_LIFT).powi(2);
        let soft = SOFT_STALL_DEG.to_radians();
        let near = ((alpha - stall + soft) / soft).max(0.0).powi(2);
        (lift, drag + (STALL_DRAG - drag).max(0.0) * near)
    }
}

/// One blade element: radius, chord over the diameter, thickness ratio and
/// blade angle at the setting 0 of the reference radius [rad].
struct Element {
    radius: f64,
    width: f64,
    chord: f64,
    thickness: f64,
    twist: f64,
}

/// The blades of a propeller.
pub struct Blades {
    count: f64,
    elements: Vec<Element>,
}

impl Blades {
    /// The entered stations, else the standard blade; the chord scaled to
    /// `chord_ratio` (chord at 0.75 R over the diameter) if given.
    pub fn new(count: u32, stations: &[BladeStation], chord_ratio: Option<f64>) -> Blades {
        let stations = if stations.is_empty() {
            &STANDARD_BLADE[..]
        } else {
            stations
        };
        let at = |x: f64, value: fn(&BladeStation) -> f64| {
            let last = stations.len() - 1;
            let k = stations
                .partition_point(|s| s.radius_ratio < x)
                .clamp(1, last);
            let (a, b) = (&stations[k - 1], &stations[k]);
            let t = (x - a.radius_ratio) / (b.radius_ratio - a.radius_ratio);
            value(a) + t * (value(b) - value(a))
        };
        let chord = |x: f64| at(x, |s| s.chord_diameter_ratio).max(0.0);
        let angle = |x: f64| (at(x, |s| s.pitch_diameter_ratio) / (PI * x)).atan();
        let scale = chord_ratio.map_or(1.0, |c| c / chord(REFERENCE_RADIUS));
        let root = stations[0].radius_ratio;
        let width = (1.0 - root) / ELEMENTS as f64;
        let elements = (0..ELEMENTS)
            .map(|k| {
                let radius = root + (k as f64 + 0.5) * width;
                Element {
                    radius,
                    width,
                    chord: scale * chord(radius),
                    thickness: at(radius, |s| s.thickness_ratio).max(0.0),
                    twist: angle(radius) - angle(REFERENCE_RADIUS),
                }
            })
            .collect();
        Blades {
            count: f64::from(count),
            elements,
        }
    }

    /// Coefficients at the advance ratio J = V/(n D) and the blade angle at
    /// 0.75 R [deg].
    pub fn coefficients(&self, advance: f64, angle_deg: f64) -> Coefficients {
        let mut sum = Coefficients::default();
        for e in &self.elements {
            let solidity = self.count * e.chord / (PI * e.radius);
            let rotation = PI * e.radius;
            // (c_n, c_t, s c_n / (4 F sin), s c_t / (4 F sin))
            let state = |phi: f64| {
                let alpha = angle_deg.to_radians() + e.twist - phi;
                let (lift, drag) = section(alpha, e.thickness, 2.0 * e.chord / e.radius);
                let (sin, cos) = phi.sin_cos();
                let exponent = -0.5 * self.count * (1.0 - e.radius) / (e.radius * sin);
                let tip = (2.0 / PI * exponent.exp().min(1.0).acos()).max(1e-4);
                let (normal, tangential) = (lift * cos - drag * sin, lift * sin + drag * cos);
                let induced = solidity / (4.0 * tip * sin);
                (normal, tangential, induced * normal, induced * tangential)
            };
            // negative at phi -> 0 (lift), positive across the flow
            let (mut low, mut high) = (1e-4, FRAC_PI_2);
            for _ in 0..BISECTIONS {
                let phi = 0.5 * (low + high);
                let (_, _, axial, swirl) = state(phi);
                if (phi.sin() - axial) * rotation < advance * (phi.cos() + swirl) {
                    low = phi;
                } else {
                    high = phi;
                }
            }
            let phi = 0.5 * (low + high);
            let (normal, tangential, _, swirl) = state(phi);
            // speed of the element over n D
            let speed = rotation / (phi.cos() + swirl);
            let force = 0.25 * speed * speed * self.count * e.chord * e.width;
            sum.thrust += force * normal;
            sum.power += force * tangential * rotation;
        }
        sum
    }
}

/// State of the propeller at one speed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Operation {
    pub thrust_n: f64,
    /// Shaft power taken [W].
    pub power_w: f64,
    pub angle_deg: f64,
    /// Rotational speed [1/s].
    pub revolutions: f64,
}

impl Operation {
    /// T V / P [-].
    pub fn efficiency(&self, speed_m_s: f64) -> f64 {
        if self.power_w > 0.0 {
            self.thrust_n * speed_m_s / self.power_w
        } else {
            0.0
        }
    }
}

/// A propeller on its engine: table of the coefficients over blade angle
/// and advance ratio.
pub struct Propeller {
    pub diameter_m: f64,
    angles: Vec<f64>,
    /// Per blade angle the coefficients at J = k [`ADVANCE_STEP`].
    table: Vec<Vec<Coefficients>>,
    /// Thrust in front of the airplane over that of the free propeller [-].
    installation: f64,
}

impl Propeller {
    /// `largest_advance`: largest J the table has to cover.
    pub fn new(
        input: &PropellerModelInput,
        blades: u32,
        diameter_m: f64,
        largest_advance: f64,
    ) -> Propeller {
        let shape = Blades::new(blades, &input.blade_stations, input.chord_diameter_ratio);
        let angles = match input.pitch {
            PitchControl::Fixed { angle_deg } => vec![angle_deg],
            PitchControl::ConstantSpeed {
                least_deg,
                largest_deg,
            } => {
                let steps = ((largest_deg - least_deg) / ANGLE_STEP_DEG).ceil().max(1.0) as usize;
                (0..=steps)
                    .map(|k| least_deg + (largest_deg - least_deg) * k as f64 / steps as f64)
                    .collect()
            }
        };
        let columns = (largest_advance / ADVANCE_STEP).ceil() as usize + 2;
        let table = angles
            .iter()
            .map(|a| {
                (0..columns)
                    .map(|k| shape.coefficients(k as f64 * ADVANCE_STEP, *a))
                    .collect()
            })
            .collect();
        Propeller {
            diameter_m,
            angles,
            table,
            installation: input.installation_factor,
        }
    }

    /// Interpolated coefficients; `position`: place in the list of blade
    /// angles.
    fn at(&self, advance: f64, position: f64) -> Coefficients {
        let place = |v: f64, count: usize| {
            let k = (v.max(0.0) as usize).min(count.saturating_sub(2));
            (k, (v - k as f64).clamp(0.0, 1.0))
        };
        let (j, t) = place(advance / ADVANCE_STEP, self.table[0].len());
        let row = |k: usize| {
            let (a, b) = (self.table[k][j], self.table[k][j + 1]);
            Coefficients {
                thrust: a.thrust + t * (b.thrust - a.thrust),
                power: a.power + t * (b.power - a.power),
            }
        };
        let (i, s) = place(position, self.angles.len());
        let a = row(i);
        if s == 0.0 || i + 1 >= self.angles.len() {
            return a;
        }
        let b = row(i + 1);
        Coefficients {
            thrust: a.thrust + s * (b.thrust - a.thrust),
            power: a.power + s * (b.power - a.power),
        }
    }

    fn operation(&self, density: f64, speed: f64, revolutions: f64, position: f64) -> Operation {
        let d = self.diameter_m;
        let c = self.at(speed / (revolutions * d), position);
        let k = (position as usize).min(self.angles.len() - 1);
        let next = self.angles[(k + 1).min(self.angles.len() - 1)];
        Operation {
            thrust_n: self.installation * c.thrust * density * revolutions.powi(2) * d.powi(4),
            power_w: c.power * density * revolutions.powi(3) * d.powi(5),
            angle_deg: self.angles[k] + (position - k as f64) * (next - self.angles[k]),
            revolutions,
        }
    }

    /// Smallest value of a rising condition between `low` and `high`: the
    /// last place where `below` holds.
    fn last(mut low: f64, mut high: f64, below: impl Fn(f64) -> bool) -> f64 {
        if below(high) {
            return high;
        }
        for _ in 0..BISECTIONS {
            let mid = 0.5 * (low + high);
            if below(mid) {
                low = mid;
            } else {
                high = mid;
            }
        }
        low
    }

    /// Full throttle: the engine gives `power_w` at `revolutions` [1/s] and
    /// the same torque below. The blade angle takes the power at that
    /// speed; at the least angle (or a fixed one) the engine slows down
    /// until it is balanced, at the largest one it is throttled.
    pub fn full_power(
        &self,
        density: f64,
        speed: f64,
        power_w: f64,
        revolutions: f64,
    ) -> Operation {
        let top = (self.angles.len() - 1) as f64;
        let run = |n: f64, position: f64| self.operation(density, speed, n, position);
        if run(revolutions, 0.0).power_w > power_w {
            // torque of the propeller below that of the engine
            let n = Self::last(0.05 * revolutions, revolutions, |n| {
                run(n, 0.0).power_w * revolutions <= power_w * n
            });
            return run(n, 0.0);
        }
        let position = Self::last(0.0, top, |p| run(revolutions, p).power_w <= power_w);
        run(revolutions, position)
    }

    /// The state that gives the thrust `thrust_n` at the speed: the
    /// constant-speed propeller at `revolutions`, below its least angle and
    /// for a fixed one with the engine slowed down. None: not reached.
    pub fn for_thrust(
        &self,
        density: f64,
        speed: f64,
        thrust_n: f64,
        revolutions: f64,
    ) -> Option<Operation> {
        let top = (self.angles.len() - 1) as f64;
        let run = |n: f64, position: f64| self.operation(density, speed, n, position);
        if run(revolutions, 0.0).thrust_n >= thrust_n {
            // below V/(n D) of the end of the table the thrust is negative
            let least = speed / (self.diameter_m * ADVANCE_STEP * (self.table[0].len() - 1) as f64);
            let n = Self::last(least.min(revolutions), revolutions, |n| {
                run(n, 0.0).thrust_n <= thrust_n
            });
            return Some(run(n, 0.0));
        }
        let position = Self::last(0.0, top, |p| run(revolutions, p).thrust_n <= thrust_n);
        let state = run(revolutions, position);
        (state.thrust_n >= 0.999 * thrust_n).then_some(state)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// NACA Report 640, appendix: propeller 5868-9 (Clark Y, 2 blades) set
    /// 25 deg at 0.75 R: (J, C_T, C_P).
    const REPORT_640: [(f64, f64, f64); 9] = [
        (0.1, 0.1100, 0.1056),
        (0.2, 0.1075, 0.1017),
        (0.3, 0.1058, 0.0972),
        (0.4, 0.1055, 0.0911),
        (0.5, 0.1037, 0.0858),
        (0.6, 0.0970, 0.0823),
        (0.7, 0.0870, 0.0790),
        (0.8, 0.0748, 0.0732),
        (1.0, 0.0448, 0.0520),
    ];

    /// Attached flow: thrust and power within 8 %; stalled blades: thrust
    /// within 15 %, power up to 40 % low (limit of the method, named in the
    /// documentation).
    #[test]
    fn against_the_tests_of_naca_report_640() {
        let blades = Blades::new(2, &[], None);
        for (advance, thrust, power) in REPORT_640 {
            let c = blades.coefficients(advance, 25.0);
            let (t, p) = (c.thrust / thrust - 1.0, c.power / power - 1.0);
            eprintln!("J {advance}: C_T {t:+.3} C_P {p:+.3}");
            if advance >= 0.6 {
                assert!(t.abs() < 0.08 && p.abs() < 0.08, "J {advance}: {t} {p}");
            } else {
                assert!(
                    t.abs() < 0.15 && (-0.40..0.08).contains(&p),
                    "J {advance}: {t} {p}"
                );
            }
        }
    }

    /// Advance ratio without thrust per blade angle, figure 8 of the report.
    #[test]
    fn zero_thrust_against_figure_8() {
        let blades = Blades::new(2, &[], None);
        for (angle, advance) in [
            (15.0, 0.82),
            (20.0, 1.04),
            (25.0, 1.29),
            (30.0, 1.54),
            (35.0, 1.83),
            (40.0, 2.20),
            (45.0, 2.64),
        ] {
            assert!(
                blades.coefficients(0.97 * advance, angle).thrust > 0.0,
                "{angle}"
            );
            assert!(
                blades.coefficients(1.03 * advance, angle).thrust < 0.0,
                "{angle}"
            );
        }
    }

    fn propeller(pitch: PitchControl) -> Propeller {
        let input = PropellerModelInput {
            pitch,
            chord_diameter_ratio: None,
            blade_stations: Vec::new(),
            installation_factor: 1.0,
            note: None,
        };
        Propeller::new(&input, 2, 2.0, 3.0)
    }

    const DENSITY: f64 = 1.225;
    const POWER_W: f64 = 150e3;
    const REVOLUTIONS: f64 = 40.0;

    /// The constant-speed propeller takes the engine power at the constant
    /// speed, its angle rises with the flight speed; never more thrust than
    /// the actuator disc.
    #[test]
    fn constant_speed_takes_the_power() {
        let p = propeller(PitchControl::ConstantSpeed {
            least_deg: 12.0,
            largest_deg: 45.0,
        });
        let mut angle = 0.0;
        for speed in [30.0, 50.0, 70.0, 90.0] {
            let s = p.full_power(DENSITY, speed, POWER_W, REVOLUTIONS);
            assert!((s.power_w / POWER_W - 1.0).abs() < 1e-6, "{s:?}");
            assert_eq!(s.revolutions, REVOLUTIONS);
            assert!(s.angle_deg > angle);
            angle = s.angle_deg;
            let disc =
                crate::project::control::slipstream::ideal_thrust_n(POWER_W, DENSITY, PI, speed);
            assert!(s.thrust_n < disc.unwrap());
        }
    }

    /// The fixed propeller slows the engine down at low speed (same torque)
    /// and is throttled at high speed.
    #[test]
    fn fixed_pitch_balances_the_torque() {
        let p = propeller(PitchControl::Fixed { angle_deg: 22.0 });
        let slow = p.full_power(DENSITY, 10.0, POWER_W, REVOLUTIONS);
        assert!(slow.revolutions < REVOLUTIONS);
        let torque = |s: &Operation| s.power_w / s.revolutions;
        assert!((torque(&slow) / (POWER_W / REVOLUTIONS) - 1.0).abs() < 1e-6);
        let fast = p.full_power(DENSITY, 80.0, POWER_W, REVOLUTIONS);
        assert_eq!(fast.revolutions, REVOLUTIONS);
        assert!(fast.power_w < POWER_W);
    }

    /// The state found for a thrust gives it, with less power at less
    /// thrust.
    #[test]
    fn state_for_a_thrust() {
        for pitch in [
            PitchControl::Fixed { angle_deg: 22.0 },
            PitchControl::ConstantSpeed {
                least_deg: 12.0,
                largest_deg: 45.0,
            },
        ] {
            let p = propeller(pitch);
            let full = p.full_power(DENSITY, 60.0, POWER_W, REVOLUTIONS);
            let half = 0.5 * full.thrust_n;
            let s = p.for_thrust(DENSITY, 60.0, half, REVOLUTIONS).unwrap();
            assert!((s.thrust_n / half - 1.0).abs() < 1e-3, "{s:?}");
            assert!(s.power_w < full.power_w);
            assert!(p.for_thrust(DENSITY, 60.0, 1e6, REVOLUTIONS).is_none());
        }
    }
}
