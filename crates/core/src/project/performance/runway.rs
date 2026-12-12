//! Take-off and landing distance of a propeller airplane, ISA, no wind,
//! level dry runway (docs/PROJECT.md "Take-off and landing").
//!
//! * Take-off, clean lift: ground roll from rest to 1.1 VS, s = INT m V dV
//!   / (T - D - mu m g); then the energy to climb to 15 m and to reach
//!   1.2 VS there, s = (m (V2^2 - V1^2) / 2 + m g h) / (T - D).
//! * Landing, flaps: 1.3 VS0 at 15 m, approach at 3 deg; slowed down by the
//!   drag alone to 1.15 VS0 above the runway; one second without brakes;
//!   ground roll with s = INT m V dV / (mu_b m g + D). No thrust.
//! * Thrust T at take-off power: with blade data of the propeller from
//!   them ([`super::propeller`]), else the actuator disc with the shaft
//!   power times the propeller efficiency.
//!
//! On the ground the wing carries no weight (full weight on the wheels) and
//! has no drag due to lift. The lapse of the power with altitude is that of
//! the flight.

use super::Airplane;
use crate::consts::{isa_density, G0};
use crate::project::control::slipstream::ideal_thrust_n;
use crate::project::model::RunwayInput;

/// Height of the obstacle [m] (50 ft, CS 23.53, 23.73, 23.75).
const OBSTACLE_M: f64 = 15.0;
/// Lift-off speed over the stall speed [-]: usual value of preliminary
/// design.
const LIFT_OFF_SPEED: f64 = 1.1;
/// Speed at the obstacle after take-off over the stall speed [-]
/// (CS 23.53(c)).
const TAKEOFF_SAFETY_SPEED: f64 = 1.2;
/// Reference landing approach speed over the stall speed with flaps [-]
/// (CS 23.73).
const APPROACH_SPEED: f64 = 1.3;
/// Touch-down speed over the stall speed with flaps [-]: usual value of
/// preliminary design.
const TOUCHDOWN_SPEED: f64 = 1.15;
/// Angle of the approach path [deg] (usual glide path).
const APPROACH_ANGLE_DEG: f64 = 3.0;
/// Time from touch-down to the brakes [s], assumption.
const FREE_ROLL_S: f64 = 1.0;
/// Speed steps of the ground roll [-]; the distance changes by less than
/// 1e-4 with twice as many.
const STEPS: usize = 400;

/// Distances on the runway [m].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RunwayDistances {
    pub altitude_m: f64,
    /// Take-off ground roll and total distance to 15 m; None: not enough
    /// thrust.
    pub takeoff_roll_m: Option<f64>,
    pub takeoff_m: Option<f64>,
    /// Landing ground roll and total distance from 15 m, with the mass of
    /// the mass case.
    pub landing_roll_m: f64,
    pub landing_m: f64,
}

/// What the runway adds to the [`Airplane`].
pub(super) struct Runway<'a> {
    pub input: &'a RunwayInput,
    /// Shaft power of one engine at take-off, sea level [W].
    pub power_w: f64,
    /// Propeller speed at the take-off power [1/s].
    pub revolutions: f64,
    /// Number of engines [-].
    pub engines: f64,
    /// Propeller disc area of one engine [m^2].
    pub disc_area_m2: f64,
    /// Largest lift coefficient with flaps [-].
    pub flap_lift: f64,
}

impl Runway<'_> {
    fn thrust_n(&self, airplane: &Airplane, rho: f64, v: f64) -> f64 {
        let power = self.power_w * airplane.lapse_factor(self.input.altitude_m);
        let thrust = match &airplane.blades {
            Some(b) => {
                let state = b.propeller.full_power(rho, v, power, self.revolutions);
                state.thrust_n
            }
            None => {
                let power = airplane.efficiency * power;
                ideal_thrust_n(power, rho, self.disc_area_m2, v).unwrap_or(0.0)
            }
        };
        self.engines * thrust
    }

    /// Drag [N] at the speed v [m/s], in flight or rolling.
    fn drag_n(&self, airplane: &Airplane, rho: f64, v: f64, flying: bool) -> f64 {
        let q = 0.5 * rho * v * v;
        let lift = if flying {
            airplane.weight_n / (q * airplane.area_m2)
        } else {
            0.0
        };
        q * (airplane.area_m2 * airplane.drag(lift) + self.input.extended_drag_area_m2)
    }

    pub fn distances(&self, airplane: &Airplane) -> RunwayDistances {
        let rho = isa_density(self.input.altitude_m);
        let mass = airplane.weight_n / G0;
        let kinetic = |a: f64, b: f64| 0.5 * mass * (b * b - a * a);
        // INT m V dV / F(V) from 0 to `end`, midpoint rule
        let roll = |end: f64, force: &dyn Fn(f64) -> f64| -> Option<f64> {
            let step = end / STEPS as f64;
            (0..STEPS)
                .map(|k| {
                    let v = (k as f64 + 0.5) * step;
                    let f = force(v);
                    (f > 0.0).then(|| mass * v * step / f)
                })
                .sum()
        };
        let stall = airplane.speed(rho, airplane.largest_lift);
        let (lift_off, safety) = (LIFT_OFF_SPEED * stall, TAKEOFF_SAFETY_SPEED * stall);
        let takeoff_roll_m = roll(lift_off, &|v| {
            self.thrust_n(airplane, rho, v)
                - self.drag_n(airplane, rho, v, false)
                - self.input.rolling_friction * airplane.weight_n
        });
        let mean = 0.5 * (lift_off + safety);
        let excess = self.thrust_n(airplane, rho, mean) - self.drag_n(airplane, rho, mean, true);
        let climb = (excess > 0.0)
            .then(|| (kinetic(lift_off, safety) + airplane.weight_n * OBSTACLE_M) / excess);

        let stall = airplane.speed(rho, self.flap_lift);
        let (approach, touchdown) = (APPROACH_SPEED * stall, TOUCHDOWN_SPEED * stall);
        let mean = 0.5 * (approach + touchdown);
        let flare = kinetic(touchdown, approach) / self.drag_n(airplane, rho, mean, true);
        let braking = roll(touchdown, &|v| {
            self.drag_n(airplane, rho, v, false) + self.input.braking_friction * airplane.weight_n
        });
        // the braking force is positive (input checked): never None
        let landing_roll_m = FREE_ROLL_S * touchdown + braking.unwrap_or(f64::NAN);
        RunwayDistances {
            altitude_m: self.input.altitude_m,
            takeoff_roll_m,
            takeoff_m: takeoff_roll_m.zip(climb).map(|(a, b)| a + b),
            landing_roll_m,
            landing_m: OBSTACLE_M / APPROACH_ANGLE_DEG.to_radians().tan() + flare + landing_roll_m,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::project::model::PowerLapse;

    /// Constant drag coefficient, so that the rolls have closed forms.
    const DRAG: f64 = 0.05;
    const MASS_KG: f64 = 1000.0;
    const AREA_M2: f64 = 12.0;

    fn airplane() -> Airplane {
        Airplane {
            table: vec![(0.02, DRAG), (2.0, DRAG)],
            area_m2: AREA_M2,
            weight_n: MASS_KG * G0,
            power_w: 150e3,
            efficiency: 0.8,
            blades: None,
            lapse: PowerLapse::NaturallyAspirated,
            largest_lift: 1.5,
        }
    }

    fn input() -> RunwayInput {
        RunwayInput {
            altitude_m: 0.0,
            rolling_friction: 0.04,
            braking_friction: 0.3,
            extended_drag_area_m2: 0.0,
            note: None,
        }
    }

    fn runway(input: &RunwayInput) -> Runway<'_> {
        Runway {
            input,
            power_w: 150e3,
            revolutions: 45.0,
            engines: 1.0,
            disc_area_m2: 2.6,
            flap_lift: 2.0,
        }
    }

    /// Braked roll with constant friction and drag coefficient:
    /// s = m / (rho S C_D) ln(1 + rho S C_D V^2 / (2 mu m g)); before it the
    /// approach at 3 deg, the slowing down and one second of free roll.
    #[test]
    fn landing_against_the_closed_form() {
        let input = input();
        let d = runway(&input).distances(&airplane());
        let rho = isa_density(0.0);
        let weight = MASS_KG * G0;
        let vs0 = (2.0 * weight / (rho * AREA_M2 * 2.0)).sqrt();
        let v = 1.15 * vs0;
        let k = rho * AREA_M2 * DRAG;
        let braked = MASS_KG / k * (1.0 + k * v * v / (2.0 * 0.3 * weight)).ln();
        assert!((d.landing_roll_m - v - braked).abs() < 1e-3 * braked);
        let slowing = 0.5 * MASS_KG * (1.3f64.powi(2) - 1.15f64.powi(2)) * vs0 * vs0
            / (0.5 * k * (1.225 * vs0).powi(2));
        let air = 15.0 / 3f64.to_radians().tan() + slowing;
        assert!((d.landing_m - d.landing_roll_m - air).abs() < 1e-6 * air);
    }

    /// The take-off roll integrated over the time instead of the speed.
    #[test]
    fn takeoff_roll_against_time_steps() {
        let input = input();
        let d = runway(&input).distances(&airplane());
        let rho = isa_density(0.0);
        let weight = MASS_KG * G0;
        let end = 1.1 * (2.0 * weight / (rho * AREA_M2 * 1.5)).sqrt();
        let (mut v, mut s) = (0.0f64, 0.0);
        let dt = 1e-3;
        while v < end {
            // thrust from P = T (V/2 + sqrt(V^2/4 + T/(2 rho A))), iterated
            let mut thrust = 4000.0f64;
            for _ in 0..60 {
                let through = 0.5 * v + (0.25 * v * v + thrust / (2.0 * rho * 2.6)).sqrt();
                thrust = 0.5 * (thrust + 120e3 / through);
            }
            let drag = 0.5 * rho * v * v * AREA_M2 * DRAG;
            let a = (thrust - drag - 0.04 * weight) / MASS_KG;
            s += v * dt + 0.5 * a * dt * dt;
            v += a * dt;
        }
        let roll = d.takeoff_roll_m.unwrap();
        assert!((roll - s).abs() < 2e-3 * s, "{roll} {s}");
        assert!(d.takeoff_m.unwrap() > roll);
    }

    /// Higher runway: longer; friction above the thrust: no take-off.
    #[test]
    fn altitude_and_missing_thrust() {
        let low = runway(&input()).distances(&airplane());
        let mut high = input();
        high.altitude_m = 2000.0;
        let high = runway(&high).distances(&airplane());
        assert!(high.takeoff_roll_m > low.takeoff_roll_m);
        assert!(high.landing_m > low.landing_m);
        let mut stuck = input();
        stuck.rolling_friction = 1.0;
        let stuck = runway(&stuck).distances(&airplane());
        assert_eq!((stuck.takeoff_roll_m, stuck.takeoff_m), (None, None));
    }
}
