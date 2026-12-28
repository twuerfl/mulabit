//! Loads of an installed engine: torque (23.361), side load (23.363),
//! engine failure (23.367), gyroscopic loads (23.371) and thrust.
//!
//! One engine description ([`Engine`]) serves both installations:
//!
//! * on the fuselage ([`fuselage_cases`]): cases of the cantilever whose
//!   free side carries the engine;
//! * on the wing ([`wing_cases`]): point loads of the wing deck at the span
//!   station of the engine. A mirrored engine item means one engine per
//!   side; the failure of one of them gives a fin load ([`failure_load`]).
//!
//! Moments about the axes of the aeroplane (x aft, y right, z up) with the
//! engine axis along x:
//!
//! * torque Q = k P / omega about x;
//! * thrust T forward, h above the reference line: nose-down T h;
//! * rotor with the polar inertia I_p turning at omega: a yaw velocity r
//!   gives a pitching moment I_p omega r, a pitch velocity q a yawing
//!   moment I_p omega q.
//!
//! The inertia of the engine itself is not here: it is in the concentrated
//! masses of the component. Loads that the one-dimensional decks do not
//! carry (axial force, and on the wing the in-plane bending from thrust and
//! pitch velocity) are listed in docs/PROJECT.md "Engine loads".

use super::cs23::{
    mean_engine_torque_n_m, Aircraft, FinLoad, FreeMoments, FuselageLoad, SurfacePoint,
    ENGINE_SIDE_LOAD_FACTOR, ENGINE_SIDE_LOAD_FACTOR_FRACTION, ENGINE_SIDE_LOAD_VERTICAL_FACTOR,
    LEVEL_FLIGHT_LOAD_FACTOR, TAKEOFF_TORQUE_FLIGHT_LOAD_FRACTION,
};
use super::{
    LOAD_FACTOR_DECIMALS, POINT_FORCE_DECIMALS, POINT_MOMENT_DECIMALS, TAIL_LOAD_DECIMALS,
};
use crate::consts::{DEG_TO_RAD, G0, KMH_PER_MS};
use crate::project::build::ComponentKind;
use crate::project::control::slipstream::{ideal_thrust_n, Propeller};
use crate::project::derive::{round_decimals, SurfaceGeometry, LENGTH_DECIMALS};
use crate::project::loads::{DeckPointLoad, GeneratedCase, ResolvedWingCase};
use std::f64::consts::TAU;

/// 14 CFR 23.361(a)(3): factor on the limit torque of the take-off power
/// for a malfunction of the propeller control of a turboprop [-], without a
/// rational analysis.
pub const PROPELLER_MALFUNCTION_TORQUE_FACTOR: f64 = 1.6;
/// 14 CFR 23.371(a)(2)(i): yaw velocity of the gyroscopic loads [rad/s].
pub const GYROSCOPIC_YAW_VELOCITY_RAD_S: f64 = 2.5;
/// 14 CFR 23.371(a)(2)(ii): pitch velocity of the gyroscopic loads [rad/s].
pub const GYROSCOPIC_PITCH_VELOCITY_RAD_S: f64 = 1.0;
/// 14 CFR 23.371(a)(2)(iii): normal load factor acting together with the
/// gyroscopic loads [-].
pub const GYROSCOPIC_LOAD_FACTOR: f64 = 2.5;
/// 14 CFR 23.367(b): earliest corrective action of the pilot after the
/// engine failure [s].
pub const PILOT_REACTION_TIME_S: f64 = 2.0;
/// Paragraph of the engine-failure fin load (limit load).
pub const FAILURE_PARAGRAPH: &str = "23.367(a)(1)";
/// Time step of the yawing motion after an engine failure [s]: several
/// hundred steps per yaw oscillation (periods of seconds).
const FAILURE_TIME_STEP_S: f64 = 0.002;
/// Simulated time after an engine failure [s]: several yaw oscillations
/// beyond the reaction of the pilot, so the largest fin load is in it.
const FAILURE_DURATION_S: f64 = 12.0;
/// Seconds per minute.
const S_PER_MIN: f64 = 60.0;

/// An engine with its propeller in numbers (one of them per side when it is
/// installed on the wing).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Engine {
    /// Maximum continuous power [kW] and propeller speed [1/min]
    /// (23.361(a)(2)).
    pub power_kw: f64,
    pub rpm: f64,
    /// Take-off power [kW] and propeller speed [1/min] (23.361(a)(1));
    /// equal to the maximum continuous values when not entered.
    pub takeoff_power_kw: f64,
    pub takeoff_rpm: f64,
    /// Torque factor of 23.361(c).
    pub torque_factor: f64,
    /// A turbo-propeller: 23.361(a)(3).
    pub turboprop: bool,
    /// Torque of a sudden stoppage, 23.361(b) [N m].
    pub stoppage_torque_n_m: Option<f64>,
    /// Polar moment of inertia of the propeller [kg m^2]; None: no
    /// gyroscopic loads.
    pub polar_inertia_kg_m2: Option<f64>,
    /// Propeller for the thrust; None: no thrust.
    pub propeller: Option<Propeller>,
}

impl Engine {
    /// Limit torque of the maximum continuous power (23.361(a)(2)) [N m].
    pub fn continuous_torque_n_m(&self) -> f64 {
        self.torque_factor * mean_engine_torque_n_m(self.power_kw, self.rpm)
    }

    /// Limit torque of the take-off power (23.361(a)(1)) [N m].
    pub fn takeoff_torque_n_m(&self) -> f64 {
        self.torque_factor * mean_engine_torque_n_m(self.takeoff_power_kw, self.takeoff_rpm)
    }

    /// Angular momentum of the propeller at the maximum continuous speed
    /// [kg m^2/s].
    pub fn angular_momentum(&self) -> Option<f64> {
        self.polar_inertia_kg_m2
            .map(|inertia| inertia * TAU * self.rpm / S_PER_MIN)
    }

    /// Thrust at the maximum continuous power and V [km/h EAS, sea level]
    /// [N]: eta P / V, at most the ideal thrust of the actuator disc; 0
    /// without a propeller.
    pub fn thrust_n(&self, density: f64, speed_kmh: f64) -> f64 {
        let Some(p) = &self.propeller else {
            return 0.0;
        };
        let v = speed_kmh / KMH_PER_MS;
        let power = p.max_continuous_power_w;
        let ideal = ideal_thrust_n(power, density, p.disc_area_m2(), v).unwrap_or(0.0);
        match p.efficiency {
            Some(eta) if v > 0.0 => ideal.min(eta * power / v),
            _ => ideal,
        }
    }
}

/// Limit side load factor of the engine mount, 23.363(a): at least 1.33 and
/// at least one third of the load factor of flight condition A [-].
pub fn side_load_factor(n_positive: f64) -> f64 {
    ENGINE_SIDE_LOAD_FACTOR.max(ENGINE_SIDE_LOAD_FACTOR_FRACTION * n_positive)
}

/// What one engine condition applies beside the inertia -n g of the masses.
/// Shared by the fuselage and the wing.
struct Condition {
    title: String,
    paragraph: &'static str,
    load_factor: f64,
    torque_n_m: f64,
    /// Side load factor [-].
    side: f64,
    /// The thrust of the maximum continuous power acts.
    thrust: bool,
    /// Pitching moment (nose up) and yawing moment of the propeller [N m].
    gyroscopic_n_m: [f64; 2],
}

/// The engine conditions in the order of the paragraphs. Flight condition A
/// is positive; `negative` adds the same torques with the negative limit
/// load factor. Torque and side load have one sign only: the sections are
/// checked symmetric, and the sign that adds to the bending is applied.
fn conditions(engine: &Engine, n_positive: f64, negative: Option<f64>) -> Vec<Condition> {
    let torque = engine.continuous_torque_n_m();
    let takeoff = engine.takeoff_torque_n_m();
    let base = |title: String, paragraph, load_factor, torque_n_m, thrust| Condition {
        title,
        paragraph,
        load_factor,
        torque_n_m,
        side: 0.0,
        thrust,
        gyroscopic_n_m: [0.0; 2],
    };
    let factors = || std::iter::once(n_positive).chain(negative);
    let mut out: Vec<Condition> = factors()
        .map(|n| {
            base(
                format!("333/361 n={n:+.1} + Motormoment"),
                "23.333, 23.361(a)(2)",
                n,
                torque,
                true,
            )
        })
        .collect();
    if takeoff > torque {
        out.extend(factors().map(|n| {
            let n = TAKEOFF_TORQUE_FLIGHT_LOAD_FRACTION * n;
            base(
                format!("361 n={n:+.2} + Startmoment"),
                "23.333, 23.361(a)(1)",
                n,
                takeoff,
                true,
            )
        }));
    }
    let level = LEVEL_FLIGHT_LOAD_FACTOR;
    if engine.turboprop {
        out.push(base(
            "361 Prop.-Regelung 1 g".into(),
            "23.361(a)(3)",
            level,
            PROPELLER_MALFUNCTION_TORQUE_FACTOR * takeoff,
            true,
        ));
    }
    if let Some(stoppage) = engine.stoppage_torque_n_m {
        out.push(base(
            "361 Blockieren 1 g".into(),
            "23.361(b)",
            level,
            stoppage,
            false,
        ));
    }
    let side = side_load_factor(n_positive);
    out.push(Condition {
        side,
        ..base(
            format!("363 Seitenlast {side:.2} g + {ENGINE_SIDE_LOAD_VERTICAL_FACTOR} g"),
            "23.363",
            ENGINE_SIDE_LOAD_VERTICAL_FACTOR,
            0.0,
            false,
        )
    });
    if let Some(h) = engine.angular_momentum() {
        for (sign, mark) in [(1.0, '+'), (-1.0, '-')] {
            out.push(Condition {
                gyroscopic_n_m: [
                    sign * h * GYROSCOPIC_YAW_VELOCITY_RAD_S,
                    h * GYROSCOPIC_PITCH_VELOCITY_RAD_S,
                ],
                ..base(
                    format!("371 Kreisel{mark} n={GYROSCOPIC_LOAD_FACTOR:+.1}"),
                    "23.371(a)(2)",
                    GYROSCOPIC_LOAD_FACTOR,
                    torque,
                    true,
                )
            });
        }
    }
    out
}

/// Cases of the fuselage cantilever that carries the engine: inertia of the
/// masses beyond its free end (`mass_kg` at `x_m`) with the engine
/// conditions. `engine_x_m`: engine CG, where the moments of thrust and
/// propeller enter; `axis_z_m`: the fuselage axis there; `inside_kg`: mass
/// of an engine inside the cantilever, whose vertical inertia is in the
/// line mass and whose side load enters at the engine.
pub fn fuselage_cases(
    ac: &Aircraft,
    engine: &Engine,
    (mass_kg, x_m): (f64, f64),
    (inside_kg, engine_x_m, axis_z_m): (f64, f64, f64),
) -> Vec<FuselageLoad> {
    let weight = mass_kg * G0;
    // the side load of the engine group with the masses beyond the free end
    let side_kg = mass_kg + inside_kg;
    let side_x_m = if side_kg > 0.0 {
        (mass_kg * x_m + inside_kg * engine_x_m) / side_kg
    } else {
        engine_x_m
    };
    let va = ac.masses.iter().map(|m| m.va_kmh).fold(0.0, f64::max);
    let lever = engine
        .propeller
        .as_ref()
        .map_or(0.0, |p| p.axis_z_m - axis_z_m);
    let thrust_moment = engine.thrust_n(ac.rho0, va) * lever;
    conditions(engine, ac.n_positive, Some(ac.n_negative))
        .into_iter()
        .map(|c| {
            let side_force = c.side * side_kg * G0;
            let nose_up = c.gyroscopic_n_m[0] - if c.thrust { thrust_moment } else { 0.0 };
            let moments = FreeMoments {
                x_m: engine_x_m,
                nose_up_n_m: nose_up,
                yawing_n_m: c.gyroscopic_n_m[1],
            };
            FuselageLoad {
                title: c.title,
                paragraph: c.paragraph,
                vertical_force_n: -c.load_factor * weight,
                horizontal_force_n: side_force,
                torsion_moment_n_m: c.torque_n_m,
                vertical_force_x_m: x_m,
                horizontal_force_x_m: (c.side != 0.0).then_some(side_x_m),
                inertia_load_factor: c.load_factor,
                mass_case: None,
                ground: false,
                surface_points: Vec::from_iter((c.side != 0.0 && inside_kg > 0.0).then_some(
                    SurfacePoint {
                        x_m: side_x_m,
                        vertical_force_n: 0.0,
                        horizontal_force_n: side_force,
                        torsion_moment_n_m: 0.0,
                    },
                )),
                alternatives: None,
                free_moments: Vec::from_iter(
                    (moments.nose_up_n_m != 0.0 || moments.yawing_n_m != 0.0).then_some(moments),
                ),
            }
        })
        .collect()
}

/// Installation of an engine on the wing (right side; mirrored).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WingEngine {
    /// Global position of the engine CG [m] (point of the side load).
    pub position_m: [f64; 3],
    /// Mass per side that the mount carries: engine and propeller [kg].
    pub mass_kg: f64,
    /// Global y of the propeller disc centre [m].
    pub disc_y_m: f64,
    /// Angle of the engine axis about the vertical [rad], positive: aft
    /// end inboard.
    pub toe_rad: f64,
}

/// Title of a condition on the wing deck: without the words that only fit
/// the longer title field of the fuselage deck.
fn wing_title(title: &str) -> String {
    title
        .trim_start_matches("333/")
        .replace("+ Motormoment", "Motormoment")
        .replace("+ Startmoment", "Startmoment")
        .replace(" + 1 g", "")
}

/// Wing cases of an engine on the wing: the engine conditions at VA of the
/// mass case `mass` as point loads at the span station of the engine. Only
/// the positive flight condition A: at the negative load factor the torque
/// stays the same on a smaller bending moment.
pub fn wing_cases(
    ac: &Aircraft,
    engine: &Engine,
    at: &WingEngine,
    wing: &SurfaceGeometry,
    base_distributions: &[String],
    mass: usize,
) -> Vec<(ResolvedWingCase, GeneratedCase)> {
    let [x, y, z] = at.position_m;
    let wing_z = wing.global_z(y);
    let v = ac.masses[mass].va_kmh;
    let thrust = engine.thrust_n(ac.rho0, v);
    let thrust_height = engine.propeller.as_ref().map_or(z, |p| p.axis_z_m) - wing_z;
    conditions(engine, ac.n_positive, None)
        .into_iter()
        .map(|c| {
            let t = if c.thrust { thrust } else { 0.0 };
            let n = round_decimals(c.load_factor, LOAD_FACTOR_DECIMALS);
            // outboard side force of the thrust (the axis points outboard
            // ahead of the wing when its aft end is turned inboard)
            let outboard = t * at.toe_rad.sin();
            let side_moment = c.side * at.mass_kg * G0 * (z - wing_z).abs();
            let bending = c.torque_n_m + side_moment - outboard * thrust_height;
            let torsion = c.gyroscopic_n_m[0] - t * at.toe_rad.cos() * thrust_height;
            let (lift, _) = ac.wing_case_balance(n, mass, v, false, false);
            let title = wing_title(&c.title);
            let resolved = ResolvedWingCase {
                title: title.clone(),
                mass_case: mass,
                load_factor: n,
                speed_kmh: v,
                distributions: base_distributions.to_vec(),
                tail_correction: false,
                point_loads: vec![DeckPointLoad {
                    y_m: round_decimals(y, LENGTH_DECIMALS),
                    force_n: round_decimals(0.0, POINT_FORCE_DECIMALS),
                    x_m: Some(round_decimals(
                        x - wing.placement.root_leading_edge_x_m,
                        LENGTH_DECIMALS,
                    )),
                    torsion_moment_n_m: round_decimals(torsion, POINT_MOMENT_DECIMALS),
                    bending_moment_n_m: round_decimals(bending, POINT_MOMENT_DECIMALS),
                    source: format!("PKTL: engine moments, {}", c.paragraph),
                }],
                landing_lift_fraction: None,
                horizontal_lift_n: round_decimals(lift, TAIL_LOAD_DECIMALS),
            };
            let report = GeneratedCase {
                component: ComponentKind::Wing.label().into(),
                title,
                paragraph: c.paragraph.into(),
                mass_case: Some(ac.masses[mass].name.clone()),
                load_factor: Some(n),
                speed_kmh: Some(v),
                force_n: None,
                detail: format!(
                    "Triebwerk y = {y:.3} m: Schub {t:.0} N {thrust_height:.3} m über der \
                     Flügelebene, Moment um x {bending:.0} N m, um y {torsion:.0} N m"
                ),
            };
            (resolved, report)
        })
        .collect()
}

/// Failure of one of two engines on the wing, for the fin load.
#[derive(Clone, Debug, PartialEq)]
pub struct EngineFailure {
    pub engine: Engine,
    /// Global x and y of the propeller disc [m].
    pub disc_m: [f64; 2],
    /// Angle of the engine axis about the vertical [rad], positive: aft
    /// end inboard.
    pub toe_rad: f64,
    /// Drag of the windmilling propeller as a fraction of the thrust of the
    /// running engine [-].
    pub windmilling_drag_thrust_ratio: f64,
    /// Speeds [km/h EAS]: VMC (when entered), VC, VD.
    pub speeds_kmh: Vec<f64>,
    /// Share of the fins whose rudder takes part [-]: 1, or 1/2 for two
    /// rudders that move outboard only.
    pub rudder_share: f64,
}

impl EngineFailure {
    /// Yawing moment about the CG [N m]: thrust of the running engine along
    /// its axis and drag of the windmilling propeller on the other side.
    pub fn yawing_moment_n_m(&self, density: f64, speed_kmh: f64, cg_x_m: f64) -> f64 {
        let [x, y] = self.disc_m;
        let thrust = self.engine.thrust_n(density, speed_kmh);
        let arm = y * self.toe_rad.cos() + (x - cg_x_m) * self.toe_rad.sin();
        thrust * (arm + self.windmilling_drag_thrust_ratio * y)
    }
}

/// State of the fin at its largest load after an engine failure.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FailurePeak {
    /// Side force of the fin [N].
    pub side_force_n: f64,
    /// Effective rudder angle (tau delta, averaged over the fins) [rad].
    pub rudder_rad: f64,
}

/// Largest fin load of the yawing motion after a sudden engine failure,
/// one degree of freedom:
///
///   I_zz psi'' = N - l F,   F = k (psi + l psi'/V + tau delta),
///
/// k = q S_vt a_vt. The thrust drops at once (23.367(a)(3) without test
/// data: conservative). The pilot trims the moment with the rudder, at most
/// its full deflection, at the largest yawing velocity but not before 2 s
/// (23.367(b)); the rudder adds to the load from the sideslip. The yawing
/// moment of wing and fuselage is left out.
pub fn failure_peak(
    moment_n_m: f64,
    force_slope_n: f64,
    arm_m: f64,
    speed_m_s: f64,
    yaw_inertia_kg_m2: f64,
    rudder_limit_rad: f64,
) -> Option<FailurePeak> {
    let positive = [force_slope_n, arm_m, speed_m_s, yaw_inertia_kg_m2];
    if positive.iter().any(|v| !(v.is_finite() && *v > 0.0)) {
        return None;
    }
    let trim = (moment_n_m / (force_slope_n * arm_m)).min(rudder_limit_rad);
    let (mut psi, mut rate, mut rudder) = (0.0, 0.0, 0.0);
    let mut turned = false;
    let mut peak = FailurePeak::default();
    for step in 0..(FAILURE_DURATION_S / FAILURE_TIME_STEP_S) as usize {
        let force = force_slope_n * (psi + arm_m * rate / speed_m_s + rudder);
        if force > peak.side_force_n {
            peak = FailurePeak {
                side_force_n: force,
                rudder_rad: rudder,
            };
        }
        let acceleration = (moment_n_m - arm_m * force) / yaw_inertia_kg_m2;
        turned |= acceleration <= 0.0;
        if turned && step as f64 * FAILURE_TIME_STEP_S >= PILOT_REACTION_TIME_S {
            rudder = trim;
        }
        rate += acceleration * FAILURE_TIME_STEP_S;
        psi += rate * FAILURE_TIME_STEP_S;
    }
    Some(peak)
}

/// 23.367(a)(1): the largest fin load after the failure of one engine over
/// speeds, mass cases and CGs; None without an engine on the wing or
/// without a fin behind the CG.
pub fn failure_load(ac: &Aircraft) -> Option<FinLoad> {
    let (failure, fin) = (ac.engine_failure.as_ref()?, ac.fin?);
    let limit = failure.rudder_share * fin.rudder_full_effective_deg.unwrap_or(0.0) * DEG_TO_RAD;
    let mut best: Option<FinLoad> = None;
    for &speed in &failure.speeds_kmh {
        let q = ac.q(speed);
        for m in 0..ac.masses.len() {
            for (c, cg) in ac.cgs.iter().enumerate() {
                let x = cg.at_mass(m);
                let force_slope_n = q * fin.area_m2 * ac.aero.fin_lift_slope_per_rad;
                let Some(peak) = failure_peak(
                    failure.yawing_moment_n_m(ac.rho0, speed, x),
                    force_slope_n,
                    fin.center_of_pressure_x_m - x,
                    speed / KMH_PER_MS,
                    ac.masses[m].mass_kg * ac.yaw_radius_m().powi(2),
                    limit,
                ) else {
                    continue;
                };
                if best
                    .as_ref()
                    .is_none_or(|b| peak.side_force_n > b.side_force_n)
                {
                    best = Some(FinLoad {
                        title: "367 Triebwerksausfall".into(),
                        paragraph: FAILURE_PARAGRAPH,
                        mass: m,
                        cg: c,
                        speed_kmh: speed,
                        side_force_n: peak.side_force_n,
                        mass_ratio: None,
                        alleviation: None,
                        rudder_effective_deg: peak.rudder_rad / failure.rudder_share / DEG_TO_RAD,
                        sideslip_rad: peak.side_force_n / force_slope_n - peak.rudder_rad,
                    });
                }
            }
        }
    }
    best
}
