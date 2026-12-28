//! Performance of a propeller airplane in steady flight, ISA, from the drag
//! computed from its parts ([`super::drag`]) and the input `performance`
//! (docs/PROJECT.md "Performance").
//!
//! * Power required P_r = D V = q S C_D(C_L) V at the true speed V, with
//!   C_L = m g / (q S).
//! * Power available P_a = eta P n f(sigma): maximum continuous power P of
//!   the n engines, propeller efficiency eta, power lapse f.
//! * Per altitude: largest level speed (P_a = P_r), speeds of least power
//!   and of best glide, largest rate of climb (P_a - P_r) / (m g); the
//!   service ceiling where it falls to 0.5 m/s.
//! * Range and endurance at the cruise altitude after Breguet for a
//!   propeller airplane (Raymer, "Aircraft Design: A Conceptual
//!   Approach"; Anderson, "Aircraft Performance and Design"), the fuel of
//!   the mass case
//!   less the reserve (`reserve_min` at the maximum continuous power at the
//!   cruise altitude) burnt, without climb and descent:
//!   R = eta / (c g) (L/D) ln(m0 / m1),
//!   E = eta / c (C_L^1.5 / C_D) sqrt(rho S / 2) 2 / g^1.5 (m1^-0.5 - m0^-0.5).
//!
//! The section drag is that of the Reynolds numbers at VC for every speed;
//! no compressibility, no change of eta with speed, the horizontal surface
//! untrimmed (as in the drag).
//!
//! Take-off and landing: [`runway`]. With blade data of the propeller
//! (`performance.propeller`) thrust and efficiency change with the speed
//! ([`propeller`]).

pub mod propeller;
pub mod runway;

use super::derive::extrapolate;
use super::drag::DragModel;
use super::model::{
    DragPenalty, MassCase, MassCategory, PitchControl, PowerLapse, Project, PropellerModelInput,
};
use crate::consts::{isa_density, isa_speed_of_sound, G0, ISA_TROPOPAUSE};
use propeller::Propeller;
use runway::{Runway, RunwayDistances};

/// Rate of climb of the service ceiling [m/s] (100 ft/min).
pub const SERVICE_CEILING_CLIMB_M_S: f64 = 0.508;
/// Step of the lift coefficients of the drag table [-].
const LIFT_STEP: f64 = 0.02;
/// Smallest lift coefficient of the drag table [-]: speeds above it are
/// not searched.
const LEAST_LIFT: f64 = 0.02;
/// Speeds per altitude [-].
const SPEEDS: usize = 400;
/// Step of the altitude table [m].
const ALTITUDE_STEP_M: f64 = 1000.0;
/// Altitudes of the curves of power over speed [m].
pub const CURVE_ALTITUDES_M: [f64; 4] = [0.0, 3000.0, 6000.0, 9000.0];
/// End of the curves of power required: this times the power available
/// at sea level [-].
const CURVE_TOP: f64 = 1.4;
const KMH_PER_M_S: f64 = 3.6;
/// Joule per kWh [J/kWh].
const J_PER_KWH: f64 = 3.6e6;
/// Bisection steps of speed and ceiling [-].
const BISECTIONS: usize = 60;
/// Largest advance ratio of the table of the propeller [-], beyond the
/// zero thrust of a blade set at 55 deg.
const LARGEST_ADVANCE: f64 = 4.0;
/// Speeds of the table of the propeller [-].
const PROPELLER_SPEEDS: usize = 40;
/// Comparison of the blade angles of a fixed propeller: rows to each side
/// of the entered one and their step [deg].
const PITCH_ROWS: i32 = 4;
const PITCH_STEP_DEG: f64 = 2.0;
/// Helical tip Mach number above which the incompressible sections give too
/// much thrust [-] (usual limit of the design of light propellers).
pub const TIP_MACH_LIMIT: f64 = 0.85;
const S_PER_MIN: f64 = 60.0;
const S_PER_H: f64 = 3600.0;

/// Values at one altitude; speeds true [km/h].
#[derive(Clone, Debug, PartialEq)]
pub struct AltitudeRow {
    pub altitude_m: f64,
    /// Thrust power available [kW], at the speed of the best climb.
    pub power_available_kw: f64,
    /// Largest level speed; None: no level flight.
    pub largest_speed_kmh: Option<f64>,
    /// Speed and power of the least power required.
    pub least_power_speed_kmh: f64,
    pub least_power_kw: f64,
    /// Speed of the best glide.
    pub best_glide_speed_kmh: f64,
    /// Largest rate of climb [m/s] (negative: none): with the constant
    /// efficiency at the speed of the least power.
    pub climb_m_s: f64,
    /// Stall speed with `cl_max_clean`.
    pub stall_speed_kmh: f64,
}

/// Power required over true speed at one altitude.
#[derive(Clone, Debug, PartialEq)]
pub struct PowerCurve {
    pub altitude_m: f64,
    /// [speed km/h, power kW].
    pub required: Vec<[f64; 2]>,
    /// [speed km/h, thrust power kW].
    pub available: Vec<[f64; 2]>,
}

/// The propeller at one speed, full power at the cruise altitude.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PropellerPoint {
    pub speed_kmh: f64,
    /// Thrust of all engines [N].
    pub thrust_n: f64,
    pub efficiency: f64,
    /// Blade angle at 0.75 R [deg].
    pub angle_deg: f64,
    pub speed_rpm: f64,
    /// Helical Mach number of the blade tip [-].
    pub tip_mach: f64,
}

/// A fixed propeller set to one blade angle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PitchRow {
    /// Blade angle at 0.75 R [deg].
    pub angle_deg: f64,
    /// Largest level speed at the cruise altitude [km/h true].
    pub largest_speed_kmh: Option<f64>,
    /// Largest rate of climb at sea level [m/s].
    pub climb_m_s: f64,
    /// Take-off distance to 15 m [m]; None without `performance.runway`.
    pub takeoff_m: Option<f64>,
}

/// Performance of one mass case.
#[derive(Clone, Debug, PartialEq)]
pub struct Performance {
    pub mass_case: String,
    pub mass_kg: f64,
    pub fuel_kg: f64,
    /// Reserve [min] and its fuel [kg], part of `fuel_kg`.
    pub reserve_min: f64,
    pub reserve_kg: f64,
    /// Best glide ratio and its lift coefficient.
    pub best_glide: f64,
    pub best_glide_lift: f64,
    /// Largest C_L^1.5 / C_D and its lift coefficient (least power).
    pub endurance_factor: f64,
    pub endurance_lift: f64,
    pub rows: Vec<AltitudeRow>,
    /// Service ceiling [m]; None: above the ISA troposphere (11 km).
    pub ceiling_m: Option<f64>,
    pub cruise_altitude_m: f64,
    /// Largest level speed at the cruise altitude [km/h true].
    pub cruise_speed_kmh: Option<f64>,
    /// Range at the best glide and at the largest speed [km]; endurance at
    /// least power [h], with the fuel less the reserve. None without fuel
    /// beyond the reserve.
    pub range_km: Option<f64>,
    pub range_fast_km: Option<f64>,
    pub endurance_h: Option<f64>,
    /// Take-off and landing; None without `performance.runway` or without a
    /// propeller diameter.
    pub runway: Option<RunwayDistances>,
    pub curves: Vec<PowerCurve>,
    /// The propeller over the speed; empty without blade data.
    pub propeller: Vec<PropellerPoint>,
    /// A fixed propeller with smaller and larger blade angles: the choice
    /// between take-off, climb and cruise; empty otherwise.
    pub pitch_rows: Vec<PitchRow>,
    /// The entered drag penalty; None: the drag is a lower bound.
    pub drag_penalty: Option<DragPenalty>,
    /// Parts without a drag.
    pub missing: Vec<String>,
}

/// The airplane as the performance sees it.
struct Airplane {
    /// (C_L, C_D) rising in C_L.
    table: Vec<(f64, f64)>,
    area_m2: f64,
    weight_n: f64,
    /// Shaft power of all engines at sea level [W].
    power_w: f64,
    /// Propeller efficiency without blade data [-].
    efficiency: f64,
    /// Blade data.
    blades: Option<BladedPropeller>,
    lapse: PowerLapse,
    largest_lift: f64,
}

/// The propeller of one engine and its speed.
struct BladedPropeller {
    propeller: Propeller,
    engines: f64,
    /// Speed at the maximum continuous power [1/s].
    revolutions: f64,
}

impl Airplane {
    fn drag(&self, lift: f64) -> f64 {
        extrapolate(&self.table, lift)
    }

    /// Shaft power of all engines [W].
    fn shaft_w(&self, altitude_m: f64) -> f64 {
        self.power_w * self.lapse_factor(altitude_m)
    }

    /// Thrust power available [W] at the true speed v [m/s].
    fn available_w(&self, altitude_m: f64, v: f64) -> f64 {
        let shaft = self.shaft_w(altitude_m);
        match &self.blades {
            Some(b) => {
                let state = b.propeller.full_power(
                    isa_density(altitude_m),
                    v,
                    shaft / b.engines,
                    b.revolutions,
                );
                b.engines * state.thrust_n * v
            }
            None => self.efficiency * shaft,
        }
    }

    /// Efficiency of the propeller [-] in level flight at the lift
    /// coefficient and the mass, at the rotational speed of the maximum
    /// continuous power (slower at the low-pitch stop); at most the thrust
    /// at full power.
    fn cruise_efficiency(&self, altitude_m: f64, lift: f64, weight_n: f64) -> f64 {
        let Some(b) = &self.blades else {
            return self.efficiency;
        };
        let rho = isa_density(altitude_m);
        let v = (2.0 * weight_n / (rho * self.area_m2 * lift)).sqrt();
        let thrust = weight_n * self.drag(lift) / lift / b.engines;
        b.propeller
            .for_thrust(rho, v, thrust, b.revolutions)
            .unwrap_or_else(|| {
                let power = self.shaft_w(altitude_m) / b.engines;
                b.propeller.full_power(rho, v, power, b.revolutions)
            })
            .efficiency(v)
    }

    /// Power at altitude over that at sea level [-].
    fn lapse_factor(&self, altitude_m: f64) -> f64 {
        let sigma = isa_density(altitude_m) / isa_density(0.0);
        let f = match self.lapse {
            PowerLapse::NaturallyAspirated => 1.132 * sigma - 0.132,
            PowerLapse::DensityPower(n) => sigma.powf(n),
            PowerLapse::FlatRated {
                up_to_altitude_m,
                density_power,
            } => (isa_density(altitude_m) / isa_density(up_to_altitude_m))
                .min(1.0)
                .powf(density_power),
        };
        f.max(0.0)
    }

    /// Power required [W] at the true speed v [m/s] and density rho.
    fn required_w(&self, rho: f64, v: f64) -> f64 {
        let q = 0.5 * rho * v * v;
        let lift = self.weight_n / (q * self.area_m2);
        q * self.area_m2 * self.drag(lift) * v
    }

    /// True speed [m/s] at a lift coefficient.
    fn speed(&self, rho: f64, lift: f64) -> f64 {
        (2.0 * self.weight_n / (rho * self.area_m2 * lift)).sqrt()
    }

    fn row(&self, altitude_m: f64) -> AltitudeRow {
        let rho = isa_density(altitude_m);
        let (slow, fast) = (
            self.speed(rho, self.largest_lift),
            self.speed(rho, LEAST_LIFT),
        );
        let speeds: Vec<f64> = (0..=SPEEDS)
            .map(|k| slow + (fast - slow) * k as f64 / SPEEDS as f64)
            .collect();
        let required: Vec<f64> = speeds.iter().map(|v| self.required_w(rho, *v)).collect();
        let available: Vec<f64> = speeds
            .iter()
            .map(|v| self.available_w(altitude_m, *v))
            .collect();
        let climb = (0..speeds.len())
            .max_by(|a, b| {
                (available[*a] - required[*a]).total_cmp(&(available[*b] - required[*b]))
            })
            .unwrap_or(0);
        let least = (0..speeds.len())
            .min_by(|a, b| required[*a].total_cmp(&required[*b]))
            .unwrap_or(0);
        // the last speed with power to spare, then bisected
        let largest = (0..speeds.len())
            .rev()
            .find(|k| required[*k] <= available[*k])
            .map(|k| {
                if k + 1 == speeds.len() {
                    return speeds[k];
                }
                let (mut low, mut high) = (speeds[k], speeds[k + 1]);
                for _ in 0..BISECTIONS {
                    let mid = 0.5 * (low + high);
                    if self.required_w(rho, mid) <= self.available_w(altitude_m, mid) {
                        low = mid;
                    } else {
                        high = mid;
                    }
                }
                low
            });
        let best_glide_lift = self.best(|l, d| l / d).1;
        AltitudeRow {
            altitude_m,
            power_available_kw: available[climb] / 1e3,
            largest_speed_kmh: largest.map(|v| v * KMH_PER_M_S),
            least_power_speed_kmh: speeds[least] * KMH_PER_M_S,
            least_power_kw: required[least] / 1e3,
            best_glide_speed_kmh: self.speed(rho, best_glide_lift) * KMH_PER_M_S,
            climb_m_s: (available[climb] - required[climb]) / self.weight_n,
            stall_speed_kmh: slow * KMH_PER_M_S,
        }
    }

    /// Largest value of `f(C_L, C_D)` over the table and its C_L.
    fn best(&self, f: impl Fn(f64, f64) -> f64) -> (f64, f64) {
        self.table
            .iter()
            .map(|(l, d)| (f(*l, *d), *l))
            .fold(
                (f64::NEG_INFINITY, 0.0),
                |a, b| if b.0 > a.0 { b } else { a },
            )
    }

    fn climb_m_s(&self, altitude_m: f64) -> f64 {
        self.row(altitude_m).climb_m_s
    }

    /// Endurance [s] at the constant C_L with the factor C_L^1.5 / C_D and
    /// the density rho, burning from the mass m0 to m1 [kg]; `specific`:
    /// thrust power per fuel flow, eta / c [J/kg].
    fn endurance_s(&self, specific: f64, factor: f64, rho: f64, m0: f64, m1: f64) -> f64 {
        specific * factor * (0.5 * rho * self.area_m2).sqrt() * 2.0 / G0.powf(1.5)
            * (m1.powf(-0.5) - m0.powf(-0.5))
    }
}

/// Range [m] at the constant glide ratio, burning from the mass m0 to m1
/// [kg]; `specific`: thrust power per fuel flow, eta / c [J/kg].
fn range_m(specific: f64, glide: f64, m0: f64, m1: f64) -> f64 {
    specific / G0 * glide * (m0 / m1).ln()
}

/// The performance of the mass case `mass_case` (index).
pub fn compute(project: &Project, mass_case: usize) -> Result<Performance, String> {
    let input = project
        .performance
        .as_ref()
        .ok_or("keine Eingabe performance")?;
    let case = project
        .mass_cases
        .get(mass_case)
        .ok_or("Massenfall nicht gefunden")?;
    let engine = project
        .load_cases
        .regulation
        .as_ref()
        .and_then(|r| r.engine.as_ref())
        .ok_or("kein Triebwerk (load_cases.regulation.engine)")?;
    let engines = if super::regulation::engine_on_wing(project) {
        2.0
    } else {
        1.0
    };
    let largest_lift = project
        .aerodynamics
        .cl_max_clean
        .ok_or("aerodynamics.cl_max_clean fehlt")?;
    let speed_kmh = project
        .speeds_kmh
        .get("VC")
        .copied()
        .ok_or("speeds_kmh.VC fehlt")?;
    let model = DragModel::new(project, speed_kmh)?;
    let steps = ((largest_lift - LEAST_LIFT) / LIFT_STEP).ceil().max(1.0) as usize;
    let table: Vec<(f64, f64)> = (0..=steps)
        .map(|k| {
            let lift = LEAST_LIFT + (largest_lift - LEAST_LIFT) * k as f64 / steps as f64;
            (lift, model.total(lift))
        })
        .collect();
    let area_m2 = super::derive::derive(project, 0.25).wing.area_m2;
    let weight_n = case.mass_kg * G0;
    let bladed = |p: &PropellerModelInput| -> Result<BladedPropeller, String> {
        let engine_propeller = engine.propeller.as_ref();
        let (diameter, count) = engine_propeller
                .and_then(|e| Some((e.diameter_m, e.blades?)))
                .ok_or("performance.propeller braucht Durchmesser und Blattzahl (load_cases.regulation.engine.propeller)")?;
        let revolutions = engine.propeller_rpm / S_PER_MIN;
        // fastest speed searched, at the largest altitude
        let fastest =
            (2.0 * weight_n / (isa_density(ISA_TROPOPAUSE) * area_m2 * LEAST_LIFT)).sqrt();
        let advance = (fastest / (revolutions * diameter)).min(LARGEST_ADVANCE);
        Ok(BladedPropeller {
            propeller: Propeller::new(p, count, diameter, advance),
            engines,
            revolutions,
        })
    };
    let blades = input.propeller.as_ref().map(bladed).transpose()?;
    let mut airplane = Airplane {
        table,
        area_m2,
        weight_n,
        power_w: engine.power_kw * 1e3 * engines,
        efficiency: input.propeller_efficiency,
        blades,
        lapse: input.power_lapse,
        largest_lift,
    };
    let altitudes = (0..)
        .map(|k| k as f64 * ALTITUDE_STEP_M)
        .take_while(|h| *h <= ISA_TROPOPAUSE);
    let rows: Vec<AltitudeRow> = altitudes.map(|h| airplane.row(h)).collect();
    let ceiling_m = ceiling(&airplane);
    let (best_glide, best_glide_lift) = airplane.best(|l, d| l / d);
    let (endurance_factor, endurance_lift) = airplane.best(|l, d| l.powf(1.5) / d);
    let cruise = airplane.row(input.cruise_altitude_m);
    // fuel per joule of shaft power [kg/J]
    let consumption = input.fuel_consumption_kg_per_kwh / J_PER_KWH;
    let fuel_kg = fuel_kg(project, case);
    // the reserve at the power of the largest level speed, the maximum
    // continuous power at the cruise altitude
    let reserve_min = input.reserve_min.unwrap_or(0.0);
    let reserve_kg =
        airplane.shaft_w(input.cruise_altitude_m) * consumption * reserve_min * S_PER_MIN;
    let trip_kg = fuel_kg - reserve_kg;
    let (m0, m1) = (case.mass_kg, case.mass_kg - trip_kg);
    let burnt = trip_kg > 0.0 && m1 > 0.0;
    // thrust power per fuel flow at a lift coefficient, for the mean mass
    let specific = |lift: f64| {
        let mean = 0.5 * (m0 + m1) * G0;
        airplane.cruise_efficiency(input.cruise_altitude_m, lift, mean) / consumption
    };
    let range = |lift: f64| range_m(specific(lift), lift / airplane.drag(lift), m0, m1) / 1e3;
    let fast_lift = cruise.largest_speed_kmh.map(|v| {
        let rho = isa_density(input.cruise_altitude_m);
        let v = v / KMH_PER_M_S;
        airplane.weight_n / (0.5 * rho * v * v * airplane.area_m2)
    });
    let rho_cruise = isa_density(input.cruise_altitude_m);
    let endurance_s = airplane.endurance_s(
        specific(endurance_lift),
        endurance_factor,
        rho_cruise,
        m0,
        m1,
    );
    let runway_model =
        input
            .runway
            .as_ref()
            .zip(engine.propeller.as_ref())
            .map(|(runway, propeller)| {
                let power_kw = engine.takeoff_power_kw.unwrap_or(engine.power_kw);
                Runway {
                    input: runway,
                    power_w: power_kw * 1e3,
                    revolutions: engine.takeoff_propeller_rpm.unwrap_or(engine.propeller_rpm)
                        / S_PER_MIN,
                    engines,
                    disc_area_m2: 0.25 * std::f64::consts::PI * propeller.diameter_m.powi(2),
                    flap_lift: project.aerodynamics.cl_max_flaps.unwrap_or(largest_lift),
                }
            });
    let runway = runway_model.as_ref().map(|r| r.distances(&airplane));
    let curves = CURVE_ALTITUDES_M
        .iter()
        .map(|&h| {
            let rho = isa_density(h);
            let (slow, fast) = (
                airplane.speed(rho, largest_lift),
                airplane.speed(rho, LEAST_LIFT.max(0.08)),
            );
            // up to a power a little above that available at sea level
            let top = CURVE_TOP * airplane.efficiency * airplane.shaft_w(0.0) / 1e3;
            let required: Vec<[f64; 2]> = (0..=100)
                .map(|k| {
                    let v = slow + (fast - slow) * k as f64 / 100.0;
                    [v * KMH_PER_M_S, airplane.required_w(rho, v) / 1e3]
                })
                .take_while(|p| p[1] <= top)
                .collect();
            let available = required
                .iter()
                .map(|p| [p[0], airplane.available_w(h, p[0] / KMH_PER_M_S) / 1e3])
                // beyond the speed of no thrust the propeller brakes
                .take_while(|p| p[1] >= 0.0)
                .collect();
            PowerCurve {
                altitude_m: h,
                required,
                available,
            }
        })
        .collect();
    let propeller = propeller_points(&airplane, input.cruise_altitude_m, cruise.largest_speed_kmh);
    let (range_km, range_fast_km) = (
        burnt.then(|| range(best_glide_lift)),
        fast_lift.filter(|_| burnt).map(range),
    );
    // the fixed propeller with other blade angles
    let mut pitch_rows = Vec::new();
    if let Some(p) = &input.propeller {
        if let PitchControl::Fixed { angle_deg } = p.pitch {
            for k in -PITCH_ROWS..=PITCH_ROWS {
                let angle_deg = angle_deg + f64::from(k) * PITCH_STEP_DEG;
                if !(angle_deg > 0.0 && angle_deg < 90.0) {
                    continue;
                }
                airplane.blades = Some(bladed(&PropellerModelInput {
                    pitch: PitchControl::Fixed { angle_deg },
                    ..p.clone()
                })?);
                pitch_rows.push(PitchRow {
                    angle_deg,
                    largest_speed_kmh: airplane.row(input.cruise_altitude_m).largest_speed_kmh,
                    climb_m_s: airplane.climb_m_s(0.0),
                    takeoff_m: runway_model
                        .as_ref()
                        .and_then(|r| r.distances(&airplane).takeoff_m),
                });
            }
        }
    }
    Ok(Performance {
        mass_case: case.name.clone(),
        mass_kg: case.mass_kg,
        fuel_kg,
        reserve_min,
        reserve_kg,
        best_glide,
        best_glide_lift,
        endurance_factor,
        endurance_lift,
        rows,
        ceiling_m,
        cruise_altitude_m: input.cruise_altitude_m,
        cruise_speed_kmh: cruise.largest_speed_kmh,
        range_km,
        range_fast_km,
        endurance_h: burnt.then_some(endurance_s / S_PER_H),
        runway,
        curves,
        propeller,
        pitch_rows,
        drag_penalty: project.aerodynamics.drag_penalty.clone(),
        missing: model.missing.clone(),
    })
}

/// The propeller at full power from [`PROPELLER_SPEEDS`] speeds up to the
/// largest level speed.
fn propeller_points(
    airplane: &Airplane,
    altitude_m: f64,
    largest_speed_kmh: Option<f64>,
) -> Vec<PropellerPoint> {
    let Some((b, fastest)) = airplane.blades.as_ref().zip(largest_speed_kmh) else {
        return Vec::new();
    };
    let rho = isa_density(altitude_m);
    let power = airplane.shaft_w(altitude_m) / b.engines;
    (1..=PROPELLER_SPEEDS)
        .map(|k| {
            let v = fastest / KMH_PER_M_S * k as f64 / PROPELLER_SPEEDS as f64;
            let s = b.propeller.full_power(rho, v, power, b.revolutions);
            let tip = std::f64::consts::PI * b.propeller.diameter_m * s.revolutions;
            PropellerPoint {
                speed_kmh: v * KMH_PER_M_S,
                thrust_n: b.engines * s.thrust_n,
                efficiency: s.efficiency(v),
                angle_deg: s.angle_deg,
                speed_rpm: s.revolutions * S_PER_MIN,
                tip_mach: tip.hypot(v) / isa_speed_of_sound(altitude_m),
            }
        })
        .collect()
}

/// Fuel of a mass case [kg]: the wing tanks and the loaded fuel items of
/// the mass breakdown (both sides of a mirrored one).
fn fuel_kg(project: &Project, case: &MassCase) -> f64 {
    let items = project.mass_breakdown.as_ref().map_or(0.0, |b| {
        case.loading_kg
            .iter()
            .filter_map(|(name, mass)| {
                let item = b.items.iter().find(|i| &i.name == name)?;
                let sides = if item.mirrored { 2.0 } else { 1.0 };
                (item.category == MassCategory::Fuel).then_some(sides * mass)
            })
            .sum()
    });
    case.fuel_kg + items
}

/// Altitude where the largest rate of climb falls to that of the service
/// ceiling; None above the troposphere, Some(0) without it at sea level.
fn ceiling(airplane: &Airplane) -> Option<f64> {
    let excess = |h: f64| airplane.climb_m_s(h) - SERVICE_CEILING_CLIMB_M_S;
    if excess(0.0) <= 0.0 {
        return Some(0.0);
    }
    if excess(ISA_TROPOPAUSE) > 0.0 {
        return None;
    }
    let (mut low, mut high) = (0.0, ISA_TROPOPAUSE);
    for _ in 0..BISECTIONS / 2 {
        let mid = 0.5 * (low + high);
        if excess(mid) > 0.0 {
            low = mid;
        } else {
            high = mid;
        }
    }
    Some(0.5 * (low + high))
}

/// The performance as text.
pub fn to_listing(p: &Performance) -> String {
    let opt =
        |v: Option<f64>, digits: usize| v.map_or("–".to_string(), |v| format!("{v:.digits$}"));
    let mut text = format!(
        " Flugleistungen, Massenfall {} ({:.0} kg, Kraftstoff {:.0} kg), ISA, Dauerleistung\n \
         Widerstand aus den Teilen, Profile bei der Reynoldszahl von VC, {}\n\n \
         beste Gleitzahl {:.1} bei CL {:.2}; kleinste Sinkleistung bei CL {:.2}\n\n",
        p.mass_case,
        p.mass_kg,
        p.fuel_kg,
        match &p.drag_penalty {
            Some(d) => format!(
                "Zuschlag {:.0} %{} und {:.3} m² Fahrwerk, {:.3} m² Sonstiges",
                100.0 * d.fraction,
                d.induced_fraction.map_or(String::new(), |f| format!(
                    " (induziert {:.0} %)",
                    100.0 * f
                )),
                d.landing_gear_area_m2,
                d.other_area_m2
            ),
            None => "ohne Zuschlag für Fahrwerk, Kühlung und Interferenz: Geschwindigkeiten und \
                     Reichweiten zu hoch"
                .to_string(),
        },
        p.best_glide,
        p.best_glide_lift,
        p.endurance_lift
    );
    text += "   Höhe   P verf.  V max    V Stall  V min.Leist.  P min   V beste Gl.  Steigen\n";
    text += "    [m]    [kW]   [km/h]   [km/h]    [km/h]      [kW]     [km/h]     [m/s]\n";
    for r in &p.rows {
        text += &format!(
            "  {:5.0}  {:6.1}  {:>6}   {:6.0}    {:6.0}     {:6.1}     {:6.0}    {:6.2}\n",
            r.altitude_m,
            r.power_available_kw,
            opt(r.largest_speed_kmh, 0),
            r.stall_speed_kmh,
            r.least_power_speed_kmh,
            r.least_power_kw,
            r.best_glide_speed_kmh,
            r.climb_m_s
        );
    }
    text += &format!(
        "\n Dienstgipfelhöhe (Steigen {SERVICE_CEILING_CLIMB_M_S} m/s): {}\n \
         Reiseflughöhe {:.0} m: V max {} km/h (wahre Geschwindigkeit)\n \
         Reichweite bei bester Gleitzahl {} km, bei V max {} km; Flugdauer {} h\n \
         (Breguet, Kraftstoff des Massenfalls {}, ohne Steig- und Sinkflug)\n",
        p.ceiling_m
            .map_or("über 11000 m".to_string(), |h| format!("{h:.0} m")),
        p.cruise_altitude_m,
        opt(p.cruise_speed_kmh, 0),
        opt(p.range_km, 0),
        opt(p.range_fast_km, 0),
        opt(p.endurance_h, 1),
        if p.reserve_min > 0.0 {
            format!(
                "abzüglich {:.0} kg Reserve für {:.0} min mit Dauerleistung",
                p.reserve_kg, p.reserve_min
            )
        } else {
            "ohne Reserve".to_string()
        }
    );
    if let Some(r) = &p.runway {
        text += &format!(
            " Platzhöhe {:.0} m: Startrollstrecke {} m, Startstrecke bis 15 m Höhe {} m;\n \
             Landerollstrecke {:.0} m, Landestrecke aus 15 m Höhe {:.0} m (Masse des Massenfalls)\n",
            r.altitude_m,
            opt(r.takeoff_roll_m, 0),
            opt(r.takeoff_m, 0),
            r.landing_roll_m,
            r.landing_m
        );
    }
    if !p.propeller.is_empty() {
        text +=
            "\n Propeller mit Dauerleistung in Reiseflughöhe (Blattelemente und Strahltheorie)\n";
        text += "      V      Schub  Wirkungsgrad  Blattwinkel  Drehzahl  Mach Blattspitze\n";
        text += "   [km/h]     [N]       [-]          [°]       [1/min]        [-]\n";
        let every = PROPELLER_SPEEDS / 8;
        for s in p.propeller.iter().skip(every - 1).step_by(every) {
            text += &format!(
                "   {:6.0}  {:7.0}     {:5.3}        {:5.1}      {:6.0}        {:4.2}\n",
                s.speed_kmh, s.thrust_n, s.efficiency, s.angle_deg, s.speed_rpm, s.tip_mach
            );
        }
        if p.propeller.iter().any(|s| s.tip_mach > TIP_MACH_LIMIT) {
            text += &format!(
                "   Blattspitze über Mach {TIP_MACH_LIMIT}: der Schub ist dort zu hoch gerechnet (ohne Kompressibilität)\n"
            );
        }
    }
    if !p.pitch_rows.is_empty() {
        text += "\n Starrer Propeller, Wahl des Blattwinkels\n";
        text += "   Blattwinkel  V max Reiseflughöhe  Steigen am Boden  Startstrecke bis 15 m\n";
        text += "       [°]            [km/h]              [m/s]                [m]\n";
        for r in &p.pitch_rows {
            text += &format!(
                "      {:5.1}            {:>5}               {:5.2}              {:>5}\n",
                r.angle_deg,
                opt(r.largest_speed_kmh, 0),
                r.climb_m_s,
                opt(r.takeoff_m, 0)
            );
        }
    }
    for m in &p.missing {
        text += &format!("   fehlt: {m}\n");
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parabolic() -> Airplane {
        let (cd0, k) = (0.025, 1.0 / (std::f64::consts::PI * 8.0 * 0.8));
        Airplane {
            table: (1..=150)
                .map(|i| {
                    let l = 0.01 * i as f64;
                    (l, cd0 + k * l * l)
                })
                .collect(),
            area_m2: 12.0,
            weight_n: 1000.0 * G0,
            power_w: 150e3,
            efficiency: 0.8,
            blades: None,
            lapse: PowerLapse::NaturallyAspirated,
            largest_lift: 1.5,
        }
    }

    /// Range and endurance against the flight in small steps of the fuel:
    /// at the constant C_L the speed follows the falling weight, the fuel
    /// flow is c D V / eta.
    #[test]
    fn range_and_endurance_against_fuel_steps() {
        const STEPS: usize = 20_000;
        let (eta, consumption) = (0.8, 0.3 / 3.6e6);
        let rho = isa_density(2400.0);
        let airplane = parabolic();
        let (m0, m1) = (1000.0, 850.0);
        // (distance [m], time [s]) at the constant C_L
        let fly = |lift: f64| {
            let dm = (m0 - m1) / STEPS as f64;
            (0..STEPS).fold((0.0, 0.0), |(s, t), k| {
                let weight = (m0 - (k as f64 + 0.5) * dm) * G0;
                let v = (2.0 * weight / (rho * airplane.area_m2 * lift)).sqrt();
                let drag = weight * airplane.drag(lift) / lift;
                let dt = eta * dm / (consumption * drag * v);
                (s + v * dt, t + dt)
            })
        };
        let (glide, lift) = airplane.best(|l, d| l / d);
        let range = range_m(eta / consumption, glide, m0, m1);
        assert!((range / fly(lift).0 - 1.0).abs() < 1e-6);
        let (factor, lift) = airplane.best(|l, d| l.powf(1.5) / d);
        let endurance = airplane.endurance_s(eta / consumption, factor, rho, m0, m1);
        assert!((endurance / fly(lift).1 - 1.0).abs() < 1e-6);
    }

    /// Constant to the altitude, then with the density above it.
    #[test]
    fn flat_rated_power() {
        let airplane = Airplane {
            lapse: PowerLapse::FlatRated {
                up_to_altitude_m: 5000.0,
                density_power: 1.0,
            },
            ..parabolic()
        };
        assert_eq!(airplane.lapse_factor(0.0), 1.0);
        assert_eq!(airplane.lapse_factor(5000.0), 1.0);
        let above = isa_density(9000.0) / isa_density(5000.0);
        assert!((airplane.lapse_factor(9000.0) - above).abs() < 1e-12);
    }

    /// Blade data without the number of blades, a stop below the other and a
    /// runway without a propeller are refused with their path.
    #[test]
    fn incomplete_propeller_is_refused() {
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../examples/legacy/LEGACY_PROJECT.json"
        );
        let project = super::super::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
        let errors = |change: &dyn Fn(&mut Project)| -> Vec<String> {
            let mut p = project.clone();
            change(&mut p);
            let list = super::super::validate(&p);
            list.iter().map(|e| e.to_string()).collect()
        };
        assert!(errors(&|_| ()).is_empty());
        let engine = |p: &mut Project, f: &dyn Fn(&mut super::super::model::EngineInput)| {
            f(p.load_cases
                .regulation
                .as_mut()
                .unwrap()
                .engine
                .as_mut()
                .unwrap())
        };
        let list = errors(&|p| engine(p, &|e| e.propeller.as_mut().unwrap().blades = None));
        assert!(
            list.len() == 1 && list[0].contains("performance.propeller"),
            "{list:?}"
        );
        let list = errors(&|p| engine(p, &|e| e.propeller = None));
        assert!(
            list.iter().any(|e| e.contains("performance.runway")),
            "{list:?}"
        );
        let list = errors(&|p| {
            let performance = p.performance.as_mut().unwrap();
            performance.propeller.as_mut().unwrap().pitch = PitchControl::ConstantSpeed {
                least_deg: 40.0,
                largest_deg: 20.0,
            };
        });
        assert!(list.len() == 1 && list[0].contains("pitch"), "{list:?}");
    }

    /// Parabolic polar: least power at C_L = sqrt(3 C_D0 pi A e), best glide
    /// at sqrt(C_D0 pi A e) with L/D = sqrt(pi A e / C_D0) / 2; the speed of
    /// least power is 3^-1/4 of that of best glide.
    #[test]
    fn parabolic_polar() {
        let (cd0, k) = (0.025, 1.0 / (std::f64::consts::PI * 8.0 * 0.8));
        let airplane = parabolic();
        let (glide, lift) = airplane.best(|l, d| l / d);
        assert!((glide - 0.5 / (cd0 * k).sqrt()).abs() < 0.01 * glide);
        assert!((lift - (cd0 / k).sqrt()).abs() < 0.02);
        let row = airplane.row(0.0);
        let ratio = row.least_power_speed_kmh / row.best_glide_speed_kmh;
        assert!((ratio - 3f64.powf(-0.25)).abs() < 0.02, "{ratio}");
        // largest speed: power available equals power required
        let v = row.largest_speed_kmh.unwrap() / KMH_PER_M_S;
        let required = airplane.required_w(isa_density(0.0), v);
        assert!((required / airplane.available_w(0.0, v) - 1.0).abs() < 1e-6);
        // the climb falls with the altitude, the ceiling is where it ends
        assert!(airplane.row(3000.0).climb_m_s < row.climb_m_s);
        let h = ceiling(&airplane).unwrap();
        assert!((airplane.climb_m_s(h) - SERVICE_CEILING_CLIMB_M_S).abs() < 0.01);
    }
}
