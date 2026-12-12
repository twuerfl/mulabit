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
//!   burnt, without reserve, climb and descent:
//!   R = eta / (c g) (L/D) ln(m0 / m1),
//!   E = eta / c (C_L^1.5 / C_D) sqrt(rho S / 2) 2 / g^1.5 (m1^-0.5 - m0^-0.5).
//!
//! The section drag is that of the Reynolds numbers at VC for every speed;
//! no compressibility, no change of eta with speed, the horizontal surface
//! untrimmed (as in the drag).

use super::drag::DragModel;
use super::model::{DragPenalty, MassCase, MassCategory, PowerLapse, Project};
use crate::consts::{isa_density, G0, ISA_TROPOPAUSE};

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

/// Values at one altitude; speeds true [km/h].
#[derive(Clone, Debug, PartialEq)]
pub struct AltitudeRow {
    pub altitude_m: f64,
    /// Power available [kW].
    pub power_available_kw: f64,
    /// Largest level speed; None: no level flight.
    pub largest_speed_kmh: Option<f64>,
    /// Speed and power of the least power required.
    pub least_power_speed_kmh: f64,
    pub least_power_kw: f64,
    /// Speed of the best glide.
    pub best_glide_speed_kmh: f64,
    /// Largest rate of climb [m/s] (negative: none), at the speed of the
    /// least power.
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
    pub available_kw: f64,
}

/// Performance of one mass case.
#[derive(Clone, Debug, PartialEq)]
pub struct Performance {
    pub mass_case: String,
    pub mass_kg: f64,
    pub fuel_kg: f64,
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
    /// least power [h]. None without fuel.
    pub range_km: Option<f64>,
    pub range_fast_km: Option<f64>,
    pub endurance_h: Option<f64>,
    pub curves: Vec<PowerCurve>,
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
    /// Shaft power of all engines at sea level times eta [W].
    power_w: f64,
    lapse: PowerLapse,
    largest_lift: f64,
}

impl Airplane {
    fn drag(&self, lift: f64) -> f64 {
        let p = &self.table;
        let k = p.partition_point(|q| q.0 < lift).clamp(1, p.len() - 1);
        let ((x0, y0), (x1, y1)) = (p[k - 1], p[k]);
        y0 + (lift - x0) * (y1 - y0) / (x1 - x0)
    }

    fn available_w(&self, altitude_m: f64) -> f64 {
        let sigma = isa_density(altitude_m) / isa_density(0.0);
        let f = match self.lapse {
            PowerLapse::NaturallyAspirated => 1.132 * sigma - 0.132,
            PowerLapse::DensityPower(n) => sigma.powf(n),
        };
        self.power_w * f.max(0.0)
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
        let available = self.available_w(altitude_m);
        let (slow, fast) = (
            self.speed(rho, self.largest_lift),
            self.speed(rho, LEAST_LIFT),
        );
        let speeds: Vec<f64> = (0..=SPEEDS)
            .map(|k| slow + (fast - slow) * k as f64 / SPEEDS as f64)
            .collect();
        let required: Vec<f64> = speeds.iter().map(|v| self.required_w(rho, *v)).collect();
        let least = (0..speeds.len())
            .min_by(|a, b| required[*a].total_cmp(&required[*b]))
            .unwrap_or(0);
        // the last speed with power to spare, then bisected
        let largest = (0..speeds.len())
            .rev()
            .find(|k| required[*k] <= available)
            .map(|k| {
                if k + 1 == speeds.len() {
                    return speeds[k];
                }
                let (mut low, mut high) = (speeds[k], speeds[k + 1]);
                for _ in 0..BISECTIONS {
                    let mid = 0.5 * (low + high);
                    if self.required_w(rho, mid) <= available {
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
            power_available_kw: available / 1e3,
            largest_speed_kmh: largest.map(|v| v * KMH_PER_M_S),
            least_power_speed_kmh: speeds[least] * KMH_PER_M_S,
            least_power_kw: required[least] / 1e3,
            best_glide_speed_kmh: self.speed(rho, best_glide_lift) * KMH_PER_M_S,
            // the power available does not change with the speed: the
            // best climb is at the least power required
            climb_m_s: (available - required[least]) / self.weight_n,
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
    let airplane = Airplane {
        table,
        area_m2: super::derive::derive(project, 0.25).wing.area_m2,
        weight_n: case.mass_kg * G0,
        power_w: input.propeller_efficiency * engine.power_kw * 1e3 * engines,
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
    let eta = input.propeller_efficiency;
    let fuel_kg = fuel_kg(project, case);
    let (m0, m1) = (case.mass_kg, case.mass_kg - fuel_kg);
    let burnt = fuel_kg > 0.0 && m1 > 0.0;
    let range = |glide: f64| eta / (consumption * G0) * glide * (m0 / m1).ln() / 1e3;
    let fast_glide = cruise.largest_speed_kmh.map(|v| {
        let rho = isa_density(input.cruise_altitude_m);
        let v = v / KMH_PER_M_S;
        let lift = airplane.weight_n / (0.5 * rho * v * v * airplane.area_m2);
        lift / airplane.drag(lift)
    });
    let rho_cruise = isa_density(input.cruise_altitude_m);
    let endurance_s =
        eta / consumption * endurance_factor * (0.5 * rho_cruise * airplane.area_m2).sqrt() * 2.0
            / G0.powf(1.5)
            * (m1.powf(-0.5) - m0.powf(-0.5));
    let curves = CURVE_ALTITUDES_M
        .iter()
        .map(|&h| {
            let rho = isa_density(h);
            let (slow, fast) = (
                airplane.speed(rho, largest_lift),
                airplane.speed(rho, LEAST_LIFT.max(0.08)),
            );
            // up to a power a little above that available at sea level
            let top = CURVE_TOP * airplane.available_w(0.0) / 1e3;
            let required = (0..=100)
                .map(|k| {
                    let v = slow + (fast - slow) * k as f64 / 100.0;
                    [v * KMH_PER_M_S, airplane.required_w(rho, v) / 1e3]
                })
                .take_while(|p| p[1] <= top)
                .collect();
            PowerCurve {
                altitude_m: h,
                required,
                available_kw: airplane.available_w(h) / 1e3,
            }
        })
        .collect();
    Ok(Performance {
        mass_case: case.name.clone(),
        mass_kg: case.mass_kg,
        fuel_kg,
        best_glide,
        best_glide_lift,
        endurance_factor,
        endurance_lift,
        rows,
        ceiling_m,
        cruise_altitude_m: input.cruise_altitude_m,
        cruise_speed_kmh: cruise.largest_speed_kmh,
        range_km: burnt.then(|| range(best_glide)),
        range_fast_km: fast_glide.filter(|_| burnt).map(range),
        endurance_h: burnt.then_some(endurance_s / 3600.0),
        curves,
        drag_penalty: project.aerodynamics.drag_penalty.clone(),
        missing: model.missing.clone(),
    })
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
                "Zuschlag {:.0} % und {:.3} m² Fahrwerk, {:.3} m² Sonstiges",
                100.0 * d.fraction,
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
         (Breguet, der ganze Kraftstoff des Massenfalls, ohne Reserve, Steig- und Sinkflug)\n",
        p.ceiling_m
            .map_or("über 11000 m".to_string(), |h| format!("{h:.0} m")),
        p.cruise_altitude_m,
        opt(p.cruise_speed_kmh, 0),
        opt(p.range_km, 0),
        opt(p.range_fast_km, 0),
        opt(p.endurance_h, 1)
    );
    for m in &p.missing {
        text += &format!("   fehlt: {m}\n");
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Parabolic polar: least power at C_L = sqrt(3 C_D0 pi A e), best glide
    /// at sqrt(C_D0 pi A e) with L/D = sqrt(pi A e / C_D0) / 2; the speed of
    /// least power is 3^-1/4 of that of best glide.
    #[test]
    fn parabolic_polar() {
        let (cd0, k) = (0.025, 1.0 / (std::f64::consts::PI * 8.0 * 0.8));
        let table = (1..=150)
            .map(|i| {
                let l = 0.01 * i as f64;
                (l, cd0 + k * l * l)
            })
            .collect();
        let airplane = Airplane {
            table,
            area_m2: 12.0,
            weight_n: 1000.0 * G0,
            power_w: 0.8 * 150e3,
            lapse: PowerLapse::NaturallyAspirated,
            largest_lift: 1.5,
        };
        let (glide, lift) = airplane.best(|l, d| l / d);
        assert!((glide - 0.5 / (cd0 * k).sqrt()).abs() < 0.01 * glide);
        assert!((lift - (cd0 / k).sqrt()).abs() < 0.02);
        let row = airplane.row(0.0);
        let ratio = row.least_power_speed_kmh / row.best_glide_speed_kmh;
        assert!((ratio - 3f64.powf(-0.25)).abs() < 0.02, "{ratio}");
        // largest speed: power available equals power required
        let v = row.largest_speed_kmh.unwrap() / KMH_PER_M_S;
        let required = airplane.required_w(isa_density(0.0), v);
        assert!((required / airplane.available_w(0.0) - 1.0).abs() < 1e-6);
        // the climb falls with the altitude, the ceiling is where it ends
        assert!(airplane.row(3000.0).climb_m_s < row.climb_m_s);
        let h = ceiling(&airplane).unwrap();
        assert!((airplane.climb_m_s(h) - SERVICE_CEILING_CLIMB_M_S).abs() < 0.01);
    }
}
