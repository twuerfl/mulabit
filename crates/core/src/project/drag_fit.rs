//! Shares of the drag penalty from measured points
//! (`aerodynamics.drag_measurements`; docs/PROJECT.md "Penalty from measured
//! points").
//!
//! The measured drag is described by the computed one,
//! C_D = (1 + a) C_D,parasite(C_L) + (1 + b) C_D,induced(C_L) + known area / S,
//! with a = `drag_penalty.fraction` and b = `drag_penalty.induced_fraction`
//! by least squares of C_D over the points. A steady level flight gives
//! C_L = 2 m g / (rho V^2 S) and C_D = 2 eta P / (rho V^3 S).
//!
//! Two shares need points at clearly different lift; otherwise only the
//! parasite share is found and the entered induced share stays. A share is
//! never negative: the computed drag has no part that is too large by design,
//! so a negative one is set to zero and the other found again.

use super::drag::DragModel;
use super::model::{DragMeasurements, Project};
use crate::consts::{isa_density, G0, ISA_LAPSE, ISA_T0, ISA_TROPOPAUSE};

/// Least ratio of the largest to the smallest lift coefficient for two
/// shares [-]: the induced drag then changes by more than its double.
const LEAST_LIFT_RATIO: f64 = 1.5;
/// Fewest points for two shares [-].
const LEAST_POINTS: usize = 3;
const KMH_PER_M_S: f64 = 3.6;
const KELVIN_AT_0_C: f64 = 273.15;
/// The shares are entered in steps of 0.1 %.
const SHARE_STEPS: f64 = 1000.0;

/// One measured point beside the computed drag.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FitPoint {
    pub lift_coefficient: f64,
    /// Measured, with the wing area of the project [-].
    pub measured: f64,
    /// Computed without penalty: parasite and induced [-].
    pub parasite: f64,
    pub induced: f64,
    /// Computed with the shares found [-].
    pub fitted: f64,
}

/// The shares found.
#[derive(Clone, Debug, PartialEq)]
pub struct DragFit {
    pub points: Vec<FitPoint>,
    pub fraction: f64,
    pub induced_fraction: f64,
    /// The induced share was found, not taken over from the project.
    pub induced_found: bool,
    /// A share came out negative and was set to zero.
    pub limited: bool,
    /// Root mean square and largest deviation fitted / measured - 1 [-].
    pub deviation: f64,
    pub largest_deviation: f64,
}

/// Density [kg/m^3] at a pressure altitude and a temperature.
fn density(altitude_m: f64, temperature_c: Option<f64>) -> f64 {
    let standard = isa_density(altitude_m);
    let Some(t) = temperature_c else {
        return standard;
    };
    // same pressure: the density goes with 1 / T
    standard * (ISA_T0 - ISA_LAPSE * altitude_m) / (t + KELVIN_AT_0_C)
}

/// Checks the entered points.
pub(super) fn validate(m: &DragMeasurements, error: &mut dyn FnMut(&str, String)) {
    let positive = |v: f64| v.is_finite() && v > 0.0;
    let at = |field: &str| format!("aerodynamics.drag_measurements.{field}");
    for (k, p) in m.polar.iter().enumerate() {
        if !(positive(p.lift_coefficient) && positive(p.drag_coefficient)) {
            error(
                &at(&format!("polar[{k}]")),
                "coefficients must be > 0".into(),
            );
        }
    }
    for (k, f) in m.flights.iter().enumerate() {
        let valid = positive(f.true_speed_kmh)
            && positive(f.mass_kg)
            && positive(f.shaft_power_kw)
            && (0.0..=ISA_TROPOPAUSE).contains(&f.altitude_m)
            && f.temperature_c.is_none_or(|t| (-90.0..=60.0).contains(&t));
        if !valid {
            error(
                &at(&format!("flights[{k}]")),
                "speed, mass and power must be > 0, altitude between 0 and 11000 m, temperature \
                 between -90 and 60 deg C"
                    .into(),
            );
        }
    }
    for (name, value) in [
        ("reference_area_m2", m.reference_area_m2),
        ("speed_kmh", m.speed_kmh),
        ("propeller_efficiency", m.propeller_efficiency),
    ] {
        if value.is_some_and(|v| !positive(v)) {
            error(&at(name), "must be > 0".into());
        }
    }
    if m.propeller_efficiency.is_some_and(|v| v > 1.0) {
        error(&at("propeller_efficiency"), "must be <= 1".into());
    }
    if !(m.known_area_m2.is_finite() && m.known_area_m2 >= 0.0) {
        error(&at("known_area_m2"), "must be >= 0".into());
    }
}

/// Lift and drag coefficient of every point with the wing area `area_m2`.
fn coefficients(
    m: &DragMeasurements,
    area_m2: f64,
    efficiency: Option<f64>,
) -> Result<Vec<(f64, f64)>, String> {
    let scale = m.reference_area_m2.unwrap_or(area_m2) / area_m2;
    let mut points: Vec<(f64, f64)> = m
        .polar
        .iter()
        .map(|p| (p.lift_coefficient * scale, p.drag_coefficient * scale))
        .collect();
    if !m.flights.is_empty() {
        let efficiency = m
            .propeller_efficiency
            .or(efficiency)
            .ok_or("Messflüge brauchen einen Propellerwirkungsgrad (drag_measurements.propeller_efficiency oder performance)")?;
        points.extend(m.flights.iter().map(|f| {
            let v = f.true_speed_kmh / KMH_PER_M_S;
            let force = 0.5 * density(f.altitude_m, f.temperature_c) * v * v * area_m2;
            (
                f.mass_kg * G0 / force,
                efficiency * f.shaft_power_kw * 1e3 / v / force,
            )
        }));
    }
    points.sort_by(|a, b| a.0.total_cmp(&b.0));
    Ok(points)
}

/// Factors (1 + a, 1 + b) for z = x (1 + a) + y (1 + b) over (x, y, z).
fn two_factors(rows: &[(f64, f64, f64)]) -> Option<(f64, f64)> {
    let sum = |f: &dyn Fn(&(f64, f64, f64)) -> f64| rows.iter().map(f).sum::<f64>();
    let (xx, xy, yy) = (
        sum(&|r| r.0 * r.0),
        sum(&|r| r.0 * r.1),
        sum(&|r| r.1 * r.1),
    );
    let (xz, yz) = (sum(&|r| r.0 * r.2), sum(&|r| r.1 * r.2));
    let determinant = xx * yy - xy * xy;
    (determinant > 1e-9 * xx * yy).then(|| {
        (
            (xz * yy - xy * yz) / determinant,
            (xx * yz - xy * xz) / determinant,
        )
    })
}

/// Factor of `x` for z = x f.
fn one_factor(rows: impl Iterator<Item = (f64, f64)>) -> f64 {
    let (xx, xz) = rows.fold((0.0, 0.0), |s, (x, z)| (s.0 + x * x, s.1 + x * z));
    xz / xx
}

/// The shares (a, b), whether b was found and whether one was limited.
/// Rows: parasite, induced and measured drag without the known area.
fn shares(rows: &[(f64, f64, f64)], two: bool, entered_induced: f64) -> (f64, f64, bool, bool) {
    let parasite_only = |b: f64| {
        let a = one_factor(rows.iter().map(|r| (r.0, r.2 - r.1 * (1.0 + b)))) - 1.0;
        (a.max(0.0), a < 0.0)
    };
    let Some((x, y)) = two.then(|| two_factors(rows)).flatten() else {
        let (a, limited) = parasite_only(entered_induced);
        return (a, entered_induced, false, limited);
    };
    let (a, b) = (x - 1.0, y - 1.0);
    if b < 0.0 {
        return (parasite_only(0.0).0, 0.0, true, true);
    }
    if a < 0.0 {
        let b = one_factor(rows.iter().map(|r| (r.1, r.2 - r.0))) - 1.0;
        return (0.0, b.max(0.0), true, true);
    }
    (a, b, true, false)
}

/// The shares of the drag penalty that describe the measured points best.
pub fn compute(project: &Project) -> Result<DragFit, String> {
    let m = project
        .aerodynamics
        .drag_measurements
        .as_ref()
        .filter(|m| !(m.polar.is_empty() && m.flights.is_empty()))
        .ok_or("keine Messpunkte (aerodynamics.drag_measurements)")?;
    let speed_kmh = m
        .speed_kmh
        .or_else(|| project.speeds_kmh.get("VC").copied())
        .ok_or("speeds_kmh.VC fehlt")?;
    let model = DragModel::new(project, speed_kmh)?;
    if !model.missing.is_empty() {
        return Err(format!(
            "gerechneter Widerstand unvollständig: {}",
            model.missing.join(", ")
        ));
    }
    let area_m2 = model.area_m2();
    let efficiency = project.performance.as_ref().map(|p| p.propeller_efficiency);
    let measured = coefficients(m, area_m2, efficiency)?;
    let known = m.known_area_m2 / area_m2;
    let rows: Vec<(f64, f64, f64)> = measured
        .iter()
        .map(|&(lift, drag)| {
            let (parasite, induced) = model.parts(lift);
            (parasite, induced, drag - known)
        })
        .collect();
    let two = rows.len() >= LEAST_POINTS
        && measured[measured.len() - 1].0 >= LEAST_LIFT_RATIO * measured[0].0;
    let entered = project
        .aerodynamics
        .drag_penalty
        .as_ref()
        .and_then(|p| p.induced_fraction)
        .unwrap_or(0.0);
    let (a, b, induced_found, limited) = shares(&rows, two, entered);
    let step = |share: f64| (share * SHARE_STEPS).round() / SHARE_STEPS;
    let (fraction, induced_fraction) = (step(a), step(b));
    let points: Vec<FitPoint> = measured
        .iter()
        .zip(&rows)
        .map(
            |(&(lift_coefficient, measured), &(parasite, induced, _))| FitPoint {
                lift_coefficient,
                measured,
                parasite,
                induced,
                fitted: parasite * (1.0 + fraction) + induced * (1.0 + induced_fraction) + known,
            },
        )
        .collect();
    let deviations = || points.iter().map(|p| p.fitted / p.measured - 1.0);
    Ok(DragFit {
        fraction,
        induced_fraction,
        induced_found,
        limited,
        deviation: (deviations().map(|d| d * d).sum::<f64>() / points.len() as f64).sqrt(),
        largest_deviation: deviations()
            .fold(0.0, |m: f64, d| if d.abs() > m.abs() { d } else { m }),
        points,
    })
}

/// Enters the shares; landing gear and other drag areas stay.
pub fn apply(project: &mut Project, fit: &DragFit) {
    let penalty = project
        .aerodynamics
        .drag_penalty
        .get_or_insert_with(Default::default);
    penalty.fraction = fit.fraction;
    penalty.induced_fraction = (fit.induced_fraction > 0.0).then_some(fit.induced_fraction);
}

/// The fit as text.
pub fn to_listing(fit: &DragFit) -> String {
    let mut text = format!(
        "\n Widerstandszuschlag aus {} Messpunkten\n   \
         auf den Profil- und Rumpfwiderstand {:6.1} %\n   \
         auf den induzierten Widerstand      {:6.1} %{}\n   \
         Abweichung im Mittel {:.1} %, größte {:+.1} %\n",
        fit.points.len(),
        100.0 * fit.fraction,
        100.0 * fit.induced_fraction,
        if fit.induced_found {
            ""
        } else {
            "  (wie eingetragen: zu wenige Punkte oder zu kleiner Auftriebsbereich)"
        },
        100.0 * fit.deviation,
        100.0 * fit.largest_deviation
    );
    if fit.limited {
        text += "   Hinweis: ein Zuschlag wäre negativ geworden und ist auf 0 gesetzt\n";
    }
    text += "\n       CL   CD gemessen  CD gerechnet  mit Zuschlag  Abweichung\n";
    for p in &fit.points {
        text += &format!(
            "   {:6.3}   {:11.5}   {:11.5}   {:11.5}   {:+7.1} %\n",
            p.lift_coefficient,
            p.measured,
            p.parasite + p.induced,
            p.fitted,
            100.0 * (p.fitted / p.measured - 1.0)
        );
    }
    text
}

#[cfg(test)]
mod tests {
    use super::super::model::{MeasuredFlight, MeasuredPolarPoint};
    use super::*;

    /// Rows with known shares give them back.
    #[test]
    fn known_shares() {
        let row = |lift: f64, a: f64, b: f64| {
            let (x, y) = (0.012 + 0.002 * lift, 0.04 * lift * lift);
            (x, y, (1.0 + a) * x + (1.0 + b) * y)
        };
        let rows = |a, b| [0.2, 0.4, 0.6, 0.9].map(|c| row(c, a, b));
        let (a, b, found, limited) = shares(&rows(0.5, 0.3), true, 0.0);
        assert!((a - 0.5).abs() < 1e-9 && (b - 0.3).abs() < 1e-9 && found && !limited);
        // one share only: the entered induced one stays
        let (a, b, found, _) = shares(&rows(0.5, 0.3), false, 0.3);
        assert!((a - 0.5).abs() < 1e-9 && b == 0.3 && !found);
        // negative shares become zero
        let (a, b, _, limited) = shares(&rows(1.0, -0.2), true, 0.0);
        assert!(a > 0.5 && a < 1.0 && b == 0.0 && limited);
        let (a, b, _, limited) = shares(&rows(-0.2, 1.0), true, 0.0);
        assert!(a == 0.0 && b > 0.5 && b < 1.0 && limited);
    }

    /// A level flight gives the coefficients of its forces, the polar is
    /// taken to the wing area.
    #[test]
    fn coefficients_of_the_points() {
        let flight = MeasuredFlight {
            altitude_m: 0.0,
            temperature_c: None,
            true_speed_kmh: 360.0,
            mass_kg: 1000.0,
            shaft_power_kw: 100.0,
        };
        let m = DragMeasurements {
            polar: vec![MeasuredPolarPoint {
                lift_coefficient: 0.5,
                drag_coefficient: 0.04,
            }],
            flights: vec![flight],
            reference_area_m2: Some(5.0),
            ..Default::default()
        };
        assert!(coefficients(&m, 10.0, None).is_err());
        let points = coefficients(&m, 10.0, Some(0.8)).unwrap();
        let force = 0.5 * 1.225 * 1e4 * 10.0;
        assert!((points[0].0 - 1000.0 * G0 / force).abs() < 1e-4);
        assert!((points[0].1 - 800.0 / force).abs() < 1e-6);
        assert_eq!(points[1], (0.25, 0.02));
        // 15 deg C is ISA at sea level, warmer air is thinner
        assert!((density(0.0, Some(15.0)) / isa_density(0.0) - 1.0).abs() < 1e-3);
        assert!(density(0.0, Some(30.0)) < 0.96 * isa_density(0.0));
    }
}
