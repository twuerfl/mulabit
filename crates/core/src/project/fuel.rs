//! Fuel in the wing tanks (docs/PROJECT.md "Fuel tanks"): the fuel of a mass
//! case fills the tanks in the order of the list, up to their capacity. A tank
//! between two spar lines takes its mass per length and its centre of gravity
//! from the section area between them, and its capacity from that volume, the
//! used share and the density of the fuel; any other tank from the entered
//! chord fraction and shape.

use super::airfoils::{self, HasSections};
use super::build::FUEL_MASS_PER_LENGTH_DECIMALS;
use super::derive::{round_decimals, SurfaceGeometry};
use super::model::{FuelTank, Project, TankShape};
use crate::input::json::InputError;

/// Largest distance of the stations at which the area of a tank is taken [m]:
/// the mass per length is linear in between. Smaller than the distance of the
/// planform kinks that matter for a tank of some metres.
const STATION_STEP_M: f64 = 0.25;
/// The same for the volume alone [m]: it costs no points on a card, and 0.25 m
/// gave 0.3 % too much for the tapering forward tank of the Starship example.
const VOLUME_STEP_M: f64 = 0.05;
/// Percent of the chord per chord.
const PERCENT: f64 = 100.0;
/// Used share of the volume within the outer contour where the project gives
/// none [-] (decision of the user 2026-12-20). The tanks of the Starship example
/// use 84 and 91 % with the fuel of its flight manual.
pub const DEFAULT_VOLUME_USE: f64 = 0.8;

/// Fuel in one tank, one wing half.
#[derive(Clone, Debug, PartialEq)]
pub struct TankFuel {
    /// Span station [m], mass per length [kg/m], centre of gravity [chord
    /// fraction]; linear in between, from the inner to the outer end.
    pub points: Vec<[f64; 3]>,
}

impl TankFuel {
    pub fn y_start_m(&self) -> f64 {
        self.points[0][0]
    }

    pub fn y_end_m(&self) -> f64 {
        self.points[self.points.len() - 1][0]
    }

    /// Mass per length and chord fraction at a station; None outside of it.
    pub fn at(&self, y_m: f64) -> Option<(f64, f64)> {
        let part = self
            .points
            .windows(2)
            .find(|w| w[0][0] <= y_m && y_m <= w[1][0])?;
        let t = (y_m - part[0][0]) / (part[1][0] - part[0][0]);
        let value = |k: usize| part[0][k] + (part[1][k] - part[0][k]) * t;
        Some((value(1), value(2)))
    }

    /// Mass in this wing half [kg].
    pub fn mass_kg(&self) -> f64 {
        integral(&self.points)
    }
}

fn integral(points: &[[f64; 3]]) -> f64 {
    let part = |w: &[[f64; 3]]| 0.5 * (w[0][1] + w[1][1]) * (w[1][0] - w[0][0]);
    points.windows(2).map(part).sum()
}

/// Front and rear wall of a tank at a station [chord fraction]: the leading and
/// the trailing edge where no line is given. None for an unknown line.
pub fn walls_at(project: &Project, tank: &FuelTank, y_m: f64) -> Option<(f64, f64)> {
    let wing = &project.components.wing;
    let place = |name: &Option<String>, otherwise: f64| {
        let Some(name) = name else {
            return Some(otherwise);
        };
        let line = wing.box_layout.as_ref()?.line(name)?;
        Some(line.chord_pct_at(&wing.edge(), y_m)? / PERCENT)
    };
    Some((place(&tank.front_line, 0.0)?, place(&tank.rear_line, 1.0)?))
}

/// Section area [m^2] and its centre [chord fraction] of a tank between its
/// lines at a station. None without lines or contour.
fn area_at(project: &Project, tank: &FuelTank, y_m: f64) -> Option<(f64, f64)> {
    let wing = &project.components.wing;
    let (from, to) = walls_at(project, tank, y_m)?;
    let contour = airfoils::contour_at(project, &wing.airfoil_stations, y_m)?;
    let (area, centre) = airfoils::area_between(&contour.points, from, to);
    let chord = wing.edge()(y_m).1;
    Some((area * chord * chord, centre))
}

/// Stations at which the area of a tank is taken [m].
fn stations(tank: &FuelTank, step_m: f64) -> impl Iterator<Item = f64> {
    let (start, end) = (tank.y_start_m, tank.y_end_m);
    let parts = ((end - start) / step_m).ceil().max(1.0) as usize;
    (0..=parts).map(move |k| start + (end - start) * k as f64 / parts as f64)
}

/// Distribution of one tank, not yet scaled to a mass.
fn shape(project: &Project, geometry: &SurfaceGeometry, tank: &FuelTank) -> Vec<[f64; 3]> {
    let (start, end) = (tank.y_start_m, tank.y_end_m);
    if !tank.between_lines() {
        let fraction = tank.cg_chord_fraction.unwrap_or_default();
        let weight = |y: f64| match tank.shape {
            TankShape::ChordSquared => geometry.chord_at(y).0.powi(2),
            TankShape::Uniform => 1.0,
        };
        return vec![
            [start, weight(start), fraction],
            [end, weight(end), fraction],
        ];
    }
    stations(tank, STATION_STEP_M)
        .map(|y| {
            let (area, centre) = area_at(project, tank, y).unwrap_or_default();
            [y, area, tank.cg_chord_fraction.unwrap_or(centre)]
        })
        .collect()
}

/// Volume of a tank between its walls within the outer contour, one side [m^3].
/// None without walls or contour.
pub fn volume_m3(project: &Project, tank: &FuelTank) -> Option<f64> {
    if !tank.between_lines() || tank.y_end_m <= tank.y_start_m {
        return None;
    }
    let areas = stations(tank, VOLUME_STEP_M)
        .map(|y| Some([y, area_at(project, tank, y)?.0, 0.0]))
        .collect::<Option<Vec<_>>>()?;
    Some(integral(&areas))
}

/// Fuel in the full tank of one side [kg]: entered, or from the volume. None
/// for a tank that takes all the rest.
pub fn capacity_kg(project: &Project, tank: &FuelTank) -> Option<f64> {
    tank.capacity_kg.or_else(|| {
        let density = project.components.wing.fuel_density_kg_per_m3?;
        let volume_use = tank.volume_use.unwrap_or(DEFAULT_VOLUME_USE);
        Some(volume_m3(project, tank)? * volume_use * density)
    })
}

/// Used share of the volume [-], also of a tank with an entered capacity. None
/// without the density or the volume.
pub fn volume_use(project: &Project, tank: &FuelTank) -> Option<f64> {
    let density = project.components.wing.fuel_density_kg_per_m3?;
    Some(capacity_kg(project, tank)? / (volume_m3(project, tank)? * density))
}

/// Fuel of every tank in use for a fuel mass of both wing halves [kg].
/// `rounded`: the mass per length as on the BALL card; otherwise exact.
pub fn load(
    project: &Project,
    geometry: &SurfaceGeometry,
    fuel_kg: f64,
    rounded: bool,
) -> Vec<TankFuel> {
    let mut rest_kg = 0.5 * fuel_kg;
    let mut tanks = Vec::new();
    for tank in &project.components.wing.fuel_tanks {
        let mass_kg = rest_kg.min(capacity_kg(project, tank).unwrap_or(f64::INFINITY));
        let mut points = shape(project, geometry, tank);
        let weight = integral(&points);
        if !(mass_kg > 0.0 && weight > 0.0) {
            continue;
        }
        rest_kg -= mass_kg;
        for point in &mut points {
            point[1] *= mass_kg / weight;
            if rounded {
                point[1] = round_decimals(point[1], FUEL_MASS_PER_LENGTH_DECIMALS);
            }
        }
        tanks.push(TankFuel { points });
    }
    tanks
}

/// Rules of `fuel_tanks`.
pub(super) fn check(project: &Project, errors: &mut Vec<InputError>) {
    let mut error = |path: String, message: String| errors.push(InputError::new(path, message));
    let wing = &project.components.wing;
    let tanks = &wing.fuel_tanks;
    for (i, tank) in tanks.iter().enumerate() {
        let path = format!("components.wing.fuel_tanks[{i}]");
        for (field, name) in [
            ("front_line", &tank.front_line),
            ("rear_line", &tank.rear_line),
        ] {
            let known = |n: &String| {
                wing.box_layout
                    .as_ref()
                    .is_some_and(|l| l.line(n).is_some())
            };
            if name.as_ref().is_some_and(|n| !known(n)) {
                error(format!("{path}.{field}"), "no such box_layout line".into());
            }
        }
        if tank.between_lines() && wing.airfoil_stations.is_empty() {
            error(
                path.clone(),
                "a tank between lines needs the airfoil_stations of the wing".into(),
            );
        }
        if !tank.between_lines() && tank.cg_chord_fraction.is_none() {
            error(
                path.clone(),
                "needs front_line or rear_line, or cg_chord_fraction".into(),
            );
        }
        if tank.capacity_kg.is_some_and(|c| c <= 0.0) {
            error(format!("{path}.capacity_kg"), "must be positive".into());
        }
        if let Some(share) = tank.volume_use {
            if !(share > 0.0 && share <= 1.0) {
                error(
                    format!("{path}.volume_use"),
                    "must be above 0 and at most 1".into(),
                );
            }
            if tank.capacity_kg.is_some() || !tank.between_lines() {
                error(
                    format!("{path}.volume_use"),
                    "only for a tank between lines without capacity_kg".into(),
                );
            }
        }
        if tank.capacity_kg.is_some() {
            continue;
        }
        if tank.between_lines() {
            if wing.fuel_density_kg_per_m3.is_none() {
                error(
                    format!("{path}.capacity_kg"),
                    "needs components.wing.fuel_density_kg_per_m3 for the capacity from the \
                     volume, or capacity_kg"
                        .into(),
                );
            }
        } else if i + 1 < tanks.len() {
            error(
                format!("{path}.capacity_kg"),
                "needed for every tank without lines but the last one".into(),
            );
        }
    }
    if wing.fuel_density_kg_per_m3.is_some_and(|d| d <= 0.0) {
        error(
            "components.wing.fuel_density_kg_per_m3".into(),
            "must be positive".into(),
        );
    }
    let capacity: Option<f64> = tanks.iter().map(|t| capacity_kg(project, t)).sum();
    if let (Some(capacity), false) = (capacity, tanks.is_empty()) {
        for (i, case) in project.mass_cases.iter().enumerate() {
            if case.fuel_kg > 2.0 * capacity * (1.0 + CAPACITY_TOLERANCE) {
                error(
                    format!("mass_cases[{i}].fuel_kg"),
                    format!("more than the tanks hold ({:.1} kg)", 2.0 * capacity),
                );
            }
        }
    }
}

/// Excess of the fuel over the capacity that is not an error [-]: room for
/// capacities converted from volumes and rounded.
const CAPACITY_TOLERANCE: f64 = 1e-6;

#[cfg(test)]
mod tests {
    use super::*;

    /// The Starship example has a tank ahead of and one behind the front spar.
    fn example() -> (Project, SurfaceGeometry) {
        let text = include_str!("../../../../examples/starship/STARSHIP_PROJECT.json");
        let project = super::super::from_json(text).unwrap();
        let geometry = super::super::build(&project, "test").unwrap().derived.wing;
        (project, geometry)
    }

    #[test]
    fn tanks_fill_in_order_up_to_their_capacity() {
        let (project, geometry) = example();
        let tanks = &project.components.wing.fuel_tanks;
        let first = tanks[0].capacity_kg.unwrap();
        let low = load(&project, &geometry, first, false);
        assert_eq!(low.len(), 1);
        assert!((low[0].mass_kg() - 0.5 * first).abs() < 1e-9);
        let more = load(&project, &geometry, 2.0 * first + 100.0, false);
        assert!((more[0].mass_kg() - first).abs() < 1e-9);
        assert!((more[1].mass_kg() - 50.0).abs() < 1e-9);
    }

    #[test]
    fn capacity_follows_from_the_volume() {
        let (mut project, _) = example();
        let wing = &mut project.components.wing;
        wing.fuel_density_kg_per_m3 = Some(800.0);
        wing.fuel_tanks[0].capacity_kg = None;
        let tank = &project.components.wing.fuel_tanks[0];
        // fine trapezoidal sum of the area between the walls: 0.921 m^3
        let volume = volume_m3(&project, tank).unwrap();
        assert!((volume - 0.921).abs() < 0.002, "{volume}");
        let capacity = capacity_kg(&project, tank).unwrap();
        assert!((capacity - volume * DEFAULT_VOLUME_USE * 800.0).abs() < 1e-9);
        assert!((volume_use(&project, tank).unwrap() - DEFAULT_VOLUME_USE).abs() < 1e-12);
    }

    #[test]
    fn volume_needs_the_density() {
        let (mut project, _) = example();
        project.components.wing.fuel_density_kg_per_m3 = None;
        project.components.wing.fuel_tanks[1].capacity_kg = None;
        let mut errors = Vec::new();
        check(&project, &mut errors);
        assert_eq!(errors.len(), 1, "{errors:?}");
    }

    #[test]
    fn centre_lies_between_the_walls() {
        let (project, geometry) = example();
        let fuel = load(&project, &geometry, 1500.0, true);
        for (tank, fuel) in project.components.wing.fuel_tanks.iter().zip(&fuel) {
            for [y, _, centre] in &fuel.points {
                let (front, rear) = walls_at(&project, tank, *y).unwrap();
                assert!(front <= *centre && *centre <= rear, "{y}: {centre}");
            }
        }
    }
}
