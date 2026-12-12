//! Sweep in the spanwise lift distribution of the lifting surfaces
//! (docs/PROJECT.md "Sweep in the lift distribution").
//!
//! The lifting line of a deck is straight. Two lattices of the same surface
//! ([`crate::aero::nonplanar`]) tell what the sweep changes: one with the
//! real quarter-chord line, one with the same chords on a quarter-chord line
//! straight across the flow. Their **difference at equal total load** goes
//! into the deck as point loads without a resultant, on the line where the
//! deck places its strip loads. For a straight surface both lattices are the
//! same and the difference is zero; there is no threshold of the sweep.
//!
//! The fuselage changes the distribution in the same way, as the difference
//! of two lattices at equal lift ([`super::airplane_lattice::LiftPlacement`]).
//!
//! The end plates of wing-tip fins come on top: [`super::tip_fins`] gives
//! the difference of the real planform with and without fins.

use super::airplane_lattice::{LiftPlacement, Surface};
use super::build::deflection_polygon;
use super::canard::CanardWash;
use super::derive::{interpolate, round_decimals, Derived, SurfaceGeometry, LENGTH_DECIMALS};
use super::loads::{DeckPointLoad, ResolvedFinCase, ResolvedTailCase, ResolvedWingCase};
use super::model::*;
use super::regulation::cs23::dynamic_pressure_pa;
use super::regulation::POINT_FORCE_DECIMALS;
use crate::aero::nonplanar::{Lattice, Strip, Symmetry};
use crate::consts::{DEG_TO_RAD, G0, PI};
use crate::input::json::Symmetry as DistributionSymmetry;

/// Strips of a wing or tail half [-]. Choice for MULABIT from the
/// convergence study in `tests/sweep.rs` (15 to 240 strips, A = 5 to 8,
/// sweep to 45 deg): with 60 strips the lift centre of one lattice is
/// 0.1 % of the half span from the limit, the **change by sweep** less than
/// 0.02 %. More strips cost time with the third power.
pub const SURFACE_STRIPS: usize = 60;

/// Chord fraction of the bound vortex of the lattices [-].
pub const BOUND_CHORD_FRACTION: f64 = 0.25;

/// Point loads smaller than this are left out of the decks [N]: below the
/// card resolution of the totals.
pub const MIN_POINT_LOAD_N: f64 = 0.05;

/// Comment of the first point load of a sweep correction.
const SWEEP_SOURCE: &str =
    "PKTL: change of the lift distribution by sweep (no resultant in symmetric flight)";

/// Comment of the first point load by the fuselage.
const FUSELAGE_SOURCE: &str =
    "PKTL: change of the lift distribution by the fuselage (no resultant)";

/// Span fractions of the strip edges: cosine spacing, dense at the outer
/// end and, with `both`, at the inner one.
pub(super) fn edges(count: usize, both: bool) -> Vec<f64> {
    (0..=count)
        .map(|k| {
            let t = k as f64 / count as f64;
            if both {
                0.5 * (1.0 - (PI * t).cos())
            } else {
                (0.5 * PI * t).sin()
            }
        })
        .collect()
}

/// The real and the straight lattice of one surface (mirrored at the root).
pub struct SweepModel {
    swept: Lattice,
    straight: Lattice,
    /// Span stations of the strips [m].
    stations: Vec<f64>,
    half_span_m: f64,
}

impl SweepModel {
    /// Surface in its own plane. `chord_at`: chord and leading-edge x at a
    /// span station. None for a degenerate planform.
    pub fn new(
        half_span_m: f64,
        lift_slope_fraction_of_2pi: f64,
        chord_at: impl Fn(f64) -> (f64, f64),
    ) -> Option<SweepModel> {
        let mut strips = Vec::new();
        let mut stations = Vec::new();
        for w in edges(SURFACE_STRIPS, false).windows(2) {
            let bound = |fraction: f64| {
                let y = (fraction * half_span_m).min(half_span_m);
                let (chord, x_le) = chord_at(y);
                [x_le + BOUND_CHORD_FRACTION * chord, y, 0.0]
            };
            let y = 0.5 * (w[0] + w[1]) * half_span_m;
            strips.push(Strip {
                a: bound(w[0]),
                b: bound(w[1]),
                chord_m: chord_at(y).0,
                normal: [0.0, 0.0, 1.0],
                lift_slope_per_rad: 2.0 * PI * lift_slope_fraction_of_2pi,
            });
            stations.push(y);
        }
        let straight = strips
            .iter()
            .map(|s| Strip {
                a: [0.0, s.a[1], 0.0],
                b: [0.0, s.b[1], 0.0],
                ..*s
            })
            .collect();
        Some(SweepModel {
            swept: Lattice::new(strips)?,
            straight: Lattice::new(straight)?,
            stations,
            half_span_m,
        })
    }

    /// The model of a lifting surface.
    pub fn of_surface(surface: &LiftingSurface, geometry: &SurfaceGeometry) -> Option<SweepModel> {
        SweepModel::new(
            geometry.half_span_m,
            surface.lift_slope_fraction_of_2pi,
            |y| geometry.chord_at(y),
        )
    }

    /// The model of a fin, mirrored at its root.
    pub fn of_fin(fin: &VerticalTail, default_fraction: f64) -> Option<SweepModel> {
        SweepModel::new(
            fin.height_m,
            fin.lift_slope_fraction_of_2pi.unwrap_or(default_fraction),
            |h| fin.chord_at(h),
        )
    }

    /// Load of the half per dynamic pressure [m^2] from the local angles
    /// alone, without angle of attack.
    fn load_of(&self, angle_rad: impl Fn(f64) -> f64) -> f64 {
        self.swept
            .loads(&self.angles(angle_rad), Symmetry::Symmetric)
            .iter()
            .sum()
    }

    /// Span stations of the strips [m].
    pub fn stations(&self) -> &[f64] {
        &self.stations
    }

    fn flat(&self) -> Vec<f64> {
        vec![1.0; self.stations.len()]
    }

    fn angles(&self, angle_rad: impl Fn(f64) -> f64) -> Vec<f64> {
        self.stations.iter().map(|&y| angle_rad(y)).collect()
    }

    /// Load of a half per dynamic pressure for 1 rad: real / straight
    /// planform, equal (symmetric) or opposite angles on the two halves.
    pub fn slope_ratio(&self, symmetry: Symmetry) -> f64 {
        let sum = |l: &Lattice| l.loads(&self.flat(), symmetry).iter().sum::<f64>();
        sum(&self.swept) / sum(&self.straight)
    }

    /// Strip loads per dynamic pressure [m^2] of the real planform less
    /// those of the straight one, both with the total `load_m2` on the half
    /// and the local angles `angle_rad(y)`.
    pub fn difference(
        &self,
        load_m2: f64,
        angle_rad: impl Fn(f64) -> f64,
        symmetry: Symmetry,
    ) -> Vec<f64> {
        self.difference_with(load_m2, angle_rad, symmetry, 0.0, |_| 0.0)
    }

    /// [`Self::difference`] where the real planform carries `extra_load_m2`
    /// more than the straight one and sees the extra angles
    /// `extra_angle_rad(y)` (horizontal surface, canard wash).
    pub fn difference_with(
        &self,
        load_m2: f64,
        angle_rad: impl Fn(f64) -> f64,
        symmetry: Symmetry,
        extra_load_m2: f64,
        extra_angle_rad: impl Fn(f64) -> f64,
    ) -> Vec<f64> {
        let given = self.angles(angle_rad);
        let with_extra: Vec<f64> = given
            .iter()
            .zip(&self.stations)
            .map(|(a, &y)| a + extra_angle_rad(y))
            .collect();
        let at_load = |lattice: &Lattice, angles: &[f64], load: f64| {
            balanced(
                &lattice.loads(angles, symmetry),
                &lattice.loads(&self.flat(), symmetry),
                |_| 1.0,
                load,
            )
        };
        subtract(
            &at_load(&self.swept, &with_extra, load_m2 + extra_load_m2),
            &at_load(&self.straight, &given, load_m2),
        )
    }

    /// The same for antisymmetric angles (ailerons) with the steady roll
    /// that makes the rolling moment zero, as the deck balances them.
    pub fn rolling_difference(&self, angle_rad: impl Fn(f64) -> f64) -> Vec<f64> {
        let given = self.angles(angle_rad);
        let in_roll = |lattice: &Lattice| {
            let symmetry = Symmetry::Antisymmetric;
            balanced(
                &lattice.loads(&given, symmetry),
                &lattice.loads(&self.stations, symmetry),
                |k| self.stations[k],
                0.0,
            )
        };
        subtract(&in_roll(&self.swept), &in_roll(&self.straight))
    }

    /// Change of the spanwise load centre of a half by sweep [m] for the
    /// load `load_m2` and the angles `angle_rad(y)`; 0 without load.
    pub fn center_shift_m(
        &self,
        load_m2: f64,
        angle_rad: impl Fn(f64) -> f64,
        symmetry: Symmetry,
    ) -> f64 {
        if load_m2 == 0.0 {
            return 0.0;
        }
        moment(
            &self.difference(load_m2, angle_rad, symmetry),
            &self.stations,
            |y| y,
        ) / load_m2
    }

    /// Shift of the aerodynamic centre of the surface by sweep [m], aft
    /// positive: the load of 1 rad moves along the line `x_at(y)`.
    pub fn aerodynamic_center_shift_m(&self, x_at: impl Fn(f64) -> f64) -> f64 {
        let load: f64 = self
            .swept
            .loads(&self.flat(), Symmetry::Symmetric)
            .iter()
            .sum();
        moment(
            &self.difference(load, |_| 0.0, Symmetry::Symmetric),
            &self.stations,
            x_at,
        ) / load
    }

    /// Pitching moment of both halves per dynamic pressure [m^3] at zero
    /// lift, nose up positive, from the angles `angle_rad(y)` on the line
    /// `x_at(y)` of the real planform. Zero on a straight line.
    pub fn zero_lift_moment_m3(
        &self,
        angle_rad: impl Fn(f64) -> f64,
        x_at: impl Fn(f64) -> f64,
    ) -> f64 {
        let symmetry = Symmetry::Symmetric;
        let loads = balanced(
            &self.swept.loads(&self.angles(angle_rad), symmetry),
            &self.swept.loads(&self.flat(), symmetry),
            |_| 1.0,
            0.0,
        );
        -2.0 * moment(&loads, &self.stations, x_at)
    }

    /// Strip loads [N] as point loads of the deck of `geometry`.
    fn point_loads(
        &self,
        strips_n: &[f64],
        geometry: &SurfaceGeometry,
        step_m: f64,
    ) -> Vec<DeckPointLoad> {
        lumps(
            strips_n,
            &self.stations,
            &station_grid(self.half_span_m, step_m),
            |y| line_x(geometry, y, geometry.neutral_point_chord_fraction),
            SWEEP_SOURCE,
        )
    }
}

/// `base` + factor * `unit` with the weighted sum `target`.
pub(super) fn balanced(
    base: &[f64],
    unit: &[f64],
    weight: impl Fn(usize) -> f64,
    target: f64,
) -> Vec<f64> {
    let sum = |loads: &[f64]| -> f64 { loads.iter().enumerate().map(|(k, f)| f * weight(k)).sum() };
    let factor = (target - sum(base)) / sum(unit);
    base.iter().zip(unit).map(|(b, u)| b + factor * u).collect()
}

fn subtract(a: &[f64], b: &[f64]) -> Vec<f64> {
    a.iter().zip(b).map(|(a, b)| a - b).collect()
}

fn moment(loads: &[f64], stations: &[f64], arm: impl Fn(f64) -> f64) -> f64 {
    loads.iter().zip(stations).map(|(f, &y)| f * arm(y)).sum()
}

/// Local angles [rad] of the named wing distributions with the symmetry
/// `symmetry`; the others are left out.
pub(super) fn wing_angles(
    project: &Project,
    half_span_m: f64,
    distributions: &[String],
    symmetry: DistributionSymmetry,
) -> impl Fn(f64) -> f64 {
    let wing = &project.components.wing;
    let polygons: Vec<Vec<(f64, f64)>> = distributions
        .iter()
        .filter_map(|name| wing.alpha_distributions.iter().find(|d| d.name == *name))
        .filter_map(|d| {
            let (own, points) = match &d.control_surface {
                Some(names) => {
                    let surface = names.joined(&wing.control_surfaces).ok()?;
                    let own = match surface.motion {
                        SurfaceMotion::Symmetric => DistributionSymmetry::Symmetric,
                        SurfaceMotion::Antisymmetric => DistributionSymmetry::Antisymmetric,
                    };
                    let angle = d.effective_angle_deg.unwrap_or(0.0);
                    (own, deflection_polygon(&surface, angle, half_span_m))
                }
                None => (
                    d.symmetry.unwrap_or(DistributionSymmetry::Symmetric),
                    d.points
                        .iter()
                        .flatten()
                        .map(|p| (p.y_m, p.alpha_deg))
                        .collect(),
                ),
            };
            (own == symmetry).then_some(points)
        })
        .collect();
    move |y| {
        polygons
            .iter()
            .filter_map(|p| interpolate(p, y))
            .sum::<f64>()
            * DEG_TO_RAD
    }
}

/// Local angles [rad] of a control surface deflected by `angle_deg`
/// (effective).
fn surface_angles(
    surface: Option<&ControlSurface>,
    angle_deg: f64,
    half_span_m: f64,
) -> impl Fn(f64) -> f64 {
    let polygon = surface.map(|s| deflection_polygon(s, angle_deg, half_span_m));
    move |y| {
        polygon
            .as_ref()
            .and_then(|p| interpolate(p, y))
            .unwrap_or(0.0)
            * DEG_TO_RAD
    }
}

/// Effect of the sweep on the aerodynamic coefficients of the aircraft.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WingSweepEffect {
    /// Lift slope of the wing, real / straight planform [-].
    pub lift_slope_ratio: f64,
    /// Shift of the aerodynamic centre of the wing [m], aft positive.
    pub aerodynamic_center_shift_m: f64,
}

/// The model and the coefficients of the wing.
pub struct WingSweep<'a> {
    project: &'a Project,
    geometry: &'a SurfaceGeometry,
    model: SweepModel,
    canard: Option<CanardWash>,
    placement: Option<LiftPlacement>,
}

impl<'a> WingSweep<'a> {
    pub fn new(project: &'a Project, derived: &'a Derived) -> Option<WingSweep<'a>> {
        let geometry = &derived.wing;
        Some(WingSweep {
            project,
            geometry,
            model: SweepModel::of_surface(&project.components.wing, geometry)?,
            canard: CanardWash::new(project, derived),
            placement: LiftPlacement::new(project, derived, Surface::Wing),
        })
    }

    fn line_x(&self, y: f64) -> f64 {
        let (chord, x_le) = self.geometry.chord_at(y);
        x_le + self.geometry.neutral_point_chord_fraction * chord
    }

    pub fn effect(&self) -> WingSweepEffect {
        WingSweepEffect {
            lift_slope_ratio: self.model.slope_ratio(Symmetry::Symmetric),
            aerodynamic_center_shift_m: self.model.aerodynamic_center_shift_m(|y| self.line_x(y)),
        }
    }

    /// Zero-lift pitching-moment coefficient (reference S and MAC) of the
    /// lift that twist and flaps shift along the swept line.
    pub fn zero_lift_moment_coefficient(&self, distributions: &[String]) -> f64 {
        let angles = wing_angles(
            self.project,
            self.geometry.half_span_m,
            distributions,
            DistributionSymmetry::Symmetric,
        );
        self.model.zero_lift_moment_m3(angles, |y| self.line_x(y))
            / (self.geometry.area_m2 * self.geometry.mac_m)
    }

    /// The wash of a canard on the wing; None without a canard.
    pub fn canard(&self) -> Option<&CanardWash> {
        self.canard.as_ref()
    }

    /// Add the sweep correction to wing cases: lift n W (ground cases: their
    /// lift fraction of W) less the lift of the horizontal surface, which
    /// the deck does not know, with the wash of a canard; ailerons with the
    /// balancing roll.
    pub fn apply(&self, cases: &mut [ResolvedWingCase]) {
        let angles = |case: &ResolvedWingCase, symmetry| {
            wing_angles(
                self.project,
                self.geometry.half_span_m,
                &case.distributions,
                symmetry,
            )
        };
        for case in cases {
            let q = dynamic_pressure_pa(reference_density(), case.speed_kmh);
            let half_lift = 0.5
                * case.landing_lift_fraction.unwrap_or(case.load_factor)
                * self.project.mass_cases[case.mass_case].mass_kg
                * G0;
            let horizontal = case.horizontal_lift_n / q;
            let mut strips = self.model.difference_with(
                half_lift / q,
                angles(case, DistributionSymmetry::Symmetric),
                Symmetry::Symmetric,
                -0.5 * horizontal,
                |y| {
                    self.canard
                        .as_ref()
                        .map_or(0.0, |c| horizontal * c.angle_rad(y))
                },
            );
            let rolling = self
                .model
                .rolling_difference(angles(case, DistributionSymmetry::Antisymmetric));
            for (s, r) in strips.iter_mut().zip(rolling) {
                *s = q * (*s + r);
            }
            let step = self.project.components.wing.output_station_step_m;
            let mut loads = self.model.point_loads(&strips, self.geometry, step);
            if let Some(first) = loads.first_mut().filter(|_| case.horizontal_lift_n != 0.0) {
                first.source = format!(
                    "PKTL: sweep and lift of the horizontal surface {:.0} N, not on the wing",
                    case.horizontal_lift_n
                );
            }
            case.point_loads.extend(loads);
            if let Some(placement) = &self.placement {
                // the flaps bring their own section moment
                let flaps: Vec<String> = case
                    .distributions
                    .iter()
                    .filter(|name| self.is_control_surface(name))
                    .cloned()
                    .collect();
                let flaps = self.model.load_of(wing_angles(
                    self.project,
                    self.geometry.half_span_m,
                    &flaps,
                    DistributionSymmetry::Symmetric,
                ));
                let lift = half_lift - 0.5 * case.horizontal_lift_n - q * flaps;
                let grid = station_grid(self.geometry.half_span_m, step);
                let loads = placed_loads(placement, lift, &grid, self.geometry);
                case.point_loads.extend(loads);
            }
        }
    }

    /// Is the named distribution the deflection of a control surface?
    fn is_control_surface(&self, name: &str) -> bool {
        let distributions = &self.project.components.wing.alpha_distributions;
        distributions
            .iter()
            .any(|d| d.name == name && d.control_surface.is_some())
    }
}

/// Point loads of the lift `lift_n` of a half by angle of attack: torsion
/// along the chord and the change by the fuselage.
fn placed_loads(
    placement: &LiftPlacement,
    lift_n: f64,
    grid: &[f64],
    geometry: &SurfaceGeometry,
) -> Vec<DeckPointLoad> {
    let mut loads = placement.point_loads(lift_n, grid);
    let (stations, forces) = placement.fuselage_loads(lift_n);
    loads.extend(lumps(
        &forces,
        &stations,
        grid,
        |y| line_x(geometry, y, geometry.neutral_point_chord_fraction),
        FUSELAGE_SOURCE,
    ));
    loads
}

/// Density rho_0 of the equivalent air speeds [kg/m^3].
fn reference_density() -> f64 {
    crate::consts::isa_density(super::regulation::SEA_LEVEL_ALTITUDE_M)
}

/// The sweep model of the horizontal tail, canard or V-tail panel (in its
/// own plane).
pub fn tail_model(project: &Project, derived: &Derived) -> Option<SweepModel> {
    SweepModel::of_surface(
        project.components.horizontal_tail.as_ref()?,
        derived.horizontal_tail.as_ref()?,
    )
}

/// The sweep model of a fin.
pub fn fin_model(project: &Project) -> Option<SweepModel> {
    SweepModel::of_fin(
        project.components.vertical_tail.as_ref()?,
        project.components.wing.lift_slope_fraction_of_2pi,
    )
}

/// Add the sweep correction to the cases of the horizontal tail: the air
/// load with the elevator angle; for a V-tail also the opposite part.
pub fn apply_tail(project: &Project, derived: &Derived, cases: &mut [ResolvedTailCase]) {
    let (Some(tail), Some(geometry), Some(model)) = (
        &project.components.horizontal_tail,
        &derived.horizontal_tail,
        tail_model(project, derived),
    ) else {
        return;
    };
    let elevator = tail
        .control_surfaces
        .iter()
        .find(|s| s.motion == SurfaceMotion::Symmetric);
    let angles = |deg: f64| surface_angles(elevator, deg, geometry.half_span_m);
    let placement = LiftPlacement::new(project, derived, Surface::Horizontal);
    let grid = station_grid(geometry.half_span_m, tail.output_station_step_m);
    for case in cases {
        let q = dynamic_pressure_pa(reference_density(), case.speed_kmh);
        let mut strips = model.difference(
            0.5 * case.air_load_n / q,
            angles(case.elevator_effective_deg),
            Symmetry::Symmetric,
        );
        if let Some(panel) = &case.panel {
            let opposite = model.difference(
                0.5 * geometry.area_m2 * panel.antisymmetric_coefficient,
                angles(panel.rudder_effective_deg),
                Symmetry::Antisymmetric,
            );
            for (s, o) in strips.iter_mut().zip(opposite) {
                *s += o;
            }
        }
        strips.iter_mut().for_each(|s| *s *= q);
        let loads = model.point_loads(&strips, geometry, tail.output_station_step_m);
        case.point_loads.extend(loads);
        if let Some(placement) = &placement {
            // the elevator brings its own section moment
            let elevator = q * model.load_of(angles(case.elevator_effective_deg));
            let lift = 0.5 * case.air_load_n - elevator;
            case.point_loads
                .extend(placed_loads(placement, lift, &grid, geometry));
        }
    }
}

/// Add the sweep correction to the cases of the fin deck: the side force
/// with the rudder angle, the fin mirrored at its root like the deck.
pub fn apply_fin(project: &Project, derived: &Derived, cases: &mut [ResolvedFinCase]) {
    let (Some(fin), Some(geometry), Some(model)) = (
        &project.components.vertical_tail,
        &derived.vertical_tail_surface,
        fin_model(project),
    ) else {
        return;
    };
    let Some(step) = fin.output_station_step_m else {
        return;
    };
    for case in cases {
        let q = dynamic_pressure_pa(reference_density(), case.speed_kmh);
        let mut strips = model.difference(
            case.side_force_n / q,
            surface_angles(
                fin.control_surfaces.first(),
                case.rudder_effective_deg,
                geometry.half_span_m,
            ),
            Symmetry::Symmetric,
        );
        strips.iter_mut().for_each(|s| *s *= q);
        let loads = model.point_loads(&strips, geometry, step);
        case.point_loads.extend(loads);
    }
}

/// x of a chord fraction in the axes of a deck [m].
pub(super) fn line_x(geometry: &SurfaceGeometry, y: f64, fraction: f64) -> f64 {
    let (chord, x_le) = geometry.table_chord_at(y);
    x_le + fraction * chord
}

/// Output stations of a deck [m].
pub(super) fn station_grid(span_m: f64, step_m: f64) -> Vec<f64> {
    let count = (span_m / step_m - 1e-6).floor() as usize;
    let mut grid: Vec<f64> = (0..=count).map(|k| k as f64 * step_m).collect();
    grid.push(span_m);
    grid
}

/// Strip loads as point loads, one per interval of the output stations at
/// the centre of its loads (two where the loads change their sign), so that
/// shear and moments are kept at the stations. The rounding rest of the
/// total goes into the largest load.
pub(super) fn lumps(
    strips: &[f64],
    stations: &[f64],
    grid: &[f64],
    x_at: impl Fn(f64) -> f64,
    source: &str,
) -> Vec<DeckPointLoad> {
    let mut raw: Vec<(f64, f64)> = Vec::new();
    for w in grid.windows(2) {
        let (mut force, mut moment) = (0.0, 0.0);
        let middle = 0.5 * (w[0] + w[1]);
        for (f, y) in strips.iter().zip(stations) {
            if *y >= w[0] && (*y < w[1] || w[1] == grid[grid.len() - 1]) {
                force += f;
                moment += f * (y - middle);
            }
        }
        let half = 0.5 * (w[1] - w[0]);
        if force.abs() * half >= moment.abs() && force != 0.0 {
            raw.push((middle + moment / force, force));
        } else if moment != 0.0 {
            // force and moment by two loads at the quarter points
            let couple = moment / half;
            raw.push((middle - 0.5 * half, 0.5 * force - couple));
            raw.push((middle + 0.5 * half, 0.5 * force + couple));
        }
    }
    let total: f64 = strips.iter().sum();
    let mut out: Vec<DeckPointLoad> = raw
        .into_iter()
        .filter(|(_, f)| f.abs() >= MIN_POINT_LOAD_N)
        .map(|(y, f)| DeckPointLoad {
            y_m: round_decimals(y, LENGTH_DECIMALS),
            force_n: round_decimals(f, POINT_FORCE_DECIMALS),
            x_m: Some(round_decimals(x_at(y), LENGTH_DECIMALS)),
            torsion_moment_n_m: 0.0,
            bending_moment_n_m: 0.0,
            source: String::new(),
        })
        .collect();
    let rest = total - out.iter().map(|l| l.force_n).sum::<f64>();
    if let Some(largest) = out
        .iter_mut()
        .max_by(|a, b| a.force_n.abs().total_cmp(&b.force_n.abs()))
    {
        largest.force_n = round_decimals(largest.force_n + rest, POINT_FORCE_DECIMALS);
    }
    if let Some(first) = out.first_mut() {
        first.source = source.into();
    }
    out
}
